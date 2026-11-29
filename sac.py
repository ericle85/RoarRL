import math
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import torch
import torch.nn.functional as F
from rlgym_ppo.util import WelfordRunningStat
from torch import nn

QUANTILES = 32
N_STEP = 7
GAMMA = 0.9896
TAU = 0.005
ALPHA = 0.01
ALPHA_LR = 3e-4
TARGET_ENTROPY = -2.0
BATCH = 1024
CRITIC_WIDTH = 2048
POLICY_WIDTH = 320
DEPTH = 4
DROPOUT = 0.1
CRITIC_LR = 5e-5
POLICY_LR = 2.5e-5
CRITIC_GRAD_NORM = 10.0
TRAINING_START = 40_000
CAPACITY = 16_384
LOG_EVERY = 250


def mlp(inputs, outputs, width, dropout=0.0):
    sizes = [inputs] + [width] * DEPTH
    block = lambda a, b: (nn.Linear(a, b), nn.ReLU()) + ((nn.Dropout(dropout),) if dropout else ())
    return nn.Sequential(*(layer for a, b in zip(sizes, sizes[1:]) for layer in block(a, b)), nn.Linear(width, outputs))


class Actor(nn.Module):
    def __init__(self, obs_size, action_size):
        super().__init__()
        self.net = mlp(obs_size, 2 * action_size, POLICY_WIDTH, DROPOUT)

    def forward(self, obs, deterministic=False):
        mean, log_std = self.net(obs).chunk(2, -1)
        std = log_std.clamp(-20, 2).exp()
        raw = mean if deterministic else mean + std * torch.randn_like(mean)
        squash = 2 * (math.log(2) - raw - F.softplus(-2 * raw))
        log_prob = (torch.distributions.Normal(mean, std).log_prob(raw) - squash).sum(-1)
        return torch.tanh(raw), log_prob


class Critic(nn.Module):
    def __init__(self, obs_size, action_size):
        super().__init__()
        self.nets = nn.ModuleList(mlp(obs_size + action_size, QUANTILES, CRITIC_WIDTH) for _ in range(2))

    def forward(self, obs, action):
        inputs = torch.cat((obs, action), -1)
        return torch.stack([net(inputs) for net in self.nets])


class Replay:
    def __init__(self, capacity, envs, obs_size, action_size, device):
        self.capacity, self.envs, self.device, self.head, self.size = capacity, envs, device, 0, 0
        fields = dict(obs=((obs_size,), torch.float16), action=((action_size,), torch.float32),
                      reward=((), torch.float32), terminal=((), torch.float32), ended=((), torch.float32),
                      next_obs=((obs_size,), torch.float16))
        for name, (shape, dtype) in fields.items():
            setattr(self, name, torch.zeros(capacity, envs, *shape, dtype=dtype, device=device))

    def add(self, **values):
        for name, value in values.items():
            store = getattr(self, name)
            store[self.head] = torch.as_tensor(value, device=self.device).to(store.dtype)
        self.head = (self.head + 1) % self.capacity
        self.size = min(self.size + 1, self.capacity)

    def sample(self, batch, n, gamma):
        start = (self.head - self.size) % self.capacity
        t = (start + torch.randint(self.size - n + 1, (batch,), device=self.device)) % self.capacity
        e = torch.randint(self.envs, (batch,), device=self.device)
        offsets = torch.arange(n, device=self.device)[:, None]
        steps = (t + offsets) % self.capacity
        ended = self.ended[steps, e]
        alive = torch.cumprod(torch.cat((torch.ones_like(ended[:1]), 1 - ended[:-1])), 0)
        returns = (alive * gamma**offsets * self.reward[steps, e]).sum(0)
        length = alive.sum(0)
        last = (t + length.long() - 1) % self.capacity
        bootstrap = gamma**length * (1 - self.terminal[last, e])
        return self.obs[t, e].float(), self.action[t, e], returns, self.next_obs[last, e].float(), bootstrap


def quantile_huber(current, target):
    taus = (torch.arange(QUANTILES, device=current.device) + 0.5) / QUANTILES
    diff = target[None, :, None, :] - current[..., None]
    weight = (taus[:, None] - (diff.detach() < 0).float()).abs()
    return (weight * F.huber_loss(diff, torch.zeros_like(diff), reduction="none")).mean((-2, -1)).mean(-1).sum()


def update(actor, critic, target, log_alpha, optimizers, batch):
    obs, action, returns, next_obs, bootstrap = batch
    actor_optimizer, critic_optimizer, alpha_optimizer = optimizers
    alpha = log_alpha.exp().detach()
    with torch.no_grad():
        next_action, next_log_prob = actor(next_obs)
        quantiles = target(next_obs, next_action)
        pick = quantiles.mean(-1).argmin(0)
        chosen = quantiles.gather(0, pick[None, :, None].expand(1, -1, QUANTILES))[0]
        goal = returns[:, None] + bootstrap[:, None] * (chosen - alpha * next_log_prob[:, None])
    critic_loss = quantile_huber(critic(obs, action), goal)
    critic_optimizer.zero_grad(set_to_none=True)
    critic_loss.backward()
    nn.utils.clip_grad_norm_(critic.parameters(), CRITIC_GRAD_NORM)
    critic_optimizer.step()
    critic.requires_grad_(False)
    new_action, log_prob = actor(obs)
    actor_loss = (alpha * log_prob - critic(obs, new_action).mean(-1).min(0).values).mean()
    actor_optimizer.zero_grad(set_to_none=True)
    actor_loss.backward()
    actor_optimizer.step()
    critic.requires_grad_(True)
    alpha_loss = -(log_alpha * (log_prob.detach() + TARGET_ENTROPY)).mean()
    alpha_optimizer.zero_grad(set_to_none=True)
    alpha_loss.backward()
    alpha_optimizer.step()
    with torch.no_grad():
        torch._foreach_lerp_(list(target.parameters()), list(critic.parameters()), TAU)
    return torch.stack((critic_loss.detach(), actor_loss.detach(), -log_prob.mean().detach(), alpha))


RANDOM_SPAWN_STEPS = 10_000_000


def train(build_env, threads, envs_per_thread, features):
    import wandb
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    torch.backends.cuda.matmul.allow_tf32 = True
    count = threads * envs_per_thread
    env = build_env(count, threads, 123)
    obs = env.reset()
    obs_size, action_size = obs.shape[1], 2
    stats = WelfordRunningStat(shape=obs_size)
    stats.increment(obs, count)
    actor, critic = Actor(obs_size, action_size).to(device), Critic(obs_size, action_size).to(device)
    target = Critic(obs_size, action_size).to(device)
    target.load_state_dict(critic.state_dict())
    target.requires_grad_(False)
    log_alpha = torch.tensor(math.log(ALPHA), device=device, requires_grad=True)
    optimizers = (torch.optim.Adam(actor.parameters(), lr=POLICY_LR), torch.optim.Adam(critic.parameters(), lr=CRITIC_LR),
                  torch.optim.Adam([log_alpha], lr=ALPHA_LR))
    replay = Replay(CAPACITY, count, obs_size, action_size, device)
    run = wandb.init(project="roarsim", name=f"qr-sac-{features}", config=dict(
        algorithm="qr-sac", features=features, quantiles=QUANTILES, n_step=N_STEP, gamma=GAMMA, tau=TAU, alpha=ALPHA, alpha_lr=ALPHA_LR, target_entropy=TARGET_ENTROPY, batch=BATCH,
        critic_width=CRITIC_WIDTH, policy_width=POLICY_WIDTH, depth=DEPTH, dropout=DROPOUT, critic_lr=CRITIC_LR, policy_lr=POLICY_LR,
        critic_grad_norm=CRITIC_GRAD_NORM, training_start=TRAINING_START, capacity=CAPACITY * count, envs=count,
        random_spawn_steps=RANDOM_SPAWN_STEPS))
    executor = ThreadPoolExecutor(1)
    episode_rewards = np.zeros(count)
    totals = dict(completed=0, completion_time_sum=0.0, ended=0, speed_sum=0.0, speed_samples=0, reward_sum=0.0, braking=0, brake_sum=0.0, actions=0)
    losses, start, step = [], time.perf_counter(), 0
    while True:
        mean = torch.as_tensor(stats.mean, dtype=torch.float32, device=device)
        std = torch.as_tensor(stats.std, dtype=torch.float32, device=device)
        normalize = lambda value: ((value - mean) / std).clamp(-5, 5)
        with torch.no_grad():
            actor.eval()
            action = actor(normalize(torch.as_tensor(obs, device=device)))[0].cpu().numpy()
            actor.train()
        competition_spawn = (step + 1) * count >= RANDOM_SPAWN_STEPS
        if competition_spawn and step * count < RANDOM_SPAWN_STEPS:
            print(f"Switching respawns to competition waypoint 0 at {(step + 1) * count:,} env steps", flush=True)
        future = executor.submit(env.step, slice(None), action, training=True, competition_spawn=competition_spawn)
        if replay.size * count >= TRAINING_START:
            obs_batch, action_batch, returns, next_batch, bootstrap = replay.sample(BATCH, N_STEP, GAMMA)
            losses.append(update(actor, critic, target, log_alpha, optimizers,
                                 (normalize(obs_batch), action_batch, returns, normalize(next_batch), bootstrap)))
        next_obs, reward, done, truncated, info = future.result()
        bootstrap_obs = next_obs.copy()
        bootstrap_obs[truncated & ~info.crashed] = info.timeout_obs
        ended = done | truncated
        replay.add(obs=obs, action=action, reward=reward, terminal=done | info.crashed, ended=ended,
                   next_obs=bootstrap_obs)
        sample = next_obs[step % 7::7]
        stats.increment(sample, len(sample))
        episode_rewards += reward
        totals["completed"] += int(info.completed.sum())
        totals["completion_time_sum"] += float(info.completion_times_seconds.sum())
        totals["ended"] += int(ended.sum())
        totals["speed_sum"] += float(info.speed_sum)
        totals["speed_samples"] += info.speed_samples
        totals["reward_sum"] += float(episode_rewards[ended].sum())
        brake = np.maximum(-action[:, 1], 0)
        totals["braking"] += int((brake > 0).sum())
        totals["brake_sum"] += float(brake.sum())
        totals["actions"] += len(brake)
        episode_rewards[ended] = 0
        obs = next_obs
        step += 1
        if step % LOG_EVERY == 0:
            elapsed = time.perf_counter() - start
            metrics = {"stats/average_speed_kmh": totals["speed_sum"] * 3.6 / totals["speed_samples"],
                       "stats/brake_rate": totals["braking"] / totals["actions"],
                       "stats/average_brake": totals["brake_sum"] / totals["actions"],
                       "Overall Steps per Second": LOG_EVERY * count / elapsed,
                       "Cumulative Timesteps": step * count}
            if totals["ended"]:
                metrics["stats/completion_rate"] = totals["completed"] / totals["ended"]
                metrics["Policy Reward"] = totals["reward_sum"] / totals["ended"]
            if totals["completed"]:
                metrics["stats/average_three_lap_time_seconds"] = totals["completion_time_sum"] / totals["completed"]
            if losses:
                critic_loss, actor_loss, entropy, alpha = torch.stack(losses).mean(0).tolist()
                metrics.update({"Critic Loss": critic_loss, "Actor Loss": actor_loss, "Policy Entropy": entropy,
                                "Alpha": alpha})
                torch.save(dict(actor=actor.state_dict(), critic=critic.state_dict(), target=target.state_dict(), log_alpha=log_alpha,
                                obs_mean=stats.mean, obs_std=stats.std), "sac.pt")
            run.log(metrics, step=step * count)
            print(metrics, flush=True)
            totals = dict.fromkeys(totals, 0)
            losses, start = [], time.perf_counter()
