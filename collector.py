import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import torch
from rlgym_ppo.learner import Learner
from rlgym_ppo.ppo import ExperienceBuffer
from rlgym_ppo.util import WelfordRunningStat, torch_functions

from monza_env.action_parser import SteeringBlend


def gpu_buffer(max_size, seed, device):
    return ExperienceBuffer(max_size, seed=seed, device="cuda:0" if torch.cuda.is_available() else device)


class TrainingMetrics:
    @staticmethod
    def collect_metrics(_state):
        return ()

    @staticmethod
    def report_metrics(metrics, wandb_run, _cumulative_timesteps):
        if wandb_run is not None:
            wandb_run.log(metrics, commit=False)


class VectorLearner(Learner):
    after_checkpoint = None

    def save(self, cumulative_timesteps):
        super().save(cumulative_timesteps)
        if self.after_checkpoint is not None:
            self.after_checkpoint(self, cumulative_timesteps)

    @torch.no_grad()
    def add_new_experience(self, experience):
        states, actions, log_probs, rewards, next_states, dones, truncations = experience
        ends = np.flatnonzero(truncations)
        if not len(ends) or ends[-1] != len(states) - 1:
            ends = np.append(ends, len(states) - 1)
        inputs = np.concatenate((states, next_states[ends]))
        values = self.ppo_learner.value_net(inputs).cpu().flatten().tolist()
        torch.cuda.empty_cache()
        return_std = self.return_stats.std[0] if self.standardize_returns else None
        targets, advantages, returns = [], [], []
        start = 0
        for end, next_value in zip(ends, values[len(states):]):
            span = slice(start, end + 1)
            target, advantage, raw_returns = torch_functions.compute_gae(
                rewards[span], dones[span], truncations[span], values[span] + [next_value],
                gamma=self.gae_gamma, lmbda=self.gae_lambda, return_std=return_std,
            )
            targets.append(target)
            advantages.append(advantage)
            returns.extend(raw_returns)
            start = end + 1
        if self.standardize_returns:
            count = min(self.max_returns_per_stats_increment, len(returns))
            self.return_stats.increment(returns[:count], count)
        self.experience_buffer.submit_experience(*experience, torch.cat(targets), torch.cat(advantages))


class VectorAgent:
    def __init__(self, policy, min_inference_size=8, seed=123, standardize_obs=True, steps_per_obs_stats_increment=5,
                 *, envs_per_thread=8, action_table=None, random_spawn_steps=None, steering_blend=False):
        self.policy, self.seed, self.standardize_obs = policy, seed, standardize_obs
        self.envs_per_thread, self.action_table = envs_per_thread, action_table
        if steering_blend and action_table is None:
            raise ValueError("Steering blend requires a discrete action table")
        self.steering_blend = SteeringBlend(action_table) if steering_blend else None
        self.random_spawn_steps = random_spawn_steps
        self.stats_stride = steps_per_obs_stats_increment + 2
        self.cumulative_timesteps, self.average_reward, self.obs_stats = 0, None, None
        self.envs, self.executor = [], None

    def init_processes(self, n_processes, build_env_fn, collect_metrics_fn=None, spawn_delay=None, render=False,
                       render_delay=None, shm_buffer_size=None):
        workers = [n_processes // 2, n_processes - n_processes // 2] if n_processes > 1 else [n_processes]
        self.groups = []
        count = 0
        try:
            for threads in workers:
                size = threads * self.envs_per_thread
                self.envs.append(build_env_fn(size, threads, self.seed + count))
                self.groups.append(slice(count, count + size))
                count += size
            observations = np.concatenate([
                env.reset(competition_spawn=self.random_spawn_steps is None) for env in self.envs
            ])
            self.executor = ThreadPoolExecutor(max_workers=len(workers))
        except BaseException:
            self.cleanup()
            raise
        obs_size = observations.shape[1]
        if self.standardize_obs:
            self.obs_stats = WelfordRunningStat(shape=obs_size)
            self.obs_stats.increment(observations, count)
        self.episode_rewards = np.zeros(count)
        self.current = self.normalize(observations)
        return (obs_size, 2, 2) if self.action_table is None else (obs_size, len(self.action_table), 0)

    def normalize(self, observations):
        if not self.standardize_obs:
            return observations
        return np.clip((observations - self.obs_stats.mean) / self.obs_stats.std, -5, 5).astype(np.float32)

    def record_episodes(self, rewards, ended):
        for episode_reward in rewards[ended]:
            self.average_reward = episode_reward if self.average_reward is None else self.average_reward * 0.9 + episode_reward * 0.1
        rewards[ended] = 0

    @torch.no_grad()
    def collect_timesteps(self, n):
        start = time.perf_counter()
        count = len(self.current)
        steps = -(-n // count)
        states = np.empty((steps, *self.current.shape), np.float32)
        next_states = np.empty_like(states)
        table = self.action_table
        actions = np.empty((steps, count, 2), np.float32) if table is None else np.empty((steps, count), np.int64)
        log_probs, rewards, dones, truncations = (np.empty((steps, count), np.float32) for _ in range(4))
        completed_episodes = ended_episodes = speed_samples = 0
        speed_sum = completion_time_sum = 0.0
        best_completion_time = np.inf

        def act(i, span, step):
            observations = self.current[span]
            if self.steering_blend is None:
                action, log_prob = self.policy.get_action(observations)
                action, log_prob = action.numpy(), log_prob.numpy()
                controls = action if table is None else table[action]
            else:
                probabilities = self.policy.get_output(observations)
                sampling_weights = probabilities.clamp(min=1e-11, max=1)
                sampled = torch.multinomial(sampling_weights, 1, True)
                log_prob = sampling_weights.gather(-1, sampled).log().flatten().cpu().numpy()
                action = sampled.flatten().cpu().numpy()
                controls = self.steering_blend(probabilities.cpu().numpy(), action)
            states[step, span], actions[step, span], log_probs[step, span] = observations, action, log_prob
            batch_end = self.cumulative_timesteps + step * count + span.stop
            competition_spawn = self.random_spawn_steps is None or batch_end >= self.random_spawn_steps
            return self.executor.submit(self.envs[i].step, slice(None), controls, training=True,
                                        competition_spawn=competition_spawn)

        def receive(span, future, step):
            nonlocal completed_episodes, ended_episodes, speed_sum, speed_samples, completion_time_sum
            nonlocal best_completion_time
            observations, reward, done, truncated, info = future.result()
            if self.standardize_obs:
                sample = observations[(step - span.start) % self.stats_stride::self.stats_stride]
                if len(sample):
                    self.obs_stats.increment(sample, len(sample))
            rewards[step, span], dones[step, span], truncations[step, span] = reward, done | info.crashed, truncated
            self.current[span] = next_states[step, span] = self.normalize(observations)
            if len(info.timeout_obs):
                next_states[step, span][truncated & ~info.crashed] = self.normalize(info.timeout_obs)
            ended = done | truncated
            completed_episodes += int(info.completed.sum())
            completion_time_sum += float(info.completion_times_seconds.sum())
            best_completion_time = min(best_completion_time, info.completion_times_seconds.min(initial=np.inf))
            ended_episodes += int(ended.sum())
            speed_sum += info.speed_sum
            speed_samples += info.speed_samples
            self.episode_rewards[span] += rewards[step, span]
            self.record_episodes(self.episode_rewards[span], ended)

        pending = [act(i, span, 0) for i, span in enumerate(self.groups)]
        for step in range(steps):
            for i, span in enumerate(self.groups):
                receive(span, pending[i], step)
                if step + 1 < steps:
                    pending[i] = act(i, span, step + 1)
        truncations[-1] = np.where(dones[-1] == 0, 1, truncations[-1])
        flat = lambda array: array.swapaxes(0, 1).reshape(steps * count, *array.shape[2:])
        self.cumulative_timesteps += steps * count
        experience = tuple(map(flat, (states, actions, log_probs, rewards, next_states, dones, truncations)))
        metrics = {"stats/average_speed_kmh": float(speed_sum) * 3.6 / speed_samples}
        if ended_episodes:
            metrics["stats/completion_rate"] = completed_episodes / ended_episodes
        if completed_episodes:
            metrics["stats/average_three_lap_time_seconds"] = completion_time_sum / completed_episodes
            metrics["stats/rollout_best_three_lap_time_seconds"] = float(best_completion_time)
        return experience, metrics, steps * count, time.perf_counter() - start

    def cleanup(self):
        if self.executor is not None:
            self.executor.shutdown(cancel_futures=True)
            self.executor = None
        for env in self.envs:
            env.close()
        self.envs.clear()
