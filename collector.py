import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import torch
from rlgym_ppo.ppo import ExperienceBuffer
from rlgym_ppo.util import WelfordRunningStat


def gpu_buffer(max_size, seed, device):
    return ExperienceBuffer(max_size, seed=seed, device="cuda:0" if torch.cuda.is_available() else device)


class VectorAgent:
    envs_per_thread = 8

    def __init__(self, policy, min_inference_size=8, seed=123, standardize_obs=True, steps_per_obs_stats_increment=5):
        self.policy, self.seed, self.standardize_obs = policy, seed, standardize_obs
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
            observations = np.concatenate([env.reset() for env in self.envs])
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
        return obs_size, 2, 2

    def normalize(self, observations):
        if not self.standardize_obs:
            return observations
        return np.clip((observations - self.obs_stats.mean[0]) / self.obs_stats.std[0], -5, 5).astype(np.float32)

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
        actions = np.empty((steps, count, 2), np.float32)
        log_probs, rewards, dones, truncations = (np.empty((steps, count), np.float32) for _ in range(4))

        def act(i, span, step):
            action, log_prob = self.policy.get_action(self.current[span])
            states[step, span], actions[step, span], log_probs[step, span] = self.current[span], action.numpy(), log_prob.numpy()
            return self.executor.submit(self.envs[i].step, slice(None), actions[step, span])

        def receive(span, future, step):
            observations, reward, done, truncated = future.result()
            if self.standardize_obs:
                sample = observations[(step - span.start) % self.stats_stride::self.stats_stride]
                if len(sample):
                    self.obs_stats.increment(sample, len(sample))
            rewards[step, span], dones[step, span], truncations[step, span] = reward, done, truncated
            self.current[span] = next_states[step, span] = self.normalize(observations)
            self.episode_rewards[span] += rewards[step, span]
            self.record_episodes(self.episode_rewards[span], done | truncated)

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
        return experience, [], steps * count, time.perf_counter() - start

    def cleanup(self):
        if self.executor is not None:
            self.executor.shutdown(cancel_futures=True)
            self.executor = None
        for env in self.envs:
            env.close()
        self.envs.clear()
