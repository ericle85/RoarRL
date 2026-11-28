import multiprocessing as mp
import time

import numpy as np
import torch
from rlgym_ppo.util import WelfordRunningStat


def shared(ctx, shape):
    return ctx.RawArray("f", int(np.prod(shape))), shape


def view(buffer):
    return np.frombuffer(buffer[0], dtype=np.float32).reshape(buffer[1])


def worker(conn, build_env, seeds, start, buffers):
    observations, actions, rewards, dones, truncations = map(view, buffers)
    envs = [build_env() for _ in seeds]
    for env, seed in zip(envs, seeds):
        env.action_space.seed(seed)
    for index, env in enumerate(envs, start):
        observations[index] = env.reset()
    conn.send(None)
    while conn.recv():
        for index, env in enumerate(envs, start):
            observation, reward, done, truncated, _ = env.step(actions[index])
            observations[index] = env.reset() if done or truncated else observation
            rewards[index], dones[index], truncations[index] = reward, done, truncated
        conn.send(None)
    for env in envs:
        env.close()


class VectorAgent:
    envs_per_process = 8

    def __init__(self, policy, min_inference_size=8, seed=123, standardize_obs=True, steps_per_obs_stats_increment=5):
        self.policy, self.seed, self.standardize_obs = policy, seed, standardize_obs
        self.stats_stride = steps_per_obs_stats_increment + 2
        self.cumulative_timesteps, self.average_reward, self.obs_stats = 0, None, None
        self.processes, self.conns = [], []

    def init_processes(self, n_processes, build_env_fn, collect_metrics_fn=None, spawn_delay=None, render=False,
                       render_delay=None, shm_buffer_size=None):
        ctx = mp.get_context("spawn")
        probe = build_env_fn()
        obs_size, act_size = probe.observation_space.shape[0], int(np.prod(probe.action_space.shape))
        probe.close()
        count = n_processes * self.envs_per_process
        buffers = [shared(ctx, shape) for shape in ((count, obs_size), (count, act_size), (count,), (count,), (count,))]
        self.observations, self.actions, self.rewards, self.dones, self.truncations = map(view, buffers)
        for process_index in range(n_processes):
            start = process_index * self.envs_per_process
            parent, child = ctx.Pipe()
            seeds = [self.seed + start + offset for offset in range(self.envs_per_process)]
            process = ctx.Process(target=worker, args=(child, build_env_fn, seeds, start, buffers), daemon=True)
            process.start()
            self.processes.append(process)
            self.conns.append(parent)
        for conn in self.conns:
            conn.recv()
        if self.standardize_obs:
            self.obs_stats = WelfordRunningStat(shape=obs_size)
            self.obs_stats.increment(self.observations, count)
        self.episode_rewards = np.zeros(count)
        self.current = self.normalize(self.observations.copy())
        return obs_size, act_size, 2

    def normalize(self, observations):
        if not self.standardize_obs:
            return observations
        return np.clip((observations - self.obs_stats.mean[0]) / self.obs_stats.std[0], -5, 5).astype(np.float32)

    def record_episodes(self, ended):
        for episode_reward in self.episode_rewards[ended]:
            self.average_reward = episode_reward if self.average_reward is None else self.average_reward * 0.9 + episode_reward * 0.1
        self.episode_rewards[ended] = 0

    @torch.no_grad()
    def collect_timesteps(self, n):
        start = time.perf_counter()
        count = len(self.observations)
        steps = -(-n // count)
        states = np.empty((steps, *self.observations.shape), np.float32)
        next_states = np.empty_like(states)
        actions = np.empty((steps, *self.actions.shape), np.float32)
        log_probs, rewards, dones, truncations = (np.empty((steps, count), np.float32) for _ in range(4))
        for step in range(steps):
            action, log_prob = self.policy.get_action(self.current)
            self.actions[:] = action.numpy()
            for conn in self.conns:
                conn.send(True)
            for conn in self.conns:
                conn.recv()
            if self.standardize_obs:
                sample = self.observations[step % self.stats_stride::self.stats_stride]
                self.obs_stats.increment(sample, len(sample))
            states[step], actions[step], log_probs[step] = self.current, self.actions, log_prob.numpy()
            rewards[step], dones[step], truncations[step] = self.rewards, self.dones, self.truncations
            self.current = next_states[step] = self.normalize(self.observations)
            self.episode_rewards += self.rewards
            self.record_episodes((self.dones + self.truncations) > 0)
        truncations[-1] = np.where(dones[-1] == 0, 1, truncations[-1])
        flat = lambda array: array.swapaxes(0, 1).reshape(steps * count, *array.shape[2:])
        self.cumulative_timesteps += steps * count
        experience = tuple(map(flat, (states, actions, log_probs, rewards, next_states, dones, truncations)))
        return experience, [], steps * count, time.perf_counter() - start

    def cleanup(self):
        for conn in self.conns:
            conn.send(False)
        for process in self.processes:
            process.join(timeout=5)
            if process.is_alive():
                process.terminate()
