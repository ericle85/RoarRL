import argparse

import gym
import numpy as np

from monza_env import MonzaEnv


class PPOEnv:
    def __init__(self):
        self.env = MonzaEnv(random_start=True)
        self.action_space = gym.spaces.Box(-1.0, 1.0, self.env.action_space.shape, dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, self.env.observation_space.shape, dtype=np.float32)
        self.seeded = False

    def reset(self):
        seed = None if self.seeded else int(self.action_space.np_random.integers(2**32))
        self.seeded = True
        return self.env.reset(seed=seed)[0]

    def step(self, actions):
        action = np.clip(np.asarray(actions).reshape(5), -1, 1)
        action[1:] = (action[1:] + 1) / 2
        return self.env.step(action)

    def close(self):
        self.env.close()


def build_env():
    return PPOEnv()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--processes', type=int, default=8)
    args = parser.parse_args()
    if args.processes < 1:
        parser.error('--processes must be positive')
    from rlgym_ppo import Learner
    Learner(build_env, n_proc=args.processes, min_inference_size=args.processes, metrics_logger=None).learn()


if __name__ == '__main__':
    main()
