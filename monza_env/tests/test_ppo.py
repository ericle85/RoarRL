import unittest
from unittest.mock import patch

import gym
import numpy as np

from monza_env.obs_builder import build_observation
from train import PPOEnv


class FakeEnv:
    action_space = type('Space', (), {'low': np.array([-1, 0, 0, 0, 0], dtype=np.float32), 'high': np.ones(5, dtype=np.float32), 'shape': (5,)})()
    observation_space = type('Space', (), {'shape': (18,)})()

    def __init__(self, **kwargs):
        self.seeds = []
        self.action = None
        self.closed = False

    def reset(self, seed=None):
        self.seeds.append(seed)
        return np.zeros(18, dtype=np.float32), {}

    def step(self, action):
        self.action = action
        return np.ones(18, dtype=np.float32), 1.0, False, True, {}

    def close(self):
        self.closed = True


class PPOEnvTests(unittest.TestCase):
    def test_observation_excludes_impulse(self):
        env = type('Env', (), {'sim': type('Sim', (), {'state': tuple(range(21))})()})()
        observation = build_observation(env, None)
        np.testing.assert_array_equal(observation, [*range(9), *range(12, 21)])
        self.assertEqual(observation.dtype, np.float32)

    def test_adapter(self):
        with patch('train.MonzaEnv', FakeEnv):
            env = PPOEnv()
            self.assertIs(type(env.action_space), gym.spaces.Box)
            env.action_space.seed(123)
            self.assertEqual(env.reset().shape, (18,))
            env.reset()
            self.assertIsInstance(env.env.seeds[0], int)
            self.assertIsNone(env.env.seeds[1])
            self.assertEqual(env.step(np.array([[-1, -1, 1, -1, 1]], dtype=np.float32))[3], True)
            np.testing.assert_array_equal(env.env.action, [-1, 0, 1, 0, 1])
            env.close()
            self.assertTrue(env.env.closed)


if __name__ == '__main__':
    unittest.main()
