import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import gym
import numpy as np

from monza_env.obs_builder import build_observation
from train import PPOEnv, build_env, main


class FakeEnv:
    action_space = type('Space', (), {'low': np.array([-1, 0, 0, 0, 0], dtype=np.float32), 'high': np.ones(5, dtype=np.float32), 'shape': (5,)})()
    observation_space = type('Space', (), {'shape': (18,)})()

    def __init__(self, **kwargs):
        self.seeds = []
        self.action = None
        self.closed = False
        self.actions = []
        self.end_at = 1

    def reset(self, seed=None):
        self.seeds.append(seed)
        return np.zeros(18, dtype=np.float32), {}

    def step(self, action, observe=True):
        self.action = action
        self.actions.append(action.copy())
        return np.ones(18, dtype=np.float32), 1.0, False, len(self.actions) == self.end_at, {}

    def close(self):
        self.closed = True


class PPOEnvTests(unittest.TestCase):
    def test_adapter(self):
        with patch('train.MonzaEnv', FakeEnv):
            env = PPOEnv()
            self.assertIs(type(env.action_space), gym.spaces.Box)
            env.action_space.seed(123)
            self.assertEqual(env.reset().shape, (18,))
            env.reset()
            self.assertIsInstance(env.env.seeds[0], int)
            self.assertIsNone(env.env.seeds[1])
            self.assertEqual(env.step(np.array([[-1, -0.5]], dtype=np.float32))[3], True)
            np.testing.assert_array_equal(env.env.action, [-1, 0, 0.5, 0, 0])
            env.step(np.array([[0.25, 0.75]], dtype=np.float32))
            np.testing.assert_array_equal(env.env.action, [0.25, 0.75, 0, 0, 0])
            env.close()
            self.assertTrue(env.env.closed)

    def test_training_enables_wandb(self):
        learner = Mock()
        module = SimpleNamespace(Learner=learner, BatchedAgentManager=None, ExperienceBuffer=None)
        agent, buffer = type("VectorAgent", (), {}), Mock()
        modules = {"rlgym_ppo": SimpleNamespace(learner=module), "rlgym_ppo.learner": module,
                   "collector": SimpleNamespace(VectorAgent=agent, gpu_buffer=buffer)}
        with patch.dict(sys.modules, modules), patch.object(sys, "argv", ["train.py", "--processes", "3", "--envs-per-process", "4"]):
            main()
        self.assertIs(module.BatchedAgentManager, agent)
        self.assertIs(module.ExperienceBuffer, buffer)
        self.assertEqual(agent.envs_per_process, 4)
        learner.assert_called_once_with(build_env, n_proc=3, metrics_logger=None, log_to_wandb=True, wandb_project_name="roarsim")
        learner.return_value.learn.assert_called_once_with()

    def test_action_repeat_and_reward(self):
        fake = FakeEnv()
        fake.end_at = 2
        env = PPOEnv(fake)
        _, reward, terminated, truncated, _ = env.step([0.5, -0.25])
        self.assertEqual(reward, 2)
        self.assertFalse(terminated)
        self.assertTrue(truncated)
        self.assertEqual(len(fake.actions), 2)
        np.testing.assert_array_equal(fake.actions[0], fake.actions[1])
        np.testing.assert_array_equal(fake.actions[0], [0.5, 0, 0.25, 0, 0])

    def test_stops_after_first_step(self):
        fake = FakeEnv()
        env = PPOEnv(fake)
        _, reward, _, truncated, _ = env.step([0, 0])
        self.assertEqual(reward, 1)
        self.assertTrue(truncated)
        self.assertEqual(len(fake.actions), 1)


if __name__ == '__main__':
    unittest.main()
