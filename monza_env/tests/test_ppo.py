import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import gym
import numpy as np

from monza_env.batch import BatchMonzaEnv
from monza_env.env import MonzaEnv
from train import PPOEnv, main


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
        self.assertEqual(agent.envs_per_thread, 4)
        learner.assert_called_once_with(BatchMonzaEnv, n_proc=3, metrics_logger=None, log_to_wandb=True, wandb_project_name="roarsim",
                                        timestep_limit=10**18)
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

    def test_batch_matches_scalar_ppo(self):
        count, seed = 4, 123
        rng = np.random.default_rng(seed)
        for steps, options in ((1000, {}), (30, {'max_steps': 5}), (30, {'stuck_steps': 3, 'stuck_speed': 100}),
                               (30, {'collision_threshold': 0, 'start_speed': 30})):
            with self.subTest(options=options):
                scalar = [PPOEnv(MonzaEnv(random_start=True, **options)) for _ in range(count)]
                batch = BatchMonzaEnv(count, 2, seed, env=MonzaEnv(**options))
                try:
                    for i, env in enumerate(scalar):
                        env.action_space.seed(seed + i)
                    np.testing.assert_array_equal(batch.reset(), [env.reset() for env in scalar])
                    spans = (slice(0, count),) if not options else (slice(0, 1), slice(1, count))
                    for _ in range(steps):
                        for span in spans:
                            actions = rng.uniform(-1.2, 1.2, (len(scalar[span]), 2)).astype(np.float32)
                            expected = [env.step(action) for env, action in zip(scalar[span], actions)]
                            obs, rewards, dones, truncations = batch.step(span, actions)
                            reset_obs = [env.reset() if done or truncated else state
                                         for env, (state, _, done, truncated, _) in zip(scalar[span], expected)]
                            np.testing.assert_array_equal(obs, reset_obs)
                            np.testing.assert_array_equal(rewards.astype(np.float32),
                                                          np.array([result[1] for result in expected], dtype=np.float32))
                            np.testing.assert_array_equal(dones, [result[2] for result in expected])
                            np.testing.assert_array_equal(truncations, [result[3] for result in expected])
                finally:
                    batch.close()
                    for env in scalar:
                        env.close()

    def test_collector_preserves_trajectories_and_log_probs(self):
        try:
            from collector import VectorAgent
            import torch
        except ModuleNotFoundError as error:
            if error.name not in {"torch", "rlgym_ppo"}:
                raise
            self.skipTest("training dependencies are not installed")

        class Policy:
            def get_action(self, observations):
                log_probs = torch.tensor(observations[:, 0])
                return torch.stack((log_probs.tanh(), torch.ones_like(log_probs)), dim=1), log_probs

        for standardize in (False, True):
            with self.subTest(standardize=standardize):
                agent = VectorAgent(Policy(), standardize_obs=standardize)
                agent.envs_per_thread = 2
                agent.init_processes(2, BatchMonzaEnv)
                try:
                    previous = None
                    for _ in range(2):
                        (states, _, log_probs, _, next_states, dones, truncations), _, count, _ = agent.collect_timesteps(81)
                        self.assertEqual(count, 84)
                        np.testing.assert_array_equal(log_probs, states[:, 0])
                        states, next_states = (array.reshape(4, 21, -1) for array in (states, next_states))
                        np.testing.assert_array_equal(states[:, 1:], next_states[:, :-1])
                        np.testing.assert_array_equal((dones + truncations).reshape(4, 21)[:, -1], 1)
                        if previous is not None:
                            np.testing.assert_array_equal(states[:, 0], previous)
                        previous = next_states[:, -1].copy()
                finally:
                    agent.cleanup()


if __name__ == '__main__':
    unittest.main()
