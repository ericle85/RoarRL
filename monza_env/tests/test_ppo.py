import sys
import unittest
from types import SimpleNamespace
from unittest.mock import ANY, Mock, patch

import gym
import numpy as np

from monza_env.batch import PRESTART_FRAMES, BatchMonzaEnv, TrainingStep
from monza_env.env import MonzaEnv
from train import PPO_ACTIONS, PPOEnv, main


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
    def test_ppo_launch_only_at_competition_spawns(self):
        env = BatchMonzaEnv(2, 1, 123, race_launch=True)
        self.addCleanup(env.close)
        calls = []
        step = env.sim.step_batch

        def record(indices, controls):
            calls.append((indices.copy(), controls.copy()))
            return step(indices, controls)

        with patch.object(env.sim, "step_batch", side_effect=record):
            env.reset(competition_spawn=False)
            self.assertEqual(calls, [])
            for _ in range(2):
                calls.clear()
                obs = env.reset(np.array([1]), competition_spawn=True)
                self.assertTrue(np.isfinite(obs).all())
                np.testing.assert_array_equal(env.steps, [0, 2])
                commands = [[0, 1, 0, 0, 1]] * PRESTART_FRAMES + [[0, 1, 0, 1, 0], [0, 1, 0, 0, 0]]
                np.testing.assert_array_equal([control[0] for _, control in calls], commands)
                np.testing.assert_array_equal([indices for indices, _ in calls], [[1]] * len(commands))
            calls.clear()
            env.step(slice(None), np.array([[0.5, -2], [0, -0.5]], dtype=np.float32))
            np.testing.assert_array_equal(calls[0][1], [[0.5, 1, 1, 1, 0], [0, 0, 0.5, 0, 0]])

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
        for flags, table, checkpoints in (
            ([], None, None),
            (["--discrete-ppo", "--steering-blend", "--random-spawn-steps", "10000000"],
             PPO_ACTIONS, "data/checkpoints/roarsim-discrete-ppo"),
        ):
            with self.subTest(flags=flags):
                learner = Mock()
                module = SimpleNamespace(Learner=learner, BatchedAgentManager=None, ExperienceBuffer=None)
                agent, buffer, metrics = Mock(), Mock(), Mock()
                modules = {"rlgym_ppo": SimpleNamespace(learner=module), "rlgym_ppo.learner": module,
                           "collector": SimpleNamespace(TrainingMetrics=metrics, VectorAgent=agent, VectorLearner=learner,
                                                        gpu_buffer=buffer)}
                argv = ["train.py", "--processes", "3", "--envs-per-process", "4", *flags]
                with patch.dict(sys.modules, modules), patch.object(sys, "argv", argv):
                    main()
                manager = module.BatchedAgentManager
                self.assertIs(manager.func, agent)
                self.assertIs(module.ExperienceBuffer, buffer)
                self.assertEqual(manager.keywords["envs_per_thread"], 4)
                self.assertIs(manager.keywords["action_table"], table)
                self.assertEqual(manager.keywords["steering_blend"], bool(flags))
                self.assertEqual(manager.keywords["random_spawn_steps"], 10_000_000 if flags else None)
                learner.assert_called_once_with(ANY, n_proc=3, metrics_logger=metrics.return_value, log_to_wandb=True,
                                                wandb_project_name="roarsim", timestep_limit=10**18,
                                                checkpoints_save_folder=checkpoints,
                                                policy_layer_sizes=(512,) * 4, critic_layer_sizes=(1024,) * 4,
                                                policy_lr=1e-4, critic_lr=1e-4, ppo_epochs=3)
                build_env = learner.call_args.args[0]
                self.assertEqual((build_env.func, build_env.keywords),
                                 (BatchMonzaEnv, {"features": "sophy", "race_launch": True}))
                if flags:
                    self.assertEqual(learner.return_value.after_checkpoint.interval, 5_000_000)
                learner.return_value.learn.assert_called_once_with()

    def test_sac_feature_preset(self):
        for flags, features in (([], "sophy-tires"), (["--features", "sophy"], "sophy"),
                                (["--features", "fuchs"], "fuchs")):
            with self.subTest(flags=flags):
                train = Mock()
                with patch.dict(sys.modules, {"sac": SimpleNamespace(train=train)}), \
                        patch.object(sys, "argv", ["train.py", "--sac", *flags]):
                    main()
                train.assert_called_once_with(ANY, 16, 16, features)
                build_env = train.call_args.args[0]
                self.assertEqual((build_env.func, build_env.keywords), (BatchMonzaEnv, {"features": features}))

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
        for steps, options in ((1000, {}), (30, {'max_steps': 5}), (30, {'max_steps': 6}),
                               (30, {'stuck_steps': 3, 'stuck_speed': 100}),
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
                            result = batch.step(span, actions, training="max_steps" in options or "collision_threshold" in options)
                            obs, rewards, dones, truncations = result[:4]
                            reset_obs = [env.reset() if done or truncated else state
                                         for env, (state, _, done, truncated, _) in zip(scalar[span], expected)]
                            np.testing.assert_array_equal(obs, reset_obs)
                            crashed = ["collision" in info["termination"] for _, _, _, _, info in expected]
                            if len(result) == 5:
                                timeout_obs = [state for state, _, done, truncated, _ in expected if truncated and not done]
                                info = result[4]
                                np.testing.assert_array_equal(info.timeout_obs, np.asarray(timeout_obs).reshape(info.timeout_obs.shape))
                                np.testing.assert_array_equal(info.crashed, crashed)
                            np.testing.assert_array_equal(rewards.astype(np.float32),
                                                          np.array([result[1] for result in expected], dtype=np.float32))
                            np.testing.assert_array_equal(dones, [result[2] and not hit for result, hit in zip(expected, crashed)])
                            np.testing.assert_array_equal(truncations, [result[3] or hit for result, hit in zip(expected, crashed)])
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
                        np.testing.assert_array_equal(np.logical_or(dones, truncations).reshape(4, 21)[:, -1], True)
                        if previous is not None:
                            np.testing.assert_array_equal(states[:, 0], previous)
                        previous = next_states[:, -1].copy()
                finally:
                    agent.cleanup()

    def test_three_laps_require_forward_distance_from_spawn_and_clear_on_reset(self):
        batch = BatchMonzaEnv(1, 1, 123, env=MonzaEnv(collision_threshold=None))
        self.addCleanup(batch.close)
        batch.reset()
        length = batch.env.progress_arc[-1]
        batch.progress[0] = length - 1
        batch.lap_distance[0] = 3 * length - 2
        positions = iter([length - 2, 0, 1])

        def project(position, segments):
            if segments.ndim == 1:
                return actual_project(position, segments)
            return np.array([16]), np.array([0]), np.array([next(positions)]), np.zeros(1)

        actual_project = batch.project
        with patch.object(batch, "project", side_effect=project):
            _, _, done, truncated, info = batch.step(slice(None), [[0, 0]], training=True)
            self.assertFalse(done[0] or truncated[0] or info.completed[0])
            self.assertEqual(info.completion_times_seconds.size, 0)
            self.assertEqual(info.speed_samples, 2)
            _, _, done, truncated, info = batch.step(slice(None), [[0, 0]], training=True)
        self.assertTrue(truncated[0] and info.completed[0])
        self.assertFalse(done[0])
        self.assertEqual(len(info.timeout_obs), 1)
        self.assertEqual(info.speed_samples, 1)
        np.testing.assert_allclose(info.completion_times_seconds, [0.15])
        self.assertEqual(batch.steps[0], 0)
        self.assertEqual(batch.lap_distance[0], 0)

    def test_categorical_rollout_sends_lookup_controls_and_preserves_action_log_probs(self):
        try:
            from collector import VectorAgent
            from rlgym_ppo.ppo.discrete_policy import DiscreteFF
            import torch
        except ModuleNotFoundError as error:
            if error.name not in {"torch", "rlgym_ppo"}:
                raise
            self.skipTest("training dependencies are not installed")

        env = Mock()
        obs = np.arange(3, dtype=np.float32).reshape(3, 1)
        env.reset.return_value = obs
        no_ends = np.zeros(3, dtype=bool)
        env.step.return_value = (obs, np.ones(3), no_ends, no_ends,
                                 TrainingStep(np.empty((0, 1)), no_ends, no_ends, 30, 3, np.empty(0)))
        agent = VectorAgent(None, standardize_obs=False, envs_per_thread=3, action_table=PPO_ACTIONS, random_spawn_steps=9)
        self.addCleanup(agent.cleanup)
        obs_size, action_count, policy_type = agent.init_processes(1, lambda *_: env)
        env.reset.assert_called_once_with(competition_spawn=False)
        self.assertEqual((obs_size, action_count, policy_type), (1, 54, 0))
        grid = PPO_ACTIONS.reshape(9, 6, 2)
        np.testing.assert_allclose(grid[3:6, 3, 0], [-0.1, 0, 0.1])
        np.testing.assert_array_equal(grid[4, :, 1], [-2, -1, -0.5, 0, 0.5, 1])
        agent.policy = DiscreteFF(obs_size, action_count, (4,), "cpu")
        (states, actions, log_probs, *_), _, count, _ = agent.collect_timesteps(6)
        self.assertEqual(actions.shape, (count,))
        self.assertTrue(np.issubdtype(actions.dtype, np.integer))
        sent = np.stack([call.args[1] for call in env.step.call_args_list], axis=1)
        np.testing.assert_array_equal(sent.reshape(count, 2), PPO_ACTIONS[actions])
        with torch.no_grad():
            recomputed, _ = agent.policy.get_backprop_data(states, torch.as_tensor(actions[:, None]))
        np.testing.assert_allclose(recomputed.numpy().ravel(), log_probs, atol=1e-6)
        agent.collect_timesteps(6)
        self.assertEqual([call.kwargs["competition_spawn"] for call in env.step.call_args_list],
                         [False, False, True, True])

    def test_categorical_blend_changes_only_steering_controls(self):
        try:
            from collector import VectorAgent
            import torch
        except ModuleNotFoundError as error:
            if error.name not in {"torch", "rlgym_ppo"}:
                raise
            self.skipTest("training dependencies are not installed")

        table = np.array([[0, 1], [0.25, 1], [0.5, 1], [-0.25, 0]], dtype=np.float32)
        probabilities = torch.tensor([[0.2, 0.4, 0.3, 0.1], [0.1, 0.4, 0.2, 0.3]])
        policy = SimpleNamespace(get_output=lambda _: probabilities)
        env = Mock()
        obs = np.zeros((2, 1), dtype=np.float32)
        no_ends = np.zeros(2, dtype=bool)
        env.reset.return_value = obs
        env.step.return_value = (obs, np.ones(2), no_ends, no_ends,
                                 TrainingStep(np.empty((0, 1)), no_ends, no_ends, 20, 2, np.empty(0)))
        agent = VectorAgent(policy, standardize_obs=False, envs_per_thread=2, action_table=table, steering_blend=True)
        self.addCleanup(agent.cleanup)
        agent.init_processes(1, lambda *_: env)
        with patch.object(torch, "multinomial", return_value=torch.tensor([[0], [2]])):
            (_, actions, log_probs, *_), _, _, _ = agent.collect_timesteps(2)
        np.testing.assert_array_equal(actions, [0, 2])
        np.testing.assert_allclose(log_probs, np.log([0.2, 0.2]))
        np.testing.assert_allclose(env.step.call_args.args[1], [[0.25 * 0.4 / 0.6, 1], [0.2 / 0.6, 1]])

    def test_training_metrics_count_failures_and_mask_crash_bootstrap(self):
        try:
            from collector import TrainingMetrics, VectorAgent
            import torch
        except ModuleNotFoundError as error:
            if error.name not in {"torch", "rlgym_ppo"}:
                raise
            self.skipTest("training dependencies are not installed")

        env = Mock()
        env.reset.return_value = np.zeros((3, 1), dtype=np.float32)
        no_ends = np.zeros(3, dtype=bool)
        env.step.side_effect = [
            (env.reset.return_value, np.zeros(3), np.array([True, False, False]), np.array([False, True, True]),
             TrainingStep(np.array([[42]], dtype=np.float32), np.array([False, True, False]), np.array([False, False, True]), 30, 3, np.array([395.0]))),
            (env.reset.return_value, np.zeros(3), no_ends, np.array([True, False, False]),
             TrainingStep(np.array([[21]], dtype=np.float32), no_ends, np.array([True, False, False]), 150, 6, np.array([390.0]))),
        ]
        policy = SimpleNamespace(get_action=lambda obs: (torch.zeros((len(obs), 2)), torch.zeros(len(obs))))
        agent = VectorAgent(policy, standardize_obs=False)
        agent.envs_per_thread = 3
        agent.init_processes(1, lambda *_: env)
        env.reset.assert_called_once_with(competition_spawn=True)
        self.addCleanup(agent.cleanup)
        experience, metrics, _, _ = agent.collect_timesteps(6)
        _, _, _, _, next_states, dones, truncated = experience
        np.testing.assert_array_equal(dones[::2], [1, 1, 0])
        np.testing.assert_array_equal(truncated[::2], [0, 1, 1])
        np.testing.assert_array_equal(next_states[::2, 0], [0, 0, 42])
        self.assertTrue(all(call.kwargs["competition_spawn"] for call in env.step.call_args_list))
        self.assertEqual(metrics, {"stats/average_speed_kmh": 72, "stats/completion_rate": 1 / 2,
                                   "stats/average_three_lap_time_seconds": 392.5,
                                   "stats/rollout_best_three_lap_time_seconds": 390})
        wandb_run = Mock()
        TrainingMetrics.report_metrics(metrics, wandb_run, 6)
        wandb_run.log.assert_called_once_with(metrics, commit=False)

    def test_value_targets_bootstrap_each_rollout_cut_from_its_own_next_state(self):
        try:
            from collector import VectorLearner
            import torch
        except ModuleNotFoundError as error:
            if error.name not in {"torch", "rlgym_ppo"}:
                raise
            self.skipTest("training dependencies are not installed")

        learner = SimpleNamespace(
            ppo_learner=SimpleNamespace(value_net=torch.as_tensor), standardize_returns=False,
            gae_gamma=0.5, gae_lambda=0.5, experience_buffer=Mock(),
        )
        states = np.array([[2], [3], [100], [120], [40], [50]], dtype=np.float32)
        next_states = np.array([[3], [4], [120], [140], [50], [999]], dtype=np.float32)
        rewards = np.ones(6, dtype=np.float32)
        dones = np.array([0, 0, 0, 0, 0, 1], dtype=np.float32)
        for terminal_timeout in (0, 1):
            with self.subTest(terminal_timeout=terminal_timeout):
                truncations = np.array([0, 1, 0, 1, 0, terminal_timeout], dtype=np.float32)
                experience = states, None, None, rewards, next_states, dones, truncations
                VectorLearner.add_new_experience(learner, experience)
                targets, advantages = learner.experience_buffer.submit_experience.call_args.args[-2:]
                np.testing.assert_array_equal(advantages.numpy(), [0.5, 0, -51.25, -49, -26.25, -49])
                np.testing.assert_array_equal(targets.numpy(), [2.5, 3, 48.75, 71, 13.75, 1])


if __name__ == '__main__':
    unittest.main()
