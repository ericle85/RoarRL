import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np


class PPOEvaluationTests(unittest.TestCase):
    def test_evaluates_greedy_blended_controls_and_only_counts_finishes(self):
        try:
            import torch
        except ModuleNotFoundError as error:
            if error.name != "torch":
                raise
            self.skipTest("training dependencies are not installed")

        from ppo_eval import evaluate_three_laps

        policy = SimpleNamespace(model=torch.nn.Softmax(dim=-1))
        stats = SimpleNamespace(mean=[0, 10], std=[1, 1])
        table = np.array([[0, 1], [0.25, 1]], dtype=np.float32)
        observation = np.array([[1, 9]], dtype=np.float32)
        rng = torch.get_rng_state()
        for completed in (True, False):
            with self.subTest(completed=completed), patch("ppo_eval.BatchMonzaEnv") as batch:
                env = batch.return_value
                env.reset.return_value = observation
                info = SimpleNamespace(completed=np.array([completed]),
                                       completion_times_seconds=np.array([316.2]) if completed else np.array([]))
                env.step.return_value = observation, None, np.array([False]), np.array([True]), info

                result = evaluate_three_laps(policy, stats, table, "sophy-tires")

                self.assertEqual(result, 316.2 if completed else None)
                batch.assert_called_once_with(1, 1, 123, features="sophy-tires", race_launch=True)
                env.reset.assert_called_once_with(competition_spawn=True)
                np.testing.assert_allclose(env.step.call_args.args[1], [[0.25 / (1 + np.exp(2)), 1]])
                env.close.assert_called_once()
        self.assertTrue(policy.model.training)
        self.assertTrue(torch.equal(torch.get_rng_state(), rng))
