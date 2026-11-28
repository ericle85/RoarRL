import unittest

import numpy as np


class CollectorNormalizationTests(unittest.TestCase):
    def test_normalizes_each_feature_with_its_own_statistics(self):
        try:
            from collector import VectorAgent, WelfordRunningStat
        except ModuleNotFoundError as error:
            if error.name not in {"torch", "rlgym_ppo"}:
                raise
            self.skipTest("training dependencies are not installed")

        agent = VectorAgent(policy=None)
        agent.obs_stats = WelfordRunningStat(shape=3)
        agent.obs_stats.increment(np.array([[0, 20, 8], [2, 24, 8]]), 2)

        result = agent.normalize(np.array([[1, 22, 9], [3, 26, 20], [-100, 2, 8]]))

        np.testing.assert_allclose(result, [[0, 0, 1], [np.sqrt(2), np.sqrt(2), 5], [-5, -5, 0]])
        self.assertEqual(result.dtype, np.float32)
