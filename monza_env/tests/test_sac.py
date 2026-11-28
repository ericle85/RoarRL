import unittest


class SacTests(unittest.TestCase):
    def setUp(self):
        try:
            import torch
            from sac import QUANTILES, Actor, Critic, Replay, quantile_huber
        except ModuleNotFoundError as error:
            if error.name not in {"torch", "rlgym_ppo"}:
                raise
            self.skipTest("training dependencies are not installed")
        self.torch, self.Replay, self.Actor, self.Critic = torch, Replay, Actor, Critic
        self.quantiles, self.quantile_huber = QUANTILES, quantile_huber

    def filled(self, ended, terminal):
        torch = self.torch
        replay = self.Replay(8, 1, 1, 2, "cpu")
        for t in range(4):
            replay.add(obs=[[t]], action=[[0, 0]], reward=[1.0], terminal=[terminal[t]], ended=[ended[t]],
                       next_obs=[[t + 10]])
        torch.manual_seed(0)
        while True:
            sample = replay.sample(1, 3, 0.5)
            if sample[0].item() == 0:
                return sample

    def test_full_n_step_bootstraps_from_last_next_obs(self):
        _, _, returns, next_obs, bootstrap = self.filled([0, 0, 0, 0], [0, 0, 0, 0])
        self.assertAlmostEqual(returns.item(), 1.75)
        self.assertEqual(next_obs.item(), 12)
        self.assertAlmostEqual(bootstrap.item(), 0.125)

    def test_truncation_stops_and_bootstraps_from_timeout_obs(self):
        _, _, returns, next_obs, bootstrap = self.filled([0, 1, 0, 0], [0, 0, 0, 0])
        self.assertAlmostEqual(returns.item(), 1.5)
        self.assertEqual(next_obs.item(), 11)
        self.assertAlmostEqual(bootstrap.item(), 0.25)

    def test_terminal_stops_without_bootstrap(self):
        _, _, returns, _, bootstrap = self.filled([1, 0, 0, 0], [1, 0, 0, 0])
        self.assertAlmostEqual(returns.item(), 1.0)
        self.assertEqual(bootstrap.item(), 0)

    def test_shapes_and_loss(self):
        torch = self.torch
        obs = torch.randn(4, 5)
        action, log_prob = self.Actor(5, 2)(obs)
        self.assertTrue(action.abs().le(1).all())
        quantiles = self.Critic(5, 2)(obs, action)
        self.assertEqual(tuple(quantiles.shape), (2, 4, self.quantiles))
        self.assertEqual(log_prob.shape, (4,))
        self.assertEqual(self.quantile_huber(quantiles, quantiles[0].detach()).item() >= 0, True)


if __name__ == '__main__':
    unittest.main()
