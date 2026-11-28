import unittest
from unittest.mock import patch

from monza_env import MonzaEnv
from monza_env.env import default_paths


class PackagedTests(unittest.TestCase):
    def test_environment(self):
        env = MonzaEnv()
        try:
            observation, _ = env.reset(seed=0)
            self.assertEqual(observation.shape, (557,))
            self.assertEqual(env.step([0, 0.5, 0, 0, 0])[0].shape, (557,))
        finally:
            env.close()

    def test_unsupported_architecture(self):
        with patch("monza_env.env.platform.machine", return_value="arm64"):
            with self.assertRaisesRegex(RuntimeError, "x86-64 Python"):
                default_paths()


if __name__ == "__main__":
    unittest.main()
