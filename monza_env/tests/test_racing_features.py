import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from monza_env.env import MonzaEnv
from monza_env.obs_builder import build_observation
from monza_env.reward_function import get_reward, racing_line_penalty


class RacingFeaturesTests(unittest.TestCase):
    def test_racing_line_penalty_has_corridor_and_cap(self):
        reward = np.array([2., 2., 2., -2., 2.])
        error = np.array([0.5, -1.25, 2., -5., np.inf])
        np.testing.assert_allclose(racing_line_penalty(reward, error), [0., 0.05, 0.1, 0.1, 0.1])

    def test_progress_reward(self):
        env = MonzaEnv(paths=("unused",))
        point = env.points[100, :2] + 0.5 * env.segment_vectors[100]
        car = SimpleNamespace(position=np.array([*point, 0]), linear_velocity=np.array([10., 0., 0.]), impulse=0)
        state = SimpleNamespace(car=car)
        progress = env.course_progress(state)
        env.shared_info = {"course_progress": progress}
        env.previous_progress = progress - 2
        self.assertAlmostEqual(get_reward(env, state, False, False), 2.1)
        car.impulse = 1
        self.assertAlmostEqual(get_reward(env, state, True, False), 2.1)
        env.previous_progress = env.progress_arc[-1] - 1
        env.shared_info["course_progress"] = 1
        self.assertAlmostEqual(get_reward(env, state, False, False), 2.1)

    def test_progress_search_failure_and_wrap(self):
        env = MonzaEnv(paths=("unused",))
        state = SimpleNamespace(car=SimpleNamespace(position=env.points[-2].copy(), linear_velocity=np.array([10., 0., 0.]), impulse=0))
        env.previous_progress = env.course_progress(state)
        state.car.position = env.points[1].copy()
        env.previous_progress = env.course_progress(state)
        self.assertAlmostEqual(env.previous_progress, env.progress_arc[1])
        state.car.position = env.points[1000].copy()
        self.assertEqual(env.course_progress(state), env.previous_progress)
        env.shared_info = {"course_progress": env.course_progress(state)}
        self.assertAlmostEqual(get_reward(env, state, False, False), 0.1)

    def test_shared_info_is_per_transition(self):
        env = MonzaEnv(paths=("unused",))
        car = SimpleNamespace(position=env.points[100].copy(), yaw=0., linear_velocity=np.zeros(3), impulse=0)
        state = SimpleNamespace(car=car)
        env.sim = SimpleNamespace(state=None, frame=lambda *args: None)
        seen = []

        def mutator(env, options):
            self.assertEqual(env.shared_info, {})
            env.shared_info["spawn"] = True

        def termination(env, state):
            seen.append(env.shared_info)
            env.shared_info["termination"] = True
            return False

        def observation(env, state):
            if env.steps:
                self.assertTrue(env.shared_info["termination"])
                env.shared_info["observation"] = True
            return np.zeros(557, dtype=np.float32)

        def reward(env, state, terminated, truncated):
            self.assertTrue(env.shared_info["observation"])
            return get_reward(env, state, terminated, truncated)

        env.state_mutator = mutator
        env.termination_cond = termination
        env.truncation_cond = lambda env, state: False
        env.obs_builder = observation
        env.reward_fn = reward
        with patch("monza_env.env.roar_state", return_value=state), patch.object(env, "course_progress", wraps=env.course_progress) as progress:
            env.reset()
            reset_info = env.shared_info
            self.assertTrue(reset_info["spawn"])
            env.step([0, 0, 0, 0, 0])
            env.step([0, 0, 0, 0, 0])
            self.assertEqual(progress.call_count, 3)
            self.assertIsNot(reset_info, seen[0])
            self.assertIsNot(seen[0], seen[1])
            self.assertNotIn("spawn", seen[0])
            self.assertEqual(env.previous_progress, seen[1]["course_progress"])

    def test_observation(self):
        env = MonzaEnv(paths=("unused",))
        car = SimpleNamespace(position=env.points[100].copy(), yaw=0., linear_velocity=np.array([10., 0., 0.]), angular_velocity=np.zeros(3), impulse=0)
        env.previous_velocity = np.array([9., 0., 0.])
        env.shared_info = {"course_progress": env.progress_arc[100]}
        env.previous_control = (0.25, 0.5, 0.0)
        observation = build_observation(env, SimpleNamespace(car=car))
        self.assertEqual(observation.shape, (557,))
        np.testing.assert_allclose(observation[:9], [10, 0, 0, 0, 0, 0, 20, 0, 0])
        np.testing.assert_allclose(observation[13:16], [0.25, 0.5, 0.0])
        self.assertEqual(observation[16], 0)
        points = observation[17:].reshape(60, 3, 3)
        np.testing.assert_allclose(points[0, 1], [0, 0, 0], atol=1e-5)
        self.assertGreater(np.linalg.norm(points[-1, 1]), 0)
        car.linear_velocity[:] = 0
        stationary = build_observation(env, SimpleNamespace(car=car))[17:].reshape(60, 3, 3)
        np.testing.assert_allclose(stationary, np.broadcast_to(stationary[0], stationary.shape))
        env.shared_info["course_progress"] = env.progress_arc[-1] - 1
        car.linear_velocity[0] = 10
        wrapped = build_observation(env, SimpleNamespace(car=car))
        self.assertTrue(np.all(np.isfinite(wrapped)))



if __name__ == '__main__':
    unittest.main()


class FuchsFeatureTests(unittest.TestCase):
    def test_rangefinders_see_track_edges_from_spawn(self):
        from monza_env.batch import RAY_RANGE, RAYS, BatchMonzaEnv
        batch = BatchMonzaEnv(4, 2, 7, features="fuchs")
        try:
            observations = batch.reset()
            self.assertEqual(observations.shape, (4, 32))
            self.assertTrue(np.isfinite(observations).all())
            rays = observations[:, 7:7 + RAYS]
            self.assertTrue(((rays > 0) & (rays <= RAY_RANGE)).all())
            np.testing.assert_allclose(rays[:, 0] + rays[:, -1], 12, atol=1.5)
        finally:
            batch.close()
