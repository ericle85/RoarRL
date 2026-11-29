import sys
from contextlib import ExitStack
from unittest.mock import patch

import numpy as np

from RoarSim import Sim, SimBatch
from monza_env.batch import BatchMonzaEnv
from monza_env.env import MonzaEnv


paths = sys.argv[1:]
count = 5
rng = np.random.default_rng(123)
with ExitStack() as stack:
    scalar = [Sim(*paths) for _ in range(count)]
    for sim in scalar:
        stack.callback(sim.close)
    batch = SimBatch(paths, count, 3)
    stack.callback(batch.close)
    for indices in (np.arange(count), np.array([4, 0, 2])):
        shape = (len(indices), 3)
        locations = np.tile([-280, -612, 4], (len(indices), 1)) + rng.uniform(-2, 2, shape)
        rotations = rng.uniform(-15, 15, shape)
        velocities = rng.uniform(-20, 20, shape)
        states = batch.spawn(indices, locations, rotations, velocities, 20)
        for i, location, rotation, velocity in zip(indices, locations, rotations, velocities):
            scalar[i].spawn(location, rotation)
            for _ in range(20):
                scalar[i].frame(0, 0, 0)
            scalar[i].set_linear_velocity(velocity)
        np.testing.assert_array_equal(states, np.array([scalar[i].state for i in indices], np.float32))
        for _ in range(100):
            controls = rng.random((len(indices), 5), dtype=np.float32)
            controls[:, 0] = controls[:, 0] * 2 - 1
            controls[:, 3:] = controls[:, 3:] > 0.95
            states = batch.step_batch(indices, controls)
            for i, control in zip(indices, controls):
                scalar[i].frame(*control)
            np.testing.assert_array_equal(states, np.array([scalar[i].state for i in indices], np.float32))
    tires = batch.tire_state(indices)
    assert tires.shape == (len(indices), 8) and np.isfinite(tires).all()
    assert (tires[:, 4:] >= 0).all()
    np.testing.assert_array_equal(batch.tire_state(indices[::-1]), tires[::-1])
    batch.spawn(indices, locations, rotations, velocities, 0)
    np.testing.assert_array_equal(batch.tire_state(indices), np.zeros_like(tires))

env = BatchMonzaEnv(2, 2, 123, env=MonzaEnv(paths=paths), features="sophy-tires")
try:
    obs = env.reset()
    assert obs.shape == (2, 565) == (2, *env.observation_space.shape)
    np.testing.assert_array_equal(obs[:, -8:], env.sim.tire_state(env.indices))
    assert ((8 < obs[:, -4:].sum(axis=1)) & (obs[:, -4:].sum(axis=1) < 25)).all()
    for _ in range(20):
        obs, _, _, _ = env.step(slice(None), np.array([[0.8, 0.8], [-0.8, 0.8]]))
    assert np.isfinite(obs).all()
    np.testing.assert_array_equal(obs[:, -8:], env.sim.tire_state(env.indices))
    assert (obs[:, -4:] > 0).any()
    assert (obs[0, -8:-4] < -0.01).all() and (obs[1, -8:-4] > 0.01).all()
    env.env.max_steps = 1
    with patch.object(env.sim, "spawn", wraps=env.sim.spawn) as spawn:
        env.step(slice(None), np.zeros((2, 2)))
        random_locations = spawn.call_args.args[1]
        assert not np.array_equal(random_locations[0], random_locations[1])
        for _ in range(2):
            _, _, _, truncated = env.step(slice(None), np.zeros((2, 2)), competition_spawn=True)
            assert truncated.all()
            _, locations, rotations, velocities, _ = spawn.call_args.args
            expected_location = env.env.points[0] * [1, -1, 1] + [0, 0, 1]
            roll, pitch, yaw = env.env.rotations[0]
            np.testing.assert_allclose(locations, np.tile(expected_location, (2, 1)))
            np.testing.assert_allclose(rotations, np.tile(np.rad2deg([-pitch, -yaw, roll]), (2, 1)))
            assert not velocities.any()

finally:
    env.close()
