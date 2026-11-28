import sys
from contextlib import ExitStack

import numpy as np

from RoarSim import Sim, SimBatch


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
