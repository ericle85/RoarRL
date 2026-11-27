import numpy as np


def build_observation(env, state):
    return np.asarray(env.sim.state, dtype=np.float32)
