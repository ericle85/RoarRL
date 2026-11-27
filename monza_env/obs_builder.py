import numpy as np


def build_observation(env, state):
    return np.asarray(env.sim.state[:9] + env.sim.state[12:], dtype=np.float32)
