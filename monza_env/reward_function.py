import numpy as np


def get_reward(env, state, terminated, truncated):
    length = env.progress_arc[-1]
    progress = (env.shared_info["course_progress"] - env.previous_progress + length / 2) % length - length / 2
    velocity = np.linalg.norm(state.car.linear_velocity) * 0.05 if env.progress_valid else 0.0
    return progress + velocity - float(state.car.impulse > 0)
