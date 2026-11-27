import sys

import numpy as np
from gymnasium.utils.env_checker import check_env

from monza_env import Car, MonzaEnv, MonzaState, PhysicsObject, Track

env = MonzaEnv(sys.argv[1:6] if len(sys.argv) > 5 else None)
check_env(env, skip_render_check=True)


def rollout(options, action, steps):
    observation, _ = env.reset(seed=0, options=options)
    history = [observation]
    total = 0.0
    for _ in range(steps):
        observation, reward, terminated, truncated, info = env.step(action)
        history.append(observation)
        total += reward
        if terminated or truncated:
            break
    return np.array(history), total, info


first, total, info = rollout({"waypoint": 1000, "speed": 15.0}, [0.4, 0.3, 0, 0, 0], 8)
again, _, _ = rollout({"waypoint": 1000, "speed": 15.0}, [0.4, 0.3, 0, 0, 0], 8)
assert np.array_equal(first, again)
yaw = info["state"].car.yaw
turning, _, _, _, info = env.step([0.4, 0.3, 0, 0, 0])
assert isinstance(info["state"], MonzaState) and isinstance(info["state"].car, Car)
assert isinstance(info["state"].car.physics, PhysicsObject)
assert info["state"].car.angular_velocity is info["state"].car.physics.angular_velocity
assert isinstance(info["state"].track, Track) and info["state"].track.waypoints.shape == env.points.shape
assert info["state"].tick_count == 9
angular_velocity = info["state"].car.angular_velocity[2]
assert angular_velocity < -0.5 and abs((info["state"].car.yaw - yaw) / 0.05 - angular_velocity) < 0.1, angular_velocity
assert np.array_equal(turning, np.asarray(env.sim.state, dtype=np.float32))
features = env.features(info["state"])
assert features["lookahead"].shape == (10,) and features["lateral"] == info["lateral"]
assert total == info["progress_m"] > 0

_, total, info = rollout({"waypoint": 1500, "speed": 20.0}, [0, 0.5, 0, 0, 0], 40)
assert 30 < total < 45 and not info["termination"], (total, info)

_, _, info = rollout({"waypoint": 1500, "speed": 30.0}, [1, 1, 0, 0, 0], 300)
assert info["termination"] == ["collision"], info["termination"]

_, _, info = rollout({"waypoint": 1500, "speed": 10.0}, [0, 1, 0, 1, 0], 300)
assert "backwards" in info["termination"], info["termination"]

_, _, info = rollout(None, [0, 0, 0, 0, 0], 300)
assert info["termination"] == ["stuck"], info["termination"]

short = MonzaEnv(env.paths, max_steps=5)
_, _, _, truncated, _ = [short.reset(), *[short.step([0, 1, 0, 0, 0]) for _ in range(5)]][-1]
assert truncated
short.close()
env.close()
print("env ok")
