import sys
from unittest.mock import patch

import numpy as np
from gymnasium import spaces
from gymnasium.utils.env_checker import check_env

from monza_env import Car, MonzaEnv, MonzaState, PhysicsObject, Track
from monza_env.state_mutator import mutate_state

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
assert np.array_equal(turning, np.asarray(env.sim.state[:9] + env.sim.state[12:], dtype=np.float32))
features = env.features(info["state"])
assert features["lookahead"].shape == (10,)
assert total == 0.0

_, total, info = rollout({"waypoint": 1500, "speed": 20.0}, [0, 0.5, 0, 0, 0], 40)
assert total == 0.0 and not info["termination"], (total, info)

_, _, info = rollout({"waypoint": 1500, "speed": 30.0}, [1, 1, 0, 0, 0], 300)
assert info["termination"] == ["collision"] and info["impulse"] > 10, info

env.reset(seed=0, options={"waypoint": 1500})
tangent = env.tangents[1500]
env.sim.set_linear_velocity((-10 * tangent[0], 10 * tangent[1], 0))
_, _, terminated, truncated, info = env.step([0, 0, 0, 0, 0])
assert env.features(info["state"])["along"] < -1
assert not terminated and not truncated, info["termination"]

_, _, info = rollout(None, [0, 0, 0, 0, 0], 300)
assert info["termination"] == ["stuck"], info["termination"]

_, info = env.reset(seed=0)
state = info["state"]
for impulse in (10.0, 10.1):
    collision_state = state._replace(car=state.car._replace(impulse=impulse))
    with patch("monza_env.env.roar_state", return_value=collision_state):
        _, _, terminated, truncated, info = env.step([0, 0, 0, 0, 0])
    assert terminated == (impulse > 10.0) and not truncated

with patch.object(env, "track_position", side_effect=AssertionError("unexpected track lookup")), patch("numpy.argmin", side_effect=AssertionError("unexpected nearest waypoint")):
    env.reset(seed=0)
    _, reward, _, _, _ = env.step([0, 0, 0, 0, 0])
    assert reward == 0.0

calls = []
def custom_mutator(custom_env, options):
    calls.append("reset")
    mutate_state(custom_env, options)

def custom_observation(custom_env, state):
    calls.append("observation")
    return np.array([state.tick_count], dtype=np.float32)

def custom_action(custom_env, action):
    assert action == 1
    calls.append("action")
    return 0, 0, 0, False, False

def custom_termination(custom_env, state):
    calls.append("termination")
    return state.tick_count == 1

def custom_truncation(custom_env, state):
    calls.append("truncation")
    return False

def custom_reward(custom_env, state, terminated, truncated):
    calls.append("reward")
    return 7.0 if terminated and not truncated else 0.0

custom = MonzaEnv(env.paths, state_mutator=custom_mutator, obs_builder=custom_observation,
                  action_parser=custom_action, reward_fn=custom_reward, termination_cond=custom_termination,
                  truncation_cond=custom_truncation, observation_space=spaces.Box(0, 10, (1,), np.float32),
                  action_space=spaces.Discrete(2))
observation, _ = custom.reset(seed=0)
assert custom.observation_space.contains(observation) and calls == ["reset", "observation"]
observation, reward, terminated, truncated, _ = custom.step(1)
assert custom.observation_space.contains(observation) and reward == 7.0 and terminated and not truncated
assert calls == ["reset", "observation", "action", "termination", "truncation", "observation", "reward"]
custom.close()

short = MonzaEnv(env.paths, max_steps=5)
_, _, _, truncated, _ = [short.reset(), *[short.step([0, 1, 0, 0, 0]) for _ in range(5)]][-1]
assert truncated
short.close()
env.close()
print("env ok")
