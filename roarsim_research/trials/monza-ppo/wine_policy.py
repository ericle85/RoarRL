import argparse
import asyncio
import json
from functools import partial

import numpy as np

from monza_env.batch import BatchMonzaEnv
from monza_env.env import MonzaEnv
from itertools import product
from pathlib import Path
from urllib.request import urlopen

stats = json.loads(Path(__file__).with_name("BOOK_KEEPING_VARS.json").read_text())["obs_running_stats"]
mean = np.asarray(stats["mean"], dtype=np.float32)
var = np.asarray(stats["var"], dtype=np.float32) / (stats["count"] - 1)
std = np.sqrt(np.where(var == 0, 1, var))
grid = np.array(list(product((-1,-.5,-.25,-.1,0,.1,.25,.5,1), (-1,-.5,0,.5,1))), dtype=np.float32)

def probabilities(x, policy):
    for i in range(0, 10, 2):
        x = x @ policy[f"model.{i}.weight"].T + policy[f"model.{i}.bias"]
        if i < 8:
            x = np.maximum(x, 0)
    x = np.exp(x - x.max(axis=-1, keepdims=True))
    return x / x.sum(axis=-1, keepdims=True)

def sample_controls(obs, policy, tires):
    x = np.zeros((1,mean.size),dtype=np.float32)
    assert obs.shape[1] == mean.size - 8
    x[:,:-8] = np.clip((obs - mean[:-8]) / std[:-8], -5, 5)
    x[:,-8:] = np.clip((tires - mean[-8:]) / std[-8:], -5, 5)
    p = probabilities(x, policy)[0]
    steer, drive = grid[p.argmax()]
    nearby = (grid[:,1] == drive) & (np.abs(grid[:,0] - steer) <= .26)
    steer = np.average(grid[nearby,0], weights=p[nearby])
    return float(steer), float(max(drive,0)), float(max(-drive,0))


class PPOSolution:
    def __init__(self, waypoints, vehicle, camera, location, velocity, rpy, occupancy, collision,
                 target_speed, *, policy, trace):
        self.vehicle = vehicle
        self.location, self.velocity, self.rpy, self.collision = location, velocity, rpy, collision
        self.policy = policy
        self.trace = trace
        if trace is not None:
            print(json.dumps(dict(spawn=waypoints[0].location.tolist(),
                                  rotation=waypoints[0].roll_pitch_yaw.tolist())), file=trace, flush=True)
        self.env = MonzaEnv(paths=("carla",))
        self.batch = BatchMonzaEnv(1, 1, 123, env=self.env, simulator=lambda *_: None)

    async def initialize(self):
        self.tick = 0
        self.segment = None
        self.controls = np.zeros((1, 3), dtype=np.float32)
        self.previous_position = None

    async def step(self):
        p = np.asarray(self.location.get_last_gym_observation(), dtype=np.float64)[None, :]
        v = np.asarray(self.velocity.get_last_gym_observation(), dtype=np.float64)[None, :]
        reset = self.previous_position is None or np.linalg.norm(p - self.previous_position) > 10
        roll, pitch, yaw = np.rad2deg(self.rpy.get_last_gym_observation())
        angular = np.asarray(self.vehicle._wrapped.get_angular_velocity()) * (-1,-1,1)
        native = [p[0,0], -p[0,1], p[0,2], -pitch, -yaw, roll, v[0,0], -v[0,1], v[0,2],
                  -angular[0], angular[1], -angular[2], *map(float,self.controls[0])]
        payload = json.dumps(dict(state=native, reset=bool(reset))).encode()
        with urlopen("http://127.0.0.1:8766/tick", data=payload, timeout=3) as response:
            tires, error = json.load(response)
        if reset:
            self.segment = None
            self.previous_velocity = v
            self.controls.fill(0)
        segments = self.batch.track_segments if self.segment is None else self.batch.local_segments[self.segment]
        nearest, segment, progress, offset = self.batch.project(p, segments)
        if self.segment is None or (0 < nearest.item() < 32 and
                                    offset.item() <= (float(self.env.half_widths[segment.item()]) + 10)**2):
            self.segment, self.progress = segment.item(), progress
        if self.tick % 2 == 0:
            yaw = np.array([self.rpy.get_last_gym_observation()[2]])
            angular = np.asarray(self.vehicle._wrapped.get_angular_velocity())[None, :] * (-1, -1, 1)
            speed = np.linalg.norm(v, axis=1)
            impulse = self.collision.get_last_observation().impulse_normal
            obs = self.batch.observe_sophy(p, yaw, v, angular, speed, np.array([np.any(impulse)]),
                                           self.previous_velocity, self.progress, self.controls)
            self.controls[0] = sample_controls(obs, self.policy, np.asarray(tires, dtype=np.float32))
            if self.trace is not None:
                print(json.dumps(dict(tick=self.tick, position=p[0].tolist(), yaw=yaw.item(),
                                      velocity=v[0].tolist(), angular=angular[0].tolist(),
                                      obs=obs[0].tolist(), tires=tires, shadow_error=error, reset=bool(reset), action=self.controls[0].tolist())), file=self.trace, flush=True)
            steer, throttle, brake = map(float, self.controls[0])
            await self.vehicle.apply_action(dict(steer=steer, throttle=throttle, brake=brake,
                                                 hand_brake=0.0, reverse=False))
        self.previous_position, self.previous_velocity = p, v
        self.tick += 1
        if self.tick % 400 == 0:
            print(f"PPO: {self.tick * 0.05:.0f}s, {np.linalg.norm(v) * 3.6:.1f} km/h", flush=True)


if __name__ == "__main__":
    from competition_runner import main

    parser = argparse.ArgumentParser()
    parser.add_argument("policy")
    parser.add_argument("--trace", required=True)
    args = parser.parse_args()
    with np.load(args.policy, allow_pickle=False) as data:
        policy = dict(data)
    np.testing.assert_allclose(probabilities(policy["sample"], policy), policy["expected"], rtol=2e-5, atol=2e-6)
    print("Closed-loop PPO: checkpoint 161566720, steering blend, shadow RoarSim tire channels", flush=True)
    with open(args.trace, "w") as trace:
        asyncio.run(main(partial(PPOSolution, policy=policy, trace=trace), enable_camera=False, max_seconds=400))
