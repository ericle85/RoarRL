import argparse
import asyncio
import json
from functools import partial

import numpy as np

from .batch import BatchMonzaEnv
from .env import MonzaEnv
from .wine_policy import sample_controls


class SACSolution:
    def __init__(self, waypoints, vehicle, camera, location, velocity, rpy, occupancy, collision,
                 target_speed, *, policy, seed, trace=None, noise=None, actions=None):
        self.vehicle = vehicle
        self.location, self.velocity, self.rpy, self.collision = location, velocity, rpy, collision
        self.policy = policy
        self.rng = np.random.default_rng(seed)
        self.trace, self.noise, self.actions = trace, noise, actions
        if trace is not None:
            print(json.dumps(dict(spawn=waypoints[0].location.tolist(),
                                  rotation=waypoints[0].roll_pitch_yaw.tolist())), file=trace, flush=True)
        self.env = MonzaEnv(paths=("carla",))
        self.batch = BatchMonzaEnv(1, 1, seed, env=self.env, simulator=lambda *_: None)

    async def initialize(self):
        self.tick = 0
        self.segment = None
        self.controls = np.zeros((1, 3), dtype=np.float32)
        self.previous_position = None

    async def step(self):
        p = np.asarray(self.location.get_last_gym_observation(), dtype=np.float64)[None, :]
        v = np.asarray(self.velocity.get_last_gym_observation(), dtype=np.float64)[None, :]
        if self.previous_position is None or np.linalg.norm(p - self.previous_position) > 10:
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
            if self.actions is None:
                noise = self.rng.standard_normal(2) if self.noise is None else self.noise[self.tick // 2]
                self.controls[0] = sample_controls(obs, self.policy, noise)
            else:
                self.controls[0] = self.actions[self.tick // 2]
            if self.trace is not None:
                print(json.dumps(dict(tick=self.tick, position=p[0].tolist(), yaw=yaw.item(),
                                      velocity=v[0].tolist(), angular=angular[0].tolist(),
                                      obs=obs[0].tolist(), action=self.controls[0].tolist())), file=self.trace, flush=True)
            steer, throttle, brake = map(float, self.controls[0])
            await self.vehicle.apply_action(dict(steer=steer, throttle=throttle, brake=brake,
                                                 hand_brake=0.0, reverse=False))
        self.previous_position, self.previous_velocity = p, v
        self.tick += 1
        if self.tick % 400 == 0:
            print(f"SAC: {self.tick * 0.05:.0f}s, {np.linalg.norm(v) * 3.6:.1f} km/h", flush=True)


if __name__ == "__main__":
    from competition_runner import main

    parser = argparse.ArgumentParser()
    parser.add_argument("policy")
    parser.add_argument("--seed", type=int, default=123)
    parser.add_argument("--trace")
    parser.add_argument("--noise")
    parser.add_argument("--actions")
    args = parser.parse_args()
    if not args.trace and (args.noise or args.actions):
        parser.error("--noise and --actions require --trace")
    with np.load(args.policy, allow_pickle=False) as data:
        policy = dict(data)
    if args.trace:
        if bool(args.noise) == bool(args.actions):
            parser.error("--trace requires exactly one of --noise or --actions")
        noise = np.load(args.noise, allow_pickle=False) if args.noise else None
        actions = np.load(args.actions, allow_pickle=False) if args.actions else None
        if noise is not None and (noise.ndim != 2 or noise.shape[1] != 2 or len(noise) < 2
                                  or not np.isfinite(noise).all()):
            parser.error("--noise must contain finite two-component samples")
        if actions is not None and (actions.ndim != 2 or actions.shape[1] != 3 or len(actions) < 2
                                    or not np.isfinite(actions).all() or (np.abs(actions) > 1).any()
                                    or (actions[:, 1:] < 0).any()):
            parser.error("--actions must contain finite steering, throttle and brake values")
        count = len(noise) if actions is None else len(actions)
        with open(args.trace, "w") as trace:
            asyncio.run(main(partial(SACSolution, policy=policy, seed=args.seed, trace=trace, noise=noise,
                                     actions=actions), enable_camera=False, max_seconds=(count - 1) * 0.1))
    else:
        asyncio.run(main(partial(SACSolution, policy=policy, seed=args.seed), enable_camera=False))
