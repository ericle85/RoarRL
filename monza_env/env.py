import math
import os
import platform
import sys

import gymnasium as gym
import numpy as np

from RoarSim import Sim

from .car import Car
from .physics_object import PhysicsObject
from .state import MonzaState
from .track import Track

data = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "RoarSim", "data")
waypoints_path = os.path.join(data, "Monza.npz")
lookahead_m = np.array([5.0, 10.0, 20.0, 40.0, 80.0])


def default_paths(run=0):
    if sys.platform not in ("darwin", "linux") or platform.machine().lower() not in ("x86_64", "amd64"):
        raise RuntimeError("RoarSim requires x86-64 Python on macOS or Linux; Apple Silicon requires x86-64 Python under Rosetta")
    native = os.path.join(data, sys.platform)
    return (os.path.join(native, "libroarsim.dylib" if sys.platform == "darwin" else "libroarsim.so"),
            os.path.join(native, "track.bin"),
            os.path.join(data, f"setup_{run}.bin"),
            os.path.join(data, f"friction_{run}.txt"),
            os.path.join(data, f"spawn_{run}.bin"))


def roar_state(state, track, tick_count):
    x, y, z, pitch, yaw, roll, vx, vy, vz, ix, iy, iz, gear, wx, wy, wz, *wheels, engine = state
    return MonzaState(Car(PhysicsObject(position=np.array([x, -y, z]), roll=math.radians(roll), pitch=math.radians(-pitch),
                                       yaw=math.radians(-yaw), linear_velocity=np.array([vx, -vy, vz]),
                                       angular_velocity=np.array([-wx, wy, -wz])),
                          impulse=math.dist((ix, iy, iz), (0, 0, 0)), gear=gear, wheels=np.array(wheels),
                          rpm=engine * 30 / math.pi), track, tick_count)


def to_body(vector, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * vector[0] + s * vector[1], -s * vector[0] + c * vector[1]])


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def arc_lengths(points):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))])


class MonzaEnv(gym.Env):
    observation_space = gym.spaces.Box(-np.inf, np.inf, (21,), np.float32)
    action_space = gym.spaces.Box(np.array([-1, 0, 0, 0, 0], np.float32), np.ones(5, np.float32))

    def __init__(self, paths=None, laps=1, random_start=False, start_speed=0.0, spawn_height=0.5, settle_steps=20,
                 max_steps=20000, collision_threshold=1000.0, off_track_margin=1.0, backwards_speed=1.0,
                 stuck_speed=0.5, stuck_steps=100):
        self.paths = paths or default_paths()
        self.laps, self.random_start, self.start_speed = laps, random_start, start_speed
        self.spawn_height, self.settle_steps, self.max_steps = spawn_height, settle_steps, max_steps
        self.collision_threshold, self.off_track_margin = collision_threshold, off_track_margin
        self.backwards_speed, self.stuck_speed, self.stuck_steps = backwards_speed, stuck_speed, stuck_steps
        track = np.load(waypoints_path)
        self.points, self.rotations, self.half_widths = track["locations"], track["rotations"], track["lane_widths"] / 2
        loop = np.vstack([self.points, self.points[:1]])
        self.tangents = np.diff(loop, axis=0)[:, :2] / np.linalg.norm(np.diff(loop, axis=0)[:, :2], axis=1)[:, None]
        self.loop_arc = arc_lengths(np.vstack([self.points, self.points]))
        self.track_data = Track(self.points, self.rotations, self.half_widths, self.tangents, self.loop_arc)
        self.sim = None

    def spawn(self, waypoint, speed):
        roll, pitch, yaw = self.rotations[waypoint]
        x, y, z = self.points[waypoint]
        self.sim.spawn((x, -y, z + self.spawn_height), (-math.degrees(pitch), -math.degrees(yaw), math.degrees(roll)))
        self.settle()
        if speed:
            self.sim.set_linear_velocity((speed * math.cos(yaw), -speed * math.sin(yaw), 0.0))

    def settle(self):
        for _ in range(self.settle_steps):
            self.sim.frame(0.0, 0.0, 0.0)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        self.sim = self.sim or Sim(*self.paths)
        waypoint = options.get("waypoint", int(self.np_random.integers(len(self.points))) if self.random_start else None)
        if waypoint is None:
            self.sim.reset()
            self.settle()
        else:
            self.spawn(waypoint, options.get("speed", self.start_speed))
        state = roar_state(self.sim.state, self.track_data, 0)
        nearest = int(np.argmin(np.linalg.norm(self.points - state.car.position, axis=1)))
        self.track = np.roll(np.tile(self.points, (self.laps, 1)), -(nearest + 1), axis=0)
        self.arc = arc_lengths(self.track)
        self.furthest, self.last_location, self.steps, self.stuck = 0, state.car.position, 0, 0
        return self.observe(state)

    def advance(self, location, check_step=15):
        delta = location - self.last_location
        norm = np.linalg.norm(delta)
        unit = delta / norm if norm >= 1e-5 else np.zeros(3)
        segment = self.track[self.furthest:self.furthest + check_step]
        projection = np.clip((segment - location) @ unit, 0, norm)
        self.furthest += int(np.argmin(np.linalg.norm(segment - (location + projection[:, None] * unit), axis=1)))
        self.last_location = location

    def track_position(self, state):
        nearest = int(np.argmin(np.linalg.norm(self.points - state.car.position, axis=1)))
        tangent = self.tangents[nearest]
        offset = state.car.position[:2] - self.points[nearest, :2]
        return nearest, float(tangent[0] * offset[1] - tangent[1] * offset[0]), float(state.car.linear_velocity[:2] @ tangent)

    def features(self, state):
        nearest, lateral, along = self.track_position(state)
        tangent = self.tangents[nearest]
        ahead = np.searchsorted(self.loop_arc, self.loop_arc[nearest] + lookahead_m) % len(self.points)
        relative = [to_body(self.points[index, :2] - state.car.position[:2], state.car.yaw) for index in ahead]
        return dict(lateral=lateral, half_width=float(self.half_widths[nearest]),
                    heading_error=wrap(state.car.yaw - math.atan2(tangent[1], tangent[0])),
                    along=along, lookahead=np.concatenate(relative))

    def observe(self, state):
        nearest, lateral, along = self.track_position(state)
        self.last_features = dict(lateral=lateral, half_width=float(self.half_widths[nearest]), along=along)
        info = dict(furthest=self.furthest, progress_m=float(self.arc[self.furthest]), impulse=state.car.impulse,
                    lateral=lateral, speed=float(np.linalg.norm(state.car.linear_velocity)), location=state.car.position, state=state)
        return np.asarray(self.sim.state, dtype=np.float32), info

    def step(self, action):
        steer, throttle, brake, reverse, hand_brake = np.clip(action, self.action_space.low, self.action_space.high).tolist()
        self.sim.frame(steer, throttle, brake, reverse >= 0.5, hand_brake >= 0.5)
        state = roar_state(self.sim.state, self.track_data, self.steps + 1)
        previous = self.furthest
        self.advance(state.car.position)
        self.steps += 1
        observation, info = self.observe(state)
        track = self.last_features
        self.stuck = self.stuck + 1 if info["speed"] < self.stuck_speed else 0
        reasons = dict(lap_finished=self.furthest + 5 >= len(self.track),
                       collision=self.collision_threshold is not None and state.car.impulse > self.collision_threshold,
                       off_track=abs(track["lateral"]) > track["half_width"] + self.off_track_margin,
                       backwards=track["along"] < -self.backwards_speed,
                       stuck=self.stuck >= self.stuck_steps)
        info["termination"] = [name for name, hit in reasons.items() if hit]
        return observation, float(self.arc[self.furthest] - self.arc[previous]), bool(info["termination"]), self.steps >= self.max_steps, info

    def close(self):
        if self.sim:
            self.sim.close()
            self.sim = None
