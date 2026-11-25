import asyncio
import csv
import os
import platform
import struct
import subprocess
import sys
from types import SimpleNamespace

import numpy as np

if sys.platform == "darwin" and (platform.machine() != "x86_64" or np.__version__ != "1.24.4"):
    raise RuntimeError("Native closed-loop replay requires x86_64 Python and NumPy 1.24.4")

scene, setup, friction, spawn_path, out_path = sys.argv[1:6]
late_first_control = len(sys.argv) > 6 and sys.argv[6] == "1"
sim_exe = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build", f"standalone_{sys.platform}", "closed_loop")
root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
code = os.path.join(root, "ROAR_Competition", "competition_code")
sys.path[:0] = [os.path.join(root, "ROAR_PY", "roar_py_core"), os.path.join(root, "ROAR_PY", "roar_py_carla"), code]
os.chdir(code)

import roar_py_interface
from competition_runner import RoarCompetitionRule
from submission import RoarCompetitionSolution


class Sim:
    def __init__(self):
        self.process = subprocess.Popen([sim_exe, scene, setup, friction], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.process.stdin.write(open(spawn_path, "rb").read())
        self.process.stdin.flush()
        self.read()

    def read(self):
        data = self.process.stdout.read(52)
        if len(data) != 52:
            raise RuntimeError("closed_loop stopped")
        self.state = struct.unpack("<13f", data)

    def reset(self):
        self.process.stdin.write(struct.pack("<5f", float("nan"), 0.0, 0.0, 0.0, 0.0))
        self.process.stdin.flush()
        self.read()

    def frame(self, steer, throttle, brake, reverse=False, hand_brake=False):
        self.process.stdin.write(struct.pack("<5f", steer, throttle, brake, float(reverse), float(hand_brake)))
        self.process.stdin.flush()
        self.read()


class Vehicle:
    def __init__(self, sim):
        self.sim = sim
        self.action = None

    def get_3d_location(self):
        x, y, z = self.sim.state[0:3]
        return np.array([x, -y, z], dtype=np.float32)

    def get_roll_pitch_yaw(self):
        pitch, yaw, roll = self.sim.state[3:6]
        return np.deg2rad(np.array([roll, -pitch, -yaw]))

    def get_linear_3d_velocity(self):
        x, y, z = self.sim.state[6:9]
        return np.array([x, -y, z], dtype=np.float32)

    async def apply_action(self, action):
        self.action = action
        return True


class Sensor:
    def __init__(self, observe):
        self.observe = observe
        self.data = None

    def receive(self):
        self.data = self.observe()

    def get_last_observation(self):
        return self.data

    def get_last_gym_observation(self):
        return self.data.convert_obs_to_gym_obs()


async def episode(sim, output):
    vehicle = Vehicle(sim)
    location = Sensor(lambda: roar_py_interface.RoarPyLocationInWorldSensorData(*vehicle.get_3d_location()))
    velocity = Sensor(lambda: roar_py_interface.RoarPyVelocimeterSensorData(vehicle.get_linear_3d_velocity()))
    rpy = Sensor(lambda: roar_py_interface.RoarPyRollPitchYawSensorData(vehicle.get_roll_pitch_yaw()))
    collision = Sensor(lambda: SimpleNamespace(impulse_normal=np.array(sim.state[9:12], dtype=np.float64)))
    sensors = [location, velocity, rpy, collision]
    waypoints = roar_py_interface.RoarPyWaypoint.load_waypoint_list(
        np.load(os.path.join(root, "ROAR_PY", "roar_py_carla", "roar_py_carla", "assets", "waypoints", "Monza.npz")))
    solution = RoarCompetitionSolution(waypoints, vehicle, None, location, velocity, rpy, None, collision, target_speed=34.25)
    rule = RoarCompetitionRule(waypoints * 3, vehicle, None)
    for _ in range(20):
        sim.frame(0.0, 0.0, 0.0)
    rule.initialize_race()
    for sensor in sensors:
        sensor.receive()
    await solution.initialize()
    log = open(output, "w", newline="")
    writer = csv.writer(log)
    writer.writerow(["tick", "x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "throttle", "steer", "brake", "hand_brake", "reverse"])
    tick = 0
    while True:
        for sensor in sensors:
            sensor.receive()
        await rule.tick()
        if rule.lap_finished():
            break
        observation = [*location.get_last_gym_observation(), *rpy.get_last_gym_observation(), *velocity.get_last_gym_observation()]
        await solution.step()
        control = SimpleNamespace(
            throttle=float(np.float32(vehicle.action["throttle"])),
            steer=float(np.float32(vehicle.action["steer"])),
            brake=float(np.float32(vehicle.action["brake"])),
            hand_brake=float(vehicle.action["hand_brake"]) >= 0.5,
            reverse=bool(vehicle.action["reverse"]),
        )
        writer.writerow([tick, *map(repr, map(float, observation)), repr(control.throttle), repr(control.steer), repr(control.brake),
                         int(control.hand_brake), int(control.reverse)])
        clamp = lambda value: min(max(value, -1.0), 1.0)
        if tick == 0 and late_first_control:
            sim.frame(0.0, 0.0, 0.0)
        else:
            sim.frame(clamp(control.steer), clamp(control.throttle), clamp(control.brake), control.reverse, control.hand_brake)
        tick += 1
    log.close()
    print(f"Solution finished in {tick * 0.05} seconds after {tick} ticks")


async def main():
    episodes = int(sys.argv[7]) if len(sys.argv) > 7 else 1
    if episodes < 1:
        raise ValueError("episode count must be positive")
    sim = Sim()
    for index in range(episodes):
        if index:
            sim.reset()
        base, extension = os.path.splitext(out_path)
        output = out_path if episodes == 1 else f"{base}_{index}{extension}"
        await episode(sim, output)


if __name__ == "__main__":
    asyncio.run(main())
