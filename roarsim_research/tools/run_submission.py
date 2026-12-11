import asyncio
import os
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

import RoarSim
from RoarSim import Sim

data = Path(RoarSim.__file__).parent / "data"
paths = tuple(str(data / name) for name in ("linux/libroarsim.so", "linux/track.bin", "setup_0.bin", "friction_0.txt", "spawn_0.bin"))

root = Path(__file__).resolve().parents[2]
code = Path(sys.argv[1]).resolve()
laps = int(sys.argv[2]) if len(sys.argv) > 2 else 3
sys.path[:0] = [str(root / "RoarSim" / "tests" / "data" / "roar_py"), str(code)]
os.chdir(code)

import roar_py_interface
import submission

sys.path.insert(0, str(root / "RoarSim" / "tests" / "data" / "competition"))
from competition_runner import RoarCompetitionRule


def start_shadow():
    runtime = code / "ppo" / "runtime"
    process = subprocess.Popen([sys.executable, "-u", "shadow.py"], cwd=runtime, stdout=subprocess.PIPE, text=True,
                               env={**os.environ, "OPENBLAS_NUM_THREADS": "1"})
    for line in process.stdout:
        if "Synced twin check" in line or "Policy ready" in line:
            time.sleep(0.5)
            return "http://127.0.0.1:8766/tick"
    raise RuntimeError("shadow did not start")


submission.start_shadow = start_shadow


class Vehicle:
    def __init__(self, sim):
        self.sim = sim
        self.action = None
        self._wrapped = SimpleNamespace(get_angular_velocity=lambda: list(np.asarray(sim.state[13:16]) * (1, -1, -1)))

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


def frame(sim, action):
    clamp = lambda value: min(max(float(value), -1.0), 1.0)
    sim.frame(clamp(action["steer"]), clamp(action["throttle"]), clamp(action["brake"]),
              bool(action.get("reverse", False)), float(action.get("hand_brake", 0)) >= 0.5)


async def main():
    sim = Sim(*paths)
    vehicle = Vehicle(sim)
    location = Sensor(lambda: roar_py_interface.RoarPyLocationInWorldSensorData(*vehicle.get_3d_location()))
    velocity = Sensor(lambda: roar_py_interface.RoarPyVelocimeterSensorData(vehicle.get_linear_3d_velocity()))
    rpy = Sensor(lambda: roar_py_interface.RoarPyRollPitchYawSensorData(vehicle.get_roll_pitch_yaw()))
    collision = Sensor(lambda: SimpleNamespace(impulse_normal=np.array(sim.state[9:12], dtype=np.float64)))
    sensors = [location, velocity, rpy, collision]
    waypoints = roar_py_interface.RoarPyWaypoint.load_waypoint_list(np.load(Path(RoarSim.__file__).parent / "data" / "Monza.npz"))
    solution = submission.RoarCompetitionSolution(waypoints, vehicle, None, location, velocity, rpy, None, collision)
    rule = RoarCompetitionRule(waypoints * laps, vehicle, None)
    for _ in range(20):
        frame(sim, vehicle.action) if vehicle.action else sim.frame(0.0, 0.0, 0.0)
    rule.initialize_race()
    [sensor.receive() for sensor in sensors]
    await solution.initialize()
    tick, start, hits, marks = 0, np.array(sim.state[:3]), 0, {}
    states, actions, progress = [], [], []
    while True:
        [sensor.receive() for sensor in sensors]
        await rule.tick()
        states.append(np.array(sim.state, dtype=np.float64))
        progress.append(rule.furthest_waypoints_index)
        hits += np.linalg.norm(collision.get_last_observation().impulse_normal) > 100.0
        if rule.lap_finished():
            break
        await solution.step()
        frame(sim, vehicle.action)
        actions.append([float(vehicle.action.get(k, 0)) for k in ("steer", "throttle", "brake", "reverse", "hand_brake")])
        tick += 1
        for target in (20, 100):
            if target not in marks and np.linalg.norm(np.array(sim.state[:3]) - start) >= target:
                marks[target] = tick * 0.05
    print(f"RESULT {code.parent.name}: {tick * 0.05:.2f} s, {tick} ticks, major collisions {hits}, "
          f"20 m {marks.get(20)}, 100 m {marks.get(100)}", flush=True)
    if os.environ.get("TELEMETRY"):
        np.savez(os.environ["TELEMETRY"], states=np.array(states), actions=np.array(actions), progress=np.array(progress))


asyncio.run(main())
