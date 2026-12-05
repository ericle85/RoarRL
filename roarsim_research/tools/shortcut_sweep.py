import asyncio
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

root = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(root / "RoarSim" / "tests" / "data" / "roar_py"), str(root / "RoarSim" / "tests" / "data" / "competition")]

import roar_py_interface
from competition_runner import RoarCompetitionRule
from monza_env.env import MonzaEnv

WHEELBASE, MAX_STEER, LOOKAHEAD = 2.9, math.radians(70), 8.0
LEAD, TAIL, MIN_SAVING = 15, 15, 15.0
env = None


def candidates(points, max_span=400):
    n = len(points)
    step = np.linalg.norm(np.diff(points[:, :2], axis=0, append=points[:1, :2]), axis=1)
    arc = np.concatenate(([0], np.cumsum(np.tile(step, 2))))
    found = []
    for i in range(n):
        j = np.arange(i + 10, i + max_span)
        chord = np.linalg.norm(points[j % n, :2] - points[i, :2], axis=1)
        saving = arc[j] - arc[i] - chord
        k = saving.argmax()
        if saving[k] >= MIN_SAVING:
            found.append((i, int(j[k] % n), float(saving[k])))
    return found


def dedupe(found):
    kept = []
    for i, j, s in sorted(found, key=lambda c: -c[2]):
        if all(abs(i - a) > 20 and abs(j - b) > 20 for a, b, _ in kept):
            kept.append((i, j, s))
    return kept


def path_for(points, i, j):
    n = len(points)
    before = points[[(i - LEAD + k) % n for k in range(LEAD + 1)], :2]
    chord = np.linspace(points[i, :2], points[j, :2], max(2, int(np.linalg.norm(points[j, :2] - points[i, :2]) / 2)))
    after = points[[(j + k) % n for k in range(TAIL * 4)], :2]
    return np.vstack((before, chord[1:], after))


class Vehicle:
    def __init__(self, sim):
        self.sim = sim

    def get_3d_location(self):
        x, y, z = self.sim.state[0:3]
        return np.array([x, -y, z], dtype=np.float32)

    def get_roll_pitch_yaw(self):
        pitch, yaw, roll = self.sim.state[3:6]
        return np.deg2rad(np.array([roll, -pitch, -yaw]))


def steer_to(path, position, yaw, cursor):
    ahead = np.linalg.norm(path[cursor:] - position, axis=1)
    cursor += int(ahead[:40].argmin())
    target_index = cursor + int(np.argmax(np.linalg.norm(path[cursor:] - position, axis=1) >= LOOKAHEAD))
    dx, dy = path[target_index] - position
    alpha = math.atan2(dy, dx) - yaw
    alpha = math.atan2(math.sin(alpha), math.cos(alpha))
    delta = math.atan2(2 * WHEELBASE * math.sin(alpha), LOOKAHEAD)
    return float(np.clip(-delta / MAX_STEER, -1, 1)), cursor


async def drive(args):
    global env
    i, j, saving, speed = args
    if env is None:
        env = MonzaEnv()
        env.reset()
    points, n = env.points, len(env.points)
    start = (i - LEAD) % n
    env.spawn(start, speed)
    sim, vehicle = env.sim, Vehicle(env.sim)
    waypoints = roar_py_interface.RoarPyWaypoint.load_waypoint_list(np.load(root / "RoarSim" / "data" / "Monza.npz"))
    rule = RoarCompetitionRule(waypoints, vehicle, None)
    rule.initialize_race()
    goal = (j + TAIL - start) % n
    path = path_for(points, i, j)
    cursor, z0, worst, offtrack = 0, sim.state[2], 0.0, 0.0
    for tick in range(int(30 / 0.05)):
        await rule.tick()
        if rule.furthest_waypoints_index >= goal:
            return dict(i=i, j=j, saving=round(saving, 1), speed=speed, ok=worst <= 100, seconds=tick * 0.05,
                        worst_impulse=round(worst, 1), max_offtrack=round(offtrack, 1))
        s = sim.state
        position = np.array([s[0], -s[1]])
        steer, cursor = steer_to(path, position, math.radians(-s[4]), cursor)
        v = float(np.linalg.norm(s[6:9]))
        throttle, brake = (1.0, 0.0) if v < speed else (0.0, min(1.0, (v - speed) / 5))
        sim.frame(steer, throttle, brake, tick == 0, False)
        worst = max(worst, float(np.linalg.norm(sim.state[9:12])))
        offtrack = max(offtrack, float(np.min(np.linalg.norm(points[:, :2] - position, axis=1))) - 6.0)
        if sim.state[2] < z0 - 5 or (tick > 40 and v < 0.5):
            break
    return dict(i=i, j=j, saving=round(saving, 1), speed=speed, ok=False, progress=int(rule.furthest_waypoints_index),
                goal=int(goal), worst_impulse=round(worst, 1), fell=bool(sim.state[2] < z0 - 5))


def run(args):
    return asyncio.run(drive(args))


def main():
    points = MonzaEnv().points
    kept = dedupe(candidates(points))
    controls = [(i, i + 1, 0.0, 25.0) for i, _, _ in kept[:5]]
    jobs = [(i, j, s, v) for i, j, s in kept for v in (15.0, 25.0, 40.0)]
    print(f"{len(kept)} shortcut regions, {len(jobs)} drives", flush=True)
    with Pool(11) as pool:
        for result in pool.map(run, controls):
            print("control", result, flush=True)
        results = pool.map(run, jobs)
    for result in sorted(results, key=lambda r: (not r["ok"], -r["saving"])):
        print(result, flush=True)


if __name__ == "__main__":
    main()
