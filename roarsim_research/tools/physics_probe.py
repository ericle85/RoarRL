import math
from multiprocessing import Pool

import numpy as np

from monza_env.batch import centerline_curvature
from monza_env.env import MonzaEnv
from roarsim_research.tools.shortcut_sweep import steer_to

STRAIGHT = 2436
env = None


def get_env():
    global env
    if env is None:
        env = MonzaEnv()
        env.reset()
    return env


def brake_run(args):
    name, control = args
    e = get_env()
    e.spawn(STRAIGHT, 62.0)
    [e.sim.frame(0.0, 1.0, 0.0, t == 0, False) for t in range(40)]
    start = np.array(e.sim.state[:3])
    for t in range(400):
        speed = float(np.linalg.norm(e.sim.state[6:9]))
        if speed < 20:
            return name, round(float(np.linalg.norm(np.array(e.sim.state[:3]) - start)), 2), round(t * 0.05, 2)
        e.sim.frame(*control)
    return name, None, None


BRAKES = [
    ("brake", (0.0, 0.0, 1.0, False, False)),
    ("reverse+throttle", (0.0, 1.0, 0.0, True, False)),
    ("reverse+throttle+brake", (0.0, 1.0, 1.0, True, False)),
    ("brake+handbrake", (0.0, 0.0, 1.0, False, True)),
    ("handbrake", (0.0, 0.0, 0.0, False, True)),
    ("coast", (0.0, 0.0, 0.0, False, False)),
]


def corners(points, count=6):
    k = centerline_curvature(points[:, :2].astype(np.float64))
    smooth = np.convolve(np.abs(k), np.ones(15) / 15, mode="same")
    found = []
    for i in np.argsort(-smooth):
        if all(abs(i - j) > 60 for j in found):
            found.append(int(i))
        if len(found) == count:
            break
    return [(i, float(np.sign(k[i]))) for i in found]


def corner_path(points, apex, sign, offset):
    n = len(points)
    index = [(apex + d) % n for d in range(-60, 61)]
    p = points[index, :2].astype(np.float64)
    tangent = np.gradient(p, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    left = np.column_stack((-tangent[:, 1], tangent[:, 0]))
    outward = -sign * left
    return index, p + offset * outward


def corner_run(args):
    apex, sign, offset, speed = args
    e = get_env()
    index, path = corner_path(e.points, apex, sign, offset)
    e.spawn(index[0], speed)
    cursor, worst, t = 0, 0.0, 0
    goal = path[-10]
    for t in range(600):
        s = e.sim.state
        position = np.array([s[0], -s[1]])
        if np.linalg.norm(position - goal) < 6:
            return apex, offset, speed, True, round(worst, 1), round(t * 0.05, 2)
        steer, cursor = steer_to(path, position, math.radians(-s[4]), cursor)
        v = float(np.linalg.norm(s[6:9]))
        throttle, brake = (1.0, 0.0) if v < speed else (0.0, min(1.0, (v - speed) / 3))
        e.sim.frame(steer, throttle, brake, t == 0, False)
        worst = max(worst, float(np.linalg.norm(e.sim.state[9:12])))
        if (t > 40 and v < 1) or worst > 1000:
            break
    return apex, offset, speed, False, round(worst, 1), None


def main():
    with Pool(11) as pool:
        for row in pool.map(brake_run, BRAKES):
            print("62->20 m/s", *row, flush=True)
        apexes = corners(MonzaEnv().points)
        jobs = [(a, s, o, v) for a, s in apexes for o in (0.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0)
                for v in (15, 20, 25, 30, 35, 40, 45, 50, 55, 60)]
        for row in pool.map(corner_run, jobs):
            print("corner", *row, flush=True)


if __name__ == "__main__":
    main()
