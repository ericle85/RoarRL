import math
from multiprocessing import Pool

import numpy as np

from monza_env.env import MonzaEnv

REACH = 60.0
env = None


def probe(args):
    global env
    waypoint, side = args
    if env is None:
        env = MonzaEnv()
        env.reset()
    roll, pitch, yaw = env.rotations[waypoint]
    x, y, z = env.points[waypoint]
    heading = yaw + side * math.pi / 2
    env.sim.spawn((x, -y, z + 0.5), (0.0, -math.degrees(heading), 0.0))
    env.settle()
    origin = np.array([x, y])
    normal = np.array([math.cos(heading), math.sin(heading)])
    z0, first, furthest, still = env.sim.state[2], None, 0.0, 0
    for tick in range(600):
        env.sim.frame(0.0, 1.0, 0.0, tick == 0, False)
        s = env.sim.state
        offset = float((np.array([s[0], -s[1]]) - origin) @ normal)
        furthest = max(furthest, offset)
        if first is None and np.linalg.norm(s[9:12]) > 100:
            first = offset
        still = still + 1 if np.linalg.norm(s[6:9]) < 0.3 else 0
        if s[2] < z0 - 3 or offset > REACH or (tick > 40 and still > 20):
            break
    return waypoint, side, first, round(furthest, 1), round(float(s[2] - z0), 2)


def main():
    jobs = [(w, side) for w in range(0, 2775, 10) for side in (1, -1)]
    with Pool(11) as pool:
        results = pool.map(probe, jobs)
    for row in results:
        print(*row, flush=True)


if __name__ == "__main__":
    main()
