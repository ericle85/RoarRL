import sys
from multiprocessing import Pool

import numpy as np

from monza_env.env import MonzaEnv
from roarsim_research.tools.launch_probe import crossing, spawn_pose

K = 12
TARGET = 100.0
FRAMES = 140
env = None


def decode(x):
    pre = (0.0, x[0], x[1], x[2] >= 0.5, x[3] >= 0.5)
    race = [(0.0, x[4 + 4 * t], x[5 + 4 * t], x[6 + 4 * t] >= 0.5, x[7 + 4 * t] >= 0.5) for t in range(K)]
    return pre, race


def score(x):
    global env
    if env is None:
        env = MonzaEnv()
        env.reset()
    pre, race = decode(np.clip(x, 0, 1))
    env.sim.spawn(*spawn_pose(env))
    [env.sim.frame(*pre) for _ in range(20)]
    start = np.array(env.sim.state[:3])
    path = [np.zeros(3)]
    for t in range(FRAMES):
        env.sim.frame(*(race[t] if t < K else (0, 1, 0, False, False)))
        path.append(np.array(env.sim.state[:3]) - start)
    heading = path[-1] / np.linalg.norm(path[-1])
    return crossing(np.array([p @ heading for p in path]), TARGET)


def seed():
    x = np.zeros(4 + 4 * K)
    x[0], x[3] = 1, 1
    x[4::4] = 1
    x[6] = 1
    return x


def main(generations, population, workers):
    rng = np.random.default_rng(0)
    with Pool(workers) as pool:
        best = seed()
        best_score = pool.map(score, [best])[0]
        print("seed", round(best_score, 4), flush=True)
        sigma = 0.3
        for g in range(generations):
            mask = rng.random((population, best.size)) < 0.15
            candidates = np.clip(best + mask * rng.normal(0, sigma, (population, best.size)), 0, 1)
            flips = rng.random((population, best.size)) < 0.03
            candidates = np.where(flips, 1 - candidates, candidates)
            scores = np.array(pool.map(score, candidates))
            i = scores.argmin()
            if scores[i] < best_score:
                best, best_score = candidates[i], scores[i]
            if g % 10 == 0:
                print(g, round(best_score, 4), flush=True)
    pre, race = decode(best)
    print("best", round(best_score, 4))
    print("prestart", tuple(round(float(v), 3) for v in pre))
    [print(t, tuple(round(float(v), 3) for v in c)) for t, c in enumerate(race)]


if __name__ == "__main__":
    main(*map(int, sys.argv[1:4]))
