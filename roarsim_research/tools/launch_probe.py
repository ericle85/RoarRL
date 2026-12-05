import math

import numpy as np

from monza_env.env import MonzaEnv

FRAME = 0.05
TARGETS = (20.0, 100.0, 300.0)


def run(env, prestart, race, frames=400):
    env.sim.spawn(*spawn_pose(env))
    env.settle()
    [env.sim.frame(*prestart(t)) for t in range(-len_prestart(prestart), 0)]
    start = np.array(env.sim.state[:3])
    trace = [(np.zeros(3), env.sim.state)]
    for t in range(frames):
        env.sim.frame(*race(t))
        trace.append((np.array(env.sim.state[:3]) - start, env.sim.state))
    heading = trace[-1][0] / np.linalg.norm(trace[-1][0])
    distances = np.array([d @ heading for d, _ in trace])
    return [crossing(distances, target) for target in TARGETS], trace


def len_prestart(prestart):
    return getattr(prestart, "frames", 0)


def crossing(distances, target):
    i = int(np.argmax(distances >= target))
    if distances[i] < target:
        return math.inf
    return FRAME * (i - 1 + (target - distances[i - 1]) / (distances[i] - distances[i - 1]))


def spawn_pose(env):
    roll, pitch, yaw = env.rotations[0]
    x, y, z = env.points[0]
    return (x, -y, z + 1.0), (-math.degrees(pitch), -math.degrees(yaw), math.degrees(roll))


def prestart(frames, control):
    f = lambda t: control
    f.frames = frames
    return f


def schedule(events, default=(0, 1, 0, 0, 0)):
    return lambda t: events.get(t, default)


GO = (0, 1, 0, 0, 0)
REV = (0, 1, 1, 1, 0)
REV_NOBRAKE = (0, 1, 0, 1, 0)


def prestart_kick(frames):
    f = lambda t: REV if t == -1 else (0, 1, 1, 0, 0)
    f.frames = frames
    return f

VARIANTS = {
    "cold": (prestart(0, GO), schedule({})),
    "kick only": (prestart(0, GO), schedule({0: REV})),
    "rev20": (prestart(20, (0, 1, 1, 0, 0)), schedule({})),
    "rev20 + kick (current)": (prestart(20, (0, 1, 1, 0, 0)), schedule({0: REV})),
    "rev40 + kick": (prestart(40, (0, 1, 1, 0, 0)), schedule({0: REV})),
    "rev20 + kick nobrake": (prestart(20, (0, 1, 1, 0, 0)), schedule({0: REV_NOBRAKE})),
    "rev20 + kick x2": (prestart(20, (0, 1, 1, 0, 0)), schedule({0: REV, 1: REV})),
    "rev20 handbrake + kick": (prestart(20, (0, 1, 0, 0, 1)), schedule({0: (0, 1, 0, 1, 1)})),
    "rev19 + prestart kick": (prestart_kick(20), schedule({})),
    "rev20 reverse held": (prestart(20, (0, 1, 1, 1, 0)), schedule({})),
}


def main():
    env = MonzaEnv()
    env.reset()
    print(f"{'variant':28s} " + " ".join(f"t{int(d):>4d}m" for d in TARGETS) + "  gear@0..5  rpm@0")
    for name, (pre, race) in VARIANTS.items():
        times, trace = run(env, pre, race)
        gears = [int(s[12]) for _, s in trace[:6]]
        print(f"{name:28s} " + " ".join(f"{t:6.3f}" for t in times) + f"  {gears}  {trace[0][1][20]:.0f}")


if __name__ == "__main__":
    main()
