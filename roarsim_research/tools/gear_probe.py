import numpy as np

from monza_env.env import MonzaEnv

WAYPOINT = 2436
WARM = 60
HORIZON = (10, 20, 40)
GO = (0.0, 1.0, 0.0, False, False)

TAPS = {
    "none": [],
    "reverse tap": [(0.0, 1.0, 0.0, True, False)],
    "reverse tap lift": [(0.0, 0.0, 0.0, True, False)],
    "lift 1": [(0.0, 0.0, 0.0, False, False)],
    "lift 3": [(0.0, 0.0, 0.0, False, False)] * 3,
    "brake+throttle 1": [(0.0, 1.0, 1.0, False, False)],
    "handbrake 1": [(0.0, 1.0, 0.0, False, True)],
}


def run(env, speed, tap):
    env.spawn(WAYPOINT, speed)
    [env.sim.frame(*GO) for _ in range(WARM)]
    start, gear0 = np.array(env.sim.state[:3]), int(env.sim.state[12])
    controls = tap + [GO] * (max(HORIZON) - len(tap))
    positions, gears = [], []
    for control in controls:
        env.sim.frame(*control)
        positions.append(np.linalg.norm(np.array(env.sim.state[:3]) - start))
        gears.append(int(env.sim.state[12]))
    return gear0, [positions[h - 1] for h in HORIZON], gears


def main():
    env = MonzaEnv()
    env.reset()
    for speed in (8, 12, 16, 20, 30, 40, 55, 70):
        base = run(env, speed, [])
        print(f"speed {speed} m/s, gear at branch {base[0]}, base distance {np.round(base[1], 2)}")
        for name, tap in TAPS.items():
            if name == "none":
                continue
            gear0, distances, gears = run(env, speed, tap)
            gain = np.subtract(distances, base[1])
            print(f"  {name:18s} gain m @ {HORIZON}: {np.round(gain, 3)}  gears {gears[:12]}")


if __name__ == "__main__":
    main()
