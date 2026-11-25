import math
import platform
import random
import struct
import subprocess
import sys
import time
from pathlib import Path

steps = int(sys.argv[1]) if len(sys.argv) > 1 else 1_000_000
if steps < 1:
    raise ValueError("steps must be positive")

build = Path(__file__).resolve().parents[2] / "RoarSim" / "build"
osname = platform.system().lower()
command = [
    str(build / f"standalone_{osname}" / "closed_loop"),
    str(build / f"scenes_{osname}" / "track.bin"),
    str(build / "oracle" / "setup_0.bin"),
    str(build / "oracle" / "friction_0.txt"),
]
spawn = (build / f"closed_loop_{osname}" / "spawn_0.bin").read_bytes()
rng = random.Random(42)
actions = []
count = 0
while count < steps:
    duration = min(rng.randint(2, 60), steps - count)
    braking = rng.random() < 0.1
    reverse = float(not braking and rng.random() < 0.1)
    throttle = rng.uniform(0.7, 1.0) if reverse == 0 else rng.uniform(0.5, 1.0)
    action = struct.pack("<5f", rng.uniform(-1, 1), throttle, rng.uniform(0.3, 1.0) if braking else 0.0, reverse, float(rng.random() < 0.05))
    actions.append((action, duration))
    count += duration
assert sum(duration for _, duration in actions) == steps

with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0) as process:
    def step(action):
        process.stdin.write(action)
        state = process.stdout.read(84)
        if len(state) != 84:
            raise RuntimeError("simulator stopped")
        return state

    process.stdin.write(spawn)
    if len(process.stdout.read(84)) != 84:
        raise RuntimeError("simulator failed to start")
    for _ in range(200):
        step(struct.pack("<5f", 0, 0, 0, 0, 0))
    start = time.perf_counter()
    reset = struct.pack("<5f", float("nan"), 0, 0, 0, 0)
    origin = struct.unpack("<21f", step(struct.pack("<5f", 0, 0, 0, 0, 0)))[:3]
    samples = []
    pinned = 0
    for action, duration in actions:
        for _ in range(duration):
            state = step(reset if pinned >= 40 else action)
            sample = struct.unpack("<21f", state)
            pinned = pinned + 1 if any(sample[9:12]) else 0
            samples.append(sample)
    elapsed = time.perf_counter() - start
    process.stdin.close()
    if process.wait() != 0:
        raise RuntimeError("simulator failed")

print(f"steps={steps} elapsed={elapsed:.3f} steps_per_second={steps / elapsed:.1f} "
      f"simulated_seconds_per_second={steps * 0.05 / elapsed:.1f}")
print(f"max_distance_m={max(math.dist(origin, s[:3]) for s in samples):.1f} "
      f"impulse_fraction={sum(any(s[9:12]) for s in samples) / steps:.3f} "
      f"mean_speed_mps={sum(math.hypot(*s[6:9]) for s in samples) / steps:.2f}")
