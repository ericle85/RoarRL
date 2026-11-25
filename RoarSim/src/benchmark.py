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

build = Path(__file__).resolve().parent.parent / "build"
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
    action = struct.pack("<4f", rng.uniform(-1, 1), rng.random(), rng.random(), 0.0)
    actions.append((action, duration))
    count += duration
assert sum(duration for _, duration in actions) == steps

with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0) as process:
    def step(action):
        process.stdin.write(action)
        state = process.stdout.read(52)
        if len(state) != 52:
            raise RuntimeError("simulator stopped")
        return state

    process.stdin.write(spawn)
    if len(process.stdout.read(52)) != 52:
        raise RuntimeError("simulator failed to start")
    for _ in range(200):
        step(struct.pack("<4f", 0, 0, 0, 0))
    start = time.perf_counter()
    for action, duration in actions:
        for _ in range(duration):
            state = step(action)
    elapsed = time.perf_counter() - start
    process.stdin.close()
    if process.wait() != 0:
        raise RuntimeError("simulator failed")

print(f"steps={steps} elapsed={elapsed:.3f} steps_per_second={steps / elapsed:.1f} "
      f"simulated_seconds_per_second={steps * 0.05 / elapsed:.1f} final_state={struct.unpack('<13f', state)}")
