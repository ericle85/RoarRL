import csv
import math
import struct
import subprocess
import sys

executable, scene, setup, friction, spawn_path, monza_path = sys.argv[1:7]
monza = list(csv.DictReader(open(monza_path)))
process = subprocess.Popen([executable, scene, setup, friction], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
process.stdin.write(open(spawn_path, "rb").read())
process.stdin.flush()


def send(control):
    process.stdin.write(struct.pack("<3f", *control))
    process.stdin.flush()
    return struct.unpack("<12f", process.stdout.read(48))


def roar(state):
    x, y, z, pitch, yaw, roll, vx, vy, vz, ix, iy, iz = state
    return [x, -y, z, math.radians(roll), math.radians(-pitch), math.radians(-yaw), vx, -vy, vz, ix, iy, iz]


state = struct.unpack("<12f", process.stdout.read(48))
for _ in range(20):
    state = send((0.0, 0.0, 0.0))
rows = []
for index, row in enumerate(monza):
    ours = roar(state)
    theirs = [float(row[k]) for k in ["x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "ix", "iy", "iz"]]
    rows.append((int(row["tick"]), ours, theirs))
    state = send((0.0, 0.0 if index == 0 else 1.0, 0.0))
process.stdin.close()
process.wait()

norm = lambda v: math.sqrt(sum(c * c for c in v))
gap = max(norm([a[i] - b[i] for i in range(3)]) for _, a, b in rows)
ours = {t: norm(a[9:12]) for t, a, _ in rows}
theirs = {t: norm(b[9:12]) for t, _, b in rows if norm(b[9:12]) > 0}
window = lambda t: max(ours.get(t - lag, 0.0) for lag in (0, 1, 2))
unexplained = [t for t, value in theirs.items() if not 0 < value <= 1.0001 * window(t)]
ours_only = [t for t, value in ours.items() if value > 0 and t not in theirs]
print(f"max_position_gap_m={gap} contact_ticks standalone={sum(v > 0 for v in ours.values())} monza={len(theirs)} "
      f"unexplained_monza_ticks={unexplained} standalone_only_ticks={ours_only}")
assert gap < 0.01
assert not unexplained
assert len(ours_only) <= 2
