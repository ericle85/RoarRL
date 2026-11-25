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
ours = {t for t, a, _ in rows if norm(a[9:12]) > 0}
theirs = {t for t, _, b in rows if norm(b[9:12]) > 0}
first = min(theirs)
ratio = norm(rows[first][1][9:12]) / norm(rows[first][2][9:12])
print(f"max_position_gap_m={gap} contact_ticks standalone={len(ours)} monza={len(theirs)} "
      f"disagreeing_ticks={sorted(ours ^ theirs)} first_contact={first} first_impulse_ratio={ratio}")
assert gap < 0.01
assert len(ours ^ theirs) <= 2
assert abs(ratio - 1) < 1e-4
