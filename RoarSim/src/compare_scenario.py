import csv
import math
import struct
import subprocess
import sys

executable, scene, setup, friction, spawn_path, monza_path = sys.argv[1:7]
monza = list(csv.DictReader(open(monza_path)))
respawns = any(row.get("event") == "respawn" for row in monza)
synchronized = all(row.get("synchronized") == "1" for row in monza)
process = subprocess.Popen([executable, scene, setup, friction], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
process.stdin.write(open(spawn_path, "rb").read())
process.stdin.flush()


def send(control, *args):
    process.stdin.write(struct.pack(f"<{5 + len(args)}f", *control, *args))
    process.stdin.flush()
    return struct.unpack("<13f", process.stdout.read(52))


def roar(state):
    x, y, z, pitch, yaw, roll, vx, vy, vz, ix, iy, iz, gear = state
    return [x, -y, z, math.radians(roll), math.radians(-pitch), math.radians(-yaw), vx, -vy, vz, ix, iy, iz, gear]


def control(row):
    return tuple(float(row.get(key, default)) for key, default in (("steer", 0.0), ("throttle", 1.0), ("brake", 0.0), ("reverse", 0.0), ("hand_brake", 0.0)))


state = struct.unpack("<13f", process.stdout.read(52))
for _ in range(20):
    state = send((0.0, 0.0, 0.0, 0.0, 0.0))
rows = []
for index, row in enumerate(monza):
    theirs = [float(row[k]) for k in ["x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "ix", "iy", "iz"]] + [float(row.get("gear", "nan"))]
    rows.append((int(row["tick"]), roar(state), theirs))
    if row.get("event") == "respawn":
        nan = float("nan")
        send((nan, 1.0, 0.0, 0.0, 0.0), *(float(row[k]) for k in ("tx", "ty", "tz", "tpitch", "tyaw", "troll")))
        send((nan, 2.0, 0.0, 0.0, 0.0), 0.0, 0.0, 0.0)
        send((nan, 3.0, 0.0, 0.0, 0.0), 0.0, 0.0, 0.0)
    state = send((0.0, 0.0, 0.0, 0.0, 0.0) if index == 0 and not synchronized else control(row))
process.stdin.close()
process.wait()

norm = lambda v: math.sqrt(sum(c * c for c in v))
gaps = [norm([a[i] - b[i] for i in range(3)]) for _, a, b in rows]
gap = max(gaps)
first_gap = next((t for t, g in zip((t for t, _, _ in rows), gaps) if g >= 0.01), None)
gear_mismatches = [t for t, a, b in rows if not math.isnan(b[12]) and a[12] != b[12]]
ours = {t: norm(a[9:12]) for t, a, _ in rows}
theirs = {t: norm(b[9:12]) for t, _, b in rows if norm(b[9:12]) > 0}
window = lambda t: max(ours.get(t - lag, 0.0) for lag in (0, 1, 2))
unexplained = [t for t, value in theirs.items() if not 0 < value <= 1.0001 * window(t)]
ours_only = [t for t, value in ours.items() if value > 0 and t not in theirs]
print(f"max_position_gap_m={gap} first_gap_tick={first_gap} gear_mismatch_ticks={gear_mismatches[:10]} "
      f"contact_ticks standalone={sum(v > 0 for v in ours.values())} monza={len(theirs)} "
      f"unexplained_monza_ticks={unexplained[:10]} standalone_only_ticks={ours_only[:10]}")
if respawns:
    assert all(a[:9] == b[:9] for _, a, b in rows)
assert gap < 0.01
assert not gear_mismatches
assert not unexplained
assert len(ours_only) <= 2
