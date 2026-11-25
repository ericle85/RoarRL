import csv
import math
import sys

FIELDS = ["tick", "x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "throttle", "steer", "brake", "hand_brake", "reverse"]


def main():
    monza = list(csv.DictReader(open(sys.argv[1])))
    ours = list(csv.DictReader(open(sys.argv[2])))
    first = next((i for i, (a, b) in enumerate(zip(monza, ours)) if any(a[f] != b[f] for f in FIELDS)), None)
    distance = max(math.dist([float(a[f]) for f in "xyz"], [float(b[f]) for f in "xyz"]) for a, b in zip(monza, ours))
    print(f"ticks monza={len(monza)} standalone={len(ours)} lap_seconds monza={len(monza) * 0.05:.2f} standalone={len(ours) * 0.05:.2f}")
    print(f"first differing tick={first} max_position_gap_m={distance:.6g}")
    if first is not None:
        print("monza     ", {f: monza[first][f] for f in FIELDS})
        print("standalone", {f: ours[first][f] for f in FIELDS})
    raise SystemExit(0 if first is None and len(monza) == len(ours) else 1)


if __name__ == "__main__":
    main()
