import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path


def read(path):
    episodes = defaultdict(list)
    with Path(path).open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            episodes[row["episode"]].append(row)
    return episodes


def compare(left, right):
    first = next((i for i, (a, b) in enumerate(zip(left, right)) if any(a[f"next_{key}"] != b[f"next_{key}"] for key in ("x", "y", "yaw", "speed"))), None)
    position = [math.hypot(float(a["next_x"]) - float(b["next_x"]), float(a["next_y"]) - float(b["next_y"])) for a, b in zip(left, right)]
    speed = [abs(float(a["next_speed"]) - float(b["next_speed"])) for a, b in zip(left, right)]
    yaw = [abs(math.remainder(float(a["next_yaw"]) - float(b["next_yaw"]), 2 * math.pi)) for a, b in zip(left, right)]
    return {"identical": first is None, "first_differing_step": first, "max_position_m": max(position), "max_speed_m_per_s": max(speed), "max_yaw_rad": max(yaw)}


baseline, intervention = map(read, sys.argv[1:3])
assert baseline.keys() == intervention.keys()
assert all(len(baseline[name]) == len(intervention[name]) for name in baseline)
result = {name: compare(baseline[name], intervention[name]) for name in baseline}
output = Path(__file__).resolve().parent / "build/comparison.json"
output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
print(json.dumps(result, indent=2))
