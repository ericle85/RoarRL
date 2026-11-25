import csv
import json
import math
import os
import sys
from collections import defaultdict
from pathlib import Path


def episodes(path):
    rows = defaultdict(list)
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            rows[row["episode"]].append(row)
    return rows


def difference(a, b):
    position = [math.hypot(float(x["next_x"]) - float(y["next_x"]), float(x["next_y"]) - float(y["next_y"])) for x, y in zip(a, b)]
    speed = [abs(float(x["next_speed"]) - float(y["next_speed"])) for x, y in zip(a, b)]
    yaw = [abs(math.remainder(float(x["next_yaw"]) - float(y["next_yaw"]), 2 * math.pi)) for x, y in zip(a, b)]
    first = next((i for i, (x, y) in enumerate(zip(a, b)) if any(x[k] != y[k] for k in ("next_x", "next_y", "next_yaw", "next_speed"))), None)
    return {"identical": first is None, "first_differing_step": first, "max_position_m": max(position),
            "final_position_m": position[-1], "max_speed_m_per_s": max(speed), "max_yaw_rad": max(yaw)}


def compare(left, right):
    a, b = episodes(left), episodes(right)
    assert a.keys() == b.keys() and all(len(a[k]) == len(b[k]) for k in a)
    return {name: difference(a[name], b[name]) for name in a}


if __name__ == "__main__":
    data = Path(__file__).resolve().parents[2] / "data"
    result = {f"{x} vs {y}": compare(data / x, data / y) for x, y in zip(sys.argv[1::2], sys.argv[2::2])}
    (data / os.environ.get("COMPARISON_OUT", "vehicle_swap_comparison.json")).write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
    for pair, rows in result.items():
        print(pair)
        for name, d in rows.items():
            print(f"  {name:16} identical={d['identical']!s:5} first={d['first_differing_step']!s:4} max_pos={d['max_position_m']:.6f} final_pos={d['final_position_m']:.6f} max_speed={d['max_speed_m_per_s']:.6f} max_yaw={d['max_yaw_rad']:.6f}")
