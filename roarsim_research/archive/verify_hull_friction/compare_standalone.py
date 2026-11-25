import json
import re
import subprocess
from pathlib import Path

folder = Path(__file__).resolve().parent
root = Path(__file__).resolve().parents[2]
physics = json.loads((root / "monza_research/tesla_model3_physics.json").read_text())
fields = ("mass", "max_rpm", "moi", "damping_rate_full_throttle", "damping_rate_zero_throttle_clutch_engaged", "damping_rate_zero_throttle_clutch_disengaged", "gear_switch_time", "clutch_strength", "final_ratio")
values = [physics[field] for field in fields] + [physics["forward_gears"][0]["ratio"]]
values += [point[axis] for point in physics["torque_curve"] for axis in ("x", "y")]
front, rear = physics["wheels"][0], physics["wheels"][2]
values += [front["radius"], front["damping_rate"], front["max_steer_angle"], front["max_brake_torque"], rear["max_handbrake_torque"], front["lat_stiff_max_load"], front["lat_stiff_value"], front["long_stiff_value"], front["tire_friction"]]
values += [0, 1, physics["drag_coefficient"], 0]
run = subprocess.run([str(folder / "standalone_hull_probe")], input=" ".join(map(str, values)), text=True, capture_output=True, check=True)
count_match = re.search(r"^COOKED_COUNT (\d+)$", run.stdout, re.M)
vertices = [[float(value) for value in match] for match in re.findall(r"^COOKED_VERTEX ([^ ]+) ([^ ]+) ([^ ]+)$", run.stdout, re.M)]
assert count_match and int(count_match.group(1)) == len(vertices) and len(vertices) >= 4
result = {"executable": str(folder / "standalone_hull_probe"), "source_hull_input_basis": "snippet x=CARLA Y, y=CARLA Z, z=CARLA X; meters", "vertex_count": len(vertices), "vertices_snippet_m_xyz": vertices, "build_stdout_tail": run.stdout[-500:]}
(folder / "standalone_cooked_hull.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps({"vertex_count": len(vertices), "stderr": run.stderr, "stdout_tail": run.stdout[-200:]}, indent=2))
