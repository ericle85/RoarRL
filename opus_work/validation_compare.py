import argparse
import csv
import io
import json
import math
import subprocess
from pathlib import Path


FIELDS = ("x_m", "y_m", "yaw_rad", "speed_m_per_s")
PHYSICS_FIELDS = ("mass", "max_rpm", "moi", "damping_rate_full_throttle", "damping_rate_zero_throttle_clutch_engaged",
                  "damping_rate_zero_throttle_clutch_disengaged", "gear_switch_time", "clutch_strength", "final_ratio")


def run_replay(physics_directory, recording, executable, drag_coefficient=0.0, drag_area=0.0):
    physics_directory = Path(physics_directory)
    physics = json.loads((physics_directory / "tesla_model3_physics.json").read_text(encoding="utf-8"))
    values = [physics[field] for field in PHYSICS_FIELDS] + [physics["forward_gears"][0]["ratio"]]
    values += [point[axis] for point in physics["torque_curve"] for axis in ("x", "y")]
    front, rear = physics["wheels"][0], physics["wheels"][2]
    values += [front["radius"], front["damping_rate"], front["max_steer_angle"], front["max_brake_torque"],
               rear["max_handbrake_torque"], front["lat_stiff_max_load"], front["lat_stiff_value"],
               front["long_stiff_value"], front["tire_friction"]]
    inputs = values + [float(recording[0]["speed"]), len(recording), drag_coefficient, drag_area, "replay"]
    inputs += [value for row in recording for value in (row["throttle"], row["brake"], row["steer"])]
    result = subprocess.run([str(executable)], input=" ".join(map(str, inputs)), text=True,
                            capture_output=True, check=True)
    lines = []
    for line in result.stdout.splitlines():
        fields = next(csv.reader([line]))
        if fields == ["step", *FIELDS] or len(fields) == 5 and fields[0].isdigit():
            lines.append(line)
    return list(csv.DictReader(io.StringIO("\n".join(lines))))


def read_recording(path, episode):
    with Path(path).open(newline="", encoding="utf-8") as stream:
        rows = [row for row in csv.DictReader(stream) if row["episode"] == episode]
    if not rows:
        raise ValueError(f"No recorded rows for episode {episode!r}")
    rows.sort(key=lambda row: int(row["step"]))
    if not math.isfinite(float(rows[0]["dt"])) or float(rows[0]["dt"]) <= 0:
        raise ValueError("Recorded timestep must be finite and positive")
    if float(rows[0]["dt"]) != 0.05:
        raise ValueError("Standalone replay timestep must be 0.05 seconds")
    for index, row in enumerate(rows):
        if int(row["step"]) != index:
            raise ValueError("Recorded steps must be contiguous and start at zero")
        if index and float(row["dt"]) != float(rows[0]["dt"]):
            raise ValueError("Recorded timestep must be constant")
        if not all(math.isfinite(float(row[field])) for field in ("x", "y", "yaw", "speed", "throttle", "brake", "steer", "next_x", "next_y", "next_yaw", "next_speed")):
            raise ValueError("Recording contains non-finite values")
    return rows


def read_simulation(path):
    with Path(path).open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if not rows or tuple(rows[0]) != ("step", *FIELDS):
        raise ValueError("Simulation CSV must contain step,x_m,y_m,yaw_rad,speed_m_per_s")
    for index, row in enumerate(rows):
        if int(row["step"]) != index or not all(math.isfinite(float(row[field])) for field in FIELDS):
            raise ValueError("Simulation steps must be contiguous and values finite")
    return rows


def compare(recording, simulation):
    if len(recording) != len(simulation):
        raise ValueError(f"Step count mismatch: recording={len(recording)}, simulation={len(simulation)}")
    x0, y0, yaw0 = (float(recording[0][field]) for field in ("x", "y", "yaw"))
    cosine, sine = math.cos(yaw0), math.sin(yaw0)
    errors = {field: [] for field in FIELDS}
    for ref, sim in zip(recording, simulation):
        dx, dy = float(ref["next_x"]) - x0, float(ref["next_y"]) - y0
        target = ((dx * cosine + dy * sine), (dx * sine - dy * cosine),
                  -math.atan2(math.sin(float(ref["next_yaw"]) - yaw0), math.cos(float(ref["next_yaw"]) - yaw0)),
                  float(ref["next_speed"]))
        for field, expected in zip(FIELDS, target):
            difference = float(sim[field]) - expected
            errors[field].append(math.atan2(math.sin(difference), math.cos(difference)) if field == "yaw_rad" else difference)
    return {field: {"rmse": math.sqrt(sum(value * value for value in values) / len(values)),
                    "max_abs": max(map(abs, values))} for field, values in errors.items()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("recording", type=Path)
    parser.add_argument("simulation", type=Path)
    parser.add_argument("episode")
    args = parser.parse_args()
    recording = read_recording(args.recording, args.episode)
    simulation = read_simulation(args.simulation)
    controls = [(float(row["throttle"]), float(row["brake"]), float(row["steer"])) for row in recording]
    print(json.dumps({"episode": args.episode, "steps": len(recording), "dt": float(recording[0]["dt"]),
                      "controls": controls, "errors": compare(recording, simulation)}, indent=2))


if __name__ == "__main__":
    main()
