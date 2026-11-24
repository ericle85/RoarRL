import csv
import io
import json
import math
import subprocess
from pathlib import Path


def standalone_inputs(physics):
    fields = ("mass", "max_rpm", "moi", "damping_rate_full_throttle", "damping_rate_zero_throttle_clutch_engaged",
              "damping_rate_zero_throttle_clutch_disengaged", "gear_switch_time", "clutch_strength", "final_ratio")
    values = [physics[field] for field in fields] + [physics["forward_gears"][0]["ratio"]]
    values += [point[axis] for point in physics["torque_curve"] for axis in ("x", "y")]
    front, rear = physics["wheels"][0], physics["wheels"][2]
    values += [front["radius"], front["damping_rate"], front["max_steer_angle"], front["max_brake_torque"],
               rear["max_handbrake_torque"], front["lat_stiff_max_load"], front["lat_stiff_value"],
               front["long_stiff_value"], front["tire_friction"]]
    return values


def run_standalone(directory, values, start_speed, steps, drag_coefficient, drag_area):
    run = subprocess.run([str(directory / "physx_tesla")],
                         input=" ".join(map(str, values + [start_speed, steps, drag_coefficient, drag_area])),
                         text=True, capture_output=True, check=True)
    lines = [line for line in run.stdout.splitlines() if line == "step,speed_m_per_s" or line[:1].isdigit()]
    return [float(row["speed_m_per_s"]) for row in csv.DictReader(io.StringIO("\n".join(lines)))]


def load(directory, episode):
    physics = json.loads((directory / "tesla_model3_physics.json").read_text(encoding="utf-8"))
    with (directory / "trajectories.csv").open(newline="", encoding="utf-8") as stream:
        return physics, [row for row in csv.DictReader(stream) if row["episode"] == episode]


def main():
    directory = Path(__file__).resolve().parent
    physics, baseline = load(directory, "accelerate_full")
    standalone = run_standalone(directory, standalone_inputs(physics), 0, 180, 0, 0)
    rows = standalone
    if len(rows) != 180 or len(baseline) != len(rows):
        raise ValueError("Incomplete standalone or CARLA trajectory")
    reference = [float(row["next_speed"]) for row in baseline]
    if not all(math.isfinite(value) for value in standalone) or max(standalone) <= 0.1:
        raise ValueError("Standalone vehicle did not move correctly")
    output = {"test": "flat-plane full-throttle acceleration", "steps": len(rows), "step_seconds": 0.05,
              "standalone_physics_substep_seconds": 0.01,
              "carla_episode": "accelerate_full",
              "speed_rmse_m_per_s": math.sqrt(sum((a - b) ** 2 for a, b in zip(standalone, reference)) / len(rows)),
              "standalone_final_speed_m_per_s": standalone[-1], "carla_final_speed_m_per_s": reference[-1],
              "standalone_peak_speed_m_per_s": max(standalone), "carla_peak_speed_m_per_s": max(reference),
              "limitations": "The plane, chassis geometry, center of mass, suspension, differential, drag, input behavior and friction mapping are not matched or fully verified; this is a partial-parameter diagnostic, not equivalence validation."}
    (directory / "tesla_acceleration_comparison.json").write_text(json.dumps(output, indent=2) + "\n", encoding="utf-8")
    with (directory / "tesla_acceleration.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("step", "standalone_speed_m_per_s", "carla_speed_m_per_s"))
        writer.writerows((index, standalone[index], reference[index]) for index in range(len(rows)))
    print(json.dumps(output, indent=2))


if __name__ == "__main__":
    main()
