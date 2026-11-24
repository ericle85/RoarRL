import csv
import json
from pathlib import Path

import numpy as np

from fit import features, yaw_features


def advance(state, control, dt, acceleration_coefficients, yaw_coefficients):
    x, y, yaw, speed = state
    throttle, brake, steer = control
    acceleration = features(*(np.array([value]) for value in (speed, throttle, brake, steer)))[0] @ acceleration_coefficients
    yaw_rate = yaw_features(np.array([speed]), np.array([steer]))[0] @ yaw_coefficients
    return np.array([x + speed * np.cos(yaw) * dt, y + speed * np.sin(yaw) * dt,
                     (yaw + yaw_rate * dt + np.pi) % (2 * np.pi) - np.pi,
                     max(0.0, speed + acceleration * dt)])


def main():
    directory = Path(__file__).resolve().parent
    with (directory / "baseline_trajectory.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    fit = json.loads((directory / "fit.json").read_text(encoding="utf-8"))
    acceleration = np.asarray(fit["acceleration_coefficients"])
    yaw = np.asarray(fit["yaw_rate_coefficients"])
    states = np.array([[float(row[key]) for key in ("x", "y", "yaw", "speed")] for row in rows])
    next_states = np.array([[float(row[key]) for key in ("next_x", "next_y", "next_yaw", "next_speed")] for row in rows])
    controls = np.array([[float(row[key]) for key in ("throttle", "brake", "steer")] for row in rows])
    dt = float(rows[0]["dt"])
    results = {}
    for seconds in (0.05, 1.0, 5.0):
        steps = round(seconds / dt)
        position_errors = []
        speed_errors = []
        for start in range(0, len(rows) - steps + 1, 1 if steps == 1 else 20):
            prediction = states[start].copy()
            for index in range(start, start + steps):
                prediction = advance(prediction, controls[index], dt, acceleration, yaw)
            actual = next_states[start + steps - 1]
            position_errors.append(float(np.linalg.norm(prediction[:2] - actual[:2])))
            speed_errors.append(float(prediction[3] - actual[3]))
        results[str(seconds)] = {"samples": len(position_errors),
                                 "position_rmse_m": float(np.sqrt(np.mean(np.square(position_errors)))),
                                 "position_median_m": float(np.median(position_errors)),
                                 "speed_rmse_m_per_s": float(np.sqrt(np.mean(np.square(speed_errors))))}
    result = {"method": "open-loop replay of recorded CARLA controls, reset to CARLA state at each window", "windows_seconds": results,
              "recorded_steps": len(rows), "recorded_simulated_seconds": len(rows) * dt,
              "maximum_recorded_speed_m_per_s": float(np.max(states[:, 3]))}
    (directory / "baseline_comparison.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
