import csv
import json
from pathlib import Path

import numpy as np


def features(speed, throttle, brake, steer):
    return np.column_stack((np.ones_like(speed), throttle, brake, speed, speed * speed, throttle * speed, np.abs(steer) * speed))


def yaw_features(speed, steer):
    return np.column_stack((speed * steer, speed * steer * np.abs(steer)))


def main():
    directory = Path(__file__).resolve().parent
    with (directory / "trajectories.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    values = {key: np.array([float(row[key]) for row in rows]) for key in (
        "speed", "next_speed", "yaw", "next_yaw", "throttle", "brake", "steer", "dt"
    )}
    episode = np.array([row["episode"] for row in rows])
    test = np.isin(episode, ("brake_half", "right_small"))
    speed = values["speed"]
    acceleration = (values["next_speed"] - speed) / values["dt"]
    yaw_delta = (values["next_yaw"] - values["yaw"] + np.pi) % (2 * np.pi) - np.pi
    yaw_rate = yaw_delta / values["dt"]
    x = features(speed, values["throttle"], values["brake"], values["steer"])
    y = yaw_features(speed, values["steer"])
    valid = (np.abs(acceleration) < 20) & (np.abs(yaw_rate) < 3)
    yaw_valid = valid & (speed > 1)
    acceleration_coefficients = np.linalg.lstsq(x[~test & valid], acceleration[~test & valid], rcond=None)[0]
    yaw_coefficients = np.linalg.lstsq(y[~test & yaw_valid], yaw_rate[~test & yaw_valid], rcond=None)[0]
    acceleration_error = acceleration[test & valid] - x[test & valid] @ acceleration_coefficients
    yaw_error = yaw_rate[test & yaw_valid] - y[test & yaw_valid] @ yaw_coefficients
    result = {
        "training_episodes": sorted(set(episode[~test])),
        "test_episodes": sorted(set(episode[test])),
        "filter": "absolute acceleration < 20 m/s^2 and absolute yaw rate < 3 rad/s; yaw additionally requires speed > 1 m/s",
        "excluded_transitions": int((~valid).sum()),
        "acceleration_features": ["constant", "throttle", "brake", "speed", "speed_squared", "throttle_speed", "absolute_steer_speed"],
        "acceleration_coefficients": acceleration_coefficients.tolist(),
        "yaw_rate_features": ["speed_steer", "speed_steer_absolute_steer"],
        "yaw_rate_coefficients": yaw_coefficients.tolist(),
        "test_acceleration_rmse_m_per_s2": float(np.sqrt(np.mean(acceleration_error ** 2))),
        "test_yaw_rate_rmse_rad_per_s": float(np.sqrt(np.mean(yaw_error ** 2))),
        "test_acceleration_samples": int(acceleration_error.size),
        "test_yaw_samples": int(yaw_error.size),
    }
    if not np.isfinite(list(acceleration_coefficients) + list(yaw_coefficients)).all():
        raise ValueError("Fit produced non-finite coefficients")
    (directory / "fit.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
