import base64
import csv
import json
from pathlib import Path

import numpy as np

from centerline_map import geometry, load_mesh


def packed(array):
    return base64.b64encode(np.asarray(array, dtype="<f4").tobytes()).decode("ascii")


def strip(a, b):
    return np.stack((a, np.roll(a, -1, axis=0), np.roll(b, -1, axis=0),
                     a, np.roll(b, -1, axis=0), b), axis=1).reshape(-1, 3)


def markers(center):
    distance = np.linalg.norm(np.roll(center[:, :2], -1, axis=0) - center[:, :2], axis=1)
    cumulative = np.concatenate(([0], np.cumsum(distance)))
    locations = np.arange(0, cumulative[-1], 75.0)
    indices = np.searchsorted(cumulative, locations, side="right") - 1
    fraction = (locations - cumulative[indices]) / distance[indices]
    next_indices = (indices + 1) % len(center)
    middle = center[indices] * (1 - fraction[:, None]) + center[next_indices] * fraction[:, None]
    direction = center[next_indices] - center[indices]
    direction /= np.linalg.norm(direction, axis=1)[:, None]
    side = np.column_stack((-direction[:, 1], direction[:, 0], np.zeros(len(direction)))) * 0.1
    a, b = middle + side, middle - side
    a[:, 2] += 0.02
    b[:, 2] += 0.02
    return np.stack((a, a + direction * 5, b + direction * 5,
                     a, b + direction * 5, b), axis=1).reshape(-1, 3)


def main():
    root = Path(__file__).resolve().parent.parent
    with np.load(root / "ROAR_PY/roar_py_carla/roar_py_carla/assets/waypoints/Monza.npz") as data:
        center = data["locations"].copy()
    center[:, 2] = 0
    origin = center[0].copy()
    center -= origin
    left, right, left_top, right_top = geometry(center, 6, 3)
    mesh = root / "opus_work/build/tesla_mesh/Game/Carla/Static/Vehicles/4Wheeled/Tesla/SM_TeslaM3_v2.psk"
    points, triangles = load_mesh(mesh)
    with (root / "monza_research/baseline_trajectory.csv").open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    xy = np.array([[float(row["x"]), -float(row["y"])] for row in rows]) - origin[:2]
    nearest = np.concatenate([np.argmin(((part[:, None, :] - center[None, :, :2]) ** 2).sum(axis=2), axis=1)
                              for part in np.array_split(xy, 128)])
    poses = np.column_stack((xy, center[nearest, 2], [-float(row["yaw"]) for row in rows]))
    if not len(poses) or not np.isfinite(poses).all() or any(float(row["dt"]) != 0.05 for row in rows):
        raise ValueError("Invalid recorded trajectory")
    scene = {"road": packed(strip(left, right)), "markers": packed(markers(center)), "left": packed(strip(left, left_top)),
             "right": packed(strip(right, right_top)), "car": packed(points[triangles].reshape(-1, 3)),
             "poses": packed(poses), "camera_back": float(points[:, 0].max() - points[:, 0].min()),
             "camera_up": float((points[:, 2].max() - points[:, 2].min()) * 1.5)}
    template = (Path(__file__).parent / "track_viewer.html").read_text(encoding="utf-8")
    output = root / "opus_work/build/centerline_map/viewer.html"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(template.replace("__SCENE__", json.dumps(scene)), encoding="utf-8")
    print(output)


if __name__ == "__main__":
    main()
