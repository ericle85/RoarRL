import json
from pathlib import Path

import matplotlib
import numpy as np
from scipy.spatial import ConvexHull

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Patch, Polygon

from centerline_map import load_mesh


def main():
    here = Path(__file__).resolve().parent
    data = json.loads((here / "data/tesla_blueprint.json").read_text(encoding="utf-8"))
    body = data["assets"]["TeslaPhysicsAsset"]["SkeletalBodySetup_0 (SkeletalBodySetup)"]
    hull = body["AggGeom"]["ConvexElems"][0]["VertexData"]
    vertices = np.array([[v[axis] for axis in ("X", "Y", "Z")] for v in hull]) / 100
    mesh_path = here / "build/tesla_mesh/Game/Carla/Static/Vehicles/4Wheeled/Tesla/SM_TeslaM3_v2.psk"
    mesh, faces = load_mesh(mesh_path)
    if vertices.shape != (58, 3) or not np.isfinite(vertices).all():
        raise ValueError("Invalid Tesla collision vertices")
    fig, axes = plt.subplots(1, 3, figsize=(15, 5), constrained_layout=True)
    for ax, (x, y, title, xlabel, ylabel) in zip(axes, (
        (0, 1, "Top view", "Length (m)", "Width (m)"),
        (1, 2, "Front / rear view", "Width (m)", "Height (m)"),
        (0, 2, "Side view", "Length (m)", "Height (m)"),
    )):
        ax.add_collection(PolyCollection(mesh[faces][:, :, [x, y]], facecolor="#b8c0ca", edgecolor="none"))
        projected = vertices[:, [x, y]]
        polygon = projected[ConvexHull(projected).vertices]
        ax.add_patch(Polygon(polygon, closed=True, facecolor="#e86b45", edgecolor="#b32c14", alpha=0.5, linewidth=2))
        ax.autoscale_view()
        ax.set_aspect("equal")
        ax.set(title=title, xlabel=xlabel, ylabel=ylabel)
        ax.grid(alpha=0.25)
    fig.legend(handles=[Patch(facecolor="#b8c0ca", label="Visual car mesh"),
                        Patch(facecolor="#e86b45", alpha=0.5, edgecolor="#b32c14", label="Packaged chassis convex hull")],
               loc="outside lower center", ncol=2)
    output = here / "build/centerline_map/tesla_collision_shape.png"
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160)
    print(output)


if __name__ == "__main__":
    main()
