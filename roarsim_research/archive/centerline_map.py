import struct
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


def geometry(center, half_width, height):
    if center.ndim != 2 or center.shape[1] != 3 or len(center) < 3 or not np.isfinite(center).all():
        raise ValueError("Expected at least three finite 3D centerline points")
    if not np.isfinite([half_width, height]).all() or min(half_width, height) <= 0:
        raise ValueError("Width and wall height must be positive and finite")
    tangent = np.roll(center[:, :2], -1, axis=0) - np.roll(center[:, :2], 1, axis=0)
    lengths = np.linalg.norm(tangent, axis=1)
    if np.any(lengths < 1e-9):
        raise ValueError("Centerline contains a degenerate tangent")
    normal = np.column_stack((-tangent[:, 1], tangent[:, 0])) / lengths[:, None]
    offset = np.column_stack((normal * half_width, np.zeros(len(center))))
    left, right = center + offset, center - offset
    return left, right, left + [0, 0, height], right + [0, 0, height]


def write_obj(path, edges):
    left, right, left_top, right_top = edges
    n = len(left)
    with path.open("w", encoding="utf-8") as output:
        for vertex in np.concatenate(edges):
            output.write("v {:.9f} {:.9f} {:.9f}\n".format(*vertex))
        for group, first, second in (("road", 0, 1), ("left_wall", 0, 2), ("right_wall", 1, 3)):
            output.write(f"g {group}\n")
            for i in range(n):
                j = (i + 1) % n
                a, b, c, d = first * n + i + 1, first * n + j + 1, second * n + j + 1, second * n + i + 1
                output.write(f"f {a} {b} {c}\nf {a} {c} {d}\n")


def load_mesh(path):
    data = path.read_bytes()
    chunks = {}
    position = 0
    while position + 32 <= len(data):
        name, _, size, count = struct.unpack_from("<20siii", data, position)
        position += 32
        end = position + size * count
        if size < 0 or count < 0 or end > len(data):
            raise ValueError("Invalid mesh chunk")
        chunks[name.rstrip(b"\0")] = (data[position:end], size, count)
        position = end
    points, size, count = chunks[b"PNTS0000"]
    if size != 12:
        raise ValueError("Unsupported point format")
    points = np.frombuffer(points, dtype="<f4").reshape(count, 3).astype(float) / 100
    wedges, size, count = chunks[b"VTXW0000"]
    if size != 16:
        raise ValueError("Unsupported wedge format")
    wedges = np.frombuffer(wedges, dtype=np.dtype({"names": ["point"], "formats": ["<u4"], "itemsize": 16}))["point"]
    faces, size, count = chunks[b"FACE0000"]
    if size != 12:
        raise ValueError("Unsupported face format")
    faces = np.frombuffer(faces, dtype=np.dtype({"names": ["wedges"], "formats": [("<u2", 3)], "itemsize": 12}))["wedges"]
    if not np.isfinite(points).all() or np.any(wedges >= len(points)) or np.any(faces >= len(wedges)):
        raise ValueError("Invalid mesh indices or coordinates")
    return points, wedges[faces]


def render(path, center, edges, mesh):
    left, right, left_top, right_top = edges
    fig = plt.figure(figsize=(14, 9), constrained_layout=True)
    ax = fig.add_subplot(121)
    road = np.stack((left[:, :2], np.roll(left[:, :2], -1, axis=0),
                     np.roll(right[:, :2], -1, axis=0), right[:, :2]), axis=1)
    ax.add_collection(PolyCollection(road, facecolors="#9aa4b2", edgecolors="none"))
    for line, color, label in ((left, "#d64545", "Left wall"), (right, "#3377bb", "Right wall")):
        closed = np.vstack((line, line[0]))
        ax.plot(closed[:, 0], closed[:, 1], color=color, linewidth=1, label=label)
    closed = np.vstack((center, center[0]))
    ax.plot(closed[:, 0], closed[:, 1], "w--", linewidth=0.6, label="Centerline")
    ax.scatter(*center[0, :2], color="#22a46f", s=35, zorder=3, label="Start")
    ax.autoscale_view()
    ax.set_aspect("equal")
    ax.set(xlabel="X (m)", ylabel="Y (m)", title="Monza: top view")
    ax.legend(loc="best")
    ax.grid(alpha=0.2)
    ax3 = fig.add_subplot(122, projection="3d")
    count = min(8, len(center) - 1)
    for bottom, top, color in ((left, left_top, "#d64545"), (right, right_top, "#3377bb")):
        faces = [[bottom[i], bottom[i + 1], top[i + 1], top[i]] for i in range(count)]
        ax3.add_collection3d(Poly3DCollection(faces, facecolor=color, alpha=0.55, edgecolor="none"))
    faces = [[left[i], left[i + 1], right[i + 1], right[i]] for i in range(count)]
    ax3.add_collection3d(Poly3DCollection(faces, facecolor="#9aa4b2", alpha=0.7, edgecolor="none"))
    i = count // 2
    direction = center[i + 1, :2] - center[i - 1, :2]
    direction /= np.linalg.norm(direction)
    side = np.array([-direction[1], direction[0]])
    points, triangles = mesh
    vertices = np.column_stack((center[i, :2] + points[:, :1] * direction + points[:, 1:2] * side,
                                center[i, 2] + points[:, 2]))
    ax3.add_collection3d(Poly3DCollection(vertices[triangles], facecolor="#303c4d", edgecolor="none"))
    points = np.concatenate((left[:count + 1], right[:count + 1], left_top[:count + 1], right_top[:count + 1]))
    lo, hi = points.min(axis=0), points.max(axis=0)
    ax3.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), zlim=(lo[2] - 1, hi[2] + 1),
            xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)", title="Start area: vertical walls")
    ax3.set_box_aspect((hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2] + 2))
    fig.savefig(path, dpi=160)
    plt.close(fig)


def render_cross_section(path, mesh):
    points, triangles = mesh
    fig, (top, cross) = plt.subplots(1, 2, figsize=(14, 6), constrained_layout=True)
    top.set_facecolor("#cbd1d8")
    top.axvline(-6, color="#d64545", linewidth=3, label="Left wall")
    top.axvline(6, color="#3377bb", linewidth=3, label="Right wall")
    top.axvline(0, color="white", linestyle="--", label="Centerline")
    top.add_collection(PolyCollection(points[triangles][:, :, [1, 0]], facecolor="#303c4d", edgecolor="none"))
    top.set(xlim=(-8, 8), ylim=(-8, 8), xlabel="Distance from centerline (m)", ylabel="Along track (m)", title="Bird's-eye view")
    top.set_aspect("equal")
    top.legend(loc="upper right")
    top.grid(alpha=0.2)
    cross.axhline(0, color="#666e78", linewidth=3, label="Track surface")
    cross.plot([-6, -6], [0, 3], color="#d64545", linewidth=3)
    cross.plot([6, 6], [0, 3], color="#3377bb", linewidth=3)
    cross.axvline(0, color="#999999", linestyle="--", linewidth=1)
    cross.add_collection(PolyCollection(points[triangles][:, :, [1, 2]], facecolor="#303c4d", edgecolor="none"))
    cross.set(xlim=(-7, 7), ylim=(-0.5, 4), xlabel="Distance from centerline (m)", ylabel="Height above track (m)", title="Track cross-section")
    cross.set_aspect("equal")
    cross.grid(alpha=0.2)
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main():
    root = Path(__file__).resolve().parent.parent
    source = root / "ROAR_PY/roar_py_carla/roar_py_carla/assets/waypoints/Monza.npz"
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else root / "opus_work/build/centerline_map"
    out.mkdir(parents=True, exist_ok=True)
    with np.load(source) as data:
        center = data["locations"].copy()
    center[:, 2] = 0
    edges = geometry(center, 6.0, 3.0)
    assert np.allclose(np.linalg.norm(edges[0][:, :2] - center[:, :2], axis=1), 6.0)
    assert np.allclose(edges[2] - edges[0], [0, 0, 3])
    write_obj(out / "monza_centerline.obj", edges)
    mesh = root / "opus_work/build/tesla_mesh/Game/Carla/Static/Vehicles/4Wheeled/Tesla/SM_TeslaM3_v2.psk"
    tesla = load_mesh(mesh)
    render(out / "monza_centerline.png", center, edges, tesla)
    render_cross_section(out / "monza_cross_section.png", tesla)
    print(out.resolve())


if __name__ == "__main__":
    main()
