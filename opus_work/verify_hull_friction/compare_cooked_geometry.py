import json
import math
from pathlib import Path

from scipy.spatial import ConvexHull

folder = Path(__file__).resolve().parent
live_capture = json.loads((folder / "hull_capture.json").read_text())
standalone_capture = json.loads((folder / "standalone_cooked_hull.json").read_text())
api_capture = json.loads((folder / "api_capture.json").read_text())
live = next(item for item in live_capture["candidates"] if item["local_pose"][4:] == [0.0, 0.0, 0.0])
live_points = [[point[1] / 100, point[2] / 100, point[0] / 100] for point in live["vertices_cm"]]
standalone_points = standalone_capture["vertices_snippet_m_xyz"]
live_hull = ConvexHull(live_points)
standalone_hull = ConvexHull(standalone_points)

def closest_on_triangle(point, a, b, c):
    ab = [b[i] - a[i] for i in range(3)]
    ac = [c[i] - a[i] for i in range(3)]
    ap = [point[i] - a[i] for i in range(3)]
    d1 = sum(ab[i] * ap[i] for i in range(3))
    d2 = sum(ac[i] * ap[i] for i in range(3))
    if d1 <= 0 and d2 <= 0:
        return a
    bp = [point[i] - b[i] for i in range(3)]
    d3 = sum(ab[i] * bp[i] for i in range(3))
    d4 = sum(ac[i] * bp[i] for i in range(3))
    if d3 >= 0 and d4 <= d3:
        return b
    vc = d1 * d4 - d3 * d2
    if vc <= 0 and d1 >= 0 and d3 <= 0:
        t = d1 / (d1 - d3)
        return [a[i] + t * ab[i] for i in range(3)]
    cp = [point[i] - c[i] for i in range(3)]
    d5 = sum(ab[i] * cp[i] for i in range(3))
    d6 = sum(ac[i] * cp[i] for i in range(3))
    if d6 >= 0 and d5 <= d6:
        return c
    vb = d5 * d2 - d1 * d6
    if vb <= 0 and d2 >= 0 and d6 <= 0:
        t = d2 / (d2 - d6)
        return [a[i] + t * ac[i] for i in range(3)]
    va = d3 * d6 - d5 * d4
    if va <= 0 and d4 - d3 >= 0 and d5 - d6 >= 0:
        t = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return [b[i] + t * (c[i] - b[i]) for i in range(3)]
    denominator = 1 / (va + vb + vc)
    v = vb * denominator
    w = vc * denominator
    return [a[i] + ab[i] * v + ac[i] * w for i in range(3)]

def point_to_hull_distance(point, points, hull):
    if max(sum(normal[i] * point[i] for i in range(3)) + offset for normal, offset in zip(hull.equations[:, :3], hull.equations[:, 3])) <= 1e-10:
        return 0.0
    return min(math.dist(point, closest_on_triangle(point, *(points[index] for index in facet))) for facet in hull.simplices)

def directed(source, target, target_hull):
    distances = [point_to_hull_distance(point, target, target_hull) for point in source]
    return {"max_m": max(distances), "rms_m": math.sqrt(sum(distance * distance for distance in distances) / len(distances)), "count": len(distances)}

def bounds(points):
    return {axis: [min(point[index] for point in points), max(point[index] for point in points)] for index, axis in enumerate(("snippet_x_CARLA_Y_m", "snippet_y_CARLA_Z_m", "snippet_z_CARLA_X_m"))}

live_to_standalone = directed(live_points, standalone_points, standalone_hull)
standalone_to_live = directed(standalone_points, live_points, live_hull)
result = {
    "live_basis_conversion": "CARLA/Unreal (X forward, Y right, Z up), cm -> snippet (X right, Y up, Z forward), m: [Y/100,Z/100,X/100]",
    "shape_transform_and_geometry_scale": "Live chassis shape local pose is identity and convex geometry scale is identity; standalone mesh geometry uses identity scale. Both hulls compared in local chassis coordinates.",
    "live_vertex_count": len(live_points),
    "standalone_cooked_vertex_count": len(standalone_points),
    "live_to_standalone_spatial_distance": live_to_standalone,
    "standalone_to_live_spatial_distance": standalone_to_live,
    "symmetric_hausdorff_m": max(live_to_standalone["max_m"], standalone_to_live["max_m"]),
    "symmetric_vertex_rms_m": math.sqrt((sum(point_to_hull_distance(point, standalone_points, standalone_hull) ** 2 for point in live_points) + sum(point_to_hull_distance(point, live_points, live_hull) ** 2 for point in standalone_points)) / (len(live_points) + len(standalone_points))),
    "live_bounds_m": bounds(live_points),
    "standalone_bounds_m": bounds(standalone_points),
    "live_convex_hull_volume_m3": float(live_hull.volume),
    "standalone_convex_hull_volume_m3": float(standalone_hull.volume),
    "volume_difference_m3": float(standalone_hull.volume - live_hull.volume),
    "volume_difference_percent_of_live": float((standalone_hull.volume - live_hull.volume) / live_hull.volume * 100),
    "cooking_note": "Standalone uses PhysX 3.4 PxCookingParams(PxTolerancesScale()) and PxConvexFlag::eCOMPUTE_CONVEX; live geometry is already cooked by Monza/Unreal from packaged asset and the precise cooking settings for that asset are not recovered here. Both outputs are compared as spatial solids; this does not prove identical cooking options.",
    "no_comparison_tolerance_applied": True,
    "live_frame": api_capture["snapshot_frame"],
    "distance_method": "ConvexHull triangulates each cooked vertex set. For each vertex in each direction, distance to the opposing convex solid is zero if inside; otherwise the minimum Euclidean distance to its boundary triangles. For convex polytopes, directed Hausdorff maximum occurs at a vertex; RMS is vertex-sampled and is not area-weighted.",
    "approximation": "SciPy ConvexHull's double-precision triangulation of float32 cooked vertices; triangle closest-point calculations; no surface-area weighting. Distances reflect captured hull vertices and do not include any separately applied body transform.",
}
assert len(live_points) >= 4 and len(standalone_points) >= 4
assert all(math.isfinite(result[key]) for key in ("symmetric_hausdorff_m", "symmetric_vertex_rms_m", "volume_difference_m3"))
(folder / "cooked_geometry_comparison.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
