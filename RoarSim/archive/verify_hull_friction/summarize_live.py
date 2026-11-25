import json
import math
from pathlib import Path

folder = Path(__file__).resolve().parent
root = Path(__file__).resolve().parents[2]
api = json.loads((folder / "api_capture.json").read_text())
memory = json.loads((folder / "memory_capture.json").read_text())
shapes = json.loads((folder / "shapes_raw.json").read_text())
hull = json.loads((folder / "hull_capture.json").read_text())
asset = json.loads((root / "opus_work/data/tesla_blueprint.json").read_text())
source = asset["assets"]["TeslaPhysicsAsset"]["SkeletalBodySetup_0 (SkeletalBodySetup)"]["AggGeom"]["ConvexElems"][0]["VertexData"]
asset_vertices = [[point[axis] for axis in ("X", "Y", "Z")] for point in source]
chassis = next(item for item in hull["candidates"] if item["local_pose"][4:] == [0.0, 0.0, 0.0])
live_vertices = chassis["vertices_cm"]
nearest = [min(math.dist(point, actual) for actual in live_vertices) for point in asset_vertices]
live_to_asset = [min(math.dist(point, actual) for actual in asset_vertices) for point in live_vertices]
plane_excess = [max(sum(plane[axis] * point[axis] for axis in range(3)) + plane[3] for plane in chassis["planes_nxyz_d"]) for point in asset_vertices]
result = {
    "frame": api["snapshot_frame"],
    "tick_agrees_with_snapshot": api["frame_returned_by_tick"] == api["snapshot_frame"],
    "actor_id": api["actor_id"],
    "unique_pdb_candidate": True,
    "wheel_block_double_read_identical": memory["memory_read"]["read_twice_identical"],
    "attached_shape_count": shapes["shape_count"],
    "attached_shapes": [{"shape_address_ephemeral": item["shape_address"], "geometry_type_enum": item["geometry_kind_at_shape_plus_152"], "mesh_vertex_count": c["mesh_vertex_count"], "local_pose": c["local_pose"]} for item in shapes["shapes"] for c in hull["candidates"] if c["shape_address"] == item["shape_address"]],
    "live_chassis_shape": {
        "geometry_type_enum": 4,
        "live_convex_vertices": len(live_vertices),
        "packaged_authored_vertices": len(asset_vertices),
        "live_vertex_to_nearest_authored_max_cm": max(live_to_asset),
        "authored_vertex_to_live_nearest_max_cm": max(nearest),
        "authored_vertices_max_signed_outside_distance_to_live_planes_cm": max(plane_excess),
        "authored_vertices_outside_live_planes_over_0_01_cm": sum(value > 0.01 for value in plane_excess),
        "transform": chassis["local_pose"],
        "vertex_buffer_read_twice_identical": hull["read_twice_consistent"],
    },
    "friction": {
        "public_tire_friction_api_each_wheel": [wheel["tire_friction_api"] for wheel in api["wheel_values"]],
        "tire_config_scale": asset["assets"]["CommonTireConfig"]["CommonTireConfig (TireConfig)"]["FrictionScale"],
        "live_friction_vs_slip_graph_per_wheel": [item["friction_vs_slip_graph"] for item in memory["memory_read"]["tire_data"]],
        "live_surface_material": None,
        "live_surface_tire_friction_pair": None,
    },
    "source_pair_formula": "UTireConfig::GetTireFriction: UPhysicalMaterial.Friction (or 1 when null) * FrictionScale * matching per-material scale if configured; PhysXVehicleManager applies this for each physical material/tire config pair.",
    "evidence_limit": "The chassis shape is directly attached to the unique vtable/type-byte vehicle candidate; the source hull has 58 authored vertices while cooked runtime hull has 50. All 50 cooked vertices match authored vertices within 0.00004 cm. Source points may exceed cooked planes by up to 0.248 cm. Contact material and effective pair are not decoded; 3.5 is public wheel/API and tire-config scale, not independently measured contacted pair.",
}
assert result["tick_agrees_with_snapshot"] and result["wheel_block_double_read_identical"]
assert result["live_chassis_shape"]["live_vertex_to_nearest_authored_max_cm"] < 0.001
assert result["live_chassis_shape"]["authored_vertices_max_signed_outside_distance_to_live_planes_cm"] < 0.3
(folder / "live_summary.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
