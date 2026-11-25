import json
import math
from pathlib import Path

root = Path(__file__).resolve().parents[3]
directory = Path(__file__).resolve().parent
capture = json.loads((directory / "memory_capture.json").read_text())
api = capture["tick"]
memory = capture["memory_read"]
setup = json.loads((root / "roarsim_research" / "pipelines" / "vehicle_setup_tesla" / "tesla_setup.json").read_text())
physics = json.loads((root / "monza_research" / "tesla_model3_physics.json").read_text())
anchors = setup["wheel_attachment_anchors"]["points"]
names = [point["wheel"] for point in anchors]
root_local = capture["source_frames"]["root_local_positions_from_live_memory_carla_cm"]
anchor_deltas = {
    name: [root_local[index][axis] - anchors[index]["anchor_unreal_m"][axis] * 100 for axis in range(3)]
    for index, name in enumerate(names)
}
anchor_max_error_cm = max(abs(value) for vector in anchor_deltas.values() for value in vector)
yaw = math.radians(api["transform"]["rotation_deg"][1])
local_com = memory["body2actor_position_cm_xyz"]
actor_location_cm = [value * 100 for value in api["transform"]["location_m"]]
predicted_body2world_cm = [
    actor_location_cm[0] + math.cos(yaw) * local_com[0] - math.sin(yaw) * local_com[1],
    actor_location_cm[1] + math.sin(yaw) * local_com[0] + math.cos(yaw) * local_com[1],
    actor_location_cm[2] + local_com[2],
]
body2world_errors_cm = [predicted_body2world_cm[index] - memory["body2world_position_cm_xyz"][index] for index in range(3)]
wheel_memory = memory["wheel_data"]
tire_memory = memory["tire_data"]
suspension_memory = memory["suspension_data"]
result = {
    "frame": api["snapshot_frame"],
    "tick_id_matches_snapshot": api["frame_returned_by_tick"] == api["snapshot_frame"],
    "delta_seconds": api["delta_seconds"],
    "sync_note": "hold_capture.py enables synchronous mode with a 0.05 s fixed delta, ticks once, records the snapshot frame, then requests no more ticks while read_memory.py captures the process.",
    "vehicle_identity_note": "One Tesla actor was spawned (actor id %s) and one PDB-vtable/type-byte candidate was found. Actor pointer and process addresses are ephemeral; actor pointer association is supported by the unique candidate and body2World pose relation, not an API actor-pointer mapping." % api["actor_id"],
    "live_memory_pose": {
        "frame": "Monza UE4/CARLA PhysX local/world left-handed axes X-forward, Y-right, Z-up; centimeters.",
        "body2Actor_com_quaternion_xyzw": memory["body2actor_quaternion_xyzw"],
        "body2Actor_com_position_cm_xyz": local_com,
        "body2Actor_com_position_m_xyz": [value / 100 for value in local_com],
        "body2World_position_cm_xyz": memory["body2world_position_cm_xyz"],
        "body2World_from_actor_transform_plus_com_error_cm": body2world_errors_cm,
        "physics_control_api_center_of_mass_m_xyz": api["center_of_mass_m"],
        "api_minus_live_com_cm": capture["source_frames"]["physics_control_com_minus_memory_com_cm"],
    },
    "wheel_anchor_check": {
        "frame": "CARLA/UE local left-handed X-forward, Y-right, Z-up; centimeters.",
        "live_wheel_centers_from_com_cm": [item["offset_from_com_cm_xyz"] for item in memory["wheel_centers_relative_to_com"]],
        "live_root_local_centers_from_direct_com_cm": root_local,
        "source_constraint_pos2_anchors_cm": [[axis * 100 for axis in point["anchor_unreal_m"]] for point in anchors],
        "per_wheel_live_minus_source_anchor_cm": anchor_deltas,
        "max_abs_component_error_cm": anchor_max_error_cm,
        "roar_conversion": "Flip Y: (X, -Y, Z). NVIDIA standalone snippet's Z-forward/Y-up basis is not the UE runtime basis.",
    },
    "live_wheel_tire_suspension": {
        "wheel_data": wheel_memory,
        "tire_data": tire_memory,
        "suspension_data": suspension_memory,
        "physical_material_tire_pair_friction": "Not captured. Wheel tire type and friction-versus-slip graph are live, but the global material-by-tire friction table was not decoded; CARLA PhysicsControl tire_friction is not substituted for that table.",
    },
    "live_mass_inertia": {
        "mass_from_inverse_mass_kg": memory["mass_from_live_physx_kg"],
        "api_mass_kg": api["mass_kg"],
        "mass_space_inertia_tensor_diagonal_kg_cm2_xyz": memory["mass_space_inertia_tensor_diagonal_kg_cm2"],
        "mass_space_inertia_tensor_diagonal_kg_m2_xyz": memory["mass_space_inertia_tensor_diagonal_kg_m2"],
        "axis_note": "PhysX body core diagonal in X-forward, Y-right, Z-up mass-space axes; COM orientation is identity in the captured local pose.",
    },
    "unverified": {
        "runtime_convex_hull": "Not decoded from PxShape/PxConvexMesh memory. The static physics asset has 58 source hull vertices but this is not live-memory verification.",
        "surface_tire_friction_table": "Not decoded; only the live tire type, tire model graph, and public per-wheel tire_friction were captured.",
    },
}
assert result["tick_id_matches_snapshot"]
assert memory["read_twice_identical"] and memory["body2actor_pose_read_twice_identical"] and memory["body2world_pose_read_twice_identical"]
assert anchor_max_error_cm < 0.01
assert max(abs(value) for value in body2world_errors_cm) < 0.02
assert abs(memory["mass_from_live_physx_kg"] - api["mass_kg"]) < 0.01
(directory / "comparison.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps({"frame": result["frame"], "anchor_max_error_cm": anchor_max_error_cm, "body2world_errors_cm": body2world_errors_cm, "mass_kg": memory["mass_from_live_physx_kg"], "inertia_kg_m2": memory["mass_space_inertia_tensor_diagonal_kg_m2"]}, indent=2))
