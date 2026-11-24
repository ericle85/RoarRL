import hashlib
import json
from pathlib import Path

root = Path(__file__).resolve().parents[2]
source = root / "opus_work/data/tesla_blueprint.json"
asset = json.loads(source.read_text())
entry = asset["assets"]["TeslaPhysicsAsset"]["SkeletalBodySetup_0 (SkeletalBodySetup)"]
hulls = entry["AggGeom"]["ConvexElems"]
vertices = [[point[axis] for axis in ("X", "Y", "Z")] for point in hulls[0]["VertexData"]]
tire = asset["assets"]["CommonTireConfig"]["CommonTireConfig (TireConfig)"]
result = {
    "source": str(source),
    "physics_asset_hull_count": len(hulls),
    "first_hull_vertex_count": len(vertices),
    "vertices_xyz": vertices,
    "vertices_sha256": hashlib.sha256(json.dumps(vertices, separators=(",", ":")).encode()).hexdigest(),
    "public_tire_config_friction_scale": tire["FrictionScale"],
    "live_runtime_hull_match": None,
    "effective_surface_tire_friction_pair": None,
}
assert len(hulls) == 1 and len(vertices) == 58
Path(__file__).with_name("packaged_hull.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps({key: value for key, value in result.items() if key != "vertices_xyz"}, indent=2))
