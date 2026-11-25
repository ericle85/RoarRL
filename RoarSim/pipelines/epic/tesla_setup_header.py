import json
import math
import sys
from pathlib import Path


def vec(values):
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise ValueError("Expected three finite values")
    return "PxVec3(" + ", ".join(f"{value:.12e}f" for value in (values[1], values[2], values[0])) + ")"


def main():
    here = Path(__file__).resolve().parents[2]
    blueprint = json.loads((here / "data/tesla_blueprint.json").read_text(encoding="utf-8"))
    capture = json.loads((here / "pipelines/verify_live/comparison.json").read_text(encoding="utf-8"))
    if not capture["tick_id_matches_snapshot"]:
        raise ValueError("Capture is not synchronized")
    geometry = blueprint["assets"]["TeslaPhysicsAsset"]["SkeletalBodySetup_0 (SkeletalBodySetup)"]["AggGeom"]["ConvexElems"]
    if len(geometry) != 1:
        raise ValueError("Expected one chassis hull")
    hull = geometry[0]["VertexData"]
    transform = geometry[0]["Transform"]
    if len(hull) != 58 or transform["Rotation"] != {"X": 0, "Y": 0, "Z": 0, "W": 1} or \
       transform["Translation"] != {"X": 0, "Y": 0, "Z": 0} or transform["Scale3D"] != {"X": 1, "Y": 1, "Z": 1}:
        raise ValueError("Unexpected chassis hull")
    vertices = [[point[axis] / 100 for axis in ("X", "Y", "Z")] for point in hull]
    pose = capture["live_memory_pose"]
    if pose["body2Actor_com_quaternion_xyzw"] != [0, 0, 0, 1]:
        raise ValueError("Unsupported center-of-mass orientation")
    wheels = capture["wheel_anchor_check"]["live_wheel_centers_from_com_cm"]
    springs = capture["live_wheel_tire_suspension"]["suspension_data"]
    if len(wheels) != 4 or len(springs) != 4:
        raise ValueError("Expected four wheels")
    inertia = capture["live_mass_inertia"]["mass_space_inertia_tensor_diagonal_kg_m2_xyz"]
    lines = ["const PxVec3 teslaHull[] = {" + ", ".join(map(vec, vertices)) + "};",
             "const PxVec3 teslaCOM = " + vec(pose["body2Actor_com_position_m_xyz"]) + ";",
             "const PxVec3 teslaInertia = " + vec(inertia) + ";",
             "const PxVec3 teslaWheelOffsets[] = {" + ", ".join(vec([v / 100 for v in wheel]) for wheel in wheels) + "};",
             "const float teslaSprungMasses[] = {" + ", ".join(f'{item["sprung_mass_kg"]:.12e}f' for item in springs) + "};"]
    Path(sys.argv[1]).write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
