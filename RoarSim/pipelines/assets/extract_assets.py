import json
import re
import sys
from pathlib import Path

import pak
import uasset

PATTERNS = ("*.ini", "*/Tesla/BP_*", "*CommonTireConfig*", "*SM_TeslaM3_PhysicsAsset*", "*DefaultPhysicalMaterial*", "*Maps/Monza.u*")
VEHICLES = "CarlaUE4/Content/Carla/Blueprints/Vehicles"
ASSETS = {
    "BP_TeslaM3.MovementComp": (f"{VEHICLES}/Tesla/BP_TeslaM3", "MovementComp"),
    "BP_TeslaM3.VehicleMesh": (f"{VEHICLES}/Tesla/BP_TeslaM3", "VehicleMesh"),
    **{f"BP_Tesla_{w}": (f"{VEHICLES}/Tesla/BP_Tesla_{w}", "Default__") for w in ("FLW", "FRW", "RLW", "RRW")},
    "CommonTireConfig": (f"{VEHICLES}/CommonTireConfig", ""),
    "TeslaPhysicsAsset": ("CarlaUE4/Content/Carla/Static/Vehicles/4Wheeled/Tesla/SM_TeslaM3_PhysicsAsset", "SkeletalBodySetup"),
}
PHYSICS_KEYS = re.compile(r"^(bSubstepping\w*|MaxSubstep\w+|MaxPhysicsDeltaTime|DefaultGravityZ|bEnablePCM|bEnableStabilization|BounceThresholdVelocity)=(.*)$")


def physics_ini(text):
    return dict(m.groups() for line in text.splitlines() if (m := PHYSICS_KEYS.match(line.strip())))


def main(pak_path, out):
    count = pak.extract(pak_path, PATTERNS, str(out))
    dumps = {key: uasset.dump(str(out / path), name) for key, (path, name) in ASSETS.items()}
    ini = physics_ini((out / "CarlaUE4/Config/DefaultEngine.ini").read_text(encoding="utf-8", errors="replace"))
    return {"extracted_files": count, "default_engine_physics": ini, "assets": dumps}


if __name__ == "__main__":
    here = Path(__file__).resolve().parents[2]
    result = main(sys.argv[1], Path(sys.argv[2]))
    (here / "data" / "tesla_blueprint.json").write_text(json.dumps(result, indent=1, default=str) + "\n", encoding="utf-8")
    assert result["assets"]["CommonTireConfig"]["CommonTireConfig (TireConfig)"]["FrictionScale"] == 3.5
    chassis = result["assets"]["TeslaPhysicsAsset"]["SkeletalBodySetup_0 (SkeletalBodySetup)"]
    assert chassis["BoneName"] == "Vehicle_Base" and len(chassis["AggGeom"]["ConvexElems"][0]["VertexData"]) == 58
    print(json.dumps({"extracted_files": result["extracted_files"], **result["default_engine_physics"]}))
