import sys
from pathlib import Path


def main():
    source = Path(sys.argv[1]).read_text(encoding="utf-8")
    replacements = {
        "const PxU32 nbWheels = 6;": "const PxU32 nbWheels = 4;",
        "vehicleDesc.chassisSimFilterData = PxFilterData(COLLISION_FLAG_WHEEL, COLLISION_FLAG_WHEEL_AGAINST, 0, 0);":
            "vehicleDesc.wheelSimFilterData = PxFilterData(COLLISION_FLAG_WHEEL, COLLISION_FLAG_WHEEL_AGAINST, 0, 0);",
    }
    for old, new in replacements.items():
        if source.count(old) != 1:
            raise ValueError("Unexpected PhysX vehicle snippet")
        source = source.replace(old, new)
    Path(sys.argv[2]).write_text(source, encoding="utf-8")


if __name__ == "__main__":
    main()
