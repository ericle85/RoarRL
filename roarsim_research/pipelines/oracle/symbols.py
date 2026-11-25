import re
import subprocess
import sys
from pathlib import Path

LLVM = Path("/opt/homebrew/opt/llvm/bin")
TEXT_RVA = 0x1000
IMAGE_BASE = 0x140000000
SYMBOLS = {
    "PxVehicleUpdates": "?PxVehicleUpdates@physx@@YAXMAEBVPxVec3@1@AEBVPxVehicleDrivableSurfaceToTireFrictionPairs@1@IPEAPEAVPxVehicleWheels@1@PEAUPxVehicleWheelQueryResult@1@PEAUPxVehicleConcurrentUpdateData@1@@Z",
    "CreateRegistry": "?createSerializationRegistry@PxSerialization@physx@@SAPEAVPxSerializationRegistry@2@AEAVPxPhysics@2@@Z",
    "CreateCollection": "?createCollection@PxCollectionExt@physx@@SAPEAVPxCollection@2@AEAVPxScene@2@@Z",
    "Complete": "?complete@PxSerialization@physx@@SAXAEAVPxCollection@2@AEAVPxSerializationRegistry@2@PEBV32@_N@Z",
    "SerializeBinary": "?serializeCollectionToBinary@PxSerialization@physx@@SA_NAEAVPxOutputStream@2@AEAVPxCollection@2@AEAVPxSerializationRegistry@2@PEBV42@_N@Z",
}
CALLERS = ("?UpdateVehicles@FPhysXVehicleManager@@AEAAXM@Z", "?UpdateVehiclesWithTelemetry@FPhysXVehicleManager@@AEAAXM@Z")


def publics(pdb):
    dump = subprocess.run([str(LLVM / "llvm-pdbutil"), "dump", "-publics", str(pdb)], check=True, capture_output=True, text=True).stdout
    pairs = re.findall(r"`([^`]+)`\n\s+flags = function, addr = 0001:(\d+)", dump)
    return {name: TEXT_RVA + int(offset) for name, offset in pairs}


def call_sites(exe, start, target):
    listing = subprocess.run([str(LLVM / "llvm-objdump"), "-d", "--no-show-raw-insn", f"--start-address={IMAGE_BASE + start:#x}",
                              f"--stop-address={IMAGE_BASE + start + 0x1000:#x}", str(exe)], check=True, capture_output=True, text=True).stdout
    return [int(m[1], 16) - IMAGE_BASE for m in re.finditer(rf"^\s*([0-9a-f]+):\s+callq\s+{IMAGE_BASE + target:#x}\b", listing, re.M)]


def main():
    pdb, exe, out = map(Path, sys.argv[1:4])
    table = publics(pdb)
    rvas = {key: table[name] for key, name in SYMBOLS.items()}
    sites = sorted({site for caller in CALLERS for site in call_sites(exe, table[caller], rvas["PxVehicleUpdates"])})
    assert len(sites) >= 2, sites
    lines = [f"static constexpr uint32_t rva{key} = {value:#x};" for key, value in rvas.items()]
    lines.append("static constexpr uint32_t callSites[] = {" + ", ".join(f"{site:#x}" for site in sites) + "};")
    out.write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
