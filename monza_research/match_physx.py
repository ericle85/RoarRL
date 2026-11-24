import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path


def main():
    directory = Path(__file__).resolve().parent
    source_path, pdb_path = map(Path, sys.argv[1:3])
    source_bytes = source_path.read_bytes()
    source_hash = hashlib.sha256(source_bytes).hexdigest()
    if source_hash != "34c08e786fa4bfb133fe625d0113ed19d6c5d6b88f2281c43685ef1747bc912d":
        raise ValueError("Source does not match the pinned NVIDIA revision")
    source = source_bytes.decode("utf-8")
    decompiled = (directory / "decompiled_vehicle.txt").read_text(encoding="utf-8")
    start = source.index("void PxVehicleUpdate::updateDrive4W(")
    end = source.index("void PxVehicleUpdate::updateDriveNW", start)
    source_function = source[start:end]
    binary_function = decompiled.split("UpdateDrive4W 146660010\n", 1)[1].split("\nProcessSuspTireWheels 146659120\n", 1)[0]
    addresses = {int(value, 16) for value in re.findall(r"func_0x([0-9a-f]+)", binary_function)}
    publics = subprocess.run(["/opt/homebrew/opt/llvm/bin/llvm-pdbutil", "dump", "-publics", str(pdb_path)],
                             check=True, stdout=subprocess.PIPE, text=True).stdout
    symbols = {}
    for mangled, offset in re.findall(r"`([^`]+)`\n\s*flags = function, addr = 0001:(\d+)", publics):
        address = int(offset) + 0x140001000
        match = re.match(r"\?([^@]+)@", mangled)
        if address in addresses and match:
            symbols[address] = match.group(1)
    matches = []
    seen = set()
    for address in re.findall(r"func_0x([0-9a-f]+)", binary_function):
        value = int(address, 16)
        name = symbols.get(value)
        if not name or name in seen:
            continue
        seen.add(name)
        positions = [source.count("\n", 0, start + match.start()) + 1
                     for match in re.finditer(r"\b" + re.escape(name) + r"\s*\(", source_function)]
        if positions:
            matches.append({"function": name, "binary_address": hex(value), "source_lines": positions})
    required = {"processSuspTireWheels", "solveDrive4WInternaDynamicsEnginePlusDrivenWheels",
                "integrateWheelRotationAngles", "procesAntiRollSuspension", "integrateBody"}
    if not required.issubset({match["function"] for match in matches}):
        raise RuntimeError("Expected matching PhysX functions were not found")
    result = {
        "source_revision": "5e42a5f112351a223c19c17bb331e6c55037b8eb",
        "source_url": "https://github.com/NVIDIAGameWorks/PhysX-3.4/blob/5e42a5f112351a223c19c17bb331e6c55037b8eb/PhysX_3.4/Source/PhysXVehicle/src/PxVehicleUpdate.cpp",
        "source_sha256": source_hash,
        "binary_function": "PxVehicleUpdate::updateDrive4W",
        "binary_address": "0x146660010",
        "matches": matches,
        "limitations": "Matching direct calls and signatures do not establish identical implementation, constants, structure layouts, or build settings. Inlined code is not compared.",
    }
    output = directory / "physx_source_match.json"
    output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
