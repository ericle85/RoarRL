import hashlib
import json
import re
import struct
import subprocess
from pathlib import Path


root = Path(__file__).resolve().parents[2]
exe = root / "Monza/CarlaUE4/Binaries/Win64/CarlaUE4.exe"
pdb = root / "Monza/CarlaUE4/Binaries/Win64/CarlaUE4.pdb"
source = root / "opus_work/build/unreal-4.26/Engine/Plugins/Runtime/PhysXVehicles/Source/PhysXVehicles/Private/WheeledVehicleMovementComponent.cpp"
llvm = Path("/opt/homebrew/opt/llvm/bin/llvm-pdbutil")
symbol = "?UpdateDrag@UWheeledVehicleMovementComponent@@UEAAXM@Z"
dump = subprocess.run([str(llvm), "dump", "--publics", str(pdb)], capture_output=True, text=True, check=True).stdout
matches = re.findall(r"`" + re.escape(symbol) + r"`\s*\n\s*flags = function[^,]*, addr = 0001:(\d+)", dump)
assert len(matches) == 1
rva = 0x1000 + int(matches[0])
data = exe.read_bytes()
pe = struct.unpack_from("<I", data, 0x3C)[0]
sections, optional = struct.unpack_from("<H", data, pe + 6)[0], struct.unpack_from("<H", data, pe + 20)[0]
for index in range(sections):
    _, virtual_size, virtual_address, _, raw_offset = struct.unpack_from("<8sIIII", data, pe + 24 + optional + index * 40)
    if virtual_address <= rva < virtual_address + virtual_size:
        code = data[raw_offset + rva - virtual_address:raw_offset + rva - virtual_address + 16]
        break
else:
    raise ValueError(f"RVA not mapped: {rva:#x}")
text = source.read_text(encoding="utf-8")
assert "UpdateDrag(DeltaTime);" in text
assert "void UWheeledVehicleMovementComponent::UpdateDrag(float DeltaTime)" in text
assert "BodyInstance->AddForce(DragVector, false);" in text
result = {
    "exe_sha256": hashlib.sha256(data).hexdigest(),
    "pdb_sha256": hashlib.sha256(pdb.read_bytes()).hexdigest(),
    "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
    "symbol": symbol,
    "pdb_section_offset": int(matches[0]),
    "preferred_image_base": "0x140000000",
    "rva": f"0x{rva:x}",
    "preferred_va": f"0x{0x140000000 + rva:x}",
    "entry_bytes": code.hex(),
    "source_calls_update_drag_from_tick_vehicle": True,
    "source_applies_drag_via_body_instance_add_force": True,
    "replacement_built": (Path(__file__).resolve().parent / "build/update_drag_swap.dll").exists(),
    "runtime_injection_attempted": "installed update_drag" in (Path(__file__).resolve().parent / "build/swap/injection.log").read_text(encoding="utf-8") if (Path(__file__).resolve().parent / "build/swap/injection.log").exists() else False,
    "runtime_invocation_verified": bool(re.search(r"invocations=[1-9]\d*", (Path(__file__).resolve().parent / "build/swap/injection.log").read_text(encoding="utf-8"))) if (Path(__file__).resolve().parent / "build/swap/injection.log").exists() else False,
}
out = Path(__file__).with_name("preflight.json")
out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
print(json.dumps(result, indent=2))
