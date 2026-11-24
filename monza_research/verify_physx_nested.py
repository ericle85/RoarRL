import json
import re
import subprocess
import sys
from pathlib import Path
import tempfile


NAMES = ("PxVehicleWheels", "PxVehicleDrive", "PxVehicleWheelsSimData", "PxVehicleEngineData",
         "PxVehicleGearsData", "PxVehicleAutoBoxData", "PxVehicleDifferential4WData",
         "PxVehicleAckermannGeometryData", "PxVehicleClutchData", "PxVehicleTireLoadFilterData",
         "PxVehicleWheelData", "PxVehicleSuspensionData", "PxVehicleTireData", "PxVehicleWheelsDynData",
         "PxVehicleDriveSimData", "PxVehicleDriveDynData", "PxVehicleDriveSimData4W", "PxVehicleDrive4W",
         "PxVehicleWheelQueryResult", "PxVehicleWheelConcurrentUpdateData")


def main():
    root = Path(__file__).resolve().parent
    source = Path(sys.argv[1]).resolve()
    pdb = Path(sys.argv[2]).resolve()
    revision = subprocess.check_output(["git", "-C", str(source), "rev-parse", "HEAD"], text=True).strip()
    if revision != "5e42a5f112351a223c19c17bb331e6c55037b8eb":
        raise ValueError("Unexpected PhysX revision")
    llvm = Path("/opt/homebrew/opt/llvm/bin")
    sdk = subprocess.check_output(["xcrun", "--show-sdk-path"], text=True).strip()
    compiler = [str(llvm / "clang++"), "-target", "x86_64-pc-windows-msvc", "-fms-extensions",
                "-D_LIBCPP_DISABLE_AVAILABILITY", "-DPX_PHYSX_STATIC_LIB", "-DNDEBUG",
                "-isystem", f"{sdk}/usr/include/c++/v1", "-isystem", f"{sdk}/usr/include",
                "-I", str(source / "PhysX_3.4/Include"), "-I", str(source / "PxShared/include")]
    compiled = subprocess.run(compiler + ["-Xclang", "-fdump-record-layouts", "-fsyntax-only", str(root / "physx_nested_probe.cpp")],
                              check=True, capture_output=True, text=True)
    types = subprocess.Popen([str(llvm / "llvm-pdbutil"), "dump", "-types", str(pdb)],
                             stdout=subprocess.PIPE, text=True)
    records = {}
    block = []
    for line in types.stdout:
        if re.match(r"\s*0x[\da-fA-F]+ \| LF_", line):
            if block:
                scan_record(block, records)
            block = [line]
        else:
            block.append(line)
    if block:
        scan_record(block, records)
    if types.wait() != 0:
        raise RuntimeError("PDB type scan failed")
    comparisons = {}
    for name in NAMES:
        index, size = records[name]
        field_dump = subprocess.check_output([str(llvm / "llvm-pdbutil"), "dump", "-types",
                                               f"-type-index=0x{index}", str(pdb)], text=True)
        pdb_fields = {match.group(1): int(match.group(2)) for match in
                      re.finditer(r"LF_MEMBER \[name = `([^`]+)`,.*?offset = (\d+)", field_dump)}
        if not pdb_fields:
            raise RuntimeError(f"Missing PDB member fields for {name}")
        layout = re.search(r"^ *0 \| (?:class|struct) physx::" + name + r"\n(.*?)(?=\n\*\*\* Dumping AST Record Layout|\Z)",
                           compiled.stdout, re.MULTILINE | re.DOTALL)
        if not layout:
            raise RuntimeError(f"Missing compiler layout for {name}")
        match_size = re.search(r"\[sizeof=(\d+), align=(\d+)", layout.group(1))
        if not match_size:
            raise RuntimeError(f"Missing compiler size for {name}")
        source_fields = {match.group(2): int(match.group(1)) for match in
                         re.finditer(r"^\s*(\d+) \|   (?! )[^\n]*?\b([A-Za-z_]\w*)\s*$", layout.group(1), re.MULTILINE)}
        fields = []
        for pdb_name, offset in pdb_fields.items():
            source_name = "mPad0" if name == "PxVehicleWheels" and pdb_name == "mPad" else pdb_name
            fields.append({"pdb_name": pdb_name, "source_name": source_name, "pdb_offset": offset,
                           "source_offset": source_fields.get(source_name), "match": source_fields.get(source_name) == offset})
        comparisons[name] = {"pdb_size": size, "source_size": int(match_size.group(1)),
                             "source_alignment": int(match_size.group(2)), "fields": fields,
                             "source_only_fields": sorted(set(source_fields) - {field["source_name"] for field in fields})}
    enums = {"PxVehicleGearsData": "5E0C0", "PxVehicleDifferential4WData": "5E10E",
             "PxVehicleClutchAccuracyMode": "5E142", "PxVehicleDrive4WControl": "5E2A9"}
    enum_values = {}
    assertions = []
    for name, index in enums.items():
        field_dump = subprocess.check_output([str(llvm / "llvm-pdbutil"), "dump", "-types",
                                               f"-type-index=0x{index}", str(pdb)], text=True)
        values = {match.group(1): int(match.group(2)) for match in
                  re.finditer(r"LF_ENUMERATE \[(\w+) = (-?\d+)\]", field_dump)}
        if not values:
            raise RuntimeError(f"Missing PDB enum values for {name}")
        enum_values[name] = values
        assertions.append(f"static_assert(sizeof(physx::{name}::Enum) == 4);")
        assertions.extend(f"static_assert(physx::{name}::{key} == {value});" for key, value in values.items())
    with tempfile.TemporaryDirectory() as tmp:
        probe = Path(tmp) / "enums.cpp"
        probe.write_text((root / "physx_nested_probe.cpp").read_text() + "\n" + "\n".join(assertions) + "\n")
        subprocess.run(compiler + ["-fsyntax-only", str(probe)], check=True, capture_output=True, text=True)
    output = {"source_revision": revision, "target": "x86_64-pc-windows-msvc", "classes": comparisons,
              "verified_pdb_enum_values": enum_values,
              "limitations": "Windows-target syntax-only comparison; sizes and direct member offsets do not establish equal alignment, field types, all nested transitive layouts, enum exhaustiveness, implementation, build options or numerical behavior."}
    (root / "physx_nested_comparison.json").write_text(json.dumps(output, indent=2) + "\n", encoding="utf-8")
    mismatches = [name for name, value in comparisons.items() if value["pdb_size"] != value["source_size"] or
                  any(not field["match"] for field in value["fields"]) or value["source_only_fields"]]
    print(f"Compared {len(comparisons)} classes, {sum(len(item['fields']) for item in comparisons.values())} fields, and {sum(map(len, enum_values.values()))} enum constants; layout mismatches: {mismatches}")
    if mismatches:
        raise RuntimeError("PDB/source layout mismatch")


def scan_record(lines, records):
    record = "".join(lines)
    header = re.search(r"0x[\da-fA-F]+ \| LF_(?:CLASS|STRUCTURE).*?`physx::(\w+)`", record)
    if not header or header.group(1) not in NAMES or "forward ref" in record:
        return
    fieldlist = re.search(r"field list: 0x([\da-fA-F]+)", record)
    size = re.search(r"sizeof (\d+)", record)
    if fieldlist and size:
        records[header.group(1)] = (fieldlist.group(1), int(size.group(1)))


if __name__ == "__main__":
    main()
