import json
import re
import subprocess
import sys
from pathlib import Path


def main():
    directory = Path(__file__).resolve().parent
    source = Path(sys.argv[1]).resolve()
    revision = subprocess.check_output(["git", "-C", str(source), "rev-parse", "HEAD"], text=True).strip()
    if revision != "5e42a5f112351a223c19c17bb331e6c55037b8eb":
        raise ValueError("PhysX source is not the pinned revision")
    sdk = subprocess.check_output(["xcrun", "--show-sdk-path"], text=True).strip()
    compiler = "/opt/homebrew/opt/llvm/bin/clang++"
    result = subprocess.run([
        compiler, "-target", "x86_64-pc-windows-msvc", "-fms-extensions",
        "-D_LIBCPP_DISABLE_AVAILABILITY", "-DPX_PHYSX_STATIC_LIB", "-DNDEBUG",
        "-isystem", f"{sdk}/usr/include/c++/v1", "-isystem", f"{sdk}/usr/include",
        "-I", str(source / "PhysX_3.4/Include"), "-I", str(source / "PxShared/include"),
        "-Xclang", "-fdump-record-layouts", "-fsyntax-only", str(directory / "physx_layout_probe.cpp"),
    ], check=True, capture_output=True, text=True)
    pdb = (directory / "pdb_physx_fields.txt").read_text(encoding="utf-8")
    classes = {"PxVehicleWheels": "5F5A0", "PxVehicleWheelsSimData": "5F71F",
               "PxVehicleWheelsDynData": "6BFCC", "PxVehicleDriveDynData": "6C094", "PxVehicleDrive4W": "6C185"}
    comparisons = {}
    for name, index in classes.items():
        pattern = r"^ *0 \| class physx::" + name + r"\n(.*?)(?=\n\*\*\* Dumping AST Record Layout|\Z)"
        layout = re.search(pattern, result.stdout, re.MULTILINE | re.DOTALL)
        if not layout:
            raise RuntimeError(f"Missing compiler layout for {name}")
        source_fields = {match.group(2): int(match.group(1)) for match in
                         re.finditer(r"^\s*(\d+) \|   (?! )[^\n]*?\b(m\w+)\s*$", layout.group(1), re.MULTILINE)}
        pdb_block = pdb.split("0x" + index + " | LF_FIELDLIST", 1)[1].split("Showing 1 records.", 1)[0]
        pdb_fields = {match.group(1): int(match.group(2)) for match in
                      re.finditer(r"LF_MEMBER \[name = `([^`]+)`,.*?offset = (\d+)", pdb_block)}
        if not pdb_fields or not source_fields:
            raise RuntimeError(f"Missing fields for {name}")
        fields = []
        for pdb_name, offset in pdb_fields.items():
            source_name = "mPad0" if name == "PxVehicleWheels" and pdb_name == "mPad" else pdb_name
            fields.append({"pdb_name": pdb_name, "source_name": source_name, "pdb_offset": offset,
                           "source_offset": source_fields.get(source_name), "match": source_fields.get(source_name) == offset})
        if set(source_fields) != {field["source_name"] for field in fields}:
            raise RuntimeError(f"Field names differ for {name}")
        comparisons[name] = fields
    if not all(field["match"] for fields in comparisons.values() for field in fields):
        raise RuntimeError("A vehicle field offset did not match")
    output = {"source_revision": revision, "target": "x86_64-pc-windows-msvc", "classes": comparisons,
              "limitations": "Syntax-only cross-target layout; compiler and build configuration differ from Monza. Offsets do not prove identical implementation, member sizes, all types, or runtime behavior."}
    (directory / "physx_layout_comparison.json").write_text(json.dumps(output, indent=2) + "\n", encoding="utf-8")
    print(f"Compared {sum(map(len, comparisons.values()))} fields across {len(comparisons)} classes; all offsets match")


if __name__ == "__main__":
    main()
