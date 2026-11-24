import hashlib
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path


def run(args):
    return subprocess.run(args, check=True, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE).stdout


def instructions(disassembly):
    return [(int(match.group(1), 16), bytes.fromhex(match.group(2)), match.group(3).strip())
            for match in re.finditer(r"^\s*([0-9a-f]+):\s+((?:[0-9a-f]{2}\s+)+)\s*(\S[^\n]*)", disassembly, re.MULTILINE)]


def main():
    directory = Path(__file__).resolve().parent
    root = Path(sys.argv[1]).resolve()
    executable = Path(sys.argv[2]).resolve()
    llvm = Path("/opt/homebrew/opt/llvm/bin")
    revision = run(["git", "-C", str(root), "rev-parse", "HEAD"]).strip()
    if revision != "5e42a5f112351a223c19c17bb331e6c55037b8eb":
        raise ValueError("PhysX source revision does not match the pinned comparison")
    source_path = root / "PhysX_3.4/Source/PhysXVehicle/src/PxVehicleUpdate.cpp"
    source_bytes = source_path.read_bytes()
    source_hash = hashlib.sha256(source_bytes).hexdigest()
    if source_hash != "34c08e786fa4bfb133fe625d0113ed19d6c5d6b88f2281c43685ef1747bc912d":
        raise ValueError("PhysX vehicle source does not match the pinned file")
    debug = run([str(llvm / "llvm-readobj"), "--coff-debug-directory", str(executable)])
    if "56EE7C06-C0F9-4BE9-924F-0F97902EB3C7" not in debug or "PDBAge: 1" not in debug:
        raise ValueError("Monza executable does not match the identified PDB")
    source = source_bytes.decode("utf-8")
    start = source.index("void processGears(")
    opening = source.index("{", start)
    end = opening + 1
    depth = 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    function = re.sub(r"//[^\n]*|/\*.*?\*/", "", source[start:end], flags=re.DOTALL)
    prefix = "\n".join(("#define _FPCLASS_SNAN 1", "#define _FPCLASS_QNAN 2", "#define _FPCLASS_NINF 4",
                        "#define _FPCLASS_PINF 8", "int _fpclass(double);", '#include "vehicle/PxVehicleDrive4W.h"',
                        "namespace physx {"))
    sdk = run(["xcrun", "--show-sdk-path"]).strip()
    compiler = str(llvm / "clang++")
    flags = ["-target", "x86_64-pc-windows-msvc", "-fms-extensions", "-D_LIBCPP_DISABLE_AVAILABILITY",
             "-DPX_PHYSX_STATIC_LIB", "-DNDEBUG", "-DPX_SUPPORT_PVD=0", "-O2", "-isystem", sdk + "/usr/include/c++/v1",
             "-isystem", sdk + "/usr/include", "-I", str(root / "PhysX_3.4/Include"), "-I", str(root / "PxShared/include")]
    with tempfile.TemporaryDirectory() as temp:
        file = Path(temp) / "gears.cpp"
        obj = Path(temp) / "gears.obj"
        file.write_text(prefix + "\n" + function + "\n}\n", encoding="utf-8")
        run([compiler, *flags, "-c", str(file), "-o", str(obj)])
        compiled_disassembly = run([str(llvm / "llvm-objdump"), "-d", "--demangle", str(obj)])
    monza_disassembly = run([str(llvm / "llvm-objdump"), "-d", "--start-address=0x146658000",
                             "--stop-address=0x1466580c8", str(executable)])
    compiled = instructions(compiled_disassembly)
    monza = instructions(monza_disassembly)
    if not compiled or not monza or monza[0][0] != 0x146658000 or not monza[-1][2].startswith("ret"):
        raise ValueError("Could not identify both processGears disassemblies")
    compiled_bytes = b"".join(item[1] for item in compiled)
    monza_bytes = b"".join(item[1] for item in monza)
    result = {"function": "physx::processGears", "monza_address": "0x146658000",
              "source_revision": revision, "source_sha256": source_hash,
              "compiler": run([compiler, "--version"]).splitlines()[0], "target": "x86_64-pc-windows-msvc",
              "optimization": "-O2", "source_object_instruction_count": len(compiled),
              "monza_instruction_count": len(monza), "source_object_bytes": len(compiled_bytes),
              "monza_bytes": len(monza_bytes), "machine_code_identical": compiled_bytes == monza_bytes,
              "limitations": "The source is compiled as an isolated COFF function using Clang and macOS SDK headers, not the original MSVC toolchain. Different code generation and a byte mismatch do not establish semantic difference or equivalence."}
    (directory / "process_gears_source_disassembly.txt").write_text(compiled_disassembly, encoding="utf-8")
    (directory / "process_gears_monza_disassembly.txt").write_text(monza_disassembly, encoding="utf-8")
    (directory / "process_gears_binary_comparison.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
