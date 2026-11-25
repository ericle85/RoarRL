import bisect
import json
import re
import struct
import subprocess
import sys
from pathlib import Path

LLVM = Path("/opt/homebrew/opt/llvm/bin")


def pdb_dump(pdb, flag, cache):
    if not cache.exists():
        cache.write_text(subprocess.run([str(LLVM / "llvm-pdbutil"), "dump", flag, str(pdb)], capture_output=True, text=True, check=True).stdout)
    return cache.read_text()


def vehicle_modules(modules):
    lines = modules.splitlines()
    return {int(m.group(1)) for i, l in enumerate(lines[:-1]) if (m := re.match(r"\s*Mod (\d+) \|", l)) and "PhysX3VehiclePROFILE" in lines[i + 1]}


def epic_functions(pdb, cache):
    mods = vehicle_modules(pdb_dump(pdb, "--modules", cache / "modules.txt"))
    contribs = sorted((int(o), int(s)) for m, o, s in re.findall(r"SC\[\.text\]\s*\| mod = (\d+), 0001:(\d+), size = (\d+)", pdb_dump(pdb, "--section-contribs", cache / "contribs.txt")) if int(m) in mods)
    publics = sorted({(int(o), n) for n, o in re.findall(r"S_PUB32 \[size = \d+\] `([^`]+)`\s*\n\s*flags = function[^,]*, addr = 0001:(\d+)", pdb_dump(pdb, "--publics", cache / "publics.txt"))})
    starts = [c[0] for c in contribs]
    offsets = sorted({o for o, _ in publics})
    def inside(o):
        i = bisect.bisect_right(starts, o) - 1
        return i >= 0 and o < contribs[i][0] + contribs[i][1], contribs[i][0] + contribs[i][1] if i >= 0 else 0
    def size(o, end):
        j = bisect.bisect_right(offsets, o)
        return min(end, offsets[j] if j < len(offsets) else end) - o
    return [{"name": n, "rva": 0x1000 + o, "size": size(o, end)} for o, n in publics for ok, end in [inside(o)] if ok]


def stock_symbols(objects):
    out = subprocess.run([str(LLVM / "llvm-nm"), "--defined-only", "-j", *map(str, objects)], capture_output=True, text=True, check=True).stdout
    return {l.strip() for l in out.splitlines() if l.strip() and not l.endswith(":")}


def file_bytes(exe, rva, n):
    data = exe.read_bytes()
    pe = struct.unpack_from("<I", data, 0x3C)[0]
    count, opt = struct.unpack_from("<H", data, pe + 6)[0], struct.unpack_from("<H", data, pe + 20)[0]
    for i in range(count):
        _, vsize, va, _, raw = struct.unpack_from("<8sIIII", data, pe + 24 + opt + i * 40)
        if va <= rva < va + vsize:
            return data[raw + rva - va:raw + rva - va + n]
    raise ValueError(rva)


EXTERNALS = {
    "rvaAddForceAtPos": "?addForceAtPos@PxRigidBodyExt@physx@@SAXAEAVPxRigidBody@2@AEBVPxVec3@2@1W4Enum@PxForceMode@2@_N@Z",
    "rvaGetVelocityAtPos": "?getVelocityAtPos@PxRigidBodyExt@physx@@SA?AVPxVec3@2@AEBVPxRigidBody@2@AEBV32@@Z",
}


def externals(pdb, out):
    text = pdb_dump(pdb, "--publics", out / "publics.txt")
    def rva(name):
        found = re.findall(r"`" + re.escape(name) + r"`\s*\n\s*flags = function[^,]*, addr = 0001:(\d+)", text)
        assert len(set(found)) == 1, name
        return 0x1000 + int(found[0])
    return "".join(f"constexpr uint32_t {k} = 0x{rva(v):x};\n" for k, v in EXTERNALS.items())


def main(pdb, exe, objdir, out):
    out.mkdir(parents=True, exist_ok=True)
    (out / "vehicle_swap_extern.inc").write_text(externals(pdb, out))
    epic = epic_functions(pdb, out)
    stock = stock_symbols(sorted(objdir.glob("*.obj")))
    matched = [f for f in epic if f["name"] in stock]
    missing = sorted({f["name"] for f in epic} - stock)
    (out / "vehicle_swap_table.inc").write_text("".join(f'{{0x{f["rva"]:x}, {f["size"]}, "{f["name"]}"}},\n' for f in matched))
    first = file_bytes(exe, matched[0]["rva"], 8)
    (out / "vehicle_swap_check.inc").write_text(", ".join(f"0x{b:02x}" for b in first) + "\n")
    (out / "vehicle_swap.def").write_text("EXPORTS\n" + "".join(f"    {n}\n" for n in sorted({f["name"] for f in matched})) + "    monza_swap_status\n")
    report = {"epic_functions": len(epic), "matched_by_name": len(matched), "patchable": sum(f["size"] >= 5 for f in matched),
              "epic_only_names": missing, "stock_symbols": len(stock)}
    (out / "vehicle_swap_names.json").write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps({k: (len(v) if isinstance(v, list) else v) for k, v in report.items()}))


if __name__ == "__main__":
    main(*map(Path, sys.argv[1:5]))
