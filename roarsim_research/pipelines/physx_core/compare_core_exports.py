import json
import re
import subprocess
import sys
from pathlib import Path

LLVM = Path("/opt/homebrew/opt/llvm/bin")
HERE = Path(__file__).resolve().parents[2]
EPIC = HERE.parent / "Monza/Engine/Binaries/ThirdParty/PhysX3/Win64/VS2015"
EXE = HERE.parent / "Monza/CarlaUE4/Binaries/Win64/CarlaUE4.exe"
CORE = ("PxFoundationPROFILE_x64.dll", "PxPvdSDKPROFILE_x64.dll", "PhysX3CommonPROFILE_x64.dll", "PhysX3PROFILE_x64.dll", "PhysX3CookingPROFILE_x64.dll")
EPIC_CONSUMERS = ("ApexFrameworkPROFILE_x64.dll", "APEX_ClothingPROFILE_x64.dll", "APEX_LegacyPROFILE_x64.dll", "NvClothPROFILE_x64.dll")


def exports(path):
    out = subprocess.run([str(LLVM / "llvm-objdump"), "-p", str(path)], capture_output=True, text=True, check=True).stdout
    return {line.split()[-1] for line in out[out.find("Ordinal"):].splitlines()[1:] if re.match(r"\s+\d+\s+0x", line)}


def imports(path):
    out = subprocess.run([str(LLVM / "llvm-readobj"), "--coff-imports", str(path)], capture_output=True, text=True, check=True).stdout
    current, found = None, {}
    for line in out.splitlines():
        if m := re.match(r"  Name: (\S+)", line):
            current = m.group(1).lower()
        if (m := re.match(r"\s+Symbol: (\S+)", line)) and current:
            found.setdefault(current, set()).add(m.group(1))
    return found


def compare(build):
    ours = {n: exports(build / n) for n in CORE}
    epic = {n: exports(EPIC / n) for n in CORE}
    consumers = [EXE, *(EPIC / c for c in EPIC_CONSUMERS), *(build / n for n in CORE)]
    missing = {f"{c.name} -> {dll}": sorted(syms - ours[n]) for c in consumers for dll, syms in imports(c).items() for n in CORE if n.lower() == dll and syms - ours[n]}
    return {"exports": {n: {"epic": len(epic[n]), "ours": len(ours[n]), "epic_only": sorted(epic[n] - ours[n]), "ours_only": sorted(ours[n] - epic[n])} for n in CORE},
            "missing_imports": missing}


if __name__ == "__main__":
    results = {b: compare(HERE.parent / "RoarSim" / "build" / b) for b in sys.argv[1:]}
    (HERE / "data" / "core_export_comparison.json").write_text(json.dumps(results, indent=1) + "\n", encoding="utf-8")
    for b, r in results.items():
        print(b, "missing imports:", sum(map(len, r["missing_imports"].values())))
        for n, e in r["exports"].items():
            print(f"  {n:30} epic {e['epic']:4} ours {e['ours']:4} epic_only {len(e['epic_only']):3} ours_only {len(e['ours_only']):3}")
