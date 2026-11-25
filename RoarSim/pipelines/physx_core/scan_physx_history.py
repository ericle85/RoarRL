import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

LLVM = Path("/opt/homebrew/opt/llvm/bin")
HERE = Path(__file__).resolve().parents[2]
FOUNDATION = "PxShared/src/foundation/include/"
PROBE = '#include "PxPhysicsAPI.h"\nvoid f(physx::PxScene* s) { s->release(); }\n'


def git(repo, *args):
    return subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, errors="replace").stdout


def scene_vtable(repo, rev, xwin, probe):
    with tempfile.TemporaryDirectory() as d:
        subprocess.run(f"git -C {repo} archive {rev} PhysX_3.4/Include PxShared/include | tar -x -C {d}", shell=True, check=True)
        out = subprocess.run([str(LLVM / "clang++"), "-target", "x86_64-pc-windows-msvc", "-fms-extensions", "-S", "-emit-llvm", "-o", "/dev/null",
                              "-Xclang", "-fdump-vtable-layouts", "-DNDEBUG", "-DPX_PHYSX_STATIC_LIB", f"-I{xwin}/crt/include", f"-I{xwin}/sdk/include/ucrt",
                              f"-I{d}/PhysX_3.4/Include", f"-I{d}/PxShared/include", str(probe)], capture_output=True, text=True).stdout
    m = re.search(r"VFTable for 'physx::PxScene' \((\d+) entries\)\.\n(.*?)\n\n", out, re.S)
    if not m:
        return None
    return [re.sub(r"\s+\[.*", "", x.group(2)).strip() for line in m.group(2).splitlines() if (x := re.match(r"\s*(\d+) \| (.*)", line))]


def revision(repo, rev, xwin, probe):
    mutex = git(repo, "show", f"{rev}:{FOUNDATION}PsMutex.h")
    slots = scene_vtable(repo, rev, xwin, probe)
    return {"commit": rev[:7], "subject": git(repo, "log", "-1", "--format=%s", rev).strip(),
            "getSize_returns_reference": "const uint32_t& getSize" in mutex, "lockReader_without_argument": "void lockReader();" in mutex,
            "heightfield_isBoundaryEdge": bool(git(repo, "grep", "-l", "-e", "isBoundaryEdge", rev, "--", "PhysX_3.4/Source/GeomUtils").strip()),
            "pxscene_vtable_entries": len(slots) if slots else None, "pxscene_slot_117": slots[117] if slots and len(slots) > 117 else None}


def main(repo, xwin):
    with tempfile.TemporaryDirectory() as d:
        probe = Path(d) / "probe.cpp"
        probe.write_text(PROBE)
        rows = [revision(repo, r, xwin, probe) for r in git(repo, "rev-list", "--all", "--reverse").split()]
    epic = {"getSize_returns_reference": True, "lockReader_without_argument": True, "heightfield_isBoundaryEdge": True,
            "pxscene_vtable_entries": 118, "pxscene_slot_117": "PxPvdSceneClient *physx::PxScene::getScenePvdClient()"}
    matches = [r["commit"] for r in rows if all(r[k] == v for k, v in epic.items())]
    result = {"epic_requirements": epic, "matching_commits": matches, "revisions": rows}
    (HERE / "data" / "physx_history_scan.json").write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
    print(json.dumps({"matching_commits": matches, "revisions": len(rows)}))


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve())
