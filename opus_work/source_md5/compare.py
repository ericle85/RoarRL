import hashlib
import json
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PDB = ROOT / "Monza/CarlaUE4/Binaries/Win64/CarlaUE4.pdb"
PDBUTIL = "/opt/homebrew/opt/llvm/bin/llvm-pdbutil"
TREES = {
    "C:\\Users\\gamev\\Desktop\\carla\\": ROOT / "opus_work/build/carla-0.9.12",
    "C:\\Users\\gamev\\Desktop\\UnrealEngine\\": ROOT / "opus_work/build/carla-unreal",
}
LINE = re.compile(r"MD5: ([0-9A-F]{32})\) (.+)$")


def pdb_entries(dump):
    return sorted({(m[2].strip(), m[1].lower()) for m in map(LINE.search, dump.splitlines()) if m})


def local_path(win_path):
    return next(
        (tree.joinpath(*win_path[len(prefix):].split("\\")) for prefix, tree in TREES.items()
         if win_path.lower().startswith(prefix.lower())),
        None,
    )


def digests(data):
    lf = data.replace(b"\r\n", b"\n")
    return {hashlib.md5(lf).hexdigest(), hashlib.md5(lf.replace(b"\n", b"\r\n")).hexdigest(), hashlib.md5(data).hexdigest()}


def classify(entry):
    win_path, md5 = entry
    path = local_path(win_path)
    tree = None if path is None else next(p for p, t in TREES.items() if win_path.lower().startswith(p.lower()))
    status = ("outside" if path is None
              else "missing" if not path.is_file()
              else "match" if md5 in digests(path.read_bytes())
              else "differs")
    return {"path": win_path, "tree": tree, "status": status}


def group(path):
    parts = path.split("\\")
    return "\\".join(parts[4:9])


def summarize(results):
    by_tree = {tree: dict(Counter(r["status"] for r in results if r["tree"] == tree)) for tree in TREES}
    differs = [r["path"] for r in results if r["status"] == "differs"]
    missing = [r["path"] for r in results if r["status"] == "missing"]
    return {
        "pdb_source_files": len(results),
        "by_tree": by_tree,
        "differs_by_dir": dict(Counter(map(group, differs)).most_common()),
        "missing_by_dir": dict(Counter(map(group, missing)).most_common()),
        "differs": differs,
    }


def main():
    dump = Path(sys.argv[1]).read_text() if len(sys.argv) > 1 else subprocess.run(
        [PDBUTIL, "dump", "-files", str(PDB)], check=True, capture_output=True, text=True).stdout
    entries = pdb_entries(dump)
    report = summarize(list(map(classify, entries)))
    out = Path(__file__).with_name("md5_comparison.json")
    out.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: report[k] for k in ("pdb_source_files", "by_tree")}, indent=2))


if __name__ == "__main__":
    main()
