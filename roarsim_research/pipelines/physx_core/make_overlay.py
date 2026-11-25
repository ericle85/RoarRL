import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[2]
MONZA = HERE.parent / "Monza"
EXE_DIR = Path("CarlaUE4/Binaries/Win64")
PHYSX_DIR = Path("Engine/Binaries/ThirdParty/PhysX3/Win64/VS2015")
COPIED = {Path("CarlaUE4/Saved"), Path("Engine/Saved")}


def on_path(rel, targets):
    return any(t == rel or rel in t.parents for t in targets)


def mirror(src, dst, rel, physx):
    dst.mkdir(parents=True, exist_ok=True)
    for entry in sorted(src.iterdir()):
        r = rel / entry.name
        target = dst / entry.name
        if r in COPIED:
            shutil.copytree(entry, target, symlinks=True)
        elif rel == EXE_DIR and entry.name == "CarlaUE4.exe":
            subprocess.run(["cp", "-c", str(entry), str(target)], check=True)
        elif rel == PHYSX_DIR and (physx / entry.name).exists():
            shutil.copy2(physx / entry.name, target)
        elif entry.is_dir() and on_path(r, COPIED | {EXE_DIR, PHYSX_DIR}):
            mirror(entry, target, r, physx)
        else:
            os.symlink(entry, target)


def main(name, physx):
    dst = HERE.parent / "RoarSim" / "build" / "overlays" / name
    if dst.exists():
        shutil.rmtree(dst)
    mirror(MONZA, dst, Path("."), physx)
    replaced = sorted(p.name for p in (dst / PHYSX_DIR).iterdir() if not p.is_symlink())
    assert replaced and all((physx / n).exists() for n in replaced)
    assert (dst / EXE_DIR / "CarlaUE4.exe").read_bytes()[:2] == b"MZ"
    print(dst)
    print("replaced:", " ".join(replaced))


if __name__ == "__main__":
    main(sys.argv[1], Path(sys.argv[2]).resolve())
