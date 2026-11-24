import os
import shutil
import subprocess
from pathlib import Path


root = Path(__file__).resolve().parents[2]
source = root / "Monza"
target = Path(__file__).resolve().parent / "build/overlay"
copied = {Path("CarlaUE4/Saved"), Path("Engine/Saved")}
exe_dir = Path("CarlaUE4/Binaries/Win64")


def mirror(src, dst, rel):
    dst.mkdir(parents=True, exist_ok=True)
    for item in sorted(src.iterdir()):
        relative = rel / item.name
        destination = dst / item.name
        if relative in copied:
            shutil.copytree(item, destination, symlinks=True)
        elif relative == exe_dir / "CarlaUE4.exe":
            subprocess.run(["cp", "-c", str(item), str(destination)], check=True)
        elif item.is_dir() and (any(path == relative or relative in path.parents for path in copied) or exe_dir == relative or relative in exe_dir.parents):
            mirror(item, destination, relative)
        else:
            os.symlink(item, destination)


if target.exists():
    shutil.rmtree(target)
mirror(source, target, Path())
original = source / exe_dir / "CarlaUE4.exe"
copy = target / exe_dir / "CarlaUE4.exe"
assert original.read_bytes() == copy.read_bytes()
print(target)
print(subprocess.run(["shasum", "-a", "256", str(copy)], capture_output=True, text=True, check=True).stdout.strip())
