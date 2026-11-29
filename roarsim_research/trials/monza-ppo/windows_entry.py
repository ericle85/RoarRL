import runpy
import sys
from pathlib import Path


if __name__ == "__main__":
    assets, trace = (Path(value).resolve() for value in sys.argv[1:])
    trial = Path(__file__).resolve().parent
    root = trial.parents[2]
    sys.path[:0] = [
        str(root),
        str(root / "RoarSim/tests/data/competition"),
        *(str(assets / path) for path in (
            "ROAR_Competition/competition_code",
            "ROAR_PY/roar_py_core",
            "ROAR_PY/roar_py_carla",
        )),
    ]
    script = str(trial / "wine_policy.py")
    sys.argv = [script, str(trial / "policy.npz"), "--trace", str(trace)]
    runpy.run_path(script, run_name="__main__")
