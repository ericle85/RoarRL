set -eu
cd "$(dirname "$0")/.."
WINEDEBUG=-all OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 wine windows-python/python.exe -u -c '
import runpy
import sys
from pathlib import Path
root = Path.cwd()
sys.path[:0] = [str(root / path) for path in (
    ".", "RoarSim/tests/data/competition", "ROAR_Competition/competition_code",
    "ROAR_PY/roar_py_core", "ROAR_PY/roar_py_carla",
)]
runpy.run_module("monza_env.competition_policy", run_name="__main__")
' "$@"
