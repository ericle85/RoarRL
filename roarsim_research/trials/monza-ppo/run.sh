#!/bin/sh
set -eu
trial=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
cd "$trial/../../.."
if [ "${1:-}" = "--help" ]; then
    printf '%s\n' "Usage: sh $0 [trace.jsonl]" "Start official Monza in Wine on port 2000 first:" "  (cd Monza && WINEDEBUG=-all wine CarlaUE4/Binaries/Win64/CarlaUE4.exe -nullrhi -nosound -windowed)" "Train a new 11x7 policy on the configured GPU host:" "  sh train.sh --discrete-ppo --random-spawn-steps 10000000 --features sophy-tires"
    exit 0
fi
if ! nc -z 127.0.0.1 2000; then
    printf '%s\n' "Official Monza is not listening on port 2000. Run $0 --help." >&2
    exit 1
fi
trace=${1:-"$PWD/wine-ppo-trace.jsonl"}
docker build --platform linux/amd64 -f RoarSim/Dockerfile -t roarsim .
shadow=$(docker run -d --rm --platform linux/amd64 -p 127.0.0.1:8766:8766 \
    -e OPENBLAS_NUM_THREADS=1 -v "$trial:/trial:ro" roarsim python3 -u /trial/shadow.py)
trap 'docker stop "$shadow" >/dev/null 2>&1 || true' EXIT
trap 'exit 1' HUP INT TERM
ready=false
for _ in $(seq 1 50); do
    if nc -z 127.0.0.1 8766 2>/dev/null && docker logs "$shadow" 2>&1 | grep -q 'Synced twin check'; then
        ready=true
        break
    fi
    sleep 0.2
done
docker logs "$shadow"
"$ready"
WINEDEBUG=-all OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 wine windows-python/python.exe -u -c '
import runpy
import sys
from pathlib import Path
root = Path.cwd()
sys.path[:0] = [str(root / path) for path in (
    ".", "RoarSim/tests/data/competition", "ROAR_Competition/competition_code",
    "ROAR_PY/roar_py_core", "ROAR_PY/roar_py_carla",
)]
runpy.run_path(sys.argv.pop(1), run_name="__main__")
' "$trial/wine_policy.py" "$trial/policy.npz" --trace "$trace"
