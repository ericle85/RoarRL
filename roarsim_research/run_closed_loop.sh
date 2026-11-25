#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/../RoarSim"
PYTHONPATH="$here/..${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONPATH
run=${1:-1}
late=${2:-0}
os=$(uname -s | tr "[:upper:]" "[:lower:]")
python=python3; [ "$os" = linux ] || python="$work/build/native_python/python-x86"
python=${PYTHON:-$python}
oracle="$work/build/oracle"
out="$work/build/closed_loop_$os"
mkdir -p "$out"
"$python" "$here/tools/spawn_component.py" "$oracle/substeps.bin" "$run" "$out/spawn_$run.bin"
"$python" -u "$here/tools/closed_loop.py" "$work/build/scenes_$os/track.bin" "$oracle/setup_$run.bin" \
    "$oracle/friction_$run.txt" "$out/spawn_$run.bin" "$out/ticks_$run.csv" "$late"
"$python" "$here/tools/compare_ticks.py" "$oracle/ticks_$run.csv" "$out/ticks_$run.csv"
