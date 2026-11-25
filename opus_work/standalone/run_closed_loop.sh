#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/.."
run=${1:-1}
late=${2:-0}
python=${PYTHON:-$work/build/native_python/python-x86}
oracle="$work/build/oracle"
out="$work/build/closed_loop_native"
mkdir -p "$out"
"$python" "$here/spawn_component.py" "$oracle/substeps.bin" "$run" "$out/spawn_$run.bin"
"$python" -u "$here/closed_loop.py" "$work/build/native_scenes/track.bin" "$oracle/setup_$run.bin" \
    "$oracle/friction_$run.txt" "$out/spawn_$run.bin" "$out/ticks_$run.csv" "$late"
"$python" "$here/compare_ticks.py" "$oracle/ticks_$run.csv" "$out/ticks_$run.csv"
