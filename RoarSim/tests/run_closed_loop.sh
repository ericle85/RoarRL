#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/.."
PYTHONPATH="$work/..${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONPATH
run=${1:-1}
late=${2:-0}
os=$(uname -s | tr "[:upper:]" "[:lower:]")
python=${PYTHON:-python3}
oracle="$work/tests/data"
data="$work/data"
out="$work/build/closed_loop_$os"
mkdir -p "$out"
"$python" -u "$here/closed_loop.py" "$data/$os/track.bin" "$data/setup_$run.bin" \
    "$data/friction_$run.txt" "$data/spawn_$run.bin" "$out/ticks_$run.csv" "$late"
"$python" "$here/compare_ticks.py" "$oracle/ticks_$run.csv" "$out/ticks_$run.csv"
