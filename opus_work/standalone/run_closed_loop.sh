#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/.."
run=${1:-1}
late=${2:-0}
oracle="$work/build/oracle"
out="$work/build/closed_loop"
mkdir -p "$out"
winpath() { printf 'Z:%s' "$1" | tr / '\\'; }
python3 "$here/spawn_component.py" "$oracle/substeps.bin" "$run" "$out/spawn_$run.bin"
monza=$(cd "$work/../Monza/CarlaUE4/Binaries/Win64" && pwd)
WINEDEBUG=-all wine "$work/../windows-python/python.exe" -u "$here/closed_loop.py" "$(winpath "$monza/CarlaUE4.exe")" \
    "$(winpath "$oracle/scene_$run.bin")" "$(winpath "$oracle/setup_$run.bin")" "$(winpath "$oracle/friction_$run.txt")" \
    "$(winpath "$out/spawn_$run.bin")" "$(winpath "$out/ticks_$run.csv")" "$late" 2>&1 | grep -aE 'finished|Error|Traceback|File |stopped' || true
python3 "$here/compare_ticks.py" "$oracle/ticks_$run.csv" "$out/ticks_$run.csv"
