#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/.."
run=${1:-1}
late=${2:-0}
python=${PYTHON:-$work/build/native_python/python-x86}
[ -x "$python" ] || python=${PYTHON:-python3}
oracle="$work/build/oracle"
out="$work/build/closed_loop"
[ "$(uname -s)" != Darwin ] || out="$work/build/closed_loop_native"
mkdir -p "$out"
winpath() { printf 'Z:%s' "$1" | tr / '\\'; }
"$python" "$here/spawn_component.py" "$oracle/substeps.bin" "$run" "$out/spawn_$run.bin"
if [ "$(uname -s)" = Darwin ]; then
    "$python" -u "$here/closed_loop.py" "$work/build/native_scenes/scene_$run.bin" "$oracle/setup_$run.bin" \
        "$oracle/friction_$run.txt" "$out/spawn_$run.bin" "$out/ticks_$run.csv" "$late"
else
    WINEDEBUG=-all wine "$work/../windows-python/python.exe" -u "$here/closed_loop.py" \
        "$(winpath "$oracle/scene_$run.bin")" "$(winpath "$oracle/setup_$run.bin")" "$(winpath "$oracle/friction_$run.txt")" \
        "$(winpath "$out/spawn_$run.bin")" "$(winpath "$out/ticks_$run.csv")" "$late"
fi
"$python" "$here/compare_ticks.py" "$oracle/ticks_$run.csv" "$out/ticks_$run.csv"
