#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here"
PYTHONPATH="$here/..${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONPATH
os=$(uname -s | tr "[:upper:]" "[:lower:]")
x86=; [ "$os" = linux ] || x86="arch -x86_64"
oracle="$here/tests/data"
data="$here/data"
scenes="$data/$os"
out="$work/build/standalone_$os"
python=${PYTHON:-python3}
PYTHON="$python"
export PYTHON
substeps=$(mktemp "${TMPDIR:-/tmp}/roarsim-substeps.XXXXXX")
trap 'rm -f "$substeps"' EXIT HUP INT TERM
gzip -dc "$oracle/substeps.bin.gz" > "$substeps"
$x86 "$out/layout" | diff "$here/tests/layout_windows.txt" -
echo "layout $(wc -l < "$here/tests/layout_windows.txt" | tr -d ' ') entries match windows"
$x86 "$out/shadow" "$scenes/track.bin" "$data/setup_0.bin" "$data/friction_0.txt" "$data/spawn_0.bin" shared-ray-shape
if [ "$os" = linux ]; then
    "$out/speed_test" 1000 "$data"
fi
reference=$($x86 "$out/bench" "$scenes/track.bin" "$data/setup_0.bin" "$data/friction_0.txt" "$data/spawn_0.bin" 1000 physx | sed -n '1s/.*hash //p')
port=$($x86 "$out/bench" "$scenes/track.bin" "$data/setup_0.bin" "$data/friction_0.txt" "$data/spawn_0.bin" 1000 | sed -n '1s/.*hash //p')
[ "$reference" = "$port" ] && [ -n "$reference" ]
echo "1000-frame port hash $port matches PhysX"
for run in 0 1; do
    vehicle_reference=$($x86 "$out/bench" "$scenes/track.bin" "$data/setup_$run.bin" "$data/friction_$run.txt" "$data/spawn_$run.bin" 1000 vehicle-physx | sed -n '1s/.*hash //p')
    vehicle_port=$($x86 "$out/bench" "$scenes/track.bin" "$data/setup_$run.bin" "$data/friction_$run.txt" "$data/spawn_$run.bin" 1000 | sed -n '1s/.*hash //p')
    [ "$vehicle_reference" = "$vehicle_port" ] && [ -n "$vehicle_reference" ]
    echo "1000-frame vehicle update hash $vehicle_port matches PhysX for setup $run"
    $x86 "$out/verify" "$scenes/track.bin" "$data/setup_$run.bin" \
        "$data/friction_$run.txt" "$substeps" "$run" > "$out/verify_$run.log"
    cat "$out/verify_$run.log"
    case "$run" in 0) count=65710 ;; 1) count=65748 ;; esac
    grep -q "^verified $count substeps mismatches 0 " "$out/verify_$run.log"
done
sh "$here/tests/run_closed_loop.sh" 0 1
sh "$here/tests/run_closed_loop.sh" 1 0
for run in 0 1; do
    "$python" "$here/tests/test_reset.py" "$out/closed_loop" "$scenes/track.bin" "$data/setup_$run.bin" \
        "$data/friction_$run.txt" "$data/spawn_$run.bin"
done
"$python" "$here/tests/test_native.py" "$out/closed_loop" "$scenes/track.bin" "$data/setup_0.bin" \
    "$data/friction_0.txt" "$data/spawn_0.bin"
"$python" "$here/tests/test_batch.py" "$out/closed_loop" "$scenes/track.bin" "$data/setup_0.bin" \
    "$data/friction_0.txt" "$data/spawn_0.bin"
"$python" "$here/tests/test_spawn.py" "$out/closed_loop" "$scenes/track.bin" "$data/setup_0.bin" \
    "$data/friction_0.txt" "$data/spawn_0.bin"
"$python" "$here/tests/test_collision.py" "$out/closed_loop" "$scenes/track.bin" "$data/setup_0.bin" \
    "$data/friction_0.txt" "$data/spawn_0.bin"
"$python" "$here/tests/compare_scenario.py" "$out/closed_loop" "$scenes/track.bin" "$data/setup_0.bin" \
    "$data/friction_0.txt" "$data/spawn_0.bin" "$oracle/scenarios/monza_straight.csv"
"$python" "$here/tests/compare_scenario.py" "$out/closed_loop" "$scenes/track.bin" "$data/setup_0.bin" \
    "$data/friction_0.txt" "$data/spawn_0.bin" "$oracle/scenarios/monza_reverse.csv"
"$python" "$here/tests/compare_scenario.py" "$out/closed_loop" "$scenes/track.bin" "$data/setup_0.bin" \
    "$data/friction_0.txt" "$data/spawn_0.bin" "$oracle/scenarios/monza_handbrake.csv"
for scenario in respawn_sync respawn_rest_sync respawn_moving_sync respawn_stopped_sync section_400 section_850 section_1300 section_1750 section_2200 section_2650; do
    "$python" "$here/tests/compare_scenario.py" "$out/closed_loop" "$scenes/track.bin" "$data/setup_0.bin" \
        "$data/friction_0.txt" "$data/spawn_0.bin" "$oracle/scenarios/monza_${scenario}.csv"
done
