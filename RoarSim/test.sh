#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here"
PYTHONPATH="$here/..${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONPATH
os=$(uname -s | tr "[:upper:]" "[:lower:]")
x86=; [ "$os" = linux ] || x86="arch -x86_64"
oracle="$work/build/oracle"
scenes="$work/build/scenes_$os"
out="$work/build/standalone_$os"
$x86 "$out/layout" | diff "$here/tests/layout_windows.txt" -
echo "layout $(wc -l < "$here/tests/layout_windows.txt" | tr -d ' ') entries match windows"
for run in 0 1; do
    $x86 "$out/verify" "$scenes/track.bin" "$oracle/setup_$run.bin" \
        "$oracle/friction_$run.txt" "$oracle/substeps.bin" "$run" > "$out/verify_$run.log"
    cat "$out/verify_$run.log"
    case "$run" in 0) count=65710 ;; 1) count=65748 ;; esac
    grep -q "^verified $count substeps mismatches 0 " "$out/verify_$run.log"
done
sh "$here/../roarsim_research/run_closed_loop.sh" 0 1
sh "$here/../roarsim_research/run_closed_loop.sh" 1 0
python=python3; [ "$os" = linux ] || python="$work/build/native_python/python-x86"
for run in 0 1; do
    "$python" "$here/tests/test_reset.py" "$out/closed_loop" "$scenes/track.bin" "$oracle/setup_$run.bin" \
        "$oracle/friction_$run.txt" "$work/build/closed_loop_$os/spawn_$run.bin"
done
"$python" "$here/tests/test_native.py" "$out/closed_loop" "$scenes/track.bin" "$oracle/setup_0.bin" \
    "$oracle/friction_0.txt" "$work/build/closed_loop_$os/spawn_0.bin"
"$python" "$here/tests/test_spawn.py" "$out/closed_loop" "$scenes/track.bin" "$oracle/setup_0.bin" \
    "$oracle/friction_0.txt" "$work/build/closed_loop_$os/spawn_0.bin"
"$python" "$here/../monza_env/tests/test_env.py" "$out/closed_loop" "$scenes/track.bin" "$oracle/setup_0.bin" \
    "$oracle/friction_0.txt" "$work/build/closed_loop_$os/spawn_0.bin"
"$python" "$here/tests/test_collision.py" "$out/closed_loop" "$scenes/track.bin" "$oracle/setup_0.bin" \
    "$oracle/friction_0.txt" "$work/build/closed_loop_$os/spawn_0.bin"
"$python" "$here/../roarsim_research/tools/compare_scenario.py" "$out/closed_loop" "$scenes/track.bin" "$oracle/setup_0.bin" \
    "$oracle/friction_0.txt" "$work/build/closed_loop_$os/spawn_0.bin" "$here/../roarsim_research/data/scenarios/monza_straight.csv"
"$python" "$here/../roarsim_research/tools/compare_scenario.py" "$out/closed_loop" "$scenes/track.bin" "$oracle/setup_0.bin" \
    "$oracle/friction_0.txt" "$work/build/closed_loop_$os/spawn_0.bin" "$here/../roarsim_research/data/scenarios/monza_reverse.csv"
"$python" "$here/../roarsim_research/tools/compare_scenario.py" "$out/closed_loop" "$scenes/track.bin" "$oracle/setup_0.bin" \
    "$oracle/friction_0.txt" "$work/build/closed_loop_$os/spawn_0.bin" "$here/../roarsim_research/data/scenarios/monza_handbrake.csv"
for scenario in respawn_sync respawn_rest_sync respawn_moving_sync respawn_stopped_sync section_400 section_850 section_1300 section_1750 section_2200 section_2650; do
    "$python" "$here/../roarsim_research/tools/compare_scenario.py" "$out/closed_loop" "$scenes/track.bin" "$oracle/setup_0.bin" \
        "$oracle/friction_0.txt" "$work/build/closed_loop_$os/spawn_0.bin" "$here/../roarsim_research/data/scenarios/monza_${scenario}.csv"
done
