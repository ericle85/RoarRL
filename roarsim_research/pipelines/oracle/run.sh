#!/bin/sh
set -eu
port=${1:-2031}
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/../../../RoarSim"
monza=$(cd "$work/../Monza" && pwd)
out="$work/build/oracle"
wpython="$work/../windows-python/python.exe"
winpath() { printf 'Z:%s' "$1" | tr / '\\'; }
pkill -f "carla-rpc-port=$port" || true
while lsof -nP -iTCP:"$port" -sTCP:LISTEN >/dev/null 2>&1; do sleep 1; done
rm -f "$out"/substeps.bin "$out"/scene_*.bin "$out"/events.log "$out"/ticks_*.csv
log="$out/server.log"
rm -f "$log"
args="-nullrhi -nosound -windowed -carla-rpc-port=$port -abslog=$(winpath "$log")"
(cd "$monza" && WINEDEBUG=-all wine "$work/build/monza_launch.exe" "$(winpath "$out/oracle.dll")" "$(winpath "$monza/CarlaUE4/Binaries/Win64/CarlaUE4.exe")" "$args" > "$out/launcher.log" 2>&1) &
launcher=$!
until grep -q 'Engine is initialized' "$log" 2>/dev/null && lsof -nP -iTCP:"$port" -sTCP:LISTEN >/dev/null 2>&1; do
    kill -0 "$launcher" 2>/dev/null || { echo "simulator exited" >&2; exit 1; }
    sleep 1
done
cat "$out/events.log"
runs=${2:-1}
run=0
while [ "$run" -lt "$runs" ]; do
    WINEDEBUG=-all wine "$wpython" -u "$here/run_oracle.py" "$port" "$(winpath "$out/ticks_$run.csv")" 2>&1 | tee "$out/runner_$run.log" | grep -E 'finished in|collision|Error|Traceback' || true
    run=$((run + 1))
done
pkill -f "carla-rpc-port=$port" || true
cat "$out/events.log"
ls -la "$out"
