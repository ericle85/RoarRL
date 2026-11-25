#!/bin/sh
set -eu
port=${1:-2033}
frames=${2:-2500}
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/../../../RoarSim"
monza=$(cd "$work/../Monza" && pwd)
out="$work/build/oracle"
wpython="$work/../windows-python/python.exe"
winpath() { printf 'Z:%s' "$1" | tr / '\\'; }
mkdir -p "$out"
pkill -f "carla-rpc-port=$port" || true
while lsof -nP -iTCP:"$port" -sTCP:LISTEN >/dev/null 2>&1; do sleep 1; done
log="$out/lidar_server.log"
rm -f "$log" "$out/lidar.bin"
args="-nullrhi -nosound -windowed -carla-rpc-port=$port -abslog=$(winpath "$log")"
(cd "$monza" && WINEDEBUG=-all wine CarlaUE4/Binaries/Win64/CarlaUE4.exe $args > /dev/null 2>&1) &
launcher=$!
until grep -q 'Engine is initialized' "$log" 2>/dev/null && lsof -nP -iTCP:"$port" -sTCP:LISTEN >/dev/null 2>&1; do
    kill -0 "$launcher" 2>/dev/null || { echo "simulator exited" >&2; exit 1; }
    sleep 1
done
WINEDEBUG=-all wine "$wpython" -u "$here/run_lidar.py" "$port" "$(winpath "$out/lidar.bin")" "$frames" 2>&1 | tee "$out/lidar_runner.log" | grep -E 'lidar frames|finished in|collision|Error|Traceback' || true
pkill -f "carla-rpc-port=$port" || true
ls -la "$out/lidar.bin"
