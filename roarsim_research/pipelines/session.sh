#!/bin/sh
set -eu

name=${1:?name}
port=${2:?port}
monza=$(cd "${3:?Monza directory}" && pwd)
dll=${4:-}
here=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
repo="$here/.."
research="$repo/monza_research"
data="$here/data"
wpython="$repo/windows-python/python.exe"
winpath() { printf 'Z:%s' "$1" | tr / '\\'; }

stop_port() {
    pkill -f "carla-rpc-port=$1" || true
    while lsof -nP -iTCP:"$1" -sTCP:LISTEN >/dev/null 2>&1; do sleep 1; done
}

log="$here/../RoarSim/build/$name.log"
mkdir -p "$here/../RoarSim/build"
rm -f "$log"
stop_port "$port"
args="-nullrhi -nosound -windowed -carla-rpc-port=$port -abslog=$(winpath "$log")"
if [ -z "$dll" ]; then
    (cd "$monza" && WINEDEBUG=-all wine CarlaUE4/Binaries/Win64/CarlaUE4.exe $args > /dev/null 2>&1) &
else
    rm -f /tmp/monza_vehicle_swap.log
    (cd "$monza" && WINEDEBUG=-all wine "$here/../RoarSim/build/monza_launch.exe" "$(winpath "$dll")" "$(winpath "$monza/CarlaUE4/Binaries/Win64/CarlaUE4.exe")" "$args" > /dev/null 2>&1) &
fi
launcher=$!
until grep -q 'Engine is initialized' "$log" 2>/dev/null && lsof -nP -iTCP:"$port" -sTCP:LISTEN >/dev/null 2>&1; do
    kill -0 "$launcher" 2>/dev/null || { echo "simulator $name on port $port exited" >&2; exit 1; }
    sleep 1
done
test -z "$dll" || grep 'patched 843 skipped 40 missing 0' /tmp/monza_vehicle_swap.log
grep -m1 -iE 'LogPhysics.*(PhysX|version)|Loaded.*PhysX' "$log" || true
(cd "$research" && WINEDEBUG=-all wine "$wpython" -u collect.py "$port" "../roarsim_research/data/trajectories_$name.csv")
WINEDEBUG=-all wine "$wpython" -u "$here/pipelines/run_competition.py" "$port" 2>&1 | grep -E 'finished in' | tee "$data/laps_$name.txt"
stop_port "$port"
