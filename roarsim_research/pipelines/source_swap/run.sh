#!/bin/sh
set -eu
mode=${1:?baseline or swap}
port=${2:?unused RPC port}
case "$mode" in baseline|swap) ;; *) exit 2 ;; esac
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
out="$here/build/$mode"
exe="$here/build/overlay/CarlaUE4/Binaries/Win64/CarlaUE4.exe"
python="$root/windows-python/python.exe"
sh "$here/build.sh"
python3 "$here/overlay.py"
test -f "$exe"
test -z "$(lsof -tiTCP:"$port" -sTCP:LISTEN)"
mkdir -p "$out"
rm -f "$out/server.log"
if [ "$mode" = swap ]; then
    rm -f "$out/injection.log"
    env WINEDEBUG=-all wine "$root/RoarSim/build/monza_launch.exe" \
        "Z:$here/build/update_drag_swap.dll" "Z:$exe" \
        "-nullrhi -nosound -windowed -carla-rpc-port=$port -abslog=Z:$out/server.log" > "$out/launcher.log" 2>&1 &
else
    env WINEDEBUG=-all wine "Z:$exe" -nullrhi -nosound -windowed -carla-rpc-port="$port" \
        "-abslog=Z:$out/server.log" > "$out/launcher.log" 2>&1 &
fi
launcher=$!
cleanup() {
    pid=$(lsof -nP "$exe" 2>/dev/null | awk -v exe="$exe" 'NR > 1 && $1 ~ /^CarlaUE4/ && $NF == exe {print $2; exit}')
    if [ -n "$pid" ]; then kill "$pid"; fi
    wait "$launcher" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
ready=0
for _ in $(seq 1 120); do
    if grep -q 'Engine is initialized' "$out/server.log" 2>/dev/null && lsof -nP -iTCP:"$port" -sTCP:LISTEN >/dev/null 2>&1; then
        if [ "$mode" = baseline ] || grep -q 'installed update_drag' "$out/injection.log" 2>/dev/null; then ready=1; break; fi
    fi
    kill -0 "$launcher" 2>/dev/null || break
    sleep 1
done
test "$ready" -eq 1
if [ "$mode" = swap ]; then test -f "$out/injection.log"; fi
env WINEDEBUG=-all wine "$python" -u "$root/monza_research/collect.py" "$port" "../roarsim_research/pipelines/source_swap/build/$mode/episodes.csv" > "$out/episodes.log" 2>&1
env WINEDEBUG=-all wine "$python" -u "$root/roarsim_research/pipelines/run_competition.py" "$port" > "$out/lap.log" 2>&1
grep -E 'Solution finished in' "$out/lap.log"
