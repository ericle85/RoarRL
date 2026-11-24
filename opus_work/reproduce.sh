#!/bin/sh
set -eu

physx=$(cd "${1:?Pass the PhysX-3.4 checkout at 5e42a5f112351a223c19c17bb331e6c55037b8eb}" && pwd)
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
repo="$here/.."
monza="$repo/Monza"
research="$repo/monza_research"
data="$here/data"
xwin="${XWIN:-$here/build/xwin}"
wpython="$repo/windows-python/python.exe"
winpath() { printf 'Z:%s' "$1" | tr / '\\'; }

command -v wine >/dev/null
test -x /opt/homebrew/opt/lld/bin/lld-link || brew install lld
command -v xwin >/dev/null || cargo install xwin --locked
test -d "$xwin/crt" || xwin --accept-license --cache-dir "$here/build/xwin-cache" splat --output "$xwin"

python3 "$here/extract_assets.py" "$monza/CarlaUE4/Content/Paks/CarlaUE4-WindowsNoEditor.pak" "$here/build/pak"

test -x "$research/physx_tesla" || sh "$research/build_physx_poc.sh" "$physx"
python3 "$here/midrace.py" > /dev/null

for variant in fast_static precise_static precise_dynamic; do
    sh "$here/build_vehicle_swap.sh" "$physx" "$xwin" "$variant"
done

wait_ready() {
    until grep -q 'Engine is initialized' "$1" 2>/dev/null && lsof -nP -iTCP:"$2" -sTCP:LISTEN >/dev/null 2>&1; do
        kill -0 "$3" 2>/dev/null || { echo "simulator on port $2 exited" >&2; exit 1; }
        sleep 1
    done
}

stop_port() {
    pkill -f "carla-rpc-port=$1" || true
    while lsof -nP -iTCP:"$1" -sTCP:LISTEN >/dev/null 2>&1; do sleep 1; done
}

session() {
    name=$1 port=$2 dll=$3
    log="$here/build/$name.log"
    rm -f "$log"
    stop_port "$port"
    args="-nullrhi -nosound -windowed -carla-rpc-port=$port -abslog=$(winpath "$log")"
    if [ -z "$dll" ]; then
        (cd "$monza" && WINEDEBUG=-all wine CarlaUE4/Binaries/Win64/CarlaUE4.exe $args > /dev/null 2>&1) &
    else
        rm -f /tmp/monza_vehicle_swap.log
        (cd "$monza" && WINEDEBUG=-all wine "$here/build/monza_launch.exe" "$(winpath "$dll")" "$(winpath "$monza/CarlaUE4/Binaries/Win64/CarlaUE4.exe")" "$args" > /dev/null 2>&1) &
    fi
    wait_ready "$log" "$port" $!
    test -z "$dll" || grep 'patched 843 skipped 40 missing 0' /tmp/monza_vehicle_swap.log
    (cd "$research" && WINEDEBUG=-all wine "$wpython" -u collect.py "$port" "../opus_work/data/trajectories_$name.csv")
    WINEDEBUG=-all wine "$wpython" -u "$here/run_competition.py" "$port" 2>&1 | grep -E 'finished in' | tee "$data/laps_$name.txt"
    stop_port "$port"
}

session original 3100 ""
for variant in fast_static precise_static precise_dynamic; do
    session "$variant" 3100 "$here/build/$variant/vehicle_swap.dll"
done

python3 "$here/compare_swap.py" \
    ../../monza_research/trajectories.csv trajectories_original.csv \
    trajectories_original.csv trajectories_fast_static.csv \
    trajectories_original.csv trajectories_precise_static.csv \
    trajectories_original.csv trajectories_precise_dynamic.csv
