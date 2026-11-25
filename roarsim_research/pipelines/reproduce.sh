#!/bin/sh
set -eu

physx=$(cd "${1:?Pass the PhysX-3.4 checkout at 5e42a5f112351a223c19c17bb331e6c55037b8eb}" && pwd)
here=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
repo="$here/.."
monza="$repo/Monza"
research="$repo/monza_research"
data="$here/data"
xwin="${XWIN:-$here/../RoarSim/build/xwin}"

command -v wine >/dev/null
test -x /opt/homebrew/opt/lld/bin/lld-link || brew install lld
command -v xwin >/dev/null || cargo install xwin --locked
test -d "$xwin/crt" || xwin --accept-license --cache-dir "$here/../RoarSim/build/xwin-cache" splat --output "$xwin"

python3 "$here/pipelines/assets/extract_assets.py" "$monza/CarlaUE4/Content/Paks/CarlaUE4-WindowsNoEditor.pak" "$here/../RoarSim/build/pak"

test -x "$research/physx_tesla" || sh "$research/build_physx_poc.sh" "$physx"
python3 "$here/pipelines/midrace.py" > /dev/null

for variant in fast_static precise_static precise_dynamic; do
    sh "$here/pipelines/vehicle_swap/build_vehicle_swap.sh" "$physx" "$xwin" "$variant"
done

sh "$here/pipelines/session.sh" original 3100 "$monza"
for variant in fast_static precise_static precise_dynamic; do
    sh "$here/pipelines/session.sh" "$variant" 3100 "$monza" "$here/../RoarSim/build/$variant/vehicle_swap.dll"
done

python3 "$here/pipelines/vehicle_swap/compare_swap.py" \
    ../../monza_research/trajectories.csv trajectories_original.csv \
    trajectories_original.csv trajectories_fast_static.csv \
    trajectories_original.csv trajectories_precise_static.csv \
    trajectories_original.csv trajectories_precise_dynamic.csv

history="$here/../RoarSim/build/physx-history"
test -d "$history" || git clone -q --filter=blob:none --no-checkout https://github.com/NVIDIAGameWorks/PhysX-3.4.git "$history"
early="$here/../RoarSim/build/physx-7f12de6"
if [ ! -d "$early" ]; then
    git -C "$history" worktree add -q --no-checkout "$early" 7f12de6
    git -C "$early" sparse-checkout set --no-cone PhysX_3.4/Source PhysX_3.4/Include PxShared Externals/nvToolsExt
    git -C "$early" checkout -q 7f12de6
fi
python3 "$here/pipelines/physx_core/scan_physx_history.py" "$history" "$xwin"
python3 "$here/pipelines/physx_core/build_core_physx.py" "$physx" "$xwin" "$here/../RoarSim/build/core_precise"
python3 "$here/pipelines/physx_core/build_core_physx.py" "$early" "$xwin" "$here/../RoarSim/build/core_7f12de6"
python3 "$here/pipelines/physx_core/compare_core_exports.py" core_precise core_7f12de6

mkdir -p "$here/../RoarSim/build/core_epic"
for dll in PxFoundation PxPvdSDK PhysX3Common PhysX3 PhysX3Cooking; do
    cp "$monza/Engine/Binaries/ThirdParty/PhysX3/Win64/VS2015/${dll}PROFILE_x64.dll" "$here/../RoarSim/build/core_epic/"
done
python3 "$here/pipelines/physx_core/make_overlay.py" core_epic "$here/../RoarSim/build/core_epic"
sh "$here/pipelines/session.sh" overlay_epic_control 3100 "$here/../RoarSim/build/overlays/core_epic"
COMPARISON_OUT=overlay_control_comparison.json python3 "$here/pipelines/vehicle_swap/compare_swap.py" trajectories_original.csv trajectories_overlay_epic_control.csv

python3 "$here/pipelines/physx_core/make_overlay.py" core_7f12de6 "$here/../RoarSim/build/core_7f12de6"
if sh "$here/pipelines/session.sh" core_7f12de6 3100 "$here/../RoarSim/build/overlays/core_7f12de6"; then
    echo "core_7f12de6 unexpectedly started" > "$data/core_7f12de6_result.txt"
else
    grep -h 'ErrorMessage' "$here"/../RoarSim/build/overlays/core_7f12de6/CarlaUE4/Saved/Crashes/*/CrashContext.runtime-xml | tail -1 > "$data/core_7f12de6_result.txt"
fi
cat "$data/core_7f12de6_result.txt"
