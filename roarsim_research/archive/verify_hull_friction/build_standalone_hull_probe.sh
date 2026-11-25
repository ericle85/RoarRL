#!/bin/sh
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
out="$root/opus_work/build/epic_native"
px="$out/PhysX_3.4"
shared="$out/PxShared"
clang++ -arch x86_64 -std=c++11 -O2 -DNDEBUG -DPX_PHYSX_STATIC_LIB -DPX_SUPPORT_PVD=0 \
    -I"$out" -I"$px/Include" -I"$px/Source/Common/src" -I"$px/Snippets/SnippetVehicleCommon" \
    -I"$shared/include" -I"$shared/src/foundation/include" \
    "$root/opus_work/verify_hull_friction/standalone_hull_probe.cpp" \
    "$px/Snippets/SnippetVehicle4W/SnippetVehicle4W.cpp" \
    "$px/Snippets/SnippetVehicleCommon/SnippetVehicle4WCreate.cpp" \
    "$px/Snippets/SnippetVehicleCommon/SnippetVehicleCreate.cpp" \
    "$px/Snippets/SnippetVehicleCommon/SnippetVehicleSceneQuery.cpp" \
    "$px/Snippets/SnippetVehicleCommon/SnippetVehicleFilterShader.cpp" \
    "$px/Snippets/SnippetVehicleCommon/SnippetVehicleTireFriction.cpp" \
    "$px/Snippets/SnippetUtils/SnippetUtils.cpp" \
    -Wl,-all_load "$px"/Lib/osx64/*.a "$shared"/lib/osx64/*.a \
    -framework CoreFoundation -o "$root/opus_work/verify_hull_friction/standalone_hull_probe"
