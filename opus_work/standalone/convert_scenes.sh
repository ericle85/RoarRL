#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/.."
native="$work/build/epic_native"
out="$work/build/native_scenes"
oracle="$work/build/oracle"
mkdir -p "$out"
clang++ -arch x86_64 -std=c++17 -O2 -ffp-contract=off -DNDEBUG -DPX_PHYSX_STATIC_LIB -DPX_SUPPORT_PVD=0 \
    -I"$native/PhysX_3.4/Include" -I"$native/PxShared/include" "$here/convert.cpp" \
    -Wl,-all_load "$native"/PhysX_3.4/Lib/osx64/*.a "$native"/PxShared/lib/osx64/*.a \
    -framework CoreFoundation -o "$out/convert"
arch -x86_64 "$out/convert" metadata "$out/macos.meta"
arch -x86_64 "$out/convert" convert "$here/windows.meta" "$out/macos.meta" "$oracle/scene_0.bin" "$out/scene_0.bin"
arch -x86_64 "$out/convert" track "$out/scene_0.bin" "$out/track.bin"
