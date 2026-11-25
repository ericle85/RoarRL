#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/../RoarSim"
os=$(uname -s | tr "[:upper:]" "[:lower:]")
core="$work/build/standalone_$os/core"
out="$work/build/scenes_$os"
oracle="$work/tests/data/oracle"
mkdir -p "$out"
set --
for lib in "$core"/PhysX_3.4/Lib/osx64/*.a "$core"/PxShared/lib/osx64/*.a; do set -- "$@" "$lib"; done
if [ "$os" = darwin ]; then
    x86="arch -x86_64"
    set -- -arch x86_64 -Wl,-all_load "$@" -framework CoreFoundation
else
    x86=
    set -- -Wl,--whole-archive "$@" -Wl,--no-whole-archive -lpthread -ldl
fi
clang++ -std=c++17 -O2 -ffp-contract=off -DNDEBUG -DPX_PHYSX_STATIC_LIB -DPX_SUPPORT_PVD=0 -DDISABLE_CUDA_PHYSX \
    -I"$core/PhysX_3.4/Include" -I"$core/PxShared/include" "$here/tools/convert.cpp" "$@" -o "$out/convert"
$x86 "$out/convert" metadata "$out/$os.meta"
$x86 "$out/convert" convert "$here/tools/windows.meta" "$out/$os.meta" "$oracle/scene_0.bin" "$out/scene_0.bin"
$x86 "$out/convert" track "$out/scene_0.bin" "$out/track.bin"
