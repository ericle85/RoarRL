#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/.."
native="$work/build/epic_native"
core="$work/build/core_epic_source"
physx="$work/build/carla-unreal/Engine/Source/ThirdParty/PhysX3"
xwin=${XWIN:-/private/tmp/xwin-sdk}
out="$work/build/native_scenes"
oracle="$work/build/oracle"
mkdir -p "$out"
clang++ -arch x86_64 -std=c++17 -O2 -ffp-contract=off -DNDEBUG -DPX_PHYSX_STATIC_LIB -DPX_SUPPORT_PVD=0 \
    -I"$native/PhysX_3.4/Include" -I"$native/PxShared/include" "$here/convert.cpp" \
    -Wl,-all_load "$native"/PhysX_3.4/Lib/osx64/*.a "$native"/PxShared/lib/osx64/*.a \
    -framework CoreFoundation -o "$out/convert"
/opt/homebrew/opt/llvm/bin/clang-cl --target=x86_64-pc-windows-msvc /c /O2 /fp:precise /MD /EHs-c- /GR- /GS- /w /std:c++17 \
    /imsvc "$xwin/crt/include" /imsvc "$xwin/sdk/include/ucrt" /imsvc "$xwin/sdk/include/um" /imsvc "$xwin/sdk/include/shared" \
    /DWIN32 /DWIN64 /DNDEBUG /DPX_PHYSX_STATIC_LIB /DPX_PROFILE=1 /DPX_NVTX=0 /DPX_SUPPORT_PVD=1 \
    /I"$physx/PhysX_3.4/Include" /I"$physx/PxShared/include" /Fo"$out/convert.obj" -- "$here/convert.cpp"
/opt/homebrew/opt/lld/bin/lld-link /nologo /out:"$out/convert.exe" \
    /libpath:"$xwin/crt/lib/x86_64" /libpath:"$xwin/sdk/lib/um/x86_64" /libpath:"$xwin/sdk/lib/ucrt/x86_64" \
    "$out/convert.obj" "$core/obj/PhysXExtensions.lib" "$core/PhysX3PROFILE_x64.lib" "$core/PhysX3CommonPROFILE_x64.lib" \
    "$core/PxFoundationPROFILE_x64.lib" "$core/PxPvdSDKPROFILE_x64.lib" "$core/PhysX3CookingPROFILE_x64.lib" \
    msvcrt.lib ucrt.lib vcruntime.lib kernel32.lib
cp "$core"/*.dll "$out/"
winpath() { printf 'Z:%s' "$1" | tr / '\\'; }
WINEDEBUG=-all wine "$out/convert.exe" metadata "$(winpath "$out/windows.meta")"
arch -x86_64 "$out/convert" metadata "$out/macos.meta"
for run in 0 1; do
    arch -x86_64 "$out/convert" convert "$out/windows.meta" "$out/macos.meta" "$oracle/scene_$run.bin" "$out/scene_$run.bin"
done
