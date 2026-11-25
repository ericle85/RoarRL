#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/../../../RoarSim"
monza="$work/../Monza/CarlaUE4/Binaries/Win64"
physx="$work/build/carla-unreal/Engine/Source/ThirdParty/PhysX3"
px="$physx/PhysX_3.4"
shared="$physx/PxShared"
xwin=${XWIN:-/private/tmp/xwin-sdk}
llvm=/opt/homebrew/opt/llvm/bin
lld=/opt/homebrew/opt/lld/bin/lld-link
out="$work/build/oracle"
mkdir -p "$out"
python3 "$here/symbols.py" "$monza/CarlaUE4.pdb" "$monza/CarlaUE4.exe" "$out/symbols.inc"
"$llvm/clang-cl" --target=x86_64-pc-windows-msvc /c /O2 /fp:precise /MT /EHs-c- /GR- /GS- /w \
    /imsvc "$xwin/crt/include" /imsvc "$xwin/sdk/include/ucrt" /imsvc "$xwin/sdk/include/um" /imsvc "$xwin/sdk/include/shared" \
    /DWIN32 /DWIN64 /DNDEBUG /DPX_PHYSX_STATIC_LIB /DPX_PROFILE=1 /DPX_NVTX=0 /DPX_SUPPORT_PVD=1 \
    /I"$out" /I"$px/Include" /I"$px/Include/vehicle" /I"$px/Include/geometry" /I"$px/Include/common" /I"$px/Include/extensions" /I"$px/Source/Common/include" /I"$px/Source/PhysXVehicle/src" /I"$px/Source/Common/src" \
    /I"$shared/include" /I"$shared/src/foundation/include" \
    /Fo"$out/oracle.obj" -- "$here/oracle.cpp"
"$lld" /dll /nologo /Brepro /out:"$out/oracle.dll" \
    /libpath:"$xwin/crt/lib/x86_64" /libpath:"$xwin/sdk/lib/um/x86_64" /libpath:"$xwin/sdk/lib/ucrt/x86_64" \
    "$out/oracle.obj" libcmt.lib libucrt.lib libvcruntime.lib kernel32.lib
printf '%s\n' "$out/oracle.dll"
