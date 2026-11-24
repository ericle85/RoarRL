#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/.."
monza="$work/../Monza/CarlaUE4/Binaries/Win64"
physx="$work/build/carla-unreal/Engine/Source/ThirdParty/PhysX3"
px="$physx/PhysX_3.4"
shared="$physx/PxShared"
xwin=${XWIN:-/private/tmp/xwin-sdk}
llvm=/opt/homebrew/opt/llvm/bin
lld=/opt/homebrew/opt/lld/bin/lld-link
vehicle="$work/build/precise_dynamic"
core="$work/build/core_epic_source"
out="$work/build/standalone"
mkdir -p "$out"
python3 "$here/symbols.py" "$monza/CarlaUE4.pdb" "$out/rvas.inc"
cl() {
    "$llvm/clang-cl" --target=x86_64-pc-windows-msvc /c /O2 /fp:precise /MD /EHs-c- /GR- /GS- /w /std:c++17 \
        /imsvc "$xwin/crt/include" /imsvc "$xwin/sdk/include/ucrt" /imsvc "$xwin/sdk/include/um" /imsvc "$xwin/sdk/include/shared" \
        /DWIN32 /DWIN64 /DNDEBUG /DPX_PHYSX_STATIC_LIB /DPX_PROFILE=1 /DPX_NVTX=0 /DPX_SUPPORT_PVD=1 \
        /I"$out" /I"$px/Include" /I"$px/Include/vehicle" /I"$px/Include/geometry" /I"$px/Include/common" /I"$px/Include/extensions" \
        /I"$px/Source/Common/include" /I"$px/Source/PhysXVehicle/src" /I"$px/Source/Common/src" /I"$shared/include" /I"$shared/src/foundation/include" "$@"
}
cl /Fo"$out/sim.obj" -- "$here/sim.cpp"
cl /Fo"$out/verify.obj" -- "$here/verify.cpp"
cl /Fo"$out/closed_loop.obj" -- "$here/closed_loop.cpp"
for dll in PhysX3CookingPROFILE_x64 PxPvdSDKPROFILE_x64; do
    [ -f "$out/$dll.lib" ] && continue
    { echo "LIBRARY $dll.dll"; echo EXPORTS; "$llvm/llvm-objdump" -p "$work/../Monza/Engine/Binaries/ThirdParty/PhysX3/Win64/VS2015/$dll.dll" | awk '/Ordinal +RVA +Name/{f=1;next} f&&NF>=3{print $NF}'; } > "$out/$dll.def"
    "$llvm/llvm-dlltool" -m i386:x86-64 -d "$out/$dll.def" -l "$out/$dll.lib"
done
for main in verify closed_loop; do
"$lld" /nologo /base:0x180000000 /out:"$out/$main.exe" \
    /libpath:"$xwin/crt/lib/x86_64" /libpath:"$xwin/sdk/lib/um/x86_64" /libpath:"$xwin/sdk/lib/ucrt/x86_64" \
    "$out/$main.obj" "$out/sim.obj" "$core/obj/PhysXExtensions.lib" \
    "$vehicle/PhysX3PROFILE_x64.lib" "$vehicle/PhysX3CommonPROFILE_x64.lib" "$vehicle/PxFoundationPROFILE_x64.lib" "$out/PxPvdSDKPROFILE_x64.lib" "$out/PhysX3CookingPROFILE_x64.lib" \
    msvcrt.lib ucrt.lib vcruntime.lib kernel32.lib 2>&1 | grep -v "export of deleting dtor" || true
done
test -f "$out/verify.exe"
cp "$work/../Monza/Engine/Binaries/ThirdParty/PhysX3/Win64/VS2015/"*.dll "$out/"
printf '%s\n' "$out/verify.exe"
