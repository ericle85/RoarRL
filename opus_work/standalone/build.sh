#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/.."
physx="$work/build/carla-unreal/Engine/Source/ThirdParty/PhysX3"
px="$physx/PhysX_3.4"
shared="$physx/PxShared"
xwin=${XWIN:-/private/tmp/xwin-sdk}
llvm=/opt/homebrew/opt/llvm/bin
lld=/opt/homebrew/opt/lld/bin/lld-link
vehicle_source=${PHYSX_SOURCE:-$work/build/physx34-src}
vehicle_commit=5e42a5f112351a223c19c17bb331e6c55037b8eb
[ -d "$vehicle_source/.git" ] || git clone https://github.com/NVIDIAGameWorks/PhysX-3.4.git "$vehicle_source"
[ "$(git -C "$vehicle_source" rev-parse HEAD)" = "$vehicle_commit" ] || git -C "$vehicle_source" checkout -q "$vehicle_commit"
vehicle_px="$vehicle_source/PhysX_3.4"
vehicle_shared="$vehicle_source/PxShared"
vehicle_src="$vehicle_px/Source/PhysXVehicle/src"
core="$work/build/core_epic_source"
out="$work/build/standalone"
mkdir -p "$out"
cl() {
    "$llvm/clang-cl" --target=x86_64-pc-windows-msvc /c /O2 /fp:precise /MD /EHs-c- /GR- /GS- /w /std:c++17 \
        /imsvc "$xwin/crt/include" /imsvc "$xwin/sdk/include/ucrt" /imsvc "$xwin/sdk/include/um" /imsvc "$xwin/sdk/include/shared" \
        /DWIN32 /DWIN64 /DNDEBUG /DPX_PHYSX_STATIC_LIB /DPX_PROFILE=1 /DPX_NVTX=0 /DPX_SUPPORT_PVD=1 \
        /I"$out" /I"$px/Include" /I"$px/Include/vehicle" /I"$px/Include/geometry" /I"$px/Include/common" /I"$px/Include/extensions" \
        /I"$px/Source/Common/include" /I"$px/Source/PhysXVehicle/src" /I"$px/Source/Common/src" /I"$shared/include" /I"$shared/src/foundation/include" "$@"
}
mkdir -p "$out/vehicle_obj" "$out/compat"
find "$out/vehicle_obj" -name '*.obj' -delete
printf '%s\n' '#include <typeinfo>' > "$out/compat/typeinfo.h"
python3 - "$vehicle_src/PxVehicleUpdate.cpp" "$out/PxVehicleUpdate.cpp" <<'PYCODE'
import sys
from pathlib import Path

source = Path(sys.argv[1]).read_text()
assert source.count("10*PxPi") == 8
Path(sys.argv[2]).write_text(source.replace("10*PxPi", "31.41592653589793f"))
PYCODE
find "$vehicle_src" -name '*.cpp' | while read -r file; do
    name=$(basename "$file")
    [ "$name" != PxVehicleUpdate.cpp ] || file="$out/PxVehicleUpdate.cpp"
    "$llvm/clang-cl" --target=x86_64-pc-windows-msvc /c /O2 /fp:precise /GR- /GS- /MD /EHs-c- /w \
        /imsvc "$out/compat" /imsvc "$xwin/crt/include" /imsvc "$xwin/sdk/include/ucrt" /imsvc "$xwin/sdk/include/um" /imsvc "$xwin/sdk/include/shared" \
        /DWIN32 /DWIN64 /D_CRT_SECURE_NO_DEPRECATE /D_CRT_NONSTDC_NO_DEPRECATE /DPX_PHYSX_STATIC_LIB /DNDEBUG /DPX_PROFILE=1 /DPX_NVTX=0 /DPX_SUPPORT_PVD=1 \
        /I"$vehicle_px/Source/Common/include" /I"$vehicle_shared/include" /I"$vehicle_shared/src/foundation/include" /I"$vehicle_shared/src/fastxml/include" /I"$vehicle_shared/src/pvd/include" \
        /I"$vehicle_px/Include/vehicle" /I"$vehicle_px/Include/common" /I"$vehicle_px/Include/geometry" /I"$vehicle_px/Include/extensions" /I"$vehicle_px/Include/cloth" /I"$vehicle_px/Include" \
        /I"$vehicle_px/Include/pvd" /I"$vehicle_px/Include/physxprofilesdk" /I"$vehicle_px/Source/Common/src" /I"$vehicle_src" /I"$vehicle_px/Source/PhysXMetaData/extensions/include" \
        /I"$vehicle_px/Source/PhysXExtensions/src/serialization/Xml" /I"$vehicle_px/Source/PhysXMetaData/core/include" /I"$vehicle_src/PhysXMetaData/include" /I"$vehicle_px/Source/PvdSDK/src" \
        /Fo"$out/vehicle_obj/${name%.cpp}.obj" -- "$file"
done
cl /Fo"$out/sim.obj" -- "$here/sim.cpp"
cl /Fo"$out/verify.obj" -- "$here/verify.cpp"
cl /Fo"$out/closed_loop.obj" -- "$here/closed_loop.cpp"
for dll in PhysX3PROFILE_x64 PhysX3CommonPROFILE_x64 PxFoundationPROFILE_x64 PhysX3CookingPROFILE_x64 PxPvdSDKPROFILE_x64; do
    [ -f "$out/$dll.lib" ] && continue
    { echo "LIBRARY $dll.dll"; echo EXPORTS; "$llvm/llvm-objdump" -p "$work/../Monza/Engine/Binaries/ThirdParty/PhysX3/Win64/VS2015/$dll.dll" | awk '/Ordinal +RVA +Name/{f=1;next} f&&NF>=3{print $NF}'; } > "$out/$dll.def"
    "$llvm/llvm-dlltool" -m i386:x86-64 -d "$out/$dll.def" -l "$out/$dll.lib"
done
for main in verify closed_loop; do
if ! "$lld" /nologo /base:0x180000000 /out:"$out/$main.exe" \
    /libpath:"$xwin/crt/lib/x86_64" /libpath:"$xwin/sdk/lib/um/x86_64" /libpath:"$xwin/sdk/lib/ucrt/x86_64" \
    "$out/$main.obj" "$out/sim.obj" "$out"/vehicle_obj/*.obj "$core/obj/PhysXExtensions.lib" \
    "$out/PhysX3PROFILE_x64.lib" "$out/PhysX3CommonPROFILE_x64.lib" "$out/PxFoundationPROFILE_x64.lib" "$out/PxPvdSDKPROFILE_x64.lib" "$out/PhysX3CookingPROFILE_x64.lib" \
    msvcrt.lib ucrt.lib vcruntime.lib kernel32.lib > "$out/$main.link.log" 2>&1; then
    cat "$out/$main.link.log" >&2
    exit 1
fi
done
cp "$work/../Monza/Engine/Binaries/ThirdParty/PhysX3/Win64/VS2015/"*.dll "$out/"
printf '%s\n' "$out/verify.exe"
