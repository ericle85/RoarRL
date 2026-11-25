#!/bin/sh
set -eu

root=$(cd "${1:?Pass the path to the PhysX 3.4 source checkout}" && pwd)
xwin=$(cd "${2:?Pass the xwin splat directory}" && pwd)
variant=${3:-precise_dynamic}
test "$(git -C "$root" rev-parse HEAD)" = 5e42a5f112351a223c19c17bb331e6c55037b8eb
case "$variant" in
    precise_dynamic) fp=/fp:precise crt=/MD crtlibs="msvcrt.lib ucrt.lib vcruntime.lib" ;;
    precise_static) fp=/fp:precise crt=/MT crtlibs="libcmt.lib libucrt.lib libvcruntime.lib" ;;
    fast_static) fp=/fp:fast crt=/MT crtlibs="libcmt.lib libucrt.lib libvcruntime.lib" ;;
    *) echo "unknown variant $variant" >&2; exit 2 ;;
esac
here=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
monza="$here/../Monza"
out="$here/../RoarSim/build/$variant"
llvm=/opt/homebrew/opt/llvm/bin
lld=/opt/homebrew/opt/lld/bin/lld-link
dlls="$monza/Engine/Binaries/ThirdParty/PhysX3/Win64/VS2015"
mkdir -p "$out/obj" "$out/compat" "$out/gen"
echo '#include <typeinfo>' > "$out/compat/typeinfo.h"
px="$root/PhysX_3.4"
sh="$root/PxShared"
src="$px/Source/PhysXVehicle/src"
winc="/imsvc $out/compat /imsvc $xwin/crt/include /imsvc $xwin/sdk/include/ucrt /imsvc $xwin/sdk/include/um /imsvc $xwin/sdk/include/shared"
wlib="/libpath:$xwin/crt/lib/x86_64 /libpath:$xwin/sdk/lib/um/x86_64 /libpath:$xwin/sdk/lib/ucrt/x86_64"

cl() {
    "$llvm/clang-cl" --target=x86_64-pc-windows-msvc /c /O2 $fp /GR- /GS- $crt /EHs-c- /w $winc \
        /DWIN32 /DWIN64 /D_CRT_SECURE_NO_DEPRECATE /D_CRT_NONSTDC_NO_DEPRECATE /DPX_PHYSX_STATIC_LIB /DNDEBUG /DPX_PROFILE=1 /DPX_NVTX=0 /DPX_SUPPORT_PVD=1 \
        /I"$px/Source/Common/include" /I"$sh/include" /I"$sh/src/foundation/include" /I"$sh/src/fastxml/include" /I"$sh/src/pvd/include" \
        /I"$px/Include/vehicle" /I"$px/Include/common" /I"$px/Include/geometry" /I"$px/Include/extensions" /I"$px/Include/cloth" /I"$px/Include" \
        /I"$px/Include/pvd" /I"$px/Include/physxprofilesdk" /I"$px/Source/Common/src" /I"$src" /I"$px/Source/PhysXMetaData/extensions/include" \
        /I"$px/Source/PhysXExtensions/src/serialization/Xml" /I"$px/Source/PhysXMetaData/core/include" /I"$src/PhysXMetaData/include" /I"$px/Source/PvdSDK/src" \
        "$@"
}

find "$src" -name '*.cpp' | while read -r file; do
    cl /Fo"$out/obj/$(basename "$file" .cpp).obj" -- "$file"
done
python3 "$here/pipelines/vehicle_swap/vehicle_swap_table.py" "$monza/CarlaUE4/Binaries/Win64/CarlaUE4.pdb" "$monza/CarlaUE4/Binaries/Win64/CarlaUE4.exe" "$out/obj" "$out/gen"
cl /I"$out/gen" /Fo"$out/vehicle_swap.obj" -- "$here/pipelines/vehicle_swap/vehicle_swap.cpp"

for dll in PhysX3PROFILE_x64 PhysX3CommonPROFILE_x64 PxFoundationPROFILE_x64; do
    { echo "LIBRARY $dll.dll"; echo EXPORTS; "$llvm/llvm-objdump" -p "$dlls/$dll.dll" | awk '/Ordinal +RVA +Name/{f=1;next} f&&NF>=3{print $NF}'; } > "$out/$dll.def"
    "$llvm/llvm-dlltool" -m i386:x86-64 -d "$out/$dll.def" -l "$out/$dll.lib"
done

"$lld" /dll /nologo /Brepro /out:"$out/vehicle_swap.dll" $wlib "$out"/obj/*.obj "$out/vehicle_swap.obj" /def:"$out/gen/vehicle_swap.def" \
    "$out/PhysX3PROFILE_x64.lib" "$out/PhysX3CommonPROFILE_x64.lib" "$out/PxFoundationPROFILE_x64.lib" \
    $crtlibs kernel32.lib delayimp.lib \
    /delayload:PhysX3PROFILE_x64.dll /delayload:PhysX3CommonPROFILE_x64.dll /delayload:PxFoundationPROFILE_x64.dll 2>&1 | grep -v 'export of deleting dtor' || true
test -f "$out/vehicle_swap.dll"

"$llvm/clang-cl" --target=x86_64-pc-windows-msvc /c /O2 /MT $winc /Fo"$out/monza_launch.obj" -- "$here/pipelines/monza_launch.cpp"
"$lld" /nologo /Brepro /out:"$here/../RoarSim/build/monza_launch.exe" $wlib "$out/monza_launch.obj" libcmt.lib libucrt.lib libvcruntime.lib kernel32.lib
echo "$out/vehicle_swap.dll"
