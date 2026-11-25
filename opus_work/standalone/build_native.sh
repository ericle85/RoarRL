#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/.."
out="$work/build/standalone_native"
epic="$work/build/epic_native"
reference="$work/build/physx34-src"
wine=${WINE_SOURCE:-$work/build/wine-10.0}
[ -d "$wine/.git" ] || git clone --depth 1 --branch wine-10.0 https://github.com/wine-mirror/wine.git "$wine"
[ "$(git -C "$wine" rev-parse HEAD)" = b073859675060c9211fcbccfd90e4e87520dc2c2 ]
[ "$(git -C "$reference" rev-parse HEAD)" = 5e42a5f112351a223c19c17bb331e6c55037b8eb ]
mkdir -p "$out"
if [ ! -d "$out/core" ]; then cp -R "$epic" "$out/core"; fi
core="$out/core"
printf '%s\n' '#!/bin/sh' 'exec /usr/bin/clang++ "$@" -w -ffp-contract=off -fno-builtin' > "$out/clang"
chmod +x "$out/clang"
make -C "$core/PhysX_3.4/Source/compiler/make_osx64" clean_release > "$out/core-clean.log" 2>&1
make -C "$core/PhysX_3.4/Source/compiler/make_osx64" -j8 release \
    APPLE_OSX_SDK_CURRENT_VERSION="$(xcrun --show-sdk-path)" CXX="$out/clang" CC=/usr/bin/clang CCLD=/usr/bin/clang++ > "$out/core-build.log" 2>&1
mkdir -p "$out/math" "$out/vehicle"
musl="$wine/libs/musl/src"
for name in sinf cosf tanf acosf asinf atanf atan2f expf logf powf floorf ceilf fmodf rintf floor round scalbn fabs fabsf __cosdf __sindf __tandf __rem_pio2f __rem_pio2_large __math_divzero __math_divzerof __math_invalid __math_invalidf exp2f_data logf_data powf_data; do
    clang -arch x86_64 -std=c11 -O2 -ffp-contract=off -fno-builtin \
        -D__cdecl= -D_DOMAIN=1 -D_SING=2 -D_OVERFLOW=3 -D_UNDERFLOW=4 \
        -D__BYTE_ORDER=1234 -D__LITTLE_ENDIAN=1234 -D__BIG_ENDIAN=4321 \
        -I"$musl/internal" -I"$musl/math" -c "$musl/math/$name.c" -o "$out/math/$name.o"
done
clang -arch x86_64 -O2 -ffp-contract=off -fno-builtin -c "$here/wine_math.c" -o "$out/math/wine_math.o"
px="$reference/PhysX_3.4"
shared="$reference/PxShared"
python3 - "$px/Source/PhysXVehicle/src/PxVehicleUpdate.cpp" "$out/vehicle/PxVehicleUpdate.cpp" <<'PY'
import sys
from pathlib import Path
source = Path(sys.argv[1]).read_text()
assert source.count("10*PxPi") == 8
Path(sys.argv[2]).write_text(source.replace("10*PxPi", "31.41592653589793f"))
PY
compile() {
    clang++ -w -arch x86_64 -std=c++17 -O2 -ffp-contract=off -fno-builtin -fno-exceptions -fno-rtti \
        -DNDEBUG -DPX_PHYSX_STATIC_LIB -DPX_SUPPORT_PVD=0 \
        -I"$px/Include" -I"$px/Include/vehicle" -I"$px/Include/geometry" -I"$px/Include/common" \
        -I"$px/Include/extensions" -I"$px/Include/cloth" -I"$px/Include/pvd" -I"$px/Include/physxprofilesdk" \
        -I"$px/Source/PhysXVehicle/src" -I"$px/Source/PhysXVehicle/src/PhysXMetaData/include" \
        -I"$px/Source/PhysXMetaData/extensions/include" -I"$px/Source/PhysXMetaData/core/include" \
        -I"$px/Source/PhysXExtensions/src/serialization/Xml" -I"$px/Source/Common/include" -I"$px/Source/Common/src" \
        -I"$shared/include" -I"$shared/src/foundation/include" -I"$shared/src/fastxml/include" -I"$shared/src/pvd/include" "$@"
}
for file in "$px"/Source/PhysXVehicle/src/*.cpp; do
    name=$(basename "$file" .cpp)
    [ "$name" != PxVehicleUpdate ] || file="$out/vehicle/PxVehicleUpdate.cpp"
    compile -c "$file" -o "$out/vehicle/$name.o"
done
px="$core/PhysX_3.4"
shared="$core/PxShared"
for name in sim shaders ue_math component verify closed_loop; do compile -c "$here/$name.cpp" -o "$out/$name.o"; done
set --
for dir in PhysX/src PhysX/src/buffering SimulationController/include GeomUtils/headers GeomUtils/src GeomUtils/src/mesh GeomUtils/src/convex GeomUtils/src/hf LowLevel/API/include SceneQuery/include; do set -- "$@" -I"$px/Source/$dir"; done
compile "$@" -c "$here/car.cpp" -o "$out/car.o"
compile "$here/layout.cpp" -o "$out/layout"
for name in verify closed_loop; do
    set --
    for lib in "$core"/PhysX_3.4/Lib/osx64/*.a "$core"/PxShared/lib/osx64/*.a; do
        [ "$(basename "$lib")" = libPhysX3Vehicle.a ] || set -- "$@" -Wl,-force_load,"$lib"
    done
    clang++ -arch x86_64 -o "$out/$name" "$out/sim.o" "$out/shaders.o" "$out/ue_math.o" "$out/component.o" "$out/car.o" "$out/$name.o" "$out"/vehicle/*.o "$out"/math/*.o \
        "$@" "$core/PhysX_3.4/Lib/osx64/libPhysX3Vehicle.a" -framework CoreFoundation
done
