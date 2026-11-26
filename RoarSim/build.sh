#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here"
os=$(uname -s | tr "[:upper:]" "[:lower:]")
out="$work/build/standalone_$os"
epic="$here/src/physics/epic"
reference="$here/src/physics/nvidia"
wine=${WINE_SOURCE:-$here/src/math/wine}
mkdir -p "$out"
if [ ! -d "$out/core" ]; then cp -R "$epic" "$out/core"; fi
core="$out/core"
for file in GuRTreeQueries.cpp GuMidphaseRTree.cpp; do
    mesh_source="PhysX_3.4/Source/GeomUtils/src/mesh/$file"
    if ! cmp -s "$epic/$mesh_source" "$core/$mesh_source"; then
        rm -f "$out/core-pic"
        cp "$epic/$mesh_source" "$core/$mesh_source"
    fi
done
nobuiltin=$(for name in sin cos tan asin acos atan atan2 exp exp2 log log2 log10 pow fmod floor ceil rint lrint round scalbn; do printf -- "-fno-builtin-%s -fno-builtin-%sf " "$name" "$name"; done)
mkdir -p "$core/PhysX_3.4/Lib/osx64" "$core/PxShared/lib/osx64"
if [ "$os" = darwin ]; then
    arch="-arch x86_64"
    sdk=$(xcrun --show-sdk-path)
    printf '%s\n' '#!/bin/sh' "exec /usr/bin/clang++ \"\$@\" -w -fPIC -ffp-contract=off $nobuiltin" > "$out/clang"
else
    arch=
    sdk=/
    cat > "$out/clang" <<EOF
#!/bin/sh
skip=0
for arg do
    shift
    if [ "\$skip" = 1 ]; then skip=0; continue; fi
    case "\$arg" in -arch) skip=1; continue ;; -stdlib=libc++ | -mmacosx-version-min=*) continue ;; esac
    set -- "\$@" "\$arg"
done
exec clang++ "\$@" -w -fPIC -ffp-contract=off $nobuiltin -DDISABLE_CUDA_PHYSX
EOF
fi
chmod +x "$out/clang"
if [ ! -f "$core/PhysX_3.4/Lib/osx64/libPhysX3.a" ] || [ ! -f "$out/core-pic" ]; then
    make -C "$core/PhysX_3.4/Source/compiler/make_osx64" clean_release > "$out/core-clean.log" 2>&1
    make -C "$core/PhysX_3.4/Source/compiler/make_osx64" -j8 release \
        APPLE_OSX_SDK_CURRENT_VERSION="$sdk" CXX="$out/clang" CC=clang CCLD=clang++ > "$out/core-build.log" 2>&1
    touch "$out/core-pic"
fi
mkdir -p "$out/math" "$out/vehicle"
musl="$wine/libs/musl/src"
for name in sinf cosf tanf acosf asinf atanf atan2f expf logf powf floorf ceilf fmodf rintf floor round scalbn fabs fabsf __cosdf __sindf __tandf __rem_pio2f __rem_pio2_large __math_divzero __math_divzerof __math_invalid __math_invalidf __fpclassifyf exp2f_data logf_data powf_data; do
    clang $arch -std=c11 -O2 -fPIC -ffp-contract=off -fno-builtin \
        -D__cdecl= -D_DOMAIN=1 -D_SING=2 -D_OVERFLOW=3 -D_UNDERFLOW=4 \
        -D__BYTE_ORDER=1234 -D__LITTLE_ENDIAN=1234 -D__BIG_ENDIAN=4321 \
        -nostdinc -isystem "$wine/include/msvcrt" -isystem "$wine/include" -D_ACRTIMP= -D_NO_CRT_MATH_INLINE -D_USE_MATH_DEFINES -I"$musl/internal" -I"$musl/math" -c "$musl/math/$name.c" -o "$out/math/$name.o"
done
clang $arch -O2 -fPIC -ffp-contract=off -fno-builtin -c "$here/src/math/wine_math.c" -o "$out/math/wine_math.o"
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
    clang++ -w $arch -std=c++17 -O2 -fPIC -ffp-contract=off $nobuiltin -fno-strict-aliasing -fno-exceptions -fno-rtti \
        -DNDEBUG -DPX_PHYSX_STATIC_LIB -DPX_SUPPORT_PVD=0 -DDISABLE_CUDA_PHYSX \
        -I"$here/src/sim" -I"$here/src/math" -I"$px/Include" -I"$px/Include/vehicle" -I"$px/Include/geometry" -I"$px/Include/common" \
        -I"$px/Include/extensions" -I"$px/Include/cloth" -I"$px/Include/pvd" -I"$px/Include/physxprofilesdk" \
        -I"$px/Source/PhysXVehicle/src" -I"$px/Source/PhysXVehicle/src/PhysXMetaData/include" \
        -I"$px/Source/PhysXMetaData/extensions/include" -I"$px/Source/PhysXMetaData/core/include" \
        -I"$px/Source/PhysXExtensions/src/serialization/Xml" -I"$px/Source/Common/include" -I"$px/Source/Common/src" \
        -I"$shared/include" -I"$shared/src/foundation/include" -I"$shared/src/fastxml/include" -I"$shared/src/pvd/include" "$@"
}
for file in "$px"/Source/PhysXVehicle/src/*.cpp; do
    name=$(basename "$file" .cpp)
    if [ "$name" = PxVehicleUpdate ]; then
        compile -DROARSIM_VEHICLE_PORT -c "$out/vehicle/PxVehicleUpdate.cpp" -o "$out/vehicle/$name.o"
    else
        compile -c "$file" -o "$out/vehicle/$name.o"
    fi
done
px="$core/PhysX_3.4"
shared="$core/PxShared"
for name in sim shaders component native; do compile -c "$here/src/sim/$name.cpp" -o "$out/$name.o"; done
compile -c "$here/src/math/ue_math.cpp" -o "$out/ue_math.o"
compile -c "$here/tests/verify.cpp" -o "$out/verify.o"
compile -c "$here/tests/closed_loop.cpp" -o "$out/closed_loop.o"
compile -c "$here/tests/bench.cpp" -o "$out/bench.o"
set --
for dir in PhysX/src PhysX/src/buffering SimulationController/include GeomUtils/headers GeomUtils/src GeomUtils/src/mesh GeomUtils/src/convex GeomUtils/src/hf LowLevel/API/include SceneQuery/include; do set -- "$@" -I"$px/Source/$dir"; done
compile "$@" -c "$here/src/sim/car.cpp" -o "$out/car.o"
for dir in SimulationController/src LowLevelDynamics/include LowLevelDynamics/src LowLevel/software/include LowLevel/common/include/pipeline LowLevel/common/include/utils LowLevel/common/include/collision LowLevelAABB/include Common/src ../Include/GeomUtils GeomUtils/src/contact GeomUtils/src/pcm GeomUtils/src/gjk GeomUtils/src/common GeomUtils/src/intersection GeomUtils/src/distance LowLevel/common/include/collision; do set -- "$@" -I"$px/Source/$dir"; done
compile "$@" -c "$here/src/sim/step.cpp" -o "$out/step.o"
compile "$@" -c "$here/src/sim/collision.cpp" -o "$out/collision.o"
compile "$@" -c "$here/tests/shadow.cpp" -o "$out/shadow.o"
compile "$here/tests/layout.cpp" -o "$out/layout"
for name in verify closed_loop bench shadow; do
    set --
    for lib in "$core"/PhysX_3.4/Lib/osx64/*.a "$core"/PxShared/lib/osx64/*.a; do
        [ "$(basename "$lib")" = libPhysX3Vehicle.a ] || set -- "$@" "$lib"
    done
    if [ "$os" = darwin ]; then
        for lib do shift; set -- "$@" -Wl,-force_load,"$lib"; done
        system="-framework CoreFoundation"
    else
        set -- -Wl,--whole-archive "$@" -Wl,--no-whole-archive
        system="-lpthread -ldl"
    fi
    clang++ $arch -o "$out/$name" "$out/sim.o" "$out/shaders.o" "$out/ue_math.o" "$out/component.o" "$out/car.o" "$out/step.o" "$out/collision.o" "$out/$name.o" "$out"/vehicle/*.o "$out"/math/*.o \
        "$@" "$core/PhysX_3.4/Lib/osx64/libPhysX3Vehicle.a" $system
done

set --
for lib in "$core"/PhysX_3.4/Lib/osx64/*.a "$core"/PxShared/lib/osx64/*.a; do
    [ "$(basename "$lib")" = libPhysX3Vehicle.a ] || set -- "$@" "$lib"
done
if [ "$os" = darwin ]; then
    for lib do shift; set -- "$@" -Wl,-force_load,"$lib"; done
    shared_flags="-dynamiclib -framework CoreFoundation"
    extension=dylib
else
    set -- -Wl,--whole-archive "$@" -Wl,--no-whole-archive
    shared_flags="-shared -Wl,-Bsymbolic -lpthread -ldl"
    extension=so
fi
clang++ $arch $shared_flags -o "$out/libroarsim.$extension" "$out/sim.o" "$out/shaders.o" "$out/ue_math.o" "$out/component.o" "$out/car.o" "$out/step.o" "$out/collision.o" "$out/native.o" "$out"/vehicle/*.o "$out"/math/*.o "$@" "$core/PhysX_3.4/Lib/osx64/libPhysX3Vehicle.a"
if [ "$os" = linux ]; then
    compile "$here/tests/speed_test.cpp" -o "$out/speed_test" -L"$out" -lroarsim '-Wl,-rpath,$ORIGIN'
fi
