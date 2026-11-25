#!/bin/sh
set -eu

epic=$(cd "${1:?Pass the Unreal Engine checkout}" && pwd)
reference=$(cd "${2:?Pass the NVIDIA PhysX 3.4 checkout}" && pwd)
test "$(git -C "$epic" rev-parse HEAD)" = 941e4c47bdc1aa5353d334137abcfeae1043783e
test "$(git -C "$reference" rev-parse HEAD)" = 5e42a5f112351a223c19c17bb331e6c55037b8eb
here=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
src="$epic/Engine/Source/ThirdParty/PhysX3"
out="$here/../RoarSim/build/epic_native"
px="$out/PhysX_3.4"
shared="$out/PxShared"
if [ ! -d "$px/Source" ]; then
    mkdir -p "$px/Source/compiler" "$shared"
    cp -R "$src/PhysX_3.4/Include" "$px/"
    cp -R "$src/PhysX_3.4/Source/"* "$px/Source/"
    cp -R "$src/PxShared/"* "$shared/"
    cp -R "$reference/PhysX_3.4/Snippets" "$px/"
    mkdir -p "$px/Source/compiler/make_osx64"
    cp "$reference"/PhysX_3.4/Source/compiler/make_osx64/Makefile* "$px/Source/compiler/make_osx64/"
fi
mkdir -p "$px/Lib/osx64" "$shared/lib/osx64"
python3 "$here/pipelines/epic/tesla_setup_header.py" "$out/tesla_setup.h"
python3 "$here/pipelines/epic/prepare_vehicle_snippet.py" "$px/Snippets/SnippetVehicle4W/SnippetVehicle4W.cpp" "$out/tesla_vehicle.cpp"
printf '%s\n' '#!/bin/sh' 'exec /usr/bin/clang++ "$@" -Wno-error' > "$out/clang"
chmod +x "$out/clang"
make -C "$px/Source/compiler/make_osx64" -j4 release \
    APPLE_OSX_SDK_CURRENT_VERSION="$(xcrun --show-sdk-path)" \
    CXX="$out/clang" CC=/usr/bin/clang CCLD=/usr/bin/clang++
clang++ -arch x86_64 -std=c++11 -O2 -DNDEBUG -DPX_PHYSX_STATIC_LIB -DPX_SUPPORT_PVD=0 \
    -I"$out" -I"$px/Include" -I"$px/Source/Common/src" -I"$px/Snippets/SnippetVehicle4W" -I"$px/Snippets/SnippetVehicleCommon" \
    -I"$shared/include" -I"$shared/src/foundation/include" \
    "$here/../monza_research/physx_tesla.cpp" \
    "$out/tesla_vehicle.cpp" \
    "$px/Snippets/SnippetVehicleCommon/SnippetVehicle4WCreate.cpp" \
    "$px/Snippets/SnippetVehicleCommon/SnippetVehicleCreate.cpp" \
    "$px/Snippets/SnippetVehicleCommon/SnippetVehicleSceneQuery.cpp" \
    "$px/Snippets/SnippetVehicleCommon/SnippetVehicleFilterShader.cpp" \
    "$px/Snippets/SnippetVehicleCommon/SnippetVehicleTireFriction.cpp" \
    "$px/Snippets/SnippetUtils/SnippetUtils.cpp" \
    -Wl,-all_load "$px"/Lib/osx64/*.a "$shared"/lib/osx64/*.a \
    -framework CoreFoundation -o "$out/physx_tesla"
printf '%s\n' "$out/physx_tesla"
