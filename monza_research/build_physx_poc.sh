#!/bin/sh
set -eu

root=$(cd "${1:?Pass the path to the PhysX 3.4 source checkout}" && pwd)
revision=$(git -C "$root" rev-parse HEAD)
test "$revision" = 5e42a5f112351a223c19c17bb331e6c55037b8eb
physx="$root/PhysX_3.4"
shared="$root/PxShared"
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
temp=$(mktemp -d)
trap 'rm -rf "$temp"' EXIT
python3 "$here/../roarsim_research/pipelines/epic/tesla_setup_header.py" "$temp/tesla_setup.h"
python3 "$here/../roarsim_research/pipelines/epic/prepare_vehicle_snippet.py" "$physx/Snippets/SnippetVehicle4W/SnippetVehicle4W.cpp" "$temp/tesla_vehicle.cpp"
printf '%s\n' '#!/bin/sh' 'exec /usr/bin/clang++ "$@" -Wno-error' > "$temp/clang"
chmod +x "$temp/clang"
make -C "$physx/Source/compiler/make_osx64" -j4 release \
    APPLE_OSX_SDK_CURRENT_VERSION="$(xcrun --show-sdk-path)" \
    CXX="$temp/clang" CC=/usr/bin/clang CCLD=/usr/bin/clang++ > "$temp/build.log" 2>&1 || { cat "$temp/build.log"; exit 1; }
for program in physx_poc physx_tesla; do
snippet="$physx/Snippets/SnippetVehicle4W/SnippetVehicle4W.cpp"
if [ "$program" = physx_tesla ]; then snippet="$temp/tesla_vehicle.cpp"; fi
clang++ -arch x86_64 -std=c++11 -O2 -DNDEBUG -DPX_PHYSX_STATIC_LIB -DPX_SUPPORT_PVD=0 \
    -I"$temp" -I"$physx/Include" -I"$physx/Source/Common/src" -I"$physx/Snippets/SnippetVehicle4W" -I"$physx/Snippets/SnippetVehicleCommon" -I"$shared/include" -I"$shared/src/foundation/include" \
    "$here/$program.cpp" \
    "$snippet" \
    "$physx/Snippets/SnippetVehicleCommon/SnippetVehicle4WCreate.cpp" \
    "$physx/Snippets/SnippetVehicleCommon/SnippetVehicleCreate.cpp" \
    "$physx/Snippets/SnippetVehicleCommon/SnippetVehicleSceneQuery.cpp" \
    "$physx/Snippets/SnippetVehicleCommon/SnippetVehicleFilterShader.cpp" \
    "$physx/Snippets/SnippetVehicleCommon/SnippetVehicleTireFriction.cpp" \
    "$physx/Snippets/SnippetUtils/SnippetUtils.cpp" \
    -Wl,-all_load "$physx"/Lib/osx64/*.a "$shared"/lib/osx64/*.a \
    -framework CoreFoundation -o "$here/$program"
done
"$here/physx_poc"
