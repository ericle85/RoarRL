set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
physx="$root/opus_work/build/unreal-4.26/Engine/Source/ThirdParty/PhysX3/PhysX_3.4"
shared="$root/opus_work/build/unreal-4.26/Engine/Source/ThirdParty/PhysX3/PxShared"
set --
for directory in $(find "$physx/Source" -type d) $(find "$physx/Include" -type d) $(find "$shared" -type d); do
    set -- "$@" "-I$directory"
done
clang++ -w -DNDEBUG -std=c++11 "$@" "$root/opus_work/verify_live/actor_layout.cpp" -o "$root/opus_work/verify_live/actor_layout"
"$root/opus_work/verify_live/actor_layout"
