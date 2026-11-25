set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")/../../.." && pwd)
physx="$root/RoarSim/build/unreal-4.26/Engine/Source/ThirdParty/PhysX3/PhysX_3.4"
shared="$root/RoarSim/build/unreal-4.26/Engine/Source/ThirdParty/PhysX3/PxShared"
set --
for directory in $(find "$physx/Source" -type d) $(find "$physx/Include" -type d) $(find "$shared" -type d); do
    set -- "$@" "-I$directory"
done
clang++ -w -DNDEBUG -std=c++11 "$@" "$root/RoarSim/pipelines/verify_live/actor_layout.cpp" -o "$root/RoarSim/pipelines/verify_live/actor_layout"
"$root/RoarSim/pipelines/verify_live/actor_layout"
