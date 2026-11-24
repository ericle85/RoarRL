#include <cstdio>
#include <cstddef>
#include "PxVehicleSuspWheelTire4.h"
int main() {
 using namespace physx;
 std::printf("size=%zu cached_offset=%zu cached_friction=%zu cached_counts=%zu cached_planes=%zu\n",sizeof(PxVehicleWheels4DynData),offsetof(PxVehicleWheels4DynData,mQueryOrCachedHitResults),offsetof(PxVehicleWheels4DynData::CachedSuspLineSceneQuerytHitResult,mFrictionMultipliers),offsetof(PxVehicleWheels4DynData::CachedSuspLineSceneQuerytHitResult,mCounts),offsetof(PxVehicleWheels4DynData::CachedSuspLineSceneQuerytHitResult,mPlanes));
}
