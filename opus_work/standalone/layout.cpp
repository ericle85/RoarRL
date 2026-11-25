#include "sim.h"
#include <cstddef>
using namespace physx;
#define P(T,F) std::printf(#T "." #F " %zu\n", offsetof(T,F))
#define S(T) std::printf(#T " size %zu\n", sizeof(T))
int main() {
S(PxVehicleWheelsSimData); P(PxVehicleWheelsSimData,mNormalisedLoadFilter); P(PxVehicleWheelsSimData,mWheels4SimData); P(PxVehicleWheelsSimData,mNbWheels4); P(PxVehicleWheelsSimData,mNbActiveWheels); P(PxVehicleWheelsSimData,mAntiRollBars); P(PxVehicleWheelsSimData,mNbAntiRollBars4); P(PxVehicleWheelsSimData,mActiveWheelsBitmapBuffer); P(PxVehicleWheelsSimData,mThresholdLongitudinalSpeed);
S(PxVehicleWheels4SimData); P(PxVehicleWheels4SimData,mSuspensions); P(PxVehicleWheels4SimData,mWheels); P(PxVehicleWheels4SimData,mTires); P(PxVehicleWheels4SimData,mTireForceAppPointOffsets); P(PxVehicleWheels4SimData,mWheelCentreOffsets); P(PxVehicleWheels4SimData,mTireRestLoads); P(PxVehicleWheels4SimData,mWheelShapeMap);
S(PxVehicleDriveSimData4W); P(PxVehicleDriveSimData4W,mEngine); P(PxVehicleDriveSimData4W,mGears); P(PxVehicleDriveSimData4W,mClutch); P(PxVehicleDriveSimData4W,mAutoBox); P(PxVehicleDriveSimData4W,mDiff); P(PxVehicleDriveSimData4W,mAckermannGeometry);
S(PxVehicleAntiRollBarData); S(PxRaycastQueryResult); P(PxRaycastQueryResult,block); P(PxRaycastQueryResult,hasBlock); P(PxRaycastQueryResult,nbTouches);
}
