#define _FPCLASS_SNAN 1
#define _FPCLASS_QNAN 2
#define _FPCLASS_NINF 4
#define _FPCLASS_PINF 8
int _fpclass(double);

#include "vehicle/PxVehicleDrive4W.h"

int wheels[sizeof(physx::PxVehicleWheels)];
int wheel_simulation[sizeof(physx::PxVehicleWheelsSimData)];
int wheel_dynamics[sizeof(physx::PxVehicleWheelsDynData)];
int drive_dynamics[sizeof(physx::PxVehicleDriveDynData)];
int drive_4w[sizeof(physx::PxVehicleDrive4W)];
