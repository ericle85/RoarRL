#define _FPCLASS_SNAN 1
#define _FPCLASS_QNAN 2
#define _FPCLASS_NINF 4
#define _FPCLASS_PINF 8
int _fpclass(double);

#include "vehicle/PxVehicleDrive4W.h"
#include "vehicle/PxVehicleUpdate.h"

int a[sizeof(physx::PxVehicleWheels)];
int b[sizeof(physx::PxVehicleDrive)];
int c[sizeof(physx::PxVehicleWheelsSimData)];
int d[sizeof(physx::PxVehicleEngineData)];
int e[sizeof(physx::PxVehicleGearsData)];
int f[sizeof(physx::PxVehicleAutoBoxData)];
int g[sizeof(physx::PxVehicleDifferential4WData)];
int h[sizeof(physx::PxVehicleAckermannGeometryData)];
int i[sizeof(physx::PxVehicleClutchData)];
int j[sizeof(physx::PxVehicleTireLoadFilterData)];
int k[sizeof(physx::PxVehicleWheelData)];
int l[sizeof(physx::PxVehicleSuspensionData)];
int m[sizeof(physx::PxVehicleTireData)];
int n[sizeof(physx::PxVehicleWheelsDynData)];
int o[sizeof(physx::PxVehicleDriveSimData)];
int p[sizeof(physx::PxVehicleDriveDynData)];
int q[sizeof(physx::PxVehicleDriveSimData4W)];
int r[sizeof(physx::PxVehicleDrive4W)];
int s[sizeof(physx::PxVehicleWheelQueryResult)];
int t[sizeof(physx::PxVehicleWheelConcurrentUpdateData)];
