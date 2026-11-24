import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "oracle"))
from symbols import publics

SYMBOLS = {
    "UeTireForce": "?PxVehicleComputeTireForceDefault@@YAXPEBXMMMMMMMMMMMMAEAM111@Z",
    "UeForwardVector": "?GetForwardVector@USceneComponent@@QEBA?AUFVector@@XZ",
    "UeAtan2": "?Atan2@FGenericPlatformMath@@SAMMM@Z",
    "InitVehicleSdk": "PxInitVehicleSDK",
    "SetBasisVectors": "?PxVehicleSetBasisVectors@physx@@YAXAEBVPxVec3@1@0@Z",
    "WheelsSimAllocate": "?allocate@PxVehicleWheelsSimData@physx@@SAPEAV12@I@Z",
    "WheelsSimFree": "?free@PxVehicleWheelsSimData@physx@@QEAAXXZ",
    "Drive4WAllocate": "?allocate@PxVehicleDrive4W@physx@@SAPEAV12@I@Z",
    "Drive4WSetup": "?setup@PxVehicleDrive4W@physx@@QEAAXPEAVPxPhysics@2@PEAVPxRigidDynamic@2@AEBVPxVehicleWheelsSimData@2@AEBVPxVehicleDriveSimData4W@2@I@Z",
    "Drive4WRestState": "?setToRestState@PxVehicleDrive4W@physx@@QEAAXXZ",
    "SetTireShader": "?setTireForceShaderFunction@PxVehicleWheelsDynData@physx@@QEAAXP6AXPEBXMMMMMMMMMMMMAEAM111@Z@Z",
    "SetTireShaderData": "?setTireForceShaderData@PxVehicleWheelsDynData@physx@@QEAAXIPEBX@Z",
    "FrictionAllocate": "?allocate@PxVehicleDrivableSurfaceToTireFrictionPairs@physx@@SAPEAV12@II@Z",
    "FrictionSetup": "?setup@PxVehicleDrivableSurfaceToTireFrictionPairs@physx@@QEAAXIIPEAPEBVPxMaterial@2@PEBUPxVehicleDrivableSurfaceType@2@@Z",
    "FrictionSetPair": "?setTypePairFriction@PxVehicleDrivableSurfaceToTireFrictionPairs@physx@@QEAAXIIM@Z",
    "GetTireData": "?getTireData@PxVehicleWheelsSimData@physx@@QEBAAEBVPxVehicleTireData@2@I@Z",
    "ForwardSpeed": "?computeForwardSpeed@PxVehicleWheels@physx@@QEBAMXZ",
    "Raycasts": "?PxVehicleSuspensionRaycasts@physx@@YAXPEAVPxBatchQuery@1@IPEAPEAVPxVehicleWheels@1@IPEAU?$PxBatchQueryResult@UPxRaycastHit@physx@@@1@PEB_N@Z",
    "Updates": "?PxVehicleUpdates@physx@@YAXMAEBVPxVec3@1@AEBVPxVehicleDrivableSurfaceToTireFrictionPairs@1@IPEAPEAVPxVehicleWheels@1@PEAUPxVehicleWheelQueryResult@1@PEAUPxVehicleConcurrentUpdateData@1@@Z",
    "Smooth": "?PxVehicleDrive4WSmoothAnalogRawInputsAndSetAnalogInputs@physx@@YAXAEBUPxVehiclePadSmoothingData@1@AEBV?$PxFixedSizeLookupTable@$07@1@AEBVPxVehicleDrive4WRawInputData@1@M_NAEAVPxVehicleDrive4W@1@@Z",
}


def main():
    table = publics(Path(sys.argv[1]))
    Path(sys.argv[2]).write_text("".join(f"static constexpr uint32_t rva{key} = {table[name]:#x};\n" for key, name in SYMBOLS.items()))


if __name__ == "__main__":
    main()
