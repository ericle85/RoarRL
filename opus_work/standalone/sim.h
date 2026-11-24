#pragma once
#include <windows.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <new>
#include <typeinfo>
#include <vector>
#include <string>
#include <emmintrin.h>
#define private public
#define protected public
#include "PxPhysicsAPI.h"
#include "vehicle/PxVehicleSDK.h"
#include "vehicle/PxVehicleDrive4W.h"
#include "vehicle/PxVehicleUpdate.h"
#include "vehicle/PxVehicleUtilControl.h"
#include "vehicle/PxVehicleTireFriction.h"
#include "PxVehicleSuspWheelTire4.h"
#include "PxVehicleSuspLimitConstraintShader.h"
#undef private
#undef protected

namespace monza {

using namespace physx;

std::vector<uint8_t> readFile(const char* path);

struct ExeImage {
    uint8_t* base = nullptr;
    bool load(const char* path);
    template <typename F>
    F at(uint32_t rva) const { return reinterpret_cast<F>(base + rva); }
};

struct Inputs {
    float rawSteer = 0, rawThrottle = 0, rawBrake = 0;
    bool rawHandbrake = false;
    float steer = 0, throttle = 0, brake = 0, handbrake = 0;
};

struct UeTransform {
    alignas(16) float rotation[4];
    alignas(16) float translation[4];
    alignas(16) float scale[4];
};

struct Sim {
    ExeImage exe;
    PxDefaultAllocator allocator;
    PxDefaultErrorCallback errors;
    PxFoundation* foundation = nullptr;
    PxPhysics* physics = nullptr;
    PxDefaultCpuDispatcher* dispatcher = nullptr;
    PxScene* scene = nullptr;
    PxSerializationRegistry* registry = nullptr;
    void* sceneMemory = nullptr;
    PxRigidDynamic* actor = nullptr;
    PxVehicleDrive4W* vehicle = nullptr;
    PxBatchQuery* batch = nullptr;
    PxRaycastQueryResult raycastResults[4] = {};
    PxRaycastHit raycastTouches[4] = {};
    PxWheelQueryResult wheelResults[4] = {};
    PxVehicleWheelQueryResult queryResults[1] = {};
    PxVehicleDrivableSurfaceToTireFrictionPairs* frictionPairs = nullptr;
    const PxVehicleTireData* tireData[4] = {};
    Inputs inputs;
    UeTransform component{};
    float relativeRotation[3] = {}, cachedRotator[3] = {};
    alignas(16) float cachedQuat[4] = {};
    float rootTranslation[3] = {}, rootRotation[4] = {0, 0, 0, 1};
    float dragCoefficient = 0.15f, chassisWidth = 180.0f, chassisHeight = 140.0f, debugDrag = 0.0f;

    bool create(const char* exePath, const char* scenePath, const char* setupPath, const char* frictionPath);
    void updateInputs(float steer, float throttle, float brake, bool handbrake);
    void raycasts();
    void tickVehicle(float dt);
    void updateDrag();
    void vehicleUpdate(float dt);
    float forwardSpeed() const;
    void simulate(float dt, bool lastSubstep);
    void initComponent(const float* captured);
    void syncComponent();
    void componentRotator(float* rotator);
};

}
