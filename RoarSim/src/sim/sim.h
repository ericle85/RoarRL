#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <new>
#include <typeinfo>
#include <vector>
#include <string>
#include <memory>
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
extern const PxTransform monzaBodyPose;
void setBodyPose(PxRigidDynamic& actor, const PxTransform& bodyPose);
PxRigidDynamic* buildCar(PxPhysics& physics, PxScene& scene, PxCollection& assets, const PxMaterial& material, const PxTransform& bodyPose, PxU32 queryId);
void tireShader(const void* shaderData, const PxF32 tireFriction, const PxF32 longSlip, const PxF32 latSlip, const PxF32, const PxF32,
                const PxF32 wheelRadius, const PxF32, const PxF32 restTireLoad, const PxF32 normalisedTireLoad, const PxF32 tireLoad,
                const PxF32 gravity, const PxF32 recipGravity, PxF32& wheelTorque, PxF32& tireLongForceMag, PxF32& tireLatForceMag, PxF32&);
PxQueryHitType::Enum wheelRaycastPreFilter(PxFilterData suspension, PxFilterData hit, const void*, PxU32, PxHitFlags&);
PxFilterFlags simFilterShader(PxFilterObjectAttributes attributes0, PxFilterData filterData0, PxFilterObjectAttributes attributes1, PxFilterData filterData1,
                              PxPairFlags& pairFlags, const void*, PxU32);

struct Collision;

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

struct PeakContactImpulse : PxSimulationEventCallback {
    const PxActor* car = nullptr;
    PxVec3 impulse = PxVec3(0);
    void clear() { impulse = PxVec3(0); }
    void onContact(const PxContactPairHeader& header, const PxContactPair* pairs, PxU32 count) override;
    void onConstraintBreak(PxConstraintInfo*, PxU32) override {}
    void onWake(PxActor**, PxU32) override {}
    void onSleep(PxActor**, PxU32) override {}
    void onTrigger(PxTriggerPair*, PxU32) override {}
    void onAdvance(const PxRigidBody* const*, const PxTransform*, const PxU32) override {}
};

struct Sim {
    PxDefaultAllocator allocator;
    PxDefaultErrorCallback errors;
    PxFoundation* foundation = nullptr;
    PxPhysics* physics = nullptr;
    PxDefaultCpuDispatcher* dispatcher = nullptr;
    PxScene* scene = nullptr;
    PxSerializationRegistry* registry = nullptr;
    void* sceneMemory = nullptr;
    PxCollection* assets = nullptr;
    PxMaterial* wheelMaterial = nullptr;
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
    PeakContactImpulse contacts;
    UeTransform component{};
    float relativeRotation[3] = {}, cachedRotator[3] = {};
    alignas(16) float cachedQuat[4] = {};
    float rootTranslation[3] = {}, rootRotation[4] = {0, 0, 0, 1};
    float boneTranslation[3] = {}, boneRotation[4] = {0, 0, 0, 1};
    float dragCoefficient = 0.15f, chassisWidth = 180.0f, chassisHeight = 140.0f, debugDrag = 0.0f;
    bool lastReverse = false;
    int appliedGear = 0;
    std::shared_ptr<Collision> port;
    bool portStale = true;

    ~Sim();
    bool create(const char* trackPath, const char* setupPath, const char* frictionPath, const PxTransform& bodyPose);
    bool initScene(const char* trackPath);
    bool initVehicle(const char* setupPath, const PxTransform& bodyPose, PxMaterial*& road);
    void initQueries();
    bool initFriction(const char* frictionPath, PxMaterial* road);
    void reset(const PxTransform& pose, const float* captured);
    void processControl(bool reverse);
    int currentGear() const;
    void updateInputs(float steer, float throttle, float brake, bool handbrake);
    void raycasts();
    void raycastsPhysX();
    void tickVehicle(float dt);
    void updateDrag();
    void vehicleUpdate(float dt);
    void vehicleUpdatePhysX(float dt);
    float forwardSpeed() const;
    bool initPort();
    void simulate(float dt, bool lastSubstep);
    void simulatePhysX(float dt, bool lastSubstep);
    void initComponent(const float* captured);
    void syncComponent();
    bool moveComponent(const float* goal, const float* moveQuat);
    void teleport(const float* location, const float* rotator);
    void componentRotator(float* rotator);
};

}
