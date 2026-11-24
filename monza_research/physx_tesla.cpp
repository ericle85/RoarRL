#include <PxPhysicsAPI.h>
#include <vehicle/PxVehicleUtil.h>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>
#include "SnippetVehicleSceneQuery.h"

extern void initPhysics();
extern void cleanupPhysics();
extern physx::PxVehicleDrive4W* gVehicle4W;
extern physx::PxPhysics* gPhysics;
extern physx::PxCooking* gCooking;
extern physx::PxScene* gScene;
extern physx::PxBatchQuery* gBatchQuery;
extern snippetvehicle::VehicleSceneQueryData* gVehicleSceneQueryData;
extern physx::PxVehicleDrivableSurfaceToTireFrictionPairs* gFrictionPairs;

struct Control {
    float throttle;
    float brake;
    float steer;
};

static float interp(float dt, float current, float target, float rise, float fall) {
    const float delta = target - current;
    const bool rising = ((delta > 0.0f) == (current > 0.0f)) || (delta != 0.0f && current == 0.0f);
    const float limit = dt * (rising ? rise : fall);
    return current + std::fmax(-limit, std::fmin(limit, delta));
}

int main() {
    using namespace physx;
    #include "tesla_setup.h"
    float mass, maxRpm, inertia, dampingFull, dampingEngaged, dampingDisengaged, switchTime, clutchStrength, finalRatio, firstRatio;
    if (!(std::cin >> mass >> maxRpm >> inertia >> dampingFull >> dampingEngaged >> dampingDisengaged >> switchTime >> clutchStrength >> finalRatio >> firstRatio)) return 1;
    float rpm[3], torque[3];
    for (int i = 0; i < 3; ++i) if (!(std::cin >> rpm[i] >> torque[i])) return 1;
    float radius, damping, steer, brake, handbrake, lateralX, lateralY, longitudinal, friction;
    if (!(std::cin >> radius >> damping >> steer >> brake >> handbrake >> lateralX >> lateralY >> longitudinal >> friction)) return 1;
    float startSpeed, dragCoefficient, dragArea;
    int steps;
    if (!(std::cin >> startSpeed >> steps >> dragCoefficient >> dragArea)) return 1;
    if (mass <= 0 || maxRpm <= 0 || inertia <= 0 || radius <= 0 || torque[1] <= 0 || friction <= 0 || steps <= 0 || steps > 1000000) return 1;
    std::string mode;
    const bool replay = static_cast<bool>(std::cin >> mode);
    if (replay && mode != "replay") return 1;
    std::vector<Control> controls;
    if (replay) {
        controls.reserve(steps);
        for (int i = 0; i < steps; ++i) {
            Control control;
            if (!(std::cin >> control.throttle >> control.brake >> control.steer) ||
                !std::isfinite(control.throttle) || !std::isfinite(control.brake) || !std::isfinite(control.steer) ||
                control.throttle < 0 || control.throttle > 1 || control.brake < 0 || control.brake > 1 ||
                control.steer < -1 || control.steer > 1) return 1;
            controls.push_back(control);
        }
    }
    initPhysics();
    auto* actor = gVehicle4W->getRigidDynamicActor();
    PxConvexMeshDesc hull;
    hull.points.count = sizeof(teslaHull) / sizeof(teslaHull[0]);
    hull.points.stride = sizeof(PxVec3);
    hull.points.data = teslaHull;
    hull.flags = PxConvexFlag::eCOMPUTE_CONVEX;
    auto* mesh = gCooking->createConvexMesh(hull, gPhysics->getPhysicsInsertionCallback());
    PxShape* shapes[5];
    if (!mesh || gVehicle4W->mWheelsSimData.getNbWheels() != 4 || actor->getNbShapes() != 5 || actor->getShapes(shapes, 5) != 5) {
        if (mesh) mesh->release();
        cleanupPhysics();
        return 1;
    }
    shapes[4]->setGeometry(PxConvexMeshGeometry(mesh));
    PxConvexMeshGeometry actualGeometry;
    const bool replaced = shapes[4]->getConvexMeshGeometry(actualGeometry) && actualGeometry.convexMesh == mesh;
    mesh->release();
    if (!replaced) { cleanupPhysics(); return 1; }
    actor->setCMassLocalPose(PxTransform(teslaCOM));
    actor->setMassSpaceInertiaTensor(teslaInertia * (mass / 1845.0f));
    actor->setMass(mass);
    auto engine = gVehicle4W->mDriveSimData.getEngineData();
    engine.mMOI = inertia;
    engine.mPeakTorque = torque[1];
    engine.mMaxOmega = maxRpm * PxPi / 30.0f;
    engine.mDampingRateFullThrottle = dampingFull;
    engine.mDampingRateZeroThrottleClutchEngaged = dampingEngaged;
    engine.mDampingRateZeroThrottleClutchDisengaged = dampingDisengaged;
    engine.mTorqueCurve.clear();
    for (int i = 0; i < 3; ++i) engine.mTorqueCurve.addPair(rpm[i] / maxRpm, torque[i] / torque[1]);
    gVehicle4W->mDriveSimData.setEngineData(engine);
    auto gears = gVehicle4W->mDriveSimData.getGearsData();
    gears.mSwitchTime = switchTime;
    gears.mFinalRatio = finalRatio;
    gears.mRatios[PxVehicleGearsData::eFIRST] = firstRatio;
    gears.mNbRatios = PxVehicleGearsData::eFIRST + 1;
    gVehicle4W->mDriveSimData.setGearsData(gears);
    auto clutch = gVehicle4W->mDriveSimData.getClutchData();
    clutch.mStrength = clutchStrength;
    gVehicle4W->mDriveSimData.setClutchData(clutch);
    gVehicle4W->mWheelsSimData.setSubStepCount(5.0f, 3, 1);
    gVehicle4W->mWheelsSimData.setMinLongSlipDenominator(4.0f);
    for (PxU32 i = 0; i < 4; ++i) {
        auto wheel = gVehicle4W->mWheelsSimData.getWheelData(i);
        wheel.mRadius = radius / 100.0f;
        wheel.mWidth = 0.12f;
        wheel.mMass = 20.0f;
        wheel.mMOI = 0.5f * wheel.mMass * wheel.mRadius * wheel.mRadius;
        wheel.mDampingRate = damping;
        wheel.mMaxSteer = i < 2 ? steer * PxPi / 180.0f : 0.0f;
        wheel.mMaxBrakeTorque = brake;
        wheel.mMaxHandBrakeTorque = i < 2 ? 0.0f : handbrake;
        gVehicle4W->mWheelsSimData.setWheelData(i, wheel);
        auto tire = gVehicle4W->mWheelsSimData.getTireData(i);
        tire.mLatStiffX = lateralX;
        tire.mLatStiffY = lateralY;
        tire.mLongitudinalStiffnessPerUnitGravity = longitudinal;
        gVehicle4W->mWheelsSimData.setTireData(i, tire);
        gFrictionPairs->setTypePairFriction(0, tire.mType, friction);
        auto suspension = gVehicle4W->mWheelsSimData.getSuspensionData(i);
        suspension.mSprungMass = teslaSprungMasses[i] * mass / 1845.0f;
        suspension.mMaxCompression = 0.075f;
        suspension.mMaxDroop = 0.075f;
        suspension.mSpringStrength = 9.5f * 9.5f * suspension.mSprungMass;
        suspension.mSpringDamperRate = 2.0f * 9.5f * suspension.mSprungMass;
        suspension.mCamberAtRest = 0.0f;
        suspension.mCamberAtMaxCompression = 0.0f;
        suspension.mCamberAtMaxDroop = 0.0f;
        gVehicle4W->mWheelsSimData.setSuspensionData(i, suspension);
        gVehicle4W->mWheelsSimData.setWheelCentreOffset(i, teslaWheelOffsets[i]);
        gVehicle4W->mWheelsSimData.setSuspForceAppPointOffset(i, teslaWheelOffsets[i]);
        gVehicle4W->mWheelsSimData.setTireForceAppPointOffset(i, teslaWheelOffsets[i]);
    }
    auto ackermann = gVehicle4W->mDriveSimData.getAckermannGeometryData();
    ackermann.mAxleSeparation = teslaWheelOffsets[0].z - teslaWheelOffsets[2].z;
    ackermann.mFrontWidth = teslaWheelOffsets[1].x - teslaWheelOffsets[0].x;
    ackermann.mRearWidth = teslaWheelOffsets[3].x - teslaWheelOffsets[2].x;
    gVehicle4W->mDriveSimData.setAckermannGeometryData(ackermann);
    if ((actor->getCMassLocalPose().p - teslaCOM).magnitude() > 1e-5f ||
        (actor->getMassSpaceInertiaTensor() - teslaInertia * (mass / 1845.0f)).magnitude() > 1e-3f) {
        cleanupPhysics();
        return 1;
    }
    for (PxU32 i = 0; i < 4; ++i) {
        if ((gVehicle4W->mWheelsSimData.getWheelCentreOffset(i) - teslaWheelOffsets[i]).magnitude() > 1e-5f) {
            cleanupPhysics();
            return 1;
        }
    }
    gVehicle4W->mDriveDynData.forceGearChange(PxVehicleGearsData::eNEUTRAL); gVehicle4W->mDriveDynData.setAutoBoxSwitchTime(0.0f);
    gVehicle4W->mDriveDynData.setUseAutoGears(true);
    std::puts(replay ? "step,x_m,y_m,yaw_rad,speed_m_per_s" : "step,speed_m_per_s");
    Control smooth{0, 0, 0};
    const PxVehiclePadSmoothingData pad = {{6.0f, 6.0f, 12.0f, 2.5f, 2.5f}, {10.0f, 10.0f, 12.0f, 5.0f, 5.0f}};
    PxFixedSizeLookupTable<8> steerTable;
    steerTable.addPair(0.0f, 1.0f);
    steerTable.addPair(20.0f / 3.6f, 0.9f);
    steerTable.addPair(60.0f / 3.6f, 0.8f);
    steerTable.addPair(120.0f / 3.6f, 0.7f);
    PxVec3 initialPosition(0), initialForward(0), initialRight(0);
    for (int step = -30; step < steps; ++step) {
        if (step == 0 && startSpeed > 0) {
            const auto forward = actor->getGlobalPose().q.rotate(PxVec3(0, 0, 1));
            actor->setLinearVelocity(forward * startSpeed);
            actor->setAngularVelocity(PxVec3(0));
            const float wheelOmega = startSpeed / (radius / 100.0f);
            for (PxU32 i = 0; i < 4; ++i) gVehicle4W->mWheelsDynData.setWheelRotationSpeed(i, wheelOmega);
            gVehicle4W->mDriveDynData.setEngineRotationSpeed(wheelOmega * firstRatio * finalRatio);
        }
        if (step == 0) {
            initialPosition = actor->getGlobalPose().p;
            initialForward = actor->getGlobalPose().q.rotate(PxVec3(0, 0, 1));
            initialForward.y = 0;
            initialForward.normalize();
            initialRight = PxVec3(initialForward.z, 0, -initialForward.x);
        }
        const Control control = step < 0 ? Control{0, 0, 0} : replay ? controls[step] : Control{1, 0, 0};
        smooth.throttle = interp(0.05f, smooth.throttle, control.throttle, 6.0f, 10.0f);
        smooth.brake = interp(0.05f, smooth.brake, control.brake, 6.0f, 10.0f);
        smooth.steer = interp(0.05f, smooth.steer, control.steer, 2.5f, 5.0f);
        for (int substep = 0; substep < 5; ++substep) {
            PxVehicleWheels* vehicles[] = {gVehicle4W};
            auto* results = gVehicleSceneQueryData->getRaycastQueryResultBuffer(0);
            PxVehicleSuspensionRaycasts(gBatchQuery, 1, vehicles, gVehicleSceneQueryData->getQueryResultBufferSize(), results);
            PxWheelQueryResult wheelResults[PX_MAX_NB_WHEELS];
            PxVehicleWheelQueryResult queries[] = {{wheelResults, 4}};
            const auto forward = actor->getGlobalPose().q.rotate(PxVec3(0, 0, 1));
            const float forwardSpeed = actor->getLinearVelocity().dot(forward);
            if (std::fabs(forwardSpeed) > 0.01f) actor->addForce(-forward * (0.625f * forwardSpeed * std::fabs(forwardSpeed) * dragCoefficient * dragArea));
            PxVehicleDrive4WRawInputData raw;
            raw.setAnalogAccel(smooth.throttle);
            raw.setAnalogBrake(smooth.brake);
            raw.setAnalogSteer(smooth.steer);
            raw.setAnalogHandbrake(0.0f);
            PxVehicleDrive4WSmoothAnalogRawInputsAndSetAnalogInputs(pad, steerTable, raw, 0.01f, false, *gVehicle4W);
            PxVehicleUpdates(0.01f, gScene->getGravity(), *gFrictionPairs, 1, vehicles, queries);
            gScene->simulate(0.01f);
            gScene->fetchResults(true);
        }
        if (step >= 0) {
            const auto speed = actor->getLinearVelocity().magnitude();
            if (!std::isfinite(speed)) { cleanupPhysics(); return 1; }
            if (replay) {
                const auto pose = actor->getGlobalPose();
                const auto forward = pose.q.rotate(PxVec3(0, 0, 1));
                const auto offset = pose.p - initialPosition;
                const auto velocity = actor->getLinearVelocity();
                std::printf("%d,%.8f,%.8f,%.8f,%.8f\n", step, offset.dot(initialForward), -offset.dot(initialRight),
                            std::atan2(-forward.dot(initialRight), forward.dot(initialForward)), std::hypot(velocity.x, velocity.z));
            } else {
                std::printf("%d,%.8f\n", step, speed);
            }
        }
    }
    cleanupPhysics();
}
