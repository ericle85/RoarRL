#include <PxPhysicsAPI.h>
#include <vehicle/PxVehicleUtil.h>
#include <cmath>
#include <cstdio>
#include <iostream>
#include "SnippetVehicleSceneQuery.h"

extern void initPhysics();
extern void cleanupPhysics();
extern physx::PxVehicleDrive4W* gVehicle4W;
extern physx::PxScene* gScene;
extern physx::PxBatchQuery* gBatchQuery;
extern snippetvehicle::VehicleSceneQueryData* gVehicleSceneQueryData;
extern physx::PxVehicleDrivableSurfaceToTireFrictionPairs* gFrictionPairs;

int main() {
    using namespace physx;
    float mass, maxRpm, inertia, dampingFull, dampingEngaged, dampingDisengaged, switchTime, clutchStrength, finalRatio, firstRatio;
    if (!(std::cin >> mass >> maxRpm >> inertia >> dampingFull >> dampingEngaged >> dampingDisengaged >> switchTime >> clutchStrength >> finalRatio >> firstRatio)) return 1;
    float rpm[3], torque[3];
    for (int i = 0; i < 3; ++i) if (!(std::cin >> rpm[i] >> torque[i])) return 1;
    float radius, damping, steer, brake, handbrake, lateralX, lateralY, longitudinal, friction;
    if (!(std::cin >> radius >> damping >> steer >> brake >> handbrake >> lateralX >> lateralY >> longitudinal >> friction)) return 1;
    float startSpeed, dragCoefficient, dragArea;
    int steps;
    if (!(std::cin >> startSpeed >> steps >> dragCoefficient >> dragArea)) return 1;
    if (mass <= 0 || maxRpm <= 0 || inertia <= 0 || radius <= 0 || torque[1] <= 0 || friction <= 0) return 1;
    initPhysics();
    auto* actor = gVehicle4W->getRigidDynamicActor();
    const float oldMass = actor->getMass();
    actor->setMassSpaceInertiaTensor(actor->getMassSpaceInertiaTensor() * (mass / oldMass));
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
        suspension.mSprungMass *= mass / oldMass;
        suspension.mMaxCompression = 0.075f;
        suspension.mMaxDroop = 0.075f;
        suspension.mSpringStrength = 9.5f * 9.5f * suspension.mSprungMass;
        suspension.mSpringDamperRate = 2.0f * 9.5f * suspension.mSprungMass;
        gVehicle4W->mWheelsSimData.setSuspensionData(i, suspension);
    }
    gVehicle4W->mDriveDynData.forceGearChange(PxVehicleGearsData::eFIRST);
    gVehicle4W->mDriveDynData.setUseAutoGears(true);
    std::puts("step,speed_m_per_s");
    for (int step = -30; step < steps; ++step) {
        if (step == 0 && startSpeed > 0) {
            const auto forward = actor->getGlobalPose().q.rotate(PxVec3(0, 0, 1));
            actor->setLinearVelocity(forward * startSpeed);
            actor->setAngularVelocity(PxVec3(0));
            const float wheelOmega = startSpeed / (radius / 100.0f);
            for (PxU32 i = 0; i < 4; ++i) gVehicle4W->mWheelsDynData.setWheelRotationSpeed(i, wheelOmega);
            gVehicle4W->mDriveDynData.setEngineRotationSpeed(wheelOmega * firstRatio * finalRatio);
        }
        gVehicle4W->mDriveDynData.setAnalogInput(PxVehicleDrive4WControl::eANALOG_INPUT_ACCEL, step < 0 ? 0.0f : 1.0f);
        for (int substep = 0; substep < 5; ++substep) {
            PxVehicleWheels* vehicles[] = {gVehicle4W};
            auto* results = gVehicleSceneQueryData->getRaycastQueryResultBuffer(0);
            PxVehicleSuspensionRaycasts(gBatchQuery, 1, vehicles, gVehicleSceneQueryData->getQueryResultBufferSize(), results);
            PxWheelQueryResult wheelResults[PX_MAX_NB_WHEELS];
            PxVehicleWheelQueryResult queries[] = {{wheelResults, 4}};
            const auto forward = actor->getGlobalPose().q.rotate(PxVec3(0, 0, 1));
            const float forwardSpeed = actor->getLinearVelocity().dot(forward);
            if (std::fabs(forwardSpeed) > 0.01f) actor->addForce(-forward * (0.625f * forwardSpeed * std::fabs(forwardSpeed) * dragCoefficient * dragArea));
            PxVehicleUpdates(0.01f, gScene->getGravity(), *gFrictionPairs, 1, vehicles, queries);
            gScene->simulate(0.01f);
            gScene->fetchResults(true);
        }
        if (step >= 0) {
            const auto speed = actor->getLinearVelocity().magnitude();
            if (!std::isfinite(speed)) { cleanupPhysics(); return 1; }
            std::printf("%d,%.8f\n", step, speed);
        }
    }
    cleanupPhysics();
}
