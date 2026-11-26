#include "collision.h"
#include "NpPhysics.h"
#include <chrono>

using namespace monza;
using Clock = std::chrono::steady_clock;

static double phases[6];

template <typename F> static void timed(int phase, F&& run) {
    const auto start = Clock::now();
    run();
    phases[phase] += std::chrono::duration<double>(Clock::now() - start).count();
}

static uint64_t mix(uint64_t hash, const void* data, size_t size) {
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < size; ++i) hash = (hash ^ bytes[i]) * 1099511628211ull;
    return hash;
}

static uint64_t hashState(Sim& sim, uint64_t hash) {
    const PxTransform pose = sim.actor->getGlobalPose();
    const PxVec3 linear = sim.actor->getLinearVelocity();
    const PxVec3 angular = sim.actor->getAngularVelocity();
    const PxVehicleWheelsDynData& wheels = sim.vehicle->mWheelsDynData;
    const float state[18] = {pose.p.x, pose.p.y, pose.p.z, pose.q.x, pose.q.y, pose.q.z, pose.q.w, linear.x, linear.y, linear.z,
                             angular.x, angular.y, angular.z, wheels.getWheelRotationSpeed(0), wheels.getWheelRotationSpeed(1),
                             wheels.getWheelRotationSpeed(2), wheels.getWheelRotationSpeed(3), sim.vehicle->mDriveDynData.getEngineRotationSpeed()};
    hash = mix(hash, state, sizeof(state));
    hash = mix(hash, sim.component.translation, sizeof(sim.component.translation));
    return mix(hash, &sim.contacts.impulse, sizeof(sim.contacts.impulse));
}

int main(int argc, char** argv) {
    if (argc < 6) return std::fprintf(stderr, "usage: bench <scene> <setup> <friction> <spawn> <frames>\n"), 2;
    Sim sim;
    if (!sim.create(argv[1], argv[2], argv[3], monzaBodyPose)) return 1;
    alignas(16) float spawn[16] = {};
    const std::vector<uint8_t> spawnData = readFile(argv[4]);
    if (spawnData.size() != sizeof(spawn)) return 1;
    std::memcpy(spawn, spawnData.data(), sizeof(spawn));
    sim.initComponent(spawn);
    const int frames = std::atoi(argv[5]);
    const bool port = argc > 6 && std::strcmp(argv[6], "port") == 0;
    Collision collision;
    if (port && !collision.init(sim)) return 1;
    if (port) static_cast<NpScene*>(sim.scene)->getScene().updateLowLevelMaterial(static_cast<NpPhysics&>(sim.scene->getPhysics()).getMaterialManager().getMaterials());
    Sc::BodyCore& scBody = static_cast<NpRigidDynamic&>(*sim.actor).getScbBodyFast().getScBody();
    const PxU32 constraintInteractions = scBody.getCore().numCountedInteractions;
    PxConstraint* vehicleConstraint = nullptr;
    if (sim.scene->getConstraints(&vehicleConstraint, 1) != 1) return 1;
    Sc::ConstraintCore& scConstraint = static_cast<NpConstraint*>(vehicleConstraint)->getScbConstraint().getScConstraint();
    const PxVec3 gravity = sim.scene->getGravity();
    const auto portStep = [&](float dt) {
        Sc::BodySim* bodySim = scBody.getSim();
        Forces forces;
        const Sc::SimStateData* state = scBody.getSimStateData(false);
        const bool accDirty = bodySim->readVelocityModFlag(Sc::VMF_ACC_DIRTY);
        if (accDirty && state) {
            forces.dirty = true;
            forces.linear = state->getVelocityModData()->getLinearVelModPerSec();
            forces.angular = state->getVelocityModData()->getAngularVelModPerSec();
        }
        bodySim->setForcesToDefaults(accDirty);
        PxsBodyCore& core = scBody.getCore();
        PxsRigidBody& rigid = bodySim->getLowLevelBody();
        if (core.wakeCounter == 0.0f && bodySim->isActive()) bodySim->setActive(false);
        collision.collide(core);
        core.numCountedInteractions = constraintInteractions + PxU32(collision.pairs.size());
        stepCar({core, rigid, bodySim->getNodeIndex().index()}, scConstraint.getSim()->getLowLevelConstraint(), scConstraint.getPxConnector()->prepareData(),
                forces, gravity, dt, &collision);
        collision.finish(core, rigid.mLastTransform);
        static_cast<NpRigidDynamic&>(*sim.actor).getScbBodyFast().syncState();
    };
    uint64_t hash = 1469598103934665603ull;
    const auto start = Clock::now();
    for (int index = 0; index < frames; ++index) {
        if (index % 100 == 0) timed(5, [&] { sim.reset(monzaBodyPose, spawn); collision.invalidate(); });
        const float control[5] = {index % 60 < 30 ? 0.3f : -0.2f, 0.8f, 0.0f, 0.0f, 0.0f};
        sim.contacts.clear();
        collision.peakImpulse = PxVec3(0);
        sim.processControl(false);
        for (int substep = 0; substep < 10; ++substep) {
            const float dt = substep == 9 ? 0.005000002682209015f : 0.004999999888241291f;
            timed(0, [&] { sim.raycasts(); });
            if (substep == 0) sim.updateInputs(control[0], control[1], control[2], false);
            timed(1, [&] { sim.tickVehicle(dt); });
            timed(2, [&] { sim.vehicleUpdate(dt); });
            timed(3, [&] { if (port) portStep(dt); else sim.simulate(dt, substep == 9); });
        }
        if (port) sim.contacts.impulse = collision.peakImpulse;
        timed(4, [&] { sim.syncComponent(); });
        hash = hashState(sim, hash);
    }
    const double total = std::chrono::duration<double>(Clock::now() - start).count();
    const char* names[6] = {"raycasts", "tickVehicle", "vehicleUpdate", "simulate", "syncComponent", "reset"};
    std::printf("frames/s %.0f  us/frame %.2f  hash %016llx\n", frames / total, 1e6 * total / frames, static_cast<unsigned long long>(hash));
    for (int i = 0; i < 6; ++i) std::printf("  %-14s %6.2f us/frame %5.1f%%\n", names[i], 1e6 * phases[i] / frames, 100 * phases[i] / total);
    return 0;
}
