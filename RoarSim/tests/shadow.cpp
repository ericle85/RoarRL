#include "step.h"
#include <chrono>

using namespace monza;

struct Shadow {
    PxsBodyCore core;
    PxsRigidBody rigid;
    Shadow(const PxsBodyCore& source, const PxsRigidBody& sourceRigid) : core(source), rigid(sourceRigid) { rigid.mCore = &core; }
};

static bool same(const void* a, const void* b, size_t size) { return std::memcmp(a, b, size) == 0; }

static void report(const char* name, const float* a, const float* b, int count) {
    std::printf("    %-16s", name);
    for (int i = 0; i < count; ++i) std::printf(" %a/%a", a[i], b[i]);
    std::printf("\n");
}

int main(int argc, char** argv) {
    if (argc < 6) return std::fprintf(stderr, "usage: shadow <scene> <setup> <friction> <spawn> <frames>\n"), 2;
    Sim sim;
    if (!sim.create(argv[1], argv[2], argv[3], monzaBodyPose)) return 1;
    alignas(16) float spawn[16] = {};
    const std::vector<uint8_t> spawnData = readFile(argv[4]);
    if (spawnData.size() != sizeof(spawn)) return 1;
    std::memcpy(spawn, spawnData.data(), sizeof(spawn));
    sim.initComponent(spawn);
    const int frames = std::atoi(argv[5]);
    Sc::BodyCore& scBody = static_cast<NpRigidDynamic&>(*sim.actor).getScbBodyFast().getScBody();
    PxConstraint* vehicleConstraint = nullptr;
    if (sim.scene->getConstraints(&vehicleConstraint, 1) != 1) return 1;
    Sc::ConstraintCore& scConstraint = static_cast<NpConstraint*>(vehicleConstraint)->getScbConstraint().getScConstraint();
    double stepTime = 0, simulateTime = 0;
    long compared = 0, matched = 0, skippedContacts = 0, skippedOther = 0, reported = 0;
    for (int index = 0; index < frames; ++index) {
        if (index % 100 == 0) sim.reset(monzaBodyPose, spawn);
        const float control[5] = {index % 60 < 30 ? 0.3f : -0.2f, 0.8f, 0.0f, 0.0f, 0.0f};
        sim.contacts.clear();
        sim.processControl(false);
        for (int substep = 0; substep < 10; ++substep) {
            const float dt = substep == 9 ? 0.005000002682209015f : 0.004999999888241291f;
            sim.raycasts();
            if (substep == 0) sim.updateInputs(control[0], control[1], control[2], false);
            sim.tickVehicle(dt);
            sim.vehicleUpdate(dt);

            Sc::BodySim* bodySim = scBody.getSim();
            const bool awake = bodySim && bodySim->isActive();
            Forces forces;
            bool velDirty = false;
            if (bodySim) {
                velDirty = bodySim->readVelocityModFlag(Sc::VMF_VEL_DIRTY);
                const Sc::SimStateData* state = scBody.getSimStateData(false);
                if (bodySim->readVelocityModFlag(Sc::VMF_ACC_DIRTY) && state) {
                    forces.dirty = true;
                    forces.linear = state->getVelocityModData()->getLinearVelModPerSec();
                    forces.angular = state->getVelocityModData()->getAngularVelModPerSec();
                }
            }
            Shadow shadow(scBody.getCore(), bodySim->getLowLevelBody());
            Dy::Constraint constraint = scConstraint.getSim()->getLowLevelConstraint();
            const void* constants = scConstraint.getPxConnector()->prepareData();
            const bool runnable = awake && !velDirty && constraint.body0 == &bodySim->getLowLevelBody() && constraint.body1 == nullptr;
            if (runnable) {
                constraint.body0 = &shadow.rigid;
                constraint.bodyCore0 = &shadow.core;
                const auto start = std::chrono::steady_clock::now();
                stepCar({shadow.core, shadow.rigid, bodySim->getNodeIndex().index()}, constraint, constants, forces, sim.scene->getGravity(), dt);
                stepTime += std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            }

            const auto simulateStart = std::chrono::steady_clock::now();
            sim.simulate(dt, substep == 9);
            simulateTime += std::chrono::duration<double>(std::chrono::steady_clock::now() - simulateStart).count();

            PxSimulationStatistics stats;
            sim.scene->getSimulationStatistics(stats);
            if (!runnable) { ++skippedOther; continue; }
            if (stats.nbDiscreteContactPairsWithContacts) { ++skippedContacts; continue; }
            ++compared;
            const PxsBodyCore& real = scBody.getCore();
            const PxsRigidBody& realRigid = scBody.getSim()->getLowLevelBody();
            const bool ok = same(&real.body2World, &shadow.core.body2World, sizeof(PxTransform)) &&
                            same(&real.linearVelocity, &shadow.core.linearVelocity, sizeof(PxVec3)) &&
                            same(&real.angularVelocity, &shadow.core.angularVelocity, sizeof(PxVec3)) &&
                            same(&real.wakeCounter, &shadow.core.wakeCounter, sizeof(float)) &&
                            same(&realRigid.sleepLinVelAcc, &shadow.rigid.sleepLinVelAcc, sizeof(PxVec3)) &&
                            same(&realRigid.sleepAngVelAcc, &shadow.rigid.sleepAngVelAcc, sizeof(PxVec3));
            if (ok) { ++matched; continue; }
            if (reported++ < 5) {
                std::printf("mismatch frame %d substep %d\n", index, substep);
                report("pose", &real.body2World.q.x, &shadow.core.body2World.q.x, 7);
                report("linear", &real.linearVelocity.x, &shadow.core.linearVelocity.x, 3);
                report("angular", &real.angularVelocity.x, &shadow.core.angularVelocity.x, 3);
                report("wake", &real.wakeCounter, &shadow.core.wakeCounter, 1);
                report("sleepLin", &realRigid.sleepLinVelAcc.x, &shadow.rigid.sleepLinVelAcc.x, 3);
            }
        }
        sim.syncComponent();
    }
    std::printf("us/substep stepCar %.3f simulate %.3f\n", 1e6 * stepTime / (frames * 10.0), 1e6 * simulateTime / (frames * 10.0));
    std::printf("compared %ld matched %ld skipped contacts %ld skipped other %ld\n", compared, matched, skippedContacts, skippedOther);
    return compared == matched ? 0 : 1;
}
