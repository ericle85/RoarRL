#include "collision.h"
#define private public
#include "ScShapeInteraction.h"
#undef private
#include <chrono>
#include <array>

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

static bool verifySharedRayShape(Sim& sim) {
    const PxVec3 center(1000000, 1000000, 1000);
    auto* material = sim.physics->createMaterial(0, 0, 0);
    auto* shape = sim.physics->createShape(PxBoxGeometry(1, 1, 1), *material, false, PxShapeFlag::eSCENE_QUERY_SHAPE);
    const auto filter = sim.vehicle->mWheelsSimData.getSceneQueryFilterData(0);
    shape->setQueryFilterData(PxFilterData(~filter.word0, 0xffffffffu, 0, filter.word3));
    auto* first = sim.physics->createRigidStatic(PxTransform(center));
    auto* second = sim.physics->createRigidStatic(PxTransform(center + PxVec3(10, 0, 0)));
    first->attachShape(*shape);
    second->attachShape(*shape);
    sim.scene->addActor(*first);
    sim.scene->addActor(*second);

    const bool matched = [&] {
        Collision collision;
        if (!collision.init(sim) || !collision.directRaycasts) return false;
        for (auto* actor : {first, second}) {
            PxRaycastQueryResult hit;
            collision.raycastPruner(0, actor->getGlobalPose().p + PxVec3(0, 0, 10), PxVec3(0, 0, -1), 20, hit);
            if (!hit.hasBlock || hit.block.actor != actor || hit.block.shape != shape || hit.block.distance != 9) return false;
        }
        return true;
    }();
    second->release();
    first->release();
    shape->release();
    material->release();
    return matched;
}

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    if (argc < 6) return std::fprintf(stderr, "usage: shadow <scene> <setup> <friction> <spawn> <frames>\n"), 2;
    Sim sim;
    if (!sim.create(argv[1], argv[2], argv[3], monzaBodyPose)) return 1;
    if (std::strcmp(argv[5], "shared-ray-shape") == 0)
        return verifySharedRayShape(sim) ? 0 : (std::fprintf(stderr, "shared ray shape hit mismatch\n"), 1);
    alignas(16) float spawn[16] = {};
    const std::vector<uint8_t> spawnData = readFile(argv[4]);
    if (spawnData.size() != sizeof(spawn)) return 1;
    std::memcpy(spawn, spawnData.data(), sizeof(spawn));
    sim.initComponent(spawn);
    std::vector<std::array<float, 5>> replay;
    if (std::strncmp(argv[5], "replay:", 7) == 0) {
        for (int i = 0; i < 20; ++i) replay.push_back({0, 0, 0, 0, 0});
        FILE* file = std::fopen(argv[5] + 7, "r");
        if (!file) return 1;
        char line[1024];
        std::fgets(line, sizeof(line), file);
        while (std::fgets(line, sizeof(line), file)) {
            float v[15] = {};
            char* at = line;
            for (float& value : v) { value = std::strtof(at, &at); if (*at == ',') ++at; }
            const auto clamp = [](float x) { return std::min(std::max(x, -1.0f), 1.0f); };
            replay.push_back({clamp(v[11]), clamp(v[10]), clamp(v[12]), v[14], v[13]});
        }
        std::fclose(file);
    }
    const int frames = replay.empty() ? std::atoi(argv[5]) : int(replay.size());
    const int resetEvery = argc > 6 && std::strcmp(argv[6], "stress") == 0 ? 1 << 30 : replay.empty() && argc > 6 ? std::atoi(argv[6]) : replay.empty() ? 100 : 1 << 30;
    const float steerAmount = argc > 7 ? float(std::atof(argv[7])) : 0.3f;
    const float throttle = argc > 8 ? float(std::atof(argv[8])) : 0.8f;
    long multiTouch = 0;
    const bool stress = argc > 6 && std::strcmp(argv[6], "stress") == 0;
    std::vector<std::array<float, 3>> points;
    if (stress) {
        FILE* file = std::fopen(argv[7], "r");
        if (!file) return 1;
        char line[1024];
        std::fgets(line, sizeof(line), file);
        while (std::fgets(line, sizeof(line), file)) {
            float v[4] = {};
            char* at = line;
            for (float& value : v) { value = std::strtof(at, &at); if (*at == ',') ++at; }
            points.push_back({v[1] * 100.0f, -v[2] * 100.0f, v[3] * 100.0f});
        }
        std::fclose(file);
    }
    uint32_t seed = 12345;
    const auto random = [&](float low, float high) { seed = seed * 1664525u + 1013904223u; return low + (high - low) * float(seed >> 8) / float(1u << 24); };
    Sc::BodyCore& scBody = static_cast<NpRigidDynamic&>(*sim.actor).getScbBodyFast().getScBody();
    PxConstraint* vehicleConstraint = nullptr;
    if (sim.scene->getConstraints(&vehicleConstraint, 1) != 1) return 1;
    Sc::ConstraintCore& scConstraint = static_cast<NpConstraint*>(vehicleConstraint)->getScbConstraint().getScConstraint();
    Collision collision;
    if (!collision.init(sim)) return 1;
    long impulseFrames = 0, impulseMatched = 0, impulseReported = 0;
    long pairSteps = 0, pairMatched = 0, pairReported = 0, contactPairs = 0;
    double stepTime = 0, collideTime = 0, simulateTime = 0;
    long compared = 0, matched = 0, skippedContacts = 0, skippedOther = 0, reported = 0;
    for (int index = 0; index < frames; ++index) {
        if (index % resetEvery == 0) {
            sim.reset(monzaBodyPose, spawn);
            collision.invalidate();
        }
        if (stress && index % 40 == 20) {
            const auto& point = points[size_t(random(0.0f, float(points.size() - 1)))];
            const float location[3] = {point[0], point[1], point[2] + random(20.0f, 80.0f)};
            const float rotator[3] = {random(-60.0f, 60.0f), random(-180.0f, 180.0f), random(-60.0f, 60.0f)};
            sim.teleport(location, rotator);
            sim.actor->setLinearVelocity(PxVec3(random(-800.0f, 800.0f), random(-800.0f, 800.0f), random(-800.0f, -100.0f)));
            sim.actor->setAngularVelocity(PxVec3(random(-4.0f, 4.0f), random(-4.0f, 4.0f), random(-4.0f, 4.0f)));
            collision.invalidate();
        }
        float control[5] = {index % 600 < 300 ? steerAmount : -steerAmount, throttle, 0.0f, 0.0f, 0.0f};
        if (!replay.empty()) std::copy(replay[index].begin(), replay[index].end(), control);
        sim.contacts.clear();
        collision.peakImpulse = PxVec3(0);
        sim.processControl(control[3] != 0.0f);
        for (int substep = 0; substep < 10; ++substep) {
            const float dt = substep == 9 ? 0.005000002682209015f : 0.004999999888241291f;
            sim.raycasts();
            if (substep == 0) sim.updateInputs(control[0], control[1], control[2], control[4] != 0.0f);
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
                const auto collideStart = std::chrono::steady_clock::now();
                collision.collide(scBody.getCore());
                collideTime += std::chrono::duration<double>(std::chrono::steady_clock::now() - collideStart).count();
                const auto start = std::chrono::steady_clock::now();
                if (std::count_if(collision.pairs.begin(), collision.pairs.end(), [](const Pair& p) { return p.touching; }) > 1) ++multiTouch;
                stepCar({shadow.core, shadow.rigid, bodySim->getNodeIndex().index()}, constraint, constants, forces, sim.scene->getGravity(), dt, &collision);
                collision.finish(shadow.core, shadow.rigid.mLastTransform);
                stepTime += std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            }

            const auto simulateStart = std::chrono::steady_clock::now();
            sim.simulatePhysX(dt, substep == 9);
            simulateTime += std::chrono::duration<double>(std::chrono::steady_clock::now() - simulateStart).count();

            PxSimulationStatistics stats;
            sim.scene->getSimulationStatistics(stats);
            if (!runnable) { ++skippedOther; continue; }
            {
                PxsContactManagerOutputIterator outputs = static_cast<NpScene*>(sim.scene)->getScene().getScScene().getLowLevelContext()->getNphaseImplementationContext()->getContactManagerOutputs();
                std::vector<std::pair<const PxsShapeCore*, const PxsContactManagerOutput*>> real;
                for (PxU32 i = 0; i < bodySim->getActorInteractionCount(); ++i) {
                    Sc::Interaction* interaction = bodySim->getActorInteractions()[i];
                    if (interaction->getType() != Sc::InteractionType::eOVERLAP) continue;
                    Sc::ShapeInteraction* shapeInteraction = static_cast<Sc::ShapeInteraction*>(interaction);
                    if (!shapeInteraction->mManager || &shapeInteraction->getShape0().getCore().getCore() != collision.car[collision.chassis].shape) continue;
                    const PxU32 npIndex = shapeInteraction->mManager->getWorkUnit().mNpIndex;
                    real.push_back({&shapeInteraction->getShape1().getCore().getCore(),
                                    npIndex & PxsContactManagerBase::NEW_CONTACT_MANAGER_MASK ? nullptr : &outputs.getContactManager(npIndex)});
                }
                bool ok = real.size() == collision.pairs.size();
                for (const Pair& pair : collision.pairs) {
                    const auto found = std::find_if(real.begin(), real.end(), [&](const auto& r) { return r.first == collision.track[pair.track].shape; });
                    if (found == real.end()) { ok = false; continue; }
                    if (!found->second) continue;
                    const PxsContactManagerOutput& a = *found->second;
                    const PxsContactManagerOutput& b = pair.output;
                    const PxU8 touch = PxsContactManagerStatusFlag::eHAS_TOUCH | PxsContactManagerStatusFlag::eHAS_NO_TOUCH;
                    if (b.nbContacts) ++contactPairs;
                    ok = ok && a.nbContacts == b.nbContacts && a.nbPatches == b.nbPatches && (a.statusFlag & touch) == (b.statusFlag & touch) &&
                         same(a.contactPatches, b.contactPatches, b.nbPatches * sizeof(PxContactPatch)) &&
                         same(a.contactPoints, b.contactPoints, b.nbContacts * sizeof(PxContact));
                }
                ++pairSteps;
                if (ok) ++pairMatched;
                else if (pairReported++ < 5) {
                    std::printf("pair mismatch frame %d substep %d: physx %zu mine %zu\n", index, substep, real.size(), collision.pairs.size());
                    for (const auto& r : real) std::printf("    physx %p contacts %d patches %d\n", (const void*)r.first, r.second ? r.second->nbContacts : -1, r.second ? r.second->nbPatches : -1);
                    for (const Pair& pair : collision.pairs) std::printf("    mine  %p contacts %u patches %u\n", (const void*)collision.track[pair.track].shape, pair.output.nbContacts, pair.output.nbPatches);
                }
            }
            if (stats.nbDiscreteContactPairsWithContacts) ++skippedContacts;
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
                PxsContactManagerOutputIterator outputs = static_cast<NpScene*>(sim.scene)->getScene().getScScene().getLowLevelContext()->getNphaseImplementationContext()->getContactManagerOutputs();
                for (PxU32 i = 0; i < bodySim->getActorInteractionCount(); ++i) {
                    Sc::Interaction* interaction = bodySim->getActorInteractions()[i];
                    if (interaction->getType() != Sc::InteractionType::eOVERLAP) continue;
                    Sc::ShapeInteraction* si = static_cast<Sc::ShapeInteraction*>(interaction);
                    if (!si->mManager || &si->getShape0().getCore().getCore() != collision.car[collision.chassis].shape) continue;
                    const PxU32 npIndex = si->mManager->getWorkUnit().mNpIndex;
                    if (npIndex & PxsContactManagerBase::NEW_CONTACT_MANAGER_MASK) { std::printf("    physx pending\n"); continue; }
                    const PxsContactManagerOutput& o = outputs.getContactManager(npIndex);
                    float sum = 0;
                    for (PxU32 c = 0; c < o.nbContacts && o.contactForces; ++c) sum += o.contactForces[c];
                    std::printf("    physx shape %p contacts %u friction %u forces %a status %x\n", (const void*)&si->getShape1().getCore().getCore(), o.nbContacts, si->mManager->getWorkUnit().frictionPatchCount, sum, o.statusFlag);
                }
                for (const Pair& pair : collision.pairs) {
                    float sum = 0;
                    for (PxU32 c = 0; c < pair.output.nbContacts && pair.output.contactForces; ++c) sum += pair.output.contactForces[c];
                    std::printf("    mine  shape %p contacts %u friction %u forces %a status %x touching %d\n", (const void*)collision.track[pair.track].shape, pair.output.nbContacts, pair.unit.frictionPatchCount, sum, pair.output.statusFlag, pair.touching);
                }
            }
        }
        sim.syncComponent();
        ++impulseFrames;
        if (same(&sim.contacts.impulse, &collision.peakImpulse, sizeof(PxVec3))) ++impulseMatched;
        else if (impulseReported++ < 5) report("impulse", &sim.contacts.impulse.x, &collision.peakImpulse.x, 3);
    }
    std::printf("us/substep stepCar %.3f collide %.3f simulate %.3f\n", 1e6 * stepTime / (frames * 10.0), 1e6 * collideTime / (frames * 10.0), 1e6 * simulateTime / (frames * 10.0));
    std::printf("pair steps %ld matched %ld pair-steps with contacts %ld\n", pairSteps, pairMatched, contactPairs);
    std::printf("compared %ld matched %ld (with contacts %ld) skipped asleep %ld\n", compared, matched, skippedContacts, skippedOther);
    std::printf("multi-touch substeps %ld\n", multiTouch);
    std::printf("impulse frames %ld matched %ld\n", impulseFrames, impulseMatched);
    return compared == matched && pairSteps == pairMatched && impulseFrames == impulseMatched ? 0 : 1;
}
