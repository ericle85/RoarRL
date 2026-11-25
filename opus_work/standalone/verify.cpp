#include "sim.h"
#include <cstddef>

using namespace monza;

struct Car {
    uint64_t pointer;
    float state[13];
    std::vector<uint8_t> wheels4, hits, drive, results;
    float inputs[7], component[16], drag[4];
};

struct Record {
    uint32_t call, phase;
    float dt;
    Car car;
};

static bool parse(const uint8_t*& at, const uint8_t* end, Record& out) {
    auto take = [&](void* dst, size_t n) { if (at + n > end) return false; std::memcpy(dst, at, n); at += n; return true; };
    auto bytes = [&](std::vector<uint8_t>& dst, size_t n) { if (at + n > end) return false; dst.assign(at, at + n); at += n; return true; };
    uint32_t header[3];
    float gravity[3];
    uint32_t count, kind, nb4, has, driveBytes, nbResults;
    if (!take(header, 12) || header[0] != 0x53535A4D || !take(&out.dt, 4) || !take(gravity, 12) || !take(&count, 4) || count != 1)
        return std::printf("bad header magic %#x count %u\n", header[0], count), false;
    out.call = header[1];
    out.phase = header[2];
    Car& c = out.car;
    if (!take(&c.pointer, 8) || !take(&kind, 4) || !take(c.state, 52) || !take(&nb4, 4) || !bytes(c.wheels4, nb4 * sizeof(PxVehicleWheels4DynData))) return false;
    c.hits.clear();
    for (uint32_t i = 0; i < nb4; ++i) {
        std::vector<uint8_t> block;
        if (!take(&has, 4) || (has && !bytes(block, 4 * sizeof(PxRaycastQueryResult)))) return false;
        c.hits.insert(c.hits.end(), block.begin(), block.end());
    }
    if (!take(&driveBytes, 4) || !bytes(c.drive, driveBytes) || !take(c.inputs, 28) || !take(c.component, 64) || !take(c.drag, 16) || !take(&nbResults, 4) ||
        !bytes(c.results, nbResults * sizeof(PxWheelQueryResult)))
        return false;
    return true;
}

static void capture(Sim& sim, Car& c) {
    const PxTransform pose = sim.actor->getGlobalPose();
    const PxVec3 linear = sim.actor->getLinearVelocity(), angular = sim.actor->getAngularVelocity();
    std::memcpy(c.state, &pose, 28);
    std::memcpy(c.state + 7, &linear, 12);
    std::memcpy(c.state + 10, &angular, 12);
    const auto* w4 = reinterpret_cast<const uint8_t*>(sim.vehicle->mWheelsDynData.mWheels4DynData);
    c.wheels4.assign(w4, w4 + sizeof(PxVehicleWheels4DynData));
    const auto* d = reinterpret_cast<const uint8_t*>(&sim.vehicle->mDriveDynData);
    c.drive.assign(d, d + sizeof(PxVehicleDriveDynData));
    const auto* r = reinterpret_cast<const uint8_t*>(sim.wheelResults);
    c.results.assign(r, r + sizeof(sim.wheelResults));
}

static bool pointerOffset(size_t offset) {
    using W = PxVehicleWheels4DynData;
    return offset > offsetof(W, mHasCachedRaycastHitPlane) || offset - offsetof(W, mVehicleConstraints) < 8 || offset - offsetof(W, mRaycastResults) < 8 || offset - offsetof(W, mSweepResults) < 8;
}

static bool resultPointer(size_t offset) {
    using R = PxWheelQueryResult;
    return offset - offsetof(R, tireContactActor) < 8 || offset - offsetof(R, tireContactShape) < 8 || offset - offsetof(R, tireSurfaceMaterial) < 8;
}

static std::string diff(const Car& ours, const Car& theirs) {
    char text[256];
    for (int i = 0; i < 13; ++i)
        if (std::memcmp(&ours.state[i], &theirs.state[i], 4)) return std::snprintf(text, sizeof(text), "state[%d] %.9g vs %.9g", i, ours.state[i], theirs.state[i]), text;
    for (size_t i = 0; i < ours.wheels4.size() && i < theirs.wheels4.size(); ++i)
        if (!pointerOffset(i) && ours.wheels4[i] != theirs.wheels4[i]) {
            float a, b;
            std::memcpy(&a, &ours.wheels4[i & ~size_t(3)], 4);
            std::memcpy(&b, &theirs.wheels4[i & ~size_t(3)], 4);
            return std::snprintf(text, sizeof(text), "wheels4 byte %zu float %.9g vs %.9g", i, a, b), text;
        }
    for (size_t i = 0; i < ours.drive.size() && i < theirs.drive.size(); ++i)
        if (i != 67 && i < 88 && ours.drive[i] != theirs.drive[i]) return std::snprintf(text, sizeof(text), "drive byte %zu", i), text;
    if (!theirs.results.empty())
        for (size_t i = 0; i < ours.results.size() && i < theirs.results.size(); ++i)
            if (!resultPointer(i % sizeof(PxWheelQueryResult)) && ours.results[i] != theirs.results[i]) return std::snprintf(text, sizeof(text), "query result byte %zu (wheel %zu offset %zu)", i, i / sizeof(PxWheelQueryResult), i % sizeof(PxWheelQueryResult)), text;
    return "";
}

static std::string diffHits(const Sim& sim, const Car& theirs) {
    char text[256];
    if (theirs.hits.size() < 4 * sizeof(PxRaycastQueryResult)) return "";
    for (int i = 0; i < 4; ++i) {
        const auto& ours = sim.raycastResults[i];
#if defined(__APPLE__) && defined(__x86_64__)
        static_assert(sizeof(PxRaycastQueryResult) == 96);
        const uint8_t* other = theirs.hits.data() + i * sizeof(PxRaycastQueryResult);
        if (ours.hasBlock != other[89] || std::memcmp(&ours.nbTouches, other + 72, 4)) return std::snprintf(text, sizeof(text), "hit %d presence", i), text;
        if (ours.hasBlock && (std::memcmp(&ours.block.distance, other + 52, 4) || std::memcmp(&ours.block.position, other + 28, 12) ||
                              std::memcmp(&ours.block.normal, other + 40, 12) || std::memcmp(&ours.block.faceIndex, other + 16, 4)))
            return std::snprintf(text, sizeof(text), "hit %d values", i), text;
#else
        PxRaycastQueryResult other;
        std::memcpy(&other, theirs.hits.data() + i * sizeof(PxRaycastQueryResult), sizeof(other));
        if (ours.hasBlock != other.hasBlock || ours.nbTouches != other.nbTouches) return std::snprintf(text, sizeof(text), "hit %d presence", i), text;
        if (ours.hasBlock && (std::memcmp(&ours.block.distance, &other.block.distance, 4) || std::memcmp(&ours.block.position, &other.block.position, 12) ||
                              std::memcmp(&ours.block.normal, &other.block.normal, 12) || ours.block.faceIndex != other.block.faceIndex))
            return std::snprintf(text, sizeof(text), "hit %d distance %.9g vs %.9g face %u vs %u", i, ours.block.distance, other.block.distance, ours.block.faceIndex, other.block.faceIndex), text;
#endif
    }
    return "";
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    if (argc < 6) return std::printf("usage: verify <scene> <setup> <friction> <substeps> <run-index> [max]\n"), 2;
    using W = PxVehicleWheels4DynData;
    std::printf("offsets union %zu size %zu constraints %zu raycast %zu sweep %zu hasCached %zu total %zu\n", offsetof(W, mQueryOrCachedHitResults), sizeof(W::mQueryOrCachedHitResults),
                offsetof(W, mVehicleConstraints), offsetof(W, mRaycastResults), offsetof(W, mSweepResults), offsetof(W, mHasCachedRaycastHitPlane), sizeof(W));
    Sim sim;
    if (!sim.create(argv[1], argv[2], argv[3])) return 1;
    const std::vector<uint8_t> data = readFile(argv[4]);
    const int run = std::atoi(argv[5]);
    const long long limit = argc > 6 ? std::atoll(argv[6]) : 1LL << 40;
    const uint8_t* at = data.data();
    const uint8_t* end = at + data.size();
    std::vector<uint64_t> pointers;
    Record pre, post;
    long long substep = 0, mismatches = 0;
    while (substep < limit && parse(at, end, pre) && parse(at, end, post)) {
        if (std::find(pointers.begin(), pointers.end(), pre.car.pointer) == pointers.end()) pointers.push_back(pre.car.pointer);
        if (pointers.size() != static_cast<size_t>(run + 1) || pre.car.pointer != pointers.back()) continue;
        if (substep == 0) sim.initComponent(pre.car.component);
        else if (substep % 10 == 0) sim.syncComponent();
        if (std::memcmp(sim.component.rotation, pre.car.component, 48) && mismatches++ < 5)
            std::printf("substep %lld component q %.9g %.9g %.9g %.9g t %.9g %.9g %.9g expected q %.9g %.9g %.9g %.9g t %.9g %.9g %.9g\n", substep,
                        sim.component.rotation[0], sim.component.rotation[1], sim.component.rotation[2], sim.component.rotation[3],
                        sim.component.translation[0], sim.component.translation[1], sim.component.translation[2],
                        pre.car.component[0], pre.car.component[1], pre.car.component[2], pre.car.component[3],
                        pre.car.component[4], pre.car.component[5], pre.car.component[6]);
        sim.raycasts();
        if (pre.car.inputs[6] != 0.0f) return std::fprintf(stderr, "oracle does not capture raw handbrake input\n"), 1;
        if (substep % 10 == 0) sim.updateInputs(pre.car.inputs[0], pre.car.inputs[1], pre.car.inputs[2], false);
        if ((std::memcmp(&sim.inputs.steer, &pre.car.inputs[3], 4) || std::memcmp(&sim.inputs.throttle, &pre.car.inputs[4], 4) ||
             std::memcmp(&sim.inputs.brake, &pre.car.inputs[5], 4)) && mismatches++ < 5)
            std::printf("substep %lld inputs %.9g %.9g %.9g expected %.9g %.9g %.9g raw %.9g %.9g %.9g\n", substep,
                        sim.inputs.steer, sim.inputs.throttle, sim.inputs.brake, pre.car.inputs[3], pre.car.inputs[4], pre.car.inputs[5],
                        pre.car.inputs[0], pre.car.inputs[1], pre.car.inputs[2]);
        sim.tickVehicle(pre.dt);
        Car ours{};
        capture(sim, ours);
        std::string problem = diff(ours, pre.car);
        if (problem.empty()) problem = diffHits(sim, pre.car);
        if (problem.empty() && std::memcmp(&sim.debugDrag, &pre.car.drag[3], 4) && (sim.forwardSpeed() > 1.0f || sim.forwardSpeed() < -1.0f))
            problem = "drag " + std::to_string(sim.debugDrag) + " vs " + std::to_string(pre.car.drag[3]);
        if (!problem.empty() && mismatches++ < 5) std::printf("substep %lld call %u pre: %s\n", substep, pre.call, problem.c_str());
        sim.vehicleUpdate(pre.dt);
        capture(sim, ours);
        problem = diff(ours, post.car);
        if (!problem.empty() && mismatches++ < 5) std::printf("substep %lld call %u post: %s\n", substep, post.call, problem.c_str());
        if (mismatches >= 5) break;
        sim.simulate(pre.dt, substep % 10 == 9);
        ++substep;
        if (substep % 10000 == 0) std::printf("substep %lld ok\n", substep);
    }
    std::printf("verified %lld substeps mismatches %lld stopped at byte %zu of %zu\n", substep, mismatches, static_cast<size_t>(at - data.data()), data.size());
    return mismatches || !substep ? 1 : 0;
}
