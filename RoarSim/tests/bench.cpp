#include "sim.h"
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
    if (argc < 6) return std::fprintf(stderr, "usage: bench <scene> <setup> <friction> <spawn> <frames> [physx|vehicle-physx]\n"), 2;
    Sim sim;
    if (!sim.create(argv[1], argv[2], argv[3], monzaBodyPose)) return 1;
    alignas(16) float spawn[16] = {};
    const std::vector<uint8_t> spawnData = readFile(argv[4]);
    if (spawnData.size() != sizeof(spawn)) return 1;
    std::memcpy(spawn, spawnData.data(), sizeof(spawn));
    sim.initComponent(spawn);
    const int frames = std::atoi(argv[5]);
    const bool physx = argc > 6 && std::strcmp(argv[6], "physx") == 0;
    const bool vehiclePhysX = physx || (argc > 6 && std::strcmp(argv[6], "vehicle-physx") == 0);
    uint64_t hash = 1469598103934665603ull;
    const auto start = Clock::now();
    for (int index = 0; index < frames; ++index) {
        if (index % 100 == 0) timed(5, [&] { sim.reset(monzaBodyPose, spawn); });
        const float control[5] = {index % 60 < 30 ? 0.3f : -0.2f, 0.8f, 0.0f, 0.0f, 0.0f};
        sim.contacts.clear();
        sim.processControl(false);
        for (int substep = 0; substep < 10; ++substep) {
            const float dt = substep == 9 ? 0.005000002682209015f : 0.004999999888241291f;
            timed(0, [&] { if (physx) sim.raycastsPhysX(); else sim.raycasts(); });
            if (substep == 0) sim.updateInputs(control[0], control[1], control[2], false);
            timed(1, [&] { sim.tickVehicle(dt); });
            timed(2, [&] { if (vehiclePhysX) sim.vehicleUpdatePhysX(dt); else sim.vehicleUpdate(dt); });
            timed(3, [&] { if (physx) sim.simulatePhysX(dt, substep == 9); else sim.simulate(dt, substep == 9); });
        }
        timed(4, [&] { sim.syncComponent(); });
        hash = hashState(sim, hash);
    }
    const double total = std::chrono::duration<double>(Clock::now() - start).count();
    const char* names[6] = {"raycasts", "tickVehicle", "vehicleUpdate", "simulate", "syncComponent", "reset"};
    std::printf("frames/s %.0f  us/frame %.2f  hash %016llx\n", frames / total, 1e6 * total / frames, static_cast<unsigned long long>(hash));
    for (int i = 0; i < 6; ++i) std::printf("  %-14s %6.2f us/frame %5.1f%%\n", names[i], 1e6 * phases[i] / frames, 100 * phases[i] / total);
    return 0;
}
