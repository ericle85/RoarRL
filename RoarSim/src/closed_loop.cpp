#include "sim.h"

using namespace monza;

static bool readFloats(float* out, size_t count) { return std::fread(out, sizeof(float), count, stdin) == count; }

static void writeState(Sim& sim) {
    const PxVec3 velocity = sim.actor->getLinearVelocity();
    float rotator[3] = {};
    sim.componentRotator(rotator);
    const PxVec3 impulse = sim.contacts.impulse;
    const PxVec3 angular = sim.actor->getAngularVelocity();
    const PxVehicleWheelsDynData& wheels = sim.vehicle->mWheelsDynData;
    const float state[21] = {1e-2f * sim.component.translation[0], 1e-2f * sim.component.translation[1], 1e-2f * sim.component.translation[2],
                             rotator[0], rotator[1], rotator[2], 1e-2f * velocity.x, 1e-2f * velocity.y, 1e-2f * velocity.z,
                             1e-2f * impulse.x, 1e-2f * impulse.y, 1e-2f * impulse.z, static_cast<float>(sim.appliedGear),
                             angular.x, angular.y, angular.z, wheels.getWheelRotationSpeed(0), wheels.getWheelRotationSpeed(1),
                             wheels.getWheelRotationSpeed(2), wheels.getWheelRotationSpeed(3), sim.vehicle->mDriveDynData.getEngineRotationSpeed()};
    std::fwrite(state, sizeof(float), 21, stdout);
    std::fflush(stdout);
}

static void frame(Sim& sim, const float* control) {
    sim.contacts.clear();
    sim.processControl(control[3] != 0.0f);
    for (int substep = 0; substep < 10; ++substep) {
        const float dt = substep == 9 ? 0.005000002682209015f : 0.004999999888241291f;
        sim.raycasts();
        if (substep == 0) sim.updateInputs(control[0], control[1], control[2], control[4] != 0.0f);
        sim.tickVehicle(dt);
        sim.vehicleUpdate(dt);
        sim.simulate(dt, substep == 9);
    }
    sim.syncComponent();
}

int main(int argc, char** argv) {
    if (argc < 4) return std::fprintf(stderr, "usage: closed_loop <scene> <setup> <friction>\n"), 2;
    Sim sim;
    if (!sim.create(argv[1], argv[2], argv[3], monzaBodyPose)) return 1;
    alignas(16) float spawn[16] = {};
    if (!readFloats(spawn, 16)) return 1;
    sim.initComponent(spawn);
    writeState(sim);
    float control[5] = {};
    float args[6] = {};
    while (readFloats(control, 5)) {
        const int command = std::isnan(control[0]) ? static_cast<int>(control[1]) : -1;
        if (command == 1 || command == 2 || command == 3) if (!readFloats(args, command == 1 ? 6 : 3)) return 1;
        const PxVec3 vector(args[0], args[1], args[2]);
        const float degrees = 3.1415926535897932f / 180.f;
        if (command == 0) sim.reset(monzaBodyPose, spawn);
        else if (command == 1) {
            const float location[3] = {1e2f * args[0], 1e2f * args[1], 1e2f * args[2]};
            sim.teleport(location, args + 3);
        } else if (command == 2) sim.actor->setLinearVelocity(vector * 1e2f);
        else if (command == 3) sim.actor->setAngularVelocity(vector * degrees);
        else if (command < 0) frame(sim, control);
        else return 1;
        writeState(sim);
    }
    return 0;
}
