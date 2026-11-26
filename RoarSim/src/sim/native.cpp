#include "native.h"
#include "sim.h"
#include <mutex>

using namespace monza;

static std::mutex lock;

static void writeState(Sim &sim, float *out) {
  const PxVec3 velocity = sim.actor->getLinearVelocity();
  float rotator[3] = {};
  sim.componentRotator(rotator);
  const PxVec3 impulse = sim.contacts.impulse;
  const PxVec3 angular = sim.actor->getAngularVelocity();
  const PxVehicleWheelsDynData &wheels = sim.vehicle->mWheelsDynData;
  const float state[21] = {1e-2f * sim.component.translation[0],
                           1e-2f * sim.component.translation[1],
                           1e-2f * sim.component.translation[2],
                           rotator[0],
                           rotator[1],
                           rotator[2],
                           1e-2f * velocity.x,
                           1e-2f * velocity.y,
                           1e-2f * velocity.z,
                           1e-2f * impulse.x,
                           1e-2f * impulse.y,
                           1e-2f * impulse.z,
                           static_cast<float>(sim.appliedGear),
                           angular.x,
                           angular.y,
                           angular.z,
                           wheels.getWheelRotationSpeed(0),
                           wheels.getWheelRotationSpeed(1),
                           wheels.getWheelRotationSpeed(2),
                           wheels.getWheelRotationSpeed(3),
                           sim.vehicle->mDriveDynData.getEngineRotationSpeed()};
  std::memcpy(out, state, sizeof(state));
}

static void frame(Sim &sim, const float *control) {
  sim.contacts.clear();
  sim.processControl(control[3] != 0.0f);
  for (int substep = 0; substep < 10; ++substep) {
    const float dt =
        substep == 9 ? 0.005000002682209015f : 0.004999999888241291f;
    sim.raycasts();
    if (substep == 0)
      sim.updateInputs(control[0], control[1], control[2], control[4] != 0.0f);
    sim.tickVehicle(dt);
    sim.vehicleUpdate(dt);
    sim.simulate(dt, substep == 9);
  }
  sim.syncComponent();
}

struct Handle {
  Sim sim;
  alignas(16) float spawn[16];
};

extern "C" {
void *roarsim_create(const char *scene, const char *setup, const char *friction,
                     const float *spawn) {
  std::lock_guard<std::mutex> guard(lock);
  Handle *handle = new Handle{};
  std::memcpy(handle->spawn, spawn, sizeof(handle->spawn));
  if (!handle->sim.create(scene, setup, friction, monzaBodyPose)) {
    delete handle;
    return nullptr;
  }
  handle->sim.initComponent(handle->spawn);
  return handle;
}
void roarsim_destroy(void *value) {
  std::lock_guard<std::mutex> guard(lock);
  delete static_cast<Handle *>(value);
}
void roarsim_state(void *value, float *state) {
  std::lock_guard<std::mutex> guard(lock);
  writeState(static_cast<Handle *>(value)->sim, state);
}
void roarsim_reset(void *value) {
  std::lock_guard<std::mutex> guard(lock);
  Handle &handle = *static_cast<Handle *>(value);
  handle.sim.reset(monzaBodyPose, handle.spawn);
}
void roarsim_frame(void *value, const float *control) {
  std::lock_guard<std::mutex> guard(lock);
  frame(static_cast<Handle *>(value)->sim, control);
}
void roarsim_teleport(void *value, const float *location,
                      const float *rotation) {
  std::lock_guard<std::mutex> guard(lock);
  float scaled[3] = {location[0] * 1e2f, location[1] * 1e2f,
                     location[2] * 1e2f};
  static_cast<Handle *>(value)->sim.teleport(scaled, rotation);
}
void roarsim_velocity(void *value, const float *velocity, bool angular) {
  std::lock_guard<std::mutex> guard(lock);
  const float scale = angular ? 3.1415926535897932f / 180.f : 1e2f;
  const PxVec3 vector(velocity[0] * scale, velocity[1] * scale,
                      velocity[2] * scale);
  if (angular)
    static_cast<Handle *>(value)->sim.actor->setAngularVelocity(vector);
  else
    static_cast<Handle *>(value)->sim.actor->setLinearVelocity(vector);
}
}
