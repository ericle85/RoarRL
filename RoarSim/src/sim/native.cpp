#include "native.h"
#include "sim.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <shared_mutex>
#include <thread>

using namespace monza;

static std::shared_mutex lock;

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

static void teleport(Sim &sim, const float *location, const float *rotation) {
  float scaled[3] = {location[0] * 1e2f, location[1] * 1e2f,
                     location[2] * 1e2f};
  sim.teleport(scaled, rotation);
}

static void velocity(Sim &sim, const float *values, bool angular) {
  const float scale = angular ? 3.1415926535897932f / 180.f : 1e2f;
  const PxVec3 vector(values[0] * scale, values[1] * scale, values[2] * scale);
  if (angular)
    sim.actor->setAngularVelocity(vector);
  else
    sim.actor->setLinearVelocity(vector);
}

class Batch {
  std::mutex submit, mutex;
  std::condition_variable ready, done;
  std::vector<std::thread> threads;
  std::function<void(size_t)> job;
  size_t generation = 0, active = 0, remaining = 0, count = 0;
  bool stopping = false;

  void work(size_t index) {
    std::unique_lock<std::mutex> guard(mutex);
    size_t seen = 0;
    while (true) {
      ready.wait(guard, [&] { return stopping || generation != seen; });
      if (stopping)
        return;
      seen = generation;
      if (index >= active)
        continue;
      guard.unlock();
      runRange(index);
      guard.lock();
      if (--remaining == 0)
        done.notify_one();
    }
  }

  void runRange(size_t index) const {
    for (size_t i = count * index / active; i < count * (index + 1) / active; ++i)
      job(i);
  }

public:
  explicit Batch(size_t workers) {
    for (size_t i = 1; i < workers; ++i)
      threads.emplace_back([this, i] { work(i); });
  }

  ~Batch() {
    {
      std::lock_guard<std::mutex> guard(mutex);
      stopping = true;
    }
    ready.notify_all();
    for (auto &thread : threads)
      thread.join();
  }

  void run(size_t size, std::function<void(size_t)> step) {
    std::lock_guard<std::mutex> submission(submit);
    if (size == 0)
      return;
    if (size == 1 || threads.empty()) {
      for (size_t i = 0; i < size; ++i)
        step(i);
      return;
    }
    std::unique_lock<std::mutex> guard(mutex);
    count = size;
    active = std::min(size, threads.size() + 1);
    remaining = active - 1;
    job = std::move(step);
    ++generation;
    ready.notify_all();
    guard.unlock();
    runRange(0);
    guard.lock();
    done.wait(guard, [&] { return remaining == 0; });
    job = {};
  }
};

extern "C" {
void *roarsim_create(const char *scene, const char *setup, const char *friction,
                     const float *spawn) {
  std::unique_lock<std::shared_mutex> guard(lock);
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
  std::unique_lock<std::shared_mutex> guard(lock);
  delete static_cast<Handle *>(value);
}
void roarsim_state(void *value, float *state) {
  std::unique_lock<std::shared_mutex> guard(lock);
  writeState(static_cast<Handle *>(value)->sim, state);
}
void roarsim_reset(void *value) {
  std::unique_lock<std::shared_mutex> guard(lock);
  Handle &handle = *static_cast<Handle *>(value);
  handle.sim.reset(monzaBodyPose, handle.spawn);
}
void roarsim_frame(void *value, const float *control) {
  std::unique_lock<std::shared_mutex> guard(lock);
  frame(static_cast<Handle *>(value)->sim, control);
}
void roarsim_teleport(void *value, const float *location,
                      const float *rotation) {
  std::unique_lock<std::shared_mutex> guard(lock);
  teleport(static_cast<Handle *>(value)->sim, location, rotation);
}
void roarsim_velocity(void *value, const float *values, bool angular) {
  std::unique_lock<std::shared_mutex> guard(lock);
  velocity(static_cast<Handle *>(value)->sim, values, angular);
}
void *roarsim_batch_create(size_t workers) {
  return new Batch(workers);
}
void roarsim_batch_destroy(void *value) {
  std::unique_lock<std::shared_mutex> guard(lock);
  delete static_cast<Batch *>(value);
}
void roarsim_step_batch(void *value, size_t count, void *const *sims,
                        const float *controls, float *states) {
  std::shared_lock<std::shared_mutex> guard(lock);
  static_cast<Batch *>(value)->run(count, [=](size_t i) {
    Sim &sim = static_cast<Handle *>(sims[i])->sim;
    frame(sim, controls + 5 * i);
    writeState(sim, states + 21 * i);
  });
}
void roarsim_spawn_batch(void *value, size_t count, void *const *sims,
                         const float *locations, const float *rotations,
                         const float *velocities, size_t settle_steps, float *states) {
  std::shared_lock<std::shared_mutex> guard(lock);
  static_cast<Batch *>(value)->run(count, [=](size_t i) {
    Handle &handle = *static_cast<Handle *>(sims[i]);
    Sim &sim = handle.sim;
    const float neutral[5] = {};
    sim.reset(monzaBodyPose, handle.spawn);
    teleport(sim, locations + 3 * i, rotations + 3 * i);
    velocity(sim, neutral, false);
    for (size_t step = 0; step < settle_steps; ++step)
      frame(sim, neutral);
    if (velocities[3 * i] != 0 || velocities[3 * i + 1] != 0 || velocities[3 * i + 2] != 0)
      velocity(sim, velocities + 3 * i, false);
    writeState(sim, states + 21 * i);
  });
}
void roarsim_tire_state(size_t count, void *const *sims, float *out) {
  std::unique_lock<std::shared_mutex> guard(lock);
  for (size_t i = 0; i < count; ++i) {
    const auto &wheels = static_cast<Handle *>(sims[i])->sim.wheelResults;
    for (size_t wheel = 0; wheel < 4; ++wheel) {
      out[8 * i + wheel] = wheels[wheel].lateralSlip;
      out[8 * i + 4 + wheel] = std::max(0.0f, wheels[wheel].suspSpringForce) * 1e-5f;
    }
  }
}
void roarsim_rangefinders(void *value, size_t count, const double *poses,
                          const int64_t *segments, const double *edges, size_t points,
                          size_t window, size_t rays, double max_range, float *out) {
  std::shared_lock<std::shared_mutex> guard(lock);
  static_cast<Batch *>(value)->run(count, [=](size_t i) {
    const double x = poses[3 * i], y = poses[3 * i + 1], yaw = poses[3 * i + 2];
    const int64_t total = static_cast<int64_t>(points), span = static_cast<int64_t>(window);
    for (size_t ray = 0; ray < rays; ++ray) {
      const double angle = yaw - M_PI / 2 + M_PI * static_cast<double>(ray) / static_cast<double>(rays - 1);
      const double dx = std::cos(angle), dy = std::sin(angle);
      double best = max_range;
      for (size_t side = 0; side < 2; ++side) {
        const double *edge = edges + 2 * points * side;
        for (int64_t offset = -span; offset <= span; ++offset) {
          const int64_t a = ((segments[i] + offset) % total + total) % total, b = (a + 1) % total;
          const double ex = edge[2 * b] - edge[2 * a], ey = edge[2 * b + 1] - edge[2 * a + 1];
          const double wx = edge[2 * a] - x, wy = edge[2 * a + 1] - y;
          const double denom = dx * ey - dy * ex;
          if (std::fabs(denom) < 1e-12)
            continue;
          const double t = (wx * ey - wy * ex) / denom, u = (wx * dy - wy * dx) / denom;
          if (t >= 0 && u >= 0 && u <= 1 && t < best)
            best = t;
        }
      }
      out[rays * i + ray] = static_cast<float>(best);
    }
  });
}
}
