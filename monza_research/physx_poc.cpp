#include <PxPhysicsAPI.h>
#include <chrono>
#include <cmath>
#include <cstdio>

extern void initPhysics();
extern void stepPhysics();
extern void cleanupPhysics();
extern physx::PxVehicleDrive4W* gVehicle4W;

int main() {
    constexpr int steps = 10000;
    constexpr double timestep = 1.0 / 60.0;
    initPhysics();
    double maximumSpeed = 0.0;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < steps; ++i) {
        stepPhysics();
        const auto velocity = gVehicle4W->getRigidDynamicActor()->getLinearVelocity();
        const auto speed = velocity.magnitude();
        if (!std::isfinite(speed)) {
            cleanupPhysics();
            return 1;
        }
        if (speed > maximumSpeed) maximumSpeed = speed;
    }
    const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    const auto position = gVehicle4W->getRigidDynamicActor()->getGlobalPose().p;
    std::printf("steps=%d simulated_seconds=%.2f wall_seconds=%.3f steps_per_second=%.0f realtime_factor=%.1f max_speed_m_per_s=%.2f final_position=(%.2f,%.2f,%.2f)\n",
                steps, steps * timestep, elapsed, steps / elapsed, steps * timestep / elapsed,
                maximumSpeed, position.x, position.y, position.z);
    cleanupPhysics();
    return maximumSpeed > 0.1 && std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z) ? 0 : 1;
}
