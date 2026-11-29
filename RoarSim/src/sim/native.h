#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void* roarsim_create(const char* scene, const char* setup, const char* friction, const float* spawn);
void roarsim_destroy(void* sim);
void roarsim_state(void* sim, float* state);
void roarsim_reset(void* sim);
void roarsim_frame(void* sim, const float* control);
void roarsim_teleport(void* sim, const float* location, const float* rotation);
void roarsim_velocity(void* sim, const float* velocity, bool angular);
void* roarsim_batch_create(size_t workers);
void roarsim_batch_destroy(void* batch);
void roarsim_step_batch(void* batch, size_t count, void* const* sims,
                        const float* controls, float* states);
void roarsim_spawn_batch(void* batch, size_t count, void* const* sims,
                         const float* locations, const float* rotations,
                         const float* velocities, size_t settle_steps, float* states);
void roarsim_tire_state(size_t count, void* const* sims, float* out);
void roarsim_rangefinders(void* batch, size_t count, const double* poses,
                          const int64_t* segments, const double* edges, size_t points,
                          size_t window, size_t rays, double max_range, float* out);

#ifdef __cplusplus
}
#endif
