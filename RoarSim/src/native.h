#pragma once

#include <stdbool.h>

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

#ifdef __cplusplus
}
#endif
