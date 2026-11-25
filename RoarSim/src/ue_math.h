#pragma once
#include "sim.h"

namespace monza {

using UeAtan2 = float (*)(float, float);

void ueForwardVector(const float* rotation, float* forward);
PxVec3 rotate(const PxQuat& q, const PxVec3& v);
bool within(const float* a, const float* b, int count, float sign, float tolerance);
float fastAsin(float value);
float normalizeAxis(float angle);
float ueAtan2(float y, float x);
void quatToRotator(UeAtan2 atan2, const float* q, float* rotator);
float vectorMod360(float x);
void sinCos(float angle, float& sine, float& cosine);
void rotatorToQuat(const float* rotator, float* q);
void normalizeQuat(const float* q, float* out);
float normalizeRotatorAxis(float angle);
void normalizeRotator(const float* rotator, float* out);
bool rotatorsEqual(const float* a, const float* b);
bool same(const float* a, const float* b, int count);
bool quatsEqual(const float* a, const float* b, float tolerance);
void quatMultiply(const float* a, const float* b, float* out);

}
