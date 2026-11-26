#include "ue_math.h"

namespace monza {

void ueForwardVector(const float *rotation, float *forward) {
  const __m128 q = _mm_loadu_ps(rotation);
  const __m128 axis = _mm_set_ps(0.f, 0.f, 0.f, 1.f);
  const auto cross = [](__m128 a, __m128 b) {
    const __m128 ayzx = _mm_shuffle_ps(a, a, _MM_SHUFFLE(3, 0, 2, 1));
    const __m128 azxy = _mm_shuffle_ps(a, a, _MM_SHUFFLE(3, 1, 0, 2));
    const __m128 byzx = _mm_shuffle_ps(b, b, _MM_SHUFFLE(3, 0, 2, 1));
    const __m128 bzxy = _mm_shuffle_ps(b, b, _MM_SHUFFLE(3, 1, 0, 2));
    return _mm_sub_ps(_mm_mul_ps(ayzx, bzxy), _mm_mul_ps(azxy, byzx));
  };
  const __m128 c = cross(q, axis);
  const __m128 t = _mm_add_ps(c, c);
  const __m128 result = _mm_add_ps(
      _mm_add_ps(_mm_mul_ps(_mm_shuffle_ps(q, q, _MM_SHUFFLE(3, 3, 3, 3)), t),
                 axis),
      cross(q, t));
  alignas(16) float values[4];
  _mm_store_ps(values, result);
  std::memcpy(forward, values, 3 * sizeof(float));
}

PxVec3 rotate(const PxQuat &q, const PxVec3 &v) {
  const PxVec3 u(q.x, q.y, q.z);
  const PxVec3 t = u.cross(v) + u.cross(v);
  return (t * q.w + v) + u.cross(t);
}

bool within(const float *a, const float *b, int count, float sign,
            float tolerance) {
  for (int i = 0; i < count; ++i)
    if (std::fabs(a[i] - b[i] * sign) > tolerance)
      return false;
  return true;
}

float fastAsin(float value) {
  const float halfPi = 1.5707963050f;
  const float x = std::fabs(value);
  const float root = std::sqrt(1.0f - x < 0.0f ? 0.0f : 1.0f - x);
  const float result =
      (((((((-0.0012624911f * x + 0.0066700901f) * x - 0.0170881256f) * x +
           0.0308918810f) *
              x -
          0.0501743046f) *
             x +
         0.0889789874f) *
            x -
        0.2145988016f) *
           x +
       halfPi) *
      root;
  return value >= 0.0f ? halfPi - result : result - halfPi;
}

float normalizeAxis(float angle) {
  const float wound = std::fmod(angle, 360.0f);
  const float positive = wound < 0.0f ? wound + 360.0f : wound;
  return positive > 180.0f ? positive - 360.0f : positive;
}

float ueAtan2(float y, float x) {
  const float absX = std::fabs(x), absY = std::fabs(y);
  const bool yAbsBigger = absY > absX;
  float t0 = yAbsBigger ? absY : absX;
  const float t1 = yAbsBigger ? absX : absY;
  if (t0 == 0.f)
    return 0.f;
  float t3 = t1 / t0;
  const float t4 = t3 * t3;
  t0 = 7.2128853633444123e-03f;
  t0 = t0 * t4 - 3.5059680836411644e-02f;
  t0 = t0 * t4 + 8.1675882859940430e-02f;
  t0 = t0 * t4 - 1.3374657325451267e-01f;
  t0 = t0 * t4 + 1.9856563505717162e-01f;
  t0 = t0 * t4 - 3.3324998579202170e-01f;
  t0 = t0 * t4 + 1.0f;
  t3 = t0 * t3;
  const float pi = 3.1415926535897932f;
  t3 = yAbsBigger ? 0.5f * pi - t3 : t3;
  t3 = x < 0.f ? pi - t3 : t3;
  return y < 0.f ? -t3 : t3;
}

void quatToRotator(UeAtan2 atan2, const float *q, float *rotator) {
  const float x = q[0], y = q[1], z = q[2], w = q[3];
  const float singularity = z * x - w * y;
  const float yawY = 2.f * (w * z + x * y);
  const float yawX = 1.f - 2.f * (y * y + z * z);
  const float radToDeg = 180.f / 3.1415926535897932f;
  const float yaw = atan2(yawY, yawX) * radToDeg;
  rotator[1] = yaw;
  if (singularity < -0.4999995f) {
    rotator[0] = -90.f;
    rotator[2] = normalizeAxis(-yaw - (2.f * atan2(x, w) * radToDeg));
  } else if (singularity > 0.4999995f) {
    rotator[0] = 90.f;
    rotator[2] = normalizeAxis(yaw - (2.f * atan2(x, w) * radToDeg));
  } else {
    rotator[0] = fastAsin(2.f * singularity) * radToDeg;
    rotator[2] =
        atan2(-2.f * (w * x + y * z), 1.f - 2.f * (x * x + y * y)) * radToDeg;
  }
}

float vectorMod360(float x) {
  const float div = x / 360.f;
  const float whole = std::fabs(div) >= 8388608.f
                          ? div
                          : static_cast<float>(static_cast<int>(div));
  const float result = x - 360.f * whole;
  return result > 360.f ? 360.f : result < -360.f ? -360.f : result;
}

void sinCos(float angle, float &sine, float &cosine) {
  const float pi = 3.1415926535897932f;
  const float quotient =
      static_cast<float>(std::lrintf(angle * (1.0f / (2.0f * pi))));
  const float wrapped = angle - (2.0f * pi) * quotient;
  const float reflected = (wrapped < 0.0f ? -pi : pi) - wrapped;
  const bool beyond = std::fabs(wrapped) > 0.5f * pi;
  const float x = beyond ? reflected : wrapped;
  const float sign = beyond ? -1.0f : 1.0f;
  const float x2 = x * x;
  const float s =
      ((((x2 * -2.3889859e-08f + 2.7525562e-06f) * x2 + -0.00019840874f) * x2 +
        0.0083333310f) *
           x2 +
       -0.16666667f) *
          x2 +
      1.0f;
  const float c =
      ((((x2 * -2.6051615e-07f + 2.4760495e-05f) * x2 + -0.0013888378f) * x2 +
        0.041666638f) *
           x2 +
       -0.5f) *
          x2 +
      1.0f;
  sine = s * x;
  cosine = c * sign;
}

void rotatorToQuat(const float *rotator, float *q) {
  const float halfDegToRad = (3.1415926535897932f / 180.f) * 0.5f;
  float sp, cp, sy, cy, sr, cr;
  sinCos(vectorMod360(rotator[0]) * halfDegToRad, sp, cp);
  sinCos(vectorMod360(rotator[1]) * halfDegToRad, sy, cy);
  sinCos(vectorMod360(rotator[2]) * halfDegToRad, sr, cr);
  const float left[4] = {cr * (sp * sy), -(cr * (sp * cy)), cr * (cp * sy),
                         cr * (cp * cy)};
  const float right[4] = {-(sr * (cp * cy)), -(sr * (cp * sy)),
                          -(sr * (sp * cy)), sr * (sp * sy)};
  for (int i = 0; i < 4; ++i)
    q[i] = left[i] + right[i];
}

void normalizeQuat(const float *q, float *out) {
  const __m128 v = _mm_loadu_ps(q);
  const __m128 squares = _mm_mul_ps(v, v);
  const __m128 pairs = _mm_add_ps(
      squares, _mm_shuffle_ps(squares, squares, _MM_SHUFFLE(1, 0, 3, 2)));
  const __m128 sum =
      _mm_add_ps(pairs, _mm_shuffle_ps(pairs, pairs, _MM_SHUFFLE(0, 3, 2, 1)));
  const __m128 half = _mm_set1_ps(0.5f);
  const __m128 sumHalf = _mm_mul_ps(sum, half);
  const __m128 one = _mm_set1_ps(1.0f);
  const __m128 below = _mm_and_ps(_mm_cmpge_ps(sum, _mm_set1_ps(0x1.ffcp-1f)),
                                 _mm_cmplt_ps(sum, one));
  const __m128 above = _mm_and_ps(_mm_cmpge_ps(sum, one),
                                 _mm_cmplt_ps(sum, _mm_set1_ps(0x1.004p+0f)));
  const __m128 x0 = _mm_or_ps(
      _mm_or_ps(_mm_and_ps(below, _mm_set1_ps(0x1.001p+0f)),
                _mm_and_ps(above, _mm_set1_ps(0x1.ffep-1f))),
      _mm_andnot_ps(_mm_or_ps(below, above), _mm_rsqrt_ps(sum)));
  const __m128 x1 = _mm_add_ps(
      _mm_mul_ps(x0, _mm_sub_ps(half, _mm_mul_ps(sumHalf, _mm_mul_ps(x0, x0)))),
      x0);
  const __m128 x2 = _mm_add_ps(
      _mm_mul_ps(x1, _mm_sub_ps(half, _mm_mul_ps(sumHalf, _mm_mul_ps(x1, x1)))),
      x1);
  const __m128 mask = _mm_cmpge_ps(sum, _mm_set1_ps(1.e-8f));
  const __m128 identity = _mm_set_ps(1.0f, 0.0f, 0.0f, 0.0f);
  _mm_storeu_ps(out, _mm_or_ps(_mm_and_ps(mask, _mm_mul_ps(x2, v)),
                               _mm_andnot_ps(mask, identity)));
}

float normalizeRotatorAxis(float angle) {
  const float wound = vectorMod360(angle);
  const float positive = wound >= 0.0f ? wound : wound + 360.0f;
  return positive > 180.0f ? positive - 360.0f : positive;
}

void normalizeRotator(const float *rotator, float *out) {
  for (int i = 0; i < 3; ++i)
    out[i] = normalizeRotatorAxis(rotator[i]);
}

bool rotatorsEqual(const float *a, const float *b) {
  for (int i = 0; i < 3; ++i)
    if (std::fabs(normalizeRotatorAxis(a[i] - b[i])) > 1e-4f)
      return false;
  return true;
}

bool same(const float *a, const float *b, int count) {
  for (int i = 0; i < count; ++i)
    if (a[i] != b[i])
      return false;
  return true;
}

bool quatsEqual(const float *a, const float *b, float tolerance) {
  return within(a, b, 4, 1.0f, tolerance) || within(a, b, 4, -1.0f, tolerance);
}

void quatMultiply(const float *a, const float *b, float *out) {
  const float swapA[4] = {b[3], b[2], b[1], b[0]},
              swapB[4] = {b[2], b[3], b[0], b[1]},
              swapC[4] = {b[1], b[0], b[3], b[2]};
  const float maskA[4] = {1.f, -1.f, 1.f, -1.f},
              maskB[4] = {1.f, 1.f, -1.f, -1.f},
              maskC[4] = {-1.f, 1.f, 1.f, -1.f};
  for (int i = 0; i < 4; ++i) {
    const float r0 = a[3] * b[i];
    const float r1 = (a[0] * swapA[i]) * maskA[i] + r0;
    const float r2 = (a[1] * swapB[i]) * maskB[i] + r1;
    out[i] = (a[2] * swapC[i]) * maskC[i] + r2;
  }
}

} // namespace monza
