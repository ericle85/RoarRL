#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <xmmintrin.h>

double math_error(int type, const char* name, double arg1, double arg2, double result) {
    (void)name;
    (void)arg1;
    (void)arg2;
    if (type == 1) errno = EDOM;
    if (type == 2 || type == 3) errno = ERANGE;
    return result;
}

float sqrtf(float x) {
    if (isnan(x) || x == 0.0f || x == INFINITY) return x;
    if (signbit(x)) {
        errno = EDOM;
        return _mm_cvtss_f32(_mm_sqrt_ss(_mm_set_ss(x)));
    }
    return _mm_cvtss_f32(_mm_sqrt_ss(_mm_set_ss(x)));
}

long lrintf(float x) {
    const float f = rintf(x);
    if ((f < 0 && f != (float)(int32_t)f) || (f >= 0 && f != (float)(uint32_t)f)) {
        errno = EDOM;
        return 0;
    }
    return (int32_t)f;
}
