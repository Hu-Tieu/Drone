#ifndef APP_LIB_MATH_UTILS_H_
#define APP_LIB_MATH_UTILS_H_

#include <math.h>
#include <stdint.h>

static inline float wrap_pi(float angle)
{
    if (!(fabsf(angle) < 1000.0f))
        return 0.0f;
    while (angle > M_PI)  angle -= 2.0f * M_PI;
    while (angle < -M_PI) angle += 2.0f * M_PI;
    return angle;
}

static inline float clampf(float x, float min, float max)
{
    if (x < min) return min;
    if (x > max) return max;
    return x;
}

static inline float dt_or_nominal(float dt, float nominal)
{
    return (dt > 0.0f) ? dt : nominal;
}

static inline float safe_sqrtf(float x)
{
    if (x <= 0.0f)
        return 0.0f;
    return sqrtf(x);
}

static inline float safe_divf(float num, float den, float den_min)
{
    if (den < den_min)
        den = den_min;
    return num / den;
}

static inline float clamp_range_f(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

#endif
