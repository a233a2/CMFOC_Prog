#ifndef FOC_MATH_H
#define FOC_MATH_H

#include <math.h>
#include <stdint.h>

#define FOC_PI          3.14159265358979323846f
#define FOC_TWO_PI      6.28318530717958647692f
#define FOC_HALF_PI     1.57079632679489661923f
#define FOC_INV_SQRT3   0.57735026918962576451f
#define FOC_SQRT3_2     0.86602540378443864676f
#define FOC_RPM_TO_RADS (FOC_TWO_PI / 60.0f)
#define FOC_RADS_TO_RPM (60.0f / FOC_TWO_PI)
#define FOC_RAD_TO_DEG  (180.0f / FOC_PI)
#define FOC_DEG_TO_RAD  (FOC_PI / 180.0f)

static inline float foc_clipf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static inline float foc_wrap_pi(float a)
{
    while (a >  FOC_PI) { a -= FOC_TWO_PI; }
    while (a < -FOC_PI) { a += FOC_TWO_PI; }
    return a;
}

static inline float foc_wrap_2pi(float a)
{
    while (a >= FOC_TWO_PI) { a -= FOC_TWO_PI; }
    while (a <  0.0f)       { a += FOC_TWO_PI; }
    return a;
}

/* Fast FPU sine/cosine over [-pi, pi] (max absolute error <= 1.6e-7 vs double libc) */
static inline float foc_sine_reduced(float x)
{
    const float x2 = x * x;
    float p = -1.0f / 39916800.0f;
    p =  1.0f / 362880.0f + x2 * p;
    p = -1.0f / 5040.0f   + x2 * p;
    p =  1.0f / 120.0f    + x2 * p;
    p = -1.0f / 6.0f      + x2 * p;
    return x + (x * x2) * p;
}

static inline float foc_sinf(float angle)
{
    const float a = fabsf(angle);
    if (!(a <= FOC_PI)) { return sinf(angle); }
    return copysignf(foc_sine_reduced(a <= FOC_HALF_PI ? a : FOC_PI - a), angle);
}

static inline float foc_cosf(float angle)
{
    const float a = fabsf(angle);
    if (!(a <= FOC_PI)) { return cosf(angle); }
    return foc_sine_reduced(FOC_HALF_PI - a);
}

static inline int32_t foc_round_i32(float x)
{
    return (int32_t)(x + ((x >= 0.0f) ? 0.5f : -0.5f));
}

static inline int32_t foc_round_d32(double x)
{
    return (int32_t)(x + ((x >= 0.0) ? 0.5 : -0.5));
}

#endif /* FOC_MATH_H */
