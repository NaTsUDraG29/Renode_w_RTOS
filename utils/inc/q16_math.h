/**
 * @file    q16_math.h
 * @brief   Saturating Q16.16 fixed-point arithmetic helpers (1.0 == 65536).
 */

#ifndef Q16_MATH_H
#define Q16_MATH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef int32_t q16_t;

#define Q16_ONE         ((q16_t)65536)
#define Q16_HALF        ((q16_t)32768)
#define Q16_PI          ((q16_t)205887)  /* 3.14159265 * 65536 */
#define Q16_TWO_PI      ((q16_t)411775)  /* 6.28318530 * 65536 */
#define Q16_MAX         ((q16_t)INT32_MAX)
#define Q16_MIN         ((q16_t)INT32_MIN)

static inline q16_t q16_clamp(q16_t val, q16_t lo, q16_t hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static inline q16_t q16_abs(q16_t val)
{
    if (val == Q16_MIN) {
        return Q16_MAX;
    }
    return (val < 0) ? -val : val;
}

static inline q16_t q16_sadd(q16_t a, q16_t b)
{
    int64_t sum = (int64_t)a + (int64_t)b;
    if (sum > (int64_t)Q16_MAX) {
        return Q16_MAX;
    }
    if (sum < (int64_t)Q16_MIN) {
        return Q16_MIN;
    }
    return (q16_t)sum;
}

static inline q16_t q16_ssub(q16_t a, q16_t b)
{
    int64_t diff = (int64_t)a - (int64_t)b;
    if (diff > (int64_t)Q16_MAX) {
        return Q16_MAX;
    }
    if (diff < (int64_t)Q16_MIN) {
        return Q16_MIN;
    }
    return (q16_t)diff;
}

static inline q16_t q16_smul(q16_t a, q16_t b)
{
    int64_t prod = ((int64_t)a * (int64_t)b) >> 16;
    if (prod > (int64_t)Q16_MAX) {
        return Q16_MAX;
    }
    if (prod < (int64_t)Q16_MIN) {
        return Q16_MIN;
    }
    return (q16_t)prod;
}

static inline q16_t q16_sdiv(q16_t num, q16_t den)
{
    if (den == 0) {
        return (num >= 0) ? Q16_MAX : Q16_MIN;
    }
    int64_t quot = ((int64_t)num << 16) / (int64_t)den;
    if (quot > (int64_t)Q16_MAX) {
        return Q16_MAX;
    }
    if (quot < (int64_t)Q16_MIN) {
        return Q16_MIN;
    }
    return (q16_t)quot;
}

static inline int32_t q16_to_milli(q16_t val)
{
    return (int32_t)(((int64_t)val * 1000LL) >> 16);
}

#ifdef __cplusplus
}
#endif

#endif /* Q16_MATH_H */
