/** @file mfoc_observer_math.h
 * @brief Checked coefficient ratios and equivalent inductance for observer models. */
#ifndef MFOC_OBSERVER_MATH_H
#define MFOC_OBSERVER_MATH_H
#include "mfoc_numeric.h"

/* Wide intermediates use raw Q15 counts or native floating-point PU. */
#if defined(MFOC_NUMERIC_FIXED)
typedef int64_t mfoc_observer_wide_t;
static inline bool mfoc_observer_ratio(int64_t num, int64_t den, mfoc_scalar_t *out)
{
    int64_t raw = (num + (num < 0 ? -(den / 2) : den / 2)) / den;
    if (raw < INT32_MIN || raw > INT32_MAX) { return false; }
    *out = (mfoc_scalar_t)raw;
    return true;
}
#else
typedef float mfoc_observer_wide_t;
static inline bool mfoc_observer_ratio(float num, float den, mfoc_scalar_t *out)
{
    *out = num / den;
    return mfoc_scalar_is_finite(*out);
}
#endif

/* A signed reversal may span twice the Q15 carrier range. */
static inline mfoc_scalar_t mfoc_observer_filter(mfoc_scalar_t previous,
    mfoc_scalar_t sample, mfoc_scalar_t alpha)
{
    mfoc_observer_wide_t delta = (mfoc_observer_wide_t)sample - previous;
    return (mfoc_scalar_t)(previous + delta * alpha / MFOC_ONE);
}

static inline bool mfoc_observer_inductance(mfoc_scalar_t ld,
    mfoc_scalar_t lq, mfoc_scalar_t tol, mfoc_scalar_t *ls)
{
    if (!(ld > MFOC_ZERO && lq > MFOC_ZERO &&
          tol >= MFOC_ZERO && tol <= MFOC_ONE) ||
        !mfoc_scalar_is_finite(ld) || !mfoc_scalar_is_finite(lq)) {
        return false;
    }
    const mfoc_scalar_t hi = ld > lq ? ld : lq;
    const mfoc_scalar_t lo = ld > lq ? lq : ld;
#if defined(MFOC_NUMERIC_FIXED)
    /* A multiple of 20 represents the 5% default exactly, even at INT32_MAX. */
    enum { default_unit = 20 * (1 << 24) };
    const int64_t unit = tol ? MFOC_Q_SCALE : default_unit;
    const int64_t limit = tol ? tol :
        (int64_t)(MFOC_OBSERVER_SALIENCY_TOL_DEFAULT * (double)default_unit + 0.5);
    if ((hi - lo) * unit > (int64_t)hi * limit) { return false; }
#else
    if (tol == 0.0f) { tol = MFOC_OBSERVER_SALIENCY_TOL_DEFAULT; }
    if (lo < hi - tol * hi) { return false; }
#endif
    *ls = lo + (hi - lo) / 2;
    return true;
}
#endif
