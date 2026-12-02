/**
 * @file mfoc_flux.c
 * @brief Nonlinear PU flux observer and independent phase-locked loop.
 * @author wyxun
 * @date 2026-10-26
 */
#include "mfoc_flux.h"
#include "mfoc_observer_math.h"
#include <stddef.h>

#if defined(MFOC_NUMERIC_FIXED)
#define MFOC_FLUX_FINE_BITS 24U
#define MFOC_FLUX_FINE_SCALE (INT64_C(1) << MFOC_FLUX_FINE_BITS)
#define MFOC_FLUX_STATE_MIN ((int64_t)INT32_MIN * MFOC_Q_SCALE)
#define MFOC_FLUX_STATE_MAX ((int64_t)INT32_MAX * MFOC_Q_SCALE)
_Static_assert((INT64_C(-1) >> 1) == -1, "Flux requires arithmetic shift");

/* Round to nearest for internal products, with ties toward positive. */
static inline int64_t _mfoc_flux_RoundShift(int64_t raw, unsigned bits)
{
    if (bits == 0U) { return raw; }
    return (raw + (INT64_C(1) << (bits - 1U))) >> bits;
}

/* Q30 magnitudes below 2 PU multiply directly. Larger bounded values retain
 * Q15 accuracy after projection, so no product needs more than 64 bits. */
static inline int64_t _mfoc_flux_MulShift(int64_t value, int32_t coeff,
    unsigned bits)
{
    if ((uint64_t)value - (uint64_t)INT32_MIN > UINT32_MAX) {
        const int32_t q15 = (int32_t)_mfoc_flux_RoundShift(value,
            MFOC_Q_FRACTION_BITS);
        return _mfoc_flux_RoundShift((int64_t)q15 * coeff,
            bits - MFOC_Q_FRACTION_BITS);
    }
    return _mfoc_flux_RoundShift((int64_t)(int32_t)value * coeff, bits);
}

/* Init-only: multiply a wide Q24 time constant by a Q15 tuning value. */
static int64_t _mfoc_flux_TimeProduct(int64_t dt, mfoc_scalar_t scale)
{
    const int64_t product = (dt & (MFOC_Q_SCALE - 1)) * scale;
    return (dt >> MFOC_Q_FRACTION_BITS) * scale +
        _mfoc_flux_RoundShift(product, MFOC_Q_FRACTION_BITS);
}

/** @brief Clamp a Q30 state to the representable Q15 carrier domain. */
static inline int64_t _mfoc_flux_LimitState(int64_t raw)
{
    if ((uint64_t)raw - (uint64_t)MFOC_FLUX_STATE_MIN >
        (uint64_t)(MFOC_FLUX_STATE_MAX - MFOC_FLUX_STATE_MIN)) {
        return raw < 0 ? MFOC_FLUX_STATE_MIN : MFOC_FLUX_STATE_MAX;
    }
    return raw;
}

/** @brief Read a Q15 projection and retain the signed Q30 remainder. */
static inline mfoc_scalar_t _mfoc_flux_SaveState(int64_t raw, int16_t *remainder)
{
    const int32_t projected = (int32_t)_mfoc_flux_RoundShift(raw,
        MFOC_Q_FRACTION_BITS);
    *remainder = (int16_t)(raw - (int64_t)projected * MFOC_Q_SCALE);
    return projected;
}

/** @brief Keep Q24 for ordinary coefficients and Q15 for larger values. */
static bool _mfoc_flux_Coefficient(int64_t raw, mfoc_scalar_t *q15,
    int32_t *precise)
{
    const int64_t projected = _mfoc_flux_RoundShift(raw,
        MFOC_FLUX_FINE_BITS - MFOC_Q_FRACTION_BITS);
    if (raw <= 0 || projected > INT32_MAX) { return false; }
    *q15 = (mfoc_scalar_t)projected;
    *precise = raw <= INT32_MAX ? (int32_t)raw : 0;
    return true;
}

/** @brief Apply a coefficient to a bounded Q30 value, keeping Q30. */
static inline int64_t _mfoc_flux_Weighted(mfoc_scalar_t q15, int32_t q24,
    int64_t value)
{
    return q24 == 0
        ? _mfoc_flux_MulShift(value, q15, MFOC_Q_FRACTION_BITS)
        : _mfoc_flux_MulShift(value, q24, MFOC_FLUX_FINE_BITS);
}

#endif

/** @brief Initialize on the same flux/time bases as the Motor model.
 * @param flux Instance. @param cfg Tuning. @param model PU constants.
 * @return Validation result; does not start estimation or hardware. */
mfoc_result_t mfoc_flux_Init(mfoc_flux_t *flux, const mfoc_flux_cfg_t *cfg,
                            const mfoc_motor_params_t *model)
{
    if (flux == NULL || cfg == NULL || model == NULL) {
        return MFOC_RESULT_NULL;
    }
    if (cfg->sample_hz == 0U || cfg->sample_hz > 1000000U ||
        cfg->speed_base_hz <= MFOC_ZERO || cfg->gain <= MFOC_ZERO ||
        cfg->pll_kp <= MFOC_ZERO || cfg->pll_ki <= MFOC_ZERO ||
        model->rs <= MFOC_ZERO || model->flux <= MFOC_ZERO) {
        return MFOC_RESULT_INVALID_ARGUMENT;
    }
    mfoc_flux_t next = {0};
    if (!mfoc_observer_inductance(model->ld, model->lq, cfg->saliency_tol,
                                   &next.c.ls)) {
        return MFOC_RESULT_INVALID_ARGUMENT;
    }
#if defined(MFOC_NUMERIC_FIXED)
    const int64_t fs = cfg->sample_hz;
    const int64_t dt_den = fs * MFOC_Q_SCALE;
    const int64_t dt_num = (int64_t)cfg->speed_base_hz *
        MFOC_SCALAR(6.28318530718f) *
        (MFOC_FLUX_FINE_SCALE / MFOC_Q_SCALE);
    const int64_t dt = (dt_num + dt_den / 2) / dt_den;
    if (!_mfoc_flux_Coefficient(dt, &next.c.dt, &next.fixed.dt)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    const int64_t ki_den = fs * model->flux;
    const int64_t ki_num = (int64_t)cfg->pll_ki * MFOC_FLUX_FINE_SCALE;
    next.fixed.flux_sq = (int64_t)model->flux * model->flux;
    const int64_t flux_q15 = _mfoc_flux_RoundShift(next.fixed.flux_sq,
        MFOC_Q_FRACTION_BITS);
    if (flux_q15 > INT32_MAX ||
        !_mfoc_flux_Coefficient(
            _mfoc_flux_TimeProduct(dt, model->rs),
            &next.c.rs_dt, &next.fixed.rs_dt) ||
        !_mfoc_flux_Coefficient(
            _mfoc_flux_TimeProduct(dt, cfg->gain),
            &next.c.gain_dt, &next.fixed.gain_dt) ||
        !mfoc_observer_ratio((int64_t)cfg->pll_kp * MFOC_Q_SCALE,
            model->flux, &next.c.pll_kp) ||
        !_mfoc_flux_Coefficient((ki_num + ki_den / 2) / ki_den,
            &next.c.pll_ki_ts, &next.fixed.pll_ki_ts) ||
        !mfoc_observer_ratio(cfg->speed_base_hz, fs, &next.c.angle_step) ||
        next.c.pll_kp <= 0 || next.c.angle_step <= 0) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    next.c.flux_sq = (mfoc_scalar_t)flux_q15;
    /* Pair the voltage coefficients so their products can share one rounding. */
    if (next.fixed.rs_dt == 0) { next.fixed.dt = 0; }
#else
    mfoc_scalar_t fs = (mfoc_scalar_t)cfg->sample_hz;
    next.c.dt = 6.28318530718f * cfg->speed_base_hz / fs;
    next.c.rs_dt = model->rs * next.c.dt;
    next.c.flux_sq = model->flux * model->flux;
    next.c.gain_dt = cfg->gain * next.c.dt;
    next.c.pll_kp = cfg->pll_kp / model->flux;
    next.c.pll_ki_ts = cfg->pll_ki / (fs * model->flux);
    next.c.angle_step = cfg->speed_base_hz / fs;
#endif
    *flux = next;
    return MFOC_RESULT_OK;
}

/** @brief Reset mutable history without redoing coefficient conversion.
 * @param flux Valid instance. @return None. */
void mfoc_flux_Reset(mfoc_flux_t *flux)
{
    flux->psi_s = (mfoc_ab_t){0};
    flux->pll_i = MFOC_ZERO;
    flux->angle = (mfoc_angle_t){0U};
#if defined(MFOC_NUMERIC_FIXED)
    flux->fixed.psi_alpha_remainder = 0;
    flux->fixed.psi_beta_remainder = 0;
    flux->fixed.pll_i_remainder = 0;
#endif
}

#if defined(MFOC_NUMERIC_FIXED)
/** @brief Integrate applied volt-seconds and return rotor flux in Q30. */
static inline int64_t _mfoc_flux_RotorAxis(const mfoc_flux_t *flux,
    mfoc_scalar_t psi, int16_t remainder, mfoc_scalar_t u, mfoc_scalar_t i,
    int64_t *li)
{
    const bool fine = flux->fixed.dt != 0;
    const int32_t dt = fine ? flux->fixed.dt : flux->c.dt;
    const int32_t rs_dt = fine ? flux->fixed.rs_dt : flux->c.rs_dt;
    const int64_t raw = (int64_t)dt * u - (int64_t)rs_dt * i;
    const int64_t volts = fine
        ? _mfoc_flux_RoundShift(raw, MFOC_FLUX_FINE_BITS - MFOC_Q_FRACTION_BITS)
        : _mfoc_flux_LimitState(raw);
    /* The resulting volt-seconds fit signed 55 bits; Li fits signed 63. */
    *li = (int64_t)flux->c.ls * i;
    const int64_t stator = (int64_t)psi * MFOC_Q_SCALE + remainder;
    return _mfoc_flux_LimitState(stator + volts - *li);
}
#endif

/* Track the corrected rotor flux and publish the present-sample prediction. */
static inline void _mfoc_flux_Track(mfoc_flux_t *flux,
    mfoc_observer_wide_t alpha, mfoc_observer_wide_t beta,
    mfoc_flux_output_t *out)
{
    const mfoc_flux_coeff_t *c = &flux->c;
    mfoc_scalar_t sine = MFOC_ZERO, cosine = MFOC_ZERO;
    mfoc_angle_sincos(flux->angle, &sine, &cosine);
#if defined(MFOC_NUMERIC_FIXED)
    /* Unit Q15 sine/cosine bound each Q45 product by 2^61 in magnitude. */
    const int64_t error = _mfoc_flux_LimitState(_mfoc_flux_RoundShift(
        beta * cosine - alpha * sine, MFOC_Q_FRACTION_BITS));
    int64_t integral = (int64_t)flux->pll_i * MFOC_Q_SCALE +
                       flux->fixed.pll_i_remainder;
    integral = _mfoc_flux_LimitState(integral + _mfoc_flux_Weighted(
        c->pll_ki_ts, flux->fixed.pll_ki_ts, error));
    flux->pll_i = _mfoc_flux_SaveState(integral, &flux->fixed.pll_i_remainder);
    const int64_t speed = _mfoc_flux_LimitState(integral +
        _mfoc_flux_MulShift(error, c->pll_kp, MFOC_Q_FRACTION_BITS));
    out->speed = (mfoc_scalar_t)_mfoc_flux_RoundShift(speed, MFOC_Q_FRACTION_BITS);
#else
    const mfoc_scalar_t error = beta * cosine - alpha * sine;
    flux->pll_i += c->pll_ki_ts * error;
    out->speed = flux->pll_i + c->pll_kp * error;
#endif
    out->angle = flux->angle;
    out->valid = true;
    /* Store the next-sample prediction; do not publish it one sample early. */
#if defined(MFOC_NUMERIC_FIXED)
    /* Keep Q30 product bits until BAM32 conversion, including negative speed. */
    flux->angle.wBam32 +=
        (uint32_t)((int64_t)out->speed * c->angle_step) * 4U;
#else
    flux->angle = mfoc_angle_add_scalar(flux->angle,
        out->speed * c->angle_step);
#endif
}

/** @brief Integrate voltage, correct flux magnitude and advance the PLL.
 * @param flux Instance. @param i Present current. @param u Prior voltage.
 * @param out Present-sample angle and electrical speed PU. @return None.
 * @note Predict flux over the preceding interval, then correct its magnitude
 * using i[k]. This first-order split avoids storing prior rotor-flux copies. */
void mfoc_flux_Step(mfoc_flux_t *flux, const mfoc_ab_t *i,
                    const mfoc_ab_t *u, mfoc_flux_output_t *out)
{
    const mfoc_flux_coeff_t *c = &flux->c;
#if defined(MFOC_NUMERIC_FIXED)
    int64_t li_alpha, li_beta;
    int64_t alpha = _mfoc_flux_RotorAxis(flux, flux->psi_s.qAlpha,
        flux->fixed.psi_alpha_remainder, u->qAlpha, i->qAlpha, &li_alpha);
    int64_t beta = _mfoc_flux_RotorAxis(flux, flux->psi_s.qBeta,
        flux->fixed.psi_beta_remainder, u->qBeta, i->qBeta, &li_beta);
    const int32_t x = (int32_t)_mfoc_flux_RoundShift(alpha, MFOC_Q_FRACTION_BITS);
    const int32_t y = (int32_t)_mfoc_flux_RoundShift(beta, MFOC_Q_FRACTION_BITS);
    /* Two INT32_MIN squares sum to 2^63. Subtract each from the nonnegative
     * target in turn so both intermediate differences stay representable. */
    const int64_t diff = _mfoc_flux_LimitState(
        flux->fixed.flux_sq - (int64_t)x * x - (int64_t)y * y);
    const int64_t correction = _mfoc_flux_LimitState(_mfoc_flux_Weighted(
        c->gain_dt, flux->fixed.gain_dt, diff));
    alpha = _mfoc_flux_LimitState(alpha +
        _mfoc_flux_MulShift(correction, x, MFOC_Q_FRACTION_BITS));
    beta = _mfoc_flux_LimitState(beta +
        _mfoc_flux_MulShift(correction, y, MFOC_Q_FRACTION_BITS));
    flux->psi_s.qAlpha = _mfoc_flux_SaveState(
        _mfoc_flux_LimitState(alpha + li_alpha), &flux->fixed.psi_alpha_remainder);
    flux->psi_s.qBeta = _mfoc_flux_SaveState(
        _mfoc_flux_LimitState(beta + li_beta), &flux->fixed.psi_beta_remainder);
#else
    const mfoc_ab_t li = {c->ls * i->qAlpha, c->ls * i->qBeta};
    float alpha = flux->psi_s.qAlpha +
        (c->dt * u->qAlpha - c->rs_dt * i->qAlpha) - li.qAlpha;
    float beta = flux->psi_s.qBeta +
        (c->dt * u->qBeta - c->rs_dt * i->qBeta) - li.qBeta;
    const float norm_sq = alpha * alpha + beta * beta;
    const float correction = c->gain_dt * (c->flux_sq - norm_sq);
    alpha += correction * alpha;
    beta += correction * beta;
    flux->psi_s = (mfoc_ab_t){alpha + li.qAlpha, beta + li.qBeta};
#endif
    const bool has_flux = alpha != 0 || beta != 0;
    *out = (mfoc_flux_output_t){0};
    if (!has_flux) {
        flux->pll_i = MFOC_ZERO;
#if defined(MFOC_NUMERIC_FIXED)
        flux->fixed.pll_i_remainder = 0;
#endif
        flux->angle = (mfoc_angle_t){0U};
        return;
    }
    _mfoc_flux_Track(flux, alpha, beta, out);
}
