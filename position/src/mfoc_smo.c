/**
 * @file mfoc_smo.c
 * @brief PU SMO recurrence retained from foc_smo, with init-only conversion.
 * @author wyxun
 * @date 2026-10-23
 */
#include "mfoc_smo.h"
#include "mfoc_observer_math.h"
#include <stddef.h>
#include <string.h>

#if defined(__clang__)
#pragma clang fp contract(off)
#endif

/** @brief Initialize from the common PU model without retaining a copy.
 * @param smo Instance. @param cfg Tuning. @param model Motor constants.
 * @return Initialization result; no ISR work is performed. */
mfoc_result_t mfoc_smo_Init(mfoc_smo_t *smo, const mfoc_smo_cfg_t *cfg,
                           const mfoc_motor_params_t *model)
{
    if (smo == NULL || cfg == NULL || model == NULL) {
        return MFOC_RESULT_NULL;
    }
    const uint32_t window = cfg->speed_window_us ? cfg->speed_window_us : 1000U;
    const mfoc_scalar_t max_pu = MFOC_SCALAR(MFOC_SMO_PARAM_MAX_PU);
    mfoc_scalar_t ls;
    if (cfg->sample_hz == 0U || cfg->sample_hz > 1000000U ||
        cfg->cutoff_rad_s == 0U || cfg->speed_base_hz <= MFOC_ZERO ||
        !(cfg->h > MFOC_ZERO && cfg->h <= max_pu) ||
        !(cfg->boundary > MFOC_ZERO && cfg->boundary <= max_pu) ||
        !(cfg->i_limit > MFOC_ZERO && cfg->i_limit <= max_pu) ||
        window < 100U || window > 50000U || model->rs <= MFOC_ZERO ||
        !(cfg->speed_filter_alpha >= MFOC_ZERO && cfg->speed_filter_alpha <= MFOC_ONE) ||
        !(cfg->min_bemf >= MFOC_ZERO) || !mfoc_scalar_is_finite(cfg->min_bemf) ||
        !mfoc_observer_inductance(model->ld, model->lq, cfg->saliency_tol, &ls)) {
        return MFOC_RESULT_INVALID_ARGUMENT;
    }
    mfoc_smo_t next = {0};
    const uint32_t rounded = (uint32_t)(((uint64_t)cfg->sample_hz * window + 500000U) / 1000000U);
    next.c.speed_span = (uint16_t)(rounded ? rounded : 1U);
    const mfoc_observer_wide_t fs = cfg->sample_hz;
    const mfoc_observer_wide_t wc = cfg->cutoff_rad_s;
    const mfoc_observer_wide_t omega = (mfoc_observer_wide_t)cfg->speed_base_hz *
        MFOC_SCALAR(6.28318530718f);
    const mfoc_observer_wide_t filter_den = 2 * fs + wc;
    if (!mfoc_observer_ratio(omega, fs * ls, &next.c.ku) ||
        !mfoc_observer_ratio((mfoc_observer_wide_t)model->rs * next.c.ku,
            MFOC_ONE, &next.c.kr) ||
        !mfoc_observer_ratio(wc * MFOC_ONE, filter_den, &next.c.b0) ||
        !mfoc_observer_ratio((wc - 2 * fs) * MFOC_ONE, filter_den, &next.c.a1) ||
        !mfoc_observer_ratio((mfoc_observer_wide_t)cfg->h * MFOC_ONE,
            cfg->boundary, &next.c.boundary_gain) ||
        !mfoc_observer_ratio(fs * MFOC_ONE * MFOC_ONE,
            (mfoc_observer_wide_t)next.c.speed_span * cfg->speed_base_hz, &next.c.speed_scale) ||
        !mfoc_observer_ratio(omega, wc * MFOC_ONE, &next.c.phase_scale) ||
        next.c.ku <= MFOC_ZERO || next.c.kr <= MFOC_ZERO ||
        next.c.b0 <= MFOC_ZERO || next.c.speed_scale <= MFOC_ZERO ||
        next.c.boundary_gain <= MFOC_ZERO) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    next.c.h = cfg->h;
    next.c.i_limit = cfg->i_limit;
    next.c.min_bemf = cfg->min_bemf;
    next.c.speed_filter_alpha = cfg->speed_filter_alpha == MFOC_ONE ?
        MFOC_ZERO : cfg->speed_filter_alpha;
    *smo = next;
    return MFOC_RESULT_OK;
}

/** @brief Advance one current estimate and filtered sliding voltage.
 * @param c Coefficients. @param s Axis history.
 * @param i Measured current. @param u Prior-interval model voltage.
 * @return None; raw sliding voltage feeds the current model. */
static void _mfoc_smo_AxisStep(const mfoc_smo_coeff_t *c,
    mfoc_smo_axis_t *s, mfoc_scalar_t i, mfoc_scalar_t u)
{
    mfoc_scalar_t d = mfoc_sub_sat(mfoc_mul_wide(c->ku, u),
                                   mfoc_mul_wide(c->kr, s->i_hat));
    d = mfoc_sub_sat(d, mfoc_mul_wide(c->ku, s->z_prev));
    if (s->frozen) {
        s->frozen = mfoc_mul_wide(d, s->i_hat) >= MFOC_ZERO &&
                    mfoc_abs(s->i_hat) >= c->i_limit;
    } else {
        mfoc_scalar_t di = mfoc_mul_wide(
            mfoc_add_sat(d, s->d_prev), MFOC_HALF);
        s->i_hat = mfoc_add_sat(s->i_hat, di);
        s->frozen = s->i_hat > c->i_limit || s->i_hat < -c->i_limit;
        s->i_hat = mfoc_sat(s->i_hat, -c->i_limit, c->i_limit);
    }
    mfoc_scalar_t error = mfoc_sub_sat(s->i_hat, i);
    mfoc_scalar_t z = mfoc_sat(mfoc_mul_wide(c->boundary_gain, error),
                               -c->h, c->h);
    s->e_hat = mfoc_sub_sat(
        mfoc_mul_wide(c->b0, mfoc_add_sat(z, s->z_prev)),
        mfoc_mul_wide(c->a1, s->e_hat));
    s->d_prev = d;
    s->z_prev = z;
}

/** @brief Clear mutable history and retain all execution coefficients.
 * @param smo Valid instance. @return None. */
void mfoc_smo_Reset(mfoc_smo_t *smo)
{
    /* The coefficient prefix is the only state that survives a reset. */
    memset((unsigned char *)smo + sizeof(smo->c), 0, sizeof(*smo) - sizeof(smo->c));
}

/** @brief Advance both axes, extract electrical angle and windowed speed.
 * @param smo Initialized instance. @param i Current I/Ibase.
 * @param u Voltage V/Vbase. @param out Electrical estimates.
 * @return None; valid requires a nonzero speed estimate, not verified lock. */
void mfoc_smo_Step(mfoc_smo_t *smo, const mfoc_ab_t *i,
                   const mfoc_ab_t *u, mfoc_smo_output_t *out)
{
    _mfoc_smo_AxisStep(&smo->c, &smo->axis[0], i->qAlpha, u->qAlpha);
    _mfoc_smo_AxisStep(&smo->c, &smo->axis[1], i->qBeta, u->qBeta);
    *out = (mfoc_smo_output_t){0};
    if (smo->axis[0].e_hat == MFOC_ZERO &&
        smo->axis[1].e_hat == MFOC_ZERO) {
        /* Keep the axis filters; reacquire every field of the speed window. */
        const size_t start = offsetof(mfoc_smo_t, previous_angle);
        memset((unsigned char *)smo + start, 0, sizeof(*smo) - start);
        return;
    }
    out->angle = mfoc_angle_atan2(-smo->axis[0].e_hat,
                                  smo->axis[1].e_hat);
    mfoc_angle_t sample = out->angle;
#if defined(MFOC_NUMERIC_FIXED)
    /* Quantize the endpoints once so sub-LSB motion accumulates. */
    sample.wBam32 &= UINT32_C(0xfffe0000);
#endif
    if (smo->has_angle) {
        /* At most 50000 half-turns per window fit the Q15 carrier. */
        smo->angle_sum += mfoc_angle_diff(sample, smo->previous_angle);
        ++smo->speed_count;
        if (smo->speed_count >= smo->c.speed_span) {
            mfoc_scalar_t speed = mfoc_mul_wide(smo->angle_sum,
                                                smo->c.speed_scale);
            if (smo->c.speed_filter_alpha != MFOC_ZERO) {
                speed = mfoc_observer_filter(smo->held_speed, speed,
                                             smo->c.speed_filter_alpha);
            }
            smo->held_speed = speed;
            smo->phase_advance = mfoc_angle_atan2(
                mfoc_mul_wide(smo->held_speed, smo->c.phase_scale), MFOC_ONE);
            smo->angle_sum = MFOC_ZERO;
            smo->speed_count = 0U;
        }
    }
    smo->previous_angle = sample;
    smo->has_angle = true;
    out->angle.wBam32 += smo->phase_advance.wBam32;
    if (smo->held_speed < MFOC_ZERO) {
        out->angle.wBam32 += UINT32_C(0x80000000);
    }
    out->speed = smo->held_speed;
    out->bemf = mfoc_add_sat(mfoc_abs(smo->axis[0].e_hat),
                             mfoc_abs(smo->axis[1].e_hat));
    out->valid = smo->held_speed != MFOC_ZERO && out->bemf >= smo->c.min_bemf;
}
