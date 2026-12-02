/**
 * @file mfoc_hfi.c
 * @brief Two-interval vector holds and second-increment HFI demodulation.
 * @author wyxun
 * @date 2026-10-24
 */
#include "mfoc_hfi.h"
#include "mfoc_trig.h"
#include "mfoc_observer_math.h"
#include <limits.h>
#include <stddef.h>
#include <string.h>

#define MFOC_HFI_SAMPLES(ms) ((uint64_t)MFOC_HFI_SAMPLE_HZ * (ms) / 1000U)

#if MFOC_HFI_ENABLE_POLARITY && MFOC_PWM_PRELOAD_DELAY
#define MFOC_HFI_TAG_POSITIVE (MFOC_HFI_CARRIER_SAMPLES + 1U)
#define MFOC_HFI_TAG_NEGATIVE (MFOC_HFI_CARRIER_SAMPLES + 2U)
#endif

/* Products stay wide until normalization: small HF signals would disappear
 * if each Q30 product were truncated to Q15 before the subtraction. With the
 * documented sample bounds, products and Q15 ratio numerators fit int64_t. */

/* BAM32 increment per speed PU per sample; integer gain on FIXED. */
#define MFOC_HFI_PHASE_GAIN ((mfoc_observer_wide_t)UINT64_C(4294967296) * \
    MFOC_HFI_SPEED_BASE_HZ / MFOC_HFI_SAMPLE_HZ)

_Static_assert(MFOC_HFI_UNLOCK_CYCLES > 0U &&
    MFOC_HFI_UNLOCK_CYCLES <= UINT16_MAX, "HFI unlock limit must fit uint16_t");

static bool _mfoc_hfi_Resolve(mfoc_hfi_tuning_t *c,
    const mfoc_hfi_cfg_t *cfg, bool validate)
{
#define CONFIG(field, fallback) \
    ((cfg != NULL && cfg->field != 0) ? cfg->field : (fallback))
#define PICK(field, fallback, check) \
    c->field = CONFIG(field, fallback); \
    if (validate && !(check)) { return false; }
#define PU(field, fallback, max) \
    PICK(field, fallback, c->field >= MFOC_ZERO && c->field <= MFOC_SCALAR(max))
#if defined(MFOC_NUMERIC_FIXED)
    const int64_t max_speed = (INT64_C(2147483648) * MFOC_Q_SCALE - 1) /
        MFOC_HFI_PHASE_GAIN;
#endif
    PICK(voltage, MFOC_HFI_VOLTAGE,
        c->voltage > MFOC_ZERO && c->voltage <= MFOC_SCALAR(4.0f))
    PU(response_min, MFOC_HFI_RESPONSE_MIN, 16.0f)
    PU(saliency_min, MFOC_HFI_SALIENCY_MIN, 2.0f)
    PICK(saliency_sign, MFOC_HFI_SALIENCY_SIGN,
        c->saliency_sign == 1 || c->saliency_sign == -1)
    PICK(pll_kp, MFOC_HFI_PLL_KP,
        c->pll_kp >= MFOC_ZERO && c->pll_kp < MFOC_SCALAR(4.0f))
    PICK(pll_ki, MFOC_HFI_PLL_KI,
        c->pll_ki >= MFOC_ZERO && mfoc_scalar_is_finite(c->pll_ki))
#if defined(MFOC_NUMERIC_FIXED)
    PICK(speed_max, MFOC_HFI_SPEED_MAX,
        c->speed_max > MFOC_ZERO && c->speed_max <= max_speed)
#else
    PICK(speed_max, MFOC_HFI_SPEED_MAX, c->speed_max > MFOC_ZERO &&
        c->speed_max * MFOC_HFI_PHASE_GAIN < 2147483648.0f)
#endif
    PU(lock_error, MFOC_HFI_LOCK_ERROR, 0.25f)
    PICK(lock_cycles, MFOC_HFI_LOCK_CYCLES, c->lock_cycles != 0U)
    PICK(unlock_limit, MFOC_HFI_UNLOCK_CYCLES, true)
    const uint64_t startup = MFOC_HFI_SAMPLES(CONFIG(startup_ms, MFOC_HFI_STARTUP_MS));
    if (validate && startup >= UINT32_MAX) { return false; }
    c->startup_samples = (uint32_t)startup;
#if MFOC_HFI_ENABLE_POLARITY
    PICK(polarity_voltage, MFOC_HFI_POLARITY_VOLTAGE,
        c->polarity_voltage > MFOC_ZERO && c->polarity_voltage <= MFOC_SCALAR(4.0f))
    PICK(polarity_sign, MFOC_HFI_POLARITY_SIGN,
        c->polarity_sign == 1 || c->polarity_sign == -1)
    PU(polarity_contrast, MFOC_HFI_POLARITY_CONTRAST, 1.0f)
    PICK(polarity_pairs, MFOC_HFI_POLARITY_PAIRS, c->polarity_pairs != 0U)
    PICK(polarity_current_max, MFOC_HFI_POLARITY_CURRENT_MAX,
        c->polarity_current_max > MFOC_ZERO &&
        c->polarity_current_max <= MFOC_SCALAR(1.41421356f))
    /* Two pulse voltage sums must fit one Q15 carrier for |u_axis| <= 4. */
    PICK(polarity_samples, MFOC_HFI_POLARITY_SAMPLES, c->polarity_samples != 0U &&
        c->polarity_samples <= INT32_MAX / (16U * MFOC_Q_SCALE))
    PICK(rest_speed, MFOC_HFI_REST_SPEED,
        c->rest_speed >= MFOC_ZERO && mfoc_scalar_is_finite(c->rest_speed))
    PU(rest_current, MFOC_HFI_REST_CURRENT, 2.0f)
    PU(rest_voltage, MFOC_HFI_REST_VOLTAGE, 8.0f)
    const uint64_t rest = MFOC_HFI_SAMPLES(CONFIG(rest_ms, MFOC_HFI_REST_MS));
    if (validate && rest > UINT32_MAX) { return false; }
    c->rest_samples = (uint32_t)rest;
#endif
#undef PU
#undef PICK
#undef CONFIG
    return true;
}

void mfoc_hfi_Init(mfoc_hfi_t *hfi)
{
    memset(hfi, 0, offsetof(mfoc_hfi_t, tuning));
    (void)_mfoc_hfi_Resolve(&hfi->tuning, NULL, false);
}

void mfoc_hfi_Reset(mfoc_hfi_t *hfi)
{
    /* Support first Step(NULL voltage) on an all-zero legacy instance. */
    if (hfi->tuning.unlock_limit == 0U) { mfoc_hfi_Init(hfi); }
    else { memset(hfi, 0, offsetof(mfoc_hfi_t, tuning)); }
}

mfoc_result_t mfoc_hfi_InitWithConfig(mfoc_hfi_t *hfi,
    const mfoc_hfi_cfg_t *cfg)
{
    if (hfi == NULL) { return MFOC_RESULT_NULL; }
    mfoc_hfi_tuning_t next;
    if (!_mfoc_hfi_Resolve(&next, cfg, true)) { return MFOC_RESULT_OUT_OF_RANGE; }
    hfi->tuning = next;
    mfoc_hfi_Reset(hfi);
    return MFOC_RESULT_OK;
}

/** @brief Extract the d axis modulo pi from two independent excitations.
 * @param hfi Completed carrier cycle. @param axis Estimated axis.
 * @return True when excitation and measured saliency are sufficient.
 * @note Di = Ts * inverse(L) * Du after opposite-pulse differencing.
 * Slow fundamental voltage/back-EMF approximately cancel within each pair.
 * Form Di*adj(Du); its trace and anisotropy share the same positive scale.
 * atan2(Gab+Gba, Gaa-Gbb) = 2*theta for Ld < Lq. */
static bool _mfoc_hfi_Axis(const mfoc_hfi_t *hfi, mfoc_angle_t *axis)
{
    const mfoc_hfi_tuning_t *c = &hfi->tuning;
    const mfoc_ab_t *i = hfi->delta_i;
    const mfoc_ab_t *u = hfi->delta_u;
    mfoc_observer_wide_t det = (mfoc_observer_wide_t)u[0].qAlpha * u[1].qBeta-
        (mfoc_observer_wide_t)u[1].qAlpha * u[0].qBeta;
    mfoc_scalar_t response = mfoc_abs(i[0].qAlpha) + mfoc_abs(i[0].qBeta) +
        mfoc_abs(i[1].qAlpha) + mfoc_abs(i[1].qBeta);
    if (det < (mfoc_observer_wide_t)c->voltage * c->voltage ||
        response < c->response_min) { return false; }
    mfoc_observer_wide_t aa = (mfoc_observer_wide_t)i[0].qAlpha * u[1].qBeta-
        (mfoc_observer_wide_t)i[1].qAlpha * u[0].qBeta;
    mfoc_observer_wide_t bb = (mfoc_observer_wide_t)i[1].qBeta * u[0].qAlpha-
        (mfoc_observer_wide_t)i[0].qBeta * u[1].qAlpha;
    mfoc_observer_wide_t ab = (mfoc_observer_wide_t)i[1].qAlpha * u[0].qAlpha-
        (mfoc_observer_wide_t)i[0].qAlpha * u[1].qAlpha;
    mfoc_observer_wide_t ba = (mfoc_observer_wide_t)i[0].qBeta * u[1].qBeta-
        (mfoc_observer_wide_t)i[1].qBeta * u[0].qBeta;
    mfoc_observer_wide_t x = aa - bb;
    mfoc_observer_wide_t y = ab + ba;
    if (c->saliency_sign < 0) { x = -x; y = -y; }
    const mfoc_observer_wide_t ax = x < 0 ? -x : x;
    const mfoc_observer_wide_t ay = y < 0 ? -y : y;
    const mfoc_observer_wide_t magnitude = ax + ay;
    mfoc_observer_wide_t trace = aa + bb;
    if (aa <= 0 || bb <= 0 || magnitude <= 0 || magnitude > 2 * trace ||
#if defined(MFOC_NUMERIC_FIXED)
        /* trace > 0 and threshold is integral in Q15 counts. */
        magnitude * MFOC_ONE < c->saliency_min * trace) {
#else
        (mfoc_scalar_t)(magnitude * MFOC_ONE / trace) <
        c->saliency_min) {
#endif
        return false;
    }
#if defined(MFOC_NUMERIC_FIXED) && \
    MFOC_TRIG_BACKEND != MFOC_TRIG_BACKEND_EXTERNAL
    /* CORDIC depends on direction and normalizes int32_t inputs itself.
     * Both products fit unchanged in the usual small-signal case. */
    _Static_assert((INT64_C(-1) >> 1) == -1, "HFI requires arithmetic shift");
    uint32_t high = (uint32_t)((ax > ay ? ax : ay) >> 31U);
    if (high != 0U) {
#if defined(__GNUC__) || defined(__clang__)
        unsigned int shift = (unsigned int)(sizeof(unsigned long) * CHAR_BIT) -
            (unsigned int)__builtin_clzl((unsigned long)high);
#else
        unsigned int shift = 1U;
        while (high > 1U) {
            high >>= 1U;
            ++shift;
        }
#endif
        x >>= shift;
        y >>= shift;
    }
    mfoc_scalar_t y_unit = (mfoc_scalar_t)y;
    mfoc_scalar_t x_unit = (mfoc_scalar_t)x;
#else
    /* A target-supplied atan2 retains its normalized Q15 input range. */
    mfoc_scalar_t y_unit = (mfoc_scalar_t)(y * MFOC_ONE / magnitude);
    mfoc_scalar_t x_unit = (mfoc_scalar_t)(x * MFOC_ONE / magnitude);
#endif
    *axis = mfoc_angle_atan2(y_unit, x_unit);
    axis->wBam32 >>= 1U;
    return true;
}

static bool _mfoc_hfi_Locked(const mfoc_hfi_t *hfi)
{
    return hfi->state == MFOC_HFI_TRACK &&
           hfi->lock_count == hfi->tuning.lock_cycles;
}

/** @brief Correct the predictor and reject phase outliers once locked.
 * @param hfi Tracker. @param axis Measured axis modulo pi.
 * @return Whether the phase measurement was accepted.
 * @note Gains apply once per eight samples; error is electrical turns. */
static bool _mfoc_hfi_Track(mfoc_hfi_t *hfi, mfoc_angle_t axis)
{
    const mfoc_hfi_tuning_t *c = &hfi->tuning;
    if (!hfi->has_angle) {
        hfi->angle = axis;
        hfi->has_angle = true;
    }
    mfoc_scalar_t error = mfoc_angle_diff(axis, hfi->angle);
    if (error > MFOC_SCALAR(0.25f)) { error -= MFOC_HALF; }
    if (error < MFOC_SCALAR(-0.25f)) { error += MFOC_HALF; }
    const bool within_lock_error = mfoc_abs(error) <= c->lock_error;
    if (!within_lock_error && _mfoc_hfi_Locked(hfi)) { return false; }
    hfi->angle = mfoc_angle_add_scalar(hfi->angle,
        mfoc_mul_wide(c->pll_kp, error));
#if defined(MFOC_NUMERIC_FIXED)
    hfi->speed_integral += (int64_t)c->pll_ki * error;
    const int64_t limit = (int64_t)c->speed_max * MFOC_Q_SCALE;
    if (hfi->speed_integral > limit) { hfi->speed_integral = limit; }
    if (hfi->speed_integral < -limit) { hfi->speed_integral = -limit; }
    hfi->speed = (mfoc_scalar_t)(hfi->speed_integral / MFOC_Q_SCALE);
#else
    hfi->speed = mfoc_sat(hfi->speed + c->pll_ki * error,
                          -c->speed_max, c->speed_max);
#endif
    if (within_lock_error) {
        if (hfi->lock_count < c->lock_cycles) { ++hfi->lock_count; }
    } else {
        hfi->lock_count = 0U;
    }
    if (hfi->state == MFOC_HFI_ACQUIRE &&
        hfi->lock_count == c->lock_cycles) {
#if MFOC_HFI_ENABLE_POLARITY
        if (mfoc_abs(hfi->speed) >= c->rest_speed) { return true; }
        mfoc_angle_sincos(hfi->angle, &hfi->polarity.axis.qBeta,
                           &hfi->polarity.axis.qAlpha);
        hfi->speed = MFOC_ZERO;
#if defined(MFOC_NUMERIC_FIXED)
        hfi->speed_integral = 0;
#endif
        hfi->lock_count = 0U;
        hfi->state = MFOC_HFI_SETTLE_POSITIVE;
#else
        hfi->state = MFOC_HFI_TRACK;
#endif
    }
    return true;
}

/** @brief Pair current increments with the carrier applied in the interval.
 * @param hfi Demodulator. @param i Present current. @param u Prior voltage.
 * @return None. One matrix extraction per eight intervals. */
static void _mfoc_hfi_Demodulate(mfoc_hfi_t *hfi, const mfoc_ab_t *i,
    const mfoc_ab_t *u)
{
    if ((hfi->carrier & 1U) != 0U) {
        mfoc_ab_t di = {i->qAlpha - hfi->previous_i.qAlpha,
                        i->qBeta - hfi->previous_i.qBeta};
        uint8_t axis = hfi->carrier / 4U;
        if ((hfi->carrier & 2U) == 0U) {
            hfi->delta_i[axis] = di;
            hfi->delta_u[axis] = *u;
        } else {
            hfi->delta_i[axis].qAlpha -= di.qAlpha;
            hfi->delta_i[axis].qBeta -= di.qBeta;
            hfi->delta_u[axis].qAlpha -= u->qAlpha;
            hfi->delta_u[axis].qBeta -= u->qBeta;
        }
    }
    hfi->carrier = (uint8_t)((hfi->carrier + 1U) &
                            (MFOC_HFI_CARRIER_SAMPLES - 1U));
    if (hfi->carrier == 0U) {
        mfoc_angle_t angle = {0U};
        if (_mfoc_hfi_Axis(hfi, &angle) && _mfoc_hfi_Track(hfi, angle)) {
            hfi->unlock_count = 0U;
        } else if (!_mfoc_hfi_Locked(hfi) ||
                   ++hfi->unlock_count >= hfi->tuning.unlock_limit) {
            hfi->lock_count = 0U;
            if (hfi->state == MFOC_HFI_TRACK) {
                hfi->state = MFOC_HFI_FAILED;
            }
        }
    }
}

#if MFOC_HFI_ENABLE_POLARITY
/** @brief Compare voltage-normalized pulse responses and retain agreeing votes.
 * @param hfi Pulse history. @param response Negative-pulse current excursion.
 * @return None; ambiguous/opposing evidence latches failure. */
static void _mfoc_hfi_PolarityCompare(mfoc_hfi_t *hfi,
    mfoc_scalar_t response)
{
    const mfoc_hfi_tuning_t *c = &hfi->tuning;
    mfoc_hfi_polarity_t *p = &hfi->polarity;
    mfoc_observer_wide_t positive = (mfoc_observer_wide_t)p->positive_i * p->u_sum;
    mfoc_observer_wide_t negative = (mfoc_observer_wide_t)response * p->positive_u;
    mfoc_scalar_t contrast = (mfoc_scalar_t)((positive - negative) *
        MFOC_ONE / (positive + negative));
    /* Similar delivered volt-seconds are required: normalization cannot
     * repair a cancelled/clipped pulse or large resistive-waveform changes. */
    mfoc_scalar_t mismatch = (mfoc_scalar_t)(
        (mfoc_observer_wide_t)mfoc_abs(p->positive_u - p->u_sum) *
        MFOC_ONE / (p->positive_u + p->u_sum));
    if (mismatch > MFOC_SCALAR(0.10f) ||
        mfoc_abs(contrast) < c->polarity_contrast) {
        hfi->state = MFOC_HFI_FAILED;
        return;
    }
    int8_t vote = contrast * c->polarity_sign > MFOC_ZERO ? 1 : -1;
    if (p->pairs != 0U && vote != p->vote) {
        hfi->state = MFOC_HFI_FAILED;
        return;
    }
    p->vote = vote;
    ++p->pairs;
    if (p->pairs < c->polarity_pairs) {
        hfi->state = MFOC_HFI_SETTLE_POSITIVE;
    } else {
        if (vote < 0) { hfi->angle.wBam32 += UINT32_C(0x80000000); }
        hfi->state = MFOC_HFI_SETTLE_TRACK;
    }
}

/** @brief Advance nonblocking rest/pulse phases using ISR sample counts.
 * @param hfi Polarity state. @param i Present current. @param u Prior voltage.
 * @return None. The rotor must remain stationary throughout this sequence. */
static void _mfoc_hfi_PolarityStep(mfoc_hfi_t *hfi, const mfoc_ab_t *i,
    const mfoc_ab_t *u)
{
    const mfoc_hfi_tuning_t *c = &hfi->tuning;
    mfoc_hfi_polarity_t *p = &hfi->polarity;
    mfoc_scalar_t id = mfoc_mul_wide(i->qAlpha, p->axis.qAlpha) +
        mfoc_mul_wide(i->qBeta, p->axis.qBeta);
    bool positive = hfi->state == MFOC_HFI_PULSE_POSITIVE;
    bool pulsing = positive || hfi->state == MFOC_HFI_PULSE_NEGATIVE;
    if (!pulsing) {
#if MFOC_PWM_PRELOAD_DELAY
        /* A carrier command can still be in flight on entry to rest. */
        if (hfi->applied_tag != 0U) { return; }
#endif
        if (p->count < hfi->tuning.rest_samples) { ++p->count; }
        if (p->count < hfi->tuning.rest_samples ||
            mfoc_abs(i->qAlpha) + mfoc_abs(i->qBeta) > c->rest_current ||
            mfoc_abs(u->qAlpha) + mfoc_abs(u->qBeta) > c->rest_voltage) {
            return;
        }
        p->count = 0U;
#if !MFOC_PWM_PRELOAD_DELAY
        p->i_start = id;
#endif
        p->u_sum = MFOC_ZERO;
        if (hfi->state == MFOC_HFI_SETTLE_TRACK) {
            hfi->state = MFOC_HFI_TRACK;
#if !MFOC_PWM_PRELOAD_DELAY
            hfi->carrier = 0U;
#endif
        } else {
            hfi->state = hfi->state == MFOC_HFI_SETTLE_POSITIVE ?
                MFOC_HFI_PULSE_POSITIVE : MFOC_HFI_PULSE_NEGATIVE;
        }
        return;
    }
#if MFOC_PWM_PRELOAD_DELAY
    if (hfi->applied_tag != (positive ? MFOC_HFI_TAG_POSITIVE :
                                      MFOC_HFI_TAG_NEGATIVE)) {
        if (hfi->applied_tag == 0U && p->count == 0U) {
            /* At the end of the last neutral interval, just before the pulse. */
            p->i_start = id;
        } else {
            hfi->state = MFOC_HFI_FAILED;
        }
        return;
    }
#endif
    mfoc_scalar_t ud = mfoc_mul_wide(u->qAlpha, p->axis.qAlpha) +
        mfoc_mul_wide(u->qBeta, p->axis.qBeta);
    if (!positive) { ud = -ud; }
    mfoc_observer_wide_t current_sq = (mfoc_observer_wide_t)i->qAlpha * i->qAlpha +
        (mfoc_observer_wide_t)i->qBeta * i->qBeta;
    const mfoc_observer_wide_t current_max = c->polarity_current_max;
    if (ud <= MFOC_ZERO || current_sq > current_max * current_max) {
        hfi->state = MFOC_HFI_FAILED;
        return;
    }
    p->u_sum += ud;
    ++p->count;
    if (p->count < c->polarity_samples) { return; }
    mfoc_scalar_t response = positive ? id - p->i_start : p->i_start - id;
    const mfoc_scalar_t min_voltage = c->polarity_voltage *
        (mfoc_scalar_t)c->polarity_samples / 2;
    if (response <= MFOC_ZERO || response < c->response_min || p->u_sum < min_voltage) {
        hfi->state = MFOC_HFI_FAILED;
        return;
    }
    p->count = 0U;
    if (positive) {
        p->positive_i = response;
        p->positive_u = p->u_sum;
        hfi->state = MFOC_HFI_SETTLE_NEGATIVE;
    } else {
        _mfoc_hfi_PolarityCompare(hfi, response);
    }
}
#endif

/** @brief Produce the next carrier or polarity pulse, zero during rest/failure.
 * @param hfi Current sequence. @return Stationary alpha-beta voltage, V/Vbase. */
static mfoc_ab_t _mfoc_hfi_Injection(mfoc_hfi_t *hfi)
{
    const mfoc_hfi_tuning_t *c = &hfi->tuning;
    mfoc_ab_t u = {0};
#if MFOC_PWM_PRELOAD_DELAY
    hfi->applied_tag = hfi->pending_tag;
    hfi->pending_tag = 0U;
#endif
    if (hfi->state == MFOC_HFI_ACQUIRE || hfi->state == MFOC_HFI_TRACK) {
#if MFOC_PWM_PRELOAD_DELAY
        /* The preceding emission is now applied. Rest drains polarity tags
         * before returning to carrier emission. */
        uint8_t carrier = hfi->applied_tag & (MFOC_HFI_CARRIER_SAMPLES - 1U);
        hfi->pending_tag = (uint8_t)(carrier + 1U);
#else
        uint8_t carrier = hfi->carrier;
#endif
        mfoc_scalar_t amplitude = (carrier & 2U) == 0U ?
            c->voltage : -c->voltage;
        if (carrier < 4U) { u.qAlpha = amplitude; }
        else { u.qBeta = amplitude; }
#if MFOC_HFI_ENABLE_POLARITY
    } else if (hfi->state == MFOC_HFI_PULSE_POSITIVE ||
               hfi->state == MFOC_HFI_PULSE_NEGATIVE) {
#if MFOC_PWM_PRELOAD_DELAY
        /* The last pulse is already preloaded; drain it before comparing. */
        if (hfi->polarity.count == c->polarity_samples - 1U &&
            hfi->applied_tag != 0U) {
            return u;
        }
        hfi->pending_tag = hfi->state == MFOC_HFI_PULSE_POSITIVE ?
            MFOC_HFI_TAG_POSITIVE : MFOC_HFI_TAG_NEGATIVE;
#endif
        mfoc_scalar_t amplitude = hfi->state == MFOC_HFI_PULSE_POSITIVE ?
            c->polarity_voltage : -c->polarity_voltage;
        u.qAlpha = mfoc_mul_wide(amplitude, hfi->polarity.axis.qAlpha);
        u.qBeta = mfoc_mul_wide(amplitude, hfi->polarity.axis.qBeta);
#endif
    } else { /* Rest or failed: only this module's injection is removed. */ }
    return u;
}

/** @brief Consume the preceding interval before issuing the next injection.
 * @param hfi Instance. @param i_ab_k Present current, I/Ibase.
 * @param u_previous Prior-interval voltage, V/Vbase; NULL at startup.
 * @param output Electrical estimates and next injection. @return None. */
void mfoc_hfi_Step(mfoc_hfi_t *hfi, const mfoc_ab_t *i_ab_k,
    const mfoc_ab_t *u_previous, mfoc_hfi_output_t *output)
{
    if (i_ab_k == NULL || u_previous == NULL) {
        mfoc_hfi_Reset(hfi);
        if (i_ab_k == NULL) {
            *output = (mfoc_hfi_output_t){0};
            return;
        }
    }
#if MFOC_PWM_PRELOAD_DELAY
    /* An empty pipeline or a rest interval has no carrier-group result. */
    hfi->carrier = MFOC_HFI_CARRIER_SAMPLES;
#endif
    if (hfi->state != MFOC_HFI_TRACK && hfi->state != MFOC_HFI_FAILED) {
        ++hfi->startup_count;
        if (hfi->startup_count > hfi->tuning.startup_samples) {
            hfi->state = MFOC_HFI_FAILED;
        }
    }
    if (hfi->has_current) {
        if (hfi->state == MFOC_HFI_ACQUIRE || hfi->state == MFOC_HFI_TRACK) {
            /* Integrate in BAM32, not Q15 turns, to retain low-speed motion. */
            int32_t delta = (int32_t)((mfoc_observer_wide_t)hfi->speed *
                MFOC_HFI_PHASE_GAIN / MFOC_ONE);
            hfi->angle.wBam32 += (uint32_t)delta;
#if MFOC_PWM_PRELOAD_DELAY
            if (hfi->applied_tag != 0U) {
                hfi->carrier = (uint8_t)(hfi->applied_tag - 1U);
                _mfoc_hfi_Demodulate(hfi, i_ab_k, u_previous);
            }
#else
            _mfoc_hfi_Demodulate(hfi, i_ab_k, u_previous);
#endif
#if MFOC_HFI_ENABLE_POLARITY
        } else if (hfi->state != MFOC_HFI_FAILED) {
            _mfoc_hfi_PolarityStep(hfi, i_ab_k, u_previous);
#endif
        } else { /* Failure is latched until the next Init. */ }
    }
    hfi->previous_i = *i_ab_k;
    hfi->has_current = true;
    *output = (mfoc_hfi_output_t){
        .angle = hfi->angle, .speed = hfi->speed,
        .u_inject_ab = _mfoc_hfi_Injection(hfi),
        .valid = _mfoc_hfi_Locked(hfi)};
}
