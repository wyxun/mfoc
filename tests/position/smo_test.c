/**
 * @file smo_test.c
 * @brief SMO coefficient, boundary-layer and reset regression.
 * @author wyxun
 * @date 2026-10-23
 */
#include "mfoc_smo.h"
#include "mfoc_config.h"
#include "../../position/src/mfoc_observer_math.h"
#include <float.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/** @brief Compare a coefficient on both numeric backends.
 * @param value Encoded scalar. @param expected Physical value.
 * @return None. */
static void near(mfoc_scalar_t value, float expected)
{
    assert(fabsf(mfoc_to_float(value) - expected) < 0.0004f);
}

/** @brief Check coefficients and signed speed against this time base. */
static void exercise_profile(uint32_t sample_hz, float speed_base)
{
    mfoc_motor_params_t model = {
        .pole_pairs = 7U, .rs = MFOC_SCALAR(4.0f * 3.5f / 12.0f),
        .ld = MFOC_SCALAR(0.0012f * 2513.274123f * 3.5f / 12.0f),
        .lq = MFOC_SCALAR(0.0012f * 2513.274123f * 3.5f / 12.0f)};
    mfoc_smo_cfg_t cfg = {
        .sample_hz = sample_hz, .speed_base_hz = mfoc_from_float(speed_base),
        .cutoff_rad_s = 4000U, .h = MFOC_SCALAR(5.0f / 12.0f),
        .boundary = MFOC_SCALAR(0.1f), .i_limit = MFOC_ONE};
    mfoc_smo_t smo = {0};
    assert(mfoc_smo_Init(NULL, &cfg, &model) == MFOC_RESULT_NULL);
    assert(mfoc_smo_Init(&smo, &cfg, &model) == MFOC_RESULT_OK);
    const float fs = (float)sample_hz;
    const float cutoff = 4000.0f;
    const float rs_pu = 4.0f * 3.5f / 12.0f;
    const float ld_pu = 0.0012f * 2513.274123f * 3.5f / 12.0f;
    const float ku = 6.28318530718f * speed_base / fs / ld_pu;
    unsigned span = (sample_hz + 500U) / 1000U;
    if (span == 0U) { span = 1U; }
    near(smo.c.ku, ku);
    near(smo.c.kr, rs_pu * ku);
    near(smo.c.b0, cutoff / (2.0f * fs + cutoff));
    near(smo.c.a1, (cutoff - 2.0f * fs) / (2.0f * fs + cutoff));
    near(smo.c.speed_scale, fs / ((float)span * speed_base));
    assert(smo.c.speed_span == span);
    mfoc_ab_t voltage = {0};
    mfoc_smo_output_t output = {0};
    for (int j = -12; j <= 12; ++j) {
        mfoc_smo_Reset(&smo);
        mfoc_ab_t current = {mfoc_from_float((float)j / 100.0f), 0};
        mfoc_smo_Step(&smo, &current, &voltage, &output);
        float error = -(float)j / 10.0f;
        if (error > 1.0f) { error = 1.0f; }
        if (error < -1.0f) { error = -1.0f; }
        near(smo.axis[0].z_prev, (5.0f / 12.0f) * error);
        assert(mfoc_abs(smo.axis[0].z_prev) <= smo.c.h);
    }
    mfoc_smo_Reset(&smo);
    mfoc_ab_t zero = {0};
    mfoc_smo_Step(&smo, &zero, &zero, &output);
    assert(!output.valid && output.speed == MFOC_ZERO);
    /* Hold the EMF filter to isolate angle wrapping and speed-window units.
     * One sample advances 0.05 PU at any control rate; the last step is the
     * one that completes the observer's speed window. */
    const float step_turns = 0.05f * speed_base / fs;
    for (int direction = -1; direction <= 1; direction += 2) {
        mfoc_smo_Reset(&smo);
        smo.c.b0 = MFOC_ZERO;
        smo.c.a1 = -MFOC_ONE;
        for (unsigned j = 0U; j <= span; ++j) {
            float phase = (0.99f + (float)direction * (float)j * step_turns) *
                          6.28318530718f;
            float lag = atanf((float)direction * 0.05f *
                              speed_base * 6.28318530718f / cutoff);
            smo.axis[0].e_hat = mfoc_from_float(
                -(float)direction * 0.2f * sinf(phase - lag));
            smo.axis[1].e_hat = mfoc_from_float(
                (float)direction * 0.2f * cosf(phase - lag));
            mfoc_smo_Step(&smo, &zero, &zero, &output);
            near(output.speed, j == span ? (float)direction * 0.05f : 0.0f);
            if (j == span) {
                mfoc_angle_t expected = mfoc_angle_from_turns(
                    phase / 6.28318530718f);
                assert(output.valid);
                assert(mfoc_abs(mfoc_angle_diff(output.angle, expected)) <
                    MFOC_SCALAR(0.0005f));
            }
        }
    }
    mfoc_smo_Reset(&smo);
    mfoc_smo_t saved = smo;
    cfg.sample_hz = 0U;
    assert(mfoc_smo_Init(&smo, &cfg, &model) != MFOC_RESULT_OK);
    assert(memcmp(&smo, &saved, sizeof(smo)) == 0);
    cfg.sample_hz = sample_hz;
    model.lq += MFOC_ONE;
    assert(mfoc_smo_Init(&smo, &cfg, &model) != MFOC_RESULT_OK);
}

/* Freeze comparison and averaging at representable endpoints. */
static void inductance_boundary(void)
{
    mfoc_scalar_t ls = MFOC_ZERO;
    const mfoc_scalar_t hi = MFOC_SCALAR(10);
    const mfoc_scalar_t lo = MFOC_SCALAR(9.5f);
    assert(mfoc_observer_inductance(hi, lo, MFOC_ZERO, &ls));
    assert(ls == MFOC_SCALAR(9.75f));
    assert(mfoc_observer_inductance(lo, hi, MFOC_ZERO, &ls));
#if defined(MFOC_NUMERIC_FIXED)
    assert(!mfoc_observer_inductance(lo - 1, hi, MFOC_ZERO, &ls));
    assert(mfoc_observer_inductance(INT32_MAX - 2, INT32_MAX, 0, &ls));
    assert(ls == INT32_MAX - 1);
    const int32_t large = INT32_MAX - 7; /* Divisible by 20. */
    assert(mfoc_observer_inductance(large, large - large / 20, 0, &ls));
    assert(!mfoc_observer_inductance(large, large - large / 20 - 1, 0, &ls));
    assert(mfoc_observer_filter(INT32_MIN, INT32_MAX, MFOC_HALF) == -1);
    assert(mfoc_observer_filter(INT32_MAX, INT32_MIN, MFOC_HALF) == 0);
#else
    assert(!mfoc_observer_inductance(nextafterf(lo, 0), hi, 0, &ls));
    assert(mfoc_observer_inductance(FLT_MAX, FLT_MAX, 0, &ls));
    assert(ls == FLT_MAX);
    assert(!mfoc_observer_inductance(NAN, hi, 0, &ls));
#endif
    assert(!mfoc_observer_inductance(MFOC_ZERO, hi, MFOC_ZERO, &ls));
    assert(!mfoc_observer_inductance(lo, hi, -MFOC_HALF, &ls));
    assert(!mfoc_observer_inductance(lo, hi, MFOC_SCALAR(0.04f), &ls));
}

static void long_window(void)
{
    mfoc_motor_params_t model = {.rs = MFOC_ONE, .ld = MFOC_ONE,
        .lq = MFOC_SCALAR(1.04f)};
    mfoc_smo_cfg_t cfg = {.sample_hz = 20000U, .cutoff_rad_s = 4000U,
        .speed_base_hz = MFOC_SCALAR(100), .h = MFOC_SCALAR(4),
        .i_limit = MFOC_SCALAR(4), .boundary = MFOC_SCALAR(2),
        .min_bemf = MFOC_SCALAR(0.02f), .speed_window_us = 50000U,
        .speed_filter_alpha = MFOC_SCALAR(0.25f)};
    mfoc_smo_t smo = {0};
    mfoc_smo_output_t out;
    const mfoc_ab_t zero = {0};
    const uint32_t rates[] = {20000U, 40000U, 1000000U};
    for (unsigned r = 0U; r < 3U; ++r) {
        cfg.sample_hz = rates[r];
        assert(mfoc_smo_Init(&smo, &cfg, &model) == MFOC_RESULT_OK);
        assert(smo.c.speed_span == rates[r] / 20U);
        /* Hold the EMF filter and rotate the input at 10 Hz to isolate
         * the window and its IIR. A low-amplitude cycle stays invalid. */
        smo.c.b0 = MFOC_ZERO;
        smo.c.a1 = -MFOC_ONE;
        for (uint32_t j = 0U; j <= smo.c.speed_span; ++j) {
            const float phase = 62.831853f * (float)j / (float)rates[r];
            smo.axis[0].e_hat = mfoc_from_float(-0.01f * sinf(phase));
            smo.axis[1].e_hat = mfoc_from_float(0.01f * cosf(phase));
            mfoc_smo_Step(&smo, &zero, &zero, &out);
            assert(!out.valid);
        }
        assert(smo.speed_count == 0U);
        near(out.speed, 0.025f);
    }
    cfg.sample_hz = 20000U;
    cfg.speed_window_us = 4000U;
    assert(mfoc_smo_Init(&smo, &cfg, &model) == MFOC_RESULT_OK);
    uint32_t seed = 19U;
    for (unsigned n = 0U; n < 20000U; ++n) {
        seed = seed * 1664525U + 1013904223U;
        const mfoc_scalar_t ripple = MFOC_SCALAR(0.002f);
        mfoc_ab_t noise = {(seed >> 31) ? ripple : -ripple,
            ((seed >> 30) & 1U) ? ripple : -ripple};
        mfoc_smo_Step(&smo, &noise, &zero, &out);
        assert(!out.valid);
    }
    cfg.speed_window_us = 50001U;
    assert(mfoc_smo_Init(&smo, &cfg, &model) == MFOC_RESULT_INVALID_ARGUMENT);
}

int main(void)
{
    exercise_profile(MFOC_MOTOR_RUN_FREQ_HZ, 400.0f);
    exercise_profile(16000U, 250.0f);
    inductance_boundary();
    long_window();
    puts("SMO coefficients, signed speed window and reset passed");
    return 0;
}
