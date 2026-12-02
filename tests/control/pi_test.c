/**
 * @file pi_test.c
 * @brief Generic PI behavior, recovery and numerical boundary checks.
 * @author wyxun
 * @date 2026-10-20
 */
#include "mfoc_pi.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>

/** @brief Exact binary-fraction configuration. @return PI parameters. */
static mfoc_pi_params_t parameters(void)
{
    return (mfoc_pi_params_t){
        .kp = MFOC_HALF,
        .ki_ts = MFOC_SCALAR(0.125f),
        .out_min = MFOC_NEG_ONE,
        .out_max = MFOC_ONE,
        .i_min = MFOC_NEG_ONE,
        .i_max = MFOC_ONE,
    };
}

/** @brief Check ordinary PI and independent instance histories.
 * @return None. */
static void test_response(void)
{
    mfoc_pi_params_t params = parameters();
    mfoc_pi_t pi = {0};
    mfoc_pi_t other = {0};
    mfoc_scalar_t output = MFOC_ZERO;
    assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_OK);
    assert(mfoc_pi_Init(&other, &params) == MFOC_RESULT_OK);
    mfoc_pi_Step(&pi, MFOC_ONE, MFOC_ZERO, &output);
    assert(output == MFOC_SCALAR(0.625f));
    mfoc_pi_Step(&pi, MFOC_ONE, MFOC_ZERO, &output);
    assert(output == MFOC_SCALAR(0.75f));
    mfoc_pi_Step(&other, MFOC_ZERO, MFOC_ZERO, &output);
    assert(output == MFOC_ZERO);
    assert(mfoc_pi_Reset(&pi) == MFOC_RESULT_OK);
    mfoc_pi_Step(&pi, MFOC_ZERO, MFOC_ZERO, &output);
    assert(output == MFOC_ZERO);

    params.kp = MFOC_SCALAR(2.0f);
    params.ki_ts = MFOC_ZERO;
    params.out_min = MFOC_SCALAR(-8.0f);
    params.out_max = MFOC_SCALAR(8.0f);
    assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_OK);
    mfoc_pi_Step(&pi, MFOC_SCALAR(3.0f), MFOC_ONE, &output);
    assert(output == MFOC_SCALAR(4.0f));
}

/** @brief Check both saturation directions and reverse-action gains.
 * @return None. */
static void test_anti_windup(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        mfoc_pi_params_t params = parameters();
        mfoc_pi_t pi = {0};
        mfoc_scalar_t output = MFOC_ZERO;
        mfoc_scalar_t error = mfoc_from_float((float)sign);
        assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_OK);
        for (int i = 0; i < 100; i++) {
            mfoc_pi_Step(&pi, error, MFOC_ZERO, &output);
        }
        assert(output == error);
        assert(pi.ui == mfoc_from_float((float)sign * 0.5f));
        mfoc_pi_Step(&pi, MFOC_ZERO, error, &output);
        assert(output == mfoc_from_float((float)sign * -0.125f));

        params.kp = -MFOC_HALF;
        params.ki_ts = -MFOC_SCALAR(0.125f);
        assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_OK);
        for (int i = 0; i < 100; i++) {
            mfoc_pi_Step(&pi, error, MFOC_ZERO, &output);
        }
        assert(output == -error);
        assert(pi.ui == mfoc_from_float((float)sign * -0.5f));
    }
}

/** @brief Check next-step tracking and constrained integral reset.
 * @return None. */
static void test_tracking(void)
{
    mfoc_pi_params_t params = parameters();
    mfoc_pi_t pi = {0};
    mfoc_scalar_t output = MFOC_ZERO;
    assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_OK);
    assert(mfoc_pi_Track(&pi, MFOC_SCALAR(0.75f), MFOC_ONE, MFOC_ZERO) ==
           MFOC_RESULT_OK);
    mfoc_pi_Step(&pi, MFOC_ONE, MFOC_ZERO, &output);
    assert(output == MFOC_SCALAR(0.75f));
    assert(mfoc_pi_Track(&pi, MFOC_SCALAR(8.0f), MFOC_ZERO, MFOC_ZERO) ==
           MFOC_RESULT_OK);
    mfoc_pi_Step(&pi, MFOC_ZERO, MFOC_ZERO, &output);
    assert(output == MFOC_ONE);

    params.i_min = MFOC_SCALAR(0.25f);
    params.i_max = MFOC_HALF;
    assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_OK);
    assert(pi.ui == MFOC_SCALAR(0.25f));
    assert(mfoc_pi_Track(&pi, MFOC_NEG_ONE, MFOC_ZERO, MFOC_ZERO) ==
           MFOC_RESULT_OK);
    assert(pi.ui == MFOC_SCALAR(0.25f));
}

/** @brief Check a large integration increment may cross a bound once.
 * @return None. */
static void test_crossing(void)
{
    mfoc_pi_params_t params = parameters();
    mfoc_pi_t pi = {0};
    mfoc_scalar_t output = MFOC_ZERO;
    params.kp = MFOC_ZERO;
    params.ki_ts = MFOC_SCALAR(2.0f);
    params.i_min = MFOC_SCALAR(-4.0f);
    params.i_max = MFOC_SCALAR(4.0f);
    assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_OK);
    for (int i = 0; i < 10; i++) {
        mfoc_pi_Step(&pi, MFOC_ONE, MFOC_ZERO, &output);
        assert(pi.ui == MFOC_SCALAR(2.0f));
        assert(output == MFOC_ONE);
    }
    for (int i = 0; i < 3; i++) {
        mfoc_pi_Step(&pi, MFOC_ZERO, MFOC_SCALAR(0.25f), &output);
    }
    assert(output == MFOC_HALF);
}

/** @brief Check rejected inputs preserve history and caller output.
 * @return None. */
static void test_boundaries(void)
{
    mfoc_pi_params_t params = parameters();
    mfoc_pi_t pi = {0};
    assert(mfoc_pi_Init(NULL, &params) == MFOC_RESULT_NULL);
    assert(mfoc_pi_Init(&pi, NULL) == MFOC_RESULT_NULL);
    assert(mfoc_pi_Reset(NULL) == MFOC_RESULT_NULL);
    assert(mfoc_pi_Track(NULL, MFOC_ZERO, MFOC_ZERO, MFOC_ZERO) ==
           MFOC_RESULT_NULL);

    assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_OK);
    params.out_min = params.out_max;
    assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_INVALID_ARGUMENT);
    assert(pi.cfg.out_min == MFOC_NEG_ONE);
    params = parameters();
    params.i_min = MFOC_SCALAR(2.0f);
    assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_INVALID_ARGUMENT);
}

#if defined(MFOC_NUMERIC_FIXED)
/** @brief Check fixed carrier saturation without integer overflow.
 * @return None. */
static void test_fixed_range(void)
{
    mfoc_pi_params_t params = parameters();
    mfoc_pi_t pi = {0};
    mfoc_scalar_t output = MFOC_ZERO;
    params.kp = INT32_MAX;
    assert(mfoc_pi_Init(&pi, &params) == MFOC_RESULT_OK);
    mfoc_pi_Step(&pi, INT32_MAX, INT32_MIN, &output);
    assert(output == MFOC_ONE);
    mfoc_pi_Step(&pi, INT32_MIN, INT32_MAX, &output);
    assert(output == MFOC_NEG_ONE);
}
#endif

/* Exact zero-order-hold RL response. One queued PWM command becomes active
 * one sample after its submission, as on the two preload targets. */
static void current_step(float rs, float inductance)
{
    mfoc_pi_params_t cfg = parameters();
    mfoc_pi_t pi;
    double current = 0.0, peak = 0.0, applied = 0.0;
    const double pole = exp(-2.0 * 3.141592653589793 * 400.0 * rs /
                            (20000.0 * inductance));
    assert(mfoc_pi_SuggestCurrentGains(mfoc_from_float(rs),
        mfoc_from_float(inductance), MFOC_SCALAR(400), 20000U,
        MFOC_SCALAR(400), &cfg.kp, &cfg.ki_ts) == MFOC_RESULT_OK);
    assert(fabs(mfoc_to_float(cfg.kp) - inductance) <= 1.0 / 32768);
    assert(fabs(mfoc_to_float(cfg.ki_ts) - rs * 0.125663706) <= 1.0 / 32768);
    assert(mfoc_pi_Init(&pi, &cfg) == MFOC_RESULT_OK);
    for (unsigned k = 0U; k < 1200U; ++k) {
        mfoc_scalar_t next;
        mfoc_pi_Step(&pi, MFOC_HALF, mfoc_from_float((float)current), &next);
        current = pole * current + (1.0 - pole) * applied / rs;
        applied = mfoc_to_float(next);
        if (current > peak) { peak = current; }
        assert(isfinite(current));
        if (k >= 1000U) { assert(fabs(current - 0.5) < 0.005); }
    }
    printf("RL Rs=%.3f L=%.3f peak=%.6f final=%.6f\n",
           (double)rs, (double)inductance, peak, current);
    assert(peak < 0.55);
}

static void gain_boundaries(void)
{
    mfoc_scalar_t kp = -MFOC_ONE, ki = -MFOC_ONE;
    assert(mfoc_pi_SuggestCurrentGains(MFOC_ONE, MFOC_ONE, MFOC_ONE,
        10U, MFOC_ONE, NULL, &ki) == MFOC_RESULT_NULL);
    assert(mfoc_pi_SuggestCurrentGains(MFOC_ONE, MFOC_ONE, MFOC_ONE,
        10U, MFOC_ONE, &kp, &kp) == MFOC_RESULT_INVALID_ARGUMENT);
    assert(mfoc_pi_SuggestCurrentGains(MFOC_ONE, MFOC_ONE, MFOC_ONE,
        0U, MFOC_ONE, &kp, &ki) == MFOC_RESULT_OUT_OF_RANGE);
    assert(mfoc_pi_SuggestCurrentGains(MFOC_ONE, MFOC_ONE, MFOC_ONE,
        9U, MFOC_ONE, &kp, &ki) == MFOC_RESULT_OUT_OF_RANGE);
#if defined(MFOC_NUMERIC_FIXED)
    assert(mfoc_pi_SuggestCurrentGains(MFOC_ONE, INT32_MAX, 1,
        20000U, MFOC_ONE, &kp, &ki) == MFOC_RESULT_OUT_OF_RANGE);
    assert(mfoc_pi_SuggestCurrentGains(1, MFOC_ONE, MFOC_ONE,
        20000U, MFOC_ONE, &kp, &ki) == MFOC_RESULT_OUT_OF_RANGE);
#else
    assert(mfoc_pi_SuggestCurrentGains(MFOC_ONE, MFOC_ONE, INFINITY,
        10U, MFOC_ONE, &kp, &ki) == MFOC_RESULT_OUT_OF_RANGE);
    assert(mfoc_pi_SuggestCurrentGains(NAN, MFOC_ONE, MFOC_ONE,
        10U, MFOC_ONE, &kp, &ki) == MFOC_RESULT_OUT_OF_RANGE);
#endif
    assert(kp == -MFOC_ONE && ki == -MFOC_ONE);
    assert(mfoc_pi_SuggestCurrentGains(MFOC_ONE, MFOC_ONE, MFOC_ONE,
        10U, MFOC_ONE, &kp, &ki) == MFOC_RESULT_OK);
#if defined(MFOC_NUMERIC_FIXED)
    /* Kp rounds a positive half count up, and rejects a smaller value. */
    assert(mfoc_pi_SuggestCurrentGains(MFOC_ONE, 1, 2, 1U, 1, &kp, &ki) == MFOC_RESULT_OK);
    assert(kp == 1 && ki == 6);
    assert(mfoc_pi_SuggestCurrentGains(MFOC_ONE, 1, 3, 1U, 1, &kp, &ki) == MFOC_RESULT_OUT_OF_RANGE);
    assert(kp == 1 && ki == 6);
    /* Adjacent Q15 bandwidth values straddle half a Ki count. */
    assert(mfoc_pi_SuggestCurrentGains(1, 1, 1, 20000U, 52151891, &kp, &ki) == MFOC_RESULT_OUT_OF_RANGE);
    assert(kp == 1 && ki == 6);
    assert(mfoc_pi_SuggestCurrentGains(1, 1, 1, 20000U, 52151892, &kp, &ki) == MFOC_RESULT_OK);
    assert(kp == 52151892 && ki == 1);
    assert(mfoc_pi_SuggestCurrentGains(INT32_MAX, 1, 1, 655360U, INT32_MAX, &kp, &ki) == MFOC_RESULT_OK);
    assert(kp == INT32_MAX && ki == 1349303769);
    /* Continued-fraction neighbors of 8/pi straddle exact half counts at
     * bandwidth 1024 raw. The last upper neighbor is within 5e-19 of 0.5. */
    const struct { int32_t rs; uint32_t fs; int32_t expected; } close[] = {
        {364912, 143301U, 0}, {364913, 143301U, 0}, {364914, 143301U, 1},
        {27235615, 10695401U, 0}, {340262731, 133620862U, 1},
        {3 * 364913, 143301U, 1}, {3 * 340262731, 133620862U, 2}};
    for (unsigned k = 0; k < sizeof(close) / sizeof(close[0]); ++k) {
        kp = ki = -MFOC_ONE;
        mfoc_result_t rc = mfoc_pi_SuggestCurrentGains(close[k].rs, MFOC_ONE,
            MFOC_ONE, close[k].fs, 1024, &kp, &ki);
        if (close[k].expected == 0) {
            assert(rc == MFOC_RESULT_OUT_OF_RANGE && kp == -MFOC_ONE && ki == -MFOC_ONE);
        } else {
            assert(rc == MFOC_RESULT_OK && kp == 1024 && ki == close[k].expected);
        }
    }
#else
    assert(mfoc_pi_SuggestCurrentGains(FLT_MAX, FLT_MAX / 2, 20.0f, 200U,
        20.0f, &kp, &ki) == MFOC_RESULT_OK);
    assert(kp == FLT_MAX / 2 && fabsf(ki / FLT_MAX - 0.6283185f) < 2e-7f);
    assert(mfoc_pi_SuggestCurrentGains(FLT_MAX, 1.0f, FLT_TRUE_MIN, 1U,
        FLT_TRUE_MIN, &kp, &ki) == MFOC_RESULT_OK);
    assert(kp == 1.0f && ki > 0.0f);
    assert(mfoc_pi_SuggestCurrentGains(1.0f, 1.0f, 1.0f, UINT32_MAX,
        429496736.0f, &kp, &ki) == MFOC_RESULT_OUT_OF_RANGE);
#endif
}

/** @brief Run standalone controller contracts. @return Zero on success. */
int main(void)
{
    test_response();
    test_anti_windup();
    test_tracking();
    test_crossing();
    test_boundaries();
    gain_boundaries();
    current_step(0.02f, 0.05f);
    current_step(0.2f, 0.005f);
#if defined(MFOC_NUMERIC_FIXED)
    test_fixed_range();
#endif
    puts("mfoc PI response, recovery, tracking and boundaries passed");
    return 0;
}
