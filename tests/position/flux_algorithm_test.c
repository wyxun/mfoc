/**
 * @file flux_algorithm_test.c
 * @brief Analytic equal-inductance PMSM voltage/current and Flux tracking.
 * @author wyxun
 * @date 2026-10-26
 */
#include "mfoc_flux.h"
#include "mfoc_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const mfoc_flux_cfg_t cfg = {
    .sample_hz = MFOC_MOTOR_RUN_FREQ_HZ, .speed_base_hz = MFOC_SCALAR(400.0f),
    .gain = MFOC_ONE, .pll_kp = MFOC_HALF, .pll_ki = MFOC_SCALAR(100.0f)};
static const mfoc_motor_params_t model = {7U, MFOC_ONE,
    MFOC_ONE, MFOC_ONE, MFOC_HALF, MFOC_ZERO};
static unsigned failures;

/** @brief Generate exact current and total flux at a rotor position.
 * @param turns Electrical turns. @param current Alpha-beta current.
 * @param psi Stator flux. @return None. */
static void sample(double turns, double current[2], double psi[2])
{
    double sine = sin(turns * 6.283185307179586);
    double cosine = cos(turns * 6.283185307179586);
    current[0] = 0.04 * cosine - 0.05 * sine;
    current[1] = 0.04 * sine + 0.05 * cosine;
    psi[0] = current[0] + 0.5 * cosine;
    psi[1] = current[1] + 0.5 * sine;
}

/** @brief Check signed speed and angle with a prior-interval average voltage.
 * @param tuning Instance configuration. @param speed Electrical speed PU.
 * @param ramp Test a speed reversal.
 * @return None. */
static void tracking(mfoc_flux_cfg_t tuning, double speed, bool ramp)
{
    mfoc_flux_t flux = {0};
    /* Synthetic profile: avoid amplifying endpoint-current quadrature error. */
    tuning.gain = MFOC_SCALAR(0.1f);
    assert(mfoc_flux_Init(&flux, &tuning, &model) == MFOC_RESULT_OK);
    double turns = 0.23, old_i[2] = {0}, old_psi[2] = {0};
    double max_angle = 0.0, max_speed = 0.0, sum_angle = 0.0;
    unsigned measured = 0U;
    /* The plant runs for one second at the requested sampling rate. */
    const unsigned n_total = tuning.sample_hz;
    const unsigned n_warm = n_total / 5U;
    const unsigned n_ramp0 = n_total * 3U / 10U;
    const unsigned n_ramp1 = n_total * 7U / 10U;
    const double turns_per_sample = (double)mfoc_to_float(tuning.speed_base_hz)
        / tuning.sample_hz;
    const double dt = 6.283185307179586 * turns_per_sample;
    sample(turns, old_i, old_psi);
    for (unsigned n = 0U; n < n_total; ++n) {
        double command = speed;
        if (ramp && n >= n_ramp0) {
            double ratio = n < n_ramp1 ?
                (double)(n - n_ramp0) / (double)(n_ramp1 - n_ramp0) : 1.0;
            command = speed * (1.0 - 2.0 * ratio);
        }
        turns += command * turns_per_sample;
        double current[2] = {0}, psi[2] = {0};
        sample(turns, current, psi);
        mfoc_ab_t i = {mfoc_from_float((float)current[0]),
            mfoc_from_float((float)current[1])};
        mfoc_ab_t u = {
            mfoc_from_float((float)((psi[0] - old_psi[0]) / dt +
                0.5 * (current[0] + old_i[0]))),
            mfoc_from_float((float)((psi[1] - old_psi[1]) / dt +
                0.5 * (current[1] + old_i[1])))};
        mfoc_flux_output_t out = {0};
        mfoc_flux_Step(&flux, &i, &u, &out);
        assert(out.valid);
        if (n >= n_warm) {
            double error = mfoc_angle_to_turns(out.angle) - turns;
            error -= floor(error + 0.5);
            double speed_error = mfoc_to_float(out.speed) - command;
            if (fabs(error) > max_angle) { max_angle = fabs(error); }
            if (fabs(speed_error) > max_speed) {
                max_speed = fabs(speed_error);
            }
            sum_angle += error;
            ++measured;
        }
        memcpy(old_i, current, sizeof(old_i));
        memcpy(old_psi, psi, sizeof(old_psi));
    }
    printf("Flux fs=%u base=%.1f speed=%+.2f ramp=%u bias=%.3f deg "
        "max=%.3f deg speed_error=%.5f pu\n", n_total,
        mfoc_to_float(tuning.speed_base_hz), speed, (unsigned)ramp,
        sum_angle / measured * 360.0, max_angle * 360.0, max_speed);
    double rotor_error = atan2(mfoc_to_float(flux.psi_s.qBeta) - old_i[1],
        mfoc_to_float(flux.psi_s.qAlpha) - old_i[0]) /
        6.283185307179586 - turns;
    rotor_error -= floor(rotor_error + 0.5);
    printf("  final rotor flux error=%.3f deg\n", rotor_error * 360.0);
    fflush(stdout);
    if (max_angle >= (ramp ? 0.025 : 0.01) ||
        max_speed >= (ramp ? 0.04 : 0.02)) { ++failures; }
}

/** @brief Exercise sub-Q15 volt-seconds and low-flux electrical tracking. */
static void low_flux_tracking(void)
{
    const double sample_hz = 40000.0;
    const double base_hz = 100.0;
    const double dt = 6.283185307179586 * base_hz / sample_hz;
    const double pm_flux = 0.005;
    const mfoc_flux_cfg_t tuning = {
        .sample_hz = (uint32_t)sample_hz, .speed_base_hz = MFOC_SCALAR(100.0f),
        .gain = MFOC_SCALAR(0.1f), .pll_kp = MFOC_HALF,
        .pll_ki = MFOC_SCALAR(100.0f)};
    mfoc_motor_params_t motor = model;
    motor.flux = MFOC_SCALAR(0.005f);
    mfoc_flux_t flux = {0};
    mfoc_flux_output_t out = {0};
    const mfoc_ab_t zero = {0};
    const mfoc_ab_t small_u = {MFOC_SCALAR(0.001f), MFOC_ZERO};

    assert(mfoc_flux_Init(&flux, &tuning, &motor) == MFOC_RESULT_OK);
    for (unsigned n = 0; n < 64U; ++n) {
        mfoc_flux_Step(&flux, &zero, &small_u, &out);
    }
    const double held = mfoc_to_float(flux.psi_s.qAlpha);
    assert(fabs(held - 64.0 * dt * mfoc_to_float(small_u.qAlpha)) < 0.00004);

    for (int direction = -1; direction <= 1; direction += 2) {
        mfoc_flux_Reset(&flux);
        /* Supply the initial stator flux as one known voltage interval. */
        const mfoc_ab_t seed = {mfoc_from_float((float)(pm_flux / dt)),
                                MFOC_ZERO};
        mfoc_flux_Step(&flux, &zero, &seed, &out);
        const double speed = direction * 0.2;
        const double dturns = speed * base_hz / sample_hz;
        double prev_x = pm_flux, prev_y = 0.0;
        double max_angle = 0.0;
        for (unsigned n = 1U; n <= (unsigned)sample_hz; ++n) {
            const double turns = n * dturns;
            const double phase = 6.283185307179586 * turns;
            const double x = pm_flux * cos(phase), y = pm_flux * sin(phase);
            const mfoc_ab_t u = {mfoc_from_float((float)((x - prev_x) / dt)),
                                 mfoc_from_float((float)((y - prev_y) / dt))};
            mfoc_flux_Step(&flux, &zero, &u, &out);
            assert(out.valid);
            if (n > (unsigned)sample_hz / 2U) {
                double error = mfoc_angle_to_turns(out.angle) - turns;
                error -= floor(error + 0.5);
                if (fabs(error) > max_angle) { max_angle = fabs(error); }
            }
            prev_x = x;
            prev_y = y;
        }
        printf("Flux 0.005 PU fs=40000 base=100 speed=%+.2f max=%.3f deg\n",
               speed, max_angle * 360.0);
        fflush(stdout);
        /* Each backend within half a degree of truth implies < 1 degree apart. */
        assert(max_angle * 360.0 < 0.5);
    }
}

/** @brief Correct a 16 PU flux without narrowing its squared magnitude. */
static void high_flux_amplitude(void)
{
    mfoc_flux_cfg_t tuning = cfg;
    tuning.gain = MFOC_SCALAR(0.001f);
    mfoc_motor_params_t motor = model;
    motor.flux = MFOC_SCALAR(16.0f);
    mfoc_flux_t flux = {0};
    mfoc_flux_output_t out = {0};
    const mfoc_ab_t zero = {0};
    assert(mfoc_flux_Init(&flux, &tuning, &motor) == MFOC_RESULT_OK);
#if defined(MFOC_NUMERIC_FIXED)
    assert(flux.fixed.flux_sq == INT64_C(256) * MFOC_Q_SCALE * MFOC_Q_SCALE);
#endif
    flux.psi_s.qAlpha = MFOC_SCALAR(15.9f);
    for (unsigned n = 0U; n < 200U; ++n) {
        mfoc_flux_Step(&flux, &zero, &zero, &out);
        assert(out.valid && out.angle.wBam32 == 0U && out.speed == MFOC_ZERO);
    }
    assert(fabsf(mfoc_to_float(flux.psi_s.qAlpha) - 16.0f) < 0.002f);

#if defined(MFOC_NUMERIC_FIXED)
    /* The two minimum Q15 components square to an unsigned sum of 2^63. */
    mfoc_flux_Reset(&flux);
    flux.psi_s = (mfoc_ab_t){INT32_MIN, INT32_MIN};
    mfoc_flux_Step(&flux, &zero, &zero, &out);
    assert(out.valid && flux.psi_s.qAlpha == INT32_MAX &&
           flux.psi_s.qBeta == INT32_MAX);
#endif
}

#if defined(MFOC_NUMERIC_FIXED)
/** @brief Large coefficients retain the original Q15 range. */
static void large_coefficients(void)
{
    mfoc_flux_cfg_t tuning = cfg;
    tuning.sample_hz = 1000U;
    tuning.speed_base_hz = MFOC_SCALAR(4000.0f);
    tuning.gain = MFOC_SCALAR(8.0f);
    tuning.pll_ki = MFOC_SCALAR(1000.0f);
    mfoc_motor_params_t motor = model;
    motor.rs = MFOC_SCALAR(8.0f);
    motor.flux = MFOC_SCALAR(0.005f);
    mfoc_flux_t flux = {0};
    assert(mfoc_flux_Init(&flux, &tuning, &motor) == MFOC_RESULT_OK);
    assert(flux.fixed.dt == 0 && flux.fixed.rs_dt == 0);
    assert(flux.fixed.gain_dt == 0 && flux.fixed.pll_ki_ts == 0);
    assert(fabsf(mfoc_to_float(flux.c.rs_dt) - 201.0619f) < 0.001f);
    assert(fabsf(mfoc_to_float(flux.c.gain_dt) - 201.0619f) < 0.001f);
    assert(fabsf(mfoc_to_float(flux.c.pll_ki_ts) -
                 1.0f / mfoc_to_float(motor.flux)) < 0.001f);
}
#endif

/** @brief Check amplitude correction and zero-input behavior separately.
 * @return Zero after all assertions pass. */
int main(void)
{
    mfoc_flux_t flux = {0};
    assert(mfoc_flux_Init(&flux, &cfg, &model) == MFOC_RESULT_OK);
    mfoc_ab_t zero = {0};
    mfoc_flux_output_t out = {.valid = true};
    mfoc_flux_Step(&flux, &zero, &zero, &out);
    assert(!out.valid && out.speed == MFOC_ZERO);
    mfoc_flux_t other = flux;
    for (unsigned direction = 0U; direction < 2U; ++direction) {
        mfoc_flux_Reset(&flux);
        flux.psi_s.qAlpha = direction == 0U ? MFOC_HALF / 2 : MFOC_ONE;
        for (unsigned n = 0U; n < 1000U; ++n) {
            mfoc_flux_Step(&flux, &zero, &zero, &out);
        }
        assert(fabsf(mfoc_to_float(flux.psi_s.qAlpha) - 0.5f) < 0.002f);
        assert(out.angle.wBam32 == 0U && out.speed == MFOC_ZERO);
    }
    assert(other.psi_s.qAlpha == MFOC_ZERO && other.pll_i == MFOC_ZERO);
    mfoc_flux_cfg_t alternate = cfg;
    alternate.sample_hz = 16000U;
    alternate.speed_base_hz = MFOC_SCALAR(250.0f);
    for (int sign = -1; sign <= 1; sign += 2) {
        tracking(cfg, sign * 0.05, false);
        tracking(cfg, sign * 0.3, false);
        tracking(cfg, sign * 0.7, false);
        tracking(alternate, sign * 0.3, false);
    }
    tracking(cfg, 0.3, true);
    tracking(alternate, 0.3, true);
    assert(failures == 0U);
    low_flux_tracking();
    high_flux_amplitude();
#if defined(MFOC_NUMERIC_FIXED)
    large_coefficients();
#endif
    puts("Flux amplitude, signed tracking and reversal passed");
    return 0;
}
