/**
 * @file hfi_preload_test.c
 * @brief Verify HFI response timing and tracking with or without preload.
 */
#include "mfoc_hfi.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

typedef struct {
    mfoc_hfi_t hfi;
    mfoc_hfi_output_t output;
    mfoc_ab_t current;
    mfoc_ab_t ending_voltage;
} plant_t;

static void near(mfoc_scalar_t actual, mfoc_scalar_t expected)
{
    assert(fabsf(mfoc_to_float(actual) - mfoc_to_float(expected)) < 0.0002f);
}

static void sample(plant_t *plant, const mfoc_ab_t *model_voltage)
{
#if MFOC_PWM_PRELOAD_DELAY
    /* After this sample, the next complete interval uses the earlier preload. */
    mfoc_ab_t preload = plant->output.u_inject_ab;
#endif
    mfoc_hfi_Step(&plant->hfi, &plant->current, model_voltage, &plant->output);
#if MFOC_PWM_PRELOAD_DELAY
    plant->ending_voltage = preload;
#else
    plant->ending_voltage = plant->output.u_inject_ab;
#endif
}

static void start(plant_t *plant, const mfoc_hfi_cfg_t *cfg)
{
    *plant = (plant_t){0};
    assert(mfoc_hfi_InitWithConfig(&plant->hfi, cfg) == MFOC_RESULT_OK);
    sample(plant, NULL);
}

#if MFOC_PWM_PRELOAD_DELAY
static void first_carrier(void)
{
    const int alpha[] = {1, 1, -1, -1, 0, 0, 0, 0};
    const int beta[] = {0, 0, 0, 0, 1, 1, -1, -1};
    plant_t plant;
    start(&plant, NULL);
    for (unsigned k = 0U; k < 16U; ++k) {
        unsigned emitted = k % MFOC_HFI_CARRIER_SAMPLES;
        near(plant.output.u_inject_ab.qAlpha,
             alpha[emitted] * MFOC_HFI_VOLTAGE);
        near(plant.output.u_inject_ab.qBeta, beta[emitted] * MFOC_HFI_VOLTAGE);
        if (k == 0U) {
            /* First complete frame follows a neutral interval, before k0 duty. */
            plant.current.qAlpha += MFOC_SCALAR(0.03f);
            sample(&plant, &plant.ending_voltage);
            assert(!plant.hfi.has_angle);
            continue;
        }
        unsigned received = (k - 1U) % MFOC_HFI_CARRIER_SAMPLES;
        mfoc_ab_t voltage = plant.ending_voltage;
        if ((received & 1U) == 0U) {
            /* First half of a hold carries a switching transient. */
            plant.current.qAlpha += MFOC_SCALAR(0.1f);
            plant.current.qBeta -= MFOC_SCALAR(0.05f);
            voltage = (mfoc_ab_t){MFOC_SCALAR(0.2f), MFOC_SCALAR(0.1f)};
        } else {
            plant.current.qAlpha += alpha[received] * MFOC_SCALAR(0.006f);
            plant.current.qBeta += beta[received] * MFOC_SCALAR(0.004f);
        }
        sample(&plant, &voltage);
        if (k < 8U) {
            assert(!plant.hfi.has_angle && plant.hfi.lock_count == 0U);
        }
        if (k == 8U) {
            /* The response to the last phase of the first group arrives at k9. */
            assert(plant.hfi.carrier == 0U && plant.hfi.has_angle);
            assert(plant.hfi.lock_count == 1U && !plant.output.valid);
            near(plant.hfi.delta_i[0].qAlpha, MFOC_SCALAR(0.012f));
            near(plant.hfi.delta_i[0].qBeta, MFOC_ZERO);
            near(plant.hfi.delta_i[1].qAlpha, MFOC_ZERO);
            near(plant.hfi.delta_i[1].qBeta, MFOC_SCALAR(0.008f));
            near(plant.hfi.delta_u[0].qAlpha, 2 * MFOC_HFI_VOLTAGE);
            near(plant.hfi.delta_u[1].qBeta, 2 * MFOC_HFI_VOLTAGE);
        }
    }
}

#endif

static void plant_step(plant_t *plant, float turns, float pulse_gain)
{
    float co = cosf(turns * 6.283185307f);
    float si = sinf(turns * 6.283185307f);
    float ua = mfoc_to_float(plant->ending_voltage.qAlpha);
    float ub = mfoc_to_float(plant->ending_voltage.qBeta);
    float ud = co * ua + si * ub;
    float dq = 0.10f * (-si * ua + co * ub);
    float dd = (fabsf(ud) > 0.08f ? 0.15f + copysignf(pulse_gain, ud) :
                                      0.15f) * ud;
    if (ua == 0.0f && ub == 0.0f) {
        plant->current.qAlpha /= 2;
        plant->current.qBeta /= 2;
    }
    plant->current.qAlpha += mfoc_from_float(co * dd - si * dq);
    plant->current.qBeta += mfoc_from_float(si * dd + co * dq);
    sample(plant, &plant->ending_voltage);
}

static void expect_angle(mfoc_angle_t actual, float turns, bool axis_only)
{
    mfoc_angle_t expected = mfoc_angle_from_turns(turns);
    float error = mfoc_to_float(mfoc_angle_diff(actual, expected));
    if (axis_only && error > 0.25f) { error -= 0.5f; }
    if (axis_only && error < -0.25f) { error += 0.5f; }
    assert(fabsf(error) < 0.003f);
}

static void unlock_sequence(plant_t *plant, float turns, float pulse_gain)
{
    /* Drain neutral preload after polarity and align to a complete good group. */
    do {
        plant_step(plant, turns, pulse_gain);
        assert(plant->output.valid);
    } while (plant->hfi.carrier != 0U);

    const int groups[] = {-1, 1, 0, -1, 1, -1};
    for (unsigned group = 0U; group < sizeof(groups) / sizeof(groups[0]);
         ++group) {
        for (unsigned n = 1U; n <= MFOC_HFI_CARRIER_SAMPLES; ++n) {
            if (groups[group] < 0) {
                sample(plant, &plant->ending_voltage);
            } else {
                plant_step(plant, turns + 0.125f * groups[group], pulse_gain);
            }
            const bool failed = group == 5U && n == MFOC_HFI_CARRIER_SAMPLES;
            assert(plant->output.valid == !failed);
            assert(plant->hfi.state ==
                (failed ? MFOC_HFI_FAILED : MFOC_HFI_TRACK));
        }
    }
    near(plant->output.u_inject_ab.qAlpha, MFOC_ZERO);
    near(plant->output.u_inject_ab.qBeta, MFOC_ZERO);
}

#if MFOC_HFI_ENABLE_POLARITY
static void polarity_lock(float turns, float pulse_gain, uint32_t samples)
{
    const mfoc_hfi_cfg_t cfg = {.polarity_voltage = MFOC_SCALAR(0.11f),
        .polarity_samples = samples, .polarity_pairs = 2U, .rest_ms = 2U};
    plant_t plant;
    start(&plant, &cfg);
    unsigned pulse_length = 0U;
    unsigned pulses = 0U;
    for (unsigned k = 1U; k < 1600U; ++k) {
        float ua = mfoc_to_float(plant.ending_voltage.qAlpha);
        float ub = mfoc_to_float(plant.ending_voltage.qBeta);
        if (ua * ua + ub * ub > 0.0064f) {
            ++pulse_length;
        } else if (pulse_length != 0U) {
            assert(pulse_length == cfg.polarity_samples);
            pulse_length = 0U;
            ++pulses;
        }
        plant_step(&plant, turns, pulse_gain);
        if (plant.output.valid || plant.hfi.state == MFOC_HFI_FAILED) { break; }
    }
    if (pulse_gain == 0.0f) {
        assert(plant.hfi.state == MFOC_HFI_FAILED && !plant.output.valid);
        near(plant.output.u_inject_ab.qAlpha, MFOC_ZERO);
        near(plant.output.u_inject_ab.qBeta, MFOC_ZERO);
    } else {
        assert(plant.hfi.state == MFOC_HFI_TRACK && plant.output.valid);
        assert(pulses == 2U * cfg.polarity_pairs);
        expect_angle(plant.output.angle, turns, false);
        unlock_sequence(&plant, turns, pulse_gain);
    }
}
#else
static void axis_lock(float turns)
{
    plant_t plant;
    start(&plant, NULL);
    const unsigned lock_interval = MFOC_PWM_PRELOAD_DELAY +
        MFOC_HFI_CARRIER_SAMPLES *
        MFOC_HFI_LOCK_CYCLES;
    for (unsigned k = 1U; k <= lock_interval; ++k) {
        plant_step(&plant, turns, 0.0f);
        assert(plant.output.valid == (k == lock_interval));
    }
    expect_angle(plant.output.angle, turns, true);
    assert(plant.hfi.startup_count == lock_interval + 1U);

    unlock_sequence(&plant, turns, 0.0f);

    /* Fresh start after the bridge drops all in-flight commands. */
    plant.ending_voltage = (mfoc_ab_t){0};
    sample(&plant, NULL);
    assert(plant.hfi.startup_count == 1U && !plant.hfi.has_angle);
    for (unsigned k = 1U; k <= lock_interval; ++k) {
        plant_step(&plant, turns, 0.0f);
        assert(plant.output.valid == (k == lock_interval));
    }
}
#endif

int main(void)
{
#if MFOC_PWM_PRELOAD_DELAY
    first_carrier();
#endif
#if MFOC_HFI_ENABLE_POLARITY
    polarity_lock(0.125f, 0.03f, 3U);
    polarity_lock(0.625f, 0.03f, 1U);
    polarity_lock(0.125f, 0.0f, 3U);
#else
    axis_lock(0.125f);
    axis_lock(0.375f);
    axis_lock(0.625f);
#endif
    puts("HFI carrier, response timing and lock passed");
    return 0;
}
