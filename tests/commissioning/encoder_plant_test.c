#include "mfoc_comm_encoder.h"
#include "mfoc_encoder.h"
#include "sim_pmsm.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

enum { TICK_HZ = 1000U, CPR = 4096U };
static const double sample_dt = 1.0 / TICK_HZ;
static const double field_hz = 0.7;
static const double encoder_offset = 0.381726;

static mfoc_angle_t bam32(double turns)
{
    uint64_t fraction = (uint64_t)((turns - floor(turns)) * 4294967296.0);
    return (mfoc_angle_t){(uint32_t)fraction};
}

static double error_degrees(mfoc_angle_t estimate, mfoc_angle_t truth)
{
    uint32_t difference = estimate.wBam32 - truth.wBam32;
    double turns = (double)difference / 4294967296.0;
    return fabs(remainder(turns, 1.0)) * 360.0;
}

static mfoc_angle_t encoder_angle(const sim_pmsm_t *plant)
{
    uint32_t count = sim_pmsm_encoder_count(plant, CPR, true, encoder_offset);
    return mfoc_encoder_CountToBam32(count, CPR);
}

static void drive(sim_pmsm_t *plant, double field)
{
    /* Constant low-amplitude rotating stator field, independent of rotor truth. */
    const double amplitude = 2.0;
    sim_pmsm_step(plant, amplitude * cos(field), amplitude * sin(field),
                  sample_dt, 4U);
}

static void collect_leg(sim_pmsm_t *plant, mfoc_comm_encoder_t *diagnostic,
                        mfoc_tick_t *tick, bool reverse)
{
    /* Start each leg on the same phase origin. Align and ramp off-record. */
    for (unsigned i = 0U; i < TICK_HZ; ++i) { drive(plant, 0.0); }
    double field = 0.0;
    double step = (reverse ? -1.0 : 1.0) * field_hz * SIM_PMSM_TAU * sample_dt;
    for (unsigned i = 0U; i < TICK_HZ; ++i) {
        field += step * (double)i / TICK_HZ;
        drive(plant, field);
    }
    for (unsigned i = 0U; i < TICK_HZ; ++i) {
        drive(plant, field += step);
    }
    *tick += 3U * TICK_HZ;
    assert(mfoc_comm_EncoderStartSegment(diagnostic, reverse) == MFOC_RESULT_OK);
    /* More than a mechanical turn even for the seven-pole-pair model. */
    for (unsigned i = 0U; i <= 11U * TICK_HZ; ++i) {
        const mfoc_comm_encoder_sample_t sample = {
            .tick = (*tick)++, .mech = encoder_angle(plant),
            .has_elec_ref = true, .elec = bam32(field / SIM_PMSM_TAU),
        };
        assert(mfoc_comm_EncoderFeed(diagnostic, &sample) == MFOC_RESULT_OK);
        drive(plant, field += step);
    }
    plant->open_bridge = true;
    for (unsigned i = 0U; i < TICK_HZ; ++i) {
        sim_pmsm_step(plant, 0.0, 0.0, sample_dt, 4U);
    }
    plant->open_bridge = false;
    *tick += TICK_HZ;
}

int main(void)
{
    sim_pmsm_t plant = {.params = sim_pmsm_motor_b.params,
                        .state.theta = 0.012};
    assert(plant.params.coulomb_friction > 0.0);
    const mfoc_comm_encoder_cfg_t cfg = {
        .max_gap_ticks = 1U,
        .phase_tolerance = bam32(1.0 / 360.0).wBam32,
        .max_hysteresis = bam32(12.0 / 360.0).wBam32,
    };
    mfoc_comm_encoder_t diagnostic;
    assert(mfoc_comm_EncoderBegin(&diagnostic, &cfg) == MFOC_RESULT_OK);
    mfoc_tick_t tick = 0U;
    collect_leg(&plant, &diagnostic, &tick, false);
    collect_leg(&plant, &diagnostic, &tick, true);

    mfoc_comm_encoder_report_t report;
    assert(mfoc_comm_EncoderFinish(&diagnostic, &report) == MFOC_RESULT_OK);
    assert(report.electrical_verdict == MFOC_COMM_VERIFIED);
    assert(report.inverted && report.pole_pairs == plant.params.pole_pairs);
    mfoc_angle_t expected_zero = bam32(-encoder_offset * plant.params.pole_pairs);
    const double zero_error = error_degrees(report.electrical_zero, expected_zero);
    assert(zero_error < 2.0);

    const mfoc_encoder_cfg_t calibrated = {
        .electrical_speed_base_hz = MFOC_SCALAR(150.0f),
        .speed_filter_alpha = MFOC_ONE, .timeout_ms = 20U,
        .inverted = report.inverted, .electrical_zero = report.electrical_zero,
    };
    mfoc_encoder_t encoder;
    assert(mfoc_encoder_Init(&encoder, &calibrated, report.pole_pairs, TICK_HZ) ==
           MFOC_RESULT_OK);
    /* Held-out shaft motion, starting at a different field angle. */
    double max_error = 0.0;
    for (unsigned i = 0U; i < 3U * TICK_HZ; ++i) {
        double field = 0.2 - field_hz * SIM_PMSM_TAU * i * sample_dt;
        drive(&plant, field);
        mfoc_angle_t measured;
        mfoc_scalar_t speed;
        ++tick;
        assert(mfoc_encoder_Update(&encoder, encoder_angle(&plant), tick) ==
               MFOC_RESULT_OK);
        assert(mfoc_encoder_Step(&encoder, tick, &measured, &speed) ==
               MFOC_RESULT_OK);
        mfoc_angle_t physical = bam32(plant.state.theta * plant.params.pole_pairs /
                                     SIM_PMSM_TAU);
        max_error = fmax(max_error, error_degrees(measured, physical));
    }
    assert(max_error < 2.0);
    printf("Encoder zero error %.4f deg, held-out max error %.4f deg electrical\n",
           zero_error, max_error);
    return 0;
}
