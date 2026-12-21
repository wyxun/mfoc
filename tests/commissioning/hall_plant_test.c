/** @file hall_plant_test.c @brief Calibrate and drive a simulated PMSM. */
#include "mfoc_comm_hall.h"
#include "mfoc_core.h"
#include "mfoc_transform.h"
#include "sim_pmsm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

enum { SAMPLE_HZ = 20000, TICKS_PER_FRAME = 128, SPEED_DIVIDER = 20 };

static double electrical_turns(const sim_pmsm_t *plant)
{
    return plant->state.theta * plant->params.pole_pairs / SIM_PMSM_TAU;
}

static mfoc_angle_t ref_angle(double turns)
{
    return (mfoc_angle_t){(uint32_t)((turns - floor(turns)) * 4294967296.0)};
}

static mfoc_tick_t edge_tick(unsigned int frame, double fraction)
{
    return (mfoc_tick_t)frame * TICKS_PER_FRAME +
        (mfoc_tick_t)ceil(fraction * TICKS_PER_FRAME);
}

static void coast_pass(mfoc_comm_hall_t *check, const sim_pmsm_hall_t *layout,
    bool forward, bool drop)
{
    sim_pmsm_t plant = {.params = sim_pmsm_motor_a.params, .open_bridge = true,
        .state = {.theta = 0.073, .omega = forward ? 56.0 : -56.0}};
    mfoc_comm_HallStartPass(check, forward);
    const mfoc_comm_hall_sample_t seed = {
        .raw_code = sim_pmsm_hall_code(layout, electrical_turns(&plant)),
    };
    mfoc_comm_HallObserve(check, &seed);
    unsigned int edges = 0U;
    for (unsigned int frame = 0U; frame < SAMPLE_HZ && edges < 18U; frame++) {
        double before = electrical_turns(&plant);
        sim_pmsm_step(&plant, 0.0, 0.0, 1.0 / SAMPLE_HZ, 4U);
        double after = electrical_turns(&plant), edge;
        uint8_t code;
        if (sim_pmsm_hall_edge(layout, before, after, &edge, &code)) {
            edges++;
            if (drop && edges == 3U) { continue; }
            const mfoc_comm_hall_sample_t sample = {
                .raw_code = code, .tick = edge_tick(frame, (edge - before) / (after - before)),
                .has_elec_ref = true, .elec_ref_bam32 = ref_angle(edge),
            };
            mfoc_comm_HallObserve(check, &sample);
        }
    }
    assert(edges == 18U);
}

static void drive(const sim_pmsm_hall_t *layout,
    const mfoc_comm_hall_report_t *report, uint8_t mask, bool forward)
{
    const sim_pmsm_profile_t *profile = &sim_pmsm_motor_a;
    const double target_hz = forward ? 36.0 : -36.0;
    const mfoc_scalar_t target = mfoc_from_float((float)(target_hz / profile->speed_base_hz));
    sim_pmsm_t plant = {.params = profile->params, .state = {.theta = 0.47}};
    mfoc_hall_cfg_t hall_cfg = {
        .electrical_speed_base_hz = mfoc_from_float((float)profile->speed_base_hz),
        .timeout_ms = 100U,
    };
    for (unsigned int i = 0U; i < 6U; i++) {
        hall_cfg.sectors[i] = report->sectors[i];
        hall_cfg.sectors[i].code ^= report->suggested_xor_mask ^ mask;
    }
    mfoc_hall_t hall;
    assert(mfoc_hall_Init(&hall, &hall_cfg, SAMPLE_HZ * TICKS_PER_FRAME) == MFOC_RESULT_OK);
    const uint8_t initial = sim_pmsm_hall_code(layout, electrical_turns(&plant));
    assert(mfoc_hall_OnEdge(&hall, initial ^ mask, 0U) == MFOC_RESULT_OK);

    const mfoc_pi_params_t current_pi = {
        MFOC_SCALAR(0.35f), MFOC_SCALAR(0.014f),
        -MFOC_HALF, MFOC_HALF, -MFOC_HALF, MFOC_HALF,
    };
    const mfoc_pi_params_t speed_pi = {
        MFOC_SCALAR(2.4f), MFOC_SCALAR(0.025f),
        -MFOC_HALF, MFOC_HALF, -MFOC_HALF, MFOC_HALF,
    };
    const mfoc_core_params_t core_cfg = {current_pi, current_pi, MFOC_ONE};
    mfoc_core_t core;
    mfoc_pi_t speed;
    assert(mfoc_core_Init(&core, &core_cfg) == MFOC_RESULT_OK);
    assert(mfoc_pi_Init(&speed, &speed_pi) == MFOC_RESULT_OK);
    mfoc_core_input_t input = {0};
    mfoc_uvw_t pending = {MFOC_HALF, MFOC_HALF, MFOC_HALF};
    double speed_error = 0.0, angle_error = 0.0;
    unsigned int edges = 0U;
    for (unsigned int frame = 0U; frame < SAMPLE_HZ; frame++) {
        mfoc_scalar_t measured_speed;
        assert(mfoc_hall_Step(&hall, edge_tick(frame, 0.0), &input.angle,
            &measured_speed) == MFOC_RESULT_OK);
        if (frame % SPEED_DIVIDER == 0U) {
            mfoc_pi_Step(&speed, target, measured_speed, &input.ref.qQ);
        }
        double phase[3];
        sim_pmsm_phase_currents(&plant, phase);
        for (unsigned int i = 0U; i < 3U; i++) { phase[i] /= profile->current_base; }
        mfoc_clarke(mfoc_from_float((float)phase[0]), mfoc_from_float((float)phase[1]),
            mfoc_from_float((float)phase[2]), &input.i);
        mfoc_core_output_t out;
        mfoc_core_Step(&core, &input, &out);
        const mfoc_uvw_t *actual = MFOC_PWM_PRELOAD_DELAY ? &pending : &out.duty;
        double u = mfoc_to_float(actual->qU);
        double v = mfoc_to_float(actual->qV);
        double w = mfoc_to_float(actual->qW);
        pending = out.duty;
        const double before = electrical_turns(&plant);
        if (frame >= SAMPLE_HZ * 9U / 10U) {
            double true_speed = plant.state.omega * plant.params.pole_pairs / SIM_PMSM_TAU;
            speed_error = fmax(speed_error, fabs(true_speed - target_hz));
            double error = mfoc_to_float(mfoc_angle_diff(input.angle, ref_angle(before)));
            angle_error = fmax(angle_error, fabs(error));
        }
        sim_pmsm_step(&plant, profile->bus_voltage * (2.0 * u - v - w) / 3.0,
            profile->bus_voltage * (v - w) / sqrt(3.0), 1.0 / SAMPLE_HZ, 4U);
        double after = electrical_turns(&plant), edge;
        uint8_t code;
        if (sim_pmsm_hall_edge(layout, before, after, &edge, &code)) {
            mfoc_tick_t tick = edge_tick(frame, (edge - before) / (after - before));
            assert(mfoc_hall_OnEdge(&hall, code ^ mask, tick) == MFOC_RESULT_OK);
            edges++;
        }
    }
    printf("Hall mask %u at %+.0f Hz: peak speed error %.3f Hz, angle %.3f deg\n",
        mask, target_hz, speed_error, 360.0 * angle_error);
    assert(edges >= 100U);
    assert(speed_error < fabs(target_hz) * 0.02);
    assert(angle_error < 2.0 / 360.0);
}

int main(void)
{
    sim_pmsm_hall_t layout = {
        {0.015, 0.164, 0.338, 0.510, 0.691, 0.828}, {4U, 5U, 1U, 3U, 2U, 6U},
    };
    mfoc_comm_hall_t check;
    mfoc_comm_hall_report_t report;
    mfoc_comm_HallBegin(&check);
    coast_pass(&check, &layout, true, true);
    coast_pass(&check, &layout, false, false);
    mfoc_comm_HallFinish(&check, 2U, &report);
    assert(report.jump_edges == 1U && report.table_verdict == MFOC_COMM_CANDIDATE);

    mfoc_comm_HallBegin(&check);
    coast_pass(&check, &layout, true, false);
    coast_pass(&check, &layout, false, false);
    mfoc_comm_HallFinish(&check, 2U, &report);
    assert(report.table_verdict == MFOC_COMM_VERIFIED);
    drive(&layout, &report, 0U, true);
    drive(&layout, &report, 0U, false);

    /* A second pass with different wiring cannot confirm the first cycle. */
    mfoc_comm_HallBegin(&check);
    coast_pass(&check, &layout, true, false);
    sim_pmsm_hall_t changed = layout;
    changed.codes[4] = 7U; /* Same 1 -> 3 prefix, different successor. */
    coast_pass(&check, &changed, false, false);
    mfoc_comm_HallFinish(&check, 2U, &report);
    assert(report.sequence_verdict == MFOC_COMM_INSUFFICIENT);
    for (unsigned int i = 0U; i < 6U; ++i) {
        assert(report.raw_order[i] == 0U);
    }

    for (unsigned int i = 0U; i < 6U; i++) { layout.codes[i] ^= 3U; }
    mfoc_comm_HallBegin(&check);
    coast_pass(&check, &layout, true, false);
    coast_pass(&check, &layout, false, false);
    mfoc_comm_HallFinish(&check, 2U, &report);
    assert(report.suspected_60deg_hall && report.table_valid);
    assert(report.table_verdict == MFOC_COMM_CANDIDATE);
    assert(report.suggested_xor_mask == 4U && report.alternative_xor_mask == 3U);
    drive(&layout, &report, report.suggested_xor_mask, true);
    drive(&layout, &report, report.alternative_xor_mask, false);
    return 0;
}
