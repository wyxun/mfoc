/** @file sweep_motor_test.c @brief Exercise the real Motor lifecycle and ISR. */
#include "mfoc_comm_sweep.h"
#include "../motor/motor_port_fake.h"
#include <assert.h>
#include <stdio.h>

static const mfoc_comm_sweep_cfg_t s_sweep_cfg = {
    .speed = MFOC_SCALAR(0.025f), .id = MFOC_SCALAR(0.04f),
    .timeout_ticks = 10000U,
};

/** Cross the align deadline and settle the commanded ramp using real Steps. */
static void settle_leg(mfoc_comm_sweep_t *s, bool forward)
{
    mfoc_motor_t *motor = s->motor;
    const mfoc_comm_sweep_phase_t phase = s->phase;
    mfoc_angle_t reference = {0};
    assert(motor->hold_active && motor->fixed_id == s->cfg.id);
    assert(!mfoc_comm_SweepReference(s, &reference));
    assert(mfoc_motor_Step(motor) == MFOC_RESULT_OK);
    assert(motor->previous_core_output_valid);
    assert(motor->previous_core_output.u.qD > MFOC_ZERO);
    assert(motor->previous_core_output.u.qQ == MFOC_ZERO);
    assert(mfoc_motor_GetOpenLoopAngle(motor).wBam32 == 0U);

    motor_port_fake.time_ms += motor->hold_ticks - 1U;
    assert(mfoc_comm_SweepPoll(s, motor_port_fake.time_ms, true, false,
        true) == MFOC_RESULT_OK);
    assert(s->phase == phase && motor->hold_active && motor_port_fake.enabled);
    motor_port_fake.time_ms++;
    assert(mfoc_comm_SweepPoll(s, motor_port_fake.time_ms, true, false,
        true) == MFOC_RESULT_OK);
    assert(s->phase == phase && !motor->hold_active);

    assert(mfoc_motor_Step(motor) == MFOC_RESULT_OK);
    assert(!mfoc_comm_SweepReference(s, &reference));
    for (unsigned int i = 0U; i < 100U; i++) {
        assert(mfoc_motor_Step(motor) == MFOC_RESULT_OK);
        if (mfoc_comm_SweepReference(s, &reference)) { break; }
    }
    assert(mfoc_comm_SweepReference(s, &reference));
    assert(reference.wBam32 == mfoc_motor_GetOpenLoopAngle(motor).wBam32);
    assert(mfoc_motor_Step(motor) == MFOC_RESULT_OK);
    mfoc_angle_t next;
    assert(mfoc_comm_SweepReference(s, &next));
    uint32_t travel = forward ? next.wBam32 - reference.wBam32 :
                                reference.wBam32 - next.wBam32;
    assert(travel > 0U && travel <= INT32_MAX);
}

static void init_motor(mfoc_motor_t *motor)
{
    const mfoc_pi_params_t pi = {MFOC_HALF, MFOC_SCALAR(0.01f),
        -MFOC_HALF, MFOC_HALF, -MFOC_HALF, MFOC_HALF};
    const mfoc_motor_cfg_t cfg = {
        .current_base_milliamp = 3500U,
        .voltage_base_millivolt = 12000U,
        .electrical_speed_base_hz = MFOC_SCALAR(400.0f),
        .params = {.pole_pairs = 7U, .rs = MFOC_SCALAR(0.2f),
            .ld = MFOC_SCALAR(0.3f), .lq = MFOC_SCALAR(0.3f),
            .flux = MFOC_SCALAR(0.4f)},
        .limits = {.i_max = MFOC_HALF, .speed_max = MFOC_HALF},
        .core = {pi, pi, MFOC_ONE},
        .openloop = {.sample_hz = 20000U, .accel = MFOC_SCALAR(100.0f)},
    };
    motor_port_fake = (motor_port_fake_t){0};
    assert(mfoc_motor_Init(motor, &cfg) == MFOC_RESULT_OK);
    assert(motor->state == MFOC_MOTOR_IDLE && !motor_port_fake.enabled);
    assert(motor->hold_ticks > 0U);
}

static void bidirectional(void)
{
    mfoc_motor_t motor = {0};
    mfoc_comm_sweep_t sweep = {0};
    init_motor(&motor);
    motor_port_fake.time_ms = UINT64_MAX - 10U;
    assert(mfoc_comm_SweepBegin(&sweep, &motor, &s_sweep_cfg,
        motor_port_fake.time_ms, false) == MFOC_RESULT_SAFETY);
    assert(motor_port_fake.enables == 0U);
    assert(mfoc_comm_SweepBegin(&sweep, &motor, &s_sweep_cfg,
        motor_port_fake.time_ms, true) == MFOC_RESULT_OK);
    settle_leg(&sweep, true);
    motor_port_fake.step_during_disable = &motor;
    const unsigned int writes = motor_port_fake.writes;
    assert(mfoc_comm_SweepPoll(&sweep, motor_port_fake.time_ms, true, false,
        true) == MFOC_RESULT_OK);
    assert(sweep.phase == MFOC_COMM_WAIT_REVERSE && motor.state == MFOC_MOTOR_IDLE);
    assert(motor_port_fake.writes == writes && motor_port_fake.disables == 1U);
    assert(!motor_port_fake.enabled);

    motor_port_fake.time_ms++;
    assert(mfoc_comm_SweepPoll(&sweep, motor_port_fake.time_ms, false, false,
        true) == MFOC_RESULT_OK);
    assert(motor_port_fake.enables == 1U && motor.state == MFOC_MOTOR_IDLE);
    assert(mfoc_comm_SweepPoll(&sweep, motor_port_fake.time_ms, false,
        !motor_port_fake.enabled, true) == MFOC_RESULT_OK);
    assert(sweep.phase == MFOC_COMM_REVERSE && motor_port_fake.enables == 2U);
    settle_leg(&sweep, false);

    /* Seed the last fractional reverse ramp interval, then let Motor Step
     * reach the integer target with one Q16 unit of velocity still remaining. */
    mfoc_openloop_t *loop = &motor.openloop;
    assert(loop->target < 0 && loop->delta == loop->target && loop->delta_frac == 0U);
    const uint16_t start_fraction = (uint16_t)(loop->delta_step_frac + 1U);
    loop->delta = loop->target + loop->delta_step + (start_fraction == 0U);
    loop->delta_frac = start_fraction;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(loop->delta == loop->target && loop->delta_frac == 1U);
    mfoc_angle_t reference = {UINT32_C(0x12345678)};
    assert(!mfoc_comm_SweepReference(&sweep, &reference));
    assert(reference.wBam32 == UINT32_C(0x12345678));
    assert(mfoc_comm_SweepPoll(&sweep, motor_port_fake.time_ms, true, false,
        true) == MFOC_RESULT_OK);
    assert(sweep.phase == MFOC_COMM_REVERSE && loop->delta_frac == 1U);
    assert(motor.state == MFOC_MOTOR_RUNNING && motor_port_fake.enabled);
    assert(motor_port_fake.disables == 1U);

    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(loop->delta == loop->target && loop->delta_frac == 0U);
    assert(mfoc_comm_SweepReference(&sweep, &reference));
    assert(reference.wBam32 == mfoc_motor_GetOpenLoopAngle(&motor).wBam32);
    puts("Reverse sweep waits for the fractional ramp to settle");

    assert(mfoc_comm_SweepPoll(&sweep, motor_port_fake.time_ms, true, false,
        true) == MFOC_RESULT_OK);
    assert(sweep.phase == MFOC_COMM_WAIT_END && motor.state == MFOC_MOTOR_IDLE);
    assert(motor_port_fake.disables == 2U && !motor_port_fake.enabled);
    assert(mfoc_comm_SweepPoll(&sweep, motor_port_fake.time_ms, false, false,
        true) == MFOC_RESULT_OK);
    assert(sweep.phase == MFOC_COMM_WAIT_END);
    assert(mfoc_comm_SweepPoll(&sweep, motor_port_fake.time_ms, false,
        !motor_port_fake.enabled, true) == MFOC_RESULT_OK);
    assert(sweep.phase == MFOC_COMM_SWEEP_DONE && motor.faults == 0U);
}

/* A blocked reverse must discard the first leg as well. The next explicit
 * Begin starts a fresh forward pass, even when the gate later becomes ready. */
static void blocked_leg(bool bReverse)
{
    mfoc_motor_t tMotor = {0};
    mfoc_comm_sweep_t tSweep = {0};
    init_motor(&tMotor);
    motor_port_fake.time_ms = 17U;
    if (bReverse) {
        assert(mfoc_comm_SweepBegin(&tSweep, &tMotor, &s_sweep_cfg,
            motor_port_fake.time_ms, true) == MFOC_RESULT_OK);
        settle_leg(&tSweep, true);
        assert(mfoc_comm_SweepPoll(&tSweep, motor_port_fake.time_ms,
            true, false, true) == MFOC_RESULT_OK);
        assert(tSweep.phase == MFOC_COMM_WAIT_REVERSE);
    }
    const unsigned wEnables = motor_port_fake.enables;
    const unsigned wDisables = motor_port_fake.disables;
    const unsigned wWrites = motor_port_fake.writes;
    motor_port_fake.enable = MFOC_RESULT_START_BLOCKED;
    const mfoc_result_t eResult = bReverse ?
        mfoc_comm_SweepPoll(&tSweep, motor_port_fake.time_ms, false, true, true) :
        mfoc_comm_SweepBegin(&tSweep, &tMotor, &s_sweep_cfg, motor_port_fake.time_ms, true);
    assert(eResult == MFOC_RESULT_START_BLOCKED);
    assert(tMotor.state == MFOC_MOTOR_IDLE && tMotor.faults == 0U);
    assert(!tMotor.hold_active && !tMotor.openloop_active && !motor_port_fake.enabled);
    assert(tSweep.phase == MFOC_COMM_SWEEP_IDLE && tSweep.reason == MFOC_COMM_NO_ABORT);
    assert(tSweep.hold_stamp == 0U && tSweep.target == 0);
    motor_port_fake.enable = MFOC_RESULT_OK;
    motor_port_fake.time_ms++;
    assert(mfoc_comm_SweepPoll(&tSweep, motor_port_fake.time_ms,
        true, true, true) == MFOC_RESULT_INVALID_STATE);
    assert(!mfoc_comm_SweepReference(&tSweep, &(mfoc_angle_t){0}));
    assert(motor_port_fake.enables == wEnables && motor_port_fake.disables == wDisables);
    assert(motor_port_fake.writes == wWrites);
    assert(mfoc_comm_SweepBegin(&tSweep, &tMotor, &s_sweep_cfg,
        motor_port_fake.time_ms, true) == MFOC_RESULT_OK);
    assert(tSweep.phase == MFOC_COMM_FORWARD && tSweep.target > 0);
    assert(tSweep.started == motor_port_fake.time_ms);
    settle_leg(&tSweep, true);
    assert(mfoc_comm_SweepPoll(&tSweep, motor_port_fake.time_ms,
        true, false, true) == MFOC_RESULT_OK);
    motor_port_fake.enable = MFOC_RESULT_IO;
    assert(mfoc_comm_SweepPoll(&tSweep, motor_port_fake.time_ms,
        false, true, true) == MFOC_RESULT_IO);
    assert(tSweep.phase == MFOC_COMM_SWEEP_FAILED && tSweep.reason == MFOC_COMM_PORT_FAULT);
    assert(tSweep.hold_stamp == 0U && tSweep.target == 0);
    assert(tMotor.state == MFOC_MOTOR_FAULT && tMotor.faults == MFOC_MOTOR_FAULT_PWM);
    assert(!motor_port_fake.enabled);
}

static void cancelled_and_sample_fault(void)
{
    mfoc_motor_t motor = {0};
    mfoc_comm_sweep_t sweep = {0};
    init_motor(&motor);
    assert(mfoc_comm_SweepBegin(&sweep, &motor, &s_sweep_cfg, 0U,
        true) == MFOC_RESULT_OK);
    assert(mfoc_comm_SweepPoll(&sweep, 1U, false, false,
        false) == MFOC_RESULT_SAFETY);
    assert(sweep.reason == MFOC_COMM_SAMPLE && sweep.phase == MFOC_COMM_SWEEP_FAILED);
    assert(motor.state == MFOC_MOTOR_IDLE && !motor_port_fake.enabled);

    motor_port_fake.time_ms = 2U;
    assert(mfoc_comm_SweepBegin(&sweep, &motor, &s_sweep_cfg, 2U,
        true) == MFOC_RESULT_OK);
    motor_port_fake.sample = MFOC_RESULT_IO;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_IO);
    assert(mfoc_comm_SweepPoll(&sweep, 3U, false, true,
        true) == MFOC_RESULT_SAFETY);
    assert(sweep.reason == MFOC_COMM_PORT_FAULT && sweep.phase == MFOC_COMM_SWEEP_FAILED);
    assert(motor.state == MFOC_MOTOR_FAULT && !motor_port_fake.enabled);
    assert(motor.faults == MFOC_MOTOR_FAULT_SAMPLE && motor_port_fake.enables == 2U);
}

static void stop_failure(void)
{
    mfoc_motor_t motor = {0};
    mfoc_comm_sweep_t sweep = {0};
    init_motor(&motor);
    assert(mfoc_comm_SweepBegin(&sweep, &motor, &s_sweep_cfg, 0U,
        true) == MFOC_RESULT_OK);
    settle_leg(&sweep, true);
    motor_port_fake.disable = MFOC_RESULT_IO;
    assert(mfoc_comm_SweepPoll(&sweep, motor_port_fake.time_ms, true, false,
        true) == MFOC_RESULT_IO);
    assert(sweep.stop_result == MFOC_RESULT_IO && sweep.reason == MFOC_COMM_STOP_FAILED);
    assert(sweep.phase == MFOC_COMM_SWEEP_FAILED && motor.state == MFOC_MOTOR_FAULT);
    assert(motor.faults == MFOC_MOTOR_FAULT_PWM && motor_port_fake.enabled);
    assert(mfoc_comm_SweepPoll(&sweep, motor_port_fake.time_ms, false, false,
        true) == MFOC_RESULT_INVALID_STATE);
    assert(motor_port_fake.enables == 1U);
    motor_port_fake.disable = MFOC_RESULT_OK;
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
    assert(motor.state == MFOC_MOTOR_FAULT && !motor_port_fake.enabled);
}

int main(void)
{
    bidirectional();
    cancelled_and_sample_fault();
    stop_failure();
    blocked_leg(false);
    blocked_leg(true);
    puts("Commissioning sweep through real Motor passed");
    return 0;
}
