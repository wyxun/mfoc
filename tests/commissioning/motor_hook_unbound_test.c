/** @file motor_hook_unbound_test.c Default Port cannot start a pulse. */
#include "mfoc_comm_pulse.h"
#include "../motor/motor_port_fake.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    mfoc_motor_t motor = {0};
    const mfoc_pi_params_t pi = {MFOC_HALF, MFOC_SCALAR(.01f),
        -MFOC_HALF, MFOC_HALF, -MFOC_HALF, MFOC_HALF};
    const mfoc_motor_cfg_t cfg = {
        .current_base_milliamp = 3500U, .voltage_base_millivolt = 12000U,
        .electrical_speed_base_hz = MFOC_SCALAR(400.0f),
        .params = {.pole_pairs = 7U, .rs = MFOC_SCALAR(.2f),
            .ld = MFOC_SCALAR(.3f), .lq = MFOC_SCALAR(.3f), .flux = MFOC_SCALAR(.4f)},
        .limits = {.i_max = MFOC_HALF, .speed_max = MFOC_HALF},
        .core = {pi, pi, MFOC_ONE},
        .openloop = {.sample_hz = 20000U, .accel = MFOC_SCALAR(100.0f)},
    };
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);

    mfoc_comm_pulse_t pulse = {0};
    const mfoc_comm_pulse_cfg_t pulse_cfg = {
        .level = {MFOC_SCALAR(.02f)}, .levels = 1U,
        .current_limit = MFOC_SCALAR(.12f), .settled_current = MFOC_SCALAR(.002f),
        .delta_min = MFOC_SCALAR(.003f), .frame_budget = 100U, .cool_frames = 1U,
    };
    assert(mfoc_comm_PulseBegin(&pulse, &pulse_cfg, true) == MFOC_RESULT_OK);
    assert(mfoc_motor_StartCommissioning(&motor, &pulse) != MFOC_RESULT_OK);
    assert(motor.state == MFOC_MOTOR_IDLE && motor.faults == 0U);
    assert(pulse.state == MFOC_COMM_COOL && pulse.gates_closed);
    assert(motor_port_fake.enables == 0U && motor_port_fake.writes == 0U);
    assert(!motor_port_fake.enabled && motor_port_fake.samples == 0U);

    assert(mfoc_motor_Start(&motor) == MFOC_RESULT_OK);
    assert(motor.state == MFOC_MOTOR_RUNNING && motor_port_fake.enabled);
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(motor_port_fake.samples == 1U);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
    assert(motor.state == MFOC_MOTOR_IDLE && !motor_port_fake.enabled);
    assert(motor_port_fake.enables == 1U && motor_port_fake.disables == 1U);
    assert(pulse.state == MFOC_COMM_COOL && pulse.frames_left == pulse_cfg.frame_budget);
    puts("Unbound Motor rejects pulses and retains ordinary control");
    return 0;
}
