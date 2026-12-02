/** @file smo_phase_test.c
 * @brief Verify Motor handover cadence with long and unequal SMO windows. */
#include "../motor/motor_port_fake.h"
#include <assert.h>
#include <stdio.h>

static void capture(uint16_t divider)
{
    const mfoc_pi_params_t pi = {MFOC_HALF, MFOC_SCALAR(0.01),
        -MFOC_ONE, MFOC_ONE, -MFOC_ONE, MFOC_ONE};
    const mfoc_motor_cfg_t cfg = {
        .current_base_milliamp = 10000U, .voltage_base_millivolt = 12000U,
        .electrical_speed_base_hz = MFOC_SCALAR(400),
        .params = {7U, MFOC_ONE, MFOC_ONE, MFOC_ONE, MFOC_HALF, 0},
        .limits = {.i_max = MFOC_ONE, .speed_max = MFOC_ONE},
        .core = {pi, pi, MFOC_ONE}, .speed = pi, .speed_divider = divider,
        .openloop = {.sample_hz = 20000U, .accel = MFOC_HALF}};
    mfoc_motor_t motor = {0};
    motor_port_fake = (motor_port_fake_t){0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    assert(mfoc_motor_SensorlessStart(&motor, MFOC_HALF,
        MFOC_SCALAR(0.04f)) == MFOC_RESULT_OK);
    /* Inject the capture frame after the angle blend has completed. */
    motor.hold_active = false;
    motor.sensorless_start.state = MFOC_SENSORLESS_START_ACQUIRE;
    motor.sensorless_start.captured = true;
    motor.sensorless_start.remaining = 4000U;
    motor.sensorless_start.stable_ticks = 1U;
    motor_port_fake.feedback.speed = motor.speed_ref;
    motor.feedback.smo.c.speed_span = 1000U;
    const uint16_t phase = divider == 1000U ? 777U : 780U;
    motor.feedback.smo.speed_count = phase;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(motor.mode == MFOC_MOTOR_MODE_SPEED);
    uint16_t due = divider - 1U;
#if MFOC_SMO_STAGGER_SPEED_PI && defined(MFOC_NUMERIC_FIXED)
    if (divider == 1000U) { due = 223U; }
#endif
    assert(motor.speed_count == due);
    unsigned updates = 0U, collisions = 0U;
    for (unsigned n = 0U; n < 2000U; ++n) {
        motor.feedback.smo.speed_count =
            (uint16_t)((phase + 1U + n) % 1000U);
        const bool pi_due = motor.speed_count == 0U;
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
        if (pi_due) {
            ++updates;
            if (!motor.feedback.smo.speed_count) { ++collisions; }
        }
    }
    assert(updates == 2000U / divider);
    assert(collisions == (divider == 1000U ? 0U : 2U));
    printf("span=1000 divider=%u phase=%u PI=%u collisions=%u\n",
        (unsigned)divider, (unsigned)phase, updates, collisions);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
}

int main(void)
{
    capture(1000U);
    capture(20U);
    return 0;
}
