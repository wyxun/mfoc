/**
 * @file motor_overcurrent_test.c
 * @brief Test Motor phase-current protection and fault recovery.
 */
#include "motor_port_fake.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static mfoc_motor_cfg_t config(mfoc_scalar_t level, uint16_t samples)
{
    const mfoc_pi_params_t pi = {MFOC_HALF, MFOC_ZERO,
        -MFOC_ONE, MFOC_ONE, -MFOC_ONE, MFOC_ONE};
    return (mfoc_motor_cfg_t){
        .current_base_milliamp = 10000U,
        .voltage_base_millivolt = 12000U,
        .electrical_speed_base_hz = MFOC_SCALAR(400.0f),
        .params = {7U, MFOC_HALF, MFOC_ONE, MFOC_ONE, MFOC_HALF, MFOC_ZERO},
        .limits = {.i_max = MFOC_HALF, .i_fault = level,
            .i_fault_samples = samples},
        .core = {pi, pi, MFOC_ONE},
    };
}

static void start(mfoc_motor_t *motor, mfoc_scalar_t level, uint16_t samples)
{
    const mfoc_motor_cfg_t cfg = config(level, samples);
    motor_port_fake = (motor_port_fake_t){0};
    assert(mfoc_motor_Init(motor, &cfg) == MFOC_RESULT_OK);
    assert(mfoc_motor_Start(motor) == MFOC_RESULT_OK);
}

static void check_disabled(mfoc_scalar_t level)
{
    mfoc_motor_t motor = {0};
    start(&motor, level, 0U);
    motor_port_fake.current = (mfoc_uvw_t){MFOC_ONE, -MFOC_ONE, MFOC_ZERO};
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(motor_port_fake.enabled && motor.faults == 0U);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
}

#if MFOC_MOTOR_SW_OVERCURRENT_ENABLE
static void check_trip(mfoc_motor_t *motor, mfoc_result_t result)
{
    const unsigned writes = motor_port_fake.writes;
    const unsigned stops = motor_port_fake.disables;
    assert(mfoc_motor_Step(motor) == result);
    assert(motor->state == MFOC_MOTOR_FAULT);
    assert(motor->i_fault_count == 0U);
    assert(motor_port_fake.writes == writes);
    assert(motor_port_fake.disables == stops + 1U);
    if (result == MFOC_RESULT_SAFETY) {
        assert(motor->faults == MFOC_MOTOR_FAULT_OVERCURRENT);
        assert(!motor_port_fake.enabled);
    } else {
        assert(motor->faults == (MFOC_MOTOR_FAULT_OVERCURRENT |
                                 MFOC_MOTOR_FAULT_PWM));
        assert(motor_port_fake.enabled);
    }
}

static void rejects_invalid_threshold(void)
{
    mfoc_motor_t motor = {0};
    motor_port_fake = (motor_port_fake_t){0};
    const mfoc_scalar_t invalid[] = {MFOC_SCALAR(0.25f), -MFOC_HALF,
#ifdef MFOC_NUMERIC_FLOAT
        NAN, INFINITY,
#endif
    };
    for (size_t i = 0U; i < sizeof invalid / sizeof invalid[0]; ++i) {
        const mfoc_motor_cfg_t cfg = config(invalid[i], 0U);
        assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OUT_OF_RANGE);
        assert(motor.state == MFOC_MOTOR_UNINITIALIZED);
        assert(motor_port_fake.port_inits == 0U);
    }
}

static void trips_on_either_polarity_of_each_phase(void)
{
    const mfoc_uvw_t currents[] = {
        { MFOC_ONE, MFOC_ZERO, MFOC_ZERO},
        {-MFOC_ONE, MFOC_ZERO, MFOC_ZERO},
        {MFOC_ZERO,  MFOC_ONE, MFOC_ZERO},
        {MFOC_ZERO, -MFOC_ONE, MFOC_ZERO},
        {MFOC_ZERO, MFOC_ZERO,  MFOC_ONE},
        {MFOC_ZERO, MFOC_ZERO, -MFOC_ONE},
    };
    mfoc_motor_t motor = {0};
    for (size_t i = 0U; i < sizeof currents / sizeof currents[0]; ++i) {
        start(&motor, MFOC_HALF, 0U);
        motor_port_fake.current = currents[i];
        check_trip(&motor, MFOC_RESULT_SAFETY);
    }
#ifdef MFOC_NUMERIC_FIXED
    start(&motor, INT32_MAX, 1U);
    motor_port_fake.current = (mfoc_uvw_t){INT32_MIN, 0, 0};
    check_trip(&motor, MFOC_RESULT_SAFETY);
#endif
}

static void counts_consecutive_frames_and_resets_between_runs(void)
{
    const mfoc_uvw_t spike = {MFOC_ONE, -MFOC_ONE, MFOC_ONE};
    mfoc_motor_t motor = {0};
    start(&motor, MFOC_HALF, 3U);
    motor_port_fake.current = spike;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(motor.i_fault_count == 2U);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
    assert(motor.i_fault_count == 0U);
    motor.i_fault_count = 2U;
    assert(mfoc_motor_Start(&motor) == MFOC_RESULT_OK);
    assert(motor.i_fault_count == 0U);
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(mfoc_motor_Trip(&motor, MFOC_MOTOR_FAULT_EXTERNAL) == MFOC_RESULT_OK);
    assert(motor.i_fault_count == 0U);
    motor.i_fault_count = 2U;
    assert(mfoc_motor_ClearFault(&motor) == MFOC_RESULT_OK);
    assert(motor.i_fault_count == 0U);
    assert(mfoc_motor_Start(&motor) == MFOC_RESULT_OK);
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    motor_port_fake.current = (mfoc_uvw_t){MFOC_HALF, -MFOC_HALF, MFOC_ZERO};
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    motor_port_fake.current = spike;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    motor_port_fake.disable = MFOC_RESULT_IO;
    check_trip(&motor, MFOC_RESULT_IO);
    motor_port_fake.disable = MFOC_RESULT_OK;
    assert(mfoc_motor_ClearFault(&motor) == MFOC_RESULT_OK);
    assert(!motor_port_fake.enabled);
}

#if MFOC_IDENTIFICATION_ENABLE
static void identification_keeps_trip_cause(void)
{
    mfoc_motor_t motor = {0};
    const mfoc_motor_cfg_t cfg = config(MFOC_HALF, 0U);
    motor_port_fake = (motor_port_fake_t){0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    motor_port_fake.current.qU = MFOC_ONE;
#if defined(MFOC_PORT_IRQ_DURING_START) && MFOC_PORT_IRQ_DURING_START
    motor_port_fake.step_during_enable = &motor;
    assert(mfoc_motor_StartIdentification(&motor,
        MFOC_IDENTIFICATION_RESISTANCE) == MFOC_RESULT_SAFETY);
    assert(motor_port_fake.step_during_enable_result == MFOC_RESULT_SAFETY);
    assert(motor_port_fake.writes == 1U);
#else
    assert(mfoc_motor_StartIdentification(&motor,
        MFOC_IDENTIFICATION_RESISTANCE) == MFOC_RESULT_OK);
    check_trip(&motor, MFOC_RESULT_SAFETY);
#endif
    assert(motor.state == MFOC_MOTOR_FAULT);
    assert(motor.faults == MFOC_MOTOR_FAULT_OVERCURRENT);
    assert(!motor_port_fake.enabled);
    assert(mfoc_identification_GetStatus(&motor.identification) ==
        MFOC_IDENTIFICATION_ERROR);
    mfoc_identification_stage_t stage = MFOC_IDENTIFICATION_STAGE_NONE;
    assert(mfoc_identification_GetFailReason(&motor.identification, &stage) ==
        MFOC_IDENTIFICATION_FAIL_OVERCURRENT);
    assert(stage == MFOC_IDENTIFICATION_STAGE_ALIGN);

    assert(mfoc_motor_ClearFault(&motor) == MFOC_RESULT_OK);
    motor_port_fake.enable = MFOC_RESULT_IO;
    assert(mfoc_motor_StartIdentification(&motor,
        MFOC_IDENTIFICATION_ELECTRICAL) == MFOC_RESULT_IO);
    assert(mfoc_identification_GetFailReason(&motor.identification, &stage) ==
        MFOC_IDENTIFICATION_FAIL_OVERCURRENT);
    assert(stage == MFOC_IDENTIFICATION_STAGE_ALIGN);
}
#endif
#endif

int main(void)
{
    check_disabled(MFOC_ZERO);
#if MFOC_MOTOR_SW_OVERCURRENT_ENABLE
    rejects_invalid_threshold();
    trips_on_either_polarity_of_each_phase();
    counts_consecutive_frames_and_resets_between_runs();
#if MFOC_IDENTIFICATION_ENABLE
    identification_keeps_trip_cause();
#endif
#else
    check_disabled(MFOC_HALF);
#endif
    puts("Motor software overcurrent tests passed");
    return 0;
}
