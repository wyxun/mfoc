/**
 * @file virtual_motor.c
 * @brief Simple equal-inductance PMSM and position-feedback Motor example.
 */
#include "mfoc_motor.h"
#include "mfoc_port.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#ifdef NDEBUG
#error "The virtual motor example requires assertions"
#endif

#if MFOC_FEEDBACK_BACKEND != MFOC_FEEDBACK_POSITION
#error "The virtual motor example requires POSITION feedback"
#endif

/* Demonstration plant only: SI units and an ideal inverter. */
static const float resistance = 0.8f;
static const float inductance = 0.001f;
static const float flux = 0.005f;
static const float pole_pairs = 4.0f;
static const float inertia = 0.00001f;
static const float damping = 0.00002f;
static const float bus_voltage = 24.0f;
static const float current_base = 3.0f;
static const float speed_base_hz = 400.0f;
static const float two_pi = 6.28318530718f;

static mfoc_motor_t motor;
static mfoc_uvw_t duty;
static float i_alpha;
static float i_beta;
static float theta;
static float mechanical_speed;
static mfoc_tick_t ticks;
static bool enabled;

mfoc_result_t mfoc_port_init(const mfoc_port_cfg_t *cfg)
{
    (void)cfg;
    return MFOC_RESULT_OK;
}

mfoc_tick_t mfoc_port_tick(void) { return ticks; }
uint32_t mfoc_port_tick_frequency(void) { return MFOC_MOTOR_RUN_FREQ_HZ; }
mfoc_result_t mfoc_port_bus(mfoc_scalar_t *bus)
{
    *bus = MFOC_ONE;
    return MFOC_RESULT_OK;
}

mfoc_result_t mfoc_port_position_run(void) { return MFOC_RESULT_OK; }
mfoc_result_t mfoc_port_position(mfoc_angle_t *angle, mfoc_scalar_t *speed)
{
    *angle = mfoc_angle_from_turns(theta / two_pi);
    *speed = mfoc_from_float(mechanical_speed * pole_pairs /
                             (two_pi * speed_base_hz));
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_port_position_calibrate_zero(mfoc_angle_t held_angle)
{
    theta = mfoc_angle_to_turns(held_angle) * two_pi;
    return MFOC_RESULT_OK;
}

mfoc_result_t mfoc_port_current(mfoc_uvw_t *current)
{
    const float dt = 1.0f / (float)MFOC_MOTOR_RUN_FREQ_HZ;
    const float u = mfoc_to_float(duty.qU);
    const float v = mfoc_to_float(duty.qV);
    const float w = mfoc_to_float(duty.qW);
    const float sin_theta = sinf(theta);
    const float cos_theta = cosf(theta);
    const float electrical_speed = mechanical_speed * pole_pairs;
    const float v_alpha = bus_voltage * (2.0f * u - v - w) / 3.0f;
    const float v_beta = bus_voltage * (v - w) * 0.57735026919f;

    assert(enabled);
    i_alpha += dt * (v_alpha - resistance * i_alpha +
                     electrical_speed * flux * sin_theta) / inductance;
    i_beta += dt * (v_beta - resistance * i_beta -
                    electrical_speed * flux * cos_theta) / inductance;
    const float iq = -sin_theta * i_alpha + cos_theta * i_beta;
    const float torque = 1.5f * pole_pairs * flux * iq;
    mechanical_speed += dt * (torque - damping * mechanical_speed) / inertia;
    theta += dt * mechanical_speed * pole_pairs;
    current->qU = mfoc_from_float(i_alpha / current_base);
    current->qV = mfoc_from_float((-0.5f * i_alpha +
                                   0.86602540378f * i_beta) / current_base);
    current->qW = mfoc_from_float((-0.5f * i_alpha -
                                   0.86602540378f * i_beta) / current_base);
    ++ticks;
    return MFOC_RESULT_OK;
}

mfoc_result_t mfoc_port_pwm(const mfoc_uvw_t *next)
{
    assert(enabled);
    duty = *next;
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_port_pwm_start(const mfoc_uvw_t *initial)
{
    duty = *initial;
    enabled = true;
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_port_pwm_stop(void)
{
    enabled = false;
    return MFOC_RESULT_OK;
}

static void run_direction(float q)
{
    const mfoc_pi_params_t pi = {MFOC_SCALAR(0.15f), MFOC_SCALAR(0.005f),
        MFOC_SCALAR(-0.55f), MFOC_SCALAR(0.55f),
        MFOC_SCALAR(-0.50f), MFOC_SCALAR(0.50f)};
    const mfoc_motor_cfg_t config = {
        .params = {4U, MFOC_ZERO, MFOC_ZERO, MFOC_ZERO, MFOC_ZERO, MFOC_ZERO},
        .current_base_milliamp = 3000U,
        .voltage_base_millivolt = 24000U,
        .electrical_speed_base_hz = MFOC_SCALAR(400.0f),
        .limits = {.i_max = MFOC_HALF, .speed_max = MFOC_ONE},
        .core = {pi, pi, MFOC_ONE},
        .openloop = {.sample_hz = MFOC_MOTOR_RUN_FREQ_HZ, .accel = MFOC_HALF},
    };
    const mfoc_dq_t reference = {MFOC_ZERO, mfoc_from_float(q)};
    motor = (mfoc_motor_t){0};
    i_alpha = 0.0f;
    i_beta = 0.0f;
    theta = 0.0f;
    mechanical_speed = 0.0f;
    ticks = 0U;
    assert(mfoc_motor_Init(&motor, &config) == MFOC_RESULT_OK);
    assert(mfoc_motor_SetCurrent(&motor, &reference) == MFOC_RESULT_OK);
    assert(mfoc_motor_Start(&motor) == MFOC_RESULT_OK);
    for (unsigned i = 0; i < MFOC_MOTOR_RUN_FREQ_HZ / 10U; ++i) {
        assert(mfoc_motor_Run(&motor) == MFOC_RESULT_OK);
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    }
    assert(mechanical_speed * q > 1.0f);
    printf("iq=%.2f PU, mechanical speed=%.2f rad/s\n", q, mechanical_speed);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
    assert(!enabled);
}

int main(void)
{
    run_direction(0.1f);
    run_direction(-0.1f);
    puts("Virtual motor closed loop passed");
    return 0;
}
