/** @file observer_model_test.c
 * @brief Exercise nearly salient motor data through the public Motor API. */
#include "../motor/motor_port_fake.h"
#include <assert.h>
#include <string.h>
#include <math.h>

int main(void)
{
    const mfoc_pi_params_t pi = {MFOC_HALF, MFOC_SCALAR(0.01),
        -MFOC_ONE, MFOC_ONE, -MFOC_ONE, MFOC_ONE};
    const mfoc_motor_cfg_t cfg = {
        .current_base_milliamp = 10000U, .voltage_base_millivolt = 12000U,
        .electrical_speed_base_hz = MFOC_SCALAR(400),
        .params = {7U, MFOC_ONE, MFOC_ONE, MFOC_SCALAR(0.96), MFOC_HALF, 0},
        .limits = {.i_max = MFOC_ONE, .speed_max = MFOC_ONE},
        .core = {pi, pi, MFOC_ONE},
        .feedback = {
            .smo = {.sample_hz = 20000U, .cutoff_rad_s = 4000U,
                .h = MFOC_ONE, .boundary = MFOC_HALF, .i_limit = MFOC_ONE},
            .flux = {.sample_hz = 20000U, .gain = MFOC_ONE,
                .pll_kp = MFOC_HALF, .pll_ki = MFOC_SCALAR(100)},
#if MFOC_FEEDBACK_ENABLE_EKF
            .ekf = {.sample_hz = 20000U, .r = {0.01f, 0, 0.01f},
                .min_speed = 0.01f, .p0 = {1, 1, 1, 1},
                .max_angle_var = 1, .max_speed_var = 1},
#endif
        }};
    mfoc_motor_t motor = {0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    mfoc_motor_params_t params = cfg.params;
    params.ld = cfg.params.lq;
    params.lq = cfg.params.ld;
    assert(mfoc_motor_ApplyModel(&motor, &params) == MFOC_RESULT_OK);
    assert(motor.params.ld == params.ld && motor.params.lq == params.lq);
    params.ld = MFOC_SCALAR(0.70);
#if MFOC_FEEDBACK_ENABLE_SMO || MFOC_FEEDBACK_ENABLE_FLUX || MFOC_FEEDBACK_ENABLE_EKF
    unsigned char before[sizeof(motor)];
    memcpy(before, &motor, sizeof(motor));
    assert(mfoc_motor_ApplyModel(&motor, &params) == MFOC_RESULT_INVALID_ARGUMENT);
    assert(memcmp(before, &motor, sizeof(motor)) == 0);
#else
    assert(mfoc_motor_ApplyModel(&motor, &params) == MFOC_RESULT_OK);
    assert(motor.params.ld == params.ld && motor.params.lq == params.lq);
#endif
#if defined(MFOC_NUMERIC_FLOAT)
    mfoc_motor_t snapshot;
    memcpy(&snapshot, &motor, sizeof(motor));
    const float bad_values[] = {NAN, INFINITY, -INFINITY};
    float *fields[] = {&params.rs, &params.ld, &params.lq,
                       &params.flux, &params.inertia};
    for (size_t n = 0; n < sizeof(fields) / sizeof(fields[0]); ++n) {
        for (size_t k = 0; k < sizeof(bad_values) / sizeof(bad_values[0]); ++k) {
            params = motor.params;
            *fields[n] = bad_values[k];
            assert(mfoc_motor_ApplyModel(&motor, &params) == MFOC_RESULT_OUT_OF_RANGE);
            assert(memcmp(&snapshot, &motor, sizeof(motor)) == 0);
        }
    }
#endif
    return 0;
}
