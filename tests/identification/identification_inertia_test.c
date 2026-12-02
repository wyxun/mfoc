/**
 * @file identification_inertia_test.c
 * @brief Independent matched-speed torque and drag fitting replay.
 * @author Codex
 * @date 2026-11-19
 */
#include "mfoc_identification_internal.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
#if defined(MFOC_TEST_IDENT_BAD_PROFILE)
    mfoc_identification_t id = {0};
    const mfoc_motor_params_t profile_model = {.rs = MFOC_HALF, .ld = MFOC_HALF,
        .lq = MFOC_HALF, .flux = MFOC_HALF};
    assert(mfoc_identification_Start(&id, &profile_model,
        MFOC_IDENTIFICATION_INERTIA, MFOC_ONE) == MFOC_RESULT_OUT_OF_RANGE);
    if (MFOC_TEST_IDENT_BAD_PROFILE == 2) {
        assert(mfoc_identification_Start(&id, &profile_model,
            MFOC_IDENTIFICATION_ELECTRICAL, MFOC_ONE) == MFOC_RESULT_OK);
    }
    return 0;
#endif
    mfoc_identification_rotation_t run = {.current_max = MFOC_SCALAR(0.12f),
        .speed_max = MFOC_IDENTIFICATION_SPEED_CAP_PU};
    const float dt = mfoc_to_float(MFOC_ROTATION_BLOCK_DT);
    const float inertia = 23.0f, drag = 0.0008f;
    float speed = 0.58f * mfoc_to_float(run.speed_max);
    float previous_torque = 0.0f;
    mfoc_scalar_t result = MFOC_ONE;
    assert(mfoc_identification_inertia_Finish(&run.inertia, &result) ==
        MFOC_FSM_FAILED && result == MFOC_ONE);
    mfoc_fsm_rt_t status = MFOC_FSM_ONGOING;
    for (unsigned k = 0; k < 400U && status == MFOC_FSM_ONGOING; ++k) {
        float torque = 0.7f * mfoc_to_float(run.i_ref.qQ);
        speed += (previous_torque - drag) * dt / inertia;
        status = mfoc_identification_inertia_Block(&run, mfoc_from_float(speed),
            mfoc_from_float(torque));
        previous_torque = torque;
    }
    assert(status == MFOC_FSM_COMPLETE);
    assert(mfoc_identification_inertia_Finish(&run.inertia, &result) ==
        MFOC_FSM_COMPLETE);
    assert(fabsf(mfoc_to_float(result) - inertia) < inertia * 0.015f);
#if defined(MFOC_NUMERIC_FLOAT)
    run.inertia.sum_torque[0] = NAN;
    result = MFOC_ONE;
    assert(mfoc_identification_inertia_Finish(&run.inertia, &result) ==
        MFOC_FSM_FAILED && result == MFOC_ONE);
    const mfoc_ab_t current = {0}, voltage = {.qAlpha = NAN};
    const mfoc_motor_params_t model = {.rs = MFOC_HALF, .lq = MFOC_HALF};
    run.observer.baseline = true;
    assert(mfoc_identification_rotation_Sample(&run, MFOC_ROTATION_FLUX,
        &model, &current, &voltage) == MFOC_IDENTIFICATION_FAIL_UNOBSERVABLE);
#endif
    puts("Matched-speed impulse fit passed");
    return 0;
}
