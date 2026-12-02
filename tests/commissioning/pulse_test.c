#include "mfoc_comm_pulse.h"
#include <assert.h>
#include <stddef.h>
#include <stdio.h>

static const mfoc_comm_pulse_cfg_t cfg = {
    .level = {MFOC_SCALAR(.02f), MFOC_SCALAR(.04f), MFOC_SCALAR(.06f)},
    .levels = 3, .current_limit = MFOC_SCALAR(.12f),
    .settled_current = MFOC_SCALAR(.002f), .delta_min = MFOC_SCALAR(.003f),
    .cool_frames = 2, .frame_budget = 300
};

static void trip_at_limit(void)
{
    mfoc_comm_pulse_t pulse = {0};
    mfoc_uvw_t duty = {0}, current = {.qW = -cfg.current_limit};
    assert(mfoc_comm_PulseBegin(&pulse, &cfg, true) == MFOC_RESULT_OK);
    assert(mfoc_comm_PulseStep(&pulse, &current, &duty) == MFOC_COMM_TRIP);
    assert(pulse.reason == MFOC_COMM_OVERCURRENT);
    assert(mfoc_comm_PulseStep(&pulse, &(mfoc_uvw_t){0}, &duty) ==
           MFOC_COMM_TRIP);
    assert(mfoc_comm_PulseFinishLevel(&pulse, true) == MFOC_RESULT_SAFETY);
}

static void failed_sample_and_shutdown(void)
{
    mfoc_comm_pulse_t pulse = {0};
    mfoc_uvw_t duty;
    assert(mfoc_comm_PulseBegin(&pulse, &cfg, false) == MFOC_RESULT_INVALID_STATE);
    assert(mfoc_comm_PulseBegin(&pulse, &cfg, true) == MFOC_RESULT_OK);
    assert(mfoc_comm_PulseStep(&pulse, NULL, &duty) == MFOC_COMM_TRIP);
    assert(pulse.reason == MFOC_COMM_SAMPLE);
    mfoc_comm_PulseAbort(&pulse, MFOC_COMM_PORT_FAULT);
    assert(mfoc_comm_PulseFinishLevel(&pulse, false) == MFOC_RESULT_SAFETY);
    assert(pulse.reason == MFOC_COMM_SAMPLE && !pulse.gates_closed && pulse.stop_failed);
    assert(mfoc_comm_PulseFinishLevel(&pulse, true) == MFOC_RESULT_SAFETY);
    assert(mfoc_comm_PulseBegin(&pulse, &cfg, true) == MFOC_RESULT_INVALID_STATE);
}

static void bounded_cooling(void)
{
    mfoc_comm_pulse_t pulse = {0};
    mfoc_comm_pulse_cfg_t budget = cfg;
    budget.frame_budget = 5;
    mfoc_uvw_t duty, unsettled = {.qV = budget.settled_current + MFOC_SCALAR(.001f)};
    assert(mfoc_comm_PulseBegin(&pulse, &budget, true) == MFOC_RESULT_OK);
    for (unsigned k=0; k<budget.frame_budget; ++k) {
        assert(mfoc_comm_PulseStep(&pulse, &unsettled, &duty) == MFOC_COMM_WRITE);
        assert(duty.qU == MFOC_HALF && duty.qV == MFOC_HALF && duty.qW == MFOC_HALF);
    }
    assert(mfoc_comm_PulseStep(&pulse, &unsettled, &duty) == MFOC_COMM_TRIP);
    assert(pulse.reason == MFOC_COMM_TIMEOUT && pulse.level == 0);
}

static void level_boundary(void)
{
    mfoc_comm_pulse_t pulse = {0};
    mfoc_uvw_t duty, current = {0};
    assert(mfoc_comm_PulseBegin(&pulse, &cfg, true) == MFOC_RESULT_OK);
    while (mfoc_comm_PulseStep(&pulse, &current, &duty) == MFOC_COMM_WRITE) { }
    assert(pulse.state == MFOC_COMM_WAIT_CLOSE && !pulse.gates_closed);
    assert(mfoc_comm_PulseFinishLevel(&pulse, false) == MFOC_RESULT_SAFETY);
    assert(pulse.reason == MFOC_COMM_STOP_FAILED && pulse.level == 0);
    assert(mfoc_comm_PulseBegin(&pulse, &cfg, true) == MFOC_RESULT_INVALID_STATE);
    pulse = (mfoc_comm_pulse_t){0}; /* New simulated stage after board recovery. */
    assert(mfoc_comm_PulseBegin(&pulse, &cfg, true) == MFOC_RESULT_OK);
    mfoc_comm_PulseAbort(&pulse, MFOC_COMM_PORT_FAULT); /* Late write / Break. */
    assert(mfoc_comm_PulseStep(&pulse, &current, &duty) == MFOC_COMM_TRIP);
    assert(pulse.reason == MFOC_COMM_PORT_FAULT);
}

int main(void)
{
    trip_at_limit();
    bounded_cooling();
    failed_sample_and_shutdown();
    level_boundary();
    puts("C-2 pulse safety passed");
    return 0;
}
