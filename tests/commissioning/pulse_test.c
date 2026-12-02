#include "mfoc_comm_pulse.h"
#include <assert.h>
#include <fenv.h>
#include <float.h>
#include <math.h>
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

/* The foreground receives the captured deltas only after gate closure. */
static mfoc_comm_pulse_t demodulated(mfoc_scalar_t threshold, mfoc_uvw_t neutral,
                                   mfoc_uvw_t positive, mfoc_uvw_t negative)
{
    mfoc_comm_pulse_cfg_t budget = cfg;
    budget.levels = 1;
    budget.delta_min = threshold;
#if defined(MFOC_NUMERIC_FIXED)
    budget.current_limit = INT32_MAX;
#else
    budget.current_limit = FLT_MAX;
#endif
    mfoc_comm_pulse_t pulse = {0};
    assert(mfoc_comm_PulseBegin(&pulse, &budget, true) == MFOC_RESULT_OK);
    pulse.delta[0][0] = neutral;
    pulse.delta[0][1] = positive;
    pulse.delta[0][2] = negative;
    pulse.state = MFOC_COMM_WAIT_CLOSE;
    assert(mfoc_comm_PulseFinishLevel(&pulse, true) == MFOC_RESULT_OK);
    assert(pulse.state == MFOC_COMM_DONE);
    return pulse;
}

static void demodulation_boundaries(void)
{
    const mfoc_uvw_t zero = {0};
    const mfoc_scalar_t limit = MFOC_SCALAR(.125f);
    const mfoc_uvw_t positive = {.qU = limit, .qV = -limit};
    const mfoc_uvw_t negative = {.qU = -limit, .qV = limit};
    mfoc_comm_pulse_t pulse = demodulated(limit, zero, positive, negative);
    assert(pulse.signal == MFOC_COMM_VERIFIED);
    assert(pulse.response[0].qU == limit && pulse.response[0].qV == -limit);
    const mfoc_uvw_t biased = {.qU = limit + limit, .qV = -limit - limit};
    pulse = demodulated(limit, zero, biased, zero);
    assert(pulse.signal == MFOC_COMM_CANDIDATE);
    pulse = demodulated(limit, positive, positive, positive);
    assert(pulse.signal == MFOC_COMM_CANDIDATE);

#if defined(MFOC_NUMERIC_FIXED)
    /* Thresholds precede output rounding, including both half-LSB signs. */
    pulse = demodulated(2, zero, (mfoc_uvw_t){3, -3, 0}, zero);
    assert(pulse.signal == MFOC_COMM_INSUFFICIENT);
    assert(pulse.response[0].qU == 2 && pulse.response[0].qV == -2);

    /* Adjacent large Q15 counts collapse together after conversion to float. */
    const mfoc_scalar_t exact_floor = INT32_C(16777217);
    const mfoc_uvw_t below = {.qU = exact_floor - 1};
    pulse = demodulated(exact_floor, zero, below, (mfoc_uvw_t){-below.qU, 0, 0});
    assert(pulse.signal == MFOC_COMM_INSUFFICIENT);
    pulse = demodulated(exact_floor, zero, below, below);
    assert(pulse.signal == MFOC_COMM_INSUFFICIENT);
    pulse = demodulated(exact_floor, below, below, below);
    assert(pulse.signal == MFOC_COMM_INSUFFICIENT);

    pulse = demodulated(1, zero, (mfoc_uvw_t){INT32_MAX, INT32_MIN, 0},
                       (mfoc_uvw_t){INT32_MIN, INT32_MAX, 0});
    assert(pulse.signal == MFOC_COMM_VERIFIED);
    assert(pulse.response[0].qU == INT32_MAX && pulse.response[0].qV == INT32_MIN);
    const mfoc_uvw_t large = {.qU = INT32_MAX, .qV = INT32_MIN};
    pulse = demodulated(1, zero, large, (mfoc_uvw_t){INT32_MAX - 1, INT32_MIN + 1, 0});
    assert(pulse.signal == MFOC_COMM_CANDIDATE);
    assert(pulse.response[0].qU == 1 && pulse.response[0].qV == -1);
#else
    const mfoc_uvw_t large = {.qU = FLT_MAX, .qV = -FLT_MAX};
    pulse = demodulated(limit, zero, large, (mfoc_uvw_t){-FLT_MAX, FLT_MAX, 0});
    assert(pulse.signal == MFOC_COMM_VERIFIED);
    assert(pulse.response[0].qU == FLT_MAX && pulse.response[0].qV == -FLT_MAX);
    pulse = demodulated(limit, (mfoc_uvw_t){NAN, 0, 0}, positive, negative);
    assert(pulse.signal == MFOC_COMM_CANDIDATE);

    const mfoc_uvw_t high_mean = {.qU = FLT_MAX * .8f, .qV = -FLT_MAX * .8f};
    const mfoc_uvw_t opposite = {.qU = -high_mean.qU, .qV = -high_mean.qV};
    assert(feclearexcept(FE_ALL_EXCEPT) == 0);
    pulse = demodulated(FLT_MAX * .9f, opposite, high_mean, high_mean);
    assert(pulse.signal == MFOC_COMM_CANDIDATE);
    assert(fetestexcept(FE_OVERFLOW) == 0);

    /* Preserve ordinary FLOAT rounding at a half-ULP from the threshold. */
    const mfoc_uvw_t near = {.qU = nextafterf(1.0f, 0.0f)};
    pulse = demodulated(MFOC_ONE, (mfoc_uvw_t){-0x1p-25f, 0, 0}, near, near);
    assert(pulse.signal == MFOC_COMM_CANDIDATE);
#endif
}

int main(void)
{
    trip_at_limit();
    bounded_cooling();
    failed_sample_and_shutdown();
    level_boundary();
    demodulation_boundaries();
    puts("C-2 pulse safety passed");
    return 0;
}
