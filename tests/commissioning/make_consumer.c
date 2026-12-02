#include "mfoc_config.h"
#include "mfoc_numeric.h"
#include <assert.h>

#if MFOC_COMMISSIONING_ENABLE != EXPECT_COMMISSIONING
#error "Make selection did not reach the C compiler"
#endif

#if MFOC_COMMISSIONING_ENABLE
#include "mfoc_comm_current.h"
#include "mfoc_comm_encoder.h"
#include "mfoc_comm_hall.h"
#include "mfoc_comm_sweep.h"

static void check_commissioning(void)
{
    const mfoc_comm_current_cfg_t current_cfg = {
        .topology = MFOC_COMM_SINGLE_SHUNT, .delta_i_min_pu = MFOC_HALF,
    };
    const mfoc_uvw_t samples[3] = {0};
    mfoc_comm_current_result_t result;
    assert(mfoc_comm_CurrentCheck(&current_cfg, samples, &result) == MFOC_RESULT_OK);
    assert(result.verdict == MFOC_COMM_NOT_APPLICABLE);

    mfoc_comm_encoder_t encoder;
    assert(mfoc_comm_EncoderBegin(&encoder,
        &(mfoc_comm_encoder_cfg_t){.max_gap_ticks = 16U}) == MFOC_RESULT_OK);

    mfoc_comm_hall_t hall;
    mfoc_comm_hall_report_t report;
    mfoc_comm_HallBegin(&hall);
    mfoc_comm_HallFinish(&hall, 0U, &report);
    assert(report.table_verdict == MFOC_COMM_INSUFFICIENT);

    mfoc_comm_pulse_t pulse = {0};
    assert(mfoc_comm_PulseBegin(&pulse, &(mfoc_comm_pulse_cfg_t){0},
        false) == MFOC_RESULT_INVALID_STATE);
    assert(!mfoc_comm_SweepReference(&(mfoc_comm_sweep_t){0}, &(mfoc_angle_t){0}));
}
#endif

int main(void)
{
    volatile float sample = 0.5f;
    assert(mfoc_from_float(sample) == MFOC_HALF);
#if MFOC_COMMISSIONING_ENABLE
    check_commissioning();
#endif
    return 0;
}
