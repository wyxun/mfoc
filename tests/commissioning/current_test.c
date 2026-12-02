#include "mfoc_comm_current.h"
#include "mfoc_numeric.h"

#include <assert.h>
#include <stddef.h>

#define PU(x) MFOC_SCALAR(x##f)

static const mfoc_uvw_t normal[3] = {
    {PU(0.2), PU(-0.1), PU(-0.1)},
    {PU(-0.1), PU(0.2), PU(-0.1)},
    {PU(-0.1), PU(-0.1), PU(0.2)},
};

static mfoc_comm_current_cfg_t three_shunt(void)
{
    return (mfoc_comm_current_cfg_t){
        .topology = MFOC_COMM_THREE_SHUNT,
        .delta_i_min_pu = PU(0.01),
        .pwm_phase_labels_verified = true,
    };
}

static void check_mapping(void)
{
    mfoc_comm_current_cfg_t cfg = three_shunt();
    mfoc_comm_current_result_t report;
    assert(mfoc_comm_CurrentCheck(&cfg, normal, &report) == MFOC_RESULT_OK);
    assert(report.verdict == MFOC_COMM_VERIFIED);
    for (unsigned phase = 0; phase < 3; ++phase) {
        assert(report.channel_map[phase] == (int8_t)phase);
        assert(report.sign[phase] == 1);
    }

    mfoc_uvw_t swapped[3];
    for (unsigned row = 0; row < 3; ++row) {
        swapped[row] = (mfoc_uvw_t){
            -normal[row].qU, normal[row].qW, normal[row].qV,
        };
    }
    assert(mfoc_comm_CurrentCheck(&cfg, swapped, &report) == MFOC_RESULT_OK);
    assert(report.verdict == MFOC_COMM_VERIFIED);
    assert(report.channel_map[0] == 0 && report.sign[0] == -1);
    assert(report.channel_map[1] == 2 && report.sign[1] == 1);
    assert(report.channel_map[2] == 1 && report.sign[2] == 1);
    assert(report.open_phase_mask == 0U);

    cfg.pwm_phase_labels_verified = false;
    assert(mfoc_comm_CurrentCheck(&cfg, swapped, &report) == MFOC_RESULT_OK);
    assert(report.verdict == MFOC_COMM_CANDIDATE);
    assert(report.ambiguity & MFOC_COMM_CURRENT_UNVERIFIED_PWM);
}

static void check_open_vs_sensor(void)
{
    mfoc_comm_current_cfg_t cfg = three_shunt();
    mfoc_comm_current_result_t report;
    const mfoc_uvw_t disconnected[3] = {
        {PU(0.15), PU(-0.15), 0},
        {PU(-0.15), PU(0.15), 0},
        {0, 0, 0},
    };
    assert(mfoc_comm_CurrentCheck(&cfg, disconnected, &report) == MFOC_RESULT_OK);
    assert(report.verdict == MFOC_COMM_CANDIDATE);
    assert(report.open_phase_mask == 0U);
    assert(report.ambiguity & MFOC_COMM_CURRENT_NO_RESPONSE);
    cfg.current_channels_verified = true;
    assert(mfoc_comm_CurrentCheck(&cfg, disconnected, &report) == MFOC_RESULT_OK);
    assert(report.open_phase_mask == 4U);
    assert(report.verdict == MFOC_COMM_CANDIDATE);
    assert(report.channel_map[0] == -1 && report.channel_map[1] == -1);

    const mfoc_uvw_t dead_adc[3] = {
        {PU(0.2), PU(-0.1), 0},
        {PU(-0.1), PU(0.2), 0},
        {PU(-0.1), PU(-0.1), 0},
    };
    assert(mfoc_comm_CurrentCheck(&cfg, dead_adc, &report) == MFOC_RESULT_OK);
    assert(report.open_phase_mask == 0U);
    assert(report.verdict == MFOC_COMM_CANDIDATE);
    assert(report.channel_map[0] == 0 && report.channel_map[1] == 1);
}

static void check_topology_and_conflicts(void)
{
    mfoc_comm_current_cfg_t cfg = three_shunt();
    mfoc_comm_current_result_t report;
    for (unsigned columns = 3; columns <= 6; ++columns) {
        if (columns == 4) { continue; }
        cfg.topology = (mfoc_comm_current_topology_t)columns;
        assert(mfoc_comm_CurrentCheck(&cfg, normal, &report) == MFOC_RESULT_OK);
        assert(report.independent_channel_mask == columns);
        assert(report.verdict == MFOC_COMM_CANDIDATE);
        assert(report.ambiguity & MFOC_COMM_CURRENT_RECONSTRUCTED);
        for (unsigned phase = 0; phase < 3; ++phase) {
            int8_t expected = (columns & (1U << phase)) ? (int8_t)phase : -1;
            assert(report.channel_map[phase] == expected);
        }
    }
    cfg.topology = MFOC_COMM_SINGLE_SHUNT;
    assert(mfoc_comm_CurrentCheck(&cfg, normal, &report) == MFOC_RESULT_OK);
    assert(report.verdict == MFOC_COMM_NOT_APPLICABLE);

    cfg = three_shunt();
    const mfoc_uvw_t duplicated[3] = {
        {PU(0.2), PU(0.2), PU(-0.1)},
        {PU(-0.1), PU(-0.1), PU(-0.1)},
        {PU(-0.1), PU(-0.1), PU(0.2)},
    };
    assert(mfoc_comm_CurrentCheck(&cfg, duplicated, &report) == MFOC_RESULT_OK);
    assert(report.verdict == MFOC_COMM_CANDIDATE);
    assert(report.channel_map[0] == -1);
    assert(report.ambiguity & MFOC_COMM_CURRENT_NONUNIQUE);
}

static void check_insufficient_and_invalid(void)
{
    mfoc_comm_current_cfg_t cfg = three_shunt();
    mfoc_comm_current_result_t report;
    const mfoc_uvw_t quiet[3] = {
        {PU(0.001), PU(-0.0005), PU(-0.0005)},
        {PU(-0.0005), PU(0.001), PU(-0.0005)},
        {PU(-0.0005), PU(-0.0005), PU(0.001)},
    };
    assert(mfoc_comm_CurrentCheck(&cfg, quiet, &report) == MFOC_RESULT_OK);
    assert(report.verdict == MFOC_COMM_INSUFFICIENT);
    cfg.delta_i_min_pu = MFOC_ZERO;
    assert(mfoc_comm_CurrentCheck(&cfg, normal, &report) ==
           MFOC_RESULT_INVALID_ARGUMENT);
    assert(report.verdict == MFOC_COMM_INSUFFICIENT);
    assert(mfoc_comm_CurrentCheck(NULL, normal, &report) == MFOC_RESULT_NULL);
#if defined(MFOC_NUMERIC_FLOAT)
    cfg = three_shunt();
    const mfoc_uvw_t invalid[3] = {[0] = {.qU = NAN}};
    assert(mfoc_comm_CurrentCheck(&cfg, invalid, &report) ==
           MFOC_RESULT_INVALID_ARGUMENT);
#endif
}

int main(void)
{
    check_mapping();
    check_open_vs_sensor();
    check_topology_and_conflicts();
    check_insufficient_and_invalid();
    return 0;
}
