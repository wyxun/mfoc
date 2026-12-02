#include "mfoc_comm_current.h"

#if MFOC_COMMISSIONING_ENABLE
#include "mfoc_numeric.h"
#define ALL_PHASES 7U

mfoc_result_t mfoc_comm_CurrentCheck(const mfoc_comm_current_cfg_t *cfg,
    const mfoc_uvw_t response[3], mfoc_comm_current_result_t *out)
{
    if (!cfg || !response || !out) {
        return MFOC_RESULT_NULL;
    }
    const mfoc_scalar_t minimum = cfg->delta_i_min_pu;
    const mfoc_comm_current_topology_t topology = cfg->topology;
    if ((topology != MFOC_COMM_THREE_SHUNT && topology != MFOC_COMM_SINGLE_SHUNT &&
         topology != MFOC_COMM_TWO_SHUNT_UV && topology != MFOC_COMM_TWO_SHUNT_UW &&
         topology != MFOC_COMM_TWO_SHUNT_VW) ||
        !mfoc_scalar_is_finite(minimum) || minimum <= MFOC_ZERO) {
        return MFOC_RESULT_INVALID_ARGUMENT;
    }
    mfoc_comm_current_result_t result = {
        .verdict = MFOC_COMM_INSUFFICIENT,
        .channel_map = {-1, -1, -1},
        .independent_channel_mask = (uint8_t)cfg->topology,
    };
    if (cfg->topology == MFOC_COMM_SINGLE_SHUNT) {
        result.verdict = MFOC_COMM_NOT_APPLICABLE;
        *out = result;
        return MFOC_RESULT_OK;
    }
    if (cfg->topology != MFOC_COMM_THREE_SHUNT) {
        result.ambiguity |= MFOC_COMM_CURRENT_RECONSTRUCTED;
    }
    if (!cfg->pwm_phase_labels_verified) {
        result.ambiguity |= MFOC_COMM_CURRENT_UNVERIFIED_PWM;
    }

    const mfoc_scalar_t matrix[3][3] = {
        {response[0].qU, response[0].qV, response[0].qW},
        {response[1].qU, response[1].qV, response[1].qW},
        {response[2].qU, response[2].qV, response[2].qW},
    };
    uint8_t claimed = 0U;
    uint8_t live = 0U;
    unsigned line_pairs[3] = {0};
    for (unsigned column = 0; column < 3; ++column) {
        if (!(result.independent_channel_mask & (1U << column))) { continue; }
        mfoc_scalar_t magnitude[3];
        unsigned peak = 0U;
        uint8_t detected = 0U;
        for (unsigned row = 0; row < 3; ++row) {
            if (!mfoc_scalar_is_finite(matrix[row][column])) {
                return MFOC_RESULT_INVALID_ARGUMENT;
            }
            magnitude[row] = mfoc_abs(matrix[row][column]);
            if (magnitude[row] > magnitude[peak]) { peak = row; }
            if (magnitude[row] >= minimum) { detected |= 1U << row; }
        }
        if (detected == 0U) {
            result.ambiguity |= MFOC_COMM_CURRENT_NO_RESPONSE;
            continue;
        }
        ++live;
        /* An open lead yields two opposing responses and one quiet axis. */
        for (unsigned row = 0; row < 3; ++row) {
            if (detected != (ALL_PHASES ^ (1U << row))) { continue; }
            mfoc_scalar_t a = matrix[(row + 1U) % 3U][column];
            mfoc_scalar_t b = matrix[(row + 2U) % 3U][column];
            if (mfoc_abs(mfoc_add_sat(a, b)) < minimum) { ++line_pairs[row]; }
        }
        /* An intact lead peaks on its own axis with opposite return current. */
        unsigned a = (peak + 1U) % 3U;
        unsigned b = (peak + 2U) % 3U;
        bool positive = matrix[peak][column] > MFOC_ZERO;
        if (detected != ALL_PHASES ||
            (matrix[a][column] > MFOC_ZERO) == positive ||
            (matrix[b][column] > MFOC_ZERO) == positive ||
            magnitude[peak] - magnitude[a] < minimum ||
            magnitude[peak] - magnitude[b] < minimum) { continue; }
        const uint8_t phase = 1U << peak;
        if (claimed & phase) {
            result.channel_map[peak] = -1;
            result.sign[peak] = 0;
        } else {
            claimed |= phase;
            result.channel_map[peak] = (int8_t)column;
            result.sign[peak] = positive ? 1 : -1;
        }
    }
    if (claimed == ALL_PHASES && result.ambiguity == 0U) {
        result.verdict = MFOC_COMM_VERIFIED;
    } else if (live != 0U) {
        result.verdict = MFOC_COMM_CANDIDATE;
        result.ambiguity |= MFOC_COMM_CURRENT_NONUNIQUE;
        if (live == 2U && cfg->topology == MFOC_COMM_THREE_SHUNT &&
            cfg->pwm_phase_labels_verified && cfg->current_channels_verified) {
            for (unsigned row = 0; row < 3; ++row) {
                if (line_pairs[row] == 2U) { result.open_phase_mask = 1U << row; }
            }
        }
    }
    *out = result;
    return MFOC_RESULT_OK;
}
#endif
