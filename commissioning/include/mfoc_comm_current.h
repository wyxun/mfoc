#ifndef MFOC_COMM_CURRENT_H
#define MFOC_COMM_CURRENT_H

#include "mfoc_comm.h"

#if MFOC_COMMISSIONING_ENABLE
/** @brief Topologies encode the independent ADC columns when available. */
typedef enum {
    MFOC_COMM_SINGLE_SHUNT = 0,
    MFOC_COMM_TWO_SHUNT_UV = 3,
    MFOC_COMM_TWO_SHUNT_UW = 5,
    MFOC_COMM_TWO_SHUNT_VW = 6,
    MFOC_COMM_THREE_SHUNT = 7,
} mfoc_comm_current_topology_t;

enum {
    MFOC_COMM_CURRENT_UNVERIFIED_PWM = 1U << 0,
    MFOC_COMM_CURRENT_RECONSTRUCTED = 1U << 1,
    MFOC_COMM_CURRENT_NO_RESPONSE = 1U << 2,
    MFOC_COMM_CURRENT_NONUNIQUE = 1U << 3,
};

typedef struct {
    mfoc_comm_current_topology_t topology;
    mfoc_scalar_t delta_i_min_pu;
    bool pwm_phase_labels_verified;
    bool current_channels_verified; /**< Independent check of ADC operation. */
} mfoc_comm_current_cfg_t;

typedef struct {
    mfoc_comm_verdict_t verdict;
    int8_t channel_map[3]; /**< PWM phase to raw ADC index; -1 if unresolved. */
    int8_t sign[3];        /**< Multiply ADC value by this sign; 0 if unknown. */
    uint8_t open_phase_mask; /**< Independently supported open PWM phases. */
    uint8_t independent_channel_mask;
    uint8_t ambiguity;
} mfoc_comm_current_result_t;

/** @brief Classify three valid, paired positive/negative pulse responses.
 * Rows use the U/V/W excitation axes. Each row contains the signed response
 * in raw ADC channel order after comparison against neutral controls.
 * VERIFIED confirms the diagnosis, so the reported map may require repair.
 * Errors leave the output unchanged. */
mfoc_result_t mfoc_comm_CurrentCheck(const mfoc_comm_current_cfg_t *cfg,
    const mfoc_uvw_t response[3], mfoc_comm_current_result_t *out);
#endif
#endif
