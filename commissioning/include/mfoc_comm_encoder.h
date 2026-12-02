#ifndef MFOC_COMM_ENCODER_H
#define MFOC_COMM_ENCODER_H
#include "mfoc_comm.h"
#if MFOC_COMMISSIONING_ENABLE
#include "mfoc_angle.h"
typedef struct {
    uint32_t expected_cpr;      /**< Configured decoded counts/rev, 0 if unknown. */
    uint32_t max_gap_ticks;     /**< Nonzero, on the common capture clock. */
    uint32_t phase_tolerance;   /**< BAM32 drift from the leg anchor, < 90 deg. */
    uint32_t max_hysteresis;    /**< BAM32 separation of leg offsets, < 180 deg. */
    bool mech_from_count;      /**< Mech scaling uses unverified expected_cpr. */
} mfoc_comm_encoder_cfg_t;
/** @brief Both angle deltas must be < half a turn. Extend signed raw counts
 * across rollover. Each mark kind denotes consecutive one-turn crossings.
 * Electrical angles share the motor phase origin across both legs. */
typedef struct {
    mfoc_tick_t tick;
    mfoc_angle_t mech, elec;
    int64_t raw_count;
    bool has_count, has_elec_ref, mechanical_mark, z_seen, slipped;
} mfoc_comm_encoder_sample_t;
typedef struct {
    mfoc_comm_verdict_t counts_verdict, direction_verdict, electrical_verdict;
    uint32_t counts_per_rev, hysteresis, max_residual_bound; /* BAM32 errors. */
    uint16_t pole_pairs;
    mfoc_angle_t electrical_zero;
    bool cpr_mismatch, x4_mismatch, index_verified, inverted;
} mfoc_comm_encoder_report_t;
typedef struct {
    mfoc_comm_encoder_sample_t previous, anchor;
    int64_t travel, phase_mech, phase, anchor_travel, last_mark[2];
    int64_t min_poles, max_poles;
    uint8_t mark_mask;
    bool seen, reference_lost;
} mfoc_comm_encoder_leg_t;
typedef struct {
    mfoc_comm_encoder_cfg_t cfg;
    mfoc_comm_encoder_leg_t legs[2];
    uint32_t cpr;
    uint8_t active;
    bool count_conflict, index_seen, timing_failed;
} mfoc_comm_encoder_t;
mfoc_result_t mfoc_comm_EncoderBegin(mfoc_comm_encoder_t *encoder,
    const mfoc_comm_encoder_cfg_t *cfg);
/** @brief Capture 0.75-4 mechanical turns per leg after ramp, forward first. */
mfoc_result_t mfoc_comm_EncoderStartSegment(mfoc_comm_encoder_t *encoder, bool reverse);
mfoc_result_t mfoc_comm_EncoderFeed(mfoc_comm_encoder_t *encoder,
    const mfoc_comm_encoder_sample_t *sample);
mfoc_result_t mfoc_comm_EncoderFinish(const mfoc_comm_encoder_t *encoder,
    mfoc_comm_encoder_report_t *report);
#endif
#endif
