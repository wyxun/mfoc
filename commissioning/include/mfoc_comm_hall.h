#ifndef MFOC_COMM_HALL_H
#define MFOC_COMM_HALL_H
#include "mfoc_comm.h"
#if MFOC_COMMISSIONING_ENABLE
#include "mfoc_hall.h"
typedef struct {
    uint8_t raw_code;
    mfoc_tick_t tick;
    bool has_elec_ref;
    mfoc_angle_t elec_ref_bam32;
} mfoc_comm_hall_sample_t;
typedef struct {
    int32_t recent[5], minimum, maximum;
    uint32_t count;
} mfoc_comm_hall_window_t;
typedef struct {
    mfoc_comm_hall_window_t window[2]; /* 0 forward, 1 reverse. */
    uint32_t anchor;
} mfoc_comm_hall_boundary_t;
typedef struct {
    mfoc_comm_hall_boundary_t boundary[8];
    mfoc_tick_t tick;
    uint32_t invalid_codes, jump_edges, invalid_ticks;
    uint8_t next[2][8]; /* Both directions record positive successor + 1. */
    uint8_t seen, previous, direction;
    bool have_previous;
} mfoc_comm_hall_t;
typedef struct {
    mfoc_comm_verdict_t sequence_verdict, table_verdict;
    mfoc_hall_sector_t sectors[6];
    uint32_t samples[2][6], deviation_bam32[6]; /* From reported boundary. */
    uint32_t invalid_codes, jump_edges, invalid_ticks;
    uint8_t raw_order[6]; /* All zeros without a confirmed cycle. */
    uint8_t missing_code_mask;
    uint8_t suggested_xor_mask, alternative_xor_mask;
    bool suspected_60deg_hall, xor_mask_valid, table_valid;
} mfoc_comm_hall_report_t;
void mfoc_comm_HallBegin(mfoc_comm_hall_t *hall);
/** Start with a seed. Tag subsequent transitions with edge time and angle. */
void mfoc_comm_HallStartPass(mfoc_comm_hall_t *hall, bool forward);
void mfoc_comm_HallObserve(mfoc_comm_hall_t *hall,
    const mfoc_comm_hall_sample_t *sample);
/** Midpoint of directional five-edge medians, evaluated against all edges.
 * Apply the suggested XOR to every Hall consumer and verify before driving. */
void mfoc_comm_HallFinish(const mfoc_comm_hall_t *hall,
    uint32_t max_deviation_bam32, mfoc_comm_hall_report_t *report);
#endif
#endif
