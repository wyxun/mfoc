/** @file mfoc_comm_pulse.h Single-interval excitation on a qualified Port. */
#ifndef MFOC_COMM_PULSE_H
#define MFOC_COMM_PULSE_H
#include "mfoc_comm.h"
#include "mfoc_numeric.h"

#if MFOC_COMMISSIONING_ENABLE
typedef enum { MFOC_COMM_WRITE, MFOC_COMM_CLOSE, MFOC_COMM_TRIP }
    mfoc_comm_action_t;
typedef enum {
    MFOC_COMM_NO_ABORT, MFOC_COMM_OVERCURRENT, MFOC_COMM_SAMPLE,
    MFOC_COMM_TIMEOUT, MFOC_COMM_PORT_FAULT, MFOC_COMM_STOP_FAILED,
    MFOC_COMM_CANCELLED
} mfoc_comm_abort_t;
typedef enum {
    MFOC_COMM_OFF, MFOC_COMM_COOL, MFOC_COMM_WAIT_SAMPLE,
    MFOC_COMM_WAIT_CLOSE, MFOC_COMM_DONE, MFOC_COMM_ABORTED
} mfoc_comm_pulse_state_t;
typedef struct {
    mfoc_scalar_t level[3]; /* Strictly increasing |Uab|/Vdc, last = cap. */
    mfoc_scalar_t current_limit, settled_current, delta_min; /* I/Ibase. */
    uint32_t frame_budget; /* Absolute ISR watchdog per armed level. */
    uint16_t cool_frames; /* Consecutive settled samples before each shot. */
    uint8_t levels;
} mfoc_comm_pulse_cfg_t;
/** Caller owns zero-initialized storage; serialize commands against the ISR. */
typedef struct {
    mfoc_comm_pulse_cfg_t cfg;
    mfoc_comm_pulse_state_t state;
    mfoc_comm_abort_t reason;
    mfoc_comm_verdict_t signal; /* Signal only; wiring uses CurrentCheck. */
    mfoc_uvw_t delta[3][3]; /* Working data; discard on abort. */
    mfoc_uvw_t response[3], previous; /* Consume response only when DONE. */
    mfoc_scalar_t offset;
    uint32_t frames_left;
    uint16_t settled;
    uint8_t level, axis, shot, wait;
    bool gates_closed, stop_failed; /* Independent witness and sticky close failure. */
} mfoc_comm_pulse_t;
/** Start closed with validated independent Break, ADC-loss timeout, actual
 * PWM interval and gate witness. Failed sessions remain terminal. */
mfoc_result_t mfoc_comm_PulseBegin(mfoc_comm_pulse_t *p,
    const mfoc_comm_pulse_cfg_t *cfg, bool qualified_and_closed);
/** One fresh control frame. NULL current denotes a failed sample. WRITE
 * gives Motor one duty to commit. CLOSE uses the normal gate-close path;
 * TRIP uses Motor Trip in this ISR. Failed/late PWM, Break and cancellation call
 * PulseAbort and gate immediately. No later frame can clear an abort. */
mfoc_comm_action_t mfoc_comm_PulseStep(mfoc_comm_pulse_t *p,
    const mfoc_uvw_t *current, mfoc_uvw_t *duty);
void mfoc_comm_PulseAbort(mfoc_comm_pulse_t *p, mfoc_comm_abort_t reason);
/** After physically stopping, pass an independent gate witness. COOL after
 * return requests a new neutral start from IDLE at the next bounded level. */
mfoc_result_t mfoc_comm_PulseFinishLevel(mfoc_comm_pulse_t *p, bool closed);
#endif
#endif
