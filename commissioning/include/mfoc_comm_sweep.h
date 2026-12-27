/** @file mfoc_comm_sweep.h Foreground bidirectional field sweep. */
#ifndef MFOC_COMM_SWEEP_H
#define MFOC_COMM_SWEEP_H
#include "mfoc_comm_pulse.h"
#if MFOC_COMMISSIONING_ENABLE
#include "mfoc_motor.h"
typedef enum {
    MFOC_COMM_SWEEP_IDLE, MFOC_COMM_FORWARD, MFOC_COMM_WAIT_REVERSE,
    MFOC_COMM_REVERSE, MFOC_COMM_WAIT_END, MFOC_COMM_SWEEP_DONE,
    MFOC_COMM_SWEEP_FAILED
} mfoc_comm_sweep_phase_t;
typedef struct {
    mfoc_scalar_t speed, id; /* Both positive PU. */
    mfoc_tick_t timeout_ticks; /* Entire session including both holds. */
} mfoc_comm_sweep_cfg_t;
typedef struct {
    mfoc_motor_t *motor;
    mfoc_comm_sweep_cfg_t cfg;
    mfoc_tick_t started, hold_stamp;
    int32_t target;
    mfoc_comm_sweep_phase_t phase;
    mfoc_comm_abort_t reason;
    mfoc_result_t stop_result;
} mfoc_comm_sweep_t;
/** Starts from IDLE after verified wiring, gate closure and independent
 * motion/current/foreground-loss protection. Exclusively reserve Motor until done.
 * START_BLOCKED from Begin or Poll ends the sweep in IDLE. Discard captured
 * data and explicitly Begin again to retry from the forward leg. */
mfoc_result_t mfoc_comm_SweepBegin(mfoc_comm_sweep_t *s, mfoc_motor_t *m,
    const mfoc_comm_sweep_cfg_t *cfg, mfoc_tick_t now, bool qualified);
/** Pair this commanded angle with the actual PWM interval and sensor tick.
 * Only stable ramps qualify. The caller independently checks synchronism. */
bool mfoc_comm_SweepReference(const mfoc_comm_sweep_t *s, mfoc_angle_t *ref);
/** leg_complete is a fresh physical travel witness. healthy includes sensor
 * freshness, synchronism and limit checks; false cancels even while waiting. */
mfoc_result_t mfoc_comm_SweepPoll(mfoc_comm_sweep_t *s, mfoc_tick_t now,
    bool leg_complete, bool gates_closed, bool healthy);
#endif
#endif
