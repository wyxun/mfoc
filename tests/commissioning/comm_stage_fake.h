#ifndef COMM_STAGE_FAKE_H
#define COMM_STAGE_FAKE_H
#include <mfoc_port_comm.h>
#include "mfoc_port.h"
/* One emulated physical power stage shared by two separately owned Motors. */
typedef struct {
    mfoc_motor_t *motors[2], *owner;
    mfoc_comm_pulse_t *session;
    bool qualified, open, witness_fails, locked, active, preempt_start, cross_uev;
    bool stale_start_sample, first_sample_pending, break_during_stop, pulse_armed;
    bool ready; /* Stage-owned one-shot admission for a witnessed level. */
    bool watchdog_armed; /* Survives software exit until a fresh gate readback. */
    mfoc_result_t sample, write, disable, first_step;
    bool start_blocked;
    mfoc_uvw_t current, completed_duty, duty, applied, queued;
    unsigned reads, writes, attempts, starts, stops, active_intervals;
    unsigned epoch, open_epoch, sample_epoch, pulse_submitted, last_adc_epoch;
    mfoc_comm_abort_t cause;
} comm_stage_fake_t;
extern comm_stage_fake_t comm_fake;
void comm_fake_reset(mfoc_motor_t *first, mfoc_motor_t *second);
mfoc_result_t comm_fake_reserve(mfoc_motor_t *m, mfoc_comm_pulse_t *pulse,
                                const mfoc_comm_pulse_cfg_t *cfg);
mfoc_result_t comm_fake_finish(mfoc_motor_t *m);
void comm_fake_advance(void);
void comm_fake_deadline(void);
void comm_fake_break(void);
#endif
