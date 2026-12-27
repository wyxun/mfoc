#include "mfoc_comm_sweep.h"
#if MFOC_COMMISSIONING_ENABLE
static mfoc_result_t fail(mfoc_comm_sweep_t *s, mfoc_comm_abort_t reason)
{
    s->phase = MFOC_COMM_SWEEP_FAILED;
    s->reason = reason;
    s->stop_result = mfoc_motor_Stop(s->motor);
    return s->stop_result == MFOC_RESULT_OK ? MFOC_RESULT_SAFETY : s->stop_result;
}

static mfoc_result_t start_leg(mfoc_comm_sweep_t *s, mfoc_comm_sweep_phase_t leg)
{
    mfoc_scalar_t speed = leg == MFOC_COMM_FORWARD ? s->cfg.speed : -s->cfg.speed;
    mfoc_result_t rc = mfoc_motor_OpenLoopStart(s->motor, speed, s->cfg.id);
    if (rc == MFOC_RESULT_START_BLOCKED) {
        /* No output was armed for this leg. Discard even a completed forward
         * leg so Poll cannot start reverse when the Port becomes ready. */
        *s = (mfoc_comm_sweep_t){.motor = s->motor, .cfg = s->cfg,
            .phase = MFOC_COMM_SWEEP_IDLE};
        return rc;
    }
    s->phase = rc == MFOC_RESULT_OK ? leg : MFOC_COMM_SWEEP_FAILED;
    s->hold_stamp = s->motor->hold_started;
    s->target = s->motor->openloop.target;
    if (rc != MFOC_RESULT_OK) {
        s->reason = MFOC_COMM_PORT_FAULT;
    }
    return rc;
}
static bool owns_leg(const mfoc_comm_sweep_t *s)
{
    const mfoc_motor_t *m = s->motor;
    return m->state == MFOC_MOTOR_RUNNING && m->openloop_active &&
        m->hold_started == s->hold_stamp && m->fixed_id == s->cfg.id &&
        m->openloop.target == s->target && s->target != 0;
}
mfoc_result_t mfoc_comm_SweepBegin(mfoc_comm_sweep_t *s, mfoc_motor_t *m,
    const mfoc_comm_sweep_cfg_t *cfg, mfoc_tick_t now, bool qualified)
{
    if (!s || !m || !cfg) { return MFOC_RESULT_NULL; }
    if (!qualified) { return MFOC_RESULT_SAFETY; }
    if (m->state != MFOC_MOTOR_IDLE || s->stop_result != MFOC_RESULT_OK ||
        (s->phase != MFOC_COMM_SWEEP_IDLE && s->phase != MFOC_COMM_SWEEP_DONE && s->phase != MFOC_COMM_SWEEP_FAILED)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    if (!(cfg->speed > 0 && cfg->speed <= MFOC_ONE && cfg->id > 0) ||
        !cfg->timeout_ticks) { return MFOC_RESULT_OUT_OF_RANGE; }
    *s = (mfoc_comm_sweep_t){.motor = m, .cfg = *cfg, .started = now};
    return start_leg(s, MFOC_COMM_FORWARD);
}

bool mfoc_comm_SweepReference(const mfoc_comm_sweep_t *s, mfoc_angle_t *ref)
{
    if (!s || !ref || (s->phase != MFOC_COMM_FORWARD &&
        s->phase != MFOC_COMM_REVERSE)) { return false; }
    const mfoc_motor_t *m = s->motor;
    if (!owns_leg(s) || m->hold_active ||
        m->openloop.mode != MFOC_OPENLOOP_ROTATE ||
        m->openloop.delta != m->openloop.target || m->openloop.delta_frac != 0U) {
        return false;
    }
    *ref = mfoc_motor_GetOpenLoopAngle(m);
    return true;
}

mfoc_result_t mfoc_comm_SweepPoll(mfoc_comm_sweep_t *s, mfoc_tick_t now,
    bool leg_complete, bool gates_closed, bool healthy)
{
    if (!s) { return MFOC_RESULT_NULL; }
    if (s->phase < MFOC_COMM_FORWARD || s->phase > MFOC_COMM_WAIT_END) {
        return MFOC_RESULT_INVALID_STATE;
    }
    if (!healthy) { return fail(s, MFOC_COMM_SAMPLE); }
    if (now - s->started >= s->cfg.timeout_ticks) { return fail(s, MFOC_COMM_TIMEOUT); }
    mfoc_motor_t *m = s->motor;
    if (s->phase == MFOC_COMM_WAIT_REVERSE || s->phase == MFOC_COMM_WAIT_END) {
        if (m->state != MFOC_MOTOR_IDLE) { return fail(s, MFOC_COMM_PORT_FAULT); }
        if (!gates_closed) { return MFOC_RESULT_OK; }
        if (s->phase == MFOC_COMM_WAIT_END) { s->phase = MFOC_COMM_SWEEP_DONE; }
        else { return start_leg(s, MFOC_COMM_REVERSE); }
        return MFOC_RESULT_OK;
    }
    if (!owns_leg(s) || mfoc_motor_Run(m) != MFOC_RESULT_OK) {
        return fail(s, MFOC_COMM_PORT_FAULT);
    }
    mfoc_angle_t ref;
    if (leg_complete && mfoc_comm_SweepReference(s, &ref)) {
        s->stop_result = mfoc_motor_Stop(m);
        if (s->stop_result != MFOC_RESULT_OK) {
            s->reason = MFOC_COMM_STOP_FAILED;
            s->phase = MFOC_COMM_SWEEP_FAILED;
            return s->stop_result;
        }
        s->phase = s->phase == MFOC_COMM_FORWARD ? MFOC_COMM_WAIT_REVERSE : MFOC_COMM_WAIT_END;
    }
    return MFOC_RESULT_OK;
}
#endif
