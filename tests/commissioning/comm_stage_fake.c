/* Statically linked Port for the host rehearsal. All foreground operations
 * are serialized per physical stage; the simulated IRQ can enter at start.
 * A target must perform claim/publication under its actual IRQ exclusion. */
#include "comm_stage_fake.h"

comm_stage_fake_t comm_fake;

void comm_fake_reset(mfoc_motor_t *first, mfoc_motor_t *second)
{
    comm_fake = (comm_stage_fake_t){.motors = {first, second}};
}

static bool bound(const mfoc_motor_t *m)
{
    return m && (m == comm_fake.motors[0] || m == comm_fake.motors[1]);
}

static bool gates_closed(void)
{
    return !comm_fake.open && !comm_fake.witness_fails;
}

mfoc_comm_gate_t mfoc_port_commissioning_guard(const mfoc_motor_t *m)
{
    if (comm_fake.owner && comm_fake.owner != m) { return MFOC_COMM_GATE_OTHER; }
    if (!bound(m) || comm_fake.locked) { return MFOC_COMM_GATE_LOCKED; }
    return comm_fake.session || comm_fake.cause ? MFOC_COMM_GATE_RESERVED :
                                                 MFOC_COMM_GATE_FREE;
}

mfoc_result_t comm_fake_reserve(mfoc_motor_t *m, mfoc_comm_pulse_t *pulse,
                                const mfoc_comm_pulse_cfg_t *cfg)
{
    if (!m || !pulse || !cfg) { return MFOC_RESULT_NULL; }
    if (!comm_fake.qualified || !gates_closed()) { return MFOC_RESULT_SAFETY; }
    if (comm_fake.owner || mfoc_port_commissioning_guard(m) != MFOC_COMM_GATE_FREE ||
        m->state != MFOC_MOTOR_IDLE || m->faults != 0U) { return MFOC_RESULT_INVALID_STATE; }
    mfoc_result_t rc = mfoc_comm_PulseBegin(pulse, cfg, true);
    if (rc == MFOC_RESULT_OK) {
        comm_fake.owner = m;
        comm_fake.session = pulse;
        comm_fake.ready = true;
    }
    return rc;
}

mfoc_result_t mfoc_port_commissioning_claim(mfoc_motor_t *m, mfoc_comm_pulse_t *pulse)
{
    if (!bound(m) || comm_fake.locked || comm_fake.cause || !gates_closed()) {
        return MFOC_RESULT_SAFETY;
    }
    if (comm_fake.active || (comm_fake.owner && comm_fake.owner != m)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    if (!pulse) {
        if (comm_fake.owner) { return MFOC_RESULT_INVALID_STATE; }
    } else {
        if (!comm_fake.qualified) { return MFOC_RESULT_SAFETY; }
        if (!comm_fake.ready || comm_fake.owner != m || comm_fake.session != pulse ||
            pulse->state != MFOC_COMM_COOL || !pulse->gates_closed || pulse->stop_failed) {
            return MFOC_RESULT_INVALID_STATE;
        }
        comm_fake.ready = false;
        pulse->gates_closed = false;
        comm_fake.active = true;
        comm_fake.watchdog_armed = true;
    }
    comm_fake.owner = m;
    return MFOC_RESULT_OK;
}

mfoc_comm_pulse_t *mfoc_port_commissioning_active(const mfoc_motor_t *m)
{
    return comm_fake.active && m == comm_fake.owner ? comm_fake.session : NULL;
}

mfoc_comm_abort_t mfoc_port_commissioning_fault(const mfoc_motor_t *m)
{
    return m == comm_fake.owner ? comm_fake.cause : MFOC_COMM_NO_ABORT;
}

mfoc_result_t mfoc_port_commissioning_closed(mfoc_motor_t *m, mfoc_comm_abort_t reason,
                                             mfoc_result_t stop)
{
    if (!bound(m) || (comm_fake.owner && comm_fake.owner != m)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    mfoc_comm_pulse_t *p = comm_fake.session;
    comm_fake.active = false;
    comm_fake.ready = false;
    if (comm_fake.cause) { reason = comm_fake.cause; }
    if (p && reason) { mfoc_comm_PulseAbort(p, reason); }
    const bool closed = gates_closed();
    if (closed) { comm_fake.watchdog_armed = false; }
    if (stop != MFOC_RESULT_OK || !closed) {
        comm_fake.locked = true;
        if (p) { mfoc_comm_PulseAbort(p, MFOC_COMM_STOP_FAILED); }
        return stop == MFOC_RESULT_OK ? MFOC_RESULT_SAFETY : stop;
    }
    if (!p) { comm_fake.owner = NULL; }
    return MFOC_RESULT_OK;
}

mfoc_result_t comm_fake_finish(mfoc_motor_t *m)
{
    mfoc_comm_pulse_t *p = comm_fake.session;
    if (!p || m != comm_fake.owner || comm_fake.active) { return MFOC_RESULT_INVALID_STATE; }
    /* The IRQ writer has exited, but Break stays armed through archival. */
    if (comm_fake.cause && p->state != MFOC_COMM_ABORTED) {
        (void)mfoc_motor_Trip(m, MFOC_MOTOR_FAULT_EXTERNAL);
    }
    bool closed = gates_closed();
    if (closed) { comm_fake.watchdog_armed = false; }
    mfoc_result_t rc = mfoc_comm_PulseFinishLevel(p, closed);
    if (rc == MFOC_RESULT_INVALID_STATE) { return rc; }
    if (!closed) {
        comm_fake.locked = true;
        (void)mfoc_motor_Trip(m, MFOC_MOTOR_FAULT_PWM);
    } else if (rc == MFOC_RESULT_OK && p->state == MFOC_COMM_COOL) {
        comm_fake.ready = true;
    } else if (p->state == MFOC_COMM_DONE || p->state == MFOC_COMM_ABORTED) {
        comm_fake.owner = NULL;
        comm_fake.session = NULL;
        /* Stage-wide board causes stay latched until board recovery. */
    }
    return rc;
}
