/* Default static Port binding. A qualified adapter supplies <mfoc_port_comm.h>
 * earlier on the include path for its entire build. Ordinary Motor commands
 * retain the existing Port path. Active commissioning requires a binding. */
#ifndef MFOC_PORT_COMM_H
#define MFOC_PORT_COMM_H
#include "mfoc_port_comm_types.h"
#if MFOC_COMMISSIONING_ENABLE

static inline mfoc_comm_gate_t mfoc_port_commissioning_guard(const mfoc_motor_t *m)
{ (void)m; return MFOC_COMM_GATE_FREE; }
static inline mfoc_result_t mfoc_port_commissioning_claim(mfoc_motor_t *m,
    mfoc_comm_pulse_t *pulse)
{ (void)m; return pulse ? MFOC_RESULT_SAFETY : MFOC_RESULT_OK; }
static inline mfoc_comm_pulse_t *mfoc_port_commissioning_active(const mfoc_motor_t *m)
{ (void)m; return NULL; }
static inline mfoc_comm_abort_t mfoc_port_commissioning_fault(const mfoc_motor_t *m)
{ (void)m; return MFOC_COMM_NO_ABORT; }
static inline mfoc_result_t mfoc_port_commissioning_closed(mfoc_motor_t *m,
    mfoc_comm_abort_t reason, mfoc_result_t stop)
{ (void)m; (void)reason; return stop; }
#endif
#endif
