#ifndef MFOC_PORT_COMM_H
#define MFOC_PORT_COMM_H
#include "mfoc_port_comm_types.h"
#if MFOC_COMMISSIONING_ENABLE
mfoc_comm_gate_t mfoc_port_commissioning_guard(const mfoc_motor_t *m);
mfoc_result_t mfoc_port_commissioning_claim(mfoc_motor_t *m, mfoc_comm_pulse_t *pulse);
mfoc_comm_pulse_t *mfoc_port_commissioning_active(const mfoc_motor_t *m);
mfoc_comm_abort_t mfoc_port_commissioning_fault(const mfoc_motor_t *m);
mfoc_result_t mfoc_port_commissioning_closed(mfoc_motor_t *m, mfoc_comm_abort_t reason,
                                             mfoc_result_t stop);
#endif
#endif
