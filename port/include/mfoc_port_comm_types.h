#ifndef MFOC_PORT_COMM_TYPES_H
#define MFOC_PORT_COMM_TYPES_H
#include "mfoc_types.h"
#if MFOC_COMMISSIONING_ENABLE
#include <stddef.h>
#include "mfoc_motor.h"
#include "mfoc_comm_pulse.h"
/* Status relative to the requesting Motor. An ordinary running owner sees
 * FREE for reference commands; claim still rejects a second start. */
typedef enum {
    MFOC_COMM_GATE_FREE, MFOC_COMM_GATE_RESERVED, MFOC_COMM_GATE_OTHER,
    MFOC_COMM_GATE_LOCKED
} mfoc_comm_gate_t;
#endif
#endif
