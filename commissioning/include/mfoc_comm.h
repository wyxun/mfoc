/** @file mfoc_comm.h Evidence grades shared by commissioning reports. */
#ifndef MFOC_COMM_H
#define MFOC_COMM_H
#include "mfoc_types.h"
#if MFOC_COMMISSIONING_ENABLE
typedef enum {
    MFOC_COMM_INSUFFICIENT = 0, MFOC_COMM_CANDIDATE,
    MFOC_COMM_VERIFIED, MFOC_COMM_NOT_APPLICABLE
} mfoc_comm_verdict_t;
#endif
#endif
