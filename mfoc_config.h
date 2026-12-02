/**
 * @file mfoc_config.h
 * @brief Common project options for MFOC.
 * @author wyxun
 * @date 2026-10-23
 */
#ifndef MFOC_CONFIG_H
#define MFOC_CONFIG_H

/* Optional tuning header shared by the application and all library sources. */
#ifdef MFOC_PROJECT_CONFIG
#include MFOC_PROJECT_CONFIG
#endif

/* Speed-loop rate in Hz. Set to 0 to disable the default speed mode.
 * A nonzero rate must divide the board's control interrupt rate. */
#ifndef MFOC_SPEED_RUN_FREQ_HZ
#define MFOC_SPEED_RUN_FREQ_HZ 1000U
#endif

/* Main control feedback and the sources compiled into the project. */
#ifndef MFOC_FEEDBACK_BACKEND
#define MFOC_FEEDBACK_BACKEND MFOC_FEEDBACK_FLUX
#endif
#if !defined(MFOC_FEEDBACK_ENABLE_POSITION) &&                              \
    !defined(MFOC_FEEDBACK_ENABLE_ENCODER)
#define MFOC_FEEDBACK_ENABLE_POSITION 1
#endif
#ifndef MFOC_FEEDBACK_ENABLE_SMO
#define MFOC_FEEDBACK_ENABLE_SMO 0
#endif
#ifndef MFOC_FEEDBACK_ENABLE_HFI
/* Motor decides whether to permit injection at startup. */
#define MFOC_FEEDBACK_ENABLE_HFI 0
#endif
#ifndef MFOC_FEEDBACK_ENABLE_FLUX
/* Requires confirmed motor flux and configured observer/PLL gains. */
#define MFOC_FEEDBACK_ENABLE_FLUX 1
#endif
#ifndef MFOC_FEEDBACK_ENABLE_EKF
/* FLOAT only; start with physical position control and EKF observation. */
#define MFOC_FEEDBACK_ENABLE_EKF 0
#endif

/* Read the physical position in the control frame for a side observation
 * even when another backend supplies the control angle. */
#ifndef MFOC_FEEDBACK_OBSERVE_POSITION
#define MFOC_FEEDBACK_OBSERVE_POSITION 0
#endif

/* 0 locks the axis only, 1 requires magnetic polarity identification. */
#ifndef MFOC_HFI_ENABLE_POLARITY
#define MFOC_HFI_ENABLE_POLARITY 0
#endif

/* Include the experiment workspace in Motor only when enabled. */
#ifndef MFOC_IDENTIFICATION_ENABLE
#define MFOC_IDENTIFICATION_ENABLE 0
#endif

/* Enable the foreground API for replacing an idle Motor's PU parameters. */
#ifndef MFOC_MOTOR_MODEL_UPDATE_ENABLE
#define MFOC_MOTOR_MODEL_UPDATE_ENABLE 0
#endif

/* Include active wiring and sensor commissioning in Motor. */
/* mfoc.mk selects the sources and passes that choice to every consumer. */
#if defined(MFOC_MAKE_COMMISSIONING) && defined(MFOC_COMMISSIONING_ENABLE)
#if MFOC_COMMISSIONING_ENABLE != MFOC_MAKE_COMMISSIONING
#error "MFOC_COMMISSIONING_ENABLE conflicts with the mfoc.mk source selection"
#endif
#elif defined(MFOC_MAKE_COMMISSIONING)
#define MFOC_COMMISSIONING_ENABLE MFOC_MAKE_COMMISSIONING
#elif !defined(MFOC_COMMISSIONING_ENABLE)
#define MFOC_COMMISSIONING_ENABLE 0
#endif

/* Include the Motor phase-current trip in the sampling interrupt. */
#ifndef MFOC_MOTOR_SW_OVERCURRENT_ENABLE
#define MFOC_MOTOR_SW_OVERCURRENT_ENABLE 0
#endif

/* Default relative Ld/Lq tolerance for single-inductance observers. */
#ifndef MFOC_OBSERVER_SALIENCY_TOL_DEFAULT
#define MFOC_OBSERVER_SALIENCY_TOL_DEFAULT 0.05f
#endif

#include "include/mfoc_config_internal.h"

#endif
