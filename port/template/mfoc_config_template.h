/**
 * @file mfoc_config_template.h
 * @brief Example compile-time configuration for one MFOC target.
 * @note Supply the same settings to every library and application source.
 */
#ifndef MFOC_CONFIG_TEMPLATE_H
#define MFOC_CONFIG_TEMPLATE_H

/* Select exactly one numeric format for the entire build. */
#if !defined(MFOC_NUMERIC_FLOAT) && !defined(MFOC_NUMERIC_FIXED)
#define MFOC_NUMERIC_FLOAT 1
#endif

#ifndef MFOC_MOTOR_RUN_FREQ_HZ
#define MFOC_MOTOR_RUN_FREQ_HZ 20000U
#endif
#ifndef MFOC_SPEED_RUN_FREQ_HZ
#define MFOC_SPEED_RUN_FREQ_HZ 1000U
#endif
#ifndef MFOC_CORE_M_MAX
#define MFOC_CORE_M_MAX 0.55f
#endif

/* This example expects a physical electrical position provider. */
#ifndef MFOC_FEEDBACK_BACKEND
#define MFOC_FEEDBACK_BACKEND MFOC_FEEDBACK_POSITION
#endif
#ifndef MFOC_FEEDBACK_ENABLE_POSITION
#define MFOC_FEEDBACK_ENABLE_POSITION 1
#endif
#ifndef MFOC_FEEDBACK_ENABLE_FLUX
#define MFOC_FEEDBACK_ENABLE_FLUX 0
#endif

#endif
