/**
 * @file mfoc_hfi.h
 * @brief Orthogonal square-wave HFI with pulse-based magnetic polarity.
 * @author wyxun
 * @date 2026-10-24
 */
#ifndef MFOC_HFI_H
#define MFOC_HFI_H
#include "mfoc_angle.h"
#include "mfoc_config.h"
#include "mfoc_motor_config.h"

/* HFI runs inside the control interrupt, so its carrier timing follows the
 * current-loop rate. Same electrical speed base as Motor. These are tuning
 * starting points, not measured motor data. All voltages/currents are PU.
 * Hold +alpha, -alpha, +beta, -beta for two intervals each. Demodulate only
 * the second current increment of each vector, four of eight steps. */
#define MFOC_HFI_SAMPLE_HZ MFOC_MOTOR_RUN_FREQ_HZ
#define MFOC_HFI_CARRIER_SAMPLES 8U
#define MFOC_HFI_SPEED_BASE_HZ MFOC_MOTOR_BASE_ELECTRICAL_HZ
#ifndef MFOC_HFI_VOLTAGE_PU
#define MFOC_HFI_VOLTAGE_PU 0.04f
#endif
#define MFOC_HFI_VOLTAGE MFOC_SCALAR(MFOC_HFI_VOLTAGE_PU)
#ifndef MFOC_HFI_RESPONSE_MIN
#define MFOC_HFI_RESPONSE_MIN MFOC_SCALAR(0.002f)
#endif
#ifndef MFOC_HFI_SALIENCY_MIN
#define MFOC_HFI_SALIENCY_MIN MFOC_SCALAR(0.04f)
#endif
/* +1 for Ld < Lq, -1 for Ld > Lq; must match measured HF saliency. */
#ifndef MFOC_HFI_SALIENCY_SIGN
#define MFOC_HFI_SALIENCY_SIGN 1
#endif
/* Per completed carrier group; retained during the two-interval experiment.
 * Tracker corrections run at MFOC_HFI_SAMPLE_HZ / CARRIER_SAMPLES; a group
 * takes CARRIER_SAMPLES control periods, so retune after a rate change. */
#ifndef MFOC_HFI_PLL_KP
#define MFOC_HFI_PLL_KP MFOC_SCALAR(0.05f)
#endif
#ifndef MFOC_HFI_PLL_KI
#define MFOC_HFI_PLL_KI MFOC_SCALAR(0.02f)
#endif
#ifndef MFOC_HFI_SPEED_MAX
#define MFOC_HFI_SPEED_MAX MFOC_SCALAR(0.05f)
#endif
#ifndef MFOC_HFI_LOCK_ERROR
#define MFOC_HFI_LOCK_ERROR MFOC_SCALAR(0.01f) /* Electrical turns. */
#endif
#ifndef MFOC_HFI_LOCK_CYCLES
#define MFOC_HFI_LOCK_CYCLES 64U
#endif
#ifndef MFOC_HFI_UNLOCK_CYCLES
#define MFOC_HFI_UNLOCK_CYCLES 3U
#endif
#ifndef MFOC_HFI_STARTUP_MS
#define MFOC_HFI_STARTUP_MS 500U
#endif

/* With polarity disabled, a valid result still has half-turn ambiguity. */
#if MFOC_HFI_ENABLE_POLARITY
/* At rest, compare equal-duration opposite d-axis pulses after current decay.
 * +d normally reinforces magnet flux, reduces Ld and gives a larger response.
 * Set SIGN=-1 only if the measured saturation characteristic is reversed.
 * Pulse current limit must be below the Motor/board limit. No amplitude ramp
 * or automatic retry: insufficient saturation leaves the estimate invalid. */
#ifndef MFOC_HFI_POLARITY_VOLTAGE
#define MFOC_HFI_POLARITY_VOLTAGE MFOC_SCALAR(0.10f)
#endif
#ifndef MFOC_HFI_POLARITY_SAMPLES
#define MFOC_HFI_POLARITY_SAMPLES 4U
#endif
#ifndef MFOC_HFI_POLARITY_PAIRS
#define MFOC_HFI_POLARITY_PAIRS 3U
#endif
#ifndef MFOC_HFI_POLARITY_SIGN
#define MFOC_HFI_POLARITY_SIGN 1
#endif
#ifndef MFOC_HFI_POLARITY_CONTRAST
#define MFOC_HFI_POLARITY_CONTRAST MFOC_SCALAR(0.05f)
#endif
#ifndef MFOC_HFI_POLARITY_CURRENT_MAX
#define MFOC_HFI_POLARITY_CURRENT_MAX MFOC_SCALAR(0.10f)
#endif
#ifndef MFOC_HFI_REST_CURRENT
#define MFOC_HFI_REST_CURRENT MFOC_SCALAR(0.003f)
#endif
#ifndef MFOC_HFI_REST_VOLTAGE
#define MFOC_HFI_REST_VOLTAGE MFOC_SCALAR(0.01f)
#endif
#ifndef MFOC_HFI_REST_MS
#define MFOC_HFI_REST_MS 3U
#endif
#ifndef MFOC_HFI_REST_SPEED
#define MFOC_HFI_REST_SPEED MFOC_SCALAR(0.0005f)
#endif
#endif

/** @brief Motor-specific HFI tuning. Zero fields select their macro defaults.
 * Voltage/current/speed are PU, lock_error is in electrical turns, and PLL
 * gains apply once per completed eight-sample carrier group. */
typedef struct {
    mfoc_scalar_t voltage;
    mfoc_scalar_t response_min;
    mfoc_scalar_t saliency_min;
    mfoc_scalar_t pll_kp;
    mfoc_scalar_t pll_ki;
    mfoc_scalar_t speed_max;
    mfoc_scalar_t lock_error;
    uint32_t startup_ms;
    uint16_t lock_cycles;
    uint16_t unlock_limit; /**< Consecutive bad groups before loss of lock. */
    int8_t saliency_sign;  /**< +1 for Ld < Lq, -1 for Ld > Lq. */
#if MFOC_HFI_ENABLE_POLARITY
    mfoc_scalar_t polarity_voltage;
    mfoc_scalar_t polarity_contrast;
    mfoc_scalar_t polarity_current_max;
    mfoc_scalar_t rest_current;
    mfoc_scalar_t rest_voltage;
    mfoc_scalar_t rest_speed;
    uint32_t rest_ms;
    uint32_t polarity_samples;
    uint8_t polarity_pairs;
    int8_t polarity_sign;
#endif
} mfoc_hfi_cfg_t;

/** @brief Resolved tuning and ISR sample counts, prepared at initialization. */
typedef struct {
    mfoc_scalar_t voltage, response_min, saliency_min, pll_kp, pll_ki;
    mfoc_scalar_t speed_max, lock_error;
    uint32_t startup_samples;
    uint16_t lock_cycles, unlock_limit;
    int8_t saliency_sign;
#if MFOC_HFI_ENABLE_POLARITY
    mfoc_scalar_t polarity_voltage, polarity_contrast, polarity_current_max;
    mfoc_scalar_t rest_current, rest_voltage, rest_speed;
    uint32_t rest_samples, polarity_samples;
    uint8_t polarity_pairs;
    int8_t polarity_sign;
#endif
} mfoc_hfi_tuning_t;

/** @brief ISR-owned injection sequence; failure is latched until Init. */
typedef enum {
    MFOC_HFI_ACQUIRE = 0,
#if MFOC_HFI_ENABLE_POLARITY
    MFOC_HFI_SETTLE_POSITIVE,
    MFOC_HFI_PULSE_POSITIVE,
    MFOC_HFI_SETTLE_NEGATIVE,
    MFOC_HFI_PULSE_NEGATIVE,
    MFOC_HFI_SETTLE_TRACK,
#endif
    MFOC_HFI_TRACK,
    MFOC_HFI_FAILED
} mfoc_hfi_state_t;

#if MFOC_HFI_ENABLE_POLARITY
/** @brief History for the opposite-pulse saturation measurement. */
typedef struct {
    mfoc_ab_t axis; /* Frozen candidate d-axis unit vector. */
    mfoc_scalar_t i_start;
    mfoc_scalar_t u_sum; /* Sum of prior-interval d voltages, PU samples. */
    mfoc_scalar_t positive_i;
    mfoc_scalar_t positive_u;
    uint32_t count;
    uint8_t pairs;
    int8_t vote;
} mfoc_hfi_polarity_t;
#endif

/** @brief HFI-owned carrier, demodulator, tracker and polarity history. */
typedef struct {
    mfoc_angle_t angle;
    mfoc_scalar_t speed; /* omega_e/omega_base. */
#if defined(MFOC_NUMERIC_FIXED)
    int64_t speed_integral; /* Q30 PU; retain sub-Q15 PLL increments. */
#endif
    mfoc_ab_t previous_i;
    mfoc_ab_t delta_i[2]; /* Opposite-pulse current-increment differences. */
    mfoc_ab_t delta_u[2]; /* Matching total model-voltage differences. */
#if MFOC_HFI_ENABLE_POLARITY
    mfoc_hfi_polarity_t polarity;
#endif
    mfoc_hfi_state_t state;
    uint32_t startup_count;
    uint16_t lock_count;
    uint8_t carrier; /* Demodulation cursor; 0 after a completed group. */
    bool has_current;
    bool has_angle;
#if MFOC_PWM_PRELOAD_DELAY
    /* Zero means no injection. Tags 1-8 encode carrier phases 0-7. */
    uint8_t applied_tag; /* Injection for the interval ending at next Step. */
    uint8_t pending_tag; /* Injection preloaded at the last Step. */
#endif
    uint16_t unlock_count; /* Consecutive rejected groups after lock. */
    mfoc_hfi_tuning_t tuning;
} mfoc_hfi_t;

/** @brief Estimate and next-interval stationary injection command. */
typedef struct {
    mfoc_angle_t angle;
    mfoc_scalar_t speed; /* omega_e/omega_base. */
    mfoc_ab_t u_inject_ab; /* V/Vbase, includes the injection direction. */
    bool valid; /* Axis locked; polarity required only when enabled above. */
} mfoc_hfi_output_t;

/** @brief Initialize with build defaults and clear all history. */
void mfoc_hfi_Init(mfoc_hfi_t *hfi);

/** @brief Resolve zero fields to the build defaults, then clear history.
 * @param hfi Destination. @param cfg Optional tuning, NULL for defaults.
 * @return Initialization status. On failure the destination is unchanged. */
mfoc_result_t mfoc_hfi_InitWithConfig(mfoc_hfi_t *hfi,
    const mfoc_hfi_cfg_t *cfg);

/** @brief Clear history and preserve the initialized instance's tuning. */
void mfoc_hfi_Reset(mfoc_hfi_t *hfi);

/** @brief Demodulate i[k], track the axis and request the next injection.
 * @param hfi Initialized instance. @param i_ab_k Current I/Ibase sample.
 * @param u_previous Prior-interval V/Vbase, NULL before the first PWM interval.
 * @param output Injection for the new PWM command, and electrical estimate.
 * @return None. Valid instance/output required. A missing current clears history and output.
 * @note Caller supplies bounded finite samples (|i_axis| <= 1, |u_axis| <= 4).
 * i[k]-i[k-1] must correspond to u_previous and the injection applied in
 * [k-1,k). The command was emitted at k-1, or k-2 with PWM preload delay.
 * Current history advances every ISR, including the discarded first interval;
 * accepted increments span one control period, not the full two-interval hold.
 * Missing voltage resets the sequence; a known neutral interval uses zero.
 * Polarity identification requires rest and zero fundamental current command;
 * current control must leave enough injection voltage and HF response.
 * The pulse comparison assumes short, similar positive/negative waveforms;
 * dead time, saturation sign and pulse strength require motor validation.
 * Continue applying injection while valid=false to acquire the estimate.
 * This module does not bypass Feedback's current valid-only backend gate.
 * Failure removes only injection, not the fundamental voltage or PWM enable. */
void mfoc_hfi_Step(mfoc_hfi_t *hfi, const mfoc_ab_t *i_ab_k,
    const mfoc_ab_t *u_previous, mfoc_hfi_output_t *output);
#endif
