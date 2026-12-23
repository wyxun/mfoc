/**
 * @file mfoc_motor.h
 * @brief Motor-owned per-unit parameters and current-control state.
 * @author wyxun
 * @date 2026-10-20
 */
#ifndef MFOC_MOTOR_H
#define MFOC_MOTOR_H

#include "mfoc_core.h"
#include "mfoc_feedback.h"
#include "mfoc_openloop.h"
#include "mfoc_sensorless_start.h"
#if MFOC_COMMISSIONING_ENABLE
#include "mfoc_comm_pulse.h"
#endif
#if MFOC_IDENTIFICATION_ENABLE
#include "mfoc_identification.h"
#endif

/** @brief Fixed-field hold duration, serviced by Motor Run. */
#ifndef MFOC_MOTOR_ALIGN_TIME_MS
#define MFOC_MOTOR_ALIGN_TIME_MS 1500U
#endif

/** @brief Motor operating limits in the selected per-unit bases. */
typedef struct {
    mfoc_scalar_t i_max; /* Positive phase-current amplitude limit, I/Ib. */
    mfoc_scalar_t speed_max; /* Electrical speed limit, omega_e/omega_base. */
    mfoc_scalar_t i_fault; /**< Phase-current trip level in PU; 0 disables. */
    uint16_t i_fault_samples; /**< Consecutive samples; 0 selects one. */
} mfoc_motor_limits_t;

/** @brief Selected reference type; changes are accepted while stopped. */
typedef enum {
    MFOC_MOTOR_MODE_CURRENT = 0,
    MFOC_MOTOR_MODE_SPEED,
} mfoc_motor_mode_t;

/** @brief Motor lifecycle; zero-initialized storage cannot start PWM. */
typedef enum {
    MFOC_MOTOR_UNINITIALIZED = 0,
    MFOC_MOTOR_IDLE,
    MFOC_MOTOR_RUNNING,
    MFOC_MOTOR_FAULT,
} mfoc_motor_state_t;

/** @brief Fault bits accumulate until an explicit successful recovery. */
typedef enum {
    MFOC_MOTOR_FAULT_SAMPLE = 1U << 0,
    MFOC_MOTOR_FAULT_OVERCURRENT = 1U << 1,
    MFOC_MOTOR_FAULT_FEEDBACK = 1U << 2,
    MFOC_MOTOR_FAULT_MATH = 1U << 3,
    MFOC_MOTOR_FAULT_PWM = 1U << 4,
    MFOC_MOTOR_FAULT_EXTERNAL = 1U << 5,
} mfoc_motor_fault_t;

/** @brief Lifecycle values; a foreground read may straddle an ISR update. */
typedef struct {
    mfoc_motor_state_t state;
    uint32_t faults;
} mfoc_motor_status_t;

/** @brief Initialization input; not retained as a second runtime copy.
 * Motor and Core must share the same fixed Ib/Vb bases.
 * speed_divider=0 disables speed mode; otherwise pass MFOC_SPEED_LOOP_DIVIDER
 * (MFOC_MOTOR_RUN_FREQ_HZ / MFOC_SPEED_RUN_FREQ_HZ). ki_ts is Ki times the
 * speed period, and output bounds must stay inside +/-i_max.
 * speed_max is required when speed PI or OpenLoop is enabled.
 * electrical_speed_base_hz supplies the speed base to Port, enabled observers
 * and OpenLoop; their nested speed_base_hz settings are ignored by Motor.
 * When HFI is enabled, this base must equal MFOC_HFI_SPEED_BASE_HZ. */
typedef struct {
    mfoc_motor_params_t params;
    uint32_t current_base_milliamp; /**< Positive Ibase in mA. */
    uint32_t voltage_base_millivolt; /**< Positive Vbase in mV. */
    mfoc_scalar_t electrical_speed_base_hz; /**< Physical electrical Hz. */
    mfoc_motor_limits_t limits;
    mfoc_core_params_t core;
    mfoc_feedback_cfg_t feedback;
    mfoc_pi_params_t speed;
    uint16_t speed_divider; /* 0: current mode; MFOC_SPEED_LOOP_DIVIDER: speed. */
    mfoc_openloop_cfg_t openloop; /* sample_hz=0 disables forced startup. */
    uint32_t align_time_ms; /**< Zero selects MFOC_MOTOR_ALIGN_TIME_MS. */
    mfoc_sensorless_start_cfg_t sensorless;
} mfoc_motor_cfg_t;

/** @brief Motor-owned runtime data; initialize before use.
 * Owns Feedback, speed PI, Core telemetry and the submitted interval voltage.
 * No ADC/PWM handles are stored here.
 * Do not change members directly while dependent algorithms are active.
 * One application-owned instance controls the statically bound power stage.
 * Mode and live commands are serialized against the ISR by the application.
 * Step runs in one highest-priority, nonreentrant control ISR. There is no
 * library interrupt masking. Live command updates run in that ISR; other
 * foreground mutations are serialized by the application. Stop publishes a
 * nonrunning state before resetting Core. Start publishes RUNNING after Port
 * success by default. A Port that re-enables the control IRQ during Start
 * selects MFOC_PORT_IRQ_DURING_START to publish before the Port call. */
typedef struct {
    mfoc_motor_params_t params;
    mfoc_motor_limits_t limits;
    mfoc_core_t core;
    mfoc_openloop_t openloop;
    mfoc_dq_t current_cmd; /* Accepted SetCurrent command, I/Ibase. */
    volatile mfoc_motor_mode_t mode;
    volatile mfoc_motor_state_t state;
    volatile uint32_t faults; /* ISR fault latch. */
    volatile mfoc_result_t irq_result; /* Last IRQ Step result; diagnostics. */
    mfoc_feedback_t feedback;
#if MFOC_IDENTIFICATION_ENABLE
    mfoc_identification_t identification;
#endif
    mfoc_core_output_t previous_core_output; /* Core telemetry only. */
    mfoc_ab_t previous_voltage_ab; /* Model for the next Step, V/Vbase. */
#if MFOC_PWM_PRELOAD_DELAY
    mfoc_ab_t preloaded_voltage_ab; /* Last write, still one interval ahead. */
#endif
    bool previous_core_output_valid; /* False after direct voltage output. */
    bool previous_voltage_ab_valid;  /* Set after a successful PWM Step. */
#if MFOC_PWM_PRELOAD_DELAY && MFOC_IDENTIFICATION_ENABLE
    uint8_t previous_excitation;
    uint8_t preloaded_excitation;
#endif
    volatile bool hold_active;
    bool openloop_active;
    mfoc_pi_t speed;
    mfoc_scalar_t speed_ref;
    uint16_t speed_divider;
    uint16_t speed_count;
#if MFOC_MOTOR_SW_OVERCURRENT_ENABLE
    uint16_t i_fault_count; /* Consecutive overcurrent frames. */
#endif
    mfoc_tick_t hold_started; /* Port timestamp for fixed-angle hold. */
    mfoc_tick_t hold_ticks; /* Hold duration, converted once during Init. */
    /* Forced-field Id and regulated Iq belong to mutually exclusive modes. */
    union {
        mfoc_scalar_t fixed_id;
        mfoc_scalar_t speed_iq; /* Retained through capture and PI decimation. */
    };
    mfoc_sensorless_start_t sensorless_start;
} mfoc_motor_t;

/** @brief Read the most recent commanded open-loop electrical angle.
 * @param motor Initialized Motor, with access serialized against Step.
 * @return Forced-field angle in BAM32. */
static inline mfoc_angle_t mfoc_motor_GetOpenLoopAngle(
    const mfoc_motor_t *motor)
{
    return motor->openloop.angle;
}

/** @brief Validate/copy motor data and initialize current control in IDLE.
 * @param motor Instance; initialization requires inactive hardware.
 * @param cfg Motor PU data and finite Core configuration.
 * @return OK, NULL, INVALID_ARGUMENT or OUT_OF_RANGE.
 * @note Failure leaves motor unchanged. After validating control settings,
 * Motor calls Port Init with the shared bases and pole pairs. Board sampling
 * and its monotonic clock must be ready, with control IRQ disabled and
 * phase outputs off. Port owns physical calibration and position setup.
 * Initial bus comes from cfg.core.bus; Init does not sample bus or start PWM.
 * Init must not clear a live fault or reconfigure a running motor.
 * PI limits must include zero; gains and limits must be finite. */
mfoc_result_t mfoc_motor_Init(mfoc_motor_t *motor,
                             const mfoc_motor_cfg_t *cfg);

#if MFOC_MOTOR_MODEL_UPDATE_ENABLE
/** @brief Apply a finite PU model while IDLE, excluding concurrent Motor use.
 * @param motor Initialized instance with no pending hold or identification.
 * @param params PU data in this Motor's Init bases, with the same pole count.
 * @return OK after all observers accept; rejection preserves the instance.
 * GetResult from this Motor's experiment can be passed directly. Convert
 * externally sourced data to the same bases first. PI gains retain their tuning. */
mfoc_result_t mfoc_motor_ApplyModel(mfoc_motor_t *motor,
                                   const mfoc_motor_params_t *params);
#endif

/** @brief Reset PI and start neutral PWM from IDLE.
 * @param motor Initialized instance. @return Operation status.
 * @note Ordinary closed-loop startup preserves current/speed mode and enables
 * injection only with primary HFI. Forced and identification starts disable HFI.
 * Use StartIdentification to start an experiment. A low-level experiment
 * already armed by the caller still owns Start, and all other startup
 * entry points reject that reservation before enabling PWM.
 * START_BLOCKED leaves ordinary starts IDLE with references intact.
 * Retry explicitly when ready. Failure to write
 * or enable PWM trips the motor. Port Init must already have succeeded.
 * Call in foreground; no bus read or angle acquisition occurs here. */
mfoc_result_t mfoc_motor_Start(mfoc_motor_t *motor);
#if MFOC_COMMISSIONING_ENABLE
/** @brief Open a reserved power stage for one witnessed pulse level.
 * Check bus readiness before reservation. After claim, any startup
 * failure aborts the pulse, including a refusal before staging. */
mfoc_result_t mfoc_motor_StartCommissioning(mfoc_motor_t *motor,
                                           mfoc_comm_pulse_t *pulse);
#endif

#if MFOC_IDENTIFICATION_ENABLE
/** @brief Start a Motor-owned, foreground-polled identification from IDLE.
 * @param motor Stopped instance without a fault or pending experiment.
 * @param operation Resistance, electrical, flux or inertia experiment.
 * @return Validation or PWM status. On failure the previous result survives.
 * @note Serialized foreground call. Poll Motor Run and cancel with Stop.
 * During startup a hardware failure still latches Motor's PWM fault. */
mfoc_result_t mfoc_motor_StartIdentification(mfoc_motor_t *motor,
    mfoc_identification_operation_t operation);

/** @brief Copy the model from the latest successfully completed experiment.
 * @param motor Valid Motor instance. @param params Destination in Motor PU.
 * @return OK on completion or INVALID_STATE without changing the output.
 * @note Read in foreground after Motor Run finishes. The result survives a
 * PWM shutdown failure and can be consumed independently of Motor status. */
mfoc_result_t mfoc_motor_GetIdentificationResult(const mfoc_motor_t *motor,
    mfoc_motor_params_t *params);
#endif

/** @brief Disable PWM, clear command/integrals and retain any fault latch.
 * @param motor Initialized instance. @return Shutdown/reset status.
 * @note Foreground or control ISR; no waits.
 * Foreground callers serialize control changes. Idempotent in IDLE. */
mfoc_result_t mfoc_motor_Stop(mfoc_motor_t *motor);

/** @brief Select current mode and accept a dq command within i_max.
 * @param motor IDLE/RUNNING instance. @param ref Finite current in I/Ibase.
 * @return Status; rejection leaves the previous command intact.
 * @note Selects current mode while IDLE. While RUNNING, only update a
 * current-mode Motor from its control ISR; this function masks no IRQ.
 * An armed identification owns the reference until its stage is released. */
mfoc_result_t mfoc_motor_SetCurrent(mfoc_motor_t *motor,
                                   const mfoc_dq_t *ref);

/** @brief Update Core's bus coefficients without resetting PI.
 * @param motor IDLE/RUNNING instance. @param bus Positive Vdc/Vbase.
 * @return Status; rejected updates retain the previous coefficients.
 * @note Call in the control ISR, or in foreground only while IDLE.
 * Caller must handle invalid measured voltage through its safety policy. */
mfoc_result_t mfoc_motor_SetBus(mfoc_motor_t *motor, mfoc_scalar_t bus);

/** @brief Poll feedback and service a fixed-field hold.
 * @param motor Valid initialized instance. @return Service/stop status.
 * @note Foreground only; keep calling while idle, running, or aligning.
 * Feedback errors do not block alignment timeout and Stop. */
mfoc_result_t mfoc_motor_Run(mfoc_motor_t *motor);

/** @brief Start fixed electrical angle/current from IDLE.
 * @param motor Valid instance. @param id_pu Positive d-axis PU; iq=0.
 * @param angle_pu Electrical turns in [0,1). @return Startup status.
 * @note At timeout Run reads the selected encoder while holding the field,
 * calibrates electrical zero, then stops. Direction must be configured.
 * Read failure stops and latches a feedback fault; cancellation skips capture. */
mfoc_result_t mfoc_motor_AlignStart(mfoc_motor_t *motor,
    mfoc_scalar_t id_pu, mfoc_scalar_t angle_pu);

/** @brief Hold a fixed field, then ramp a forced electrical angle from IDLE.
 * @param motor Instance with OpenLoop configured.
 * @param speed Nonzero signed electrical PU within speed_max and [-1,1].
 * @param id_pu Positive forced-frame d current within i_max; iq remains zero.
 * @return Command/start status. Existing Stop cancels hold or rotation.
 * @note Encoder/SMO remain observational; no zero capture or SMO takeover.
 * The initial hold lasts MFOC_MOTOR_ALIGN_TIME_MS, serviced by Run. */
mfoc_result_t mfoc_motor_OpenLoopStart(mfoc_motor_t *motor,
    mfoc_scalar_t speed, mfoc_scalar_t id_pu);

/** @brief Hold a fixed field, ramp, acquire feedback and blend to speed FOC.
 * @param motor IDLE instance with OpenLoop and speed PI configured.
 * @param speed Signed electrical speed PU. @param current Current amplitude PU.
 * @return Command/start status. Requires SMO, Flux or FLOAT EKF, with HFI off.
 * @note Run ends the hold. Step adjusts startup Iq and blends the angle. */
mfoc_result_t mfoc_motor_SensorlessStart(mfoc_motor_t *motor,
    mfoc_scalar_t speed, mfoc_scalar_t current);

/** @brief Reset HFI and start the Motor with zero current reference.
 * @param motor IDLE instance with HFI enabled and HFI or POSITION selected.
 * @return INVALID_STATE for a conflicting experiment or unsupported backend,
 * before changing HFI state or starting PWM. Otherwise startup status. */
mfoc_result_t mfoc_motor_HfiStart(mfoc_motor_t *motor);

/** @brief Select speed mode and set a bounded electrical-speed reference.
 * @param motor IDLE or speed-mode RUNNING instance with nonzero speed_divider
 * and no identification stage owning the reference.
 * @param ref Electrical speed PU.
 * @return Command status; rejection retains the previous reference. */
mfoc_result_t mfoc_motor_SetSpeed(mfoc_motor_t *motor, mfoc_scalar_t ref);

/** @brief Run one complete current-sampling and control cycle.
 * @param motor Initialized instance. @return Sampling/control/PWM status.
 * @note Control ISR only, one call per completed current frame. A single
 * RUNNING check precedes current read, Clarke, feedback, optional speed PI,
 * Core, and PWM submission. Idle/fault calls consume no frame. Runtime
 * failures Trip Motor. Successful PWM submission publishes the interval's
 * model voltage for the next current sample, including direct-voltage stages.
 * Forced startup treats observer status as diagnostic. HFI acquisition runs
 * both current PIs at zero dq reference and freezes speed control. Feedback
 * failures in normal control/acquisition Trip, as do sampling/PWM errors. */
mfoc_result_t mfoc_motor_Step(mfoc_motor_t *motor);

/** @brief Read the published bus sample and update Core coefficients.
 * @param motor IDLE/RUNNING instance. @return Sampling/update status.
 * @note Does not wait for an ADC conversion. Call at the desired cadence,
 * in the control ISR while RUNNING, or in foreground while IDLE. */
mfoc_result_t mfoc_motor_UpdateBus(mfoc_motor_t *motor);

/** @brief Disable PWM immediately and latch a nonzero set of fault bits.
 * @param motor Initialized instance. @param faults Cause bits.
 * @return Shutdown status; failure also latches PWM fault.
 * @note Call from the control ISR, or while stopped. Does not reset Core;
 * ClearFault resets it before another start is permitted. */
mfoc_result_t mfoc_motor_Trip(mfoc_motor_t *motor, uint32_t faults);

/** @brief Shut down, reset PI and recover software FAULT to IDLE.
 * @param motor Faulted instance. @return Status; failure retains fault.
 * @note Foreground only. Caller confirms external fault causes are gone.
 * Never automatically restarts; clear the physical latch in the adapter. */
mfoc_result_t mfoc_motor_ClearFault(mfoc_motor_t *motor);

/** @brief Read state and fault bits without interrupt masking.
 * @param motor Valid instance. @param status Valid snapshot destination.
 * @return None. @note Fields are not an atomic pair across ISR updates. */
void mfoc_motor_GetStatus(const mfoc_motor_t *motor,
                          mfoc_motor_status_t *status);

#endif
