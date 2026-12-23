/**
 * @file mfoc_motor.c
 * @brief Motor lifecycle and current-loop control.
 * @author wyxun
 * @date 2026-10-20
 */
#include "mfoc_motor.h"
#include "mfoc_feedback_internal.h"
#if MFOC_IDENTIFICATION_ENABLE
#include "mfoc_identification_internal.h"
#endif
#include "mfoc_port.h"
#if MFOC_COMMISSIONING_ENABLE
#include <mfoc_port_comm.h>
#endif
#include "mfoc_transform.h"
#include "mfoc_sensorless_start_config.h"
#include "mfoc_modulation.h"
#include <stddef.h>
#include <string.h>

/* The bound Port distinguishes the owner's reservation from a different
 * Motor's stage. With commissioning disabled there is no shared arbiter. */
static inline bool _mfoc_motor_StageReserved(const mfoc_motor_t *motor)
{
#if MFOC_COMMISSIONING_ENABLE
    return mfoc_port_commissioning_guard(motor) != MFOC_COMM_GATE_FREE;
#else
    (void)motor;
    return false;
#endif
}

static inline bool _mfoc_motor_ForeignStage(const mfoc_motor_t *motor)
{
#if MFOC_COMMISSIONING_ENABLE
    return mfoc_port_commissioning_guard(motor) == MFOC_COMM_GATE_OTHER;
#else
    (void)motor;
    return false;
#endif
}

/** @brief Compare a caller-validated finite vector without sqrt.
 * @param x First axis. @param y Second axis. @param limit Positive radius.
 * @return True within the circle; false for out-of-range values. */
static bool _mfoc_motor_InCircle(mfoc_scalar_t x, mfoc_scalar_t y,
                                 mfoc_scalar_t limit)
{
    if (x < -limit || x > limit || y < -limit || y > limit) {
        return false;
    }
#if defined(MFOC_NUMERIC_FLOAT)
    float r2 = limit * limit;
    if (r2 == 0.0f) {
        /* Only subnormal-scale configuration takes this fallback. */
        x /= limit;
        y /= limit;
        return x * x + y * y <= 1.0f;
    }
    return x * x + y * y <= r2;
#else
    /* Axis checks exclude INT32_MIN; two positive squares fit int64. */
    return (int64_t)x * x + (int64_t)y * y <= (int64_t)limit * limit;
#endif
}

/** @brief Trip on a control error, prioritizing a failed physical shutdown.
 * @param motor Instance. @param fault Cause. @param cause Original result.
 * @return Shutdown failure if any; otherwise the original error. */
static mfoc_result_t _mfoc_motor_Fail(mfoc_motor_t *motor,
                                     uint32_t fault, mfoc_result_t cause)
{
    mfoc_result_t rc = mfoc_motor_Trip(motor, fault);
    return rc == MFOC_RESULT_OK ? cause : rc;
}

/** @brief Validate fixed motor constants and initialize owned Core state.
 * @param motor Destination instance. @param cfg Initialization input.
 * @return Validation result; destination is unchanged on failure. */
mfoc_result_t mfoc_motor_Init(mfoc_motor_t *motor,
                             const mfoc_motor_cfg_t *cfg)
{
    if (motor == NULL || cfg == NULL) { return MFOC_RESULT_NULL; }
    if (cfg->current_base_milliamp == 0U ||
        cfg->voltage_base_millivolt == 0U ||
        cfg->electrical_speed_base_hz <= MFOC_ZERO) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
#if MFOC_MOTOR_SW_OVERCURRENT_ENABLE
    const mfoc_scalar_t i_fault = cfg->limits.i_fault;
    if (!mfoc_scalar_is_finite(i_fault) || i_fault < MFOC_ZERO ||
        (i_fault != MFOC_ZERO && i_fault < cfg->limits.i_max)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
#endif
    if (cfg->params.pole_pairs == 0U) { return MFOC_RESULT_INVALID_ARGUMENT; }
#if MFOC_FEEDBACK_ENABLE_HFI
    /* HFI retains its validated compile-time speed conversion. */
    if (cfg->electrical_speed_base_hz !=
        MFOC_SCALAR(MFOC_HFI_SPEED_BASE_HZ)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
#endif
    const mfoc_motor_params_t *p = &cfg->params;
#if defined(MFOC_NUMERIC_FLOAT)
    if (!mfoc_scalar_is_finite(
            2.0f * cfg->limits.i_max * cfg->limits.i_max)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
#endif
    if ((cfg->speed_divider != 0U || cfg->openloop.sample_hz != 0U) &&
        cfg->limits.speed_max <= MFOC_ZERO) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    mfoc_core_t core = {0};
    mfoc_result_t rc = mfoc_core_Init(&core, &cfg->core);
    if (rc != MFOC_RESULT_OK) { return rc; }
    mfoc_feedback_cfg_t feedback_cfg = cfg->feedback;
    feedback_cfg.smo.speed_base_hz = cfg->electrical_speed_base_hz;
    feedback_cfg.flux.speed_base_hz = cfg->electrical_speed_base_hz;
#if MFOC_FEEDBACK_ENABLE_EKF
    feedback_cfg.ekf.speed_base_hz = cfg->electrical_speed_base_hz;
#endif
    mfoc_feedback_prepared_t feedback = {0};
    rc = mfoc_feedback_Prepare(&feedback, &feedback_cfg, p);
    if (rc != MFOC_RESULT_OK) { return rc; }
    mfoc_pi_t speed = {0};
    if (cfg->speed_divider != 0U) {
        if (!mfoc_scalar_is_finite(cfg->limits.speed_max) ||
            cfg->speed.out_min < -cfg->limits.i_max ||
            cfg->speed.out_max > cfg->limits.i_max) {
            return MFOC_RESULT_OUT_OF_RANGE;
        }
        rc = mfoc_pi_Init(&speed, &cfg->speed);
        if (rc != MFOC_RESULT_OK) { return rc; }
    }
    mfoc_openloop_t openloop = {0};
    if (cfg->openloop.sample_hz != 0U) {
        if (cfg->limits.speed_max > MFOC_ONE) {
            return MFOC_RESULT_OUT_OF_RANGE;
        }
        mfoc_openloop_cfg_t openloop_cfg = cfg->openloop;
        openloop_cfg.speed_base_hz = cfg->electrical_speed_base_hz;
        rc = mfoc_openloop_Init(&openloop, &openloop_cfg);
        if (rc != MFOC_RESULT_OK) { return rc; }
    }
    mfoc_sensorless_start_t sensorless = {0};
    rc = mfoc_sensorless_start_Prepare(&sensorless, cfg->openloop.sample_hz,
                                       &cfg->sensorless);
    if (rc != MFOC_RESULT_OK) { return rc; }
    const mfoc_port_cfg_t port_cfg = {
        .current_base_milliamp = cfg->current_base_milliamp,
        .voltage_base_millivolt = cfg->voltage_base_millivolt,
        .electrical_speed_base_hz = cfg->electrical_speed_base_hz,
        .pole_pairs = p->pole_pairs,
    };
    if (_mfoc_motor_StageReserved(motor)) { return MFOC_RESULT_INVALID_STATE; }
    rc = mfoc_port_init(&port_cfg);
    if (rc != MFOC_RESULT_OK) { return rc; }
    uint32_t tick_hz = mfoc_port_tick_frequency();
    if (tick_hz == 0U) { return MFOC_RESULT_INVALID_STATE; }
    /* After Port accepts, install only the prepared state. This avoids a
     * stack copy of experiment workspace, telemetry and HFI sample history. */
    memset(motor, 0, sizeof(*motor));
    motor->core = core;
    mfoc_feedback_InitPrepared(&motor->feedback, &feedback, &feedback_cfg);
    motor->speed = speed;
    motor->speed_divider = cfg->speed_divider;
    motor->openloop = openloop;
    motor->sensorless_start = sensorless;
#if MFOC_IDENTIFICATION_ENABLE
    motor->identification.timing_mismatch =
        cfg->electrical_speed_base_hz !=
            MFOC_SCALAR(MFOC_IDENTIFICATION_SPEED_BASE_HZ) ||
        (cfg->openloop.sample_hz != 0U &&
         cfg->openloop.sample_hz != MFOC_IDENTIFICATION_SAMPLE_HZ);
#endif
    motor->params = cfg->params;
    motor->limits = cfg->limits;
    motor->mode = MFOC_MOTOR_MODE_CURRENT;
    motor->irq_result = MFOC_RESULT_INVALID_STATE;
    const uint32_t align_ms = cfg->align_time_ms != 0U ? cfg->align_time_ms :
        MFOC_MOTOR_ALIGN_TIME_MS;
    motor->hold_ticks = ((mfoc_tick_t)tick_hz * align_ms + 999U) / 1000U;
    motor->state = MFOC_MOTOR_IDLE;
    return MFOC_RESULT_OK;
}

/** @brief Invalidate telemetry and initialize the next neutral interval. */
static inline void _mfoc_motor_ResetOutputs(mfoc_motor_t *motor)
{
#if MFOC_MOTOR_SW_OVERCURRENT_ENABLE
    motor->i_fault_count = 0U;
#endif
    motor->previous_core_output_valid = false;
    motor->previous_voltage_ab_valid = false;
#if MFOC_PWM_PRELOAD_DELAY
    motor->previous_voltage_ab = (mfoc_ab_t){0};
    motor->preloaded_voltage_ab = (mfoc_ab_t){0};
#if MFOC_IDENTIFICATION_ENABLE
    motor->previous_excitation = MFOC_IDENTIFICATION_EXCITATION_NONE;
    motor->preloaded_excitation = MFOC_IDENTIFICATION_EXCITATION_NONE;
#endif
#endif
}

/** @brief Only an ordinary claim can be released without aborting a pulse. */
static mfoc_result_t _mfoc_motor_Blocked(mfoc_motor_t *motor, bool pulse)
{
    if (pulse) {
        return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_PWM,
                                MFOC_RESULT_SAFETY);
    }
#if MFOC_COMMISSIONING_ENABLE
    if (mfoc_port_commissioning_fault(motor) != MFOC_COMM_NO_ABORT) {
        return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_EXTERNAL,
                                MFOC_RESULT_SAFETY);
    }
    /* START_BLOCKED witnesses closed gates without a shutdown request. */
    const mfoc_result_t rc = mfoc_port_commissioning_closed(
        motor, MFOC_COMM_NO_ABORT, MFOC_RESULT_OK);
    if (rc != MFOC_RESULT_OK) {
        return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_PWM, rc);
    }
#endif
    motor->state = MFOC_MOTOR_IDLE;
    return MFOC_RESULT_START_BLOCKED;
}

/** @brief Start neutral PWM after the command has validated the idle Motor. */
static mfoc_result_t _mfoc_motor_StartPwm(mfoc_motor_t *motor, bool pulse)
{
    const mfoc_result_t reset = mfoc_core_Reset(&motor->core);
    if (reset != MFOC_RESULT_OK) {
        return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_PWM, reset);
    }
    const mfoc_uvw_t neutral = {MFOC_HALF, MFOC_HALF, MFOC_HALF};
    _mfoc_motor_ResetOutputs(motor);
#if defined(MFOC_PORT_IRQ_DURING_START) && MFOC_PORT_IRQ_DURING_START
    /* The first control IRQ may publish output before the Port returns. */
    motor->state = MFOC_MOTOR_RUNNING;
#endif
    const mfoc_result_t rc = mfoc_port_pwm_start(&neutral);
    if (motor->state == MFOC_MOTOR_FAULT || motor->faults != 0U) {
        /* Trip owns shutdown and its failure bits, even on a Port error. */
        return MFOC_RESULT_SAFETY;
    }
    if (rc == MFOC_RESULT_START_BLOCKED) {
        return _mfoc_motor_Blocked(motor, pulse);
    }
    if (rc != MFOC_RESULT_OK) {
        return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_PWM, rc);
    }
#if !defined(MFOC_PORT_IRQ_DURING_START) || !MFOC_PORT_IRQ_DURING_START
    motor->state = MFOC_MOTOR_RUNNING;
#endif
    return MFOC_RESULT_OK;
}

#if MFOC_COMMISSIONING_ENABLE
/* The Port publishes ownership and arms its independent shutdown before
 * pwm_start can let the first control IRQ preempt this foreground call. */
static mfoc_result_t _mfoc_motor_ClaimPwm(mfoc_motor_t *motor,
                                         mfoc_comm_pulse_t *pulse)
{
    mfoc_result_t rc = mfoc_port_commissioning_claim(motor, pulse);
    if (rc != MFOC_RESULT_OK) { return rc; }
    rc = _mfoc_motor_StartPwm(motor, pulse != NULL);
    if (rc == MFOC_RESULT_OK && pulse &&
        mfoc_port_commissioning_fault(motor) != MFOC_COMM_NO_ABORT) {
        return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_EXTERNAL, MFOC_RESULT_SAFETY);
    }
    return rc;
}
#else
#define _mfoc_motor_ClaimPwm(motor, pulse) _mfoc_motor_StartPwm(motor, false)
#endif

/** @brief An existing hold or identification owns the next startup. */
static inline bool _mfoc_motor_OutputReserved(const mfoc_motor_t *motor)
{
#if MFOC_IDENTIFICATION_ENABLE
    if (mfoc_identification_OwnsControl(&motor->identification)) { return true; }
#endif
    return motor->hold_active || _mfoc_motor_StageReserved(motor);
}

/** @brief Start with the HFI policy for the owner of this run. */
mfoc_result_t mfoc_motor_Start(mfoc_motor_t *motor)
{
    if (motor->state != MFOC_MOTOR_IDLE || motor->faults != 0U ||
        _mfoc_motor_StageReserved(motor)) {
        return MFOC_RESULT_INVALID_STATE;
    }
#if MFOC_IDENTIFICATION_ENABLE
    mfoc_identification_t *id = &motor->identification;
    if (mfoc_identification_OwnsControl(id)) {
        if (id->state != MFOC_IDENTIFICATION_RUNNING ||
            motor->limits.i_max <= MFOC_ZERO) {
            return MFOC_RESULT_INVALID_STATE;
        }
        if (motor->limits.i_max < id->current_limit) {
            id->current_limit = motor->limits.i_max;
        }
        if (motor->limits.speed_max > MFOC_ZERO &&
            motor->limits.speed_max < id->speed_limit) {
            id->speed_limit = motor->limits.speed_max;
        }
        if ((id->operation == MFOC_IDENTIFICATION_FLUX ||
             id->operation == MFOC_IDENTIFICATION_INERTIA) &&
            (id->speed_limit < MFOC_IDENTIFICATION_SPEED_MIN_PU ||
             id->current_limit <
                 MFOC_SCALAR(MFOC_IDENTIFICATION_ROTATION_CURRENT_MIN))) {
            return MFOC_RESULT_OUT_OF_RANGE;
        }
    }
#endif
#if MFOC_FEEDBACK_ENABLE_HFI
    /* Align and forced rotation both start in their fixed-angle hold. */
    const uint8_t previous_hfi = motor->feedback.hfi_mode;
    mfoc_feedback_PrepareHfi(&motor->feedback, !_mfoc_motor_OutputReserved(motor));
#endif
    const mfoc_result_t rc = _mfoc_motor_ClaimPwm(motor, NULL);
#if MFOC_FEEDBACK_ENABLE_HFI
    if (rc != MFOC_RESULT_OK) {
        motor->feedback.hfi_mode = previous_hfi;
    }
#endif
    return rc;
}

#if MFOC_COMMISSIONING_ENABLE
mfoc_result_t mfoc_motor_StartCommissioning(mfoc_motor_t *motor,
                                           mfoc_comm_pulse_t *pulse)
{
    if (!motor || !pulse) { return MFOC_RESULT_NULL; }
    if (motor->state != MFOC_MOTOR_IDLE || motor->faults || motor->hold_active ||
        motor->openloop_active || motor->sensorless_start.state != MFOC_SENSORLESS_START_NONE ||
        pulse->state != MFOC_COMM_COOL || !pulse->gates_closed || pulse->stop_failed ||
        mfoc_port_commissioning_guard(motor) != MFOC_COMM_GATE_RESERVED) {
        return MFOC_RESULT_INVALID_STATE;
    }
#if MFOC_IDENTIFICATION_ENABLE
    if (mfoc_identification_OwnsControl(&motor->identification)) {
        return MFOC_RESULT_INVALID_STATE;
    }
#endif
    return _mfoc_motor_ClaimPwm(motor, pulse);
}
#endif

/** @brief Immediately latch fault and request shutdown, including repeats.
 * @param motor Instance. @param faults Nonzero cause bits.
 * @return Physical shutdown status. */
mfoc_result_t mfoc_motor_Trip(mfoc_motor_t *motor, uint32_t faults)
{
    if (_mfoc_motor_ForeignStage(motor)) { return MFOC_RESULT_INVALID_STATE; }
    /* Close the Step gate before updating the shared fault latch/history. */
    motor->state = MFOC_MOTOR_FAULT;
    motor->faults |= faults;
    _mfoc_motor_ResetOutputs(motor);
    motor->current_cmd = (mfoc_dq_t){0};
    mfoc_sensorless_start_Stop(&motor->sensorless_start);
    motor->openloop_active = false;
    mfoc_openloop_Reset(&motor->openloop, (mfoc_angle_t){0U});
    mfoc_result_t rc = mfoc_port_pwm_stop();
#if MFOC_COMMISSIONING_ENABLE
    mfoc_comm_abort_t cause = (faults & MFOC_MOTOR_FAULT_OVERCURRENT) ?
        MFOC_COMM_OVERCURRENT : (faults & MFOC_MOTOR_FAULT_SAMPLE) ?
        MFOC_COMM_SAMPLE : MFOC_COMM_PORT_FAULT;
    if (mfoc_port_commissioning_fault(motor) != MFOC_COMM_NO_ABORT) {
        motor->faults |= MFOC_MOTOR_FAULT_EXTERNAL;
    }
    rc = mfoc_port_commissioning_closed(motor, cause, rc);
#endif
    if (rc != MFOC_RESULT_OK) {
        motor->faults |= MFOC_MOTOR_FAULT_PWM;
    }
    return rc;
}

static void _mfoc_motor_ResetCommands(mfoc_motor_t *motor)
{
    motor->current_cmd = (mfoc_dq_t){0};
    motor->hold_active = false;
    motor->hold_started = 0U;
    mfoc_sensorless_start_Stop(&motor->sensorless_start);
    motor->openloop_active = false;
    mfoc_openloop_Reset(&motor->openloop, (mfoc_angle_t){0U});
    motor->speed_ref = MFOC_ZERO;
    motor->speed_count = 0U;
    motor->mode = MFOC_MOTOR_MODE_CURRENT;
}

/** @brief Stop PWM and reset control while preserving fault history.
 * @param motor Instance. @return Shutdown or reset status. */
#if MFOC_COMMISSIONING_ENABLE
static mfoc_result_t _mfoc_motor_Close(mfoc_motor_t *motor, mfoc_comm_abort_t reason)
#else
mfoc_result_t mfoc_motor_Stop(mfoc_motor_t *motor)
#endif
{
    if (motor == NULL) { return MFOC_RESULT_NULL; }
    if (motor->state == MFOC_MOTOR_UNINITIALIZED || _mfoc_motor_ForeignStage(motor)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    /* Prevent a preempting control ISR from entering Core during reset. */
    motor->state = motor->faults != 0U ?
        MFOC_MOTOR_FAULT : MFOC_MOTOR_IDLE;
#if MFOC_COMMISSIONING_ENABLE
    mfoc_comm_pulse_t *pulse = mfoc_port_commissioning_active(motor);
#endif
    mfoc_result_t rc = mfoc_port_pwm_stop();
#if MFOC_COMMISSIONING_ENABLE
    rc = mfoc_port_commissioning_closed(motor, reason, rc);
#endif
#if MFOC_IDENTIFICATION_ENABLE
    mfoc_identification_Stop(&motor->identification);
#endif
    _mfoc_motor_ResetCommands(motor);
    mfoc_result_t reset = mfoc_core_Reset(&motor->core);
    if (rc != MFOC_RESULT_OK) { motor->faults |= MFOC_MOTOR_FAULT_PWM; }
#if MFOC_COMMISSIONING_ENABLE
    /* Break or the independent deadline can preempt a normal close. */
    mfoc_comm_abort_t cause = mfoc_port_commissioning_fault(motor);
    if (cause != MFOC_COMM_NO_ABORT) {
        if (pulse) { mfoc_comm_PulseAbort(pulse, cause); }
        motor->faults |= MFOC_MOTOR_FAULT_EXTERNAL;
        if (rc == MFOC_RESULT_OK) { rc = MFOC_RESULT_SAFETY; }
    }
#endif
    if (reset != MFOC_RESULT_OK) {
        motor->faults |= MFOC_MOTOR_FAULT_MATH;
        if (rc == MFOC_RESULT_OK) { rc = reset; }
    }
    motor->state = motor->faults != 0U ?
        MFOC_MOTOR_FAULT : MFOC_MOTOR_IDLE;
    _mfoc_motor_ResetOutputs(motor);
    if (motor->speed_divider != 0U) {
        mfoc_result_t speed_reset = mfoc_pi_Reset(&motor->speed);
        if (rc == MFOC_RESULT_OK) { rc = speed_reset; }
    }
    return rc;
}

#if MFOC_COMMISSIONING_ENABLE
mfoc_result_t mfoc_motor_Stop(mfoc_motor_t *motor)
{
    return _mfoc_motor_Close(motor, MFOC_COMM_CANCELLED);
}
#endif

/** @brief Recover software state after physical shutdown.
 * @param motor Instance. @return Recovery status. */
mfoc_result_t mfoc_motor_ClearFault(mfoc_motor_t *motor)
{
    if (motor == NULL) { return MFOC_RESULT_NULL; }
    mfoc_result_t rc = MFOC_RESULT_INVALID_STATE;
    if (motor->state == MFOC_MOTOR_FAULT && !_mfoc_motor_StageReserved(motor)) {
#if MFOC_MOTOR_SW_OVERCURRENT_ENABLE
        motor->i_fault_count = 0U;
#endif
#if MFOC_IDENTIFICATION_ENABLE
        mfoc_identification_Stop(&motor->identification);
#endif
        rc = mfoc_port_pwm_stop();
#if MFOC_COMMISSIONING_ENABLE
        rc = mfoc_port_commissioning_closed(motor, MFOC_COMM_NO_ABORT, rc);
#endif
        if (rc != MFOC_RESULT_OK) {
            motor->faults |= MFOC_MOTOR_FAULT_PWM;
        }
        if (rc == MFOC_RESULT_OK) { rc = mfoc_core_Reset(&motor->core); }
        if (rc == MFOC_RESULT_OK && motor->speed_divider != 0U) {
            rc = mfoc_pi_Reset(&motor->speed);
        }
        if (rc == MFOC_RESULT_OK) {
            _mfoc_motor_ResetCommands(motor);
            motor->faults = 0U;
            motor->state = MFOC_MOTOR_IDLE;
        }
    }
    return rc;
}

/** @brief Check ownership before an external reference command writes state.
 * @param motor Serialized instance. @param state Current lifecycle state.
 * @param mode Requested control mode. @return Whether the command may run. */
static bool _mfoc_motor_CanSetReference(const mfoc_motor_t *motor,
    mfoc_motor_state_t state, mfoc_motor_mode_t mode)
{
    return (state == MFOC_MOTOR_IDLE ||
            (state == MFOC_MOTOR_RUNNING && motor->mode == mode)) &&
           !_mfoc_motor_OutputReserved(motor) && !motor->openloop_active &&
           motor->sensorless_start.state == MFOC_SENSORLESS_START_NONE;
}

/** @brief Validate the current circle before publishing a complete command.
 * @param motor Instance. @param ref Requested dq current.
 * @return OK or rejection; the previous command survives rejection. */
mfoc_result_t mfoc_motor_SetCurrent(mfoc_motor_t *motor,
                                   const mfoc_dq_t *ref)
{
    if (motor == NULL || ref == NULL) { return MFOC_RESULT_NULL; }

    mfoc_motor_state_t state = motor->state;
    if (!_mfoc_motor_CanSetReference(motor, state, MFOC_MOTOR_MODE_CURRENT)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    mfoc_dq_t next = *ref;
    if (!_mfoc_motor_InCircle(next.qD, next.qQ, motor->limits.i_max)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    motor->current_cmd = next;
    if (state == MFOC_MOTOR_IDLE) {
        motor->mode = MFOC_MOTOR_MODE_CURRENT;
    }
    return MFOC_RESULT_OK;
}

/** @brief Forward a serialized bus update to the instance-owned Core.
 * @param motor Instance. @param bus Vdc/Vbase. @return Update status. */
mfoc_result_t mfoc_motor_SetBus(mfoc_motor_t *motor, mfoc_scalar_t bus)
{
    return mfoc_core_SetBus(&motor->core, bus);
}

/** @brief Refresh Core bus coefficients from the published Port sample.
 * @param motor Instance. @return Sampling/update status; bus retained on error.
 * @note Control ISR while RUNNING, or foreground while IDLE. */
mfoc_result_t mfoc_motor_UpdateBus(mfoc_motor_t *motor)
{
    if (motor == NULL) { return MFOC_RESULT_NULL; }

    mfoc_scalar_t bus = MFOC_ZERO;
    mfoc_result_t rc = mfoc_port_bus(&bus);
    if (rc != MFOC_RESULT_OK) { return rc; }
    return mfoc_core_SetBus(&motor->core, bus);
}

/** @brief Service physical position, then Identification or timed startup.
 * @param motor Valid initialized instance. @return Service/stop status. */
mfoc_result_t mfoc_motor_Run(mfoc_motor_t *motor)
{
    mfoc_result_t position_rc = MFOC_RESULT_OK;
#if MFOC_FEEDBACK_ENABLE_POSITION
    position_rc = mfoc_port_position_run();
#if MFOC_FEEDBACK_BACKEND != MFOC_FEEDBACK_POSITION
    /* An observational position source does not gate sensorless control. */
    position_rc = MFOC_RESULT_OK;
#endif
#endif
#if MFOC_IDENTIFICATION_ENABLE
    if (mfoc_identification_OwnsControl(&motor->identification)) {
        mfoc_fsm_rt_t progress = MFOC_FSM_ONGOING;
        if (motor->state == MFOC_MOTOR_RUNNING) {
            progress = mfoc_identification_Run(&motor->identification);
        }
        /* Step may have tripped while the foreground evaluated the stage. */
        if (motor->state == MFOC_MOTOR_FAULT) {
            mfoc_identification_Stop(&motor->identification);
            return MFOC_RESULT_SAFETY;
        }
        if (progress == MFOC_FSM_FAILED) {
            return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_EXTERNAL,
                                    MFOC_RESULT_SAFETY);
        }
        return progress == MFOC_FSM_COMPLETE ? mfoc_motor_Stop(motor) : MFOC_RESULT_OK;
    }
#endif
    /* Run ends the fixed-angle hold; ISR startup budget remains paused. */
    if (motor->hold_active) {
        mfoc_motor_state_t state = motor->state;
        if (state == MFOC_MOTOR_RUNNING &&
            mfoc_port_tick() - motor->hold_started < motor->hold_ticks) {
            return MFOC_RESULT_OK;
        }
        if (state == MFOC_MOTOR_RUNNING &&
            (motor->openloop_active ||
             motor->sensorless_start.state == MFOC_SENSORLESS_START_RAMP)) {
            /* Release OpenLoop ALIGN into its prepared speed ramp. */
            mfoc_openloop_Start(&motor->openloop);
            motor->hold_active = false;
            return MFOC_RESULT_OK;
        }
        /* Capture physical position zero before releasing the held field. */
#if MFOC_FEEDBACK_ENABLE_POSITION
        mfoc_result_t calibration = state == MFOC_MOTOR_RUNNING ?
            mfoc_port_position_calibrate_zero(motor->openloop.angle) :
            MFOC_RESULT_OK;
#else
        mfoc_result_t calibration = MFOC_RESULT_OK;
#endif
        mfoc_result_t rc = mfoc_motor_Stop(motor);
        if (rc != MFOC_RESULT_OK) { return rc; }
        if (calibration != MFOC_RESULT_OK) {
            return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_FEEDBACK,
                                    calibration);
        }
        return state == MFOC_MOTOR_FAULT ?
            MFOC_RESULT_SAFETY : MFOC_RESULT_OK;
    }
    return motor->state == MFOC_MOTOR_RUNNING &&
        (motor->openloop_active ||
         motor->sensorless_start.state == MFOC_SENSORLESS_START_RAMP ||
         motor->sensorless_start.state == MFOC_SENSORLESS_START_ACQUIRE) ?
        MFOC_RESULT_OK : position_rc;
}

#if MFOC_IDENTIFICATION_ENABLE
/** @brief Arm and start an experiment while preserving a previous result.
 * @param motor Stopped instance. @param operation Requested experiment.
 * @return Validation or PWM startup status. */
mfoc_result_t mfoc_motor_StartIdentification(mfoc_motor_t *motor,
    mfoc_identification_operation_t operation)
{
    if (motor == NULL) { return MFOC_RESULT_NULL; }
    if (motor->state != MFOC_MOTOR_IDLE || motor->faults != 0U ||
        _mfoc_motor_OutputReserved(motor)) {
        return MFOC_RESULT_INVALID_STATE;
    }

    mfoc_identification_t *id = &motor->identification;
    const mfoc_identification_state_t previous_state = id->state;
    const mfoc_identification_operation_t previous_op = id->operation;
    const uint8_t previous_reason = id->fail_reason;
    const uint8_t previous_stage = id->fail_stage;
    const mfoc_motor_params_t previous_result = id->result;
    mfoc_result_t rc = mfoc_identification_Start(id, &motor->params, operation,
        mfoc_core_GetBus(&motor->core));
    if (rc != MFOC_RESULT_OK) { return rc; }
    rc = mfoc_motor_Start(motor);
    /* An IRQ during enable may already have observed and failed the run. */
    if (rc != MFOC_RESULT_OK && id->state != MFOC_IDENTIFICATION_ERROR) {
        mfoc_identification_Stop(id);
        id->result = previous_result;
        id->operation = previous_op;
        id->fail_reason = previous_reason;
        id->fail_stage = previous_stage;
        id->state = previous_state;
    }
    return rc;
}

/** @brief Read a terminal experiment result even after a bridge fault.
 * @param motor Initialized instance. @param params Result destination.
 * @return Status; no result is written before a successful measurement. */
mfoc_result_t mfoc_motor_GetIdentificationResult(const mfoc_motor_t *motor,
    mfoc_motor_params_t *params)
{
    if (motor == NULL || params == NULL) { return MFOC_RESULT_NULL; }
    return mfoc_identification_GetResult(&motor->identification, params);
}
#endif

#if MFOC_MOTOR_MODEL_UPDATE_ENABLE
/** @brief Commit Motor parameters after Feedback accepts every coefficient. */
mfoc_result_t mfoc_motor_ApplyModel(mfoc_motor_t *motor,
                                   const mfoc_motor_params_t *params)
{
    if (motor == NULL || params == NULL) { return MFOC_RESULT_NULL; }
    if (motor->state != MFOC_MOTOR_IDLE || _mfoc_motor_OutputReserved(motor)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    if (params->pole_pairs != motor->params.pole_pairs) {
        return MFOC_RESULT_INVALID_ARGUMENT;
    }
    mfoc_result_t rc = mfoc_feedback_SetMotorParamModel(&motor->feedback, params);
    if (rc == MFOC_RESULT_OK) { motor->params = *params; }
    return rc;
}
#endif

/** @brief Start HFI injection with a zero current command.
 * @param motor Stopped instance. @return Validation or PWM startup status. */
mfoc_result_t mfoc_motor_HfiStart(mfoc_motor_t *motor)
{
    if (motor == NULL) { return MFOC_RESULT_NULL; }
#if !MFOC_FEEDBACK_ENABLE_HFI || (MFOC_FEEDBACK_BACKEND != MFOC_FEEDBACK_HFI && \
    MFOC_FEEDBACK_BACKEND != MFOC_FEEDBACK_POSITION)
    return MFOC_RESULT_INVALID_STATE;
#else
    if (motor->state != MFOC_MOTOR_IDLE || motor->faults != 0U ||
        _mfoc_motor_OutputReserved(motor)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    const uint8_t previous_hfi = motor->feedback.hfi_mode;
    const mfoc_dq_t command = motor->current_cmd;
    const mfoc_motor_mode_t mode = motor->mode;
    const mfoc_openloop_t loop = motor->openloop;
    mfoc_result_t rc = mfoc_feedback_HfiStart(&motor->feedback);
    if (rc != MFOC_RESULT_OK) { return rc; }
    motor->current_cmd = (mfoc_dq_t){0};
    mfoc_openloop_Reset(&motor->openloop, (mfoc_angle_t){0U});
    motor->mode = MFOC_MOTOR_MODE_CURRENT;
    rc = _mfoc_motor_ClaimPwm(motor, NULL);
    if (rc != MFOC_RESULT_OK) {
        motor->feedback.hfi_mode = previous_hfi;
        if (motor->state == MFOC_MOTOR_IDLE) {
            motor->current_cmd = command;
            motor->mode = mode;
            motor->openloop = loop;
        }
    }
    return rc;
#endif
}

/** @brief Start a prepared alignment, timing it from accepted PWM enable. */
static mfoc_result_t _mfoc_motor_StartHold(mfoc_motor_t *motor,
    const mfoc_openloop_t *loop, mfoc_scalar_t current)
{
    const mfoc_openloop_t previous_loop = motor->openloop;
    const mfoc_motor_mode_t mode = motor->mode;
    /* Fixed Id and speed Iq share storage, including during alignment. */
    const mfoc_scalar_t previous_iq = motor->speed_iq;
    motor->openloop = *loop;
    if (motor->sensorless_start.state != MFOC_SENSORLESS_START_NONE) {
        motor->speed_iq = current;
        motor->mode = MFOC_MOTOR_MODE_CURRENT;
    } else {
        motor->fixed_id = current;
        if (motor->openloop_active) {
            motor->mode = MFOC_MOTOR_MODE_CURRENT;
        }
    }
    motor->hold_active = true;
    mfoc_result_t rc = mfoc_motor_Start(motor);
    if (rc == MFOC_RESULT_OK) {
        motor->hold_started = mfoc_port_tick();
        return rc;
    }
    motor->hold_active = false;
    motor->openloop_active = false;
    mfoc_sensorless_start_Stop(&motor->sensorless_start);
    if (motor->state == MFOC_MOTOR_IDLE) {
        motor->mode = mode;
        motor->openloop = previous_loop;
        motor->speed_iq = previous_iq;
    }
    return rc;
}

/** @brief Start a fixed d-current hold and a signed forced-angle ramp.
 * @param motor Instance. @param speed Electrical PU. @param id_pu Current.
 * @return Validation or startup status. */
mfoc_result_t mfoc_motor_OpenLoopStart(mfoc_motor_t *motor,
    mfoc_scalar_t speed, mfoc_scalar_t id_pu)
{
    if (motor == NULL) { return MFOC_RESULT_NULL; }
    if (motor->state != MFOC_MOTOR_IDLE || _mfoc_motor_OutputReserved(motor)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    if (speed == MFOC_ZERO || !(mfoc_abs(speed) <= motor->limits.speed_max &&
        id_pu > MFOC_ZERO && id_pu <= motor->limits.i_max)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    mfoc_openloop_t loop = motor->openloop;
    mfoc_openloop_Reset(&loop, (mfoc_angle_t){0U});
    mfoc_result_t rc = mfoc_openloop_SetSpeed(&loop, speed);
    if (rc != MFOC_RESULT_OK) { return rc; }
    motor->openloop_active = true;
    return _mfoc_motor_StartHold(motor, &loop, id_pu);
}

/** @brief Prepare sensorless hold and ramp before publishing RUNNING.
 * @param motor Instance. @param speed Electrical PU. @param current Current PU.
 * @return Startup status; adaptation is bounded by the requested current. */
mfoc_result_t mfoc_motor_SensorlessStart(mfoc_motor_t *motor,
    mfoc_scalar_t speed, mfoc_scalar_t current)
{
#if MFOC_FEEDBACK_ENABLE_HFI || \
    (MFOC_FEEDBACK_BACKEND != MFOC_FEEDBACK_SMO && \
     MFOC_FEEDBACK_BACKEND != MFOC_FEEDBACK_FLUX &&                             \
     MFOC_FEEDBACK_BACKEND != MFOC_FEEDBACK_EKF)
    (void)motor;
    (void)speed;
    (void)current;
    return MFOC_RESULT_INVALID_STATE;
#else
    if (motor == NULL) { return MFOC_RESULT_NULL; }
    if (motor->state != MFOC_MOTOR_IDLE || _mfoc_motor_OutputReserved(motor) ||
        motor->speed_divider == 0U) {
        return MFOC_RESULT_INVALID_STATE;
    }
    const mfoc_scalar_t magnitude = mfoc_abs(speed);
    if (!(magnitude >= motor->sensorless_start.handover_min_speed_pu &&
          magnitude <= motor->limits.speed_max &&
          current > MFOC_ZERO && current <= motor->limits.i_max)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    mfoc_scalar_t iq = speed > MFOC_ZERO ? current : -current;
    if (iq < motor->speed.cfg.out_min || iq > motor->speed.cfg.out_max) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    mfoc_openloop_t loop = motor->openloop;
    mfoc_angle_t angle = {speed > MFOC_ZERO ?
        UINT32_C(0xc0000000) : UINT32_C(0x40000000)};
    mfoc_openloop_Reset(&loop, angle);
    mfoc_result_t rc = mfoc_openloop_SetSpeed(&loop, speed);
    if (rc != MFOC_RESULT_OK) { return rc; }
    const mfoc_scalar_t previous_speed = motor->speed_ref;
    const uint16_t previous_count = motor->speed_count;
    motor->speed_ref = speed;
    motor->speed_count = 0U;
    mfoc_sensorless_start_Start(&motor->sensorless_start, speed, current);
    rc = _mfoc_motor_StartHold(motor, &loop, iq);
    if (rc != MFOC_RESULT_OK && motor->state == MFOC_MOTOR_IDLE) {
        motor->speed_ref = previous_speed;
        motor->speed_count = previous_count;
    }
    return rc;
#endif
}

/** @brief Start fixed-angle d-axis current alignment from IDLE.
 * @param motor Instance. @param id_pu Current. @param angle_pu Turns.
 * @return Current-command or startup status. */
mfoc_result_t mfoc_motor_AlignStart(mfoc_motor_t *motor,
    mfoc_scalar_t id_pu, mfoc_scalar_t angle_pu)
{
    if (motor == NULL) { return MFOC_RESULT_NULL; }
    if (motor->state != MFOC_MOTOR_IDLE || _mfoc_motor_OutputReserved(motor)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    if (!(angle_pu >= MFOC_ZERO && angle_pu < MFOC_ONE &&
          id_pu > MFOC_ZERO && id_pu <= motor->limits.i_max)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    mfoc_openloop_t loop = motor->openloop;
    mfoc_openloop_Reset(&loop, mfoc_angle_from_scalar(angle_pu));
    return _mfoc_motor_StartHold(motor, &loop, id_pu);
}

/** @brief Select speed mode while idle or update its running reference.
 * @param motor Instance. @param ref Electrical speed PU.
 * @return Command status. */
mfoc_result_t mfoc_motor_SetSpeed(mfoc_motor_t *motor,
                                  mfoc_scalar_t ref)
{
    mfoc_motor_state_t state = motor->state;
    if (motor->speed_divider == 0U ||
        !_mfoc_motor_CanSetReference(motor, state, MFOC_MOTOR_MODE_SPEED)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    if (!(ref >= -motor->limits.speed_max && ref <= motor->limits.speed_max)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
#if MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_SMO || \
    MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_FLUX ||                              \
    MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_EKF
    if (state == MFOC_MOTOR_RUNNING &&
        (mfoc_abs(ref) < motor->sensorless_start.run_min_speed_pu ||
         (ref > MFOC_ZERO) != (motor->speed_ref > MFOC_ZERO))) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
#endif
    if (state == MFOC_MOTOR_IDLE) {
        mfoc_result_t rc = mfoc_pi_Reset(&motor->speed);
        if (rc != MFOC_RESULT_OK) { return rc; }
        motor->speed_count = 0U;
        motor->mode = MFOC_MOTOR_MODE_SPEED;
    }
    motor->speed_ref = ref;
    return MFOC_RESULT_OK;
}

/** @brief Select the angle and current reference for the current step.
 * @param motor Instance. @param feedback Current feedback.
 * @param feedback_rc Observer status. @param input Core input to update.
 * @param speed_ticks Zero to freeze, otherwise ticks before PWM commit.
 * @return OK or the error handled by Motor's existing fault path. */
static mfoc_result_t _mfoc_motor_SelectReference(mfoc_motor_t *motor,
    const mfoc_feedback_output_t *feedback, mfoc_result_t feedback_rc,
    mfoc_core_input_t *input, uint16_t *speed_ticks)
{
    uint16_t count = motor->speed_count;
    if (motor->openloop_active) {
        mfoc_openloop_Step(&motor->openloop);
        input->ref = (mfoc_dq_t){motor->fixed_id, MFOC_ZERO};
        input->angle = motor->openloop.angle;
        return MFOC_RESULT_OK;
    }
    if (motor->sensorless_start.state != MFOC_SENSORLESS_START_NONE) {
        input->ref = (mfoc_dq_t){MFOC_ZERO, motor->speed_iq};
        mfoc_sensorless_input_t ctx = {
            .feedback = feedback, .feedback_rc = feedback_rc,
            .speed_ref = motor->speed_ref, .hold_active = motor->hold_active};
        mfoc_result_t rc = mfoc_sensorless_start_Step(
            &motor->sensorless_start, &motor->openloop, &ctx, input);
        if (rc != MFOC_RESULT_OK) { return rc; }
        motor->speed_iq = input->ref.qQ;
        if (!motor->sensorless_start.captured ||
            motor->sensorless_start.offset != 0) { return MFOC_RESULT_OK; }
        /* Regulate captured speed before requiring it to remain stable. */
        if (motor->mode != MFOC_MOTOR_MODE_SPEED) {
            rc = mfoc_pi_Track(&motor->speed, input->ref.qQ,
                               motor->speed_ref, feedback->speed);
            if (rc != MFOC_RESULT_OK) { return rc; }
            count = motor->speed_divider;
#if MFOC_SMO_STAGGER_SPEED_PI && defined(MFOC_NUMERIC_FIXED) && \
    MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_SMO
            const mfoc_smo_t *smo = &motor->feedback.smo;
            if (count > 1U && count == smo->c.speed_span) {
                /* Feedback has advanced. Seed the first PI step one frame
                 * after a window update, accounting for PWM commit's tick. */
                const uint16_t phase = smo->speed_count;
                count = phase == 0U ? 1U : (uint16_t)(count - phase + 1);
            }
#endif
            motor->mode = MFOC_MOTOR_MODE_SPEED;
        }
        if (ctx.complete) {
            mfoc_sensorless_start_Stop(&motor->sensorless_start);
        }
    }
    if (feedback_rc != MFOC_RESULT_OK) { return feedback_rc; }
#if MFOC_FEEDBACK_ENABLE_HFI
    if (feedback->acquiring) {
        input->ref = (mfoc_dq_t){0};
        return MFOC_RESULT_OK;
    }
#endif
    if (motor->mode == MFOC_MOTOR_MODE_SPEED) {
        if (count == 0U) {
            mfoc_pi_Step(&motor->speed, motor->speed_ref, feedback->speed,
                         &motor->speed_iq);
            count = motor->speed_divider;
        }
        input->ref = (mfoc_dq_t){MFOC_ZERO, motor->speed_iq};
        *speed_ticks = count;
    } else {
        input->ref = motor->current_cmd;
    }
    return MFOC_RESULT_OK;
}

/** @brief Detect consecutive phase samples outside the configured bounds.
 * @param motor Running instance. @param current Fresh sample in I/Ibase.
 * @return OK or the fault status from closing the phase outputs. */
static inline mfoc_result_t _mfoc_motor_CheckOvercurrent(mfoc_motor_t *motor,
    const mfoc_uvw_t *current)
{
#if MFOC_MOTOR_SW_OVERCURRENT_ENABLE
    const mfoc_scalar_t limit = motor->limits.i_fault;
    if (limit == MFOC_ZERO) { return MFOC_RESULT_OK; }
    /* Signed bounds also detect INT32_MIN at the largest FIXED threshold. */
    const mfoc_scalar_t lower = -limit;
    if (current->qU < lower || current->qU > limit ||
        current->qV < lower || current->qV > limit ||
        current->qW < lower || current->qW > limit) {
        const uint32_t count = (uint32_t)motor->i_fault_count + 1U;
        if (count >= motor->limits.i_fault_samples) {
#if MFOC_IDENTIFICATION_ENABLE
            mfoc_identification_Fail(&motor->identification,
                MFOC_IDENTIFICATION_FAIL_OVERCURRENT);
#endif
            return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_OVERCURRENT,
                                    MFOC_RESULT_SAFETY);
        }
        motor->i_fault_count = (uint16_t)count;
    } else {
        motor->i_fault_count = 0U;
    }
#else
    (void)motor;
    (void)current;
#endif
    return MFOC_RESULT_OK;
}

static inline mfoc_result_t _mfoc_motor_CommitPwm(mfoc_motor_t *motor,
                                                 const mfoc_uvw_t *duty)
{
    mfoc_result_t rc = mfoc_port_pwm(duty);
    return rc == MFOC_RESULT_OK ? rc : _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_PWM, rc);
}

#if MFOC_COMMISSIONING_ENABLE
static inline mfoc_result_t _mfoc_motor_CommStep(mfoc_motor_t *motor,
    mfoc_comm_pulse_t *pulse, const mfoc_uvw_t *current)
{
    mfoc_uvw_t duty;
    mfoc_comm_action_t action = mfoc_comm_PulseStep(pulse, current, &duty);
    if (action == MFOC_COMM_CLOSE) { return _mfoc_motor_Close(motor, MFOC_COMM_NO_ABORT); }
    if (action == MFOC_COMM_TRIP) {
        uint32_t fault = pulse->reason == MFOC_COMM_OVERCURRENT ?
            MFOC_MOTOR_FAULT_OVERCURRENT : MFOC_MOTOR_FAULT_EXTERNAL;
        return _mfoc_motor_Fail(motor, fault, MFOC_RESULT_SAFETY);
    }
    return _mfoc_motor_CommitPwm(motor, &duty);
}
#endif

/* Consume a protected or diagnostic frame before normal control. The
 * sample result travels with the frame so a prior board latch wins. */
static inline bool _mfoc_motor_ConsumeFrame(mfoc_motor_t *motor,
    const mfoc_uvw_t *current, mfoc_result_t *rc)
{
#if MFOC_COMMISSIONING_ENABLE
    mfoc_comm_pulse_t *pulse = mfoc_port_commissioning_active(motor);
    if (mfoc_port_commissioning_fault(motor) != MFOC_COMM_NO_ABORT) {
        *rc = _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_EXTERNAL, MFOC_RESULT_SAFETY);
        return true;
    }
#endif
    if (*rc != MFOC_RESULT_OK) {
        *rc = _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_SAMPLE, *rc);
        return true;
    }
    *rc = _mfoc_motor_CheckOvercurrent(motor, current);
    if (*rc != MFOC_RESULT_OK) { return true; }
#if MFOC_COMMISSIONING_ENABLE
    if (pulse) {
        *rc = _mfoc_motor_CommStep(motor, pulse, current);
        return true;
    }
#endif
    return false;
}

/** @brief Sample current, execute control, and submit the resulting PWM.
 * @param motor Initialized instance. @return Sampling/control/PWM status.
 * @note Feedback and identification consume i[k] and the voltage over
 * [k-1,k). The command source is u[k-2] on a top-update preload target.
 * One RUNNING gate precedes all processing; history updates after PWM. */
mfoc_result_t mfoc_motor_Step(mfoc_motor_t *motor)
{
    if (motor == NULL) { return MFOC_RESULT_NULL; }
    if (motor->state != MFOC_MOTOR_RUNNING) {
        return MFOC_RESULT_INVALID_STATE;
    }
    mfoc_uvw_t current;
    mfoc_result_t rc = mfoc_port_current(&current);
    if (_mfoc_motor_ConsumeFrame(motor, &current, &rc)) { return rc; }
    mfoc_core_input_t core_input;
    mfoc_clarke(current.qU, current.qV, current.qW, &core_input.i);

    const mfoc_ab_t *u_ab_previous = motor->previous_voltage_ab_valid ?
        &motor->previous_voltage_ab : NULL;
#if MFOC_IDENTIFICATION_ENABLE
    mfoc_identification_frame_t frame =
        mfoc_identification_BeginFrame(&motor->identification);
#if MFOC_PWM_PRELOAD_DELAY
    uint8_t excitation = MFOC_IDENTIFICATION_EXCITATION_NONE;
#endif
#endif
    /* Core fills its output; direct voltage publishes only duty and bus. */
    mfoc_core_output_t output;
    uint16_t speed_ticks = 0U;
#if MFOC_IDENTIFICATION_ENABLE
    if (frame.control != MFOC_IDENTIFICATION_CONTROL_INACTIVE) {
        mfoc_identification_output_t request;
        const mfoc_identification_input_t sample = {
            .i_ab_k = &core_input.i,
            .u_ab_previous = u_ab_previous,
#if MFOC_PWM_PRELOAD_DELAY
            .active_excitation = motor->preloaded_excitation,
            .applied_excitation = motor->previous_excitation,
#endif
        };
        frame.control = mfoc_identification_StepFrame(
            &motor->identification, frame, &sample, &request);
#if MFOC_PWM_PRELOAD_DELAY
        if (motor->identification.state == MFOC_IDENTIFICATION_ERROR) {
            /* Neutral preload cannot cancel the pulse already in flight. */
            return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_EXTERNAL,
                                    MFOC_RESULT_SAFETY);
        }
        excitation = request.excitation;
#endif

        if (frame.control == MFOC_IDENTIFICATION_CONTROL_VOLTAGE) {
            mfoc_svpwm(&request.modulation_ab, &output.duty);
            output.bus = mfoc_core_GetBus(&motor->core);
        } else {
            /* VIRTUAL: the algorithm owns the current target and angle. */
            core_input.u_inject_ab = (mfoc_ab_t){0};
            core_input.ref = request.i_ref;
            core_input.angle = request.angle;
            mfoc_core_Step(&motor->core, &core_input, &output);
        }
    } else
#endif
    {
        if (motor->hold_active && !motor->openloop_active &&
            motor->sensorless_start.state == MFOC_SENSORLESS_START_NONE) {
            core_input.ref = (mfoc_dq_t){motor->fixed_id, MFOC_ZERO};
            core_input.angle = motor->openloop.angle;
            core_input.u_inject_ab = (mfoc_ab_t){0};
        } else {
            mfoc_feedback_output_t feedback = {0};
            mfoc_feedback_input_t feedback_input = {
                .i_ab_k = &core_input.i, .u_ab_previous = u_ab_previous};
            rc = mfoc_feedback_Step(&motor->feedback, &feedback_input,
                                    &feedback);
            core_input.angle = feedback.angle;
            core_input.u_inject_ab = feedback.u_inject_ab;
            rc = _mfoc_motor_SelectReference(motor, &feedback, rc,
                                             &core_input, &speed_ticks);
            if (rc != MFOC_RESULT_OK) {
                return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_FEEDBACK, rc);
            }
        }
        mfoc_core_Step(&motor->core, &core_input, &output);
    }
    rc = _mfoc_motor_CommitPwm(motor, &output.duty);
    if (rc != MFOC_RESULT_OK) { return rc; }
#if MFOC_PWM_PRELOAD_DELAY
    /* The Port accepted this write in the current frame. The previous
     * preload is active now and will finish at the next sample. Convert
     * the new duty once, with the bus snapshot that produced it. */
    motor->previous_voltage_ab = motor->preloaded_voltage_ab;
#if MFOC_IDENTIFICATION_ENABLE
    motor->previous_excitation = motor->preloaded_excitation;
    motor->preloaded_excitation = excitation;
#endif
    mfoc_ab_t *model_voltage = &motor->preloaded_voltage_ab;
#else
    mfoc_ab_t *model_voltage = &motor->previous_voltage_ab;
#endif
    rc = mfoc_modulation_ModelVoltageAlphaBeta(&output.duty, output.bus,
                                               model_voltage);
    if (rc != MFOC_RESULT_OK) {
        return _mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_MATH, rc);
    }
    motor->previous_voltage_ab_valid = true;
#if MFOC_IDENTIFICATION_ENABLE
    motor->previous_core_output_valid =
        frame.control != MFOC_IDENTIFICATION_CONTROL_VOLTAGE;
    if (motor->previous_core_output_valid) {
        motor->previous_core_output = output;
    }
#else
    motor->previous_core_output = output;
    motor->previous_core_output_valid = true;
#endif
    if (speed_ticks != 0U) {
        motor->speed_count = (uint16_t)(speed_ticks - 1U);
    }
    return MFOC_RESULT_OK;
}

/** @brief Read lifecycle fields without interrupt masking.
 * @param motor Valid instance. @param status Valid destination.
 * @return None. */
void mfoc_motor_GetStatus(const mfoc_motor_t *motor,
                          mfoc_motor_status_t *status)
{
    status->state = motor->state;
    status->faults = motor->faults;
}
