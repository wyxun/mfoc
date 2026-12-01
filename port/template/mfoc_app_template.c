/**
 * @file mfoc_app_template.c
 * @brief Bare-metal Motor integration skeleton.
 * @note Replace board hooks and illustrative values before using a motor.
 */
#include "mfoc_motor.h"

/* Board setup leaves phase gates closed and the control IRQ disabled. ADC
 * triggering and the monotonic clock must already work for Port Init. */
extern mfoc_result_t board_init(void);
extern void board_enable_control_irq(void);
extern bool board_take_adc_frame(void);
extern bool board_bus_update_due(void);
extern bool board_take_current_update(mfoc_dq_t *reference);
extern bool board_take_start_request(mfoc_dq_t *reference);
extern bool board_take_stop_request(void);
extern bool board_take_clear_fault_request(void);
/* Serialize changes while allowing IRQs needed by board startup. */
extern void board_begin_control_change(void);
extern void board_end_control_change(void);
extern mfoc_result_t board_prepare_fault_recovery(void);
extern void board_report_error(mfoc_result_t result);

static mfoc_motor_t motor;
static volatile mfoc_result_t control_result = MFOC_RESULT_OK;

/** @brief Process one complete current frame. @return None.
 * @note Replace the handler name and frame acknowledgement for the target. */
void ADC_IRQHandler(void)
{
    if (board_take_adc_frame() && motor.state == MFOC_MOTOR_RUNNING) {
        mfoc_dq_t reference = {0};
        if (board_take_current_update(&reference)) {
            control_result = mfoc_motor_SetCurrent(&motor, &reference);
            if (control_result != MFOC_RESULT_OK) {
                mfoc_result_t trip = mfoc_motor_Trip(
                    &motor, MFOC_MOTOR_FAULT_EXTERNAL);
                if (trip != MFOC_RESULT_OK) { control_result = trip; }
                return;
            }
        }
        if (board_bus_update_due()) {
            control_result = mfoc_motor_UpdateBus(&motor);
            if (control_result != MFOC_RESULT_OK) {
                mfoc_result_t trip = mfoc_motor_Trip(
                    &motor, MFOC_MOTOR_FAULT_SAMPLE);
                if (trip != MFOC_RESULT_OK) { control_result = trip; }
                return;
            }
        }
        control_result = mfoc_motor_Step(&motor);
    }
}

/** @brief Start with a current command after application authorization.
 * @param ref Current reference in PU. @return Motor command/start status.
 * @note Foreground call, serialized with other control changes. */
mfoc_result_t mfoc_example_Start(const mfoc_dq_t *ref)
{
    mfoc_result_t result = mfoc_motor_SetCurrent(&motor, ref);
    if (result == MFOC_RESULT_OK) {
        result = mfoc_motor_Start(&motor);
    }
    return result;
}

/** @brief Acknowledge an inactive physical fault and clear the Motor fault.
 * @return Board or Motor recovery status.
 * @note Foreground call; an explicit new start is still required. */
mfoc_result_t mfoc_example_ClearFault(void)
{
    mfoc_result_t result = board_prepare_fault_recovery();
    if (result == MFOC_RESULT_OK) {
        result = mfoc_motor_ClearFault(&motor);
    }
    if (result == MFOC_RESULT_OK) {
        control_result = MFOC_RESULT_OK;
    }
    return result;
}

/** @brief Initialize the Motor and poll its foreground service. */
int main(void)
{
    /* Illustrative PU values only. Fill in the actual bases, motor model,
     * current limits and PI gains before using a physical power stage. */
    const mfoc_pi_params_t current_pi = {
        MFOC_SCALAR(0.15f), MFOC_SCALAR(0.005f),
        MFOC_SCALAR(-0.55f), MFOC_SCALAR(0.55f),
        MFOC_SCALAR(-0.50f), MFOC_SCALAR(0.50f)
    };
    const mfoc_motor_cfg_t config = {
        .params = {4U, MFOC_SCALAR(0.1f), MFOC_SCALAR(0.1f),
                   MFOC_SCALAR(0.1f), MFOC_SCALAR(0.1f), MFOC_ZERO},
        .current_base_milliamp = 3000U,
        .voltage_base_millivolt = 24000U,
        .electrical_speed_base_hz = MFOC_SCALAR(400.0f),
        .limits = {.i_max = MFOC_HALF, .speed_max = MFOC_ONE},
        .core = {current_pi, current_pi, MFOC_ONE},
        .openloop = {.sample_hz = MFOC_MOTOR_RUN_FREQ_HZ,
                     .accel = MFOC_HALF},
    };
    mfoc_result_t result = board_init();
    if (result == MFOC_RESULT_OK) {
        result = mfoc_motor_Init(&motor, &config);
    }
    if (result != MFOC_RESULT_OK) {
        board_report_error(result);
        return 1;
    }

    /* Start is an explicit foreground action after a valid current command.
     * For POSITION feedback, align/calibrate the sensor as required first. */
    board_enable_control_irq();
    for (;;) {
        result = mfoc_motor_Run(&motor);
        if (result != MFOC_RESULT_OK) {
            board_report_error(result);
        }
        if (control_result != MFOC_RESULT_OK) {
            board_report_error(control_result);
        }
        mfoc_dq_t reference = {0};
        if (board_take_start_request(&reference)) {
            board_begin_control_change();
            result = mfoc_example_Start(&reference);
            board_end_control_change();
            if (result != MFOC_RESULT_OK) { board_report_error(result); }
        }
        if (board_take_stop_request()) {
            board_begin_control_change();
            result = mfoc_motor_Stop(&motor);
            board_end_control_change();
            if (result != MFOC_RESULT_OK) { board_report_error(result); }
        }
        if (board_take_clear_fault_request()) {
            board_begin_control_change();
            result = mfoc_example_ClearFault();
            board_end_control_change();
            if (result != MFOC_RESULT_OK) { board_report_error(result); }
        }
        /* Live current and bus changes run in the control ISR. */
    }
}
