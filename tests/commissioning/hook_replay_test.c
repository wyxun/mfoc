/** Pre-integration contract replay for the fourth merge (commissioning).
 * Only PulseStep and its session are production code. The scripted binding,
 * Motor decisions and gate/timer events below model the proposed handoff.
 */
#include "mfoc_comm_pulse.h"
#include "mfoc_motor.h"

#include <assert.h>
#include <stddef.h>
#include <stdio.h>

typedef enum { FRAME_OK, FRAME_BOARD_FAULT, FRAME_REJECT, FRAME_CROSS_UEV }
    frame_event_t;
typedef struct {
    mfoc_motor_state_t state;
    mfoc_motor_limits_t limits;
    unsigned over_samples;
    uint32_t faults;
} replay_motor_t;

static replay_motor_t first, second;
static mfoc_comm_pulse_t pulse;
typedef struct {
    replay_motor_t *reserved, *active;
    mfoc_comm_pulse_t *session;
    mfoc_comm_abort_t board_fault;
    unsigned epoch, deadline, adc_deadline;
    unsigned reads, attempts, writes, active_writes, start_irqs, pulse_steps;
    bool open, neutral_loaded, watchdog_armed, in_start, stop_fails, locked;
} replay_port_t;
static replay_port_t port;

static const mfoc_comm_pulse_cfg_t cfg = {
    .level = {MFOC_SCALAR(.02f), MFOC_SCALAR(.04f)}, .levels = 2,
    .current_limit = MFOC_SCALAR(.12f), .settled_current = MFOC_SCALAR(.002f),
    .delta_min = MFOC_SCALAR(.003f), .frame_budget = 100, .cool_frames = 1,
};
static const mfoc_uvw_t zero = {0};
enum { ADC_LOSS_FRAMES = 4U }; /* Neutral-frame replay budget only. */

/* The application binds one commissioning owner to the shared power stage.
 * Other Motor entry points use the same stage admission predicate. */
static bool stage_available(void)
{
    return !port.open && !port.locked && port.board_fault == MFOC_COMM_NO_ABORT;
}

static bool regular_start(replay_motor_t *motor)
{
    if (!stage_available() || port.reserved || motor->state != MFOC_MOTOR_IDLE) {
        return false;
    }
    motor->state = MFOC_MOTOR_RUNNING;
    port.open = true;
    return true;
}

static bool reserve_pulse(replay_motor_t *motor, mfoc_comm_pulse_t *session)
{
    if (motor->state != MFOC_MOTOR_IDLE || !stage_available() || port.reserved) {
        return false;
    }
    if (mfoc_comm_PulseBegin(session, &cfg, true) != MFOC_RESULT_OK) { return false; }
    port.reserved = motor;
    port.session = session;
    return true;
}

static mfoc_result_t close_output(replay_motor_t *motor, uint32_t fault,
                                  mfoc_comm_abort_t reason)
{
    motor->faults |= fault;
    motor->state = motor->faults ? MFOC_MOTOR_FAULT : MFOC_MOTOR_IDLE;
    if (port.stop_fails) {
        port.locked = true;
        motor->faults |= MFOC_MOTOR_FAULT_PWM;
        motor->state = MFOC_MOTOR_FAULT;
        if (reason == MFOC_COMM_NO_ABORT) { reason = MFOC_COMM_STOP_FAILED; }
    } else {
        port.open = false;
    }
    port.watchdog_armed = false;
    port.active = NULL;
    if (reason != MFOC_COMM_NO_ABORT) { mfoc_comm_PulseAbort(port.session, reason); }
    if (port.stop_fails) { mfoc_comm_PulseAbort(port.session, MFOC_COMM_STOP_FAILED); }
    return port.stop_fails ? MFOC_RESULT_IO : MFOC_RESULT_OK;
}

static mfoc_result_t reject_frame(replay_motor_t *motor, uint32_t fault,
                                  mfoc_comm_abort_t reason, mfoc_result_t failure)
{
    const mfoc_result_t stop = close_output(motor, fault, reason);
    return stop == MFOC_RESULT_OK ? failure : stop;
}

static bool motor_over_limit(replay_motor_t *motor, const mfoc_uvw_t *current)
{
    const mfoc_scalar_t limit = motor->limits.i_fault;
    if (!MFOC_MOTOR_SW_OVERCURRENT_ENABLE || limit <= MFOC_ZERO) { return false; }
    const bool high = mfoc_abs(current->qU) > limit ||
        mfoc_abs(current->qV) > limit || mfoc_abs(current->qW) > limit;
    motor->over_samples = high ? motor->over_samples + 1U : 0U;
    const unsigned samples = motor->limits.i_fault_samples;
    return motor->over_samples >= (samples ? samples : 1U);
}

static mfoc_result_t submit(replay_motor_t *motor, const mfoc_uvw_t *duty,
                            unsigned sample_epoch, frame_event_t event)
{
    ++port.attempts;
    if (event == FRAME_CROSS_UEV) { ++port.epoch; }
    if (event == FRAME_REJECT || sample_epoch != port.epoch) {
        port.board_fault = MFOC_COMM_PORT_FAULT;
        return reject_frame(motor, MFOC_MOTOR_FAULT_PWM, port.board_fault,
            event == FRAME_REJECT ? MFOC_RESULT_IO : MFOC_RESULT_SAFETY);
    }
    ++port.writes;
    const bool active = duty->qU != duty->qV || duty->qU != duty->qW;
    if (active) {
        ++port.active_writes;
        port.deadline = sample_epoch + MFOC_PWM_PRELOAD_DELAY + 1U;
    } else {
        port.deadline = 0;
    }
    return MFOC_RESULT_OK;
}

static mfoc_result_t dispatch_frame(replay_motor_t *motor, const mfoc_uvw_t *current,
                         frame_event_t event)
{
    if (port.active != motor || motor->state != MFOC_MOTOR_RUNNING || !port.open) {
        return MFOC_RESULT_INVALID_STATE;
    }
    if (port.in_start) {
        assert(port.reserved == motor && port.session && !port.session->gates_closed);
        assert(port.neutral_loaded && port.watchdog_armed);
        ++port.start_irqs;
    }
    const unsigned sample_epoch = ++port.epoch;
    port.adc_deadline = sample_epoch + ADC_LOSS_FRAMES;
    ++port.reads; /* One attempted sample shared by both overcurrent checks. */
    if (event == FRAME_BOARD_FAULT) { port.board_fault = MFOC_COMM_PORT_FAULT; }
    if (port.board_fault != MFOC_COMM_NO_ABORT) {
        return reject_frame(motor, MFOC_MOTOR_FAULT_EXTERNAL, port.board_fault,
                            MFOC_RESULT_SAFETY);
    }
    if (!current) {
        return reject_frame(motor, MFOC_MOTOR_FAULT_SAMPLE, MFOC_COMM_SAMPLE,
                            MFOC_RESULT_IO);
    }
    if (motor_over_limit(motor, current)) {
        return reject_frame(motor, MFOC_MOTOR_FAULT_OVERCURRENT,
                            MFOC_COMM_OVERCURRENT, MFOC_RESULT_SAFETY);
    }
    ++port.pulse_steps;
    mfoc_uvw_t duty;
    const mfoc_comm_action_t action = mfoc_comm_PulseStep(port.session, current, &duty);
    if (action == MFOC_COMM_WRITE) { return submit(motor, &duty, sample_epoch, event); }
    if (action == MFOC_COMM_CLOSE) { return close_output(motor, 0, MFOC_COMM_NO_ABORT); }

    const mfoc_comm_abort_t reason = port.session->reason;
    const uint32_t fault = reason == MFOC_COMM_OVERCURRENT ?
        MFOC_MOTOR_FAULT_OVERCURRENT : MFOC_MOTOR_FAULT_EXTERNAL;
    return reject_frame(motor, fault, reason, MFOC_RESULT_SAFETY);
}

static mfoc_result_t irq(replay_motor_t *motor, const mfoc_uvw_t *current,
                         frame_event_t event)
{
    const unsigned reads = port.reads, attempts = port.attempts, writes = port.writes;
    const unsigned pulse_steps = port.pulse_steps;
    const mfoc_result_t rc = dispatch_frame(motor, current, event);
    const unsigned frames = rc == MFOC_RESULT_INVALID_STATE ? 0U : 1U;
    assert(port.reads == reads + frames);
    assert(port.writes - writes <= port.attempts - attempts);
    assert(port.attempts - attempts <= port.pulse_steps - pulse_steps);
    assert(port.pulse_steps - pulse_steps <= frames);
    return rc;
}

static mfoc_result_t start_pulse(replay_motor_t *motor, mfoc_comm_pulse_t *session,
                                 const mfoc_uvw_t *current, frame_event_t event)
{
    if (port.reserved != motor || port.session != session || !stage_available() ||
        motor->state != MFOC_MOTOR_IDLE || session->state != MFOC_COMM_COOL ||
        !session->gates_closed) {
        return MFOC_RESULT_INVALID_STATE;
    }
    session->gates_closed = false;
    port.active = motor;
    motor->state = MFOC_MOTOR_RUNNING;
    motor->over_samples = 0;
    port.watchdog_armed = true;
    port.adc_deadline = port.epoch + ADC_LOSS_FRAMES;
    port.neutral_loaded = true;
    port.deadline = 0U;

    /* The Port opens gates only after neutral loads. Its start can be preempted. */
    port.open = true;
    port.in_start = true;
    mfoc_result_t first_frame = irq(motor, current, event);
    port.in_start = false;
    return first_frame;
}

static mfoc_result_t public_stop(replay_motor_t *motor)
{
    if (port.reserved != motor) { return MFOC_RESULT_INVALID_STATE; }
    mfoc_comm_abort_t reason = port.board_fault == MFOC_COMM_NO_ABORT ?
        MFOC_COMM_CANCELLED : port.board_fault;
    return close_output(motor, 0, reason);
}

static void independent_event(unsigned epoch, bool break_asserted)
{
    port.epoch = epoch;
    const bool pulse_expired = port.deadline && epoch >= port.deadline;
    const bool expired = port.watchdog_armed && (pulse_expired ||
                                                epoch >= port.adc_deadline);
    if (break_asserted || expired) {
        port.open = false; /* Hardware event precedes software cleanup. */
        if (port.board_fault == MFOC_COMM_NO_ABORT) {
            port.board_fault = break_asserted ? MFOC_COMM_PORT_FAULT : MFOC_COMM_TIMEOUT;
        }
    }
}

static void service_shutdown(void)
{
    assert(port.active && port.board_fault && !port.open);
    assert(close_output(port.active, MFOC_MOTOR_FAULT_EXTERNAL, port.board_fault) ==
           MFOC_RESULT_OK);
}

static mfoc_result_t finish_level(replay_motor_t *motor, bool have_gate_witness)
{
    if (port.reserved != motor || port.active) { return MFOC_RESULT_INVALID_STATE; }
    const bool closed = have_gate_witness && !port.open;
    mfoc_result_t rc = mfoc_comm_PulseFinishLevel(port.session, closed);
    if (rc != MFOC_RESULT_INVALID_STATE) {
        if (!closed) {
            port.locked = true;
            motor->faults |= MFOC_MOTOR_FAULT_PWM;
            motor->state = MFOC_MOTOR_FAULT;
        }
        else if (port.session->state == MFOC_COMM_DONE ||
                 port.session->state == MFOC_COMM_ABORTED) {
            port.reserved = NULL;
            port.session = NULL;
        }
    }
    return rc;
}

static void reset(void)
{
    port = (replay_port_t){0};
    first = second = (replay_motor_t){.state = MFOC_MOTOR_IDLE};
    pulse = (mfoc_comm_pulse_t){0};
}

static void arm(void)
{
    reset();
    assert(reserve_pulse(&first, &pulse));
}

static void complete_level(void)
{
    for (unsigned k = 0; port.active && k < cfg.frame_budget; ++k) {
        assert(irq(&first, &zero, FRAME_OK) == MFOC_RESULT_OK);
    }
    assert(pulse.state == MFOC_COMM_WAIT_CLOSE && !port.open && !port.active);
    assert(first.state == MFOC_MOTOR_IDLE && port.reserved == &first);
    assert(!pulse.gates_closed);
}

static void submit_active_shot(void)
{
    assert(start_pulse(&first, &pulse, &zero, FRAME_OK) == MFOC_RESULT_OK);
    for (unsigned k = 0; port.active_writes == 0 && k < cfg.frame_budget; ++k) {
        assert(irq(&first, &zero, FRAME_OK) == MFOC_RESULT_OK);
    }
    assert(port.active_writes == 1 && port.open);
}

static void assert_aborted(mfoc_comm_abort_t reason)
{
    assert(pulse.state == MFOC_COMM_ABORTED && pulse.reason == reason);
    assert(pulse.signal == MFOC_COMM_INSUFFICIENT && pulse.level == 0);
    assert(pulse.axis == 0 && pulse.shot == 0);
    assert(!port.active && !port.open && !pulse.gates_closed);
    assert(port.reserved == &first);
    unsigned reads = port.reads, writes = port.writes;
    assert(irq(&first, &zero, FRAME_OK) == MFOC_RESULT_INVALID_STATE);
    assert(port.reads == reads && port.writes == writes);
    assert(finish_level(&first, true) == MFOC_RESULT_SAFETY);
    assert(!port.reserved && pulse.gates_closed && pulse.level == 0);
    assert(start_pulse(&first, &pulse, &zero, FRAME_OK) ==
           MFOC_RESULT_INVALID_STATE);
}

static void ownership_and_close(void)
{
    arm();
    mfoc_comm_pulse_t other = {0};
    assert(!reserve_pulse(&second, &other));
    assert(!regular_start(&first) && !regular_start(&second));
    assert(start_pulse(&second, &pulse, &zero, FRAME_OK) ==
           MFOC_RESULT_INVALID_STATE);
    assert(start_pulse(&first, &other, &zero, FRAME_OK) ==
           MFOC_RESULT_INVALID_STATE);
    assert(!port.open && port.reads == 0 && port.writes == 0);
    assert(start_pulse(&first, &pulse, &zero, FRAME_OK) == MFOC_RESULT_OK);
    assert(port.start_irqs == 1 && port.reads == 1 && port.writes == 1);
    assert(!regular_start(&first) && !regular_start(&second));
    assert(irq(&second, &zero, FRAME_OK) == MFOC_RESULT_INVALID_STATE);
    assert(port.reads == 1 && port.writes == 1);
    assert(finish_level(&first, true) == MFOC_RESULT_INVALID_STATE);
    complete_level();
    assert(!regular_start(&first) && !regular_start(&second));
    assert(finish_level(&second, true) == MFOC_RESULT_INVALID_STATE);
    assert(finish_level(&first, true) == MFOC_RESULT_OK);
    assert(pulse.state == MFOC_COMM_COOL && pulse.level == 1 && pulse.gates_closed);
    assert(port.reserved == &first && !regular_start(&second));
    assert(start_pulse(&first, &pulse, &zero, FRAME_OK) == MFOC_RESULT_OK);
    complete_level();
    assert(finish_level(&first, true) == MFOC_RESULT_OK);
    assert(pulse.state == MFOC_COMM_DONE && pulse.signal == MFOC_COMM_INSUFFICIENT);
    assert(!port.reserved && reserve_pulse(&second, &other));
    assert(port.reserved == &second && port.session == &other);
    assert(!regular_start(&first));
    assert(start_pulse(&second, &other, &zero, FRAME_OK) == MFOC_RESULT_OK);
    assert(port.active == &second && port.start_irqs == 3);
}

static void startup_faults(void)
{
    arm();
    assert(start_pulse(&first, &pulse, NULL, FRAME_BOARD_FAULT) ==
           MFOC_RESULT_SAFETY);
    assert(port.start_irqs == 1 && port.reads == 1 && port.attempts == 0);
    assert(port.pulse_steps == 0);
    assert(first.state == MFOC_MOTOR_FAULT);
    assert_aborted(MFOC_COMM_PORT_FAULT);

    arm();
    assert(start_pulse(&first, &pulse, NULL, FRAME_OK) == MFOC_RESULT_IO);
    assert(port.start_irqs == 1 && port.reads == 1 && port.attempts == 0);
    assert(port.pulse_steps == 0);
    assert(first.faults == MFOC_MOTOR_FAULT_SAMPLE);
    assert_aborted(MFOC_COMM_SAMPLE);

    arm();
    first.limits.i_fault = cfg.current_limit;
    first.limits.i_fault_samples = 3;
    const mfoc_uvw_t at_limit = {.qW = -cfg.current_limit};
    assert(start_pulse(&first, &pulse, &at_limit, FRAME_OK) ==
           MFOC_RESULT_SAFETY);
    assert(first.over_samples == 0 && port.reads == 1 && port.attempts == 0);
    assert(port.pulse_steps == 1);
    assert(first.faults == MFOC_MOTOR_FAULT_OVERCURRENT);
    assert_aborted(MFOC_COMM_OVERCURRENT);
}

static void motor_overcurrent_stays_active(void)
{
    arm();
    first.limits.i_fault = MFOC_SCALAR(.04f);
    first.limits.i_fault_samples = 2;
    const mfoc_uvw_t equal = {.qV = -first.limits.i_fault};
    const mfoc_uvw_t over = {.qV = -MFOC_SCALAR(.05f)};
    assert(start_pulse(&first, &pulse, &over, FRAME_OK) == MFOC_RESULT_OK);
    if (!MFOC_MOTOR_SW_OVERCURRENT_ENABLE) {
        assert(irq(&first, &over, FRAME_OK) == MFOC_RESULT_OK);
        assert(first.over_samples == 0 && port.pulse_steps == 2 && port.writes == 2);
        return;
    }
    assert(first.over_samples == 1 && pulse.state == MFOC_COMM_COOL);
    assert(irq(&first, &equal, FRAME_OK) == MFOC_RESULT_OK);
    assert(first.over_samples == 0);
    assert(irq(&first, &over, FRAME_OK) == MFOC_RESULT_OK);
    assert(first.over_samples == 1 && port.writes == 3);
    assert(irq(&first, &over, FRAME_OK) == MFOC_RESULT_SAFETY);
    assert(first.faults == MFOC_MOTOR_FAULT_OVERCURRENT);
    assert(port.reads == 4 && port.writes == 3 && port.attempts == 3);
    assert(port.pulse_steps == 3);
    assert_aborted(MFOC_COMM_OVERCURRENT);
}

static void invalid_pwm_submissions(void)
{
    for (unsigned late = 0; late < 2; ++late) {
        arm();
        submit_active_shot();
        unsigned reads = port.reads, attempts = port.attempts, writes = port.writes;
        assert(irq(&first, &zero, late ? FRAME_CROSS_UEV : FRAME_REJECT) ==
               (late ? MFOC_RESULT_SAFETY : MFOC_RESULT_IO));
        assert(port.reads == reads + 1 && port.attempts == attempts + 1);
        assert(port.writes == writes && first.faults == MFOC_MOTOR_FAULT_PWM);
        assert_aborted(MFOC_COMM_PORT_FAULT);
        assert(!regular_start(&second));
    }
}

static void independent_gate_shutdown(void)
{
    for (unsigned hardware_break = 0; hardware_break < 2; ++hardware_break) {
        arm();
        submit_active_shot();
        unsigned reads = port.reads, writes = port.writes;
        assert(port.deadline == port.epoch + MFOC_PWM_PRELOAD_DELAY + 1U);
        independent_event(port.deadline - 1U, false);
        assert(port.open);
        independent_event(port.deadline - hardware_break, hardware_break != 0);
        assert(!port.open && port.active == &first && port.reserved == &first);
        assert(pulse.state == MFOC_COMM_WAIT_SAMPLE);
        assert(port.reads == reads && port.writes == writes);
        assert(!regular_start(&second));
        service_shutdown();
        assert(port.reads == reads && port.writes == writes);
        assert_aborted(hardware_break ? MFOC_COMM_PORT_FAULT : MFOC_COMM_TIMEOUT);
        assert(!regular_start(&second));
    }
}

static void neutral_adc_loss(void)
{
    arm();
    assert(start_pulse(&first, &pulse, &zero, FRAME_OK) == MFOC_RESULT_OK);
    assert(port.active_writes == 0 && port.deadline == 0);
    independent_event(port.epoch + ADC_LOSS_FRAMES, false);
    assert(!port.open && port.active == &first && port.reads == 1);
    service_shutdown();
    assert_aborted(MFOC_COMM_TIMEOUT);
}

static void cancellation_and_failed_close(void)
{
    for (unsigned at_boundary = 0; at_boundary < 2; ++at_boundary) {
        arm();
        assert(start_pulse(&first, &pulse, &zero, FRAME_OK) == MFOC_RESULT_OK);
        if (at_boundary) { complete_level(); }
        assert(public_stop(&first) == MFOC_RESULT_OK);
        assert(!regular_start(&second));
        assert_aborted(MFOC_COMM_CANCELLED);
        assert(regular_start(&second));
    }

    arm();
    assert(start_pulse(&first, &pulse, &zero, FRAME_OK) == MFOC_RESULT_OK);
    complete_level();
    assert(finish_level(&first, true) == MFOC_RESULT_OK && pulse.level == 1);
    assert(public_stop(&first) == MFOC_RESULT_OK);
    assert(finish_level(&first, true) == MFOC_RESULT_SAFETY);
    assert(pulse.state == MFOC_COMM_ABORTED && pulse.reason == MFOC_COMM_CANCELLED);
    assert(pulse.level == 1 && !port.reserved);

    arm();
    assert(start_pulse(&first, &pulse, &zero, FRAME_OK) == MFOC_RESULT_OK);
    complete_level();
    assert(finish_level(&first, false) == MFOC_RESULT_SAFETY);
    assert(pulse.reason == MFOC_COMM_STOP_FAILED && !pulse.gates_closed);
    assert(port.locked && pulse.stop_failed && first.state == MFOC_MOTOR_FAULT);
    assert(port.reserved == &first && !regular_start(&second));

    arm();
    assert(start_pulse(&first, &pulse, &zero, FRAME_OK) == MFOC_RESULT_OK);
    port.stop_fails = true;
    assert(public_stop(&first) == MFOC_RESULT_IO);
    assert(pulse.reason == MFOC_COMM_CANCELLED && pulse.stop_failed);
    assert(first.state == MFOC_MOTOR_FAULT && first.faults == MFOC_MOTOR_FAULT_PWM);
    assert(port.open && port.reserved == &first && !port.active);
    assert(finish_level(&first, true) == MFOC_RESULT_SAFETY);
    assert(!pulse.gates_closed && pulse.level == 0 && !regular_start(&second));
    assert(start_pulse(&first, &pulse, &zero, FRAME_OK) ==
           MFOC_RESULT_INVALID_STATE);
    port.open = false; /* Later independent witness of physical closure. */
    assert(finish_level(&first, true) == MFOC_RESULT_SAFETY && !port.reserved);
    assert(!regular_start(&second));
}

int main(void)
{
    ownership_and_close();
    startup_faults();
    motor_overcurrent_stays_active();
    invalid_pwm_submissions();
    independent_gate_shutdown();
    neutral_adc_loss();
    cancellation_and_failed_close();
    puts("Pre-integration contract replay: Motor and Port are test doubles");
    return 0;
}
