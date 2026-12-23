/** Drive the real Motor lifecycle and pulse ISR against a scripted Port. */
#include "comm_stage_fake.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static mfoc_motor_t first, second;
static mfoc_comm_pulse_t pulse;
static const mfoc_uvw_t zero = {0};
static const mfoc_comm_pulse_cfg_t cfg = {
    .level = {MFOC_SCALAR(.02f), MFOC_SCALAR(.04f)}, .levels = 2U,
    .current_limit = MFOC_SCALAR(.12f), .settled_current = MFOC_SCALAR(.002f),
    .delta_min = MFOC_SCALAR(.003f), .frame_budget = 100U, .cool_frames = 1U,
};

static void reset(uint16_t m1_samples)
{
    const mfoc_pi_params_t pi = {MFOC_HALF, MFOC_SCALAR(.01f),
        -MFOC_HALF, MFOC_HALF, -MFOC_HALF, MFOC_HALF};
    const mfoc_motor_cfg_t motor_cfg = {
        .current_base_milliamp = 3500U, .voltage_base_millivolt = 12000U,
        .electrical_speed_base_hz = MFOC_SCALAR(400.0f),
        .params = {.pole_pairs = 7U, .rs = MFOC_SCALAR(.2f),
            .ld = MFOC_SCALAR(.3f), .lq = MFOC_SCALAR(.3f),
            .flux = MFOC_SCALAR(.4f)},
        .limits = {.i_max = MFOC_SCALAR(.04f), .speed_max = MFOC_HALF,
            .i_fault = MFOC_SCALAR(.06f), .i_fault_samples = m1_samples},
        .core = {pi, pi, MFOC_ONE},
        .openloop = {.sample_hz = 20000U, .accel = MFOC_SCALAR(100.0f)},
    };
    first = second = (mfoc_motor_t){0};
    pulse = (mfoc_comm_pulse_t){0};
    comm_fake_reset(&first, &second);
    assert(mfoc_motor_Init(&first, &motor_cfg) == MFOC_RESULT_OK);
    assert(mfoc_motor_Init(&second, &motor_cfg) == MFOC_RESULT_OK);
    comm_fake.qualified = true;
    comm_fake.preempt_start = true;
}

static void arm(uint16_t m1_samples)
{
    reset(m1_samples);
    assert(comm_fake_reserve(&first, &pulse, &cfg) == MFOC_RESULT_OK);
}

static bool neutral(mfoc_uvw_t duty)
{
    return duty.qU == MFOC_HALF && duty.qV == MFOC_HALF && duty.qW == MFOC_HALF;
}

static mfoc_result_t step(mfoc_motor_t *motor, mfoc_uvw_t current)
{
    const unsigned int reads = comm_fake.reads, attempts = comm_fake.attempts;
    const bool running = motor->state == MFOC_MOTOR_RUNNING;
    comm_fake.current = current;
    mfoc_result_t rc = mfoc_motor_Step(motor);
    assert(comm_fake.reads - reads <= (unsigned int)running);
    assert(comm_fake.attempts - attempts <= (unsigned int)running);
    if (running && rc == MFOC_RESULT_OK) { assert(comm_fake.reads == reads + 1U); }
    return rc;
}

static mfoc_result_t frame(mfoc_uvw_t current)
{
    comm_fake_advance();
    return step(&first, current);
}

static void start(void)
{
    mfoc_result_t rc = mfoc_motor_StartCommissioning(&first, &pulse);
    if (rc != MFOC_RESULT_OK) {
        fprintf(stderr, "Start failed: result=%d motor=%d pulse=%d fault=%lu "
            "starts=%u reads=%u first_step=%d cause=%d\n",
            rc, first.state, pulse.state, (unsigned long)first.faults,
            comm_fake.starts, comm_fake.reads, comm_fake.first_step, comm_fake.cause);
    }
    assert(rc == MFOC_RESULT_OK);
    assert(first.state == MFOC_MOTOR_RUNNING && comm_fake.open);
    assert(comm_fake.first_step == MFOC_RESULT_OK && !pulse.gates_closed);
}

static void complete_level(void)
{
    for (unsigned int i = 0U; first.state == MFOC_MOTOR_RUNNING &&
         i < cfg.frame_budget; ++i) {
        assert(frame(zero) == MFOC_RESULT_OK);
    }
    assert(pulse.state == MFOC_COMM_WAIT_CLOSE && !pulse.gates_closed);
    assert(first.state == MFOC_MOTOR_IDLE && !comm_fake.open);
    assert(comm_fake.owner == &first && comm_fake.session == &pulse);
}

static void reject_both_starts(void)
{
    const unsigned int starts = comm_fake.starts;
    assert(mfoc_motor_Start(&first) != MFOC_RESULT_OK);
    assert(mfoc_motor_Start(&second) != MFOC_RESULT_OK);
    assert(comm_fake.starts == starts);
}

static void unqualified_stage(void)
{
    reset(3U);
    comm_fake.qualified = false;
    assert(comm_fake_reserve(&first, &pulse, &cfg) != MFOC_RESULT_OK);
    assert(!comm_fake.owner && !comm_fake.session);
    comm_fake.qualified = true;
    assert(comm_fake_reserve(&first, &pulse, &cfg) == MFOC_RESULT_OK);
    comm_fake.qualified = false;
    assert(mfoc_motor_StartCommissioning(&first, &pulse) != MFOC_RESULT_OK);
    assert(!comm_fake.open && comm_fake.starts == 0U && comm_fake.reads == 0U);
}

static void ownership_and_close(void)
{
    arm(3U);
    mfoc_comm_pulse_t other = {0};
    assert(comm_fake_reserve(&second, &other, &cfg) != MFOC_RESULT_OK);
    reject_both_starts();
    assert(mfoc_motor_OpenLoopStart(&second, MFOC_SCALAR(.02f), MFOC_SCALAR(.02f)) !=
           MFOC_RESULT_OK);
    assert(mfoc_motor_StartCommissioning(&second, &pulse) != MFOC_RESULT_OK);
    assert(mfoc_motor_StartCommissioning(&first, &other) != MFOC_RESULT_OK);
    assert(!comm_fake.open && comm_fake.reads == 0U && comm_fake.attempts == 0U);
    start();
    assert(comm_fake.reads == 1U && comm_fake.attempts == 1U && comm_fake.writes == 1U);
    assert(comm_fake.sample_epoch > 0U && neutral(comm_fake.completed_duty));
    assert(pulse.frames_left == cfg.frame_budget - 1U && neutral(comm_fake.duty));
    assert(step(&second, zero) == MFOC_RESULT_INVALID_STATE);
    assert(!first.previous_core_output_valid && !first.previous_voltage_ab_valid);

    complete_level();
    reject_both_starts();
    assert(comm_fake_finish(&second) != MFOC_RESULT_OK);
    assert(comm_fake_finish(&first) == MFOC_RESULT_OK);
    assert(pulse.state == MFOC_COMM_COOL && pulse.gates_closed && pulse.level == 1U);
    reject_both_starts();
    start();
    complete_level();
    assert(comm_fake_finish(&first) == MFOC_RESULT_OK);
    assert(pulse.state == MFOC_COMM_DONE && pulse.signal == MFOC_COMM_INSUFFICIENT);
    assert(mfoc_motor_Start(&second) == MFOC_RESULT_OK);
    assert(mfoc_motor_Stop(&second) == MFOC_RESULT_OK);
}

static void ordinary_stage_ownership(void)
{
    reset(3U);
    comm_fake.preempt_start = false;
    assert(mfoc_motor_Start(&first) == MFOC_RESULT_OK);
    assert(comm_fake.owner == &first && comm_fake.open);
    assert(comm_fake_reserve(&second, &pulse, &cfg) != MFOC_RESULT_OK);
    unsigned int stops = comm_fake.stops;
    (void)mfoc_motor_Stop(&second);
    assert(comm_fake.owner == &first && comm_fake.open && comm_fake.stops == stops);
    assert(comm_fake_reserve(&second, &pulse, &cfg) != MFOC_RESULT_OK);
    assert(mfoc_motor_Stop(&first) == MFOC_RESULT_OK && !comm_fake.open);
    assert(comm_fake_reserve(&second, &pulse, &cfg) == MFOC_RESULT_OK);
}

static void rearm_requires_stage_witness(void)
{
    arm(3U);
    start();
    complete_level();
    unsigned int starts = comm_fake.starts;
    /* The pure pulse state cannot release the Port's rearm interlock. */
    assert(mfoc_comm_PulseFinishLevel(&pulse, true) == MFOC_RESULT_OK);
    assert(pulse.state == MFOC_COMM_COOL && pulse.gates_closed && pulse.level == 1U);
    assert(mfoc_motor_StartCommissioning(&first, &pulse) != MFOC_RESULT_OK);
    assert(!comm_fake.open && comm_fake.starts == starts);
    reject_both_starts();

    arm(3U);
    assert(pulse.gates_closed && pulse.state == MFOC_COMM_COOL);
    comm_fake.witness_fails = true;
    assert(mfoc_motor_StartCommissioning(&first, &pulse) != MFOC_RESULT_OK);
    assert(!comm_fake.open && comm_fake.starts == 0U);
}

static void aborted(mfoc_comm_abort_t reason)
{
    assert(first.state == MFOC_MOTOR_FAULT && !comm_fake.open);
    assert(pulse.state == MFOC_COMM_ABORTED && pulse.reason == reason);
    assert(pulse.signal == MFOC_COMM_INSUFFICIENT);
    assert(step(&first, zero) == MFOC_RESULT_INVALID_STATE);
    reject_both_starts();
    assert(comm_fake_finish(&first) == MFOC_RESULT_SAFETY);
    assert(pulse.gates_closed && pulse.level == 0U);
    assert(mfoc_motor_StartCommissioning(&first, &pulse) != MFOC_RESULT_OK);
}

static void blocked_claims(void)
{
    reset(3U);
    comm_fake.start_blocked = true;
    assert(mfoc_motor_Start(&first) == MFOC_RESULT_START_BLOCKED);
    assert(first.state == MFOC_MOTOR_IDLE && first.faults == 0U);
    assert(!comm_fake.owner && !comm_fake.open && comm_fake.stops == 0U);
    comm_fake.start_blocked = false;
    assert(mfoc_motor_Start(&second) == MFOC_RESULT_OK);
    assert(mfoc_motor_Stop(&second) == MFOC_RESULT_OK);

    arm(3U);
    comm_fake.start_blocked = true;
    assert(mfoc_motor_StartCommissioning(&first, &pulse) == MFOC_RESULT_SAFETY);
    assert(first.faults == MFOC_MOTOR_FAULT_PWM);
    assert(!comm_fake.watchdog_armed && comm_fake.stops == 1U);
    aborted(MFOC_COMM_PORT_FAULT);
    assert(!comm_fake.owner);

    arm(3U);
    comm_fake.start_blocked = true;
    comm_fake.disable = MFOC_RESULT_IO;
    assert(mfoc_motor_StartCommissioning(&first, &pulse) == MFOC_RESULT_IO);
    assert(first.state == MFOC_MOTOR_FAULT && comm_fake.locked);
    assert(pulse.state == MFOC_COMM_ABORTED && pulse.stop_failed);
}

static void startup_faults(void)
{
    arm(3U);
    comm_fake.sample = MFOC_RESULT_IO;
    assert(mfoc_motor_StartCommissioning(&first, &pulse) != MFOC_RESULT_OK);
    assert(comm_fake.first_step == MFOC_RESULT_IO);
    assert(comm_fake.reads == 1U && comm_fake.attempts == 0U);
    assert(first.faults == MFOC_MOTOR_FAULT_SAMPLE);
    aborted(MFOC_COMM_SAMPLE);

    arm(3U);
    comm_fake.current.qW = -cfg.current_limit;
    assert(mfoc_motor_StartCommissioning(&first, &pulse) != MFOC_RESULT_OK);
    assert(comm_fake.first_step == MFOC_RESULT_SAFETY);
    assert(comm_fake.reads == 1U && comm_fake.attempts == 0U);
    assert(first.faults == MFOC_MOTOR_FAULT_OVERCURRENT);
    aborted(MFOC_COMM_OVERCURRENT);

    arm(3U);
    start();
    comm_fake.sample = MFOC_RESULT_IO;
    comm_fake_break();
    const unsigned int attempts = comm_fake.attempts, writes = comm_fake.writes;
    assert(step(&first, zero) == MFOC_RESULT_SAFETY);
    assert(comm_fake.attempts == attempts && comm_fake.writes == writes);
    aborted(MFOC_COMM_PORT_FAULT);
}

static void stale_start_sample(void)
{
    arm(3U);
    comm_fake.stale_start_sample = true;
    const mfoc_result_t start_result = mfoc_motor_StartCommissioning(&first, &pulse);
    if (start_result == MFOC_RESULT_OK || comm_fake.first_step == MFOC_RESULT_OK) {
        fprintf(stderr, "stale-start: start=%d ISR=%d reads=%u attempts=%u pulse=%d\n",
            start_result, comm_fake.first_step, comm_fake.reads, comm_fake.attempts, pulse.state);
    }
    assert(start_result != MFOC_RESULT_OK);
    assert(comm_fake.first_step != MFOC_RESULT_OK);
    assert(comm_fake.attempts == 0U && comm_fake.writes == 0U);
    assert(pulse.frames_left == cfg.frame_budget);
    assert(pulse.axis == 0U && pulse.shot == 0U && pulse.level == 0U);
    aborted(MFOC_COMM_SAMPLE);
}

static void break_before_finish(void)
{
    arm(3U);
    start();
    complete_level();
    comm_fake_break();
    assert(!comm_fake.open && comm_fake.cause == MFOC_COMM_PORT_FAULT);
    const unsigned int attempts = comm_fake.attempts, writes = comm_fake.writes;
    const mfoc_result_t finish = comm_fake_finish(&first);
    if (finish != MFOC_RESULT_SAFETY) {
        fprintf(stderr, "break-before-finish: finish=%d motor=%d pulse=%d level=%u\n",
            finish, first.state, pulse.state, (unsigned int)pulse.level);
    }
    assert(finish == MFOC_RESULT_SAFETY);
    assert(first.state == MFOC_MOTOR_FAULT);
    assert(pulse.state == MFOC_COMM_ABORTED && pulse.reason == MFOC_COMM_PORT_FAULT);
    assert(pulse.signal == MFOC_COMM_INSUFFICIENT && pulse.level == 0U);
    assert(comm_fake.attempts == attempts && comm_fake.writes == writes);
    reject_both_starts();
}

static bool ready_for_close(void)
{
    return pulse.state == MFOC_COMM_WAIT_SAMPLE &&
        pulse.axis == 2U && pulse.shot == 2U && pulse.wait == 1U;
}

static void break_during_stop(void)
{
    arm(3U);
    start();
    for (unsigned int i = 0U; !ready_for_close() && i < cfg.frame_budget; ++i) {
        assert(frame(zero) == MFOC_RESULT_OK);
    }
    assert(ready_for_close());
    const unsigned int attempts = comm_fake.attempts, writes = comm_fake.writes;
    comm_fake.break_during_stop = true;
    const mfoc_result_t close = frame(zero);
    if (close == MFOC_RESULT_OK || first.state != MFOC_MOTOR_FAULT) {
        fprintf(stderr, "break-during-stop: close=%d motor=%d pulse=%d cause=%d\n",
            close, first.state, pulse.state, comm_fake.cause);
    }
    assert(close != MFOC_RESULT_OK);
    assert(first.state == MFOC_MOTOR_FAULT && !comm_fake.open);
    assert(comm_fake.cause == MFOC_COMM_PORT_FAULT);
    assert(pulse.state == MFOC_COMM_ABORTED && pulse.reason == MFOC_COMM_PORT_FAULT);
    assert(comm_fake.attempts == attempts && comm_fake.writes == writes);
    assert(comm_fake_finish(&first) == MFOC_RESULT_SAFETY && pulse.level == 0U);
    assert(mfoc_motor_StartCommissioning(&first, &pulse) != MFOC_RESULT_OK);
    reject_both_starts();
}

static void locked_peer_stop(void)
{
    arm(3U);
    start();
    comm_fake.disable = MFOC_RESULT_IO;
    assert(mfoc_motor_Stop(&first) == MFOC_RESULT_IO);
    assert(comm_fake.locked && comm_fake.open);
    const mfoc_motor_state_t peer_state = second.state;
    const uint32_t peer_faults = second.faults;
    const unsigned int stops = comm_fake.stops;
    const mfoc_result_t stop = mfoc_motor_Stop(&second);
    if (stop == MFOC_RESULT_OK || comm_fake.stops != stops ||
        second.state != peer_state || second.faults != peer_faults) {
        fprintf(stderr, "locked-peer-stop: stop=%d peer_state=%d peer_fault=0x%lx "
            "Port stops=%u->%u\n", stop, second.state, (unsigned long)second.faults,
            stops, comm_fake.stops);
    }
    assert(stop != MFOC_RESULT_OK);
    assert(comm_fake.stops == stops && comm_fake.open && comm_fake.locked);
    assert(second.state == peer_state && second.faults == peer_faults);
}

static void m1_debounce(void)
{
    arm(2U);
    const mfoc_uvw_t high = {.qV = -MFOC_SCALAR(.07f)};
    const mfoc_uvw_t equal = {.qV = -MFOC_SCALAR(.06f)};
    comm_fake.current = high;
    start();
    assert(frame(equal) == MFOC_RESULT_OK); /* Threshold alone clears M1. */
    assert(frame(high) == MFOC_RESULT_OK);
#if MFOC_MOTOR_SW_OVERCURRENT_ENABLE
    assert(frame(high) == MFOC_RESULT_SAFETY);
    assert(comm_fake.writes == 3U && comm_fake.attempts == 3U);
    assert(comm_fake.reads == 4U && first.faults == MFOC_MOTOR_FAULT_OVERCURRENT);
    aborted(MFOC_COMM_OVERCURRENT);
#else
    assert(frame(high) == MFOC_RESULT_OK);
    assert(comm_fake.writes == 4U && comm_fake.attempts == 4U);
    assert(comm_fake.reads == 4U && first.faults == 0U);
    assert(mfoc_motor_Stop(&first) == MFOC_RESULT_OK);
#endif
}

static void submit_first_pulse(void)
{
    start();
    for (unsigned int i = 0U; neutral(comm_fake.duty) && i < 16U; i++) {
        assert(frame(zero) == MFOC_RESULT_OK);
    }
    assert(comm_fake.duty.qU > MFOC_HALF);
    assert(pulse.state == MFOC_COMM_WAIT_SAMPLE && pulse.axis == 0U && pulse.shot == 1U);
}

static void preload_and_sample(void)
{
    arm(3U);
    submit_first_pulse();
    const mfoc_uvw_t response = {.qU = MFOC_SCALAR(.01f),
        .qV = -MFOC_SCALAR(.005f), .qW = -MFOC_SCALAR(.005f)};
    const unsigned int sample_delay = 1U + MFOC_PWM_PRELOAD_DELAY;
    for (unsigned int offset = 1U; offset <= sample_delay; ++offset) {
        comm_fake_advance();
        bool applied = !neutral(comm_fake.completed_duty);
        assert(applied == (offset == sample_delay));
        assert(step(&first, applied ? response : zero) == MFOC_RESULT_OK);
        if (offset < sample_delay) { assert(pulse.shot == 1U); }
    }
    assert(pulse.shot == 2U && comm_fake.active_intervals == 1U);
    assert(pulse.delta[0][1].qU == response.qU && pulse.delta[0][1].qV == response.qV);
    comm_fake_advance();
    assert(neutral(comm_fake.completed_duty) && comm_fake.active_intervals == 1U);
    assert(mfoc_motor_Stop(&first) == MFOC_RESULT_OK);
}

static void pwm_failures(void)
{
    for (unsigned int crossed = 0U; crossed < 2U; ++crossed) {
        arm(3U);
        submit_first_pulse();
        unsigned int writes = comm_fake.writes, attempts = comm_fake.attempts;
        comm_fake.cross_uev = crossed != 0U;
        comm_fake.write = crossed ? MFOC_RESULT_OK : MFOC_RESULT_IO;
        assert(frame(zero) == (crossed ? MFOC_RESULT_SAFETY : MFOC_RESULT_IO));
        assert(comm_fake.attempts == attempts + 1U && comm_fake.writes == writes);
        assert(first.faults & MFOC_MOTOR_FAULT_PWM);
        aborted(MFOC_COMM_PORT_FAULT);
    }
}

static void independent_shutdown(void)
{
    for (unsigned int hardware_break = 0U; hardware_break < 2U; ++hardware_break) {
        arm(3U);
        submit_first_pulse();
        unsigned int reads = comm_fake.reads, attempts = comm_fake.attempts;
        if (hardware_break) {
            comm_fake_break();
        } else {
            const unsigned int boundaries = 1U + MFOC_PWM_PRELOAD_DELAY;
            for (unsigned int i = 1U; i <= boundaries; ++i) {
                comm_fake_advance();
                comm_fake_deadline();
                if (i < boundaries) { assert(comm_fake.open); }
            }
            assert(comm_fake.active_intervals <= 1U);
        }
        assert(!comm_fake.open);
        assert(comm_fake.reads == reads && comm_fake.attempts == attempts);
        reject_both_starts();
        assert(mfoc_motor_Trip(&first, MFOC_MOTOR_FAULT_EXTERNAL) == MFOC_RESULT_OK);
        assert(comm_fake.reads == reads && comm_fake.attempts == attempts);
        aborted(hardware_break ? MFOC_COMM_PORT_FAULT : MFOC_COMM_TIMEOUT);
    }
}

static void neutral_adc_loss(void)
{
    arm(3U);
    start();
    assert(neutral(comm_fake.duty) && comm_fake.active_intervals == 0U);
    const unsigned int reads = comm_fake.reads, attempts = comm_fake.attempts;
    for (unsigned int i = 1U; i <= 4U; ++i) {
        comm_fake_advance();
        comm_fake_deadline();
        if (i < 4U) { assert(comm_fake.open); }
    }
    assert(!comm_fake.open && comm_fake.active_intervals == 0U);
    assert(comm_fake.reads == reads && comm_fake.attempts == attempts);
    assert(mfoc_motor_Trip(&first, MFOC_MOTOR_FAULT_EXTERNAL) == MFOC_RESULT_OK);
    aborted(MFOC_COMM_TIMEOUT);
}

static void cancellation_windows(void)
{
    for (unsigned int window = 0U; window < 3U; ++window) {
        arm(3U);
        start();
        if (window > 0U) { complete_level(); }
        if (window > 1U) {
            assert(comm_fake_finish(&first) == MFOC_RESULT_OK);
            assert(pulse.state == MFOC_COMM_COOL && pulse.level == 1U);
        }
        assert(mfoc_motor_Stop(&first) == MFOC_RESULT_OK);
        assert(pulse.state == MFOC_COMM_ABORTED && pulse.reason == MFOC_COMM_CANCELLED);
        assert(!comm_fake.open && first.state == MFOC_MOTOR_IDLE);
        reject_both_starts();
        assert(comm_fake_finish(&first) == MFOC_RESULT_SAFETY);
        assert(pulse.gates_closed);
        assert(mfoc_motor_StartCommissioning(&first, &pulse) != MFOC_RESULT_OK);
        assert(mfoc_motor_Start(&second) == MFOC_RESULT_OK);
        assert(mfoc_motor_Stop(&second) == MFOC_RESULT_OK);
    }
}

static void failed_close(void)
{
    arm(3U);
    start();
    complete_level();
    comm_fake.witness_fails = true;
    assert(comm_fake_finish(&first) == MFOC_RESULT_SAFETY);
    assert(pulse.reason == MFOC_COMM_STOP_FAILED && pulse.stop_failed && !pulse.gates_closed);
    assert(first.state == MFOC_MOTOR_FAULT && comm_fake.locked);
    reject_both_starts();

    arm(3U);
    start();
    comm_fake.disable = MFOC_RESULT_IO;
    assert(mfoc_motor_Stop(&first) == MFOC_RESULT_IO);
    assert(first.state == MFOC_MOTOR_FAULT && (first.faults & MFOC_MOTOR_FAULT_PWM));
    assert(pulse.reason == MFOC_COMM_CANCELLED && pulse.stop_failed);
    assert(comm_fake.open && comm_fake.locked);
    mfoc_comm_pulse_t other = {0};
    assert(comm_fake_reserve(&second, &other, &cfg) != MFOC_RESULT_OK);
    reject_both_starts();
    comm_fake.disable = MFOC_RESULT_OK;
    (void)mfoc_motor_ClearFault(&first); /* Stage inhibit survives Motor recovery. */
    assert(comm_fake.locked && comm_fake_reserve(&second, &other, &cfg) != MFOC_RESULT_OK);
    reject_both_starts();
    (void)mfoc_motor_Stop(&first);
    assert(!comm_fake.open);
    assert(comm_fake.locked && comm_fake_reserve(&second, &other, &cfg) != MFOC_RESULT_OK);
    reject_both_starts();
    assert(mfoc_motor_StartCommissioning(&first, &pulse) != MFOC_RESULT_OK);
    assert(!comm_fake.open);
}

static void failed_stop_watchdog(bool pulse_submitted)
{
    arm(3U);
    if (pulse_submitted) { submit_first_pulse(); }
    else { start(); }
    comm_fake.disable = MFOC_RESULT_IO;
    assert(mfoc_motor_Stop(&first) == MFOC_RESULT_IO);
    assert(comm_fake.open && comm_fake.locked && first.state == MFOC_MOTOR_FAULT);
    assert(pulse.state == MFOC_COMM_ABORTED && pulse.stop_failed && !pulse.gates_closed);
    const mfoc_comm_abort_t cause = pulse.reason;
    assert(cause == MFOC_COMM_CANCELLED);

    const unsigned int reads = comm_fake.reads, stops = comm_fake.stops;
    const unsigned int attempts = comm_fake.attempts, writes = comm_fake.writes;
    for (unsigned int i = 0U; i < 5U; ++i) {
        comm_fake_advance();
        comm_fake_deadline();
    }
    if (comm_fake.open) {
        fprintf(stderr, "failed-stop-watchdog: open after 5 intervals "
            "(submitted=%d, locked=%d, cause=%d)\n",
            pulse_submitted, comm_fake.locked, comm_fake.cause);
    }
    assert(!comm_fake.open && comm_fake.cause == MFOC_COMM_TIMEOUT);
    assert(comm_fake.watchdog_armed); /* Removal of output still needs a witness. */
    assert(comm_fake.reads == reads && comm_fake.stops == stops);
    assert(comm_fake.attempts == attempts && comm_fake.writes == writes);
    assert(comm_fake.active_intervals == (pulse_submitted ? 1U : 0U));
    reject_both_starts();
    assert(comm_fake_finish(&first) == MFOC_RESULT_SAFETY);
    assert(pulse.reason == cause && pulse.stop_failed && pulse.gates_closed);
    assert(first.state == MFOC_MOTOR_FAULT && comm_fake.locked && !comm_fake.watchdog_armed);
    reject_both_starts();
}

int main(int argc, char **argv)
{
    if (argc > 1) {
        if (strcmp(argv[1], "stale-start") == 0) { stale_start_sample(); }
        else if (strcmp(argv[1], "break-before-finish") == 0) { break_before_finish(); }
        else if (strcmp(argv[1], "break-during-stop") == 0) { break_during_stop(); }
        else if (strcmp(argv[1], "locked-peer-stop") == 0) { locked_peer_stop(); }
        else if (strcmp(argv[1], "failed-stop-watchdog") == 0) { failed_stop_watchdog(true); }
        else if (strcmp(argv[1], "failed-neutral-stop-watchdog") == 0) {
            failed_stop_watchdog(false);
        }
        else { return 2; }
        return 0;
    }
    unqualified_stage();
    ownership_and_close();
    ordinary_stage_ownership();
    rearm_requires_stage_witness();
    blocked_claims();
    startup_faults();
    stale_start_sample();
    break_before_finish();
    break_during_stop();
    locked_peer_stop();
    m1_debounce();
    preload_and_sample();
    pwm_failures();
    independent_shutdown();
    neutral_adc_loss();
    cancellation_windows();
    failed_close();
    failed_stop_watchdog(true);
    failed_stop_watchdog(false);
    puts("Real Motor short-pulse integration passed");
    return 0;
}
