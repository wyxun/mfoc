/** @file comm_stage_io.c Emulated PWM intervals and independent gate closure. */
#include "comm_stage_fake.h"
#include <stddef.h>

static const mfoc_uvw_t neutral = {MFOC_HALF, MFOC_HALF, MFOC_HALF};
enum { ADC_LOSS_FRAMES = 4U };

static bool drives_phase(mfoc_uvw_t duty)
{
    return duty.qU != duty.qV || duty.qU != duty.qW;
}

static void gates_off(void)
{
    comm_fake.open = false;
    comm_fake.first_sample_pending = false;
    comm_fake.pulse_armed = false;
    comm_fake.applied = neutral;
    comm_fake.queued = neutral;
}

static void hardware_trip(mfoc_comm_abort_t reason)
{
    gates_off();
    if (comm_fake.cause == MFOC_COMM_NO_ABORT) { comm_fake.cause = reason; }
}

void comm_fake_advance(void)
{
    ++comm_fake.epoch;
    comm_fake.completed_duty = comm_fake.applied;
    if (drives_phase(comm_fake.completed_duty)) { ++comm_fake.active_intervals; }
    /* Transfer one queued compare frame. A pulse expires at the next edge
     * even if no ISR submits a neutral frame after it. */
    comm_fake.applied = comm_fake.queued;
    comm_fake.queued = neutral;
}

static bool pulse_expired(void)
{
    return comm_fake.pulse_armed &&
        comm_fake.epoch - comm_fake.pulse_submitted >= 1U + MFOC_PWM_PRELOAD_DELAY;
}

void comm_fake_deadline(void)
{
    const bool adc_expired =
        comm_fake.epoch - comm_fake.last_adc_epoch >= ADC_LOSS_FRAMES;
    if (comm_fake.watchdog_armed && comm_fake.open &&
        (pulse_expired() || adc_expired)) {
        hardware_trip(MFOC_COMM_TIMEOUT);
    }
}

void comm_fake_break(void)
{
    hardware_trip(MFOC_COMM_PORT_FAULT);
}

mfoc_result_t mfoc_port_init(const mfoc_port_cfg_t *cfg)
{
    if (!cfg) { return MFOC_RESULT_NULL; }
    return comm_fake.open ? MFOC_RESULT_INVALID_STATE : MFOC_RESULT_OK;
}

mfoc_result_t mfoc_port_bus(mfoc_scalar_t *bus)
{
    *bus = MFOC_ONE;
    return MFOC_RESULT_OK;
}

mfoc_tick_t mfoc_port_tick(void) { return comm_fake.epoch; }
uint32_t mfoc_port_tick_frequency(void) { return 20000U; }

#if MFOC_FEEDBACK_ENABLE_POSITION
mfoc_result_t mfoc_port_position_run(void) { return MFOC_RESULT_OK; }

mfoc_result_t mfoc_port_position(mfoc_angle_t *angle, mfoc_scalar_t *speed)
{
    *angle = (mfoc_angle_t){0};
    *speed = MFOC_ZERO;
    return MFOC_RESULT_OK;
}

mfoc_result_t mfoc_port_position_calibrate_zero(mfoc_angle_t held_angle)
{
    (void)held_angle;
    return MFOC_RESULT_OK;
}
#endif

mfoc_result_t mfoc_port_current(mfoc_uvw_t *current)
{
    ++comm_fake.reads;
    if (comm_fake.sample != MFOC_RESULT_OK) { return comm_fake.sample; }
    if (comm_fake.first_sample_pending) {
        const mfoc_uvw_t duty = comm_fake.completed_duty;
        if (!comm_fake.open || comm_fake.epoch == comm_fake.open_epoch ||
            duty.qU != MFOC_HALF || duty.qV != MFOC_HALF ||
            duty.qW != MFOC_HALF) {
            return MFOC_RESULT_IO;
        }
        comm_fake.first_sample_pending = false;
    }
    *current = comm_fake.current;
    comm_fake.sample_epoch = comm_fake.epoch;
    comm_fake.last_adc_epoch = comm_fake.epoch;
    if (pulse_expired()) { comm_fake.pulse_armed = false; }
    return MFOC_RESULT_OK;
}

mfoc_result_t mfoc_port_pwm(const mfoc_uvw_t *duty)
{
    ++comm_fake.attempts;
    if (comm_fake.cross_uev) { comm_fake_advance(); }
    if (!comm_fake.open || comm_fake.sample_epoch != comm_fake.epoch) {
        return MFOC_RESULT_SAFETY;
    }
    if (comm_fake.write != MFOC_RESULT_OK) { return comm_fake.write; }
    ++comm_fake.writes;
    comm_fake.duty = *duty;
    if (MFOC_PWM_PRELOAD_DELAY) { comm_fake.queued = *duty; }
    else { comm_fake.applied = *duty; }
    if (comm_fake.active && drives_phase(*duty)) {
        comm_fake.pulse_submitted = comm_fake.epoch;
        comm_fake.pulse_armed = true;
    }
    return MFOC_RESULT_OK;
}

mfoc_result_t mfoc_port_pwm_start(const mfoc_uvw_t *initial_duty)
{
    ++comm_fake.starts;
    if (comm_fake.open || comm_fake.locked ||
        comm_fake.cause != MFOC_COMM_NO_ABORT) { return MFOC_RESULT_SAFETY; }
    if (comm_fake.start_blocked) {
        return MFOC_RESULT_START_BLOCKED;
    }
    comm_fake.duty = comm_fake.applied = *initial_duty;
    comm_fake.queued = neutral;
    comm_fake.pulse_armed = false;
    comm_fake.last_adc_epoch = comm_fake.epoch;
    comm_fake.open_epoch = comm_fake.epoch;
    comm_fake.first_sample_pending = comm_fake.active;
    comm_fake.open = true;
    if (comm_fake.preempt_start && comm_fake.active) {
        if (!comm_fake.stale_start_sample) { comm_fake_advance(); }
        comm_fake.first_step = mfoc_motor_Step(comm_fake.owner);
    }
    return MFOC_RESULT_OK;
}

mfoc_result_t mfoc_port_pwm_stop(void)
{
    ++comm_fake.stops;
    const mfoc_result_t result = comm_fake.disable;
    if (comm_fake.break_during_stop) {
        comm_fake.break_during_stop = false;
        comm_fake_break();
    } else if (result == MFOC_RESULT_OK) {
        gates_off();
    }
    return result;
}
