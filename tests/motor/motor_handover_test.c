/** @file motor_handover_test.c
 * @brief Sensorless scheduling with injected feedback, no motor plant. */
#include "mfoc_motor.h"
#include "mfoc_sensorless_start_config.h"
#include "motor_port_fake.h"
#include <assert.h>
#include <math.h>

static const mfoc_dq_t current_command = {MFOC_HALF, -MFOC_HALF};

static mfoc_motor_cfg_t config(uint32_t sample_hz, float base_hz)
{
    const mfoc_pi_params_t pi = {MFOC_HALF, MFOC_SCALAR(0.001f),
        -MFOC_ONE, MFOC_ONE, -MFOC_ONE, MFOC_ONE};
    const mfoc_motor_cfg_t cfg = {
        .current_base_milliamp = 10000U,
        .voltage_base_millivolt = 12000U,
        .electrical_speed_base_hz = mfoc_from_float(base_hz),
        .params = {7U, MFOC_HALF, MFOC_HALF, MFOC_HALF, MFOC_ONE, 0},
        .limits = {.i_max = MFOC_ONE, .speed_max = MFOC_ONE},
        .core = {pi, pi, MFOC_ONE}, .speed = pi, .speed_divider = 20U,
        .openloop = {.sample_hz = sample_hz, .accel = MFOC_SCALAR(0.5f)}};
    return cfg;
}

static mfoc_motor_t start(int sign, uint32_t sample_hz, float base_hz)
{
    const mfoc_motor_cfg_t cfg = config(sample_hz, base_hz);
    motor_port_fake = (motor_port_fake_t){0};
    mfoc_motor_t motor = {0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    assert(mfoc_motor_SetCurrent(&motor, &current_command) == MFOC_RESULT_OK);
    assert(mfoc_motor_SetSpeed(&motor, MFOC_HALF) == MFOC_RESULT_OK);
    motor_port_fake.enable = MFOC_RESULT_START_BLOCKED;
    assert(mfoc_motor_SensorlessStart(&motor, -MFOC_HALF,
        MFOC_SCALAR(0.04f)) == MFOC_RESULT_START_BLOCKED);
    assert(motor.state == MFOC_MOTOR_IDLE && motor.faults == 0U);
    assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_NONE);
    assert(!motor.hold_active && !motor.openloop_active);
    assert(motor.mode == MFOC_MOTOR_MODE_SPEED && motor.speed_ref == MFOC_HALF);
    assert(motor.speed_iq == MFOC_ZERO && motor.openloop.angle.wBam32 == 0U);
    motor_port_fake.enable = MFOC_RESULT_OK;
    assert(mfoc_motor_SensorlessStart(&motor, sign * MFOC_HALF,
        MFOC_SCALAR(0.04f)) == MFOC_RESULT_OK);
    assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_RAMP && motor.hold_active);
    motor_port_fake.feedback_step = MFOC_RESULT_INVALID_STATE;
    mfoc_angle_t held = motor.openloop.angle;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(motor.openloop.angle.wBam32 == held.wBam32);
    motor_port_fake.time_ms = MFOC_MOTOR_ALIGN_TIME_MS + 1U;
    assert(mfoc_motor_Run(&motor) == MFOC_RESULT_OK);
    unsigned ticks = 0U;
    while (motor.sensorless_start.state == MFOC_SENSORLESS_START_RAMP && ticks < 50000U) {
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
        ++ticks;
    }
    assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_ACQUIRE);
    assert(motor.sensorless_start.remaining ==
        sample_hz * MFOC_START_HANDOVER_MS / 1000U);
    /* At half base speed, one tick advances fb / (2 * fs) turns.
     * Allow binary32 gain rounding in BAM32 counts. */
    double delta = sign * 0.5 * 4294967296.0 * base_hz / sample_hz;
    assert(fabs(motor.openloop.delta - delta) <= 4.0);
    assert(motor.current_cmd.qD == current_command.qD);
    assert(motor.current_cmd.qQ == current_command.qQ);
    return motor;
}

static void qualified_step(mfoc_motor_t *motor)
{
    mfoc_openloop_t next = motor->openloop;
    mfoc_openloop_Step(&next);
    motor_port_fake.feedback_step = MFOC_RESULT_OK;
    motor_port_fake.feedback.speed = motor->speed_ref;
    motor_port_fake.feedback.angle = mfoc_angle_add_scalar(next.angle,
        MFOC_SCALAR(-0.01f));
    assert(mfoc_motor_Step(motor) == MFOC_RESULT_OK);
}

/** @brief Tune startup and operating floors independently. @return None. */
static void instance_handover(int sign)
{
    const uint32_t fs = 20000U;
    mfoc_motor_cfg_t cfg = config(fs, 400.0f);
    cfg.align_time_ms = 200U;
    cfg.openloop.accel = MFOC_SCALAR(30.0f);
    cfg.sensorless = (mfoc_sensorless_start_cfg_t){
        .handover_min_speed_pu = MFOC_SCALAR(0.30f),
        .run_min_speed_pu = MFOC_SCALAR(0.10f),
        .blend_turns_per_sec = MFOC_SCALAR(0.25f),
    };
    motor_port_fake = (motor_port_fake_t){.enable_delay_ticks = 77U};
    mfoc_motor_t motor = {0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    const mfoc_scalar_t current = MFOC_SCALAR(0.04f);
    const mfoc_scalar_t run = sign * cfg.sensorless.run_min_speed_pu;
    const mfoc_scalar_t handover = sign * cfg.sensorless.handover_min_speed_pu;
    assert(mfoc_motor_SensorlessStart(&motor, run, current) ==
        MFOC_RESULT_OUT_OF_RANGE);
    assert(mfoc_motor_SensorlessStart(&motor, handover, current) ==
        MFOC_RESULT_OK);
    assert(mfoc_motor_SetSpeed(&motor, run) == MFOC_RESULT_INVALID_STATE);
    motor_port_fake.feedback_step = MFOC_RESULT_INVALID_STATE;
    motor_port_fake.time_ms += cfg.align_time_ms - 1U;
    assert(mfoc_motor_Run(&motor) == MFOC_RESULT_OK);
    assert(motor.hold_active);
    ++motor_port_fake.time_ms;
    assert(mfoc_motor_Run(&motor) == MFOC_RESULT_OK);
    assert(!motor.hold_active);
    for (unsigned n = 0U; n < 300U &&
            motor.sensorless_start.state == MFOC_SENSORLESS_START_RAMP; ++n) {
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    }
    assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_ACQUIRE);
    qualified_step(&motor);
    assert(motor.sensorless_start.captured);
    assert(motor.sensorless_start.offset > 0);
    const int32_t offset = motor.sensorless_start.offset;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(offset - motor.sensorless_start.offset == 53687);
    for (unsigned n = 0U; n < 1300U &&
            motor.sensorless_start.state == MFOC_SENSORLESS_START_ACQUIRE;
            ++n) {
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    }
    assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_NONE);
    assert(mfoc_motor_SetSpeed(&motor, sign * MFOC_SCALAR(0.09f)) ==
        MFOC_RESULT_OUT_OF_RANGE);
    assert(mfoc_motor_SetSpeed(&motor, run) == MFOC_RESULT_OK);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);

    cfg.sensorless.run_min_speed_pu = MFOC_HALF;
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OUT_OF_RANGE);
    cfg.sensorless.run_min_speed_pu = MFOC_SCALAR(0.10f);
    cfg.sensorless.blend_turns_per_sec = MFOC_SCALAR(10000.0f);
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OUT_OF_RANGE);
    cfg.openloop.sample_hz = 4000000U;
    cfg.sensorless.blend_turns_per_sec = MFOC_SCALAR(0.00003f);
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OUT_OF_RANGE);
}

/** @brief Convert each supplied timing field and preserve independent defaults. */
static void instance_timing(void)
{
    mfoc_motor_cfg_t cfg = config(16000U, 400.0f);
    cfg.sensorless.handover_ms = 1601U;
    cfg.sensorless.stable_ms = 15U;
    cfg.sensorless.iq_update_ms = 3U;
    cfg.sensorless.iq_angle_gain = MFOC_SCALAR(0.25f);
    cfg.sensorless.iq_slew_pu_s = MFOC_SCALAR(0.1f);
    mfoc_motor_t motor = {0};
    motor_port_fake = (motor_port_fake_t){0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    assert(motor.sensorless_start.timeout_ticks == 25616U);
    assert(motor.sensorless_start.stable_ticks == 240U);
    assert(motor.sensorless_start.iq_ticks == 48U);
    assert(motor.sensorless_start.iq_gain == MFOC_SCALAR(0.25f * 0.003f));
    assert(motor.sensorless_start.iq_step == mfoc_from_float(
        mfoc_to_float(cfg.sensorless.iq_slew_pu_s) * 0.003f));

    cfg.sensorless.handover_ms = UINT32_MAX;
    const unsigned port_inits = motor_port_fake.port_inits;
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OUT_OF_RANGE);
    assert(motor_port_fake.port_inits == port_inits);
    assert(motor.sensorless_start.timeout_ticks == 25616U);
}

/** @brief Check BAM32 step conversion and the disabled open-loop profile. */
static void blend_step_boundaries(void)
{
    mfoc_sensorless_start_cfg_t cfg = {0};
    mfoc_sensorless_start_t startup = {.offset_step = 42};
    cfg.blend_turns_per_sec = MFOC_SCALAR(0.25f);
    assert(mfoc_sensorless_start_Prepare(&startup, 0U, &cfg) == MFOC_RESULT_OK);
    assert(startup.offset_step == 0 && startup.timeout_ticks == 0U);
    assert(startup.run_min_speed_pu == MFOC_SCALAR(MFOC_RUN_MIN_SPEED_PU));

    cfg.blend_turns_per_sec = MFOC_ZERO;
    assert(mfoc_sensorless_start_Prepare(&startup, 20000U, &cfg) ==
        MFOC_RESULT_OK);
    const int32_t profile_step = startup.offset_step;
    cfg.blend_turns_per_sec = MFOC_SCALAR(MFOC_START_BLEND_TURNS_S);
    assert(mfoc_sensorless_start_Prepare(&startup, 20000U, &cfg) ==
        MFOC_RESULT_OK);
    assert(profile_step > 0 && startup.offset_step == profile_step);

    const struct {
        mfoc_scalar_t blend;
        uint32_t sample_hz;
        int32_t step; /* Zero indicates that the conversion must be rejected. */
    } cases[] = {
#if defined(MFOC_NUMERIC_FLOAT)
        {1.0f, 7U, 613566784}, /* binary32 division before integer truncation */
        {NAN, 20000U, 0},
        {INFINITY, 20000U, 0},
        {-INFINITY, 20000U, 0},
        {0x1.fffffep-18f, 32768U, 0},
        {0x1p-17f, 32768U, 1},
        {0x1.fffffep13f, 32768U, 2147483520},
        {0x1p14f, 32768U, 0},
#else
        {-1, 20000U, 0},
        {INT32_MIN, 20000U, 0},
        {1, 131073U, 0},
        {1, 131072U, 1},
        {INT32_MAX, 131072U, INT32_MAX},
        {INT32_C(1073741824), 65536U, 0},
        {INT32_MAX, 131071U, 0},
#endif
    };
    for (unsigned n = 0U; n < sizeof(cases) / sizeof(cases[0]); ++n) {
        cfg.blend_turns_per_sec = cases[n].blend;
        const mfoc_result_t rc = mfoc_sensorless_start_Prepare(&startup,
            cases[n].sample_hz, &cfg);
        if (cases[n].step == 0) {
            assert(rc == MFOC_RESULT_OUT_OF_RANGE);
        } else {
            assert(rc == MFOC_RESULT_OK && startup.offset_step == cases[n].step);
        }
    }
}

/** @brief Enter ACQUIRE only once a fractional ramp has reached target. */
static void slow_ramp_acquisition(void)
{
    const uint32_t fs = 40000U;
    mfoc_motor_cfg_t cfg = config(fs, 50.0f);
    cfg.openloop.accel = MFOC_SCALAR(0.005f);
    cfg.sensorless.handover_min_speed_pu = MFOC_SCALAR(0.003f);
    cfg.sensorless.run_min_speed_pu = MFOC_SCALAR(0.002f);
    mfoc_motor_t motor = {0};
    motor_port_fake = (motor_port_fake_t){0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    assert(mfoc_motor_SensorlessStart(&motor,
        -cfg.sensorless.handover_min_speed_pu, MFOC_SCALAR(0.04f)) ==
        MFOC_RESULT_OK);
    motor_port_fake.time_ms = MFOC_MOTOR_ALIGN_TIME_MS;
    motor_port_fake.feedback_step = MFOC_RESULT_INVALID_STATE;
    assert(mfoc_motor_Run(&motor) == MFOC_RESULT_OK);
    unsigned n = 0U;
    while (motor.sensorless_start.state == MFOC_SENSORLESS_START_RAMP &&
            n < 25000U) {
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
        ++n;
    }
    assert(n > 23700U && n < 24300U);
    assert(motor.openloop.delta == motor.openloop.target);
    assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_ACQUIRE);
    assert(motor.sensorless_start.remaining ==
        fs * MFOC_START_HANDOVER_MS / 1000U);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
}

#if MFOC_SMO_STAGGER_SPEED_PI && defined(MFOC_NUMERIC_FIXED) && \
    MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_SMO
/** @brief Exercise each capture phase and preserve the speed-loop cadence. */
static void stagger_speed_window(uint16_t span)
{
    const mfoc_motor_t started = start(1, MFOC_MOTOR_RUN_FREQ_HZ, 400.0f);
    for (uint16_t phase = 0U; phase < span; ++phase) {
        mfoc_motor_t motor = started;
        motor.speed_divider = span;
        mfoc_smo_t *smo = &motor.feedback.smo;
        smo->c.speed_span = span;
        smo->speed_count = phase;
        mfoc_openloop_t next = motor.openloop;
        mfoc_openloop_Step(&next);
        motor_port_fake.feedback_step = MFOC_RESULT_OK;
        motor_port_fake.feedback.angle = next.angle;
        motor_port_fake.feedback.speed = motor.speed_ref;
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
        assert(motor.mode == MFOC_MOTOR_MODE_SPEED);
        const unsigned until_due = phase == 0U ? 0U : (unsigned)span - phase;
        assert(motor.speed_count == until_due);
        motor_port_fake.feedback.speed -= MFOC_SCALAR(0.1f);

        uint16_t previous_phase = phase;
        unsigned updates = 0U;
        for (unsigned frame = 0U; frame < 2U * span; ++frame) {
            /* The fake Feedback leaves the post-observer phase to this test. */
            smo->speed_count = (uint16_t)((previous_phase + 1U) % span);
            const mfoc_scalar_t previous_iq = motor.speed_iq;
            assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
            if (previous_phase == 0U) {
                assert(motor.speed_count == span - 1U);
                assert(motor.speed_iq != previous_iq);
                ++updates;
            } else {
                assert(motor.speed_iq == previous_iq);
            }
            previous_phase = smo->speed_count;
        }
        assert(updates == 2U);
    }

    /* A different configured window falls back to the old cadence. */
    mfoc_motor_t motor = started;
    motor.feedback.smo.c.speed_span = 1000U;
    motor.feedback.smo.speed_count = 510U;
    mfoc_openloop_t next = motor.openloop;
    mfoc_openloop_Step(&next);
    motor_port_fake.feedback.angle = next.angle;
    motor_port_fake.feedback.speed = motor.speed_ref;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(motor.speed_count == motor.speed_divider - 1U);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
    assert(motor.speed_count == 0U);
}
#endif

static void handover(int sign, uint32_t sample_hz, float base_hz)
{
    mfoc_motor_t motor = start(sign, sample_hz, base_hz);
    qualified_step(&motor);
    assert(motor.sensorless_start.captured);
    assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_ACQUIRE);
    assert(motor.sensorless_start.stable == 0U);
    mfoc_angle_t forced = motor.openloop.angle;
    int32_t previous = motor.sensorless_start.offset;
    while (motor.sensorless_start.offset != 0) {
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
        assert(motor.sensorless_start.offset >= 0 && motor.sensorless_start.offset < previous);
        previous = motor.sensorless_start.offset;
    }
    assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_ACQUIRE);
    motor_port_fake.feedback.speed = MFOC_ZERO;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(motor.sensorless_start.stable == 0U);
    motor_port_fake.feedback.speed = motor.speed_ref;
    uint32_t stable_ticks = (sample_hz * MFOC_START_STABLE_MS + 999U) / 1000U;
    for (unsigned n = 0; n < stable_ticks; ++n) {
        assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_ACQUIRE);
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    }
    assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_NONE);
    assert(motor.mode == MFOC_MOTOR_MODE_SPEED);
    assert(motor.openloop.angle.wBam32 == forced.wBam32);
    assert(motor.current_cmd.qD == current_command.qD);
    assert(motor.current_cmd.qQ == current_command.qQ);
    mfoc_scalar_t saved_speed = motor.speed_ref;
    assert(mfoc_motor_SetSpeed(&motor, MFOC_ZERO) ==
        MFOC_RESULT_OUT_OF_RANGE);
    assert(mfoc_motor_SetSpeed(&motor, -saved_speed) ==
        MFOC_RESULT_OUT_OF_RANGE);
    assert(motor.speed_ref == saved_speed);
    assert(mfoc_motor_SetSpeed(&motor, saved_speed) == MFOC_RESULT_OK);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
}

/* Lose feedback on either side of capture, or cancel a captured start. */
static void interrupted_capture(bool cancel)
{
    mfoc_motor_t motor = start(1, MFOC_MOTOR_RUN_FREQ_HZ, 400.0f);
    motor_port_fake.feedback_step = MFOC_RESULT_IO;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(!motor.sensorless_start.captured && motor_port_fake.enabled);
    qualified_step(&motor);
    assert(motor.sensorless_start.captured && motor.sensorless_start.offset != 0);
    const unsigned writes = motor_port_fake.writes;
    if (cancel) {
        assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
        assert(motor.faults == 0U);
    } else {
        motor_port_fake.feedback_step = MFOC_RESULT_IO;
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_IO);
        assert(motor.state == MFOC_MOTOR_FAULT && !motor_port_fake.enabled);
        assert(motor.faults == MFOC_MOTOR_FAULT_FEEDBACK);
        assert(mfoc_motor_ClearFault(&motor) == MFOC_RESULT_OK);
    }
    assert(!motor_port_fake.enabled && motor_port_fake.writes == writes);
    assert(mfoc_motor_SensorlessStart(&motor, -MFOC_HALF,
           MFOC_SCALAR(0.04f)) == MFOC_RESULT_OK);
    assert(motor.hold_active && motor_port_fake.enabled);
    assert(motor.sensorless_start.state == MFOC_SENSORLESS_START_RAMP);
    assert(!motor.sensorless_start.captured && motor.sensorless_start.offset == 0);
    assert(motor.speed_iq < MFOC_ZERO && motor.speed_count == 0U);
    assert(!motor.previous_voltage_ab_valid);
    motor_port_fake.feedback_step = MFOC_RESULT_IO;
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    assert(motor.previous_voltage_ab_valid && motor_port_fake.writes == writes + 2U);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
}

/* Exercise adaptation through the real ISR with a controlled load angle. */
static void load_step(mfoc_motor_t *motor, int sign, float degrees,
    float lag)
{
    mfoc_openloop_t next = motor->openloop;
    mfoc_openloop_Step(&next);
    motor_port_fake.feedback_step = MFOC_RESULT_OK;
    motor_port_fake.feedback.angle = mfoc_angle_add_scalar(next.angle,
        mfoc_from_float((float)sign * (90.0f - degrees) / 360.0f));
    motor_port_fake.feedback.speed = motor->speed_ref -
        mfoc_from_float((float)sign * lag);
    assert(mfoc_motor_Step(motor) == MFOC_RESULT_OK);
}

static void adjustment(int sign)
{
    mfoc_motor_t motor = start(sign, MFOC_MOTOR_RUN_FREQ_HZ, 400.0f);
    mfoc_scalar_t initial = mfoc_abs(motor.speed_iq);
    for (unsigned n = 0; n < 2000U; ++n) {
        mfoc_scalar_t previous = mfoc_abs(motor.speed_iq);
        load_step(&motor, sign, 30.0f, 0.0f);
        float change = mfoc_to_float(previous - mfoc_abs(motor.speed_iq));
        assert(change >= 0.0f);
        assert(change <= mfoc_to_float(motor.sensorless_start.iq_step) + 0.000001f);
        if (n + 1U < motor.sensorless_start.iq_ticks) {
            assert(mfoc_abs(motor.speed_iq) == initial);
        }
    }
    mfoc_scalar_t reduced = mfoc_abs(motor.speed_iq);
    assert(reduced < initial && reduced > MFOC_ZERO);
    for (unsigned n = 0; n < 2000U; ++n) {
        load_step(&motor, sign, 110.0f, 0.0f);
    }
    assert(mfoc_abs(motor.speed_iq) > reduced);
    assert(mfoc_abs(motor.speed_iq) <= initial);
    assert((motor.speed_iq > MFOC_ZERO) == (sign > 0));
    mfoc_motor_t lagging = motor;
    mfoc_motor_t leading = motor;
    for (unsigned n = 0; n < 1000U; ++n) {
        load_step(&lagging, sign, 60.0f, 0.1f);
        load_step(&leading, sign, 60.0f, -0.1f);
    }
    assert(mfoc_abs(lagging.speed_iq) > mfoc_abs(leading.speed_iq));
    for (unsigned n = 0; n < 15000U; ++n) {
        load_step(&motor, sign, 0.0f, 0.0f);
        assert(mfoc_abs(motor.speed_iq) > MFOC_ZERO);
        assert(mfoc_abs(motor.speed_iq) <= initial);
    }
}

int main(void)
{
    instance_handover(1);
    instance_handover(-1);
    instance_timing();
    blend_step_boundaries();
    slow_ramp_acquisition();
#if MFOC_SMO_STAGGER_SPEED_PI && defined(MFOC_NUMERIC_FIXED) && \
    MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_SMO
    stagger_speed_window(20U);
    stagger_speed_window(300U);
#endif
    interrupted_capture(false);
    interrupted_capture(true);
    adjustment(1);
    adjustment(-1);
    for (int sign = -1; sign <= 1; sign += 2) {
        handover(sign, MFOC_MOTOR_RUN_FREQ_HZ, 400.0f);
#if !MFOC_FEEDBACK_ENABLE_HFI
        handover(sign, 16000U, 250.0f);
#endif
    }
    mfoc_motor_t motor = start(1, MFOC_MOTOR_RUN_FREQ_HZ, 400.0f);
    for (unsigned n = 0; n < motor.sensorless_start.timeout_ticks; ++n) {
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    }
    assert(mfoc_motor_Step(&motor) == MFOC_RESULT_SAFETY);
    assert(motor.state == MFOC_MOTOR_FAULT && !motor_port_fake.enabled);
    return 0;
}
