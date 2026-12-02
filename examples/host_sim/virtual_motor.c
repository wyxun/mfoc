/** @file virtual_motor.c Host Port with sampled sensors and PWM shadow registers. */
#include "mfoc_encoder.h"
#include "mfoc_hall.h"
#include "mfoc_motor.h"
#include "mfoc_port.h"
#include "sim_pmsm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error "The virtual motor example requires assertions"
#endif
#define TICKS_PER_FRAME 256U
typedef enum { VIRTUAL_IDEAL, VIRTUAL_HALL, VIRTUAL_ENCODER } virtual_sensor_t;
/* A board has one Port binding. Reset all of it between motor profiles. */
typedef struct {
    sim_pmsm_t plant;
    virtual_sensor_t sensor;
    mfoc_tick_t ticks;
    double bus_v, applied_bus_v, base_v, base_a, speed_base_hz;
    mfoc_uvw_t active, pending, applied;
    bool enabled;
    mfoc_result_t sample_error, pwm_error, hall_status;
    double current_spike_pu, current_noise_pu, peak_phase_a;
    sim_pmsm_hall_t hall_layout;
    mfoc_hall_cfg_t hall_cfg;
    mfoc_hall_t hall;
    uint8_t hall_xor, hall_code;
    bool drop_hall_edge, override_hall_code;
    mfoc_encoder_cfg_t encoder_cfg;
    mfoc_encoder_t encoder;
    uint32_t encoder_cpr, encoder_period;
    bool drop_encoder, encoder_inverted;
    double encoder_offset_turns;
} virtual_port_t;
static virtual_port_t port;
static const mfoc_uvw_t neutral = {MFOC_HALF, MFOC_HALF, MFOC_HALF};
static double electrical_turns(void) {
    return port.plant.state.theta * port.plant.params.pole_pairs / SIM_PMSM_TAU;
}
static mfoc_angle_t angle_from_turns(double turns) {
    return (mfoc_angle_t){(uint32_t)(uint64_t)((turns - floor(turns)) * 4294967296.0)};
}
static mfoc_angle_t encoder_raw(void) {
    uint32_t count = sim_pmsm_encoder_count(&port.plant, port.encoder_cpr,
        port.encoder_inverted, port.encoder_offset_turns);
    return mfoc_encoder_CountToBam32(count, port.encoder_cpr);
}
mfoc_tick_t mfoc_port_tick(void) { return port.ticks * TICKS_PER_FRAME; }
uint32_t mfoc_port_tick_frequency(void) { return MFOC_MOTOR_RUN_FREQ_HZ * TICKS_PER_FRAME; }
mfoc_result_t mfoc_port_init(const mfoc_port_cfg_t *cfg) {
    uint32_t clock = mfoc_port_tick_frequency();
    port.base_a = cfg->current_base_milliamp / 1000.0;
    port.base_v = cfg->voltage_base_millivolt / 1000.0;
    port.speed_base_hz = mfoc_to_float(cfg->electrical_speed_base_hz);
    if (port.sensor == VIRTUAL_HALL) {

        mfoc_hall_cfg_t *hall = &port.hall_cfg;
        hall->electrical_speed_base_hz = cfg->electrical_speed_base_hz;
        uint32_t configured = 0;
        for (unsigned i = 0; i < 6U; ++i)
            configured |= hall->sectors[i].code | hall->sectors[i].start.wBam32;
        for (unsigned i = 0; !configured && i < 6U; ++i) {
            hall->sectors[i] = (mfoc_hall_sector_t){
                port.hall_layout.codes[i] ^ port.hall_xor,
                angle_from_turns(port.hall_layout.starts[i])};
        }
        mfoc_result_t rc = mfoc_hall_Init(&port.hall, hall, clock);
        if (rc != MFOC_RESULT_OK) { return rc; }
        uint8_t raw = sim_pmsm_hall_code(&port.hall_layout, electrical_turns());
        return mfoc_hall_OnEdge(&port.hall, raw ^ port.hall_xor, mfoc_port_tick());
    }
    if (port.sensor == VIRTUAL_ENCODER) {
        mfoc_encoder_cfg_t *encoder = &port.encoder_cfg;
        encoder->electrical_speed_base_hz = cfg->electrical_speed_base_hz;
        if (!encoder->speed_filter_alpha) { encoder->speed_filter_alpha = MFOC_ONE; }
        port.encoder_period = (MFOC_MOTOR_RUN_FREQ_HZ + 999U) / 1000U;
        mfoc_result_t rc = mfoc_encoder_Init(&port.encoder, encoder, cfg->pole_pairs, clock);
        if (rc != MFOC_RESULT_OK || port.drop_encoder) { return rc; }
        return mfoc_encoder_Update(&port.encoder, encoder_raw(), mfoc_port_tick());
    }
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_port_bus(mfoc_scalar_t *bus) {
    *bus = mfoc_from_float((float)(port.bus_v / port.base_v));
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_port_position_run(void) {
    if (port.sensor != VIRTUAL_ENCODER || port.drop_encoder ||
        port.ticks % port.encoder_period != 0U) { return MFOC_RESULT_OK; }
    return mfoc_encoder_Update(&port.encoder, encoder_raw(), mfoc_port_tick());
}
mfoc_result_t mfoc_port_position(mfoc_angle_t *angle, mfoc_scalar_t *speed) {
    if (!MFOC_FEEDBACK_ENABLE_POSITION) { return MFOC_RESULT_INVALID_STATE; }
    if (port.sensor == VIRTUAL_HALL) {
        mfoc_result_t status = port.hall_status;
        port.hall_status = MFOC_RESULT_OK;
        return status == MFOC_RESULT_OK ?
            mfoc_hall_Step(&port.hall, mfoc_port_tick(), angle, speed) : status;
    }
    if (port.sensor == VIRTUAL_ENCODER) { return mfoc_encoder_Step(&port.encoder, mfoc_port_tick(), angle, speed); }
    *angle = angle_from_turns(electrical_turns());
    *speed = mfoc_from_float((float)(port.plant.state.omega *
        port.plant.params.pole_pairs / (SIM_PMSM_TAU * port.speed_base_hz)));
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_port_position_calibrate_zero(mfoc_angle_t held) {
    if (port.sensor != VIRTUAL_ENCODER) { return MFOC_RESULT_INVALID_STATE; }
    if (port.drop_encoder) { return MFOC_RESULT_IO; }
    return mfoc_encoder_CalibrateZero(&port.encoder, encoder_raw(), held, mfoc_port_tick());
}
/* Publish captures on the same clock as ADC frames, with finer resolution. */
static void capture_hall_edges(double before, double after, mfoc_tick_t start) {
    double from = before, edge;
    uint8_t code;
    while (sim_pmsm_hall_edge(&port.hall_layout, from, after, &edge, &code)) {
        if (!port.drop_hall_edge) {
            double offset = (edge - before) * TICKS_PER_FRAME / (after - before);
            mfoc_tick_t tick = start + (mfoc_tick_t)fmax(1.0, ceil(offset));
            code = port.override_hall_code ? port.hall_code : code ^ port.hall_xor;
            mfoc_result_t status = mfoc_hall_OnEdge(&port.hall, code, tick);
            if (port.hall_status == MFOC_RESULT_OK) { port.hall_status = status; }
            port.override_hall_code = false;
        }
        port.drop_hall_edge = false;
        if (edge == after) { break; }
        from = nextafter(edge, after);
    }
}
/* The ADC at k observes the completed interval, before control computes u[k]. */
static void advance(void) {
    double before = electrical_turns();
    mfoc_tick_t start = mfoc_port_tick();
    port.applied = port.active;
    port.applied_bus_v = port.bus_v;
    const double u = mfoc_to_float(port.applied.qU), v = mfoc_to_float(port.applied.qV);
    const double w = mfoc_to_float(port.applied.qW);
    port.plant.open_bridge = !port.enabled;
    sim_pmsm_step(&port.plant, port.applied_bus_v * (2.0 * u - v - w) / 3.0,
        port.applied_bus_v * (v - w) / sqrt(3.0), 1.0 / MFOC_MOTOR_RUN_FREQ_HZ, 4U);
    ++port.ticks;
    if (MFOC_PWM_PRELOAD_DELAY) { port.active = port.pending; }
    if (port.sensor == VIRTUAL_HALL) { capture_hall_edges(before, electrical_turns(), start); }
}
mfoc_result_t mfoc_port_current(mfoc_uvw_t *current) {
    mfoc_result_t rc = port.sample_error;
    port.sample_error = MFOC_RESULT_OK;
    if (rc != MFOC_RESULT_OK) { return rc; }
    double phase[3];
    sim_pmsm_phase_currents(&port.plant, phase);
    double peak = fmax(fabs(phase[0]), fmax(fabs(phase[1]), fabs(phase[2])));
    port.peak_phase_a = fmax(port.peak_phase_a, peak);
    /* One disturbance per ADC frame, with zero common-mode current. */
    uint32_t rng = (uint32_t)port.ticks * UINT32_C(1664525) + UINT32_C(1013904223);
    double offset = port.current_spike_pu + (2.0 * (rng >> 16) / 65535.0 - 1.0) * port.current_noise_pu;
    *current = (mfoc_uvw_t){
        mfoc_from_float((float)(phase[0] / port.base_a + offset)),
        mfoc_from_float((float)(phase[1] / port.base_a - offset)),
        mfoc_from_float((float)(phase[2] / port.base_a))};
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_port_pwm(const mfoc_uvw_t *duty) {
    if (!port.enabled) { return MFOC_RESULT_SAFETY; }
    mfoc_result_t rc = port.pwm_error;
    port.pwm_error = MFOC_RESULT_OK;
    if (rc != MFOC_RESULT_OK) { return rc; }
    if (MFOC_PWM_PRELOAD_DELAY) { port.pending = *duty; }
    else { port.active = *duty; }
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_port_pwm_start(const mfoc_uvw_t *initial) {
    port.active = port.pending = *initial;
    port.enabled = true;
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_port_pwm_stop(void) {
    port.enabled = false;
    port.active = port.pending = neutral;
    return MFOC_RESULT_OK;
}
static mfoc_pi_params_t pi_gains(double kp, double ki_ts, mfoc_scalar_t max) {
    return (mfoc_pi_params_t){mfoc_from_float((float)kp), mfoc_from_float((float)ki_ts), -max, max, -max, max};
}
static mfoc_motor_cfg_t motor_config(bool second_motor) {
    /* Read the nominal profile, never the running plant's parameters. */
    const sim_pmsm_profile_t *m = second_motor ? &sim_pmsm_motor_b : &sim_pmsm_motor_a;
    const sim_pmsm_params_t p = m->params;
    const double vb = m->bus_voltage, ib = m->current_base, wb = SIM_PMSM_TAU * m->speed_base_hz;
    const double current_bw = SIM_PMSM_TAU * (second_motor ? 1200 : 550), speed_bw = SIM_PMSM_TAU * 12;
    const double g = 1.5 * p.pole_pairs * p.pole_pairs * p.flux * ib / (p.inertia * wb);
    const mfoc_scalar_t max = MFOC_SCALAR(0.65f);
    const mfoc_pi_params_t current = pi_gains(p.ld * ib / vb * current_bw,
        p.rs * ib / vb * current_bw / MFOC_MOTOR_RUN_FREQ_HZ, MFOC_SCALAR(0.58f));
    return (mfoc_motor_cfg_t){
        .params = {(uint16_t)p.pole_pairs, mfoc_from_float((float)(p.rs * ib / vb)),
            mfoc_from_float((float)(p.ld * wb * ib / vb)), mfoc_from_float((float)(p.lq * wb * ib / vb)),
            mfoc_from_float((float)(p.flux * wb / vb)), MFOC_ZERO},
        .current_base_milliamp = (uint32_t)(1000 * ib), .voltage_base_millivolt = (uint32_t)(1000 * vb),
        .electrical_speed_base_hz = mfoc_from_float((float)m->speed_base_hz),
        .limits = {.i_max = max, .speed_max = MFOC_ONE,
                   .i_fault = MFOC_SCALAR(0.85f), .i_fault_samples = 2U},
        .core = {.d = current, .q = current, .bus = MFOC_ONE},
        .speed = pi_gains(2 * speed_bw / g, speed_bw * speed_bw / (g * MFOC_SPEED_RUN_FREQ_HZ), max),
        .speed_divider = MFOC_SPEED_LOOP_DIVIDER,
        .openloop = {.sample_hz = MFOC_MOTOR_RUN_FREQ_HZ, .accel = MFOC_SCALAR(0.12f)},
        .feedback = {
            .smo = {.sample_hz = MFOC_MOTOR_RUN_FREQ_HZ, .cutoff_rad_s = 4000U,
                    .h = MFOC_SCALAR(0.42f), .i_limit = MFOC_ONE, .boundary = MFOC_SCALAR(0.12f), .min_bemf = MFOC_SCALAR(0.01f)},
            .flux = {.sample_hz = MFOC_MOTOR_RUN_FREQ_HZ, .gain = MFOC_SCALAR(0.3f),
                     .pll_kp = MFOC_SCALAR(0.5f), .pll_ki = MFOC_SCALAR(100.0f)},
#if MFOC_FEEDBACK_ENABLE_EKF
            .ekf = {.sample_hz = MFOC_MOTOR_RUN_FREQ_HZ, .q = MFOC_EKF_Q,
                    .r = MFOC_EKF_R, .p0 = MFOC_EKF_P0, .min_speed = MFOC_EKF_MIN_SPEED,
                    .max_angle_var = MFOC_EKF_MAX_ANGLE_VAR, .max_speed_var = MFOC_EKF_MAX_SPEED_VAR},
#endif
        },
    };
}
static void reset_port(bool second_motor, virtual_sensor_t sensor, double initial_theta) {
    const sim_pmsm_profile_t *m = second_motor ? &sim_pmsm_motor_b : &sim_pmsm_motor_a;
    port = (virtual_port_t){.plant = {.params = m->params, .state = {.theta = initial_theta}},
        .sensor = sensor, .bus_v = m->bus_voltage, .encoder_cpr = 4096U,
        .hall_cfg.timeout_ms = 100U, .encoder_cfg.timeout_ms = 10U,
        .hall_layout = {{0, .163, .337, .499, .670, .835}, {1, 5, 4, 6, 2, 3}}};
}
static mfoc_result_t frame(mfoc_motor_t *motor) {
    advance();
    mfoc_result_t rc = mfoc_motor_Run(motor);
    return rc == MFOC_RESULT_OK ? mfoc_motor_Step(motor) : rc;
}

#if MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_SMO
#define VIRTUAL_ESTIMATE(m) ((m)->feedback.smo_output)
#elif MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_FLUX
#define VIRTUAL_ESTIMATE(m) ((m)->feedback.flux_output)
#elif MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_EKF
#define VIRTUAL_ESTIMATE(m) ((m)->feedback.ekf_output)
#endif
#define DEMO_SENSORLESS (MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_SMO || \
    MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_FLUX || MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_EKF)
static double estimate_turns(const mfoc_motor_t *motor) {
#ifdef VIRTUAL_ESTIMATE
    return VIRTUAL_ESTIMATE(motor).valid ? VIRTUAL_ESTIMATE(motor).angle.wBam32 / 4294967296.0 : NAN;
#else
    (void)motor;
    mfoc_angle_t angle;
    mfoc_scalar_t speed;
    return mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK ? angle.wBam32 / 4294967296.0 : NAN;
#endif
}
static void csv_sample(FILE *csv, char label, const mfoc_motor_t *m, double estimate, double error) {
    const double truth = electrical_turns();
    const sim_pmsm_state_t *s = &port.plant.state;
    const char *phase = m->faults ? "fault" : m->hold_active ? "align" :
        m->sensorless_start.state == MFOC_SENSORLESS_START_RAMP ? "ramp" :
        m->sensorless_start.state == MFOC_SENSORLESS_START_ACQUIRE ?
            (m->sensorless_start.captured ? "blend" : "acquire") : "closed";
    fprintf(csv, "%c,%.6f,%.6f,%.6f,%.6f,%.8f,%.8f,%.5f,%.5f,%.5f,%.5f,%.6f,%s,%u,%.6f,%.6f,%.6f\n",
        label, (double)port.ticks / MFOC_MOTOR_RUN_FREQ_HZ, s->id, s->iq, s->omega,
        truth - floor(truth), estimate, error, mfoc_to_float(port.applied.qU),
        mfoc_to_float(port.applied.qV), mfoc_to_float(port.applied.qW), port.applied_bus_v,
        phase, (unsigned)m->faults, mfoc_to_float(m->current_cmd.qD),
        mfoc_to_float(m->current_cmd.qQ), mfoc_to_float(m->speed_ref));
}
static void fault_demo(mfoc_motor_t *motor, FILE *csv) {
    for (unsigned i = 0; i < 3U + MFOC_MOTOR_SW_OVERCURRENT_ENABLE; ++i) {
        assert(mfoc_motor_Start(motor) == MFOC_RESULT_OK);
        if (i == 0U) { port.sample_error = MFOC_RESULT_IO; }
        if (i == 1U) { port.pwm_error = MFOC_RESULT_IO; }
        if (i == 2U) { assert(mfoc_motor_Trip(motor, MFOC_MOTOR_FAULT_EXTERNAL) == MFOC_RESULT_OK); }
        if (i == 3U) { port.current_spike_pu = 1.5; assert(frame(motor) == MFOC_RESULT_OK); }
        if (port.enabled) { assert(frame(motor) != MFOC_RESULT_OK); }
        assert(!port.enabled && motor->faults);
        printf("fault=0x%x at tick %u, bridge off\n", (unsigned)motor->faults, (unsigned)port.ticks);
        if (csv) { csv_sample(csv, 'A', motor, NAN, NAN); }
        port.current_spike_pu = 0.0;
        assert(mfoc_motor_ClearFault(motor) == MFOC_RESULT_OK);
    }
}
typedef enum { DEMO_CURRENT, DEMO_SPEED, DEMO_HALL, DEMO_ENCODER,
    DEMO_FAULT, DEMO_OBSERVER, DEMO_DUAL } demo_t;
static void run_motor(demo_t scenario, bool second_motor, int sign, FILE *csv) {
    const bool current = scenario == DEMO_CURRENT;
    virtual_sensor_t sensor = scenario == DEMO_HALL ? VIRTUAL_HALL :
        scenario == DEMO_ENCODER ? VIRTUAL_ENCODER : VIRTUAL_IDEAL;
    mfoc_motor_t motor = {0};
    const mfoc_motor_cfg_t cfg = motor_config(second_motor);
    reset_port(second_motor, sensor, 0.11);
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    if (scenario == DEMO_FAULT) { fault_demo(&motor, csv); return; }
    const mfoc_dq_t ref = {MFOC_ZERO, sign * MFOC_SCALAR(0.1f)};
    if (DEMO_SENSORLESS) {
        assert(mfoc_motor_SensorlessStart(&motor, sign * MFOC_SCALAR(0.45f), MFOC_SCALAR(0.077f)) == MFOC_RESULT_OK);
    } else {
        assert((current ? mfoc_motor_SetCurrent(&motor, &ref) :
            mfoc_motor_SetSpeed(&motor, MFOC_SCALAR(0.3f))) == MFOC_RESULT_OK);
        assert(mfoc_motor_Start(&motor) == MFOC_RESULT_OK);
    }
    const unsigned fs = MFOC_MOTOR_RUN_FREQ_HZ, end = DEMO_SENSORLESS ? 8U * fs : current ? fs : 2U * fs;
    const char label = second_motor ? 'B' : 'A';
    const sim_pmsm_state_t *s = &port.plant.state;
    const double target_a = mfoc_to_float(ref.qQ) * port.base_a;
    double terminal_error = 0.0;
    unsigned settled = 0U;
    for (unsigned k = 0; k < end; ++k) {
        if (!DEMO_SENSORLESS && !current && k == fs / 2U)
            assert(mfoc_motor_SetSpeed(&motor, MFOC_SCALAR(-0.3f)) == MFOC_RESULT_OK);
        if (k == (DEMO_SENSORLESS ? 13U * fs / 2U : fs))
            port.plant.load_torque = DEMO_SENSORLESS ? sign * 0.01 : -0.060;
        if (k == (DEMO_SENSORLESS ? 7U * fs : 3U * fs / 2U)) { port.plant.load_torque = 0.0; }
        assert(frame(&motor) == MFOC_RESULT_OK);
        const double estimate = estimate_turns(&motor);
        const double angle_error = 360.0 * remainder(estimate - electrical_turns(), 1.0);
        const double error = current ? fabs(s->iq - target_a) : fabs(angle_error);
        if (current && error > fabs(target_a) * 0.02) { settled = k + 1U; }
        if (k >= end - fs / 10U) { terminal_error = fmax(terminal_error, error); }
        if (csv && k % (fs / 1000U + (fs < 1000U)) == 0U) { csv_sample(csv, label, &motor, estimate, angle_error); }
    }
    assert(!DEMO_SENSORLESS ||
        (motor.sensorless_start.state == MFOC_SENSORLESS_START_NONE && motor.mode == MFOC_MOTOR_MODE_SPEED));
    printf("%c Id=%.4f A Iq=%.4f A omega=%.4f rad/s peak=%.4f A\n", label, s->id, s->iq, s->omega, port.peak_phase_a);
    if (current) { printf("Iq 2%% band from %.4f s, terminal error %.4f A\n", (double)settled / fs, terminal_error); }
    if (DEMO_SENSORLESS) { printf("Terminal electrical angle error %.4f deg peak\n", terminal_error); }
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK && !port.enabled);
}
int main(int argc, char **argv) {
    const char *name = argc > 1 ? argv[1] : "current";
    const char *const names[] = {"current", "speed", "hall", "encoder", "fault", "sensorless", "dual"};
    const bool position = MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_POSITION;
    unsigned scenario = 0U, count = sizeof(names) / sizeof(names[0]);
    while (scenario < count && strcmp(name, names[scenario])) { ++scenario; }
    const bool supported = scenario < DEMO_OBSERVER ? position :
        scenario == DEMO_OBSERVER ? DEMO_SENSORLESS : (position || DEMO_SENSORLESS);
    if (argc > 3 || scenario == count || !supported) {
        fprintf(stderr, "Expected virtual [scenario [csv]] with a supported scenario; got '%s'\n", name);
        return 2;
    }
    const char *path = argc == 3 && *argv[2] ? argv[2] : NULL;
    FILE *csv = path ? fopen(path, "w") : NULL;
    if (path && !csv) { perror(path); return 2; }
    if (csv) { fputs("motor,t_s,id_a,iq_a,omega_rad_s,true_e_turns,est_e_turns,error_e_deg,"
                    "duty_u,duty_v,duty_w,bus_v,phase,fault_bits,id_cmd_pu,iq_cmd_pu,speed_ref_pu\n", csv); }
    run_motor(scenario, false, 1, csv);
    if (scenario == DEMO_CURRENT) { run_motor(DEMO_CURRENT, false, -1, csv); }
    for (unsigned i = 0; scenario == DEMO_DUAL && i < 2; ++i) { run_motor(scenario, i == 0, 1, csv); }
    if (csv && fclose(csv) != 0) { return 2; }
    puts("Virtual motor closed loop passed");
    return 0;
}
