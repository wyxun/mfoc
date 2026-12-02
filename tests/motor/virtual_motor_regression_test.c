/* Run the teaching example's private, statically bound Port against the real library. */
#define main virtual_motor_example_main
#include "../../examples/host_sim/virtual_motor.c"
#undef main

#include <stdlib.h>
#include <string.h>

static const double tau_rad = 6.2831853071795864769;

static void require_limit(const char *name, double measured, double limit)
{
    if (!(measured < limit)) {
        fprintf(stderr, "%s: measured %.9g, limit %.9g\n", name, measured, limit);
        exit(EXIT_FAILURE);
    }
}

static void test_encoder_index(void)
{
    const double zero = SIM_PMSM_TAU / 8.0;
    const double low = zero * 0.5;
    const double high = zero * 1.5;
    assert(sim_pmsm_encoder_index(low, zero, true, 0.125));
    assert(sim_pmsm_encoder_index(high, zero, true, 0.125));
    assert(!sim_pmsm_encoder_index(zero, low, true, 0.125));
    assert(!sim_pmsm_encoder_index(zero, high, true, 0.125));
    assert(!sim_pmsm_encoder_index(zero, zero, true, 0.125));
    assert(sim_pmsm_encoder_index(-low, -zero, false, 0.125));
    assert(sim_pmsm_encoder_index(-high, -zero, false, 0.125));
    assert(!sim_pmsm_encoder_index(low, high, false, 0.125));
    assert(sim_pmsm_encoder_index(-0.75 * SIM_PMSM_TAU, -SIM_PMSM_TAU,
                                  false, 0.0));
    assert(sim_pmsm_encoder_index(-SIM_PMSM_TAU, SIM_PMSM_TAU, false, 0.0));

    sim_pmsm_t plant = {.params = sim_pmsm_motor_a.params};
    plant.state.theta = zero;
    assert(sim_pmsm_encoder_count(&plant, 4000U, true, 0.125) == 0U);
}

static void test_model(void)
{
    const double dt = 50e-6;
    sim_pmsm_t p = {.params = sim_pmsm_motor_a.params, .locked = true};
    p.params.rs = 1.0;
    double worst = 0;
    for (unsigned axis = 0; axis < 2; ++axis) {
        p.state = (sim_pmsm_state_t){0};
        p.params.ld = axis ? 100e-6 : 180e-6;
        p.params.lq = axis ? 180e-6 : 100e-6;
        for (unsigned k = 1; k <= 40; ++k) {
            sim_pmsm_step(&p, 1.5, -0.75, dt, 4);
            double d = -1.5 * expm1(-(k * dt) / p.params.ld);
            double q = 0.75 * expm1(-(k * dt) / p.params.lq);
            worst = fmax(worst, fmax(fabs(p.state.id / d - 1), fabs(p.state.iq / q - 1)));
        }
    }
    require_limit("locked RL relative error", worst, 0.005);

    /* At theta=0, take an infinitesimal voltage-free step to isolate both
     * inductive cross terms, the PM back EMF and the reluctance torque. */
    p.locked = false;
    p.params.damping = p.params.coulomb_friction = 0;
    const double h = 1e-10;
    for (int sign = -1; sign <= 1; sign += 2) {
        const sim_pmsm_state_t start = {.id = 2, .iq = sign * 3, .omega = 12};
        p.state = start;
        double we = start.omega * p.params.pole_pairs;
        double d = (-p.params.rs * start.id + we * p.params.lq * start.iq) / p.params.ld;
        double q = (-p.params.rs * start.iq - we * (p.params.ld * start.id +
                    p.params.flux)) / p.params.lq;
        double accel = 1.5 * p.params.pole_pairs * start.iq *
            (p.params.flux + (p.params.ld - p.params.lq) * start.id) / p.params.inertia;
        sim_pmsm_step(&p, 0, 0, h, 4);
        require_limit("d derivative", fabs((p.state.id - start.id) / (h*d) - 1), 1e-5);
        require_limit("q derivative", fabs((p.state.iq - start.iq) / (h*q) - 1), 1e-5);
        require_limit("acceleration", fabs((p.state.omega - start.omega) /
                      (h*accel) - 1), 1e-5);
    }
    sim_pmsm_t fine = {.params = p.params}, coarse = fine;
    for (unsigned k = 0; k < 400; ++k) {
        double phase = k * dt * 500;
        sim_pmsm_step(&coarse, 3*cos(phase), 3*sin(phase), dt, 4);
        sim_pmsm_step(&fine, 3*cos(phase), 3*sin(phase), dt, 8);
    }
    assert(fabs(fine.state.omega) > 1);
    double delta = fabs(coarse.state.omega / fine.state.omega - 1);
    require_limit("step halving", delta, 0.001);
    printf("V1 RL k=1..40 max=%.9g%%; k=400 omega4=%.9f omega8=%.9f delta=%.9g%%\n",
           100*worst, coarse.state.omega, fine.state.omega, 100*delta);
}

static void test_pwm(void)
{
    reset_port(false, VIRTUAL_IDEAL, 0);
    port.plant.locked = true;
    const mfoc_uvw_t neutral = {MFOC_HALF, MFOC_HALF, MFOC_HALF};
    const mfoc_uvw_t pulse = {MFOC_SCALAR(0.75f), MFOC_HALF, MFOC_HALF};
    assert(mfoc_port_pwm_start(&neutral) == MFOC_RESULT_OK);
    assert(mfoc_port_pwm(&pulse) == MFOC_RESULT_OK);
    double v = port.bus_v * (0.25 * 2.0 / 3.0);
    const sim_pmsm_params_t *params = &port.plant.params;
    double expected = v / params->rs * -expm1(-params->rs /
                       (params->ld * MFOC_MOTOR_RUN_FREQ_HZ));
    advance();
    if (MFOC_PWM_PRELOAD_DELAY) {
        assert(port.plant.state.id == 0.0);
        assert(mfoc_port_pwm(&neutral) == MFOC_RESULT_OK);
        advance();
    }
    require_limit("physical pulse current", fabs(port.plant.state.id / expected - 1), 5e-4);
    printf("PWM first response k+%d Id=%.8g A (analytic %.8g A)\n",
           1 + MFOC_PWM_PRELOAD_DELAY, port.plant.state.id, expected);
    assert(mfoc_port_pwm(&neutral) == MFOC_RESULT_OK);
    port.pwm_error = MFOC_RESULT_IO;
    assert(mfoc_port_pwm(&pulse) == MFOC_RESULT_IO);
    advance();
    assert(port.active.qU == neutral.qU);
    assert(mfoc_port_pwm(&pulse) == MFOC_RESULT_OK);
    assert(mfoc_port_pwm_stop() == MFOC_RESULT_OK);
    assert(mfoc_port_pwm_start(&neutral) == MFOC_RESULT_OK);
    advance();
    advance();
    assert(port.applied.qU == neutral.qU && port.active.qU == neutral.qU);
    assert(mfoc_port_pwm_stop() == MFOC_RESULT_OK);
}


typedef struct {
    double speed_pu, rms_deg;
} measurement_t;

static double shaft_speed_pu(const sim_pmsm_profile_t *p)
{
    return port.plant.state.omega * p->params.pole_pairs / (tau_rad * p->speed_base_hz);
}

#if MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_POSITION
static void check_currents(bool second, int sign)
{
    reset_port(second, VIRTUAL_IDEAL, 0.08);
    mfoc_motor_cfg_t cfg = motor_config(second);
    mfoc_motor_t motor = {0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    const mfoc_dq_t ref = {0, mfoc_from_float(0.1f * sign)};
    assert(mfoc_motor_SetCurrent(&motor, &ref) == MFOC_RESULT_OK);
    assert(mfoc_motor_Start(&motor) == MFOC_RESULT_OK);
    double q_error = 0, d_error = 0;
    const double ib = cfg.current_base_milliamp / 1000.0;
    for (unsigned k = 0; k < MFOC_MOTOR_RUN_FREQ_HZ / 10; ++k) {
        assert(frame(&motor) == MFOC_RESULT_OK);
        assert(isfinite(port.plant.state.id) && isfinite(port.plant.state.iq));
        if (k >= MFOC_MOTOR_RUN_FREQ_HZ * 8 / 100) {
            q_error = fmax(q_error, fabs(port.plant.state.iq / ib - sign * 0.1));
            d_error = fmax(d_error, fabs(port.plant.state.id / ib));
        }
    }
    printf("V2 current %c sign=%d t=[80,100]ms iq_max=%.7f%% id_max=%.7f PU\n",
           second ? 'B' : 'A', sign, q_error * 1000, d_error);
    require_limit("nonzero Iq relative", q_error / 0.1, 0.02);
    require_limit("zero Id absolute PU", d_error, 0.005);
    assert(port.plant.state.omega * sign > 0);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK && !port.enabled);
}

static measurement_t check_speed(bool second, virtual_sensor_t sensor)
{
    const sim_pmsm_profile_t *p = second ? &sim_pmsm_motor_b : &sim_pmsm_motor_a;
    reset_port(second, sensor, 0.12);
    mfoc_motor_cfg_t cfg = motor_config(second);
    mfoc_motor_t motor = {0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    const double target = 0.20;
    assert(mfoc_motor_SetSpeed(&motor, mfoc_from_float(target)) == MFOC_RESULT_OK);
    assert(mfoc_motor_Start(&motor) == MFOC_RESULT_OK);
    double positive_error = 0, reverse_error = 0, recovery_error = 0;
    unsigned saturated = 0;
    const unsigned hz = MFOC_MOTOR_RUN_FREQ_HZ;
    for (unsigned k = 0; k < 2 * hz; ++k) {
        if (k == hz / 2) {
            assert(mfoc_motor_SetSpeed(&motor, mfoc_from_float(-target)) == MFOC_RESULT_OK);
        }
        if (k == hz) {
            /* Outward torque exceeds the available negative Iq command. */
            port.plant.load_torque = -1.25 * 1.5 * p->params.pole_pairs *
                p->params.flux * p->current_base * mfoc_to_float(cfg.limits.i_max);
        }
        if (k == hz + hz / 10) { port.plant.load_torque = 0; }
        assert(frame(&motor) == MFOC_RESULT_OK);
        double speed = shaft_speed_pu(p);
        assert(isfinite(speed));
        if (k >= hz * 4 / 10 && k < hz / 2) {
            positive_error = fmax(positive_error, fabs(speed / target - 1));
        }
        if (k >= hz * 9 / 10 && k < hz) {
            reverse_error = fmax(reverse_error, fabs(speed / target + 1));
        }
        if (k >= hz * 105 / 100 && k < hz * 11 / 10 &&
            fabs(mfoc_to_float(motor.speed_iq - cfg.speed.out_min)) <= 2.0 / 32768) {
            ++saturated;
        }
        if (k >= hz * 19 / 10) {
            recovery_error = fmax(recovery_error, fabs(speed / target + 1));
        }
    }
    printf("V2 speed %c hold 100ms +err=%.5f%% -err=%.5f%% recovery=%.5f%% limit=%u frames\n",
           second ? 'B' : 'A', 100*positive_error, 100*reverse_error, 100*recovery_error, saturated);
    require_limit("positive speed", positive_error, 0.02);
    require_limit("running reversal", reverse_error, 0.02);
    require_limit("load recovery", recovery_error, 0.02);
    assert(saturated == hz * 11 / 10 - hz * 105 / 100);
    assert(motor.speed_iq > cfg.speed.out_min);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
    return (measurement_t){shaft_speed_pu(p), 0};
}

static void check_faults(bool overcurrent)
{
    reset_port(false, VIRTUAL_IDEAL, 0);
    mfoc_motor_cfg_t cfg = motor_config(false);
    mfoc_motor_t motor = {0};
    cfg.limits.i_fault = MFOC_SCALAR(0.90f);
    cfg.limits.i_fault_samples = 3;
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    unsigned cases = overcurrent ? 4U : 3U;
    for (unsigned fault = 0; fault < cases; ++fault) {
        assert(mfoc_motor_Start(&motor) == MFOC_RESULT_OK);
        assert(frame(&motor) == MFOC_RESULT_OK);
        unsigned bit;
        switch (fault) {
        case 0:
            bit = MFOC_MOTOR_FAULT_PWM;
            port.pwm_error = MFOC_RESULT_IO;
            assert(frame(&motor) == MFOC_RESULT_IO);
            break;
        case 1:
            bit = MFOC_MOTOR_FAULT_SAMPLE;
            port.sample_error = MFOC_RESULT_IO;
            assert(frame(&motor) == MFOC_RESULT_IO);
            break;
        case 2:
            bit = MFOC_MOTOR_FAULT_EXTERNAL;
            assert(mfoc_motor_Trip(&motor, bit) == MFOC_RESULT_OK);
            break;
        default:
            bit = MFOC_MOTOR_FAULT_OVERCURRENT;
            /* Sustain an above-limit ADC reading despite closed-loop current rejection. */
            port.current_spike_pu = 1.5;
            assert(frame(&motor) == MFOC_RESULT_OK);
            assert(frame(&motor) == MFOC_RESULT_OK);
            assert(frame(&motor) == MFOC_RESULT_SAFETY);
            port.current_spike_pu = 0;
        }
        assert(motor.state == MFOC_MOTOR_FAULT && motor.faults == bit && !port.enabled);
        assert(!motor.previous_voltage_ab_valid);
        assert(mfoc_motor_ClearFault(&motor) == MFOC_RESULT_OK);
        assert(motor.state == MFOC_MOTOR_IDLE && !port.enabled);
    }
}
#else
/* The B fixture loses rotor motion after a successful handover. A model may
 * keep publishing a valid estimate at rest. Exercise the external
 * trip in that case, and distinguish it from an observer rejection. */
static void check_loss_after_capture(mfoc_motor_t *motor)
{
    port.plant.locked = true;
    mfoc_result_t rc = MFOC_RESULT_OK;
    unsigned ticks = 0;
    while (ticks < MFOC_MOTOR_RUN_FREQ_HZ && rc == MFOC_RESULT_OK) {
        rc = frame(motor);
        ++ticks;
    }
    assert(port.plant.state.omega == 0.0);
    if (rc == MFOC_RESULT_OK) {
        assert(MFOC_FEEDBACK_BACKEND != MFOC_FEEDBACK_EKF);
        assert(motor->state == MFOC_MOTOR_RUNNING && isfinite(estimate_turns(motor)));
        assert(mfoc_motor_Trip(motor, MFOC_MOTOR_FAULT_EXTERNAL) == MFOC_RESULT_OK);
        assert(motor->faults == MFOC_MOTOR_FAULT_EXTERNAL);
    } else {
        assert(motor->faults == MFOC_MOTOR_FAULT_FEEDBACK);
    }
    printf("V3 motion loss ticks=%u rc=%d fault=%u\n", ticks, rc, (unsigned)motor->faults);
    assert(motor->state == MFOC_MOTOR_FAULT && !port.enabled);
}

static measurement_t check_handover(bool second, int sign, bool check_loss)
{
    const sim_pmsm_profile_t *p = second ? &sim_pmsm_motor_b : &sim_pmsm_motor_a;
    const unsigned hz = MFOC_MOTOR_RUN_FREQ_HZ;
    const double target = sign * 0.45;
    reset_port(second, VIRTUAL_IDEAL, 0.11);
    mfoc_motor_cfg_t cfg = motor_config(second);
    mfoc_motor_t motor = {0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    assert(mfoc_motor_SensorlessStart(&motor, mfoc_from_float(target),
           MFOC_SCALAR(0.077f)) == MFOC_RESULT_OK);
    bool ramp = false, acquire = false, captured = false;
    unsigned done = 0;
    double sum = 0, peak = 0, max_speed_error = 0;
    for (unsigned k = 0; k < 8*hz; ++k) {
        mfoc_result_t rc = frame(&motor);
        if (rc != MFOC_RESULT_OK) {
            fprintf(stderr, "handover %c sign %d tick %u rc %d faults %u\n",
                    second ? 'B' : 'A', sign, k, rc, (unsigned)motor.faults);
            exit(EXIT_FAILURE);
        }
        ramp |= !motor.hold_active && motor.sensorless_start.state == MFOC_SENSORLESS_START_RAMP;
        acquire |= motor.sensorless_start.state == MFOC_SENSORLESS_START_ACQUIRE;
        captured |= motor.sensorless_start.captured;
        if (!done && motor.sensorless_start.state == MFOC_SENSORLESS_START_NONE) {
            assert(ramp && acquire && captured && motor.sensorless_start.offset == 0);
            assert(motor.mode == MFOC_MOTOR_MODE_SPEED);
            done = k;
            port.plant.load_torque = sign * 0.0005;
        }
        if (k >= 7*hz) {
            assert(done && motor.sensorless_start.state == MFOC_SENSORLESS_START_NONE);
#if MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_FLUX
            const mfoc_flux_output_t out = motor.feedback.flux_output;
#elif MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_SMO
            const mfoc_smo_output_t out = motor.feedback.smo_output;
#elif MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_EKF
            const mfoc_ekf_output_t out = motor.feedback.ekf_output;
#else
#error Virtual motor handover needs SMO, FLUX or FLOAT EKF
#endif
            assert(out.valid);
            const double estimate = out.angle.wBam32 / 4294967296.0;
            const double turn = port.plant.state.theta * p->params.pole_pairs / tau_rad;
            const double err = remainder(estimate - turn, 1.0) * 360.0;
            assert(isfinite(err) && isfinite(shaft_speed_pu(p)));
            sum += err*err;
            peak = fmax(peak, fabs(err));
            max_speed_error = fmax(max_speed_error, fabs(shaft_speed_pu(p) / target - 1));
        }
    }
    measurement_t measured = {shaft_speed_pu(p), sqrt(sum / hz)};
    printf("V3 %c sign=%d acquired %.4fs t=[7,8]s omega=%.7f PU rms=%.5f peak=%.5f deg speed_err=%.6f%%\n",
           second ? 'B':'A', sign, (double)done/hz, measured.speed_pu, measured.rms_deg, peak,
           max_speed_error*100);
    require_limit("handover RMS deg", measured.rms_deg, 5.0);
    require_limit("handover peak deg", peak, 10.0);
    require_limit("physical speed relative", max_speed_error, 0.02);
    if (check_loss) {
        check_loss_after_capture(&motor);
    } else {
        assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK && !port.enabled);
    }
    return measured;
}

static void check_locked_start(void)
{
    reset_port(false, VIRTUAL_IDEAL, 0.37);
    port.plant.locked = true;
    mfoc_motor_cfg_t cfg = motor_config(false);
    mfoc_motor_t motor = {0};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    assert(mfoc_motor_SensorlessStart(&motor, MFOC_SCALAR(0.45f),
                                      MFOC_SCALAR(0.077f)) == MFOC_RESULT_OK);
    mfoc_result_t rc = MFOC_RESULT_OK;
    for (unsigned k = 0; k < MFOC_MOTOR_RUN_FREQ_HZ*8U && rc == MFOC_RESULT_OK; ++k) {
        rc = frame(&motor);
        assert(motor.mode != MFOC_MOTOR_MODE_SPEED);
    }
    assert(rc != MFOC_RESULT_OK && motor.state == MFOC_MOTOR_FAULT);
    assert((motor.faults & MFOC_MOTOR_FAULT_FEEDBACK) && !port.enabled);
}
#endif

#if MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_POSITION
static const mfoc_port_cfg_t sensor_port_cfg = {
    .current_base_milliamp = 3000U, .voltage_base_millivolt = 24000U,
    .electrical_speed_base_hz = MFOC_SCALAR(400.0f), .pole_pairs = 4U,
};

static void sensor_hall_seed(mfoc_hall_timeout_policy_t timeout_policy)
{
    port = (virtual_port_t){
        .plant = {.params = sim_pmsm_motor_a.params},
        .sensor = VIRTUAL_HALL,
        .hall_layout = {
            .starts = {0.0, 0.15625, 0.34375, 0.5, 0.65625, 0.84375},
            .codes = {0U, 1U, 3U, 7U, 6U, 4U},
        },
        .hall_xor = 2U,
        .hall_cfg = {.timeout_ms = 20U, .timeout_policy = timeout_policy},
    };
    port.plant.state.theta = SIM_PMSM_TAU / 128.0;
    assert(sim_pmsm_hall_code(&port.hall_layout, electrical_turns()) == 0U);
    assert(mfoc_port_init(&sensor_port_cfg) == MFOC_RESULT_OK);
}

static mfoc_result_t sensor_hall_move(double turns)
{
    const double before = electrical_turns();
    port.plant.state.theta = turns * SIM_PMSM_TAU / 4.0;
    port.ticks += MFOC_MOTOR_RUN_FREQ_HZ / 200U;
    const mfoc_tick_t start = mfoc_port_tick();
    ++port.ticks;
    capture_hall_edges(before, electrical_turns(), start);
    return mfoc_port_position_run();
}

static void sensor_expect_position_error(mfoc_result_t want)
{
    mfoc_angle_t angle = {UINT32_C(0x12345678)};
    mfoc_scalar_t speed = MFOC_HALF;
    assert(mfoc_port_position(&angle, &speed) == want);
    assert(angle.wBam32 == UINT32_C(0x12345678) && speed == MFOC_HALF);
}

static void test_hall_port(void)
{
    mfoc_angle_t angle = {0};
    mfoc_scalar_t speed = MFOC_ZERO;

    /* A valid raw 000 from a 60-degree layout must map to a legal sector. */
    sensor_hall_seed(MFOC_HALL_TIMEOUT_FAULT);
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(angle.wBam32 == UINT32_C(0x14000000) && speed == MFOC_ZERO);
    const double hall_theta = port.plant.state.theta;
    assert(mfoc_port_position_calibrate_zero(angle) == MFOC_RESULT_INVALID_STATE);
    assert(port.plant.state.theta == hall_theta);
    port.drop_hall_edge = true;
    assert(sensor_hall_move(0.1875) == MFOC_RESULT_OK);
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(angle.wBam32 == UINT32_C(0x14000000) && speed == MFOC_ZERO);
    assert(sensor_hall_move(0.375) == MFOC_RESULT_OK);
    sensor_expect_position_error(MFOC_RESULT_SAFETY);

    for (unsigned i = 0; i < 2U; ++i) {
        sensor_hall_seed(MFOC_HALL_TIMEOUT_FAULT);
        port.override_hall_code = true;
        port.hall_code = (uint8_t)(i == 0U ? 0U : 7U);
        assert(sensor_hall_move(0.1875) == MFOC_RESULT_OK);
        sensor_expect_position_error(MFOC_RESULT_SAFETY);
    }

    sensor_hall_seed(MFOC_HALL_TIMEOUT_FAULT);
    port.ticks += MFOC_MOTOR_RUN_FREQ_HZ / 10U;
    sensor_expect_position_error(MFOC_RESULT_SAFETY);

    /* Keep the decoder's calibrated table while moving a physical edge. */
    sensor_hall_seed(MFOC_HALL_TIMEOUT_FAULT);
    port.hall_layout.starts[1] = 0.125;
    assert(mfoc_port_init(&sensor_port_cfg) == MFOC_RESULT_OK);
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(angle.wBam32 == UINT32_C(0x14000000));
}

static void test_encoder_port(void)
{
    mfoc_angle_t angle;
    mfoc_scalar_t speed;
    /* Installed backwards, displaced mechanically, with 1000 PPR x4. */
    port = (virtual_port_t){
        .plant = {.params = sim_pmsm_motor_a.params},
        .sensor = VIRTUAL_ENCODER, .encoder_cpr = 4000U,
        .encoder_inverted = true, .encoder_offset_turns = 0.125,
        .encoder_cfg = {.inverted = true, .timeout_ms = 20U},
    };
    port.plant.state.theta = SIM_PMSM_TAU * 0.9375;
    assert(mfoc_port_init(&sensor_port_cfg) == MFOC_RESULT_OK);
    assert(encoder_raw().wBam32 == UINT32_C(0x30000000));
    const double encoder_theta = port.plant.state.theta;
    const mfoc_angle_t held = {UINT32_C(0xC0000000)};
    assert(mfoc_port_position_calibrate_zero(held) == MFOC_RESULT_OK);
    assert(port.plant.state.theta == encoder_theta);
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(angle.wBam32 == held.wBam32 && speed == MFOC_ZERO);

    port.plant.state.theta = SIM_PMSM_TAU * 1.1875;
    port.ticks += port.encoder_period;
    assert(mfoc_port_position_run() == MFOC_RESULT_OK);
    assert(encoder_raw().wBam32 == UINT32_C(0xF0000000));
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(angle.wBam32 == held.wBam32 && speed > MFOC_ZERO);

    port.plant.state.theta = encoder_theta;
    port.ticks += port.encoder_period;
    assert(mfoc_port_position_run() == MFOC_RESULT_OK);
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(angle.wBam32 == held.wBam32 && speed < MFOC_ZERO);

    const uint8_t slot = port.encoder.published;
    const mfoc_tick_t sample_tick = port.encoder.samples[slot].tick;
    const mfoc_angle_t zero = port.encoder.electrical_zero;
    port.drop_encoder = true;
    port.ticks += port.encoder_period;
    assert(mfoc_port_position_run() == MFOC_RESULT_OK);
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(mfoc_port_position_calibrate_zero((mfoc_angle_t){0U}) ==
           MFOC_RESULT_IO);
    assert(port.plant.state.theta == encoder_theta);
    assert(port.encoder.published == slot);
    assert(port.encoder.samples[slot].tick == sample_tick);
    assert(port.encoder.electrical_zero.wBam32 == zero.wBam32);

    const uint32_t stale_periods = MFOC_MOTOR_RUN_FREQ_HZ / port.encoder_period;
    port.ticks += (mfoc_tick_t)stale_periods * port.encoder_period;
    assert(mfoc_port_position_run() == MFOC_RESULT_OK);
    sensor_expect_position_error(MFOC_RESULT_SAFETY);
    port.drop_encoder = false;
    assert(mfoc_port_position_run() == MFOC_RESULT_OK);
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(angle.wBam32 == held.wBam32 && speed == MFOC_ZERO);
    puts("Virtual Hall 60-degree raw/XOR, missed/illegal edges and Encoder wrap/drop/calibration passed");
}

static void test_hall_zero_speed(void)
{
    mfoc_angle_t angle = {0};
    mfoc_scalar_t speed = MFOC_HALF;
    sensor_hall_seed(MFOC_HALL_TIMEOUT_ZERO_SPEED);
    port.ticks += (mfoc_tick_t)5U * MFOC_MOTOR_RUN_FREQ_HZ;
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(speed == MFOC_ZERO && angle.wBam32 < UINT32_C(0x28000000));

    assert(sensor_hall_move(0.1875) == MFOC_RESULT_OK);
    assert(sensor_hall_move(0.375) == MFOC_RESULT_OK);
    assert(sensor_hall_move(0.53125) == MFOC_RESULT_OK);
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(speed > MFOC_ZERO);
    assert(sensor_hall_move(0.375) == MFOC_RESULT_OK);
    assert(sensor_hall_move(0.1875) == MFOC_RESULT_OK);
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(speed < MFOC_ZERO);
    port.ticks += (mfoc_tick_t)5U * MFOC_MOTOR_RUN_FREQ_HZ;
    assert(mfoc_port_position(&angle, &speed) == MFOC_RESULT_OK);
    assert(speed == MFOC_ZERO && angle.wBam32 >= UINT32_C(0x28000000) &&
           angle.wBam32 <= UINT32_C(0x58000000));
    puts("Virtual Hall default zero-speed hold, restart and reversal passed");
}
#endif


#if MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_POSITION
static void test_bus_history(void)
{
    reset_port(false, VIRTUAL_IDEAL, 0);
    port.plant.locked = true;
    mfoc_motor_t motor = {0};
    mfoc_motor_cfg_t cfg = motor_config(false);
    const mfoc_dq_t target = {MFOC_SCALAR(0.1f), MFOC_SCALAR(0.1f)};
    assert(mfoc_motor_Init(&motor, &cfg) == MFOC_RESULT_OK);
    assert(mfoc_motor_SetCurrent(&motor, &target) == MFOC_RESULT_OK);
    assert(mfoc_motor_Start(&motor) == MFOC_RESULT_OK);
    double buses[6] = {1, 0.9, 1.05, 0.95, 1.1, 1};
    double different = 0;
    for (int k = 0; k < 6; ++k) {
        port.bus_v = 24 * buses[k];
        advance();
        int command = k - 1 - MFOC_PWM_PRELOAD_DELAY;
        if (command >= 0) {
            double u = mfoc_to_float(port.applied.qU), v = mfoc_to_float(port.applied.qV);
            double w = mfoc_to_float(port.applied.qW);
            double alpha = (2*u - v - w)/3, beta = (v - w)/sqrt(3);
            assert(motor.previous_voltage_ab_valid);
            require_limit("submitted alpha snapshot",
                fabs(mfoc_to_float(motor.previous_voltage_ab.qAlpha) - alpha*buses[command]), 0.00012);
            require_limit("submitted beta snapshot",
                fabs(mfoc_to_float(motor.previous_voltage_ab.qBeta) - beta*buses[command]), 0.00012);
            different = fmax(different, fabs(beta * (port.applied_bus_v / 24 - buses[command])));
        }
        assert(mfoc_motor_UpdateBus(&motor) == MFOC_RESULT_OK);
        assert(mfoc_motor_Run(&motor) == MFOC_RESULT_OK);
        assert(mfoc_motor_Step(&motor) == MFOC_RESULT_OK);
    }
    assert(different > 0.0002);
    assert(mfoc_motor_Stop(&motor) == MFOC_RESULT_OK);
}
#endif

static void dual_matrix(FILE *paired, bool compare, bool full)
{
    measurement_t first[2];
#if MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_POSITION
    (void)full;
#endif
    for (unsigned run = 0; run < 3; ++run) {
        bool second = run == 1;
#if MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_POSITION
        check_currents(second, 1);
        check_currents(second, -1);
        measurement_t result = check_speed(second, VIRTUAL_IDEAL);
        unsigned directions = 1;
        const double target = 0.20;
#else
        unsigned directions = 2;
        const double target = 0.45;
#endif
        for (unsigned i = 0; i < directions; ++i) {
#if MFOC_FEEDBACK_BACKEND != MFOC_FEEDBACK_POSITION
            measurement_t result = check_handover(second, i ? -1 : 1, full && second && i == 0);
#endif
            if (run == 0) first[i] = result;
            if (run == 2) {
                assert(first[i].speed_pu == result.speed_pu);
                assert(first[i].rms_deg == result.rms_deg);
            }
            if (!paired) continue;
            if (compare) {
                double speed, rms;
                assert(fscanf(paired, "%lf%lf", &speed, &rms) == 2);
                require_limit("paired speed relative", fabs(speed - result.speed_pu)/target, 0.01);
                require_limit("paired angle RMS deg", fabs(rms - result.rms_deg), 2.0);
                printf("V4 %c speed_delta=%.6f%% rms_delta=%.5f deg\n", second ? 'B':'A',
                       fabs(speed - result.speed_pu)*100/target, fabs(rms - result.rms_deg));
            } else {
                assert(fprintf(paired, "%.17g %.17g\n", result.speed_pu, result.rms_deg) > 0);
            }
        }
    }
}

int main(int argc, char **argv)
{
    const char *check = argc > 1 ? argv[1] : "all";
    bool full = strcmp(check, "all") == 0;
    bool tracking = strcmp(check, "tracking") == 0;
    bool only_model = strcmp(check, "model") == 0;
    if ((!tracking && !full && !only_model) || (argc > 2 && argc != 4)) return 2;
    bool compare = argc == 4 && strcmp(argv[2], "compare") == 0;
    if (argc == 4 && !compare && strcmp(argv[2], "write") != 0) return 2;
    FILE *paired = argc == 4 ? fopen(argv[3], compare ? "r" : "w") : NULL;
    if (argc == 4 && !paired) { perror(argv[3]); return 2; }
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("virtual regression backend=%d preload=%d check=%s\n",
           MFOC_FEEDBACK_BACKEND, MFOC_PWM_PRELOAD_DELAY, check);
    test_encoder_index();
    test_model();
    test_pwm();
    if (!only_model) {
        dual_matrix(paired, compare, full);
#if MFOC_FEEDBACK_BACKEND == MFOC_FEEDBACK_POSITION
        check_speed(false, VIRTUAL_ENCODER);
        check_speed(false, VIRTUAL_HALL);
        test_bus_history();
        test_hall_port();
        test_encoder_port();
        check_faults(full && MFOC_MOTOR_SW_OVERCURRENT_ENABLE);
        if (full) test_hall_zero_speed();
#else
        if (full) check_locked_start();
#endif
    }
    if (paired && fclose(paired) != 0) return 1;
    return 0;
}
