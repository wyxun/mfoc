/** @file sim_pmsm.c
 * @brief Rotating-frame plant and virtual position sensors for host tests. */
#include "sim_pmsm.h"
#include <assert.h>
#include <math.h>

const sim_pmsm_profile_t sim_pmsm_motor_a = {
    .params = {.rs = 0.8, .ld = 0.001, .lq = 0.001, .flux = 0.005,
        .inertia = 1e-5, .damping = 2e-5, .coulomb_friction = 0.0001,
        .pole_pairs = 4U},
    .bus_voltage = 24.0, .current_base = 3.0, .speed_base_hz = 400.0,
};
const sim_pmsm_profile_t sim_pmsm_motor_b = {
    .params = {.rs = 2.0, .ld = 0.0025, .lq = 0.0025, .flux = 0.014,
        .inertia = 5e-5, .damping = 5e-5, .coulomb_friction = 0.00025,
        .pole_pairs = 7U},
    .bus_voltage = 48.0, .current_base = 3.0, .speed_base_hz = 150.0,
};

/** @brief Signed shaft drive before bearing losses. */
static double drive(const sim_pmsm_t *plant, sim_pmsm_state_t x)
{
    const sim_pmsm_params_t *p = &plant->params;
    const double linkage = p->flux + (p->ld - p->lq) * x.id;
    return 1.5 * (double)p->pole_pairs * linkage * x.iq - plant->load_torque;
}

/** @brief Evaluate the electrical and mechanical derivatives together. */
static sim_pmsm_state_t rate(const sim_pmsm_t *plant, sim_pmsm_state_t x,
                            double v_alpha, double v_beta)
{
    const sim_pmsm_params_t *p = &plant->params;
    sim_pmsm_state_t derivative = {0};
    if (!plant->open_bridge) {
        const double electrical = x.theta * (double)p->pole_pairs;
        const double sine = sin(electrical), cosine = cos(electrical);
        const double vd = cosine * v_alpha + sine * v_beta;
        const double vq = -sine * v_alpha + cosine * v_beta;
        const double we = x.omega * (double)p->pole_pairs;
        derivative.id = (vd - p->rs * x.id + we * p->lq * x.iq) / p->ld;
        derivative.iq = (vq - p->rs * x.iq -
            we * (p->ld * x.id + p->flux)) / p->lq;
    }
    if (!plant->locked) {
        const double torque = drive(plant, x) - p->damping * x.omega;
        const double friction = x.omega == 0.0 ?
            copysign(fmin(fabs(torque), p->coulomb_friction), torque) :
            copysign(p->coulomb_friction, x.omega);
        derivative.omega = (torque - friction) / p->inertia;
        derivative.theta = x.omega;
    }
    return derivative;
}

/** @brief Form an intermediate RK4 state. */
static sim_pmsm_state_t offset(sim_pmsm_state_t x, sim_pmsm_state_t rate,
                              double time)
{
    return (sim_pmsm_state_t){x.id + time * rate.id, x.iq + time * rate.iq,
        x.omega + time * rate.omega, x.theta + time * rate.theta};
}

void sim_pmsm_step(sim_pmsm_t *plant, double v_alpha, double v_beta,
                   double dt, unsigned substeps)
{
    assert(dt > 0.0 && substeps > 0U);
    assert(plant->params.ld > 0.0 && plant->params.lq > 0.0 &&
           plant->params.inertia > 0.0);
    if (plant->locked) { plant->state.omega = 0.0; }
    if (plant->open_bridge) {
        plant->state.id = 0.0;
        plant->state.iq = 0.0;
    }
    const double h = dt / (double)substeps, sixth = h / 6.0;
    for (unsigned i = 0U; i < substeps; ++i) {
        const sim_pmsm_state_t x = plant->state;
        const sim_pmsm_state_t k1 = rate(plant, x, v_alpha, v_beta);
        const sim_pmsm_state_t x2 = offset(x, k1, 0.5 * h);
        const sim_pmsm_state_t k2 = rate(plant, x2, v_alpha, v_beta);
        const sim_pmsm_state_t x3 = offset(x, k2, 0.5 * h);
        const sim_pmsm_state_t k3 = rate(plant, x3, v_alpha, v_beta);
        const sim_pmsm_state_t x4 = offset(x, k3, h);
        const sim_pmsm_state_t k4 = rate(plant, x4, v_alpha, v_beta);
        sim_pmsm_state_t next = {
            .id = x.id + sixth * (k1.id + 2.0 * (k2.id + k3.id) + k4.id),
            .iq = x.iq + sixth * (k1.iq + 2.0 * (k2.iq + k3.iq) + k4.iq),
            .omega = x.omega + sixth *
                (k1.omega + 2.0 * (k2.omega + k3.omega) + k4.omega),
            .theta = x.theta + sixth *
                (k1.theta + 2.0 * (k2.theta + k3.theta) + k4.theta),
        };
        /* A zero crossing under static friction arrests shaft motion. */
        const double sign = copysign(1.0, x.omega);
        if (x.omega != 0.0 && fabs(drive(plant, next)) <=
            plant->params.coulomb_friction && (sign * x2.omega <= 0.0 ||
            sign * x3.omega <= 0.0 || sign * x4.omega <= 0.0 ||
            sign * next.omega <= 0.0)) {
            /* Estimate travel only until arrest, avoiding reverse drift. */
            const double braking = -sign * k1.omega;
            const double stop_time = braking > 0.0 ? fabs(x.omega) / braking :
                INFINITY;
            const double travel = stop_time <= h ?
                0.5 * fabs(x.omega) * stop_time :
                fmax(0.0, sign * (next.theta - x.theta));
            next.theta = x.theta + sign * travel;
            next.omega = 0.0;
        }
        plant->state = next;
    }
}

void sim_pmsm_phase_currents(const sim_pmsm_t *plant, double phase[3])
{
    const sim_pmsm_state_t x = plant->state;
    const double angle = x.theta * (double)plant->params.pole_pairs;
    const double sine = sin(angle), cosine = cos(angle);
    const double alpha = cosine * x.id - sine * x.iq;
    const double beta = sine * x.id + cosine * x.iq;
    phase[0] = alpha;
    phase[1] = -0.5 * alpha + 0.86602540378443864676 * beta;
    phase[2] = -phase[0] - phase[1];
}

static double encoder_turns(double theta, bool inverted, double offset)
{
    return (inverted ? -theta : theta) / SIM_PMSM_TAU + offset;
}

uint32_t sim_pmsm_encoder_count(const sim_pmsm_t *plant,
    uint32_t counts_per_rev, bool inverted, double offset)
{
    if (counts_per_rev == 0U) { return 0U; }
    const double turns = encoder_turns(plant->state.theta, inverted, offset);
    const double fraction = turns - floor(turns);
    const uint32_t count = (uint32_t)(fraction * (double)counts_per_rev);
    return count < counts_per_rev ? count : counts_per_rev - 1U;
}

bool sim_pmsm_encoder_index(double from_theta, double to_theta,
    bool inverted, double offset_turns)
{
    const double from = encoder_turns(from_theta, inverted, offset_turns);
    const double to = encoder_turns(to_theta, inverted, offset_turns);
    return to > from ? floor(to) > floor(from) : ceil(to) < ceil(from);
}

uint8_t sim_pmsm_hall_code(const sim_pmsm_hall_t *hall, double turns)
{
    const double cycle = floor(turns);
    for (unsigned i = 6U; i > 0U; --i) {
        if (turns >= cycle + hall->starts[i - 1U]) {
            return hall->codes[i - 1U];
        }
    }
    return hall->codes[5];
}

bool sim_pmsm_hall_edge(const sim_pmsm_hall_t *hall, double from_turns,
    double to_turns, double *edge_turns, uint8_t *code)
{
    if (from_turns == to_turns) { return false; }
    const double cycle = floor(from_turns);
    const bool forward = to_turns > from_turns;
    unsigned sector = 6U;
    double first = to_turns;
    for (unsigned i = 0U; i < 6U; ++i) {
        const double start = hall->starts[i];
        double edge = cycle + start;
        if (forward && edge <= from_turns) { edge = cycle + 1.0 + start; }
        if (!forward && edge > from_turns) { edge = cycle - 1.0 + start; }
        if (forward ? edge <= first : (edge >= first && edge > to_turns)) {
            first = edge;
            sector = i;
        }
    }
    if (sector == 6U) { return false; }
    *edge_turns = first;
    *code = hall->codes[forward ? sector : (sector + 5U) % 6U];
    return true;
}
