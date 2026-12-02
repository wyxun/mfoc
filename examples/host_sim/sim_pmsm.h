/** @file sim_pmsm.h
 * @brief Host-only PMSM plant and raw sensor truth in SI units. */
#ifndef SIM_PMSM_H
#define SIM_PMSM_H
#include <stdbool.h>
#include <stdint.h>

#define SIM_PMSM_TAU 6.2831853071795864769

typedef struct {
    double rs, ld, lq, flux; /* Ohms, henries, henries, webers. */
    double inertia, damping, coulomb_friction; /* kg m^2, N m s/rad, N m. */
    unsigned pole_pairs;
} sim_pmsm_params_t;

typedef struct {
    double id, iq;   /* Peak-phase convention, amperes. */
    double omega;    /* Mechanical radians per second. */
    double theta;    /* Continuous mechanical radians. */
} sim_pmsm_state_t;

typedef struct {
    sim_pmsm_params_t params;
    sim_pmsm_state_t state;
    double load_torque; /* N m, subtracted from electromagnetic torque. */
    bool locked;       /* Fixed shaft for analytical electrical tests. */
    bool open_bridge;  /* Ideal open bridge immediately removes current. */
} sim_pmsm_t;

typedef struct {
    sim_pmsm_params_t params;
    double bus_voltage, current_base, speed_base_hz;
} sim_pmsm_profile_t;

typedef struct {
    double starts[6]; /* Increasing electrical turns in [0, 1). */
    uint8_t codes[6]; /* Raw three-bit sensor levels. */
} sim_pmsm_hall_t;

extern const sim_pmsm_profile_t sim_pmsm_motor_a;
extern const sim_pmsm_profile_t sim_pmsm_motor_b;

/** @brief Advance dt seconds with held stator voltage and RK4 substeps.
 * @param plant Model with positive Ld, Lq and inertia.
 * @param v_alpha,v_beta Applied stationary-frame voltages in V.
 * @param dt,substeps Positive interval and subdivision count. */
void sim_pmsm_step(sim_pmsm_t *plant, double v_alpha, double v_beta,
                   double dt, unsigned substeps);

/** @brief Sample the plant's U, V and W phase currents (A). */
void sim_pmsm_phase_currents(const sim_pmsm_t *plant, double phase[3]);

/** @brief Quantize signed mechanical turns plus offset to a raw count.
 * @return A count in [0, counts_per_rev), or zero for a zero modulus. */
uint32_t sim_pmsm_encoder_count(const sim_pmsm_t *plant,
    uint32_t counts_per_rev, bool inverted, double offset_turns);

/** @brief Detect Z at a whole encoder turn, excluding the starting angle.
 * @param from_theta,to_theta Continuous mechanical shaft angles in rad. */
bool sim_pmsm_encoder_index(double from_theta, double to_theta,
    bool inverted, double offset_turns);

/** @brief Read the raw level at a continuous electrical angle in turns. */
uint8_t sim_pmsm_hall_code(const sim_pmsm_hall_t *hall, double turns);

/** @brief Find the first edge in (from, to] forward or (to, from] reverse.
 * @return True with the new edge and code, or false without an edge. */
bool sim_pmsm_hall_edge(const sim_pmsm_hall_t *hall, double from_turns,
    double to_turns, double *edge_turns, uint8_t *code);
#endif
