/** Exercise one-shot excitation and classify independent analog ADC channels.
 * W-open physically constrains iW=0: only the U-V line voltage drives the RL
 * loop. The plant runs at locked shaft, with equal axis inductances. */
#include "mfoc_comm_current.h"
#include "mfoc_comm_pulse.h"
#include "sim_pmsm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

enum wiring { ORIGINAL, SWAP_VW, REVERSE_U, OPEN_W };
static mfoc_comm_pulse_t experiment(enum wiring wiring, double r, double l,
    double bus, double ib, mfoc_comm_pulse_cfg_t cfg)
{
    sim_pmsm_t plant = {.params = {.rs=r,.ld=l,.lq=l,.inertia=.01,
        .pole_pairs=7}, .locked=true};
    mfoc_comm_pulse_t p = {0};
    assert(mfoc_comm_PulseBegin(&p,&cfg,true) == MFOC_RESULT_OK);
    for (unsigned attempt=0; attempt<cfg.levels; ++attempt) {
        mfoc_uvw_t pending = {MFOC_HALF,MFOC_HALF,MFOC_HALF};
        bool energized_previous = false, closed = false;
        unsigned driven = 0;
        for (unsigned frame=0; frame<=cfg.frame_budget+1; ++frame) {
            double amp[3];
            sim_pmsm_phase_currents(&plant,amp);
            mfoc_uvw_t sample = {mfoc_from_float((float)(amp[0]/ib)),
                mfoc_from_float((float)(amp[1]/ib)),mfoc_from_float((float)(amp[2]/ib))};
            if (wiring == SWAP_VW) {
                mfoc_scalar_t tmp=sample.qW; sample.qW=sample.qV; sample.qV=tmp;
            }
            if (wiring == REVERSE_U) { sample.qU = -sample.qU; }
            mfoc_uvw_t duty;
            mfoc_comm_action_t cmd = mfoc_comm_PulseStep(&p,&sample,&duty);
            if (cmd != MFOC_COMM_WRITE) {
                closed = true;
                if (cmd == MFOC_COMM_TRIP) {
                    assert(mfoc_comm_PulseFinishLevel(&p,closed) == MFOC_RESULT_SAFETY);
                    return p;
                }
                break;
            }
#if MFOC_PWM_PRELOAD_DELAY
            mfoc_uvw_t applied = pending;
            pending = duty;
#else
            mfoc_uvw_t applied = duty;
            (void)pending;
#endif
            bool energized = applied.qU != applied.qV || applied.qV != applied.qW;
            assert(!(energized && energized_previous));
            driven += energized;
            energized_previous = energized;
            double u=mfoc_to_float(applied.qU), v=mfoc_to_float(applied.qV);
            double w=mfoc_to_float(applied.qW);
            double alpha=bus*(2*u-v-w)/3, beta=bus*(v-w)/sqrt(3.);
            if (wiring == OPEN_W) {
                alpha = bus*(u-v)/2.;
                beta = -alpha/sqrt(3.);
            }
            sim_pmsm_step(&plant, alpha, beta, .00005, 8);
        }
        assert(closed && driven == 6);
        assert(mfoc_comm_PulseFinishLevel(&p,closed) == MFOC_RESULT_OK);
        if (p.state == MFOC_COMM_DONE) { return p; }
    }
    assert(0);
    return p;
}
int main(void)
{
    mfoc_comm_pulse_cfg_t cfg = {
        .level={MFOC_SCALAR(.02f), MFOC_SCALAR(.04f), MFOC_SCALAR(.06f)},
        .levels=3, .current_limit=MFOC_SCALAR(.12f),
        .settled_current=MFOC_SCALAR(.0005f), .delta_min=MFOC_SCALAR(.001f),
        .frame_budget=1500, .cool_frames=2
    };
    for (enum wiring fault=ORIGINAL; fault<=OPEN_W; ++fault) {
        mfoc_comm_pulse_t p = experiment(fault,2.55,.00086,12.,3.5,cfg);
        assert(p.signal == MFOC_COMM_VERIFIED && p.gates_closed);
        mfoc_comm_current_cfg_t check = {.topology=MFOC_COMM_THREE_SHUNT,
            .delta_i_min_pu=cfg.delta_min,.pwm_phase_labels_verified=true,
            .current_channels_verified=true};
        mfoc_comm_current_result_t out;
        assert(mfoc_comm_CurrentCheck(&check,p.response,&out) == MFOC_RESULT_OK);
        assert(out.open_phase_mask == (fault == OPEN_W ? 4 : 0));
        if (fault != OPEN_W) {
            assert(out.verdict == MFOC_COMM_VERIFIED && out.channel_map[0] == 0);
            assert(out.channel_map[1] == (fault == SWAP_VW ? 2 : 1));
            assert(out.channel_map[2] == (fault == SWAP_VW ? 1 : 2));
            assert(out.sign[0] == (fault == REVERSE_U ? -1 : 1));
        }
    }
    /* Candidate 5562 ranges. Inductance is an assumed simulation input. */
    cfg.level[0]=MFOC_SCALAR(.005f); cfg.level[1]=MFOC_SCALAR(.010f);
    cfg.levels=2; cfg.delta_min=MFOC_SCALAR(.01f);
    mfoc_comm_pulse_t weak = experiment(ORIGINAL,.8,.0005,24.,5.,cfg);
    assert(weak.signal == MFOC_COMM_INSUFFICIENT && weak.level == 1);
    cfg.current_limit=MFOC_SCALAR(.03f);
    mfoc_comm_pulse_t tripped = experiment(ORIGINAL,.1,.00002,24.,5.,cfg);
    assert(tripped.reason == MFOC_COMM_OVERCURRENT && tripped.gates_closed);
    puts("C-1/C-2 RK4 one-shot: three fault injections, weak cap and trip passed");
    return 0;
}
