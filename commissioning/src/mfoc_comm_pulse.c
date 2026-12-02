#include "mfoc_comm_pulse.h"
#if MFOC_COMMISSIONING_ENABLE
#include <float.h>
static void arm_level(mfoc_comm_pulse_t *p)
{
    p->offset = mfoc_mul_pu(p->cfg.level[p->level], MFOC_SCALAR(.75f));
    p->frames_left = p->cfg.frame_budget;
    p->axis = p->shot = 0;
    p->settled = 0;
    p->state = MFOC_COMM_COOL;
}

mfoc_result_t mfoc_comm_PulseBegin(mfoc_comm_pulse_t *p,
    const mfoc_comm_pulse_cfg_t *cfg, bool qualified_and_closed)
{
    if (!p || !cfg) { return MFOC_RESULT_NULL; }
    if (!qualified_and_closed || (p->state != MFOC_COMM_OFF &&
        p->state != MFOC_COMM_DONE)) { return MFOC_RESULT_INVALID_STATE; }
    if (!cfg->levels || cfg->levels > 3 || !cfg->frame_budget ||
        !cfg->cool_frames || !mfoc_scalar_is_finite(cfg->current_limit) ||
        !(cfg->settled_current >= 0 && cfg->settled_current < cfg->current_limit &&
          cfg->delta_min > 0 && cfg->delta_min < cfg->current_limit)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    for (unsigned i = 0; i < cfg->levels; ++i) {
        const mfoc_scalar_t previous = i == 0 ? MFOC_ZERO : cfg->level[i - 1U];
        if (!(cfg->level[i] > previous &&
            cfg->level[i] <= MFOC_SCALAR(.66665f))) { return MFOC_RESULT_OUT_OF_RANGE; }
    }
    *p = (mfoc_comm_pulse_t){.cfg = *cfg, .gates_closed = true};
    arm_level(p);
    return MFOC_RESULT_OK;
}

void mfoc_comm_PulseAbort(mfoc_comm_pulse_t *p, mfoc_comm_abort_t reason)
{
    if (!p) { return; }
    p->stop_failed |= reason == MFOC_COMM_STOP_FAILED;
    if (p->state == MFOC_COMM_ABORTED) { return; }
    p->axis = p->shot = 0; /* Discard the level, including the staged frame. */
    p->state = MFOC_COMM_ABORTED;
    p->signal = MFOC_COMM_INSUFFICIENT;
    p->reason = reason ? reason : MFOC_COMM_PORT_FAULT;
    p->gates_closed = false;
}
static mfoc_uvw_t difference(mfoc_uvw_t a, mfoc_uvw_t b)
{
    return (mfoc_uvw_t){mfoc_sub_sat(a.qU, b.qU), mfoc_sub_sat(a.qV, b.qV),
                        mfoc_sub_sat(a.qW, b.qW)};
}

mfoc_comm_action_t mfoc_comm_PulseStep(mfoc_comm_pulse_t *p,
    const mfoc_uvw_t *current, mfoc_uvw_t *duty)
{
    if (!p || p->state == MFOC_COMM_ABORTED) { return MFOC_COMM_TRIP; }
    if (p->state != MFOC_COMM_COOL &&
        p->state != MFOC_COMM_WAIT_SAMPLE) { return MFOC_COMM_CLOSE; }
    p->gates_closed = false;
    mfoc_comm_abort_t fault = MFOC_COMM_NO_ABORT;
    if (!current || !duty) { fault = MFOC_COMM_SAMPLE; }
    else if (!(mfoc_abs(current->qU) < p->cfg.current_limit &&
               mfoc_abs(current->qV) < p->cfg.current_limit &&
               mfoc_abs(current->qW) < p->cfg.current_limit)) {
        fault = MFOC_COMM_OVERCURRENT;
    } else if (!p->frames_left) { fault = MFOC_COMM_TIMEOUT; }
    if (fault != MFOC_COMM_NO_ABORT) {
        mfoc_comm_PulseAbort(p, fault);
        return MFOC_COMM_TRIP;
    }
    --p->frames_left;
    *duty = (mfoc_uvw_t){MFOC_HALF, MFOC_HALF, MFOC_HALF};
    if (p->state == MFOC_COMM_WAIT_SAMPLE) {
        if (--p->wait == 0) {
            p->delta[p->axis][p->shot] = difference(*current, p->previous);
            if (++p->shot == 3) { p->shot = 0; ++p->axis; }
            p->state = p->axis == 3 ? MFOC_COMM_WAIT_CLOSE : MFOC_COMM_COOL;
        }
    } else if (mfoc_abs(current->qU) <= p->cfg.settled_current &&
               mfoc_abs(current->qV) <= p->cfg.settled_current &&
               mfoc_abs(current->qW) <= p->cfg.settled_current) {
        if (++p->settled == p->cfg.cool_frames) {
            mfoc_scalar_t dx = p->shot == 0 ? 0 :
                               (p->shot == 1 ? p->offset : -p->offset);
            *duty = (mfoc_uvw_t){MFOC_HALF + (p->axis == 0 ? dx : -dx),
                MFOC_HALF + (p->axis == 1 ? dx : -dx),
                MFOC_HALF + (p->axis == 2 ? dx : -dx)};
            p->wait = 1 + MFOC_PWM_PRELOAD_DELAY;
            p->settled = 0;
            p->state = MFOC_COMM_WAIT_SAMPLE;
        }
    } else { p->settled = 0; }
    p->previous = *current;
    return p->state == MFOC_COMM_WAIT_CLOSE ? MFOC_COMM_CLOSE : MFOC_COMM_WRITE;
}

/* Foreground only. FIXED compares doubled responses before rounding. */
static mfoc_scalar_t demod(mfoc_scalar_t zero, mfoc_scalar_t plus,
    mfoc_scalar_t minus, mfoc_scalar_t floor, bool *strong, bool *consistent)
{
#if defined(MFOC_NUMERIC_FIXED)
    const int64_t odd = (int64_t)plus - minus, limit = (int64_t)floor * 2;
    const int64_t common = (int64_t)plus + minus - (int64_t)zero * 2;
    const bool common_ok = common > -limit && common < limit;
    const int64_t rounded = (odd + (odd < 0 ? -1 : 1)) / 2;
    const mfoc_scalar_t result = rounded > INT32_MAX ?
        INT32_MAX : (mfoc_scalar_t)rounded; /* INT32_MIN already fits. */
#else
    const mfoc_scalar_t odd = plus * MFOC_HALF - minus * MFOC_HALF;
    const mfoc_scalar_t mean = plus * MFOC_HALF + minus * MFOC_HALF;
    const mfoc_scalar_t scale = mfoc_abs(mean) > FLT_MAX * MFOC_HALF ||
        mfoc_abs(zero) > FLT_MAX * MFOC_HALF ? MFOC_HALF : MFOC_ONE;
    const bool common_ok = mfoc_abs(mean * scale - zero * scale) < floor * scale;
    const mfoc_scalar_t limit = floor, result = odd;
#endif
    if (odd >= limit || odd <= -limit) { *strong = true; }
    if (!(common_ok && mfoc_abs(zero) < floor)) { *consistent = false; }
    return result;
}
mfoc_result_t mfoc_comm_PulseFinishLevel(mfoc_comm_pulse_t *p, bool closed)
{
    if (!p) { return MFOC_RESULT_NULL; }
    if (p->state != MFOC_COMM_WAIT_CLOSE &&
        p->state != MFOC_COMM_ABORTED) { return MFOC_RESULT_INVALID_STATE; }
    if (!closed) { mfoc_comm_PulseAbort(p, MFOC_COMM_STOP_FAILED); }
    p->gates_closed = closed;
    if (p->state == MFOC_COMM_ABORTED) { return MFOC_RESULT_SAFETY; }
    bool strong = false, consistent = true;
    const mfoc_scalar_t floor = p->cfg.delta_min;
    for (unsigned axis = 0; axis < 3; ++axis) {
        const mfoc_uvw_t *s = p->delta[axis];
        p->response[axis] = (mfoc_uvw_t){
            demod(s[0].qU, s[1].qU, s[2].qU, floor, &strong, &consistent),
            demod(s[0].qV, s[1].qV, s[2].qV, floor, &strong, &consistent),
            demod(s[0].qW, s[1].qW, s[2].qW, floor, &strong, &consistent),
        };
    }
    if (!strong && consistent && p->level + 1 < p->cfg.levels) {
        ++p->level;
        arm_level(p);
    } else {
        p->signal = !consistent ? MFOC_COMM_CANDIDATE :
                    (strong ? MFOC_COMM_VERIFIED : MFOC_COMM_INSUFFICIENT);
        p->state = MFOC_COMM_DONE;
    }
    return MFOC_RESULT_OK;
}
#endif
