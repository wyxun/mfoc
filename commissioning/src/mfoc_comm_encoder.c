#include "mfoc_comm_encoder.h"
#if MFOC_COMMISSIONING_ENABLE
#define TURN (INT64_C(1) << 32)
#define HALF_TURN (TURN / 2)
#define MIN_TRAVEL (TURN * 3 / 4)
static int64_t delta(uint32_t now, uint32_t earlier)
{
    uint32_t d = now - earlier;
    return d < HALF_TURN ? (int64_t)d : (int64_t)d - TURN;
}
static int64_t magnitude(int64_t v) { return v < 0 ? -v : v; }
mfoc_result_t mfoc_comm_EncoderBegin(mfoc_comm_encoder_t *encoder,
    const mfoc_comm_encoder_cfg_t *cfg)
{
    if (!encoder || !cfg) { return MFOC_RESULT_NULL; }
    if (cfg->max_gap_ticks == 0U || cfg->phase_tolerance >= TURN / 4 ||
        cfg->max_hysteresis >= HALF_TURN) { return MFOC_RESULT_INVALID_ARGUMENT; }
    *encoder = (mfoc_comm_encoder_t){.cfg = *cfg, .active = 2U};
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_comm_EncoderStartSegment(mfoc_comm_encoder_t *encoder,
    bool reverse)
{
    if (!encoder) { return MFOC_RESULT_NULL; }
    if (encoder->cfg.max_gap_ticks == 0U ||
        (reverse ? encoder->active != 0U || !encoder->legs[0].seen :
                   encoder->active != 2U)) { return MFOC_RESULT_INVALID_STATE; }
    encoder->active = reverse;
    encoder->legs[reverse].min_poles = -(int64_t)UINT16_MAX;
    encoder->legs[reverse].max_poles = UINT16_MAX;
    return MFOC_RESULT_OK;
}
static void count_marks(mfoc_comm_encoder_t *encoder,
    mfoc_comm_encoder_leg_t *leg, const mfoc_comm_encoder_sample_t *s)
{
    const bool marked[] = {s->mechanical_mark, s->z_seen};
    for (unsigned i = 0; i < 2U; ++i) {
        uint8_t bit = (uint8_t)(1U << i);
        if (!marked[i]) { continue; }
        if (!s->has_count) { leg->mark_mask &= (uint8_t)~bit; continue; }
        if ((leg->mark_mask & bit) != 0U) {
            int64_t start = leg->last_mark[i], end = s->raw_count;
            uint64_t d = end > start ? (uint64_t)end - (uint64_t)start :
                                      (uint64_t)start - (uint64_t)end;
            bool valid = d != 0U && d <= UINT32_MAX &&
                         (encoder->cpr == 0U || d == encoder->cpr);
            encoder->count_conflict |= !valid;
            if (valid) {
                encoder->cpr = (uint32_t)d;
                encoder->index_seen |= i == 1U;
            }
        }
        leg->mark_mask |= bit;
        leg->last_mark[i] = s->raw_count;
    }
}
static void track_phase(mfoc_comm_encoder_leg_t *leg,
    const mfoc_comm_encoder_sample_t *s, uint32_t tolerance)
{
    leg->reference_lost |= s->slipped || (!s->has_elec_ref && leg->anchor.has_elec_ref);
    if (!s->has_elec_ref) { return; }
    if (!leg->anchor.has_elec_ref) {
        leg->anchor = *s;
        leg->anchor_travel = leg->travel;
    } else if (!leg->reference_lost) {
        int64_t d = delta(s->elec.wBam32, leg->previous.elec.wBam32);
        leg->reference_lost = d == -HALF_TURN ||
            magnitude(leg->phase + d) > TURN * UINT16_MAX * 5;
        if (leg->reference_lost) { return; }
        leg->phase += d;
        leg->phase_mech = leg->travel - leg->anchor_travel;
        int64_t m = magnitude(leg->phase_mech);
        int64_t e = leg->phase_mech < 0 ? -leg->phase : leg->phase;
        if (m == 0) {
            if (magnitude(e) > tolerance) { leg->min_poles = UINT16_MAX + 1L; }
            return;
        }
        /* Intersect integer slopes with [e - tolerance, e + tolerance] / m. */
        int64_t lo = e - tolerance, hi = e + tolerance;
        lo = (lo + (lo > 0 ? m - 1 : 0)) / m;
        hi = (hi - (hi < 0 ? m - 1 : 0)) / m;
        if (lo > leg->min_poles) { leg->min_poles = lo; }
        if (hi < leg->max_poles) { leg->max_poles = hi; }
    }
}
mfoc_result_t mfoc_comm_EncoderFeed(mfoc_comm_encoder_t *encoder,
    const mfoc_comm_encoder_sample_t *s)
{
    if (!encoder || !s) { return MFOC_RESULT_NULL; }
    if (encoder->active >= 2U || encoder->cfg.max_gap_ticks == 0U) { return MFOC_RESULT_INVALID_STATE; }
    mfoc_comm_encoder_leg_t *leg = &encoder->legs[encoder->active];
    if (leg->seen) {
        mfoc_tick_t dt = s->tick - leg->previous.tick;
        int64_t d = delta(s->mech.wBam32, leg->previous.mech.wBam32);
        if (dt == 0U || dt > encoder->cfg.max_gap_ticks || d == -HALF_TURN ||
            magnitude(leg->travel + d) > TURN * 4) {
            encoder->timing_failed = true;
            return MFOC_RESULT_INVALID_ARGUMENT;
        }
        leg->travel += d;
    }
    count_marks(encoder, leg, s);
    track_phase(leg, s, encoder->cfg.phase_tolerance);
    leg->previous = *s;
    leg->seen = true;
    return MFOC_RESULT_OK;
}
static int64_t pole_estimate(const mfoc_comm_encoder_leg_t *leg)
{
    int64_t mech = magnitude(leg->phase_mech);
    if (mech < MIN_TRAVEL) { return 0; }
    int64_t p = (magnitude(leg->phase) + mech / 2) / mech;
    return (leg->phase < 0) != (leg->phase_mech < 0) ? -p : p;
}
mfoc_result_t mfoc_comm_EncoderFinish(const mfoc_comm_encoder_t *encoder,
    mfoc_comm_encoder_report_t *r)
{
    if (!encoder || !r) { return MFOC_RESULT_NULL; }
    if (encoder->cfg.max_gap_ticks == 0U) { return MFOC_RESULT_INVALID_STATE; }
    const mfoc_comm_encoder_leg_t *f = &encoder->legs[0], *b = &encoder->legs[1];
    uint64_t expected = encoder->cfg.expected_cpr, cpr = encoder->cpr;
    bool counts_ok = cpr != 0U && !encoder->count_conflict && !encoder->timing_failed;
    *r = (mfoc_comm_encoder_report_t){
        .counts_verdict = cpr == 0U ? MFOC_COMM_INSUFFICIENT :
                          counts_ok ? MFOC_COMM_VERIFIED : MFOC_COMM_CANDIDATE,
        .counts_per_rev = encoder->cpr, .index_verified = encoder->index_seen && counts_ok,
        .cpr_mismatch = cpr != 0U && expected != 0U && cpr != expected,
        .x4_mismatch = cpr != 0U && expected != 0U &&
                       (cpr == expected * 4U || cpr * 4U == expected),
    };
    bool forward = magnitude(f->travel) >= MIN_TRAVEL;
    bool backward = magnitude(b->travel) >= MIN_TRAVEL;
    bool scale_ok = !encoder->cfg.mech_from_count || (counts_ok && expected == cpr);
    if (forward || backward) {
        r->inverted = forward ? f->travel < 0 : b->travel > 0;
        r->direction_verdict = forward && backward && scale_ok &&
            (f->travel < 0) != (b->travel < 0) && !encoder->timing_failed ?
            MFOC_COMM_VERIFIED : MFOC_COMM_CANDIDATE;
    }
    int64_t p = pole_estimate(f), q = pole_estimate(b);
    bool lost = f->reference_lost || b->reference_lost;
    bool covered = forward && backward && (f->anchor.has_elec_ref || b->anchor.has_elec_ref);
    if (lost ? covered : p || q) { r->electrical_verdict = MFOC_COMM_CANDIDATE; }
    if (!p || p != q || magnitude(p) > UINT16_MAX || (p < 0) != r->inverted ||
        r->electrical_verdict == MFOC_COMM_INSUFFICIENT) { return MFOC_RESULT_OK; }
    r->pole_pairs = (uint16_t)magnitude(p);
    uint32_t a = (uint32_t)p * f->anchor.mech.wBam32 - f->anchor.elec.wBam32;
    uint32_t z = (uint32_t)p * b->anchor.mech.wBam32 - b->anchor.elec.wBam32;
    int64_t gap = delta(z, a);
    r->electrical_zero.wBam32 = a + (uint32_t)(gap / 2);
    r->hysteresis = (uint32_t)magnitude(gap);
    if (!lost && r->direction_verdict == MFOC_COMM_VERIFIED &&
        f->phase > 0 && b->phase < 0 && p >= f->min_poles &&
        p <= f->max_poles && p >= b->min_poles && p <= b->max_poles &&
        r->hysteresis <= encoder->cfg.max_hysteresis) {
        r->electrical_verdict = MFOC_COMM_VERIFIED;
        r->max_residual_bound = encoder->cfg.phase_tolerance +
                                (r->hysteresis + 1U) / 2U;
    }
    return MFOC_RESULT_OK;
}
#endif
