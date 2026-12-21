#include "mfoc_comm_hall.h"
#if MFOC_COMMISSIONING_ENABLE
void mfoc_comm_HallBegin(mfoc_comm_hall_t *hall)
{
    *hall = (mfoc_comm_hall_t){0};
}
void mfoc_comm_HallStartPass(mfoc_comm_hall_t *hall, bool forward)
{
    hall->direction = forward ? 0U : 1U;
    hall->have_previous = false;
}
static void observe_angle(mfoc_comm_hall_boundary_t *boundary, uint8_t dir,
    uint32_t angle)
{
    mfoc_comm_hall_window_t *window = &boundary->window[dir];
    if (window->count == UINT32_MAX) { return; }
    if (boundary->window[0].count == 0U && boundary->window[1].count == 0U) {
        boundary->anchor = angle;
    }
    uint32_t delta = angle - boundary->anchor;
    int32_t offset = delta <= INT32_MAX ? (int32_t)delta :
        -1 - (int32_t)(UINT32_MAX - delta);
    int32_t low = window->count == 0U ? offset : window->minimum;
    int32_t high = window->count == 0U ? offset : window->maximum;
    window->minimum = offset < low ? offset : low;
    window->maximum = offset > high ? offset : high;
    window->recent[window->count++ % 5U] = offset;
}
void mfoc_comm_HallObserve(mfoc_comm_hall_t *hall,
    const mfoc_comm_hall_sample_t *sample)
{
    uint8_t code = sample->raw_code, previous = hall->previous;
    if (code > 7U) {
        hall->invalid_codes++;
        hall->have_previous = false;
        return;
    }
    uint64_t elapsed = sample->tick - hall->tick;
    if (hall->have_previous && code == previous) { return; }
    if (hall->have_previous && (elapsed == 0U || elapsed > INT64_MAX)) {
        hall->invalid_ticks++;
        return;
    }
    bool edge = hall->have_previous;
    hall->seen |= (uint8_t)(1U << code);
    hall->previous = code;
    hall->tick = sample->tick;
    hall->have_previous = true;
    if (!edge) { return; }
    uint8_t dir = hall->direction, bits = code ^ previous;
    uint8_t from = dir == 0U ? previous : code;
    uint8_t into = dir == 0U ? code : previous;
    uint8_t *next = &hall->next[dir][from];
    if ((bits & (bits - 1U)) != 0U || (*next != 0U && *next != into + 1U)) {
        hall->jump_edges++;
        return;
    }
    *next = into + 1U;
    if (sample->has_elec_ref) {
        observe_angle(&hall->boundary[into], dir, sample->elec_ref_bam32.wBam32);
    }
}
static bool find_cycle(const mfoc_comm_hall_t *hall, uint8_t order[6])
{
    uint8_t code = 0U, visited = 0U;
    if (hall->seen == 0U) { return false; }
    while ((hall->seen & (1U << code)) == 0U) { code++; }
    for (unsigned int i = 0U; i < 6U; i++) {
        uint8_t bit = (uint8_t)(1U << code), next = hall->next[0][code];
        if ((visited & bit) != 0U || next == 0U || next != hall->next[1][code]) {
            return false;
        }
        order[i] = code;
        visited |= bit;
        code = next - 1U;
    }
    return code == order[0] && visited == hall->seen;
}

/* Use the last five edges in this direction; extrema span the entire pass. */
static int32_t median(const mfoc_comm_hall_window_t *window)
{
    int32_t ordered[5];
    uint32_t n = window->count < 5U ? window->count : 5U;
    for (uint32_t i = 0U; i < n; i++) {
        int32_t value = window->recent[i];
        uint32_t j = i;
        while (j != 0U && ordered[j - 1U] > value) {
            ordered[j] = ordered[j - 1U];
            j--;
        }
        ordered[j] = value;
    }
    return (int32_t)(((int64_t)ordered[(n - 1U) / 2U] + ordered[n / 2U]) / 2);
}

void mfoc_comm_HallFinish(const mfoc_comm_hall_t *hall,
    uint32_t max_deviation_bam32, mfoc_comm_hall_report_t *report)
{
    *report = (mfoc_comm_hall_report_t){
        .sequence_verdict = MFOC_COMM_INSUFFICIENT,
        .table_verdict = MFOC_COMM_INSUFFICIENT,
        .invalid_codes = hall->invalid_codes, .jump_edges = hall->jump_edges,
        .invalid_ticks = hall->invalid_ticks, .missing_code_mask = (uint8_t)~hall->seen,
    };
    uint8_t order[6] = {0};
    if (!find_cycle(hall, order)) {
        return;
    }
    for (unsigned int i = 0U; i < 6U; ++i) {
        report->raw_order[i] = order[i];
    }
    bool clean = !(hall->invalid_codes | hall->jump_edges | hall->invalid_ticks);
    report->sequence_verdict = clean ? MFOC_COMM_VERIFIED : MFOC_COMM_CANDIDATE;
    report->suspected_60deg_hall = (hall->seen & 0x81U) != 0U;
    for (uint8_t mask = 0U; mask < 4U; mask++) {
        if (report->missing_code_mask == ((1U << mask) | (1U << (mask ^ 7U)))) {
            report->xor_mask_valid = true;
            report->suggested_xor_mask = mask == 3U ? 4U : mask;
            report->alternative_xor_mask = mask == 0U ? 0U : (report->suggested_xor_mask ^ 7U);
        }
    }
    bool ready = report->xor_mask_valid, coherent = true;
    for (unsigned int i = 0U; i < 6U; i++) {
        uint8_t code = report->raw_order[i];
        const mfoc_comm_hall_boundary_t *b = &hall->boundary[code];
        const mfoc_comm_hall_window_t *f = &b->window[0], *r = &b->window[1];
        report->samples[0][i] = f->count;
        report->samples[1][i] = r->count;
        if (f->count == 0U || r->count == 0U) { ready = false; continue; }
        int32_t low = f->minimum < r->minimum ? f->minimum : r->minimum;
        int32_t high = f->maximum > r->maximum ? f->maximum : r->maximum;
        int64_t center = ((int64_t)median(f) + median(r)) / 2;
        uint32_t above = (uint32_t)(high - center), below = (uint32_t)(center - low);
        uint32_t deviation = above > below ? above : below;
        report->deviation_bam32[i] = deviation;
        coherent &= (int64_t)high - low <= INT32_MAX;
        clean &= deviation <= max_deviation_bam32;
        report->sectors[i] = (mfoc_hall_sector_t){
            code ^ report->suggested_xor_mask, {b->anchor + (uint32_t)center}};
    }
    if (!ready) { return; }
    uint64_t total = 0U;
    for (unsigned int i = 0U; i < 6U; i++) {
        uint32_t next = report->sectors[(i + 1U) % 6U].start.wBam32;
        uint32_t width = next - report->sectors[i].start.wBam32;
        coherent &= width != 0U && width <= INT32_MAX;
        total += width;
    }
    report->table_valid = coherent && total == (UINT64_C(1) << 32U);
    report->table_verdict = report->table_valid && clean &&
        !report->suspected_60deg_hall ? MFOC_COMM_VERIFIED : MFOC_COMM_CANDIDATE;
}
#endif
