/** @file hall_test.c @brief Bidirectional raw Hall commissioning replay. */
#include "mfoc_comm_hall.h"
#include <assert.h>
#include <stdio.h>

static const uint8_t s_order[] = {2U, 3U, 1U, 5U, 4U, 6U};
static const uint32_t s_start[] = {
    0xffff0000U, 0x24680000U, 0x52400000U,
    0x7f420000U, 0xaf980000U, 0xd2f00000U,
};
enum { SECTORS = 6, LAG = 0x20000, JITTER = 0x80000 };

static uint8_t mapped_code(uint8_t index, bool permute, uint8_t xor_mask)
{
    uint8_t code = s_order[index];
    if (permute) {
        code = ((code & 3U) << 1U) | (code >> 2U);
    }
    return code ^ xor_mask;
}

static void pass(mfoc_comm_hall_t *hall, bool forward, bool reference,
    bool permute, uint8_t xor_mask, bool jitter)
{
    mfoc_comm_HallStartPass(hall, forward);
    uint8_t index = 0U;
    for (unsigned int i = 0U; i <= 7U * SECTORS; i++) {
        uint8_t boundary = index;
        if (i != 0U) {
            index = (index + (forward ? 1U : SECTORS - 1U)) % SECTORS;
            if (forward) { boundary = index; }
        }
        const bool outlier = jitter && i > 2U * SECTORS && i <= 3U * SECTORS;
        uint32_t offset = LAG + (outlier ? JITTER : 0U);
        const mfoc_comm_hall_sample_t sample = {
            .raw_code = mapped_code(index, permute, xor_mask),
            .tick = UINT64_MAX - 2U + 100U * i,
            .has_elec_ref = reference,
            .elec_ref_bam32 = {s_start[boundary] + (forward ? offset : 0U - offset)},
        };
        mfoc_comm_HallObserve(hall, &sample);
    }
}

static void usable_table(const mfoc_comm_hall_report_t *report, bool permute,
    uint8_t raw_xor)
{
    mfoc_hall_t hall;
    mfoc_hall_cfg_t cfg = {
        .electrical_speed_base_hz = MFOC_SCALAR(20.0f),
        .timeout_ms = 100U,
    };
    assert(report->table_valid);
    for (unsigned int i = 0U; i < SECTORS; i++) {
        cfg.sectors[i] = report->sectors[i];
        unsigned int boundary = 0U;
        while (boundary < SECTORS && cfg.sectors[i].code !=
            (mapped_code(boundary, permute, raw_xor) ^
             report->suggested_xor_mask)) {
            boundary++;
        }
        assert(boundary < SECTORS);
        assert(cfg.sectors[i].start.wBam32 == s_start[boundary]);
        assert(report->samples[0][i] == 7U && report->samples[1][i] == 7U);
        assert(report->deviation_bam32[i] == JITTER + LAG);
    }
    assert(mfoc_hall_Init(&hall, &cfg, 1000U) == MFOC_RESULT_OK);
    for (unsigned int i = 0U; i <= SECTORS; i++) {
        mfoc_angle_t angle;
        mfoc_scalar_t speed;
        assert(mfoc_hall_OnEdge(&hall, cfg.sectors[i % SECTORS].code,
            100U * i) == MFOC_RESULT_OK);
        assert(mfoc_hall_Step(&hall, 100U * i, &angle, &speed) ==
            MFOC_RESULT_OK);
        if (i > 1U) { assert(speed > MFOC_ZERO); }
    }
}

static void verify_table(bool permute, uint8_t raw_xor)
{
    mfoc_comm_hall_t check;
    mfoc_comm_hall_report_t report;
    mfoc_comm_HallBegin(&check);
    pass(&check, true, true, permute, raw_xor, true);
    pass(&check, false, true, permute, raw_xor, true);
    mfoc_comm_HallFinish(&check, JITTER + LAG, &report);
    assert(report.sequence_verdict == MFOC_COMM_VERIFIED);
    assert(report.suspected_60deg_hall == (raw_xor != 0U));
    if (raw_xor != 0U) {
        assert(report.suggested_xor_mask == raw_xor ||
            report.alternative_xor_mask == raw_xor);
        assert(report.alternative_xor_mask == (report.suggested_xor_mask ^ 7U));
        assert(report.table_verdict == MFOC_COMM_CANDIDATE);
    } else {
        assert(report.missing_code_mask == 0x81U);
        assert(report.table_verdict == MFOC_COMM_VERIFIED);
    }
    usable_table(&report, permute, raw_xor);
    mfoc_comm_HallFinish(&check, LAG, &report);
    assert(report.table_verdict == MFOC_COMM_CANDIDATE);
}

static void verify_partial_and_malformed_input(void)
{
    mfoc_comm_hall_t check;
    mfoc_comm_hall_report_t report;
    mfoc_comm_HallBegin(&check);
    pass(&check, true, false, false, 0U, false);
    mfoc_comm_HallFinish(&check, LAG, &report);
    assert(report.sequence_verdict == MFOC_COMM_INSUFFICIENT);
    pass(&check, false, false, false, 0U, false);
    mfoc_comm_HallFinish(&check, LAG, &report);
    assert(report.sequence_verdict == MFOC_COMM_VERIFIED);
    assert(report.table_verdict == MFOC_COMM_INSUFFICIENT);
    assert(!report.table_valid);

    mfoc_comm_HallStartPass(&check, true);
    const mfoc_comm_hall_sample_t bad[] = {
        {.raw_code = 8U, .tick = 0U},
        {.raw_code = 4U, .tick = 1U},
        {.raw_code = 1U, .tick = 2U},
        {.raw_code = 3U, .tick = 2U},
    };
    for (unsigned int i = 0U; i < sizeof bad / sizeof bad[0]; i++) {
        mfoc_comm_HallObserve(&check, &bad[i]);
    }
    mfoc_comm_HallFinish(&check, LAG, &report);
    assert(report.invalid_codes == 1U);
    assert(report.jump_edges == 1U);
    assert(report.invalid_ticks == 1U);
    assert(report.sequence_verdict == MFOC_COMM_CANDIDATE);
}

static void verify_no_xor_solution(void)
{
    const uint8_t codes[] = {2U, 3U, 7U, 5U, 4U, 6U};
    mfoc_comm_hall_t check;
    mfoc_comm_hall_report_t report;
    mfoc_comm_HallBegin(&check);
    for (unsigned int reverse = 0U; reverse < 2U; reverse++) {
        mfoc_comm_HallStartPass(&check, reverse == 0U);
        for (unsigned int i = 0U; i <= SECTORS; i++) {
            unsigned int index = (reverse == 0U ? i : SECTORS - i) % SECTORS;
            const mfoc_comm_hall_sample_t sample = {
                .raw_code = codes[index], .tick = i,
            };
            mfoc_comm_HallObserve(&check, &sample);
        }
    }
    mfoc_comm_HallFinish(&check, LAG, &report);
    assert(report.sequence_verdict == MFOC_COMM_VERIFIED);
    assert(report.suspected_60deg_hall);
    assert(report.missing_code_mask == 3U);
    assert(!report.xor_mask_valid && !report.table_valid);
}

int main(void)
{
    verify_table(false, 0U);
    verify_table(true, 0U);
    for (uint8_t xor_mask = 1U; xor_mask < 7U; xor_mask++) {
        verify_table(true, xor_mask);
    }
    verify_partial_and_malformed_input();
    verify_no_xor_solution();
    puts("Hall commissioning replay passed");
    return 0;
}
