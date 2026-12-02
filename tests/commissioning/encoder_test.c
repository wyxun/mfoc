#include "mfoc_comm_encoder.h"

#include <assert.h>

static const mfoc_comm_encoder_cfg_t config = {
    .expected_cpr = 1000U, .max_gap_ticks = 5U,
    .phase_tolerance = UINT32_C(0x01000000),
    .max_hysteresis = UINT32_C(0x04000000),
};

typedef enum { TRACKING_OK, TRACKING_SLIP, TRACKING_FLAGGED } tracking_t;

static mfoc_comm_encoder_report_t sweep(uint32_t zero, bool reference,
                                       tracking_t tracking, bool wrong_scale)
{
    mfoc_comm_encoder_t encoder;
    mfoc_comm_encoder_cfg_t cfg = config;
    cfg.mech_from_count = wrong_scale;
    assert(mfoc_comm_EncoderBegin(&encoder, &cfg) == MFOC_RESULT_OK);
    mfoc_tick_t tick = UINT64_MAX - 30U;
    for (unsigned reverse = 0U; reverse < 2U; ++reverse) {
        assert(mfoc_comm_EncoderStartSegment(&encoder, reverse != 0U) ==
               MFOC_RESULT_OK);
        for (uint32_t i = 0U; i <= 160U; ++i) {
            uint32_t k = reverse != 0U ? 160U - i : i;
            uint32_t mech = UINT32_C(0x91b3c500) -
                            (uint32_t)((UINT64_C(1) << 32U) * k / 160U);
            uint32_t lag = UINT32_C(0x00e00000);
            mfoc_comm_encoder_sample_t sample = {
                .tick = tick++, .mech = {wrong_scale ? mech * 4U : mech},
                .has_elec_ref = reference,
                .elec = {0U - mech * 7U - zero +
                         (reverse != 0U ? lag : 0U - lag)},
                .raw_count = 50 - (int64_t)k * 25,
                .has_count = true, .mechanical_mark = i == 0U || i == 160U,
                .slipped = tracking == TRACKING_FLAGGED && reverse == 0U && i == 1U,
                .z_seen = i == 0U || i == 160U,
            };
            /* Lose one entire electric cycle while remaining unaliased. */
            if (tracking == TRACKING_SLIP && reverse == 0U && i > 100U && i < 120U) {
                sample.elec.wBam32 +=
                    (uint32_t)((UINT64_C(1) << 32U) * (i - 100U) / 20U);
            }
            assert(mfoc_comm_EncoderFeed(&encoder, &sample) == MFOC_RESULT_OK);
        }
    }
    mfoc_comm_encoder_report_t report;
    assert(mfoc_comm_EncoderFinish(&encoder, &report) == MFOC_RESULT_OK);
    return report;
}

static void test_independent_marks_and_timing(void)
{
    mfoc_comm_encoder_t encoder;
    assert(mfoc_comm_EncoderBegin(&encoder, &config) == MFOC_RESULT_OK);
    mfoc_comm_encoder_sample_t sample = {.has_count = true};
    assert(mfoc_comm_EncoderFeed(&encoder, &sample) == MFOC_RESULT_INVALID_STATE);
    assert(mfoc_comm_EncoderStartSegment(&encoder, false) == MFOC_RESULT_OK);

    /* The independent mechanical marker and Z are a quarter-turn apart. */
    for (unsigned i = 0U; i <= 5U; ++i) {
        sample.tick = i;
        sample.raw_count = -2000 + (int64_t)i * 1000;
        sample.mech.wBam32 = i << 30U;
        sample.mechanical_mark = i % 4U == 0U;
        sample.z_seen = i % 4U == 1U;
        assert(mfoc_comm_EncoderFeed(&encoder, &sample) == MFOC_RESULT_OK);
    }
    mfoc_comm_encoder_report_t report;
    assert(mfoc_comm_EncoderFinish(&encoder, &report) == MFOC_RESULT_OK);
    assert(report.index_verified && report.counts_per_rev == 4000U);
    assert(report.counts_verdict == MFOC_COMM_VERIFIED);
    assert(report.electrical_verdict == MFOC_COMM_INSUFFICIENT);

    /* Skip the next Z crossing while continuing to capture shaft marks. */
    for (unsigned i = 6U; i <= 13U; ++i) {
        sample.tick = i;
        sample.raw_count = -2000 + (int64_t)i * 1000;
        sample.mech.wBam32 = i << 30U;
        sample.mechanical_mark = i % 4U == 0U;
        sample.z_seen = i == 13U;
        assert(mfoc_comm_EncoderFeed(&encoder, &sample) == MFOC_RESULT_OK);
    }
    assert(mfoc_comm_EncoderFinish(&encoder, &report) == MFOC_RESULT_OK);
    assert(report.counts_verdict == MFOC_COMM_CANDIDATE && !report.index_verified);
    assert(mfoc_comm_EncoderFeed(&encoder, &sample) == MFOC_RESULT_INVALID_ARGUMENT);
    sample.tick += config.max_gap_ticks + 1U;
    assert(mfoc_comm_EncoderFeed(&encoder, &sample) == MFOC_RESULT_INVALID_ARGUMENT);
}

static void test_segment_lifecycle(void)
{
    mfoc_comm_encoder_t encoder = {0};
    const mfoc_comm_encoder_sample_t sample = {.has_elec_ref = true,
                                               .slipped = true};
    assert(mfoc_comm_EncoderFeed(&encoder, &sample) == MFOC_RESULT_INVALID_STATE);
    assert(mfoc_comm_EncoderBegin(&encoder, &config) == MFOC_RESULT_OK);
    assert(mfoc_comm_EncoderStartSegment(&encoder, true) == MFOC_RESULT_INVALID_STATE);
    assert(mfoc_comm_EncoderStartSegment(&encoder, false) == MFOC_RESULT_OK);
    assert(mfoc_comm_EncoderStartSegment(&encoder, false) == MFOC_RESULT_INVALID_STATE);
    assert(mfoc_comm_EncoderStartSegment(&encoder, true) == MFOC_RESULT_INVALID_STATE);
    assert(mfoc_comm_EncoderFeed(&encoder, &sample) == MFOC_RESULT_OK);
    mfoc_comm_encoder_report_t report;
    assert(mfoc_comm_EncoderFinish(&encoder, &report) == MFOC_RESULT_OK);
    assert(report.electrical_verdict == MFOC_COMM_INSUFFICIENT);
    assert(mfoc_comm_EncoderStartSegment(&encoder, true) == MFOC_RESULT_OK);
    assert(mfoc_comm_EncoderStartSegment(&encoder, true) == MFOC_RESULT_INVALID_STATE);
    assert(mfoc_comm_EncoderStartSegment(&encoder, false) == MFOC_RESULT_INVALID_STATE);
}

int main(void)
{
    test_independent_marks_and_timing();
    test_segment_lifecycle();
    static const uint32_t zeros[] = {
        UINT32_C(0xff800000), UINT32_C(0x00552c33), UINT32_C(0x91f84343)
    };
    for (unsigned i = 0U; i < sizeof(zeros) / sizeof(zeros[0]); ++i) {
        mfoc_comm_encoder_report_t report = sweep(zeros[i], true, TRACKING_OK, false);
        assert(report.counts_verdict == MFOC_COMM_VERIFIED);
        assert(report.counts_per_rev == 4000U && report.x4_mismatch);
        assert(report.cpr_mismatch && report.index_verified);
        assert(report.electrical_verdict == MFOC_COMM_VERIFIED);
        assert(report.direction_verdict == MFOC_COMM_VERIFIED);
        assert(report.inverted && report.pole_pairs == 7U);
        uint32_t error = report.electrical_zero.wBam32 - zeros[i];
        assert(error < UINT32_C(23860929) || 0U - error < UINT32_C(23860929));
    }

    mfoc_comm_encoder_report_t report = sweep(0U, false, TRACKING_OK, false);
    assert(report.electrical_verdict == MFOC_COMM_INSUFFICIENT);
    assert(report.direction_verdict == MFOC_COMM_VERIFIED && report.inverted);
    assert(report.counts_per_rev == 4000U);
    report = sweep(0U, true, TRACKING_SLIP, false);
    assert(report.electrical_verdict == MFOC_COMM_CANDIDATE);
    report = sweep(0U, true, TRACKING_FLAGGED, false);
    assert(report.electrical_verdict == MFOC_COMM_CANDIDATE);
    report = sweep(0U, true, TRACKING_OK, true);
    assert(report.electrical_verdict == MFOC_COMM_CANDIDATE);
    return 0;
}
