/** @file mfoc_sensorless_start.c
 * @brief Forced ramp and sensorless acquisition control. */
#include "mfoc_sensorless_start_config.h"

#define MFOC_START_DEFAULT(value, fallback) ((value) != 0 ? (value) : (fallback))
#define START_PU(value, fallback) MFOC_START_DEFAULT(value, MFOC_SCALAR(fallback))
#define START_FLOAT(value, fallback) MFOC_START_DEFAULT(mfoc_to_float(value), fallback)

/** @brief Resolve timing and slew coefficients for a nonzero sampling rate. */
static mfoc_result_t _mfoc_sensorless_PrepareTiming(mfoc_sensorless_start_t *s,
    uint32_t fs, const mfoc_sensorless_start_cfg_t *cfg)
{
    const uint64_t timeout = (uint64_t)fs *
        MFOC_START_DEFAULT(cfg->handover_ms, MFOC_START_HANDOVER_MS) / 1000U;
    const uint64_t stable = ((uint64_t)fs *
        MFOC_START_DEFAULT(cfg->stable_ms, MFOC_START_STABLE_MS) + 999U) / 1000U;
    const uint64_t iq_ticks = ((uint64_t)fs *
        MFOC_START_DEFAULT(cfg->iq_update_ms, MFOC_START_IQ_UPDATE_MS) + 999U) / 1000U;
#if defined(MFOC_NUMERIC_FIXED)
    const float fallback = (float)MFOC_START_BLEND_TURNS_S;
    const mfoc_scalar_t blend = MFOC_START_DEFAULT(cfg->blend_turns_per_sec,
        fallback > 0.0f && fallback < 65536.0f ? MFOC_SCALAR(fallback) : 0);
    const uint64_t offset_step = blend > 0 ? ((uint64_t)blend << 17U) / fs : 0U;
#else
    const float blend = START_PU(cfg->blend_turns_per_sec, MFOC_START_BLEND_TURNS_S);
    const float offset_step = 4294967296.0f * blend / (float)fs;
#endif
    const float iq_dt = (float)iq_ticks / (float)fs;
    const float gain = iq_dt * START_FLOAT(cfg->iq_angle_gain, MFOC_START_IQ_ANGLE_GAIN);
    const float slew = iq_dt * START_FLOAT(cfg->iq_slew_pu_s, MFOC_START_IQ_SLEW_PU_S);
    if (timeout > UINT32_MAX || stable > UINT32_MAX || iq_ticks > UINT32_MAX ||
        !(offset_step >= 1 && offset_step < UINT32_C(2147483648)) ||
        !(gain >= 0.0f && slew >= 0.0f && isfinite(gain) && isfinite(slew))) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    s->timeout_ticks = (uint32_t)timeout;
    s->stable_ticks = (uint32_t)stable;
    s->offset_step = (int32_t)offset_step;
    s->iq_ticks = (uint32_t)iq_ticks;
    s->iq_gain = mfoc_from_float(gain);
    s->iq_step = mfoc_from_float(slew);
    return MFOC_RESULT_OK;
}

mfoc_result_t mfoc_sensorless_start_Prepare(mfoc_sensorless_start_t *s,
    uint32_t fs, const mfoc_sensorless_start_cfg_t *cfg)
{
    *s = (mfoc_sensorless_start_t){
        .handover_min_speed_pu = START_PU(cfg->handover_min_speed_pu, MFOC_START_MIN_SPEED_PU),
        .run_min_speed_pu = START_PU(cfg->run_min_speed_pu, MFOC_RUN_MIN_SPEED_PU),
        .speed_window_ratio = START_PU(cfg->speed_window, MFOC_START_SPEED_WINDOW),
        .capture_turns = START_PU(cfg->capture_turns, MFOC_START_CAPTURE_TURNS),
        .iq_speed_gain = START_PU(cfg->iq_speed_gain, MFOC_START_IQ_SPEED_GAIN),
        .iq_min_pu = START_PU(cfg->iq_min_pu, MFOC_START_IQ_MIN_PU),
    };
    if (!(s->run_min_speed_pu > MFOC_ZERO &&
          s->run_min_speed_pu <= s->handover_min_speed_pu &&
          s->speed_window_ratio >= MFOC_ZERO && s->speed_window_ratio <= MFOC_ONE &&
          s->capture_turns >= MFOC_ZERO && s->capture_turns <= MFOC_HALF &&
          s->iq_speed_gain >= MFOC_ZERO && s->iq_min_pu >= MFOC_ZERO) ||
        !mfoc_scalar_is_finite(s->handover_min_speed_pu) ||
        !mfoc_scalar_is_finite(s->iq_speed_gain) ||
        !mfoc_scalar_is_finite(s->iq_min_pu)) {
        return MFOC_RESULT_OUT_OF_RANGE;
    }
    return fs != 0U ? _mfoc_sensorless_PrepareTiming(s, fs, cfg) : MFOC_RESULT_OK;
}

/** @brief Precompute legacy defaults for a directly initialized startup. */
void mfoc_sensorless_start_Init(mfoc_sensorless_start_t *s, uint32_t fs)
{
    const mfoc_sensorless_start_cfg_t defaults = {0};
    if (mfoc_sensorless_start_Prepare(s, fs, &defaults) != MFOC_RESULT_OK) {
        *s = (mfoc_sensorless_start_t){0};
    }
}

/** @brief Prepare acquisition state for the new command. */
void mfoc_sensorless_start_Start(mfoc_sensorless_start_t *s,
    mfoc_scalar_t speed, mfoc_scalar_t current)
{
    s->speed_window = mfoc_mul_wide(mfoc_abs(speed), s->speed_window_ratio);
    s->remaining = 0U;
    s->stable = 0U;
    s->offset = 0;
    s->captured = false;
    s->iq_count = 0U;
    s->iq_bias = current;
    s->iq_max = current;
    s->state = MFOC_SENSORLESS_START_RAMP;
}

/** @brief Slowly adjust amplitude toward 90 degrees with speed damping.
 * @param s Startup history. @param load Direction-normalized turns.
 * @param relative_speed Direction-normalized forced minus rotor speed PU.
 * @param iq Signed command. @return Bounded, slew-limited signed Iq.
 * @note Runs before angle capture; gains require motor-specific tuning. */
static mfoc_scalar_t _mfoc_sensorless_AdjustIq(mfoc_sensorless_start_t *s,
    mfoc_scalar_t load, mfoc_scalar_t relative_speed, mfoc_scalar_t iq)
{
    ++s->iq_count;
    if (s->iq_count < s->iq_ticks) { return iq; }
    s->iq_count = 0U;
    mfoc_scalar_t minimum = s->iq_min_pu;
    if (minimum > s->iq_max) { minimum = s->iq_max; }
    mfoc_scalar_t change = mfoc_mul_wide(s->iq_gain,
        load - MFOC_SCALAR(0.25f));
    change = mfoc_sat(change, -s->iq_step, s->iq_step);
    s->iq_bias = mfoc_sat(mfoc_add_sat(s->iq_bias, change),
                         minimum, s->iq_max);
    mfoc_scalar_t damping = mfoc_mul_wide(s->iq_speed_gain, relative_speed);
    mfoc_scalar_t target = mfoc_sat(mfoc_add_sat(s->iq_bias, damping),
                                    minimum, s->iq_max);
    mfoc_scalar_t magnitude = mfoc_abs(iq);
    magnitude += mfoc_sat(target - magnitude, -s->iq_step, s->iq_step);
    return iq > MFOC_ZERO ? magnitude : -magnitude;
}

/** @brief Capture phase, remove offset and qualify speed in one acquisition.
 * @param s Startup state. @param ctx Feedback and command context.
 * @param input Current/angle reference. @return Feedback status. */
static mfoc_result_t _mfoc_sensorless_AcquireStep(
    mfoc_sensorless_start_t *s, mfoc_sensorless_input_t *ctx,
    mfoc_core_input_t *input)
{
    const mfoc_feedback_output_t *feedback = ctx->feedback;
    if (ctx->feedback_rc != MFOC_RESULT_OK) {
        s->stable = 0U;
        return s->captured ? ctx->feedback_rc : MFOC_RESULT_OK;
    }
    mfoc_scalar_t relative_speed = mfoc_sub_sat(ctx->speed_ref, feedback->speed);
    if (!s->captured) {
        mfoc_scalar_t gap = mfoc_angle_diff(input->angle, feedback->angle);
        if (mfoc_abs(gap) > s->capture_turns ||
            mfoc_abs(relative_speed) > s->speed_window) {
            bool forward = ctx->speed_ref > MFOC_ZERO;
            mfoc_angle_t current_angle = {input->angle.wBam32 +
                (forward ? UINT32_C(0x40000000) : UINT32_C(0xc0000000))};
            mfoc_scalar_t load = mfoc_angle_diff(current_angle,
                                                  feedback->angle);
            if (!forward) {
                load = -load;
                relative_speed = mfoc_sub_sat(MFOC_ZERO, relative_speed);
            }
            input->ref.qQ = _mfoc_sensorless_AdjustIq(s, load, relative_speed,
                                                      input->ref.qQ);
            return MFOC_RESULT_OK;
        }
        uint32_t raw = input->angle.wBam32 - feedback->angle.wBam32;
        s->offset = raw <= INT32_MAX ? (int32_t)raw :
            -1 - (int32_t)(UINT32_MAX - raw);
        s->captured = true;
        return MFOC_RESULT_OK;
    }
    if (s->offset > s->offset_step) { s->offset -= s->offset_step; }
    else if (s->offset < -s->offset_step) { s->offset += s->offset_step; }
    else { s->offset = 0; }
    input->angle.wBam32 = feedback->angle.wBam32 + (uint32_t)s->offset;
    bool ready = s->offset == 0 &&
        mfoc_abs(relative_speed) <= s->speed_window;
    s->stable = ready ? s->stable + 1U : 0U;
    if (s->stable < s->stable_ticks) { return MFOC_RESULT_OK; }
    ctx->complete = true;
    return MFOC_RESULT_OK;
}

/** @brief Advance sensorless startup and prepare its control reference.
 * @param s Startup state. @param loop Open-loop angle generator.
 * @param ctx Feedback and completion. @param input Core input to update.
 * @return Startup status. */
mfoc_result_t mfoc_sensorless_start_Step(mfoc_sensorless_start_t *s,
    mfoc_openloop_t *loop, mfoc_sensorless_input_t *ctx,
    mfoc_core_input_t *input)
{
    if (s->state == MFOC_SENSORLESS_START_ACQUIRE) {
        if (s->remaining == 0U) { return MFOC_RESULT_SAFETY; }
        --s->remaining;
        if (!s->captured) { mfoc_openloop_Step(loop); }
        input->angle = loop->angle;
        return _mfoc_sensorless_AcquireStep(s, ctx, input);
    }
    if (s->state != MFOC_SENSORLESS_START_RAMP) { return MFOC_RESULT_INVALID_STATE; }
    mfoc_openloop_Step(loop);
    input->angle = loop->angle;
    if (!ctx->hold_active && loop->delta == loop->target && loop->delta_frac == 0U) {
        s->remaining = s->timeout_ticks;
        s->stable = 0U;
        s->state = MFOC_SENSORLESS_START_ACQUIRE;
    }
    return MFOC_RESULT_OK;
}
