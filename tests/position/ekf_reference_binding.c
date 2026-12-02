/* Stable ctypes entry points. The C compiler resolves the library's
 * build-specific ABI names through its normal public header. */
#include "mfoc_ekf.h"
#include <stddef.h>
#include <string.h>

/* Export C sizes and named offsets before Python passes any object to C. */
size_t ekf_reference_layout(const char *name)
{
    typedef mfoc_ab_t AB;
    typedef mfoc_angle_t Angle;
    typedef mfoc_ekf_cfg_t Cfg;
    typedef mfoc_ekf_coeff_t Coeff;
    typedef mfoc_motor_params_t Model;
    typedef mfoc_ekf_t Ekf;
    typedef mfoc_ekf_output_t Output;
#define SIZE(T) {#T, sizeof(T)}
#define FIELD(T, f) {#T "." #f, offsetof(T, f)}
    static const struct { const char *name; size_t value; } layout[] = {
        SIZE(AB), FIELD(AB, qAlpha), FIELD(AB, qBeta),
        SIZE(Angle), FIELD(Angle, wBam32),
        SIZE(Cfg), FIELD(Cfg, sample_hz), FIELD(Cfg, speed_base_hz),
        FIELD(Cfg, q), FIELD(Cfg, r), FIELD(Cfg, p0), FIELD(Cfg, min_speed),
        FIELD(Cfg, max_angle_var), FIELD(Cfg, max_speed_var),
        FIELD(Cfg, saliency_tol),
        SIZE(Coeff), FIELD(Coeff, ki), FIELD(Coeff, ku), FIELD(Coeff, ke),
        FIELD(Coeff, kt), FIELD(Coeff, q), FIELD(Coeff, p0), FIELD(Coeff, r1),
        FIELD(Coeff, r2), FIELD(Coeff, rho), FIELD(Coeff, min_speed),
        FIELD(Coeff, max_angle_var), FIELD(Coeff, max_speed_var),
        SIZE(Model), FIELD(Model, pole_pairs), FIELD(Model, rs),
        FIELD(Model, ld), FIELD(Model, lq), FIELD(Model, flux),
        FIELD(Model, inertia),
        SIZE(Ekf), FIELD(Ekf, c), FIELD(Ekf, i_hat), FIELD(Ekf, speed),
        FIELD(Ekf, angle), FIELD(Ekf, p), FIELD(Ekf, has_sample),
        SIZE(Output), FIELD(Output, angle), FIELD(Output, speed),
        FIELD(Output, valid)
    };
#undef FIELD
#undef SIZE
    for (size_t i = 0; i < sizeof(layout) / sizeof(layout[0]); ++i) {
        if (strcmp(name, layout[i].name) == 0) {
            return layout[i].value;
        }
    }
    return SIZE_MAX;
}

mfoc_result_t ekf_reference_init(mfoc_ekf_t *ekf, const mfoc_ekf_cfg_t *cfg,
                                const mfoc_motor_params_t *model)
{
    return mfoc_ekf_Init(ekf, cfg, model);
}

void ekf_reference_step(mfoc_ekf_t *ekf, const mfoc_ab_t *current,
                        const mfoc_ab_t *voltage, mfoc_ekf_output_t *out)
{
    mfoc_ekf_Step(ekf, current, voltage, out);
}
