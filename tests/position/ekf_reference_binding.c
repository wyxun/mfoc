/* Stable ctypes entry points. The C compiler resolves the library's
 * build-specific ABI names through its normal public header. */
#include "mfoc_ekf.h"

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
