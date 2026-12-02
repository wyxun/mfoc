/* Frozen link contract from 465b1f4: FLOAT, feedback NONE, default flags.
 * Keep this independent of current headers so an exported tree can test v1. */
#if defined(__ELF__)
#define V1_SIGNATURE "mfoc_abi_v1_f_b0_p1_s0_h0_f1_e0_i00000_t1"
#ifdef TEST_V1_PROVIDER
__asm__(".globl " V1_SIGNATURE "\n" V1_SIGNATURE " = 0");
#else
extern const char v1_signature __asm__(V1_SIGNATURE);
static const void *const v1_reference __attribute__((used, retain))
    = &v1_signature;
#endif
#else
#define mfoc_from_float mfoc_from_float_mfoc_abi_v1_f_b0_p1_s0_h0_f1_e0_i00000_t1
#endif

#ifdef TEST_V1_PROVIDER
float mfoc_from_float(float value) { return value; }
#else
extern float mfoc_from_float(float value);

int main(void) { return mfoc_from_float(0.25f) == 0.25f ? 0 : 1; }
#endif
