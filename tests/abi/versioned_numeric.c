/* The test supplies an exact published signature, independent of headers. */
#define ABI_STRING_(name) #name
#define ABI_STRING(name) ABI_STRING_(name)
#if defined(__ELF__)
#ifdef TEST_ABI_PROVIDER
__asm__(".globl " ABI_STRING(TEST_SIGNATURE) "\n"
        ABI_STRING(TEST_SIGNATURE) " = 0");
#else
extern const char TEST_SIGNATURE;
static const void *const reference __attribute__((used, retain))
    = &TEST_SIGNATURE;
#endif
#else
#define ABI_NUMERIC_(signature) mfoc_from_float_##signature
#define ABI_NUMERIC(signature) ABI_NUMERIC_(signature)
#define mfoc_from_float ABI_NUMERIC(TEST_SIGNATURE)
#endif

#ifdef TEST_ABI_PROVIDER
float mfoc_from_float(float value) { return value; }
#else
extern float mfoc_from_float(float value);

int main(void) { return mfoc_from_float(0.25f) == 0.25f ? 0 : 1; }
#endif
