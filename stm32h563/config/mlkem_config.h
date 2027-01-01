/* mlkem_config.h: mlkem-native (lib/mlkem-native, ML-KEM-768) for the TLS key exchange, src/mlkem768.c.
 *
 * Its large buffers (10 to 14 KB per operation) come from the heap: the net task's stack has 10 KB. It
 * uses its own SHA-3. Portable C: its Armv8.1-M code needs Helium, which the Cortex-M33 lacks. */
#ifndef BP_MLKEM_CONFIG_H
#define BP_MLKEM_CONFIG_H
#define MLK_CONFIG_PARAMETER_SET 768
#define MLK_CONFIG_NAMESPACE_PREFIX bp_mlkem768
#define MLK_CONFIG_EXTERNAL_API_QUALIFIER static   /* everything is in one file: src/mlkem768.c */
#define MLK_CONFIG_INTERNAL_API_QUALIFIER static
#define MLK_CONFIG_NO_RANDOMIZED_API               /* src/mlkem768.c draws the randomness from PSA */
#define MLK_CONFIG_SERIAL_FIPS202_ONLY             /* one Keccak state at a time: less RAM */
#define MLK_CONFIG_CUSTOM_ALLOC_FREE
#if !defined(__ASSEMBLER__)
#include <stddef.h>
void *mlkem768_alloc(size_t len, size_t align);
void  mlkem768_free(void *p);
#define MLK_CUSTOM_ALLOC(v, T, N) T *(v) = (T *)mlkem768_alloc(sizeof(T) * (N), MLK_DEFAULT_ALIGN)
#define MLK_CUSTOM_FREE(v, T, N)  mlkem768_free(v)     /* the library has zeroized it */
#endif
#endif
