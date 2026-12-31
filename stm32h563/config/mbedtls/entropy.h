/* mbedtls/entropy.h: Mbed TLS 4.x moved this header to mbedtls/private/. Our code still uses the parts of it
   named in docs/design/mbedtls4.md. config/ is searched first, so the old include keeps working. */
#ifndef BP_SHIM_MBEDTLS_ENTROPY_H
#define BP_SHIM_MBEDTLS_ENTROPY_H
#include "tf-psa-crypto/build_info.h"
#include "mbedtls/private/entropy.h"
#endif
