/* mbedtls/ecdsa.h: Mbed TLS 4.x moved this header to mbedtls/private/. Our code still uses the parts of it
   named in docs/design/mbedtls4.md. config/ is searched first, so the old include keeps working. */
#ifndef BP_SHIM_MBEDTLS_ECDSA_H
#define BP_SHIM_MBEDTLS_ECDSA_H
#include "tf-psa-crypto/build_info.h"
#include "mbedtls/private/ecdsa.h"
#endif
