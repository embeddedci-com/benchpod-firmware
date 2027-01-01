#!/bin/sh
# Regenerate lib/mbedtls4_gen/ after a bump of lib/stm32cube/stm32-mw-mbedtls (Mbed TLS 4.x). Its git
# tags leave these files out (only the release tarballs have them); we keep them in the repo, so a build
# needs no Python packages. Needs python3 with jinja2 and jsonschema.
#   tools/gen_mbedtls4.sh           rewrite the files
#   tools/gen_mbedtls4.sh --check   fail when they are out of date
set -eu
cd "$(dirname "$0")/.."
TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
# On a copy: the build compiles every .c of the submodule's directories, so nothing may be left in it.
cp -R lib/stm32cube/stm32-mw-mbedtls "$TMP/src"
SRC=$TMP/src
OUT=$(pwd)/lib/mbedtls4_gen
python3 -c 'import jinja2, jsonschema' || { echo "pip install jinja2 jsonschema" >&2; exit 1; }
for d in "$SRC" "$SRC/tf-psa-crypto"; do
  (cd "$d" && python3 framework/scripts/make_generated_files.py >/dev/null)
done
GEN=$TMP/gen; mkdir "$GEN"
cp "$SRC"/library/mbedtls_config_check_*.h "$GEN"/
for n in psa_crypto_driver_wrappers.h psa_crypto_driver_wrappers_no_static.c \
         tf_psa_crypto_config_check_before.h tf_psa_crypto_config_check_user.h tf_psa_crypto_config_check_final.h; do
  cp "$(find "$SRC/tf-psa-crypto" -name "$n" | head -1)" "$GEN"/
done
if [ "${1:-}" = --check ]; then
  diff -r "$GEN" "$OUT" >/dev/null || { echo "lib/mbedtls4_gen is out of date: run tools/gen_mbedtls4.sh" >&2; exit 1; }
  echo "lib/mbedtls4_gen: up to date"
else
  mkdir -p "$OUT"; cp "$GEN"/* "$OUT"/
fi
