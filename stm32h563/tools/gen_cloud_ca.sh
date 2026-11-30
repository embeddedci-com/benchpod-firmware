#!/usr/bin/env bash
#
# gen_cloud_ca.sh: regenerate src/cloud_ca.c (and its header src/cloud_ca.h), the trust anchors embedded in the
# STM32 firmware for verifying the outbound WSS cloud connection.
#
# The pod trusts elliptic-curve (ECDSA) roots only for its own cloud connection: the cloud server's
# chain is ECDSA end to end, and the handshake (src/cloud_tls_policy.c) refuses RSA certificates
# and offers no RSA signature algorithms, so no RSA root is embedded.
# The PRIMARY trust anchor is ISRG Root X2 (Let's Encrypt, ECDSA P-384). The FALLBACK roots are other
# ECDSA CA families that Cloudflare (which fronts the server) can issue from: Google Trust
# Services (GTS Root R4) and SSL.com (TLS ECC Root CA 2022). The firmware loads them only after the
# primary set refused a chain (a CA switch), so the live x509 chain of each fallback root costs RAM
# only in that case.
#
# Usage:
#   tools/gen_cloud_ca.sh [primary.pem ...] [--fallback fb1.pem ...]
# With no primary files the roots are extracted from a CA bundle (CA_BUNDLE=path, else openssl's
# cert.pem, else /etc/ssl/cert.pem) by subject CN, and each one must match the SHA-256 fingerprint
# pinned below and hold an EC P-256/P-384 key, or the script stops. Files given on the command
# line are held to the EC rule but not to the pins. Writes src/cloud_ca.c and src/cloud_ca.h.
#
# Keep this small: each embedded root costs ~1-2.5 KB of RAM as a live x509_crt once loaded.
set -euo pipefail

cd "$(dirname "$0")/.."
OUT="src/cloud_ca.c"
HDR_OUT="src/cloud_ca.h"

pems=()
fbs=()
mode=primary
for a in "$@"; do
  if [ "$a" = "--fallback" ]; then mode=fallback; continue; fi
  if [ $mode = primary ]; then pems+=("$a"); else fbs+=("$a"); fi
done

# Pinned SHA-256 fingerprints (of the DER) of the roots this script extracts by name.
pin_of() {
  case "$1" in
    "ISRG Root X2") echo "69:72:9B:8E:15:A8:6E:FC:17:7A:57:AF:B7:17:1D:FC:64:AD:D2:8C:2F:CA:8C:F1:50:7E:34:45:3C:CB:14:70" ;;
    "GTS Root R4") echo "34:9D:FA:40:58:C5:E2:63:12:3B:39:8A:E7:95:57:3C:4E:13:13:C8:3F:E6:8F:93:55:6C:D5:E8:03:1B:3C:7D" ;;
    "SSL.com TLS ECC Root CA 2022") echo "C3:2F:FD:9F:46:F9:36:D1:6C:36:73:99:09:59:43:4B:9A:D6:0A:AF:BB:9E:7C:F3:36:54:F1:44:CC:1B:A1:43" ;;
    *) echo "" ;;
  esac
}

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

# Split the bundle into one file per certificate, once.
split_bundle() {
  local bundle="${CA_BUNDLE:-}"
  if [ -z "$bundle" ]; then
    bundle="$(openssl version -d | sed 's/.*"\(.*\)"/\1/')/cert.pem"
    [ -f "$bundle" ] || bundle="/etc/ssl/cert.pem"
  fi
  [ -f "$bundle" ] || { echo "no CA bundle found (set CA_BUNDLE=path)" >&2; exit 1; }
  mkdir -p "$WORK/bundle"
  awk -v dir="$WORK/bundle" '
    /-----BEGIN CERTIFICATE-----/ {n++; f=sprintf("%s/%04d.pem", dir, n); p=1}
    p {print > f}
    /-----END CERTIFICATE-----/ {p=0; close(f)}
  ' "$bundle"
}

# Refuse anything that is not an EC P-256/P-384 certificate: the pod's handshake would not accept
# it, and an RSA root has no business in the built-in trust.
check_ec() {
  local info
  info="$(openssl x509 -in "$1" -noout -text)"
  echo "$info" | grep -q 'Public Key Algorithm: id-ecPublicKey' \
    && echo "$info" | grep -Eq 'ASN1 OID: (prime256v1|secp384r1)' \
    || { echo "$1 is not an EC P-256/P-384 certificate" >&2; exit 1; }
}

# Find a root by subject CN in the split bundle, check pin and key type, print its file name.
bundle_root() {
  local f cn fp out="$WORK/root_$(echo "$1" | tr -c 'A-Za-z0-9' _).pem"
  [ -d "$WORK/bundle" ] || split_bundle
  for f in "$WORK"/bundle/*.pem; do
    cn="$(openssl x509 -in "$f" -noout -subject -nameopt multiline | sed -n 's/^ *commonName *= //p')"
    if [ "$cn" = "$1" ]; then
      fp="$(openssl x509 -in "$f" -noout -fingerprint -sha256 | cut -d= -f2)"
      [ "$fp" = "$(pin_of "$1")" ] || { echo "\"$1\": fingerprint $fp does not match the pin" >&2; exit 1; }
      check_ec "$f"
      cp "$f" "$out"
      echo "$out"
      return
    fi
  done
  echo "could not find \"$1\" in the CA bundle" >&2
  exit 1
}
if [ ${#pems[@]} -eq 0 ]; then
  pems+=("$(bundle_root "ISRG Root X2")")
else
  for f in "${pems[@]}"; do check_ec "$f"; done
fi
if [ ${#fbs[@]} -eq 0 ]; then
  for label in "GTS Root R4" "SSL.com TLS ECC Root CA 2022"; do fbs+=("$(bundle_root "$label")"); done
else
  for f in "${fbs[@]}"; do check_ec "$f"; done
fi

# The header only declares the data, so every file that includes it shares one copy in flash.
cat > "$HDR_OUT" <<'HDR'
#ifndef CLOUD_CA_H
#define CLOUD_CA_H

/* Trust anchors for the outbound WSS cloud client (www.embeddedci.com).
 *
 * Elliptic-curve roots only: the pod's cloud handshake refuses RSA certificates (see
 * cloud_tls_policy.h), so no RSA root is embedded.
 *
 * PRIMARY (cloud_ca_pem): the server cert chains  embeddedci.com  ->  Let's Encrypt
 * intermediate  ->  ISRG Root X2 (ECDSA P-384).
 *
 * FALLBACK (cloud_ca_fallback_pem): Cloudflare, which fronts the server, issues from more than
 * one CA family. If the primary root refuses the server's chain (flag "not trusted"), the client
 * rebuilds its TLS config from primary + fallback and retries, so a CA switch does not strand
 * the fleet. The fallback roots are loaded only then, because each costs RAM as a live x509
 * chain. Contents: GTS Root R4 (Google Trust Services) and SSL.com TLS ECC Root CA 2022.
 *
 * The data is in cloud_ca.c (one copy in flash), generated by tools/gen_cloud_ca.sh from a
 * CA bundle: do not hand-edit either file.
 * Passed to altcp_tls_create_config_client(); the length MUST include the
 * trailing NUL (mbedTLS PEM parsing requires it). Used only when cfg.verify=1.
 */
extern const unsigned char cloud_ca_pem[];
extern const unsigned char cloud_ca_fallback_pem[];

/* Lengths include the terminating NUL (required by mbedtls_x509_crt_parse for PEM). */
extern const unsigned int cloud_ca_pem_len;
extern const unsigned int cloud_ca_fallback_pem_len;

#endif /* CLOUD_CA_H */
HDR

{
  cat <<'PRE'
/* Trust anchors for the outbound WSS cloud client: the data behind cloud_ca.h.
 *
 * Generated by tools/gen_cloud_ca.sh from a CA bundle: do not hand-edit.
 */
#include "cloud_ca.h"

const unsigned char cloud_ca_pem[] =
PRE
  for f in "${pems[@]}"; do
    # Emit only the PEM block(s), each source line as a quoted C string with \n.
    awk '/-----BEGIN CERTIFICATE-----/{p=1} p{print} /-----END CERTIFICATE-----/{p=0}' "$f" \
      | sed 's/\r$//' | sed 's/.*/"&\\n"/'
  done
  echo ";"
  echo
  echo "/* Fallback roots: loaded only after the primary roots refused a chain (see cloud_ca.h). */"
  echo "const unsigned char cloud_ca_fallback_pem[] ="
  for f in "${fbs[@]}"; do
    awk '/-----BEGIN CERTIFICATE-----/{p=1} p{print} /-----END CERTIFICATE-----/{p=0}' "$f" \
      | sed 's/\r$//' | sed 's/.*/"&\\n"/'
  done
  echo ";"
  cat <<'FTR'

/* Lengths include the terminating NUL (required by mbedtls_x509_crt_parse for PEM). */
const unsigned int cloud_ca_pem_len = sizeof(cloud_ca_pem);
const unsigned int cloud_ca_fallback_pem_len = sizeof(cloud_ca_fallback_pem);
FTR
} > "$OUT"

echo "wrote $OUT (${#pems[@]} primary + ${#fbs[@]} fallback file(s), $(grep -c 'BEGIN CERTIFICATE' "$OUT") cert(s))" >&2
