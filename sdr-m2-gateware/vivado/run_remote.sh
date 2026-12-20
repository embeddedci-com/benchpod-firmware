#!/bin/sh
# Run a LiteX-generated build on the Vivado build server and fetch the reports (set VIVADO_FETCH_IMAGE=1 for bit/bin too).
#
#   sh vivado/run_remote.sh [variant]        (variant: build/<variant>, default sdr_m2)
#
# Generate first (make gen). One ssh connection in all: the sources go up as a tar stream on stdin,
# the reports come back as a tar stream on stdout. The server rate-limits ssh: never loop on this.
#
# Server: set VIVADO_HOST (user@host) and, if needed, VIVADO_SSH_KEY (path to the ssh key). The server
# needs Vivado 2026.2. If Vivado's IP synthesis does not run natively there, set VIVADO_RUN to a wrapper
# that runs "<command>" in "<dir>" (for example a container); its work folders must be under
# ~/sdr-m2-pincheck.
set -e
: "${VIVADO_HOST:?set VIVADO_HOST=user@host of the Vivado build server}"
VIVADO_RUN=${VIVADO_RUN:-}
SSH_KEY_OPT=${VIVADO_SSH_KEY:+-i $VIVADO_SSH_KEY}
VARIANT=${1:-sdr_m2}
case "$VARIANT" in *[!A-Za-z0-9_-]*) echo "invalid variant" >&2; exit 1;; esac
HERE=$(cd "$(dirname "$0")/.." && pwd)
GW=$HERE/build/$VARIANT/gateware
RDIR=sdr-m2-pincheck/gateware-$VARIANT-$(date +%Y%m%d-%H%M%S)-$$   # the container mounts only ~/sdr-m2-pincheck
OUT=$HERE/build/$VARIANT/reports

[ -f "$GW/sdr_m2.tcl" ] || { echo "no $GW/sdr_m2.tcl: run make gen first"; exit 1; }

# Everything Vivado reads goes into one folder: the generated files plus src/ and the reports
# script. Paths in the Tcl are made relative to it.
STAGE=$(mktemp -d)
trap 'rm -rf "$STAGE"' EXIT
mkdir -p "$STAGE/gw"
cp "$GW"/sdr_m2.tcl "$GW"/sdr_m2.v "$GW"/sdr_m2.xdc "$STAGE/gw/"
cp "$GW"/*.init "$STAGE/gw/" 2>/dev/null || true
cp -R "$HERE/src" "$STAGE/gw/src"
cp "$HERE/vivado/reports.tcl" "$STAGE/gw/"
sed -i.orig "s#$GW/##g; s#$HERE/src/#src/#g" "$STAGE/gw/sdr_m2.tcl" && rm "$STAGE/gw/sdr_m2.tcl.orig"
if grep -n "$HERE" "$STAGE/gw/sdr_m2.tcl"; then echo "absolute local paths left in the Tcl"; exit 1; fi

mkdir -p "$STAGE/result"
COPYFILE_DISABLE=1 tar -C "$STAGE/gw" -cf - . | \
ssh $SSH_KEY_OPT -o BatchMode=yes -o ConnectTimeout=20 -o ServerAliveInterval=60 "$VIVADO_HOST" "
    set -e
    mkdir \$HOME/$RDIR
    cd \$HOME/$RDIR
    tar -xf -
    run_build() {
        if [ -n '$VIVADO_RUN' ]; then
            $VIVADO_RUN \$HOME/$RDIR \"\$@\"
        else
            \"\$@\"
        fi
    }
    run_build \
        vivado -mode batch -nojournal -source sdr_m2.tcl > vivado_build.log 2>&1 || echo BUILD_FAILED >> vivado_build.log
    if [ -f sdr_m2_route.dcp ]; then
        run_build \
            vivado -mode batch -nojournal -source reports.tcl > vivado_reports.log 2>&1 || echo REPORTS_FAILED >> vivado_reports.log
    fi
    ls -la sdr_m2.bit sdr_m2.bin > artefacts.txt 2>&1 || true
    set -- artefacts.txt vivado_build.log
    for f in ${VIVADO_FETCH_IMAGE:+sdr_m2.bit sdr_m2.bin} rpt_* sdr_m2_*.rpt vivado_reports.log; do
        if [ -f \$f ]; then set -- \"\$@\" \"\$f\"; fi
    done
    tar -cf - \"\$@\"
" > "$STAGE/results.tar"
tar -C "$STAGE/result" -xf "$STAGE/results.tar"
if [ -e "$OUT" ]; then mv "$OUT" "$OUT.previous-$$"; fi
mv "$STAGE/result" "$OUT"

tail -5 "$OUT/vivado_build.log"
echo "reports in $OUT"
test -s "$OUT/vivado_reports.log" || exit 1
if grep -Eq 'BUILD_FAILED|REPORTS_FAILED' "$OUT"/vivado_*.log ||
   ! grep -q 'All user specified timing constraints are met' "$OUT/rpt_timing_summary.rpt"; then
    echo "Build, reports or timing failed. Do not program this image." >&2
    exit 1
fi
if [ -n "${VIVADO_FETCH_IMAGE:-}" ]; then
    test -s "$OUT/sdr_m2.bit" && test -s "$OUT/sdr_m2.bin" || exit 1
fi
sh "$HERE/vivado/check_cdc.sh" "$OUT/rpt_cdc.rpt"
