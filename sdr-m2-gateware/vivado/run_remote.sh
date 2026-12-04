#!/bin/sh
# Run a LiteX-generated build on the Vivado build server and fetch the reports (not the bitstream).
#
#   sh vivado/run_remote.sh [variant]        (variant: build/<variant>, default sdr_m2)
#
# Generate first (make gen). One ssh connection in all: the sources go up as a tar stream on stdin,
# the reports come back as a tar stream on stdout. The server rate-limits ssh: never loop on this.
#
# Server: build@10.1.0.139, Vivado 2026.2 in /home/build/Xilinx. Vivado's IP synthesis does not run
# natively on the server's Ubuntu (missing libpixman/libtinfo5), so it runs through the existing
# container wrapper ~/sdr-m2-pincheck/container/run.sh <dir> <command> (image sdr-m2-vivado,
# host networking for the node-locked licence), which mounts ~/sdr-m2-pincheck (read-write) and
# runs <command> in <dir>, so the work folder has to be under ~/sdr-m2-pincheck.
set -e
VARIANT=${1:-sdr_m2}
HERE=$(cd "$(dirname "$0")/.." && pwd)
GW=$HERE/build/$VARIANT/gateware
RDIR=sdr-m2-pincheck/gateware-$VARIANT   # the container mounts only ~/sdr-m2-pincheck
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

mkdir -p "$OUT"
tar -C "$STAGE/gw" -cf - . | \
ssh -i "$HOME/dev/.ssh/jorn-office-ubuntu" -o BatchMode=yes -o ConnectTimeout=20 -o ServerAliveInterval=60 build@10.1.0.139 "
    set -e
    rm -rf \$HOME/$RDIR && mkdir -p \$HOME/$RDIR && cd \$HOME/$RDIR
    tar -xf -
    ~/sdr-m2-pincheck/container/run.sh \$HOME/$RDIR \
        vivado -mode batch -nojournal -source sdr_m2.tcl > vivado_build.log 2>&1 || echo BUILD_FAILED >> vivado_build.log
    if [ -f sdr_m2_route.dcp ]; then
        ~/sdr-m2-pincheck/container/run.sh \$HOME/$RDIR \
            vivado -mode batch -nojournal -source reports.tcl > vivado_reports.log 2>&1 || echo REPORTS_FAILED >> vivado_reports.log
    fi
    ls -la sdr_m2.bit sdr_m2.bin > artefacts.txt 2>&1 || true
    tar -cf - rpt_* sdr_m2_*.rpt vivado_*.log artefacts.txt 2>/dev/null
" | tar -C "$OUT" -xf -

tail -5 "$OUT/vivado_build.log"
echo "reports in $OUT"
