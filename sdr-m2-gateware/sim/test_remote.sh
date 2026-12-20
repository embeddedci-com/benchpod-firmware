#!/bin/sh
# Exercise the remote command, archive and timing gate without SSH or Vivado.
set -eu
root=$(mktemp -d)
trap 'rm -rf "$root"' EXIT
export HOME=$root PATH="$root:$PATH" VIVADO_HOST=mock VIVADO_FETCH_IMAGE=1
mkdir -p "$root/sdr-m2-pincheck" "$root/project/vivado" "$root/project/src"
cp vivado/*.sh vivado/reports.tcl "$root/project/vivado/"
cd "$root/project"
gw=build/sdr_m2/gateware
mkdir -p "$gw"
touch "$gw/sdr_m2.tcl" "$gw/sdr_m2.v" "$gw/sdr_m2.xdc"
cat > "$root/ssh" <<'MOCK'
#!/bin/sh
for last do :; done
exec sh -c "$last"
MOCK
cat > "$root/vivado" <<'MOCK'
#!/bin/sh
echo "mock Vivado"
case "$*" in
    *reports.tcl) echo "$TIMING" > rpt_timing_summary.rpt ;;
    *) touch sdr_m2_route.dcp
       echo bit > sdr_m2.bit
       echo bin > sdr_m2.bin ;;
esac
MOCK
chmod +x "$root/ssh" "$root/vivado"
export TIMING="All user specified timing constraints are met."
sh vivado/run_remote.sh
test -s build/sdr_m2/reports/sdr_m2.bit
export TIMING="Timing constraints are not met."
if sh vivado/run_remote.sh; then
    echo "accepted a timing failure" >&2
    exit 1
fi
grep -q 'not met' build/sdr_m2/reports/rpt_timing_summary.rpt
echo "PASS remote report gate"
