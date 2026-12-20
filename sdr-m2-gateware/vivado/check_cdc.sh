#!/bin/sh
# Vivado report_cdc -details. Require the summary and all corresponding
# detail rows so an empty or truncated report cannot pass as zero critical.
set -eu
awk '
    $1 == "CDC" && $2 == "Report" { header = 1 }
    $1 ~ /^CDC-[0-9]+$/ && $3 ~ /^[0-9]+$/ { expected[$1] += $3 }
    $1 ~ /^[0-9]+$/ && $2 ~ /^CDC-[0-9]+$/ { observed[$2]++; rows++ }
    $2 == "Critical" || $3 == "Critical" { critical = 1 }
    END {
        if (!header || !rows || critical) exit 1
        for (id in expected) if (observed[id] != expected[id]) exit 1
        for (id in observed) if (observed[id] != expected[id]) exit 1
    }
' "$1" || {
    echo "Critical crossings or invalid CDC report: $1" >&2
    exit 1
}
