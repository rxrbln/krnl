#!/bin/bash
# random.sh: decodes random pictures of av1_gen and compares them with dav1d
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Usage: random.sh <directory with av1_gen and av1_cmp> first-seed last-seed [jobs]
# Invalid pictures whose transforms leave the range of section 7.13.2 can differ (about 1 of 300)
set -u
ulimit -c 0
one() {
    local bin=$1 s=$2 b result
    b=$bin/random-$$-$s
    timeout 60 "$bin/av1_gen" "$s" "$b.obu" || { echo "FAIL seed $s: generator"; return; }
    # What lies behind the last symbol of a tile is random too, which the strict mode refuses
    timeout 60 dav1d -q --strict 0 --threads 1 -i "$b.obu" -o "$b.yuv" 2> /dev/null
    if [ ! -s "$b.yuv" ]; then
        # Damaged for both, such as a coefficient of more than 20 bits or a segment that does not exist
        timeout 60 "$bin/av1_cmp" "$b.obu" > /dev/null && echo "FAIL seed $s: only dav1d refuses it" || echo "REFUSED seed $s"
    else
        result=$(timeout 60 "$bin/av1_cmp" "$b.obu" "$b.yuv")
        echo "${result/"$b.obu"/seed $s}"
    fi
    rm -f "$b.obu" "$b.yuv"
}
export -f one
seq "$2" "$3" | xargs -P "${4:-4}" -I{} bash -c 'one "$0" {}' "$1"
