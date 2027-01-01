#!/bin/bash
# known.sh: the planes of 300 random pictures have the checksum that they had when random.sh compared them with dav1d
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Usage: known.sh <directory with av1_gen and av1_cmp>
WANT="261 of 300 30b092def193cf04"
dir=$(mktemp -d "$1/known-XXXXXX") || exit 1
trap 'rm -rf "$dir"' EXIT
for s in {1..300}; do "$1/av1_gen" "$s" "$dir/$s.obu" || exit 1; done
got=$(timeout 300 "$1/av1_cmp" -sum "$dir"/{1..300}.obu)
[ "$got" = "$WANT" ] && { echo "OK $got"; exit 0; }
echo "FAIL checksum: $got, not $WANT"
exit 1
