#!/bin/sh
# Tests radplay on the host: the register writes of tunes with all effects, and damaged files
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# The sums in expected.txt are of streams that were the same as those of Reality's own player. --update writes new ones.
set -e
cd "$(dirname "$0")/../../.."
here=tests/host/radplay
out=${OUT:-objs/radplay}
rivr=${RIVR:-rivr/build/rivr}
mkdir -p "$out"
c++ -std=c++20 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined $here/make_tune.cc -o "$out/make_tune"
c++ -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude -Iuser -Isnd $here/render.cc snd/snd-srv/opl3.cc -o "$out/render"
"$rivr" -O2 user/rivr/radplay.rv -o "$out/radplay"

"$out/make_tune" check > "$out/check.rad"
{
    echo "check $("$out/radplay" -d "$out/check.rad" | sha256sum | cut -c1-32)"
    for seed in $(seq 1 40); do
        "$out/make_tune" random "$seed" > "$out/random.rad"
        echo "random $seed $("$out/radplay" -d -t 20 "$out/random.rad" | sha256sum | cut -c1-32)"
    done
} > "$out/sums.txt"
if [ "$1" = --update ]; then cp "$out/sums.txt" $here/expected.txt; fi
diff $here/expected.txt "$out/sums.txt" || { echo "FAIL: register writes"; exit 1; }

played=0
for seed in $(seq 1 200); do
    "$out/make_tune" damaged "$seed" > "$out/damaged.rad"
    rc=0
    timeout 10 "$out/radplay" -d -t 20 "$out/damaged.rad" > /dev/null 2> "$out/error.txt" || rc=$?
    case $rc in
    0) played=$((played + 1)) ;;
    1) [ -s "$out/error.txt" ] || { echo "FAIL: damaged $seed: no message"; exit 1; } ;;
    *) echo "FAIL: damaged $seed: exit status $rc"; exit 1 ;;
    esac
done
"$out/radplay" -d "$out/check.rad" | "$out/render" 50 "$out/check.wav"
echo "radplay: $(wc -l < $here/expected.txt) tunes and 200 damaged files, of which $played play: PASS"
