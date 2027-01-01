#!/bin/sh
# build.sh: IoRing counters, submission space, and CQE correlation -> objs/host/ring-test/ring_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/ring-test
mkdir -p $out
rm -f $out/ring_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -I. -Iinclude -Iuser tests/host/ring-test/ring_test.cc -Wl,--gc-sections -o $out/ring_test
