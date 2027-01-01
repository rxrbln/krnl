#!/bin/sh
# build.sh: legacy FAT metadata failure propagation -> objs/host/fat-test/fat_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/fat-test
mkdir -p $out
rm -f $out/fat_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -I. -Iinclude -Iuser tests/host/fat-test/fat_test.cc -Wl,--gc-sections -o $out/fat_test
