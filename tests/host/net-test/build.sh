#!/bin/sh
# build.sh: NIC/TCP and fragment-accounting checks -> objs/host/net-test/net_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/net-test
mkdir -p $out
rm -f $out/net_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -I. -Iinclude -Iuser -Inet tests/host/net-test/net_test.cc -Wl,--gc-sections -o $out/net_test
