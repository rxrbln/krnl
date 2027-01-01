#!/bin/sh
# build.sh: CPU topology and IOAPIC destination checks -> objs/host/topology-test/topology_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/topology-test
mkdir -p $out
rm -f $out/topology_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -I. -Iinclude -Iuser tests/host/topology-test/topology_test.cc -Wl,--gc-sections -o $out/topology_test
