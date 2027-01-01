#!/bin/sh
# build.sh: devmgr metadata and driver path validation -> objs/host/devmgr-test/devmgr_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/devmgr-test
mkdir -p $out
rm -f $out/devmgr_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -I. -Iinclude -Iuser tests/host/devmgr-test/devmgr_test.cc -Wl,--gc-sections -o $out/devmgr_test
