#!/bin/sh
# build.sh: COMMIT, CLOSE and stateids of the NFS client -> objs/host/nfs-test/nfs_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/nfs-test
mkdir -p $out
rm -f $out/nfs_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -I. -Iinclude -Iuser tests/host/nfs-test/nfs_test.cc -Wl,--gc-sections -o $out/nfs_test
