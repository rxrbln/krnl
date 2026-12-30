#!/bin/sh
# build.sh: Shared LZ4 codec + zram-srv SlabPool/ZramStore host test -> objs/host/zram-test/zram_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/zram-test
rm -f objs/host/zram-test/zram_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=undefined -fsanitize-trap=all \
    -Iinclude -Iuser -Iblk/zram-srv \
    tests/host/zram-test/zram_test.cc -o objs/host/zram-test/zram_test
