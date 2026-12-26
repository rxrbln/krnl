#!/bin/sh
# build.sh: cadence-gem against a model of the controller -> objs/host/gem-test/gem_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/gem-test
rm -f objs/host/gem-test/gem_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -DKRNL_HOST_MMIO -fsanitize=undefined -fsanitize-trap=all \
    -I. -Iinclude -Inet -Iuser tests/host/gem-test/gem_test.cc -o objs/host/gem-test/gem_test
