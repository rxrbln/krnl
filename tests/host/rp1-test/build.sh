#!/bin/sh
# build.sh: PCI Express of the BCM2712 and the RP1 against a model -> objs/host/rp1-test/rp1_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/rp1-test
rm -f objs/host/rp1-test/rp1_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=undefined -fsanitize-trap=all \
    -I. -Iinclude tests/host/rp1-test/rp1_test.cc -o objs/host/rp1-test/rp1_test
