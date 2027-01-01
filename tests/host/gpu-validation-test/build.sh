#!/bin/sh
# build.sh: GPU mip, import-right, and residency checks -> objs/host/gpu-validation-test/gpu_validation_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/gpu-validation-test
mkdir -p $out
rm -f $out/gpu_validation_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=undefined -fsanitize-trap=all \
    -ffunction-sections -fdata-sections -I. -Iinclude -Iuser -Igpu -Ii2c \
    tests/host/gpu-validation-test/gpu_validation_test.cc -Wl,--gc-sections -o $out/gpu_validation_test
