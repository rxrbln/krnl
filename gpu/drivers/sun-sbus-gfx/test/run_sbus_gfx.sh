#!/bin/sh
# Builds and runs the ASan+UBSan host test of the Sun SBus cg6 & TCX drivers
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../../.."
mkdir -p objs/sbus-gfx-test
${CXX:-g++} -std=c++20 -O2 -g -Wall -Wextra -Werror -fno-rtti \
    -Igpu/drivers/sun-sbus-gfx/test/shadow -Iinclude -Iuser -Igpu -I. \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer \
    gpu/drivers/sun-sbus-gfx/test/sbus_gfx_test.cc \
    -o objs/sbus-gfx-test/sbus_gfx_test
exec objs/sbus-gfx-test/sbus_gfx_test "$@"
