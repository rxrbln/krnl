#!/bin/sh
# Builds and runs the ASan+UBSan host test of the ATI Mach32 driver
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../../.."
mkdir -p objs/mach32-test
${CXX:-g++} -std=c++20 -O2 -g -Wall -Wextra -Werror -fno-rtti \
    -Iinclude -Iuser -Igpu -Ii2c -I. \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer \
    gpu/drivers/common/mode.cc gpu/drivers/ati-mach32/test/mach32_test.cc \
    -o objs/mach32-test/mach32_test
exec objs/mach32-test/mach32_test "$@"
