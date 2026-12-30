#!/bin/sh
# Builds and runs the ASan+UBSan host test of the S3 Trio64 / Vision driver
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../../.."
mkdir -p objs/trio64-test
${CXX:-g++} -std=c++20 -O2 -g -Wall -Wextra -Werror -fno-rtti \
    -Igpu/drivers/s3-trio64/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer \
    gpu/drivers/common/mode.cc gpu/drivers/s3-trio64/test/trio64_test.cc \
    -o objs/trio64-test/trio64_test
exec objs/trio64-test/trio64_test "$@"
