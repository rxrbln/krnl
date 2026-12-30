#!/bin/sh
# Builds and runs the ASan+UBSan host test of the XGI Volari driver
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../../.."
mkdir -p objs/volari-test
${CXX:-g++} -std=c++20 -O2 -g -Wall -Wextra -Werror -fno-rtti \
    -Igpu/drivers/xgi-volari/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer \
    gpu/core/pipe.cc gpu/drivers/common/tnl.cc \
    gpu/drivers/common/mode.cc gpu/drivers/sis-common/sis.cc \
    i2c/core/algo_bit.cc i2c/core/core.cc \
    gpu/drivers/xgi-volari/test/volari_test.cc \
    -o objs/volari-test/volari_test
exec objs/volari-test/volari_test "$@"
