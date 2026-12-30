#!/bin/sh
# Builds and runs the ASan+UBSan host test suite for the SPICE QXL driver
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../../.."
mkdir -p objs/qemu-qxl-test
CXX="${CXX:-g++}"
FLAGS="-std=c++20 -O2 -g -Wall -Wextra -Werror -fno-rtti \
  -Igpu/drivers/qemu-qxl/test/shadow -Iinclude -Iuser -Igpu -I. \
  -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"

$CXX $FLAGS \
  gpu/drivers/qemu-qxl/qxl_display.cc \
  gpu/drivers/qemu-qxl/qxl_2d.cc \
  gpu/drivers/qemu-qxl/test/qxl_test.cc \
  -o objs/qemu-qxl-test/qxl_test

exec objs/qemu-qxl-test/qxl_test "$@"
