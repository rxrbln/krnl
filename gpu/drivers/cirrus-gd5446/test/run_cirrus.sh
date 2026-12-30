#!/bin/sh
# Builds and runs the ASan+UBSan host test suite for the Cirrus CL-GD5446 / 543x driver
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../../.."
mkdir -p objs/cirrus-gd5446-test
CXX="${CXX:-g++}"
FLAGS="-std=c++20 -O2 -g -Wall -Wextra -Werror -fno-rtti \
  -Iinclude -Iuser -Igpu -I. \
  -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"

$CXX $FLAGS \
  gpu/drivers/cirrus-gd5446/cirrus_display.cc \
  gpu/drivers/cirrus-gd5446/cirrus_2d.cc \
  gpu/drivers/common/mode.cc \
  gpu/drivers/cirrus-gd5446/test/cirrus_test.cc \
  -o objs/cirrus-gd5446-test/cirrus_test

exec objs/cirrus-gd5446-test/cirrus_test "$@"
