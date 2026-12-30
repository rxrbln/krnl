#!/bin/sh
# Build and run the host unit test suite for Intel Gen4 / Gen4.5 / Gen5 (Ironlake) i965 driver
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu

ROOT="$(cd "$(dirname "$0")/../../../.." && pwd)"
cd "$ROOT"

OUT_DIR="objs/i965-test"
mkdir -p "$OUT_DIR"

CXX="${CXX:-g++}"
FLAGS="-std=c++20 -O2 -g -Wall -Wextra -Werror -fno-rtti -ffp-contract=off \
       -fsanitize=address,undefined -fno-sanitize-recover=undefined \
       -Iinclude -Iuser -Igpu -Ii2c"

SRCS="
gpu/drivers/intel-i965/driver.cc
gpu/drivers/intel-i965/i965_display.cc
gpu/drivers/intel-i965/i965_2d.cc
gpu/drivers/intel-i965/i965_eu.cc
gpu/drivers/intel-i965/i965_3d.cc
gpu/core/shader/ir.cc
gpu/core/pipe.cc
gpu/drivers/common/mode.cc
i2c/core/algo_bit.cc
i2c/core/core.cc
gpu/drivers/intel-i965/test/i965_test.cc
"

OBJS=""
for src in $SRCS; do
    obj="$OUT_DIR/$(echo "$src" | tr '/' '_').o"
    "$CXX" $FLAGS -c "$src" -o "$obj"
    OBJS="$OBJS $obj"
done

"$CXX" -fsanitize=address,undefined -fno-sanitize-recover=undefined $OBJS -o "$OUT_DIR/i965_test"
exec "$OUT_DIR/i965_test" "$@"
