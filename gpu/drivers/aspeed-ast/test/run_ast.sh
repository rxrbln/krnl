#!/bin/sh
# Builds and runs the ASan+UBSan host test suite for the ASPEED AST driver
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../../.."
mkdir -p objs/aspeed-ast-test
CXX="${CXX:-g++}"
FLAGS="-std=c++20 -O2 -g -Wall -Wextra -Werror -fno-rtti \
  -Igpu/drivers/aspeed-ast/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. \
  -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"

$CXX $FLAGS \
  gpu/drivers/aspeed-ast/ast_display.cc \
  gpu/drivers/aspeed-ast/ast_2d.cc \
  gpu/drivers/common/mode.cc \
  i2c/core/algo_bit.cc \
  i2c/core/core.cc \
  gpu/drivers/aspeed-ast/test/ast_test.cc \
  -o objs/aspeed-ast-test/ast_test

exec objs/aspeed-ast-test/ast_test "$@"
