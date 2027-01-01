#!/bin/sh
# build.sh: tests of krnl/lib/gfx -> objs/host/gfx-test/gfx_test, and its benchmark for a real card -> gfx_bench
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
O=objs/host/gfx-test; mkdir -p "$O"; rm -f "${O:?}"/gfx_*
W="-std=c++20 -Wall -Wextra -Werror -fno-exceptions -fno-rtti -Ilib"
CXX=${CXX:-clang++}
$CXX $W -O2 -g -fsanitize=${SAN:-undefined -fsanitize-trap=undefined} tests/host/gfx-test/gfx_test.cc lib/gfx/blur.cc lib/gfx/gl.cc -o "$O"/gfx_test -ldl || exit 1
[ ! -f tests/host/gfx-test/gfx_bench.cc ] || $CXX $W -O2 tests/host/gfx-test/gfx_bench.cc lib/gfx/blur.cc lib/gfx/gl.cc -o "$O"/gfx_bench -ldl
