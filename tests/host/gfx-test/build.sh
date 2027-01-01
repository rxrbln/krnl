#!/bin/sh
# build.sh: tests of krnl/lib/gfx -> objs/host/gfx-test/gfx_test, and its benchmark for a real card -> gfx_bench
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
O=objs/host/gfx-test; mkdir -p "$O"; rm -f "${O:?}"/gfx_*
make -s -j"${J:-4}" -f lib/gfx/tool/tool.mk O="$O/tool" || exit 1
W="-std=c++20 -Wall -Wextra -Werror -fno-exceptions -fno-rtti -Ilib -I$O/tool"
CXX=${CXX:-clang++}
$CXX $W -O2 -g -fsanitize=${SAN:-undefined -fsanitize-trap=undefined} tests/host/gfx-test/gfx_test.cc lib/gfx/*.cc -o "$O"/gfx_test -ldl || exit 1
[ ! -f tests/host/gfx-test/gfx_bench.cc ] || $CXX $W -O2 tests/host/gfx-test/gfx_bench.cc lib/gfx/*.cc -o "$O"/gfx_bench -ldl

# What the tool can not do has to end the build, not give a wrong span
bad() {
	printf '%s\n' "$2" > "$O/bad.glsl"
	if "$O"/tool/glsl2span "$O"/bad.h "$O"/bad.glsl 2> "$O"/bad.log || ! grep -q "$3" "$O"/bad.log; then echo "FAIL tool: $1"; cat "$O"/bad.log; exit 1; fi
}
bad syntax 'vec4 bad(vec4 a) { return a.x; }' 'error'
bad texture 'uniform sampler2D t; vec4 bad(vec4 a) { return texture2D(t, a.xy); }' 'textures'
bad loop 'uniform float u_n; vec4 bad(vec4 a) { for (float i = 0.0; i < u_n; ++i) a *= 0.5; return a; }' 'not supported'
bad name 'vec4 other(vec4 a) { return a; }' 'has no function'
rm -f "$O"/bad.*
