#!/bin/sh
# Builds and runs the host test of the tessellator; with Mesa's sources (MESA, ~/src/mesa) also against its tessellator
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
O=objs/tess-test
M=${MESA:-$HOME/src/mesa}
CXX=${CXX:-g++}
mkdir -p $O
ref=
if [ -f "$M/src/gallium/auxiliary/tessellator/tessellator.cpp" ]; then
    # only the Microsoft class: p_tessellator.cpp needs Mesa's generated headers
    printf '#define unreachable(x) __builtin_unreachable()\n#define UNREACHABLE(x) __builtin_unreachable()\n' > $O/ref.h
    $CXX -O1 -w -include $O/ref.h -I"$M/src" -I"$M/include" -I"$M/src/gallium/include" -I"$M/src/gallium/auxiliary/tessellator" \
        -c "$M/src/gallium/auxiliary/tessellator/tessellator.cpp" -o $O/ref.o || exit 1
    ref="-DMESA_REF -I$M/src/gallium/auxiliary/tessellator $O/ref.o"
fi
$CXX -std=c++20 -O1 -g -Wall -Wextra -Iinclude -Iuser -Igpu -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    gpu/core/util/test/tess_test.cc gpu/core/util/sw_tess.cc gpu/core/shader/ir.cc $ref -o $O/test || exit 1
exec $O/test
