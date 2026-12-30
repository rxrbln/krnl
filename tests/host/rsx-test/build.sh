#!/bin/sh
# Builds the PS3 RSX host test (push ring, wrap jump, 3D+M2MF fences, M2MF copies, 3D solid fills, NV40/RSX 3D pipe,
# register recovery, XDR system memory) -> objs/host/rsx-test/rsx_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../.."
O=objs/host/rsx-test
mkdir -p "$O"
FLAGS="-std=c++20 -O1 -g -Wall -Wextra -Werror -Wno-missing-field-initializers -fno-rtti \
  -fsanitize=undefined,bounds -fsanitize-trap=all -Iinclude -Iuser -Igpu"
SRCS="gpu/core/shader/ir.cc gpu/core/shader/webs.cc gpu/core/pipe.cc gpu/core/util/prim_aa.cc \
  gpu/drivers/nv-common/fp/compile.cc gpu/drivers/nv-common/vp/compile.cc \
  gpu/drivers/nv-common/vp/ra.cc gpu/drivers/nv-common/vp/emit.cc \
  gpu/drivers/sony-rsx/pipe.cc tests/host/rsx-test/rsx_test.cc"
OBJS=""
PIDS=""
for s in $SRCS; do
    obj="$O/$(echo "$s" | tr '/.' '__').o"
    clang++ $FLAGS -c "$s" -o "$obj" &
    PIDS="$PIDS $!"
    OBJS="$OBJS $obj"
done
for p in $PIDS; do
    wait "$p"
done
clang++ $FLAGS $OBJS -o "$O/rsx_test"
