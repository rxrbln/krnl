#!/bin/sh
# Exercise draw specialization against the shared shader JIT.
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../.."
. scripts/host-rivr.sh
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
"${CXX:-c++}" -std=c++20 -O1 -Wall -Wextra -Werror -fsanitize=bounds,shift,signed-integer-overflow \
    -fsanitize-undefined-trap-on-error -Iinclude -Iuser -Igpu -isystem rivr -isystem rivr/comp \
    tests/host/shader-test/specialize_test.cc tests/host/shader-test/host_usr.cc \
    gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc \
    -no-pie rivr/build/librivr.a -lpthread -o "$out/test"
"$out/test"
