#!/bin/sh
# Builds and runs the host test of the card model's draw paths (model_test.cc): run_model.sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/r600-model-test
mkdir -p $out
flags="-std=c++20 -O1 -g -Wall -Wextra -fno-rtti -Iinclude -Iuser -Igpu -I. -isystem rivr -isystem rivr/comp -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
src=gpu/drivers/amd-r600/test/model_test.cc
mk=$out/Makefile
printf '%s/model_test: %s %s\n\t%s %s -MD -MP %s -o $@\n-include %s/*.d\n' "$out" "$src" "$mk" "${CXX:-g++}" "$flags" "$src" "$out" > $mk.new
# rebuilt when the compiler or flags change; without its .d the header dependencies are unknown
cmp -s $mk.new $mk && rm $mk.new || mv $mk.new $mk
[ -f $out/model_test ] && [ ! -f $out/model_test.d ] && rm -f $out/model_test
nice -n 10 make -s -f $mk $out/model_test || exit 1
exec $out/model_test "$@"
