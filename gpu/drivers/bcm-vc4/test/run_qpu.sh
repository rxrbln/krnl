#!/bin/sh
# Builds and runs the host test of the VideoCore IV QPU encoder: run_qpu.sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
out=objs/bcm-vc4-qpu
mkdir -p $out/tmp || exit 1
export TMPDIR=$PWD/$out/tmp
. gpu/drivers/bcm-vc4/test/mesa_qpu.sh
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -Iinclude -Iuser -Igpu $mesa_flags gpu/drivers/bcm-vc4/qpu.cc gpu/drivers/bcm-vc4/test/qpu_test.cc $mesa_objs -o $out/qpu_test || exit 1
exec $out/qpu_test "$@"
