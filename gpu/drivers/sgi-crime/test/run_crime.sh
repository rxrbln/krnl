#!/bin/sh
# Builds and runs the host test of the CRIME driver
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
. scripts/host-objs.sh
out=objs/crime-test
mkdir -p $out
flags="-std=c++20 -O2 -g -Wall -Wextra -fno-rtti -Igpu/drivers/sgi-crime/test/shadow -Iinclude -Iuser -Igpu -Ii2c -I. -isystem rivr -isystem rivr/comp -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
objs=""
for f in gpu/drivers/common/mode.cc i2c/core/algo_bit.cc i2c/core/core.cc gpu/drivers/sgi-crime/test/crime_test.cc; do
    host_obj "$f" ${CXX:-g++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} -fsanitize=address,undefined $objs -o $out/crime_test || exit 1
exec $out/crime_test "$@"
