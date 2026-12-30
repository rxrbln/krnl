#!/bin/sh
# Builds and runs the host unit test for AMD Evergreen / Juniper compute shaders and DISPATCH_DIRECT.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
. scripts/host-objs.sh
O=objs/juniper-compute-test
mkdir -p $O
flags="-std=c++20 -O1 -g -Wall -Wextra -Werror -fno-rtti -Iinclude -Iuser -Igpu -I. -fsanitize=undefined,bounds -fsanitize-trap=all -fno-omit-frame-pointer -MD"
objs=""
for f in gpu/core/shader/ir.cc gpu/drivers/amd-juniper/test/compute_test.cc; do
    host_obj "$f" ${CXX:-clang++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-clang++} -fsanitize=undefined,bounds -fsanitize-trap=all $objs -o $O/compute_test || exit 1
exec $O/compute_test "$@"
