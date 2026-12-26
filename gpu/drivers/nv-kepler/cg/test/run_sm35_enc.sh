#!/bin/sh
# Builds and runs the host test of the SM35 re-encoder against envydis: run_sm35_enc.sh [-e envydis] [-d dir] [-v]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../../.." || exit 1
. scripts/host-objs.sh
O=objs/sm35
mkdir -p $O tmp/sm35
flags="-std=c++20 -O1 -g -Wall -Wextra -Werror -Iinclude -Iuser -Igpu -fsanitize=undefined,bounds -fsanitize-trap=all -MD"
objs=""
for f in gpu/drivers/nv-kepler/cg/sm35.cc gpu/drivers/nv-kepler/cg/test/sm35_enc_test.cc; do
    host_obj "$f" ${CXX:-clang++} $flags
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-clang++} -fsanitize=undefined,bounds -fsanitize-trap=all $objs -o $O/sm35_enc_test || exit 1
exec $O/sm35_enc_test "$@"
