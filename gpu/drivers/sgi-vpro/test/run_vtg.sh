#!/bin/sh
# Builds and runs the VPro VTG host test against the Linux odyssey_vtg.c: run_vtg.sh [path of the Linux odyssey dir]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
. scripts/host-objs.sh
src=${1:-$HOME/src/mesa-remeber/linux/drivers/gpu/drm/odyssey}
out=tmp/vtg
mkdir -p $out
san="-fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer"
host_obj "$src/odyssey_vtg.c" ${CC:-gcc} -std=gnu11 -O2 -Wall -DODSY_VTG_HOST $san -I"$src"
objs=$host_o
flags="-std=c++20 -O2 -Wall -Wextra -Werror $san -Igpu -Iinclude -Iuser -I."
for f in gpu/drivers/sgi-vpro/vpro_vtg.cc gpu/drivers/common/mode.cc gpu/drivers/sgi-vpro/test/vtg_test.cc; do
    extra=""
    case "$f" in *vtg_test.cc) extra="-DODSY_VTG_HOST -I$src" ;; esac
    host_obj "$f" ${CXX:-g++} $flags $extra
    objs="$objs $host_o"
done
host_wait || exit 1
${CXX:-g++} $san $objs -o $out/vtg_test || exit 1
exec $out/vtg_test
