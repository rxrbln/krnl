#!/bin/sh
# build.sh [source root]: intel-xe host test against the mock mmio.h and the DG1 simulator -> objs/host/xe-test/<name>
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
. scripts/host-rivr.sh
R=${1:-.}; N=xe_test; [ "$R" = . ] || N=xe_test_$(basename "$R")
O=objs/host/xe-test/$N.o; mkdir -p $O; rm -f objs/host/xe-test/$N $O/*
G=$R/gpu/drivers; F="-std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all -Itests/host/xe-test/mock -I$R/include -I$R/user -I$R/gpu -I. -isystem rivr -isystem rivr/comp"
# Linux's C10/C20 HDMI PLL computation as the cx0.cc reference, only with a Linux tree; -fwrapv as the kernel's
# -fno-strict-overflow
LX=${LINUX:-/home/ai/src/linux}
if [ -f $LX/drivers/gpu/drm/i915/display/intel_snps_hdmi_pll.c ]; then
    sh tests/host/xe-test/cx0_extract.sh $LX $O/cx0_linux.inc || exit 1
    clang -std=gnu11 -O1 -g -Wall -fwrapv -I$O -c tests/host/xe-test/cx0_ref.c -o $O/cx0_ref.o || exit 1
    F="$F -DXE_CX0_REF"
else
    echo "build.sh: no Linux tree at $LX, the cx0 reference comparison is skipped"
fi
for f in tests/host/xe-test/xe_test.cc tests/host/xe-test/sim.cc tests/host/xe-test/sim_disp14.cc tests/host/xe-test/host_usr.cc $G/intel-xe/*.cc $G/intel-xe/eu/*.cc $G/intel-common/*.cc \
    $R/gpu/core/shader/ir.cc $R/gpu/core/shader/doubles.cc $R/gpu/core/shader/interp.cc $R/gpu/core/shader/jit.cc $R/gpu/core/shader/fragtest.cc $G/common/mode.cc $R/gpu/core/pipe.cc $R/gpu/core/util/sw_pipe.cc $R/gpu/core/util/sw_pipe_*.cc gpu/core/util/sw_tess.cc $R/gpu/core/util/sw_tex.cc $R/gpu/core/util/sw_compute.cc $R/gpu/core/util/prim_aa.cc $R/gpu/core/util/sw_2d.cc $R/gpu/core/util/sw_2d_jit.cc; do
    [ $f = $G/intel-common/render_rect.cc ] && continue # part of xe_test.cc
    echo $f
done | xargs -P"${JOBS:-4}" -I{} sh -c 'clang++ '"$F"' -c {} -o '$O'/$(echo {} | tr /. __).o' || exit 1
# Mesa's surface layouts, from a build of 21.3
[ -f objs/mesa-brw/libbrwcheck.a ] || sh tests/host/eu-test/mesa/build.sh || exit 1
[ -f objs/mesa-dec/libmesadec.a ] || sh tests/host/xe-dec/build-lib.sh || exit 1
M=${MESA:-/home/ai/src/mesa-remeber/mesa}; B=${MESA_BUILD:-$M/objs/build-i965-x86-64}/src
clang -std=gnu11 -O1 -g -w -DHAVE_PTHREAD -DHAVE_ENDIAN_H -D_GNU_SOURCE -I$M/include -I$M/src -I$M/src/intel -I$M/src/gallium/include -I$B -I$B/intel -c tests/host/xe-test/isl_ref.c -o $O/isl_ref.o || exit 1
ISL="-Wl,--start-group $B/intel/isl/*.a $B/intel/dev/libintel_dev.a $B/util/libmesa_util.a -Wl,--end-group"
clang++ -no-pie -fsanitize=undefined,bounds -fsanitize-trap=all $O/*.o objs/mesa-dec/libmesadec.a objs/mesa-brw/libbrwcheck.a $ISL rivr/build/librivr.a -lexpat -lz -lpthread -lm -o objs/host/xe-test/$N
