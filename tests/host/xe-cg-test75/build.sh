#!/bin/sh
# Builds the shader compiler host test for Gfx6-11 (60, 70, 75, 80, 90, 110), `xe-cg-test` has that of Gfx12 (needs objs/mesa-brw from tests/host/eu-test/mesa/build.sh)
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
OUT=${OUT:-$ROOT/objs/host/$(basename "$HERE")}
SRC=${SRC:-$ROOT}
[ -f "$ROOT/objs/mesa-brw/libbrwcheck.a" ] || sh "$ROOT/tests/host/eu-test/mesa/build.sh"
(cd "$SRC" && . scripts/host-rivr.sh) || exit 1
RV="-isystem $SRC/rivr -isystem $SRC/rivr/comp"; RL="$SRC/rivr/build/librivr.a -no-pie"
mkdir -p "$OUT"; rm -f "$OUT/cg_test" "$OUT/opt_test" "$OUT/cs_test"
D=$SRC/gpu/drivers/intel-xe/eu
S=$SRC/gpu/core/shader
SCR=$(grep -q "kBtScratch *=" "$D/cg.h" && echo -DSCRATCH_SURFACE) || true
T75="$D/tess75.cc -DNO_FP64"
[ -f "$D/fp64.cc" ] && T75="$D/tess75.cc $D/fp64.cc" || true
M=${MESA27:-$HOME/src/mesa}
B=$ROOT/objs/mesa27 # elk built from Mesa 27
[ -f "$B/nir_stub.o" ] || sh "$ROOT/tests/host/eu-isa/build-mesa27.sh"
MI="-I$M/src/intel/compiler/elk -I$M/src/intel -I$B/src/intel -I$M/src -I$B/src -I$M/include"
MD="-D_GNU_SOURCE -I/usr/include/libdrm $(grep -oE 'DHAVE_(_BUILTIN|FUNC|PTHREAD|ENDIAN|STRUCT|UINT128)[A-Za-z_0-9]*' "$B/build.ninja" | sort -u | sed 's/^/-/')"
L="-Wl,--start-group $B/src/util/libmesa_util.a $B/src/util/libmesa_util_simd.a $B/src/util/blake3/libblake3.a $B/src/c11/impl/libmesa_util_c11.a $B/src/util/libxmlconfig.a -Wl,--end-group -lz -lzstd -ldrm -lexpat -lpthread -lm"
[ -f "$OUT/libelkcheck.so" ] && [ "$OUT/libelkcheck.so" -nt "$HERE/elkcheck.cc" ] || clang++ -std=c++20 -ffp-contract=off -O1 -g -w -fPIC -shared -fvisibility=hidden -Wl,--exclude-libs,ALL -Wl,-Bsymbolic $MI $MD "$HERE/elkcheck.cc" "$B/nir_stub.o" \
  "$B/src/intel/compiler/elk/libintel_compiler_elk.a" "$B/src/intel/dev/libintel_dev.a" $L -o "$OUT/libelkcheck.so"
clang++ -std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Wno-missing-field-initializers -fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all \
  -I"$SRC/include" -I"$SRC/user" -I"$SRC/gpu" -I"$HERE" -I"$ROOT/tests/host/eu-test" \
  $SCR "$HERE/cg_test.cc" "$D/gen.cc" "$D/encode.cc" "$D/flow.cc" "$D/msg.cc" "$D/swsb.cc" "$D/isel.cc" "$D/stage.cc" "$D/geom.cc" "$D/geom60.cc" "$D/tess.cc" $T75 "$D/compute.cc" "$D/compute60.cc" "$D/ra.cc" "$D/spill.cc" "$D/legalize.cc" "$D/opt.cc" "$D/sched.cc" "$D/cg.cc" \
  $RV "$S/ir.cc" "$S/doubles.cc" "$S/interp.cc" "$S/jit.cc" "$S"/spirv.cc "$SRC/gpu/core/pipe.cc" "$ROOT/tests/host/xe-test/host_usr.cc" "$ROOT/objs/mesa-brw/libbrwcheck.a" "$OUT/libelkcheck.so" -Wl,-rpath,"$OUT" $RL -lpthread -lm \
  -o "$OUT/cg_test"
echo "built $OUT/cg_test"
clang++ -std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Wno-missing-field-initializers -fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all \
  -I"$SRC/include" -I"$SRC/user" -I"$SRC/gpu" -I"$HERE" \
  "$HERE/opt_test.cc" "$D/gen.cc" "$D/encode.cc" "$D/flow.cc" "$D/msg.cc" "$D/swsb.cc" "$D/ra.cc" "$D/spill.cc" "$D/opt.cc" "$D/sched.cc" \
  "$ROOT/tests/host/xe-test/host_usr.cc" -lpthread -lm -o "$OUT/opt_test"
echo "built $OUT/opt_test"
U=$SRC/gpu/core
clang++ -std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Wno-missing-field-initializers -fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all \
  -I"$SRC/include" -I"$SRC/user" -I"$SRC/gpu" -I"$HERE" -I"$ROOT/tests/host/eu-test" -I"$ROOT/tests/host/xe-test/mock" \
  $SCR "$HERE/cs_test.cc" "$HERE/layout75.cc" "$D/gen.cc" "$D/encode.cc" "$D/flow.cc" "$D/msg.cc" "$D/swsb.cc" "$D/isel.cc" "$D/stage.cc" "$D/geom.cc" "$D/geom60.cc" "$D/tess.cc" $T75 "$D/compute.cc" "$D/compute60.cc" "$D/ra.cc" "$D/spill.cc" "$D/opt.cc" "$D/sched.cc" "$D/cg.cc" "$D/legalize.cc" \
  "$D/../../intel-common/render_fmt.cc" "$D/../layout.cc" $RV "$S/ir.cc" "$S/doubles.cc" "$S/interp.cc" "$S/jit.cc" "$S"/spirv.cc "$U/util/sw_pipe.cc" "$U"/util/sw_pipe_*.cc "$U/util/prim_aa.cc" "$U/util/sw_2d.cc" "$U/util/sw_2d_jit.cc" "$U/util/sw_tess.cc" "$U/util/sw_tex.cc" "$U/util/sw_compute.cc" "$U/pipe.cc" \
  "$ROOT/tests/host/xe-test/host_usr.cc" "$ROOT/objs/mesa-brw/libbrwcheck.a" "$OUT/libelkcheck.so" -Wl,-rpath,"$OUT" $RL -lpthread -lm -o "$OUT/cs_test"
echo "built $OUT/cs_test"
V="$SRC/tests/vksuite/shaders"; [ -d "$V" ] || V="$SRC/user/vksuite/shaders" # moved in adc575b83
ls "$V"/*.comp "$V"/*.tesc "$V"/*.tese > /dev/null || exit 1
for f in "$V"/*.comp "$V"/*.tesc "$V"/*.tese; do glslangValidator -V --quiet -o "$OUT/$(basename "$f").spv" "$f"; done
