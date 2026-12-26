#!/bin/sh
# Builds the intel-xe shader compiler host test (needs objs/mesa-brw from tests/host/eu-test/mesa/build.sh)
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
OUT=${OUT:-$ROOT/objs/host/xe-cg-test}
[ -f "$ROOT/objs/mesa-brw/libbrwcheck.a" ] || sh "$ROOT/tests/host/eu-test/mesa/build.sh"
mkdir -p "$OUT"
(cd "$ROOT" && . scripts/host-rivr.sh) || exit 1
RV="-isystem $ROOT/rivr -isystem $ROOT/rivr/comp"
RL="$ROOT/rivr/build/librivr.a -no-pie"
D=$ROOT/gpu/drivers/intel-xe/eu
S=$ROOT/gpu/core/shader
clang++ -std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Wno-missing-field-initializers -fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all \
  -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/gpu" -I"$HERE" -I"$ROOT/tests/host/eu-test" \
  "$HERE/cg_test.cc" "$D/gen.cc" "$D/encode.cc" "$D/flow.cc" "$D/msg.cc" "$D/swsb.cc" "$D/isel.cc" "$D/stage.cc" "$D/geom.cc" "$D/geom60.cc" "$D/tess.cc" "$D/tess75.cc" "$D/fp64.cc" "$D/compute.cc" "$D/compute60.cc" "$D/ra.cc" "$D/spill.cc" "$D/opt.cc" "$D/sched.cc" "$D/cg.cc" "$D/legalize.cc" \
  $RV "$S/ir.cc" "$S/doubles.cc" "$S/interp.cc" "$S/jit.cc" "$S/spirv.cc" "$ROOT/gpu/core/pipe.cc" "$ROOT/tests/host/xe-test/host_usr.cc" "$ROOT/objs/mesa-brw/libbrwcheck.a" $RL -lpthread -lm \
  -o "$OUT/cg_test"
echo "built $OUT/cg_test"
clang++ -std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Wno-missing-field-initializers -fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all \
  -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/gpu" -I"$HERE" \
  "$HERE/opt_test.cc" "$D/gen.cc" "$D/encode.cc" "$D/flow.cc" "$D/msg.cc" "$D/swsb.cc" "$D/ra.cc" "$D/spill.cc" "$D/opt.cc" "$D/sched.cc" \
  "$ROOT/tests/host/xe-test/host_usr.cc" -lpthread -lm -o "$OUT/opt_test"
echo "built $OUT/opt_test"
U=$ROOT/gpu/core
clang++ -std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Wno-missing-field-initializers -fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all \
  -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/gpu" -I"$HERE" -I"$ROOT/tests/host/eu-test" -I"$ROOT/tests/host/xe-test/mock" \
  "$HERE/cs_test.cc" "$D/gen.cc" "$D/encode.cc" "$D/flow.cc" "$D/msg.cc" "$D/swsb.cc" "$D/isel.cc" "$D/stage.cc" "$D/geom.cc" "$D/geom60.cc" "$D/tess.cc" "$D/tess75.cc" "$D/fp64.cc" "$D/compute.cc" "$D/compute60.cc" "$D/ra.cc" "$D/spill.cc" "$D/opt.cc" "$D/sched.cc" "$D/cg.cc" "$D/legalize.cc" \
  "$D/../../intel-common/render_fmt.cc" "$D/../layout.cc" $RV "$S/ir.cc" "$S/doubles.cc" "$S/interp.cc" "$S/jit.cc" "$S"/spirv.cc "$U/util/sw_pipe.cc" "$U"/util/sw_pipe_*.cc "$U/util/prim_aa.cc" "$U/util/sw_2d.cc" "$U/util/sw_2d_jit.cc" "$U/util/sw_tess.cc" "$U/util/sw_tex.cc" "$U/util/sw_compute.cc" "$U/pipe.cc" \
  "$ROOT/tests/host/xe-test/host_usr.cc" "$ROOT/objs/mesa-brw/libbrwcheck.a" $RL -lpthread -lm -o "$OUT/cs_test"
echo "built $OUT/cs_test"
V="$ROOT/tests/vksuite/shaders"; [ -d "$V" ] || V="$ROOT/user/vksuite/shaders" # moved in adc575b83
ls "$V"/*.comp "$V"/*.tesc "$V"/*.tese > /dev/null || exit 1
for f in "$V"/*.comp "$V"/*.tesc "$V"/*.tese; do glslangValidator -V --quiet -o "$OUT/$(basename "$f").spv" "$f"; done
E="$D/gen.cc $D/encode.cc $D/flow.cc $D/msg.cc $D/swsb.cc $D/isel.cc $D/stage.cc $D/geom.cc $D/geom60.cc $D/tess.cc $D/tess75.cc $D/fp64.cc $D/compute.cc $D/compute60.cc $D/ra.cc $D/spill.cc $D/opt.cc $D/sched.cc $D/cg.cc $D/legalize.cc"
K="$RV $S/ir.cc $S/doubles.cc $S/interp.cc $S/jit.cc $S/spirv.cc $ROOT/gpu/core/pipe.cc $ROOT/tests/host/xe-test/host_usr.cc"
# products of 16-bit values: words_test [seeds]
clang++ -std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Wno-missing-field-initializers -Wno-unused-function -fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all \
  -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/gpu" -I"$HERE" -I"$ROOT/tests/host/eu-test" -DCG_TEST='"cg_test.cc"' "$HERE/words_test.cc" $E $K "$ROOT/objs/mesa-brw/libbrwcheck.a" $RL -lpthread -lm -o "$OUT/words_test"
echo "built $OUT/words_test"
# what doubles cost: fp64_cost [rounds]
clang++ -std=c++20 -ffp-contract=off -O2 -Wall -Wextra -Wno-missing-field-initializers -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/gpu" "$HERE/fp64_cost.cc" $E $K "$S"/glsl/*.cc $RL -lpthread -lm -o "$OUT/fp64_cost"
echo "built $OUT/fp64_cost"
