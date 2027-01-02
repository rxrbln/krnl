#!/bin/sh
# Builds and runs the host test of the Gen8 to Gen11 driver: run_gen8.sh; GEN8_LOG=1 shows the driver's log
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../../.." || exit 1
D=gpu/drivers/intel-gen8 T=$D/test O=objs/gen8-test
mkdir -p $O
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Iinclude -Igpu \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    $T/hcp_test.cc -o $O/hcp-test || exit 1
$O/hcp-test || exit 1
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Iinclude -Igpu \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    $T/avc_packets_test.cc $D/avc_packets.cc gpu/video/annexb.cc gpu/video/h264.cc -o $O/avc-test || exit 1
$O/avc-test "$@" || exit 1
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Iinclude -Igpu \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    $T/avc_pak_test.cc $D/avc_pak.cc gpu/video/avc_headers.cc -o $O/pak-test || exit 1
$O/pak-test || exit 1
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Wno-missing-field-initializers -Wno-extra -DINTEL_GEN8 -I$T/shadow -Iinclude -Iuser -Igpu -Ii2c -I. \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    $D/uncore.cc $D/topology.cc $D/gtt.cc $D/ppgtt.cc $D/lrc.cc $D/engine.cc $D/vcs.cc $D/blt.cc $D/display.cc $D/display_ddi.cc $D/display_skl.cc $D/display_icl.cc $D/display_chv.cc $D/dpio_chv.cc $D/pll.cc \
    gpu/drivers/intel-common/io.cc gpu/drivers/common/mode.cc gpu/core/pipe.cc $T/gen8_test.cc -o $O/test || exit 1
# The driver never frees its device, as it lives until gpu-srv ends
ASAN_OPTIONS=${ASAN_OPTIONS:-detect_leaks=0} exec $O/test
