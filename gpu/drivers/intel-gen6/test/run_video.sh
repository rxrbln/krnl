#!/bin/sh
# Build and run host tests of the Haswell GT2 AVC command streams
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu
cd "$(dirname "$0")/../../../.."
D=gpu/drivers/intel-gen6 T=$D/test O=objs/gen6-video
mkdir -p "$O"
build() {
    "${CXX:-g++}" -std=c++20 -O1 -g -Wall -Wextra -Iinclude -Igpu \
        -fsanitize=address,undefined -fno-sanitize-recover=undefined "$@"
}
build "$T/avc_packets_test.cc" "$D/avc_packets.cc" gpu/video/annexb.cc gpu/video/h264.cc -o "$O/avc-test"
"$O/avc-test" "$@"
build "$T/avc_pak_test.cc" "$D/avc_pak.cc" gpu/video/avc_headers.cc -o "$O/pak-test"
"$O/pak-test"
