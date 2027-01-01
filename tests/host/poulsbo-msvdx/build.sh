#!/bin/sh
# Poulsbo MSVDX message ring, register model, H.264 command stream & overlay tests -> objs/host/poulsbo-msvdx/msvdx_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/poulsbo-msvdx
rm -f objs/host/poulsbo-msvdx/msvdx_test
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -Iinclude -Iuser -Igpu -Ii2c -I. \
    tests/host/poulsbo-msvdx/msvdx_test.cc \
    gpu/drivers/intel-poulsbo/msvdx.cc \
    gpu/drivers/intel-poulsbo/msvdx_vlc_tables.cc \
    gpu/video/annexb.cc \
    gpu/video/h264.cc \
    gpu/video/mpeg2.cc \
    gpu/video/mpeg4.cc \
    gpu/video/vc1.cc \
    -o objs/host/poulsbo-msvdx/msvdx_test
