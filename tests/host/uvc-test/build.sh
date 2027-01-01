#!/bin/sh
# build.sh: UVC packed-frame PPM export validation -> objs/host/uvc-test/uvc_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/uvc-test
mkdir -p $out
rm -f $out/uvc_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -I. -Iinclude -Iuser -Iusb tests/host/uvc-test/uvc_test.cc -Wl,--gc-sections -o $out/uvc_test
