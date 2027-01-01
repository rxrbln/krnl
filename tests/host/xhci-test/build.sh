#!/bin/sh
# build.sh: xHCI Disable Slot DMA lifetime policy -> objs/host/xhci-test/xhci_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/xhci-test
mkdir -p $out
rm -f $out/xhci_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -I. -Iinclude -Iuser -Iusb tests/host/xhci-test/xhci_test.cc -Wl,--gc-sections -o $out/xhci_test
