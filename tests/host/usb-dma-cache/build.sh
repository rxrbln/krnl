#!/bin/sh
# build.sh: EHCI and OHCI drivers on memory with and without a coherent cache -> objs/host/usb-dma-cache/usb_dma_cache_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
out=objs/host/usb-dma-cache
mkdir -p $out
rm -f $out/usb_dma_cache_test
# The DMA window of the USB core lies where the address sanitizer keeps its shadow memory.
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=undefined -fsanitize-trap=all \
    -I. -Iinclude -Iusb -Iuser -Itests/host/dwc2-test -include tests/host/usb-dma-cache/prelude.h \
    usb/core/usb_pipe.cc usb/hcd/ehci.cc usb/hcd/ohci.cc tests/host/usb-dma-cache/usb_dma_cache_test.cc -o $out/usb_dma_cache_test
