#!/bin/sh
# build.sh: the DWC2 host driver against a register model -> objs/host/dwc2-test/dwc2_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/dwc2-test
rm -f objs/host/dwc2-test/dwc2_test
# The DMA window of the USB core lies where the address sanitizer keeps its shadow memory.
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -DKRNL_HOST_MMIO -fsanitize=undefined -fsanitize-trap=all \
    -I. -Iinclude -Iusb -Iuser -Itests/host/dwc2-test tests/host/dwc2-test/dwc2_test.cc -o objs/host/dwc2-test/dwc2_test
