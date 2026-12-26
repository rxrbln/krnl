#!/bin/sh
# build.sh: clocks, PHY, resets and VBUS of the CI20 USB ports -> objs/host/ci20-usb/ci20_usb_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/ci20-usb
rm -f objs/host/ci20-usb/ci20_usb_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=undefined -fsanitize-trap=all \
    -I. -Iinclude tests/host/ci20-usb/ci20_usb_test.cc -o objs/host/ci20-usb/ci20_usb_test
