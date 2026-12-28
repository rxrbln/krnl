#!/bin/sh
# build.sh: USB CDC-MBIM and Option HSO WWAN drivers against simulated devices -> objs/host/usb-wwan/usb_wwan_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/usb-wwan
rm -f objs/host/usb-wwan/usb_wwan_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=undefined -fsanitize-trap=all \
    -Itests/host/intel-ids/mock -I. -Iinclude -Iusb -Inet -Iuser \
    tests/host/usb-wwan/usb_wwan_test.cc net/drivers/usb-net.cc net/drivers/usb-mbim/driver.cc \
    net/drivers/usb-hso/driver.cc net/drivers/nic.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc \
    -o objs/host/usb-wwan/usb_wwan_test
