#!/bin/sh
# build.sh: USB serial drivers (CDC-ACM, FTDI, CP210x, CH34x, PL2303) against simulated devices -> objs/host/usb-serial/usb_serial_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/usb-serial
rm -f objs/host/usb-serial/usb_serial_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=undefined -fsanitize-trap=all \
    -Itests/host/intel-ids/mock -I. -Iinclude -Iusb -Iserial -Iuser \
    tests/host/usb-serial/usb_serial_test.cc \
    serial/drivers/usb-serial/usb_serial.cc serial/drivers/usb-serial/chips.cc \
    usb/core/usb_desc.cc usb/core/usb_pipe.cc \
    -o objs/host/usb-serial/usb_serial_test
