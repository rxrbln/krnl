#!/bin/sh
# build.sh: HDMI sound of the Raspberry Pi 0 to 4 against a model of the transmitter and DMA -> objs/host/bcm-hdmi/bcm_hdmi_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/bcm-hdmi
rm -f objs/host/bcm-hdmi/bcm_hdmi_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -DKRNL_HOST_MMIO -fsanitize=undefined -fsanitize-trap=all \
    -I. -Iinclude -Isnd -Iuser tests/host/bcm-hdmi/bcm_hdmi_test.cc snd/drivers/bcm-hdmi/player.cc -o objs/host/bcm-hdmi/bcm_hdmi_test
