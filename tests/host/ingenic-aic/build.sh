#!/bin/sh
# JZ4780 sound: HAL clock and pins, AIC, codec, PDMA and the player against a register model -> objs/host/ingenic-aic/aic_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/ingenic-aic
rm -f objs/host/ingenic-aic/aic_test
D=snd/drivers/ingenic-aic
${CXX:-g++} -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -I. -Iinclude -Iuser -Isnd tests/host/ingenic-aic/aic_test.cc $D/player.cc $D/codec.cc $D/aic.cc -o objs/host/ingenic-aic/aic_test
