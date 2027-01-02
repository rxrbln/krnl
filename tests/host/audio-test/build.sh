#!/bin/sh
# build.sh: resampler, mixer and speed of sound -> objs/host/audio-test/audio_test
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
O=objs/host/audio-test; mkdir -p "$O"; rm -f "$O/audio_test"
g++ -std=c++20 -O1 -g1 -Wall -Wextra -Werror -fno-exceptions -fno-rtti -fsanitize=address,undefined -fno-sanitize-recover=all \
    -Iinclude -Iuser -Ilib tests/host/audio-test/audio_test.cc -o "$O/audio_test"
