#!/bin/sh
# build.sh: Opus decoder test -> objs/host/opus-test/opus_test
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# build.sh gen: writes the streams anew, needs libopus
cd "$(dirname "$0")/../../.." || exit 1
T=tests/host/opus-test O=objs/host/opus-test; mkdir -p "$O"
if [ "$1" = gen ]; then
    c++ -std=c++20 -O1 -Wall -Wextra $T/opus_gen.cc -o $O/opus_gen -lopus && $O/opus_gen > $T/opus_streams.h || exit 1
fi
rm -f "$O/opus_test"
g++ -std=c++20 -O1 -g1 -Wall -Wextra -Werror -fno-exceptions -fno-rtti -fsanitize=address,undefined -fno-sanitize-recover=all \
    -Iinclude -Iuser -Ilib $T/opus_test.cc -o "$O/opus_test"
