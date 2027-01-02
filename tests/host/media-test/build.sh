#!/bin/sh
# build.sh: Shared krnl/lib/media image/audio/video/demuxer test -> objs/host/media-test/media_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
O=objs/host/media-test; mkdir -p "$O"; rm -f "${O:?}"/*
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fno-exceptions -fno-rtti \
    -fsanitize=undefined -fsanitize-trap=all -Iinclude -Iuser -Ilib -Isnd -DKRNL_HAVE_SNDSYNTH=1 \
    tests/host/media-test/media_test.cc lib/media/audio_mux.cc \
    snd/synth/opl3.cc snd/synth/midi_synth.cc snd/synth/sf2_synth.cc snd/synth/plugin.cc \
    -o "$O"/media_test -lm -lpthread -ldl
