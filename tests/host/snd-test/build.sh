#!/bin/sh
# Builds and runs the host test of the sound server's mixing, FM and MIDI synthesis
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../.."
out=${OUT:-objs/host/snd-test}
mkdir -p "$out"
c++ -std=c++20 -O2 -g -Wall -Wextra -Werror -fsanitize=address,undefined -Iinclude -Iuser -Isnd tests/host/snd-test/snd_test.cc snd/synth/opl3.cc snd/synth/midi_synth.cc snd/synth/sf2_synth.cc snd/synth/plugin.cc -ldl -o "$out/snd_test"
"$out/snd_test" "$@"
