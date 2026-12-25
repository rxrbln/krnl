#!/bin/sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
${CXX:-c++} -std=c++20 -O1 -Wall -Wextra -Werror -Iinclude -Igpu \
    -fsanitize=address,undefined -fno-sanitize-recover=all \
    scripts/test-video-encode.cc gpu/video/encode.cc gpu/video/avc_headers.cc -o "$tmp/encode"
"$tmp/encode"
