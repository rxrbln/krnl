#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../../../.." && pwd)"
OUT="${TMPDIR:-/tmp}/intel_xe_video_test"
mkdir -p "$OUT"
trap 'rm -rf "$OUT"' EXIT

FF=(g++ -std=c++20 -O2 -ffreestanding -fno-exceptions -fno-rtti -nostdinc++
    -Wall -Wextra -Werror -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/user/include" -I"$ROOT/gpu")

# Verify freestanding driver compilation
"${FF[@]}" -c "$ROOT/gpu/drivers/intel-xe/video_decode.cc" -o "$OUT/video_decode.o"
"${FF[@]}" -c "$ROOT/gpu/drivers/intel-xe/engine.cc" -o "$OUT/engine.o"
"${FF[@]}" -c "$ROOT/gpu/drivers/intel-xe/guc.cc" -o "$OUT/guc.o"
"${FF[@]}" -c "$ROOT/gpu/drivers/intel-xe/driver.cc" -o "$OUT/driver.o"

# Build and run host unit test
HOST=(g++ -std=c++20 -O2 -fno-exceptions -fno-rtti -Wall -Wextra -Werror
      -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/user/include" -I"$ROOT/gpu")
"${HOST[@]}" "$ROOT/gpu/drivers/intel-xe/test/video_decode_test.cc" \
    "$ROOT/gpu/video/annexb.cc" \
    "$OUT/video_decode.o" \
    -o "$OUT/video_decode_test"

"$OUT/video_decode_test"
