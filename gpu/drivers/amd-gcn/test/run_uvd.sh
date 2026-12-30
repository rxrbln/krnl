#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../../../.." && pwd)"
OUT="${TMPDIR:-/tmp}/amd_gcn_uvd_test"
mkdir -p "$OUT"
trap 'rm -rf "$OUT"' EXIT

FF=(g++ -std=c++20 -O2 -ffreestanding -fno-exceptions -fno-rtti -nostdinc++
    -Wall -Wextra -Werror -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/user/include"
    -I"$ROOT/gpu" -I"$ROOT/i2c")

# Verify freestanding driver compilation
"${FF[@]}" -c "$ROOT/gpu/drivers/amd-gcn/gcn_video.cc" -o "$OUT/gcn_video.o"
"${FF[@]}" -c "$ROOT/gpu/drivers/amd-gcn/driver.cc" -o "$OUT/driver.o"

# Build and run host unit test
HOST=(g++ -std=c++20 -O2 -fno-exceptions -fno-rtti -Wall -Wextra -Werror
      -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/user/include" -I"$ROOT/gpu" -I"$ROOT/i2c")
"${HOST[@]}" "$ROOT/gpu/drivers/amd-gcn/test/uvd_test.cc" \
    "$OUT/gcn_video.o" \
    -o "$OUT/uvd_test"

"$OUT/uvd_test"
