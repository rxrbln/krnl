#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../../../.." && pwd)"
OUT="${TMPDIR:-/tmp}/nv_common_nvdec_test"
mkdir -p "$OUT"
trap 'rm -rf "$OUT"' EXIT

FF=(g++ -std=c++20 -O2 -ffreestanding -fno-exceptions -fno-rtti -nostdinc++
    -Wall -Wextra -Werror -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/user/include"
    -I"$ROOT/gpu" -I"$ROOT/i2c")

# Verify freestanding compilation of nvdec and all three NVIDIA drivers
"${FF[@]}" -c "$ROOT/gpu/drivers/nv-common/nvdec.cc" -o "$OUT/nvdec.o"
"${FF[@]}" -c "$ROOT/gpu/drivers/nv-fermi/driver.cc" -o "$OUT/nvf_driver.o"
"${FF[@]}" -c "$ROOT/gpu/drivers/nv-kepler/driver.cc" -o "$OUT/kep_driver.o"
"${FF[@]}" -c "$ROOT/gpu/drivers/nv-kepler/fifo.cc" -o "$OUT/kep_fifo.o"
"${FF[@]}" -c "$ROOT/gpu/drivers/nv-maxwell/driver.cc" -o "$OUT/max_driver.o"
"${FF[@]}" -c "$ROOT/gpu/drivers/nv-maxwell/fifo.cc" -o "$OUT/max_fifo.o"

# Build and run host unit test
HOST=(g++ -std=c++20 -O2 -fno-exceptions -fno-rtti -Wall -Wextra -Werror
      -I"$ROOT/include" -I"$ROOT/user" -I"$ROOT/user/include" -I"$ROOT/gpu" -I"$ROOT/i2c")
"${HOST[@]}" "$ROOT/gpu/drivers/nv-common/test/nvdec_test.cc" \
    "$ROOT/gpu/video/annexb.cc" \
    "$OUT/nvdec.o" \
    -o "$OUT/nvdec_test"

"$OUT/nvdec_test"
