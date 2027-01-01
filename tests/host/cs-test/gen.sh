#!/bin/sh
# gen.sh out.inc: compiles the compute test shaders and embeds them as C arrays
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
out=$(realpath "$1") && dir=$(dirname "$out") || exit 1
cd "$(dirname "$0")/shaders" || exit 1
: > "$out.tmp"
for f in *.comp; do
    n=${f%.comp}
    log=$(glslangValidator -V --target-env vulkan1.0 -o "$dir/$n.spv" $f 2>&1) || { echo "glslang failed: $f: $log"; exit 1; }
    {
        echo "unsigned char spv_$n[] = {"
        od -An -v -tx1 "$dir/$n.spv" | sed 's/ *\([0-9a-f][0-9a-f]\)/0x\1,/g'
        echo "};"
        echo "unsigned int spv_${n}_len = sizeof spv_$n;"
    } >> "$out.tmp" || exit 1
    rm -f "$dir/$n.spv"
done
mv "$out.tmp" "$out"
