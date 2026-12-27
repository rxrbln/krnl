#!/bin/sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Changes btrfs volumes of several formats at random; "btrfs check" and "btrfs restore" judge them.
# usage: test-btrfs.sh [seed [operations]]
set -eu
cd "$(dirname "$0")/.."
PATH=$PATH:/usr/sbin:/sbin
seed=${1:-1} count=${2:-2500}
mkdir -p build
work=$(mktemp -d "$PWD/build/btrfs.XXXXXX")
[ -n "${KEEP:-}" ] || trap 'rm -rf "$work"' EXIT
flags="-std=c++20 -g -O1 -Wall -Wextra -fsanitize=address,undefined -Ifs/btrfs-srv -Iinclude -Iuser"
c++ $flags tests/btrfs_test.cc -o "$work/unit" & a=$!
c++ $flags tests/btrfs_fuzz.cc -o "$work/fuzz" & b=$!
c++ $flags tests/zstd_test.cc -lzstd -o "$work/zstd" & c=$!
c++ $flags tests/compress_test.cc -lz -llzo2 -lzstd -o "$work/compress" & d=$!
wait $a; wait $b; wait $c; wait $d
"$work/unit"
"$work/zstd" "$seed"
"$work/compress" "$seed"

# one <name> <operations> <largest write> <mkfs options...>: with files that mkfs.btrfs puts there
one() {
    name=$1 ops=$2 largest=$3; shift 3
    dir=$work/$name; mkdir -p "$dir/files/sub/deeper" "$dir/got"
    seq 1 60000 > "$dir/files/numbers"
    seq 1 9000 > "$dir/files/sub/fewer"
    echo small > "$dir/files/sub/deeper/small"
    i=0; while [ $i -lt 40 ]; do seq $i 77 $((i * 900)) > "$dir/files/sub/f$i"; i=$((i + 1)); done
    truncate -s "$size" "$dir/img"
    mkfs.btrfs -q -r "$dir/files" "$@" "$dir/img" > "$dir/log" 2>&1 || { cat "$dir/log"; return 1; }
    "$work/fuzz" "$dir/img" "$dir/files" "$seed" "$ops" "$largest" $extra > "$dir/log" 2>&1 &&
    btrfs restore "$dir/img" "$dir/got" > "$dir/restore" 2>&1 && (cd "$dir/got" && xargs -d '\n' rm -rf --) < "$dir/img.skip" && diff -r "$dir/files" "$dir/got" > "$dir/diff" ||
        { echo "FAIL: $name"; tail -n 5 "$dir/log"; grep -hvE "^\[|^Opening|^Checking|bytes|^UUID|^file data|referenced" "$dir"/img.log "$dir"/restore "$dir"/diff 2>/dev/null | head -n 20; return 1; }
    echo "$name: $(tail -n 1 "$dir/log") $(grep -h "^fl\|^fill" "$dir/log" | tr "\n" ";")"
}

plain=^free-space-tree,^block-group-tree
pids=
extra=fill size=40M
one mixed "$count" 20000 -M & pids="$pids $!"
size=120M
one metadata $((count / 4)) 60000 & pids="$pids $!"
extra= size=160M
one default "$count" 60000 & pids="$pids $!"
one plain "$count" 60000 -O $plain & pids="$pids $!"
one compressed "$count" 60000 -O ^block-group-tree --compress zstd & pids="$pids $!"
one lzo-sha256 "$count" 60000 --csum sha256 --compress lzo & pids="$pids $!"
one blake2 "$count" 60000 --csum blake2 & pids="$pids $!"
one old-format "$count" 30000 -O "$plain,^no-holes,^skinny-metadata" --compress zlib & pids="$pids $!"
extra=deep
one small-nodes "$count" 9000 -n 4096 --csum xxhash & pids="$pids $!"
extra=flood
one full $((count / 4)) 2000000 & pids="$pids $!"
failed=0
for p in $pids; do wait "$p" || failed=1; done
[ $failed = 0 ] && echo "test-btrfs: passed" || { echo "test-btrfs: FAILED"; exit 1; }
