#!/bin/sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# mkfs.btrfs and fsck.btrfs of krnl against btrfs-progs of the host: new volumes, and random damage of volumes with files and snapshots.
# usage: test-btrfs-tools.sh [seed [damaged volumes]]
set -eu
cd "$(dirname "$0")/.."
export PATH=$PATH:/usr/sbin:/sbin
seed=${1:-1} count=${2:-240}
mkdir -p build
work=$(mktemp -d "$PWD/build/tools.XXXXXX")
[ -n "${KEEP:-}" ] || trap 'rm -rf "$work"' EXIT
flags="-std=c++20 -g -O2 -Wall -Wextra -fsanitize=address,undefined -I. -Ifs/btrfs-srv -Iinclude -Iuser"
c++ $flags tests/btrfs_tools.cc -o "$work/tools" & a=$!
c++ $flags tests/btrfs_fuzz.cc -o "$work/fuzz" & b=$!
wait $a; wait $b
tool=$work/tools
fail() { echo "FAIL: $*" | head -n 40; exit 1; }
check() { btrfs check "$1" > "$1.theirs" 2>&1 || btrfs check --mode=lowmem "$1" > "$1.theirs" 2>&1; } # the first one cannot tell orphans in shared nodes

# make <name> <size> <options...>: a new volume, then files that our server core puts there
make() {
    name=$1 img=$work/$1 size=$2; shift 2
    truncate -s "$size" "$img"
    "$tool" make "$img" "$@" > "$img.log" || fail "make $name: $(cat "$img.log")"
    check "$img" || fail "btrfs check of $name: $(cat "$img.theirs")"
    ! grep -iE 'error|warning|mismatch' "$img.theirs" | grep -v 'no error found' || fail "btrfs check about $name"
    "$tool" data "$img" > "$img.log" || fail "check of $name: $(cat "$img.log")"
    [ "$name" != large ] || return 0 # the program below has the volume in memory
    mkdir "$img.files"
    "$work/fuzz" "$img" "$img.files" "$seed" 400 30000 > "$img.log" 2>&1 || fail "changes to $name: $(tail -n 5 "$img.log")"
    "$tool" data "$img" > "$img.log" || fail "check of $name with files: $(cat "$img.log")"
}

# base <name> <mkfs options...>: a volume of the host's mkfs, changed by our server core
base() {
    name=$1 img=$work/$1; shift
    size=160M; case "$name" in dup*) size=320M ;; esac
    truncate -s $size "$img"; mkdir "$img.files"
    mkfs.btrfs -q "$@" "$img"
    "$work/fuzz" "$img" "$img.files" $((seed + 1)) 400 30000 > "$img.log" 2>&1 || fail "changes to $name: $(tail -n 5 "$img.log")"
    "$tool" data "$img" > "$img.log" || fail "check of $name: $(cat "$img.log")"
}

damage_one() {
    n=$1 img=$work/d$1
    case $((n % 6)) in 0) from=default ;; 1) from=old ;; 2) from=mixed ;; 3) from=made ;; 4) from=made-small ;; 5) from=made-old ;; esac
    case $((n / 6 % 3)) in 0) kind=space ;; 1) kind=files ;; 2) kind=copies ;; esac
    cp --sparse=always "$work/$from" "$img"
    "$tool" damage "$img" "$n" $kind || fail "damage $n"
    theirs=0; btrfs check "$img" > "$img.theirs" 2>&1 || theirs=$?
    s=0; "$tool" check "$img" > "$img.log" || s=$?
    [ $s = 0 ] || [ $s = 4 ] || fail "check of $kind damage $n of $from ends with $s: $(cat "$img.log")"
    [ $theirs = 0 ] || [ $s = 4 ] || fail "$kind damage $n of $from is not found: $(cat "$img.theirs")"
    if [ $((n % 4)) = 0 ]; then "$tool" cut "$img" $((n % 23)) > "$img.cut" 2>&1 || true; fi
    s=0; "$tool" repair "$img" > "$img.log" || s=$?
    [ $s -le 1 ] || fail "repair of $kind damage $n of $from ends with $s: $(cat "$img.log")"
    "$tool" data "$img" > "$img.again" || fail "$kind damage $n of $from is not repaired: $(cat "$img.log" "$img.again")"
    check "$img" || fail "btrfs check after repair of $kind damage $n of $from: $(cat "$img.log" "$img.theirs")"
    if [ $kind != files ]; then # nothing of the files may be lost
        mkdir "$img.got"; btrfs restore "$img" "$img.got" > "$img.restore" 2>&1 || fail "btrfs restore after repair $n: $(cat "$img.restore")"
        (cd "$img.got" && xargs -d '\n' rm -rf --) < "$work/$from.skip"
        diff -r "$work/$from.files" "$img.got" > "$img.diff" || fail "files after repair of $kind damage $n of $from: $(cat "$img.diff")"
    fi
    rm -rf "$img" "$img".*
}

# scrub_one <n> <volume>: finds all copies that were damaged, and repairs those that have a good one
scrub_one() {
    n=$1 from=$2 img=$work/s$1.$2
    says() { "$tool" scrub "$img" $1 > "$img.log" 2> "$img.told" || fail "scrub $n of $from ends with $?: $(cat "$img.log")"; [ "$(cat "$img.log")" = "finished $2 no_csum=0" ] || fail "scrub $n of $from, not $2: $(cat "$img.log" "$img.told")"; }
    cp --sparse=always "$work/$from" "$img"
    says "" "errors=0 corrected=0 correctable=0 uncorrectable=0"
    says super "errors=1 corrected=1 correctable=0 uncorrectable=0"
    cmp "$img" "$work/$from" || fail "scrub $n of $from does not restore the superblock"
    bad=$("$tool" damage "$img" "$n" one-copy) || fail "damage $n for scrub"
    case "$from" in dup*) [ "$bad" -gt 0 ] || fail "nothing is damaged for scrub $n" ;; esac
    cp --sparse=always "$img" "$img.before"
    says check "errors=$bad corrected=0 correctable=$bad uncorrectable=0"
    cmp "$img" "$img.before" || fail "scrub $n of $from changes what it should only check"
    says "" "errors=$bad corrected=$bad correctable=0 uncorrectable=0"
    cmp "$img" "$work/$from" || fail "scrub $n of $from does not restore the volume"
    check "$img" || fail "btrfs check after scrub $n of $from: $(cat "$img.theirs")"
    btrfs check --check-data-csum "$img" > "$img.theirs" 2>&1 || fail "btrfs check of the data after scrub $n of $from: $(cat "$img.theirs")"
    bad=$("$tool" damage "$img" "$n" all-copies) || fail "damage $n for scrub"
    says "" "errors=$bad corrected=0 correctable=0 uncorrectable=$bad"
    [ "$bad" = 0 ] || ! btrfs check --check-data-csum "$img" > "$img.theirs" 2>&1 || fail "btrfs check does not find the damage that scrub $n of $from does"
    echo "$bad" >> "$work/scrubbed"
    rm -rf "$img" "$img".*
}

echo "$(date +%T) programs are built"
pids=
( make small 40M; make tiny-nodes 60M 4096 xxhash; make single 90M single data-dup; make sha256 90M sha256 data-dup; make blake2 90M blake2 data-dup ) & pids="$pids $!"
make made 160M & pids="$pids $!"
make made-small 160M 4096 no-groups & pids="$pids $!"
( make made-old 160M 32768 no-free-space xxhash; make large 3T 65536 ) & pids="$pids $!"
base default & pids="$pids $!"
base old -O ^free-space-tree,^block-group-tree,^no-holes,^skinny-metadata & pids="$pids $!"
base mixed -M & pids="$pids $!"
base dup -m dup -d dup --csum xxhash & pids="$pids $!"
base dup-blake2 -m dup -d dup --csum blake2 & pids="$pids $!"
failed=0
for p in $pids; do wait "$p" || failed=1; done
[ $failed = 0 ] || { echo "test-btrfs-tools: FAILED"; exit 1; }
echo "$(date +%T) volumes are made"
pids=
for part in 0 1 2 3 4 5; do
    ( for from in dup dup-blake2 sha256 default old mixed made-small; do scrub_one $((seed * 1200 + part)) $from || exit 1; done
      i=$part; while [ $i -lt "$count" ]; do damage_one $((seed * 1200 + i / 6 * 7 + i % 6)) || exit 1; i=$((i + 6)); done ) & pids="$pids $!"
done
for p in $pids; do wait "$p" || failed=1; done
[ $failed = 0 ] && echo "test-btrfs-tools: passed, $count damaged volumes, $(wc -l < "$work/scrubbed") scrubbed" || { echo "test-btrfs-tools: FAILED"; exit 1; }
