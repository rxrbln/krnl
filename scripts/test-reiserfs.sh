#!/bin/sh
# Cross-check krnl ReiserFS (mkfs.reiserfs, reiserfs-srv core, fsck.reiserfs) against host reiserfsprogs
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/.."
export PATH=$PATH:/usr/sbin:/sbin

mkdir -p build
work=$(mktemp -d "$PWD/build/reiserfs.XXXXXX")
[ -n "${KEEP:-}" ] || trap 'rm -rf "$work"' EXIT

flags="-std=c++20 -g -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -I. -Iinclude -Iuser"
c++ $flags tests/reiserfs_test.cc -o "$work/unit"
c++ $flags tests/reiserfs_interop.cc -o "$work/interop"

"$work/unit"

check_host() {
    img=$1 label=$2
    echo "=== reiserfsck --check ($label) ==="
    if ! reiserfsck --check -y "$img" > "$img.fsck" 2>&1; then
        echo "FAIL: host reiserfsck failed on $label:"
        cat "$img.fsck"
        exit 1
    fi
    if grep -iE 'corrupt|fatal|bad|invalid|mismatch|error' "$img.fsck" | grep -vE 'No corruptions found|0 found|0 errors'; then
        echo "FAIL: host reiserfsck reported issues on $label:"
        cat "$img.fsck"
        exit 1
    fi
    echo "[PASS] host reiserfsck clean: $label"
}

# 1. Host mkreiserfs -> krnl populate -> host reiserfsck -> krnl verify & fsck
for h in r5 tea rupasov; do
    img=$work/host-$h.img
    truncate -s 40M "$img"
    mkreiserfs -f -q -h "$h" -l "host-$h" "$img" >/dev/null
    "$work/interop" populate "$img"
    check_host "$img" "host-mkreiserfs-$h + krnl-rw"
    "$work/interop" verify "$img"
    "$work/interop" fsck "$img"
done

# 2. krnl mkfs.reiserfs (v3.6 r5/tea/rupasov & v3.5 r5) -> host reiserfsck -> krnl populate -> host reiserfsck
for spec in "3.6 r5 4096" "3.6 tea 4096" "3.6 rupasov 4096" "3.5 r5 4096"; do
    set -- $spec
    ver=$1 hash=$2 bs=$3
    img=$work/krnl-$ver-$hash-$bs.img
    truncate -s 40M "$img"
    "$work/interop" mkfs "$img" "$ver" "$hash" "$bs"
    check_host "$img" "krnl-mkfs-$ver-$hash-$bs (empty)"
    "$work/interop" populate "$img"
    check_host "$img" "krnl-mkfs-$ver-$hash-$bs + krnl-rw"
    "$work/interop" verify "$img"
    "$work/interop" fsck "$img"
done

# 3. Destroy root block -> krnl fsck --rebuild-tree -> host reiserfsck -> krnl verify
img=$work/rebuild.img
truncate -s 40M "$img"
mkreiserfs -f -q -h r5 "$img" >/dev/null
"$work/interop" populate "$img"
"$work/interop" damage-root "$img"
"$work/interop" rebuild "$img"
check_host "$img" "krnl-fsck-rebuild-tree"
"$work/interop" verify "$img"

# 4. Dirty krnl journal commit (power cut before home writes) -> host reiserfsck replays & verifies cleanly
img=$work/journal.img
truncate -s 40M "$img"
mkreiserfs -f -q -h r5 "$img" >/dev/null
"$work/interop" populate "$img"
"$work/interop" dirty-journal "$img"
check_host "$img" "krnl-dirty-journal -> host-reiserfsck-replay"
"$work/interop" verify "$img"

echo "test-reiserfs: ALL INTEROP CHECKS PASSED"
