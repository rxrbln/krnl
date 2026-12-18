#!/bin/sh
# Boot the PINE A64+ from RAM over USB FEL
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

# Boot the PINE A64+ entirely from RAM. Run on the USB host attached to its OTG port.
set -eu

repo_dir=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
if [ "$#" -ne 1 ]; then
    echo "usage: $0 <NFS IPv4 address>:/export" >&2
    exit 2
fi
nfs=$1
python3 - "$nfs" <<'EOF'
from ipaddress import IPv4Address
import re
import sys

server, colon, export = sys.argv[1].partition(":")
if not colon or not re.fullmatch(r"/[A-Za-z0-9_./-]*", export):
    sys.exit("expected an IPv4 address followed by :/export")
IPv4Address(server)
EOF

firmware=${PINE_UBOOT:-"$repo_dir/build/pine-firmware/u-boot"}
fit=${PINE_FIT:-"$repo_dir/build/aarch64-pine-a64-plus/pine-a64-plus.itb"}
test -r "$fit"
test -r "$firmware/u-boot-sunxi-with-spl.bin"

boot_options=
if [ "${PINE_GUI:-0}" = 1 ]; then
    boot_options=' pine.gui=1'
fi
if [ "${PINE_AUDIO:-0}" = 1 ]; then
    boot_options="$boot_options pine.audio=1"
fi

scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT HUP INT TERM
cat >"$scratch/boot.cmd" <<EOF
setenv autoload no
dhcp
setenv fdt_high 0x47f00000
setenv bootargs rshd.disable pine.fel=1 nfs=$nfs$boot_options
bootm 0x49000000
EOF
"${PINE_MKIMAGE:-"$firmware/tools/mkimage"}" -A arm64 -T script -C none \
    -n 'krnl PINE A64+ FEL' -d "$scratch/boot.cmd" "$scratch/boot.scr"
"${SUNXI_FEL:-sunxi-fel}" -p uboot "$firmware/u-boot-sunxi-with-spl.bin" \
    write 0x44e00000 "$scratch/boot.scr" write 0x49000000 "$fit"
