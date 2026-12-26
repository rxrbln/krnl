#!/bin/sh
# linux_ref.sh <linux source tree>: compares the driver with ath9k of Linux and renews golden.h.
# The tree must be clean, linux_ref.c is added to it. Needs only the headers and the ath objects.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
L=$(realpath "$1")
cd "$(dirname "$0")/../../.."
T=tests/host/ath9k-test
B=$PWD/objs/host/ath9k-test/linux
A=drivers/net/wireless/ath
mkdir -p "$B"
cp $T/linux_ref.c "$L/$A/ath9k/ref.c"
M="make -C $L O=$B ARCH=x86_64 LLVM=1"
[ -f "$B/.config" ] || {
    $M tinyconfig
    "$L/scripts/config" --file "$B/.config" -e 64BIT -e NET -e INET -e PCI -e WIRELESS -e CFG80211 -e MAC80211 \
        -e NETDEVICES -e WLAN -e WLAN_VENDOR_ATH -e ATH9K -e ATH9K_PCI
    $M olddefconfig
}
H="ref hw ani mac calib eeprom eeprom_def eeprom_4k eeprom_9287 btcoex ar5008_phy ar9002_hw ar9002_phy ar9002_calib ar9002_mac
   ar9003_hw ar9003_phy ar9003_calib ar9003_mac ar9003_eeprom ar9003_paprd ar9003_mci ar9003_aic ar9003_rtt"
O="$A/hw.o $A/key.o $A/main.o $A/regd.o"
for h in $H; do O="$O $A/ath9k/$h.o"; done
$M -j4 $O
rm "$L/$A/ath9k/ref.c"
(cd "$B" && ld.lld -r -o linux.o $O)
clang -O1 -w -c $T/linux_stubs.c -o "$B/stubs.o"
clang++ -std=c++20 -O1 -DKRNL_HOST_TEST -DLINUX_REF -Iinclude -Inet $T/ath9k_test.cc net/drivers/ath9k/hw.cc \
    net/drivers/ath9k/eeprom.cc "$B/linux.o" "$B/stubs.o" -static -fuse-ld=lld -o "$B/compare"
if ! "$B/compare" > "$B/log"; then
    grep -v GOLDEN "$B/log"
    exit 1
fi
grep -v GOLDEN "$B/log"
{
    sed '/^constexpr/q' $T/golden.h
    sed -n 's/^GOLDEN //p' "$B/log" | paste -d' ' - - - | sed 's/^/    /'
    echo '};'
} > "$B/golden.h"
mv "$B/golden.h" $T/golden.h
