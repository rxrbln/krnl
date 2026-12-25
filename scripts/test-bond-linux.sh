#!/bin/sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Set up the Linux peer only inside a fresh network namespace. Run QEMU
# and the test harness as the invoking user, with access to KVM.
set -eu
mkdir -p build/tmp
exec sudo unshare --net sh -eu <<'SETUP'
ip link add bond0 type bond mode 802.3ad miimon 100 lacp_rate fast xmit_hash_policy layer2+3
for i in 0 1; do
    ip tuntap add dev tap$i mode tap user "$SUDO_UID"
    ip link set tap$i master bond0
    ip link set tap$i up
    tc qdisc add dev tap$i root tbf rate 10mbit burst 16kb latency 300ms
done
ip addr add 192.0.2.2/24 dev bond0
for i in $(seq 3 17); do ip addr add 192.0.2.$i/32 dev bond0; done
echo "$SUDO_GID $SUDO_GID" > /proc/sys/net/ipv4/ping_group_range
ip -6 addr add 2001:db8:1::2/64 dev bond0 nodad
ip link set bond0 up
exec setpriv --reuid="$SUDO_UID" --regid="$SUDO_GID" --groups="$(getent group kvm | cut -d: -f3)" \
    env TMPDIR="$PWD/build/tmp" python3 -u scripts/test-bond-linux.py
SETUP
