#!/bin/sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Only the network namespace setup needs privileges.
set -eu
mkdir -p build/tmp
sudo -n unshare --net sh -eu -s "${1:-wired}" <<'SETUP'
case "$1" in
wired) trunk=tap0 ;;
802.3ad) trunk=bond0; ip link add bond0 type bond mode 802.3ad miimon 100 lacp_rate fast ;;
active-backup) trunk=br0; ip link add br0 type bridge ;;
*) exit 2 ;;
esac
for i in 0 1; do
    ip tuntap add dev tap$i mode tap user "$SUDO_UID"
    if [ "$trunk" != tap0 ]; then ip link set tap$i master "$trunk"; fi
    ip link set tap$i up
done
ip link set "$trunk" up
for id in 100 200; do
    ip link add link "$trunk" name v$id type vlan id "$id"
    ip link set v$id up
done
ip addr add 192.0.2.2/24 dev v100
ip addr add 198.51.100.2/24 dev v200
# Deliver traffic to the correct MAC but on the wrong VID, bypassing ARP.
mac=52:54:00:12:34:d0
if [ "$1" = wired ]; then mac=52:54:00:12:34:50; fi
ip neigh replace 198.51.100.1 lladdr "$mac" nud permanent dev v200
ip -6 addr add 2001:db8:1::2/64 dev v100 nodad
ip -6 addr add 2001:db8:2::2/64 dev v200 nodad
echo "$SUDO_GID $SUDO_GID" > /proc/sys/net/ipv4/ping_group_range
lease=$(mktemp)
dnsmasq --no-daemon --conf-file=/dev/null --port=0 --interface=v200 --bind-interfaces --dhcp-leasefile="$lease" \
    --dhcp-range=198.51.100.10,198.51.100.20,1h --enable-ra --dhcp-range=::,constructor:v200,ra-only,64,1h &
pid=$!
trap 'kill "$pid" || true; rm -f "$lease"' EXIT
setpriv --reuid="$SUDO_UID" --regid="$SUDO_GID" --groups="$(getent group kvm | cut -d: -f3)" \
    env TMPDIR="$PWD/build/tmp" python3 -u scripts/test-vlan.py "$1"
SETUP
