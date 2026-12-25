// Software 802.1Q on Ethernet interfaces
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "net.h"

namespace net {

namespace {
constexpr uint16_t kTag = 0x8100;
constexpr size_t kMaxMtu = 1500;
uint32_t next_zone;

// net-srv processes one frame at a time. A received frame may trigger an
// immediate reply, so receive and transmit must use separate storage.
alignas(8) uint8_t rx[kEthHdr + kMaxMtu], tx[kEthHdr + 4 + kMaxMtu];

Iface* child(Iface* parent, uint32_t vid) {
    for (Iface* i = parent->vlans; i; i = i->vlan_next)
        if (i->vid == vid) return i;
    return nullptr;
}
}

int32_t vlan_command(Words& w) {
    const bool add = w.next_is("create");
    const char *name, *p;
    size_t n, len;
    if ((!add && !w.next_is("destroy")) || !w.next(&name, &n)) return abi::kErrInval;
    Iface* existing = iface_named(name, n);
    if (!add) {
        if (!existing) return abi::kErrNoEnt;
        if (!existing->parent || w.next(&p, &len)) return abi::kErrInval;
        return iface_remove(existing) ? abi::kErrOk : abi::kErrBusy;
    }
    if (existing) return abi::kErrExists;
    if (!w.next(&p, &len)) return abi::kErrInval;
    Iface* parent = iface_named(p, len);
    if (!parent) return abi::kErrNoEnt;
    if (parent->kind != IfKind::kWired || !parent->nic) return abi::kErrInval;
    // A member receives for its aggregate. A new aggregate has no address
    // to inherit until its first member has joined.
    const uint8_t zero[6]{};
    if (parent->master || parent->ports || parent->bond_master || !__builtin_memcmp(parent->mac, zero, 6))
        return abi::kErrBusy;
    uint32_t vid;
    if (!w.next(&p, &len) || !parse_num(p, len, 4094, &vid) || !vid || w.next(&p, &len)) return abi::kErrInval;
    if (child(parent, vid)) return abi::kErrExists;
    // Require canonical parent.VID names to avoid aliases and future NIC names.
    size_t prefix = 0;
    while (parent->name[prefix]) ++prefix;
    uint32_t suffix;
    if (n >= sizeof(parent->name) || n <= prefix + 1 || __builtin_memcmp(name, parent->name, prefix) ||
        name[prefix] != '.' || name[prefix + 1] == '0' ||
        !parse_num(name + prefix + 1, n - prefix - 1, 4094, &suffix) || suffix != vid) return abi::kErrInval;
    Iface* i = make<Iface>();
    if (!i || !g_ifaces.push(i)) {
        destroy(i);
        return abi::kErrNoMem;
    }
    copy_bytes(i->name, name, n);
    copy_bytes(i->mac, parent->mac, 6);
    i->kind = IfKind::kVlan;
    i->unit = parent->unit;
    i->parent = parent;
    i->vid = static_cast<uint16_t>(vid);
    if (!++next_zone) ++next_zone;
    i->vlan_zone = next_zone;
    i->vlan_next = parent->vlans;
    parent->vlans = i;
    i->created = g_now;
    i->up = i->use_dhcp = false;
    i->link = parent->online();
    const uint32_t mtu = parent->mtu - (parent->nic->vlan_mtu ? 0u : 4u);
    i->mtu = i->mtu4 = i->mtu6 = mtu < kMaxMtu ? mtu : kMaxMtu;
    return abi::kErrOk;
}

void vlan_detach(Iface* i) {
    while (i->vlans) (void)iface_remove(i->vlans);
    if (!i->parent) return;
    Iface** slot = &i->parent->vlans;
    while (*slot != i) slot = &(*slot)->vlan_next;
    *slot = i->vlan_next;
}

void vlan_link(Iface* parent) {
    for (Iface* i = parent->vlans; i; i = i->vlan_next) {
        i->link = parent->online();
        if (i->up) link_changed(i);
    }
}

// Called after the parent capture and before any local protocol processing.
void vlan_input(Iface* parent, const uint8_t* f, size_t len) {
    if (len <= kEthHdr + 4 || len > sizeof(rx) + 4) { ++parent->dropped; return; }
    const uint16_t vid = rd_be16(f + 14) & 0xfffu;
    Iface* i = vid ? child(parent, vid) : parent; // priority-only tag
    const uint16_t inner = rd_be16(f + 16);
    if (!i || !i->online() || len > i->mtu + kEthHdr + 4 || inner == kTag || inner == 0x88a8) {
        ++parent->dropped;
        return;
    }
    copy_bytes(rx, f, 12);
    copy_bytes(rx + 12, f + 16, len - 16);
    if (i != parent) {
        ++i->rx_frames;
        i->rx_bytes += len - 4;
        if (i->captures) capture_packet(i, rx, len - 4, abi::CaptureDirection::kRx);
    }
    iface_input(i, rx, len - 4);
}

uint8_t* vlan_tag(Iface* i, const uint8_t* frame, size_t len) {
    if (!i->online() || len < kEthHdr || len > i->mtu + kEthHdr) { ++i->dropped; return nullptr; }
    copy_bytes(tx, frame, 12);
    wr_be16(tx + 12, kTag);
    wr_be16(tx + 14, i->vid);
    copy_bytes(tx + 16, frame + 12, len - 12);
    return tx;
}

} // namespace net
