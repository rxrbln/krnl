// Ethernet bonding
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"

namespace net {

void port_tx(Iface* port, const uint8_t* frame, size_t len) {
    ++port->tx_frames;
    port->tx_bytes += len;
    if (port->captures) capture_packet(port, frame, len, abi::CaptureDirection::kTx);
    port->nic->tx_frame(port->nic, g_ring, frame, len);
}

void bond_tx(const Bond* b, const uint8_t* frame, size_t len, BondFlow flow) {
    Iface* port = b->lacp ? lacp_tx_port(b, frame, len, flow) : b->selected;
    if (!port) return;
    ++port->bond_tx_frames;
    port->bond_tx_bytes += len;
    port_tx(port, frame, len);
}

namespace {

void restore_address(Iface* port) {
    NicDev* nic = port->nic;
    if (nic->set_mac) port->restore_mac = nic->set_mac(nic, port->mac) != abi::kErrOk;
    else (void)iface_promisc(port, false);
}

} // namespace

int32_t bond_create(const char* name, size_t n, bool lacp) {
    uint32_t unit;
    if (n <= 4 || n >= sizeof(Iface::name) || !starts_with(name, n, "bond") ||
        (n > 5 && name[4] == '0') || !parse_num(name + 4, n - 4, 999999999, &unit)) return abi::kErrInval;
    if (iface_named(name, n)) return abi::kErrBusy;
    Iface* i = make<Iface>();
    Bond* b = make<Bond>();
    if (!i || !b || !g_ifaces.push(i)) {
        destroy(i);
        destroy(b);
        return abi::kErrNoMem;
    }
    __builtin_memcpy(i->name, name, n);
    i->unit = unit;
    i->nic = i->bond = b;
    i->created = g_now;
    i->up = false;
    b->vlan_mtu = true;
    b->lacp = lacp;
    b->name = lacp ? "802.3ad" : "active-backup";
    b->tx_frame = [](NicDev* nic, abi::IoRing&, const uint8_t* frame, size_t len) {
        bond_tx(static_cast<Bond*>(nic), frame, len, {});
    };
    return abi::kErrOk;
}

void bond_select(Iface* master) {
    Bond* b = master->bond;
    if (b->lacp) return lacp_update(master);
    if (b->selected && b->selected->bond_master == master && b->selected->link) return;
    Iface* next = nullptr;
    for (Iface* p : b->ports) {
        if (p->link) {
            next = p;
            break;
        }
    }
    if (next == b->selected) return;
    b->selected = next;
    b->rx_ring_size = next ? next->nic->rx_ring_size : 0;
    bond_changed(master, next != nullptr);
}

int32_t bond_port(Iface* master, Iface* port, bool add) {
    Bond* b = master->bond;
    if (!b || !port || port->bond || port->kind != IfKind::kWired) return abi::kErrInval;
    NicDev* nic = port->nic;
    if (!add) {
        if (port->bond_master != master) return abi::kErrInval;
        for (size_t j = 0; j < b->ports.size(); ++j) {
            if (b->ports[j] != port) continue;
            for (++j; j < b->ports.size(); ++j) b->ports[j - 1] = b->ports[j];
            b->ports.pop();
            break;
        }
        if (b->lacp && master->up) lacp_withdraw(port);
        port->bond_master = nullptr;
        port->lacp = {};
        if (!master->vlans) {
            b->vlan_mtu = true;
            for (const Iface* p : b->ports) b->vlan_mtu &= p->nic->vlan_mtu;
        }
        bond_select(master);
        restore_address(port);
        if (port->restore_mac) port->link = false;
        if (!port->use_dhcp) port->mtu4 = port->saved_mtu4;
        port->mtu6 = port->saved_mtu6;
        iface_set_up(port, port->was_up);
        return abi::kErrOk;
    }
    if (port->vlans || port->master || port->ports || port->bond_master || port->restore_mac) return abi::kErrBusy;
    // Isolated drivers currently report process presence instead of carrier.
    if (nic->bus == NicBus::kIsolated || !nic->link_up || (!nic->set_mac && !nic->set_promisc))
        return abi::kErrNotImpl;
    if (b->lacp && (!nic->link_mode || port->unit >= 65535)) return abi::kErrNotImpl;
    if (master->vlans && !nic->vlan_mtu && b->vlan_mtu) return abi::kErrInval;
    if (port->mtu < master->mtu) return abi::kErrInval;
    if (!b->ports.reserve(b->ports.size() + 1)) return abi::kErrNoMem;

    // Use a separate local address so releasing the first port never duplicates it.
    if (!b->initialized) {
        __builtin_memcpy(b->mac, port->mac, 6);
        b->mac[0] = (b->mac[0] | 2u) & 0xfeu;
        b->mac[5] ^= 0x80u;
        for (const Iface* i : g_ifaces)
            if (!__builtin_memcmp(i->mac, b->mac, 6)) return abi::kErrBusy;
    }
    if (!__builtin_memcmp(port->mac, b->mac, 6)) return abi::kErrBusy;
    const int32_t rc = nic->set_mac ? nic->set_mac(nic, b->mac)
                                    : iface_promisc(port, true);
    if (rc != abi::kErrOk) {
        if (nic->set_mac && rc != abi::kErrNotImpl) {
            restore_address(port);
            if (port->restore_mac) port->link = false;
        }
        return rc;
    }
    if (!nic->set_mac) port->restore_filter = false;
    __builtin_memcpy(master->mac, b->mac, 6);
    b->vlan_mtu &= nic->vlan_mtu;
    b->initialized = true;
    port->was_up = port->up;
    port->saved_mtu4 = port->mtu4;
    port->saved_mtu6 = port->mtu6;
    iface_set_up(port, false);
    port->bond_tx_frames = port->bond_tx_bytes = 0;
    port->bond_master = master;
    b->ports.push(port);
    port->link = nic->link_up(nic);
    bond_select(master);
    return abi::kErrOk;
}

} // namespace net
