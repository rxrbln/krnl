// IEEE 802.1AX slow protocols, LACP version 1 and Marker responder
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"

namespace net {
namespace {

constexpr uint8_t kSlow[6] = {1, 0x80, 0xc2, 0, 0, 2};
constexpr uint8_t kActive = 1, kShort = 2, kAggregate = 4, kSync = 8, kCollect = 16,
                  kDistribute = 32, kDefault = 64, kExpired = 128;
constexpr uint32_t kFast = 1000, kSlowPeriod = 30000, kWait = 2000;
constexpr size_t kFrame = 124; // Ethernet header and 110-byte slow protocol payload

void header(uint8_t* f, const Iface* port, uint8_t subtype) {
    __builtin_memcpy(f, kSlow, 6);
    __builtin_memcpy(f + 6, port->mac, 6);
    wr_be16(f + 12, 0x8809);
    f[14] = subtype;
    f[15] = 1;
}

void put_info(uint8_t* tlv, uint8_t type, const LacpInfo& info) {
    tlv[0] = type;
    tlv[1] = 20;
    __builtin_memcpy(tlv + 2, info.id, 14);
    tlv[16] = info.state;
}

void send_lacpdu(Iface* port, const LacpInfo& actor) {
    uint8_t f[kFrame]{};
    header(f, port, 1);
    put_info(f + 16, 1, actor);
    put_info(f + 36, 2, port->lacp.partner);
    f[56] = 3;
    f[57] = 16;
    port_tx(port, f, sizeof(f));
}

void transmit(Iface* port) {
    LacpPort& l = port->lacp;
    if (port->bond_master->bond->passive && !(l.partner.state & kActive)) return;
    if (due(l.periodic)) l.pending = true;
    if (l.pending && due(l.tx_after)) {
        send_lacpdu(port, l.actor);
        l.pending = false;
        l.tx_after = g_now + 334; // at most three LACPDUs per second
        l.periodic = g_now + ((l.partner.state & kShort) ? kFast : kSlowPeriod);
    }
    wake_at(l.pending ? l.tx_after : l.periodic);
}

// An operational key identifies a speed class within this bond's system ID.
uint16_t key(const Iface* port) {
    if (!port->link || !port->bond_master->up) return 0;
    const LinkMode mode = port->nic->link_mode(port->nic);
    if (!mode.full_duplex) return 0;
    constexpr uint32_t speeds[] = {10, 100, 1000, 2500, 5000, 10000, 25000, 40000, 50000, 100000};
    for (uint16_t i = 0; i < sizeof(speeds) / sizeof(*speeds); ++i)
        if (mode.mbps == speeds[i]) return i + 1;
    return 0;
}

void receive_timer(Iface* port) {
    LacpPort& l = port->lacp;
    const uint16_t oper = key(port);
    if (oper != rd_be16(l.actor.id + 8)) {
        l = {};
        if (!oper) return;
        wr_be16(l.actor.id, 32768);
        __builtin_memcpy(l.actor.id + 2, port->bond_master->mac, 6);
        wr_be16(l.actor.id + 8, oper);
        wr_be16(l.actor.id + 10, 32768);
        wr_be16(l.actor.id + 12, port->unit + 1);
        l.rx = LacpRx::kExpired;
        l.partner.state = kShort;
        l.expires = g_now + 3 * kFast;
        l.periodic = l.tx_after = g_now;
    }
    if (l.rx != LacpRx::kCurrent && l.rx != LacpRx::kExpired) return;
    if (due(l.expires)) {
        l.matched = false;
        if (l.rx == LacpRx::kExpired) {
            l.rx = LacpRx::kDefaulted;
            l.partner = {};
            l.partner.state = kShort;
            return;
        }
        l.rx = LacpRx::kExpired;
        l.partner.state = (l.partner.state & ~kSync) | kShort;
        l.expires = g_now + 3 * kFast;
    }
    wake_at(l.expires);
}

bool candidate(const LacpPort& l) {
    return l.rx == LacpRx::kCurrent && (l.partner.state & kAggregate);
}

// Prefer a synchronized peer, then an accurate reflection of our actor.
// Keep the existing group on ties, including when another switch comes up.
unsigned preference(const LacpPort& l) {
    if (!l.matched) return 0;
    if (!(l.partner.state & kSync)) return 1;
    return (l.actor.state & kDistribute) ? 3 : 2;
}

bool compatible(const LacpPort& a, const LacpPort& b) {
    return candidate(a) && rd_be16(a.actor.id + 8) == rd_be16(b.actor.id + 8) &&
           !__builtin_memcmp(a.partner.id, b.partner.id, 10); // system priority, MAC and key
}

void mux(Iface* port, bool selected) {
    LacpPort& l = port->lacp;
    if (l.rx == LacpRx::kDisabled) return;
    const Bond* b = port->bond_master->bond;
    uint8_t state = kAggregate | (b->passive ? 0 : kActive) | (b->fast ? kShort : 0);
    if (l.rx == LacpRx::kExpired) state |= kExpired;
    if (l.rx == LacpRx::kDefaulted) state |= kDefault;
    if (selected && !l.attached) l.attach_at = g_now + kWait;
    l.attached = selected;
    if (selected && !due(l.attach_at)) wake_at(l.attach_at);
    else if (selected) {
        state |= kSync;
        if (l.matched && (l.partner.state & kSync)) {
            state |= kCollect;
            if (l.partner.state & kCollect) state |= kDistribute;
        }
    }
    if (state != l.actor.state) l.pending = true;
    l.actor.state = state;
    transmit(port);
}

} // namespace

void lacp_withdraw(Iface* port) {
    const LacpPort& l = port->lacp;
    if (!port->link || !(l.actor.state & kSync)) return;
    // No periodic transmission follows detach. Advertise the detached mux
    // before clearing the partner view or restoring the receive address.
    LacpInfo actor = l.actor;
    actor.state &= ~(kSync | kCollect | kDistribute);
    send_lacpdu(port, actor);
}

bool lacp_collecting(const Iface* port) { return port->lacp.actor.state & kCollect; }

Iface* lacp_tx_port(const Bond* b, const uint8_t* frame, size_t len, BondFlow saved) {
    if (!b->selected || b->distributing == 1) return b->selected;
    const uint32_t flow = saved.valid ? saved.hash : bond_flow(b->hash, frame, len);
    Iface* best = nullptr;
    uint32_t highest = 0;
    for (Iface* p : b->ports) {
        if (!(p->lacp.actor.state & kDistribute)) continue;
        const uint32_t score = bond_score(flow, p->unit);
        if (!best || score > highest) best = p, highest = score;
    }
    return best;
}

void lacp_update(Iface* master) {
    Bond* b = master->bond;
    Iface* anchor = nullptr;
    for (Iface* p : b->ports) {
        receive_timer(p);
        const LacpPort& l = p->lacp;
        if (!candidate(l)) continue;
        if (!anchor || preference(l) > preference(anchor->lacp) ||
            (preference(l) == preference(anchor->lacp) && p == b->selected)) anchor = p;
    }
    Iface* next = nullptr;
    b->distributing = 0;
    for (Iface* p : b->ports) {
        LacpPort& l = p->lacp;
        bool selected = anchor && compatible(l, anchor->lacp);
        if (selected) {
            // Never collect twice from the same remote port.
            for (Iface* other : b->ports) {
                const LacpPort& peer = other->lacp;
                if (other == p || !compatible(peer, l) ||
                    rd_be16(peer.partner.id + 12) != rd_be16(l.partner.id + 12)) continue;
                if (peer.matched != l.matched ? peer.matched : other->unit < p->unit) {
                    selected = false;
                    break;
                }
            }
        }
        mux(p, selected);
        if (l.actor.state & kDistribute) {
            ++b->distributing;
            if (!next || p == b->selected) next = p;
        }
    }
    if (b->distributing < b->min_links) next = nullptr;
    if (next == b->selected) return;
    b->selected = next;
    b->rx_ring_size = next ? next->nic->rx_ring_size : 0;
    bond_changed(master, next != nullptr);
}

void lacp_input(Iface* port, const uint8_t* f, size_t len) {
    LacpPort& l = port->lacp;
    if (l.rx == LacpRx::kDisabled || len < kFrame || __builtin_memcmp(f, kSlow, 6) || f[15] != 1) return;
    if (f[14] == 2) {
        if (f[16] != 1 || f[17] != 16 || f[32] || f[33]) return;
        uint8_t response[kFrame]{};
        header(response, port, 2);
        __builtin_memcpy(response + 16, f + 16, 16);
        response[16] = 2;
        port_tx(port, response, sizeof(response));
        return;
    }
    if (f[14] != 1 || f[16] != 1 || f[17] != 20 || f[36] != 2 || f[37] != 20 ||
        f[56] != 3 || f[57] != 16 || f[72] || f[73]) return;
    const uint8_t zero[6]{};
    if ((f[20] & 1) || !__builtin_memcmp(f + 20, zero, 6) ||
        !__builtin_memcmp(f + 20, port->bond_master->mac, 6) || !rd_be16(f + 30)) return;
    if (port->bond_master->bond->passive && !(f[32] & kActive)) {
        l.rx = LacpRx::kDefaulted;
        l.partner = {};
        l.matched = false;
        return lacp_update(port->bond_master);
    }
    if (__builtin_memcmp(l.partner.id, f + 18, 14)) {
        l.attached = false;
        l.actor.state &= ~(kSync | kCollect | kDistribute);
        l.pending = true;
    }
    // A repeated PDU refreshes the timeout without triggering a reply loop.
    if (l.partner.state != f[32]) l.pending = true;
    __builtin_memcpy(l.partner.id, f + 18, 14);
    l.partner.state = f[32];
    l.matched = !__builtin_memcmp(l.actor.id, f + 38, 14) && (f[52] & kAggregate);
    if (!l.matched || ((f[52] ^ l.actor.state) & (kActive | kShort | kSync))) l.pending = true;
    l.rx = LacpRx::kCurrent;
    l.expires = g_now + 3 * (port->bond_master->bond->fast ? kFast : kSlowPeriod);
    lacp_update(port->bond_master);
}

void lacp_status(const Iface* master, Text& t) {
    const Bond* b = master->bond;
    t.str("  lacp ").str(b->passive ? "passive " : "active ").str(b->fast ? "fast" : "slow")
     .str(" hash ").str(b->hash == BondHash::kLayer2 ? "layer2" : b->hash == BondHash::kLayer23 ? "layer2+3" : "layer3+4")
     .str(" minlinks ").num(b->min_links).str(" tx");
    if (!b->selected) t.str(" none");
    else for (const Iface* p : b->ports) if (p->lacp.actor.state & kDistribute) t.str(" ").str(p->name);
    t.str("\n");
    for (const Iface* p : b->ports) {
        const LacpPort& l = p->lacp;
        t.str("  ").str(p->name).str(" ");
        if (l.rx == LacpRx::kDisabled) t.str("disabled");
        else if (l.rx == LacpRx::kExpired) t.str("expired");
        else if (l.rx == LacpRx::kDefaulted) t.str("defaulted");
        else t.str("partner ").mac(l.partner.id + 2).str(" key ").num(rd_be16(l.partner.id + 8))
              .str(" port ").num(rd_be16(l.partner.id + 12));
        if (l.actor.state & kSync) t.str(" synchronized");
        if (l.actor.state & kCollect) t.str(" collecting");
        if (l.actor.state & kDistribute) t.str(" distributing");
        t.str(" data tx ").num(p->bond_tx_frames).str(" frames ").num(p->bond_tx_bytes).str(" bytes\n");
    }
}

} // namespace net
