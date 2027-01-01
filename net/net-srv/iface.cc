// Network interfaces, link layer addressing (ARP) and the neighbour table
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/pci_client.h"
#include "common/klog.h"
#include "net.h"

namespace net {

Vec<Iface*> g_ifaces;

namespace {

uint32_t bnx2_retry_at, bnx2_deadline;
bool bnx2_pending;

constexpr uint16_t kTypeIp4 = 0x0800, kTypeArp = 0x0806, kTypeIp6 = 0x86DD;
constexpr uint32_t kLinkPoll = 500, kRetry = 1000, kFresh = 60000, kIdle = 600000;
constexpr uint8_t kTries = 3;
constexpr size_t kMaxQueued = 256u * 1024u; // per unresolved neighbour
constexpr size_t kMaxNeighs = 1024u;
constexpr uint8_t kBroadcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct Neigh {
    Iface* ifc = nullptr;
    Ip ip;
    uint8_t mac[6]{};
    bool resolved = false;
    uint8_t tries = 0;      // requests sent since the last answer was due
    uint32_t at = 0;        // next request
    uint32_t confirmed = 0;
    uint32_t used = 0;
    Packet *head = nullptr, *tail = nullptr;
    size_t queued = 0;
};

Vec<Neigh*> g_neighs;
Packet *g_loop_head = nullptr, *g_loop_tail = nullptr;

void send_frame(Iface* ifc, uint8_t* frame, size_t len, const uint8_t* dst, uint16_t type, BondFlow flow = {}) {
    __builtin_memcpy(frame, dst, 6);
    __builtin_memcpy(frame + 6, ifc->mac, 6);
    wr_be16(frame + 12, type);
    while (len < kMinFrame) frame[len++] = 0;
    if (ifc->bridges()) return bridge_output(ifc, frame, len);
    iface_output(ifc, frame, len, flow);
}

bool send_frame_iov(Iface* ifc, uint8_t* frame_hdr, size_t hdr_len,
                    const uint8_t* p1, size_t len1, const uint8_t* p2, size_t len2,
                    const uint8_t* dst, uint16_t type, const TxOffload* offload) {
    __builtin_memcpy(frame_hdr, dst, 6);
    __builtin_memcpy(frame_hdr + 6, ifc->mac, 6);
    wr_be16(frame_hdr + 12, type);
    size_t total = hdr_len + len1 + len2;
    if (total < kMinFrame) {
        if (len1) { copy_bytes(frame_hdr + hdr_len, p1, len1); hdr_len += len1; p1 = nullptr; len1 = 0; }
        if (len2) { copy_bytes(frame_hdr + hdr_len, p2, len2); hdr_len += len2; p2 = nullptr; len2 = 0; }
        // Some NICs (including QEMU e1000e) derive the transport length
        // from the padded frame. Finish the seeded checksum before padding.
        if (offload && (offload->flags & TxOffload::kCsumL4) &&
            static_cast<size_t>(offload->csum_start) + offload->csum_offset + 2u <= total) {
            uint8_t* l4 = frame_hdr + offload->csum_start;
            uint16_t sum = csum_end(csum_add(0, l4, total - offload->csum_start));
            if (!sum && (offload->flags & TxOffload::kUdp)) sum = 0xffffu;
            csum_store(l4 + offload->csum_offset, sum);
            offload = nullptr;
        }
        while (hdr_len < kMinFrame) frame_hdr[hdr_len++] = 0;
        total = kMinFrame;
    }
    const bool queued = ifc->nic->tx_frame_iov(ifc->nic, g_ring, frame_hdr, hdr_len, p1, len1, p2, len2, offload);
    if (queued) {
        ++ifc->tx_frames;
        ifc->tx_bytes += total;
    }
    return queued;
}

// A request without `to` is broadcast; `src` may be unspecified.
void send_arp(Iface* ifc, uint16_t op, const Ip& src, const uint8_t* to, const Ip& target) {
    alignas(8) uint8_t f[kMinFrame]{};
    uint8_t* a = f + kEthHdr;
    wr_be16(a, 1);
    wr_be16(a + 2, kTypeIp4);
    a[4] = 6, a[5] = 4;
    wr_be16(a + 6, op);
    __builtin_memcpy(a + 8, ifc->mac, 6);
    __builtin_memcpy(a + 14, src.b + 12, 4);
    if (to) __builtin_memcpy(a + 18, to, 6);
    __builtin_memcpy(a + 24, target.b + 12, 4);
    send_frame(ifc, f, kEthHdr + 28, to ? to : kBroadcastMac, kTypeArp);
}

void solicit(Neigh* n) {
    ++n->tries;
    n->at = g_now + kRetry;
    wake_at(n->at);
    const uint8_t* to = n->resolved ? n->mac : nullptr;
    if (!n->ip.v4()) return ndp_solicit(n->ifc, n->ip, to);
    Hop hop;
    if (route_find(n->ip, ip4(0), n->ifc, &hop)) send_arp(n->ifc, 1, hop.src, to, n->ip);
}

Neigh* find(const Iface* ifc, const Ip& ip) {
    for (size_t i = 0; i < g_neighs.size(); ++i) {
        Neigh* n = g_neighs[i];
        if (n->ifc != ifc || !(n->ip == ip)) continue;
        if (i) g_neighs[i] = g_neighs[i / 2], g_neighs[i / 2] = n; // busy neighbours move to the front
        return n;
    }
    return nullptr;
}

void forget(size_t i, bool report);

Neigh* add(Iface* ifc, const Ip& ip) {
    if (g_neighs.size() >= kMaxNeighs) {
        size_t victim = 0;
        for (size_t i = 1; i < g_neighs.size(); ++i) {
            const Neigh* a = g_neighs[i];
            const Neigh* b = g_neighs[victim];
            if (!a->resolved && b->resolved) victim = i;
            else if (a->resolved == b->resolved && static_cast<int32_t>(a->used - b->used) < 0) victim = i;
        }
        forget(victim, false);
    }
    Neigh* n = make<Neigh>();
    if (!n || !g_neighs.push(n)) {
        destroy(n);
        return nullptr;
    }
    n->ifc = ifc;
    n->ip = ip;
    n->used = g_now;
    return n;
}

void forget(size_t i, bool report) {
    Neigh* n = g_neighs[i];
    g_neighs[i] = g_neighs.back();
    g_neighs.pop();
    while (Packet* p = n->head) {
        n->head = p->next;
        if (report) ip_undeliverable(p->frame + kEthHdr, p->len);
        usr::free(p);
    }
    destroy(n);
}

bool valid_unicast_mac(const uint8_t mac[6]) {
    if (mac[0] & 1u) return false;
    return (mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]) != 0;
}

void arp_input(Iface* ifc, const uint8_t* a, size_t len) {
    if (len < 28 || rd_be16(a) != 1 || rd_be16(a + 2) != kTypeIp4 || a[4] != 6 || a[5] != 4) return;
    const uint16_t op = rd_be16(a + 6);
    const Ip sender = ip_from(a + 14, true), target = ip_from(a + 24, true);
    const uint8_t* mac = a + 8;
    if (!valid_unicast_mac(mac) || sender.multicast() || sender.broadcast() || sender.loopback()) return;
    const bool ours = !target.any() && iface_of(target) == ifc;
    const bool solicited_reply = (op == 2 && ours);
    if (!sender.any()) neigh_learn(ifc, sender, mac, solicited_reply, ours, solicited_reply);
    if (op == 1 && ours) send_arp(ifc, 2, target, mac, sender);
}

void local_input(Iface* ifc, const uint8_t* f, size_t len, bool csum_ok) {
    if (len <= kEthHdr || !ifc->online()) return;
    const bool group = f[0] & 1u;
    if (!group && __builtin_memcmp(f, ifc->mac, 6) != 0) return;
    const uint16_t type = rd_be16(f + 12);
    if (type == kTypeArp) arp_input(ifc, f + kEthHdr, len - kEthHdr);
    else if (type == kTypeIp4 || type == kTypeIp6) ip_input(ifc, f + kEthHdr, len - kEthHdr, group, csum_ok);
}

void frame_input(Iface* ifc, const uint8_t* f, size_t len, bool csum_ok) {
    ++ifc->rx_frames;
    ifc->rx_bytes += len;
    if (ifc->captures) capture_packet(ifc, f, len, abi::CaptureDirection::kRx);
    if (len <= kEthHdr) return;
    if (Iface* master = ifc->bond_master) {
        if (master->bond->lacp && rd_be16(f + 12) == 0x8809) return lacp_input(ifc, f, len);
        const bool receive = master->bond->lacp ? lacp_collecting(ifc) : master->bond->selected == ifc;
        if (receive && master->online()) frame_input(master, f, len, csum_ok);
        return;
    }
    Iface* const sw = ifc->master ? ifc->master : ifc;
    if (rd_be16(f + 12) == 0x8100 && !ifc->master && !ifc->ports) return vlan_input(ifc, f, len);
    if (sw->bridges() && !bridge_forward(sw, f, len, nullptr, ifc)) return;
    if (sw != ifc) {
        ++sw->rx_frames;
        sw->rx_bytes += len;
        if (sw->captures) capture_packet(sw, f, len, abi::CaptureDirection::kRx);
    }
    local_input(sw, f, len, csum_ok);
}

void flush_neighs(const Iface* ifc) {
    for (size_t i = g_neighs.size(); i-- > 0;) if (g_neighs[i]->ifc == ifc) forget(i, false);
}


void check_link(Iface* ifc) {
    if (!due(ifc->link_at)) return wake_at(ifc->link_at);
    ifc->link_at = g_now + kLinkPoll;
    wake_at(ifc->link_at);
    if (ifc->restore_filter && ifc->nic->set_promisc(ifc->nic, g_ring, false) == abi::kErrOk)
        ifc->restore_filter = false;
    if (ifc->restore_mac && ifc->nic->set_mac(ifc->nic, ifc->mac) == abi::kErrOk)
        ifc->restore_mac = false;
    const bool link = !ifc->restore_mac && (!ifc->nic->link_up || ifc->nic->link_up(ifc->nic));
    if (link == ifc->link) return;
    ifc->link = link;
    if (ifc->bond_master) bond_select(ifc->bond_master);
    else if (ifc->up) link_changed(ifc);
}

void neigh_timers() {
    for (size_t i = g_neighs.size(); i-- > 0;) {
        if (i >= g_neighs.size()) continue;
        Neigh* n = g_neighs[i];
        if (!n->tries) {
            if (g_now - n->used > kIdle) forget(i, false);
        } else if (!due(n->at)) {
            wake_at(n->at);
        } else if (n->tries < kTries) {
            solicit(n);
        } else {
            forget(i, true);
        }
    }
}

void addr_timers(Iface* ifc) {
    for (size_t i = ifc->addrs.size(); i-- > 0;) {
        const IfAddr& a = ifc->addrs[i];
        if (!a.expires) continue;
        if (due(a.until)) iface_del_addr(ifc, Ip(a.ip));
        else wake_at(a.until);
    }
}

void new_iface(NicDev* nic) {
    Iface* ifc = make<Iface>();
    if (!ifc || !g_ifaces.push(ifc)) {
        destroy(ifc);
        release_nic(g_ring, nic);
        return;
    }
    ifc->nic = nic;
    ifc->kind = nic->wwan ? IfKind::kWwan : nic->wifi ? IfKind::kWifi : IfKind::kWired;
    auto used = [&](uint32_t unit) {
        for (const Iface* o : g_ifaces) if (o != ifc && o->kind == ifc->kind && o->unit == unit) return true;
        return false;
    };
    while (used(ifc->unit)) ++ifc->unit;
    const size_t n = usr::append_str(ifc->name, 0, nic->wwan ? "wwan" : nic->wifi ? "wlan" : "eth");
    ifc->name[usr::append_uint(ifc->name, n, ifc->unit)] = '\0';
    __builtin_memcpy(ifc->mac, nic->mac, 6);
    if (nic->raw_ip) ifc->use_dhcp = false;
    ifc->mtu = ifc->mtu4 = ifc->mtu6 = nic->mtu;
    ifc->created = ifc->link_at = g_now;
    check_link(ifc);
    if (nic->wwan) wwan_sync(ifc);
}

bool poll_nic(Iface* ifc) {
    NicDev* nic = ifc->nic;
    const uint32_t budget = nic->rx_ring_size < 16 ? 16 : nic->rx_ring_size;
    const volatile uint8_t* f = nullptr;
    uint32_t len = 0, token = 0, n = 0;
    nic_mb();
    for (; n < budget && nic->rx_pop(nic, &f, &len, &token); ++n) {
        const bool csum_ok = nic->rx_csum_ok;
        if (nic->wifi && nic->link_up && !ifc->link && nic->link_up(nic)) {
            ifc->link_at = g_now;
            check_link(ifc);
        }
        if (f) {
            if (nic->raw_ip) {
                if (ifc->online()) {
                    ++ifc->rx_frames;
                    ifc->rx_bytes += len;
                    if (len && (f[0] >> 4) == 6) ++ifc->rx6;
                    if (ifc->captures) capture_packet(ifc, const_cast<const uint8_t*>(f), len, abi::CaptureDirection::kRx);
                    ip_input(ifc, const_cast<const uint8_t*>(f), len, false, csum_ok);
                }
            } else {
                frame_input(ifc, const_cast<const uint8_t*>(f), len, csum_ok);
            }
        }
        nic->rx_repost(nic, token);
    }
    if (n && nic->rx_kick) nic->rx_kick(nic);
    if ((nic->wifi || nic->wwan) && nic->link_up && nic->link_up(nic) != ifc->link) {
        ifc->link_at = g_now;
        check_link(ifc);
    }
    if (n) ifc->active = g_now;
    return n == budget;
}

// Packets the stack sent to itself; answers to them wait for the next round.
bool poll_loopback() {
    Packet* p = g_loop_head;
    g_loop_head = g_loop_tail = nullptr;
    while (p) {
        Packet* next = p->next;
        ++g_ifaces[0]->rx_frames;
        g_ifaces[0]->rx_bytes += p->len;
        if (g_ifaces[0]->captures) capture_packet(g_ifaces[0], p->frame + kEthHdr, p->len, abi::CaptureDirection::kLoopback);
        ip_input(g_ifaces[0], p->frame + kEthHdr, p->len, false);
        usr::free(p);
        p = next;
    }
    return g_loop_head != nullptr;
}

} // namespace

void link_changed(Iface* ifc) {
    if (ifc->vlans) vlan_link(ifc);
    flush_neighs(ifc);
    if (!ifc->online()) {
        dhcp6_stop(ifc, false);
        iface_drop(ifc, Origin::kRouter);
        if (ifc->kind == IfKind::kWwan) {
            iface_drop(ifc, Origin::kPeer);
            ifc->dns.clear();
        }
        ifc->mtu6 = ifc->mtu;
        ifc->slaac = false;
        ifc->ra_managed = false;
        ifc->ra_other = false;
        ifc->rs_left = 0;
        return;
    }
    if (ifc->kind == IfKind::kWwan) {
        ifc->wwan_ip_gen = 0;
        wwan_sync(ifc);
    }
    if (ifc->ether()) {
        Ip ll;
        ll.b[0] = 0xFE, ll.b[1] = 0x80;
        (void)iface_add_addr(ifc, ndp_eui64(ll, ifc->mac), 64, Origin::kKernel, kForever);
        for (const IfAddr& a : ifc->addrs) if (a.ip.v4()) send_arp(ifc, 1, a.ip, nullptr, a.ip);
        ifc->rs_left = ndp_accepts_ra(ifc) ? kTries : 0;
        ifc->rs_at = g_now;
        if (ifc->use_dhcp) dhcp_start(ifc);
        if (ifc->use_dhcp6) dhcp6_start(ifc);
        if (ndp_ra_enabled(ifc)) {
            Ip all_routers;
            all_routers.b[0] = 0xFF, all_routers.b[1] = 0x02, all_routers.b[15] = 2;
            ndp_report_group(ifc, all_routers);
            ndp_ra_notify(ifc);
        }
    }
    wake_at(g_now);
}

void wwan_sync(Iface* ifc) {
    if (!ifc || !ifc->nic || !ifc->nic->wwan || !ifc->nic->wwan->status) return;
    WwanStatus st{};
    if (!ifc->nic->wwan->status(ifc->nic, &st)) return;
    if (ifc->nic->link_up) {
        const bool link = ifc->nic->link_up(ifc->nic);
        if (link != ifc->link) {
            ifc->link = link;
            if (ifc->up) link_changed(ifc);
        }
    }
    if (st.ip.generation == ifc->wwan_ip_gen) return;
    ifc->wwan_ip_gen = st.ip.generation;
    iface_drop(ifc, Origin::kPeer);
    ifc->dns.clear();
    if (!ifc->online()) return;
    if (st.ip.has_v4) {
        const Ip addr = ip_from(st.ip.v4_addr, true);
        const uint8_t pfx = static_cast<uint8_t>(kV4Bits + (st.ip.v4_prefix <= 32u ? st.ip.v4_prefix : 32u));
        (void)iface_add_addr(ifc, addr, pfx, Origin::kPeer, kForever);
        const Ip gw = st.ip.has_v4_gw ? ip_from(st.ip.v4_gw, true) : Ip{};
        (void)route_add(ip4(0), kV4Bits, gw, ifc, ifc->metric(), Origin::kPeer, kForever);
        for (uint8_t k = 0; k < st.ip.v4_dns_count && k < 2u; ++k) (void)ifc->dns.push(ip_from(st.ip.v4_dns[k], true));
        if (st.ip.v4_mtu >= 576u && st.ip.v4_mtu <= ifc->mtu) ifc->mtu4 = st.ip.v4_mtu;
    }
    if (st.ip.has_v6) {
        const Ip addr = ip_from(st.ip.v6_addr, false);
        const uint8_t pfx = st.ip.v6_prefix <= 128u ? st.ip.v6_prefix : 64u;
        (void)iface_add_addr(ifc, addr, pfx, Origin::kPeer, kForever);
        const Ip gw = st.ip.has_v6_gw ? ip_from(st.ip.v6_gw, false) : Ip{};
        (void)route_add(Ip{}, 0u, gw, ifc, ifc->metric(), Origin::kPeer, kForever);
        for (uint8_t k = 0; k < st.ip.v6_dns_count && k < 2u; ++k) (void)ifc->dns.push(ip_from(st.ip.v6_dns[k], false));
        if (st.ip.v6_mtu >= 1280u && st.ip.v6_mtu <= ifc->mtu) ifc->mtu6 = st.ip.v6_mtu;
    }
}

void iface_input(Iface* ifc, const uint8_t* frame, size_t len) { local_input(ifc, frame, len, false); }
void iface_frame_input(Iface* ifc, const uint8_t* frame, size_t len) { frame_input(ifc, frame, len, false); }

void iface_output(Iface* ifc, uint8_t* frame, size_t len, BondFlow flow) {
    if (ifc->parent) {
        uint8_t* const tagged = vlan_tag(ifc, frame, len);
        if (!tagged) return;
        ++ifc->tx_frames;
        ifc->tx_bytes += len;
        if (ifc->captures) capture_packet(ifc, frame, len, abi::CaptureDirection::kTx);
        frame = tagged;
        ifc = ifc->parent;
        len += 4;
    }
    ++ifc->tx_frames;
    ifc->tx_bytes += len;
    if (ifc->captures) capture_packet(ifc, frame, len, abi::CaptureDirection::kTx);
    if (ifc->vdev) return vdev_l2_tx(ifc, frame, len);
    if (flow.valid) bond_tx(ifc->bond, frame, len, flow);
    else ifc->nic->tx_frame(ifc->nic, g_ring, frame, len);
}

// Only the first and last users change the device. A failed reset must
// never extend the lifetime of a reader or expose extra frames to its peers.
int32_t iface_promisc(Iface* ifc, bool on) {
    if (ifc->kind == IfKind::kTap || ifc->kind == IfKind::kVeth) {
        if (on) ++ifc->promisc_readers;
        else if (ifc->promisc_readers) --ifc->promisc_readers;
        return abi::kErrOk;
    }
    if (!ifc->nic || !ifc->nic->set_promisc) return abi::kErrNotImpl;
    if (on ? ifc->promisc_readers == 0 : ifc->promisc_readers == 1) {
        const int32_t rc = ifc->nic->set_promisc(ifc->nic, g_ring, on);
        if (on && rc == abi::kErrNotImpl) return rc; // the receive filter did not change
        ifc->restore_filter = rc != abi::kErrOk;
        if (on && rc != abi::kErrOk) return rc;
        ifc->promisc_readers = on;
        return rc;
    }
    ifc->promisc_readers += on ? 1 : -1;
    return abi::kErrOk;
}

Packet* keep_packet(const uint8_t* pkt, size_t len, BondFlow flow) {
    const size_t room = kEthHdr + len < kMinFrame ? kMinFrame : kEthHdr + len;
    auto* p = static_cast<Packet*>(usr::malloc(sizeof(Packet) + room));
    if (!p) return nullptr;
    p->next = nullptr;
    p->len = len;
    p->flow = flow;
    copy_bytes(p->frame, pkt - kEthHdr, kEthHdr + len);
    return p;
}

void bond_changed(Iface* master, bool carrier) {
    const bool changed = master->link != carrier;
    master->link = carrier;
    if (!master->up) return;
    if (changed) return link_changed(master);
    // Move the switch's forwarding entry without restarting DHCP or dropping routes.
    const auto announce = [](Iface* i) {
        if (!i->online()) return;
        for (const IfAddr& a : i->addrs) {
            if (a.ip.v4()) send_arp(i, 1, a.ip, nullptr, a.ip);
            else ndp_report(i, a.ip);
        }
    };
    announce(master);
    for (Iface* i = master->vlans; i; i = i->vlan_next) announce(i);
}

bool ifaces_init() {
    Iface* lo = make<Iface>();
    if (!lo || !g_ifaces.push(lo)) return false;
    usr::append_str(lo->name, 0, "lo");
    lo->kind = IfKind::kLoopback;
    lo->mtu = lo->mtu4 = lo->mtu6 = 65535;
    lo->link = true;
    lo->use_dhcp = false;
    Ip one;
    one.b[15] = 1;
    return iface_add_addr(lo, ip4(0x7F000001u), kV4Bits + 8, Origin::kKernel, kForever) &&
           iface_add_addr(lo, one, 128, Origin::kKernel, kForever);
}

static void discover(const char* pci_slot, bool retry) {
    Vec<NicDev*> nics;
    for (const Iface* i : g_ifaces) if (i->nic && !i->bond && !nics.push(i->nic)) return;
    const size_t known = nics.size();
    const bool pending = retry ? retry_bnx2(g_ring, g_pid, nics) : probe_nics(g_ring, g_pid, nics, pci_slot);
    if (!pci_slot) {
        bnx2_pending = pending;
        if (pending) {
            if (!retry) bnx2_deadline = g_now + 30000;
            bnx2_retry_at = g_now + 500;
            wake_at(bnx2_retry_at);
        }
    }
    for (size_t i = known; i < nics.size(); ++i) new_iface(nics[i]);
}

void scan_nics(const char* pci_slot) {
    discover(pci_slot, false);
}

void check_hotplug() {
    if (bnx2_pending) {
        if (due(bnx2_deadline)) {
            bnx2_pending = false;
            usr::KlogLine(g_ring).s("bnx2: missing /lib/firmware/bnx2 firmware, install and rescan");
        } else if (due(bnx2_retry_at)) discover(nullptr, true);
        else wake_at(bnx2_retry_at);
    }
    for (size_t i = g_ifaces.size(); i-- > 0;) {
        NicDev* nic = g_ifaces[i]->nic;
        if (nic && nic->removed && nic->removed(nic)) (void)iface_remove(g_ifaces[i]);
    }
    Vec<NicDev*> nics;
    probe_usb_nics(g_ring, nics);
    for (NicDev* n : nics) new_iface(n);
}

bool iface_remove(Iface* ifc) {
    if (ifc->loopback()) return false;
    if (ifc->bond_master) {
        ifc->link = false; // The device is gone. Do not send a withdrawal.
        ifc->was_up = false;
        (void)bond_port(ifc->bond_master, ifc, false);
    }
    dhcp_stop(ifc);
    dhcp6_stop(ifc, true);
    dhcp6_detach(ifc);
    ndp_ra_stop(ifc);
    vlan_detach(ifc);
    dhcp_free(ifc);
    dhcp6_free(ifc);
    ndp_ra_free(ifc);
    tcp_detach(ifc);
    udp_detach(ifc);
    capture_detach(ifc);
    port_detach(ifc);
    bridge_free(ifc);
    ip_detach(ifc);
    flush_neighs(ifc);
    route_drop(ifc, nullptr);
    wg_detach(ifc);
    wg_free(ifc);
    vdev_detach(ifc);
    if (ifc->bond) {
        if (ifc->bond->lacp && ifc->up)
            for (Iface* port : ifc->bond->ports) lacp_withdraw(port);
        ifc->up = false;
        while (!ifc->bond->ports.empty()) (void)bond_port(ifc, ifc->bond->ports[0], false);
        destroy(ifc->bond);
    } else if (ifc->nic) release_nic(g_ring, ifc->nic);
    for (size_t i = 0; i < g_ifaces.size(); ++i) {
        if (g_ifaces[i] != ifc) continue;
        for (size_t k = i + 1; k < g_ifaces.size(); ++k) g_ifaces[k - 1] = g_ifaces[k];
        g_ifaces.pop();
        break;
    }
    destroy(ifc);
    return true;
}

Iface* iface_named(const char* s, size_t n) {
    for (Iface* i : g_ifaces) {
        if (word_is(s, n, i->name)) return i;
        if (!i->nic || i->nic->bus != NicBus::kPci) continue;
        char row[8];
        usr::pci_format_bdf(row, i->nic->unit);
        if (n == 7 && __builtin_memcmp(row, s, 7) == 0) return i;
    }
    return nullptr;
}

Iface* iface_of(const Ip& ip) {
    if (ip.loopback()) return g_ifaces[0];
    for (Iface* i : g_ifaces) if (!i->bond_master)
        for (const IfAddr& a : i->addrs) if (a.ip == ip) return i;
    return nullptr;
}

Iface* iface_main() {
    Ip via;
    Iface* ifc = nullptr;
    if (route_gateway(true, &via, &ifc) || route_gateway(false, &via, &ifc)) return ifc;
    for (Iface* i : g_ifaces) if (i->nic && !i->bond_master && (!ifc || (i->online() && !ifc->online()))) ifc = i;
    return ifc;
}

const IfAddr* iface_addr4(const Iface* ifc) {
    for (const IfAddr& a : ifc->addrs) if (a.ip.v4()) return &a;
    return nullptr;
}

bool iface_add_addr(Iface* ifc, const Ip& ip, uint8_t prefix, Origin origin, uint32_t valid_s) {
    const bool expires = valid_s != kForever;
    if (valid_s > 0x7FFFFFFFu / 1000u) valid_s = 0x7FFFFFFFu / 1000u;
    const uint32_t until = g_now + valid_s * 1000u;
    if (expires) wake_at(until);
    for (IfAddr& a : ifc->addrs) {
        if (!(a.ip == ip)) continue;
        a.expires = expires;
        a.until = until;
        if (a.prefix == prefix && a.origin == origin)
            return prefix == 128 || route_add(mask_ip(ip, prefix), prefix, Ip{}, ifc, ifc->metric(), origin, expires ? valid_s : kForever);
        iface_del_addr(ifc, ip);
        break;
    }
    if (!ifc->addrs.push(IfAddr{ip, prefix, origin, expires, until, g_now + kRetry})) return false;
    if (prefix < 128 && !route_add(mask_ip(ip, prefix), prefix, Ip{}, ifc, ifc->metric(), origin, expires ? valid_s : kForever)) return false;
    if (!ifc->ether() || !ifc->online()) return true;
    if (ip.v4()) {
        send_arp(ifc, 1, ip, nullptr, ip);
    } else {
        ndp_report(ifc, ip);
        ndp_probe(ifc, ip);
    }
    return true;
}

void iface_del_addr(Iface* ifc, const Ip& ip) {
    for (size_t i = 0; i < ifc->addrs.size(); ++i) {
        const IfAddr a = ifc->addrs[i];
        if (!(a.ip == ip)) continue;
        for (size_t k = i + 1; k < ifc->addrs.size(); ++k) ifc->addrs[k - 1] = ifc->addrs[k];
        ifc->addrs.pop();
        bool shared = false;
        for (const IfAddr& o : ifc->addrs) shared |= o.prefix == a.prefix && in_prefix(o.ip, a.ip, a.prefix);
        const Ip none{};
        if (!shared) (void)route_del(mask_ip(ip, a.prefix), a.prefix, ifc, &none);
        return;
    }
}

void iface_drop(Iface* ifc, Origin origin) {
    for (size_t i = ifc->addrs.size(); i-- > 0;)
        if (ifc->addrs[i].origin == origin) iface_del_addr(ifc, Ip(ifc->addrs[i].ip));
    route_drop(ifc, &origin);
}

void iface_set_up(Iface* ifc, bool up) {
    if ((!ifc->ether() && ifc->kind != IfKind::kTun && ifc->kind != IfKind::kWwan) || ifc->up == up) return;
    if (!up) {
        dhcp_stop(ifc);
        dhcp6_stop(ifc, false);
        if (ifc->bond && ifc->bond->lacp)
            for (Iface* port : ifc->bond->ports) lacp_withdraw(port);
    }
    ifc->up = up;
    if (ifc->nic && ifc->nic->bus == NicBus::kPci && ifc->nic->suspend && ifc->nic->resume) {
        if (!up && !ifc->nic->pm_suspended) {
            ifc->nic->suspend(ifc->nic, g_ring);
            const int32_t rc = usr::pci_set_power_state(g_ring, ifc->nic->unit, 3u);
            if (rc == 0) {
                ifc->nic->pm_suspended = true;
                usr::KlogLine(g_ring).s("net-srv: ").s(ifc->name).s(" runtime suspend (D3hot)");
            } else {
                (void)ifc->nic->resume(ifc->nic, g_ring);
            }
        } else if (up && ifc->nic->pm_suspended) {
            (void)usr::pci_set_power_state(g_ring, ifc->nic->unit, 0u);
            (void)ifc->nic->resume(ifc->nic, g_ring);
            ifc->nic->pm_suspended = false;
            ifc->link_at = g_now;
            usr::KlogLine(g_ring).s("net-srv: ").s(ifc->name).s(" runtime resume (D0)");
        }
    }
    if (ifc->bond && ifc->bond->lacp) lacp_update(ifc);
    link_changed(ifc);
    if (ifc->kind == IfKind::kVeth) vdev_veth_link(ifc);
}

bool iface_configuring() {
    for (const Iface* i : g_ifaces) {
        if (!i->ether() || !i->up || !i->use_dhcp || iface_addr4(i)) continue;
        if (i->link ? dhcp_waiting(i) : g_now - i->created < 3000u) return true;
    }
    return false;
}

void ifaces_timers() {
    check_hotplug();
    for (Iface* i : g_ifaces) {
        if (!i->ether() && i->kind != IfKind::kWwan) continue;
        if (i->nic && !i->nic->pm_suspended && i->nic->wifi && i->nic->wifi->tick) {
            const uint32_t next = i->nic->wifi->tick(i->nic, g_ring, g_now);
            if (next) wake_at(g_now + next);
            if (i->nic->link_up && i->nic->link_up(i->nic) != i->link) i->link_at = g_now;
            if (!i->link) __builtin_memcpy(i->mac, i->nic->mac, 6); // firmware that starts later tells its address then
        }
        if (i->nic && !i->nic->pm_suspended && i->nic->wwan && i->nic->wwan->tick) {
            const uint32_t next = i->nic->wwan->tick(i->nic, g_ring, g_now);
            if (next) wake_at(g_now + next);
            wwan_sync(i);
        }
        if (i->nic && !i->nic->pm_suspended && !i->bond) check_link(i);
        else if (i->bond && i->bond->lacp) lacp_update(i);
        addr_timers(i);
        if (!i->online() || !i->ether()) continue;
        if (i->rs_left) {
            if (due(i->rs_at)) {
                --i->rs_left;
                i->rs_at = g_now + 4000;
                ndp_solicit_router(i);
            }
            wake_at(i->rs_at);
        }
        dhcp_timers(i);
        dhcp6_timers(i);
        ndp_ra_timers(i);
    }
    neigh_timers();
}

bool poll_all() {
    bool more = false;
    for (Iface* i : g_ifaces) if (i->nic && !i->nic->pm_suspended && !i->bond) more |= poll_nic(i);
    more |= poll_loopback();
    more |= veth_poll();
    return more;
}

void tx_kick_all() {
    for (Iface* i : g_ifaces)
        if (i->nic && !i->nic->pm_suspended && i->nic->tx_kick) i->nic->tx_kick(i->nic);
}

bool arm_wait(abi::Sqe& recv, uint32_t timeout) {
    bool irq = false, hot = false, pending = g_loop_head != nullptr || veth_pending();
    const uint32_t* event = nullptr; // all adapters of the USB service share it
    uint32_t seen = 0;
    for (const Iface* i : g_ifaces) {
        NicDev* nic = i->nic;
        if (!nic || nic->pm_suspended || i->bond) continue;
        if (nic->tx_poll) nic->tx_poll(nic);
        // Acknowledge before looking, so a frame that lands afterwards raises a new interrupt.
        if (nic->irq_id && nic->ack_irq) nic->ack_irq(nic);
        if (nic->arm) {
            if (!event) seen = nic->arm(nic);
            event = nic->event;
            continue;
        }
        irq |= nic->irq_id != 0; // also while the card is polled: its first interrupt ends that
        if (!nic->irq_id || nic->irq_wait_broken) {
            if (timeout > 10) timeout = 10;
            hot |= g_now - i->active < 3;
        }
    }
    nic_mb();
    for (const Iface* i : g_ifaces) pending |= i->nic && !i->nic->pm_suspended && i->nic->rx_has_pending && i->nic->rx_has_pending(i->nic);
    if (pending || hot) {
        recv.op_flags = abi::kIpcRecvNoWait;
        if (hot && !pending) usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0));
        return false;
    }
    recv.op_flags = abi::kIpcRecvTimeout | (irq ? abi::kIpcRecvWakeIrq : 0u) | (event ? abi::kIpcRecvWakeFutex : 0u);
    recv.aux[0] = abi::kIrqAny;
    recv.aux[2] = reinterpret_cast<uintptr_t>(event);
    recv.offset = seen;
    recv.aux[1] = timeout ? timeout : 1;
    return true;
}

void note_wakeup(bool expired, uint32_t timeout) {
    if (expired && timeout < 50) return; // the interrupt of a frame that has just landed may be on its way
    nic_mb();
    for (const Iface* i : g_ifaces) {
        NicDev* nic = i->nic;
        if (!nic || nic->pm_suspended || !nic->irq_id || !nic->rx_has_pending || !nic->rx_has_pending(nic)) continue;
        if (expired) {
            ++nic->irq_timeouts;
            nic->irq_wait_broken = ++nic->irq_silent >= 3; // the line does not fire: poll
        } else {
            ++nic->irq_wakeups;
            nic->irq_silent = 0;
            nic->irq_wait_broken = false;
        }
    }
}

bool link_broadcast(const Iface* ifc, const Ip& ip) {
    if (!ip.v4()) return false;
    if (ip.broadcast()) return true;
    for (const IfAddr& a : ifc->addrs) {
        if (!a.ip.v4() || a.prefix > 126) continue;
        if (in_prefix(ip, a.ip, a.prefix) && (ip.host4() | (0xFFFFFFFFu << (128 - a.prefix))) == 0xFFFFFFFFu) return true;
    }
    return false;
}

bool link_output(Iface* ifc, const Ip& next, uint8_t* pkt, size_t len, BondFlow flow) {
    if (ifc->tunnel) return wg_output(ifc, pkt, len);
    if (ifc->kind == IfKind::kTun) return vdev_tun_tx(ifc, pkt, len);
    if (ifc->nic && ifc->nic->raw_ip) {
        if (!ifc->online()) return false;
        ++ifc->tx_frames;
        ifc->tx_bytes += len;
        if (len && (pkt[0] >> 4) == 6) ++ifc->tx6;
        if (ifc->captures) capture_packet(ifc, pkt, len, abi::CaptureDirection::kTx);
        ifc->nic->tx_frame(ifc->nic, g_ring, pkt, len);
        return true;
    }
    const bool v4 = (pkt[0] >> 4) == 4;
    if (!ifc->ether()) {
        Packet* p = keep_packet(pkt, len, flow);
        if (!p) return false;
        ++ifc->tx_frames;
        ifc->tx_bytes += len;
        (g_loop_tail ? g_loop_tail->next : g_loop_head) = p;
        g_loop_tail = p;
        return true;
    }
    if (!ifc->online()) return false;
    if (!v4) ++ifc->tx6;
    uint8_t* frame = pkt - kEthHdr;
    const uint16_t type = v4 ? kTypeIp4 : kTypeIp6;
    if (link_broadcast(ifc, next)) {
        send_frame(ifc, frame, kEthHdr + len, kBroadcastMac, type, flow);
        return true;
    }
    if (next.multicast()) {
        const uint8_t* g = next.b + 12;
        const uint8_t m4[6] = {0x01, 0x00, 0x5E, static_cast<uint8_t>(g[1] & 0x7Fu), g[2], g[3]};
        const uint8_t m6[6] = {0x33, 0x33, g[0], g[1], g[2], g[3]};
        send_frame(ifc, frame, kEthHdr + len, v4 ? m4 : m6, type, flow);
        return true;
    }
    Neigh* n = find(ifc, next);
    if (!n && !(n = add(ifc, next))) return false;
    n->used = g_now;
    if (n->resolved) {
        send_frame(ifc, frame, kEthHdr + len, n->mac, type, flow);
        if (!n->tries && g_now - n->confirmed > kFresh) solicit(n);
        return true;
    }
    if (n->queued + len > kMaxQueued) return false;
    Packet* p = keep_packet(pkt, len, flow);
    if (!p) return false;
    (n->tail ? n->tail->next : n->head) = p;
    n->tail = p;
    n->queued += len;
    if (!n->tries) solicit(n);
    return true;
}

bool link_output_iov(Iface* ifc, const Ip& next, uint8_t* pkt_hdr, size_t hdr_len,
                     const uint8_t* p1, size_t len1, const uint8_t* p2, size_t len2,
                     const TxOffload* offload) {
    if (!ifc->nic || !ifc->online() || !ifc->nic->tx_frame_iov) return false;
    const bool v4 = (pkt_hdr[0] >> 4) == 4;
    if (!v4) ++ifc->tx6;
    uint8_t* frame_hdr = pkt_hdr - kEthHdr;
    const uint16_t type = v4 ? kTypeIp4 : kTypeIp6;
    if (link_broadcast(ifc, next)) {
        return send_frame_iov(ifc, frame_hdr, kEthHdr + hdr_len, p1, len1, p2, len2, kBroadcastMac, type, offload);
    }
    if (next.multicast()) {
        const uint8_t* g = next.b + 12;
        const uint8_t m4[6] = {0x01, 0x00, 0x5E, static_cast<uint8_t>(g[1] & 0x7Fu), g[2], g[3]};
        const uint8_t m6[6] = {0x33, 0x33, g[0], g[1], g[2], g[3]};
        return send_frame_iov(ifc, frame_hdr, kEthHdr + hdr_len, p1, len1, p2, len2, v4 ? m4 : m6, type, offload);
    }
    Neigh* n = find(ifc, next);
    if (!n || !n->resolved) return false;
    n->used = g_now;
    const bool queued = send_frame_iov(ifc, frame_hdr, kEthHdr + hdr_len, p1, len1, p2, len2, n->mac, type, offload);
    if (!n->tries && g_now - n->confirmed > kFresh) solicit(n);
    return queued;
}

void neigh_learn(Iface* ifc, const Ip& ip, const uint8_t mac[6], bool solicited, bool create, bool override_mac) {
    if (!valid_unicast_mac(mac)) return;
    Neigh* n = find(ifc, ip);
    if (!n && (!create || !(n = add(ifc, ip)))) return;
    const bool same = n->resolved && __builtin_memcmp(n->mac, mac, 6) == 0;
    if (n->resolved && !same && !override_mac) {
        // Unsolicited MAC change on an active neighbour: probe instead of blindly overwriting.
        if (!n->tries) solicit(n);
        return;
    }
    __builtin_memcpy(n->mac, mac, 6);
    if (solicited || !same) n->confirmed = g_now, n->tries = 0;
    n->resolved = true;
    n->used = g_now;
    Packet* p = n->head;
    n->head = n->tail = nullptr;
    n->queued = 0;
    while (p) {
        Packet* next = p->next;
        send_frame(ifc, p->frame, kEthHdr + p->len, mac, (p->frame[kEthHdr] >> 4) == 4 ? kTypeIp4 : kTypeIp6, p->flow);
        usr::free(p);
        p = next;
    }
}

const uint8_t* neigh_mac(const Iface* ifc, const Ip& ip) {
    const Neigh* n = find(ifc, ip);
    return n && n->resolved ? n->mac : nullptr;
}

void neigh_resolve(Iface* ifc, const Ip& ip) {
    Neigh* n = find(ifc, ip);
    if (!n) n = add(ifc, ip);
    if (n && !n->resolved && !n->tries) solicit(n);
}

void neigh_text(Text& out) {
    for (const Neigh* n : g_neighs) {
        out.ip(n->ip).str(" dev ").str(n->ifc->name);
        if (n->resolved) out.str(" mac ").mac(n->mac).str(" age ").num((g_now - n->confirmed) / 1000u).str("\n");
        else out.str(" incomplete\n");
    }
}

} // namespace net
