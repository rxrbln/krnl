// Virtual network interfaces: tun (L3 raw IP), tap (L2 Ethernet), and veth (L2 Ethernet pairs)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "byte_ring.h"

namespace net {

namespace {

constexpr size_t kVdevBuffer = sizeof(void*) == 4 ? 64u * 1024u : 256u * 1024u;
constexpr size_t kMaxVethQueued = sizeof(void*) == 4 ? 128u * 1024u : 512u * 1024u;
constexpr uint32_t kMaxTunMtu = 65535;
constexpr uint32_t kMaxL2Mtu = 9000;

struct VethFrame {
    VethFrame* next;
    Iface* dst;
    size_t len;
    alignas(8) uint8_t data[];
};

VethFrame *g_veth_head = nullptr, *g_veth_tail = nullptr;
size_t g_veth_queued = 0;
uint32_t g_vdev_unit = 0;

bool valid_vdev_name(const char* name, size_t n) {
    if (!n || n >= sizeof(Iface::name)) return false;
    auto is_alpha = [](char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z'); };
    auto is_alnum = [&](char c) { return is_alpha(c) || (c >= '0' && c <= '9') || c == '-' || c == '_'; };
    if (!is_alpha(name[0])) return false;
    for (size_t i = 1; i < n; ++i) if (!is_alnum(name[i])) return false;
    static constexpr const char* kReserved[] = {
        "arp", "connections", "ctl", "dhcp", "dns", "firewall", "interfaces", "ip", "ip6",
        "mac", "nat", "ntp", "ping", "ping6", "route", "sockets", "stats", "tcp", "tftp", "udp",
    };
    for (const char* r : kReserved) if (word_is(name, n, r)) return false;
    return true;
}

uint32_t name_unit(const char* name, size_t n) {
    size_t i = n;
    while (i > 0 && name[i - 1] >= '0' && name[i - 1] <= '9') --i;
    uint32_t u = 0;
    if (i < n && parse_num(name + i, n - i, 65535, &u)) return u;
    return ++g_vdev_unit;
}

void random_local_mac(uint8_t mac[6]) {
    const uint32_t low = random32(), high = random32();
    __builtin_memcpy(mac, &low, 4);
    __builtin_memcpy(mac + 4, &high, 2);
    mac[0] = static_cast<uint8_t>((mac[0] & 0xFCu) | 2u); // locally administered, unicast
}

void purge_veth_for(const Iface* ifc) {
    VethFrame **pp = &g_veth_head, *prev = nullptr;
    while (VethFrame* f = *pp) {
        if (f->dst == ifc) {
            *pp = f->next;
            if (g_veth_tail == f) g_veth_tail = prev;
            g_veth_queued -= f->len;
            usr::free(f);
        } else {
            prev = f;
            pp = &f->next;
        }
    }
}

} // namespace

struct Vdev {
    Iface* ifc = nullptr;
    Iface* peer = nullptr; // for kVeth
    bool open = false;     // for kTun / kTap /net/<name>/dev
    ByteRing<kVdevBuffer>* ring = nullptr;
};

namespace {

int32_t create_tuntap(const char* name, size_t n, IfKind kind) {
    if (!valid_vdev_name(name, n)) return abi::kErrInval;
    if (iface_named(name, n)) return abi::kErrExists;
    Iface* ifc = make<Iface>();
    Vdev* d = make<Vdev>();
    auto* ring = make<ByteRing<kVdevBuffer>>();
    if (!ifc || !d || !ring || !g_ifaces.push(ifc)) {
        destroy(ring);
        destroy(d);
        destroy(ifc);
        return abi::kErrNoMem;
    }
    __builtin_memcpy(ifc->name, name, n);
    ifc->kind = kind;
    ifc->unit = name_unit(name, n);
    ifc->vdev = d;
    ifc->use_dhcp = false;
    ifc->created = g_now;
    ifc->link = true;
    ifc->mtu = kind == IfKind::kTun ? kMaxTunMtu : kMaxL2Mtu;
    ifc->mtu4 = ifc->mtu6 = 1500;
    d->ifc = ifc;
    d->ring = ring;
    if (kind == IfKind::kTap) {
        random_local_mac(ifc->mac);
        link_changed(ifc);
    }
    return abi::kErrOk;
}

} // namespace

int32_t tun_add(const char* name, size_t n) { return create_tuntap(name, n, IfKind::kTun); }
int32_t tap_add(const char* name, size_t n) { return create_tuntap(name, n, IfKind::kTap); }

int32_t veth_add(const char* name_a, size_t na, const char* name_b, size_t nb) {
    if (!valid_vdev_name(name_a, na) || !valid_vdev_name(name_b, nb)) return abi::kErrInval;
    if (na == nb && __builtin_memcmp(name_a, name_b, na) == 0) return abi::kErrInval;
    if (iface_named(name_a, na) || iface_named(name_b, nb)) return abi::kErrExists;
    Iface* a = make<Iface>();
    Iface* b = make<Iface>();
    Vdev* da = make<Vdev>();
    Vdev* db = make<Vdev>();
    if (!a || !b || !da || !db || !g_ifaces.reserve(g_ifaces.size() + 2)) {
        destroy(da);
        destroy(db);
        destroy(a);
        destroy(b);
        return abi::kErrNoMem;
    }
    (void)g_ifaces.push(a);
    (void)g_ifaces.push(b);

    auto init_end = [](Iface* i, Vdev* d, Iface* peer, const char* nm, size_t len) {
        __builtin_memcpy(i->name, nm, len);
        i->kind = IfKind::kVeth;
        i->unit = name_unit(nm, len);
        i->vdev = d;
        i->use_dhcp = false;
        i->created = g_now;
        i->link = true;
        i->mtu = kMaxL2Mtu;
        i->mtu4 = i->mtu6 = 1500;
        random_local_mac(i->mac);
        d->ifc = i;
        d->peer = peer;
    };
    init_end(a, da, b, name_a, na);
    init_end(b, db, a, name_b, nb);
    if (__builtin_memcmp(a->mac, b->mac, 6) == 0) b->mac[5] ^= 1u;
    link_changed(a);
    link_changed(b);
    return abi::kErrOk;
}

void vdev_detach(Iface* ifc) {
    Vdev* d = ifc->vdev;
    if (!d) return;
    ifc->vdev = nullptr;
    d->ifc = nullptr;
    if (ifc->kind == IfKind::kVeth) {
        purge_veth_for(ifc);
        Iface* peer = d->peer;
        d->peer = nullptr;
        destroy(d);
        if (peer) {
            if (peer->vdev) peer->vdev->peer = nullptr;
            (void)iface_remove(peer);
        }
        return;
    }
    if (!d->open) {
        destroy(d->ring);
        destroy(d);
    }
}

void vdev_veth_link(Iface* ifc) {
    if (!ifc->vdev || !ifc->vdev->peer) return;
    Iface* peer = ifc->vdev->peer;
    const bool want = ifc->up;
    if (peer->link == want) return;
    peer->link = want;
    if (peer->up) link_changed(peer);
}

bool vdev_tun_tx(Iface* ifc, const uint8_t* pkt, size_t len) {
    if (!ifc->online() || !ifc->vdev || !ifc->vdev->ring) return false;
    ++ifc->tx_frames;
    ifc->tx_bytes += len;
    if (len && (pkt[0] >> 4) == 6) ++ifc->tx6;
    if (ifc->captures) capture_packet(ifc, pkt, len, abi::CaptureDirection::kTx);
    auto* ring = ifc->vdev->ring;
    const uint32_t plen = static_cast<uint32_t>(len);
    if (ring->room() < sizeof(plen) + len) {
        ++ifc->dropped;
        return false;
    }
    ring->append(&plen, sizeof(plen));
    ring->append(pkt, len);
    return true;
}

void vdev_l2_tx(Iface* ifc, const uint8_t* frame, size_t len) {
    Vdev* d = ifc->vdev;
    if (!d) return;
    if (ifc->kind == IfKind::kTap) {
        if (!d->ring) return;
        const uint32_t flen = static_cast<uint32_t>(len);
        if (d->ring->room() < sizeof(flen) + len) {
            ++ifc->dropped;
            return;
        }
        d->ring->append(&flen, sizeof(flen));
        d->ring->append(frame, len);
        return;
    }
    if (ifc->kind == IfKind::kVeth) {
        Iface* peer = d->peer;
        if (!peer || !peer->online() || g_veth_queued + len > kMaxVethQueued) {
            ++ifc->dropped;
            return;
        }
        auto* f = static_cast<VethFrame*>(usr::malloc(sizeof(VethFrame) + len));
        if (!f) {
            ++ifc->dropped;
            return;
        }
        f->next = nullptr;
        f->dst = peer;
        f->len = len;
        copy_bytes(f->data, frame, len);
        (g_veth_tail ? g_veth_tail->next : g_veth_head) = f;
        g_veth_tail = f;
        g_veth_queued += len;
    }
}

bool veth_poll() {
    VethFrame* p = g_veth_head;
    g_veth_head = g_veth_tail = nullptr;
    while (p) {
        VethFrame* next = p->next;
        g_veth_queued -= p->len;
        iface_frame_input(p->dst, p->data, p->len);
        usr::free(p);
        p = next;
    }
    return g_veth_head != nullptr;
}

bool veth_pending() { return g_veth_head != nullptr; }

void vdev_text(const Iface* ifc, Text& out) {
    if (ifc->kind == IfKind::kVeth && ifc->vdev && ifc->vdev->peer)
        out.str("  peer ").str(ifc->vdev->peer->name).str("\n");
}

// --- Character device /net/<name>/dev (tun / tap) ---

int32_t vdev_open(Iface* ifc, Vdev** out) {
    if (!ifc || !ifc->vdev || (ifc->kind != IfKind::kTun && ifc->kind != IfKind::kTap)) return abi::kErrNotImpl;
    if (ifc->vdev->open) return abi::kErrBusy;
    ifc->vdev->open = true;
    *out = ifc->vdev;
    return abi::kErrOk;
}

void vdev_close(Vdev* d) {
    if (!d) return;
    d->open = false;
    if (!d->ifc) {
        destroy(d->ring);
        destroy(d);
    }
}

uint32_t vdev_events(const Vdev* d) {
    return (d->ring && d->ring->used() ? abi::kPollIn : 0u) | (d->ifc ? abi::kPollOut : abi::kPollHup);
}

int32_t vdev_read(Vdev* d, uint8_t* dst, size_t n) {
    if (!d->ring || !d->ring->used()) return 0;
    uint32_t plen = 0;
    d->ring->peek(0, &plen, sizeof(plen));
    const size_t copy = plen < n ? plen : n;
    if (copy) d->ring->peek(sizeof(plen), dst, copy);
    d->ring->consume(sizeof(plen) + plen);
    return static_cast<int32_t>(copy);
}

int32_t vdev_write(Vdev* d, const uint8_t* src, size_t n) {
    if (!d->ifc) return abi::kErrReset;
    Iface* ifc = d->ifc;
    if (!n) return abi::kErrInval;
    static Vec<uint8_t> buf; // user shm may mutate concurrently
    if (ifc->kind == IfKind::kTun) {
        if (n < 20 || n > ifc->mtu) return abi::kErrInval;
        const uint8_t ver = src[0] >> 4;
        if (ver != 4 && (ver != 6 || n < 40)) return abi::kErrInval;
        if (!ifc->online()) {
            ++ifc->dropped;
            return static_cast<int32_t>(n);
        }
        if (!buf.resize(n)) return abi::kErrNoMem;
        copy_bytes(buf.data(), src, n);
        ++ifc->rx_frames;
        ifc->rx_bytes += n;
        if (ifc->captures) capture_packet(ifc, buf.data(), n, abi::CaptureDirection::kRx);
        ip_input(ifc, buf.data(), n, false, false);
        return static_cast<int32_t>(n);
    }
    if (ifc->kind == IfKind::kTap) {
        if (n < kEthHdr || n > kEthHdr + ifc->mtu + 4) return abi::kErrInval;
        if (!ifc->online()) {
            ++ifc->dropped;
            return static_cast<int32_t>(n);
        }
        if (!buf.resize(n)) return abi::kErrNoMem;
        copy_bytes(buf.data(), src, n);
        iface_frame_input(ifc, buf.data(), n);
        return static_cast<int32_t>(n);
    }
    return abi::kErrInval;
}

} // namespace net
