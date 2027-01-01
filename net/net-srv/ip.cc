// IPv4 and IPv6: input, reassembly, output, forwarding and ICMP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "nat.h"

namespace net {

bool g_forward = false;

namespace {

constexpr size_t kHdr4 = 20, kHdr6 = 40, kFragHdr = 8;
constexpr uint32_t kReassemblyMs = 30000;
constexpr size_t kMaxReassembly = 4u * 1024u * 1024u >> (sizeof(void*) == 4 ? 3 : 0);
constexpr size_t kMaxReassemblyParts = 512u;

// Frames are built at an 8-byte boundary: link header, IP header, transport header and payload.
alignas(8) uint8_t g_tx[kEthHdr + 65536 + 16];
alignas(8) uint8_t g_frag_tx[kEthHdr + 65536 + 16];
uint16_t g_ident = 0;
uint32_t g_ident6 = 0;
uint32_t g_icmp_tokens = 0, g_icmp_at = 0;

struct Stats {
    uint64_t received, delivered, forwarded, malformed, no_route, reassembled, fragments;
} g_stats;

void seal4(uint8_t* p) {
    p[10] = p[11] = 0;
    csum_store(p + 10, csum_end(csum_add(0, p, (p[0] & 15u) * 4u)));
}

void header4(uint8_t* p, const Ip& src, const Ip& dst, uint8_t proto, size_t total, uint8_t ttl, uint16_t ident, uint16_t frag) {
    p[0] = 0x45;
    p[1] = 0;
    wr_be16(p + 2, static_cast<uint16_t>(total));
    wr_be16(p + 4, ident);
    wr_be16(p + 6, frag);
    p[8] = ttl;
    p[9] = proto;
    __builtin_memcpy(p + 12, src.b + 12, 4);
    __builtin_memcpy(p + 16, dst.b + 12, 4);
    seal4(p);
}

void header6(uint8_t* p, const Ip& src, const Ip& dst, uint8_t proto, size_t payload, uint8_t ttl) {
    wr_be32(p, 6u << 28);
    wr_be16(p + 4, static_cast<uint16_t>(payload));
    p[6] = proto;
    p[7] = ttl;
    __builtin_memcpy(p + 8, src.b, 16);
    __builtin_memcpy(p + 24, dst.b, 16);
}

// Both transmit buffers reserve a writable Ethernet header before the IP packet.
BondFlow datagram_flow(const Iface* ifc, uint8_t* pkt, size_t len, bool forwarded) {
    const Iface* lower = ifc->parent ? ifc->parent : ifc;
    if (!lower->bond || lower->bond->hash != BondHash::kLayer34) return {};
    wr_be16(pkt - 2, (pkt[0] >> 4) == 4 ? 0x0800 : 0x86dd);
    return {bond_flow(BondHash::kLayer34, pkt - kEthHdr, len + kEthHdr, forwarded, ifc->vid), true};
}

// Sends an IPv4 packet in pieces; `pkt` keeps its own offset and flags, as when it was a fragment already.
bool fragment4(Iface* ifc, const Ip& next, const uint8_t* pkt, size_t len, size_t mtu, BondFlow flow) {
    const size_t hl = (pkt[0] & 15u) * 4u;
    if (len <= hl || mtu < hl + 8u) return false;
    const uint16_t field = rd_be16(pkt + 6);
    const size_t base_off = field & 0x1FFFu;
    if (base_off + (len - hl + 7u) / 8u > 0x1FFFu) return false;
    const size_t step = (mtu - hl) & ~size_t{7};
    uint8_t* out = g_frag_tx + kEthHdr;
    bool ok = true;
    for (size_t at = hl; at < len; at += step) {
        const size_t n = len - at < step ? len - at : step;
        copy_bytes(out, pkt, hl);
        copy_bytes(out + hl, pkt + at, n);
        wr_be16(out + 2, static_cast<uint16_t>(hl + n));
        const uint16_t more = at + n < len ? 0x2000u : field & 0x2000u;
        wr_be16(out + 6, static_cast<uint16_t>(((field & 0x1FFFu) + (at - hl) / 8u) | more));
        seal4(out);
        ok &= link_output(ifc, next, out, hl + n, flow);
    }
    return ok;
}

bool fragment6(Iface* ifc, const Ip& next, const uint8_t* pkt, size_t len, size_t mtu, BondFlow flow) {
    if (mtu < 1280u || len <= kHdr6) return false;
    const size_t step = (mtu - kHdr6 - kFragHdr) & ~size_t{7};
    if (!step) return false;
    uint8_t* out = g_frag_tx + kEthHdr;
    const uint32_t ident = ++g_ident6;
    bool ok = true;
    for (size_t at = kHdr6; at < len; at += step) {
        const size_t n = len - at < step ? len - at : step;
        copy_bytes(out, pkt, kHdr6);
        wr_be16(out + 4, static_cast<uint16_t>(kFragHdr + n));
        out[6] = kNextFrag;
        out[kHdr6] = pkt[6];
        out[kHdr6 + 1] = 0;
        wr_be16(out + kHdr6 + 2, static_cast<uint16_t>((at - kHdr6) | (at + n < len ? 1u : 0u)));
        wr_be32(out + kHdr6 + 4, ident);
        copy_bytes(out + kHdr6 + kFragHdr, pkt + at, n);
        ok &= link_output(ifc, next, out, kHdr6 + kFragHdr + n, flow);
    }
    return ok;
}

// --- Reassembly ---

struct Reassembly {
    Iface* ifc = nullptr;
    Ip src, dst;
    uint32_t ident = 0;
    uint8_t proto = 0, ttl = 0;
    bool group = false;
    uint32_t until = 0;
    uint32_t total = 0; // known from the last fragment
    Spans have;
    Vec<uint8_t> data;
    Vec<uint8_t> first; // headers and start of the first fragment, for ICMP

    size_t storage() { return sizeof(*this) + data.capacity() + first.capacity() + have.list().capacity() * sizeof(Span); }
};

Vec<Reassembly*> g_parts;
size_t g_parts_bytes = 0;

void drop_part(size_t i) {
    g_parts_bytes -= g_parts[i]->storage();
    destroy(g_parts[i]);
    g_parts[i] = g_parts.back();
    g_parts.pop();
}

// Drops the datagram that ends first but for number `keep`, which may get another number
bool drop_oldest(size_t& keep) {
    size_t oldest = g_parts.size();
    for (size_t k = 0; k < g_parts.size(); ++k) {
        if (k == keep) continue;
        if (oldest == g_parts.size() ||
            static_cast<int32_t>(g_parts[k]->until - g_parts[oldest]->until) < 0) oldest = k;
    }
    if (oldest == g_parts.size()) return false;
    drop_part(oldest);
    if (keep > g_parts.size()) keep = g_parts.size();
    else if (keep == g_parts.size()) keep = oldest;
    return true;
}

bool make_room(size_t& keep, size_t add) {
    while (g_parts_bytes + add > kMaxReassembly && drop_oldest(keep)) {}
    if (g_parts_bytes + add > kMaxReassembly) return false;
    g_parts_bytes += add;
    return true;
}

// Room for n elements in v, which counts with all it has allocated
template <class T> bool make_room(size_t& keep, Vec<T>& v, size_t n) {
    const size_t cap = v.capacity_for(n);
    if (!cap) return false;
    const size_t add = (cap - v.capacity()) * sizeof(T);
    if (!make_room(keep, add)) return false;
    if (v.reserve(n)) return true;
    g_parts_bytes -= add;
    return false;
}

void deliver(const Rx& rx, const uint8_t* d, size_t len);

void fragment_input(const Rx& rx, uint32_t ident, uint32_t off, bool more, const uint8_t* d, size_t len) {
    ++g_stats.fragments;
    if (!len || (more && (len & 7u)) || len > 65535u || off > 65535u - len) return;
    size_t i = 0;
    for (; i < g_parts.size(); ++i) {
        const Reassembly* r = g_parts[i];
        if (r->ifc == rx.ifc && r->ident == ident && r->proto == rx.proto && r->src == rx.src && r->dst == rx.dst) break;
    }
    if (i == g_parts.size()) {
        size_t keep = g_parts.size();
        if (keep >= kMaxReassemblyParts && !drop_oldest(keep)) return;
        if (!make_room(keep, g_parts, g_parts.size() + 1u) || !make_room(keep, sizeof(Reassembly))) return;
        Reassembly* n = make<Reassembly>();
        if (!n) {
            g_parts_bytes -= sizeof(Reassembly);
            return;
        }
        (void)g_parts.push(n);
        n->ifc = rx.ifc, n->src = rx.src, n->dst = rx.dst;
        n->ident = ident, n->proto = rx.proto, n->ttl = rx.ttl, n->group = rx.group;
        n->until = g_now + kReassemblyMs;
        wake_at(n->until);
        i = g_parts.size() - 1u;
    }
    Reassembly* r = g_parts[i];
    const uint32_t from = off, to = off + static_cast<uint32_t>(len);
    if (r->have.overlaps(from, to)) { // a duplicate is ignored, other overlaps discard the datagram (RFC 5722)
        bool same = false;
        for (size_t k = 0; k < r->have.size(); ++k) same |= r->have[k].from <= from && to <= r->have[k].to;
        if (!same || __builtin_memcmp(r->data.data() + from, d, len) != 0) drop_part(i);
        return;
    }
    if ((r->total && to > r->total) || (!more && r->total && to != r->total) ||
        (!more && r->have.size() && r->have[r->have.size() - 1].to > to)) return drop_part(i);
    const size_t want_spans = r->have.size() < Spans::kMax ? r->have.size() + 1u : Spans::kMax;
    if (!make_room(i, r->data, to) || !make_room(i, r->have.list(), want_spans)) return drop_part(i);
    if (to > r->data.size()) (void)r->data.resize(to);
    if (!r->have.add(0, from, to)) return drop_part(i);
    copy_bytes(r->data.data() + from, d, len);
    if (!off) {
        const size_t n = rx.pkt_len < 1280 ? rx.pkt_len : 1280;
        if (!make_room(i, r->first, n) || !r->first.append(rx.pkt, n)) return drop_part(i);
    }
    if (!more) r->total = to;
    if (!r->total || r->have.size() != 1 || r->have[0].from || r->have[0].to != r->total) return;
    ++g_stats.reassembled;
    const Rx whole{r->ifc, r->src, r->dst, r->proto, r->ttl, r->group, r->first.data(), r->first.size()};
    g_parts[i] = g_parts.back(); // off the list: delivery may lead back here
    g_parts.pop();
    g_parts_bytes -= r->storage();
    deliver(whole, r->data.data(), r->total);
    destroy(r);
}

// --- ICMP ---

bool icmp_allowed() { // at most 100 errors a second, in bursts of 50
    const uint32_t gained = (g_now - g_icmp_at) / 10u;
    if (gained) {
        g_icmp_tokens = gained > 50 || g_icmp_tokens + gained > 50 ? 50 : g_icmp_tokens + gained;
        g_icmp_at = g_now;
    }
    if (!g_icmp_tokens) return false;
    --g_icmp_tokens;
    return true;
}

void send_icmp(const Hop& hop, const Ip& dst, size_t len) {
    const bool v4 = dst.v4();
    uint8_t* m = tx_l4(v4);
    m[2] = m[3] = 0;
    csum_store(m + 2, csum_end(csum_add(v4 ? 0 : csum_pseudo(hop.src, dst, kProtoIcmp6, len), m, len)));
    (void)ip_output(hop, dst, v4 ? kProtoIcmp : kProtoIcmp6, len);
}

// The transport conversation a quoted packet belongs to.
void error_input(const Rx& rx, IcmpErr err, uint32_t mtu, const uint8_t* q, size_t len) {
    const bool v4 = rx.src.v4();
    if (len < (v4 ? kHdr4 : kHdr6) || (q[0] >> 4) != (v4 ? 4 : 6)) return;
    const size_t hl = v4 ? (q[0] & 15u) * 4u : kHdr6;
    if (v4 && hl < kHdr4) return;
    const uint8_t proto = v4 ? q[9] : q[6];
    if (len < hl + 8 || (v4 && (rd_be16(q + 6) & 0x1FFFu))) return;
    const Ip src = ip_from(v4 ? q + 12 : q + 8, v4), dst = ip_from(v4 ? q + 16 : q + 24, v4);
    if (!rx.ifc->loopback() && !(src == rx.dst)) return;
    const uint16_t sport = rd_be16(q + hl), dport = rd_be16(q + hl + 2);
    if (proto == kProtoTcp) tcp_icmp(src, sport, dst, dport, rd_be32(q + hl + 4), err, mtu);
    else if (proto == kProtoUdp && err == IcmpErr::kNoPort) udp_error(src, sport, dst, dport);
}

void echo_reply(const Rx& rx, const uint8_t* m, size_t len) {
    if (rx.dst.broadcast() || rx.src.any()) return;
    Hop hop;
    if (len > 65535u - kHdr6 || !route_find(rx.src, rx.dst.multicast() || rx.group ? Ip{} : rx.dst, rx.src.link_local() ? rx.ifc : nullptr, &hop)) return;
    const bool v4 = rx.src.v4();
    uint8_t* out = tx_l4(v4);
    copy_bytes(out, m, len);
    out[0] = v4 ? 0 : 129;
    send_icmp(hop, rx.src, len);
}

void icmp_input(const Rx& rx, const uint8_t* m, size_t len) {
    const bool v4 = rx.src.v4();
    if (len < 8 || csum_end(csum_add(v4 ? 0 : csum_pseudo(rx.src, rx.dst, kProtoIcmp6, len), m, len))) return;
    const uint8_t type = m[0], code = m[1];
    if (type == (v4 ? 8 : 128)) return echo_reply(rx, m, len);
    if (type == (v4 ? 0 : 129)) return query_echo(rx, rd_be16(m + 4), rd_be16(m + 6));
    if (v4) {
        if (type == 3 && code == 4) error_input(rx, IcmpErr::kTooBig, rd_be16(m + 6), m + 8, len - 8);
        else if (type == 3) error_input(rx, code == 3 ? IcmpErr::kNoPort : code == 2 ? IcmpErr::kNoProto : code == 1 ? IcmpErr::kNoHost
                                        : code >= 9 ? IcmpErr::kProhibited : IcmpErr::kNoRoute, 0, m + 8, len - 8);
        return;
    }
    if (type == 2) error_input(rx, IcmpErr::kTooBig, rd_be32(m + 4), m + 8, len - 8);
    else if (type == 1) error_input(rx, code == 4 ? IcmpErr::kNoPort : code == 1 ? IcmpErr::kProhibited : code == 3 ? IcmpErr::kNoHost
                                    : IcmpErr::kNoRoute, 0, m + 8, len - 8);
    else if (type >= 130) (void)ndp_input(rx, m, len);
}

void deliver(const Rx& rx, const uint8_t* d, size_t len) {
    if (g_firewall && !rx.ifc->loopback() && !fw_in(rx, d, len)) [[unlikely]] return;
    if (g_nat && !rx.ifc->loopback()) nat_commit_local(rx);
    ++g_stats.delivered;
    if (rx.proto == kProtoTcp) return rx.group ? void() : tcp_input(rx, d, len);
    if (rx.proto == kProtoUdp) return udp_input(rx, d, len);
    if (rx.proto == (rx.src.v4() ? kProtoIcmp : kProtoIcmp6)) return icmp_input(rx, d, len);
    if (rx.proto != kNextNone) icmp_error(rx, IcmpErr::kNoProto);
}

// --- Forwarding ---

void relay(const Rx& rx, const Hop& hop) {
    if (rx.ttl <= 1) return icmp_error(rx, IcmpErr::kExpired);
    const bool v4 = rx.src.v4();
    const size_t mtu = hop.ifc->ip_mtu(v4);
    if (rx.pkt_len > mtu && (!v4 || (rx.pkt[6] & 0x40u))) return icmp_error(rx, IcmpErr::kTooBig, static_cast<uint32_t>(mtu));
    uint8_t* p = g_tx + kEthHdr;
    copy_bytes(p, rx.pkt, rx.pkt_len);
    if (v4) {
        --p[8];
        seal4(p);
    } else {
        --p[7];
    }
    if (g_nat && !nat_postrouting(rx.ifc, hop.ifc, p, rx.pkt_len, rx.pkt_len, false)) [[unlikely]] return;
    ++g_stats.forwarded;
    const BondFlow flow = datagram_flow(hop.ifc, p, rx.pkt_len, true);
    if (rx.pkt_len > mtu) (void)fragment4(hop.ifc, hop.next, p, rx.pkt_len, mtu, flow);
    else (void)link_output(hop.ifc, hop.next, p, rx.pkt_len, flow);
}

Rx rx_of(Iface* ifc, const uint8_t* p, size_t len) {
    const bool v4 = (p[0] >> 4) == 4;
    return Rx{ifc, ip_from(v4 ? p + 12 : p + 8, v4), ip_from(v4 ? p + 16 : p + 24, v4), v4 ? p[9] : p[6], v4 ? p[8] : p[7], false, p, len};
}

void forward(const Rx& rx) {
    if (!g_forward || rx.group || rx.ifc->loopback()) return;
    if (rx.src.v4() && rx.pkt_len >= kHdr4 && (rx.pkt[0] & 15u) != 5u) return; // drop IPv4 options (source routes) on forward
    if (rx.src.any() || rx.src.loopback() || rx.dst.loopback() || rx.src.multicast() || rx.dst.multicast() ||
        rx.dst.broadcast() || rx.src.link_local() || rx.dst.link_local()) return;
    Hop hop;
    if (!route_find(rx.dst, Ip{}, nullptr, &hop) || hop.ifc->loopback()) {
        ++g_stats.no_route;
        return icmp_error(rx, IcmpErr::kNoRoute);
    }
    if (!g_firewall) [[likely]] return relay(rx, hop);
    if (!fw_forward(rx, hop)) return;
    relay(rx, hop);
    for (Packet* p = fw_released(); p;) {
        Packet* next = p->next;
        const Rx later = rx_of(rx.ifc, p->frame + kEthHdr, p->len);
        if (fw_forward(later, hop)) relay(later, hop);
        usr::free(p);
        p = next;
    }
}

bool for_us(const Iface* ifc, const Ip& dst) {
    if (ifc->loopback()) return true;
    if (dst.loopback()) return false;
    if (dst.multicast() || link_broadcast(ifc, dst)) return true;
    const Iface* owner = iface_of(dst);
    if (!owner || owner == ifc) return owner != nullptr;
    if (!ifc->parent && !owner->parent) return true;
    // Multiple VLANs may share an EUI-64 link-local address.
    for (const IfAddr& a : ifc->addrs) if (a.ip == dst) return true;
    return false;
}

void input4(Iface* ifc, const uint8_t* p, size_t len, bool group, bool csum_ok) {
    const size_t hl = (p[0] & 15u) * 4u;
    const size_t total = len >= kHdr4 ? rd_be16(p + 2) : 0;
    if (hl < kHdr4 || total < hl || total > len || csum_end(csum_add(0, p, hl))) {
        ++g_stats.malformed;
        return;
    }
    Rx rx{ifc, ip_from(p + 12, true), ip_from(p + 16, true), p[9], p[8], group, p, total, csum_ok};
    if (!ifc->loopback() && (rx.src.loopback() || rx.src.multicast() || rx.src.broadcast())) return;
    const uint8_t* d = p + hl;
    const size_t n = total - hl;
    const uint16_t frag = rd_be16(p + 6);
    // Offers of a DHCP server reach the client before the interface has an address.
    if (ifc->ether() && ifc->use_dhcp && rx.proto == kProtoUdp && !(frag & 0x3FFFu) && n >= 8 && rd_be16(d + 2) == 68 && rd_be16(d) == 67) {
        if (rd_be16(d + 4) >= 8 && rd_be16(d + 4) <= n && (!rd_be16(d + 6) || rx.csum_ok || !csum_end(csum_add(csum_pseudo(rx.src, rx.dst, kProtoUdp, rd_be16(d + 4)), d, rd_be16(d + 4)))))
            dhcp_input(ifc, d + 8, rd_be16(d + 4) - 8u);
        return;
    }
    struct ClearPending { ~ClearPending() { if (g_nat) nat_clear_pending(); } } clear_pending;
    if (g_nat && !ifc->loopback() && !group) {
        const uint8_t* np = nullptr;
        if (nat_prerouting(ifc, p, total, &np)) {
            p = np;
            rx.src = ip_from(p + 12, true);
            rx.dst = ip_from(p + 16, true);
            rx.pkt = p;
            rx.csum_ok = false;
            d = p + hl;
        }
    }
    if (!for_us(ifc, rx.dst)) return forward(rx);
    if (!iface_of(rx.dst)) rx.group = true;
    if (frag & 0x3FFFu) return fragment_input(rx, rd_be16(p + 4), (frag & 0x1FFFu) * 8u, frag & 0x2000u, d, n);
    deliver(rx, d, n);
}

void input6(Iface* ifc, const uint8_t* p, size_t len, bool group, bool csum_ok) {
    const size_t payload = len >= kHdr6 ? rd_be16(p + 4) : 0;
    if (len < kHdr6 || kHdr6 + payload > len) {
        ++g_stats.malformed;
        return;
    }
    if (!ifc->loopback()) ++ifc->rx6;
    Rx rx{ifc, ip_from(p + 8, false), ip_from(p + 24, false), p[6], p[7], group, p, kHdr6 + payload, csum_ok};
    if (rx.src.v4() || rx.dst.v4() || rx.src.multicast() || (!ifc->loopback() && rx.src.loopback())) return;
    struct ClearPending { ~ClearPending() { if (g_nat) nat_clear_pending(); } } clear_pending;
    if (g_nat && !ifc->loopback() && !group) {
        const uint8_t* np = nullptr;
        if (nat_prerouting(ifc, p, kHdr6 + payload, &np)) {
            p = np;
            rx.src = ip_from(p + 8, false);
            rx.dst = ip_from(p + 24, false);
            rx.pkt = p;
            rx.csum_ok = false;
        }
    }
    if (!for_us(ifc, rx.dst)) return forward(rx);
    rx.group = rx.dst.multicast();
    const uint8_t* d = p + kHdr6;
    size_t n = payload;
    while (rx.proto == kNextHop || rx.proto == kNextRouting || rx.proto == kNextDest || rx.proto == kNextFrag) {
        rx.csum_ok = false;
        if (n < 8) return;
        const uint8_t next = d[0];
        if (rx.proto == kNextFrag) {
            const uint16_t field = rd_be16(d + 2);
            const uint32_t ident = rd_be32(d + 4);
            rx.proto = next;
            if (field & 0xFFF9u) return fragment_input(rx, ident, field & 0xFFF8u, field & 1u, d + 8, n - 8);
            d += 8, n -= 8;
            continue;
        }
        const size_t ext = (d[1] + 1u) * 8u;
        if (ext > n || (rx.proto == kNextRouting && d[3])) return; // source routes are not followed
        rx.proto = next;
        d += ext, n -= ext;
    }
    // DHCPv6 server replies to our link-local client port bypass the packet filter (like DHCPv4).
    if (ifc->dhcp6 && rx.proto == kProtoUdp && rx.src.link_local() && !rx.dst.multicast() &&
        n >= 8 && rd_be16(d + 2) == 546 && rd_be16(d) == 547) {
        const size_t ulen = rd_be16(d + 4);
        const bool summed = d[6] || d[7];
        if (ulen >= 8 && ulen <= n && summed &&
            (ifc->loopback() || rx.csum_ok || !csum_end(csum_add(csum_pseudo(rx.src, rx.dst, kProtoUdp, ulen), d, ulen))))
            dhcp6_input(ifc, rx.src, d + 8, ulen - 8u);
        return;
    }
    deliver(rx, d, n);
}

}

uint8_t* tx_l4(bool v4) { return g_tx + kEthHdr + (v4 ? kHdr4 : kHdr6); }

bool ip_output(const Hop& hop, const Ip& dst, uint8_t proto, size_t len, uint8_t ttl, bool dont_fragment) {
    return ip_output_at(hop, dst, proto, tx_l4(dst.v4()), len, ttl, dont_fragment);
}

bool ip_output_at(const Hop& hop, const Ip& dst, uint8_t proto, uint8_t* l4, size_t len, uint8_t ttl, bool dont_fragment) {
    const bool v4 = dst.v4();
    uint8_t* p = l4 - (v4 ? kHdr4 : kHdr6);
    const size_t total = (v4 ? kHdr4 : kHdr6) + len;
    if (total > 65535u) return false;
    if (v4) header4(p, hop.src, dst, proto, total, ttl, dont_fragment ? 0 : ++g_ident, dont_fragment ? 0x4000 : 0);
    else header6(p, hop.src, dst, proto, len, ttl);
    if (g_firewall && !hop.control && !hop.ifc->loopback() && !fw_out(hop, dst, p, total, total)) [[unlikely]] return false;
    if (g_nat && !hop.control && !hop.ifc->loopback() && !nat_postrouting(nullptr, hop.ifc, p, total, total, false)) [[unlikely]] return false;
    const size_t mtu = hop.ifc->ip_mtu(v4);
    if (total <= mtu) return link_output(hop.ifc, hop.next, p, total);
    if (dont_fragment) return false;
    const BondFlow flow = datagram_flow(hop.ifc, p, total, false);
    return v4 ? fragment4(hop.ifc, hop.next, p, total, mtu, flow) : fragment6(hop.ifc, hop.next, p, total, mtu, flow);
}

bool ip_output_iov(const Hop& hop, const Ip& dst, uint8_t proto,
                   const uint8_t* l4_hdr, size_t l4_hdr_len,
                   const uint8_t* p1, size_t len1, const uint8_t* p2, size_t len2,
                   uint8_t ttl, bool dont_fragment, const TxOffload* offload) {
    const bool v4 = dst.v4();
    const size_t ip_hl = v4 ? kHdr4 : kHdr6;
    const size_t l4_total = l4_hdr_len + len1 + len2;
    const size_t total = ip_hl + l4_total;
    if (total > 65535u || l4_hdr_len > 64u) return false;
    const bool is_tso = offload && (offload->flags & TxOffload::kTso) != 0u;
    const size_t mtu = hop.ifc->ip_mtu(v4);
    if (!is_tso && total > mtu) {
        if (dont_fragment || offload) return false;
        uint8_t* d = tx_l4(v4);
        copy_bytes(d, l4_hdr, l4_hdr_len);
        if (len1) copy_bytes(d + l4_hdr_len, p1, len1);
        if (len2) copy_bytes(d + l4_hdr_len + len1, p2, len2);
        return ip_output(hop, dst, proto, l4_total, ttl, false);
    }
    alignas(8) uint8_t hdr[kEthHdr + kHdr6 + 64];
    uint8_t* p = hdr + kEthHdr;
    if (v4) header4(p, hop.src, dst, proto, total, ttl, is_tso || !dont_fragment ? ++g_ident : 0, dont_fragment ? 0x4000 : 0);
    else header6(p, hop.src, dst, proto, l4_total, ttl);
    copy_bytes(p + ip_hl, l4_hdr, l4_hdr_len);
    if (g_firewall && !hop.control && !hop.ifc->loopback() && !fw_out(hop, dst, p, ip_hl + l4_hdr_len, total)) [[unlikely]] return false;
    if (g_nat && !hop.control && !hop.ifc->loopback()) {
        const bool csum_offload = offload && (offload->flags & TxOffload::kCsumL4) != 0u;
        if (!nat_postrouting(nullptr, hop.ifc, p, ip_hl + l4_hdr_len, total, csum_offload)) [[unlikely]] return false;
        if (csum_offload && static_cast<size_t>(offload->csum_offset) + 2u <= l4_hdr_len) {
            const Ip new_src = ip_from(v4 ? p + 12 : p + 8, v4);
            const Ip new_dst = ip_from(v4 ? p + 16 : p + 24, v4);
            const size_t pseudo_len = is_tso ? 0u : l4_total;
            csum_store(p + ip_hl + offload->csum_offset, static_cast<uint16_t>(~csum_end(csum_pseudo(new_src, new_dst, proto, pseudo_len))));
        }
    }
    // A datagram the NIC has no room for is lost on the way as any other; TCP keeps its segment.
    return link_output_iov(hop.ifc, hop.next, p, ip_hl + l4_hdr_len, p1, len1, p2, len2, offload) || proto != kProtoTcp;
}

void ip_input(Iface* ifc, const uint8_t* pkt, size_t len, bool group, bool csum_ok) {
    ++g_stats.received;
    if (!len) return;
    if ((pkt[0] >> 4) == 4) input4(ifc, pkt, len, group, csum_ok);
    else if ((pkt[0] >> 4) == 6) input6(ifc, pkt, len, group, csum_ok);
}

void icmp_error(const Rx& rx, IcmpErr err, uint32_t mtu, bool control) {
    const bool v4 = rx.src.v4();
    if (rx.group || rx.src.any() || rx.src.multicast() || rx.src.broadcast() || !rx.pkt_len) return;
    if (v4 && (rd_be16(rx.pkt + 6) & 0x1FFFu)) return;
    const size_t hl = v4 ? (rx.pkt[0] & 15u) * 4u : kHdr6;
    const uint8_t proto = v4 ? rx.pkt[9] : rx.pkt[6];
    if (proto == (v4 ? kProtoIcmp : kProtoIcmp6) && rx.pkt_len > hl) { // never about an error
        const uint8_t t = rx.pkt[hl];
        if (v4 ? t != 8 && t != 0 : t < 128) return;
    }
    Hop hop;
    if (!route_find(rx.src, iface_of(rx.dst) ? rx.dst : Ip{}, rx.src.link_local() ? rx.ifc : nullptr, &hop) || !icmp_allowed()) return;
    hop.control = control;
    struct Code { uint8_t t4, c4, t6, c6; };
    static constexpr Code kCodes[] = {{3, 0, 1, 0}, {3, 1, 1, 3}, {3, 3, 1, 4}, {3, 4, 2, 0}, {11, 0, 3, 0}, {11, 1, 3, 1}, {3, 13, 1, 1}, {3, 2, 4, 1}};
    const Code c = kCodes[static_cast<size_t>(err)];
    const size_t room = (v4 ? 576u - kHdr4 : 1280u - kHdr6) - 8u;
    const size_t n = rx.pkt_len < room ? rx.pkt_len : room;
    uint8_t* m = tx_l4(v4);
    copy_bytes(m + 8, rx.pkt, n);
    m[0] = v4 ? c.t4 : c.t6;
    m[1] = v4 ? c.c4 : c.c6;
    wr_be32(m + 4, err == IcmpErr::kNoProto && !v4 ? 6u : mtu);
    send_icmp(hop, rx.src, 8 + n);
}

void icmp_echo(const Hop& hop, const Ip& dst, uint16_t id, uint16_t seq) {
    const bool v4 = dst.v4();
    constexpr size_t kData = 56;
    uint8_t* m = tx_l4(v4);
    m[0] = v4 ? 8 : 128;
    m[1] = 0;
    wr_be16(m + 4, id);
    wr_be16(m + 6, seq);
    for (size_t i = 0; i < kData; ++i) m[8 + i] = static_cast<uint8_t>(i);
    send_icmp(hop, dst, 8 + kData);
}

void ip_undeliverable(const uint8_t* pkt, size_t len) {
    const Rx rx = rx_of(g_ifaces[0], pkt, len);
    if (iface_of(rx.src)) error_input(rx, IcmpErr::kNoHost, 0, pkt, len);
    else icmp_error(rx, IcmpErr::kNoHost);
}

void ip_detach(const Iface* ifc) {
    for (size_t i = g_parts.size(); i-- > 0;) if (g_parts[i]->ifc == ifc) drop_part(i);
}

void ip_timers() {
    for (size_t i = g_parts.size(); i-- > 0;) {
        Reassembly* r = g_parts[i];
        if (!due(r->until)) {
            wake_at(r->until);
            continue;
        }
        // With rules nobody has decided about this datagram, so its sender hears nothing.
        if (r->first.size() && !g_firewall) icmp_error(Rx{r->ifc, r->src, r->dst, r->proto, r->ttl, r->group, r->first.data(), r->first.size()}, IcmpErr::kReassembly);
        drop_part(i);
    }
}

void ip_text(Text& out) {
    out.str("forward=").str(g_forward ? "on" : "off").str(" received=").num(g_stats.received).str(" delivered=").num(g_stats.delivered);
    out.str(" forwarded=").num(g_stats.forwarded).str(" no_route=").num(g_stats.no_route).str(" malformed=").num(g_stats.malformed);
    out.str(" fragments=").num(g_stats.fragments).str(" reassembled=").num(g_stats.reassembled).str("\n");
}

} // namespace net
