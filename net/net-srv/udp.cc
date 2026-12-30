// UDP sockets
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"

namespace net {
namespace {

constexpr size_t kHdr = 8;
constexpr size_t kMaxQueued = sizeof(void*) == 4 ? 128u * 1024u : 1024u * 1024u;
constexpr uint16_t kFirstPort = 32768, kPorts = 28232;
constexpr uint16_t kEchoPort = 9000; // answered on the loopback interface when no one else does

Vec<Udp*> g_socks;

bool port_used(uint16_t port, const Ip& ip, const Udp* except) {
    for (const Udp* u : g_socks)
        if (u != except && u->lport == port &&
            !(except && except->records && u->records && u->local.v4() != ip.v4()) && (u->local.any() || ip.any() || u->local == ip)) return true;
    return false;
}

// The data is behind the header at `d`, which is filled in.
bool output_at(const Hop& hop, const Ip& dst, uint16_t sport, uint16_t dport, uint8_t* d, size_t len, uint8_t ttl) {
    wr_be16(d, sport);
    wr_be16(d + 2, dport);
    wr_be16(d + 4, static_cast<uint16_t>(kHdr + len));
    d[6] = d[7] = 0;
    uint16_t sum = csum_end(csum_add(csum_pseudo(hop.src, dst, kProtoUdp, kHdr + len), d, kHdr + len));
    if (!sum) sum = 0xFFFFu; // zero would mean "no checksum"
    csum_store(d + 6, sum);
    return ip_output_at(hop, dst, kProtoUdp, d, kHdr + len, ttl, false);
}

bool output(const Hop& hop, const Ip& dst, uint16_t sport, uint16_t dport, const void* data, size_t len, uint8_t ttl) {
    const bool v4 = dst.v4();
    const size_t ip_hl = v4 ? 20u : 40u;
    const NicDev* nic = hop.ifc->nic;
    if (nic && !hop.ifc->watched() && nic->tx_frame_iov && ip_hl + kHdr + len <= hop.ifc->ip_mtu(v4) &&
        (link_broadcast(hop.ifc, hop.next) || hop.next.multicast() || neigh_mac(hop.ifc, hop.next) != nullptr)) {
        uint8_t uh[kHdr];
        wr_be16(uh, sport);
        wr_be16(uh + 2, dport);
        wr_be16(uh + 4, static_cast<uint16_t>(kHdr + len));
        uh[6] = uh[7] = 0;
        if (v4 && (nic->offloads & kNicOffloadTxCsum4) != 0u) {
            csum_store(uh + 6, static_cast<uint16_t>(~csum_end(csum_pseudo(hop.src, dst, kProtoUdp, kHdr + len))));
            TxOffload off;
            off.flags = TxOffload::kCsumL4 | TxOffload::kUdp;
            off.l2_len = kEthHdr;
            off.l3_len = 20u;
            off.l4_len = kHdr;
            off.csum_start = static_cast<uint16_t>(kEthHdr + 20u);
            off.csum_offset = 6u;
            return ip_output_iov(hop, dst, kProtoUdp, uh, kHdr, static_cast<const uint8_t*>(data), len, nullptr, 0, ttl, false, &off);
        }
        uint32_t acc = csum_add(csum_pseudo(hop.src, dst, kProtoUdp, kHdr + len), uh, kHdr);
        if (len) acc = csum_add(acc, data, len);
        uint16_t sum = csum_end(acc);
        if (!sum) sum = 0xFFFFu; // zero would mean "no checksum"
        csum_store(uh + 6, sum);
        return ip_output_iov(hop, dst, kProtoUdp, uh, kHdr, static_cast<const uint8_t*>(data), len, nullptr, 0, ttl, false, nullptr);
    }
    uint8_t* d = tx_l4(v4);
    copy_bytes(d + kHdr, data, len);
    return output_at(hop, dst, sport, dport, d, len, ttl);
}

void deliver(Udp* u, const Rx& rx, uint16_t sport, const uint8_t* data, size_t len) {
    ++u->rx;
    if (u->sink) return u->sink(u->ctx, rx, sport, data, len);
    const size_t size = sizeof(Dgram) + len;
    auto* g = u->queued + size > kMaxQueued ? nullptr : static_cast<Dgram*>(usr::malloc(size));
    if (!g) {
        ++u->lost;
        return;
    }
    g->next = nullptr;
    g->src = rx.src;
    g->port = sport;
    g->len = static_cast<uint32_t>(len);
    copy_bytes(g->data, data, len);
    (u->tail ? u->tail->next : u->head) = g;
    u->tail = g;
    u->queued += size;
}

}

Udp* udp_create() {
    Udp* u = make<Udp>();
    if (!u) return nullptr;
    const uint32_t start = random32() % kPorts;
    bool found = false;
    for (uint32_t i = 0; i < kPorts; ++i) {
        const uint16_t cand = static_cast<uint16_t>(kFirstPort + (start + i) % kPorts);
        if (!port_used(cand, Ip{}, nullptr)) {
            u->lport = cand;
            found = true;
            break;
        }
    }
    if (!found || !g_socks.push(u)) {
        destroy(u);
        return nullptr;
    }
    return u;
}

bool udp_port_in_use(const Ip& ip, uint16_t port) { return port_used(port, ip, nullptr); }

void udp_free(Udp* u) {
    if (!u) return;
    for (size_t i = 0; i < g_socks.size(); ++i) {
        if (g_socks[i] != u) continue;
        g_socks[i] = g_socks.back();
        g_socks.pop();
        break;
    }
    while (u->head) udp_pop(u);
    destroy(u);
}

int32_t udp_bind(Udp* u, const Ip& ip, uint16_t port) {
    if (u->records && u->local.v4() != ip.v4()) return abi::kErrInval;
    if (!ip.any() && !iface_of(ip)) return abi::kErrInval;
    if (port_used(port ? port : u->lport, ip, u)) return abi::kErrExists;
    if (port) u->lport = port;
    u->local = ip;
    return abi::kErrOk;
}

int32_t udp_send(Udp* u, const Ip& dst, uint16_t port, const void* data, size_t len) {
    if (u->refused) {
        u->refused = false;
        return abi::kErrReset;
    }
    if (!port || len > 65535u - 48u) return abi::kErrInval;
    Hop hop;
    if (!route_find(dst, u->local, u->ifc, &hop)) return abi::kErrReset;
    if (!u->broadcast && link_broadcast(hop.ifc, dst)) return abi::kErrPerm;
    ++u->tx;
    return output(hop, dst, u->lport, port, data, len, dst.multicast() ? 1 : 64) ? static_cast<int32_t>(len) : abi::kErrReset;
}

int32_t udp_send_in_place(Udp* u, const Ip& src, const Ip& dst, uint16_t port, Iface* ifc, uint8_t* data, size_t len) {
    Hop hop;
    if (!port || len > 65535u - 48u) return abi::kErrInval;
    if (!route_find(dst, src, ifc, &hop, false) || link_broadcast(hop.ifc, dst)) return abi::kErrReset;
    ++u->tx;
    return output_at(hop, dst, u->lport, port, data - kHdr, len, 64) ? static_cast<int32_t>(len) : abi::kErrReset;
}

void udp_raw(Iface* ifc, const Ip& src, uint16_t sport, const Ip& dst, uint16_t dport, const void* data, size_t len) {
    Hop hop;
    if (dst.broadcast() || !route_find(dst, src, ifc, &hop)) hop = Hop{ifc, dst, src};
    hop.control = true;
    (void)output(hop, dst, sport, dport, data, len, 64);
}

void udp_pop(Udp* u) {
    Dgram* g = u->head;
    if (!g) return;
    u->head = g->next;
    if (!u->head) u->tail = nullptr;
    u->queued -= sizeof(Dgram) + g->len;
    usr::free(g);
}

void udp_input(const Rx& rx, const uint8_t* d, size_t len) {
    if (len < kHdr) return;
    const size_t ulen = rd_be16(d + 4);
    if (ulen < kHdr || ulen > len) return;
    const bool summed = d[6] || d[7];
    if (!summed && !rx.src.v4()) return;
    if (summed && !rx.ifc->loopback() && !rx.csum_ok && csum_end(csum_add(csum_pseudo(rx.src, rx.dst, kProtoUdp, ulen), d, ulen))) return;
    const uint16_t sport = rd_be16(d), dport = rd_be16(d + 2);
    Udp* best = nullptr;
    int score = -1;
    bool found = false;
    for (size_t i = g_socks.size(); i-- > 0;) {
        if (i >= g_socks.size()) i = g_socks.size() - 1;
        Udp* u = g_socks[i];
        if (u->lport != dport || (u->ifc && !rx.ifc->loopback() && u->ifc != rx.ifc)) continue;
        if (u->records && u->local.v4() != rx.src.v4()) continue;
        if (u->connected && (u->rport != sport || !(u->remote == rx.src))) continue;
        if (rx.group) { // every listener gets a copy (reverse iter safe if sink closes socket)
            if (u->local.any() || iface_of(u->local) == rx.ifc) found = true, deliver(u, rx, sport, d + kHdr, ulen - kHdr);
            continue;
        }
        if (!u->local.any() && !(u->local == rx.dst)) continue;
        const int s = (u->connected ? 2 : 0) + (u->local.any() ? 0 : 1);
        if (s > score) best = u, score = s;
    }
    if (rx.group || found) return;
    if (best) return deliver(best, rx, sport, d + kHdr, ulen - kHdr);
    Hop hop;
    if (dport == kEchoPort && sport != kEchoPort && rx.dst.loopback() && route_find(rx.src, rx.dst, nullptr, &hop)) {
        (void)output(hop, rx.src, dport, sport, d + kHdr, ulen - kHdr, 64);
        return;
    }
    icmp_error(rx, IcmpErr::kNoPort);
}

void udp_error(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport) {
    for (Udp* u : g_socks)
        if (u->connected && u->lport == lport && u->rport == rport && u->remote == remote && (u->local.any() || u->local == local)) u->refused = true;
}

void udp_detach(const Iface* ifc) {
    for (Udp* u : g_socks) if (u->ifc == ifc) u->ifc = nullptr, u->refused = true;
}

} // namespace net
