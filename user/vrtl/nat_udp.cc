// vrtl: NAT: UDP and DHCP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "nat_packet.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/string.h"
#include "libc/sys/socket.h"
#include "libc/unistd.h"

namespace vrtl {

void Nat::send_udp(uint32_t src, uint16_t sport, uint16_t dport, const uint8_t* data, size_t n, uint32_t dst) {
    uint8_t h[kUdpBytes];
    if (n > 0xFFFFu - kIpBytes - sizeof(h)) return;
    const size_t all = n + sizeof(h);
    wr_be16(h, sport), wr_be16(h + 2, dport);
    wr_be16(h + 4, static_cast<uint16_t>(all));
    wr_be16(h + 6, 0);
    if (!_link.completes_checksums()) {
        const uint16_t c = fold(sum(data, n, sum(h, sizeof(h), pseudo(src, dst, kUdpProto, all))));
        wr_be16(h + 6, c ? c : 0xFFFFu);
    }
    send_ip(src, kUdpProto, h, sizeof(h), data, n, dst);
}

Nat::Udp* Nat::find_published_udp(uint16_t port) const {
    const auto it = _udp_published.find(port);
    return it == _udp_published.end() ? nullptr : it->second;
}

void Nat::udp(const Packet& p) {
    if (p.size < kUdpBytes) return;
    const uint16_t sport = rd_be16(p.data), dport = rd_be16(p.data + 2);
    const size_t length = rd_be16(p.data + 4);
    if (length < kUdpBytes || length > p.size) return;
    const uint8_t* data = p.data + kUdpBytes;
    const size_t n = length - kUdpBytes;
    if (dport == 67 && sport == 68) return dhcp(data, n);
    if (!dport) return;
    const bool own = (p.dst & ~0xFFu) == kNet;
    Udp* const pub = find_published_udp(sport);
    bool pub_loopback = false;
    if (pub && p.dst == kRouter) {
        if (const auto it = _udp_peers.find(sport); it != _udp_peers.end())
            pub_loopback = it->second.ip == kLoopback && it->second.port == dport;
    }
    if (p.dst == kDns && dport != 53u) return;
    const uint32_t to = pub_loopback ? kLoopback : host_address(p.dst);
    if ((own && p.dst != kRouter && p.dst != kDns) || !to || to == kBroadcast || (to >> 28) >= 14u) return; // no broadcasts, multicasts or reserved
    const uint32_t alias = own ? p.dst : 0;
    Udp* u = (pub && alias != kDns) ? pub : nullptr;
    if (!u) {
        if (const auto it = _udp_map.find(udp_key(sport, alias)); it != _udp_map.end()) u = it->second;
    }
    if (!u) {
        if (_udp.size() >= kMaxUdp) {
            size_t oldest = _udp.size();
            for (size_t i = 0; i < _udp.size(); ++i)
                if (!_udp[i]->published && (oldest == _udp.size() || _udp[i]->used < _udp[oldest]->used)) oldest = i;
            if (oldest == _udp.size()) return;
            Udp* const dead = _udp[oldest];
            if (const auto it = _udp_map.find(udp_key(dead->port, dead->alias)); it != _udp_map.end() && it->second == dead) _udp_map.erase(it);
            close(dead->fd);
            delete dead;
            _udp[oldest] = _udp[_udp.size() - 1u];
            _udp.resize(_udp.size() - 1u);
        }
        const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd < 0) return;
        u = new Udp{sport, alias, fd, _now};
        if (!u || !_udp.push(u)) {
            close(fd);
            delete u;
            return;
        }
        _udp_map[udp_key(sport, alias)] = u;
    }
    u->used = _now;
    const sockaddr_in a = address(to, dport);
    sendto(u->fd, data, n, MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&a), sizeof(a));
}

bool Nat::publish(int fd, uint16_t guest_port) {
    Udp* u = new Udp{guest_port, 0, fd, _now, true};
    if (u && _udp.push(u)) {
        _udp_published[guest_port] = u;
        return true;
    }
    delete u;
    return false;
}

void Nat::dhcp(const uint8_t* p, size_t n) {
    constexpr size_t kOptions = 240;
    constexpr uint32_t kCookie = 0x63825363;
    constexpr uint8_t kDiscover = 1, kOffer = 2, kRequest = 3, kDhcpAck = 5;
    if (n < kOptions || p[0] != 1 || rd_be32(p + 236) != kCookie) return;
    uint8_t type = 0;
    for (size_t at = kOptions; at < n && p[at] != 255;) {
        if (p[at] == 0) {
            ++at;
            continue;
        }
        if (at + 1u >= n) break;
        const size_t opt_len = p[at + 1u];
        if (opt_len > n - at - 2u) break;
        if (p[at] == 53 && opt_len >= 1u) type = p[at + 2u];
        at += 2u + opt_len;
    }
    if (type != kDiscover && type != kRequest) return;
    uint8_t out[300]{};
    out[0] = 2;
    memcpy(out + 1, p + 1, 7);                 // hardware type, transaction
    wr_be32(out + 16, kGuest), wr_be32(out + 20, kRouter);
    memcpy(out + 28, p + 28, 16);
    wr_be32(out + 236, kCookie);
    uint8_t* o = out + kOptions;
    *o++ = 53, *o++ = 1, *o++ = type == kDiscover ? kOffer : kDhcpAck;
    auto option = [&o](uint8_t code, uint32_t v) {
        *o++ = code, *o++ = 4;
        wr_be32(o, v);
        o += 4;
    };
    option(54, kRouter);     // server
    option(51, 86400);       // lease
    option(1, 0xFFFFFF00u);  // mask
    option(3, kRouter);
    option(6, kDns);
    *o = 255;
    send_udp(kRouter, 67, 68, out, sizeof(out), kBroadcast); // it has no address yet
}

} // namespace vrtl
