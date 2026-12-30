// vrtl: NAT: UDP (IPv4 & IPv6) and DHCP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "nat_packet.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/netinet/in.h"
#include "libc/string.h"
#include "libc/sys/socket.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

constexpr size_t kIp6Bytes = 40;
constexpr Nat::Ip6 kRouter6{{0xFD, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02}};
constexpr Nat::Ip6 kDns6{{0xFD, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x03}};
constexpr Nat::Ip6 kRouterLl6{{0xFE, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02}};
constexpr Nat::Ip6 kRouterEui6{{0xFE, 0x80, 0, 0, 0, 0, 0, 0, 0x50, 0x55, 0x0A, 0xFF, 0xFE, 0x00, 0x03, 0x02}};
constexpr Nat::Ip6 kLoopback6{{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1}};

bool is_unspec6(const Nat::Ip6& a) {
    uint8_t acc = 0;
    for (uint8_t x : a.b) acc |= x;
    return acc == 0;
}
bool is_multicast6(const Nat::Ip6& a) { return a.b[0] == 0xFFu; }
bool is_link_local6(const Nat::Ip6& a) { return a.b[0] == 0xFEu && (a.b[1] & 0xC0u) == 0x80u; }
bool is_fd00_prefix(const Nat::Ip6& a) {
    if (a.b[0] != 0xFDu) return false;
    for (int i = 1; i < 8; ++i)
        if (a.b[i] != 0u) return false;
    return true;
}

} // namespace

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

void Nat::send_udp6(const Ip6& src, uint16_t sport, uint16_t dport, const uint8_t* data, size_t n, const Ip6& dst) {
    uint8_t h[kUdpBytes];
    if (n > kMtu - kIp6Bytes - sizeof(h)) return;
    const size_t all = n + sizeof(h);
    wr_be16(h, sport), wr_be16(h + 2, dport);
    wr_be16(h + 4, static_cast<uint16_t>(all));
    wr_be16(h + 6, 0);
    const uint16_t c = fold(sum(data, n, sum(h, sizeof(h), pseudo6(src, dst, kUdpProto, all))));
    wr_be16(h + 6, c ? c : 0xFFFFu);
    send_ip6(src, kUdpProto, h, sizeof(h), data, n, dst);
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
            _fds_dirty = true;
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
        _fds_dirty = true;
    }
    u->used = _now;
    const sockaddr_in a = address(to, dport);
    sendto(u->fd, data, n, MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&a), sizeof(a));
}

void Nat::udp6(const Packet6& p) {
    if (p.size < kUdpBytes) return;
    const uint16_t sport = rd_be16(p.data), dport = rd_be16(p.data + 2);
    const size_t length = rd_be16(p.data + 4);
    if (length < kUdpBytes || length > p.size || !dport) return;
    const uint8_t* data = p.data + kUdpBytes;
    const size_t n = length - kUdpBytes;

    const bool is_dns = (p.dst == kDns6);
    const bool is_router = (p.dst == kRouter6 || p.dst == kRouterLl6 || p.dst == kRouterEui6);
    if (is_dns && dport != 53u) return;
    uint32_t dns4 = 0;
    Ip6 target = p.dst;
    if (is_dns) {
        dns4 = host_address(kDns);
        if (!dns4) return;
    } else if (is_router) {
        if (!_allow_loopback) return;
        target = kLoopback6;
    } else if (is_multicast6(p.dst) || is_unspec6(p.dst) || is_link_local6(p.dst) || is_fd00_prefix(p.dst) ||
               (p.dst.b[0] == 0 && p.dst.b[1] == 0 && p.dst.b[2] == 0 && p.dst.b[3] == 0 &&
                p.dst.b[4] == 0 && p.dst.b[5] == 0 && p.dst.b[6] == 0 && p.dst.b[7] == 0 &&
                p.dst.b[8] == 0 && p.dst.b[9] == 0 && p.dst.b[10] == 0xFFu && p.dst.b[11] == 0xFFu) ||
               (p.dst == kLoopback6 && !_allow_loopback)) {
        return;
    }

    const bool has_alias = is_dns || is_router;
    Udp6* u = nullptr;
    for (Udp6* cand : _udp6) {
        if (cand->port == sport && cand->v4_dns == is_dns && cand->has_alias == has_alias && (!has_alias || cand->alias == p.dst)) {
            u = cand;
            break;
        }
    }
    if (!u) {
        if (_udp6.size() >= kMaxUdp) {
            size_t oldest = 0;
            for (size_t i = 1; i < _udp6.size(); ++i)
                if (_udp6[i]->used < _udp6[oldest]->used) oldest = i;
            close(_udp6[oldest]->fd);
            delete _udp6[oldest];
            _udp6[oldest] = _udp6[_udp6.size() - 1u];
            _udp6.resize(_udp6.size() - 1u);
            _fds_dirty = true;
        }
        const int fd = socket(is_dns ? AF_INET : AF_INET6, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd < 0) return;
        if (!is_dns) {
            int v6only = 1;
            (void)setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &v6only, sizeof(v6only));
        }
        u = new Udp6{sport, p.src, has_alias ? p.dst : Ip6{}, fd, _now, has_alias, is_dns};
        if (!u || !_udp6.push(u)) {
            close(fd);
            delete u;
            return;
        }
        _fds_dirty = true;
    }
    u->guest = p.src;
    u->used = _now;
    if (is_dns) {
        const sockaddr_in a = address(dns4, dport);
        sendto(u->fd, data, n, MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&a), sizeof(a));
    } else {
        sockaddr_in6 a{};
        a.sin6_family = AF_INET6;
        a.sin6_port = cpu_to_be16(dport);
        memcpy(a.sin6_addr.s6_addr, target.b, 16);
        sendto(u->fd, data, n, MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&a), sizeof(a));
    }
}

bool Nat::publish(int fd, uint16_t guest_port) {
    Udp* u = new Udp{guest_port, 0, fd, _now, true};
    if (u && _udp.push(u)) {
        _udp_published[guest_port] = u;
        _fds_dirty = true;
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
