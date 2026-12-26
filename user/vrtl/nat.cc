// vrtl: NAT: Ethernet, ARP, IP and ICMP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "nat_packet.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/socket.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

// The name server that net-srv uses: "... dns=1.2.3.4"
uint32_t find_dns() {
    char text[512];
    const int fd = open("/dev/net/ip", O_RDONLY);
    const ssize_t n = fd >= 0 ? read(fd, text, sizeof(text) - 1u) : -1;
    if (fd >= 0) close(fd);
    text[n > 0 ? n : 0] = 0;
    const char* p = strstr(text, "dns=");
    uint32_t ip = 0;
    if (p) p += 4;
    for (int i = 0; p && i < 4; ++i) {
        char* end = nullptr;
        ip = ip << 8 | (static_cast<uint32_t>(strtoul(p, &end, 10)) & 0xFFu);
        if (end == p || (i < 3 && *end != '.')) return 0;
        p = end + 1;
    }
    return ip;
}

} // namespace

Nat::Nat(Link& link, const uint8_t* guest_mac, bool allow_loopback) : _link(link), _allow_loopback(allow_loopback) {
    memcpy(_guest_mac, guest_mac, sizeof(_guest_mac));
}

Nat::~Nat() {
    reset();
    _udp_published.clear();
    for (Udp* u : _udp) close(u->fd), delete u;
}

void Nat::reset() {
    size_t kept = 0;
    _udp_map.clear();
    _udp_peers.clear();
    for (Udp* u : _udp) {
        if (u->published) _udp[kept++] = u;
        else close(u->fd), delete u;
    }
    _udp.resize(kept);
    _tcp_map.clear();
    for (Tcp* c : _tcp) c->close_socket(), delete c;
    _tcp.clear(), _fragments.clear();
    _polled_fds = 0;
}

uint32_t Nat::host_address(uint32_t ip) {
    if (ip == kDns) {
        if (!_host_dns) _host_dns = find_dns();
        return _host_dns;
    }
    if (ip == kRouter) return _allow_loopback ? kLoopback : 0;
    if ((ip >> 24) == 0 || (ip >> 16) == (169u << 8 | 254u)) return 0;
    if ((ip >> 24) == 127 && !_allow_loopback) return 0;
    return ip;
}

// --- Frames ---

void Nat::input(const uint8_t* frame, size_t n) {
    _now = now_ns();
    input_at(frame, n);
}

void Nat::input_at(const uint8_t* frame, size_t n) {
    if (n < kEthBytes) return;
    if (!(frame[6] & 1u)) memcpy(_guest_mac, frame + 6, sizeof(_guest_mac));
    const uint16_t type = rd_be16(frame + 12);
    if (type == kEthArp) arp(frame + kEthBytes, n - kEthBytes);
    else if (type == kEthIp) ip(frame + kEthBytes, n - kEthBytes);
}

// The router answers for each address of the network but the guest's.
void Nat::arp(const uint8_t* p, size_t n) {
    constexpr size_t kArpBytes = 28;
    if (n < kArpBytes || rd_be16(p + 6) != 1) return;
    const uint32_t from = rd_be32(p + 14), to = rd_be32(p + 24);
    if ((to & ~0xFFu) != kNet || to == kGuest || to == from) return;
    uint8_t out[kEthBytes + kArpBytes];
    memcpy(out, _guest_mac, 6), memcpy(out + 6, kRouterMac, 6);
    wr_be16(out + 12, kEthArp);
    uint8_t* a = out + kEthBytes;
    memcpy(a, p, 6);
    wr_be16(a + 6, 2);
    memcpy(a + 8, kRouterMac, 6), wr_be32(a + 14, to);
    memcpy(a + 18, _guest_mac, 6), wr_be32(a + 24, from);
    _link.send({out, sizeof(out), nullptr, 0});
}

void Nat::ip(const uint8_t* p, size_t n) {
    if (n < kIpBytes || p[0] >> 4 != 4) return;
    const size_t head = (p[0] & 15u) * 4u, total = rd_be16(p + 2);
    // A segment to be cut by the card may have more bytes than the length field can tell.
    const size_t end = total && total <= n ? total : n;
    if (head < kIpBytes || end < head) return;
    Packet q{rd_be32(p + 12), rd_be32(p + 16), p[9], p + head, end - head};
    const uint32_t offset = (rd_be16(p + 6) & 0x1FFFu) * 8u;
    const bool more = rd_be16(p + 6) & 0x2000u;
    if (offset || more) { // the link keeps their order
        const uint32_t id = static_cast<uint32_t>(rd_be16(p + 4)) << 8 | q.proto;
        if (!offset) _fragments.clear(), _fragment_id = id;
        if (id != _fragment_id || offset != _fragments.size() || offset + q.size > 0xFFFFu) return _fragments.clear();
        _fragments.append(q.data, q.size);
        if (more || q.proto == kTcpProto) return; // TCP keeps to the MTU
        q.data = _fragments.data(), q.size = _fragments.size();
    }
    deliver(q);
}

void Nat::deliver(const Packet& p) {
    if (p.proto == kTcpProto) tcp(p);
    else if (p.proto == kUdpProto) udp(p);
    else if (p.proto == kIcmp) icmp(p);
}

uint32_t Nat::hash(uint16_t guest_port, uint32_t remote, uint16_t remote_port) {
    const uint32_t h = (remote ^ (static_cast<uint32_t>(guest_port) << 16 | remote_port)) * 2654435761u;
    return h ^ h >> 16;
}

uint32_t Nat::hash(const uint8_t* frame, size_t n) {
    const uint8_t* p = frame + kEthBytes;
    if (n < kEthBytes + kIpBytes + kTcpBytes || rd_be16(frame + 12) != kEthIp || p[9] != kTcpProto || rd_be16(p + 6) & 0x3FFFu) return 0;
    const size_t head = (p[0] & 15u) * 4u;
    return n < kEthBytes + head + 4u ? 0 : hash(rd_be16(p + head), rd_be32(p + 16), rd_be16(p + head + 2));
}

// With a segment size it is one packet of several segments, else one with more bytes than the MTU goes in fragments.
bool Nat::send_ip(uint32_t src, uint8_t proto, const uint8_t* head, size_t head_bytes, const uint8_t* data, size_t n, uint32_t dst, uint16_t segment) {
    ++_ip_id;
    constexpr size_t kPart = (kMtu - kIpBytes) & ~7u;
    const size_t all = head_bytes + n;
    for (size_t at = 0; at < all;) {
        const bool whole = segment || all <= kMtu - kIpBytes, last = whole || all - at <= kPart;
        const size_t part = last ? all - at : kPart, from_head = at ? 0 : head_bytes;
        uint8_t out[kEthBytes + kIpBytes + 60];
        memcpy(out, _guest_mac, 6), memcpy(out + 6, kRouterMac, 6);
        wr_be16(out + 12, kEthIp);
        uint8_t* h = out + kEthBytes;
        h[0] = 0x45, h[1] = 0;
        wr_be16(h + 2, static_cast<uint16_t>(kIpBytes + part));
        wr_be16(h + 4, _ip_id);
        wr_be16(h + 6, static_cast<uint16_t>(at / 8u | (last ? 0u : 0x2000u)));
        h[8] = 64, h[9] = proto;
        wr_be16(h + 10, 0);
        wr_be32(h + 12, src), wr_be32(h + 16, dst);
        wr_be16(h + 10, fold(sum(h, kIpBytes)));
        if (from_head) memcpy(h + kIpBytes, head, head_bytes);
        const bool completes = proto == kTcpProto && _link.completes_checksums();
        if (!_link.send({out, kEthBytes + kIpBytes + from_head, data ? data + (at ? at - head_bytes : 0) : nullptr, part - from_head,
                         static_cast<uint16_t>(completes ? kEthBytes + kIpBytes : 0), segment})) return false;
        at += part;
    }
    return true;
}

void Nat::icmp(const Packet& p) {
    if (p.size < 8 || p.data[0] != 8 || (p.dst != kRouter && p.dst != kDns)) return; // only the router answers
    uint8_t head[8];
    memcpy(head, p.data, sizeof(head));
    head[0] = 0;
    wr_be16(head + 2, 0);
    wr_be16(head + 2, fold(sum(p.data + 8, p.size - 8, sum(head, sizeof(head)))));
    send_ip(p.dst, kIcmp, head, sizeof(head), p.data + 8, p.size - 8);
}

void Nat::remove_dead() {
    size_t kept = 0;
    for (size_t i = 0; i < _tcp.size(); ++i) {
        if (_tcp[i]->state != Tcp::kDead) {
            _tcp[kept++] = _tcp[i];
            continue;
        }
        unindex_tcp(_tcp[i]);
        _tcp[i]->close_socket();
        delete _tcp[i];
    }
    _tcp.resize(kept);
}

void Nat::flush() {
    for (Tcp* c : _tcp) {
        if (c->state == Tcp::kOpen && (c->to_host.size() || (c->guest_fin && !c->shut))) tcp_drain(*c);
        if (c->state != Tcp::kDead) tcp_output(*c);
        if (c->state == Tcp::kOpen && c->guest_fin && c->shut && c->fin_acked) {
            c->close_socket();
            c->state = Tcp::kLinger;
            c->timer = _now + kLinger;
        }
    }
    remove_dead();
}

void Nat::add_fds(usr::Vec<pollfd>& fds) {
    const size_t start = fds.size();
    for (const Udp* u : _udp) fds.push({u->fd, POLLIN, 0});
    for (const Tcp* c : _tcp)
        if (c->events()) fds.push({c->fd, c->events(), 0});
    _polled_fds = fds.size() - start;
}

uint64_t Nat::deadline() const {
    uint64_t t = kNoTime;
    for (const Tcp* c : _tcp)
        if (c->timer < t) t = c->timer;
    return t;
}

void Nat::service(const pollfd*& fds, uint64_t now) {
    const pollfd* const end = fds + _polled_fds;
    service(fds, end, now);
    fds = end;
}

void Nat::service(const pollfd* fds, const pollfd* end, uint64_t now) {
    _now = now;
    _buffer.resize(0x10000);
    size_t kept = 0;
    for (size_t i = 0; i < _udp.size(); ++i) {
        Udp* u = _udp[i];
        const bool ready = fds < end && fds->fd == u->fd && (fds++->revents != 0);
        for (bool more = ready; more && _link.room();) {
            sockaddr_in from{};
            socklen_t size = sizeof(from);
            const ssize_t n = recvfrom(u->fd, _buffer.data(), _buffer.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &size);
            more = n >= 0;
            if (!more) break;
            const uint32_t ip = be32_to_cpu(from.sin_addr.s_addr);
            const uint16_t peer_port = be16_to_cpu(from.sin_port);
            if (u->published) _udp_peers[u->port] = {ip, peer_port};
            send_udp(u->alias ? u->alias : u->published ? seen_from_guest(ip) : ip, peer_port, u->port, _buffer.data(), static_cast<size_t>(n));
            u->used = now;
        }
        if (!u->published && now - u->used > kUdpIdle) {
            if (const auto it = _udp_map.find(udp_key(u->port, u->alias)); it != _udp_map.end() && it->second == u) _udp_map.erase(it);
            close(u->fd), delete u;
        } else {
            _udp[kept++] = u;
        }
    }
    _udp.resize(kept);
#ifdef POLLERR
    constexpr short kPollErr = POLLERR | POLLNVAL;
#else
    constexpr short kPollErr = POLLNVAL;
#endif
    for (Tcp* c : _tcp) {
        const short events = c->events();
        const short ready = events && fds < end && fds->fd == c->fd ? fds++->revents : static_cast<short>(0);
        if (c->state == Tcp::kConnecting && ready) {
            int error = 0;
            socklen_t size = sizeof(error);
            if (getsockopt(c->fd, SOL_SOCKET, SO_ERROR, &error, &size) != 0 || error) tcp_fail(*c);
            else c->state = Tcp::kSynSent;
            continue;
        }
        if (ready & kPollErr) {
            tcp_fail(*c);
            continue;
        }
        if (events & ready & POLLIN || (events & POLLIN && ready & POLLHUP)) {
            bool failed = false;
            while (c->to_guest.size() < kTcpBuffer) {
                const ssize_t n = recv(c->fd, _buffer.data(), _buffer.size(), MSG_DONTWAIT);
                if (n > 0) {
                    c->to_guest.append(_buffer.data(), static_cast<size_t>(n));
                } else if (n == 0) {
                    c->host_eof = true;
                    break;
                } else {
                    if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                        tcp_fail(*c);
                        failed = true;
                    }
                    break;
                }
            }
            if (failed) continue;
        }
        if (now >= c->timer) tcp_timer(*c);
    }
    flush();
}

} // namespace vrtl
