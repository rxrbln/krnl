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

uint32_t parse_ip(const char* p) {
    uint32_t ip = 0;
    for (int i = 0; p && i < 4; ++i) {
        char* end = nullptr;
        const unsigned long v = strtoul(p, &end, 10);
        if (end == p || v > 255 || (i < 3 ? *end != '.' : (*end && *end != ' ' && *end != '\t' && *end != '\r' && *end != '\n'))) return 0;
        ip = ip << 8 | static_cast<uint32_t>(v);
        p = end + 1;
    }
    return ip;
}

// Name server: krnl "/dev/net/ip" ("... dns=1.2.3.4"), or Linux "/etc/resolv.conf" ("nameserver 1.2.3.4").
uint32_t find_dns() {
    char text[1024];
    int fd = open("/dev/net/ip", O_RDONLY);
    if (fd >= 0) {
        const ssize_t n = read(fd, text, sizeof(text) - 1u);
        close(fd);
        text[n > 0 ? n : 0] = 0;
        if (const char* p = strstr(text, "dns=")) {
            if (const uint32_t ip = parse_ip(p + 4)) return ip;
        }
    }
    fd = open("/etc/resolv.conf", O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        const ssize_t n = read(fd, text, sizeof(text) - 1u);
        close(fd);
        text[n > 0 ? n : 0] = 0;
        uint32_t fallback = 0;
        for (const char* line = text; *line;) {
            while (*line == ' ' || *line == '\t') ++line;
            if (!strncmp(line, "nameserver", 10) && (line[10] == ' ' || line[10] == '\t')) {
                const char* p = line + 10;
                while (*p == ' ' || *p == '\t') ++p;
                if (const uint32_t ip = parse_ip(p)) {
                    if ((ip >> 24) != 127u) return ip;
                    if (!fallback) fallback = ip;
                }
            }
            const char* nl = strchr(line, '\n');
            line = nl ? nl + 1 : line + strlen(line);
        }
        if (fallback) return fallback;
    }
    return 0;
}

} // namespace

uint32_t Nat::parse_ipv4(const char* text) {
    if (!text) return 0;
    uint32_t ip = 0;
    for (int i = 0; i < 4; ++i) {
        char* end = nullptr;
        const unsigned long v = strtoul(text, &end, 10);
        if (end == text || v > 255 || *end != (i < 3 ? '.' : '\0')) return 0;
        ip = ip << 8 | static_cast<uint32_t>(v);
        text = end + 1;
    }
    return ip;
}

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
    for (const Icmp& ic : _icmp)
        if (ic.fd >= 0) close(ic.fd);
    _icmp.clear();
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
    if (n < kArpBytes || rd_be16(p) != 1 || rd_be16(p + 2) != kEthIp || p[4] != 6 || p[5] != 4 || rd_be16(p + 6) != 1) return;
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
    if (n < kIpBytes) return;
    const uint8_t ver_ihl = p[0];
    if (ver_ihl >> 4 != 4) return;
    const size_t head = (ver_ihl & 15u) * 4u, total = rd_be16(p + 2);
    // A segment to be cut by the card may have more bytes than the length field can tell.
    const size_t end = total && total <= n ? total : n;
    if (head < kIpBytes || end < head) return;
    const uint16_t frag = rd_be16(p + 6);
    Packet q{rd_be32(p + 12), rd_be32(p + 16), p[9], p + head, end - head};
    const uint32_t offset = (frag & 0x1FFFu) * 8u;
    const bool more = (frag & 0x2000u) != 0u;
    bool reassembled = false;
    if (offset || more) { // the link keeps their order
        const uint32_t id = static_cast<uint32_t>(rd_be16(p + 4)) << 8 | q.proto;
        if (!offset) _fragments.clear(), _fragment_id = id, _fragment_src = q.src, _fragment_dst = q.dst;
        if (id != _fragment_id || q.src != _fragment_src || q.dst != _fragment_dst || offset != _fragments.size() || offset + q.size > 0xFFFFu || !_fragments.append(q.data, q.size)) return _fragments.clear();
        if (q.proto == kTcpProto) return _fragments.clear(); // TCP keeps to the MTU
        if (more) return;
        q.data = _fragments.data(), q.size = _fragments.size();
        reassembled = true;
    }
    deliver(q);
    if (reassembled) _fragments.clear();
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
    if (n < kEthBytes + kIpBytes + kTcpBytes || rd_be16(frame + 12) != kEthIp || (p[0] >> 4) != 4u || p[9] != kTcpProto || rd_be16(p + 6) & 0x3FFFu) return 0;
    const size_t head = (p[0] & 15u) * 4u;
    return head < kIpBytes || n < kEthBytes + head + 4u ? 0 : hash(rd_be16(p + head), rd_be32(p + 16), rd_be16(p + head + 2));
}

// With a segment size it is one packet of several segments, else one with more bytes than the MTU goes in fragments.
bool Nat::send_ip(uint32_t src, uint8_t proto, const uint8_t* head, size_t head_bytes, const uint8_t* data, size_t n, uint32_t dst, uint16_t segment) {
    if (head_bytes > 60u || n > 0xFFFFu - kIpBytes - head_bytes) return false;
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
    if (p.size < 8 || p.data[0] != 8) return;
    if (p.dst == kRouter || p.dst == kDns) {
        uint8_t head[8];
        memcpy(head, p.data, sizeof(head));
        head[0] = 0;
        wr_be16(head + 2, 0);
        wr_be16(head + 2, fold(sum(p.data + 8, p.size - 8, sum(head, sizeof(head)))));
        send_ip(p.dst, kIcmp, head, sizeof(head), p.data + 8, p.size - 8);
        return;
    }
    // Proxy external ICMP Echo via unprivileged IPPROTO_ICMP datagram sockets (Linux ping_group_range / krnl).
    const uint32_t to = host_address(p.dst);
    if (!to || (p.dst & ~0xFFu) == kNet || to == kBroadcast || to >> 28 == 14) return;
    const uint16_t gid = rd_be16(p.data + 4);
    Icmp* slot = nullptr;
    for (Icmp& ic : _icmp)
        if (ic.remote == p.dst && ic.guest_id == gid) { slot = &ic; break; }
    if (!slot) {
        if (_icmp.size() >= kMaxIcmp) {
            size_t oldest = 0;
            for (size_t i = 1; i < _icmp.size(); ++i)
                if (_icmp[i].used < _icmp[oldest].used) oldest = i;
            close(_icmp[oldest].fd);
            _icmp[oldest] = _icmp[_icmp.size() - 1u];
            _icmp.resize(_icmp.size() - 1u);
        }
        const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 1); // IPPROTO_ICMP = 1
        if (fd < 0) return;
        if (!_icmp.push({fd, p.dst, gid, _now})) {
            close(fd);
            return;
        }
        slot = &_icmp[_icmp.size() - 1u];
    }
    slot->used = _now;
    const sockaddr_in a = address(to, 0);
    sendto(slot->fd, p.data, p.size, MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&a), sizeof(a));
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
    bool any_dead = false;
    for (Tcp* c : _tcp) {
        if (c->state == Tcp::kDead) {
            any_dead = true;
            continue;
        }
        if (c->state == Tcp::kConnecting) continue;
        if (c->state == Tcp::kLinger) {
            if (c->ack_due) tcp_output(*c);
            continue;
        }
        if (c->state == Tcp::kSynSent || c->state == Tcp::kAccepted) {
            if (c->nxt == c->una) tcp_output(*c);
            continue;
        }
        const bool need_drain = c->to_host.size() || (c->guest_fin && !c->shut);
        if (need_drain) tcp_drain(*c);
        if (c->state == Tcp::kDead) {
            any_dead = true;
            continue;
        }
        const uint32_t known = c->told - c->rcv;
        const bool need_output = c->ack_due || c->to_guest.size() || (c->host_eof && !c->fin_acked) ||
                                 (!c->guest_fin && known < kTcpBuffer / 4 && c->space() >= known + kTcpBuffer / 4);
        if (need_output) tcp_output(*c);
        if (c->state == Tcp::kOpen && c->guest_fin && c->shut && c->fin_acked) {
            c->close_socket();
            c->state = Tcp::kLinger;
            c->timer = _now + kLinger;
        } else if (c->state == Tcp::kDead) {
            any_dead = true;
        }
    }
    if (any_dead) remove_dead();
}

void Nat::add_fds(usr::Vec<pollfd>& fds) {
    const size_t start = fds.size();
    for (const Udp* u : _udp) fds.push({u->fd, POLLIN, 0});
    for (const Icmp& ic : _icmp) fds.push({ic.fd, POLLIN, 0});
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
    if (_buffer.size() < 0x10000) _buffer.resize(0x10000);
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
        if (!u->published && now > u->used && now - u->used > kUdpIdle) {
            if (const auto it = _udp_map.find(udp_key(u->port, u->alias)); it != _udp_map.end() && it->second == u) _udp_map.erase(it);
            close(u->fd), delete u;
        } else {
            _udp[kept++] = u;
        }
    }
    _udp.resize(kept);
    size_t icmp_kept = 0;
    for (size_t i = 0; i < _icmp.size(); ++i) {
        Icmp& ic = _icmp[i];
        const bool ready = fds < end && fds->fd == ic.fd && (fds++->revents != 0);
        for (bool more = ready; more && _link.room();) {
            const ssize_t n = recv(ic.fd, _buffer.data(), _buffer.size(), MSG_DONTWAIT);
            more = n >= 8;
            if (!more) break;
            uint8_t head[8];
            memcpy(head, _buffer.data(), 8);
            head[0] = 0;
            wr_be16(head + 2, 0);
            wr_be16(head + 4, ic.guest_id); // restore guest's echo ID
            wr_be16(head + 2, fold(sum(_buffer.data() + 8, static_cast<size_t>(n - 8), sum(head, 8))));
            send_ip(ic.remote, kIcmp, head, 8, _buffer.data() + 8, static_cast<size_t>(n - 8));
            ic.used = now;
        }
        if (now > ic.used && now - ic.used > kUdpIdle) close(ic.fd);
        else _icmp[icmp_kept++] = ic;
    }
    _icmp.resize(icmp_kept);
#ifdef POLLERR
    constexpr short kPollErr = POLLERR | POLLNVAL;
#else
    constexpr short kPollErr = POLLNVAL;
#endif
    for (Tcp* c : _tcp) {
        if (c->state == Tcp::kDead) continue;
        const short events = c->events();
        const short ready = events && fds < end && fds->fd == c->fd ? fds++->revents : static_cast<short>(0);
        if (c->state == Tcp::kConnecting && ready) {
            int error = 0;
            socklen_t size = sizeof(error);
            if (getsockopt(c->fd, SOL_SOCKET, SO_ERROR, &error, &size) != 0 || error) tcp_fail(*c);
            else c->state = Tcp::kSynSent, c->timer = kNoTime;
            continue;
        }
        if (ready & kPollErr) {
            tcp_fail(*c);
            continue;
        }
        if (events & ready & POLLIN || (events & POLLIN && ready & POLLHUP)) {
            bool failed = false;
            while (c->to_guest.size() < kTcpBuffer) {
                const size_t room = kTcpBuffer - c->to_guest.size();
                const size_t want = room < _buffer.size() ? room : _buffer.size();
                const ssize_t n = recv(c->fd, _buffer.data(), want, MSG_DONTWAIT);
                if (n > 0) {
                    c->to_guest.append(_buffer.data(), static_cast<size_t>(n));
                    if (static_cast<size_t>(n) < want) break;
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
