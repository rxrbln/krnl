// vrtl: NAT: TCP. vrtl is the guest's peer, and the host's stack that of the remote one.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "nat_packet.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/string.h"
#include "libc/sys/socket.h"
#include "libc/unistd.h"

namespace vrtl {

void Nat::Tcp::read_options(const uint8_t* p, size_t head) {
    for (size_t at = kTcpBytes; at < head && p[at] != 0;) {
        if (p[at] == 1) {
            ++at;
            continue;
        }
        if (at + 1 >= head || p[at + 1] < 2 || at + p[at + 1] > head) break;
        if (p[at] == 2 && p[at + 1] == 4) mss = rd_be16(p + at + 2);
        if (p[at] == 3 && p[at + 1] == 3) scaled = true, guest_shift = p[at + 2] < 14 ? p[at + 2] : 14;
        at += p[at + 1];
    }
    if (mss < 64) mss = 64;
    if (mss > kMtu - kIpBytes - kTcpBytes) mss = kMtu - kIpBytes - kTcpBytes;
}

// False if the link has no room for it.
bool Nat::tcp_segment(Tcp& c, uint32_t seq, uint8_t flags, const uint8_t* data, size_t n) {
    uint8_t h[kTcpBytes + 8];
    const size_t head = flags & kSyn ? sizeof(h) : kTcpBytes;
    const uint8_t shift = c.scaled && !(flags & kSyn) ? kWindowShift : 0;
    size_t window = c.space() >> shift;
    if (window > 0xFFFFu) window = 0xFFFFu;
    wr_be16(h, c.remote_port), wr_be16(h + 2, c.port);
    wr_be32(h + 4, seq), wr_be32(h + 8, c.rcv);
    h[12] = static_cast<uint8_t>(head / 4u << 4), h[13] = flags;
    wr_be16(h + 14, static_cast<uint16_t>(window));
    wr_be16(h + 16, 0), wr_be16(h + 18, 0);
    if (flags & kSyn) {
        h[20] = 2, h[21] = 4;
        wr_be16(h + 22, kMtu - kIpBytes - kTcpBytes);
        h[24] = 1, h[25] = c.scaled ? 3 : 1, h[26] = c.scaled ? 3 : 1, h[27] = c.scaled ? kWindowShift : 1; // or padding
    }
    const uint32_t to_all = pseudo(c.remote, kGuest, kTcpProto, head + n);
    wr_be16(h + 16, _link.completes_checksums() ? static_cast<uint16_t>(~fold(to_all)) : fold(sum(data, n, sum(h, head, to_all))));
    if (!send_ip(c.remote, kTcpProto, h, head, data, n, kGuest, n > c.mss ? c.mss : uint16_t{0})) return false;
    c.told = c.rcv + static_cast<uint32_t>(window << shift);
    c.ack_due = false;
    return true;
}

// A reset for a segment that belongs to nothing
void Nat::refuse(const Packet& p) {
    const uint8_t flags = p.data[13];
    if (flags & kRst) return;
    Tcp c{.remote = p.dst, .port = rd_be16(p.data), .remote_port = rd_be16(p.data + 2), .fd = -1};
    const size_t head = (p.data[12] >> 4) * 4u;
    c.rcv = rd_be32(p.data + 4) + static_cast<uint32_t>(p.size > head ? p.size - head : 0) + !!(flags & kSyn) + !!(flags & kFin);
    tcp_segment(c, flags & kAck ? rd_be32(p.data + 8) : 0, flags & kAck ? kRst : kRst | kAck, nullptr, 0);
}

void Nat::unindex_tcp(const Tcp* c) {
    const auto it = _tcp_map.find({c->remote, c->port, c->remote_port});
    if (it != _tcp_map.end() && it->second == c) _tcp_map.erase(it);
}

bool Nat::add_tcp(Tcp* c) {
    if (_tcp.size() >= kMaxTcp) remove_dead();
    if (!c || _tcp.size() >= kMaxTcp || !_tcp.push(c)) {
        delete c;
        return false;
    }
    _tcp_map[{c->remote, c->port, c->remote_port}] = c;
    c->una = c->nxt = c->top = static_cast<uint32_t>(_now >> 8) * 2654435761u;
    return true;
}

void Nat::accept(int fd, uint16_t guest_port, uint32_t remote, uint16_t remote_port) {
    if (const auto it = _tcp_map.find({remote, guest_port, remote_port}); it != _tcp_map.end() && it->second->state != Tcp::kDead)
        return static_cast<void>(close(fd)); // by another published port
    _now = now_ns();
    // With a window it is given up after some tries.
    if (!add_tcp(new Tcp{.remote = remote, .port = guest_port, .remote_port = remote_port, .fd = fd, .state = Tcp::kAccepted, .scaled = true, .window = 1})) close(fd);
}

bool Nat::open_tcp(const Packet& p) {
    const uint16_t dport = rd_be16(p.data + 2);
    if (!dport || (p.dst == kDns && dport != 53u)) return false;
    const uint32_t to = host_address(p.dst);
    if (!to || ((p.dst & ~0xFFu) == kNet && p.dst != kRouter && p.dst != kDns)) return false;
    const int fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) return false;
    const sockaddr_in a = address(to, dport);
    if (connect(fd, reinterpret_cast<const sockaddr*>(&a), sizeof(a)) != 0 && errno != EINPROGRESS) {
        close(fd);
        return false;
    }
    Tcp* c = new Tcp{.remote = p.dst, .port = rd_be16(p.data), .remote_port = dport, .fd = fd};
    if (!add_tcp(c)) {
        close(fd);
        return false;
    }
    c->rcv = rd_be32(p.data + 4) + 1u;
    c->window = rd_be16(p.data + 14);
    size_t opt_len = static_cast<size_t>(p.data[12] >> 4) * 4u;
    if (opt_len > p.size) opt_len = p.size;
    c->read_options(p.data, opt_len);
    c->timer = _now + 15 * kSecond;
    return true;
}

void Nat::tcp(const Packet& p) {
    if (p.size < kTcpBytes) return;
    const size_t head = (p.data[12] >> 4) * 4u;
    if (head < kTcpBytes || head > p.size) return;
    const uint16_t sport = rd_be16(p.data), dport = rd_be16(p.data + 2);
    const uint8_t flags = p.data[13];
    const auto it = _tcp_map.find({p.dst, sport, dport});
    Tcp* c = it != _tcp_map.end() && it->second->state != Tcp::kDead ? it->second : nullptr;
    if (c && c->state == Tcp::kLinger && (flags & (kSyn | kAck)) == kSyn) {
        c->state = Tcp::kDead;
        c->timer = kNoTime;
        _tcp_map.erase(it);
        c = nullptr; // the port is used again
    }
    if (!c) {
        if ((flags & (kSyn | kAck | kRst)) != kSyn || !open_tcp(p)) refuse(p);
        return;
    }
    if (flags & kRst) {
        c->close_socket();
        c->state = Tcp::kDead;
        c->timer = kNoTime;
        _tcp_map.erase(it);
        return;
    }
    if (c->state == Tcp::kConnecting) return; // the SYN again
    tcp_input(*c, rd_be32(p.data + 4), rd_be32(p.data + 8), flags, rd_be16(p.data + 14), p.data + head, p.size - head, head);
}

void Nat::tcp_input(Tcp& c, uint32_t seq, uint32_t ack, uint8_t flags, uint32_t window, const uint8_t* data, size_t n, size_t head) {
    if (c.state == Tcp::kAccepted) {
        if ((flags & (kSyn | kAck)) != (kSyn | kAck) || ack != c.una + 1u) return;
        c.state = Tcp::kOpen;
        c.scaled = false;
        c.read_options(data - head, head);
        c.una = c.nxt = c.top = ack;
        c.rcv = seq + 1u;
        c.window = window; // not scaled yet
        c.tries = 0, c.timer = kNoTime;
        c.ack_due = true;
        return;
    }
    if (flags & kSyn) { // our answer was lost
        c.nxt = c.una;
        return;
    }
    if (!(flags & kAck)) return;
    window <<= c.guest_shift;
    if (before(c.una, ack) && !before(c.top, ack)) {
        uint32_t bytes = ack - c.una;
        if (c.state == Tcp::kSynSent) c.state = Tcp::kOpen, --bytes;
        if (bytes > c.to_guest.size()) c.fin_acked = true, bytes = static_cast<uint32_t>(c.to_guest.size());
        c.to_guest.consume(bytes);
        c.una = ack;
        if (before(c.nxt, ack)) c.nxt = ack;
        c.tries = c.repeats = 0;
        c.timer = c.una == c.top ? kNoTime : _now + kRto;
    } else if (ack == c.una && c.top != c.una && !n && !(flags & kFin) && window == c.window && ++c.repeats == 3) {
        c.nxt = c.una; // a segment was lost
    }
    if (window && !c.window) c.timer = c.una == c.top ? kNoTime : _now + kRto, c.nxt = c.una;
    c.window = window;

    // An empty segment that is not the next one asks for the window (a probe, a keepalive): RFC 9293, 3.10.7.4
    if (!n && !(flags & kFin) && seq != c.rcv) c.ack_due = true;
    if (n || (flags & kFin)) {
        const uint32_t end = seq + static_cast<uint32_t>(n);
        c.ack_due = true;
        if (before(c.rcv, seq) || before(end, c.rcv) || c.guest_fin) return; // a gap, or all of it is known
        const size_t known = c.rcv - seq, fresh = n - known, take = fresh < c.space() ? fresh : c.space();
        if (take) {
            const uint8_t* src = data + known;
            size_t rem = take;
            if (c.state == Tcp::kOpen && c.to_host.size() == 0 && c.fd >= 0) {
                const ssize_t w = send(c.fd, src, rem, MSG_DONTWAIT);
                if (w > 0) {
                    const size_t sent = static_cast<size_t>(w);
                    c.rcv += static_cast<uint32_t>(sent);
                    src += sent, rem -= sent;
                } else if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    return tcp_fail(c);
                }
            }
            if (rem && c.to_host.append(src, rem)) c.rcv += static_cast<uint32_t>(rem);
        }
        if ((flags & kFin) && c.rcv == end) c.guest_fin = true, ++c.rcv;
    }
}

void Nat::tcp_output(Tcp& c) {
    if (c.state == Tcp::kSynSent || c.state == Tcp::kAccepted) {
        if (c.nxt != c.una || !tcp_segment(c, c.una, c.state == Tcp::kSynSent ? kSyn | kAck : kSyn, nullptr, 0)) return;
        c.nxt = c.top = c.una + 1u;
        c.timer = _now + (kRto << c.tries);
        return;
    }
    if (c.state != Tcp::kOpen) {
        if (c.state == Tcp::kLinger && c.ack_due) tcp_segment(c, c.nxt, kAck, nullptr, 0);
        return;
    }
    // As long as they fit into the length of an IP packet, all segments go at once.
    size_t largest = _link.takes_segments() ? (0xFFFFu - kIpBytes - kTcpBytes) / c.mss * c.mss : c.mss;
    for (;;) {
        const uint32_t sent = c.nxt - c.una;
        const size_t left = sent < c.to_guest.size() ? c.to_guest.size() - sent : 0;
        size_t n = left < largest ? left : largest;
        const size_t open = c.window > sent ? c.window - sent : c.retry ? 1u : 0u; // one byte asks for the window again
        if (n > open) n = open;
        const bool fin = c.host_eof && n == left && sent <= c.to_guest.size() && !c.fin_acked;
        if (!n && !fin) break;
        if (!tcp_segment(c, c.nxt, static_cast<uint8_t>(kAck | (n && n == left ? kPush : 0) | (fin ? kFin : 0)), c.to_guest.data() + sent, n)) {
            if (n <= c.mss) break;
            largest = c.mss; // the guest has few buffers
            continue;
        }
        c.retry = false;
        const uint32_t from = c.nxt;
        c.nxt += static_cast<uint32_t>(n) + fin;
        if (fin) c.fin_sent = true;
        if (before(c.top, c.nxt)) c.top = c.nxt;
        if (c.timer == kNoTime) c.timer = _now + kRto;
        // The byte that probes a closed window is not sent yet for what follows: a receiver with no window takes
        // an empty segment, and so our acknowledgments, only at the number it expects (RFC 9293, 3.10.7.4).
        if (n > c.window - (c.window > sent ? sent : c.window)) {
            c.nxt = from;
            break;
        }
    }
    if (c.timer == kNoTime && c.to_guest.size() && c.window == 0) c.timer = _now + kRto;
    // The guest hears of a window that has opened by a good part.
    const uint32_t known = c.told - c.rcv;
    if (c.ack_due || (!c.guest_fin && known < kTcpBuffer / 4 && c.space() >= known + kTcpBuffer / 4)) tcp_segment(c, c.nxt, kAck, nullptr, 0);
}

void Nat::tcp_drain(Tcp& c) {
    while (c.to_host.size()) {
        const ssize_t w = send(c.fd, c.to_host.data(), c.to_host.size(), MSG_DONTWAIT);
        if (w > 0) c.to_host.consume(static_cast<size_t>(w));
        else if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return;
        else return tcp_fail(c);
    }
    if (c.guest_fin && !c.shut) c.shut = true, shutdown(c.fd, SHUT_WR);
}

// The remote end is gone.
void Nat::tcp_fail(Tcp& c) {
    tcp_segment(c, c.nxt, kRst | kAck, nullptr, 0);
    c.close_socket();
    c.state = Tcp::kDead;
    c.timer = kNoTime;
    unindex_tcp(&c);
}

void Nat::tcp_timer(Tcp& c) {
    constexpr uint32_t kMaxZeroWindowTries = 64;
    c.timer = kNoTime;
    if (c.state == Tcp::kDead) return;
    if (c.state == Tcp::kConnecting) return tcp_fail(c);
    if (c.state == Tcp::kLinger) {
        c.state = Tcp::kDead;
        unindex_tcp(&c);
        return;
    }
    if (++c.tries > (c.window ? kMaxTries : kMaxZeroWindowTries)) return tcp_fail(c);
    c.nxt = c.una;
    c.retry = true;
    c.timer = _now + (kRto << (c.tries < 5 ? c.tries : 5));
}

} // namespace vrtl
