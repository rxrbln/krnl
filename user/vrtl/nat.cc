// vrtl: NAT: Ethernet, ARP, IPv4, IPv6/NDP, ICMP/ICMPv6 and TCPv6
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "nat_packet.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/netinet/in.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/socket.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

constexpr uint16_t kEthIpv6 = 0x86DD;
constexpr size_t kIp6Bytes = 40;
constexpr uint8_t kIcmp6 = 58;
constexpr uint8_t kIcmp6EchoReq = 128, kIcmp6EchoRep = 129;
constexpr uint8_t kIcmp6Rs = 133, kIcmp6Ra = 134, kIcmp6Ns = 135, kIcmp6Na = 136;

constexpr Nat::Ip6 kRouter6{{0xFD, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02}};
constexpr Nat::Ip6 kDns6{{0xFD, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x03}};
constexpr Nat::Ip6 kRouterLl6{{0xFE, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02}};
// EUI-64 link-local derived from kRouterMac {0x52, 0x55, 0x0A, 0x00, 0x03, 0x02}
constexpr Nat::Ip6 kRouterEui6{{0xFE, 0x80, 0, 0, 0, 0, 0, 0, 0x50, 0x55, 0x0A, 0xFF, 0xFE, 0x00, 0x03, 0x02}};
constexpr Nat::Ip6 kAllNodes6{{0xFF, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x01}};
constexpr Nat::Ip6 kAllRouters6{{0xFF, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02}};
constexpr Nat::Ip6 kLoopback6{{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1}};
constexpr uint8_t kAllNodesMac[6] = {0x33, 0x33, 0x00, 0x00, 0x00, 0x01};

bool is_unspec6(const Nat::Ip6& a) {
    uint8_t acc = 0;
    for (uint8_t x : a.b) acc |= x;
    return acc == 0;
}
bool is_loopback6(const Nat::Ip6& a) { return a == kLoopback6; }
bool is_v4mapped6(const Nat::Ip6& a) {
    for (int i = 0; i < 10; ++i) if (a.b[i] != 0u) return false;
    return a.b[10] == 0xFFu && a.b[11] == 0xFFu;
}
bool is_multicast6(const Nat::Ip6& a) { return a.b[0] == 0xFFu; }
bool is_link_local6(const Nat::Ip6& a) { return a.b[0] == 0xFEu && (a.b[1] & 0xC0u) == 0x80u; }
bool is_fd00_prefix(const Nat::Ip6& a) {
    if (a.b[0] != 0xFDu) return false;
    for (int i = 1; i < 8; ++i)
        if (a.b[i] != 0u) return false;
    return true;
}
bool is_router6(const Nat::Ip6& a) { return a == kRouter6 || a == kDns6 || a == kRouterLl6 || a == kRouterEui6; }

sockaddr_in6 address6(const Nat::Ip6& ip, uint16_t port) {
    sockaddr_in6 a{};
    a.sin6_family = AF_INET6;
    a.sin6_port = cpu_to_be16(port);
    memcpy(a.sin6_addr.s6_addr, ip.b, 16);
    return a;
}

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

struct Nat::Tcp6 {
    enum State : uint8_t { kConnecting, kSynSent, kOpen, kLinger, kDead };

    Ip6 guest{};
    Ip6 remote{};
    uint16_t port = 0, remote_port = 0;
    int fd = -1;
    State state = kConnecting;
    bool guest_fin = false, shut = false, host_eof = false, fin_sent = false, fin_acked = false, ack_due = false, scaled = false, retry = false;
    uint8_t guest_shift = 0;
    uint16_t mss = 1220;
    uint32_t una = 0, nxt = 0, top = 0, window = 0;
    uint32_t rcv = 0, told = 0;
    uint32_t tries = 0, repeats = 0;
    uint64_t timer = kNoTime;
    usr::ByteQueue to_guest{}, to_host{};

    size_t space() const { return to_host.size() < kTcpBuffer ? kTcpBuffer - to_host.size() : 0; }
    short events() const {
        if (state == kConnecting) return POLLOUT;
        if (state != kOpen) return 0;
        return static_cast<short>((!host_eof && to_guest.size() < kTcpBuffer ? POLLIN : 0) | (to_host.size() ? POLLOUT : 0));
    }
    void read_options(const uint8_t* p, size_t head) {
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
        if (mss > kMtu - kIp6Bytes - kTcpBytes) mss = kMtu - kIp6Bytes - kTcpBytes;
    }
    void close_socket() {
        if (fd >= 0) close(fd);
        fd = -1;
    }
};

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
    // Default guest link-local EUI-64 derived from MAC until guest sends its first IPv6 packet.
    _guest_ll6.b[8] = static_cast<uint8_t>(_guest_mac[0] ^ 0x02u);
    _guest_ll6.b[9] = _guest_mac[1];
    _guest_ll6.b[10] = _guest_mac[2];
    _guest_ll6.b[11] = 0xFFu;
    _guest_ll6.b[12] = 0xFEu;
    _guest_ll6.b[13] = _guest_mac[3];
    _guest_ll6.b[14] = _guest_mac[4];
    _guest_ll6.b[15] = _guest_mac[5];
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
    for (Udp6* u : _udp6) close(u->fd), delete u;
    for (const Icmp6& ic : _icmp6)
        if (ic.fd >= 0) close(ic.fd);
    _tcp6_map.clear();
    for (Tcp6* c : _tcp6) c->close_socket(), delete c;
    _icmp.clear();
    _tcp.clear();
    _udp6.clear();
    _icmp6.clear();
    _tcp6.clear();
    _fragments.clear();
    _polled_fds = 0;
    _fds_dirty = true;
    _cached_tcp_start = 0;
    _cached_tcp_size = 0;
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

uint32_t Nat::pseudo6(const Ip6& src, const Ip6& dst, uint8_t next_hdr, size_t n) {
    uint8_t ph[40];
    memcpy(ph, src.b, 16);
    memcpy(ph + 16, dst.b, 16);
    wr_be32(ph + 32, static_cast<uint32_t>(n));
    wr_be32(ph + 36, next_hdr);
    return sum(ph, sizeof(ph));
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
    else if (type == kEthIpv6) ip6(frame + kEthBytes, n - kEthBytes);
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

void Nat::ip6(const uint8_t* p, size_t n) {
    if (n < kIp6Bytes || (p[0] >> 4) != 6u) return;
    const size_t payload_len = rd_be16(p + 4);
    const size_t avail = n - kIp6Bytes;
    const size_t len = payload_len && payload_len <= avail ? payload_len : avail;
    if (payload_len > avail) return;
    Packet6 q{};
    memcpy(q.src.b, p + 8, 16);
    memcpy(q.dst.b, p + 24, 16);
    q.next_hdr = p[6];
    q.data = p + kIp6Bytes;
    q.size = len;
    if (!is_unspec6(q.src) && !is_multicast6(q.src)) {
        if (is_link_local6(q.src)) _guest_ll6 = q.src;
        else _guest_ip6 = q.src;
    }
    // Skip simple IPv6 extension headers (Hop-by-Hop 0, Routing 43, Dest Options 60).
    for (int hops = 0; hops < 4 && (q.next_hdr == 0u || q.next_hdr == 43u || q.next_hdr == 60u); ++hops) {
        if (q.size < 8u) return;
        const size_t ext_len = (static_cast<size_t>(q.data[1]) + 1u) * 8u;
        if (ext_len > q.size) return;
        q.next_hdr = q.data[0];
        q.data += ext_len;
        q.size -= ext_len;
    }
    if (q.next_hdr == kIcmp6) icmp6(q);
    else if (q.next_hdr == kUdpProto) udp6(q);
    else if (q.next_hdr == kTcpProto) tcp6(q);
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
    if (n < kEthBytes) return 0;
    const uint16_t etype = rd_be16(frame + 12);
    const uint8_t* p = frame + kEthBytes;
    if (etype == kEthIp) {
        if (n < kEthBytes + kIpBytes + kTcpBytes || (p[0] >> 4) != 4u || p[9] != kTcpProto || rd_be16(p + 6) & 0x3FFFu) return 0;
        const size_t head = (p[0] & 15u) * 4u;
        return head < kIpBytes || n < kEthBytes + head + 4u ? 0 : hash(rd_be16(p + head), rd_be32(p + 16), rd_be16(p + head + 2));
    }
    if (etype == kEthIpv6) {
        if (n < kEthBytes + kIp6Bytes + kTcpBytes || (p[0] >> 4) != 6u || p[6] != kTcpProto) return 0;
        uint32_t dst_fold = 0;
        for (int i = 0; i < 4; ++i) dst_fold ^= rd_be32(p + 24 + i * 4);
        return hash(rd_be16(p + kIp6Bytes), dst_fold, rd_be16(p + kIp6Bytes + 2));
    }
    return 0;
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

bool Nat::send_ip6(const Ip6& src, uint8_t next_hdr, const uint8_t* head, size_t head_bytes, const uint8_t* data, size_t n, const Ip6& dst, const uint8_t* dst_mac, uint8_t hop_limit) {
    if (head_bytes > 128u || n > kMtu - kIp6Bytes - head_bytes) return false;
    uint8_t out[kEthBytes + kIp6Bytes + 128];
    memcpy(out, dst_mac ? dst_mac : _guest_mac, 6);
    memcpy(out + 6, kRouterMac, 6);
    wr_be16(out + 12, kEthIpv6);
    uint8_t* h = out + kEthBytes;
    h[0] = 0x60, h[1] = 0, h[2] = 0, h[3] = 0;
    wr_be16(h + 4, static_cast<uint16_t>(head_bytes + n));
    h[6] = next_hdr;
    h[7] = hop_limit;
    memcpy(h + 8, src.b, 16);
    memcpy(h + 24, dst.b, 16);
    if (head_bytes) memcpy(h + kIp6Bytes, head, head_bytes);
    return _link.send({out, kEthBytes + kIp6Bytes + head_bytes, data, n});
}

void Nat::send_ra6(const Ip6& dst, const uint8_t* dst_mac) {
    // RA header (16) + SLLA opt (8) + MTU opt (8) + Prefix opt (32) + RDNSS opt (24) = 88 bytes
    uint8_t ra[88]{};
    ra[0] = kIcmp6Ra;
    ra[1] = 0;
    ra[4] = 64; // Cur Hop Limit
    ra[5] = 0;  // Flags: autonomous SLAAC
    wr_be16(ra + 6, 1800u); // Router Lifetime (seconds)
    // Option 1: Source Link-Layer Address (8 bytes)
    ra[16] = 1, ra[17] = 1;
    memcpy(ra + 18, kRouterMac, 6);
    // Option 5: MTU (8 bytes)
    ra[24] = 5, ra[25] = 1;
    wr_be32(ra + 28, static_cast<uint32_t>(kMtu));
    // Option 3: Prefix Information fd00::/64 (32 bytes)
    ra[32] = 3, ra[33] = 4;
    ra[34] = 64;   // Prefix length
    ra[35] = 0xC0; // L=1 (on-link), A=1 (autonomous)
    wr_be32(ra + 36, 86400u); // Valid lifetime
    wr_be32(ra + 40, 14400u); // Preferred lifetime
    ra[48] = 0xFD; // Prefix fd00::
    // Option 25: RDNSS fd00::3 (24 bytes)
    ra[64] = 25, ra[65] = 3;
    wr_be32(ra + 68, 1800u);
    memcpy(ra + 72, kDns6.b, 16);
    wr_be16(ra + 2, fold(sum(ra, sizeof(ra), pseudo6(kRouterLl6, dst, kIcmp6, sizeof(ra)))));
    send_ip6(kRouterLl6, kIcmp6, ra, sizeof(ra), nullptr, 0, dst, dst_mac, 255u);
}

void Nat::send_na6(const Ip6& target, const Ip6& dst) {
    // NA header (24) + Target Link-Layer Address opt (8) = 32 bytes
    uint8_t na[32]{};
    na[0] = kIcmp6Na;
    na[1] = 0;
    const bool solicited = !is_unspec6(dst);
    na[4] = solicited ? 0xE0u : 0xA0u; // R (Router) | [S (Solicited)] | O (Override)
    memcpy(na + 8, target.b, 16);
    na[24] = 2, na[25] = 1; // Option 2: Target Link-Layer Address
    memcpy(na + 26, kRouterMac, 6);
    const Ip6& to = solicited ? dst : kAllNodes6;
    const uint8_t* mac = solicited ? _guest_mac : kAllNodesMac;
    wr_be16(na + 2, fold(sum(na, sizeof(na), pseudo6(target, to, kIcmp6, sizeof(na)))));
    send_ip6(target, kIcmp6, na, sizeof(na), nullptr, 0, to, mac, 255u);
}

void Nat::icmp6(const Packet6& p) {
    if (p.size < 4u) return;
    const uint8_t type = p.data[0];
    if (type == kIcmp6Rs) {
        if (p.size < 8u) return;
        const bool unspec = is_unspec6(p.src);
        send_ra6(unspec ? kAllNodes6 : p.src, unspec ? kAllNodesMac : _guest_mac);
        return;
    }
    if (type == kIcmp6Ns) {
        if (p.size < 24u) return;
        Ip6 target{};
        memcpy(target.b, p.data + 8, 16);
        if (is_unspec6(p.src)) {
            // DAD probe: only defend router's own addresses so guest SLAAC DAD succeeds cleanly!
            if (is_router6(target)) send_na6(target, p.src);
            return;
        }
        if (is_router6(target) || (is_fd00_prefix(target) && target != p.src)) send_na6(target, p.src);
        return;
    }
    if (type != kIcmp6EchoReq || p.size < 8u) return;
    if (is_router6(p.dst) || p.dst == kAllNodes6 || p.dst == kAllRouters6) {
        const Ip6& reply_src = is_multicast6(p.dst) ? (is_link_local6(p.src) ? kRouterLl6 : kRouter6) : p.dst;
        uint8_t head[8];
        memcpy(head, p.data, sizeof(head));
        head[0] = kIcmp6EchoRep;
        wr_be16(head + 2, 0);
        wr_be16(head + 2, fold(sum(p.data + 8, p.size - 8, sum(head, sizeof(head), pseudo6(reply_src, p.src, kIcmp6, p.size)))));
        send_ip6(reply_src, kIcmp6, head, sizeof(head), p.data + 8, p.size - 8, p.src);
        return;
    }
    if (is_multicast6(p.dst) || is_link_local6(p.dst) || is_unspec6(p.dst) || is_fd00_prefix(p.dst) || is_v4mapped6(p.dst) || (is_loopback6(p.dst) && !_allow_loopback)) return;
    const uint16_t gid = rd_be16(p.data + 4);
    Icmp6* slot = nullptr;
    for (Icmp6& ic : _icmp6)
        if (ic.remote == p.dst && ic.guest_id == gid) { slot = &ic; break; }
    if (!slot) {
        if (_icmp6.size() >= kMaxIcmp) {
            size_t oldest = 0;
            for (size_t i = 1; i < _icmp6.size(); ++i)
                if (_icmp6[i].used < _icmp6[oldest].used) oldest = i;
            close(_icmp6[oldest].fd);
            _icmp6[oldest] = _icmp6[_icmp6.size() - 1u];
            _icmp6.resize(_icmp6.size() - 1u);
            _fds_dirty = true;
        }
        const int fd = socket(AF_INET6, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, IPPROTO_ICMPV6);
        if (fd < 0) return;
        if (!_icmp6.push({fd, p.src, p.dst, gid, _now})) {
            close(fd);
            return;
        }
        _fds_dirty = true;
        slot = &_icmp6[_icmp6.size() - 1u];
    }
    slot->guest = p.src;
    slot->used = _now;
    const sockaddr_in6 a = address6(p.dst, 0);
    sendto(slot->fd, p.data, p.size, MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&a), sizeof(a));
}

// --- IPv6 TCP proxy ---

bool Nat::tcp6_segment(Tcp6& c, uint32_t seq, uint8_t flags, const uint8_t* data, size_t n) {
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
        wr_be16(h + 22, static_cast<uint16_t>(kMtu - kIp6Bytes - kTcpBytes));
        h[24] = 1, h[25] = c.scaled ? 3 : 1, h[26] = c.scaled ? 3 : 1, h[27] = c.scaled ? kWindowShift : 1;
    }
    const uint32_t to_all = pseudo6(c.remote, c.guest, kTcpProto, head + n);
    wr_be16(h + 16, fold(sum(data, n, sum(h, head, to_all))));
    if (!send_ip6(c.remote, kTcpProto, h, head, data, n, c.guest)) return false;
    c.told = c.rcv + static_cast<uint32_t>(window << shift);
    c.ack_due = false;
    return true;
}

void Nat::refuse6(const Packet6& p) {
    const uint8_t flags = p.data[13];
    if (flags & kRst) return;
    Tcp6 c{};
    c.guest = p.src;
    c.remote = p.dst;
    c.port = rd_be16(p.data);
    c.remote_port = rd_be16(p.data + 2);
    const size_t head = (p.data[12] >> 4) * 4u;
    c.rcv = rd_be32(p.data + 4) + static_cast<uint32_t>(p.size > head ? p.size - head : 0) + !!(flags & kSyn) + !!(flags & kFin);
    tcp6_segment(c, flags & kAck ? rd_be32(p.data + 8) : 0, flags & kAck ? kRst : kRst | kAck, nullptr, 0);
}

void Nat::unindex_tcp6(const Tcp6* c) {
    const auto it = _tcp6_map.find({c->remote, c->port, c->remote_port});
    if (it != _tcp6_map.end() && it->second == c) _tcp6_map.erase(it);
}

bool Nat::add_tcp6(Tcp6* c) {
    if (_tcp6.size() >= kMaxTcp) remove_dead();
    if (!c || _tcp6.size() >= kMaxTcp || !_tcp6.push(c)) {
        delete c;
        return false;
    }
    _tcp6_map[{c->remote, c->port, c->remote_port}] = c;
    c->una = c->nxt = c->top = static_cast<uint32_t>(_now >> 8) * 2654435761u;
    _fds_dirty = true;
    return true;
}

bool Nat::open_tcp6(const Packet6& p) {
    const uint16_t dport = rd_be16(p.data + 2);
    if (!dport) return false;
    int fd = -1;
    if (p.dst == kDns6) {
        if (dport != 53u) return false;
        const uint32_t dns4 = host_address(kDns);
        if (!dns4) return false;
        fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd < 0) return false;
        const sockaddr_in a = address(dns4, dport);
        if (connect(fd, reinterpret_cast<const sockaddr*>(&a), sizeof(a)) != 0 && errno != EINPROGRESS) {
            close(fd);
            return false;
        }
    } else {
        Ip6 target = p.dst;
        if (p.dst == kRouter6 || p.dst == kRouterLl6 || p.dst == kRouterEui6) {
            if (!_allow_loopback) return false;
            target = kLoopback6;
        } else if (is_multicast6(p.dst) || is_unspec6(p.dst) || is_link_local6(p.dst) || is_fd00_prefix(p.dst) ||
                   is_v4mapped6(p.dst) || (is_loopback6(p.dst) && !_allow_loopback)) {
            return false;
        }
        fd = socket(AF_INET6, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd < 0) return false;
        int v6only = 1;
        (void)setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &v6only, sizeof(v6only));
        const sockaddr_in6 a = address6(target, dport);
        if (connect(fd, reinterpret_cast<const sockaddr*>(&a), sizeof(a)) != 0 && errno != EINPROGRESS) {
            close(fd);
            return false;
        }
    }
    Tcp6* c = new Tcp6{};
    c->guest = p.src;
    c->remote = p.dst;
    c->port = rd_be16(p.data);
    c->remote_port = dport;
    c->fd = fd;
    if (!add_tcp6(c)) {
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

void Nat::tcp6(const Packet6& p) {
    if (p.size < kTcpBytes) return;
    const size_t head = (p.data[12] >> 4) * 4u;
    if (head < kTcpBytes || head > p.size) return;
    const uint16_t sport = rd_be16(p.data), dport = rd_be16(p.data + 2);
    const uint8_t flags = p.data[13];
    const auto it = _tcp6_map.find({p.dst, sport, dport});
    Tcp6* c = it != _tcp6_map.end() && it->second->state != Tcp6::kDead ? it->second : nullptr;
    if (c && c->state == Tcp6::kLinger && (flags & (kSyn | kAck)) == kSyn) {
        c->state = Tcp6::kDead;
        c->timer = kNoTime;
        _tcp6_map.erase(it);
        _fds_dirty = true;
        c = nullptr;
    }
    if (!c) {
        if ((flags & (kSyn | kAck | kRst)) != kSyn || !open_tcp6(p)) refuse6(p);
        return;
    }
    if (flags & kRst) {
        c->close_socket();
        c->state = Tcp6::kDead;
        c->timer = kNoTime;
        _tcp6_map.erase(it);
        _fds_dirty = true;
        return;
    }
    if (c->state == Tcp6::kConnecting) return;
    tcp6_input(*c, rd_be32(p.data + 4), rd_be32(p.data + 8), flags, rd_be16(p.data + 14), p.data + head, p.size - head, head);
}

void Nat::tcp6_input(Tcp6& c, uint32_t seq, uint32_t ack, uint8_t flags, uint32_t window, const uint8_t* data, size_t n, size_t /*head*/) {
    if (flags & kSyn) {
        c.nxt = c.una;
        return;
    }
    if (!(flags & kAck)) return;
    const short prev_ev = c.events();
    window <<= c.guest_shift;
    if (before(c.una, ack) && !before(c.top, ack)) {
        uint32_t bytes = ack - c.una;
        if (c.state == Tcp6::kSynSent) c.state = Tcp6::kOpen, --bytes;
        if (bytes > c.to_guest.size()) c.fin_acked = true, bytes = static_cast<uint32_t>(c.to_guest.size());
        c.to_guest.consume(bytes);
        c.una = ack;
        if (before(c.nxt, ack)) c.nxt = ack;
        c.tries = c.repeats = 0;
        c.timer = c.una == c.top ? kNoTime : _now + kRto;
    } else if (ack == c.una && c.top != c.una && !n && !(flags & kFin) && window == c.window && ++c.repeats == 3) {
        c.nxt = c.una;
    }
    if (window && !c.window) c.timer = c.una == c.top ? kNoTime : _now + kRto, c.nxt = c.una;
    c.window = window;

    if (!n && !(flags & kFin) && seq != c.rcv) c.ack_due = true;
    if (n || (flags & kFin)) {
        const uint32_t end = seq + static_cast<uint32_t>(n);
        c.ack_due = true;
        if (before(c.rcv, seq) || before(end, c.rcv) || c.guest_fin) {
            if (c.events() != prev_ev) _fds_dirty = true;
            return;
        }
        const size_t known = c.rcv - seq, fresh = n - known, take = fresh < c.space() ? fresh : c.space();
        if (take) {
            const uint8_t* src = data + known;
            size_t rem = take;
            if (c.state == Tcp6::kOpen && c.to_host.size() == 0 && c.fd >= 0) {
                const ssize_t w = send(c.fd, src, rem, MSG_DONTWAIT);
                if (w > 0) {
                    const size_t sent = static_cast<size_t>(w);
                    c.rcv += static_cast<uint32_t>(sent);
                    src += sent, rem -= sent;
                } else if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    return tcp6_fail(c);
                }
            }
            if (rem && c.to_host.append(src, rem)) c.rcv += static_cast<uint32_t>(rem);
        }
        if ((flags & kFin) && c.rcv == end) c.guest_fin = true, ++c.rcv;
    }
    if (c.events() != prev_ev) _fds_dirty = true;
}

void Nat::tcp6_output(Tcp6& c) {
    if (c.state == Tcp6::kSynSent) {
        if (c.nxt != c.una || !tcp6_segment(c, c.una, kSyn | kAck, nullptr, 0)) return;
        c.nxt = c.top = c.una + 1u;
        c.timer = _now + (kRto << c.tries);
        return;
    }
    if (c.state != Tcp6::kOpen) {
        if (c.state == Tcp6::kLinger && c.ack_due) tcp6_segment(c, c.nxt, kAck, nullptr, 0);
        return;
    }
    const size_t largest = c.mss;
    for (;;) {
        const uint32_t sent = c.nxt - c.una;
        const size_t left = sent < c.to_guest.size() ? c.to_guest.size() - sent : 0;
        size_t n = left < largest ? left : largest;
        const size_t open = c.window > sent ? c.window - sent : c.retry ? 1u : 0u;
        if (n > open) n = open;
        const bool fin = c.host_eof && n == left && sent <= c.to_guest.size() && !c.fin_acked;
        if (!n && !fin) break;
        if (!tcp6_segment(c, c.nxt, static_cast<uint8_t>(kAck | (n && n == left ? kPush : 0) | (fin ? kFin : 0)), c.to_guest.data() + sent, n)) break;
        c.retry = false;
        const uint32_t from = c.nxt;
        c.nxt += static_cast<uint32_t>(n) + fin;
        if (fin) c.fin_sent = true;
        if (before(c.top, c.nxt)) c.top = c.nxt;
        if (c.timer == kNoTime) c.timer = _now + kRto;
        if (n > c.window - (c.window > sent ? sent : c.window)) {
            c.nxt = from;
            break;
        }
    }
    if (c.timer == kNoTime && c.to_guest.size() && c.window == 0) c.timer = _now + kRto;
    const uint32_t known = c.told - c.rcv;
    if (c.ack_due || (!c.guest_fin && known < kTcpBuffer / 4 && c.space() >= known + kTcpBuffer / 4)) tcp6_segment(c, c.nxt, kAck, nullptr, 0);
}

void Nat::tcp6_drain(Tcp6& c) {
    const short prev_ev = c.events();
    while (c.to_host.size()) {
        const ssize_t w = send(c.fd, c.to_host.data(), c.to_host.size(), MSG_DONTWAIT);
        if (w > 0) c.to_host.consume(static_cast<size_t>(w));
        else if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            if (c.events() != prev_ev) _fds_dirty = true;
            return;
        } else return tcp6_fail(c);
    }
    if (c.guest_fin && !c.shut) c.shut = true, shutdown(c.fd, SHUT_WR);
    if (c.events() != prev_ev) _fds_dirty = true;
}

void Nat::tcp6_fail(Tcp6& c) {
    tcp6_segment(c, c.nxt, kRst | kAck, nullptr, 0);
    c.close_socket();
    c.state = Tcp6::kDead;
    c.timer = kNoTime;
    unindex_tcp6(&c);
    _fds_dirty = true;
}

void Nat::tcp6_timer(Tcp6& c) {
    constexpr uint32_t kMaxZeroWindowTries = 64;
    c.timer = kNoTime;
    if (c.state == Tcp6::kDead) return;
    if (c.state == Tcp6::kConnecting) return tcp6_fail(c);
    if (c.state == Tcp6::kLinger) {
        c.state = Tcp6::kDead;
        unindex_tcp6(&c);
        _fds_dirty = true;
        return;
    }
    if (++c.tries > (c.window ? kMaxTries : kMaxZeroWindowTries)) return tcp6_fail(c);
    c.nxt = c.una;
    c.retry = true;
    c.timer = _now + (kRto << (c.tries < 5 ? c.tries : 5));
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
            _fds_dirty = true;
        }
        const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 1); // IPPROTO_ICMP = 1
        if (fd < 0) return;
        if (!_icmp.push({fd, p.dst, gid, _now})) {
            close(fd);
            return;
        }
        _fds_dirty = true;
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
        _fds_dirty = true;
    }
    _tcp.resize(kept);

    size_t kept6 = 0;
    for (size_t i = 0; i < _tcp6.size(); ++i) {
        if (_tcp6[i]->state != Tcp6::kDead) {
            _tcp6[kept6++] = _tcp6[i];
            continue;
        }
        unindex_tcp6(_tcp6[i]);
        _tcp6[i]->close_socket();
        delete _tcp6[i];
        _fds_dirty = true;
    }
    _tcp6.resize(kept6);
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
            _fds_dirty = true;
        } else if (c->state == Tcp::kDead) {
            any_dead = true;
        }
    }
    for (Tcp6* c : _tcp6) {
        if (c->state == Tcp6::kDead) {
            any_dead = true;
            continue;
        }
        if (c->state == Tcp6::kConnecting) continue;
        if (c->state == Tcp6::kLinger) {
            if (c->ack_due) tcp6_output(*c);
            continue;
        }
        if (c->state == Tcp6::kSynSent) {
            if (c->nxt == c->una) tcp6_output(*c);
            continue;
        }
        const bool need_drain = c->to_host.size() || (c->guest_fin && !c->shut);
        if (need_drain) tcp6_drain(*c);
        if (c->state == Tcp6::kDead) {
            any_dead = true;
            continue;
        }
        const uint32_t known = c->told - c->rcv;
        const bool need_output = c->ack_due || c->to_guest.size() || (c->host_eof && !c->fin_acked) ||
                                 (!c->guest_fin && known < kTcpBuffer / 4 && c->space() >= known + kTcpBuffer / 4);
        if (need_output) tcp6_output(*c);
        if (c->state == Tcp6::kOpen && c->guest_fin && c->shut && c->fin_acked) {
            c->close_socket();
            c->state = Tcp6::kLinger;
            c->timer = _now + kLinger;
            _fds_dirty = true;
        } else if (c->state == Tcp6::kDead) {
            any_dead = true;
        }
    }
    if (any_dead) remove_dead();
}

void Nat::sync_fds(usr::Vec<pollfd>& fds, size_t prefix_len) {
    if (!_fds_dirty && _tcp.size() == _cached_tcp_size && fds.size() == prefix_len + _polled_fds) {
        // Fast path: static UDP/ICMP/IPv6 slots are already cached in `fds`; update IPv4 TCP events in-place.
        size_t pos = prefix_len + _cached_tcp_start;
        bool ok = true;
        for (const Tcp* c : _tcp) {
            const short ev = c->events();
            if (!ev) continue;
            if (pos >= fds.size() || fds[pos].fd != c->fd) {
                ok = false;
                break;
            }
            fds[pos].events = ev;
            fds[pos].revents = 0;
            ++pos;
        }
        if (ok && pos == fds.size()) return;
    }
    fds.resize(prefix_len);
    for (const Udp* u : _udp) fds.push({u->fd, POLLIN, 0});
    for (const Icmp& ic : _icmp) fds.push({ic.fd, POLLIN, 0});
    for (const Udp6* u : _udp6) fds.push({u->fd, POLLIN, 0});
    for (const Icmp6& ic : _icmp6) fds.push({ic.fd, POLLIN, 0});
    for (const Tcp6* c : _tcp6)
        if (c->events()) fds.push({c->fd, c->events(), 0});
    _cached_tcp_start = fds.size() - prefix_len;
    for (const Tcp* c : _tcp)
        if (c->events()) fds.push({c->fd, c->events(), 0});
    _cached_tcp_size = _tcp.size();
    _polled_fds = fds.size() - prefix_len;
    _fds_dirty = false;
}

void Nat::add_fds(usr::Vec<pollfd>& fds) {
    _fds_dirty = true;
    sync_fds(fds, fds.size());
}

uint64_t Nat::deadline() const {
    uint64_t t = kNoTime;
    for (const Tcp* c : _tcp)
        if (c->timer < t) t = c->timer;
    for (const Tcp6* c : _tcp6)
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
            _fds_dirty = true;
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
        if (now > ic.used && now - ic.used > kUdpIdle) close(ic.fd), _fds_dirty = true;
        else _icmp[icmp_kept++] = ic;
    }
    _icmp.resize(icmp_kept);

    size_t udp6_kept = 0;
    for (size_t i = 0; i < _udp6.size(); ++i) {
        Udp6* u = _udp6[i];
        const bool ready = fds < end && fds->fd == u->fd && (fds++->revents != 0);
        for (bool more = ready; more && _link.room();) {
            if (u->v4_dns) {
                sockaddr_in from{};
                socklen_t size = sizeof(from);
                const ssize_t n = recvfrom(u->fd, _buffer.data(), _buffer.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &size);
                more = n >= 0;
                if (!more) break;
                send_udp6(kDns6, be16_to_cpu(from.sin_port), u->port, _buffer.data(), static_cast<size_t>(n), u->guest);
                u->used = now;
            } else {
                sockaddr_in6 from{};
                socklen_t size = sizeof(from);
                const ssize_t n = recvfrom(u->fd, _buffer.data(), _buffer.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &size);
                more = n >= 0;
                if (!more) break;
                Ip6 src6{};
                memcpy(src6.b, from.sin6_addr.s6_addr, 16);
                send_udp6(u->has_alias ? u->alias : src6, be16_to_cpu(from.sin6_port), u->port, _buffer.data(), static_cast<size_t>(n), u->guest);
                u->used = now;
            }
        }
        if (now > u->used && now - u->used > kUdpIdle) {
            close(u->fd), delete u;
            _fds_dirty = true;
        } else {
            _udp6[udp6_kept++] = u;
        }
    }
    _udp6.resize(udp6_kept);

    size_t icmp6_kept = 0;
    for (size_t i = 0; i < _icmp6.size(); ++i) {
        Icmp6& ic = _icmp6[i];
        const bool ready = fds < end && fds->fd == ic.fd && (fds++->revents != 0);
        for (bool more = ready; more && _link.room();) {
            const ssize_t n = recv(ic.fd, _buffer.data(), _buffer.size(), MSG_DONTWAIT);
            more = n >= 8;
            if (!more) break;
            uint8_t head[8];
            memcpy(head, _buffer.data(), 8);
            head[0] = kIcmp6EchoRep;
            wr_be16(head + 2, 0);
            wr_be16(head + 4, ic.guest_id);
            wr_be16(head + 2, fold(sum(_buffer.data() + 8, static_cast<size_t>(n - 8), sum(head, 8, pseudo6(ic.remote, ic.guest, kIcmp6, static_cast<size_t>(n))))));
            send_ip6(ic.remote, kIcmp6, head, 8, _buffer.data() + 8, static_cast<size_t>(n - 8), ic.guest);
            ic.used = now;
        }
        if (now > ic.used && now - ic.used > kUdpIdle) close(ic.fd), _fds_dirty = true;
        else _icmp6[icmp6_kept++] = ic;
    }
    _icmp6.resize(icmp6_kept);

#ifdef POLLERR
    constexpr short kPollErr = POLLERR | POLLNVAL;
#else
    constexpr short kPollErr = POLLNVAL;
#endif
    for (Tcp6* c : _tcp6) {
        if (c->state == Tcp6::kDead) continue;
        const short events = c->events();
        const short ready = events && fds < end && fds->fd == c->fd ? fds++->revents : static_cast<short>(0);
        if (c->state == Tcp6::kConnecting && ready) {
            int error = 0;
            socklen_t size = sizeof(error);
            if (getsockopt(c->fd, SOL_SOCKET, SO_ERROR, &error, &size) != 0 || error) tcp6_fail(*c);
            else c->state = Tcp6::kSynSent, c->timer = kNoTime, _fds_dirty = true;
            continue;
        }
        if (ready & kPollErr) {
            tcp6_fail(*c);
            continue;
        }
        if (events & ready & POLLIN || (events & POLLIN && ready & POLLHUP)) {
            bool failed = false;
            const short prev_ev = c->events();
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
                        tcp6_fail(*c);
                        failed = true;
                    }
                    break;
                }
            }
            if (failed) continue;
            if (c->events() != prev_ev) _fds_dirty = true;
        }
        if (now >= c->timer) tcp6_timer(*c);
    }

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
