// vrtl: the network of a guest, translated to sockets of the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"
#include "net.h"

#include "common/byte_queue.h"

#include <unordered_map>

namespace vrtl {

// The network 10.0.3.0/24 (and IPv6 fd00::/64 + fe80::/64) of one guest: a router with DHCP/NDP that carries TCP and
// UDP to the network of the host. The guest reaches the host's own services at the router's address.
class Nat : public Net {
public:
    static constexpr uint32_t kNet = 10u << 24 | 3u << 8, kRouter = kNet | 2u, kDns = kNet | 3u, kGuest = kNet | 15u;

    struct Ip6 {
        uint8_t b[16]{};
        bool operator==(const Ip6& o) const { return __builtin_memcmp(b, o.b, 16) == 0; }
        bool operator!=(const Ip6& o) const { return !(*this == o); }
    };

    Nat(Link& link, const uint8_t* guest_mac, bool allow_loopback = false);
    ~Nat() override;

    void allow_loopback(bool v = true) { _allow_loopback = v; }
    void set_dns(uint32_t ip) { _host_dns = ip; }
    static uint32_t parse_ipv4(const char* text);
    void set_now(uint64_t now) { _now = now; }
    void input(const uint8_t* frame, size_t n) override;
    void input_at(const uint8_t* frame, size_t n);
    void flush() override;
    void reset() override;
    void add_fds(usr::Vec<pollfd>& fds) override;
    // Incrementally caches NAT pollfds behind `prefix_len` fixed entries (waker + listeners).
    void sync_fds(usr::Vec<pollfd>& fds, size_t prefix_len);
    void service(const pollfd*& fds, uint64_t now) override;
    void service(const pollfd* fds, const pollfd* end, uint64_t now);
    uint64_t deadline() const override;

    // Several of them share the TCP flows of a guest by this; all else is for the first one.
    static uint32_t hash(uint16_t guest_port, uint32_t remote, uint16_t remote_port);
    static uint32_t hash(const uint8_t* frame, size_t n);
    // The address by which the guest sees a peer of the host
    static uint32_t seen_from_guest(uint32_t ip) { return ip >> 24 == 127 || (ip & ~0xFFu) == kNet ? kRouter : ip; }
    // Takes a connection that the host accepted for a port of the guest.
    void accept(int fd, uint16_t guest_port, uint32_t remote, uint16_t remote_port);
    // Takes a socket whose datagrams are for a port of the guest.
    bool publish(int fd, uint16_t guest_port);

private:
    static constexpr size_t kMaxTcp = 256, kMaxUdp = 128, kMaxIcmp = 16;

    struct Udp;
    struct Udp6 {
        uint16_t port = 0;
        Ip6 guest{};
        Ip6 alias{};
        int fd = -1;
        uint64_t used = 0;
        bool has_alias = false;
        bool v4_dns = false;
    };
    struct Icmp {
        int fd = -1;
        uint32_t remote = 0;
        uint16_t guest_id = 0;
        uint64_t used = 0;
    };
    struct Icmp6 {
        int fd = -1;
        Ip6 guest{};
        Ip6 remote{};
        uint16_t guest_id = 0;
        uint64_t used = 0;
    };
    struct UdpPeer {
        uint32_t ip = 0;
        uint16_t port = 0;
    };
    struct Tcp;
    struct Tcp6;
    struct TcpKey {
        uint32_t remote;
        uint16_t port, remote_port;
        bool operator==(const TcpKey&) const = default;
    };
    struct TcpKeyHash {
        size_t operator()(const TcpKey& k) const { return Nat::hash(k.port, k.remote, k.remote_port); }
    };
    struct Tcp6Key {
        Ip6 remote;
        uint16_t port, remote_port;
        bool operator==(const Tcp6Key& o) const { return port == o.port && remote_port == o.remote_port && remote == o.remote; }
    };
    struct Tcp6KeyHash {
        size_t operator()(const Tcp6Key& k) const {
            uint32_t f = 0;
            for (int i = 0; i < 4; ++i) {
                uint32_t w = 0;
                __builtin_memcpy(&w, k.remote.b + i * 4, 4);
                f ^= w;
            }
            return Nat::hash(k.port, f, k.remote_port);
        }
    };
    struct Packet { // IPv4 of the guest
        uint32_t src, dst;
        uint8_t proto;
        const uint8_t* data;
        size_t size;
    };
    struct Packet6 { // IPv6 of the guest
        Ip6 src, dst;
        uint8_t next_hdr;
        const uint8_t* data;
        size_t size;
    };

    void arp(const uint8_t* p, size_t n);
    void ip(const uint8_t* p, size_t n);
    void ip6(const uint8_t* p, size_t n);
    void deliver(const Packet& p);
    void icmp(const Packet& p);
    void icmp6(const Packet6& p);
    void send_ra6(const Ip6& dst, const uint8_t* dst_mac);
    void send_na6(const Ip6& target, const Ip6& dst);
    void dhcp(const uint8_t* p, size_t n);
    void udp(const Packet& p);
    void udp6(const Packet6& p);
    void tcp(const Packet& p);
    void tcp6(const Packet6& p);

    bool open_tcp(const Packet& p);
    bool add_tcp(Tcp* c);
    void unindex_tcp(const Tcp* c);
    bool open_tcp6(const Packet6& p);
    bool add_tcp6(Tcp6* c);
    void unindex_tcp6(const Tcp6* c);
    Udp* find_published_udp(uint16_t port) const;
    static uint64_t udp_key(uint16_t port, uint32_t alias) { return static_cast<uint64_t>(alias) << 16 | port; }
    void tcp_input(Tcp& c, uint32_t seq, uint32_t ack, uint8_t flags, uint32_t window, const uint8_t* data, size_t n, size_t head);
    void tcp_output(Tcp& c);
    bool tcp_segment(Tcp& c, uint32_t seq, uint8_t flags, const uint8_t* data, size_t n);
    void tcp_drain(Tcp& c);
    void tcp_fail(Tcp& c);
    void tcp_timer(Tcp& c);
    void refuse(const Packet& p);
    void tcp6_input(Tcp6& c, uint32_t seq, uint32_t ack, uint8_t flags, uint32_t window, const uint8_t* data, size_t n, size_t head);
    void tcp6_output(Tcp6& c);
    bool tcp6_segment(Tcp6& c, uint32_t seq, uint8_t flags, const uint8_t* data, size_t n);
    void tcp6_drain(Tcp6& c);
    void tcp6_fail(Tcp6& c);
    void tcp6_timer(Tcp6& c);
    void refuse6(const Packet6& p);
    void remove_dead();

    bool send_ip(uint32_t src, uint8_t proto, const uint8_t* head, size_t head_bytes, const uint8_t* data, size_t n, uint32_t dst = kGuest, uint16_t segment = 0);
    bool send_ip6(const Ip6& src, uint8_t next_hdr, const uint8_t* head, size_t head_bytes, const uint8_t* data, size_t n, const Ip6& dst, const uint8_t* dst_mac = nullptr, uint8_t hop_limit = 64);
    void send_udp(uint32_t src, uint16_t sport, uint16_t dport, const uint8_t* data, size_t n, uint32_t dst = kGuest);
    void send_udp6(const Ip6& src, uint16_t sport, uint16_t dport, const uint8_t* data, size_t n, const Ip6& dst);
    uint32_t host_address(uint32_t ip);
    static uint32_t pseudo6(const Ip6& src, const Ip6& dst, uint8_t next_hdr, size_t n);

    Link& _link;
    uint8_t _guest_mac[6];
    Ip6 _guest_ip6{{0xFD, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x15}};
    Ip6 _guest_ll6{{0xFE, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x15}};
    uint16_t _ip_id = 0;
    bool _allow_loopback = false;
    uint64_t _now = now_ns();
    uint32_t _host_dns = 0;
    size_t _polled_fds = 0;
    bool _fds_dirty = true;
    size_t _cached_tcp_start = 0, _cached_tcp_size = 0;
    usr::Vec<Udp*> _udp;
    usr::Vec<Icmp> _icmp;
    usr::Vec<Tcp*> _tcp;
    usr::Vec<Udp6*> _udp6;
    usr::Vec<Icmp6> _icmp6;
    usr::Vec<Tcp6*> _tcp6;
    std::unordered_map<uint64_t, Udp*> _udp_map;
    std::unordered_map<uint16_t, Udp*> _udp_published;
    std::unordered_map<uint16_t, UdpPeer> _udp_peers;
    std::unordered_map<TcpKey, Tcp*, TcpKeyHash> _tcp_map;
    std::unordered_map<Tcp6Key, Tcp6*, Tcp6KeyHash> _tcp6_map;
    usr::Vec<uint8_t> _fragments, _buffer;
    uint32_t _fragment_id = 0, _fragment_src = 0, _fragment_dst = 0;
};

} // namespace vrtl
