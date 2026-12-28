// vrtl: the network of a guest, translated to sockets of the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"
#include "net.h"

#include "common/byte_queue.h"

#include <unordered_map>

namespace vrtl {

// The network 10.0.3.0/24 of one guest: a router with DHCP that carries TCP and UDP to the network of the host. The guest
// reaches the host's own services at the router's address.
class Nat : public Net {
public:
    static constexpr uint32_t kNet = 10u << 24 | 3u << 8, kRouter = kNet | 2u, kDns = kNet | 3u, kGuest = kNet | 15u;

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
    struct Icmp {
        int fd = -1;
        uint32_t remote = 0;
        uint16_t guest_id = 0;
        uint64_t used = 0;
    };
    struct UdpPeer {
        uint32_t ip = 0;
        uint16_t port = 0;
    };
    struct Tcp;
    struct TcpKey {
        uint32_t remote;
        uint16_t port, remote_port;
        bool operator==(const TcpKey&) const = default;
    };
    struct TcpKeyHash {
        size_t operator()(const TcpKey& k) const { return Nat::hash(k.port, k.remote, k.remote_port); }
    };
    struct Packet { // IPv4 of the guest
        uint32_t src, dst;
        uint8_t proto;
        const uint8_t* data;
        size_t size;
    };

    void arp(const uint8_t* p, size_t n);
    void ip(const uint8_t* p, size_t n);
    void deliver(const Packet& p);
    void icmp(const Packet& p);
    void dhcp(const uint8_t* p, size_t n);
    void udp(const Packet& p);
    void tcp(const Packet& p);

    bool open_tcp(const Packet& p);
    bool add_tcp(Tcp* c);
    void unindex_tcp(const Tcp* c);
    Udp* find_published_udp(uint16_t port) const;
    static uint64_t udp_key(uint16_t port, uint32_t alias) { return static_cast<uint64_t>(alias) << 16 | port; }
    void tcp_input(Tcp& c, uint32_t seq, uint32_t ack, uint8_t flags, uint32_t window, const uint8_t* data, size_t n, size_t head);
    void tcp_output(Tcp& c);
    bool tcp_segment(Tcp& c, uint32_t seq, uint8_t flags, const uint8_t* data, size_t n);
    void tcp_drain(Tcp& c);
    void tcp_fail(Tcp& c);
    void tcp_timer(Tcp& c);
    void refuse(const Packet& p);
    void remove_dead();

    bool send_ip(uint32_t src, uint8_t proto, const uint8_t* head, size_t head_bytes, const uint8_t* data, size_t n, uint32_t dst = kGuest, uint16_t segment = 0);
    void send_udp(uint32_t src, uint16_t sport, uint16_t dport, const uint8_t* data, size_t n, uint32_t dst = kGuest);
    uint32_t host_address(uint32_t ip);

    Link& _link;
    uint8_t _guest_mac[6];
    uint16_t _ip_id = 0;
    bool _allow_loopback = false;
    uint64_t _now = now_ns();
    uint32_t _host_dns = 0;
    size_t _polled_fds = 0;
    usr::Vec<Udp*> _udp;
    usr::Vec<Icmp> _icmp;
    usr::Vec<Tcp*> _tcp;
    std::unordered_map<uint64_t, Udp*> _udp_map;
    std::unordered_map<uint16_t, Udp*> _udp_published;
    std::unordered_map<uint16_t, UdpPeer> _udp_peers;
    std::unordered_map<TcpKey, Tcp*, TcpKeyHash> _tcp_map;
    usr::Vec<uint8_t> _fragments, _buffer;
    uint32_t _fragment_id = 0, _fragment_src = 0, _fragment_dst = 0;
};

} // namespace vrtl
