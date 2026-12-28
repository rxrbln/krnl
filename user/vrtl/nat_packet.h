// vrtl: what the parts of the NAT share: packets, UDP and TCP flows
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "nat.h"

#include "abi/endian.h"
#include "libc/sys/socket.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace abi;

constexpr uint64_t kMs = 1'000'000, kSecond = 1000 * kMs, kNoTime = ~0ull;
constexpr size_t kEthBytes = 14, kIpBytes = 20, kUdpBytes = 8, kTcpBytes = 20, kMtu = 1500;
constexpr uint16_t kEthIp = 0x0800, kEthArp = 0x0806;
constexpr uint8_t kIcmp = 1, kTcpProto = 6, kUdpProto = 17;
constexpr uint8_t kFin = 1, kSyn = 2, kRst = 4, kPush = 8, kAck = 16;
constexpr uint8_t kRouterMac[6] = {0x52, 0x55, 0x0A, 0x00, 0x03, 0x02};
constexpr uint32_t kLoopback = 127u << 24 | 1u, kBroadcast = 0xFFFFFFFF;

constexpr size_t kTcpBuffer = 256 * 1024; // of each direction
constexpr uint8_t kWindowShift = 3;
constexpr uint64_t kRto = 200 * kMs, kLinger = 2 * kSecond, kUdpIdle = 120 * kSecond;
constexpr uint32_t kMaxTries = 8;

inline bool before(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) < 0; }

// RFC 1071; a part of odd length has to be the last one.
// Endian-independent 32-bit word accumulation folded once at the end.
inline uint32_t sum(const uint8_t* p, size_t n, uint32_t s = 0) {
    uint64_t acc = 0;
    while (n >= 8u) {
        uint32_t w0, w1;
        __builtin_memcpy(&w0, p, 4u);
        __builtin_memcpy(&w1, p + 4u, 4u);
        acc += w0;
        acc += w1;
        p += 8u;
        n -= 8u;
    }
    if (n >= 4u) {
        uint32_t w;
        __builtin_memcpy(&w, p, 4u);
        acc += w;
        p += 4u;
        n -= 4u;
    }
    if (n >= 2u) {
        uint16_t h;
        __builtin_memcpy(&h, p, 2u);
        acc += h;
        p += 2u;
        n -= 2u;
    }
    if (n) {
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        acc += *p;
#else
        acc += static_cast<uint32_t>(*p) << 8;
#endif
    }
    while (acc >> 16) acc = (acc & 0xFFFFu) + (acc >> 16);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    uint32_t t = s + __builtin_bswap16(static_cast<uint16_t>(acc));
#else
    uint32_t t = s + static_cast<uint16_t>(acc);
#endif
    while (t >> 16) t = (t & 0xFFFFu) + (t >> 16);
    return t;
}
inline uint16_t fold(uint32_t s) { return static_cast<uint16_t>(~s); }
inline uint32_t pseudo(uint32_t src, uint32_t dst, uint8_t proto, size_t n) {
    uint32_t t = (src >> 16) + (src & 0xFFFFu) + (dst >> 16) + (dst & 0xFFFFu) + proto + static_cast<uint16_t>(n);
    while (t >> 16) t = (t & 0xFFFFu) + (t >> 16);
    return t;
}

inline sockaddr_in address(uint32_t ip, uint16_t port) {
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = cpu_to_be32(ip);
    a.sin_port = cpu_to_be16(port);
    return a;
}

// A port of the guest. Services of the router's own addresses get sockets of their own, whose answers come from there.
struct Nat::Udp {
    uint16_t port;
    uint32_t alias; // or 0
    int fd;
    uint64_t used;
    bool published = false;
};

struct Nat::Tcp {
    enum State : uint8_t { kConnecting, kAccepted, kSynSent, kOpen, kLinger, kDead }; // kAccepted: from the host, kSynSent: the answer to the guest's

    uint32_t remote;
    uint16_t port, remote_port;
    int fd;
    State state = kConnecting;
    bool guest_fin = false, shut = false, host_eof = false, fin_sent = false, fin_acked = false, ack_due = false, scaled = false, retry = false;
    uint8_t guest_shift = 0;
    uint16_t mss = 536;
    uint32_t una = 0, nxt = 0, top = 0, window = 0; // to the guest: acknowledged, next, highest sent, its window
    uint32_t rcv = 0, told = 0;                     // from the guest: next byte, end of the window it knows
    uint32_t tries = 0, repeats = 0;
    uint64_t timer = kNoTime;
    usr::ByteQueue to_guest{}, to_host{}; // to_guest begins at una

    size_t space() const { return to_host.size() < kTcpBuffer ? kTcpBuffer - to_host.size() : 0; }
    short events() const {
        if (state == kConnecting) return POLLOUT;
        if (state != kOpen) return 0;
        return static_cast<short>((!host_eof && to_guest.size() < kTcpBuffer ? POLLIN : 0) | (to_host.size() ? POLLOUT : 0));
    }
    void read_options(const uint8_t* p, size_t head); // of a SYN
    void close_socket() {
        if (fd >= 0) close(fd);
        fd = -1;
    }
};

} // namespace vrtl
