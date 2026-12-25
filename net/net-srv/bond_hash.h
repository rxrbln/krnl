// Stable Ethernet flow selection for a distributing aggregator.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "abi/endian.h"
#include <stddef.h>

namespace net {

enum class BondHash : uint8_t { kLayer2, kLayer23, kLayer34 };

// Mix the flow and each member independently. A departing port only moves
// conversations that used it (highest random weight / rendezvous hashing).
inline uint32_t bond_score(uint32_t flow, uint32_t unit) {
    uint32_t x = flow ^ (unit * 0x9e3779b9u);
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    return x ^ (x >> 16);
}

// Carry the original datagram's hash through fragmentation and neighbour queues.
// Never cache the chosen port, which may disappear before transmission.
struct BondFlow {
    uint32_t hash = 0;
    bool valid = false;
};

inline uint32_t bond_flow(BondHash policy, const uint8_t* frame, size_t len, bool forwarded = false, uint16_t vid = 0) {
    if (len < 14) return 0;
    uint32_t h = 2166136261u;
    auto mix = [&](const uint8_t* data, size_t n) {
        for (size_t i = 0; i < n; ++i) h = (h ^ data[i]) * 16777619u;
    };
    uint16_t type = abi::rd_be16(frame + 12);
    const uint8_t* ip = frame + 14;
    len -= 14;
    if (type == 0x8100) {
        if (len < 4) return 0;
        vid = abi::rd_be16(ip) & 0xfffu;
        type = abi::rd_be16(ip + 2);
        ip += 4;
        len -= 4;
    }
    // Ignore priority and drop eligibility so QoS changes never move a flow.
    if (vid) {
        uint8_t tag[2];
        abi::wr_be16(tag, vid);
        mix(tag, 2);
    }
    const bool v4 = type == 0x0800 && len >= 20 && (ip[0] >> 4) == 4;
    const bool v6 = type == 0x86dd && len >= 40 && (ip[0] >> 4) == 6;
    if (policy != BondHash::kLayer34 || (!v4 && !v6)) mix(frame, 12);
    if (policy == BondHash::kLayer2 || (!v4 && !v6)) return h;
    mix(ip + (v4 ? 12 : 8), v4 ? 8 : 32);
    // Forwarders can receive later fragments first. Use the same address key
    // for every forwarded packet, including packets that arrive unfragmented.
    if (policy != BondHash::kLayer34 || forwarded) return h;

    // Even the first fragment must use the same address-only key as the rest.
    size_t off;
    uint8_t proto;
    if (v4) {
        if (abi::rd_be16(ip + 6) & 0x3fffu) return h;
        off = (ip[0] & 15u) * 4u;
        const size_t total = abi::rd_be16(ip + 2);
        if (off < 20 || total > len || total < off + 4) return h;
        proto = ip[9];
    } else {
        const size_t total = 40u + abi::rd_be16(ip + 4);
        if (total > len) return h;
        off = 40;
        proto = ip[6];
        while (proto == 0 || proto == 43 || proto == 60) {
            if (off + 2 > total) return h;
            proto = ip[off];
            off += (ip[off + 1] + 1u) * 8u;
        }
        if (off + 4 > total) return h;
    }
    if (proto == 6 || proto == 17) {
        mix(&proto, 1);
        mix(ip + off, 4);
    }
    return h;
}

} // namespace net
