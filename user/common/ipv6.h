// IPv6 literals shared by libc and net-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace usr {

// Compress the first longest run of two or more zero groups.
template<class Put>
void format_ip6(const uint8_t* bytes, Put put) {
    const auto group = [&](size_t i) { return static_cast<uint32_t>(bytes[2*i]) * 256u + bytes[2*i+1]; };
    size_t at = 8, run = 1;
    for (size_t i = 0; i < 8; ++i) {
        size_t n = 0;
        while (i + n < 8 && !group(i + n)) ++n;
        if (n > run) at = i, run = n;
    }
    for (size_t i = 0; i < 8; ++i) {
        if (i == at) {
            put(':');
            put(':');
            i += run - 1;
            continue;
        }
        if (i && i != at + run) put(':');
        const uint32_t g = group(i);
        int shift = 12;
        while (shift && !(g >> shift)) shift -= 4;
        for (; shift >= 0; shift -= 4) put("0123456789abcdef"[(g >> shift) & 15u]);
    }
}

template<class Parse4>
bool parse_ip6(const char* s, size_t n, uint8_t* out, Parse4 parse4) {
    uint16_t g[8]{};
    size_t count = 0, gap = 8, i = 0;
    if (n >= 2 && s[0] == ':' && s[1] == ':') gap = 0, i = 2;
    while (i < n) {
        if (count == 8) return false;
        size_t e = i;
        uint32_t v = 0;
        for (; e < n && s[e] != ':' && s[e] != '.'; ++e) {
            const char c = s[e];
            const int d = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
            if (d < 0 || e - i == 4) return false;
            v = (v << 4) | static_cast<uint32_t>(d);
        }
        if (e < n && s[e] == '.') { // the last 32 bits as an IPv4 address
            uint8_t tail[4];
            if (count > 6 || !parse4(s + i, n - i, tail)) return false;
            g[count++] = static_cast<uint16_t>(tail[0] * 256 + tail[1]);
            g[count++] = static_cast<uint16_t>(tail[2] * 256 + tail[3]);
            break;
        }
        if (e == i) return false;
        g[count++] = static_cast<uint16_t>(v);
        if (e == n) break;
        i = e + 1;
        if (i == n) return false;
        if (s[i] == ':') {
            if (gap != 8 || count == 8) return false;
            gap = count;
            ++i;
        }
    }
    if (gap == 8 ? count != 8 : count >= 8) return false;
    for (size_t k = 0; k < 8; ++k) {
        const uint16_t v = k < gap ? g[k] : k < gap + 8 - count ? 0 : g[k - (8 - count)];
        out[2*k] = static_cast<uint8_t>(v >> 8);
        out[2*k+1] = static_cast<uint8_t>(v);
    }
    return true;
}

}
