// Shared UUID and GPT mixed-endian GUID helpers for kernel, blk-srv, filesystem servers, and tools
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"

namespace uuid {

inline constexpr size_t kSize = 16u;
inline constexpr size_t kTextSize = 37u; // "xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx\0"

inline size_t put_hex(char* out, size_t at, uint32_t v, uint32_t digits, bool upper = false) {
    const char* const hex = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    while (digits-- > 0u) out[at++] = hex[(v >> (digits * 4u)) & 0xFu];
    return at;
}

inline bool is_zero(const uint8_t u[kSize]) {
    uint8_t acc = 0;
    for (size_t i = 0; i < kSize; ++i) acc |= u[i];
    return acc == 0;
}

// Stamp RFC 4122/9562 version 4 (random) version and variant bits onto a big-endian UUID.
inline void set_v4(uint8_t u[kSize]) {
    u[6] = static_cast<uint8_t>((u[6] & 0x0Fu) | 0x40u);
    u[8] = static_cast<uint8_t>((u[8] & 0x3Fu) | 0x80u);
}

// Stamp RFC 9562 version 4 onto a mixed-endian GPT GUID (version nibble sits in little-endian byte 7).
inline void set_guid_v4(uint8_t g[kSize]) {
    g[7] = static_cast<uint8_t>((g[7] & 0x0Fu) | 0x40u);
    g[8] = static_cast<uint8_t>((g[8] & 0x3Fu) | 0x80u);
}

// Format a standard big-endian 16-byte UUID as lowercase "xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx".
inline void format(const uint8_t u[kSize], char out[kTextSize]) {
    size_t at = 0;
    for (size_t i = 0; i < kSize; ++i) {
        if (i == 4u || i == 6u || i == 8u || i == 10u) out[at++] = '-';
        at = put_hex(out, at, u[i], 2u);
    }
    out[at] = '\0';
}

// Format a mixed-endian 16-byte GPT GUID (first three fields little-endian).
inline void format_guid(const uint8_t g[kSize], char out[kTextSize]) {
    size_t at = put_hex(out, 0, abi::rd_le32(g + 0), 8u);
    out[at++] = '-';
    at = put_hex(out, at, abi::rd_le16(g + 4), 4u);
    out[at++] = '-';
    at = put_hex(out, at, abi::rd_le16(g + 6), 4u);
    for (size_t i = 8u; i < kSize; ++i) {
        if (i == 8u || i == 10u) out[at++] = '-';
        at = put_hex(out, at, g[i], 2u);
    }
    out[at] = '\0';
}

// Format an MBR partition UUID ("xxxxxxxx-pp").
inline void format_mbr_partuuid(uint32_t disk_sig, uint32_t part_num, char out[12]) {
    const size_t at = put_hex(out, 0, disk_sig, 8u);
    out[at] = '-';
    const size_t end = put_hex(out, at + 1u, part_num & 0xFFu, 2u);
    out[end] = '\0';
}

// Format a 32-bit FAT/exFAT volume serial as "XXXX-XXXX" (Linux blkid convention).
inline void format_serial(uint32_t serial, char out[10]) {
    size_t at = put_hex(out, 0, serial >> 16, 4u, true);
    out[at++] = '-';
    at = put_hex(out, at, serial & 0xFFFFu, 4u, true);
    out[at] = '\0';
}

inline int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// Parse canonical "xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx" into big-endian bytes.
inline bool parse(const char* s, uint8_t out[kSize]) {
    if (!s) return false;
    size_t pos = 0;
    for (size_t i = 0; i < kSize; ++i) {
        if (i == 4u || i == 6u || i == 8u || i == 10u) {
            if (s[pos++] != '-') return false;
        }
        const int hi = hex_val(s[pos]);
        const int lo = hi >= 0 ? hex_val(s[pos + 1]) : -1;
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<uint8_t>((hi << 4) | lo);
        pos += 2u;
    }
    return s[pos] == '\0';
}

// Parse canonical GUID string into mixed-endian GPT byte order.
inline bool parse_guid(const char* s, uint8_t out[kSize]) {
    uint8_t be[kSize];
    if (!parse(s, be)) return false;
    out[0] = be[3]; out[1] = be[2]; out[2] = be[1]; out[3] = be[0];
    out[4] = be[5]; out[5] = be[4];
    out[6] = be[7]; out[7] = be[6];
    for (size_t i = 8u; i < kSize; ++i) out[i] = be[i];
    return true;
}

} // namespace uuid
