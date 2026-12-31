// Architecture-independent little-endian and big-endian conversion helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

constexpr bool is_big_endian() {
#if defined(__BYTE_ORDER__) && defined(__ORDER_BIG_ENDIAN__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return true;
#else
    return false;
#endif
}

constexpr uint16_t bswap16(uint16_t v) {
    return static_cast<uint16_t>(((v & 0x00FFu) << 8) | ((v & 0xFF00u) >> 8));
}

constexpr uint32_t bswap32(uint32_t v) {
    return ((v & 0x000000FFu) << 24) |
           ((v & 0x0000FF00u) << 8)  |
           ((v & 0x00FF0000u) >> 8)  |
           ((v & 0xFF000000u) >> 24);
}

constexpr uint64_t bswap64(uint64_t v) {
    return (static_cast<uint64_t>(bswap32(static_cast<uint32_t>(v & 0xFFFFFFFFULL))) << 32) |
           static_cast<uint64_t>(bswap32(static_cast<uint32_t>(v >> 32)));
}

constexpr uint16_t cpu_to_le16(uint16_t v) { return is_big_endian() ? bswap16(v) : v; }
constexpr uint32_t cpu_to_le32(uint32_t v) { return is_big_endian() ? bswap32(v) : v; }
constexpr uint64_t cpu_to_le64(uint64_t v) { return is_big_endian() ? bswap64(v) : v; }
constexpr uint16_t le16_to_cpu(uint16_t v) { return cpu_to_le16(v); }
constexpr uint32_t le32_to_cpu(uint32_t v) { return cpu_to_le32(v); }
constexpr uint64_t le64_to_cpu(uint64_t v) { return cpu_to_le64(v); }

constexpr uint16_t cpu_to_be16(uint16_t v) { return is_big_endian() ? v : bswap16(v); }
constexpr uint32_t cpu_to_be32(uint32_t v) { return is_big_endian() ? v : bswap32(v); }
constexpr uint64_t cpu_to_be64(uint64_t v) { return is_big_endian() ? v : bswap64(v); }
constexpr uint16_t be16_to_cpu(uint16_t v) { return cpu_to_be16(v); }
constexpr uint32_t be32_to_cpu(uint32_t v) { return cpu_to_be32(v); }
constexpr uint64_t be64_to_cpu(uint64_t v) { return cpu_to_be64(v); }

constexpr uint8_t cpu_to_le(uint8_t v) { return v; }
constexpr uint16_t cpu_to_le(uint16_t v) { return cpu_to_le16(v); }
constexpr uint32_t cpu_to_le(uint32_t v) { return cpu_to_le32(v); }
constexpr uint64_t cpu_to_le(uint64_t v) { return cpu_to_le64(v); }

// An unsigned field of a structure in little-endian memory, at any address
template <class T> class [[gnu::packed]] Le {
public:
    Le() = default;
    constexpr Le(T v) : _raw(cpu_to_le(v)) {}
    constexpr operator T() const { return cpu_to_le(_raw); }
    Le& operator+=(T v) { return *this = static_cast<T>(*this + v); }
    Le& operator-=(T v) { return *this = static_cast<T>(*this - v); }
    Le& operator|=(T v) { return *this = static_cast<T>(*this | v); }
    Le& operator&=(T v) { return *this = static_cast<T>(*this & v); }

private:
    T _raw;
};
static_assert(sizeof(Le<uint32_t>) == 4 && alignof(Le<uint32_t>) == 1);

// Unaligned byte-pointer little-endian integer accessors.
inline uint16_t rd_le16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t rd_le32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0])        |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16)|
           (static_cast<uint32_t>(p[3]) << 24);
}

inline uint64_t rd_le64(const uint8_t* p) {
    return static_cast<uint64_t>(rd_le32(p)) |
           (static_cast<uint64_t>(rd_le32(p + 4)) << 32);
}

inline void wr_le16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void wr_le32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline void wr_le64(uint8_t* p, uint64_t v) {
    wr_le32(p, static_cast<uint32_t>(v & 0xFFFFFFFFULL));
    wr_le32(p + 4, static_cast<uint32_t>(v >> 32));
}

// Unaligned byte-pointer big-endian integer accessors.
inline uint16_t rd_be16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

inline uint32_t rd_be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8)  |
           static_cast<uint32_t>(p[3]);
}

inline uint64_t rd_be64(const uint8_t* p) {
    return (static_cast<uint64_t>(rd_be32(p)) << 32) |
           static_cast<uint64_t>(rd_be32(p + 4));
}

inline void wr_be16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[1] = static_cast<uint8_t>(v & 0xFFu);
}

inline void wr_be32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24) & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<uint8_t>(v & 0xFFu);
}

inline void wr_be64(uint8_t* p, uint64_t v) {
    wr_be32(p, static_cast<uint32_t>(v >> 32));
    wr_be32(p + 4, static_cast<uint32_t>(v & 0xFFFFFFFFULL));
}

} // namespace abi
