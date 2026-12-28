// ext4 HTree directory hashing, CRC16 (gdt_csum), and O(1) dentry cache
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "fs/ext2.h"

namespace ext2 {

// Standard reflected CRC-16/IBM (poly 0xA001) used by ext4 RO_COMPAT_GDT_CSUM.
inline uint16_t crc16(uint16_t crc, const void* data, size_t len) {
    const auto* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 1u) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001u) : static_cast<uint16_t>(crc >> 1);
        }
    }
    return crc;
}

struct DxHash {
    uint32_t major;
    uint32_t minor;
};

namespace detail {

inline uint32_t rotl32(uint32_t x, unsigned n) { return (x << n) | (x >> (32u - n)); }

inline void str2hashbuf(const char* msg, size_t len, uint32_t* buf, int num, bool is_unsigned) {
    uint32_t pad = static_cast<uint32_t>(len) | (static_cast<uint32_t>(len) << 8);
    pad |= pad << 16;
    uint32_t val = pad;
    const size_t lim = static_cast<size_t>(num) * 4u;
    const size_t n = len > lim ? lim : len;
    for (size_t i = 0; i < n; ++i) {
        const uint32_t ch = is_unsigned
            ? static_cast<uint32_t>(static_cast<uint8_t>(msg[i]))
            : static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(msg[i])));
        val = ch + (val << 8);
        if ((i & 3u) == 3u) {
            *buf++ = val;
            val = pad;
            --num;
        }
    }
    if (--num >= 0) *buf++ = val;
    while (--num >= 0) *buf++ = pad;
}

inline void half_md4_transform(uint32_t buf[4], const uint32_t in[8]) {
    uint32_t a = buf[0], b = buf[1], c = buf[2], d = buf[3];
    auto F = [](uint32_t x, uint32_t y, uint32_t z) { return z ^ (x & (y ^ z)); };
    auto G = [](uint32_t x, uint32_t y, uint32_t z) { return (x & y) + ((x ^ y) & z); };
    auto H = [](uint32_t x, uint32_t y, uint32_t z) { return x ^ y ^ z; };

    a = rotl32(a + F(b, c, d) + in[0], 3);
    d = rotl32(d + F(a, b, c) + in[1], 7);
    c = rotl32(c + F(d, a, b) + in[2], 11);
    b = rotl32(b + F(c, d, a) + in[3], 19);
    a = rotl32(a + F(b, c, d) + in[4], 3);
    d = rotl32(d + F(a, b, c) + in[5], 7);
    c = rotl32(c + F(d, a, b) + in[6], 11);
    b = rotl32(b + F(c, d, a) + in[7], 19);

    constexpr uint32_t kG = 0x5A827999u;
    a = rotl32(a + G(b, c, d) + in[1] + kG, 3);
    d = rotl32(d + G(a, b, c) + in[3] + kG, 5);
    c = rotl32(c + G(d, a, b) + in[5] + kG, 9);
    b = rotl32(b + G(c, d, a) + in[7] + kG, 13);
    a = rotl32(a + G(b, c, d) + in[0] + kG, 3);
    d = rotl32(d + G(a, b, c) + in[2] + kG, 5);
    c = rotl32(c + G(d, a, b) + in[4] + kG, 9);
    b = rotl32(b + G(c, d, a) + in[6] + kG, 13);

    constexpr uint32_t kH = 0x6ED9EBA1u;
    a = rotl32(a + H(b, c, d) + in[3] + kH, 3);
    d = rotl32(d + H(a, b, c) + in[7] + kH, 9);
    c = rotl32(c + H(d, a, b) + in[2] + kH, 11);
    b = rotl32(b + H(c, d, a) + in[6] + kH, 15);
    a = rotl32(a + H(b, c, d) + in[1] + kH, 3);
    d = rotl32(d + H(a, b, c) + in[5] + kH, 9);
    c = rotl32(c + H(d, a, b) + in[0] + kH, 11);
    b = rotl32(b + H(c, d, a) + in[4] + kH, 15);

    buf[0] += a;
    buf[1] += b;
    buf[2] += c;
    buf[3] += d;
}

inline void tea_transform(uint32_t buf[4], const uint32_t in[4]) {
    uint32_t sum = 0;
    uint32_t b0 = buf[0], b1 = buf[1];
    const uint32_t a = in[0], b = in[1], c = in[2], d = in[3];
    for (int n = 16; n > 0; --n) {
        sum += 0x9E3779B9u;
        b0 += ((b1 << 4) + a) ^ (b1 + sum) ^ ((b1 >> 5) + b);
        b1 += ((b0 << 4) + c) ^ (b0 + sum) ^ ((b0 >> 5) + d);
    }
    buf[0] += b0;
    buf[1] += b1;
}

inline uint32_t legacy_hash(const char* name, size_t len, bool is_unsigned) {
    uint32_t hash = 0, hash0 = 0x12A3FE2Du, hash1 = 0x37ABE8F9u;
    for (size_t i = 0; i < len; ++i) {
        const uint32_t ch = is_unsigned
            ? static_cast<uint32_t>(static_cast<uint8_t>(name[i]))
            : static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(name[i])));
        hash = hash1 + (hash0 ^ (ch * 7152373u));
        if (hash & 0x80000000u) hash -= 0x7FFFFFFFu;
        hash1 = hash0;
        hash0 = hash;
    }
    return hash0 << 1;
}

} // namespace detail

inline bool dx_hash_supported(uint8_t version) { return version <= kDxHashTeaUnsigned; }

// Computes ext4 HTree (major, minor) hash for a directory entry name.
inline DxHash dx_hash(uint8_t version, const uint32_t seed[4], const char* name, size_t len) {
    uint32_t buf[4] = {0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u};
    if (seed && (seed[0] | seed[1] | seed[2] | seed[3]) != 0u) {
        for (int i = 0; i < 4; ++i) buf[i] = seed[i];
    }
    uint32_t major = 0, minor = 0;
    const bool is_unsigned = (version >= kDxHashLegacyUnsigned);
    const uint8_t base = is_unsigned ? static_cast<uint8_t>(version - 3u) : version;
    if (base == kDxHashLegacy) {
        major = detail::legacy_hash(name, len, is_unsigned);
        minor = 0;
    } else if (base == kDxHashHalfMd4) {
        uint32_t in[8];
        const char* p = name;
        size_t rem = len;
        while (rem > 0) {
            detail::str2hashbuf(p, rem, in, 8, is_unsigned);
            detail::half_md4_transform(buf, in);
            if (rem <= 32u) break;
            rem -= 32u;
            p += 32u;
        }
        major = buf[1];
        minor = buf[2];
    } else if (base == kDxHashTea) {
        uint32_t in[4];
        const char* p = name;
        size_t rem = len;
        while (rem > 0) {
            detail::str2hashbuf(p, rem, in, 4, is_unsigned);
            detail::tea_transform(buf, in);
            if (rem <= 16u) break;
            rem -= 16u;
            p += 16u;
        }
        major = buf[0];
        minor = buf[1];
    }
    major &= ~1u;
    if (major == 0xFFFFFFFEu) major = 0xFFFFFFFCu;
    return DxHash{major, minor};
}

// 4-way set-associative O(1) dentry cache (positive + negative lookups, zero heap allocs).
class DentryCache {
public:
    static constexpr size_t kSets = 256u;
    static constexpr size_t kWays = 4u;
    static constexpr size_t kMaxName = 56u;

    enum class Hit : uint8_t { kMiss = 0, kFound = 1, kNoEnt = 2 };

    void clear() {
        for (size_t s = 0; s < kSets; ++s) {
            for (size_t w = 0; w < kWays; ++w) sets_[s][w].valid = false;
        }
        tick_ = 0;
    }

    Hit lookup(uint32_t dir_ino, const char* name, size_t nlen, uint32_t& out_ino) {
        if (nlen == 0 || nlen > kMaxName) return Hit::kMiss;
        const uint32_t h = hash_key(dir_ino, name, nlen);
        Entry* set = sets_[h & (kSets - 1u)];
        for (size_t w = 0; w < kWays; ++w) {
            Entry& e = set[w];
            if (!e.valid || e.hash != h || e.dir_ino != dir_ino || e.nlen != nlen) continue;
            if (__builtin_memcmp(e.name, name, nlen) != 0) continue;
            e.lru = ++tick_;
            if (e.child_ino == 0) return Hit::kNoEnt;
            out_ino = e.child_ino;
            return Hit::kFound;
        }
        return Hit::kMiss;
    }

    // child_ino == 0 caches a negative ENOENT result.
    void put(uint32_t dir_ino, const char* name, size_t nlen, uint32_t child_ino) {
        if (nlen == 0 || nlen > kMaxName) return;
        const uint32_t h = hash_key(dir_ino, name, nlen);
        Entry* set = sets_[h & (kSets - 1u)];
        size_t empty = kWays;
        size_t victim = 0;
        uint32_t best_lru = ~0u;
        for (size_t w = 0; w < kWays; ++w) {
            Entry& e = set[w];
            if (e.valid && e.hash == h && e.dir_ino == dir_ino && e.nlen == nlen &&
                __builtin_memcmp(e.name, name, nlen) == 0) {
                e.child_ino = child_ino;
                e.lru = ++tick_;
                return;
            }
            if (!e.valid) {
                if (empty == kWays) empty = w;
                continue;
            }
            if (e.lru < best_lru) {
                best_lru = e.lru;
                victim = w;
            }
        }
        Entry& dst = set[empty < kWays ? empty : victim];
        dst.dir_ino = dir_ino;
        dst.child_ino = child_ino;
        dst.hash = h;
        dst.lru = ++tick_;
        dst.nlen = static_cast<uint8_t>(nlen);
        dst.valid = true;
        __builtin_memcpy(dst.name, name, nlen);
    }

    void erase(uint32_t dir_ino, const char* name, size_t nlen) {
        if (nlen == 0 || nlen > kMaxName) return;
        const uint32_t h = hash_key(dir_ino, name, nlen);
        Entry* set = sets_[h & (kSets - 1u)];
        for (size_t w = 0; w < kWays; ++w) {
            Entry& e = set[w];
            if (e.valid && e.hash == h && e.dir_ino == dir_ino && e.nlen == nlen &&
                __builtin_memcmp(e.name, name, nlen) == 0) {
                e.valid = false;
                return;
            }
        }
    }

    void invalidate_dir(uint32_t dir_ino) {
        for (size_t s = 0; s < kSets; ++s) {
            for (size_t w = 0; w < kWays; ++w) {
                if (sets_[s][w].valid && sets_[s][w].dir_ino == dir_ino) sets_[s][w].valid = false;
            }
        }
    }

private:
    struct Entry {
        uint32_t dir_ino;
        uint32_t child_ino;
        uint32_t hash;
        uint32_t lru;
        uint8_t  nlen;
        bool     valid;
        char     name[kMaxName];
    };

    static uint32_t hash_key(uint32_t dir_ino, const char* name, size_t nlen) {
        uint32_t h = dir_ino * 0x9E3779B1u ^ static_cast<uint32_t>(nlen);
        for (size_t i = 0; i < nlen; ++i) {
            h ^= static_cast<uint8_t>(name[i]);
            h *= 0x01000193u;
        }
        h ^= h >> 16;
        return h;
    }

    Entry sets_[kSets][kWays]{};
    uint32_t tick_ = 0;
};

} // namespace ext2
