// Freestanding DEFLATE/zlib, LZ4 block, LZO1X, and Zstandard (RFC 8878) decompressors
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"

namespace usr {

namespace detail {

// ---------------------------------------------------------------------------
// Shared bit/math helpers
// ---------------------------------------------------------------------------

inline uint32_t rd_le24(const uint8_t* p) {
    return static_cast<uint32_t>(p[0])         |
           (static_cast<uint32_t>(p[1]) << 8)  |
           (static_cast<uint32_t>(p[2]) << 16);
}

inline uint32_t floor_log2_u32(uint32_t v) {
    uint32_t r = 0u;
    while (v > 1u) {
        v >>= 1;
        ++r;
    }
    return r;
}

inline uint64_t rotl64(uint64_t x, uint32_t r) {
    return (x << r) | (x >> (64u - r));
}

// ---------------------------------------------------------------------------
// RFC 1951 (DEFLATE) + RFC 1950 (zlib) internals
// ---------------------------------------------------------------------------

struct DeflateBitReader {
    const uint8_t* src;
    size_t         len;
    size_t         pos;
    uint64_t       bitbuf;
    uint32_t       bitcnt;

    void fill() {
        while (bitcnt <= 56u && pos < len) {
            bitbuf |= static_cast<uint64_t>(src[pos++]) << bitcnt;
            bitcnt += 8u;
        }
    }

    bool read_bits(uint32_t n, uint32_t* out) {
        if (n == 0u) {
            *out = 0u;
            return true;
        }
        if (bitcnt < n) {
            fill();
            if (bitcnt < n) return false;
        }
        *out = static_cast<uint32_t>(bitbuf & ((1ULL << n) - 1ULL));
        bitbuf >>= n;
        bitcnt -= n;
        return true;
    }

    void align_byte() {
        const uint32_t drop = bitcnt & 7u;
        bitbuf >>= drop;
        bitcnt -= drop;
        const size_t whole = bitcnt >> 3;
        pos -= whole;
        bitbuf = 0u;
        bitcnt = 0u;
    }
};

struct DeflateHuffTable {
    static constexpr uint32_t kMaxBits  = 15u;
    static constexpr uint32_t kFastBits = 9u;
    static constexpr uint32_t kFastSize = 1u << kFastBits;
    static constexpr uint32_t kFastMask = kFastSize - 1u;
    uint16_t count[kMaxBits + 1u];
    uint16_t symbol[288];
    uint16_t fast_lut[kFastSize]; // (symbol << 4) | bit_len for 1..9 bit codes; 0 = 10..15 bit slow path

    bool build(const uint8_t* lengths, uint32_t num_syms) {
        if (num_syms > 288u) return false;
        for (uint32_t i = 0u; i <= kMaxBits; ++i) count[i] = 0u;
        for (uint32_t i = 0u; i < kFastSize; ++i) fast_lut[i] = 0u;
        for (uint32_t i = 0u; i < num_syms; ++i) {
            if (lengths[i] > kMaxBits) return false;
            if (lengths[i] != 0u) ++count[lengths[i]];
        }
        int32_t left = 1;
        for (uint32_t len = 1u; len <= kMaxBits; ++len) {
            left <<= 1;
            left -= static_cast<int32_t>(count[len]);
            if (left < 0) return false;
        }
        uint16_t offs[kMaxBits + 1u];
        uint32_t next_code[kMaxBits + 1u];
        offs[1] = 0u;
        uint32_t code = 0u;
        for (uint32_t len = 1u; len <= kMaxBits; ++len) {
            if (len < kMaxBits) {
                offs[len + 1u] = static_cast<uint16_t>(offs[len] + count[len]);
            }
            code = (code + count[len - 1u]) << 1;
            next_code[len] = code;
        }
        for (uint32_t i = 0u; i < num_syms; ++i) {
            const uint32_t len = lengths[i];
            if (len != 0u) {
                symbol[offs[len]++] = static_cast<uint16_t>(i);
                if (len <= kFastBits) {
                    const uint32_t c = next_code[len]++;
                    uint32_t rev = 0u;
                    for (uint32_t b = 0u; b < len; ++b) {
                        rev = (rev << 1) | ((c >> b) & 1u);
                    }
                    const uint16_t entry = static_cast<uint16_t>((i << 4) | len);
                    const uint32_t step = 1u << len;
                    for (uint32_t idx = rev; idx < kFastSize; idx += step) {
                        fast_lut[idx] = entry;
                    }
                }
            }
        }
        return true;
    }

    bool decode(DeflateBitReader& br, uint16_t* out) const {
        if (br.bitcnt < kFastBits) br.fill();
        const uint16_t entry = fast_lut[br.bitbuf & kFastMask];
        const uint32_t fast_len = entry & 0x0Fu;
        if (fast_len != 0u && fast_len <= br.bitcnt) {
            br.bitbuf >>= fast_len;
            br.bitcnt -= fast_len;
            *out = static_cast<uint16_t>(entry >> 4);
            return true;
        }
        int32_t code = 0;
        int32_t first = 0;
        int32_t index = 0;
        for (uint32_t len = 1u; len <= kMaxBits; ++len) {
            uint32_t b = 0u;
            if (!br.read_bits(1u, &b)) return false;
            code |= static_cast<int32_t>(b);
            const int32_t cnt = static_cast<int32_t>(count[len]);
            if (code - cnt < first) {
                *out = symbol[index + (code - first)];
                return true;
            }
            index += cnt;
            first = (first + cnt) << 1;
            code <<= 1;
        }
        return false;
    }
};

inline bool deflate_inflate_codes(DeflateBitReader& br, const DeflateHuffTable& litlen,
                                  const DeflateHuffTable& dist, uint8_t* dst,
                                  size_t dst_cap, size_t* dst_pos) {
    static constexpr uint16_t kLenBase[29] = {
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
        35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
    };
    static constexpr uint8_t kLenExtra[29] = {
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
        3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
    };
    static constexpr uint16_t kDistBase[30] = {
        1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
        257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577
    };
    static constexpr uint8_t kDistExtra[30] = {
        0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
        7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13
    };

    for (;;) {
        uint16_t sym = 0u;
        if (!litlen.decode(br, &sym)) return false;
        if (sym < 256u) {
            if (*dst_pos >= dst_cap) return false;
            dst[(*dst_pos)++] = static_cast<uint8_t>(sym);
        } else if (sym == 256u) {
            return true;
        } else if (sym <= 285u) {
            const uint32_t li = sym - 257u;
            uint32_t extra = 0u;
            if (!br.read_bits(kLenExtra[li], &extra)) return false;
            const size_t length = static_cast<size_t>(kLenBase[li]) + extra;

            uint16_t dsym = 0u;
            if (!dist.decode(br, &dsym) || dsym >= 30u) return false;
            uint32_t dextra = 0u;
            if (!br.read_bits(kDistExtra[dsym], &dextra)) return false;
            const size_t distance = static_cast<size_t>(kDistBase[dsym]) + dextra;

            if (distance == 0u || distance > *dst_pos || length > dst_cap - *dst_pos) return false;
            for (size_t i = 0u; i < length; ++i) {
                dst[*dst_pos] = dst[*dst_pos - distance];
                ++(*dst_pos);
            }
        } else {
            return false;
        }
    }
}

inline uint32_t adler32(const uint8_t* data, size_t len) {
    uint32_t s1 = 1u;
    uint32_t s2 = 0u;
    for (size_t i = 0u; i < len; ++i) {
        s1 += data[i];
        if (s1 >= 65521u) s1 -= 65521u;
        s2 += s1;
        if (s2 >= 65521u) s2 -= 65521u;
    }
    return (s2 << 16) | s1;
}

inline bool inflate_raw_stream(DeflateBitReader& br, uint8_t* dst, size_t dst_cap, size_t* dst_pos) {
    uint32_t bfinal = 0u;
    do {
        uint32_t btype = 0u;
        if (!br.read_bits(1u, &bfinal) || !br.read_bits(2u, &btype)) return false;
        if (btype == 0u) {
            br.align_byte();
            if (br.pos + 4u > br.len) return false;
            const uint16_t blen = abi::rd_le16(br.src + br.pos);
            const uint16_t nlen = abi::rd_le16(br.src + br.pos + 2u);
            br.pos += 4u;
            if (static_cast<uint16_t>(blen ^ 0xFFFFu) != nlen) return false;
            if (blen > br.len - br.pos || blen > dst_cap - *dst_pos) return false;
            for (size_t i = 0u; i < blen; ++i) dst[(*dst_pos)++] = br.src[br.pos++];
        } else if (btype == 1u) {
            uint8_t ll_lens[288];
            uint8_t d_lens[30];
            for (uint32_t i = 0u; i <= 143u; ++i) ll_lens[i] = 8u;
            for (uint32_t i = 144u; i <= 255u; ++i) ll_lens[i] = 9u;
            for (uint32_t i = 256u; i <= 279u; ++i) ll_lens[i] = 7u;
            for (uint32_t i = 280u; i <= 287u; ++i) ll_lens[i] = 8u;
            for (uint32_t i = 0u; i < 30u; ++i) d_lens[i] = 5u;
            DeflateHuffTable litlen{}, dist{};
            if (!litlen.build(ll_lens, 288u) || !dist.build(d_lens, 30u)) return false;
            if (!deflate_inflate_codes(br, litlen, dist, dst, dst_cap, dst_pos)) return false;
        } else if (btype == 2u) {
            uint32_t hlit = 0u, hdist = 0u, hclen = 0u;
            if (!br.read_bits(5u, &hlit) || !br.read_bits(5u, &hdist) || !br.read_bits(4u, &hclen)) {
                return false;
            }
            hlit += 257u;
            hdist += 1u;
            hclen += 4u;
            if (hlit > 286u || hdist > 30u) return false;

            static constexpr uint8_t kOrder[19] = {
                16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
            };
            uint8_t cl_lens[19]{};
            for (uint32_t i = 0u; i < hclen; ++i) {
                uint32_t v = 0u;
                if (!br.read_bits(3u, &v)) return false;
                cl_lens[kOrder[i]] = static_cast<uint8_t>(v);
            }
            DeflateHuffTable cl_tbl{};
            if (!cl_tbl.build(cl_lens, 19u)) return false;

            uint8_t lens[286u + 30u]{};
            const uint32_t total = hlit + hdist;
            uint32_t idx = 0u;
            while (idx < total) {
                uint16_t sym = 0u;
                if (!cl_tbl.decode(br, &sym)) return false;
                if (sym < 16u) {
                    lens[idx++] = static_cast<uint8_t>(sym);
                } else {
                    uint8_t val = 0u;
                    uint32_t rep = 0u;
                    if (sym == 16u) {
                        if (idx == 0u) return false;
                        val = lens[idx - 1u];
                        if (!br.read_bits(2u, &rep)) return false;
                        rep += 3u;
                    } else if (sym == 17u) {
                        if (!br.read_bits(3u, &rep)) return false;
                        rep += 3u;
                    } else if (sym == 18u) {
                        if (!br.read_bits(7u, &rep)) return false;
                        rep += 11u;
                    } else {
                        return false;
                    }
                    if (idx + rep > total) return false;
                    for (uint32_t r = 0u; r < rep; ++r) lens[idx++] = val;
                }
            }
            DeflateHuffTable litlen{}, dist{};
            if (!litlen.build(lens, hlit) || !dist.build(lens + hlit, hdist)) return false;
            if (!deflate_inflate_codes(br, litlen, dist, dst, dst_cap, dst_pos)) return false;
        } else {
            return false;
        }
    } while (bfinal == 0u);
    return true;
}

// ---------------------------------------------------------------------------
// XXH64 (seed = 0) for optional Zstandard frame content checksum verification
// ---------------------------------------------------------------------------

inline uint64_t xxh64(const uint8_t* data, size_t len) {
    static constexpr uint64_t kP1 = 0x9E3779B185EBCA87ULL;
    static constexpr uint64_t kP2 = 0xC2B2AE3D27D4EB4FULL;
    static constexpr uint64_t kP3 = 0x165667B19E3779F9ULL;
    static constexpr uint64_t kP4 = 0x85EBCA77C2B2AE63ULL;
    static constexpr uint64_t kP5 = 0x27D4EB2F165667C5ULL;

    auto round = [](uint64_t acc, uint64_t input) -> uint64_t {
        acc += input * kP2;
        acc = rotl64(acc, 31u);
        return acc * kP1;
    };
    auto merge_round = [&](uint64_t acc, uint64_t val) -> uint64_t {
        acc ^= round(0u, val);
        return acc * kP1 + kP4;
    };

    uint64_t h = 0u;
    size_t p = 0u;
    if (len >= 32u) {
        uint64_t v1 = kP1 + kP2;
        uint64_t v2 = kP2;
        uint64_t v3 = 0u;
        uint64_t v4 = 0u - kP1;
        while (p + 32u <= len) {
            v1 = round(v1, abi::rd_le64(data + p));
            v2 = round(v2, abi::rd_le64(data + p + 8u));
            v3 = round(v3, abi::rd_le64(data + p + 16u));
            v4 = round(v4, abi::rd_le64(data + p + 24u));
            p += 32u;
        }
        h = rotl64(v1, 1u) + rotl64(v2, 7u) + rotl64(v3, 12u) + rotl64(v4, 18u);
        h = merge_round(h, v1);
        h = merge_round(h, v2);
        h = merge_round(h, v3);
        h = merge_round(h, v4);
    } else {
        h = kP5;
    }

    h += static_cast<uint64_t>(len);

    while (p + 8u <= len) {
        uint64_t k1 = round(0u, abi::rd_le64(data + p));
        h ^= k1;
        h = rotl64(h, 27u) * kP1 + kP4;
        p += 8u;
    }
    if (p + 4u <= len) {
        h ^= static_cast<uint64_t>(abi::rd_le32(data + p)) * kP1;
        h = rotl64(h, 23u) * kP2 + kP3;
        p += 4u;
    }
    while (p < len) {
        h ^= static_cast<uint64_t>(data[p++]) * kP5;
        h = rotl64(h, 11u) * kP1;
    }

    h ^= h >> 33;
    h *= kP2;
    h ^= h >> 29;
    h *= kP3;
    h ^= h >> 32;
    return h;
}

// ---------------------------------------------------------------------------
// RFC 8878 (Zstandard) internals
// ---------------------------------------------------------------------------

// Codes of literal lengths, offsets and match lengths: predefined distributions, and base and extra bits
inline constexpr int16_t kZstdPredefLL[36] = {
    4, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1,
    2, 2, 2, 2, 2, 2, 2, 2, 2, 3, 2, 1, 1, 1, 1, 1,
    -1, -1, -1, -1
};
inline constexpr int16_t kZstdPredefOF[29] = {
    1, 1, 1, 1, 1, 1, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, -1, -1, -1, -1, -1
};
inline constexpr int16_t kZstdPredefML[53] = {
    1, 4, 3, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    -1, -1, -1, -1, -1, -1, -1
};

inline constexpr uint32_t kZstdLlBase[36] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
    16, 18, 20, 22, 24, 28, 32, 40, 48, 64, 128, 256, 512, 1024,
    2048, 4096, 8192, 16384, 32768, 65536
};
inline constexpr uint8_t kZstdLlBits[36] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 1, 1, 1, 2, 2, 3, 3, 4, 6, 7, 8, 9, 10,
    11, 12, 13, 14, 15, 16
};
inline constexpr uint32_t kZstdMlBase[53] = {
    3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
    19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34,
    35, 37, 39, 41, 43, 47, 51, 59, 67, 83, 99, 131, 259, 515,
    1027, 2051, 4099, 8195, 16387, 32771, 65539
};
inline constexpr uint8_t kZstdMlBits[53] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 1, 1, 1, 2, 2, 3, 3, 4, 4, 5, 7, 8, 9,
    10, 11, 12, 13, 14, 15, 16
};

struct ZstdRevBitReader {
    const uint8_t* data;
    size_t         bit_pos; // remaining payload bits (below sentinel)

    bool init(const uint8_t* src, size_t len) {
        if (len == 0u) return false;
        const uint8_t last = src[len - 1u];
        if (last == 0u) return false;
        uint32_t msb = 7u;
        while ((last & (1u << msb)) == 0u) --msb;
        data = src;
        bit_pos = (len - 1u) * 8u + msb;
        return true;
    }

    // Peek up to 31 bits from the top of the reverse bitstream, zero-padded on the right.
    uint32_t peek_bits(uint32_t n) const {
        if (n == 0u) return 0u;
        const size_t avail = (bit_pos < n) ? bit_pos : n;
        if (avail == 0u) return 0u;
        const size_t lo = bit_pos - avail;
        const size_t byte_lo = lo >> 3;
        const size_t byte_hi = (bit_pos - 1u) >> 3;
        uint64_t acc = 0u;
        for (size_t b = byte_hi + 1u; b > byte_lo; --b) {
            acc = (acc << 8) | data[b - 1u];
        }
        acc >>= (lo & 7u);
        const uint32_t mask = (1u << avail) - 1u;
        uint32_t v = static_cast<uint32_t>(acc) & mask;
        if (avail < n) v <<= (n - avail);
        return v;
    }

    bool read_bits(uint32_t n, uint32_t* out) {
        if (n == 0u) {
            *out = 0u;
            return true;
        }
        if (n > bit_pos) return false;
        *out = peek_bits(n);
        bit_pos -= n;
        return true;
    }
};

struct ZstdFseEntry {
    uint8_t  symbol;
    uint8_t  num_bits;
    uint16_t new_state_base;
};

template <uint32_t kMaxLog>
struct ZstdFseTable {
    static constexpr uint32_t kMaxSize = 1u << kMaxLog;
    uint8_t      accuracy_log;
    ZstdFseEntry entries[kMaxSize];

    void build_rle(uint8_t sym) {
        accuracy_log = 0u;
        entries[0].symbol = sym;
        entries[0].num_bits = 0u;
        entries[0].new_state_base = 0u;
    }

    bool build(const int16_t* counts, uint32_t max_sym, uint32_t al) {
        if (al > kMaxLog || max_sym >= 64u) return false;
        accuracy_log = static_cast<uint8_t>(al);
        const uint32_t table_size = 1u << al;
        const uint32_t table_mask = table_size - 1u;
        uint32_t high_threshold = table_size - 1u;

        uint16_t sym_next[64]{};
        uint32_t sum = 0u;
        for (uint32_t s = 0u; s <= max_sym; ++s) {
            if (counts[s] == -1) {
                if (high_threshold >= table_size) return false;
                entries[high_threshold--].symbol = static_cast<uint8_t>(s);
                sym_next[s] = 1u;
                sum += 1u;
            } else if (counts[s] > 0) {
                sym_next[s] = static_cast<uint16_t>(counts[s]);
                sum += static_cast<uint32_t>(counts[s]);
            } else if (counts[s] < -1) {
                return false;
            }
        }
        if (sum != table_size) return false;

        const uint32_t step = (table_size >> 1) + (table_size >> 3) + 3u;
        uint32_t pos = 0u;
        for (uint32_t s = 0u; s <= max_sym; ++s) {
            if (counts[s] <= 0) continue;
            for (int32_t i = 0; i < counts[s]; ++i) {
                entries[pos].symbol = static_cast<uint8_t>(s);
                do {
                    pos = (pos + step) & table_mask;
                } while (pos > high_threshold);
            }
        }
        if (pos != 0u) return false;

        for (uint32_t i = 0u; i < table_size; ++i) {
            const uint8_t s = entries[i].symbol;
            const uint16_t next_state = sym_next[s]++;
            const uint32_t nb = al - floor_log2_u32(next_state);
            entries[i].num_bits = static_cast<uint8_t>(nb);
            entries[i].new_state_base = static_cast<uint16_t>((static_cast<uint32_t>(next_state) << nb) - table_size);
        }
        return true;
    }
};

// Parse RFC 8878 Section 4.1.1 FSE table description (forward LSB-first bitstream).
inline bool zstd_read_fse_ncount(const uint8_t* src, size_t src_len,
                                 int16_t* counts, uint32_t max_sym, uint32_t max_al,
                                 uint32_t* out_al, size_t* out_bytes_read) {
    if (src_len == 0u) return false;
    for (uint32_t i = 0u; i <= max_sym; ++i) counts[i] = 0;

    size_t bit_pos = 0u;
    const size_t total_bits = src_len * 8u;

    auto peek_lsb = [&](uint32_t n) -> uint32_t {
        uint64_t acc = 0u;
        const size_t byte_idx = bit_pos >> 3;
        const size_t bit_off = bit_pos & 7u;
        for (size_t i = 0u; i < 4u && (byte_idx + i) < src_len; ++i) {
            acc |= static_cast<uint64_t>(src[byte_idx + i]) << (i * 8u);
        }
        acc >>= bit_off;
        return static_cast<uint32_t>(acc) & ((1u << n) - 1u);
    };

    if (total_bits < 4u) return false;
    const uint32_t al = peek_lsb(4u) + 5u;
    bit_pos += 4u;
    if (al > max_al) return false;

    int32_t remaining = static_cast<int32_t>(1u << al) + 1;
    int32_t threshold = static_cast<int32_t>(1u << al);
    uint32_t nb_bits = al + 1u;

    uint32_t sym = 0u;
    bool prev_zero = false;

    while (remaining > 1 && sym <= max_sym) {
        if (prev_zero) {
            for (;;) {
                if (bit_pos + 2u > total_bits) return false;
                const uint32_t rep = peek_lsb(2u);
                bit_pos += 2u;
                sym += rep;
                if (rep < 3u) break;
                if (sym > max_sym) return false;
            }
            if (sym > max_sym) return false;
            prev_zero = false;
        }

        const int32_t max_small = 2 * threshold - 1 - remaining;
        if (bit_pos + (nb_bits - 1u) > total_bits) return false;
        int32_t val = static_cast<int32_t>(peek_lsb(nb_bits - 1u));
        if (val < max_small) {
            bit_pos += nb_bits - 1u;
        } else {
            if (bit_pos + nb_bits > total_bits) return false;
            val = static_cast<int32_t>(peek_lsb(nb_bits));
            if (val >= threshold) val -= max_small;
            bit_pos += nb_bits;
        }

        const int16_t prob = static_cast<int16_t>(val - 1);
        counts[sym++] = prob;
        remaining -= (prob < 0) ? 1 : prob;
        if (remaining < 1) return false;
        prev_zero = (prob == 0);

        while (remaining < threshold) {
            --nb_bits;
            threshold >>= 1;
        }
    }

    if (remaining != 1) return false;
    *out_al = al;
    *out_bytes_read = (bit_pos + 7u) >> 3;
    return *out_bytes_read <= src_len;
}

struct ZstdHuffEntry {
    uint8_t symbol;
    uint8_t num_bits;
};

struct ZstdHuffTable {
    static constexpr uint32_t kMaxLog = 11u;
    static constexpr uint32_t kMaxSize = 1u << kMaxLog;
    uint8_t       table_log;
    ZstdHuffEntry entries[kMaxSize];

    bool build_from_weights(const uint8_t* weights, uint32_t num_weights) {
        if (num_weights == 0u || num_weights > 255u) return false;
        uint32_t weight_sum = 0u;
        uint32_t rank_count[kMaxLog + 1u]{};
        for (uint32_t i = 0u; i < num_weights; ++i) {
            const uint8_t w = weights[i];
            if (w > kMaxLog) return false;
            if (w > 0u) {
                weight_sum += 1u << (w - 1u);
                ++rank_count[w];
            }
        }
        if (weight_sum == 0u) return false;

        const uint32_t log = floor_log2_u32(weight_sum) + 1u;
        if (log > kMaxLog) return false;
        const uint32_t total = 1u << log;
        const uint32_t rem = total - weight_sum;
        if (rem == 0u || (rem & (rem - 1u)) != 0u) return false;
        const uint8_t last_w = static_cast<uint8_t>(floor_log2_u32(rem) + 1u);
        if (last_w > kMaxLog) return false;
        ++rank_count[last_w];

        table_log = static_cast<uint8_t>(log);

        uint32_t rank_pos[kMaxLog + 1u]{};
        uint32_t pos = 0u;
        for (uint32_t w = 1u; w <= log; ++w) {
            rank_pos[w] = pos;
            pos += rank_count[w] << (w - 1u);
        }
        if (pos != total) return false;

        auto insert_sym = [&](uint8_t sym, uint8_t w) {
            if (w == 0u) return;
            const uint32_t span = 1u << (w - 1u);
            const uint8_t nb = static_cast<uint8_t>(log + 1u - w);
            uint32_t p = rank_pos[w];
            rank_pos[w] = p + span;
            for (uint32_t k = 0u; k < span; ++k) {
                entries[p + k].symbol = sym;
                entries[p + k].num_bits = nb;
            }
        };

        for (uint32_t i = 0u; i < num_weights; ++i) {
            insert_sym(static_cast<uint8_t>(i), weights[i]);
        }
        insert_sym(static_cast<uint8_t>(num_weights), last_w);
        return true;
    }

    bool decode_stream(const uint8_t* src, size_t src_len, uint8_t* dst, size_t dst_len) const {
        ZstdRevBitReader rbr{};
        if (!rbr.init(src, src_len)) return false;
        for (size_t i = 0u; i < dst_len; ++i) {
            const uint32_t idx = rbr.peek_bits(table_log);
            const ZstdHuffEntry e = entries[idx];
            if (e.num_bits == 0u || e.num_bits > rbr.bit_pos) return false;
            dst[i] = e.symbol;
            rbr.bit_pos -= e.num_bits;
        }
        return rbr.bit_pos == 0u;
    }
};

inline bool zstd_read_huff_table(const uint8_t* src, size_t src_len,
                                 ZstdHuffTable& huff, size_t* out_bytes_read) {
    if (src_len == 0u) return false;
    const uint8_t hdr = src[0];
    uint8_t weights[256]{};
    uint32_t num_weights = 0u;

    if (hdr >= 128u) {
        // Direct 4-bit weights (high nibble first).
        num_weights = static_cast<uint32_t>(hdr - 127u);
        const size_t data_bytes = (num_weights + 1u) / 2u;
        if (1u + data_bytes > src_len) return false;
        for (uint32_t i = 0u; i < num_weights; ++i) {
            const uint8_t b = src[1u + (i >> 1)];
            weights[i] = ((i & 1u) == 0u) ? static_cast<uint8_t>(b >> 4)
                                          : static_cast<uint8_t>(b & 0x0Fu);
        }
        *out_bytes_read = 1u + data_bytes;
    } else {
        // FSE-compressed weights (2 interleaved states).
        const size_t comp_size = hdr;
        if (comp_size == 0u || 1u + comp_size > src_len) return false;
        int16_t counts[16]{};
        uint32_t al = 0u;
        size_t tbl_bytes = 0u;
        if (!zstd_read_fse_ncount(src + 1u, comp_size, counts, 12u, 6u, &al, &tbl_bytes)) {
            return false;
        }
        if (tbl_bytes >= comp_size) return false;

        ZstdFseTable<6u> fse{};
        if (!fse.build(counts, 12u, al)) return false;

        ZstdRevBitReader rbr{};
        if (!rbr.init(src + 1u + tbl_bytes, comp_size - tbl_bytes)) return false;

        uint32_t s1 = 0u, s2 = 0u;
        if (!rbr.read_bits(al, &s1) || !rbr.read_bits(al, &s2)) return false;

        for (;;) {
            if (num_weights >= 255u) return false;
            const ZstdFseEntry e1 = fse.entries[s1];
            weights[num_weights++] = e1.symbol;
            uint32_t bits = 0u;
            if (!rbr.read_bits(e1.num_bits, &bits)) {
                if (num_weights >= 255u) return false;
                weights[num_weights++] = fse.entries[s2].symbol;
                break;
            }
            s1 = e1.new_state_base + bits;

            if (num_weights >= 255u) return false;
            const ZstdFseEntry e2 = fse.entries[s2];
            weights[num_weights++] = e2.symbol;
            if (!rbr.read_bits(e2.num_bits, &bits)) {
                if (num_weights >= 255u) return false;
                weights[num_weights++] = fse.entries[s1].symbol;
                break;
            }
            s2 = e2.new_state_base + bits;
        }
        *out_bytes_read = 1u + comp_size;
    }

    return huff.build_from_weights(weights, num_weights);
}

struct ZstdFrameState {
    uint32_t        rep[3];
    bool            huff_valid;
    bool            ll_valid;
    bool            of_valid;
    bool            ml_valid;
    ZstdHuffTable   huff;
    ZstdFseTable<9> ll_fse;
    ZstdFseTable<8> of_fse;
    ZstdFseTable<9> ml_fse;

    void reset() {
        rep[0] = 1u;
        rep[1] = 4u;
        rep[2] = 8u;
        huff_valid = false;
        ll_valid = false;
        of_valid = false;
        ml_valid = false;
    }
};

inline bool zstd_decode_compressed_block(const uint8_t* bsrc, size_t block_size,
                                         uint8_t* dst, size_t dst_cap,
                                         size_t frame_start_dst, size_t* dst_pos,
                                         ZstdFrameState& st) {
    if (block_size == 0u) return false;

    // 1. Literals section (RFC 8878 Section 3.1.1.3.1)
    const uint8_t lh0 = bsrc[0];
    const uint32_t lit_type = lh0 & 3u;
    const uint32_t size_fmt = (lh0 >> 2) & 3u;

    size_t lit_hdr_size = 0u;
    size_t regen_size = 0u;
    size_t lit_section_size = 0u;
    const uint8_t* lit_ptr = nullptr;
    bool lit_is_rle = false;
    uint8_t lit_rle_byte = 0u;

    if (lit_type == 0u || lit_type == 1u) {
        // Raw (0) or RLE (1) literals
        if ((size_fmt & 1u) == 0u) {
            lit_hdr_size = 1u;
            regen_size = lh0 >> 3;
        } else if (size_fmt == 1u) {
            if (block_size < 2u) return false;
            lit_hdr_size = 2u;
            regen_size = (abi::rd_le16(bsrc) >> 4) & 0xFFFu;
        } else {
            if (block_size < 3u) return false;
            lit_hdr_size = 3u;
            regen_size = (rd_le24(bsrc) >> 4) & 0xFFFFFu;
        }

        if (regen_size > dst_cap - *dst_pos) return false;

        if (lit_type == 0u) {
            if (lit_hdr_size + regen_size > block_size) return false;
            lit_ptr = bsrc + lit_hdr_size;
            lit_section_size = lit_hdr_size + regen_size;
        } else {
            if (lit_hdr_size + 1u > block_size) return false;
            lit_is_rle = true;
            lit_rle_byte = bsrc[lit_hdr_size];
            lit_section_size = lit_hdr_size + 1u;
        }
    } else {
        // Compressed (2) or Treeless (3) literals
        size_t comp_size = 0u;
        uint32_t num_streams = 4u;
        if (size_fmt == 0u || size_fmt == 1u) {
            if (block_size < 3u) return false;
            lit_hdr_size = 3u;
            const uint32_t v = rd_le24(bsrc);
            regen_size = (v >> 4) & 0x3FFu;
            comp_size = (v >> 14) & 0x3FFu;
            num_streams = (size_fmt == 0u) ? 1u : 4u;
        } else if (size_fmt == 2u) {
            if (block_size < 4u) return false;
            lit_hdr_size = 4u;
            const uint32_t v = abi::rd_le32(bsrc);
            regen_size = (v >> 4) & 0x3FFFu;
            comp_size = (v >> 18) & 0x3FFFu;
        } else {
            if (block_size < 5u) return false;
            lit_hdr_size = 5u;
            const uint64_t v = static_cast<uint64_t>(abi::rd_le32(bsrc)) |
                               (static_cast<uint64_t>(bsrc[4]) << 32);
            regen_size = static_cast<size_t>((v >> 4) & 0x3FFFFu);
            comp_size = static_cast<size_t>((v >> 22) & 0x3FFFFu);
        }

        if (lit_hdr_size + comp_size > block_size) return false;
        if (regen_size > dst_cap - *dst_pos) return false;

        size_t tree_bytes = 0u;
        if (lit_type == 2u) {
            if (!zstd_read_huff_table(bsrc + lit_hdr_size, comp_size, st.huff, &tree_bytes)) {
                return false;
            }
            st.huff_valid = true;
        } else {
            if (!st.huff_valid) return false;
        }

        if (tree_bytes > comp_size) return false;
        const uint8_t* stream_ptr = bsrc + lit_hdr_size + tree_bytes;
        const size_t stream_len = comp_size - tree_bytes;

        // Decode literals in-place into the tail of dst; sequence execution can never
        // overtake unread literals as long as remaining output fits in dst_cap.
        uint8_t* lit_dst = dst + dst_cap - regen_size;

        if (num_streams == 1u) {
            if (!st.huff.decode_stream(stream_ptr, stream_len, lit_dst, regen_size)) return false;
        } else {
            if (stream_len < 6u) return false;
            const size_t s1 = abi::rd_le16(stream_ptr);
            const size_t s2 = abi::rd_le16(stream_ptr + 2u);
            const size_t s3 = abi::rd_le16(stream_ptr + 4u);
            if (6u + s1 + s2 + s3 > stream_len) return false;
            const size_t s4 = stream_len - 6u - s1 - s2 - s3;
            const size_t r1 = (regen_size + 3u) / 4u;
            if (3u * r1 > regen_size) return false;
            const size_t r4 = regen_size - 3u * r1;
            const uint8_t* p1 = stream_ptr + 6u;
            const uint8_t* p2 = p1 + s1;
            const uint8_t* p3 = p2 + s2;
            const uint8_t* p4 = p3 + s3;
            if (!st.huff.decode_stream(p1, s1, lit_dst,            r1)) return false;
            if (!st.huff.decode_stream(p2, s2, lit_dst + r1,       r1)) return false;
            if (!st.huff.decode_stream(p3, s3, lit_dst + 2u * r1,  r1)) return false;
            if (!st.huff.decode_stream(p4, s4, lit_dst + 3u * r1,  r4)) return false;
        }

        lit_ptr = lit_dst;
        lit_section_size = lit_hdr_size + comp_size;
    }

    // 2. Sequences section (RFC 8878 Section 3.1.1.3.2)
    if (lit_section_size >= block_size) return false;
    const uint8_t* ssrc = bsrc + lit_section_size;
    const size_t slen = block_size - lit_section_size;
    size_t spos = 0u;

    uint32_t num_seq = 0u;
    const uint8_t sb0 = ssrc[spos++];
    if (sb0 == 0u) {
        num_seq = 0u;
    } else if (sb0 < 128u) {
        num_seq = sb0;
    } else if (sb0 < 255u) {
        if (spos >= slen) return false;
        num_seq = (static_cast<uint32_t>(sb0 - 128u) << 8) + ssrc[spos++];
    } else {
        if (spos + 2u > slen) return false;
        num_seq = static_cast<uint32_t>(abi::rd_le16(ssrc + spos)) + 0x7F00u;
        spos += 2u;
    }

    auto emit_literals = [&](size_t lit_consumed, size_t count) {
        if (lit_is_rle) {
            for (size_t i = 0u; i < count; ++i) dst[(*dst_pos)++] = lit_rle_byte;
        } else {
            for (size_t i = 0u; i < count; ++i) dst[(*dst_pos)++] = lit_ptr[lit_consumed + i];
        }
    };

    if (num_seq == 0u) {
        if (*dst_pos + regen_size > dst_cap) return false;
        emit_literals(0u, regen_size);
        return true;
    }

    if (spos >= slen) return false;
    const uint8_t modes = ssrc[spos++];
    if ((modes & 3u) != 0u) return false; // reserved bits must be 0
    const uint32_t ll_mode = (modes >> 6) & 3u;
    const uint32_t of_mode = (modes >> 4) & 3u;
    const uint32_t ml_mode = (modes >> 2) & 3u;

    auto load_seq_fse = [&](auto& tbl, bool& valid, uint32_t mode,
                            const int16_t* predef, uint32_t predef_max_sym, uint32_t predef_al,
                            uint32_t max_sym, uint32_t max_al) -> bool {
        if (mode == 0u) {
            if (!tbl.build(predef, predef_max_sym, predef_al)) return false;
            valid = true;
            return true;
        } else if (mode == 1u) {
            if (spos >= slen) return false;
            const uint8_t sym = ssrc[spos++];
            if (sym > max_sym) return false;
            tbl.build_rle(sym);
            valid = true;
            return true;
        } else if (mode == 2u) {
            int16_t counts[64]{};
            uint32_t al = 0u;
            size_t bytes = 0u;
            if (!zstd_read_fse_ncount(ssrc + spos, slen - spos, counts, max_sym, max_al, &al, &bytes)) {
                return false;
            }
            spos += bytes;
            if (!tbl.build(counts, max_sym, al)) return false;
            valid = true;
            return true;
        } else {
            return valid;
        }
    };

    if (!load_seq_fse(st.ll_fse, st.ll_valid, ll_mode, kZstdPredefLL, 35u, 6u, 35u, 9u)) return false;
    if (!load_seq_fse(st.of_fse, st.of_valid, of_mode, kZstdPredefOF, 28u, 5u, 31u, 8u)) return false;
    if (!load_seq_fse(st.ml_fse, st.ml_valid, ml_mode, kZstdPredefML, 52u, 6u, 52u, 9u)) return false;

    if (spos >= slen) return false;
    ZstdRevBitReader rbr{};
    if (!rbr.init(ssrc + spos, slen - spos)) return false;

    uint32_t ll_state = 0u, of_state = 0u, ml_state = 0u;
    if (!rbr.read_bits(st.ll_fse.accuracy_log, &ll_state)) return false;
    if (!rbr.read_bits(st.of_fse.accuracy_log, &of_state)) return false;
    if (!rbr.read_bits(st.ml_fse.accuracy_log, &ml_state)) return false;

    size_t lit_consumed = 0u;

    for (uint32_t seq = 0u; seq < num_seq; ++seq) {
        const ZstdFseEntry le = st.ll_fse.entries[ll_state];
        const ZstdFseEntry oe = st.of_fse.entries[of_state];
        const ZstdFseEntry me = st.ml_fse.entries[ml_state];
        if (le.symbol > 35u || oe.symbol > 31u || me.symbol > 52u) return false;

        // Read extra bits in RFC 8878 order: Offset, Match Length, Literal Length.
        uint32_t of_extra = 0u, ml_extra = 0u, ll_extra = 0u;
        if (!rbr.read_bits(oe.symbol, &of_extra)) return false;
        if (!rbr.read_bits(kZstdMlBits[me.symbol], &ml_extra)) return false;
        if (!rbr.read_bits(kZstdLlBits[le.symbol], &ll_extra)) return false;

        const uint32_t of_val = (1u << oe.symbol) + of_extra;
        const size_t match_len = static_cast<size_t>(kZstdMlBase[me.symbol]) + ml_extra;
        const size_t lit_len = static_cast<size_t>(kZstdLlBase[le.symbol]) + ll_extra;

        // Update FSE states for all sequences except the last: LL, then ML, then OF.
        if (seq + 1u < num_seq) {
            uint32_t b_ll = 0u, b_ml = 0u, b_of = 0u;
            if (!rbr.read_bits(le.num_bits, &b_ll)) return false;
            if (!rbr.read_bits(me.num_bits, &b_ml)) return false;
            if (!rbr.read_bits(oe.num_bits, &b_of)) return false;
            ll_state = le.new_state_base + b_ll;
            ml_state = me.new_state_base + b_ml;
            of_state = oe.new_state_base + b_of;
        }

        // Resolve repeat offsets (RFC 8878 Section 3.1.1.5).
        uint32_t offset = 0u;
        if (of_val > 3u) {
            offset = of_val - 3u;
            st.rep[2] = st.rep[1];
            st.rep[1] = st.rep[0];
            st.rep[0] = offset;
        } else if (lit_len > 0u) {
            if (of_val == 1u) {
                offset = st.rep[0];
            } else if (of_val == 2u) {
                offset = st.rep[1];
                st.rep[1] = st.rep[0];
                st.rep[0] = offset;
            } else {
                offset = st.rep[2];
                st.rep[2] = st.rep[1];
                st.rep[1] = st.rep[0];
                st.rep[0] = offset;
            }
        } else {
            if (of_val == 1u) {
                offset = st.rep[1];
                st.rep[1] = st.rep[0];
                st.rep[0] = offset;
            } else if (of_val == 2u) {
                offset = st.rep[2];
                st.rep[2] = st.rep[1];
                st.rep[1] = st.rep[0];
                st.rep[0] = offset;
            } else {
                if (st.rep[0] <= 1u) return false;
                offset = st.rep[0] - 1u;
                st.rep[2] = st.rep[1];
                st.rep[1] = st.rep[0];
                st.rep[0] = offset;
            }
        }

        // Bounds check guarantees both dst_cap safety and no clobbering of unread in-place literals.
        const size_t remaining_lits = regen_size - lit_consumed;
        if (lit_len > remaining_lits) return false;
        if (remaining_lits > dst_cap - *dst_pos || match_len > dst_cap - *dst_pos - remaining_lits) {
            return false;
        }

        emit_literals(lit_consumed, lit_len);
        lit_consumed += lit_len;

        if (offset == 0u || offset > (*dst_pos - frame_start_dst)) return false;
        for (size_t i = 0u; i < match_len; ++i) {
            dst[*dst_pos] = dst[*dst_pos - offset];
            ++(*dst_pos);
        }
    }

    if (rbr.bit_pos != 0u) return false;

    const size_t trailing_lits = regen_size - lit_consumed;
    if (trailing_lits > dst_cap - *dst_pos) return false;
    emit_literals(lit_consumed, trailing_lits);
    return true;
}

} // namespace detail

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

inline uint64_t xxh64(const uint8_t* data, size_t len) { return detail::xxh64(data, len); }
inline uint32_t adler32(const uint8_t* data, size_t len) { return detail::adler32(data, len); }

// RFC 1951 raw DEFLATE decompressor.
inline bool inflate_raw(const uint8_t* src, size_t src_len,
                        uint8_t* dst, size_t dst_cap, size_t* out_len) {
    if (!src || (!dst && dst_cap > 0u)) return false;
    detail::DeflateBitReader br{src, src_len, 0u, 0u, 0u};
    size_t dst_pos = 0u;
    if (!detail::inflate_raw_stream(br, dst, dst_cap, &dst_pos)) return false;
    if (out_len) *out_len = dst_pos;
    return true;
}

// RFC 1950 zlib (header + DEFLATE + Adler-32) decompressor.
inline bool inflate_zlib(const uint8_t* src, size_t src_len,
                         uint8_t* dst, size_t dst_cap, size_t* out_len) {
    if (!src || (!dst && dst_cap > 0u) || src_len < 6u) return false;
    const uint8_t cmf = src[0];
    const uint8_t flg = src[1];
    if ((cmf & 0x0Fu) != 8u || (cmf >> 4) > 7u) return false;
    if ((((static_cast<uint16_t>(cmf) << 8) | flg) % 31u) != 0u) return false;
    if ((flg & 0x20u) != 0u) return false; // preset dictionary unsupported

    detail::DeflateBitReader br{src + 2u, src_len - 2u, 0u, 0u, 0u};
    size_t dst_pos = 0u;
    if (!detail::inflate_raw_stream(br, dst, dst_cap, &dst_pos)) return false;

    br.align_byte();
    if (br.pos + 4u > br.len) return false;
    const uint32_t expected = abi::rd_be32(br.src + br.pos);
    if (detail::adler32(dst, dst_pos) != expected) return false;

    if (out_len) *out_len = dst_pos;
    return true;
}

// Standard LZ4 raw block decompressor.
inline bool decompress_lz4_block(const uint8_t* src, size_t src_len,
                                 uint8_t* dst, size_t dst_cap, size_t* out_len) {
    if ((!src && src_len > 0u) || (!dst && dst_cap > 0u)) return false;
    size_t sp = 0u;
    size_t dp = 0u;

    while (sp < src_len) {
        const uint8_t token = src[sp++];
        size_t lit_len = token >> 4;
        if (lit_len == 15u) {
            for (;;) {
                if (sp >= src_len) return false;
                const uint8_t b = src[sp++];
                if (b > src_len - sp - lit_len && lit_len > src_len - sp) return false;
                lit_len += b;
                if (b != 255u) break;
                if (lit_len > src_len - sp) return false;
            }
        }
        if (lit_len > src_len - sp || lit_len > dst_cap - dp) return false;
        for (size_t i = 0u; i < lit_len; ++i) dst[dp++] = src[sp++];

        if (sp == src_len) break; // last sequence has no match

        if (src_len - sp < 2u) return false;
        const uint16_t offset = abi::rd_le16(src + sp);
        sp += 2u;
        if (offset == 0u || offset > dp) return false;

        size_t match_len = (token & 0x0Fu) + 4u;
        if ((token & 0x0Fu) == 15u) {
            for (;;) {
                if (sp >= src_len) return false;
                const uint8_t b = src[sp++];
                if (b > dst_cap - dp || match_len > dst_cap - dp - b) return false;
                match_len += b;
                if (b != 255u) break;
            }
        }
        if (match_len > dst_cap - dp) return false;
        for (size_t i = 0u; i < match_len; ++i) {
            dst[dp] = dst[dp - offset];
            ++dp;
        }
    }

    if (out_len) *out_len = dp;
    return true;
}

// Standard LZO1X safe decompressor (compatible with liblzo2, Linux lzo1x, btrfs, and SquashFS).
inline bool decompress_lzo1x(const uint8_t* src, size_t src_len,
                             uint8_t* dst, size_t dst_cap, size_t* out_len) {
    if ((!src && src_len > 0u) || (!dst && dst_cap > 0u) || src_len == 0u) return false;
    size_t ip = 0u, op = 0u;
    auto read_ext = [&](size_t base, size_t* out) -> bool {
        size_t acc = base;
        while (ip < src_len && src[ip] == 0u) {
            if (acc > SIZE_MAX - 255u) return false;
            acc += 255u;
            ++ip;
        }
        if (ip >= src_len) return false;
        const size_t b = src[ip++];
        if (acc > SIZE_MAX - b) return false;
        *out = acc + b;
        return true;
    };
    auto copy_lit = [&](size_t n) -> bool {
        if (n > src_len - ip || n > dst_cap - op) return false;
        for (size_t i = 0u; i < n; ++i) dst[op++] = src[ip++];
        return true;
    };
    auto copy_match = [&](size_t off, size_t len) -> bool {
        if (off == 0u || off > op || len > dst_cap - op) return false;
        for (size_t i = 0u; i < len; ++i) {
            dst[op] = dst[op - off];
            ++op;
        }
        return true;
    };

    uint32_t t = 0u;
    bool have_t = false;
    bool after_long_lit = false;

    if (src[0] > 17u) {
        t = src[ip++] - 17u;
        if (!copy_lit(t)) return false;
        if (t < 4u) {
            if (ip >= src_len) return false;
            t = src[ip++];
            have_t = true;
        } else {
            after_long_lit = true;
        }
    } else if (src[0] == 17u && src_len >= 2u && src[1] != 0u) {
        return false; // LZO-RLE bitstream_version != 0 unsupported
    }

    for (;;) {
        if (!have_t) {
            if (ip >= src_len) return false;
            t = src[ip++];
            if (t < 16u) {
                if (after_long_lit) {
                    // M1 after >= 4 literals: 3-byte match at offset 2049..3072
                    if (ip >= src_len) return false;
                    const size_t off = 1u + 0x0800u + (t >> 2) + (static_cast<size_t>(src[ip++]) << 2);
                    if (!copy_match(off, 3u)) return false;
                    const size_t trail = t & 3u;
                    after_long_lit = false;
                    if (trail == 0u) continue;
                    if (!copy_lit(trail)) return false;
                    if (ip >= src_len) return false;
                    t = src[ip++];
                } else {
                    size_t lit = t;
                    if (lit == 0u && !read_ext(15u, &lit)) return false;
                    if (lit > SIZE_MAX - 3u || !copy_lit(lit + 3u)) return false;
                    after_long_lit = true;
                    continue;
                }
            } else {
                after_long_lit = false;
            }
        }
        have_t = false;
        after_long_lit = false;

        for (;;) {
            size_t off = 0u, mlen = 0u, trail = 0u;
            if (t >= 64u) {
                if (ip >= src_len) return false;
                off = 1u + ((t >> 2) & 7u) + (static_cast<size_t>(src[ip++]) << 3);
                mlen = (t >> 5) + 1u;
                trail = t & 3u;
            } else if (t >= 32u) {
                mlen = t & 31u;
                if (mlen == 0u && !read_ext(31u, &mlen)) return false;
                if (mlen > SIZE_MAX - 2u || src_len - ip < 2u) return false;
                mlen += 2u;
                const uint16_t next = abi::rd_le16(src + ip);
                ip += 2u;
                off = 1u + (next >> 2);
                trail = next & 3u;
            } else if (t >= 16u) {
                const size_t hi = static_cast<size_t>(t & 8u) << 11;
                mlen = t & 7u;
                if (mlen == 0u && !read_ext(7u, &mlen)) return false;
                if (mlen > SIZE_MAX - 2u || src_len - ip < 2u) return false;
                mlen += 2u;
                const uint16_t next = abi::rd_le16(src + ip);
                ip += 2u;
                const size_t raw_off = hi + (next >> 2);
                if (raw_off == 0u) {
                    if (mlen != 3u || (next & 3u) != 0u || ip != src_len) return false;
                    if (out_len) *out_len = op;
                    return true;
                }
                off = raw_off + 0x4000u;
                trail = next & 3u;
            } else {
                if (ip >= src_len) return false;
                off = 1u + (t >> 2) + (static_cast<size_t>(src[ip++]) << 2);
                mlen = 2u;
                trail = t & 3u;
            }

            if (!copy_match(off, mlen)) return false;
            if (trail == 0u) break;
            if (!copy_lit(trail)) return false;
            if (ip >= src_len) return false;
            t = src[ip++];
        }
    }
}

// RFC 8878 Zstandard frame decompressor (supports skippable & concatenated frames).
// With one_frame, what follows the first frame is ignored, as the padding of btrfs extents.
inline bool decompress_zstd(const uint8_t* src, size_t src_len,
                            uint8_t* dst, size_t dst_cap, size_t* out_len, bool one_frame = false) {
    if (!src || (!dst && dst_cap > 0u) || src_len < 4u) return false;

    static constexpr uint32_t kZstdMagic          = 0xFD2FB528u;
    static constexpr uint32_t kSkippableMagicMask = 0xFFFFFFF0u;
    static constexpr uint32_t kSkippableMagicBase = 0x184D2A50u;
    static constexpr uint32_t kMaxBlockSize       = 131072u; // 128 KiB

    size_t pos = 0u;
    size_t dst_pos = 0u;
    detail::ZstdFrameState st{};

    while (pos < src_len) {
        if (src_len - pos < 4u) return false;
        const uint32_t magic = abi::rd_le32(src + pos);
        pos += 4u;

        if ((magic & kSkippableMagicMask) == kSkippableMagicBase) {
            if (src_len - pos < 4u) return false;
            const uint32_t skip_len = abi::rd_le32(src + pos);
            pos += 4u;
            if (skip_len > src_len - pos) return false;
            pos += skip_len;
            continue;
        }

        if (magic != kZstdMagic) return false;

        // Frame Header (RFC 8878 Section 3.1.1.1)
        if (pos >= src_len) return false;
        const uint8_t fhd = src[pos++];
        const uint32_t fcs_flag       = (fhd >> 6) & 3u;
        const bool     single_segment = ((fhd >> 5) & 1u) != 0u;
        if (((fhd >> 3) & 3u) != 0u) return false; // unused/reserved bits must be 0
        const bool     has_checksum   = ((fhd >> 2) & 1u) != 0u;
        const uint32_t did_flag       = fhd & 3u;

        if (!single_segment) {
            if (pos >= src_len) return false;
            ++pos; // window descriptor (validated implicitly by dst_cap / frame_start_dst)
        }

        static constexpr uint8_t kDidBytes[4] = {0, 1, 2, 4};
        const size_t did_len = kDidBytes[did_flag];
        if (did_len > src_len - pos) return false;
        uint32_t dict_id = 0u;
        if (did_len == 1u) dict_id = src[pos];
        else if (did_len == 2u) dict_id = abi::rd_le16(src + pos);
        else if (did_len == 4u) dict_id = abi::rd_le32(src + pos);
        pos += did_len;
        if (dict_id != 0u) return false; // external dictionaries unsupported

        bool has_fcs = false;
        uint64_t fcs = 0u;
        if (fcs_flag == 0u) {
            if (single_segment) {
                if (pos >= src_len) return false;
                fcs = src[pos++];
                has_fcs = true;
            }
        } else if (fcs_flag == 1u) {
            if (src_len - pos < 2u) return false;
            fcs = static_cast<uint64_t>(abi::rd_le16(src + pos)) + 256u;
            pos += 2u;
            has_fcs = true;
        } else if (fcs_flag == 2u) {
            if (src_len - pos < 4u) return false;
            fcs = abi::rd_le32(src + pos);
            pos += 4u;
            has_fcs = true;
        } else {
            if (src_len - pos < 8u) return false;
            fcs = abi::rd_le64(src + pos);
            pos += 8u;
            has_fcs = true;
        }

        if (has_fcs && fcs > static_cast<uint64_t>(dst_cap - dst_pos)) return false;

        st.reset();
        const size_t frame_start_dst = dst_pos;

        // Data Blocks (RFC 8878 Section 3.1.1.2)
        for (;;) {
            if (src_len - pos < 3u) return false;
            const uint32_t bh = detail::rd_le24(src + pos);
            pos += 3u;

            const bool     last_block = (bh & 1u) != 0u;
            const uint32_t block_type = (bh >> 1) & 3u;
            const uint32_t block_size = bh >> 3;

            if (block_type == 0u) {
                // Raw_Block
                if (block_size > kMaxBlockSize) return false;
                if (block_size > src_len - pos || block_size > dst_cap - dst_pos) return false;
                for (uint32_t i = 0u; i < block_size; ++i) dst[dst_pos++] = src[pos++];
            } else if (block_type == 1u) {
                // RLE_Block
                if (block_size > kMaxBlockSize) return false;
                if (pos >= src_len || block_size > dst_cap - dst_pos) return false;
                const uint8_t b = src[pos++];
                for (uint32_t i = 0u; i < block_size; ++i) dst[dst_pos++] = b;
            } else if (block_type == 2u) {
                // Compressed_Block
                if (block_size > kMaxBlockSize || block_size > src_len - pos) return false;
                if (!detail::zstd_decode_compressed_block(src + pos, block_size,
                                                          dst, dst_cap, frame_start_dst,
                                                          &dst_pos, st)) {
                    return false;
                }
                pos += block_size;
            } else {
                return false;
            }

            if (last_block) break;
        }

        const size_t frame_out_len = dst_pos - frame_start_dst;
        if (has_fcs && frame_out_len != fcs) return false;

        if (has_checksum) {
            if (src_len - pos < 4u) return false;
            const uint32_t expected = abi::rd_le32(src + pos);
            pos += 4u;
            const uint32_t actual = static_cast<uint32_t>(
                detail::xxh64(dst + frame_start_dst, frame_out_len) & 0xFFFFFFFFULL);
            if (actual != expected) return false;
        }
        if (one_frame) break;
    }

    if (out_len) *out_len = dst_pos;
    return true;
}

// Standard LZ4 raw block decompressor (bounds-checked, supports overlapping RLE matches).
inline bool decompress_lz4(const uint8_t* src, size_t src_len, uint8_t* dst, size_t dst_cap, size_t* out_len) {
    if ((!src && src_len) || (!dst && dst_cap)) return false;
    size_t sp = 0u, dp = 0u;
    while (sp < src_len) {
        const uint8_t tok = src[sp++];
        size_t lit_len = static_cast<size_t>(tok >> 4);
        if (lit_len == 15u) {
            uint8_t s = 0u;
            do {
                if (sp >= src_len) return false;
                s = src[sp++];
                if (lit_len > dst_cap - dp) return false;
                lit_len += s;
            } while (s == 255u);
        }
        if (lit_len > src_len - sp || lit_len > dst_cap - dp) return false;
        if (lit_len) {
            __builtin_memcpy(dst + dp, src + sp, lit_len);
            sp += lit_len;
            dp += lit_len;
        }
        if (sp == src_len) break; // final sequence ends after literals
        if (src_len - sp < 2u) return false;
        const size_t offset = abi::rd_le16(src + sp);
        sp += 2u;
        if (offset == 0u || offset > dp) return false;

        size_t match_len = static_cast<size_t>(tok & 0x0Fu) + 4u;
        if ((tok & 0x0Fu) == 15u) {
            uint8_t s = 0u;
            do {
                if (sp >= src_len) return false;
                s = src[sp++];
                if (match_len > dst_cap - dp) return false;
                match_len += s;
            } while (s == 255u);
        }
        if (match_len > dst_cap - dp) return false;
        const size_t ref = dp - offset;
        if (offset >= 8u) {
            size_t i = 0u;
            for (; i + 8u <= match_len; i += 8u) __builtin_memcpy(dst + dp + i, dst + ref + i, 8u);
            for (; i < match_len; ++i) dst[dp + i] = dst[ref + i];
        } else {
            for (size_t i = 0u; i < match_len; ++i) dst[dp + i] = dst[ref + i];
        }
        dp += match_len;
    }
    if (out_len) *out_len = dp;
    return true;
}

} // namespace usr
