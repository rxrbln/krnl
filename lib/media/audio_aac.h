// Native ISO/IEC 14496-3 AAC-LC audio decoder (ADTS & MP4 AudioSpecificConfig, zero external deps)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/jit.h"
#include "media/types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media {

namespace aac_detail {

constexpr float kPi = 3.14159265358979323846f;
constexpr double kPiD = 3.14159265358979323846;

constexpr uint32_t kSampleRates[16] = {
    96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050,
    16000, 12000, 11025, 8000, 7350, 0, 0, 0
};

// Map arbitrary sample rate to ISO/IEC 14496-3 Table 4.109 frequency index (0..11)
inline uint8_t sample_rate_index(uint32_t sr) {
    if (sr >= 92017u) return 0;  // 96000
    if (sr >= 75132u) return 1;  // 88200
    if (sr >= 55426u) return 2;  // 64000
    if (sr >= 46009u) return 3;  // 48000
    if (sr >= 37566u) return 4;  // 44100
    if (sr >= 27713u) return 5;  // 32000
    if (sr >= 23004u) return 6;  // 24000
    if (sr >= 18783u) return 7;  // 22050
    if (sr >= 13856u) return 8;  // 16000
    if (sr >= 11502u) return 9;  // 12000
    if (sr >= 9391u)  return 10; // 11025
    return 11;                   // 8000
}

// Exact ISO/IEC 14496-3 Tables 4.110..4.122 scale factor band offset tables
struct SfbTable {
    uint8_t num_sfb;
    uint16_t offsets[52];
};

inline SfbTable get_sfb_long(uint32_t sr) {
    static constexpr uint8_t kW96[41] = {
        4,4,4,4,4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8, 12,12,12,12,12, 16,16, 24,28,36,44,
        64,64,64,64,64,64,64,64,64,64,64
    };
    static constexpr uint8_t kW64[47] = {
        4,4,4,4,4,4,4,4,4,4,4,4,4,4, 8,8,8,8, 12,12,12, 16,16,16, 20, 24,24, 28,36,
        40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40
    };
    static constexpr uint8_t kW48[49] = {
        4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8,8,8, 12,12,12,12, 16,16, 20,20, 24,24, 28,28,
        32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,96
    };
    static constexpr uint8_t kW32[51] = {
        4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8,8,8, 12,12,12,12, 16,16, 20,20, 24,24, 28,28,
        32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32
    };
    static constexpr uint8_t kW24[47] = {
        4,4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8,8,8,8,8,8, 12,12,12,12, 16,16,16, 20,20,
        24,24, 28,28, 32,36,36,40,44,48,52,52, 64,64,64,64,64
    };
    static constexpr uint8_t kW16[43] = {
        8,8,8,8,8,8,8,8,8,8,8, 12,12,12,12,12,12,12,12,12, 16,16,16,16, 20,20,20,
        24,24, 28,28, 32,36,40,40,44,48,52,56,60, 64,64,64
    };
    static constexpr uint8_t kW8[40] = {
        12,12,12,12,12,12,12,12,12,12,12,12,12, 16,16,16,16,16,16,16, 20,20,20,20,
        24,24,24, 28,28, 32,36,36,40,44,48,52,56,60,64,80
    };
    const uint8_t* w = kW48;
    uint8_t n = 49;
    switch (sample_rate_index(sr)) {
    case 0: case 1:          w = kW96; n = 41; break;
    case 2:                  w = kW64; n = 47; break;
    case 3: case 4:          w = kW48; n = 49; break;
    case 5:                  w = kW32; n = 51; break;
    case 6: case 7:          w = kW24; n = 47; break;
    case 8: case 9: case 10: w = kW16; n = 43; break;
    default:                 w = kW8;  n = 40; break;
    }
    SfbTable t{};
    t.num_sfb = n;
    uint16_t acc = 0;
    for (uint8_t i = 0; i < n; ++i) {
        t.offsets[i] = acc;
        acc = static_cast<uint16_t>(std::min<uint32_t>(1024u, acc + w[i]));
    }
    t.offsets[n] = 1024;
    return t;
}

inline SfbTable get_sfb_short(uint32_t sr) {
    static constexpr uint8_t kS96[12] = {4,4,4,4,4,4, 8,8,8, 16,28,36};
    static constexpr uint8_t kS48[14] = {4,4,4,4,4, 8,8,8, 12,12,12, 16,16,16};
    static constexpr uint8_t kS24[15] = {4,4,4,4,4,4,4, 8,8,8, 12,12, 16,16, 20};
    static constexpr uint8_t kS16[15] = {4,4,4,4,4,4,4,4, 8,8, 12,12, 16, 20,20};
    static constexpr uint8_t kS8[15]  = {4,4,4,4,4,4,4, 8,8,8,8, 12, 16, 20,20};
    const uint8_t* w = kS48;
    uint8_t n = 14;
    switch (sample_rate_index(sr)) {
    case 0: case 1: case 2:  w = kS96; n = 12; break;
    case 3: case 4: case 5:  w = kS48; n = 14; break;
    case 6: case 7:          w = kS24; n = 15; break;
    case 8: case 9: case 10: w = kS16; n = 15; break;
    default:                 w = kS8;  n = 15; break;
    }
    SfbTable t{};
    t.num_sfb = n;
    uint16_t acc = 0;
    for (uint8_t i = 0; i < n; ++i) {
        t.offsets[i] = acc;
        acc = static_cast<uint16_t>(std::min<uint32_t>(128u, acc + w[i]));
    }
    t.offsets[n] = 128;
    return t;
}

// ISO/IEC 14496-3 Table 4.132 tns_max_bands for AAC-LC
inline uint8_t get_tns_max_bands(uint32_t sr, bool is_short) {
    static constexpr uint8_t kLong[12]  = {31, 31, 34, 40, 42, 51, 46, 46, 42, 42, 42, 39};
    static constexpr uint8_t kShort[12] = { 9,  9, 10, 14, 14, 14, 14, 14, 14, 14, 14, 14};
    uint8_t idx = sample_rate_index(sr);
    return is_short ? kShort[idx] : kLong[idx];
}

class BitReader {
public:
    BitReader(const uint8_t* data, size_t len)
        : data_(data), byte_len_(len), total_bits_(len * 8u) {}

    size_t bits_left() const { return (pos_ <= total_bits_) ? (total_bits_ - pos_) : 0; }
    size_t bit_pos() const { return pos_; }

    uint32_t peek(unsigned n) const {
        if (n == 0 || n > 32u) return 0;
        const size_t byte_pos = pos_ >> 3;
        const unsigned bit_off = static_cast<unsigned>(pos_ & 7u);
        if (byte_pos + 5u <= byte_len_) {
            uint64_t w = (static_cast<uint64_t>(data_[byte_pos]) << 32) |
                         (static_cast<uint64_t>(data_[byte_pos + 1]) << 24) |
                         (static_cast<uint64_t>(data_[byte_pos + 2]) << 16) |
                         (static_cast<uint64_t>(data_[byte_pos + 3]) << 8) |
                         static_cast<uint64_t>(data_[byte_pos + 4]);
            w <<= bit_off;
            const uint32_t mask = (n == 32u) ? 0xFFFFFFFFu : ((1u << n) - 1u);
            return static_cast<uint32_t>((w >> (40u - n)) & mask);
        }
        uint32_t v = 0;
        size_t p = pos_;
        for (unsigned i = 0; i < n; ++i) {
            v <<= 1;
            if (p < total_bits_) {
                v |= (data_[p >> 3] >> (7u - (p & 7u))) & 1u;
                ++p;
            }
        }
        return v;
    }

    uint32_t read(unsigned n) {
        uint32_t v = peek(n);
        skip(n);
        return v;
    }

    void skip(size_t n) {
        pos_ = (n >= bits_left()) ? total_bits_ : (pos_ + n);
    }

    void byte_align() {
        const size_t aligned = (pos_ + 7u) & ~size_t(7);
        pos_ = std::min(total_bits_, aligned);
    }

private:
    const uint8_t* data_ = nullptr;
    size_t byte_len_ = 0;
    size_t total_bits_ = 0;
    size_t pos_ = 0;
};

// Multi-level O(1) prefix-LUT Huffman table (preserves `entries` for test/encoder introspection)
struct HuffTable {
    struct Entry { uint32_t code; uint8_t len; int16_t sym; };
    struct LutSlot {
        int16_t val = 0;      // leaf: decoded symbol; branch: uint16_t subtable base offset
        uint8_t len = 0;      // leaf: bit length (1..8); branch: 0
        uint8_t sub_bits = 0; // branch: subtable bit width (1..8); leaf: 0
    };

    static constexpr uint8_t kRootBits = 8;

    std::vector<Entry> entries;
    std::vector<LutSlot> lut;
    uint8_t max_len = 0;
    uint8_t root_bits = 0;

    void build_from_codes(const uint16_t* codes, const uint8_t* lengths, size_t count, int16_t sym_offset = 0) {
        entries.clear();
        entries.reserve(count);
        max_len = 0;
        for (size_t i = 0; i < count; ++i) {
            uint8_t l = lengths[i];
            if (l > 0 && l <= 20) {
                entries.push_back(Entry{codes[i], l, static_cast<int16_t>(static_cast<int>(i) + sym_offset)});
                if (l > max_len) max_len = l;
            }
        }
        finalize();
    }

    void build_from_codes32(const uint32_t* codes, const uint8_t* lengths, size_t count, int16_t sym_offset = 0) {
        entries.clear();
        entries.reserve(count);
        max_len = 0;
        for (size_t i = 0; i < count; ++i) {
            uint8_t l = lengths[i];
            if (l > 0 && l <= 20) {
                entries.push_back(Entry{codes[i], l, static_cast<int16_t>(static_cast<int>(i) + sym_offset)});
                if (l > max_len) max_len = l;
            }
        }
        finalize();
    }

    void build_from_lengths(const uint8_t* lengths, size_t count, int16_t sym_offset = 0) {
        entries.clear();
        uint32_t bl_count[21]{};
        max_len = 0;
        for (size_t i = 0; i < count; ++i) {
            if (lengths[i] > 0 && lengths[i] <= 20) {
                bl_count[lengths[i]]++;
                if (lengths[i] > max_len) max_len = lengths[i];
            }
        }
        uint32_t next_code[21]{};
        uint32_t code = 0;
        for (uint8_t b = 1; b <= max_len; ++b) {
            code = (code + bl_count[b - 1]) << 1;
            next_code[b] = code;
        }
        entries.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            uint8_t l = lengths[i];
            if (l > 0 && l <= 20) {
                entries.push_back(Entry{next_code[l]++, l, static_cast<int16_t>(static_cast<int>(i) + sym_offset)});
            }
        }
        finalize();
    }

    int16_t decode(BitReader& br) const {
        if (lut.empty() || root_bits == 0) return 0;
        size_t base = 0;
        uint8_t bits = root_bits;
        for (int level = 0; level < 4; ++level) {
            const uint32_t idx = br.peek(bits);
            const LutSlot& s = lut[base + idx];
            if (s.len > 0) {
                br.skip(s.len);
                return s.val;
            }
            if (s.sub_bits == 0) {
                br.skip(1);
                return 0;
            }
            br.skip(bits);
            base = static_cast<uint16_t>(s.val);
            bits = s.sub_bits;
        }
        return 0;
    }

private:
    void build_level(size_t base, uint8_t bits, uint32_t prefix, uint8_t prefix_len) {
        const size_t nslots = size_t(1) << bits;
        // Collect entries matching `prefix` of length `prefix_len`
        std::vector<uint8_t> sub_max(nslots, 0);
        for (const auto& e : entries) {
            if (e.len <= prefix_len) continue;
            if (prefix_len > 0 && (e.code >> (e.len - prefix_len)) != prefix) continue;
            const uint8_t rem = static_cast<uint8_t>(e.len - prefix_len);
            const uint32_t suffix = e.code & ((uint32_t(1) << rem) - 1u);
            if (rem <= bits) {
                const uint32_t shift = bits - rem;
                const uint32_t start = suffix << shift;
                const uint32_t fill = uint32_t(1) << shift;
                for (uint32_t j = 0; j < fill; ++j) {
                    lut[base + start + j] = LutSlot{e.sym, rem, 0};
                }
            } else {
                const uint32_t idx = suffix >> (rem - bits);
                const uint8_t extra = static_cast<uint8_t>(rem - bits);
                if (extra > sub_max[idx]) sub_max[idx] = extra;
            }
        }
        for (size_t i = 0; i < nslots; ++i) {
            if (sub_max[i] > 0) {
                const uint8_t sb = std::min<uint8_t>(kRootBits, sub_max[i]);
                const size_t child_base = lut.size();
                lut.resize(child_base + (size_t(1) << sb));
                lut[base + i] = LutSlot{static_cast<int16_t>(static_cast<uint16_t>(child_base)), 0, sb};
                const uint32_t child_prefix = (prefix << bits) | static_cast<uint32_t>(i);
                build_level(child_base, sb, child_prefix, static_cast<uint8_t>(prefix_len + bits));
            }
        }
    }

    void finalize() {
        std::sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) {
            return (a.len != b.len) ? (a.len < b.len) : (a.code < b.code);
        });
        lut.clear();
        if (entries.empty() || max_len == 0) { root_bits = 0; return; }
        root_bits = std::min<uint8_t>(kRootBits, max_len);
        lut.resize(size_t(1) << root_bits);
        build_level(0, root_bits, 0, 0);
    }
};

// Exact ISO/IEC 14496-3 Table 4.A.1 Scale Factor Huffman Codebook (121 entries, deltas -60..+60)
inline const HuffTable& sf_huff_table() {
    static HuffTable tbl;
    if (tbl.entries.empty()) {
        static constexpr uint8_t kSfLens[121] = {
            18,18,18,18,19,19,19,19,19,19,19,19,19,19,19,19,
            19,19,19,18,19,18,17,17,16,17,16,16,16,16,15,15,
            14,14,14,14,14,14,13,13,12,12,12,11,12,11,10,10,
            10, 9, 9, 8, 8, 8, 7, 6, 6, 5, 4, 3, 1, 4, 4, 5,
             6, 6, 7, 7, 8, 8, 9, 9,10,10,10,11,11,11,11,12,
            12,13,13,13,14,14,16,15,16,15,18,19,19,19,19,19,
            19,19,19,19,19,19,19,19,19,19,19,19,19,19,19,19,
            19,19,19,19,19,19,19,19,19
        };
        static constexpr uint32_t kSfCodes[121] = {
            0x3ffe8,0x3ffe6,0x3ffe7,0x3ffe5,0x7fff5,0x7fff1,0x7ffed,0x7fff6,0x7ffee,0x7ffef,
            0x7fff0,0x7fffc,0x7fffd,0x7ffff,0x7fffe,0x7fff7,0x7fff8,0x7fffb,0x7fff9,0x3ffe4,
            0x7fffa,0x3ffe3,0x1ffef,0x1fff0,0x0fff5,0x1ffee,0x0fff2,0x0fff3,0x0fff4,0x0fff1,
            0x07ff6,0x07ff7,0x03ff9,0x03ff5,0x03ff7,0x03ff3,0x03ff6,0x03ff2,0x01ff7,0x01ff5,
            0x00ff9,0x00ff7,0x00ff6,0x007f9,0x00ff4,0x007f8,0x003f9,0x003f7,0x003f5,0x001f8,
            0x001f7,0x000fa,0x000f8,0x000f6,0x00079,0x0003a,0x00038,0x0001a,0x0000b,0x00004,
            0x00000,0x0000a,0x0000c,0x0001b,0x00039,0x0003b,0x00078,0x0007a,0x000f7,0x000f9,
            0x001f6,0x001f9,0x003f4,0x003f6,0x003f8,0x007f5,0x007f4,0x007f6,0x007f7,0x00ff5,
            0x00ff8,0x01ff4,0x01ff6,0x01ff8,0x03ff8,0x03ff4,0x0fff0,0x07ff4,0x0fff6,0x07ff5,
            0x3ffe2,0x7ffd9,0x7ffda,0x7ffdb,0x7ffdc,0x7ffdd,0x7ffde,0x7ffd8,0x7ffd2,0x7ffd3,
            0x7ffd4,0x7ffd5,0x7ffd6,0x7fff2,0x7ffdf,0x7ffe7,0x7ffe8,0x7ffe9,0x7ffea,0x7ffeb,
            0x7ffe6,0x7ffe0,0x7ffe1,0x7ffe2,0x7ffe3,0x7ffe4,0x7ffe5,0x7ffd7,0x7ffec,0x7fff4,
            0x7fff3
        };
        tbl.build_from_codes32(kSfCodes, kSfLens, 121, -60);
    }
    return tbl;
}

// Codebook metadata per ISO/IEC 14496-3 Tables 4.A.2..4.A.12
struct SpectralCbInfo {
    uint8_t dim;      // 4 (CB 1..4) or 2 (CB 5..11)
    uint8_t lav;      // max absolute value (1,2,4,7,12,16)
    bool is_signed;   // true for CB 1,2,5,6; false for CB 3,4,7,8,9,10,11
};

inline SpectralCbInfo cb_info(uint8_t cb) {
    switch (cb) {
    case 1:  return {4, 1, true};
    case 2:  return {4, 1, true};
    case 3:  return {4, 2, false};
    case 4:  return {4, 2, false};
    case 5:  return {2, 4, true};
    case 6:  return {2, 4, true};
    case 7:  return {2, 7, false};
    case 8:  return {2, 7, false};
    case 9:  return {2, 12, false};
    case 10: return {2, 12, false};
    case 11: return {2, 16, false};
    default: return {2, 0, true};
    }
}

// Exact ISO/IEC 14496-3 Tables 4.A.2..4.A.12 Spectral Huffman Codebooks 1..11
inline const HuffTable& spectral_huff_table(uint8_t cb) {
    static HuffTable tables[12];
    if (cb < 1 || cb > 11) return tables[0];
    if (!tables[cb].entries.empty()) return tables[cb];

    static constexpr uint8_t kCb1Lens[81] = {
        11, 9,11,10, 7,10,11, 9,11,10, 7,10, 7, 5, 7, 9,
         7,10,11, 9,11, 9, 7, 9,11, 9,11, 9, 7, 9, 7, 5,
         7, 9, 7, 9, 7, 5, 7, 5, 1, 5, 7, 5, 7, 9, 7, 9,
         7, 5, 7, 9, 7, 9,11, 9,11, 9, 7, 9,11, 9,11,10,
         7, 9, 7, 5, 7, 9, 7,10,11, 9,11,10, 7, 9,11, 9,
        11
    };
    static constexpr uint16_t kCb1Codes[81] = {
        0x07f8,0x01f1,0x07fd,0x03f5,0x0068,0x03f0,0x07f7,0x01ec,0x07f5,0x03f1,0x0072,0x03f4,
        0x0074,0x0011,0x0076,0x01eb,0x006c,0x03f6,0x07fc,0x01e1,0x07f1,0x01f0,0x0061,0x01f6,
        0x07f2,0x01ea,0x07fb,0x01f2,0x0069,0x01ed,0x0077,0x0017,0x006f,0x01e6,0x0064,0x01e5,
        0x0067,0x0015,0x0062,0x0012,0x0000,0x0014,0x0065,0x0016,0x006d,0x01e9,0x0063,0x01e4,
        0x006b,0x0013,0x0071,0x01e3,0x0070,0x01f3,0x07fe,0x01e7,0x07f3,0x01ef,0x0060,0x01ee,
        0x07f0,0x01e2,0x07fa,0x03f3,0x006a,0x01e8,0x0075,0x0010,0x0073,0x01f4,0x006e,0x03f7,
        0x07f6,0x01e0,0x07f9,0x03f2,0x0066,0x01f5,0x07ff,0x01f7,0x07f4
    };
    static constexpr uint8_t kCb2Lens[81] = {
         9, 7, 9, 8, 6, 8, 9, 8, 9, 8, 6, 7, 6, 5, 6, 7,
         6, 8, 9, 7, 8, 8, 6, 8, 9, 7, 9, 8, 6, 7, 6, 5,
         6, 7, 6, 8, 6, 5, 6, 5, 3, 5, 6, 5, 6, 8, 6, 7,
         6, 5, 6, 8, 6, 8, 9, 7, 9, 8, 6, 8, 8, 7, 9, 8,
         6, 7, 6, 4, 6, 8, 6, 7, 9, 7, 9, 7, 6, 8, 9, 7,
         9
    };
    static constexpr uint16_t kCb2Codes[81] = {
        0x01f3,0x006f,0x01fd,0x00eb,0x0023,0x00ea,0x01f7,0x00e8,0x01fa,0x00f2,0x002d,0x0070,
        0x0020,0x0006,0x002b,0x006e,0x0028,0x00e9,0x01f9,0x0066,0x00f8,0x00e7,0x001b,0x00f1,
        0x01f4,0x006b,0x01f5,0x00ec,0x002a,0x006c,0x002c,0x000a,0x0027,0x0067,0x001a,0x00f5,
        0x0024,0x0008,0x001f,0x0009,0x0000,0x0007,0x001d,0x000b,0x0030,0x00ef,0x001c,0x0064,
        0x001e,0x000c,0x0029,0x00f3,0x002f,0x00f0,0x01fc,0x0071,0x01f2,0x00f4,0x0021,0x00e6,
        0x00f7,0x0068,0x01f8,0x00ee,0x0022,0x0065,0x0031,0x0002,0x0026,0x00ed,0x0025,0x006a,
        0x01fb,0x0072,0x01fe,0x0069,0x002e,0x00f6,0x01ff,0x006d,0x01f6
    };
    static constexpr uint8_t kCb3Lens[81] = {
         1, 4, 8, 4, 5, 8, 9, 9,10, 4, 6, 9, 6, 6, 9, 9,
         9,10, 9,10,13, 9, 9,11,11,10,12, 4, 6,10, 6, 7,
        10,10,10,12, 5, 7,11, 6, 7,10, 9, 9,11, 9,10,13,
         8, 9,12,10,11,12, 8,10,15, 9,11,15,13,14,16, 8,
        10,14, 9,10,14,12,12,15,11,12,16,10,11,15,12,12,
        15
    };
    static constexpr uint16_t kCb3Codes[81] = {
        0x0000,0x0009,0x00ef,0x000b,0x0019,0x00f0,0x01eb,0x01e6,0x03f2,0x000a,0x0035,0x01ef,
        0x0034,0x0037,0x01e9,0x01ed,0x01e7,0x03f3,0x01ee,0x03ed,0x1ffa,0x01ec,0x01f2,0x07f9,
        0x07f8,0x03f8,0x0ff8,0x0008,0x0038,0x03f6,0x0036,0x0075,0x03f1,0x03eb,0x03ec,0x0ff4,
        0x0018,0x0076,0x07f4,0x0039,0x0074,0x03ef,0x01f3,0x01f4,0x07f6,0x01e8,0x03ea,0x1ffc,
        0x00f2,0x01f1,0x0ffb,0x03f5,0x07f3,0x0ffc,0x00ee,0x03f7,0x7ffe,0x01f0,0x07f5,0x7ffd,
        0x1ffb,0x3ffa,0xffff,0x00f1,0x03f0,0x3ffc,0x01ea,0x03ee,0x3ffb,0x0ff6,0x0ffa,0x7ffc,
        0x07f2,0x0ff5,0xfffe,0x03f4,0x07f7,0x7ffb,0x0ff7,0x0ff9,0x7ffa
    };
    static constexpr uint8_t kCb4Lens[81] = {
         4, 5, 8, 5, 4, 8, 9, 8,11, 5, 5, 8, 5, 4, 8, 8,
         7,10, 9, 8,11, 8, 8,10,11,10,11, 4, 5, 8, 4, 4,
         8, 8, 8,10, 4, 4, 8, 4, 4, 7, 8, 7, 9, 8, 8,10,
         7, 7, 9,10, 9,10, 8, 8,11, 8, 7,10,11,10,12, 8,
         7,10, 7, 7, 9,10, 9,11,11,10,12,10, 9,11,11,10,
        11
    };
    static constexpr uint16_t kCb4Codes[81] = {
        0x0007,0x0016,0x00f6,0x0018,0x0008,0x00ef,0x01ef,0x00f3,0x07f8,0x0019,0x0017,0x00ed,
        0x0015,0x0001,0x00e2,0x00f0,0x0070,0x03f0,0x01ee,0x00f1,0x07fa,0x00ee,0x00e4,0x03f2,
        0x07f6,0x03ef,0x07fd,0x0005,0x0014,0x00f2,0x0009,0x0004,0x00e5,0x00f4,0x00e8,0x03f4,
        0x0006,0x0002,0x00e7,0x0003,0x0000,0x006b,0x00e3,0x0069,0x01f3,0x00eb,0x00e6,0x03f6,
        0x006e,0x006a,0x01f4,0x03ec,0x01f0,0x03f9,0x00f5,0x00ec,0x07fb,0x00ea,0x006f,0x03f7,
        0x07f9,0x03f3,0x0fff,0x00e9,0x006d,0x03f8,0x006c,0x0068,0x01f5,0x03ee,0x01f2,0x07f4,
        0x07f7,0x03f1,0x0ffe,0x03ed,0x01f1,0x07f5,0x07fe,0x03f5,0x07fc
    };
    static constexpr uint8_t kCb5Lens[81] = {
        13,12,11,11,10,11,11,12,13,12,11,10, 9, 8, 9,10,
        11,12,12,10, 9, 8, 7, 8, 9,10,11,11, 9, 8, 5, 4,
         5, 8, 9,11,10, 8, 7, 4, 1, 4, 7, 8,11,11, 9, 8,
         5, 4, 5, 8, 9,11,11,10, 9, 8, 7, 8, 9,10,11,12,
        11,10, 9, 8, 9,10,11,12,13,12,12,11,10,10,11,12,
        13
    };
    static constexpr uint16_t kCb5Codes[81] = {
        0x1fff,0x0ff7,0x07f4,0x07e8,0x03f1,0x07ee,0x07f9,0x0ff8,0x1ffd,0x0ffd,0x07f1,0x03e8,
        0x01e8,0x00f0,0x01ec,0x03ee,0x07f2,0x0ffa,0x0ff4,0x03ef,0x01f2,0x00e8,0x0070,0x00ec,
        0x01f0,0x03ea,0x07f3,0x07eb,0x01eb,0x00ea,0x001a,0x0008,0x0019,0x00ee,0x01ef,0x07ed,
        0x03f0,0x00f2,0x0073,0x000b,0x0000,0x000a,0x0071,0x00f3,0x07e9,0x07ef,0x01ee,0x00ef,
        0x0018,0x0009,0x001b,0x00eb,0x01e9,0x07ec,0x07f6,0x03eb,0x01f3,0x00ed,0x0072,0x00e9,
        0x01f1,0x03ed,0x07f7,0x0ff6,0x07f0,0x03e9,0x01ed,0x00f1,0x01ea,0x03ec,0x07f8,0x0ff9,
        0x1ffc,0x0ffc,0x0ff5,0x07ea,0x03f3,0x03f2,0x07f5,0x0ffb,0x1ffe
    };
    static constexpr uint8_t kCb6Lens[81] = {
        11,10, 9, 9, 9, 9, 9,10,11,10, 9, 8, 7, 7, 7, 8,
         9,10, 9, 8, 6, 6, 6, 6, 6, 8, 9, 9, 7, 6, 4, 4,
         4, 6, 7, 9, 9, 7, 6, 4, 4, 4, 6, 7, 9, 9, 7, 6,
         4, 4, 4, 6, 7, 9, 9, 8, 6, 6, 6, 6, 6, 8, 9,10,
         9, 8, 7, 7, 7, 7, 8,10,11,10, 9, 9, 9, 9, 9,10,
        11
    };
    static constexpr uint16_t kCb6Codes[81] = {
        0x07fe,0x03fd,0x01f1,0x01eb,0x01f4,0x01ea,0x01f0,0x03fc,0x07fd,0x03f6,0x01e5,0x00ea,
        0x006c,0x0071,0x0068,0x00f0,0x01e6,0x03f7,0x01f3,0x00ef,0x0032,0x0027,0x0028,0x0026,
        0x0031,0x00eb,0x01f7,0x01e8,0x006f,0x002e,0x0008,0x0004,0x0006,0x0029,0x006b,0x01ee,
        0x01ef,0x0072,0x002d,0x0002,0x0000,0x0003,0x002f,0x0073,0x01fa,0x01e7,0x006e,0x002b,
        0x0007,0x0001,0x0005,0x002c,0x006d,0x01ec,0x01f9,0x00ee,0x0030,0x0024,0x002a,0x0025,
        0x0033,0x00ec,0x01f2,0x03f8,0x01e4,0x00ed,0x006a,0x0070,0x0069,0x0074,0x00f1,0x03fa,
        0x07ff,0x03f9,0x01f6,0x01ed,0x01f8,0x01e9,0x01f5,0x03fb,0x07fc
    };
    static constexpr uint8_t kCb7Lens[64] = {
         1, 3, 6, 7, 8, 9,10,11, 3, 4, 6, 7, 8, 8, 9, 9,
         6, 6, 7, 8, 8, 9, 9,10, 7, 7, 8, 8, 9, 9,10,10,
         8, 8, 9, 9,10,10,10,11, 9, 8, 9, 9,10,10,11,11,
        10, 9, 9,10,10,11,12,12,11,10,10,10,11,11,12,12
    };
    static constexpr uint16_t kCb7Codes[64] = {
        0x0000,0x0005,0x0037,0x0074,0x00f2,0x01eb,0x03ed,0x07f7,0x0004,0x000c,0x0035,0x0071,
        0x00ec,0x00ee,0x01ee,0x01f5,0x0036,0x0034,0x0072,0x00ea,0x00f1,0x01e9,0x01f3,0x03f5,
        0x0073,0x0070,0x00eb,0x00f0,0x01f1,0x01f0,0x03ec,0x03fa,0x00f3,0x00ed,0x01e8,0x01ef,
        0x03ef,0x03f1,0x03f9,0x07fb,0x01ed,0x00ef,0x01ea,0x01f2,0x03f3,0x03f8,0x07f9,0x07fc,
        0x03ee,0x01ec,0x01f4,0x03f4,0x03f7,0x07f8,0x0ffd,0x0ffe,0x07f6,0x03f0,0x03f2,0x03f6,
        0x07fa,0x07fd,0x0ffc,0x0fff
    };
    static constexpr uint8_t kCb8Lens[64] = {
         5, 4, 5, 6, 7, 8, 9,10, 4, 3, 4, 5, 6, 7, 7, 8,
         5, 4, 4, 5, 6, 7, 7, 8, 6, 5, 5, 6, 6, 7, 8, 8,
         7, 6, 6, 6, 7, 7, 8, 9, 8, 7, 6, 7, 7, 8, 8,10,
         9, 7, 7, 8, 8, 8, 9, 9,10, 8, 8, 8, 9, 9, 9,10
    };
    static constexpr uint16_t kCb8Codes[64] = {
        0x000e,0x0005,0x0010,0x0030,0x006f,0x00f1,0x01fa,0x03fe,0x0003,0x0000,0x0004,0x0012,
        0x002c,0x006a,0x0075,0x00f8,0x000f,0x0002,0x0006,0x0014,0x002e,0x0069,0x0072,0x00f5,
        0x002f,0x0011,0x0013,0x002a,0x0032,0x006c,0x00ec,0x00fa,0x0071,0x002b,0x002d,0x0031,
        0x006d,0x0070,0x00f2,0x01f9,0x00ef,0x0068,0x0033,0x006b,0x006e,0x00ee,0x00f9,0x03fc,
        0x01f8,0x0074,0x0073,0x00ed,0x00f0,0x00f6,0x01f6,0x01fd,0x03fd,0x00f3,0x00f4,0x00f7,
        0x01f7,0x01fb,0x01fc,0x03ff
    };
    static constexpr uint8_t kCb9Lens[169] = {
         1, 3, 6, 8, 9,10,10,11,11,12,12,13,13, 3, 4, 6,
         7, 8, 8, 9,10,10,10,11,12,12, 6, 6, 7, 8, 8, 9,
        10,10,10,11,12,12,12, 8, 7, 8, 9, 9,10,10,11,11,
        11,12,12,13, 9, 8, 9, 9,10,10,11,11,11,12,12,12,
        13,10, 9, 9,10,11,11,11,12,11,12,12,13,13,11, 9,
        10,11,11,11,12,12,12,12,13,13,13,11,10,10,11,11,
        12,12,13,13,13,13,13,13,11,10,10,11,11,11,12,12,
        13,13,14,13,14,11,10,11,11,12,12,12,12,13,13,14,
        14,14,12,11,11,12,12,12,13,13,13,14,14,14,15,12,
        11,12,12,12,13,13,13,13,14,14,15,15,13,12,12,12,
        13,13,13,13,14,14,14,14,15
    };
    static constexpr uint16_t kCb9Codes[169] = {
        0x0000,0x0005,0x0037,0x00e7,0x01de,0x03ce,0x03d9,0x07c8,0x07cd,0x0fc8,0x0fdd,0x1fe4,
        0x1fec,0x0004,0x000c,0x0035,0x0072,0x00ea,0x00ed,0x01e2,0x03d1,0x03d3,0x03e0,0x07d8,
        0x0fcf,0x0fd5,0x0036,0x0034,0x0071,0x00e8,0x00ec,0x01e1,0x03cf,0x03dd,0x03db,0x07d0,
        0x0fc7,0x0fd4,0x0fe4,0x00e6,0x0070,0x00e9,0x01dd,0x01e3,0x03d2,0x03dc,0x07cc,0x07ca,
        0x07de,0x0fd8,0x0fea,0x1fdb,0x01df,0x00eb,0x01dc,0x01e6,0x03d5,0x03de,0x07cb,0x07dd,
        0x07dc,0x0fcd,0x0fe2,0x0fe7,0x1fe1,0x03d0,0x01e0,0x01e4,0x03d6,0x07c5,0x07d1,0x07db,
        0x0fd2,0x07e0,0x0fd9,0x0feb,0x1fe3,0x1fe9,0x07c4,0x01e5,0x03d7,0x07c6,0x07cf,0x07da,
        0x0fcb,0x0fda,0x0fe3,0x0fe9,0x1fe6,0x1ff3,0x1ff7,0x07d3,0x03d8,0x03e1,0x07d4,0x07d9,
        0x0fd3,0x0fde,0x1fdd,0x1fd9,0x1fe2,0x1fea,0x1ff1,0x1ff6,0x07d2,0x03d4,0x03da,0x07c7,
        0x07d7,0x07e2,0x0fce,0x0fdb,0x1fd8,0x1fee,0x3ff0,0x1ff4,0x3ff2,0x07e1,0x03df,0x07c9,
        0x07d6,0x0fca,0x0fd0,0x0fe5,0x0fe6,0x1feb,0x1fef,0x3ff3,0x3ff4,0x3ff5,0x0fe0,0x07ce,
        0x07d5,0x0fc6,0x0fd1,0x0fe1,0x1fe0,0x1fe8,0x1ff0,0x3ff1,0x3ff8,0x3ff6,0x7ffc,0x0fe8,
        0x07df,0x0fc9,0x0fd7,0x0fdc,0x1fdc,0x1fdf,0x1fed,0x1ff5,0x3ff9,0x3ffb,0x7ffd,0x7ffe,
        0x1fe7,0x0fcc,0x0fd6,0x0fdf,0x1fde,0x1fda,0x1fe5,0x1ff2,0x3ffa,0x3ff7,0x3ffc,0x3ffd,
        0x7fff
    };
    static constexpr uint8_t kCb10Lens[169] = {
         6, 5, 6, 6, 7, 8, 9,10,10,10,11,11,12, 5, 4, 4,
         5, 6, 7, 7, 8, 8, 9,10,10,11, 6, 4, 5, 5, 6, 6,
         7, 8, 8, 9, 9,10,10, 6, 5, 5, 5, 6, 7, 7, 8, 8,
         9, 9,10,10, 7, 6, 6, 6, 6, 7, 7, 8, 8, 9, 9,10,
        10, 8, 7, 6, 7, 7, 7, 8, 8, 8, 9,10,10,11, 9, 7,
         7, 7, 7, 8, 8, 9, 9, 9,10,10,11, 9, 8, 8, 8, 8,
         8, 9, 9, 9,10,10,11,11, 9, 8, 8, 8, 8, 8, 9, 9,
        10,10,10,11,11,10, 9, 9, 9, 9, 9, 9,10,10,10,11,
        11,12,10, 9, 9, 9, 9,10,10,10,10,11,11,11,12,11,
        10, 9,10,10,10,10,10,11,11,11,11,12,11,10,10,10,
        10,10,10,11,11,12,12,12,12
    };
    static constexpr uint16_t kCb10Codes[169] = {
        0x0022,0x0008,0x001d,0x0026,0x005f,0x00d3,0x01cf,0x03d0,0x03d7,0x03ed,0x07f0,0x07f6,
        0x0ffd,0x0007,0x0000,0x0001,0x0009,0x0020,0x0054,0x0060,0x00d5,0x00dc,0x01d4,0x03cd,
        0x03de,0x07e7,0x001c,0x0002,0x0006,0x000c,0x001e,0x0028,0x005b,0x00cd,0x00d9,0x01ce,
        0x01dc,0x03d9,0x03f1,0x0025,0x000b,0x000a,0x000d,0x0024,0x0057,0x0061,0x00cc,0x00dd,
        0x01cc,0x01de,0x03d3,0x03e7,0x005d,0x0021,0x001f,0x0023,0x0027,0x0059,0x0064,0x00d8,
        0x00df,0x01d2,0x01e2,0x03dd,0x03ee,0x00d1,0x0055,0x0029,0x0056,0x0058,0x0062,0x00ce,
        0x00e0,0x00e2,0x01da,0x03d4,0x03e3,0x07eb,0x01c9,0x005e,0x005a,0x005c,0x0063,0x00ca,
        0x00da,0x01c7,0x01ca,0x01e0,0x03db,0x03e8,0x07ec,0x01e3,0x00d2,0x00cb,0x00d0,0x00d7,
        0x00db,0x01c6,0x01d5,0x01d8,0x03ca,0x03da,0x07ea,0x07f1,0x01e1,0x00d4,0x00cf,0x00d6,
        0x00de,0x00e1,0x01d0,0x01d6,0x03d1,0x03d5,0x03f2,0x07ee,0x07fb,0x03e9,0x01cd,0x01c8,
        0x01cb,0x01d1,0x01d7,0x01df,0x03cf,0x03e0,0x03ef,0x07e6,0x07f8,0x0ffa,0x03eb,0x01dd,
        0x01d3,0x01d9,0x01db,0x03d2,0x03cc,0x03dc,0x03ea,0x07ed,0x07f3,0x07f9,0x0ff9,0x07f2,
        0x03ce,0x01e4,0x03cb,0x03d8,0x03d6,0x03e2,0x03e5,0x07e8,0x07f4,0x07f5,0x07f7,0x0ffb,
        0x07fa,0x03ec,0x03df,0x03e1,0x03e4,0x03e6,0x03f0,0x07e9,0x07ef,0x0ff8,0x0ffe,0x0ffc,
        0x0fff
    };
    static constexpr uint8_t kCb11Lens[289] = {
         4, 5, 6, 7, 8, 8, 9,10,10,10,11,11,12,11,12,12,
        10, 5, 4, 5, 6, 7, 7, 8, 8, 9, 9, 9,10,10,10,10,
        11, 8, 6, 5, 5, 6, 7, 7, 8, 8, 8, 9, 9, 9,10,10,
        10,10, 8, 7, 6, 6, 6, 7, 7, 8, 8, 8, 9, 9, 9,10,
        10,10,10, 8, 8, 7, 7, 7, 7, 8, 8, 8, 8, 9, 9, 9,
        10,10,10,10, 8, 8, 7, 7, 7, 7, 8, 8, 8, 9, 9, 9,
         9,10,10,10,10, 8, 9, 8, 8, 8, 8, 8, 8, 8, 9, 9,
         9,10,10,10,10,10, 8, 9, 8, 8, 8, 8, 8, 8, 9, 9,
         9,10,10,10,10,10,10, 8,10, 9, 8, 8, 9, 9, 9, 9,
         9,10,10,10,10,10,10,11, 8,10, 9, 9, 9, 9, 9, 9,
         9,10,10,10,10,10,10,11,11, 8,11, 9, 9, 9, 9, 9,
         9,10,10,10,10,10,11,10,11,11, 8,11,10, 9, 9,10,
         9,10,10,10,10,10,11,11,11,11,11, 8,11,10,10,10,
        10,10,10,10,10,10,10,11,11,11,11,11, 9,11,10, 9,
         9,10,10,10,10,10,10,11,11,11,11,11,11, 9,11,10,
        10,10,10,10,10,10,10,10,11,11,11,11,11,11, 9,12,
        10,10,10,10,10,10,10,11,11,11,11,11,11,12,12, 9,
         9, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 9,
         5
    };
    static constexpr uint16_t kCb11Codes[289] = {
        0x0000,0x0006,0x0019,0x003d,0x009c,0x00c6,0x01a7,0x0390,0x03c2,0x03df,0x07e6,0x07f3,
        0x0ffb,0x07ec,0x0ffa,0x0ffe,0x038e,0x0005,0x0001,0x0008,0x0014,0x0037,0x0042,0x0092,
        0x00af,0x0191,0x01a5,0x01b5,0x039e,0x03c0,0x03a2,0x03cd,0x07d6,0x00ae,0x0017,0x0007,
        0x0009,0x0018,0x0039,0x0040,0x008e,0x00a3,0x00b8,0x0199,0x01ac,0x01c1,0x03b1,0x0396,
        0x03be,0x03ca,0x009d,0x003c,0x0015,0x0016,0x001a,0x003b,0x0044,0x0091,0x00a5,0x00be,
        0x0196,0x01ae,0x01b9,0x03a1,0x0391,0x03a5,0x03d5,0x0094,0x009a,0x0036,0x0038,0x003a,
        0x0041,0x008c,0x009b,0x00b0,0x00c3,0x019e,0x01ab,0x01bc,0x039f,0x038f,0x03a9,0x03cf,
        0x0093,0x00bf,0x003e,0x003f,0x0043,0x0045,0x009e,0x00a7,0x00b9,0x0194,0x01a2,0x01ba,
        0x01c3,0x03a6,0x03a7,0x03bb,0x03d4,0x009f,0x01a0,0x008f,0x008d,0x0090,0x0098,0x00a6,
        0x00b6,0x00c4,0x019f,0x01af,0x01bf,0x0399,0x03bf,0x03b4,0x03c9,0x03e7,0x00a8,0x01b6,
        0x00ab,0x00a4,0x00aa,0x00b2,0x00c2,0x00c5,0x0198,0x01a4,0x01b8,0x038c,0x03a4,0x03c4,
        0x03c6,0x03dd,0x03e8,0x00ad,0x03af,0x0192,0x00bd,0x00bc,0x018e,0x0197,0x019a,0x01a3,
        0x01b1,0x038d,0x0398,0x03b7,0x03d3,0x03d1,0x03db,0x07dd,0x00b4,0x03de,0x01a9,0x019b,
        0x019c,0x01a1,0x01aa,0x01ad,0x01b3,0x038b,0x03b2,0x03b8,0x03ce,0x03e1,0x03e0,0x07d2,
        0x07e5,0x00b7,0x07e3,0x01bb,0x01a8,0x01a6,0x01b0,0x01b2,0x01b7,0x039b,0x039a,0x03ba,
        0x03b5,0x03d6,0x07d7,0x03e4,0x07d8,0x07ea,0x00ba,0x07e8,0x03a0,0x01bd,0x01b4,0x038a,
        0x01c4,0x0392,0x03aa,0x03b0,0x03bc,0x03d7,0x07d4,0x07dc,0x07db,0x07d5,0x07f0,0x00c1,
        0x07fb,0x03c8,0x03a3,0x0395,0x039d,0x03ac,0x03ae,0x03c5,0x03d8,0x03e2,0x03e6,0x07e4,
        0x07e7,0x07e0,0x07e9,0x07f7,0x0190,0x07f2,0x0393,0x01be,0x01c0,0x0394,0x0397,0x03ad,
        0x03c3,0x03c1,0x03d2,0x07da,0x07d9,0x07df,0x07eb,0x07f4,0x07fa,0x0195,0x07f8,0x03bd,
        0x039c,0x03ab,0x03a8,0x03b3,0x03b9,0x03d0,0x03e3,0x03e5,0x07e2,0x07de,0x07ed,0x07f1,
        0x07f9,0x07fc,0x0193,0x0ffd,0x03dc,0x03b6,0x03c7,0x03cc,0x03cb,0x03d9,0x03da,0x07d3,
        0x07e1,0x07ee,0x07ef,0x07f5,0x07f6,0x0ffc,0x0fff,0x019d,0x01c2,0x00b5,0x00a1,0x0096,
        0x0097,0x0095,0x0099,0x00a0,0x00a2,0x00ac,0x00a9,0x00b1,0x00b3,0x00bb,0x00c0,0x018f,
        0x0004
    };

    switch (cb) {
    case 1:  tables[1].build_from_codes(kCb1Codes,   kCb1Lens,   81,  0); break;
    case 2:  tables[2].build_from_codes(kCb2Codes,   kCb2Lens,   81,  0); break;
    case 3:  tables[3].build_from_codes(kCb3Codes,   kCb3Lens,   81,  0); break;
    case 4:  tables[4].build_from_codes(kCb4Codes,   kCb4Lens,   81,  0); break;
    case 5:  tables[5].build_from_codes(kCb5Codes,   kCb5Lens,   81,  0); break;
    case 6:  tables[6].build_from_codes(kCb6Codes,   kCb6Lens,   81,  0); break;
    case 7:  tables[7].build_from_codes(kCb7Codes,   kCb7Lens,   64,  0); break;
    case 8:  tables[8].build_from_codes(kCb8Codes,   kCb8Lens,   64,  0); break;
    case 9:  tables[9].build_from_codes(kCb9Codes,   kCb9Lens,  169,  0); break;
    case 10: tables[10].build_from_codes(kCb10Codes, kCb10Lens, 169,  0); break;
    case 11: tables[11].build_from_codes(kCb11Codes, kCb11Lens, 289,  0); break;
    default: break;
    }
    return tables[cb];
}

// Fast exact O(N log N) IMDCT via N/2-point radix-2 complex FFT (N=1024 long or N=128 short)
// Exact ISO/IEC 14496-3 §4.6.11.3:
//   out[n] = (2 / (2*N)) * sum_{k=0}^{N-1} in[k] * cos(pi/N * (n + 0.5 + N/2) * (k + 0.5))
struct Complex { float r, i; };

struct ImdctPlan {
    size_t N = 0;
    size_t M = 0; // N / 2
    std::vector<Complex> rot;      // exp(-i * 2*pi*(j + 1/8) / N), length M
    std::vector<Complex> fft_tw;   // stage twiddles for M-point FFT
    std::vector<uint16_t> bitrev;  // bit-reversal permutation for M

    void init(size_t n) {
        N = n;
        M = n >> 1;
        rot.resize(M);
        for (size_t j = 0; j < M; ++j) {
            const double ang = -kPiD * (static_cast<double>(j) + 0.125) / static_cast<double>(N);
            rot[j] = {static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang))};
        }
        bitrev.resize(M);
        size_t logm = 0;
        for (size_t t = M; t > 1; t >>= 1) ++logm;
        for (size_t i = 0; i < M; ++i) {
            size_t r = 0;
            for (size_t b = 0; b < logm; ++b) r = (r << 1) | ((i >> b) & 1u);
            bitrev[i] = static_cast<uint16_t>(r);
        }
        fft_tw.resize(M);
        for (size_t len = 2; len <= M; len <<= 1) {
            const size_t half = len >> 1;
            for (size_t j = 0; j < half; ++j) {
                const double ang = -2.0 * kPiD * static_cast<double>(j) / static_cast<double>(len);
                fft_tw[half + j] = {static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang))};
            }
        }
    }

    void execute(const float* in, float* out) const {
        Complex z[512]; // M <= 512 (for N <= 1024)
        for (size_t j = 0; j < M; ++j) {
            const float re = in[2 * j];
            const float im = in[N - 1 - 2 * j];
            const Complex& w = rot[j];
            // (re + i*im) * (w.r + i*w.i)
            z[bitrev[j]] = {re * w.r - im * w.i, re * w.i + im * w.r};
        }
        for (size_t len = 2; len <= M; len <<= 1) {
            const size_t half = len >> 1;
            const Complex* tw = fft_tw.data() + half;
            for (size_t i = 0; i < M; i += len) {
                for (size_t j = 0; j < half; ++j) {
                    const Complex u = z[i + j];
                    const Complex t = z[i + j + half];
                    const Complex& w = tw[j];
                    const Complex v{t.r * w.r - t.i * w.i, t.r * w.i + t.i * w.r};
                    z[i + j]        = {u.r + v.r, u.i + v.i};
                    z[i + j + half] = {u.r - v.r, u.i - v.i};
                }
            }
        }
        float c[1024]; // DCT-IV scaled by 1/N
        const float inv_n = 1.0f / static_cast<float>(N);
        for (size_t m = 0; m < M; ++m) {
            const Complex& w = rot[m];
            const float wr = (z[m].r * w.r - z[m].i * w.i) * inv_n;
            const float wi = (z[m].r * w.i + z[m].i * w.r) * inv_n;
            c[2 * m]         =  wr;
            c[N - 1 - 2 * m] = -wi;
        }
        const size_t N2 = N * 2;
        const size_t half = N >> 1;
        for (size_t n = 0; n < half; ++n)           out[n] =  c[n + half];
        for (size_t n = half; n < N + half; ++n)    out[n] = -c[N2 - 1 - (n + half)];
        for (size_t n = N + half; n < N2; ++n)      out[n] = -c[(n + half) - N2];
    }
};

inline void imdct_pow2(const float* in, float* out, size_t N) {
    static ImdctPlan plan1024, plan128;
    if (N == 1024) {
        if (plan1024.N != 1024) plan1024.init(1024);
        plan1024.execute(in, out);
    } else if (N == 128) {
        if (plan128.N != 128) plan128.init(128);
        plan128.execute(in, out);
    } else {
        ImdctPlan tmp;
        tmp.init(N);
        tmp.execute(in, out);
    }
}

// Modified Bessel function of the first kind I0(x) for KBD windows
inline double bessel_i0(double x) {
    double sum = 1.0;
    double term = 1.0;
    const double x2 = (x * 0.5) * (x * 0.5);
    for (int k = 1; k <= 32; ++k) {
        term *= x2 / (static_cast<double>(k) * static_cast<double>(k));
        sum += term;
        if (term < 1e-16 * sum) break;
    }
    return sum;
}

// Sine (shape=0) and Kaiser-Bessel Derived KBD (shape=1) windows of length 2*N
// ISO/IEC 14496-3 §4.6.11.3.2: alpha=4 for long (N=1024), alpha=6 for short (N=128)
inline const std::vector<float>& aac_window(size_t N, uint8_t shape) {
    static std::vector<float> sin1024, kbd1024, sin128, kbd128;
    auto& w = (N == 1024) ? (shape ? kbd1024 : sin1024) : (shape ? kbd128 : sin128);
    if (w.size() != N * 2) {
        w.resize(N * 2);
        if (shape == 0) {
            for (size_t i = 0; i < N * 2; ++i) {
                w[i] = static_cast<float>(std::sin(kPiD * (static_cast<double>(i) + 0.5) / static_cast<double>(N * 2)));
            }
        } else {
            const double alpha = (N == 1024) ? 4.0 : 6.0;
            const double den = bessel_i0(kPiD * alpha);
            std::vector<double> cum(N + 1);
            double acc = 0.0;
            for (size_t i = 0; i <= N; ++i) {
                const double t = 2.0 * static_cast<double>(i) / static_cast<double>(N) - 1.0;
                const double arg = std::max(0.0, 1.0 - t * t);
                acc += bessel_i0(kPiD * alpha * std::sqrt(arg)) / den;
                cum[i] = acc;
            }
            for (size_t i = 0; i < N; ++i) {
                const float v = static_cast<float>(std::sqrt(cum[i] / acc));
                w[i] = v;
                w[N * 2 - 1 - i] = v;
            }
        }
    }
    return w;
}

inline const std::vector<float>& sine_window(size_t N) {
    return aac_window(N, 0);
}

// Fast inverse-quantization lookup table for |q|^(4/3) (0..8191 covers all standard quantized levels)
inline float inv_quant_pow43(int abs_q) {
    static std::array<float, 8192> tbl{};
    static bool ready = false;
    if (!ready) {
        for (size_t i = 0; i < tbl.size(); ++i) {
            const double a = static_cast<double>(i);
            tbl[i] = static_cast<float>(a * std::cbrt(a));
        }
        ready = true;
    }
    if (abs_q >= 0 && static_cast<size_t>(abs_q) < tbl.size()) return tbl[static_cast<size_t>(abs_q)];
    const float a = static_cast<float>(abs_q);
    return a * std::cbrt(a);
}

// Extract raw AudioSpecificConfig from an MP4 `esds` FullBox payload (or bare ES_Descriptor)
inline bool unwrap_esds_asc(const uint8_t* data, size_t len, const uint8_t*& out_ptr, size_t& out_len) {
    if (!data || len < 6) return false;
    size_t start = 0;
    if (len >= 10 && data[0] == 0 && data[1] == 0 && data[2] == 0 && data[3] == 0 &&
        (data[4] == 0x03u || data[4] == 0x04u)) {
        start = 4; // 4-byte FullBox version + flags
    } else if (data[0] == 0x03u) {
        start = 0; // bare ES_Descriptor
    } else {
        return false;
    }

    auto read_desc = [&](size_t& pos, size_t limit, uint8_t& tag, size_t& dbody, size_t& dend) -> bool {
        if (pos >= limit) return false;
        tag = data[pos++];
        uint32_t dlen = 0;
        int nb = 0;
        while (pos < limit && nb < 4) {
            uint8_t b = data[pos++];
            dlen = (dlen << 7) | (b & 0x7Fu);
            ++nb;
            if ((b & 0x80u) == 0) break;
        }
        if (nb == 0) return false;
        dbody = pos;
        dend = (dlen <= limit - pos) ? (pos + dlen) : limit;
        pos = dend;
        return true;
    };

    auto parse_dcd = [&](size_t b4, size_t e4) -> bool {
        if (b4 + 13 > e4) return false;
        size_t q = b4 + 13;
        while (q < e4) {
            uint8_t t5 = 0; size_t b5 = 0, e5 = 0;
            if (!read_desc(q, e4, t5, b5, e5)) break;
            if (t5 == 0x05u && e5 > b5) {
                out_ptr = data + b5;
                out_len = e5 - b5;
                return true;
            }
        }
        return false;
    };

    size_t p = start;
    while (p < len) {
        uint8_t tag = 0; size_t db = 0, de = 0;
        if (!read_desc(p, len, tag, db, de)) break;
        if (tag == 0x03u && db + 3 <= de) {
            size_t q = db + 2; // ES_ID
            uint8_t flags = data[q++];
            if (flags & 0x80u) { if (q + 2 > de) continue; q += 2; }
            if (flags & 0x40u) { if (q >= de) continue; uint8_t ul = data[q++]; if (ul > de - q) continue; q += ul; }
            if (flags & 0x20u) { if (q + 2 > de) continue; q += 2; }
            while (q < de) {
                uint8_t t4 = 0; size_t b4 = 0, e4 = 0;
                if (!read_desc(q, de, t4, b4, e4)) break;
                if (t4 == 0x04u && parse_dcd(b4, e4)) return true;
            }
        } else if (tag == 0x04u) {
            if (parse_dcd(db, de)) return true;
        }
    }
    return false;
}

} // namespace aac_detail

class AacAudioDecoder final : public AudioDecoder {
public:
    static constexpr uint32_t kMaxChannels = 6;

    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.codec != CodecId::Aac) return false;
        sample_rate_ = stream_.sample_rate ? stream_.sample_rate : 48000;
        channels_ = stream_.channels ? stream_.channels : 2;
        parse_audio_specific_config(stream_.extradata.data(), stream_.extradata.size());
        reset();
        return true;
    }

    void reset() override {
        for (auto& ov : overlap_) ov.fill(0.0f);
        overlap_unwindowed_.fill(true); // zero buffer * win == 0, allows direct SIMD window_overlap_add
        prev_window_shape_.fill(0);
        pns_rng_ = 0x1F2E3D4Cu;
    }

    bool decode(const Packet& pkt, AudioFrame& out) override {
        if (pkt.data.empty()) return false;
        const uint8_t* p = pkt.data.data();
        size_t n = pkt.data.size();

        // Strip optional ADTS 7/9-byte header (syncword 0xFFF)
        if (n >= 7 && p[0] == 0xFF && (p[1] & 0xF0u) == 0xF0u) {
            const bool no_crc = (p[1] & 1u) != 0;
            const uint8_t sr_idx = (p[2] >> 2) & 0x0Fu;
            const uint8_t ch_cfg = static_cast<uint8_t>(((p[2] & 1u) << 2) | ((p[3] >> 6) & 3u));
            if (aac_detail::kSampleRates[sr_idx] > 0) sample_rate_ = aac_detail::kSampleRates[sr_idx];
            if (ch_cfg > 0 && ch_cfg <= 6) channels_ = ch_cfg;
            const size_t hdr = no_crc ? 7u : 9u;
            if (n <= hdr) return false;
            p += hdr;
            n -= hdr;
        }

        aac_detail::BitReader br(p, n);
        std::array<std::array<float, 1024>, kMaxChannels> pcm{};
        uint32_t decoded_ch = 0;

        // Decode syntactic elements (ID_SCE=0, ID_CPE=1, ID_CCE=2, ID_LFE=3, ID_DSE=4, ID_PCE=5, ID_FIL=6, ID_END=7)
        while (br.bits_left() >= 3) {
            const uint32_t id = br.read(3);
            if (id == 7) break; // ID_END
            if (id == 0 || id == 3) { // ID_SCE or ID_LFE
                (void)br.read(4); // element_instance_tag
                IcsState ics{};
                if (!decode_ics(br, false, nullptr, ics)) break;
                apply_pns_single(ics);
                apply_tns(ics);
                if (decoded_ch < kMaxChannels) {
                    synthesize_channel(decoded_ch, ics.spec.data(), ics.hdr.window_seq,
                                       ics.hdr.window_shape, pcm[decoded_ch].data());
                    ++decoded_ch;
                }
            } else if (id == 1) { // ID_CPE (Channel Pair Element)
                (void)br.read(4); // element_instance_tag
                const bool common_win = br.read(1) != 0;
                IcsHeader shared_hdr{};
                uint8_t ms_mask_present = 0;
                std::array<std::array<uint8_t, 52>, 8> ms_used{};
                if (common_win) {
                    if (!read_ics_info(br, shared_hdr)) break;
                    ms_mask_present = static_cast<uint8_t>(br.read(2));
                    if (ms_mask_present == 1) {
                        for (uint8_t g = 0; g < shared_hdr.num_groups; ++g) {
                            for (uint8_t sfb = 0; sfb < shared_hdr.max_sfb && sfb < 52; ++sfb) {
                                ms_used[g][sfb] = static_cast<uint8_t>(br.read(1));
                            }
                        }
                    }
                }
                IcsState ics_l{}, ics_r{};
                if (!decode_ics(br, common_win, common_win ? &shared_hdr : nullptr, ics_l)) break;
                if (!decode_ics(br, common_win, common_win ? &shared_hdr : nullptr, ics_r)) break;

                // ISO/IEC 14496-3 Figure 4.1 order: PNS -> M/S -> Intensity Stereo -> TNS -> Filterbank
                apply_pns_pair(ics_l, ics_r, common_win, ms_mask_present, ms_used);
                if (common_win) {
                    apply_ms_stereo(ics_l, ics_r, ms_mask_present, ms_used);
                    apply_intensity_stereo(ics_l, ics_r, ms_mask_present, ms_used);
                }
                apply_tns(ics_l);
                apply_tns(ics_r);

                if (decoded_ch + 2 <= kMaxChannels) {
                    synthesize_channel(decoded_ch,     ics_l.spec.data(), ics_l.hdr.window_seq,
                                       ics_l.hdr.window_shape, pcm[decoded_ch].data());
                    synthesize_channel(decoded_ch + 1, ics_r.spec.data(), ics_r.hdr.window_seq,
                                       ics_r.hdr.window_shape, pcm[decoded_ch + 1].data());
                    decoded_ch += 2;
                }
            } else if (id == 4) { // ID_DSE (Data Stream Element - skip)
                (void)br.read(4);
                const bool align = br.read(1) != 0;
                uint32_t cnt = br.read(8);
                if (cnt == 255) cnt += br.read(8);
                if (align) br.byte_align();
                br.skip(static_cast<size_t>(cnt) * 8u);
            } else if (id == 5) { // ID_PCE (Program Config Element - skip)
                if (!skip_pce(br)) break;
            } else if (id == 6) { // ID_FIL (Fill Element - skip)
                uint32_t cnt = br.read(4);
                if (cnt == 15) {
                    uint32_t esc = br.read(8);
                    cnt += (esc > 0) ? (esc - 1u) : 0u;
                }
                br.skip(static_cast<size_t>(cnt) * 8u);
            } else {
                break;
            }
        }

        if (decoded_ch == 0) return false;
        out.sample_rate = sample_rate_;
        out.channels = decoded_ch;
        out.frames = 1024;
        out.pts_us = pkt.pts_us;
        out.samples.resize(1024u * decoded_ch);
        for (size_t i = 0; i < 1024; ++i) {
            for (uint32_t c = 0; c < decoded_ch; ++c) {
                out.samples[i * decoded_ch + c] = std::clamp(pcm[c][i], -1.0f, 1.0f);
            }
        }
        return true;
    }

private:
    static constexpr uint8_t kOnlyLong  = 0;
    static constexpr uint8_t kLongStart = 1;
    static constexpr uint8_t kEightShort = 2;
    static constexpr uint8_t kLongStop  = 3;

    struct IcsHeader {
        uint8_t window_seq = 0;
        uint8_t window_shape = 0;
        uint8_t max_sfb = 0;
        uint8_t scale_factor_grouping = 0;
        uint8_t num_groups = 1;
        uint8_t group_len[8]{1, 0, 0, 0, 0, 0, 0, 0};
        bool is_short = false;
    };

    struct PulseData {
        bool present = false;
        uint8_t num_pulse = 0; // 1..4
        uint8_t start_sfb = 0;
        uint8_t offset[4]{};
        uint8_t amp[4]{};
    };

    struct TnsData {
        bool present = false;
        uint8_t n_filt[8]{};
        uint8_t coef_res[8]{};
        uint8_t length[8][4]{};
        uint8_t order[8][4]{};
        uint8_t direction[8][4]{};
        uint8_t coef_compress[8][4]{};
        int8_t  coef[8][4][32]{};
    };

    struct IcsState {
        IcsHeader hdr{};
        aac_detail::SfbTable sfb_tbl{};
        uint8_t max_sfb = 0;
        std::array<std::array<uint8_t, 52>, 8> sfb_cb{};
        std::array<std::array<int, 52>, 8> sf{};
        TnsData tns{};
        std::array<float, 1024> spec{};
    };

    void parse_audio_specific_config(const uint8_t* data, size_t len) {
        if (!data || len < 2) return;
        const uint8_t* asc_ptr = data;
        size_t asc_len = len;
        // Accept raw `esds` FullBox payload or bare ES_Descriptor if passed directly
        (void)aac_detail::unwrap_esds_asc(data, len, asc_ptr, asc_len);
        if (!asc_ptr || asc_len < 2) return;

        aac_detail::BitReader br(asc_ptr, asc_len);
        uint32_t aot = br.read(5);
        if (aot == 31) aot = 32 + br.read(6);
        uint32_t sr_idx = br.read(4);
        if (sr_idx == 15) {
            const uint32_t sr = br.read(24);
            if (sr >= 7350u && sr <= 192000u) sample_rate_ = sr;
        } else if (aac_detail::kSampleRates[sr_idx] > 0) {
            sample_rate_ = aac_detail::kSampleRates[sr_idx];
        }
        uint32_t ch_cfg = br.read(4);
        if (ch_cfg >= 1 && ch_cfg <= 6) channels_ = ch_cfg;
        else if (ch_cfg == 7) channels_ = kMaxChannels;
    }

    static bool skip_pce(aac_detail::BitReader& br) {
        if (br.bits_left() < 47) return false;
        (void)br.read(4); // element_instance_tag
        (void)br.read(2); // object_type
        (void)br.read(4); // sampling_frequency_index
        const uint32_t n_front = br.read(4);
        const uint32_t n_side  = br.read(4);
        const uint32_t n_back  = br.read(4);
        const uint32_t n_lfe   = br.read(2);
        const uint32_t n_assoc = br.read(3);
        const uint32_t n_valid = br.read(4);
        if (br.read(1)) (void)br.read(4); // mono_mixdown
        if (br.read(1)) (void)br.read(4); // stereo_mixdown
        if (br.read(1)) (void)br.read(3); // matrix_mixdown
        br.skip((n_front + n_side + n_back) * 5u);
        br.skip(n_lfe * 4u);
        br.skip(n_assoc * 4u);
        br.skip(n_valid * 5u);
        br.byte_align();
        const uint32_t comment_bytes = br.read(8);
        br.skip(static_cast<size_t>(comment_bytes) * 8u);
        return true;
    }

    bool read_ics_info(aac_detail::BitReader& br, IcsHeader& h) {
        if (br.bits_left() < 11) return false;
        (void)br.read(1); // ics_reserved_bit
        h.window_seq = static_cast<uint8_t>(br.read(2));
        h.window_shape = static_cast<uint8_t>(br.read(1));
        h.is_short = (h.window_seq == kEightShort);
        if (h.is_short) {
            h.max_sfb = static_cast<uint8_t>(br.read(4));
            h.scale_factor_grouping = static_cast<uint8_t>(br.read(7));
            h.num_groups = 1;
            h.group_len[0] = 1;
            for (int w = 1; w < 8; ++w) {
                if ((h.scale_factor_grouping >> (7 - w)) & 1u) {
                    h.group_len[h.num_groups - 1]++;
                } else {
                    h.group_len[h.num_groups++] = 1;
                }
            }
        } else {
            h.max_sfb = static_cast<uint8_t>(br.read(6));
            h.scale_factor_grouping = 0;
            h.num_groups = 1;
            h.group_len[0] = 1;
            const bool predictor_present = br.read(1) != 0;
            if (predictor_present) return false; // AAC Main predictor not used in AAC-LC
        }
        return true;
    }

    bool read_tns_data(aac_detail::BitReader& br, const IcsHeader& hdr, TnsData& tns) {
        tns.present = true;
        const int num_win = hdr.is_short ? 8 : 1;
        const unsigned filt_bits  = hdr.is_short ? 1u : 2u;
        const unsigned len_bits   = hdr.is_short ? 4u : 6u;
        const unsigned order_bits = hdr.is_short ? 3u : 5u;

        for (int w = 0; w < num_win; ++w) {
            tns.n_filt[w] = static_cast<uint8_t>(br.read(filt_bits));
            if (tns.n_filt[w] == 0) continue;
            tns.coef_res[w] = static_cast<uint8_t>(br.read(1));
            for (uint8_t f = 0; f < tns.n_filt[w]; ++f) {
                tns.length[w][f] = static_cast<uint8_t>(br.read(len_bits));
                const uint8_t order = static_cast<uint8_t>(br.read(order_bits));
                tns.order[w][f] = order;
                if (order == 0) continue;
                tns.direction[w][f] = static_cast<uint8_t>(br.read(1));
                const uint8_t comp = static_cast<uint8_t>(br.read(1));
                tns.coef_compress[w][f] = comp;
                const unsigned coef_bits = (tns.coef_res[w] ? 4u : 3u) - comp;
                const uint32_t sign_bit = 1u << (coef_bits - 1u);
                const uint32_t sign_ext = 1u << coef_bits;
                for (uint8_t i = 0; i < order; ++i) {
                    const uint32_t raw = br.read(coef_bits);
                    const int signed_c = (raw & sign_bit) ? (static_cast<int>(raw) - static_cast<int>(sign_ext))
                                                          : static_cast<int>(raw);
                    if (i < 32) tns.coef[w][f][i] = static_cast<int8_t>(signed_c);
                }
            }
        }
        return true;
    }

    bool decode_ics(aac_detail::BitReader& br, bool common_win,
                    const IcsHeader* shared, IcsState& st) {
        if (br.bits_left() < 8) return false;
        const int global_gain = static_cast<int>(br.read(8));
        if (common_win && shared) st.hdr = *shared;
        else if (!read_ics_info(br, st.hdr)) return false;

        st.sfb_tbl = st.hdr.is_short ? aac_detail::get_sfb_short(sample_rate_)
                                     : aac_detail::get_sfb_long(sample_rate_);
        st.max_sfb = std::min(st.hdr.max_sfb, st.sfb_tbl.num_sfb);

        // 1. Section data (per window group)
        const unsigned sect_bits = st.hdr.is_short ? 3u : 5u;
        const uint32_t sect_esc = (1u << sect_bits) - 1u;
        for (uint8_t g = 0; g < st.hdr.num_groups; ++g) {
            uint8_t k = 0;
            while (k < st.max_sfb && br.bits_left() >= 4u + sect_bits) {
                const uint8_t cb = static_cast<uint8_t>(br.read(4));
                uint32_t len = 0;
                uint32_t incr = 0;
                do {
                    incr = br.read(sect_bits);
                    len += incr;
                } while (incr == sect_esc && br.bits_left() >= sect_bits);
                if (len == 0) return false; // malformed zero-length section
                for (uint32_t i = 0; i < len && k < st.max_sfb; ++i, ++k) {
                    st.sfb_cb[g][k] = cb;
                }
            }
        }

        // 2. Scale factor data (three independent DPCM accumulators: sf, noise_energy, is_position)
        int cur_sf = global_gain;
        int noise_energy = global_gain - 90;
        int is_position = 0;
        bool noise_pcm_flag = true;
        const auto& sftbl = aac_detail::sf_huff_table();
        for (uint8_t g = 0; g < st.hdr.num_groups; ++g) {
            for (uint8_t sfb = 0; sfb < st.max_sfb; ++sfb) {
                const uint8_t cb = st.sfb_cb[g][sfb];
                if (cb == 0) {
                    st.sf[g][sfb] = 0;
                } else if (cb == 14 || cb == 15) { // Intensity Stereo
                    is_position += sftbl.decode(br);
                    st.sf[g][sfb] = is_position;
                } else if (cb == 13) { // PNS (Perceptual Noise Substitution)
                    if (noise_pcm_flag) {
                        noise_pcm_flag = false;
                        noise_energy += static_cast<int>(br.read(9)) - 256;
                    } else {
                        noise_energy += sftbl.decode(br);
                    }
                    st.sf[g][sfb] = noise_energy;
                } else if (cb == 12) { // reserved codebook
                    return false;
                } else {
                    cur_sf = std::clamp(cur_sf + sftbl.decode(br), -100, 256);
                    st.sf[g][sfb] = cur_sf;
                }
            }
        }

        // 3. Optional pulse_data, tns_data, gain_control_data
        PulseData pulse{};
        if (br.read(1)) { // pulse_data_present
            if (st.hdr.is_short) return false; // forbidden in EIGHT_SHORT_SEQUENCE
            pulse.present = true;
            pulse.num_pulse = static_cast<uint8_t>(br.read(2) + 1u);
            pulse.start_sfb = static_cast<uint8_t>(br.read(6));
            for (uint8_t i = 0; i < pulse.num_pulse; ++i) {
                pulse.offset[i] = static_cast<uint8_t>(br.read(5));
                pulse.amp[i] = static_cast<uint8_t>(br.read(4));
            }
        }
        if (br.read(1)) { // tns_data_present
            if (!read_tns_data(br, st.hdr, st.tns)) return false;
        }
        if (br.read(1)) return false; // gain_control_data_present (SSR only, never in AAC-LC)

        // 4. Spectral Huffman decoding -> quantized integers q[1024]
        std::array<int32_t, 1024> qspec{};
        const uint16_t win_stride = st.hdr.is_short ? 128u : 1024u;
        uint8_t win_base = 0;
        for (uint8_t g = 0; g < st.hdr.num_groups; ++g) {
            const uint8_t glen = st.hdr.group_len[g];
            for (uint8_t sfb = 0; sfb < st.max_sfb; ++sfb) {
                const uint8_t cb = st.sfb_cb[g][sfb];
                if (cb == 0 || cb > 11) continue;
                const auto info = aac_detail::cb_info(cb);
                const auto& htbl = aac_detail::spectral_huff_table(cb);
                const int mod = info.is_signed ? (2 * info.lav + 1) : (info.lav + 1);
                const int off = info.is_signed ? info.lav : 0;
                const uint16_t b0 = st.sfb_tbl.offsets[sfb];
                const uint16_t b1 = st.sfb_tbl.offsets[sfb + 1];

                // Interleaved across grouped short windows (outer sfb, inner window w within group)
                for (uint8_t w = 0; w < glen; ++w) {
                    const size_t woff = static_cast<size_t>(win_base + w) * win_stride;
                    for (uint16_t bin = b0; bin + info.dim <= b1 && woff + bin + info.dim <= 1024; bin += info.dim) {
                        int sym = htbl.decode(br);
                        int32_t q[4]{};
                        for (int d = static_cast<int>(info.dim) - 1; d >= 0; --d) {
                            q[d] = (sym % mod) - off;
                            sym /= mod;
                        }
                        if (!info.is_signed) {
                            for (int d = 0; d < static_cast<int>(info.dim); ++d) {
                                if (q[d] != 0 && br.read(1)) q[d] = -q[d];
                            }
                        }
                        if (cb == 11) { // ESCAPE sequence for |q| == 16
                            for (int d = 0; d < 2; ++d) {
                                if (q[d] == 16 || q[d] == -16) {
                                    const int32_t sign = (q[d] < 0) ? -1 : 1;
                                    unsigned nbits = 4;
                                    while (nbits < 16 && br.read(1)) ++nbits;
                                    if (nbits == 16 && br.read(1)) return false;
                                    const int32_t mag = static_cast<int32_t>((1u << nbits) + br.read(nbits));
                                    q[d] = sign * mag;
                                }
                            }
                        }
                        for (int d = 0; d < static_cast<int>(info.dim); ++d) {
                            qspec[woff + bin + static_cast<size_t>(d)] = q[d];
                        }
                    }
                }
            }
            win_base = static_cast<uint8_t>(win_base + glen);
        }

        // 5. Pulse data reconstruction on quantized integer spectrum (ISO/IEC 14496-3 §4.6.3.3)
        if (pulse.present && pulse.start_sfb < st.sfb_tbl.num_sfb) {
            uint16_t k = st.sfb_tbl.offsets[pulse.start_sfb];
            for (uint8_t i = 0; i < pulse.num_pulse; ++i) {
                k = static_cast<uint16_t>(k + pulse.offset[i]);
                if (k >= 1024) break;
                if (qspec[k] > 0) qspec[k] += static_cast<int32_t>(pulse.amp[i]);
                else              qspec[k] -= static_cast<int32_t>(pulse.amp[i]);
            }
        }

        // 6. Inverse quantization + rescaling to normalized [-1, 1] float domain:
        //    sign(q) * |q|^(4/3) * 2^(0.25 * (sf - 100)) / 32768.0
        //    = sign(q) * |q|^(4/3) * 2^(0.25 * (sf - 160))
        st.spec.fill(0.0f);
        win_base = 0;
        for (uint8_t g = 0; g < st.hdr.num_groups; ++g) {
            const uint8_t glen = st.hdr.group_len[g];
            for (uint8_t sfb = 0; sfb < st.max_sfb; ++sfb) {
                const uint8_t cb = st.sfb_cb[g][sfb];
                if (cb == 0 || cb > 11) continue;
                const int sf_clamped = std::clamp(st.sf[g][sfb], -100, 256);
                const float gain = std::pow(2.0f, 0.25f * static_cast<float>(sf_clamped - 160));
                const uint16_t b0 = st.sfb_tbl.offsets[sfb];
                const uint16_t b1 = st.sfb_tbl.offsets[sfb + 1];
                for (uint8_t w = 0; w < glen; ++w) {
                    const size_t woff = static_cast<size_t>(win_base + w) * win_stride;
                    for (uint16_t bin = b0; bin < b1 && woff + bin < 1024; ++bin) {
                        const int32_t qv = qspec[woff + bin];
                        if (qv != 0) {
                            const int abs_q = (qv < 0) ? -qv : qv;
                            const float dq = aac_detail::inv_quant_pow43(abs_q) * gain;
                            st.spec[woff + bin] = (qv < 0) ? -dq : dq;
                        }
                    }
                }
            }
            win_base = static_cast<uint8_t>(win_base + glen);
        }
        return true;
    }

    // Deterministic zero-mean PRNG for PNS (ISO/IEC 14496-3 §4.6.13)
    float next_pns_sample() {
        pns_rng_ = pns_rng_ * 1664525u + 1013904223u;
        return static_cast<float>(static_cast<int32_t>(pns_rng_)) * (1.0f / 2147483648.0f);
    }

    void fill_pns_band(float* dst, size_t count, int noise_energy) {
        if (count == 0) return;
        float energy = 0.0f;
        for (size_t i = 0; i < count; ++i) {
            const float r = next_pns_sample();
            dst[i] = r;
            energy += r * r;
        }
        if (energy <= 1e-20f) return;
        // Normalized [-1, 1] float target RMS = 2^(0.25 * noise_energy) / 32768 = 2^(0.25 * (noise_energy - 60))
        const float scale = std::pow(2.0f, 0.25f * static_cast<float>(noise_energy - 60)) / std::sqrt(energy);
        for (size_t i = 0; i < count; ++i) dst[i] *= scale;
    }

    void apply_pns_single(IcsState& st) {
        const uint16_t win_stride = st.hdr.is_short ? 128u : 1024u;
        uint8_t win_base = 0;
        for (uint8_t g = 0; g < st.hdr.num_groups; ++g) {
            const uint8_t glen = st.hdr.group_len[g];
            for (uint8_t sfb = 0; sfb < st.max_sfb; ++sfb) {
                if (st.sfb_cb[g][sfb] != 13) continue;
                const uint16_t b0 = st.sfb_tbl.offsets[sfb];
                const uint16_t b1 = st.sfb_tbl.offsets[sfb + 1];
                for (uint8_t w = 0; w < glen; ++w) {
                    const size_t woff = static_cast<size_t>(win_base + w) * win_stride;
                    if (woff + b1 <= 1024) {
                        fill_pns_band(st.spec.data() + woff + b0, b1 - b0, st.sf[g][sfb]);
                    }
                }
            }
            win_base = static_cast<uint8_t>(win_base + glen);
        }
    }

    void apply_pns_pair(IcsState& l, IcsState& r, bool common_win, uint8_t ms_mask_present,
                        const std::array<std::array<uint8_t, 52>, 8>& ms_used) {
        if (!common_win) {
            apply_pns_single(l);
            apply_pns_single(r);
            return;
        }
        const uint16_t win_stride = l.hdr.is_short ? 128u : 1024u;
        uint8_t win_base = 0;
        for (uint8_t g = 0; g < l.hdr.num_groups; ++g) {
            const uint8_t glen = l.hdr.group_len[g];
            for (uint8_t sfb = 0; sfb < l.max_sfb; ++sfb) {
                const bool pns_l = (l.sfb_cb[g][sfb] == 13);
                const bool pns_r = (r.sfb_cb[g][sfb] == 13);
                if (!pns_l && !pns_r) continue;
                const uint16_t b0 = l.sfb_tbl.offsets[sfb];
                const uint16_t b1 = l.sfb_tbl.offsets[sfb + 1];
                const bool correlated = pns_l && pns_r && (ms_mask_present == 1 && ms_used[g][sfb]);
                for (uint8_t w = 0; w < glen; ++w) {
                    const size_t woff = static_cast<size_t>(win_base + w) * win_stride;
                    if (woff + b1 > 1024) continue;
                    if (correlated) {
                        // Correlated noise vector shared across L and R, each scaled by its own energy
                        const uint32_t saved_rng = pns_rng_;
                        fill_pns_band(l.spec.data() + woff + b0, b1 - b0, l.sf[g][sfb]);
                        pns_rng_ = saved_rng;
                        fill_pns_band(r.spec.data() + woff + b0, b1 - b0, r.sf[g][sfb]);
                    } else {
                        if (pns_l) fill_pns_band(l.spec.data() + woff + b0, b1 - b0, l.sf[g][sfb]);
                        if (pns_r) fill_pns_band(r.spec.data() + woff + b0, b1 - b0, r.sf[g][sfb]);
                    }
                }
            }
            win_base = static_cast<uint8_t>(win_base + glen);
        }
    }

    static void apply_ms_stereo(IcsState& l, IcsState& r, uint8_t ms_mask_present,
                                const std::array<std::array<uint8_t, 52>, 8>& ms_used) {
        if (ms_mask_present != 1 && ms_mask_present != 2) return;
        const uint16_t win_stride = l.hdr.is_short ? 128u : 1024u;
        uint8_t win_base = 0;
        for (uint8_t g = 0; g < l.hdr.num_groups; ++g) {
            const uint8_t glen = l.hdr.group_len[g];
            for (uint8_t sfb = 0; sfb < l.max_sfb; ++sfb) {
                if (ms_mask_present == 1 && !ms_used[g][sfb]) continue;
                // M/S does not apply to PNS (13) or Intensity Stereo (14, 15) bands
                if (l.sfb_cb[g][sfb] >= 13 || r.sfb_cb[g][sfb] >= 13) continue;
                const uint16_t b0 = l.sfb_tbl.offsets[sfb];
                const uint16_t b1 = l.sfb_tbl.offsets[sfb + 1];
                for (uint8_t w = 0; w < glen; ++w) {
                    const size_t woff = static_cast<size_t>(win_base + w) * win_stride;
                    for (uint16_t k = b0; k < b1 && woff + k < 1024; ++k) {
                        const float m = l.spec[woff + k];
                        const float s = r.spec[woff + k];
                        l.spec[woff + k] = m + s;
                        r.spec[woff + k] = m - s;
                    }
                }
            }
            win_base = static_cast<uint8_t>(win_base + glen);
        }
    }

    static void apply_intensity_stereo(const IcsState& l, IcsState& r, uint8_t ms_mask_present,
                                       const std::array<std::array<uint8_t, 52>, 8>& ms_used) {
        const uint16_t win_stride = l.hdr.is_short ? 128u : 1024u;
        uint8_t win_base = 0;
        for (uint8_t g = 0; g < l.hdr.num_groups; ++g) {
            const uint8_t glen = l.hdr.group_len[g];
            for (uint8_t sfb = 0; sfb < l.max_sfb; ++sfb) {
                const uint8_t cb_r = r.sfb_cb[g][sfb];
                if (cb_r != 14 && cb_r != 15) continue;
                // CB 15 (INTENSITY_HCB): in-phase (+1); CB 14 (INTENSITY_HCB2): out-of-phase (-1)
                // ISO/IEC 14496-3 §4.6.8.2.3: ms_mask_present == 1 && ms_used inverts IS sign
                float sign = (cb_r == 15) ? 1.0f : -1.0f;
                if (ms_mask_present == 1 && ms_used[g][sfb]) sign = -sign;
                const float scale = sign * std::pow(2.0f, -0.25f * static_cast<float>(r.sf[g][sfb]));
                const uint16_t b0 = l.sfb_tbl.offsets[sfb];
                const uint16_t b1 = l.sfb_tbl.offsets[sfb + 1];
                for (uint8_t w = 0; w < glen; ++w) {
                    const size_t woff = static_cast<size_t>(win_base + w) * win_stride;
                    for (uint16_t k = b0; k < b1 && woff + k < 1024; ++k) {
                        r.spec[woff + k] = l.spec[woff + k] * scale;
                    }
                }
            }
            win_base = static_cast<uint8_t>(win_base + glen);
        }
    }

    // Full ISO/IEC 14496-3 §4.6.9 Temporal Noise Shaping (all-pole IIR synthesis filter)
    void apply_tns(IcsState& st) const {
        if (!st.tns.present) return;
        const int num_win = st.hdr.is_short ? 8 : 1;
        const uint16_t win_stride = st.hdr.is_short ? 128u : 1024u;
        const int max_order = st.hdr.is_short ? 7 : 12; // AAC-LC limits (up to 20 safe)
        const int tns_max_bands = static_cast<int>(aac_detail::get_tns_max_bands(sample_rate_, st.hdr.is_short));
        const int max_sfb = static_cast<int>(st.max_sfb);

        const int tns_limit = std::min<int>(max_sfb, tns_max_bands);

        for (int w = 0; w < num_win; ++w) {
            int bottom = tns_limit;
            const size_t woff = static_cast<size_t>(w) * win_stride;
            for (uint8_t f = 0; f < st.tns.n_filt[w]; ++f) {
                const int top = bottom;
                bottom = std::max(0, top - static_cast<int>(st.tns.length[w][f]));
                const int order = std::min<int>(st.tns.order[w][f], std::min(max_order, 20));
                if (order <= 0) continue;

                const int start_bin = static_cast<int>(st.sfb_tbl.offsets[std::min(bottom, tns_limit)]);
                const int end_bin   = static_cast<int>(st.sfb_tbl.offsets[std::min(top, tns_limit)]);
                const int size = end_bin - start_bin;
                if (size <= 0) continue;

                // Inverse-quantize reflection coefficients (ISO/IEC 14496-3 §4.6.9.3)
                const int res = st.tns.coef_res[w] ? 4 : 3;
                const float iqfac   = (static_cast<float>(1 << (res - 1)) - 0.5f) / (aac_detail::kPi * 0.5f);
                const float iqfac_m = (static_cast<float>(1 << (res - 1)) + 0.5f) / (aac_detail::kPi * 0.5f);
                float tmp[32]{};
                for (int i = 0; i < order; ++i) {
                    const float c = static_cast<float>(st.tns.coef[w][f][i]);
                    tmp[i] = std::sin(c / ((c >= 0.0f) ? iqfac : iqfac_m));
                }

                // Step-up conversion from reflection coefficients to direct-form LPC coefficients
                float lpc[32]{};
                lpc[0] = 1.0f;
                for (int m = 1; m <= order; ++m) {
                    float b[32]{};
                    for (int i = 1; i < m; ++i) b[i] = lpc[i] + tmp[m - 1] * lpc[m - i];
                    for (int i = 1; i < m; ++i) lpc[i] = b[i];
                    lpc[m] = tmp[m - 1];
                }

                // All-pole IIR filter along frequency bins (forward: inc=+1, backward: inc=-1)
                const bool backward = (st.tns.direction[w][f] != 0);
                int idx = backward ? (end_bin - 1) : start_bin;
                const int inc = backward ? -1 : 1;
                float state[32]{};
                for (int n = 0; n < size; ++n, idx += inc) {
                    float y = st.spec[woff + static_cast<size_t>(idx)];
                    for (int i = 0; i < order; ++i) y -= lpc[i + 1] * state[i];
                    for (int i = order - 1; i > 0; --i) state[i] = state[i - 1];
                    state[0] = y;
                    st.spec[woff + static_cast<size_t>(idx)] = y;
                }
            }
        }
    }

    // Complete ISO/IEC 14496-3 §4.6.11 filterbank: all 4 window sequences & Sine/KBD transitions
    void synthesize_channel(uint32_t ch, const float* spec, uint8_t win_seq,
                            uint8_t win_shape, float* out_pcm) {
        const uint8_t prev_shape = prev_window_shape_[ch];

        auto ensure_windowed_overlap = [&]() {
            if (overlap_unwindowed_[ch]) {
                const auto& pw = aac_detail::aac_window(1024, prev_shape);
                for (size_t i = 0; i < 1024; ++i) overlap_[ch][i] *= pw[1024 + i];
                overlap_unwindowed_[ch] = false;
            }
        };

        if (win_seq == kOnlyLong || win_seq == kLongStart) {
            std::array<float, 2048> td{};
            aac_detail::imdct_pow2(spec, td.data(), 1024);
            const auto& lw_prev = aac_detail::aac_window(1024, prev_shape);
            if (overlap_unwindowed_[ch]) {
                // Accelerated via rivr SSA/SIMD JIT when available!
                dsp_ops().window_overlap_add(out_pcm, td.data(), overlap_[ch].data(), lw_prev.data(), 1024);
            } else {
                for (size_t i = 0; i < 1024; ++i) {
                    out_pcm[i] = td[i] * lw_prev[i] + overlap_[ch][i];
                }
            }

            if (win_seq == kOnlyLong) {
                std::memcpy(overlap_[ch].data(), td.data() + 1024, 1024 * sizeof(float));
                overlap_unwindowed_[ch] = true;
            } else {
                // LONG_START_SEQUENCE right half: 448 ones, 128 right-half short window, 448 zeros
                const auto& sw_cur = aac_detail::aac_window(128, win_shape);
                for (size_t i = 0; i < 448; ++i) overlap_[ch][i] = td[1024 + i];
                for (size_t i = 0; i < 128; ++i) overlap_[ch][448 + i] = td[1024 + 448 + i] * sw_cur[128 + i];
                for (size_t i = 576; i < 1024; ++i) overlap_[ch][i] = 0.0f;
                overlap_unwindowed_[ch] = false;
            }
        } else if (win_seq == kLongStop) {
            std::array<float, 2048> td{};
            aac_detail::imdct_pow2(spec, td.data(), 1024);
            ensure_windowed_overlap();
            // LONG_STOP_SEQUENCE left half: 448 zeros, 128 left-half short window, 448 ones
            const auto& sw_prev = aac_detail::aac_window(128, prev_shape);
            for (size_t i = 0; i < 448; ++i) out_pcm[i] = overlap_[ch][i];
            for (size_t i = 0; i < 128; ++i) out_pcm[448 + i] = overlap_[ch][448 + i] + td[448 + i] * sw_prev[i];
            for (size_t i = 576; i < 1024; ++i) out_pcm[i] = overlap_[ch][i] + td[i];
            std::memcpy(overlap_[ch].data(), td.data() + 1024, 1024 * sizeof(float));
            overlap_unwindowed_[ch] = true;
        } else {
            // EIGHT_SHORT_SEQUENCE: 8 x 128-point IMDCT with prev_shape on window 0 left half
            ensure_windowed_overlap();
            const auto& sw_prev = aac_detail::aac_window(128, prev_shape);
            const auto& sw_cur  = aac_detail::aac_window(128, win_shape);
            std::array<float, 2048> accum{};
            std::memcpy(accum.data(), overlap_[ch].data(), 1024 * sizeof(float));
            for (int w = 0; w < 8; ++w) {
                std::array<float, 256> td{};
                aac_detail::imdct_pow2(spec + w * 128, td.data(), 128);
                const size_t base = 448u + static_cast<size_t>(w) * 128u;
                const auto& sw_l = (w == 0) ? sw_prev : sw_cur;
                for (size_t i = 0; i < 128; ++i) accum[base + i]       += td[i]       * sw_l[i];
                for (size_t i = 0; i < 128; ++i) accum[base + 128 + i] += td[128 + i] * sw_cur[128 + i];
            }
            std::memcpy(out_pcm, accum.data(), 1024 * sizeof(float));
            std::memcpy(overlap_[ch].data(), accum.data() + 1024, 1024 * sizeof(float));
            overlap_unwindowed_[ch] = false;
        }

        prev_window_shape_[ch] = win_shape;
    }

    StreamInfo stream_;
    uint32_t sample_rate_ = 48000;
    uint32_t channels_ = 2;
    std::array<std::array<float, 1024>, kMaxChannels> overlap_{};
    std::array<bool, kMaxChannels> overlap_unwindowed_{};
    std::array<uint8_t, kMaxChannels> prev_window_shape_{};
    uint32_t pns_rng_ = 0x1F2E3D4Cu;
};

} // namespace media
