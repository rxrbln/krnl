// Dependency-free, big-endian-safe JPEG XL (ISO/IEC 18181-1) VarDCT & Modular decoder
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "common/image_png.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace usr {

struct JxlInfo {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t bits_per_sample = 8;
    uint32_t num_extra_channels = 0;
    bool     xyb_encoded = true;
    bool     has_alpha = false;
    bool     is_container = false;
    bool     has_animation = false;
};

struct JxlFrame {
    ImageRgba image;
    uint32_t  duration_ms = 0;
};

namespace jxl_detail {

// ---------------------------------------------------------------------------
// Utility math helpers
// ---------------------------------------------------------------------------

inline uint32_t ceil_log2(uint32_t x) {
    if (x <= 1u) return 0u;
    uint32_t v = x - 1u;
    uint32_t r = 0u;
    while (v > 0u) { v >>= 1; ++r; }
    return r;
}

inline uint32_t floor_log2_nonzero(uint64_t x) {
    uint32_t r = 0u;
    while (x > 1u) { x >>= 1; ++r; }
    return r;
}

inline size_t div_ceil(size_t a, size_t b) {
    return (a + b - 1u) / b;
}

inline int32_t unpack_signed(uint32_t u) {
    return static_cast<int32_t>((u >> 1) ^ (0u - (u & 1u)));
}

inline int64_t mirror_coord(int64_t x, int64_t sz) {
    if (sz <= 1) return 0;
    while (x < 0 || x >= sz) {
        if (x < 0) x = -x - 1;
        if (x >= sz) x = 2 * sz - 1 - x;
    }
    return x;
}

inline float jxl_cbrtf(float x) {
    if (x == 0.0f) return 0.0f;
    float ax = std::fabs(x);
    uint32_t u = 0;
    std::memcpy(&u, &ax, 4);
    u = u / 3u + 0x2A517D47u;
    float y = 0.0f;
    std::memcpy(&y, &u, 4);
    // Three Newton-Raphson steps achieve full IEEE-754 float32 precision without std::pow()
    if (y > 0.0f) {
        y = (2.0f * y + ax / (y * y)) * (1.0f / 3.0f);
        y = (2.0f * y + ax / (y * y)) * (1.0f / 3.0f);
        y = (2.0f * y + ax / (y * y)) * (1.0f / 3.0f);
    }
    return (x < 0.0f) ? -y : y;
}

// ---------------------------------------------------------------------------
// ISO/IEC 18181-1 LSB-first BitReader (big-endian safe)
// ---------------------------------------------------------------------------

struct BitReader {
    const uint8_t* data = nullptr;
    size_t len = 0;
    size_t byte_pos = 0;
    uint64_t buf = 0;
    unsigned bits_in_buf = 0;
    size_t bits_overread = 0;
    bool unhealthy = false;

    BitReader() = default;
    BitReader(const uint8_t* d, size_t l) : data(d), len(l) {}

    void refill() {
        while (bits_in_buf <= 56u) {
            if (byte_pos < len) {
                buf |= static_cast<uint64_t>(data[byte_pos++]) << bits_in_buf;
                bits_in_buf += 8u;
            } else {
                // Virtual zero padding past end (tracked via bits_overread)
                bits_in_buf += 8u;
                bits_overread += 8u;
            }
        }
    }

    size_t total_bits_consumed() const {
        size_t total_loaded = byte_pos * 8u + bits_overread;
        return (total_loaded >= bits_in_buf) ? (total_loaded - bits_in_buf) : 0u;
    }

    bool ok() const {
        return !unhealthy && total_bits_consumed() <= len * 8u;
    }

    void mark_unhealthy() { unhealthy = true; }

    uint64_t peek_bits(unsigned n) {
        if (n == 0u) return 0u;
        if (bits_in_buf < n) refill();
        return (n >= 64u) ? buf : (buf & ((1ULL << n) - 1ULL));
    }

    void consume(unsigned n) {
        if (n == 0u) return;
        if (bits_in_buf < n) refill();
        buf = (n >= 64u) ? 0ULL : (buf >> n);
        bits_in_buf = (bits_in_buf >= n) ? (bits_in_buf - n) : 0u;
    }

    uint64_t read_bits(unsigned n) {
        if (n == 0u) return 0u;
        if (n <= 56u) {
            if (bits_in_buf < n) refill();
            uint64_t v = buf & ((1ULL << n) - 1ULL);
            buf >>= n;
            bits_in_buf -= n;
            return v;
        }
        uint64_t lo = read_bits(32u);
        uint64_t hi = read_bits(n - 32u);
        return lo | (hi << 32u);
    }

    bool read_bool() { return read_bits(1u) != 0u; }

    bool zero_pad_to_byte() {
        unsigned rem = static_cast<unsigned>(total_bits_consumed() & 7u);
        if (rem != 0u) {
            uint64_t pad = read_bits(8u - rem);
            if (pad != 0u) { unhealthy = true; return false; }
        }
        return ok();
    }

    uint32_t read_u32(uint32_t c0, unsigned b0, uint32_t c1, unsigned b1,
                      uint32_t c2, unsigned b2, uint32_t c3, unsigned b3) {
        uint32_t sel = static_cast<uint32_t>(read_bits(2u));
        switch (sel) {
        case 0u: return c0 + static_cast<uint32_t>(read_bits(b0));
        case 1u: return c1 + static_cast<uint32_t>(read_bits(b1));
        case 2u: return c2 + static_cast<uint32_t>(read_bits(b2));
        default: return c3 + static_cast<uint32_t>(read_bits(b3));
        }
    }

    uint64_t read_u64() {
        uint32_t sel = static_cast<uint32_t>(read_bits(2u));
        if (sel == 0u) return 0u;
        if (sel == 1u) return 1u + read_bits(4u);
        if (sel == 2u) return 17u + read_bits(8u);
        uint64_t v = read_bits(12u);
        unsigned shift = 12u;
        while (read_bool()) {
            if (shift == 60u) {
                v |= read_bits(4u) << 60u;
                break;
            }
            v |= read_bits(8u) << shift;
            shift += 8u;
        }
        return v;
    }

    uint32_t read_enum() {
        return read_u32(0u, 0u, 1u, 0u, 2u, 4u, 18u, 6u);
    }

    bool read_f16(float& out) {
        uint32_t u = static_cast<uint32_t>(read_bits(16u));
        uint32_t sign = (u >> 15u) & 1u;
        uint32_t exp = (u >> 10u) & 31u;
        uint32_t mant = u & 1023u;
        if (exp == 31u) { unhealthy = true; return false; }
        float v = 0.0f;
        if (exp == 0u) {
            v = static_cast<float>(mant) * (1.0f / 16777216.0f);
        } else {
            v = std::ldexp(static_cast<float>(1024u + mant), static_cast<int>(exp) - 25);
        }
        out = sign ? -v : v;
        return ok();
    }

    bool skip_extensions() {
        uint64_t exts = read_u64();
        if (!ok()) return false;
        if (exts == 0u) return true;
        uint64_t total_bits = 0u;
        for (unsigned b = 0u; b < 64u; ++b) {
            if ((exts >> b) & 1ULL) {
                uint64_t sz = read_u64();
                if (!ok() || sz > (len * 8u) || total_bits > (len * 8u) - sz) {
                    unhealthy = true;
                    return false;
                }
                total_bits += sz;
            }
        }
        while (total_bits > 0u) {
            unsigned chunk = static_cast<unsigned>(std::min<uint64_t>(total_bits, 32u));
            read_bits(chunk);
            total_bits -= chunk;
        }
        return ok();
    }
};

// ---------------------------------------------------------------------------
// ISOBMFF JXL container extraction (supports raw 0xFF 0x0A, jxlc, and jxlp)
// ---------------------------------------------------------------------------

inline bool extract_codestream(const uint8_t* data, size_t len,
                               std::vector<uint8_t>& cs, bool& is_container) {
    if (!data || len < 2u) return false;
    if (data[0] == 0xFFu && data[1] == 0x0Au) {
        is_container = false;
        cs.assign(data, data + len);
        return true;
    }
    static constexpr uint8_t kBoxSig[12] = {
        0x00, 0x00, 0x00, 0x0C, 0x4A, 0x58, 0x4C, 0x20, 0x0D, 0x0A, 0x87, 0x0A
    };
    if (len < 12u || std::memcmp(data, kBoxSig, 12u) != 0) return false;
    is_container = true;
    cs.clear();

    size_t pos = 0u;
    while (pos + 8u <= len) {
        uint64_t box_sz = abi::rd_be32(data + pos);
        const uint8_t* type = data + pos + 4u;
        size_t hdr_sz = 8u;
        if (box_sz == 1u) {
            if (pos + 16u > len) return false;
            box_sz = abi::rd_be64(data + pos + 8u);
            hdr_sz = 16u;
        } else if (box_sz == 0u) {
            box_sz = len - pos;
        }
        if (box_sz < hdr_sz || box_sz > len - pos) return false;
        const uint8_t* payload = data + pos + hdr_sz;
        size_t plen = static_cast<size_t>(box_sz - hdr_sz);

        if (std::memcmp(type, "jxlc", 4u) == 0) {
            cs.insert(cs.end(), payload, payload + plen);
        } else if (std::memcmp(type, "jxlp", 4u) == 0) {
            if (plen < 4u) return false;
            // First 4 bytes are big-endian sequence counter (bit 31 = last partial box)
            cs.insert(cs.end(), payload + 4u, payload + plen);
        }
        // Skip ftyp, jxll, colr, Exif, xml , brob, jbrd, etc.
        pos += static_cast<size_t>(box_sz);
    }
    return cs.size() >= 2u && cs[0] == 0xFFu && cs[1] == 0x0Au;
}

// ---------------------------------------------------------------------------
// Entropy Coding (ISO/IEC 18181-1 Annex C): Prefix + rANS + LZ77 + ClusterMap
// ---------------------------------------------------------------------------

static constexpr uint32_t kAnsLogTabSize = 12u;
static constexpr uint32_t kAnsTabSize = 1u << kAnsLogTabSize;
static constexpr uint32_t kAnsTabMask = kAnsTabSize - 1u;
static constexpr uint32_t kAnsSignature = 0x13u;
static constexpr uint32_t kPrefixMaxBits = 15u;
static constexpr uint32_t kHuffRootBits = 8u;
static constexpr size_t   kLz77WindowSize = 1u << 20;
static constexpr size_t   kLz77WindowMask = kLz77WindowSize - 1u;

static constexpr int8_t kSpecialDistances[120][2] = {
    {0, 1},  {1, 0},  {1, 1},  {-1, 1}, {0, 2},  {2, 0},  {1, 2},  {-1, 2},
    {2, 1},  {-2, 1}, {2, 2},  {-2, 2}, {0, 3},  {3, 0},  {1, 3},  {-1, 3},
    {3, 1},  {-3, 1}, {2, 3},  {-2, 3}, {3, 2},  {-3, 2}, {0, 4},  {4, 0},
    {1, 4},  {-1, 4}, {4, 1},  {-4, 1}, {3, 3},  {-3, 3}, {2, 4},  {-2, 4},
    {4, 2},  {-4, 2}, {0, 5},  {3, 4},  {-3, 4}, {4, 3},  {-4, 3}, {5, 0},
    {1, 5},  {-1, 5}, {5, 1},  {-5, 1}, {2, 5},  {-2, 5}, {5, 2},  {-5, 2},
    {4, 4},  {-4, 4}, {3, 5},  {-3, 5}, {5, 3},  {-5, 3}, {0, 6},  {6, 0},
    {1, 6},  {-1, 6}, {6, 1},  {-6, 1}, {2, 6},  {-2, 6}, {6, 2},  {-6, 2},
    {4, 5},  {-4, 5}, {5, 4},  {-5, 4}, {3, 6},  {-3, 6}, {6, 3},  {-6, 3},
    {0, 7},  {7, 0},  {1, 7},  {-1, 7}, {5, 5},  {-5, 5}, {7, 1},  {-7, 1},
    {4, 6},  {-4, 6}, {6, 4},  {-6, 4}, {2, 7},  {-2, 7}, {7, 2},  {-7, 2},
    {3, 7},  {-3, 7}, {7, 3},  {-7, 3}, {5, 6},  {-5, 6}, {6, 5},  {-6, 5},
    {8, 0},  {4, 7},  {-4, 7}, {7, 4},  {-7, 4}, {8, 1},  {8, 2},  {6, 6},
    {-6, 6}, {8, 3},  {5, 7},  {-5, 7}, {7, 5},  {-7, 5}, {8, 4},  {6, 7},
    {-6, 7}, {7, 6},  {-7, 6}, {8, 5},  {7, 7},  {-7, 7}, {8, 6},  {8, 7}
};

inline uint32_t read_varlen_u8(BitReader& br) {
    if (!br.read_bool()) return 0u;
    uint32_t nb = static_cast<uint32_t>(br.read_bits(3u));
    if (nb == 0u) return 1u;
    return (1u << nb) + static_cast<uint32_t>(br.read_bits(nb));
}

inline uint32_t read_varlen_u16(BitReader& br) {
    if (!br.read_bool()) return 0u;
    uint32_t nb = static_cast<uint32_t>(br.read_bits(4u));
    if (nb == 0u) return 1u;
    return (1u << nb) + static_cast<uint32_t>(br.read_bits(nb));
}

struct HybridUintConfig {
    uint32_t split_exponent = 4u;
    uint32_t split_token = 16u;
    uint32_t msb_in_token = 2u;
    uint32_t lsb_in_token = 0u;

    bool read(BitReader& br, uint32_t log_alpha_size) {
        split_exponent = static_cast<uint32_t>(br.read_bits(ceil_log2(log_alpha_size + 1u)));
        if (split_exponent > log_alpha_size) return false;
        split_token = 1u << split_exponent;
        msb_in_token = 0u;
        lsb_in_token = 0u;
        if (split_exponent != log_alpha_size) {
            msb_in_token = static_cast<uint32_t>(br.read_bits(ceil_log2(split_exponent + 1u)));
            if (msb_in_token > split_exponent) return false;
            lsb_in_token = static_cast<uint32_t>(
                br.read_bits(ceil_log2(split_exponent - msb_in_token + 1u)));
        }
        return (msb_in_token + lsb_in_token <= split_exponent) && br.ok();
    }

    uint32_t decode(uint32_t token, BitReader& br) const {
        if (token < split_token) return token;
        uint32_t n = split_exponent - (msb_in_token + lsb_in_token) +
                     ((token - split_token) >> (msb_in_token + lsb_in_token));
        if (n > 31u) { br.mark_unhealthy(); return 0u; }
        uint32_t low = token & ((1u << lsb_in_token) - 1u);
        uint32_t t = token >> lsb_in_token;
        uint64_t extra = br.read_bits(n);
        uint64_t hi = (1ULL << msb_in_token) | (t & ((1u << msb_in_token) - 1u));
        uint64_t res = (((hi << n) | extra) << lsb_in_token) | low;
        return static_cast<uint32_t>(res);
    }
};

// Two-level canonical Huffman prefix code (ISO/IEC 18181-1 §C.3.5.4)
struct PrefixCode {
    struct Entry {
        uint8_t  bits = 0;   // <= root_bits: direct symbol; > root_bits: subtable shift (bits - root_bits)
        uint16_t val = 0;    // direct symbol or subtable offset
    };
    std::vector<Entry> table;
    uint32_t root_bits = kHuffRootBits;

    static bool build_table(const uint8_t* lengths, size_t nsyms,
                            uint32_t rbits, std::vector<Entry>& out) {
        uint32_t counts[kPrefixMaxBits + 1u]{};
        uint32_t max_len = 0u;
        size_t nonzero = 0u;
        uint16_t single_sym = 0u;
        for (size_t i = 0u; i < nsyms; ++i) {
            if (lengths[i] > kPrefixMaxBits) return false;
            if (lengths[i] != 0u) {
                ++counts[lengths[i]];
                if (lengths[i] > max_len) max_len = lengths[i];
                ++nonzero;
                single_sym = static_cast<uint16_t>(i);
            }
        }
        out.assign(1u << rbits, Entry{0u, 0u});
        if (nonzero == 0u) return false;
        if (nonzero == 1u) {
            for (auto& e : out) { e.bits = 0u; e.val = single_sym; }
            return true;
        }
        // Check Kraft inequality
        uint32_t space = 1u << kPrefixMaxBits;
        for (uint32_t l = 1u; l <= kPrefixMaxBits; ++l) {
            uint32_t need = counts[l] << (kPrefixMaxBits - l);
            if (need > space) return false;
            space -= need;
        }
        if (space != 0u) return false;

        // Sort symbols by (length, symbol)
        uint32_t offs[kPrefixMaxBits + 1u]{};
        uint32_t total = 0u;
        for (uint32_t l = 1u; l <= max_len; ++l) {
            offs[l] = total;
            total += counts[l];
        }
        std::vector<uint16_t> sorted(total);
        for (size_t s = 0u; s < nsyms; ++s) {
            if (lengths[s] != 0u) sorted[offs[lengths[s]]++] = static_cast<uint16_t>(s);
        }

        // Canonical bit-reversed code assignment (Brotli / JXL order)
        auto next_code = [](uint32_t key, uint32_t len) -> uint32_t {
            uint32_t bit = 1u << (len - 1u);
            while (key & bit) bit >>= 1;
            if (bit == 0u) return 0u;
            return (key & (bit - 1u)) + bit;
        };

        uint32_t key = 0u;
        size_t idx = 0u;
        // Fill root table entries (len <= rbits)
        for (uint32_t len = 1u; len <= std::min(max_len, rbits); ++len) {
            uint32_t step = 1u << len;
            for (uint32_t c = 0u; c < counts[len]; ++c) {
                uint16_t sym = sorted[idx++];
                for (uint32_t p = key; p < (1u << rbits); p += step) {
                    out[p] = Entry{static_cast<uint8_t>(len), sym};
                }
                key = next_code(key, len);
            }
        }
        if (max_len <= rbits) return true;

        // Fill secondary subtables (len > rbits)
        // Determine max subtable bit depth per root bucket
        uint32_t root_mask = (1u << rbits) - 1u;
        uint32_t sub_max[1u << kHuffRootBits]{};
        {
            uint32_t k2 = key;
            for (uint32_t len = rbits + 1u; len <= max_len; ++len) {
                for (uint32_t c = 0u; c < counts[len]; ++c) {
                    uint32_t rb = k2 & root_mask;
                    if (len - rbits > sub_max[rb]) sub_max[rb] = len - rbits;
                    k2 = next_code(k2, len);
                }
            }
        }
        for (uint32_t rb = 0u; rb < (1u << rbits); ++rb) {
            if (sub_max[rb] > 0u) {
                uint32_t off = static_cast<uint32_t>(out.size());
                out[rb] = Entry{static_cast<uint8_t>(rbits + sub_max[rb]),
                                static_cast<uint16_t>(off)};
                out.resize(out.size() + (1u << sub_max[rb]), Entry{0u, 0u});
            }
        }
        for (uint32_t len = rbits + 1u; len <= max_len; ++len) {
            uint32_t sub_len = len - rbits;
            uint32_t step = 1u << sub_len;
            for (uint32_t c = 0u; c < counts[len]; ++c) {
                uint16_t sym = sorted[idx++];
                uint32_t rb = key & root_mask;
                uint32_t sub_key = key >> rbits;
                uint32_t sub_sz = 1u << sub_max[rb];
                uint32_t off = out[rb].val;
                for (uint32_t p = sub_key; p < sub_sz; p += step) {
                    out[off + p] = Entry{static_cast<uint8_t>(sub_len), sym};
                }
                key = next_code(key, len);
            }
        }
        return true;
    }

    bool read(BitReader& br, size_t alphabet_size) {
        if (alphabet_size == 0u || alphabet_size > (1u << kPrefixMaxBits)) return false;
        if (alphabet_size == 1u) {
            table.assign(1u << kHuffRootBits, Entry{0u, 0u});
            return true;
        }
        uint32_t hskip = static_cast<uint32_t>(br.read_bits(2u));
        if (hskip == 1u) {
            // Simple prefix code (1..4 symbols)
            uint32_t max_bits = ceil_log2(static_cast<uint32_t>(alphabet_size));
            uint32_t nsym = static_cast<uint32_t>(br.read_bits(2u)) + 1u;
            uint16_t syms[4]{};
            for (uint32_t i = 0u; i < nsym; ++i) {
                uint32_t s = static_cast<uint32_t>(br.read_bits(max_bits));
                if (s >= alphabet_size) return false;
                syms[i] = static_cast<uint16_t>(s);
            }
            for (uint32_t i = 0u; i < nsym; ++i) {
                for (uint32_t j = i + 1u; j < nsym; ++j) {
                    if (syms[i] == syms[j]) return false;
                }
            }
            uint32_t tree_sel = (nsym == 4u) ? static_cast<uint32_t>(br.read_bits(1u)) : 0u;
            if (!br.ok()) return false;
            std::vector<uint8_t> lens(alphabet_size, 0u);
            if (nsym == 1u) {
                table.assign(1u << kHuffRootBits, Entry{0u, syms[0]});
                return true;
            } else if (nsym == 2u) {
                lens[syms[0]] = 1u; lens[syms[1]] = 1u;
            } else if (nsym == 3u) {
                lens[syms[0]] = 1u; lens[syms[1]] = 2u; lens[syms[2]] = 2u;
            } else if (tree_sel == 0u) {
                lens[syms[0]] = 2u; lens[syms[1]] = 2u; lens[syms[2]] = 2u; lens[syms[3]] = 2u;
            } else {
                lens[syms[0]] = 1u; lens[syms[1]] = 2u; lens[syms[2]] = 3u; lens[syms[3]] = 3u;
            }
            return build_table(lens.data(), alphabet_size, kHuffRootBits, table);
        }

        // Complex prefix code
        static constexpr uint8_t kClOrder[18] = {
            1, 2, 3, 4, 0, 5, 17, 6, 16, 7, 8, 9, 10, 11, 12, 13, 14, 15
        };
        static constexpr uint8_t kClStatic[16][2] = {
            {2, 0}, {2, 4}, {2, 3}, {3, 2}, {2, 0}, {2, 4}, {2, 3}, {4, 1},
            {2, 0}, {2, 4}, {2, 3}, {3, 2}, {2, 0}, {2, 4}, {2, 3}, {4, 5}
        };
        uint8_t cl_lens[18]{};
        int space = 32;
        int num_codes = 0;
        for (uint32_t i = hskip; i < 18u && space > 0; ++i) {
            uint32_t idx = static_cast<uint32_t>(br.peek_bits(4u));
            br.consume(kClStatic[idx][0]);
            uint8_t v = kClStatic[idx][1];
            cl_lens[kClOrder[i]] = v;
            if (v != 0u) {
                space -= (32 >> v);
                ++num_codes;
            }
        }
        if (!br.ok() || (num_codes != 1 && space != 0)) return false;

        std::vector<Entry> cl_tab;
        if (!build_table(cl_lens, 18u, 5u, cl_tab)) return false;

        std::vector<uint8_t> lens(alphabet_size, 0u);
        size_t sym = 0u;
        uint8_t prev_len = 8u;
        int repeat = 0;
        uint8_t repeat_len = 0u;
        int sym_space = 32768;
        while (sym < alphabet_size && sym_space > 0) {
            uint32_t p = static_cast<uint32_t>(br.peek_bits(5u));
            Entry e = cl_tab[p];
            br.consume(e.bits);
            uint8_t cl = static_cast<uint8_t>(e.val);
            if (cl < 16u) {
                repeat = 0;
                lens[sym++] = cl;
                if (cl != 0u) {
                    prev_len = cl;
                    sym_space -= (32768 >> cl);
                }
            } else {
                unsigned extra_bits = static_cast<unsigned>(cl - 14u);
                uint8_t new_len = (cl == 16u) ? prev_len : 0u;
                if (repeat_len != new_len) {
                    repeat = 0;
                    repeat_len = new_len;
                }
                int old_repeat = repeat;
                if (repeat > 0) {
                    if (repeat - 2 > (1 << 24)) return false;
                    repeat = static_cast<int>(static_cast<uint32_t>(repeat - 2) << extra_bits);
                }
                repeat += static_cast<int>(br.read_bits(extra_bits)) + 3;
                int delta = repeat - old_repeat;
                if (delta <= 0 || sym + static_cast<size_t>(delta) > alphabet_size) return false;
                for (int k = 0; k < delta; ++k) lens[sym++] = repeat_len;
                if (repeat_len != 0u) sym_space -= delta << (15u - repeat_len);
            }
        }
        if (!br.ok() || sym_space != 0) return false;
        return build_table(lens.data(), alphabet_size, kHuffRootBits, table);
    }

    uint32_t decode(BitReader& br) const {
        uint32_t idx = static_cast<uint32_t>(br.peek_bits(kHuffRootBits));
        Entry e = table[idx];
        if (e.bits <= kHuffRootBits) {
            br.consume(e.bits);
            return e.val;
        }
        br.consume(kHuffRootBits);
        unsigned sub_bits = e.bits - kHuffRootBits;
        uint32_t sub_idx = static_cast<uint32_t>(br.peek_bits(sub_bits));
        Entry se = table[e.val + sub_idx];
        br.consume(se.bits);
        return se.val;
    }
};

// rANS alias table entry (12-bit precision, 4096 total)
struct AliasEntry {
    uint8_t  cutoff = 0;
    uint8_t  right_value = 0;
    uint16_t freq0 = 0;
    uint16_t offsets1 = 0;
    uint16_t freq1 = 0;
};

inline bool init_alias_table(std::vector<int32_t> dist, uint32_t log_alpha_size,
                             AliasEntry* out) {
    const uint32_t range = kAnsTabSize;
    const size_t table_size = size_t{1} << log_alpha_size;
    while (!dist.empty() && dist.back() == 0) dist.pop_back();
    if (dist.empty()) dist.push_back(static_cast<int32_t>(range));
    if (dist.size() > table_size) return false;
    const uint32_t entry_size = range >> log_alpha_size;

    int single_sym = -1;
    int sum = 0;
    for (size_t s = 0u; s < dist.size(); ++s) {
        if (dist[s] < 0) return false;
        sum += dist[s];
        if (dist[s] == static_cast<int32_t>(range)) single_sym = static_cast<int>(s);
    }
    if (static_cast<uint32_t>(sum) != range) return false;

    if (single_sym >= 0) {
        for (size_t i = 0u; i < table_size; ++i) {
            out[i].cutoff = 0u;
            out[i].right_value = static_cast<uint8_t>(single_sym);
            out[i].freq0 = 0u;
            out[i].offsets1 = static_cast<uint16_t>(entry_size * i);
            out[i].freq1 = static_cast<uint16_t>(range);
        }
        return true;
    }

    std::vector<uint32_t> underfull, overfull, cutoffs(table_size, 0u);
    for (size_t i = 0u; i < dist.size(); ++i) {
        cutoffs[i] = static_cast<uint32_t>(dist[i]);
        if (cutoffs[i] > entry_size) overfull.push_back(static_cast<uint32_t>(i));
        else if (cutoffs[i] < entry_size) underfull.push_back(static_cast<uint32_t>(i));
    }
    for (size_t i = dist.size(); i < table_size; ++i) {
        underfull.push_back(static_cast<uint32_t>(i));
    }

    while (!overfull.empty()) {
        uint32_t oi = overfull.back(); overfull.pop_back();
        if (underfull.empty()) return false;
        uint32_t ui = underfull.back(); underfull.pop_back();
        uint32_t by = entry_size - cutoffs[ui];
        cutoffs[oi] -= by;
        out[ui].right_value = static_cast<uint8_t>(oi);
        out[ui].offsets1 = static_cast<uint16_t>(cutoffs[oi]);
        if (cutoffs[oi] < entry_size) underfull.push_back(oi);
        else if (cutoffs[oi] > entry_size) overfull.push_back(oi);
    }

    for (size_t i = 0u; i < table_size; ++i) {
        if (cutoffs[i] == entry_size) {
            out[i].right_value = static_cast<uint8_t>(i);
            out[i].offsets1 = 0u;
            out[i].cutoff = 0u;
        } else {
            out[i].offsets1 = static_cast<uint16_t>(out[i].offsets1 - cutoffs[i]);
            out[i].cutoff = static_cast<uint8_t>(cutoffs[i]);
        }
        uint32_t f0 = (i < dist.size()) ? static_cast<uint32_t>(dist[i]) : 0u;
        uint32_t i1 = out[i].right_value;
        uint32_t f1 = (i1 < dist.size()) ? static_cast<uint32_t>(dist[i1]) : 0u;
        out[i].freq0 = static_cast<uint16_t>(f0);
        out[i].freq1 = static_cast<uint16_t>(f1);
    }
    return true;
}

inline bool read_rans_histogram(BitReader& br, std::vector<int32_t>& counts) {
    counts.clear();
    if (br.read_bool()) {
        // Simple histogram (1 or 2 symbols)
        uint32_t nsym = br.read_bool() ? 2u : 1u;
        uint32_t syms[2]{};
        uint32_t max_sym = 0u;
        for (uint32_t i = 0u; i < nsym; ++i) {
            syms[i] = read_varlen_u8(br);
            if (syms[i] > max_sym) max_sym = syms[i];
        }
        counts.assign(max_sym + 1u, 0);
        if (nsym == 1u) {
            counts[syms[0]] = static_cast<int32_t>(kAnsTabSize);
        } else {
            if (syms[0] == syms[1]) return false;
            int32_t c0 = static_cast<int32_t>(br.read_bits(kAnsLogTabSize));
            counts[syms[0]] = c0;
            counts[syms[1]] = static_cast<int32_t>(kAnsTabSize) - c0;
        }
        return br.ok();
    }
    if (br.read_bool()) {
        // Flat histogram
        uint32_t alpha = read_varlen_u8(br) + 1u;
        if (alpha > kAnsTabSize) return false;
        int32_t base = static_cast<int32_t>(kAnsTabSize / alpha);
        uint32_t rem = kAnsTabSize % alpha;
        counts.assign(alpha, base);
        for (uint32_t i = 0u; i < rem; ++i) ++counts[i];
        return br.ok();
    }

    // General histogram
    uint32_t log = 0u;
    for (; log < 3u; ++log) {
        if (!br.read_bool()) break;
    }
    uint32_t shift = (static_cast<uint32_t>(br.read_bits(log)) | (1u << log)) - 1u;
    if (shift > kAnsLogTabSize + 1u) return false;

    const size_t length = read_varlen_u8(br) + 3u;
    counts.assign(length, 0);

    static constexpr uint8_t kLogCountHuff[128][2] = {
        {3, 10}, {7, 12}, {3, 7}, {4, 3}, {3, 6}, {3, 8}, {3, 9}, {4, 5},
        {3, 10}, {4, 4},  {3, 7}, {4, 1}, {3, 6}, {3, 8}, {3, 9}, {4, 2},
        {3, 10}, {5, 0},  {3, 7}, {4, 3}, {3, 6}, {3, 8}, {3, 9}, {4, 5},
        {3, 10}, {4, 4},  {3, 7}, {4, 1}, {3, 6}, {3, 8}, {3, 9}, {4, 2},
        {3, 10}, {6, 11}, {3, 7}, {4, 3}, {3, 6}, {3, 8}, {3, 9}, {4, 5},
        {3, 10}, {4, 4},  {3, 7}, {4, 1}, {3, 6}, {3, 8}, {3, 9}, {4, 2},
        {3, 10}, {5, 0},  {3, 7}, {4, 3}, {3, 6}, {3, 8}, {3, 9}, {4, 5},
        {3, 10}, {4, 4},  {3, 7}, {4, 1}, {3, 6}, {3, 8}, {3, 9}, {4, 2},
        {3, 10}, {7, 13}, {3, 7}, {4, 3}, {3, 6}, {3, 8}, {3, 9}, {4, 5},
        {3, 10}, {4, 4},  {3, 7}, {4, 1}, {3, 6}, {3, 8}, {3, 9}, {4, 2},
        {3, 10}, {5, 0},  {3, 7}, {4, 3}, {3, 6}, {3, 8}, {3, 9}, {4, 5},
        {3, 10}, {4, 4},  {3, 7}, {4, 1}, {3, 6}, {3, 8}, {3, 9}, {4, 2},
        {3, 10}, {6, 11}, {3, 7}, {4, 3}, {3, 6}, {3, 8}, {3, 9}, {4, 5},
        {3, 10}, {4, 4},  {3, 7}, {4, 1}, {3, 6}, {3, 8}, {3, 9}, {4, 2},
        {3, 10}, {5, 0},  {3, 7}, {4, 3}, {3, 6}, {3, 8}, {3, 9}, {4, 5},
        {3, 10}, {4, 4},  {3, 7}, {4, 1}, {3, 6}, {3, 8}, {3, 9}, {4, 2}
    };

    std::vector<int> logcounts(length, -1);
    std::vector<int> same(length, 0);
    int omit_log = -1;
    int omit_pos = -1;
    for (size_t i = 0u; i < length; ++i) {
        uint32_t idx = static_cast<uint32_t>(br.peek_bits(7u));
        br.consume(kLogCountHuff[idx][0]);
        logcounts[i] = static_cast<int>(kLogCountHuff[idx][1]) - 1;
        if (logcounts[i] == static_cast<int>(kAnsLogTabSize)) {
            uint32_t rle = read_varlen_u8(br);
            same[i] = static_cast<int>(rle + 5u);
            i += rle + 3u;
            continue;
        }
        if (logcounts[i] > omit_log) {
            omit_log = logcounts[i];
            omit_pos = static_cast<int>(i);
        }
    }
    if (!br.ok() || omit_pos < 0) return false;
    if (static_cast<size_t>(omit_pos) + 1u < length &&
        logcounts[static_cast<size_t>(omit_pos) + 1u] == static_cast<int>(kAnsLogTabSize)) {
        return false;
    }

    int32_t total = 0;
    int32_t prev = 0;
    int numsame = 0;
    for (size_t i = 0u; i < length; ++i) {
        if (same[i]) {
            numsame = same[i] - 1;
            prev = (i > 0u) ? counts[i - 1u] : 0;
        }
        if (numsame > 0) {
            counts[i] = prev;
            --numsame;
        } else {
            int code = logcounts[i];
            if (static_cast<int>(i) == omit_pos || code < 0) {
                continue;
            } else if (shift == 0u || code == 0) {
                counts[i] = 1 << code;
            } else {
                int bc = std::min<int>(
                    code, static_cast<int>(shift) - static_cast<int>((kAnsLogTabSize - static_cast<uint32_t>(code)) >> 1));
                if (bc < 0) bc = 0;
                uint32_t extra = static_cast<uint32_t>(br.read_bits(static_cast<unsigned>(bc)));
                counts[i] = (1 << code) + static_cast<int32_t>(extra << (code - bc));
            }
        }
        total += counts[i];
    }
    counts[static_cast<size_t>(omit_pos)] = static_cast<int32_t>(kAnsTabSize) - total;
    return br.ok() && counts[static_cast<size_t>(omit_pos)] > 0;
}

struct EntropyCode {
    bool lz77_enabled = false;
    uint32_t lz77_min_symbol = 0u;
    uint32_t lz77_min_length = 0u;
    HybridUintConfig lz77_len_cfg;
    uint8_t lz77_dist_cluster = 0u;

    bool use_prefix = false;
    uint32_t log_alpha_size = 8u;
    std::vector<uint8_t> cluster_map;
    std::vector<HybridUintConfig> uint_cfgs;
    std::vector<PrefixCode> huffman;
    std::vector<AliasEntry> alias_tables; // num_clusters * (1 << log_alpha_size)
    std::vector<int> degenerate_sym;

    bool read(BitReader& br, size_t num_contexts, bool disallow_lz77 = false);
};

struct SymbolReader {
    const EntropyCode* code = nullptr;
    uint32_t state = kAnsSignature << 16u;
    uint32_t log_entry_size = 0u;
    uint32_t entry_mask = 0u;

    // LZ77 state
    std::vector<uint32_t> window;
    uint32_t num_decoded = 0u;
    uint32_t num_to_copy = 0u;
    uint32_t copy_pos = 0u;
    uint32_t special_dist[120]{};
    uint32_t num_special = 0u;

    bool init(const EntropyCode& c, BitReader& br, size_t dist_mul = 0u) {
        code = &c;
        if (!c.use_prefix) {
            state = static_cast<uint32_t>(br.read_bits(32u));
            log_entry_size = kAnsLogTabSize - c.log_alpha_size;
            entry_mask = (1u << log_entry_size) - 1u;
        } else {
            state = kAnsSignature << 16u;
        }
        num_decoded = 0u;
        num_to_copy = 0u;
        copy_pos = 0u;
        if (c.lz77_enabled) {
            window.assign(kLz77WindowSize, 0u);
            if (dist_mul > 0u) {
                num_special = 120u;
                for (uint32_t i = 0u; i < 120u; ++i) {
                    int32_t d = static_cast<int32_t>(kSpecialDistances[i][0]) +
                                static_cast<int32_t>(dist_mul) * static_cast<int32_t>(kSpecialDistances[i][1]);
                    special_dist[i] = (d > 1) ? static_cast<uint32_t>(d) : 1u;
                }
            } else {
                num_special = 0u;
            }
        }
        return br.ok();
    }

    uint32_t read_symbol_clustered(size_t cluster, BitReader& br) {
        if (code->use_prefix) {
            return code->huffman[cluster].decode(br);
        }
        uint32_t res = state & kAnsTabMask;
        const AliasEntry* tab = &code->alias_tables[cluster << code->log_alpha_size];
        uint32_t i = res >> log_entry_size;
        uint32_t pos = res & entry_mask;
        const AliasEntry& e = tab[i];
        uint32_t sym, off, freq;
        if (pos >= e.cutoff) {
            sym = e.right_value;
            off = e.offsets1 + pos;
            freq = e.freq1;
        } else {
            sym = i;
            off = pos;
            freq = e.freq0;
        }
        state = freq * (state >> kAnsLogTabSize) + off;
        if (state < (1u << 16u)) {
            state = (state << 16u) | static_cast<uint32_t>(br.read_bits(16u));
        }
        return sym;
    }

    uint32_t read_uint_clustered(size_t cluster, BitReader& br) {
        if (code->lz77_enabled) {
            if (num_to_copy > 0u) {
                uint32_t v = window[(copy_pos++) & kLz77WindowMask];
                --num_to_copy;
                window[(num_decoded++) & kLz77WindowMask] = v;
                return v;
            }
            uint32_t tok = read_symbol_clustered(cluster, br);
            if (tok >= code->lz77_min_symbol) {
                uint32_t add = code->lz77_len_cfg.decode(tok - code->lz77_min_symbol, br);
                num_to_copy = add + code->lz77_min_length;
                if (num_to_copy < code->lz77_min_length) {
                    num_to_copy = 0u;
                    br.mark_unhealthy();
                    return 0u;
                }
                uint32_t dtok = read_symbol_clustered(code->lz77_dist_cluster, br);
                uint32_t dist = code->uint_cfgs[code->lz77_dist_cluster].decode(dtok, br);
                if (dist < num_special) dist = special_dist[dist];
                else dist = dist + 1u - num_special;
                if (dist > num_decoded) dist = num_decoded;
                if (dist > kLz77WindowSize) dist = kLz77WindowSize;
                copy_pos = num_decoded - dist;
                if (dist == 0u) {
                    size_t to_fill = std::min<size_t>(num_to_copy, kLz77WindowSize);
                    std::memset(window.data(), 0, to_fill * sizeof(uint32_t));
                }
                uint32_t v = window[(copy_pos++) & kLz77WindowMask];
                --num_to_copy;
                window[(num_decoded++) & kLz77WindowMask] = v;
                return v;
            }
            uint32_t v = code->uint_cfgs[cluster].decode(tok, br);
            window[(num_decoded++) & kLz77WindowMask] = v;
            return v;
        }
        uint32_t tok = read_symbol_clustered(cluster, br);
        return code->uint_cfgs[cluster].decode(tok, br);
    }

    uint32_t read_uint(size_t ctx, BitReader& br) {
        return read_uint_clustered(code->cluster_map[ctx], br);
    }

    bool check_final_state() const {
        return code->use_prefix || (state == (kAnsSignature << 16u));
    }
};

inline bool read_cluster_map(BitReader& br, size_t num_contexts,
                             std::vector<uint8_t>& cmap, size_t& num_clusters) {
    cmap.assign(num_contexts, 0u);
    if (num_contexts == 0u) { num_clusters = 0u; return true; }
    if (num_contexts == 1u) { num_clusters = 1u; return true; }

    if (br.read_bool()) {
        // Simple cluster map
        unsigned nb = static_cast<unsigned>(br.read_bits(2u));
        if (nb > 0u) {
            for (size_t i = 0u; i < num_contexts; ++i) {
                cmap[i] = static_cast<uint8_t>(br.read_bits(nb));
            }
        }
    } else {
        bool use_mtf = br.read_bool();
        EntropyCode sub;
        if (!sub.read(br, 1u, num_contexts <= 2u)) return false;
        SymbolReader sr;
        if (!sr.init(sub, br, 0u)) return false;
        for (size_t i = 0u; i < num_contexts; ++i) {
            uint32_t s = sr.read_uint(0u, br);
            if (s >= 256u) return false;
            cmap[i] = static_cast<uint8_t>(s);
        }
        if (!br.ok() || !sr.check_final_state()) return false;
        if (use_mtf) {
            uint8_t mtf[256];
            for (int i = 0; i < 256; ++i) mtf[i] = static_cast<uint8_t>(i);
            for (size_t i = 0u; i < num_contexts; ++i) {
                uint8_t idx = cmap[i];
                uint8_t val = mtf[idx];
                cmap[i] = val;
                if (idx > 0u) {
                    std::memmove(mtf + 1, mtf, idx);
                    mtf[0] = val;
                }
            }
        }
    }
    uint8_t mx = 0u;
    for (uint8_t c : cmap) if (c > mx) mx = c;
    num_clusters = static_cast<size_t>(mx) + 1u;
    std::vector<uint8_t> seen(num_clusters, 0u);
    size_t found = 0u;
    for (uint8_t c : cmap) {
        if (!seen[c]) { seen[c] = 1u; ++found; }
    }
    return br.ok() && found == num_clusters;
}

inline bool EntropyCode::read(BitReader& br, size_t num_contexts, bool disallow_lz77) {
    lz77_enabled = br.read_bool();
    if (lz77_enabled) {
        if (disallow_lz77) return false;
        lz77_min_symbol = br.read_u32(224u, 0u, 512u, 0u, 4096u, 0u, 8u, 15u);
        lz77_min_length = br.read_u32(3u, 0u, 4u, 0u, 5u, 2u, 9u, 8u);
        if (!lz77_len_cfg.read(br, 8u)) return false;
        ++num_contexts;
    }
    size_t num_clusters = 1u;
    if (!read_cluster_map(br, num_contexts, cluster_map, num_clusters)) return false;
    lz77_dist_cluster = cluster_map.empty() ? 0u : cluster_map.back();

    use_prefix = br.read_bool();
    log_alpha_size = use_prefix ? kPrefixMaxBits : (static_cast<uint32_t>(br.read_bits(2u)) + 5u);

    uint_cfgs.resize(num_clusters);
    for (size_t c = 0u; c < num_clusters; ++c) {
        if (!uint_cfgs[c].read(br, log_alpha_size)) return false;
    }

    degenerate_sym.assign(num_clusters, -1);
    if (use_prefix) {
        huffman.resize(num_clusters);
        std::vector<uint32_t> alpha(num_clusters);
        for (size_t c = 0u; c < num_clusters; ++c) {
            alpha[c] = read_varlen_u16(br) + 1u;
            if (alpha[c] > (1u << kPrefixMaxBits)) return false;
        }
        for (size_t c = 0u; c < num_clusters; ++c) {
            if (!huffman[c].read(br, alpha[c])) return false;
            if (alpha[c] == 1u) degenerate_sym[c] = 0;
        }
    } else {
        const size_t max_alpha = size_t{1} << log_alpha_size;
        alias_tables.assign(num_clusters * max_alpha, AliasEntry{});
        for (size_t c = 0u; c < num_clusters; ++c) {
            std::vector<int32_t> counts;
            if (!read_rans_histogram(br, counts)) return false;
            while (!counts.empty() && counts.back() == 0) counts.pop_back();
            if (counts.size() > max_alpha) return false;
            int deg = counts.empty() ? 0 : static_cast<int>(counts.size() - 1u);
            for (int s = 0; s < deg; ++s) {
                if (counts[static_cast<size_t>(s)] != 0) { deg = -1; break; }
            }
            degenerate_sym[c] = deg;
            if (!init_alias_table(std::move(counts), log_alpha_size,
                                  &alias_tables[c * max_alpha])) return false;
        }
    }
    return br.ok();
}

// ---------------------------------------------------------------------------
// Lehmer code permutation decoding (TOC permutation & AC coeff orders)
// ---------------------------------------------------------------------------

inline uint32_t perm_context(uint32_t v) {
    if (v == 0u) return 0u;
    uint32_t tok = floor_log2_nonzero(v) + 1u;
    return (tok < 7u) ? tok : 7u;
}

inline bool decode_lehmer(const std::vector<uint32_t>& lehmer,
                          std::vector<uint32_t>& perm) {
    const size_t n = lehmer.size();
    if (n == 0u) return true;
    const size_t log2n = ceil_log2(static_cast<uint32_t>(n));
    const size_t padded = size_t{1} << log2n;
    std::vector<uint32_t> tree(padded);
    for (size_t i = 0u; i < padded; ++i) {
        size_t i1 = i + 1u;
        tree[i] = static_cast<uint32_t>(i1 & (~i1 + 1u));
    }
    perm.resize(n);
    for (size_t i = 0u; i < n; ++i) {
        if (lehmer[i] + i >= n) return false;
        uint32_t rank = lehmer[i] + 1u;
        size_t bit = padded;
        size_t next = 0u;
        for (size_t b = 0u; b <= log2n; ++b) {
            size_t cand = next + bit;
            bit >>= 1;
            if (cand <= padded && tree[cand - 1u] < rank) {
                next = cand;
                rank -= tree[cand - 1u];
            }
        }
        perm[i] = static_cast<uint32_t>(next);
        size_t idx = next + 1u;
        while (idx <= padded) {
            --tree[idx - 1u];
            idx += idx & (~idx + 1u);
        }
    }
    return true;
}

inline bool read_permutation_stream(BitReader& br, SymbolReader& sr,
                                    size_t skip, size_t size,
                                    std::vector<uint32_t>& out) {
    uint32_t end = sr.read_uint(perm_context(static_cast<uint32_t>(size)), br) +
                   static_cast<uint32_t>(skip);
    if (end > size) return false;
    std::vector<uint32_t> lehmer(size, 0u);
    uint32_t last = 0u;
    for (size_t i = skip; i < end; ++i) {
        uint32_t l = sr.read_uint(perm_context(last), br);
        if (l >= size - i) return false;
        lehmer[i] = l;
        last = l;
    }
    return br.ok() && decode_lehmer(lehmer, out);
}

inline bool decode_permutation(BitReader& br, size_t skip, size_t size,
                               std::vector<uint32_t>& out) {
    EntropyCode code;
    if (!code.read(br, 8u)) return false;
    SymbolReader sr;
    if (!sr.init(code, br, 0u)) return false;
    if (!read_permutation_stream(br, sr, skip, size, out)) return false;
    return br.ok() && sr.check_final_state();
}

// ---------------------------------------------------------------------------
// Codestream Header: SizeHeader, ImageMetadata, OpsinInverseMatrix, ICC
// ---------------------------------------------------------------------------

struct ExtraChannelMeta {
    uint32_t type = 0u; // 0 = Alpha, 1 = Depth, 2 = SpotColor, ...
    uint32_t bits_per_sample = 8u;
    uint32_t exp_bits = 0u;
    bool     float_sample = false;
    uint32_t dim_shift = 0u;
    bool     alpha_associated = false;
};

struct ColorMeta {
    bool     want_icc = false;
    uint32_t colour_space = 0u; // 0=RGB, 1=Gray, 2=XYB, 3=Unknown
    uint32_t white_point = 1u;  // 1=D65
    uint32_t primaries = 1u;    // 1=sRGB, 9=2100, 11=P3
    bool     have_gamma = false;
    uint32_t gamma = 0u;
    uint32_t tf = 13u;          // 1=709, 8=Linear, 13=sRGB, 16=PQ, 17=DCI, 18=HLG
    uint32_t rendering_intent = 1u;
};

struct OpsinInverseMeta {
    float inv_matrix[3][3] = {
        { 11.031566901960783f, -9.866943921568629f, -0.16462299647058826f },
        { -3.254147380392157f,  4.418770392156863f, -0.16462299647058826f },
        { -3.6588512862745097f, 2.7129230470588235f, 1.9459282392156863f  }
    };
    float opsin_biases[3] = {
        -0.0037930732552754493f,
        -0.0037930732552754493f,
        -0.0037930732552754493f
    };
    float opsin_biases_cbrt[3] = {};
    float quant_biases[4] = {
        1.0f - 0.05465007330715401f,
        1.0f - 0.07005449891748593f,
        1.0f - 0.049935103337343655f,
        0.145f
    };

    void finalize() {
        for (int i = 0; i < 3; ++i) opsin_biases_cbrt[i] = jxl_cbrtf(opsin_biases[i]);
    }
};

struct CodestreamHeader {
    uint32_t width = 0u;
    uint32_t height = 0u;
    uint32_t orientation = 1u;
    bool     have_preview = false;
    uint32_t preview_w = 0u, preview_h = 0u;
    bool     have_animation = false;
    uint32_t tps_num = 100u, tps_den = 1u, num_loops = 0u;
    bool     have_timecodes = false;

    uint32_t bits_per_sample = 8u;
    uint32_t exp_bits = 0u;
    bool     float_sample = false;
    bool     modular_16bit_buffers = true;
    bool     xyb_encoded = true;

    std::vector<ExtraChannelMeta> extra_channels;
    ColorMeta color;
    float intensity_target = 255.0f;
    OpsinInverseMeta opsin;
    float up2_weight[15]{};
    float up4_weight[55]{};
    float up8_weight[210]{};
    uint32_t cw_mask = 0u;

    int alpha_channel_index() const {
        for (size_t i = 0u; i < extra_channels.size(); ++i) {
            if (extra_channels[i].type == 0u) return static_cast<int>(i);
        }
        return -1;
    }

    bool is_gray() const {
        return color.colour_space == 1u;
    }
};

inline bool parse_size_header(BitReader& br, uint32_t& w, uint32_t& h) {
    bool div8 = br.read_bool();
    if (div8) {
        h = (static_cast<uint32_t>(br.read_bits(5u)) + 1u) * 8u;
    } else {
        h = 1u + br.read_u32(0u, 9u, 0u, 13u, 0u, 18u, 0u, 30u);
    }
    uint32_t ratio = static_cast<uint32_t>(br.read_bits(3u));
    if (ratio == 0u) {
        if (div8) w = (static_cast<uint32_t>(br.read_bits(5u)) + 1u) * 8u;
        else w = 1u + br.read_u32(0u, 9u, 0u, 13u, 0u, 18u, 0u, 30u);
    } else {
        static constexpr uint32_t kNum[8] = {0u, 1u, 12u, 4u, 3u, 16u, 5u, 2u};
        static constexpr uint32_t kDen[8] = {1u, 1u, 10u, 3u, 2u, 9u,  4u, 1u};
        w = static_cast<uint32_t>((static_cast<uint64_t>(h) * kNum[ratio]) / kDen[ratio]);
    }
    // Guard only against 32-bit/size_t overflow (no arbitrary static dimension cap)
    if (!br.ok() || w == 0u || h == 0u) return false;
    if (static_cast<uint64_t>(w) * static_cast<uint64_t>(h) > 64ULL * 1024u * 1024u) return false;
    return true;
}

inline bool parse_preview_header(BitReader& br, uint32_t& w, uint32_t& h) {
    bool div8 = br.read_bool();
    if (div8) {
        h = (static_cast<uint32_t>(br.read_bits(5u)) + 1u) * 8u;
    } else {
        h = 1u + br.read_u32(0u, 6u, 64u, 8u, 320u, 10u, 1344u, 12u);
    }
    uint32_t ratio = static_cast<uint32_t>(br.read_bits(3u));
    if (ratio == 0u) {
        if (div8) w = (static_cast<uint32_t>(br.read_bits(5u)) + 1u) * 8u;
        else w = 1u + br.read_u32(0u, 6u, 64u, 8u, 320u, 10u, 1344u, 12u);
    } else {
        static constexpr uint32_t kNum[8] = {0u, 1u, 12u, 4u, 3u, 16u, 5u, 2u};
        static constexpr uint32_t kDen[8] = {1u, 1u, 10u, 3u, 2u, 9u,  4u, 1u};
        w = static_cast<uint32_t>((static_cast<uint64_t>(h) * kNum[ratio]) / kDen[ratio]);
    }
    return br.ok() && w > 0u && h > 0u;
}

inline bool parse_bit_depth(BitReader& br, bool& flt, uint32_t& bps, uint32_t& exp_bits) {
    flt = br.read_bool();
    if (flt) {
        bps = br.read_u32(32u, 0u, 16u, 0u, 24u, 0u, 1u, 6u);
        exp_bits = 1u + static_cast<uint32_t>(br.read_bits(4u));
    } else {
        bps = br.read_u32(8u, 0u, 10u, 0u, 12u, 0u, 1u, 6u);
        exp_bits = 0u;
    }
    if (!br.ok() || bps < 1u || bps > 32u) return false;
    if (flt) {
        if (exp_bits < 2u || exp_bits > 8u || bps <= exp_bits + 1u || (bps - exp_bits - 1u) > 23u) {
            return false;
        }
    }
    return true;
}

inline bool parse_codestream_header(BitReader& br, CodestreamHeader& hdr) {
    hdr = CodestreamHeader{};
    if (!parse_size_header(br, hdr.width, hdr.height)) return false;

    bool all_default = br.read_bool();
    if (!all_default) {
        bool extra_fields = br.read_bool();
        if (extra_fields) {
            hdr.orientation = 1u + static_cast<uint32_t>(br.read_bits(3u));
            if (br.read_bool()) { // have_intrinsic_size
                uint32_t iw = 0u, ih = 0u;
                if (!parse_size_header(br, iw, ih)) return false;
            }
            hdr.have_preview = br.read_bool();
            if (hdr.have_preview) {
                if (!parse_preview_header(br, hdr.preview_w, hdr.preview_h)) return false;
            }
            hdr.have_animation = br.read_bool();
            if (hdr.have_animation) {
                hdr.tps_num = br.read_u32(100u, 0u, 1000u, 0u, 1u, 10u, 1u, 30u);
                hdr.tps_den = br.read_u32(1u, 0u, 1001u, 0u, 1u, 8u, 1u, 10u);
                hdr.num_loops = br.read_u32(0u, 0u, 0u, 3u, 0u, 16u, 0u, 32u);
                hdr.have_timecodes = br.read_bool();
            }
        }
        if (!parse_bit_depth(br, hdr.float_sample, hdr.bits_per_sample, hdr.exp_bits)) return false;
        hdr.modular_16bit_buffers = br.read_bool();
        uint32_t nec = br.read_u32(0u, 0u, 1u, 0u, 2u, 4u, 1u, 12u);
        if (nec > 4096u) return false;
        hdr.extra_channels.resize(nec);
        for (uint32_t i = 0u; i < nec; ++i) {
            ExtraChannelMeta& ec = hdr.extra_channels[i];
            if (br.read_bool()) { // d_alpha
                ec.type = 0u;
                ec.bits_per_sample = 8u;
                ec.dim_shift = 0u;
                ec.alpha_associated = false;
                continue;
            }
            ec.type = br.read_enum();
            if (!parse_bit_depth(br, ec.float_sample, ec.bits_per_sample, ec.exp_bits)) return false;
            ec.dim_shift = br.read_u32(0u, 0u, 3u, 0u, 4u, 0u, 1u, 3u);
            uint32_t name_len = br.read_u32(0u, 0u, 0u, 4u, 16u, 5u, 48u, 10u);
            for (uint32_t k = 0u; k < name_len; ++k) br.read_bits(8u);
            if (ec.type == 0u) {
                ec.alpha_associated = br.read_bool();
            } else if (ec.type == 2u) { // SpotColour (enum 2 in ISO 18181-1 Table 23)
                float dummy = 0.0f;
                for (int k = 0; k < 4; ++k) if (!br.read_f16(dummy)) return false;
            } else if (ec.type == 5u) { // CFA (ISO/IEC 18181-1 Table 23: enum 5)
                (void)br.read_u32(1u, 0u, 0u, 2u, 3u, 4u, 19u, 8u);
            }
        }
        hdr.xyb_encoded = br.read_bool();

        // ColourEncoding
        if (!br.read_bool()) {
            hdr.color.want_icc = br.read_bool();
            hdr.color.colour_space = br.read_enum();
            if (!hdr.color.want_icc && hdr.color.colour_space != 2u) {
                hdr.color.white_point = br.read_enum();
                if (hdr.color.white_point == 2u) {
                    (void)br.read_u32(0u, 19u, 524288u, 19u, 1048576u, 20u, 2097152u, 21u);
                    (void)br.read_u32(0u, 19u, 524288u, 19u, 1048576u, 20u, 2097152u, 21u);
                }
                if (hdr.color.colour_space != 1u) {
                    hdr.color.primaries = br.read_enum();
                    if (hdr.color.primaries == 2u) {
                        for (int k = 0; k < 6; ++k) {
                            (void)br.read_u32(0u, 19u, 524288u, 19u, 1048576u, 20u, 2097152u, 21u);
                        }
                    }
                }
                hdr.color.have_gamma = br.read_bool();
                if (hdr.color.have_gamma) hdr.color.gamma = static_cast<uint32_t>(br.read_bits(24u));
                else hdr.color.tf = br.read_enum();
                hdr.color.rendering_intent = br.read_enum();
            }
        }
        if (extra_fields) {
            if (!br.read_bool()) { // ToneMapping !all_default
                float min_nits = 0.0f, lin_below = 0.0f;
                if (!br.read_f16(hdr.intensity_target)) return false;
                if (!br.read_f16(min_nits)) return false;
                (void)br.read_bool();
                if (!br.read_f16(lin_below)) return false;
                if (hdr.intensity_target <= 0.0f) return false;
            }
        }
        if (!br.skip_extensions()) return false;
    }

    // TransformData (always present in CodestreamHeader after ImageMetadata)
    bool default_transform = br.read_bool();
    if (!default_transform) {
        if (hdr.xyb_encoded) {
            if (!br.read_bool()) { // OpsinInverseMatrix !all_default
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c)
                        if (!br.read_f16(hdr.opsin.inv_matrix[r][c])) return false;
                for (int i = 0; i < 3; ++i)
                    if (!br.read_f16(hdr.opsin.opsin_biases[i])) return false;
                for (int i = 0; i < 4; ++i)
                    if (!br.read_f16(hdr.opsin.quant_biases[i])) return false;
            }
        }
        hdr.cw_mask = static_cast<uint32_t>(br.read_bits(3u));
        if (hdr.cw_mask & 1u) {
            for (int i = 0; i < 15; ++i) if (!br.read_f16(hdr.up2_weight[i])) return false;
        }
        if (hdr.cw_mask & 2u) {
            for (int i = 0; i < 55; ++i) if (!br.read_f16(hdr.up4_weight[i])) return false;
        }
        if (hdr.cw_mask & 4u) {
            for (int i = 0; i < 210; ++i) if (!br.read_f16(hdr.up8_weight[i])) return false;
        }
    }
    hdr.opsin.finalize();
    return br.ok();
}

// Skip embedded entropy-coded ICC profile (ISO/IEC 18181-1 §11.4 / Annex G)
inline size_t icc_ans_context(size_t i, uint8_t b1, uint8_t b2) {
    if (i <= 128u) return 0u;
    auto bk1 = [](uint8_t b) -> uint32_t {
        if ((b >= 'a' && b <= 'z') || (b >= 'A' && b <= 'Z')) return 0u;
        if ((b >= '0' && b <= '9') || b == '.' || b == ',') return 1u;
        if (b == 0u) return 2u;
        if (b == 1u) return 3u;
        if (b < 16u) return 4u;
        if (b == 255u) return 6u;
        if (b > 240u) return 5u;
        return 7u;
    };
    auto bk2 = [](uint8_t b) -> uint32_t {
        if ((b >= 'a' && b <= 'z') || (b >= 'A' && b <= 'Z')) return 0u;
        if ((b >= '0' && b <= '9') || b == '.' || b == ',') return 1u;
        if (b < 16u) return 2u;
        if (b > 240u) return 3u;
        return 4u;
    };
    return 1u + bk1(b1) + bk2(b2) * 8u;
}

inline bool skip_icc_profile(BitReader& br) {
    uint64_t enc_size = br.read_u64();
    if (!br.ok() || enc_size > (64ULL << 20)) return false;
    EntropyCode code;
    if (!code.read(br, 41u)) return false;
    SymbolReader sr;
    if (!sr.init(code, br, 0u)) return false;
    uint8_t b1 = 0u, b2 = 0u;
    for (uint64_t i = 0u; i < enc_size; ++i) {
        size_t ctx = icc_ans_context(static_cast<size_t>(i), b1, b2);
        uint32_t v = sr.read_uint(ctx, br);
        b2 = b1;
        b1 = static_cast<uint8_t>(v & 0xFFu);
    }
    return br.ok() && sr.check_final_state();
}

// ---------------------------------------------------------------------------
// FrameHeader, LoopFilter, FrameDimensions, TOC (ISO/IEC 18181-1 §9)
// ---------------------------------------------------------------------------

enum class FrameType : uint32_t {
    Regular = 0u,
    DCFrame = 1u,
    ReferenceOnly = 2u,
    SkipProgressive = 3u
};

enum class BlendMode : uint32_t {
    Replace = 0u,
    Add = 1u,
    Blend = 2u,
    AlphaWeightedAdd = 3u,
    Mul = 4u
};

struct BlendingInfo {
    BlendMode mode = BlendMode::Replace;
    uint32_t  alpha_channel = 0u;
    bool      clamp = false;
    uint32_t  source = 0u;

    bool read(BitReader& br, size_t num_ec, bool is_partial) {
        uint32_t m = br.read_u32(0u, 0u, 1u, 0u, 2u, 0u, 3u, 2u);
        if (m > 4u) return false;
        mode = static_cast<BlendMode>(m);
        if (num_ec > 0u && (mode == BlendMode::Blend || mode == BlendMode::AlphaWeightedAdd)) {
            alpha_channel = br.read_u32(0u, 0u, 1u, 0u, 2u, 0u, 3u, 3u);
            if (alpha_channel >= num_ec) return false;
        }
        if ((num_ec > 0u && (mode == BlendMode::Blend || mode == BlendMode::AlphaWeightedAdd)) ||
            mode == BlendMode::Mul) {
            clamp = br.read_bool();
        }
        if (mode != BlendMode::Replace || is_partial) {
            source = br.read_u32(0u, 0u, 1u, 0u, 2u, 0u, 3u, 0u);
        }
        return br.ok();
    }
};

struct LoopFilter {
    bool     gab = true;
    float    gab_w1[3] = { 1.1f * 0.104699568f, 1.1f * 0.104699568f, 1.1f * 0.104699568f };
    float    gab_w2[3] = { 1.1f * 0.055680538f, 1.1f * 0.055680538f, 1.1f * 0.055680538f };
    uint32_t epf_iters = 2u;
    float    epf_sharp_lut[8] = {
        0.0f, 1.0f / 7.0f, 2.0f / 7.0f, 3.0f / 7.0f,
        4.0f / 7.0f, 5.0f / 7.0f, 6.0f / 7.0f, 1.0f
    };
    float    epf_channel_scale[3] = { 40.0f, 5.0f, 3.5f };
    float    epf_pass1_zeroflush = 0.45f;
    float    epf_pass2_zeroflush = 0.6f;
    float    epf_quant_mul = 0.46f;
    float    epf_pass0_sigma_scale = 0.9f;
    float    epf_pass2_sigma_scale = 6.5f;
    float    epf_border_sad_mul = 2.0f / 3.0f;
    float    epf_sigma_for_modular = 1.0f;

    bool read(BitReader& br, bool is_modular) {
        if (br.read_bool()) { // all_default
            return br.ok();
        }
        gab = br.read_bool();
        if (gab && br.read_bool()) { // gab_custom
            for (int c = 0; c < 3; ++c) {
                if (!br.read_f16(gab_w1[c]) || !br.read_f16(gab_w2[c])) return false;
            }
        }
        epf_iters = static_cast<uint32_t>(br.read_bits(2u));
        if (epf_iters > 0u) {
            if (!is_modular && br.read_bool()) {
                for (int i = 0; i < 8; ++i) if (!br.read_f16(epf_sharp_lut[i])) return false;
            }
            if (br.read_bool()) { // epf_weight_custom
                for (int c = 0; c < 3; ++c) if (!br.read_f16(epf_channel_scale[c])) return false;
                if (!br.read_f16(epf_pass1_zeroflush)) return false;
                if (!br.read_f16(epf_pass2_zeroflush)) return false;
            }
            if (br.read_bool()) { // epf_sigma_custom
                if (!is_modular && !br.read_f16(epf_quant_mul)) return false;
                if (!br.read_f16(epf_pass0_sigma_scale)) return false;
                if (!br.read_f16(epf_pass2_sigma_scale)) return false;
                if (!br.read_f16(epf_border_sad_mul)) return false;
            }
            if (is_modular && !br.read_f16(epf_sigma_for_modular)) return false;
        }
        return br.skip_extensions();
    }
};

struct PassesInfo {
    uint32_t num_passes = 1u;
    uint32_t num_downsample = 0u;
    uint32_t shift[11]{};
    uint32_t downsample[4]{};
    uint32_t last_pass[4]{};

    bool read(BitReader& br) {
        num_passes = br.read_u32(1u, 0u, 2u, 0u, 3u, 0u, 4u, 3u);
        if (num_passes == 0u || num_passes > 11u) return false;
        if (num_passes != 1u) {
            num_downsample = br.read_u32(0u, 0u, 1u, 0u, 2u, 0u, 3u, 1u);
            if (num_downsample > 4u || num_downsample >= num_passes) return false;
            for (uint32_t i = 0u; i + 1u < num_passes; ++i) {
                shift[i] = static_cast<uint32_t>(br.read_bits(2u));
            }
            shift[num_passes - 1u] = 0u;
            for (uint32_t i = 0u; i < num_downsample; ++i) {
                downsample[i] = br.read_u32(1u, 0u, 2u, 0u, 4u, 0u, 8u, 0u);
            }
            for (uint32_t i = 0u; i < num_downsample; ++i) {
                last_pass[i] = br.read_u32(0u, 0u, 1u, 0u, 2u, 0u, 0u, 3u);
                if (last_pass[i] >= num_passes) return false;
            }
        }
        return br.ok();
    }

    void get_downsampling_bracket(size_t pass, int& min_shift, int& max_shift) const {
        max_shift = 2;
        min_shift = 3;
        for (size_t i = 0u;; ++i) {
            for (uint32_t j = 0u; j < num_downsample; ++j) {
                if (i == last_pass[j]) {
                    if (downsample[j] == 8u) min_shift = 3;
                    else if (downsample[j] == 4u) min_shift = 2;
                    else if (downsample[j] == 2u) min_shift = 1;
                    else if (downsample[j] == 1u) min_shift = 0;
                }
            }
            if (i + 1u == num_passes) min_shift = 0;
            if (i == pass) return;
            max_shift = min_shift - 1;
        }
    }
};

struct FrameHeader {
    static constexpr uint64_t kFlagNoise = 1ULL;
    static constexpr uint64_t kFlagPatches = 2ULL;
    static constexpr uint64_t kFlagSplines = 16ULL;
    static constexpr uint64_t kFlagUseDcFrame = 32ULL;
    static constexpr uint64_t kFlagSkipAdaptiveDcSmoothing = 128ULL;

    FrameType frame_type = FrameType::Regular;
    bool      is_modular = false; // false = VarDCT, true = Modular
    uint64_t  flags = 0u;
    uint32_t  color_transform = 0u; // 0=XYB, 1=None, 2=YCbCr
    uint8_t   hshift[3]{};
    uint8_t   vshift[3]{};
    uint8_t   max_hshift = 0u;
    uint8_t   max_vshift = 0u;
    uint32_t  upsampling = 1u;
    std::vector<uint32_t> ec_upsampling;
    uint32_t  group_size_shift = 1u;
    uint32_t  x_qm_scale = 3u;
    uint32_t  b_qm_scale = 2u;
    PassesInfo passes;
    uint32_t  dc_level = 0u;
    bool      have_crop = false;
    int32_t   x0 = 0, y0 = 0;
    uint32_t  width = 0u, height = 0u;
    BlendingInfo blending;
    std::vector<BlendingInfo> ec_blending;
    uint32_t  duration = 0u;
    bool      is_last = true;
    uint32_t  save_as_reference = 0u;
    bool      save_before_ct = false;
    LoopFilter loop_filter;

    bool is_444() const { return max_hshift == 0u && max_vshift == 0u; }

    bool can_be_referenced() const {
        return !is_last && frame_type != FrameType::DCFrame &&
               (duration == 0u || save_as_reference != 0u);
    }

    bool read(BitReader& br, const CodestreamHeader& meta, bool is_preview) {
        *this = FrameHeader{};
        width = is_preview ? meta.preview_w : meta.width;
        height = is_preview ? meta.preview_h : meta.height;
        color_transform = meta.xyb_encoded ? 0u : 1u;
        ec_upsampling.assign(meta.extra_channels.size(), 1u);
        for (size_t i = 0u; i < meta.extra_channels.size(); ++i) {
            ec_upsampling[i] = 1u << meta.extra_channels[i].dim_shift;
        }
        ec_blending.resize(meta.extra_channels.size());

        if (br.read_bool()) { // all_default
            if (!meta.xyb_encoded) x_qm_scale = b_qm_scale = 2u;
            return br.ok();
        }

        frame_type = static_cast<FrameType>(br.read_bits(2u));
        is_modular = br.read_bool();
        flags = br.read_u64();

        if (meta.xyb_encoded) {
            color_transform = 0u; // XYB
        } else {
            bool do_ycbcr = br.read_bool();
            color_transform = do_ycbcr ? 2u : 1u;
        }

        if (color_transform == 2u && !(flags & kFlagUseDcFrame)) {
            static constexpr uint8_t kHS[4] = {0u, 1u, 1u, 0u};
            static constexpr uint8_t kVS[4] = {0u, 1u, 0u, 1u};
            uint8_t rh[3], rv[3];
            for (int c = 0; c < 3; ++c) {
                uint32_t s = static_cast<uint32_t>(br.read_bits(2u));
                rh[c] = kHS[s];
                rv[c] = kVS[s];
                if (rh[c] > max_hshift) max_hshift = rh[c];
                if (rv[c] > max_vshift) max_vshift = rv[c];
            }
            for (int c = 0; c < 3; ++c) {
                hshift[c] = max_hshift - rh[c];
                vshift[c] = max_vshift - rv[c];
            }
        }

        if (!(flags & kFlagUseDcFrame)) {
            upsampling = br.read_u32(1u, 0u, 2u, 0u, 4u, 0u, 8u, 0u);
            for (size_t i = 0u; i < meta.extra_channels.size(); ++i) {
                uint32_t u = br.read_u32(1u, 0u, 2u, 0u, 4u, 0u, 8u, 0u);
                ec_upsampling[i] = u << meta.extra_channels[i].dim_shift;
                if (ec_upsampling[i] < upsampling || ec_upsampling[i] > 8u) return false;
            }
        }

        if (is_modular) {
            group_size_shift = static_cast<uint32_t>(br.read_bits(2u));
        }
        if (!is_modular && color_transform == 0u) {
            x_qm_scale = static_cast<uint32_t>(br.read_bits(3u));
            b_qm_scale = static_cast<uint32_t>(br.read_bits(3u));
        } else {
            x_qm_scale = b_qm_scale = 2u;
        }

        if (frame_type != FrameType::ReferenceOnly) {
            if (!passes.read(br)) return false;
        }
        if (frame_type == FrameType::DCFrame) {
            dc_level = br.read_u32(1u, 0u, 2u, 0u, 3u, 0u, 4u, 0u);
        }

        bool is_partial = false;
        if (frame_type != FrameType::DCFrame) {
            have_crop = br.read_bool();
            if (have_crop) {
                auto read_dim = [&]() {
                    return br.read_u32(0u, 8u, 256u, 11u, 2304u, 14u, 18688u, 30u);
                };
                if (frame_type == FrameType::Regular || frame_type == FrameType::SkipProgressive) {
                    x0 = unpack_signed(read_dim());
                    y0 = unpack_signed(read_dim());
                }
                width = read_dim();
                height = read_dim();
                if (width == 0u || height == 0u || width > 65536u || height > 65536u ||
                    static_cast<uint64_t>(width) * static_cast<uint64_t>(height) > 67108864ULL) {
                    return false;
                }
                if (frame_type == FrameType::Regular || frame_type == FrameType::SkipProgressive) {
                    int32_t dw = static_cast<int32_t>(is_preview ? meta.preview_w : meta.width);
                    int32_t dh = static_cast<int32_t>(is_preview ? meta.preview_h : meta.height);
                    is_partial = (x0 > 0) || (y0 > 0) ||
                                 (static_cast<int64_t>(x0) + static_cast<int64_t>(width) < dw) ||
                                 (static_cast<int64_t>(y0) + static_cast<int64_t>(height) < dh);
                }
            }
        } else {
            width = div_ceil(width, size_t{1} << (3u * dc_level));
            height = div_ceil(height, size_t{1} << (3u * dc_level));
        }

        if (frame_type == FrameType::Regular || frame_type == FrameType::SkipProgressive) {
            if (!blending.read(br, meta.extra_channels.size(), is_partial)) return false;
            for (size_t i = 0u; i < meta.extra_channels.size(); ++i) {
                if (!ec_blending[i].read(br, meta.extra_channels.size(), is_partial)) return false;
            }
            if (meta.have_animation) {
                duration = br.read_u32(0u, 0u, 1u, 0u, 0u, 8u, 0u, 32u);
                if (meta.have_timecodes) (void)br.read_bits(32u);
            }
            is_last = br.read_bool();
        } else {
            is_last = false;
        }

        if (frame_type != FrameType::DCFrame && !is_last) {
            save_as_reference = br.read_u32(0u, 0u, 1u, 0u, 2u, 0u, 3u, 0u);
        }

        if (frame_type != FrameType::DCFrame) {
            if (can_be_referenced() && blending.mode == BlendMode::Replace && !is_partial &&
                (frame_type == FrameType::Regular || frame_type == FrameType::SkipProgressive)) {
                save_before_ct = br.read_bool();
            } else if (frame_type == FrameType::ReferenceOnly) {
                save_before_ct = br.read_bool();
            }
        } else {
            save_before_ct = true;
        }

        uint32_t name_len = br.read_u32(0u, 0u, 0u, 4u, 16u, 5u, 48u, 10u);
        for (uint32_t i = 0u; i < name_len; ++i) br.read_bits(8u);

        if (!loop_filter.read(br, is_modular)) return false;
        return br.skip_extensions();
    }
};

struct FrameDims {
    size_t group_dim = 256u;
    size_t dc_group_dim = 2048u;
    size_t xsize_upsampled = 0u, ysize_upsampled = 0u;
    size_t xsize = 0u, ysize = 0u;
    size_t xsize_blocks = 0u, ysize_blocks = 0u;
    size_t xsize_padded = 0u, ysize_padded = 0u;
    size_t xsize_groups = 0u, ysize_groups = 0u;
    size_t xsize_dc_groups = 0u, ysize_dc_groups = 0u;
    size_t num_groups = 0u, num_dc_groups = 0u;

    void init(const FrameHeader& fh) {
        group_dim = 128u << fh.group_size_shift;
        dc_group_dim = group_dim * 8u;
        xsize_upsampled = fh.width;
        ysize_upsampled = fh.height;
        xsize = div_ceil(fh.width, fh.upsampling);
        ysize = div_ceil(fh.height, fh.upsampling);
        xsize_blocks = div_ceil(xsize, size_t{8} << fh.max_hshift) << fh.max_hshift;
        ysize_blocks = div_ceil(ysize, size_t{8} << fh.max_vshift) << fh.max_vshift;
        xsize_padded = fh.is_modular ? xsize : (xsize_blocks * 8u);
        ysize_padded = fh.is_modular ? ysize : (ysize_blocks * 8u);
        xsize_groups = div_ceil(xsize, group_dim);
        ysize_groups = div_ceil(ysize, group_dim);
        xsize_dc_groups = div_ceil(xsize_blocks, group_dim);
        ysize_dc_groups = div_ceil(ysize_blocks, group_dim);
        num_groups = xsize_groups * ysize_groups;
        num_dc_groups = xsize_dc_groups * ysize_dc_groups;
    }

    size_t num_toc_entries(size_t num_passes) const {
        if (num_groups == 1u && num_passes == 1u) return 1u;
        return 2u + num_dc_groups + num_groups * num_passes;
    }
};

// ---------------------------------------------------------------------------
// Modular Decoder (ISO/IEC 18181-1 Annex H)
// ---------------------------------------------------------------------------

struct ModChannel {
    size_t w = 0u, h = 0u;
    int hshift = 0, vshift = 0;
    std::vector<int32_t> data;

    void resize(size_t nw, size_t nh, int hs = 0, int vs = 0) {
        w = nw; h = nh; hshift = hs; vshift = vs;
        data.assign(w * h, 0);
    }
    int32_t* row(size_t y) { return data.data() + y * w; }
    const int32_t* row(size_t y) const { return data.data() + y * w; }
};

struct WeightedHeader {
    int32_t  p1C = 16, p2C = 10, p3Ca = 7, p3Cb = 7, p3Cc = 7, p3Cd = 0, p3Ce = 0;
    uint32_t w[4] = { 13u, 12u, 12u, 12u };

    bool read(BitReader& br) {
        *this = WeightedHeader{};
        if (br.read_bool()) return br.ok(); // all_default
        p1C  = static_cast<int32_t>(br.read_bits(5u));
        p2C  = static_cast<int32_t>(br.read_bits(5u));
        p3Ca = static_cast<int32_t>(br.read_bits(5u));
        p3Cb = static_cast<int32_t>(br.read_bits(5u));
        p3Cc = static_cast<int32_t>(br.read_bits(5u));
        p3Cd = static_cast<int32_t>(br.read_bits(5u));
        p3Ce = static_cast<int32_t>(br.read_bits(5u));
        for (int i = 0; i < 4; ++i) w[i] = static_cast<uint32_t>(br.read_bits(4u));
        return br.ok();
    }
};

struct WeightedState {
    static constexpr int64_t kExtraBits = 3;
    static constexpr int64_t kRound = 3;
    static constexpr uint32_t kDivLut[64] = {
        16777216, 8388608, 5592405, 4194304, 3355443, 2796202, 2396745, 2097152,
        1864135,  1677721, 1525201, 1398101, 1290555, 1198372, 1118481, 1048576,
        986895,   932067,  883011,  838860,  798915,  762600,  729444,  699050,
        671088,   645277,  621378,  599186,  578524,  559240,  541200,  524288,
        508400,   493447,  479349,  466033,  453438,  441505,  430185,  419430,
        409200,   399457,  390167,  381300,  372827,  364722,  356962,  349525,
        342392,   335544,  328965,  322638,  316551,  310689,  305040,  299593,
        294337,   289262,  284359,  279620,  275036,  270600,  266305,  262144
    };

    const WeightedHeader& hdr;
    size_t xsize = 0u;
    int64_t prediction[4]{};
    int64_t pred = 0;
    std::vector<uint32_t> pred_errors[4];
    std::vector<int32_t> error;

    WeightedState(const WeightedHeader& h, size_t w) : hdr(h), xsize(w) {
        for (int i = 0; i < 4; ++i) pred_errors[i].assign((w + 2u) * 2u, 0u);
        error.assign((w + 2u) * 2u, 0);
    }

    static uint32_t err_weight(uint64_t x, uint32_t maxw) {
        int shift = static_cast<int>(floor_log2_nonzero(x + 1u)) - 5;
        if (shift < 0) shift = 0;
        return 4u + static_cast<uint32_t>((static_cast<uint64_t>(maxw) * kDivLut[x >> shift]) >> shift);
    }

    int64_t predict(size_t x, size_t y, int64_t N, int64_t W, int64_t NE,
                    int64_t NW, int64_t NN, int32_t* out_prop) {
        size_t cur_row = (y & 1u) ? 0u : (xsize + 2u);
        size_t prev_row = (y & 1u) ? (xsize + 2u) : 0u;
        size_t pos_N = prev_row + x;
        size_t pos_NE = (x + 1u < xsize) ? (pos_N + 1u) : pos_N;
        size_t pos_NW = (x > 0u) ? (pos_N - 1u) : pos_N;

        uint32_t wt[4];
        uint32_t wsum = 0u;
        for (int i = 0; i < 4; ++i) {
            uint64_t e = static_cast<uint64_t>(pred_errors[i][pos_N]) +
                         pred_errors[i][pos_NE] + pred_errors[i][pos_NW];
            wt[i] = err_weight(e, hdr.w[i]);
            wsum += wt[i];
        }
        uint32_t logw = floor_log2_nonzero(wsum);
        wsum = 0u;
        for (int i = 0; i < 4; ++i) {
            wt[i] >>= (logw - 4u);
            wsum += wt[i];
        }

        N <<= kExtraBits; W <<= kExtraBits; NE <<= kExtraBits;
        NW <<= kExtraBits; NN <<= kExtraBits;

        int64_t teW = (x == 0u) ? 0 : error[cur_row + x - 1u];
        int64_t teN = error[pos_N];
        int64_t teNW = error[pos_NW];
        int64_t teNE = error[pos_NE];
        int64_t sumWN = teN + teW;

        if (out_prop) {
            int64_t p = teW;
            if (std::abs(teN) > std::abs(p)) p = teN;
            if (std::abs(teNW) > std::abs(p)) p = teNW;
            if (std::abs(teNE) > std::abs(p)) p = teNE;
            *out_prop = static_cast<int32_t>(p);
        }

        prediction[0] = W + NE - N;
        prediction[1] = N - (((sumWN + teNE) * hdr.p1C) >> 5);
        prediction[2] = W - (((sumWN + teNW) * hdr.p2C) >> 5);
        prediction[3] = N - ((teNW * hdr.p3Ca + teN * hdr.p3Cb + teNE * hdr.p3Cc +
                              (NN - N) * hdr.p3Cd + (NW - W) * hdr.p3Ce) >> 5);

        int64_t sum = static_cast<int64_t>(wsum >> 1) - 1;
        for (int i = 0; i < 4; ++i) sum += prediction[i] * static_cast<int64_t>(wt[i]);
        pred = (sum * static_cast<int64_t>(kDivLut[wsum - 1u])) >> 24;

        if (((teN ^ teW) | (teN ^ teNW)) > 0) {
            return (pred + kRound) >> kExtraBits;
        }
        int64_t mx = std::max(W, std::max(NE, N));
        int64_t mn = std::min(W, std::min(NE, N));
        pred = std::max(mn, std::min(mx, pred));
        return (pred + kRound) >> kExtraBits;
    }

    void update(int64_t val, size_t x, size_t y) {
        size_t cur_row = (y & 1u) ? 0u : (xsize + 2u);
        size_t prev_row = (y & 1u) ? (xsize + 2u) : 0u;
        val <<= kExtraBits;
        error[cur_row + x] = static_cast<int32_t>(pred - val);
        for (int i = 0; i < 4; ++i) {
            uint32_t err = static_cast<uint32_t>((std::abs(prediction[i] - val) + kRound) >> kExtraBits);
            pred_errors[i][cur_row + x] = err;
            pred_errors[i][prev_row + x + 1u] += err;
        }
    }
};

inline int32_t clamped_gradient(int32_t n, int32_t w, int32_t nw) {
    int32_t lo = std::min(n, w), hi = std::max(n, w);
    int32_t grad = static_cast<int32_t>(static_cast<uint32_t>(n) + static_cast<uint32_t>(w) - static_cast<uint32_t>(nw));
    if (nw < lo) return hi;
    if (nw > hi) return lo;
    return grad;
}

inline int64_t modular_predict_one(int predictor, int64_t W, int64_t N, int64_t NN,
                                   int64_t NW, int64_t NE, int64_t WW, int64_t NEE,
                                   int64_t wp_pred) {
    switch (predictor) {
    case 0:  return 0;
    case 1:  return W;
    case 2:  return N;
    case 3:  return (W + N) / 2;
    case 4: {
        int64_t p = W + N - NW;
        return (std::abs(p - W) < std::abs(p - N)) ? W : N;
    }
    case 5:  return clamped_gradient(static_cast<int32_t>(N), static_cast<int32_t>(W), static_cast<int32_t>(NW));
    case 6:  return wp_pred;
    case 7:  return NE;
    case 8:  return NW;
    case 9:  return WW;
    case 10: return (W + NW) / 2;
    case 11: return (NW + N) / 2;
    case 12: return (N + NE) / 2;
    case 13: return (6 * N - 2 * NN + 7 * W + WW + NEE + 3 * NE + 8) / 16;
    default: return 0;
    }
}

struct MANode {
    int32_t  property = -1; // -1 = leaf
    int32_t  splitval = 0;
    uint32_t lchild = 0u;   // leaf_id when leaf
    uint32_t rchild = 0u;
    uint8_t  predictor = 0u;
    int32_t  offset = 0;
    int32_t  multiplier = 1;
};

using MATree = std::vector<MANode>;

inline bool decode_ma_tree(BitReader& br, MATree& tree, size_t size_limit) {
    EntropyCode code;
    if (!code.read(br, 6u)) return false;
    if (code.degenerate_sym[code.cluster_map[1]] > 0) return false; // infinite tree guard
    SymbolReader sr;
    if (!sr.init(code, br, 0u)) return false;

    tree.clear();
    size_t to_decode = 1u;
    uint32_t leaf_id = 0u;
    while (to_decode > 0u) {
        if (!br.ok() || tree.size() > size_limit) return false;
        --to_decode;
        uint32_t prop1 = sr.read_uint(1u, br);
        if (prop1 > 256u) return false;
        int32_t prop = static_cast<int32_t>(prop1) - 1;
        if (prop == -1) {
            uint32_t pred = sr.read_uint(2u, br);
            if (pred >= 14u) return false;
            int32_t off = unpack_signed(sr.read_uint(3u, br));
            uint32_t mlog = sr.read_uint(4u, br);
            if (mlog >= 31u) return false;
            uint32_t mbits = sr.read_uint(5u, br);
            if (mbits >= (1u << (31u - mlog)) - 1u) return false;
            int32_t mul = static_cast<int32_t>((mbits + 1u) << mlog);
            MANode n;
            n.property = -1;
            n.lchild = leaf_id++;
            n.predictor = static_cast<uint8_t>(pred);
            n.offset = off;
            n.multiplier = mul;
            tree.push_back(n);
        } else {
            int32_t sval = unpack_signed(sr.read_uint(0u, br));
            MANode n;
            n.property = prop;
            n.splitval = sval;
            n.lchild = static_cast<uint32_t>(tree.size() + to_decode + 1u);
            n.rchild = static_cast<uint32_t>(tree.size() + to_decode + 2u);
            tree.push_back(n);
            to_decode += 2u;
        }
    }
    return br.ok() && sr.check_final_state() && !tree.empty();
}

struct SqueezeParams {
    bool     horizontal = false;
    bool     in_place = false;
    uint32_t begin_c = 0u;
    uint32_t num_c = 2u;

    bool read(BitReader& br) {
        horizontal = br.read_bool();
        in_place = br.read_bool();
        begin_c = br.read_u32(0u, 3u, 8u, 6u, 72u, 10u, 1096u, 13u);
        num_c = br.read_u32(1u, 0u, 2u, 0u, 3u, 0u, 4u, 4u);
        return br.ok();
    }
};

struct ModTransform {
    uint32_t id = 0u; // 0=RCT, 1=Palette, 2=Squeeze
    uint32_t begin_c = 0u;
    uint32_t rct_type = 6u;
    uint32_t num_c = 3u;
    uint32_t nb_colors = 256u;
    uint32_t nb_deltas = 0u;
    uint32_t predictor = 0u;
    std::vector<SqueezeParams> squeezes;

    bool read(BitReader& br) {
        id = br.read_u32(0u, 0u, 1u, 0u, 2u, 0u, 3u, 0u);
        if (id > 2u) return false;
        if (id == 0u || id == 1u) {
            begin_c = br.read_u32(0u, 3u, 8u, 6u, 72u, 10u, 1096u, 13u);
        }
        if (id == 0u) {
            rct_type = br.read_u32(6u, 0u, 0u, 2u, 2u, 4u, 10u, 6u);
            if (rct_type >= 42u) return false;
        } else if (id == 1u) {
            num_c = br.read_u32(1u, 0u, 3u, 0u, 4u, 0u, 1u, 13u);
            nb_colors = br.read_u32(0u, 8u, 256u, 10u, 1280u, 12u, 5376u, 16u);
            nb_deltas = br.read_u32(0u, 0u, 1u, 8u, 257u, 10u, 1281u, 16u);
            predictor = static_cast<uint32_t>(br.read_bits(4u));
            if (predictor >= 14u) return false;
        } else if (id == 2u) {
            uint32_t ns = br.read_u32(0u, 0u, 1u, 4u, 9u, 6u, 41u, 8u);
            squeezes.resize(ns);
            for (uint32_t i = 0u; i < ns; ++i) {
                if (!squeezes[i].read(br)) return false;
            }
        }
        return br.ok();
    }
};

struct ModImage {
    size_t w = 0u, h = 0u;
    int bitdepth = 8;
    size_t nb_meta_channels = 0u;
    std::vector<ModChannel> ch;
    std::vector<ModTransform> transforms;

    void init(size_t iw, size_t ih, int bd, size_t nch) {
        w = iw; h = ih; bitdepth = bd; nb_meta_channels = 0u;
        transforms.clear();
        ch.resize(nch);
        for (size_t i = 0u; i < nch; ++i) ch[i].resize(iw, ih, 0, 0);
    }

    static int64_t smooth_tendency(int64_t B, int64_t a, int64_t n) {
        int64_t diff = 0;
        if (B >= a && a >= n) {
            diff = (4 * B - 3 * n - a + 6) / 12;
            if (diff - (diff & 1) > 2 * (B - a)) diff = 2 * (B - a) + 1;
            if (diff + (diff & 1) > 2 * (a - n)) diff = 2 * (a - n);
        } else if (B <= a && a <= n) {
            diff = (4 * B - 3 * n - a - 6) / 12;
            if (diff + (diff & 1) < 2 * (B - a)) diff = 2 * (B - a) - 1;
            if (diff - (diff & 1) < 2 * (a - n)) diff = 2 * (a - n);
        }
        return diff;
    }

    static int32_t get_palette_val(const ModChannel& pal, int index, size_t c, int bit_depth) {
        if (index < 0) {
            static constexpr int16_t kDeltaPal[72][3] = {
                {0,0,0}, {4,4,4}, {11,0,0}, {0,0,-13}, {0,-12,0}, {-10,-10,-10},
                {-18,-18,-18}, {-27,-27,-27}, {-18,-18,0}, {0,0,-32}, {-32,0,0}, {-37,-37,-37},
                {0,-32,-32}, {24,24,45}, {50,50,50}, {-45,-24,-24}, {-24,-45,-45}, {0,-24,-24},
                {-34,-34,0}, {-24,0,-24}, {-45,-45,-24}, {64,64,64}, {-32,0,-32}, {0,-32,0},
                {-32,0,32}, {-24,-45,-24}, {45,24,45}, {24,-24,-45}, {-45,-24,24}, {80,80,80},
                {64,0,0}, {0,0,-64}, {0,-64,-64}, {-24,-24,45}, {96,96,96}, {64,64,0},
                {45,-24,-24}, {34,-34,0}, {112,112,112}, {24,-45,-45}, {45,45,-24}, {0,-32,32},
                {24,-24,45}, {0,96,96}, {45,-24,24}, {24,-45,-24}, {-24,-45,24}, {0,-64,0},
                {96,0,0}, {128,128,128}, {64,0,64}, {144,144,144}, {96,96,0}, {-36,-36,36},
                {45,-24,-45}, {45,-45,-24}, {0,0,-96}, {0,128,128}, {0,96,0}, {45,24,-45},
                {-128,0,0}, {24,-45,24}, {-45,24,-45}, {64,0,-64}, {64,-64,-64}, {96,0,96},
                {45,-45,24}, {24,45,-45}, {64,64,-64}, {128,128,0}, {0,0,-128}, {-24,45,-45}
            };
            if (c >= 3u) return 0;
            int idx = -(index + 1);
            idx %= (1 + 2 * 71);
            int32_t res = kDeltaPal[(idx + 1) >> 1][c] * ((idx & 1) ? 1 : -1);
            if (bit_depth > 8) res *= (1 << (bit_depth - 8));
            return res;
        }
        int psz = static_cast<int>(pal.w);
        if (index >= psz && index < psz + 64) {
            if (c >= 3u) return 0;
            int idx = (index - psz) >> (c * 2u);
            uint64_t val = static_cast<uint64_t>(idx & 3);
            return static_cast<int32_t>((val * ((1ULL << bit_depth) - 1ULL)) >> 2) +
                   (1 << std::max(0, bit_depth - 3));
        }
        if (index >= psz + 64) {
            if (c >= 3u) return 0;
            int idx = index - (psz + 64);
            if (c == 1u) idx /= 5;
            else if (c == 2u) idx /= 25;
            uint64_t val = static_cast<uint64_t>(idx % 5);
            return static_cast<int32_t>((val * ((1ULL << bit_depth) - 1ULL)) >> 2);
        }
        return pal.row(c)[static_cast<size_t>(index)];
    }

    bool meta_apply(ModTransform& tr) {
        if (tr.id == 0u) { // RCT
            if (ch.size() < 3u || tr.begin_c > ch.size() - 3u) return false;
            uint32_t c0 = tr.begin_c;
            if (ch[c0].w != ch[c0 + 1u].w || ch[c0].h != ch[c0 + 1u].h ||
                ch[c0].w != ch[c0 + 2u].w || ch[c0].h != ch[c0 + 2u].h) return false;
            return true;
        }
        if (tr.id == 1u) { // Palette
            uint32_t c0 = tr.begin_c;
            uint32_t c1 = c0 + tr.num_c - 1u;
            if (tr.num_c == 0u || c1 >= ch.size()) return false;
            for (uint32_t c = c0 + 1u; c <= c1; ++c) {
                if (ch[c].w != ch[c0].w || ch[c].h != ch[c0].h) return false;
            }
            const uint64_t pal_entries = static_cast<uint64_t>(tr.nb_colors) + static_cast<uint64_t>(tr.nb_deltas);
            if (pal_entries == 0u || pal_entries > (1ULL << 20) || pal_entries * tr.num_c > (16ULL << 20))
                return false;
            size_t nb = tr.num_c;
            if (c0 >= nb_meta_channels) nb_meta_channels += 1u;
            else {
                if (c1 >= nb_meta_channels) return false;
                nb_meta_channels = nb_meta_channels + 2u - nb;
            }
            ch.erase(ch.begin() + static_cast<ptrdiff_t>(c0 + 1u),
                     ch.begin() + static_cast<ptrdiff_t>(c1 + 1u));
            ModChannel pal;
            pal.resize(static_cast<size_t>(pal_entries), nb, -1, -1);
            ch.insert(ch.begin(), std::move(pal));
            return true;
        }
        if (tr.id == 2u) { // Squeeze
            if (tr.squeezes.empty()) {
                // DefaultSqueezeParameters
                if (nb_meta_channels >= ch.size()) return true;
                size_t nb_c = ch.size() - nb_meta_channels;
                size_t cw = ch[nb_meta_channels].w;
                size_t chh = ch[nb_meta_channels].h;
                bool wide = cw > chh;
                if (nb_c > 2u && ch[nb_meta_channels + 1u].w == cw &&
                    ch[nb_meta_channels + 1u].h == chh) {
                    SqueezeParams p;
                    p.horizontal = true; p.in_place = false;
                    p.begin_c = static_cast<uint32_t>(nb_meta_channels + 1u);
                    p.num_c = 2u;
                    tr.squeezes.push_back(p);
                    p.horizontal = false;
                    tr.squeezes.push_back(p);
                }
                SqueezeParams p;
                p.begin_c = static_cast<uint32_t>(nb_meta_channels);
                p.num_c = static_cast<uint32_t>(nb_c);
                p.in_place = true;
                if (!wide && chh > 8u) {
                    p.horizontal = false;
                    tr.squeezes.push_back(p);
                    chh = (chh + 1u) / 2u;
                }
                while (cw > 8u || chh > 8u) {
                    if (cw > 8u) { p.horizontal = true; tr.squeezes.push_back(p); cw = (cw + 1u) / 2u; }
                    if (chh > 8u) { p.horizontal = false; tr.squeezes.push_back(p); chh = (chh + 1u) / 2u; }
                }
            }
            for (const auto& sp : tr.squeezes) {
                uint32_t c0 = sp.begin_c;
                uint32_t c1 = sp.begin_c + sp.num_c - 1u;
                if (sp.num_c == 0u || c1 >= ch.size()) return false;
                if (c0 < nb_meta_channels) {
                    if (c1 >= nb_meta_channels || !sp.in_place) return false;
                    nb_meta_channels += sp.num_c;
                }
                size_t off = sp.in_place ? (c1 + 1u) : ch.size();
                for (uint32_t c = c0; c <= c1; ++c) {
                    if (ch[c].hshift > 30 || ch[c].vshift > 30) return false;
                    size_t cw = ch[c].w, chh = ch[c].h;
                    if (cw == 0u || chh == 0u) return false;
                    size_t rw = cw, rh = chh;
                    if (sp.horizontal) {
                        ch[c].w = (cw + 1u) / 2u;
                        if (ch[c].hshift >= 0) ++ch[c].hshift;
                        rw = cw - ch[c].w;
                    } else {
                        ch[c].h = (chh + 1u) / 2u;
                        if (ch[c].vshift >= 0) ++ch[c].vshift;
                        rh = chh - ch[c].h;
                    }
                    ch[c].data.assign(ch[c].w * ch[c].h, 0);
                    ModChannel res;
                    res.resize(rw, rh, ch[c].hshift, ch[c].vshift);
                    ch.insert(ch.begin() + static_cast<ptrdiff_t>(off + (c - c0)), std::move(res));
                }
            }
            return true;
        }
        return false;
    }

    bool undo_transforms(const WeightedHeader& wp_hdr) {
        for (int ti = static_cast<int>(transforms.size()) - 1; ti >= 0; --ti) {
            const ModTransform& tr = transforms[static_cast<size_t>(ti)];
            if (tr.id == 0u) { // Inverse RCT
                uint32_t c0 = tr.begin_c;
                if (ch.size() < 3u || c0 > ch.size() - 3u) return false;
                if (ch[c0].w != ch[c0 + 1u].w || ch[c0].h != ch[c0 + 1u].h ||
                    ch[c0].w != ch[c0 + 2u].w || ch[c0].h != ch[c0 + 2u].h) return false;
                int perm = static_cast<int>(tr.rct_type / 7u);
                int kind = static_cast<int>(tr.rct_type % 7u);
                size_t n = ch[c0].w * ch[c0].h;
                if (ch[c0].data.size() < n || ch[c0 + 1u].data.size() < n || ch[c0 + 2u].data.size() < n) return false;
                int32_t* p0 = ch[c0].data.data();
                int32_t* p1 = ch[c0 + 1u].data.data();
                int32_t* p2 = ch[c0 + 2u].data.data();
                for (size_t i = 0u; i < n; ++i) {
                    int32_t a = p0[i], b = p1[i], c = p2[i];
                    if (kind == 6) {
                        int32_t tmp = a - (c >> 1);
                        int32_t g = c + tmp;
                        int32_t b2 = tmp - (b >> 1);
                        int32_t r = b2 + b;
                        a = r; b = g; c = b2;
                    } else if (kind == 1) { c += a; }
                    else if (kind == 2) { b += a; }
                    else if (kind == 3) { b += a; c += a; }
                    else if (kind == 4) { b += a; c += (a + b) >> 1; }
                    else if (kind == 5) { c += a; b += (a + c) >> 1; }
                    switch (perm) {
                    case 0: p0[i] = a; p1[i] = b; p2[i] = c; break;
                    case 1: p0[i] = b; p1[i] = c; p2[i] = a; break;
                    case 2: p0[i] = c; p1[i] = a; p2[i] = b; break;
                    case 3: p0[i] = a; p1[i] = c; p2[i] = b; break;
                    case 4: p0[i] = c; p1[i] = b; p2[i] = a; break;
                    case 5: p0[i] = b; p1[i] = a; p2[i] = c; break;
                    default: p0[i] = a; p1[i] = b; p2[i] = c; break;
                    }
                }
            } else if (tr.id == 1u) { // Inverse Palette
                if (nb_meta_channels < 1u || ch.empty()) return false;
                size_t nb = ch[0].h;
                uint32_t c0 = tr.begin_c + 1u;
                if (nb == 0u || c0 >= ch.size()) return false;
                size_t cw = ch[c0].w, chh = ch[c0].h;
                for (size_t i = 1u; i < nb; ++i) {
                    ModChannel nc;
                    nc.resize(cw, chh, ch[c0].hshift, ch[c0].vshift);
                    ch.insert(ch.begin() + static_cast<ptrdiff_t>(c0 + 1u), std::move(nc));
                }
                const ModChannel& pal = ch[0];
                int bd = std::min(bitdepth, 24);
                if (cw > 0u && chh > 0u) {
                    if (tr.nb_deltas == 0u && tr.predictor == 0u) {
                        std::vector<int32_t> indices = ch[c0].data;
                        for (size_t y = 0u; y < chh; ++y) {
                            for (size_t x = 0u; x < cw; ++x) {
                                int idx = indices[y * cw + x];
                                if (nb == 1u && pal.w > 0u) idx = std::clamp(idx, 0, static_cast<int>(pal.w) - 1);
                                for (size_t c = 0u; c < nb; ++c) {
                                    ch[c0 + c].row(y)[x] = get_palette_val(pal, idx, c, bd);
                                }
                            }
                        }
                    } else {
                        std::vector<int32_t> indices = ch[c0].data;
                        for (size_t c = 0u; c < nb; ++c) {
                            ModChannel& dst = ch[c0 + c];
                            WeightedState wp(wp_hdr, cw);
                            for (size_t y = 0u; y < chh; ++y) {
                                int32_t* r = dst.row(y);
                                for (size_t x = 0u; x < cw; ++x) {
                                    int idx = indices[y * cw + x];
                                    int32_t pe = get_palette_val(pal, idx, c, bd);
                                    int64_t W  = x ? r[x - 1u] : (y ? dst.row(y - 1u)[0] : 0);
                                    int64_t N  = y ? dst.row(y - 1u)[x] : W;
                                    int64_t NW = (x && y) ? dst.row(y - 1u)[x - 1u] : W;
                                    int64_t NE = (x + 1u < cw && y) ? dst.row(y - 1u)[x + 1u] : N;
                                    int64_t WW = (x > 1u) ? r[x - 2u] : W;
                                    int64_t NN = (y > 1u) ? dst.row(y - 2u)[x] : N;
                                    int64_t NEE = (x + 2u < cw && y) ? dst.row(y - 1u)[x + 2u] : NE;
                                    int64_t wp_p = (tr.predictor == 6u) ? wp.predict(x, y, N, W, NE, NW, NN, nullptr) : 0;
                                    int64_t val = pe;
                                    if (idx < static_cast<int>(tr.nb_deltas)) {
                                        val += modular_predict_one(static_cast<int>(tr.predictor), W, N, NN, NW, NE, WW, NEE, wp_p);
                                    }
                                    r[x] = static_cast<int32_t>(val);
                                    if (tr.predictor == 6u) wp.update(val, x, y);
                                }
                            }
                        }
                    }
                }
                if (c0 >= nb_meta_channels) --nb_meta_channels;
                else nb_meta_channels = nb_meta_channels + nb - 2u;
                ch.erase(ch.begin());
            } else if (tr.id == 2u) { // Inverse Squeeze
                for (int si = static_cast<int>(tr.squeezes.size()) - 1; si >= 0; --si) {
                    const SqueezeParams& sp = tr.squeezes[static_cast<size_t>(si)];
                    uint32_t c0 = sp.begin_c;
                    uint32_t c1 = sp.begin_c + sp.num_c - 1u;
                    size_t off = sp.in_place ? (c1 + 1u) : (ch.size() - sp.num_c);
                    if (c0 < nb_meta_channels) nb_meta_channels -= sp.num_c;
                    for (uint32_t c = c0; c <= c1; ++c) {
                        size_t rc = off + (c - c0);
                        if (rc >= ch.size()) return false;
                        const ModChannel& ca = ch[c];
                        const ModChannel& cr = ch[rc];
                        if (sp.horizontal) {
                            int nhs = (ca.hshift > 0) ? (ca.hshift - 1) : ca.hshift;
                            if (cr.w == 0u) { ch[c].hshift = nhs; continue; }
                            ModChannel out;
                            out.resize(ca.w + cr.w, ca.h, nhs, ca.vshift);
                            for (size_t y = 0u; y < ca.h; ++y) {
                                const int32_t* pa = ca.row(y);
                                const int32_t* pr = cr.row(y);
                                int32_t* po = out.row(y);
                                for (size_t x = 0u; x < cr.w; ++x) {
                                    int64_t avg = pa[x];
                                    int64_t navg = (x + 1u < ca.w) ? pa[x + 1u] : avg;
                                    int64_t left = x ? po[(x << 1) - 1u] : avg;
                                    int64_t diff = static_cast<int64_t>(pr[x]) + smooth_tendency(left, avg, navg);
                                    int64_t A = avg + (diff / 2);
                                    po[x << 1] = static_cast<int32_t>(A);
                                    po[(x << 1) + 1u] = static_cast<int32_t>(A - diff);
                                }
                                if (out.w & 1u) po[out.w - 1u] = pa[ca.w - 1u];
                            }
                            ch[c] = std::move(out);
                        } else {
                            int nvs = (ca.vshift > 0) ? (ca.vshift - 1) : ca.vshift;
                            if (cr.h == 0u) { ch[c].vshift = nvs; continue; }
                            ModChannel out;
                            out.resize(ca.w, ca.h + cr.h, ca.hshift, nvs);
                            for (size_t y = 0u; y < cr.h; ++y) {
                                const int32_t* pa = ca.row(y);
                                const int32_t* pna = ca.row((y + 1u < ca.h) ? (y + 1u) : y);
                                const int32_t* pr = cr.row(y);
                                const int32_t* pprev = y ? out.row((y << 1) - 1u) : pa;
                                int32_t* po0 = out.row(y << 1);
                                int32_t* po1 = out.row((y << 1) + 1u);
                                for (size_t x = 0u; x < ca.w; ++x) {
                                    int64_t avg = pa[x];
                                    int64_t navg = pna[x];
                                    int64_t top = pprev[x];
                                    int64_t diff = static_cast<int64_t>(pr[x]) + smooth_tendency(top, avg, navg);
                                    int64_t A = avg + (diff / 2);
                                    po0[x] = static_cast<int32_t>(A);
                                    po1[x] = static_cast<int32_t>(A - diff);
                                }
                            }
                            if (out.h & 1u) {
                                std::memcpy(out.row(out.h - 1u), ca.row(ca.h - 1u), ca.w * sizeof(int32_t));
                            }
                            ch[c] = std::move(out);
                        }
                    }
                    ch.erase(ch.begin() + static_cast<ptrdiff_t>(off),
                             ch.begin() + static_cast<ptrdiff_t>(off + sp.num_c));
                }
            }
        }
        transforms.clear();
        return true;
    }
};

inline bool decode_modular_channel(BitReader& br, SymbolReader& sr,
                                   const MATree& tree, const WeightedHeader& wp_hdr,
                                   ModImage& img, size_t chan_idx, size_t stream_id) {
    ModChannel& ch = img.ch[chan_idx];
    if (ch.w == 0u || ch.h == 0u) return true;

    // Filter static properties (0=channel, 1=stream_id) & check if WP or refs are needed
    bool need_wp = false;
    int32_t max_prop = 15;
    std::vector<MANode> sub = tree;
    // Traverse to find root after static properties
    uint32_t root = 0u;
    const int32_t static_p[2] = { static_cast<int32_t>(chan_idx), static_cast<int32_t>(stream_id) };
    while (sub[root].property >= 0 && sub[root].property < 2) {
        root = (static_p[sub[root].property] > sub[root].splitval) ? sub[root].lchild : sub[root].rchild;
    }
    // Check if single-leaf fast path!
    if (sub[root].property == -1) {
        const MANode& lf = sub[root];
        size_t cluster = sr.code->cluster_map[lf.lchild];
        if (lf.predictor == 0u) { // Zero predictor fast path
            for (size_t y = 0u; y < ch.h; ++y) {
                int32_t* r = ch.row(y);
                for (size_t x = 0u; x < ch.w; ++x) {
                    int64_t u = unpack_signed(sr.read_uint_clustered(cluster, br));
                    r[x] = static_cast<int32_t>(u * lf.multiplier + lf.offset);
                }
            }
            return br.ok();
        }
        if (lf.predictor == 5u && lf.offset == 0 && lf.multiplier == 1) { // Gradient fast path
            for (size_t y = 0u; y < ch.h; ++y) {
                int32_t* r = ch.row(y);
                const int32_t* rt = y ? ch.row(y - 1u) : nullptr;
                for (size_t x = 0u; x < ch.w; ++x) {
                    int32_t W = x ? r[x - 1u] : (rt ? rt[0] : 0);
                    int32_t N = rt ? rt[x] : W;
                    int32_t NW = (x && rt) ? rt[x - 1u] : W;
                    int32_t g = clamped_gradient(N, W, NW);
                    r[x] = g + unpack_signed(sr.read_uint_clustered(cluster, br));
                }
            }
            return br.ok();
        }
    }

    // Scan reachable nodes for WP usage and max property index
    {
        std::vector<uint32_t> stk;
        stk.push_back(root);
        while (!stk.empty()) {
            uint32_t ni = stk.back(); stk.pop_back();
            const MANode& n = sub[ni];
            if (n.property == -1) {
                if (n.predictor == 6u) need_wp = true;
            } else {
                if (n.property == 15) need_wp = true;
                if (n.property > max_prop) max_prop = n.property;
                if (n.property < 2) {
                    stk.push_back((static_p[n.property] > n.splitval) ? n.lchild : n.rchild);
                } else {
                    stk.push_back(n.lchild);
                    stk.push_back(n.rchild);
                }
            }
        }
    }

    // Collect reference channels if max_prop >= 16
    std::vector<size_t> ref_chans;
    if (max_prop >= 16) {
        size_t need_refs = (static_cast<size_t>(max_prop - 16) / 4u) + 1u;
        for (int j = static_cast<int>(chan_idx) - 1; j >= 0 && ref_chans.size() < need_refs; --j) {
            const ModChannel& rc = img.ch[static_cast<size_t>(j)];
            if (rc.w == ch.w && rc.h == ch.h && rc.hshift == ch.hshift && rc.vshift == ch.vshift) {
                ref_chans.push_back(static_cast<size_t>(j));
            }
        }
    }

    size_t nprops = std::max<size_t>(16u, static_cast<size_t>(max_prop) + 1u);
    std::vector<int32_t> props(nprops, 0);
    props[0] = static_p[0];
    props[1] = static_p[1];

    WeightedState wp(wp_hdr, need_wp ? ch.w : 1u);
    for (size_t y = 0u; y < ch.h; ++y) {
        int32_t* r = ch.row(y);
        const int32_t* rt = y ? ch.row(y - 1u) : nullptr;
        const int32_t* rtt = (y > 1u) ? ch.row(y - 2u) : rt;
        props[2] = static_cast<int32_t>(y);
        props[9] = 0; // local gradient resets each row

        for (size_t x = 0u; x < ch.w; ++x) {
            int64_t W   = x ? r[x - 1u] : (rt ? rt[0] : 0);
            int64_t N   = rt ? rt[x] : W;
            int64_t NW  = (x && rt) ? rt[x - 1u] : W;
            int64_t NE  = (x + 1u < ch.w && rt) ? rt[x + 1u] : N;
            int64_t WW  = (x > 1u) ? r[x - 2u] : W;
            int64_t NN  = rtt ? rtt[x] : N;
            int64_t NEE = (x + 2u < ch.w && rt) ? rt[x + 2u] : NE;

            props[3] = static_cast<int32_t>(x);
            props[4] = static_cast<int32_t>(N >= 0 ? N : -N);
            props[5] = static_cast<int32_t>(W >= 0 ? W : -W);
            props[6] = static_cast<int32_t>(N);
            props[7] = static_cast<int32_t>(W);
            props[8] = static_cast<int32_t>(W - props[9]);
            props[9] = static_cast<int32_t>(W + N - NW);
            props[10] = static_cast<int32_t>(W - NW);
            props[11] = static_cast<int32_t>(NW - N);
            props[12] = static_cast<int32_t>(N - NE);
            props[13] = static_cast<int32_t>(N - NN);
            props[14] = static_cast<int32_t>(W - WW);

            int64_t wp_p = 0;
            if (need_wp) {
                wp_p = wp.predict(x, y, N, W, NE, NW, NN, &props[15]);
            }
            if (!ref_chans.empty()) {
                size_t po = 16u;
                for (size_t rci : ref_chans) {
                    const ModChannel& rc = img.ch[rci];
                    const int32_t* rr = rc.row(y);
                    const int32_t* rrt = y ? rc.row(y - 1u) : rr;
                    int32_t v = rr[x];
                    int32_t vl = x ? rr[x - 1u] : 0;
                    int32_t vt = y ? rrt[x] : vl;
                    int32_t vtl = (x && y) ? rrt[x - 1u] : vl;
                    int32_t vp = clamped_gradient(vl, vt, vtl);
                    if (po + 3u < nprops) {
                        const int64_t av = v >= 0 ? static_cast<int64_t>(v) : -static_cast<int64_t>(v);
                        props[po + 0u] = static_cast<int32_t>(std::min<int64_t>(av, INT32_MAX));
                        props[po + 1u] = v;
                        const int64_t d64 = static_cast<int64_t>(v) - static_cast<int64_t>(vp);
                        const int64_t ad = d64 >= 0 ? d64 : -d64;
                        props[po + 2u] = static_cast<int32_t>(std::min<int64_t>(ad, INT32_MAX));
                        props[po + 3u] = static_cast<int32_t>(std::clamp<int64_t>(d64, INT32_MIN, INT32_MAX));
                    }
                    po += 4u;
                }
            }

            uint32_t ni = root;
            while (sub[ni].property >= 0) {
                int32_t p = sub[ni].property;
                int32_t pv = (p < static_cast<int32_t>(nprops)) ? props[static_cast<size_t>(p)] : 0;
                ni = (pv > sub[ni].splitval) ? sub[ni].lchild : sub[ni].rchild;
            }
            const MANode& lf = sub[ni];
            uint32_t u = sr.read_uint(lf.lchild, br);
            int64_t guess = lf.offset + modular_predict_one(lf.predictor, W, N, NN, NW, NE, WW, NEE, wp_p);
            int64_t val = static_cast<int64_t>(unpack_signed(u)) * lf.multiplier + guess;
            r[x] = static_cast<int32_t>(val);
            if (need_wp) wp.update(val, x, y);
        }
    }
    return br.ok();
}

inline bool modular_decompress(BitReader& br, ModImage& img, size_t stream_id,
                               size_t max_chan_size, bool undo_transforms,
                               const MATree* global_tree, const EntropyCode* global_code,
                               WeightedHeader* out_wp_hdr = nullptr) {
    if (img.ch.empty()) return true;
    bool use_global_tree = br.read_bool();
    WeightedHeader wp_hdr;
    if (!wp_hdr.read(br)) return false;
    if (out_wp_hdr) *out_wp_hdr = wp_hdr;

    uint32_t ntr = br.read_u32(0u, 0u, 1u, 0u, 2u, 4u, 18u, 8u);
    img.transforms.resize(ntr);
    for (uint32_t i = 0u; i < ntr; ++i) {
        if (!img.transforms[i].read(br)) return false;
        if (!img.meta_apply(img.transforms[i])) return false;
    }

    size_t num_chans = 0u;
    size_t dist_mul = 0u;
    for (size_t i = 0u; i < img.ch.size(); ++i) {
        if (i >= img.nb_meta_channels && (img.ch[i].w > max_chan_size || img.ch[i].h > max_chan_size)) {
            break;
        }
        if (img.ch[i].w == 0u || img.ch[i].h == 0u) continue;
        if (img.ch[i].w > dist_mul) dist_mul = img.ch[i].w;
        ++num_chans;
    }
    if (num_chans == 0u) {
        if (undo_transforms && !img.undo_transforms(wp_hdr)) return false;
        return br.ok();
    }

    MATree local_tree;
    EntropyCode local_code;
    const MATree* tree = global_tree;
    const EntropyCode* code = global_code;
    if (!use_global_tree) {
        uint64_t limit = 1024u;
        for (size_t i = 0u; i < img.ch.size(); ++i) {
            if (i >= img.nb_meta_channels && (img.ch[i].w > max_chan_size || img.ch[i].h > max_chan_size)) break;
            limit += static_cast<uint64_t>(img.ch[i].w) * img.ch[i].h;
        }
        limit = std::min<uint64_t>(limit, 1ULL << 20);
        if (!decode_ma_tree(br, local_tree, static_cast<size_t>(limit))) return false;
        if (!local_code.read(br, (local_tree.size() + 1u) / 2u)) return false;
        tree = &local_tree;
        code = &local_code;
    } else if (!tree || !code || tree->empty()) {
        return false;
    }

    SymbolReader sr;
    if (!sr.init(*code, br, dist_mul)) return false;
    for (size_t i = 0u; i < img.ch.size(); ++i) {
        if (i >= img.nb_meta_channels && (img.ch[i].w > max_chan_size || img.ch[i].h > max_chan_size)) {
            break;
        }
        if (img.ch[i].w == 0u || img.ch[i].h == 0u) continue;
        if (!decode_modular_channel(br, sr, *tree, wp_hdr, img, i, stream_id)) return false;
    }
    if (!br.ok() || !sr.check_final_state()) return false;
    if (undo_transforms && !img.undo_transforms(wp_hdr)) return false;
    return true;
}

// ---------------------------------------------------------------------------
// VarDCT Pipeline (ISO/IEC 18181-1 Annexes F, G, I, J, K)
// ---------------------------------------------------------------------------

static constexpr size_t kNumAcStrategies = 27u;
static constexpr size_t kNumOrders = 13u;
static constexpr size_t kNumQuantTables = 17u;
static constexpr size_t kCoeffOrderLimit = 6156u;

static constexpr uint8_t kAcsCx[kNumAcStrategies] = {
    1, 1, 1, 1, 2, 4, 1, 2, 1, 4, 2, 4, 1, 1, 1, 1, 1, 1, 8, 4, 8, 16, 8, 16, 32, 16, 32
};
static constexpr uint8_t kAcsCy[kNumAcStrategies] = {
    1, 1, 1, 1, 2, 4, 2, 1, 4, 1, 4, 2, 1, 1, 1, 1, 1, 1, 8, 8, 4, 16, 16, 8, 32, 32, 16
};
static constexpr uint8_t kAcsLog2Blocks[kNumAcStrategies] = {
    0, 0, 0, 0, 2, 4, 1, 1, 2, 2, 3, 3, 0, 0, 0, 0, 0, 0, 6, 5, 5, 8, 7, 7, 10, 9, 9
};
static constexpr uint8_t kStrategyOrder[kNumAcStrategies] = {
    0, 1, 1, 1, 2, 3, 4, 4, 5, 5, 6, 6, 1, 1, 1, 1, 1, 1, 7, 8, 8, 9, 10, 10, 11, 12, 12
};
static constexpr uint8_t kStrategyToQuantTable[kNumAcStrategies] = {
    0, 1, 2, 3, 4, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 10, 10, 11, 12, 12, 13, 14, 14, 15, 16, 16
};
static constexpr uint8_t kQuantTableReqX[kNumQuantTables] = {
    1, 1, 1, 1, 2, 4, 1, 1, 2, 1, 1, 8, 4, 16, 8, 32, 16
};
static constexpr uint8_t kQuantTableReqY[kNumQuantTables] = {
    1, 1, 1, 1, 2, 4, 2, 4, 4, 1, 1, 8, 8, 16, 16, 32, 32
};
static constexpr size_t kCoeffOrderOffset[3 * kNumOrders + 1] = {
    0,    1,    2,    3,    4,    5,    6,    10,   14,   18,
    34,   50,   66,   68,   70,   72,   76,   80,   84,   92,
    100,  108,  172,  236,  300,  332,  364,  396,  652,  908,
    1164, 1292, 1420, 1548, 2572, 3596, 4620, 5132, 5644, kCoeffOrderLimit
};

inline size_t coeff_order_offset(size_t ord, size_t c) {
    return kCoeffOrderOffset[3u * ord + c] * 64u;
}

inline void compute_natural_coeff_order(uint8_t strat, uint32_t* out) {
    size_t cx = kAcsCx[strat];
    size_t cy = kAcsCy[strat];
    if (cy > cx) std::swap(cy, cx);
    size_t xs = cx / cy;
    size_t xsm = xs - 1u;
    size_t xss = ceil_log2(static_cast<uint32_t>(xs));
    size_t cur = cx * cy;
    for (size_t i = 0u; i < cx * 8u; ++i) {
        for (size_t j = 0u; j <= i; ++j) {
            size_t x = j, y = i - j;
            if (i & 1u) std::swap(x, y);
            if ((y & xsm) != 0u) continue;
            y >>= xss;
            size_t val = (x < cx && y < cy) ? (y * cx + x) : (cur++);
            out[val] = static_cast<uint32_t>(y * cx * 8u + x);
        }
    }
    for (size_t ip = cx * 8u - 1u; ip > 0u; --ip) {
        size_t i = ip - 1u;
        for (size_t j = 0u; j <= i; ++j) {
            size_t x = cx * 8u - 1u - (i - j);
            size_t y = cx * 8u - 1u - j;
            if (i & 1u) std::swap(x, y);
            if ((y & xsm) != 0u) continue;
            y >>= xss;
            out[cur++] = static_cast<uint32_t>(y * cx * 8u + x);
        }
    }
}

// ---------------------------------------------------------------------------
// Dequantization Matrices (ISO/IEC 18181-1 Annex K)
// ---------------------------------------------------------------------------

struct DctQuantParams {
    size_t num_bands = 0u;
    float  bands[3][17]{};
};

struct QuantEncoding {
    uint32_t mode = 0u; // 0=Library, 1=ID, 2=DCT2, 3=DCT4, 4=DCT4X8, 5=AFV, 6=DCT, 7=RAW
    DctQuantParams dct;
    DctQuantParams dct_afv4;
    float id_w[3][3]{};
    float dct2_w[3][6]{};
    float dct4_mul[3][2]{};
    float dct4x8_mul[3]{};
    float afv_w[3][9]{};
    std::vector<int32_t> qraw;
    float qraw_den = 1.0f / (8.0f * 255.0f);
};

inline QuantEncoding make_default_quant_encoding(size_t qt_idx) {
    QuantEncoding qe;
    auto set_dct = [&](size_t nb, const float b0[], const float b1[], const float b2[]) {
        qe.mode = 6u;
        qe.dct.num_bands = nb;
        for (size_t i = 0u; i < nb; ++i) {
            qe.dct.bands[0][i] = b0[i];
            qe.dct.bands[1][i] = b1[i];
            qe.dct.bands[2][i] = b2[i];
        }
    };
    auto set_dct_scaled = [&](float sc, float s0, float s1, float s2) {
        static constexpr float kR0[8] = {1.0f, -1.025f, -0.78f, -0.65012f, -0.19041574084286472f, -0.20819395464f, -0.421064f, -0.32733845535848671f};
        static constexpr float kR1[8] = {1.0f, -0.3041958212306401f, -0.3633036457487539f, -0.35660379990111464f, -0.3443074455424403f, -0.33699592683512467f, -0.30180866526242109f, -0.27321683125358037f};
        static constexpr float kR2[8] = {1.0f, -1.2f, -1.2f, -0.8f, -0.7f, -0.7f, -0.4f, -0.5f};
        qe.mode = 6u;
        qe.dct.num_bands = 8u;
        for (size_t i = 0u; i < 8u; ++i) {
            qe.dct.bands[0][i] = (i == 0u) ? (sc * s0) : kR0[i];
            qe.dct.bands[1][i] = (i == 0u) ? (sc * s1) : kR1[i];
            qe.dct.bands[2][i] = (i == 0u) ? (sc * s2) : kR2[i];
        }
    };

    switch (qt_idx) {
    case 0u: { // DCT8
        static constexpr float b0[6] = {3150.0f, 0.0f, -0.4f, -0.4f, -0.4f, -2.0f};
        static constexpr float b1[6] = {560.0f,  0.0f, -0.3f, -0.3f, -0.3f, -0.3f};
        static constexpr float b2[6] = {512.0f, -2.0f, -1.0f,  0.0f, -1.0f, -2.0f};
        set_dct(6u, b0, b1, b2);
        break;
    }
    case 1u: { // IDENTITY
        qe.mode = 1u;
        static constexpr float w[3][3] = {
            {280.0f, 3160.0f, 3160.0f},
            {60.0f,   864.0f,  864.0f},
            {18.0f,   200.0f,  200.0f}
        };
        std::memcpy(qe.id_w, w, sizeof(w));
        break;
    }
    case 2u: { // DCT2X2
        qe.mode = 2u;
        static constexpr float w[3][6] = {
            {3840.0f, 2560.0f, 1280.0f, 640.0f, 480.0f, 300.0f},
            {960.0f,   640.0f,  320.0f, 180.0f, 140.0f, 120.0f},
            {640.0f,   320.0f,  128.0f,  64.0f,  32.0f,  16.0f}
        };
        std::memcpy(qe.dct2_w, w, sizeof(w));
        break;
    }
    case 3u: { // DCT4X4
        static constexpr float b0[4] = {2200.0f, 0.0f, 0.0f, 0.0f};
        static constexpr float b1[4] = {392.0f,  0.0f, 0.0f, 0.0f};
        static constexpr float b2[4] = {112.0f, -0.25f, -0.25f, -0.5f};
        set_dct(4u, b0, b1, b2);
        qe.mode = 3u;
        for (int c = 0; c < 3; ++c) { qe.dct4_mul[c][0] = 1.0f; qe.dct4_mul[c][1] = 1.0f; }
        break;
    }
    case 4u: { // DCT16X16
        static constexpr float b0[7] = {8996.8725711814115328f, -1.3000777393353804f, -0.49424529824571225f, -0.439093774457103443f, -0.6350101832695744f, -0.90177264050827612f, -1.6162099239887414f};
        static constexpr float b1[7] = {3191.48366296844234752f, -0.67424582104194355f, -0.80745813428471001f, -0.44925837484843441f, -0.35865440981033403f, -0.31322389111877305f, -0.37615025315725483f};
        static constexpr float b2[7] = {1157.50408145487200256f, -2.0531423165804414f, -1.4f, -0.50687130033378396f, -0.42708730624733904f, -1.4856834539296244f, -4.9209142884401604f};
        set_dct(7u, b0, b1, b2);
        break;
    }
    case 5u: { // DCT32X32
        static constexpr float b0[8] = {15718.40830982518931456f, -1.025f, -0.98f, -0.9012f, -0.4f, -0.48819395464f, -0.421064f, -0.27f};
        static constexpr float b1[8] = {7305.7636810695983104f, -0.8041958212306401f, -0.7633036457487539f, -0.55660379990111464f, -0.49785304658857626f, -0.43699592683512467f, -0.40180866526242109f, -0.27321683125358037f};
        static constexpr float b2[8] = {3803.53173721215041536f, -3.060733579805728f, -2.0413270132490346f, -2.0235650159727417f, -0.5495389509954993f, -0.4f, -0.4f, -0.3f};
        set_dct(8u, b0, b1, b2);
        break;
    }
    case 6u: { // DCT8X16
        static constexpr float b0[7] = {7240.7734393502f, -0.7f, -0.7f, -0.2f, -0.2f, -0.2f, -0.5f};
        static constexpr float b1[7] = {1448.15468787004f, -0.5f, -0.5f, -0.5f, -0.2f, -0.2f, -0.2f};
        static constexpr float b2[7] = {506.854140754517f, -1.4f, -0.2f, -0.5f, -0.5f, -1.5f, -3.6f};
        set_dct(7u, b0, b1, b2);
        break;
    }
    case 7u: { // DCT8X32
        static constexpr float b0[8] = {16283.2494710648897f, -1.7812845336559429f, -1.6309059012653515f, -1.0382179034313539f, -0.85f, -0.7f, -0.9f, -1.2360638576849587f};
        static constexpr float b1[8] = {5089.15750884921511936f, -0.320049391452786891f, -0.35362849922161446f, -0.30340000000000003f, -0.61f, -0.5f, -0.5f, -0.6f};
        static constexpr float b2[8] = {3397.77603275308720128f, -0.321327362693153371f, -0.34507619223117997f, -0.70340000000000003f, -0.9f, -1.0f, -1.0f, -1.1754605576265209f};
        set_dct(8u, b0, b1, b2);
        break;
    }
    case 8u: { // DCT16X32
        static constexpr float b0[8] = {13844.97076442300573f, -0.97113799999999995f, -0.658f, -0.42026f, -0.22712f, -0.2206f, -0.226f, -0.6f};
        static constexpr float b1[8] = {4798.964084220744293f, -0.61125308982767057f, -0.83770786552491361f, -0.79014862079498627f, -0.2692727459704829f, -0.38272769465388551f, -0.22924222653091453f, -0.20719098826199578f};
        static constexpr float b2[8] = {1807.236946760964614f, -1.2f, -1.2f, -0.7f, -0.7f, -0.7f, -0.4f, -0.5f};
        set_dct(8u, b0, b1, b2);
        break;
    }
    case 9u: { // DCT4X8
        static constexpr float b0[4] = {2198.050556016380522f, -0.96269623020744692f, -0.76194253026666783f, -0.6551140670773547f};
        static constexpr float b1[4] = {764.3655248643528689f, -0.92630200888366945f, -0.9675229603596517f, -0.27845290869168118f};
        static constexpr float b2[4] = {527.107573587542228f, -1.4594385811273854f, -1.450082094097871593f, -1.5843722511996204f};
        set_dct(4u, b0, b1, b2);
        qe.mode = 4u;
        qe.dct4x8_mul[0] = qe.dct4x8_mul[1] = qe.dct4x8_mul[2] = 1.0f;
        break;
    }
    case 10u: { // AFV0
        qe = make_default_quant_encoding(9u);
        QuantEncoding q4 = make_default_quant_encoding(3u);
        qe.mode = 5u;
        qe.dct_afv4 = q4.dct;
        static constexpr float w[3][9] = {
            {3072.0f, 3072.0f, 256.0f, 256.0f, 256.0f, 414.0f,  0.0f,   0.0f,   0.0f},
            {1024.0f, 1024.0f,  50.0f,  50.0f,  50.0f,  58.0f,  0.0f,   0.0f,   0.0f},
            { 384.0f,  384.0f,  12.0f,  12.0f,  12.0f,  22.0f, -0.25f, -0.25f, -0.25f}
        };
        std::memcpy(qe.afv_w, w, sizeof(w));
        break;
    }
    case 11u: set_dct_scaled(0.9f,  26629.073922049845f, 9311.3238710010046f, 4992.2486445538634f); break;
    case 12u: set_dct_scaled(0.65f, 23629.073922049845f, 8611.3238710010046f, 4492.2486445538634f); break;
    case 13u: set_dct_scaled(1.8f,  26629.073922049845f, 9311.3238710010046f, 4992.2486445538634f); break;
    case 14u: set_dct_scaled(1.3f,  23629.073922049845f, 8611.3238710010046f, 4492.2486445538634f); break;
    case 15u: set_dct_scaled(3.6f,  26629.073922049845f, 9311.3238710010046f, 4992.2486445538634f); break;
    default:  set_dct_scaled(2.6f,  23629.073922049845f, 8611.3238710010046f, 4492.2486445538634f); break;
    }
    return qe;
}

struct DequantMatrices {
    float dc_quant[3] = { 1.0f / 4096.0f, 1.0f / 512.0f, 1.0f / 256.0f };
    std::vector<QuantEncoding> encodings;
    std::vector<float> tables[kNumQuantTables]; // 3 * (req_x*8 * req_y*8) floats each

    static float quant_mult(float v) {
        return (v > 0.0f) ? (1.0f + v) : (1.0f / (1.0f - v));
    }

    static bool compute_dct_weights(size_t rows, size_t cols,
                                    const DctQuantParams& p, float* out) {
        if (p.num_bands == 0u || p.num_bands > 17u) return false;
        static constexpr float kSqrt2 = 1.4142135623730950488f;
        for (size_t c = 0u; c < 3u; ++c) {
            float b[17];
            b[0] = p.bands[c][0];
            if (b[0] < 1e-8f) return false;
            for (size_t i = 1u; i < p.num_bands; ++i) {
                b[i] = b[i - 1u] * quant_mult(p.bands[c][i]);
                if (b[i] < 1e-8f) return false;
            }
            float scale = static_cast<float>(p.num_bands - 1u) / (kSqrt2 + 1e-6f);
            float rcp_c = (cols > 1u) ? (scale / static_cast<float>(cols - 1u)) : 0.0f;
            float rcp_r = (rows > 1u) ? (scale / static_cast<float>(rows - 1u)) : 0.0f;
            for (size_t y = 0u; y < rows; ++y) {
                float dy = static_cast<float>(y) * rcp_r;
                for (size_t x = 0u; x < cols; ++x) {
                    float dx = static_cast<float>(x) * rcp_c;
                    float w = b[0];
                    if (p.num_bands > 1u) {
                        float sp = std::sqrt(dx * dx + dy * dy);
                        size_t idx = static_cast<size_t>(sp);
                        if (idx + 1u >= p.num_bands) idx = p.num_bands - 2u;
                        float frac = sp - static_cast<float>(idx);
                        w = b[idx] * std::pow(b[idx + 1u] / b[idx], frac);
                    }
                    out[c * rows * cols + y * cols + x] = w;
                }
            }
        }
        return true;
    }

    static bool read_dct_params(BitReader& br, DctQuantParams& p) {
        p.num_bands = static_cast<size_t>(br.read_bits(4u)) + 1u;
        for (size_t c = 0u; c < 3u; ++c) {
            for (size_t i = 0u; i < p.num_bands; ++i) {
                if (!br.read_f16(p.bands[c][i])) return false;
            }
            if (p.bands[c][0] < 1e-8f) return false;
            p.bands[c][0] *= 64.0f;
        }
        return br.ok();
    }

    bool decode_dc(BitReader& br) {
        dc_quant[0] = 1.0f / 4096.0f;
        dc_quant[1] = 1.0f / 512.0f;
        dc_quant[2] = 1.0f / 256.0f;
        if (br.read_bool()) return br.ok(); // all_default
        for (int c = 0; c < 3; ++c) {
            float v = 0.0f;
            if (!br.read_f16(v)) return false;
            v *= (1.0f / 128.0f);
            if (v < 1e-8f) return false;
            dc_quant[c] = v;
        }
        return br.ok();
    }

    bool decode_ac(BitReader& br, const FrameDims& fdim,
                   const MATree* gtree, const EntropyCode* gcode) {
        encodings.assign(kNumQuantTables, QuantEncoding{});
        for (size_t i = 0u; i < kNumQuantTables; ++i) tables[i].clear();
        if (br.read_bool()) return br.ok(); // all_default
        for (size_t i = 0u; i < kNumQuantTables; ++i) {
            QuantEncoding& qe = encodings[i];
            size_t rx = kQuantTableReqX[i], ry = kQuantTableReqY[i];
            qe.mode = static_cast<uint32_t>(br.read_bits(3u));
            switch (qe.mode) {
            case 0u: break; // Library (predefined 0, 0 bits)
            case 1u: { // ID
                if (rx * ry != 1u) return false;
                for (int c = 0; c < 3; ++c)
                    for (int k = 0; k < 3; ++k) {
                        if (!br.read_f16(qe.id_w[c][k]) || std::fabs(qe.id_w[c][k]) < 1e-8f) return false;
                        qe.id_w[c][k] *= 64.0f;
                    }
                break;
            }
            case 2u: { // DCT2
                if (rx * ry != 1u) return false;
                for (int c = 0; c < 3; ++c)
                    for (int k = 0; k < 6; ++k) {
                        if (!br.read_f16(qe.dct2_w[c][k]) || std::fabs(qe.dct2_w[c][k]) < 1e-8f) return false;
                        qe.dct2_w[c][k] *= 64.0f;
                    }
                break;
            }
            case 3u: { // DCT4
                if (rx * ry != 1u) return false;
                for (int c = 0; c < 3; ++c)
                    for (int k = 0; k < 2; ++k)
                        if (!br.read_f16(qe.dct4_mul[c][k]) || std::fabs(qe.dct4_mul[c][k]) < 1e-8f) return false;
                if (!read_dct_params(br, qe.dct)) return false;
                break;
            }
            case 4u: { // DCT4X8
                if (rx * ry != 1u) return false;
                for (int c = 0; c < 3; ++c)
                    if (!br.read_f16(qe.dct4x8_mul[c]) || std::fabs(qe.dct4x8_mul[c]) < 1e-8f) return false;
                if (!read_dct_params(br, qe.dct)) return false;
                break;
            }
            case 5u: { // AFV
                if (rx * ry != 1u) return false;
                for (int c = 0; c < 3; ++c) {
                    for (int k = 0; k < 9; ++k) if (!br.read_f16(qe.afv_w[c][k])) return false;
                    for (int k = 0; k < 6; ++k) qe.afv_w[c][k] *= 64.0f;
                }
                if (!read_dct_params(br, qe.dct)) return false;
                if (!read_dct_params(br, qe.dct_afv4)) return false;
                break;
            }
            case 6u: { // DCT
                if (!read_dct_params(br, qe.dct)) return false;
                break;
            }
            case 7u: { // RAW
                if (!br.read_f16(qe.qraw_den) || qe.qraw_den < 1e-8f) return false;
                ModImage mimg;
                mimg.init(rx * 8u, ry * 8u, 8, 3u);
                size_t sid = 1u + 3u * fdim.num_dc_groups + i;
                if (!modular_decompress(br, mimg, sid, 1u << 20, true, gtree, gcode)) return false;
                qe.qraw.resize(3u * rx * 8u * ry * 8u);
                for (size_t c = 0u; c < 3u; ++c) {
                    for (size_t y = 0u; y < ry * 8u; ++y) {
                        const int32_t* r = mimg.ch[c].row(y);
                        for (size_t x = 0u; x < rx * 8u; ++x) {
                            if (r[x] <= 0) return false;
                            qe.qraw[c * (rx * 8u * ry * 8u) + y * (rx * 8u) + x] = r[x];
                        }
                    }
                }
                break;
            }
            default: return false;
            }
        }
        return br.ok();
    }

    bool ensure_table(size_t qt_idx) {
        if (qt_idx >= kNumQuantTables) return false;
        if (!tables[qt_idx].empty()) return true;
        const QuantEncoding& qe = (encodings.size() == kNumQuantTables && encodings[qt_idx].mode != 0u)
                                      ? encodings[qt_idx]
                                      : make_default_quant_encoding(qt_idx);
        size_t wrows = static_cast<size_t>(kQuantTableReqX[qt_idx]) * 8u;
        size_t wcols = static_cast<size_t>(kQuantTableReqY[qt_idx]) * 8u;
        size_t num = wrows * wcols;
        std::vector<float> w(3u * num, 1.0f);

        switch (qe.mode) {
        case 1u: { // ID
            for (size_t c = 0u; c < 3u; ++c) {
                for (size_t k = 0u; k < 64u; ++k) w[c * 64u + k] = qe.id_w[c][0];
                w[c * 64u + 1u] = w[c * 64u + 8u] = qe.id_w[c][1];
                w[c * 64u + 9u] = qe.id_w[c][2];
            }
            break;
        }
        case 2u: { // DCT2
            for (size_t c = 0u; c < 3u; ++c) {
                size_t s = c * 64u;
                w[s] = 1.0f;
                w[s + 1u] = w[s + 8u] = qe.dct2_w[c][0];
                w[s + 9u] = qe.dct2_w[c][1];
                for (size_t y = 0u; y < 2u; ++y)
                    for (size_t x = 0u; x < 2u; ++x) {
                        w[s + y * 8u + x + 2u] = qe.dct2_w[c][2];
                        w[s + (y + 2u) * 8u + x] = qe.dct2_w[c][2];
                        w[s + (y + 2u) * 8u + x + 2u] = qe.dct2_w[c][3];
                    }
                for (size_t y = 0u; y < 4u; ++y)
                    for (size_t x = 0u; x < 4u; ++x) {
                        w[s + y * 8u + x + 4u] = qe.dct2_w[c][4];
                        w[s + (y + 4u) * 8u + x] = qe.dct2_w[c][4];
                        w[s + (y + 4u) * 8u + x + 4u] = qe.dct2_w[c][5];
                    }
            }
            break;
        }
        case 3u: { // DCT4
            float w4[3 * 16];
            if (!compute_dct_weights(4u, 4u, qe.dct, w4)) return false;
            for (size_t c = 0u; c < 3u; ++c) {
                for (size_t y = 0u; y < 8u; ++y)
                    for (size_t x = 0u; x < 8u; ++x)
                        w[c * 64u + y * 8u + x] = w4[c * 16u + (y / 2u) * 4u + (x / 2u)];
                w[c * 64u + 1u] /= qe.dct4_mul[c][0];
                w[c * 64u + 8u] /= qe.dct4_mul[c][0];
                w[c * 64u + 9u] /= qe.dct4_mul[c][1];
            }
            break;
        }
        case 4u: { // DCT4X8
            float w48[3 * 32];
            if (!compute_dct_weights(4u, 8u, qe.dct, w48)) return false;
            for (size_t c = 0u; c < 3u; ++c) {
                for (size_t y = 0u; y < 8u; ++y)
                    for (size_t x = 0u; x < 8u; ++x)
                        w[c * 64u + y * 8u + x] = w48[c * 32u + (y / 2u) * 8u + x];
                w[c * 64u + 8u] /= qe.dct4x8_mul[c];
            }
            break;
        }
        case 5u: { // AFV
            static constexpr float kFreqs[16] = {
                0.0f, 0.0f, 0.8517778890324296f, 5.37778436506804f,
                0.0f, 0.0f, 4.734747904497923f,  5.449245381693219f,
                1.6598270267479331f, 4.0f, 7.275749096817861f, 10.423227632456525f,
                2.662932286148962f,  7.630657783650829f, 8.962388608184032f, 12.97166202570235f
            };
            float w48[3 * 32], w44[3 * 16];
            if (!compute_dct_weights(4u, 8u, qe.dct, w48)) return false;
            if (!compute_dct_weights(4u, 4u, qe.dct_afv4, w44)) return false;
            constexpr float lo = 0.8517778890324296f;
            constexpr float hi = 12.97166202570235f - lo + 1e-6f;
            for (size_t c = 0u; c < 3u; ++c) {
                float b[4];
                b[0] = qe.afv_w[c][5];
                if (b[0] < 1e-8f) return false;
                for (int i = 1; i < 4; ++i) {
                    b[i] = b[i - 1] * quant_mult(qe.afv_w[c][i + 5]);
                    if (b[i] < 1e-8f) return false;
                }
                size_t s = c * 64u;
                w[s] = 1.0f;
                w[s + 8u] = qe.afv_w[c][0];
                w[s + 1u] = qe.afv_w[c][1];
                w[s + 16u] = qe.afv_w[c][2];
                w[s + 2u] = qe.afv_w[c][3];
                w[s + 18u] = qe.afv_w[c][4];
                for (size_t y = 0u; y < 4u; ++y) {
                    for (size_t x = 0u; x < 4u; ++x) {
                        if (x < 2u && y < 2u) continue;
                        float sp = (kFreqs[y * 4u + x] - lo) * 3.0f / hi;
                        size_t idx = static_cast<size_t>(sp);
                        if (idx > 2u) idx = 2u;
                        float frac = sp - static_cast<float>(idx);
                        w[s + (2u * y) * 8u + 2u * x] = b[idx] * std::pow(b[idx + 1u] / b[idx], frac);
                    }
                }
                for (size_t y = 0u; y < 4u; ++y)
                    for (size_t x = 0u; x < 8u; ++x)
                        if (x != 0u || y != 0u) w[s + (2u * y + 1u) * 8u + x] = w48[c * 32u + y * 8u + x];
                for (size_t y = 0u; y < 4u; ++y)
                    for (size_t x = 0u; x < 4u; ++x)
                        if (x != 0u || y != 0u) w[s + (2u * y) * 8u + 2u * x + 1u] = w44[c * 16u + y * 4u + x];
            }
            break;
        }
        case 6u: { // DCT
            if (!compute_dct_weights(wrows, wcols, qe.dct, w.data())) return false;
            break;
        }
        case 7u: { // RAW
            if (qe.qraw.size() != 3u * num) return false;
            for (size_t i = 0u; i < 3u * num; ++i) w[i] = 1.0f / (qe.qraw_den * static_cast<float>(qe.qraw[i]));
            break;
        }
        default: return false;
        }

        tables[qt_idx].resize(3u * num);
        for (size_t i = 0u; i < 3u * num; ++i) {
            if (w[i] < 1e-8f || w[i] >= 1e8f) return false;
            tables[qt_idx][i] = 1.0f / w[i];
        }
        return true;
    }

    const float* matrix(uint8_t strat) const {
        return tables[kStrategyToQuantTable[strat]].data();
    }
};

// ---------------------------------------------------------------------------
// Quantizer, BlockCtxMap, ColorCorrelation
// ---------------------------------------------------------------------------

struct Quantizer {
    uint32_t global_scale = 1u;
    uint32_t quant_dc = 16u;
    float    scale_f = 1.0f / 65536.0f;
    float    inv_global_scale = 65536.0f;
    float    mul_dc[3]{};

    bool read(BitReader& br, const DequantMatrices& dm) {
        global_scale = br.read_u32(1u, 11u, 2049u, 11u, 4097u, 12u, 8193u, 16u);
        quant_dc = br.read_u32(16u, 0u, 1u, 5u, 1u, 8u, 1u, 16u);
        if (global_scale == 0u || quant_dc == 0u) return false;
        scale_f = static_cast<float>(global_scale) / 65536.0f;
        inv_global_scale = 65536.0f / static_cast<float>(global_scale);
        float inv_qdc = inv_global_scale / static_cast<float>(quant_dc);
        for (int c = 0; c < 3; ++c) mul_dc[c] = inv_qdc * dm.dc_quant[c];
        return br.ok();
    }

    static float adjust_quant_bias(int32_t q, int c, const float biases[4]) {
        if (q == 0) return 0.0f;
        if (q == 1) return biases[c];
        if (q == -1) return -biases[c];
        float qf = static_cast<float>(q);
        return qf - biases[3] / qf;
    }
};

struct BlockCtxMap {
    static constexpr uint32_t kNonZeroBuckets = 37u;
    static constexpr uint32_t kZeroDensityCount = 458u;
    static constexpr uint8_t kDefaultMap[39] = {
        0, 1, 2, 2, 3,  3,  4,  5,  6,  6,  6,  6,  6,
        7, 8, 9, 9, 10, 11, 12, 13, 14, 14, 14, 14, 14,
        7, 8, 9, 9, 10, 11, 12, 13, 14, 14, 14, 14, 14
    };
    static constexpr uint16_t kFreqCtx[64] = {
        0,  0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14,
        15, 15, 16, 16, 17, 17, 18, 18, 19, 19, 20, 20, 21, 21, 22, 22,
        23, 23, 23, 23, 24, 24, 24, 24, 25, 25, 25, 25, 26, 26, 26, 26,
        27, 27, 27, 27, 28, 28, 28, 28, 29, 29, 29, 29, 30, 30, 30, 30
    };
    static constexpr uint16_t kNnzCtx[64] = {
        0,   0,   31,  62,  62,  93,  93,  93,  93,  123, 123, 123, 123,
        152, 152, 152, 152, 152, 152, 152, 152, 180, 180, 180, 180, 180,
        180, 180, 180, 180, 180, 180, 180, 206, 206, 206, 206, 206, 206,
        206, 206, 206, 206, 206, 206, 206, 206, 206, 206, 206, 206, 206,
        206, 206, 206, 206, 206, 206, 206, 206, 206, 206, 206, 206
    };

    std::vector<int32_t>  dc_thresh[3];
    std::vector<uint32_t> qf_thresh;
    std::vector<uint8_t>  ctx_map;
    size_t num_ctxs = 15u;
    size_t num_dc_ctxs = 1u;

    void set_default() {
        for (int j = 0; j < 3; ++j) dc_thresh[j].clear();
        qf_thresh.clear();
        ctx_map.assign(kDefaultMap, kDefaultMap + 39u);
        num_ctxs = 15u;
        num_dc_ctxs = 1u;
    }

    bool read(BitReader& br) {
        if (br.read_bool()) { set_default(); return br.ok(); }
        num_dc_ctxs = 1u;
        for (int j = 0; j < 3; ++j) {
            size_t n = static_cast<size_t>(br.read_bits(4u));
            dc_thresh[j].resize(n);
            num_dc_ctxs *= (n + 1u);
            for (size_t i = 0u; i < n; ++i) {
                dc_thresh[j][i] = unpack_signed(br.read_u32(0u, 4u, 16u, 8u, 272u, 16u, 65808u, 32u));
            }
        }
        size_t nqf = static_cast<size_t>(br.read_bits(4u));
        qf_thresh.resize(nqf);
        for (size_t i = 0u; i < nqf; ++i) {
            qf_thresh[i] = br.read_u32(0u, 2u, 4u, 3u, 12u, 5u, 44u, 8u) + 1u;
        }
        if (num_dc_ctxs * (nqf + 1u) > 64u) return false;
        size_t total = 3u * kNumOrders * num_dc_ctxs * (nqf + 1u);
        if (!read_cluster_map(br, total, ctx_map, num_ctxs)) return false;
        return num_ctxs <= 16u && br.ok();
    }

    size_t context(uint8_t dc_idx, uint32_t qf, size_t ord, size_t c) const {
        size_t qi = 0u;
        for (uint32_t t : qf_thresh) if (qf > t) ++qi;
        size_t idx = (c < 2u) ? (c ^ 1u) : 2u;
        idx = idx * kNumOrders + ord;
        idx = idx * (qf_thresh.size() + 1u) + qi;
        idx = idx * num_dc_ctxs + dc_idx;
        return ctx_map[idx];
    }

    uint32_t num_ac_contexts() const {
        return static_cast<uint32_t>(num_ctxs * (kNonZeroBuckets + kZeroDensityCount));
    }

    uint32_t nonzero_context(uint32_t nz, uint32_t bctx) const {
        if (nz >= 64u) nz = 64u;
        uint32_t bucket = (nz < 8u) ? nz : (4u + nz / 2u);
        return bucket * static_cast<uint32_t>(num_ctxs) + bctx;
    }

    uint32_t zero_density_offset(uint32_t bctx) const {
        return static_cast<uint32_t>(num_ctxs * kNonZeroBuckets + kZeroDensityCount * bctx);
    }

    static uint32_t zero_density_ctx(size_t nnz_left, size_t k, size_t covered,
                                     size_t log2_cov, size_t prev) {
        size_t nl = (nnz_left + covered - 1u) >> log2_cov;
        size_t kk = k >> log2_cov;
        if (nl >= 64u) nl = 63u;
        if (kk >= 64u) kk = 63u;
        return static_cast<uint32_t>((kNnzCtx[nl] + kFreqCtx[kk]) * 2u + prev);
    }
};

struct ColorCorrelation {
    uint32_t color_factor = 84u;
    float    color_scale = 1.0f / 84.0f;
    float    base_x = 0.0f;
    float    base_b = 1.0f;
    int32_t  ytox_dc = 0;
    int32_t  ytob_dc = 0;
    float    dc_factors[3]{};

    void init(bool is_xyb) {
        color_factor = 84u;
        color_scale = 1.0f / 84.0f;
        base_x = 0.0f;
        base_b = is_xyb ? 1.0f : 0.0f;
        ytox_dc = 0;
        ytob_dc = 0;
        recompute();
    }

    void recompute() {
        dc_factors[0] = ytox_ratio(ytox_dc);
        dc_factors[1] = 0.0f;
        dc_factors[2] = ytob_ratio(ytob_dc);
    }

    float ytox_ratio(int32_t f) const { return base_x + static_cast<float>(f) * color_scale; }
    float ytob_ratio(int32_t f) const { return base_b + static_cast<float>(f) * color_scale; }

    bool decode_dc(BitReader& br) {
        if (br.read_bool()) { recompute(); return br.ok(); }
        color_factor = br.read_u32(84u, 0u, 256u, 0u, 2u, 8u, 258u, 16u);
        if (color_factor == 0u) return false;
        color_scale = 1.0f / static_cast<float>(color_factor);
        if (!br.read_f16(base_x) || std::fabs(base_x) > 4.0f) return false;
        if (!br.read_f16(base_b) || std::fabs(base_b) > 4.0f) return false;
        ytox_dc = static_cast<int32_t>(br.read_bits(8u)) - 128;
        ytob_dc = static_cast<int32_t>(br.read_bits(8u)) - 128;
        recompute();
        return br.ok();
    }
};

// ---------------------------------------------------------------------------
// Fast Recursive Radix-2 1D & 2D DCT-II / IDCT-II + AFV / Identity / DCT2/4
// ---------------------------------------------------------------------------

inline float wc_mult(size_t N, size_t i) {
    // Precomputed 1 / (2 * cos((i + 0.5) * pi / N)) for all JXL radix-2 DCT sizes (4..256)
    static constexpr float kWc4[2] = {
        0.5411961f, 1.30656296f
    };
    static constexpr float kWc8[4] = {
        0.509795579f, 0.601344887f, 0.899976223f, 2.56291545f
    };
    static constexpr float kWc16[8] = {
        0.502419286f, 0.522498615f, 0.566944035f, 0.646821783f, 0.788154623f, 1.06067769f,
        1.7224471f, 5.10114862f
    };
    static constexpr float kWc32[16] = {
        0.500602998f, 0.50547096f, 0.51544731f, 0.531042591f, 0.553103896f, 0.582934968f,
        0.622504123f, 0.674808341f, 0.744536271f, 0.839349645f, 0.972568238f, 1.16943993f,
        1.48416462f, 2.05778101f, 3.40760842f, 10.1900081f
    };
    static constexpr float kWc64[32] = {
        0.500150636f, 0.501358452f, 0.503788726f, 0.507471172f, 0.512451479f, 0.518792713f,
        0.526577315f, 0.535909817f, 0.546920438f, 0.559769813f, 0.574655184f, 0.591818536f,
        0.611557348f, 0.634238937f, 0.660319808f, 0.690372128f, 0.725120522f, 0.765494165f,
        0.812702091f, 0.868344715f, 0.934583597f, 1.01440826f, 1.11207162f, 1.23383274f,
        1.38929396f, 1.59397228f, 1.87467598f, 2.28205007f, 2.92462843f, 4.08461108f,
        6.79675071f, 20.3738782f
    };
    static constexpr float kWc128[64] = {
        0.500037652f, 0.500339037f, 0.500942718f, 0.501850517f, 0.503065191f, 0.504590443f,
        0.506430955f, 0.508592421f, 0.511081593f, 0.51390633f, 0.517075663f, 0.520599866f,
        0.52449054f, 0.528760709f, 0.533424933f, 0.538499435f, 0.544002246f, 0.549953374f,
        0.556374993f, 0.563291665f, 0.570730588f, 0.578721885f, 0.587298937f, 0.596498763f,
        0.606362462f, 0.616935726f, 0.628269432f, 0.640420338f, 0.653451895f, 0.667435201f,
        0.682450126f, 0.698586651f, 0.715946455f, 0.734644824f, 0.754812939f, 0.776600658f,
        0.800179896f, 0.825748774f, 0.853536751f, 0.883811005f, 0.916884446f, 0.953125874f,
        0.992972961f, 1.03694904f, 1.08568506f, 1.13994868f, 1.20068326f, 1.26906117f,
        1.34655763f, 1.43505509f, 1.5369941f, 1.65559652f, 1.79520522f, 1.96181785f,
        2.16395782f, 2.41416f, 2.73164503f, 3.14746219f, 3.71524274f, 4.53629094f,
        5.82768838f, 8.1538486f, 13.5842903f, 40.7446881f
    };
    static constexpr float kWc256[128] = {
        0.500009413f, 0.500084723f, 0.500235402f, 0.500461562f, 0.500763373f, 0.501141065f,
        0.501594922f, 0.502125288f, 0.502732567f, 0.503417222f, 0.504179775f, 0.505020811f,
        0.505940978f, 0.506940987f, 0.508021614f, 0.509183704f, 0.510428167f, 0.511755985f,
        0.513168213f, 0.514665978f, 0.516250484f, 0.517923015f, 0.519684936f, 0.521537694f,
        0.523482828f, 0.525521963f, 0.52765682f, 0.529889218f, 0.532221077f, 0.534654423f,
        0.537191393f, 0.539834238f, 0.542585331f, 0.545447171f, 0.548422389f, 0.551513754f,
        0.55472418f, 0.558056735f, 0.561514646f, 0.565101311f, 0.568820302f, 0.572675382f,
        0.576670509f, 0.580809853f, 0.585097801f, 0.589538976f, 0.594138248f, 0.598900748f,
        0.603831884f, 0.608937363f, 0.614223201f, 0.61969575f, 0.625361718f, 0.631228189f,
        0.637302652f, 0.643593028f, 0.650107698f, 0.656855535f, 0.663845942f, 0.671088887f,
        0.678594946f, 0.686375349f, 0.694442026f, 0.702807665f, 0.711485769f, 0.720490724f,
        0.729837863f, 0.739543553f, 0.749625275f, 0.760101722f, 0.770992902f, 0.782320257f,
        0.794106789f, 0.806377203f, 0.819158067f, 0.832477991f, 0.846367818f, 0.860860854f,
        0.875993109f, 0.891803579f, 0.908334559f, 0.925631999f, 0.943745903f, 0.962730785f,
        0.982646188f, 1.00355728f, 1.02553551f, 1.04865941f, 1.07301549f, 1.09869926f,
        1.12581641f, 1.15448427f, 1.18483336f, 1.2170094f, 1.25117548f, 1.28751481f,
        1.32623388f, 1.36756626f, 1.41177723f, 1.4591693f, 1.51008903f, 1.56493528f,
        1.62416951f, 1.68832855f, 1.75804061f, 1.83404561f, 1.91722116f, 2.00861611f,
        2.10949453f, 2.22139378f, 2.34620266f, 2.48626791f, 2.64454188f, 2.8247914f,
        3.03189945f, 3.27231159f, 3.55471533f, 3.89110779f, 4.29853753f, 4.80207601f,
        5.44016622f, 6.27490841f, 7.41356676f, 9.05875145f, 11.6446273f, 16.3000231f,
        27.1639777f, 81.4878422f
    };
    switch (N) {
    case 4u:   return kWc4[i];
    case 8u:   return kWc8[i];
    case 16u:  return kWc16[i];
    case 32u:  return kWc32[i];
    case 64u:  return kWc64[i];
    case 128u: return kWc128[i];
    case 256u: return kWc256[i];
    default: {
        static constexpr double kPi = 3.14159265358979323846;
        return static_cast<float>(1.0 / (2.0 * std::cos((static_cast<double>(i) + 0.5) * kPi / static_cast<double>(N))));
    }
    }
}

inline void dct1d_rec(float* x, size_t N, float* tmp) {
    if (N <= 1u) return;
    if (N == 2u) {
        float a = x[0], b = x[1];
        x[0] = a + b;
        x[1] = a - b;
        return;
    }
    const size_t h = N / 2u;
    for (size_t i = 0u; i < h; ++i) {
        tmp[i]     = x[i] + x[N - 1u - i];
        tmp[h + i] = (x[i] - x[N - 1u - i]) * wc_mult(N, i);
    }
    dct1d_rec(tmp, h, tmp + N);
    dct1d_rec(tmp + h, h, tmp + N);
    static constexpr float kSqrt2 = 1.4142135623730950488f;
    tmp[h] = tmp[h] * kSqrt2 + tmp[h + 1u];
    for (size_t i = 1u; i + 1u < h; ++i) tmp[h + i] += tmp[h + i + 1u];
    for (size_t i = 0u; i < h; ++i) {
        x[2u * i]      = tmp[i];
        x[2u * i + 1u] = tmp[h + i];
    }
}

inline void idct1d_rec(const float* in, size_t in_stride, float* out, size_t out_stride,
                       size_t N, float* tmp) {
    if (N == 1u) { out[0] = in[0]; return; }
    if (N == 2u) {
        float a = in[0], b = in[in_stride];
        out[0] = a + b;
        out[out_stride] = a - b;
        return;
    }
    const size_t h = N / 2u;
    for (size_t i = 0u; i < h; ++i) {
        tmp[i]     = in[2u * i * in_stride];
        tmp[h + i] = in[(2u * i + 1u) * in_stride];
    }
    idct1d_rec(tmp, 1u, tmp, 1u, h, tmp + N);
    for (size_t i = h - 1u; i > 0u; --i) tmp[h + i] += tmp[h + i - 1u];
    static constexpr float kSqrt2 = 1.4142135623730950488f;
    tmp[h] *= kSqrt2;
    idct1d_rec(tmp + h, 1u, tmp + h, 1u, h, tmp + N);
    for (size_t i = 0u; i < h; ++i) {
        float a = tmp[i];
        float b = tmp[h + i] * wc_mult(N, i);
        out[i * out_stride] = a + b;
        out[(N - 1u - i) * out_stride] = a - b;
    }
}

// Computes scaled 2D IDCT matching ISO/IEC 18181-1 (transposed input when rows >= cols)
inline void compute_scaled_idct_2d(size_t rows, size_t cols, const float* from,
                                   float* to, size_t to_stride, float* scratch) {
    float* blk = scratch;
    float* tmp = scratch + rows * cols;
    if (rows < cols) {
        // from is rows x cols (non-transposed): IDCT along cols (horizontal), then rows (vertical)
        for (size_t r = 0u; r < rows; ++r) {
            idct1d_rec(from + r * cols, 1u, blk + r * cols, 1u, cols, tmp);
        }
        for (size_t c = 0u; c < cols; ++c) {
            idct1d_rec(blk + c, cols, to + c, to_stride, rows, tmp);
        }
    } else {
        // from is cols x rows (transposed!): IDCT along cols (down columns of from -> rows of output),
        // then transpose to rows x cols, then IDCT along rows (down columns)
        // Wait: from[c * rows + r] has col-freq c (0..cols-1) along axis 0, row-freq r (0..rows-1) along axis 1.
        // Step 1: IDCT of length cols down columns of from (stride = rows) -> blk[x * rows + r]
        for (size_t r = 0u; r < rows; ++r) {
            idct1d_rec(from + r, rows, blk + r, rows, cols, tmp);
        }
        // Step 2: IDCT of length rows along rows of blk (stride = 1) -> output column x (stride = to_stride)
        for (size_t x = 0u; x < cols; ++x) {
            idct1d_rec(blk + x * rows, 1u, to + x, to_stride, rows, tmp);
        }
    }
}

inline float dct_resample_scale(size_t from_n, size_t to_n, size_t i) {
    // Ratio for upsampling LF DCT(from_n) into DCT(to_n), where to_n = 8 * from_n
    if (i == 0u || to_n == from_n) return 1.0f;
    static constexpr float kResample2[2] = { 1.0f, 1.10893735f };
    static constexpr float kResample4[4] = { 1.0f, 1.0257601f, 1.10893735f, 1.27055937f };
    static constexpr float kResample8[8] = {
        1.0f, 1.0063535f, 1.0257601f, 1.05930173f, 1.10893735f, 1.17777654f,
        1.27055937f, 1.39448984f
    };
    static constexpr float kResample16[16] = {
        1.0f, 1.00158305f, 1.0063535f, 1.01437591f, 1.0257601f, 1.04066459f,
        1.05930173f, 1.08194477f, 1.10893735f, 1.140706f, 1.17777654f, 1.22079568f,
        1.27055937f, 1.32805056f, 1.39448984f, 1.47140432f
    };
    static constexpr float kResample32[32] = {
        1.0f, 1.00039543f, 1.00158305f, 1.00356684f, 1.0063535f, 1.00995244f,
        1.01437591f, 1.01963907f, 1.0257601f, 1.03276037f, 1.04066459f, 1.04950102f,
        1.05930173f, 1.07010282f, 1.08194477f, 1.09487283f, 1.10893735f, 1.12419435f,
        1.140706f, 1.15854124f, 1.17777654f, 1.19849667f, 1.22079568f, 1.24477792f,
        1.27055937f, 1.29826901f, 1.32805056f, 1.36006439f, 1.39448984f, 1.43152789f,
        1.47140432f, 1.51437344f
    };
    if (to_n == from_n * 8u && i < from_n) {
        switch (from_n) {
        case 2u:  return kResample2[i];
        case 4u:  return kResample4[i];
        case 8u:  return kResample8[i];
        case 16u: return kResample16[i];
        case 32u: return kResample32[i];
        default: break;
        }
    }
    static constexpr double kPi = 3.14159265358979323846;
    double v = std::cos(static_cast<double>(i) * kPi / (2.0 * static_cast<double>(to_n))) *
               std::cos(static_cast<double>(i) * kPi / static_cast<double>(to_n)) *
               std::cos(static_cast<double>(i) * kPi / (0.5 * static_cast<double>(to_n)));
    return static_cast<float>(1.0 / v);
}

inline void lowest_frequencies_from_dc(uint8_t strat, const float* dc, size_t dc_stride,
                                       float* block, float* scratch) {
    size_t cx = kAcsCx[strat];
    size_t cy = kAcsCy[strat];
    if (cx == 1u && cy == 1u) {
        block[0] = dc[0];
        return;
    }
    // Forward scaled 2D DCT of size (cy x cx) on dc, placed into top-left of block
    // with CoefficientLayout: out_stride = max(cx, cy) * 8
    size_t rows = cy, cols = cx;
    float* buf = scratch;
    float* tmp = scratch + rows * cols;
    // Copy dc(rows x cols) into buf
    for (size_t r = 0u; r < rows; ++r) {
        for (size_t c = 0u; c < cols; ++c) buf[r * cols + c] = dc[r * dc_stride + c];
    }
    // 1D DCT along rows (length rows, down columns) with 1/rows scale
    float col_v_stack[32];
    std::vector<float> col_v_heap;
    float* col_v = (rows <= 32u) ? col_v_stack : (col_v_heap.resize(rows), col_v_heap.data());
    for (size_t c = 0u; c < cols; ++c) {
        for (size_t r = 0u; r < rows; ++r) col_v[r] = buf[r * cols + c];
        dct1d_rec(col_v, rows, tmp);
        float inv_r = 1.0f / static_cast<float>(rows);
        for (size_t r = 0u; r < rows; ++r) buf[r * cols + c] = col_v[r] * inv_r;
    }
    // 1D DCT along cols (length cols, across rows) with 1/cols scale
    float inv_c = 1.0f / static_cast<float>(cols);
    for (size_t r = 0u; r < rows; ++r) {
        dct1d_rec(buf + r * cols, cols, tmp);
        for (size_t c = 0u; c < cols; ++c) buf[r * cols + c] *= inv_c;
    }

    size_t out_stride = std::max(rows, cols) * 8u;
    if (rows < cols) {
        for (size_t y = 0u; y < rows; ++y) {
            float sy = dct_resample_scale(rows, rows * 8u, y);
            for (size_t x = 0u; x < cols; ++x) {
                float sx = dct_resample_scale(cols, cols * 8u, x);
                block[y * out_stride + x] = buf[y * cols + x] * sy * sx;
            }
        }
    } else {
        // Transposed layout: output[c * out_stride + r]
        for (size_t c = 0u; c < cols; ++c) {
            float sc = dct_resample_scale(cols, cols * 8u, c);
            for (size_t r = 0u; r < rows; ++r) {
                float sr = dct_resample_scale(rows, rows * 8u, r);
                block[c * out_stride + r] = buf[r * cols + c] * sc * sr;
            }
        }
    }
}

inline void afv_idct_4x4(const float coeffs[16], float pixels[16]) {
    static constexpr float kBasis[16][16] = {
        { 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f },
        { 0.876902929799142f, 0.2206518106944235f, -0.10140050393753763f, -0.1014005039375375f, 0.2206518106944236f, -0.10140050393753777f, -0.10140050393753772f, -0.10140050393753763f, -0.10140050393753758f, -0.10140050393753769f, -0.1014005039375375f, -0.10140050393753768f, -0.10140050393753768f, -0.10140050393753759f, -0.10140050393753763f, -0.10140050393753741f },
        { 0.0f, 0.0f, 0.40670075830260755f, 0.44444816619734445f, 0.0f, 0.0f, 0.19574399372042936f, 0.2929100136981264f, -0.40670075830260716f, -0.19574399372042872f, 0.0f, 0.11379074460448091f, -0.44444816619734384f, -0.29291001369812636f, -0.1137907446044814f, 0.0f },
        { 0.0f, 0.0f, -0.21255748058288748f, 0.3085497062849767f, 0.0f, 0.4706702258572536f, -0.1621205195722993f, 0.0f, -0.21255748058287047f, -0.16212051957228327f, -0.47067022585725277f, -0.1464291867126764f, 0.3085497062849487f, 0.0f, -0.14642918671266536f, 0.4251149611657548f },
        { 0.0f, -0.7071067811865474f, 0.0f, 0.0f, 0.7071067811865476f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f },
        { -0.4105377591765233f, 0.6235485373547691f, -0.06435071657946274f, -0.06435071657946266f, 0.6235485373547694f, -0.06435071657946284f, -0.0643507165794628f, -0.06435071657946274f, -0.06435071657946272f, -0.06435071657946279f, -0.06435071657946266f, -0.06435071657946277f, -0.06435071657946277f, -0.06435071657946273f, -0.06435071657946274f, -0.0643507165794626f },
        { 0.0f, 0.0f, -0.4517556589999482f, 0.15854503551840063f, 0.0f, -0.04038515160822202f, 0.0074182263792423875f, 0.39351034269210167f, -0.45175565899994635f, 0.007418226379244351f, 0.1107416575309343f, 0.08298163094882051f, 0.15854503551839705f, 0.3935103426921022f, 0.0829816309488214f, -0.45175565899994796f },
        { 0.0f, 0.0f, -0.304684750724869f, 0.5112616136591823f, 0.0f, 0.0f, -0.290480129728998f, -0.06578701549142804f, 0.304684750724884f, 0.2904801297290076f, 0.0f, -0.23889773523344604f, -0.5112616136592012f, 0.06578701549142545f, 0.23889773523345467f, 0.0f },
        { 0.0f, 0.0f, 0.3017929516615495f, 0.25792362796341184f, 0.0f, 0.16272340142866204f, 0.09520022653475037f, 0.0f, 0.3017929516615503f, 0.09520022653475055f, -0.16272340142866173f, -0.35312385449816297f, 0.25792362796341295f, 0.0f, -0.3531238544981624f, -0.6035859033230976f },
        { 0.0f, 0.0f, 0.40824829046386274f, 0.0f, 0.0f, 0.0f, 0.0f, -0.4082482904638628f, -0.4082482904638635f, 0.0f, 0.0f, -0.40824829046386296f, 0.0f, 0.4082482904638634f, 0.408248290463863f, 0.0f },
        { 0.0f, 0.0f, 0.1747866975480809f, 0.0812611176717539f, 0.0f, 0.0f, -0.3675398009862027f, -0.307882213957909f, -0.17478669754808135f, 0.3675398009862011f, 0.0f, 0.4826689115059883f, -0.08126111767175039f, 0.30788221395790305f, -0.48266891150598584f, 0.0f },
        { 0.0f, 0.0f, -0.21105601049335784f, 0.18567180916109802f, 0.0f, 0.0f, 0.49215859013738733f, -0.38525013709251915f, 0.21105601049335806f, -0.49215859013738905f, 0.0f, 0.17419412659916217f, -0.18567180916109904f, 0.3852501370925211f, -0.1741941265991621f, 0.0f },
        { 0.0f, 0.0f, -0.14266084808807264f, -0.3416446842253372f, 0.0f, 0.7367497537172237f, 0.24627107722075148f, -0.08574019035519306f, -0.14266084808807344f, 0.24627107722075137f, 0.14883399227113567f, -0.04768680350229251f, -0.3416446842253373f, -0.08574019035519267f, -0.047686803502292804f, -0.14266084808807242f },
        { 0.0f, 0.0f, -0.13813540350758585f, 0.3302282550303788f, 0.0f, 0.08755115000587084f, -0.07946706605909573f, -0.4613374887461511f, -0.13813540350758294f, -0.07946706605910261f, 0.49724647109535086f, 0.12538059448563663f, 0.3302282550303805f, -0.4613374887461554f, 0.12538059448564315f, -0.13813540350758452f },
        { 0.0f, 0.0f, -0.17437602599651067f, 0.0702790691196284f, 0.0f, -0.2921026642334881f, 0.3623817333531167f, 0.0f, -0.1743760259965108f, 0.36238173335311646f, 0.29210266423348785f, -0.4326608024727445f, 0.07027906911962818f, 0.0f, -0.4326608024727457f, 0.34875205199302267f },
        { 0.0f, 0.0f, 0.11354987314994337f, -0.07417504595810355f, 0.0f, 0.19402893032594343f, -0.435190496523228f, 0.21918684838857466f, 0.11354987314994257f, -0.4351904965232251f, 0.5550443808910661f, -0.25468277124066463f, -0.07417504595810233f, 0.2191868483885728f, -0.25468277124066413f, 0.1135498731499429f }
    };
    for (size_t i = 0u; i < 16u; ++i) {
        float acc = 0.0f;
        for (size_t j = 0u; j < 16u; ++j) acc += coeffs[j] * kBasis[j][i];
        pixels[i] = acc;
    }
}

inline void transform_to_pixels(uint8_t strat, const float* coeffs,
                                float* pixels, size_t stride, float* scratch) {
    if (strat == 1u) { // IDENTITY (Hornuss)
        float b00 = coeffs[0], b01 = coeffs[1], b10 = coeffs[8], b11 = coeffs[9];
        float dcs[4] = {
            b00 + b01 + b10 + b11,
            b00 + b01 - b10 - b11,
            b00 - b01 + b10 - b11,
            b00 - b01 - b10 + b11
        };
        for (size_t y = 0u; y < 2u; ++y) {
            for (size_t x = 0u; x < 2u; ++x) {
                float rsum = 0.0f;
                for (size_t iy = 0u; iy < 4u; ++iy)
                    for (size_t ix = 0u; ix < 4u; ++ix)
                        if (ix != 0u || iy != 0u) rsum += coeffs[(y + iy * 2u) * 8u + x + ix * 2u];
                float p11 = dcs[y * 2u + x] - rsum * (1.0f / 16.0f);
                pixels[(4u * y + 1u) * stride + 4u * x + 1u] = p11;
                for (size_t iy = 0u; iy < 4u; ++iy)
                    for (size_t ix = 0u; ix < 4u; ++ix)
                        if (ix != 1u || iy != 1u)
                            pixels[(y * 4u + iy) * stride + x * 4u + ix] =
                                coeffs[(y + iy * 2u) * 8u + x + ix * 2u] + p11;
                pixels[y * 4u * stride + x * 4u] = coeffs[(y + 2u) * 8u + x + 2u] + p11;
            }
        }
        return;
    }
    if (strat == 2u) { // DCT2X2 (3-level 2x2 Haar/DCT2)
        float tmp[64];
        std::memcpy(tmp, coeffs, sizeof(tmp));
        auto idct2_top = [&](size_t S) {
            float t2[64];
            size_t n2 = S / 2u;
            for (size_t y = 0u; y < n2; ++y) {
                for (size_t x = 0u; x < n2; ++x) {
                    float c00 = tmp[y * 8u + x];
                    float c01 = tmp[y * 8u + n2 + x];
                    float c10 = tmp[(y + n2) * 8u + x];
                    float c11 = tmp[(y + n2) * 8u + n2 + x];
                    t2[y * 2u * 8u + x * 2u]            = c00 + c01 + c10 + c11;
                    t2[y * 2u * 8u + x * 2u + 1u]       = c00 + c01 - c10 - c11;
                    t2[(y * 2u + 1u) * 8u + x * 2u]     = c00 - c01 + c10 - c11;
                    t2[(y * 2u + 1u) * 8u + x * 2u + 1u] = c00 - c01 - c10 + c11;
                }
            }
            for (size_t y = 0u; y < S; ++y)
                for (size_t x = 0u; x < S; ++x)
                    tmp[y * 8u + x] = t2[y * 8u + x];
        };
        idct2_top(2u); idct2_top(4u); idct2_top(8u);
        for (size_t y = 0u; y < 8u; ++y)
            for (size_t x = 0u; x < 8u; ++x)
                pixels[y * stride + x] = tmp[y * 8u + x];
        return;
    }
    if (strat == 3u) { // DCT4X4
        float b00 = coeffs[0], b01 = coeffs[1], b10 = coeffs[8], b11 = coeffs[9];
        float dcs[4] = {
            b00 + b01 + b10 + b11,
            b00 + b01 - b10 - b11,
            b00 - b01 + b10 - b11,
            b00 - b01 - b10 + b11
        };
        for (size_t y = 0u; y < 2u; ++y) {
            for (size_t x = 0u; x < 2u; ++x) {
                float blk[16];
                blk[0] = dcs[y * 2u + x];
                for (size_t iy = 0u; iy < 4u; ++iy)
                    for (size_t ix = 0u; ix < 4u; ++ix)
                        if (ix != 0u || iy != 0u)
                            blk[iy * 4u + ix] = coeffs[(y + iy * 2u) * 8u + x + ix * 2u];
                compute_scaled_idct_2d(4u, 4u, blk, pixels + y * 4u * stride + x * 4u, stride, scratch);
            }
        }
        return;
    }
    if (strat == 12u || strat == 13u) { // DCT4X8 (12) / DCT8X4 (13)
        float b0 = coeffs[0], b1 = coeffs[8];
        float dcs[2] = { b0 + b1, b0 - b1 };
        for (size_t k = 0u; k < 2u; ++k) {
            float blk[32];
            blk[0] = dcs[k];
            for (size_t iy = 0u; iy < 4u; ++iy)
                for (size_t ix = 0u; ix < 8u; ++ix)
                    if (ix != 0u || iy != 0u)
                        blk[iy * 8u + ix] = coeffs[(k + iy * 2u) * 8u + ix];
            if (strat == 12u) {
                compute_scaled_idct_2d(4u, 8u, blk, pixels + k * 4u * stride, stride, scratch);
            } else {
                compute_scaled_idct_2d(8u, 4u, blk, pixels + k * 4u, stride, scratch);
            }
        }
        return;
    }
    if (strat >= 14u && strat <= 17u) { // AFV0..3
        size_t afv_k = strat - 14u;
        size_t ax = afv_k & 1u, ay = afv_k >> 1u;
        float b00 = coeffs[0], b01 = coeffs[1], b10 = coeffs[8];
        float d0 = (b00 + b10 + b01) * 4.0f;
        float d1 = (b00 + b10 - b01);
        float d2 = (b00 - b10);
        float c16[16], p16[16];
        c16[0] = d0;
        for (size_t iy = 0u; iy < 4u; ++iy)
            for (size_t ix = 0u; ix < 4u; ++ix)
                if (ix != 0u || iy != 0u) c16[iy * 4u + ix] = coeffs[iy * 16u + ix * 2u];
        afv_idct_4x4(c16, p16);
        for (size_t iy = 0u; iy < 4u; ++iy)
            for (size_t ix = 0u; ix < 4u; ++ix)
                pixels[(iy + ay * 4u) * stride + ax * 4u + ix] =
                    p16[(ay ? 3u - iy : iy) * 4u + (ax ? 3u - ix : ix)];

        float blk[32];
        blk[0] = d1;
        for (size_t iy = 0u; iy < 4u; ++iy)
            for (size_t ix = 0u; ix < 4u; ++ix)
                if (ix != 0u || iy != 0u) blk[iy * 4u + ix] = coeffs[iy * 16u + ix * 2u + 1u];
        compute_scaled_idct_2d(4u, 4u, blk, pixels + ay * 4u * stride + (ax ? 0u : 4u), stride, scratch);

        blk[0] = d2;
        for (size_t iy = 0u; iy < 4u; ++iy)
            for (size_t ix = 0u; ix < 8u; ++ix)
                if (ix != 0u || iy != 0u) blk[iy * 8u + ix] = coeffs[(1u + iy * 2u) * 8u + ix];
        compute_scaled_idct_2d(4u, 8u, blk, pixels + (ay ? 0u : 4u) * stride, stride, scratch);
        return;
    }

    // Standard rectangular/square DCT (8x8 .. 256x256)
    size_t rows = static_cast<size_t>(kAcsCy[strat]) * 8u;
    size_t cols = static_cast<size_t>(kAcsCx[strat]) * 8u;
    compute_scaled_idct_2d(rows, cols, coeffs, pixels, stride, scratch);
}

// ---------------------------------------------------------------------------
// Adaptive DC Smoothing (ISO/IEC 18181-1 §J.1)
// ---------------------------------------------------------------------------

inline void adaptive_dc_smoothing(std::vector<float> dc[3], size_t bw, size_t bh,
                                  const float mul_dc[3], const FrameHeader& fh) {
    static constexpr float w1 = 0.20345139757231578f;
    static constexpr float w2 = 0.0334829185968739f;
    static constexpr float w0 = 1.0f - 4.0f * (w1 + w2);

    if (fh.is_444()) {
        if (bw <= 2u || bh <= 2u) return;
        std::vector<float> out[3];
        for (int c = 0; c < 3; ++c) out[c] = dc[c];
        for (size_t y = 1u; y + 1u < bh; ++y) {
            for (size_t x = 1u; x + 1u < bw; ++x) {
                float mc[3], sm[3];
                float gap = 0.5f;
                for (int c = 0; c < 3; ++c) {
                    const float* rt = &dc[c][(y - 1u) * bw + x];
                    const float* rm = &dc[c][y * bw + x];
                    const float* rb = &dc[c][(y + 1u) * bw + x];
                    mc[c] = rm[0];
                    float side = rm[-1] + rm[1] + rt[0] + rb[0];
                    float corner = rt[-1] + rt[1] + rb[-1] + rb[1];
                    sm[c] = mc[c] * w0 + side * w1 + corner * w2;
                    float g = std::fabs((mc[c] - sm[c]) / mul_dc[c]);
                    if (g > gap) gap = g;
                }
                float fac = 3.0f - 4.0f * gap;
                if (fac < 0.0f) fac = 0.0f;
                for (int c = 0; c < 3; ++c) {
                    out[c][y * bw + x] = mc[c] + (sm[c] - mc[c]) * fac;
                }
            }
        }
        for (int c = 0; c < 3; ++c) dc[c].swap(out[c]);
    } else {
        for (int c = 0; c < 3; ++c) {
            size_t cw = bw >> fh.hshift[c];
            size_t chh = bh >> fh.vshift[c];
            if (cw <= 2u || chh <= 2u) continue;
            std::vector<float> out = dc[c];
            for (size_t y = 1u; y + 1u < chh; ++y) {
                for (size_t x = 1u; x + 1u < cw; ++x) {
                    const float* rt = &dc[c][(y - 1u) * cw + x];
                    const float* rm = &dc[c][y * cw + x];
                    const float* rb = &dc[c][(y + 1u) * cw + x];
                    float mc = rm[0];
                    float side = rm[-1] + rm[1] + rt[0] + rb[0];
                    float corner = rt[-1] + rt[1] + rb[-1] + rb[1];
                    float sm = mc * w0 + side * w1 + corner * w2;
                    float gap = std::max(0.5f, std::fabs((mc - sm) / mul_dc[c]));
                    float fac = std::max(0.0f, 3.0f - 4.0f * gap);
                    out[y * cw + x] = mc + (sm - mc) * fac;
                }
            }
            dc[c].swap(out);
        }
    }
}

// ---------------------------------------------------------------------------
// Patches, Noise, Restoration Filters (Gaborish + EPF), Color & Compositing
// ---------------------------------------------------------------------------

struct PatchEntry {
    uint32_t ref = 0u;
    size_t rx = 0u, ry = 0u, rw = 0u, rh = 0u;
    size_t dx = 0u, dy = 0u;
    struct Blend {
        uint32_t mode = 0u; // 0=None,1=Replace,2=Add,3=Mul,4=BlendAbove,5=BlendBelow,6=MulAddAbove,7=MulAddBelow
        uint32_t alpha_ch = 0u;
        bool clamp = false;
    };
    std::vector<Blend> blends; // size = 1 + num_ec
};

inline bool decode_patches(BitReader& br, size_t xsize, size_t ysize,
                           size_t num_ec, std::vector<PatchEntry>& out) {
    out.clear();
    EntropyCode code;
    if (!code.read(br, 10u)) return false;
    SymbolReader sr;
    if (!sr.init(code, br, 0u)) return false;

    uint32_t num_ref = sr.read_uint(0u, br);
    size_t max_ref = 1024u + (xsize * ysize) / 4u;
    constexpr size_t kMaxTotalPatches = 65536u;
    if (!br.ok() || num_ref > max_ref || num_ref > kMaxTotalPatches) return false;
    size_t stride = num_ec + 1u;
    for (uint32_t id = 0u; id < num_ref; ++id) {
        uint32_t ref = sr.read_uint(1u, br);
        if (!br.ok() || ref >= 4u) return false;
        size_t rx = sr.read_uint(3u, br);
        size_t ry = sr.read_uint(3u, br);
        size_t rw = static_cast<size_t>(sr.read_uint(2u, br)) + 1u;
        size_t rh = static_cast<size_t>(sr.read_uint(2u, br)) + 1u;
        size_t cnt = static_cast<size_t>(sr.read_uint(7u, br)) + 1u;
        if (!br.ok() || cnt == 0u || cnt > max_ref * 4u || cnt > kMaxTotalPatches - out.size()) return false;
        size_t last_x = 0u, last_y = 0u;
        for (size_t i = 0u; i < cnt; ++i) {
            if (!br.ok() || out.size() >= kMaxTotalPatches) return false;
            PatchEntry pe;
            pe.ref = ref; pe.rx = rx; pe.ry = ry; pe.rw = rw; pe.rh = rh;
            if (i == 0u) {
                pe.dx = sr.read_uint(4u, br);
                pe.dy = sr.read_uint(4u, br);
            } else {
                int64_t ox = static_cast<int64_t>(last_x) + unpack_signed(sr.read_uint(6u, br));
                int64_t oy = static_cast<int64_t>(last_y) + unpack_signed(sr.read_uint(6u, br));
                if (ox < 0 || oy < 0) return false;
                pe.dx = static_cast<size_t>(ox);
                pe.dy = static_cast<size_t>(oy);
            }
            last_x = pe.dx; last_y = pe.dy;
            pe.blends.resize(stride);
            for (size_t j = 0u; j < stride; ++j) {
                uint32_t bm = sr.read_uint(5u, br);
                if (!br.ok() || bm >= 8u) return false;
                pe.blends[j].mode = bm;
                if (bm >= 4u && num_ec > 1u) {
                    pe.blends[j].alpha_ch = sr.read_uint(8u, br);
                    if (pe.blends[j].alpha_ch >= num_ec) return false;
                }
                if (bm >= 3u) {
                    pe.blends[j].clamp = sr.read_uint(9u, br) != 0u;
                }
            }
            if (!br.ok()) return false;
            out.push_back(std::move(pe));
        }
    }
    return br.ok() && sr.check_final_state();
}

inline bool skip_splines(BitReader& br) {
    EntropyCode code;
    if (!code.read(br, 6u)) return false;
    SymbolReader sr;
    if (!sr.init(code, br, 0u)) return false;
    uint32_t nspl = sr.read_uint(2u, br) + 1u;
    if (!br.ok() || nspl == 0u || nspl > 16384u) return false;
    // Starting points
    for (uint32_t i = 0u; i < nspl; ++i) {
        (void)sr.read_uint(1u, br);
        (void)sr.read_uint(1u, br);
        if (!br.ok()) return false;
    }
    (void)sr.read_uint(0u, br); // quant_adjustment
    if (!br.ok()) return false;
    size_t total_cp = 0u;
    for (uint32_t i = 0u; i < nspl; ++i) {
        uint32_t ncp = sr.read_uint(3u, br);
        if (!br.ok() || ncp > 4096u) return false;
        total_cp += ncp;
        if (total_cp > (1u << 20)) return false;
        for (uint32_t k = 0u; k < ncp; ++k) {
            (void)sr.read_uint(4u, br);
            (void)sr.read_uint(4u, br);
            if (!br.ok()) return false;
        }
        for (int c = 0; c < 3; ++c)
            for (int k = 0; k < 32; ++k) (void)sr.read_uint(5u, br);
        for (int k = 0; k < 32; ++k) (void)sr.read_uint(5u, br);
        if (!br.ok()) return false;
    }
    return br.ok() && sr.check_final_state();
}

inline void apply_gaborish(std::vector<float> planes[3], size_t w, size_t h, const LoopFilter& lf) {
    if (!lf.gab || w == 0u || h == 0u) return;
    std::vector<float> tmp(w * h);
    for (int c = 0; c < 3; ++c) {
        float w0 = 1.0f, w1 = lf.gab_w1[c], w2 = lf.gab_w2[c];
        float div = w0 + 4.0f * (w1 + w2);
        if (std::fabs(div) < 1e-8f) continue;
        float inv = 1.0f / div;
        w0 *= inv; w1 *= inv; w2 *= inv;
        const float* src = planes[c].data();
        for (size_t y = 0u; y < h; ++y) {
            size_t ym = static_cast<size_t>(mirror_coord(static_cast<int64_t>(y) - 1, static_cast<int64_t>(h)));
            size_t yp = static_cast<size_t>(mirror_coord(static_cast<int64_t>(y) + 1, static_cast<int64_t>(h)));
            const float* rt = src + ym * w;
            const float* rm = src + y * w;
            const float* rb = src + yp * w;
            float* dst = tmp.data() + y * w;
            for (size_t x = 0u; x < w; ++x) {
                size_t xm = static_cast<size_t>(mirror_coord(static_cast<int64_t>(x) - 1, static_cast<int64_t>(w)));
                size_t xp = static_cast<size_t>(mirror_coord(static_cast<int64_t>(x) + 1, static_cast<int64_t>(w)));
                float s0 = rm[x];
                float s1 = rm[xm] + rm[xp] + rt[x] + rb[x];
                float s2 = rt[xm] + rt[xp] + rb[xm] + rb[xp];
                dst[x] = s0 * w0 + s1 * w1 + s2 * w2;
            }
        }
        planes[c].swap(tmp);
    }
}

inline void apply_epf(std::vector<float> planes[3], size_t w, size_t h,
                      const LoopFilter& lf, const std::vector<float>& inv_sigma,
                      size_t bw, size_t bh) {
    if (lf.epf_iters == 0u || w == 0u || h == 0u || inv_sigma.empty()) return;
    static constexpr float kMinSigma = -3.90524291751269967465540850526868f;
    static constexpr int kPlus5[5][2] = {{0, 0}, {-1, 0}, {0, -1}, {1, 0}, {0, 1}};
    static constexpr int kOff12[12][2] = {
        {-2, 0}, {-1, -1}, {-1, 0}, {-1, 1}, {0, -2}, {0, -1},
        {0, 1},  {0, 2},   {1, -1}, {1, 0},  {1, 1},  {2, 0}
    };
    static constexpr int kOff4[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};

    const float sc0 = lf.epf_channel_scale[0];
    const float sc1 = lf.epf_channel_scale[1];
    const float sc2 = lf.epf_channel_scale[2];
    const ptrdiff_t ws = static_cast<ptrdiff_t>(w);

    // Reuse output plane buffers across EPF passes
    std::vector<float> out[3];
    for (int c = 0; c < 3; ++c) out[c].resize(w * h);

    auto run_pass = [&](int pass_idx) {
        const float* p0 = planes[0].data();
        const float* p1 = planes[1].data();
        const float* p2 = planes[2].data();
        float* o0 = out[0].data();
        float* o1 = out[1].data();
        float* o2 = out[2].data();

        auto sample = [&](const float* p, int64_t x, int64_t y) -> float {
            size_t mx = static_cast<size_t>(mirror_coord(x, static_cast<int64_t>(w)));
            size_t my = static_cast<size_t>(mirror_coord(y, static_cast<int64_t>(h)));
            return p[my * w + mx];
        };

        const float sm = (pass_idx == 0) ? (lf.epf_pass0_sigma_scale * 1.65f)
                       : (pass_idx == 1) ? 1.65f
                                         : (lf.epf_pass2_sigma_scale * 1.65f);
        const float bsm = sm * lf.epf_border_sad_mul;
        const size_t margin = (pass_idx == 0) ? 3u : (pass_idx == 1) ? 2u : 1u;

        ptrdiff_t off12_d[12];
        for (int k = 0; k < 12; ++k) off12_d[k] = static_cast<ptrdiff_t>(kOff12[k][0]) * ws + kOff12[k][1];
        const ptrdiff_t off4_d[4] = {-ws, ws, -1, 1};

        for (size_t y = 0u; y < h; ++y) {
            const size_t by = std::min(y >> 3u, bh - 1u);
            const bool y_border = ((y & 7u) == 0u || (y & 7u) == 7u);
            const bool y_interior = (y >= margin && y + margin < h);
            const float* isig_row = inv_sigma.data() + by * bw;
            const size_t row_off = y * w;

            for (size_t x = 0u; x < w; ++x) {
                const size_t bx = std::min(x >> 3u, bw - 1u);
                const float isig = isig_row[bx];
                const size_t idx_u = row_off + x;
                if (isig < kMinSigma) {
                    o0[idx_u] = p0[idx_u];
                    o1[idx_u] = p1[idx_u];
                    o2[idx_u] = p2[idx_u];
                    continue;
                }
                const bool x_border = ((x & 7u) == 0u || (x & 7u) == 7u);
                const float eff = isig * ((x_border || y_border) ? bsm : sm);

                float acc0 = p0[idx_u], acc1 = p1[idx_u], acc2 = p2[idx_u];
                float wsum = 1.0f;

                if (y_interior && x >= margin && x + margin < w) {
                    // Direct pointer interior fast path (zero mirror_coord calls, center taps hoisted)
                    const ptrdiff_t idx = static_cast<ptrdiff_t>(idx_u);
                    if (pass_idx == 0) {
                        const float c0c = p0[idx], c0u = p0[idx - ws], c0l = p0[idx - 1], c0d = p0[idx + ws], c0r = p0[idx + 1];
                        const float c1c = p1[idx], c1u = p1[idx - ws], c1l = p1[idx - 1], c1d = p1[idx + ws], c1r = p1[idx + 1];
                        const float c2c = p2[idx], c2u = p2[idx - ws], c2l = p2[idx - 1], c2d = p2[idx + ws], c2r = p2[idx + 1];
                        for (int k = 0; k < 12; ++k) {
                            const ptrdiff_t ni = idx + off12_d[k];
                            const float s0 = std::fabs(c0c - p0[ni]) + std::fabs(c0u - p0[ni - ws]) +
                                             std::fabs(c0l - p0[ni - 1]) + std::fabs(c0d - p0[ni + ws]) +
                                             std::fabs(c0r - p0[ni + 1]);
                            const float s1 = std::fabs(c1c - p1[ni]) + std::fabs(c1u - p1[ni - ws]) +
                                             std::fabs(c1l - p1[ni - 1]) + std::fabs(c1d - p1[ni + ws]) +
                                             std::fabs(c1r - p1[ni + 1]);
                            const float s2 = std::fabs(c2c - p2[ni]) + std::fabs(c2u - p2[ni - ws]) +
                                             std::fabs(c2l - p2[ni - 1]) + std::fabs(c2d - p2[ni + ws]) +
                                             std::fabs(c2r - p2[ni + 1]);
                            const float wt = 1.0f + (s0 * sc0 + s1 * sc1 + s2 * sc2) * eff;
                            if (wt > 0.0f) {
                                wsum += wt;
                                acc0 += wt * p0[ni];
                                acc1 += wt * p1[ni];
                                acc2 += wt * p2[ni];
                            }
                        }
                    } else if (pass_idx == 1) {
                        const float c0c = p0[idx], c0u = p0[idx - ws], c0l = p0[idx - 1], c0d = p0[idx + ws], c0r = p0[idx + 1];
                        const float c1c = p1[idx], c1u = p1[idx - ws], c1l = p1[idx - 1], c1d = p1[idx + ws], c1r = p1[idx + 1];
                        const float c2c = p2[idx], c2u = p2[idx - ws], c2l = p2[idx - 1], c2d = p2[idx + ws], c2r = p2[idx + 1];
                        for (int k = 0; k < 4; ++k) {
                            const ptrdiff_t ni = idx + off4_d[k];
                            const float s0 = std::fabs(c0c - p0[ni]) + std::fabs(c0u - p0[ni - ws]) +
                                             std::fabs(c0l - p0[ni - 1]) + std::fabs(c0d - p0[ni + ws]) +
                                             std::fabs(c0r - p0[ni + 1]);
                            const float s1 = std::fabs(c1c - p1[ni]) + std::fabs(c1u - p1[ni - ws]) +
                                             std::fabs(c1l - p1[ni - 1]) + std::fabs(c1d - p1[ni + ws]) +
                                             std::fabs(c1r - p1[ni + 1]);
                            const float s2 = std::fabs(c2c - p2[ni]) + std::fabs(c2u - p2[ni - ws]) +
                                             std::fabs(c2l - p2[ni - 1]) + std::fabs(c2d - p2[ni + ws]) +
                                             std::fabs(c2r - p2[ni + 1]);
                            const float wt = 1.0f + (s0 * sc0 + s1 * sc1 + s2 * sc2) * eff;
                            if (wt > 0.0f) {
                                wsum += wt;
                                acc0 += wt * p0[ni];
                                acc1 += wt * p1[ni];
                                acc2 += wt * p2[ni];
                            }
                        }
                    } else {
                        const float c0 = p0[idx], c1 = p1[idx], c2 = p2[idx];
                        for (int k = 0; k < 4; ++k) {
                            const ptrdiff_t ni = idx + off4_d[k];
                            const float sad = std::fabs(c0 - p0[ni]) * sc0 +
                                              std::fabs(c1 - p1[ni]) * sc1 +
                                              std::fabs(c2 - p2[ni]) * sc2;
                            const float wt = 1.0f + sad * eff;
                            if (wt > 0.0f) {
                                wsum += wt;
                                acc0 += wt * p0[ni];
                                acc1 += wt * p1[ni];
                                acc2 += wt * p2[ni];
                            }
                        }
                    }
                } else {
                    // Mirrored boundary fallback
                    const int64_t xi = static_cast<int64_t>(x);
                    const int64_t yi = static_cast<int64_t>(y);
                    if (pass_idx == 0) {
                        for (int k = 0; k < 12; ++k) {
                            int dy = kOff12[k][0], dx = kOff12[k][1];
                            float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f;
                            for (int p = 0; p < 5; ++p) {
                                int64_t cx = xi + kPlus5[p][1], cy = yi + kPlus5[p][0];
                                s0 += std::fabs(sample(p0, cx, cy) - sample(p0, cx + dx, cy + dy));
                                s1 += std::fabs(sample(p1, cx, cy) - sample(p1, cx + dx, cy + dy));
                                s2 += std::fabs(sample(p2, cx, cy) - sample(p2, cx + dx, cy + dy));
                            }
                            float wt = 1.0f + (s0 * sc0 + s1 * sc1 + s2 * sc2) * eff;
                            if (wt > 0.0f) {
                                wsum += wt;
                                acc0 += wt * sample(p0, xi + dx, yi + dy);
                                acc1 += wt * sample(p1, xi + dx, yi + dy);
                                acc2 += wt * sample(p2, xi + dx, yi + dy);
                            }
                        }
                    } else if (pass_idx == 1) {
                        for (int k = 0; k < 4; ++k) {
                            int dy = kOff4[k][0], dx = kOff4[k][1];
                            float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f;
                            for (int p = 0; p < 5; ++p) {
                                int64_t cx = xi + kPlus5[p][1], cy = yi + kPlus5[p][0];
                                s0 += std::fabs(sample(p0, cx, cy) - sample(p0, cx + dx, cy + dy));
                                s1 += std::fabs(sample(p1, cx, cy) - sample(p1, cx + dx, cy + dy));
                                s2 += std::fabs(sample(p2, cx, cy) - sample(p2, cx + dx, cy + dy));
                            }
                            float wt = 1.0f + (s0 * sc0 + s1 * sc1 + s2 * sc2) * eff;
                            if (wt > 0.0f) {
                                wsum += wt;
                                acc0 += wt * sample(p0, xi + dx, yi + dy);
                                acc1 += wt * sample(p1, xi + dx, yi + dy);
                                acc2 += wt * sample(p2, xi + dx, yi + dy);
                            }
                        }
                    } else {
                        for (int k = 0; k < 4; ++k) {
                            int dy = kOff4[k][0], dx = kOff4[k][1];
                            float n0 = sample(p0, xi + dx, yi + dy);
                            float n1 = sample(p1, xi + dx, yi + dy);
                            float n2 = sample(p2, xi + dx, yi + dy);
                            float sad = std::fabs(p0[idx_u] - n0) * sc0 +
                                        std::fabs(p1[idx_u] - n1) * sc1 +
                                        std::fabs(p2[idx_u] - n2) * sc2;
                            float wt = 1.0f + sad * eff;
                            if (wt > 0.0f) {
                                wsum += wt;
                                acc0 += wt * n0;
                                acc1 += wt * n1;
                                acc2 += wt * n2;
                            }
                        }
                    }
                }
                const float inv_w = 1.0f / wsum;
                o0[idx_u] = acc0 * inv_w;
                o1[idx_u] = acc1 * inv_w;
                o2[idx_u] = acc2 * inv_w;
            }
        }
        for (int c = 0; c < 3; ++c) planes[c].swap(out[c]);
    };

    if (lf.epf_iters >= 3u) run_pass(0);
    if (lf.epf_iters >= 1u) run_pass(1);
    if (lf.epf_iters >= 2u) run_pass(2);
}

inline void upsample_2x_jxl(const std::vector<float>& src, size_t sw, size_t sh,
                            std::vector<float>& dst, size_t dw, size_t dh,
                            const float custom_w[15], bool has_custom) {
    static constexpr float kDefW2[15] = {
        -0.01716200f, -0.03452303f, -0.04022174f, -0.02921014f, -0.00624645f,
        0.14111091f,   0.28896755f,  0.00278718f, -0.01610267f,  0.56661550f,
        0.03777607f,  -0.01986694f, -0.03144731f, -0.01185068f, -0.00213539f
    };
    const float* w = has_custom ? custom_w : kDefW2;
    static constexpr uint8_t kIdx[5][5] = {
        {0, 1, 2, 3, 4},
        {1, 5, 6, 7, 8},
        {2, 6, 9, 10, 11},
        {3, 7, 10, 12, 13},
        {4, 8, 11, 13, 14}
    };
    dst.resize(dw * dh);
    for (size_t y = 0u; y < dh; ++y) {
        size_t sy = y >> 1u;
        size_t fy = y & 1u;
        for (size_t x = 0u; x < dw; ++x) {
            size_t sx = x >> 1u;
            size_t fx = x & 1u;
            float acc = 0.0f;
            float lo = 1e30f, hi = -1e30f;
            for (int dy = -2; dy <= 2; ++dy) {
                size_t my = static_cast<size_t>(mirror_coord(static_cast<int64_t>(sy) + dy, static_cast<int64_t>(sh)));
                size_t ky = fy ? static_cast<size_t>(2 - dy) : static_cast<size_t>(dy + 2);
                for (int dx = -2; dx <= 2; ++dx) {
                    size_t mx = static_cast<size_t>(mirror_coord(static_cast<int64_t>(sx) + dx, static_cast<int64_t>(sw)));
                    size_t kx = fx ? static_cast<size_t>(2 - dx) : static_cast<size_t>(dx + 2);
                    float v = src[my * sw + mx];
                    if (v < lo) lo = v;
                    if (v > hi) hi = v;
                    acc += v * w[kIdx[ky][kx]];
                }
            }
            dst[y * dw + x] = std::clamp(acc, lo, hi);
        }
    }
}

inline bool upsample_plane(const std::vector<float>& src, size_t sw, size_t sh,
                           std::vector<float>& dst, size_t dw, size_t dh,
                           const CodestreamHeader* meta = nullptr) {
    if (dw == 0u || dh == 0u) { dst.clear(); return true; }
    if (sw == 0u || sh == 0u) return false;
    if (dw > SIZE_MAX / dh || static_cast<uint64_t>(dw) * static_cast<uint64_t>(dh) > 67108864ULL) {
        return false;
    }
    if (sw > SIZE_MAX / sh || src.size() < sw * sh) return false;
    if (sw == dw && sh == dh) { dst = src; return true; }
    if (meta && div_ceil(dw, 2u) == sw && div_ceil(dh, 2u) == sh) {
        upsample_2x_jxl(src, sw, sh, dst, dw, dh, meta->up2_weight, (meta->cw_mask & 1u) != 0u);
        return true;
    }
    dst.resize(dw * dh);
    float sx_ratio = static_cast<float>(sw) / static_cast<float>(dw);
    float sy_ratio = static_cast<float>(sh) / static_cast<float>(dh);
    for (size_t y = 0u; y < dh; ++y) {
        float fy = (static_cast<float>(y) + 0.5f) * sy_ratio - 0.5f;
        int64_t y0 = static_cast<int64_t>(std::floor(fy));
        float wy = fy - static_cast<float>(y0);
        size_t ry0 = static_cast<size_t>(std::clamp<int64_t>(y0, 0, static_cast<int64_t>(sh) - 1));
        size_t ry1 = static_cast<size_t>(std::clamp<int64_t>(y0 + 1, 0, static_cast<int64_t>(sh) - 1));
        for (size_t x = 0u; x < dw; ++x) {
            float fx = (static_cast<float>(x) + 0.5f) * sx_ratio - 0.5f;
            int64_t x0 = static_cast<int64_t>(std::floor(fx));
            float wx = fx - static_cast<float>(x0);
            size_t rx0 = static_cast<size_t>(std::clamp<int64_t>(x0, 0, static_cast<int64_t>(sw) - 1));
            size_t rx1 = static_cast<size_t>(std::clamp<int64_t>(x0 + 1, 0, static_cast<int64_t>(sw) - 1));
            float v00 = src[ry0 * sw + rx0], v10 = src[ry0 * sw + rx1];
            float v01 = src[ry1 * sw + rx0], v11 = src[ry1 * sw + rx1];
            dst[y * dw + x] = (v00 * (1.0f - wx) + v10 * wx) * (1.0f - wy) +
                              (v01 * (1.0f - wx) + v11 * wx) * wy;
        }
    }
    return true;
}

inline float linear_to_srgb(float v) {
    if (v <= 0.0f) return 0.0f;
    if (v >= 1.0f) return 1.0f;
    if (v <= 0.0031308f) return 12.92f * v;
    // 257-entry sqrt-indexed sRGB transfer LUT with linear interpolation:
    // max error 1.16e-5 (123.8 dB PSNR), eliminating std::pow() per channel per pixel.
    static constexpr float kLinearToSrgbSqrtLut[257] = {
        0.0f, 0.000197143555f, 0.000788574219f, 0.00177429199f, 0.00315429687f, 0.00492858887f,
        0.00709716797f, 0.00966003418f, 0.0126171875f, 0.0159686279f, 0.0197143555f, 0.0238543701f,
        0.0283886719f, 0.0333172607f, 0.0386401367f, 0.0441886253f, 0.0496692569f, 0.0550930549f,
        0.0604639054f, 0.0657852278f, 0.0710600529f, 0.076291084f, 0.0814807465f, 0.0866312273f,
        0.091744508f, 0.0968223918f, 0.101866526f, 0.106878421f, 0.111859465f, 0.116810942f,
        0.121734038f, 0.126629854f, 0.131499414f, 0.136343672f, 0.141163523f, 0.145959801f,
        0.150733291f, 0.155484729f, 0.160214809f, 0.164924187f, 0.169613479f, 0.174283271f,
        0.178934117f, 0.183566542f, 0.188181044f, 0.192778099f, 0.197358158f, 0.201921651f,
        0.206468988f, 0.211000563f, 0.215516749f, 0.220017904f, 0.224504374f, 0.228976485f,
        0.233434555f, 0.237878885f, 0.242309768f, 0.246727482f, 0.251132297f, 0.255524472f,
        0.259904256f, 0.264271891f, 0.268627608f, 0.272971631f, 0.277304177f, 0.281625454f,
        0.285935665f, 0.290235005f, 0.294523662f, 0.298801821f, 0.303069658f, 0.307327346f,
        0.31157505f, 0.315812932f, 0.32004115f, 0.324259855f, 0.328469195f, 0.332669314f,
        0.336860352f, 0.341042443f, 0.345215721f, 0.349380313f, 0.353536345f, 0.357683937f,
        0.36182321f, 0.365954277f, 0.370077252f, 0.374192245f, 0.378299361f, 0.382398706f,
        0.386490382f, 0.390574487f, 0.394651118f, 0.398720371f, 0.402782338f, 0.406837109f,
        0.410884773f, 0.414925415f, 0.418959121f, 0.422985972f, 0.427006049f, 0.431019432f,
        0.435026197f, 0.439026421f, 0.443020177f, 0.447007537f, 0.450988574f, 0.454963355f,
        0.458931951f, 0.462894426f, 0.466850847f, 0.470801278f, 0.474745782f, 0.47868442f,
        0.482617254f, 0.486544341f, 0.490465742f, 0.494381512f, 0.498291708f, 0.502196384f,
        0.506095596f, 0.509989396f, 0.513877837f, 0.517760968f, 0.521638842f, 0.525511507f,
        0.529379012f, 0.533241404f, 0.53709873f, 0.540951038f, 0.544798371f, 0.548640775f,
        0.552478294f, 0.55631097f, 0.560138846f, 0.563961965f, 0.567780366f, 0.57159409f,
        0.575403178f, 0.579207668f, 0.583007599f, 0.586803009f, 0.590593936f, 0.594380415f,
        0.598162484f, 0.601940178f, 0.605713532f, 0.609482581f, 0.61324736f, 0.6170079f,
        0.620764237f, 0.624516403f, 0.628264429f, 0.632008348f, 0.635748191f, 0.639483988f,
        0.64321577f, 0.646943568f, 0.65066741f, 0.654387327f, 0.658103346f, 0.661815496f,
        0.665523805f, 0.669228301f, 0.672929012f, 0.676625963f, 0.680319182f, 0.684008694f,
        0.687694527f, 0.691376704f, 0.695055252f, 0.698730195f, 0.702401558f, 0.706069366f,
        0.709733641f, 0.713394408f, 0.717051691f, 0.720705511f, 0.724355893f, 0.728002859f,
        0.73164643f, 0.735286629f, 0.738923478f, 0.742556998f, 0.74618721f, 0.749814135f,
        0.753437795f, 0.757058208f, 0.760675397f, 0.76428938f, 0.767900177f, 0.771507809f,
        0.775112294f, 0.778713651f, 0.7823119f, 0.785907059f, 0.789499146f, 0.79308818f,
        0.796674179f, 0.80025716f, 0.803837142f, 0.807414142f, 0.810988178f, 0.814559265f,
        0.818127422f, 0.821692665f, 0.82525501f, 0.828814474f, 0.832371074f, 0.835924825f,
        0.839475743f, 0.843023844f, 0.846569143f, 0.850111657f, 0.853651399f, 0.857188386f,
        0.860722632f, 0.864254152f, 0.867782961f, 0.871309072f, 0.874832502f, 0.878353263f,
        0.88187137f, 0.885386836f, 0.888899676f, 0.892409904f, 0.895917532f, 0.899422574f,
        0.902925044f, 0.906424955f, 0.909922319f, 0.91341715f, 0.91690946f, 0.920399262f,
        0.923886569f, 0.927371393f, 0.930853746f, 0.934333641f, 0.937811089f, 0.941286103f,
        0.944758695f, 0.948228876f, 0.951696658f, 0.955162052f, 0.958625071f, 0.962085725f,
        0.965544025f, 0.968999983f, 0.97245361f, 0.975904917f, 0.979353915f, 0.982800614f,
        0.986245025f, 0.989687158f, 0.993127025f, 0.996564636f, 1.0f
    };
    const float u = std::sqrt(v) * 256.0f;
    const int idx = static_cast<int>(u);
    if (idx >= 256) return 1.0f;
    const float frac = u - static_cast<float>(idx);
    return kLinearToSrgbSqrtLut[idx] + (kLinearToSrgbSqrtLut[idx + 1] - kLinearToSrgbSqrtLut[idx]) * frac;
}

inline float apply_transfer_fn(float v, const ColorMeta& cm) {
    if (cm.want_icc) return linear_to_srgb(v);
    if (cm.have_gamma && cm.gamma > 0u) {
        if (v <= 0.0f) return 0.0f;
        float g = static_cast<float>(cm.gamma) * 1e-7f;
        return std::pow(std::min(v, 1.0f), g);
    }
    switch (cm.tf) {
    case 8u:  return std::clamp(v, 0.0f, 1.0f); // Linear
    case 1u:  // BT.709
        if (v <= 0.0f) return 0.0f;
        if (v >= 1.0f) return 1.0f;
        return (v < 0.018f) ? (4.5f * v) : (1.099f * std::pow(v, 0.45f) - 0.099f);
    case 17u: // DCI
        return (v <= 0.0f) ? 0.0f : std::pow(std::min(v, 1.0f), 1.0f / 2.6f);
    default:  return linear_to_srgb(v); // sRGB (13) and fallback
    }
}

inline void xyb_to_srgb_planes(std::vector<float> p[3], size_t n, const CodestreamHeader& meta) {
    float scale = 255.0f / meta.intensity_target;
    float m[3][3];
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            m[r][c] = meta.opsin.inv_matrix[r][c] * scale;
    const float br = meta.opsin.opsin_biases[0];
    const float bg = meta.opsin.opsin_biases[1];
    const float bb = meta.opsin.opsin_biases[2];
    const float cr = meta.opsin.opsin_biases_cbrt[0];
    const float cg = meta.opsin.opsin_biases_cbrt[1];
    const float cb = meta.opsin.opsin_biases_cbrt[2];

    float* px = p[0].data();
    float* py = p[1].data();
    float* pb = p[2].data();
    const bool is_srgb = meta.color.want_icc ||
                         (!meta.color.have_gamma && meta.color.tf != 8u && meta.color.tf != 1u && meta.color.tf != 17u);
    if (is_srgb) {
        for (size_t i = 0u; i < n; ++i) {
            float x = px[i], y = py[i], b = pb[i];
            float gr = (y + x) - cr;
            float gg = (y - x) - cg;
            float gb = b - cb;
            float mr = gr * gr * gr + br;
            float mg = gg * gg * gg + bg;
            float mb = gb * gb * gb + bb;
            float lr = m[0][0] * mr + m[0][1] * mg + m[0][2] * mb;
            float lg = m[1][0] * mr + m[1][1] * mg + m[1][2] * mb;
            float lb = m[2][0] * mr + m[2][1] * mg + m[2][2] * mb;
            px[i] = linear_to_srgb(lr);
            py[i] = linear_to_srgb(lg);
            pb[i] = linear_to_srgb(lb);
        }
    } else {
        for (size_t i = 0u; i < n; ++i) {
            float x = px[i], y = py[i], b = pb[i];
            float gr = (y + x) - cr;
            float gg = (y - x) - cg;
            float gb = b - cb;
            float mr = gr * gr * gr + br;
            float mg = gg * gg * gg + bg;
            float mb = gb * gb * gb + bb;
            float lr = m[0][0] * mr + m[0][1] * mg + m[0][2] * mb;
            float lg = m[1][0] * mr + m[1][1] * mg + m[1][2] * mb;
            float lb = m[2][0] * mr + m[2][1] * mg + m[2][2] * mb;
            px[i] = apply_transfer_fn(lr, meta.color);
            py[i] = apply_transfer_fn(lg, meta.color);
            pb[i] = apply_transfer_fn(lb, meta.color);
        }
    }
}

inline void ycbcr_to_rgb_planes(std::vector<float> p[3], size_t n) {
    float* pcb = p[0].data();
    float* py  = p[1].data();
    float* pcr = p[2].data();
    for (size_t i = 0u; i < n; ++i) {
        float cb = pcb[i], y = py[i] + 0.5f, cr = pcr[i];
        float r = y + 1.402f * cr;
        float g = y - 0.34413628620102215f * cb - 0.71413628620102215f * cr;
        float b = y + 1.772f * cb;
        pcb[i] = r; py[i] = g; pcr[i] = b;
    }
}

inline float custom_int_to_float(int32_t raw, uint32_t bits, uint32_t exp_bits) {
    if (bits < 4u || bits > 32u || exp_bits < 2u || exp_bits > 8u ||
        bits <= exp_bits + 1u || (bits - exp_bits - 1u) > 23u) {
        return 0.0f;
    }
    uint32_t f = 0u;
    std::memcpy(&f, &raw, 4u);
    if (bits == 32u && exp_bits == 8u) {
        float out = 0.0f;
        std::memcpy(&out, &f, 4u);
        return out;
    }
    uint32_t sign_shift = bits - 1u;
    uint32_t mant_bits = bits - exp_bits - 1u;
    uint32_t sign = f >> sign_shift;
    f &= (1u << sign_shift) - 1u;
    if (f == 0u) return sign ? -0.0f : 0.0f;
    int exp = static_cast<int>(f >> mant_bits);
    uint32_t mant = f & ((1u << mant_bits) - 1u);
    int bias = (1 << (exp_bits - 1u)) - 1;
    if (exp == (1 << exp_bits) - 1) return 0.0f;
    float v = 0.0f;
    if (exp == 0) {
        v = std::ldexp(static_cast<float>(mant), 1 - bias - static_cast<int>(mant_bits));
    } else {
        v = std::ldexp(static_cast<float>((1u << mant_bits) | mant), exp - bias - static_cast<int>(mant_bits));
    }
    return sign ? -v : v;
}

// Reference/canvas plane storage (3 RGB + N extra channels)
struct CanvasBuffer {
    size_t w = 0u, h = 0u;
    std::vector<float> color[3];
    std::vector<std::vector<float>> extra;
    bool is_xyb = false;

    void allocate(size_t nw, size_t nh, size_t nec) {
        w = nw; h = nh;
        for (int c = 0; c < 3; ++c) color[c].assign(w * h, 0.0f);
        extra.resize(nec);
        for (size_t e = 0u; e < nec; ++e) extra[e].assign(w * h, 0.0f);
    }

    bool empty() const { return w == 0u || h == 0u; }
};

inline void apply_patches_to_frame(const std::vector<PatchEntry>& patches,
                                   const CanvasBuffer refs[4],
                                   std::vector<float> color[3],
                                   std::vector<std::vector<float>>& extra,
                                   size_t fw, size_t fh,
                                   const CodestreamHeader& meta) {
    for (const auto& pe : patches) {
        const CanvasBuffer& rf = refs[pe.ref];
        if (rf.empty()) continue;
        for (size_t py = 0u; py < pe.rh; ++py) {
            size_t sy = pe.ry + py, dy = pe.dy + py;
            if (sy >= rf.h || dy >= fh) continue;
            for (size_t px = 0u; px < pe.rw; ++px) {
                size_t sx = pe.rx + px, dx = pe.dx + px;
                if (sx >= rf.w || dx >= fw) continue;
                size_t si = sy * rf.w + sx;
                size_t di = dy * fw + dx;
                auto blend_val = [](float bg, float fg, uint32_t mode, float a_fg, bool clamp) -> float {
                    if (clamp) a_fg = std::clamp(a_fg, 0.0f, 1.0f);
                    switch (mode) {
                    case 0u: return bg;
                    case 1u: return fg;
                    case 2u: return bg + fg;
                    case 3u: return bg * (clamp ? std::clamp(fg, 0.0f, 1.0f) : fg);
                    case 4u: return fg + bg * (1.0f - a_fg);
                    case 5u: return bg + fg * (1.0f - a_fg);
                    case 6u: return bg + fg * a_fg;
                    case 7u: return fg + bg * a_fg;
                    default: return bg;
                    }
                };
                const auto& cb = pe.blends[0];
                float a_fg = 1.0f, a_bg = 1.0f;
                if (cb.mode >= 4u && cb.alpha_ch < extra.size()) {
                    a_fg = rf.extra[cb.alpha_ch][si];
                    a_bg = extra[cb.alpha_ch][di];
                }
                for (int c = 0; c < 3; ++c) {
                    float a = (cb.mode == 5u || cb.mode == 7u) ? a_bg : a_fg;
                    bool assoc = (cb.alpha_ch < meta.extra_channels.size()) && meta.extra_channels[cb.alpha_ch].alpha_associated;
                    float fg = rf.color[c][si];
                    if ((cb.mode == 4u || cb.mode == 5u) && !assoc) fg *= a;
                    color[c][di] = blend_val(color[c][di], fg, cb.mode, a, cb.clamp);
                }
                for (size_t e = 0u; e < extra.size() && e + 1u < pe.blends.size(); ++e) {
                    const auto& eb = pe.blends[e + 1u];
                    float a = 1.0f;
                    if (eb.mode >= 4u && eb.alpha_ch < extra.size()) {
                        a = (eb.mode == 5u || eb.mode == 7u) ? extra[eb.alpha_ch][di] : rf.extra[eb.alpha_ch][si];
                    }
                    extra[e][di] = blend_val(extra[e][di], rf.extra[e][si], eb.mode, a, eb.clamp);
                }
            }
        }
    }
}

inline void blend_frame_onto_canvas(const FrameHeader& fh, const CodestreamHeader& meta,
                                    const CanvasBuffer& src, const CanvasBuffer refs[4],
                                    CanvasBuffer& dst) {
    const size_t cw = meta.width, ch = meta.height;
    const size_t nec = meta.extra_channels.size();
    bool full_replace = (!fh.have_crop || (fh.x0 <= 0 && fh.y0 <= 0 &&
                         fh.x0 + static_cast<int32_t>(fh.width) >= static_cast<int32_t>(cw) &&
                         fh.y0 + static_cast<int32_t>(fh.height) >= static_cast<int32_t>(ch))) &&
                        fh.blending.mode == BlendMode::Replace;
    for (size_t e = 0u; e < nec; ++e) {
        if (fh.ec_blending[e].mode != BlendMode::Replace) full_replace = false;
    }

    dst.allocate(cw, ch, nec);
    if (!full_replace) {
        const CanvasBuffer& bg = refs[fh.blending.source];
        if (!bg.empty() && bg.w == cw && bg.h == ch) {
            for (int c = 0; c < 3; ++c) dst.color[c] = bg.color[c];
        }
        for (size_t e = 0u; e < nec; ++e) {
            const CanvasBuffer& ebg = refs[fh.ec_blending[e].source];
            if (!ebg.empty() && ebg.w == cw && ebg.h == ch) dst.extra[e] = ebg.extra[e];
        }
    }

    int64_t x0 = fh.x0, y0 = fh.y0;
    int64_t x_start = std::max<int64_t>(0, x0);
    int64_t y_start = std::max<int64_t>(0, y0);
    int64_t x_end = std::min<int64_t>(static_cast<int64_t>(cw), x0 + static_cast<int64_t>(src.w));
    int64_t y_end = std::min<int64_t>(static_cast<int64_t>(ch), y0 + static_cast<int64_t>(src.h));

    for (int64_t y = y_start; y < y_end; ++y) {
        size_t sy = static_cast<size_t>(y - y0);
        size_t dy = static_cast<size_t>(y);
        for (int64_t x = x_start; x < x_end; ++x) {
            size_t sx = static_cast<size_t>(x - x0);
            size_t dx = static_cast<size_t>(x);
            size_t si = sy * src.w + sx;
            size_t di = dy * cw + dx;

            // Color blending
            BlendMode cm = fh.blending.mode;
            if (cm == BlendMode::Replace) {
                for (int c = 0; c < 3; ++c) dst.color[c][di] = src.color[c][si];
            } else if (cm == BlendMode::Add) {
                for (int c = 0; c < 3; ++c) dst.color[c][di] += src.color[c][si];
            } else if (cm == BlendMode::Mul) {
                for (int c = 0; c < 3; ++c) {
                    float f = fh.blending.clamp ? std::clamp(src.color[c][si], 0.0f, 1.0f) : src.color[c][si];
                    dst.color[c][di] *= f;
                }
            } else if (cm == BlendMode::Blend || cm == BlendMode::AlphaWeightedAdd) {
                uint32_t ach = fh.blending.alpha_channel;
                float af = (ach < nec) ? src.extra[ach][si] : 1.0f;
                float ab = (ach < nec) ? dst.extra[ach][di] : 1.0f;
                if (fh.blending.clamp) af = std::clamp(af, 0.0f, 1.0f);
                bool assoc = (ach < nec) && meta.extra_channels[ach].alpha_associated;
                if (cm == BlendMode::AlphaWeightedAdd) {
                    for (int c = 0; c < 3; ++c) dst.color[c][di] += src.color[c][si] * af;
                } else {
                    float new_a = af + ab * (1.0f - af);
                    for (int c = 0; c < 3; ++c) {
                        if (assoc) {
                            dst.color[c][di] = src.color[c][si] + dst.color[c][di] * (1.0f - af);
                        } else if (new_a > 1e-8f) {
                            dst.color[c][di] = (src.color[c][si] * af + dst.color[c][di] * ab * (1.0f - af)) / new_a;
                        } else {
                            dst.color[c][di] = 0.0f;
                        }
                    }
                }
            }

            // Extra channel blending
            for (size_t e = 0u; e < nec; ++e) {
                BlendMode em = fh.ec_blending[e].mode;
                if (em == BlendMode::Replace) {
                    dst.extra[e][di] = src.extra[e][si];
                } else if (em == BlendMode::Add) {
                    dst.extra[e][di] += src.extra[e][si];
                } else if (em == BlendMode::Mul) {
                    float f = fh.ec_blending[e].clamp ? std::clamp(src.extra[e][si], 0.0f, 1.0f) : src.extra[e][si];
                    dst.extra[e][di] *= f;
                } else if (em == BlendMode::Blend || em == BlendMode::AlphaWeightedAdd) {
                    uint32_t ach = fh.ec_blending[e].alpha_channel;
                    float af = (ach < nec) ? src.extra[ach][si] : 1.0f;
                    if (fh.ec_blending[e].clamp) af = std::clamp(af, 0.0f, 1.0f);
                    if (em == BlendMode::AlphaWeightedAdd) {
                        dst.extra[e][di] += src.extra[e][si] * af;
                    } else if (e == ach) {
                        dst.extra[e][di] = af + dst.extra[e][di] * (1.0f - af);
                    } else {
                        dst.extra[e][di] = src.extra[e][si] * af + dst.extra[e][di] * (1.0f - af);
                    }
                }
            }
        }
    }
}

inline void canvas_to_rgba8(const CanvasBuffer& cb, const CodestreamHeader& meta, ImageRgba& out) {
    size_t w = cb.w, h = cb.h;
    int alpha_idx = meta.alpha_channel_index();
    bool assoc = (alpha_idx >= 0) && meta.extra_channels[static_cast<size_t>(alpha_idx)].alpha_associated;

    auto to_u8 = [](float v) -> uint8_t {
        float c = std::clamp(v, 0.0f, 1.0f);
        return static_cast<uint8_t>(c * 255.0f + 0.5f);
    };

    // Handle EXIF orientation 1..8
    bool swap_xy = (meta.orientation >= 5u && meta.orientation <= 8u);
    size_t ow = swap_xy ? h : w;
    size_t oh = swap_xy ? w : h;
    out.width = static_cast<int>(ow);
    out.height = static_cast<int>(oh);
    out.rgba.resize(ow * oh * 4u);

    for (size_t y = 0u; y < h; ++y) {
        for (size_t x = 0u; x < w; ++x) {
            size_t si = y * w + x;
            float r = cb.color[0][si];
            float g = cb.color[1][si];
            float b = cb.color[2][si];
            float a = (alpha_idx >= 0 && static_cast<size_t>(alpha_idx) < cb.extra.size())
                          ? cb.extra[static_cast<size_t>(alpha_idx)][si]
                          : 1.0f;
            if (assoc && a > 1e-6f) {
                r /= a; g /= a; b /= a;
            }
            size_t dx = x, dy = y;
            switch (meta.orientation) {
            case 2u: dx = w - 1u - x; break;
            case 3u: dx = w - 1u - x; dy = h - 1u - y; break;
            case 4u: dy = h - 1u - y; break;
            case 5u: dx = y; dy = x; break;
            case 6u: dx = h - 1u - y; dy = x; break;
            case 7u: dx = h - 1u - y; dy = w - 1u - x; break;
            case 8u: dx = y; dy = w - 1u - x; break;
            default: break;
            }
            size_t di = (dy * ow + dx) * 4u;
            out.rgba[di + 0u] = to_u8(r);
            out.rgba[di + 1u] = to_u8(g);
            out.rgba[di + 2u] = to_u8(b);
            out.rgba[di + 3u] = to_u8(a);
        }
    }
}

// ---------------------------------------------------------------------------
// Complete Frame Decoder (VarDCT + Modular + Alpha + Multi-frame)
// ---------------------------------------------------------------------------

inline bool decode_single_frame(const uint8_t* cs, size_t cs_len, size_t& byte_offset,
                                const CodestreamHeader& meta, bool is_preview,
                                CanvasBuffer refs[4], CanvasBuffer dc_frames[4],
                                CanvasBuffer& out_canvas, FrameHeader& fh) {
    if (byte_offset >= cs_len) return false;
    BitReader hdr_br(cs + byte_offset, cs_len - byte_offset);
    if (!fh.read(hdr_br, meta, is_preview)) return false;
    if (fh.width == 0u || fh.height == 0u || fh.width > 65536u || fh.height > 65536u ||
        static_cast<uint64_t>(fh.width) * static_cast<uint64_t>(fh.height) > 67108864ULL) {
        return false;
    }

    FrameDims fdim;
    fdim.init(fh);
    if (fdim.xsize_padded == 0u || fdim.ysize_padded == 0u ||
        fdim.xsize_padded > SIZE_MAX / fdim.ysize_padded ||
        static_cast<uint64_t>(fdim.xsize_padded) * static_cast<uint64_t>(fdim.ysize_padded) > 134217728ULL) {
        return false;
    }

    // Read TOC
    const size_t toc_entries = fdim.num_toc_entries(fh.passes.num_passes);
    if (toc_entries == 0u || toc_entries > 65536u) return false;
    std::vector<uint32_t> perm;
    if (hdr_br.read_bool()) {
        if (!decode_permutation(hdr_br, 0u, toc_entries, perm)) return false;
    }
    if (!hdr_br.zero_pad_to_byte()) return false;
    std::vector<uint32_t> sec_sizes(toc_entries);
    for (size_t i = 0u; i < toc_entries; ++i) {
        sec_sizes[i] = hdr_br.read_u32(0u, 10u, 1024u, 14u, 17408u, 22u, 4211712u, 30u);
    }
    if (!hdr_br.zero_pad_to_byte()) return false;

    size_t hdr_bytes = hdr_br.total_bits_consumed() / 8u;
    size_t data_pos = byte_offset + hdr_bytes;

    struct SectionSlice { const uint8_t* ptr = nullptr; size_t len = 0u; };
    std::vector<SectionSlice> sec_by_id(toc_entries);
    for (size_t i = 0u; i < toc_entries; ++i) {
        if (sec_sizes[i] > cs_len - data_pos) return false;
        size_t id = perm.empty() ? i : static_cast<size_t>(perm[i]);
        if (id >= toc_entries) return false;
        sec_by_id[id] = SectionSlice{ cs + data_pos, sec_sizes[i] };
        data_pos += sec_sizes[i];
    }
    byte_offset = data_pos;

    bool single_section = (fdim.num_groups == 1u && fh.passes.num_passes == 1u);
    std::vector<BitReader> sec_br(toc_entries);
    for (size_t i = 0u; i < toc_entries; ++i) {
        sec_br[i] = BitReader(sec_by_id[i].ptr, sec_by_id[i].len);
    }

    auto get_sec = [&](size_t id) -> BitReader& {
        return sec_br[single_section ? 0u : id];
    };

    // 1. LfGlobal (section 0)
    BitReader& lfg_br = get_sec(0u);
    std::vector<PatchEntry> patches;
    if (fh.flags & FrameHeader::kFlagPatches) {
        if (!decode_patches(lfg_br, fdim.xsize_padded, fdim.ysize_padded,
                            meta.extra_channels.size(), patches)) return false;
    }
    if (fh.flags & FrameHeader::kFlagSplines) {
        if (!skip_splines(lfg_br)) return false;
    }
    if (fh.flags & FrameHeader::kFlagNoise) {
        for (int i = 0; i < 8; ++i) (void)lfg_br.read_bits(10u);
        if (!lfg_br.ok()) return false;
    }

    DequantMatrices dequant;
    if (!dequant.decode_dc(lfg_br)) return false;

    Quantizer quantizer;
    BlockCtxMap bctx_map;
    bctx_map.set_default();
    ColorCorrelation cmap;
    cmap.init(fh.color_transform == 0u);
    if (!fh.is_modular) {
        if (!quantizer.read(lfg_br, dequant)) return false;
        if (!bctx_map.read(lfg_br)) return false;
        if (!cmap.decode_dc(lfg_br)) return false;
    }

    // Global Modular header & tree
    const bool decode_mod_color = fh.is_modular;
    const bool is_gray_none = meta.is_gray() && fh.color_transform == 1u;
    size_t nb_mod_color = decode_mod_color ? (is_gray_none ? 1u : 3u) : 0u;
    size_t nb_ec = meta.extra_channels.size();

    MATree global_tree;
    EntropyCode global_code;
    bool has_global_tree = lfg_br.read_bool();
    if (has_global_tree) {
        size_t limit = std::min<size_t>(
            size_t{1} << 22,
            1024u + (fdim.xsize * fdim.ysize * (nb_mod_color + nb_ec)) / 16u);
        if (!decode_ma_tree(lfg_br, global_tree, limit)) return false;
        if (!global_code.read(lfg_br, (global_tree.size() + 1u) / 2u)) return false;
    }

    if (nb_ec > 64u || static_cast<uint64_t>(fdim.xsize) * static_cast<uint64_t>(fdim.ysize) * (nb_mod_color + nb_ec) > 256ULL * 1024u * 1024u)
        return false;
    ModImage mod_full;
    mod_full.init(fdim.xsize, fdim.ysize, static_cast<int>(meta.bits_per_sample), nb_mod_color + nb_ec);
    if (fh.color_transform == 2u && decode_mod_color) {
        for (size_t c = 0u; c < nb_mod_color; ++c) {
            size_t sw = div_ceil(fdim.xsize, size_t{1} << fh.hshift[c]);
            size_t sh = div_ceil(fdim.ysize, size_t{1} << fh.vshift[c]);
            mod_full.ch[c].resize(sw, sh, fh.hshift[c], fh.vshift[c]);
        }
    }
    for (size_t ec = 0u; ec < nb_ec; ++ec) {
        size_t ecups = fh.ec_upsampling[ec];
        size_t sw = div_ceil(fdim.xsize_upsampled, ecups);
        size_t sh = div_ceil(fdim.ysize_upsampled, ecups);
        int sh_diff = static_cast<int>(ceil_log2(static_cast<uint32_t>(ecups))) -
                      static_cast<int>(ceil_log2(static_cast<uint32_t>(fh.upsampling)));
        mod_full.ch[nb_mod_color + ec].resize(sw, sh, sh_diff, sh_diff);
    }

    WeightedHeader global_wp_hdr;
    if (!modular_decompress(lfg_br, mod_full, 0u, fdim.group_dim, false,
                            has_global_tree ? &global_tree : nullptr,
                            has_global_tree ? &global_code : nullptr,
                            &global_wp_hdr)) {
        return false;
    }

    // Helper for decoding Modular DC or AC groups into mod_full
    auto decode_mod_group = [&](BitReader& br, size_t rx0, size_t ry0, size_t rw, size_t rh,
                                int min_shift, int max_shift, size_t stream_id) -> bool {
        size_t c = mod_full.nb_meta_channels;
        for (; c < mod_full.ch.size(); ++c) {
            if (mod_full.ch[c].w > fdim.group_dim || mod_full.ch[c].h > fdim.group_dim) break;
        }
        size_t beginc = c;
        ModImage gi;
        gi.w = rw; gi.h = rh; gi.bitdepth = mod_full.bitdepth;
        struct ChanRect { size_t fc; size_t x0, y0, w, h; };
        std::vector<ChanRect> mapping;
        for (; c < mod_full.ch.size(); ++c) {
            const ModChannel& fc = mod_full.ch[c];
            int sh = std::min(fc.hshift, fc.vshift);
            if (sh > max_shift || sh < min_shift) continue;
            size_t cx0 = rx0 >> fc.hshift;
            size_t cy0 = ry0 >> fc.vshift;
            if (cx0 >= fc.w || cy0 >= fc.h) continue;
            size_t cw = std::min(rw >> fc.hshift, fc.w - cx0);
            size_t chh = std::min(rh >> fc.vshift, fc.h - cy0);
            if (cw == 0u || chh == 0u) continue;
            ModChannel gc;
            gc.resize(cw, chh, fc.hshift, fc.vshift);
            gi.ch.push_back(std::move(gc));
            mapping.push_back(ChanRect{c, cx0, cy0, cw, chh});
        }
        if (gi.ch.empty()) return true;
        if (!modular_decompress(br, gi, stream_id, 1u << 20, true,
                                has_global_tree ? &global_tree : nullptr,
                                has_global_tree ? &global_code : nullptr)) {
            return false;
        }
        for (size_t i = 0u; i < mapping.size(); ++i) {
            const auto& m = mapping[i];
            for (size_t y = 0u; y < m.h; ++y) {
                std::memcpy(mod_full.ch[m.fc].row(m.y0 + y) + m.x0,
                            gi.ch[i].row(y), m.w * sizeof(int32_t));
            }
        }
        (void)beginc;
        return true;
    };

    // 2. VarDCT DC + AC Metadata storage & LfGroup decoding
    const size_t bw = fdim.xsize_blocks;
    const size_t bh = fdim.ysize_blocks;
    std::vector<float> dc_plane[3];
    std::vector<uint8_t> quant_dc_map;
    std::vector<uint8_t> acs_map;     // (strat << 1) | is_first, 0xFF = invalid
    std::vector<int32_t> qf_map;
    std::vector<uint8_t> epf_sharp;
    std::vector<int8_t> ytox_map, ytob_map;
    size_t ctw = div_ceil(bw, 8u), cth = div_ceil(bh, 8u);
    uint32_t used_acs = 0u;

    if (!fh.is_modular) {
        for (int c = 0; c < 3; ++c) {
            dc_plane[c].assign((bw >> fh.hshift[c]) * (bh >> fh.vshift[c]), 0.0f);
        }
        quant_dc_map.assign(bw * bh, 0u);
        acs_map.assign(bw * bh, 0xFFu);
        qf_map.assign(bw * bh, 1);
        epf_sharp.assign(bw * bh, 4u);
        ytox_map.assign(ctw * cth, 0);
        ytob_map.assign(ctw * cth, 0);
        if (fh.flags & FrameHeader::kFlagUseDcFrame) {
            if (fh.dc_level >= 4u || dc_frames[fh.dc_level].empty()) return false;
            const CanvasBuffer& dcf = dc_frames[fh.dc_level];
            for (int c = 0; c < 3; ++c) {
                size_t cw = bw >> fh.hshift[c], chh = bh >> fh.vshift[c];
                for (size_t y = 0u; y < chh; ++y) {
                    size_t sy = std::min(y, dcf.h - 1u);
                    for (size_t x = 0u; x < cw; ++x) {
                        size_t sx = std::min(x, dcf.w - 1u);
                        dc_plane[c][y * cw + x] = dcf.color[c][sy * dcf.w + sx];
                    }
                }
            }
        }
    }

    for (size_t dcg = 0u; dcg < fdim.num_dc_groups; ++dcg) {
        BitReader& dcg_br = get_sec(1u + dcg);
        size_t dgx = dcg % fdim.xsize_dc_groups;
        size_t dgy = dcg / fdim.xsize_dc_groups;
        size_t bx0 = dgx * fdim.group_dim;
        size_t by0 = dgy * fdim.group_dim;
        size_t gbw = std::min(fdim.group_dim, bw - bx0);
        size_t gbh = std::min(fdim.group_dim, bh - by0);

        // 2a. VarDCT DC
        if (!fh.is_modular && !(fh.flags & FrameHeader::kFlagUseDcFrame)) {
            uint32_t extra_prec = static_cast<uint32_t>(dcg_br.read_bits(2u));
            float mul = 1.0f / static_cast<float>(1u << extra_prec);
            ModImage dc_img;
            dc_img.init(gbw, gbh, static_cast<int>(meta.bits_per_sample), 3u);
            for (int c = 0; c < 3; ++c) {
                size_t ci = (c < 2) ? static_cast<size_t>(c ^ 1) : 2u;
                dc_img.ch[ci].resize(gbw >> fh.hshift[c], gbh >> fh.vshift[c], 0, 0);
            }
            if (!modular_decompress(dcg_br, dc_img, 1u + dcg, 1u << 20, true,
                                    has_global_tree ? &global_tree : nullptr,
                                    has_global_tree ? &global_code : nullptr)) {
                return false;
            }
            // DequantDC
            if (fh.is_444()) {
                float fx = quantizer.mul_dc[0] * mul;
                float fy = quantizer.mul_dc[1] * mul;
                float fb = quantizer.mul_dc[2] * mul;
                for (size_t y = 0u; y < gbh; ++y) {
                    const int32_t* qy = dc_img.ch[0].row(y);
                    const int32_t* qx = dc_img.ch[1].row(y);
                    const int32_t* qb = dc_img.ch[2].row(y);
                    size_t row_off = (by0 + y) * bw + bx0;
                    for (size_t x = 0u; x < gbw; ++x) {
                        float vy = static_cast<float>(qy[x]) * fy;
                        float vx = static_cast<float>(qx[x]) * fx + vy * cmap.dc_factors[0];
                        float vb = static_cast<float>(qb[x]) * fb + vy * cmap.dc_factors[2];
                        dc_plane[0][row_off + x] = vx;
                        dc_plane[1][row_off + x] = vy;
                        dc_plane[2][row_off + x] = vb;
                    }
                }
            } else {
                for (int c : {1, 0, 2}) {
                    size_t ci = (c < 2) ? static_cast<size_t>(c ^ 1) : 2u;
                    size_t cw = bw >> fh.hshift[c];
                    size_t cx0 = bx0 >> fh.hshift[c], cy0 = by0 >> fh.vshift[c];
                    size_t gcw = gbw >> fh.hshift[c], gch = gbh >> fh.vshift[c];
                    float fc = quantizer.mul_dc[c] * mul;
                    for (size_t y = 0u; y < gch; ++y) {
                        const int32_t* q = dc_img.ch[ci].row(y);
                        for (size_t x = 0u; x < gcw; ++x) {
                            dc_plane[c][(cy0 + y) * cw + cx0 + x] = static_cast<float>(q[x]) * fc;
                        }
                    }
                }
            }
            if (bctx_map.num_dc_ctxs > 1u) {
                for (size_t y = 0u; y < gbh; ++y) {
                    const int32_t* qy = dc_img.ch[0].row(y >> fh.vshift[1]);
                    const int32_t* qx = dc_img.ch[1].row(y >> fh.vshift[0]);
                    const int32_t* qb = dc_img.ch[2].row(y >> fh.vshift[2]);
                    for (size_t x = 0u; x < gbw; ++x) {
                        size_t b0 = 0u, b1 = 0u, b2 = 0u;
                        for (int32_t t : bctx_map.dc_thresh[0]) if (qx[x >> fh.hshift[0]] > t) ++b0;
                        for (int32_t t : bctx_map.dc_thresh[1]) if (qy[x >> fh.hshift[1]] > t) ++b1;
                        for (int32_t t : bctx_map.dc_thresh[2]) if (qb[x >> fh.hshift[2]] > t) ++b2;
                        size_t bucket = (b0 * (bctx_map.dc_thresh[2].size() + 1u) + b2) *
                                        (bctx_map.dc_thresh[1].size() + 1u) + b1;
                        quant_dc_map[(by0 + y) * bw + bx0 + x] = static_cast<uint8_t>(bucket);
                    }
                }
            }
        }

        // 2b. Modular DC
        if (!decode_mod_group(dcg_br, dgx * fdim.dc_group_dim, dgy * fdim.dc_group_dim,
                              fdim.dc_group_dim, fdim.dc_group_dim, 3, 1000,
                              1u + fdim.num_dc_groups + dcg)) {
            return false;
        }

        // 2c. VarDCT AC Metadata
        if (!fh.is_modular) {
            uint32_t upper = static_cast<uint32_t>(gbw * gbh);
            size_t count = static_cast<size_t>(dcg_br.read_bits(ceil_log2(upper))) + 1u;
            ModImage acm;
            acm.init(gbw, gbh, static_cast<int>(meta.bits_per_sample), 4u);
            size_t crx0 = bx0 >> 3u, cry0 = by0 >> 3u;
            size_t crw = (gbw + 7u) >> 3u, crh = (gbh + 7u) >> 3u;
            acm.ch[0].resize(crw, crh, 3, 3);
            acm.ch[1].resize(crw, crh, 3, 3);
            acm.ch[2].resize(count, 2u, 0, 0);
            acm.ch[3].resize(gbw, gbh, 0, 0);
            size_t sid = 1u + 2u * fdim.num_dc_groups + dcg;
            if (!modular_decompress(dcg_br, acm, sid, 1u << 20, true,
                                    has_global_tree ? &global_tree : nullptr,
                                    has_global_tree ? &global_code : nullptr)) {
                return false;
            }
            for (size_t y = 0u; y < crh; ++y) {
                for (size_t x = 0u; x < crw; ++x) {
                    ytox_map[(cry0 + y) * ctw + crx0 + x] =
                        static_cast<int8_t>(std::clamp(acm.ch[0].row(y)[x], -128, 127));
                    ytob_map[(cry0 + y) * ctw + crx0 + x] =
                        static_cast<int8_t>(std::clamp(acm.ch[1].row(y)[x], -128, 127));
                }
            }
            size_t num = 0u;
            const int32_t* r_acs = acm.ch[2].row(0u);
            const int32_t* r_qf  = acm.ch[2].row(1u);
            for (size_t iy = 0u; iy < gbh; ++iy) {
                size_t y = by0 + iy;
                const int32_t* r_epf = acm.ch[3].row(iy);
                for (size_t ix = 0u; ix < gbw; ++ix) {
                    size_t x = bx0 + ix;
                    int sh = r_epf[ix];
                    if (sh < 0 || sh >= 8) return false;
                    epf_sharp[y * bw + x] = static_cast<uint8_t>(sh);
                    if (acs_map[y * bw + x] != 0xFFu) continue;
                    if (num >= count) return false;
                    int32_t st = r_acs[num];
                    if (st < 0 || st >= static_cast<int32_t>(kNumAcStrategies)) return false;
                    uint8_t ust = static_cast<uint8_t>(st);
                    used_acs |= (1u << ust);
                    size_t cx = kAcsCx[ust], cy = kAcsCy[ust];
                    if (x + cx > bw || y + cy > bh) return false;
                    if ((x % 32u) + cx > 32u || (y % 32u) + cy > 32u) return false;
                    for (int c = 0; c < 3; ++c) {
                        if ((x & ((size_t{1} << fh.hshift[c]) - 1u)) == 0u &&
                            (y & ((size_t{1} << fh.vshift[c]) - 1u)) == 0u) {
                            size_t sx = x >> fh.hshift[c];
                            size_t sy = y >> fh.vshift[c];
                            size_t sbw = bw >> fh.hshift[c];
                            size_t sbh = bh >> fh.vshift[c];
                            size_t sgrp_w = 32u >> fh.hshift[c];
                            size_t sgrp_h = 32u >> fh.vshift[c];
                            if (sx + cx > sbw || sy + cy > sbh) return false;
                            if ((sx % sgrp_w) + cx > sgrp_w || (sy % sgrp_h) + cy > sgrp_h) return false;
                        }
                    }
                    for (size_t dy = 0u; dy < cy; ++dy) {
                        for (size_t dx = 0u; dx < cx; ++dx) {
                            if (acs_map[(y + dy) * bw + x + dx] != 0xFFu) return false;
                            acs_map[(y + dy) * bw + x + dx] =
                                static_cast<uint8_t>((ust << 1u) | ((dx == 0u && dy == 0u) ? 1u : 0u));
                        }
                    }
                    qf_map[y * bw + x] = 1 + std::clamp(r_qf[num], 0, 255);
                    ++num;
                }
            }
        }
    }

    // 3. Finalize DC (Adaptive DC Smoothing)
    if (!fh.is_modular && !(fh.flags & FrameHeader::kFlagSkipAdaptiveDcSmoothing) &&
        !(fh.flags & FrameHeader::kFlagUseDcFrame)) {
        adaptive_dc_smoothing(dc_plane, bw, bh, quantizer.mul_dc, fh);
    }

    // 4. HfGlobal (section 1 + num_dc_groups)
    size_t ac_global_id = 1u + fdim.num_dc_groups;
    size_t num_histograms = 1u;
    std::vector<std::vector<uint32_t>> coeff_orders;
    std::vector<EntropyCode> ac_codes;
    if (!fh.is_modular) {
        BitReader& hfg_br = get_sec(ac_global_id);
        if (!dequant.decode_ac(hfg_br, fdim,
                               has_global_tree ? &global_tree : nullptr,
                               has_global_tree ? &global_code : nullptr)) {
            return false;
        }
        for (uint8_t st = 0u; st < kNumAcStrategies; ++st) {
            if (used_acs & (1u << st)) {
                if (!dequant.ensure_table(kStrategyToQuantTable[st])) return false;
            }
        }
        size_t nh_bits = ceil_log2(static_cast<uint32_t>(fdim.num_groups));
        num_histograms = 1u + static_cast<size_t>(hfg_br.read_bits(static_cast<unsigned>(nh_bits)));
        coeff_orders.resize(fh.passes.num_passes);
        ac_codes.resize(fh.passes.num_passes);
        uint32_t acs_ord_mask = 0u;
        for (uint8_t o = 0u; o < kNumAcStrategies; ++o) {
            if (used_acs & (1u << o)) acs_ord_mask |= (1u << kStrategyOrder[o]);
        }

        for (size_t p = 0u; p < fh.passes.num_passes; ++p) {
            uint32_t used_orders = hfg_br.read_u32(0x5Fu, 0u, 0x13u, 0u, 0u, 0u, 0u, static_cast<unsigned>(kNumOrders));
            coeff_orders[p].assign(kCoeffOrderLimit * 64u, 0u);
            EntropyCode ord_code;
            SymbolReader ord_sr;
            if (used_orders != 0u) {
                if (!ord_code.read(hfg_br, 8u)) return false;
                if (!ord_sr.init(ord_code, hfg_br, 0u)) return false;
            }
            uint32_t computed = 0u;
            std::vector<uint32_t> nat_ord;
            for (uint8_t o = 0u; o < kNumAcStrategies; ++o) {
                uint8_t ord = kStrategyOrder[o];
                if (computed & (1u << ord)) continue;
                computed |= (1u << ord);
                bool used = (acs_ord_mask & (1u << ord)) != 0u;
                bool coded = (used_orders & (1u << ord)) != 0u;
                size_t llf = static_cast<size_t>(kAcsCx[o]) * kAcsCy[o];
                size_t sz = llf * 64u;
                if (used || coded) {
                    nat_ord.resize(sz);
                    compute_natural_coeff_order(o, nat_ord.data());
                }
                if (!coded) {
                    if (used) {
                        for (size_t c = 0u; c < 3u; ++c) {
                            std::memcpy(&coeff_orders[p][coeff_order_offset(ord, c)],
                                        nat_ord.data(), sz * sizeof(uint32_t));
                        }
                    }
                } else {
                    for (size_t c = 0u; c < 3u; ++c) {
                        std::vector<uint32_t> perm_o;
                        if (!read_permutation_stream(hfg_br, ord_sr, llf, sz, perm_o)) return false;
                        if (used) {
                            uint32_t* dst = &coeff_orders[p][coeff_order_offset(ord, c)];
                            for (size_t k = 0u; k < sz; ++k) dst[k] = nat_ord[perm_o[k]];
                        }
                    }
                }
            }
            if (used_orders != 0u && (!hfg_br.ok() || !ord_sr.check_final_state())) return false;

            size_t num_ac_ctx = num_histograms * bctx_map.num_ac_contexts();
            if (!ac_codes[p].read(hfg_br, num_ac_ctx)) return false;
        }
    }

    // 5. Decode HfGroups (VarDCT AC + Modular AC)
    std::vector<float> color_planes[3];
    size_t plane_w[3], plane_h[3];
    for (int c = 0; c < 3; ++c) {
        if (fh.is_modular) {
            plane_w[c] = div_ceil(fdim.xsize, size_t{1} << fh.hshift[c]);
            plane_h[c] = div_ceil(fdim.ysize, size_t{1} << fh.vshift[c]);
        } else {
            plane_w[c] = fdim.xsize_padded >> fh.hshift[c];
            plane_h[c] = fdim.ysize_padded >> fh.vshift[c];
        }
        color_planes[c].assign(plane_w[c] * plane_h[c], 0.0f);
    }

    const float x_dm_mul = std::pow(1.0f / 1.25f, static_cast<float>(fh.x_qm_scale) - 2.0f);
    const float b_dm_mul = std::pow(1.0f / 1.25f, static_cast<float>(fh.b_qm_scale) - 2.0f);
    const size_t histo_bits = ceil_log2(static_cast<uint32_t>(num_histograms));

    // Reusable scratch for VarDCT IDCT (largest block 256x256 = 65536 floats -> 256KB)
    size_t max_blk_area = 64u;
    for (uint8_t st = 0u; st < kNumAcStrategies; ++st) {
        if (used_acs & (1u << st)) {
            size_t a = static_cast<size_t>(kAcsCx[st]) * kAcsCy[st] * 64u;
            if (a > max_blk_area) max_blk_area = a;
        }
    }
    std::vector<int32_t> qblock_buf(max_blk_area * 3u);
    std::vector<float> fblock_buf(max_blk_area * 3u);
    std::vector<float> idct_scratch(max_blk_area * 2u + 512u);

    for (size_t g = 0u; g < fdim.num_groups; ++g) {
        size_t gx = g % fdim.xsize_groups;
        size_t gy = g / fdim.xsize_groups;
        size_t px0 = gx * fdim.group_dim;
        size_t py0 = gy * fdim.group_dim;

        // VarDCT AC decoding for group g across all passes simultaneously
        if (!fh.is_modular) {
            size_t gbx0 = gx * (fdim.group_dim >> 3u);
            size_t gby0 = gy * (fdim.group_dim >> 3u);
            size_t gbw = std::min(fdim.group_dim >> 3u, bw - gbx0);
            size_t gbh = std::min(fdim.group_dim >> 3u, bh - gby0);

            std::vector<SymbolReader> srs(fh.passes.num_passes);
            std::vector<size_t> ctx_offs(fh.passes.num_passes, 0u);
            for (size_t p = 0u; p < fh.passes.num_passes; ++p) {
                size_t sec_id = 2u + fdim.num_dc_groups + p * fdim.num_groups + g;
                BitReader& pbr = get_sec(sec_id);
                size_t cur_h = (histo_bits > 0u) ? static_cast<size_t>(pbr.read_bits(static_cast<unsigned>(histo_bits))) : 0u;
                if (cur_h >= num_histograms) return false;
                ctx_offs[p] = cur_h * bctx_map.num_ac_contexts();
                if (!srs[p].init(ac_codes[p], pbr, 0u)) return false;
            }

            // num_nzeroes[pass][c][by * 32 + bx]
            std::vector<int32_t> nnz(fh.passes.num_passes * 3u * 32u * 32u, 0);
            auto nnz_at = [&](size_t p, size_t c, size_t y, size_t x) -> int32_t& {
                return nnz[((p * 3u + c) * 32u + y) * 32u + x];
            };

            for (size_t by = 0u; by < gbh; ++by) {
                size_t abs_by = gby0 + by;
                size_t ty = abs_by / 8u;
                size_t bx = 0u;
                while (bx < gbw) {
                    size_t abs_bx = gbx0 + bx;
                    uint8_t entry = acs_map[abs_by * bw + abs_bx];
                    if (entry == 0xFFu) return false;
                    uint8_t strat = entry >> 1u;
                    bool is_first = (entry & 1u) != 0u;
                    size_t cx = kAcsCx[strat], cy = kAcsCy[strat];
                    if (!is_first) { bx += cx; continue; }

                    size_t log2_cov = kAcsLog2Blocks[strat];
                    size_t covered = size_t{1} << log2_cov;
                    size_t sz = covered * 64u;
                    uint8_t ord = kStrategyOrder[strat];

                    std::memset(qblock_buf.data(), 0, sz * 3u * sizeof(int32_t));

                    // Decode AC symbols in channel order Y (1), X (0), B (2)
                    for (size_t c : {size_t{1}, size_t{0}, size_t{2}}) {
                        size_t sbx = bx >> fh.hshift[c];
                        size_t sby = by >> fh.vshift[c];
                        if ((sbx << fh.hshift[c]) != bx || (sby << fh.vshift[c]) != by) continue;
                        int32_t* qb = qblock_buf.data() + c * sz;

                        for (size_t p = 0u; p < fh.passes.num_passes; ++p) {
                            size_t sec_id = 2u + fdim.num_dc_groups + p * fdim.num_groups + g;
                            BitReader& pbr = get_sec(sec_id);

                            int32_t pred_nz = 32;
                            if (sbx == 0u) {
                                pred_nz = (sby == 0u) ? 32 : nnz_at(p, c, sby - 1u, 0u);
                            } else if (sby == 0u) {
                                pred_nz = nnz_at(p, c, 0u, sbx - 1u);
                            } else {
                                pred_nz = (nnz_at(p, c, sby - 1u, sbx) + nnz_at(p, c, sby, sbx - 1u) + 1) / 2;
                            }

                            size_t bctx = bctx_map.context(
                                quant_dc_map[abs_by * bw + abs_bx],
                                static_cast<uint32_t>(qf_map[abs_by * bw + abs_bx]),
                                ord, c);
                            size_t nz_ctx = ctx_offs[p] + bctx_map.nonzero_context(static_cast<uint32_t>(pred_nz), static_cast<uint32_t>(bctx));
                            uint32_t nzeros = srs[p].read_uint(nz_ctx, pbr);
                            if (nzeros > sz - covered) return false;

                            int32_t store_nz = static_cast<int32_t>((nzeros + covered - 1u) >> log2_cov);
                            if (sby + cy > 32u || sbx + cx > 32u) return false;
                            for (size_t dy = 0u; dy < cy; ++dy)
                                for (size_t dx = 0u; dx < cx; ++dx)
                                    if (sby + dy < 32u && sbx + dx < 32u)
                                        nnz_at(p, c, sby + dy, sbx + dx) = store_nz;

                            size_t zdo = ctx_offs[p] + bctx_map.zero_density_offset(static_cast<uint32_t>(bctx));
                            const uint32_t* order = &coeff_orders[p][coeff_order_offset(ord, c)];
                            size_t prev = (nzeros > sz / 16u) ? 0u : 1u;
                            uint32_t pshift = fh.passes.shift[p];

                            for (size_t k = covered; k < sz && nzeros != 0u; ++k) {
                                if (nzeros > sz - k) return false;
                                size_t ctx = zdo + BlockCtxMap::zero_density_ctx(nzeros, k, covered, log2_cov, prev);
                                uint32_t uc = srs[p].read_uint(ctx, pbr);
                                if (uc != 0u) {
                                    int32_t sc = unpack_signed(uc);
                                    qb[order[k]] += static_cast<int32_t>(static_cast<uint32_t>(sc) << pshift);
                                    prev = 1u;
                                    --nzeros;
                                } else {
                                    prev = 0u;
                                }
                            }
                            if (nzeros != 0u) return false;
                        }
                    }

                    // Dequantize + Chroma-from-Luma + LF from DC + IDCT
                    float inv_q = quantizer.inv_global_scale / static_cast<float>(qf_map[abs_by * bw + abs_bx]);
                    float sqx = inv_q * x_dm_mul;
                    float sqy = inv_q;
                    float sqb = inv_q * b_dm_mul;
                    size_t abs_tx = abs_bx / 8u;
                    float x_cfl = cmap.ytox_ratio(ytox_map[ty * ctw + abs_tx]);
                    float b_cfl = cmap.ytob_ratio(ytob_map[ty * ctw + abs_tx]);
                    const float* dm = dequant.matrix(strat);

                    const int32_t* qx = qblock_buf.data();
                    const int32_t* qy = qblock_buf.data() + sz;
                    const int32_t* qb_p = qblock_buf.data() + 2u * sz;
                    float* fx = fblock_buf.data();
                    float* fy = fblock_buf.data() + sz;
                    float* fb = fblock_buf.data() + 2u * sz;

                    for (size_t k = 0u; k < sz; ++k) {
                        float dx = Quantizer::adjust_quant_bias(qx[k], 0, meta.opsin.quant_biases) * dm[k] * sqx;
                        float dy = Quantizer::adjust_quant_bias(qy[k], 1, meta.opsin.quant_biases) * dm[sz + k] * sqy;
                        float db = Quantizer::adjust_quant_bias(qb_p[k], 2, meta.opsin.quant_biases) * dm[2u * sz + k] * sqb;
                        fx[k] = dx + x_cfl * dy;
                        fy[k] = dy;
                        fb[k] = db + b_cfl * dy;
                    }

                    for (size_t c = 0u; c < 3u; ++c) {
                        size_t sbx = bx >> fh.hshift[c];
                        size_t sby = by >> fh.vshift[c];
                        if ((sbx << fh.hshift[c]) != bx || (sby << fh.vshift[c]) != by) continue;
                        size_t dc_stride = bw >> fh.hshift[c];
                        size_t dc_h = bh >> fh.vshift[c];
                        size_t dc_x = (gbx0 >> fh.hshift[c]) + sbx;
                        size_t dc_y = (gby0 >> fh.vshift[c]) + sby;
                        if (dc_x + cx > dc_stride || dc_y + cy > dc_h ||
                            dc_y * dc_stride + dc_x >= dc_plane[c].size()) {
                            return false;
                        }
                        lowest_frequencies_from_dc(
                            strat, &dc_plane[c][dc_y * dc_stride + dc_x], dc_stride,
                            fblock_buf.data() + c * sz, idct_scratch.data());

                        size_t out_x = dc_x * 8u;
                        size_t out_y = dc_y * 8u;
                        if (out_x + cx * 8u > plane_w[c] || out_y + cy * 8u > plane_h[c]) {
                            return false;
                        }
                        transform_to_pixels(
                            strat, fblock_buf.data() + c * sz,
                            &color_planes[c][out_y * plane_w[c] + out_x],
                            plane_w[c], idct_scratch.data());
                    }

                    bx += cx;
                }
            }
            for (size_t p = 0u; p < fh.passes.num_passes; ++p) {
                if (!srs[p].check_final_state()) return false;
            }
        }

        // Modular AC decoding for group g across all passes
        for (size_t p = 0u; p < fh.passes.num_passes; ++p) {
            size_t sec_id = 2u + fdim.num_dc_groups + p * fdim.num_groups + g;
            BitReader& pbr = get_sec(sec_id);
            int min_sh = 0, max_sh = 0;
            fh.passes.get_downsampling_bracket(p, min_sh, max_sh);
            size_t sid = 1u + 3u * fdim.num_dc_groups + kNumQuantTables + p * fdim.num_groups + g;
            if (!decode_mod_group(pbr, px0, py0, fdim.group_dim, fdim.group_dim, min_sh, max_sh, sid)) {
                return false;
            }
        }
    }

    // 6. Finalize Modular (undo global transforms) and extract Modular color + extra channels
    if (!mod_full.undo_transforms(global_wp_hdr)) return false;

    std::vector<std::vector<float>> extra_planes(nb_ec);
    size_t mc_idx = 0u;
    if (decode_mod_color) {
        double max_val = (meta.bits_per_sample < 32u) ? static_cast<double>((1ULL << meta.bits_per_sample) - 1ULL) : 1.0;
        for (size_t c = 0u; c < 3u; ++c) {
            size_t c_in = c;
            if (fh.color_transform == 0u && c < 2u) c_in = 1u - c;
            else if (is_gray_none) c_in = 0u;
            if (c_in >= mod_full.ch.size()) return false;
            const ModChannel& ch = mod_full.ch[c_in];
            plane_w[c] = ch.w;
            plane_h[c] = ch.h;
            color_planes[c].resize(ch.w * ch.h);
            if (fh.color_transform == 0u) {
                float fac = dequant.dc_quant[c];
                if (c == 2u) {
                    const ModChannel& chy = mod_full.ch[0];
                    if (chy.data.size() < ch.w * ch.h) return false;
                    for (size_t i = 0u; i < ch.w * ch.h; ++i) {
                        color_planes[c][i] = static_cast<float>(ch.data[i] + chy.data[i]) * fac;
                    }
                } else {
                    for (size_t i = 0u; i < ch.w * ch.h; ++i) {
                        color_planes[c][i] = static_cast<float>(ch.data[i]) * fac;
                    }
                }
            } else if (meta.float_sample) {
                for (size_t i = 0u; i < ch.w * ch.h; ++i) {
                    color_planes[c][i] = custom_int_to_float(ch.data[i], meta.bits_per_sample, meta.exp_bits);
                }
            } else {
                double inv = 1.0 / max_val;
                for (size_t i = 0u; i < ch.w * ch.h; ++i) {
                    color_planes[c][i] = static_cast<float>(static_cast<double>(ch.data[i]) * inv);
                }
            }
        }
        mc_idx = nb_mod_color;
    }

    // Crop padded VarDCT color planes to (fdim.xsize, fdim.ysize) and upsample subsampled chroma
    std::vector<float> frame_color[3];
    for (int c = 0; c < 3; ++c) {
        size_t cw = div_ceil(fdim.xsize, size_t{1} << fh.hshift[c]);
        size_t chh = div_ceil(fdim.ysize, size_t{1} << fh.vshift[c]);
        if (plane_w[c] < cw || plane_h[c] < chh || color_planes[c].size() < plane_w[c] * plane_h[c])
            return false;
        std::vector<float> cropped(cw * chh);
        for (size_t y = 0u; y < chh; ++y) {
            std::memcpy(cropped.data() + y * cw,
                        color_planes[c].data() + y * plane_w[c],
                        cw * sizeof(float));
        }
        if (!upsample_plane(cropped, cw, chh, frame_color[c], fdim.xsize, fdim.ysize)) return false;
    }

    // 7. Restoration filters: Gaborish + EPF (in frame XYB/encoded space before upsampling)
    apply_gaborish(frame_color, fdim.xsize, fdim.ysize, fh.loop_filter);
    if (fh.loop_filter.epf_iters > 0u) {
        static constexpr float kInvSigmaNum = -1.1715728752538099024f;
        size_t sbw = fh.is_modular ? div_ceil(fdim.xsize, 8u) : bw;
        size_t sbh = fh.is_modular ? div_ceil(fdim.ysize, 8u) : bh;
        std::vector<float> inv_sigma(sbw * sbh, 0.0f);
        if (fh.is_modular) {
            float v = kInvSigmaNum / fh.loop_filter.epf_sigma_for_modular;
            std::fill(inv_sigma.begin(), inv_sigma.end(), v);
        } else {
            for (size_t by = 0u; by < bh; ++by) {
                for (size_t bx = 0u; bx < bw; ++bx) {
                    uint8_t entry = acs_map[by * bw + bx];
                    if ((entry & 1u) == 0u) continue;
                    uint8_t st = entry >> 1u;
                    float sq = fh.loop_filter.epf_quant_mul /
                               (quantizer.scale_f * static_cast<float>(qf_map[by * bw + bx]) * kInvSigmaNum);
                    for (size_t dy = 0u; dy < kAcsCy[st]; ++dy) {
                        for (size_t dx = 0u; dx < kAcsCx[st]; ++dx) {
                            size_t idx = (by + dy) * bw + (bx + dx);
                            float sig = sq * fh.loop_filter.epf_sharp_lut[epf_sharp[idx]];
                            if (sig > -1e-4f) sig = -1e-4f;
                            inv_sigma[idx] = 1.0f / sig;
                        }
                    }
                }
            }
        }
        apply_epf(frame_color, fdim.xsize, fdim.ysize, fh.loop_filter, inv_sigma, sbw, sbh);
    }

    // 8. Frame upsampling + Extra channels extraction & upsampling
    CanvasBuffer frame_buf;
    frame_buf.w = fdim.xsize_upsampled;
    frame_buf.h = fdim.ysize_upsampled;
    frame_buf.is_xyb = (fh.color_transform == 0u);
    for (int c = 0; c < 3; ++c) {
        if (!upsample_plane(frame_color[c], fdim.xsize, fdim.ysize,
                            frame_buf.color[c], frame_buf.w, frame_buf.h, &meta)) {
            return false;
        }
    }
    frame_buf.extra.resize(nb_ec);
    for (size_t ec = 0u; ec < nb_ec; ++ec) {
        if (mc_idx + ec >= mod_full.ch.size()) return false;
        const ModChannel& ch = mod_full.ch[mc_idx + ec];
        const ExtraChannelMeta& ecm = meta.extra_channels[ec];
        std::vector<float> tmp(ch.w * ch.h);
        if (ecm.float_sample) {
            for (size_t i = 0u; i < ch.w * ch.h; ++i) {
                tmp[i] = custom_int_to_float(ch.data[i], ecm.bits_per_sample, ecm.exp_bits);
            }
        } else {
            double inv = (ecm.bits_per_sample < 32u)
                             ? (1.0 / static_cast<double>((1ULL << ecm.bits_per_sample) - 1ULL))
                             : 0.0;
            for (size_t i = 0u; i < ch.w * ch.h; ++i) {
                tmp[i] = static_cast<float>(static_cast<double>(ch.data[i]) * inv);
            }
        }
        if (!upsample_plane(tmp, ch.w, ch.h, frame_buf.extra[ec], frame_buf.w, frame_buf.h, &meta)) {
            return false;
        }
    }

    // Apply Patches (in pre-color-transform space)
    if (!patches.empty()) {
        apply_patches_to_frame(patches, refs, frame_buf.color, frame_buf.extra,
                               frame_buf.w, frame_buf.h, meta);
    }

    // Save DCFrame for higher-level frames with kFlagUseDcFrame
    if (fh.frame_type == FrameType::DCFrame) {
        if (fh.dc_level >= 1u && fh.dc_level <= 4u) {
            dc_frames[fh.dc_level - 1u] = std::move(frame_buf);
        }
        return true;
    }

    // Save pre-CT reference frame if requested
    if (fh.can_be_referenced() && fh.save_before_ct) {
        refs[fh.save_as_reference] = frame_buf;
    }

    // 9. Color transform -> display sRGB float [0..1]
    if (fh.color_transform == 0u) {
        xyb_to_srgb_planes(frame_buf.color, frame_buf.w * frame_buf.h, meta);
    } else if (fh.color_transform == 2u) {
        ycbcr_to_rgb_planes(frame_buf.color, frame_buf.w * frame_buf.h);
    }
    frame_buf.is_xyb = false;

    // 10. Blend onto canvas (for regular / skip-progressive frames)
    if (fh.frame_type == FrameType::Regular || fh.frame_type == FrameType::SkipProgressive) {
        blend_frame_onto_canvas(fh, meta, frame_buf, refs, out_canvas);
        if (fh.can_be_referenced() && !fh.save_before_ct) {
            refs[fh.save_as_reference] = out_canvas;
        }
    } else if (fh.frame_type == FrameType::ReferenceOnly && !fh.save_before_ct) {
        refs[fh.save_as_reference] = frame_buf;
    }

    return true;
}

} // namespace jxl_detail

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

inline bool probe_jxl(const uint8_t* data, size_t len, JxlInfo& info) {
    using namespace jxl_detail;
    std::vector<uint8_t> cs;
    info = JxlInfo{};
    if (!extract_codestream(data, len, cs, info.is_container)) return false;
    BitReader br(cs.data() + 2u, cs.size() - 2u);
    CodestreamHeader meta;
    if (!parse_codestream_header(br, meta)) return false;
    info.width = meta.width;
    info.height = meta.height;
    info.bits_per_sample = meta.bits_per_sample;
    info.num_extra_channels = static_cast<uint32_t>(meta.extra_channels.size());
    info.xyb_encoded = meta.xyb_encoded;
    info.has_alpha = (meta.alpha_channel_index() >= 0);
    info.has_animation = meta.have_animation;
    return true;
}

inline bool decode_jxl_frames(const uint8_t* data, size_t len,
                              std::vector<JxlFrame>& out_frames,
                              size_t max_frames = 0u) {
    using namespace jxl_detail;
    out_frames.clear();
    std::vector<uint8_t> cs;
    bool is_container = false;
    if (!extract_codestream(data, len, cs, is_container)) return false;

    BitReader br(cs.data() + 2u, cs.size() - 2u);
    CodestreamHeader meta;
    if (!parse_codestream_header(br, meta)) return false;
    if (meta.color.want_icc) {
        if (!skip_icc_profile(br)) return false;
    }
    if (!br.zero_pad_to_byte()) return false;

    size_t pos = 2u + br.total_bits_consumed() / 8u;
    CanvasBuffer refs[4];
    CanvasBuffer dc_frames[4];
    CanvasBuffer canvas;

    if (meta.have_preview) {
        FrameHeader pfh;
        CanvasBuffer ptmp;
        if (!decode_single_frame(cs.data(), cs.size(), pos, meta, true, refs, dc_frames, ptmp, pfh)) {
            return false;
        }
    }

    for (size_t frame_iter = 0u; frame_iter < 65536u && pos < cs.size(); ++frame_iter) {
        FrameHeader fh;
        if (!decode_single_frame(cs.data(), cs.size(), pos, meta, false, refs, dc_frames, canvas, fh)) {
            return !out_frames.empty();
        }
        bool is_visible = (fh.frame_type == FrameType::Regular || fh.frame_type == FrameType::SkipProgressive) &&
                          (fh.is_last || !meta.have_animation || fh.duration > 0u);
        if (is_visible && !canvas.empty()) {
            JxlFrame jf;
            canvas_to_rgba8(canvas, meta, jf.image);
            if (meta.have_animation && meta.tps_num > 0u) {
                jf.duration_ms = static_cast<uint32_t>(
                    (static_cast<uint64_t>(fh.duration) * 1000ULL * meta.tps_den) / meta.tps_num);
            }
            out_frames.push_back(std::move(jf));
            if (max_frames > 0u && out_frames.size() >= max_frames) return true;
            if (max_frames == 0u) {
                const size_t fbytes = static_cast<size_t>(meta.width) * static_cast<size_t>(meta.height) * 4u;
                constexpr size_t kMaxTotalBytes = 256u * 1024u * 1024u;
                if (fbytes > 0u && (out_frames.size() + 1u) > kMaxTotalBytes / fbytes) return true;
            }
        }
        if (fh.is_last) break;
    }
    return !out_frames.empty();
}

inline bool decode_jxl(const uint8_t* data, size_t len, ImageRgba& out) {
    std::vector<JxlFrame> frames;
    if (!decode_jxl_frames(data, len, frames, 1u) || frames.empty()) return false;
    out = std::move(frames[0].image);
    return out.valid();
}

} // namespace usr
