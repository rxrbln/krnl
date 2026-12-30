// Dependency-free, big-endian-safe PNG decoder (full spec + Adam7) and encoder
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "common/decompress.h"

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace usr {

struct ImageRgba {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> rgba; // width * height * 4 straight RGBA8 (byte-order)

    bool valid() const {
        return width > 0 && height > 0 && rgba.size() == static_cast<size_t>(width) * height * 4;
    }
};

namespace png_detail {

inline uint8_t paeth(uint8_t a, uint8_t b, uint8_t c) {
    int p = static_cast<int>(a) + b - c;
    int pa = std::abs(p - a), pb = std::abs(p - b), pc = std::abs(p - c);
    if (pa <= pb && pa <= pc) return a;
    return (pb <= pc) ? b : c;
}

inline uint32_t crc32_png(const uint8_t* data, size_t len) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        c ^= data[i];
        for (int b = 0; b < 8; ++b)
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return c ^ 0xFFFFFFFFu;
}

inline bool unfilter_pass(const uint8_t* raw, size_t raw_len, size_t& raw_pos,
                          uint32_t pw, uint32_t ph, uint8_t depth, uint8_t ctype,
                          const std::vector<uint8_t>& plte, const std::vector<uint8_t>& trns,
                          uint32_t x0, uint32_t y0, uint32_t xstep, uint32_t ystep,
                          ImageRgba& out) {
    if (pw == 0 || ph == 0) return true;
    int channels = 0;
    if (ctype == 0) channels = 1;
    else if (ctype == 2) channels = 3;
    else if (ctype == 3) channels = 1;
    else if (ctype == 4) channels = 2;
    else if (ctype == 6) channels = 4;
    else return false;

    const size_t bits_per_pixel = static_cast<size_t>(channels) * depth;
    const size_t stride = (static_cast<size_t>(pw) * bits_per_pixel + 7u) / 8u;
    const size_t bpp = (bits_per_pixel + 7u) / 8u;
    if (raw_pos > raw_len || ph > (raw_len - raw_pos) / (stride + 1u)) return false;

    std::vector<uint8_t> cur(stride), prev(stride, 0);
    for (uint32_t y = 0; y < ph; ++y) {
        const uint8_t filter = raw[raw_pos++];
        const uint8_t* src = raw + raw_pos;
        raw_pos += stride;

        for (size_t x = 0; x < stride; ++x) {
            uint8_t a = (x >= bpp) ? cur[x - bpp] : 0;
            uint8_t b = (y > 0) ? prev[x] : 0;
            uint8_t c = (y > 0 && x >= bpp) ? prev[x - bpp] : 0;
            uint8_t v = src[x];
            switch (filter) {
            case 0: cur[x] = v; break;
            case 1: cur[x] = static_cast<uint8_t>(v + a); break;
            case 2: cur[x] = static_cast<uint8_t>(v + b); break;
            case 3: cur[x] = static_cast<uint8_t>(v + ((static_cast<int>(a) + b) >> 1)); break;
            case 4: cur[x] = static_cast<uint8_t>(v + paeth(a, b, c)); break;
            default: return false;
            }
        }

        const uint32_t dy = y0 + y * ystep;
        uint8_t* dst_row = out.rgba.data() + static_cast<size_t>(dy) * out.width * 4u;

        auto sample_subbyte = [&](uint32_t px) -> uint8_t {
            size_t bit_idx = static_cast<size_t>(px) * depth;
            uint8_t byte = cur[bit_idx >> 3];
            uint32_t shift = 8u - depth - static_cast<uint32_t>(bit_idx & 7u);
            return static_cast<uint8_t>((byte >> shift) & ((1u << depth) - 1u));
        };

        auto scale_to_u8 = [&](uint8_t s) -> uint8_t {
            if (depth == 1) return s ? 255 : 0;
            if (depth == 2) return static_cast<uint8_t>(s * 85u);
            if (depth == 4) return static_cast<uint8_t>(s * 17u);
            return s;
        };

        for (uint32_t x = 0; x < pw; ++x) {
            uint8_t* d = dst_row + static_cast<size_t>(x0 + x * xstep) * 4u;
            if (depth < 8) {
                uint8_t s = sample_subbyte(x);
                if (ctype == 3) {
                    size_t pi = static_cast<size_t>(s) * 3u;
                    if (pi + 2 < plte.size()) {
                        d[0] = plte[pi]; d[1] = plte[pi + 1]; d[2] = plte[pi + 2];
                    } else {
                        d[0] = d[1] = d[2] = 0;
                    }
                    d[3] = (s < trns.size()) ? trns[s] : 255;
                } else {
                    uint8_t g = scale_to_u8(s);
                    d[0] = d[1] = d[2] = g;
                    d[3] = (trns.size() >= 2 && abi::rd_be16(trns.data()) == s) ? 0 : 255;
                }
            } else if (depth == 8) {
                const uint8_t* s = cur.data() + static_cast<size_t>(x) * channels;
                if (ctype == 6) {
                    d[0] = s[0]; d[1] = s[1]; d[2] = s[2]; d[3] = s[3];
                } else if (ctype == 2) {
                    d[0] = s[0]; d[1] = s[1]; d[2] = s[2];
                    bool key = trns.size() >= 6 &&
                               abi::rd_be16(trns.data()) == s[0] &&
                               abi::rd_be16(trns.data() + 2) == s[1] &&
                               abi::rd_be16(trns.data() + 4) == s[2];
                    d[3] = key ? 0 : 255;
                } else if (ctype == 0) {
                    d[0] = d[1] = d[2] = s[0];
                    d[3] = (trns.size() >= 2 && abi::rd_be16(trns.data()) == s[0]) ? 0 : 255;
                } else if (ctype == 4) {
                    d[0] = d[1] = d[2] = s[0]; d[3] = s[1];
                } else if (ctype == 3) {
                    size_t pi = static_cast<size_t>(s[0]) * 3u;
                    if (pi + 2 < plte.size()) {
                        d[0] = plte[pi]; d[1] = plte[pi + 1]; d[2] = plte[pi + 2];
                    } else {
                        d[0] = d[1] = d[2] = 0;
                    }
                    d[3] = (s[0] < trns.size()) ? trns[s[0]] : 255;
                }
            } else if (depth == 16) {
                const uint8_t* s = cur.data() + static_cast<size_t>(x) * channels * 2u;
                if (ctype == 6) {
                    d[0] = s[0]; d[1] = s[2]; d[2] = s[4]; d[3] = s[6];
                } else if (ctype == 2) {
                    d[0] = s[0]; d[1] = s[2]; d[2] = s[4]; d[3] = 255;
                } else if (ctype == 0) {
                    d[0] = d[1] = d[2] = s[0]; d[3] = 255;
                } else if (ctype == 4) {
                    d[0] = d[1] = d[2] = s[0]; d[3] = s[2];
                }
            }
        }
        cur.swap(prev);
    }
    return true;
}

} // namespace png_detail

inline bool decode_png(const uint8_t* data, size_t len, ImageRgba& out) {
    static constexpr uint8_t kSig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    if (!data || len < 33 || std::memcmp(data, kSig, 8) != 0) return false;

    uint32_t w = 0, h = 0;
    uint8_t depth = 0, ctype = 0, interlace = 0;
    std::vector<uint8_t> idat, plte, trns;

    size_t pos = 8;
    while (pos + 12 <= len) {
        uint32_t clen = abi::rd_be32(data + pos);
        const uint8_t* type = data + pos + 4;
        pos += 8;
        if (clen > len - pos || pos + clen + 4 > len) break;
        const uint8_t* payload = data + pos;

        if (std::memcmp(type, "IHDR", 4) == 0 && clen >= 13) {
            w = abi::rd_be32(payload);
            h = abi::rd_be32(payload + 4);
            depth = payload[8];
            ctype = payload[9];
            interlace = payload[12];
        } else if (std::memcmp(type, "PLTE", 4) == 0) {
            plte.assign(payload, payload + clen);
        } else if (std::memcmp(type, "tRNS", 4) == 0) {
            trns.assign(payload, payload + clen);
        } else if (std::memcmp(type, "IDAT", 4) == 0) {
            idat.insert(idat.end(), payload, payload + clen);
        } else if (std::memcmp(type, "IEND", 4) == 0) {
            break;
        }
        pos += clen + 4;
    }

    if (w == 0 || h == 0 || w > 16384 || h > 16384 || static_cast<uint64_t>(w) * h > 67108864ULL || idat.empty()) return false;
    if (interlace > 1) return false;
    if (depth != 1 && depth != 2 && depth != 4 && depth != 8 && depth != 16) return false;
    // Validate PNG color_type + bit_depth combinations per ISO 15948.
    if (ctype == 3 && depth == 16) return false;
    if ((ctype == 2 || ctype == 4 || ctype == 6) && depth < 8) return false;

    int channels = (ctype == 0 || ctype == 3) ? 1 : (ctype == 2 ? 3 : (ctype == 4 ? 2 : (ctype == 6 ? 4 : 0)));
    if (channels == 0) return false;

    // Compute exact expected decompressed byte size
    size_t expected_raw = 0;
    if (interlace == 0) {
        size_t stride = (static_cast<size_t>(w) * channels * depth + 7u) / 8u;
        expected_raw = (stride + 1u) * h;
    } else {
        static constexpr uint32_t kX0[7] = {0, 4, 0, 2, 0, 1, 0};
        static constexpr uint32_t kY0[7] = {0, 0, 4, 0, 2, 0, 1};
        static constexpr uint32_t kXS[7] = {8, 8, 4, 4, 2, 2, 1};
        static constexpr uint32_t kYS[7] = {8, 8, 8, 4, 4, 2, 2};
        for (int p = 0; p < 7; ++p) {
            uint32_t pw = (w > kX0[p]) ? (w - kX0[p] + kXS[p] - 1u) / kXS[p] : 0u;
            uint32_t ph = (h > kY0[p]) ? (h - kY0[p] + kYS[p] - 1u) / kYS[p] : 0u;
            if (pw && ph) expected_raw += (((static_cast<size_t>(pw) * channels * depth + 7u) / 8u) + 1u) * ph;
        }
    }

    std::vector<uint8_t> raw(expected_raw);
    size_t actual = 0;
    if (!inflate_zlib(idat.data(), idat.size(), raw.data(), raw.size(), &actual) || actual < expected_raw)
        return false;

    out.width = static_cast<int>(w);
    out.height = static_cast<int>(h);
    out.rgba.assign(static_cast<size_t>(w) * h * 4u, 0);

    size_t raw_pos = 0;
    if (interlace == 0) {
        return png_detail::unfilter_pass(raw.data(), actual, raw_pos, w, h, depth, ctype, plte, trns, 0, 0, 1, 1, out);
    }

    static constexpr uint32_t kX0[7] = {0, 4, 0, 2, 0, 1, 0};
    static constexpr uint32_t kY0[7] = {0, 0, 4, 0, 2, 0, 1};
    static constexpr uint32_t kXS[7] = {8, 8, 4, 4, 2, 2, 1};
    static constexpr uint32_t kYS[7] = {8, 8, 8, 4, 4, 2, 2};
    for (int p = 0; p < 7; ++p) {
        uint32_t pw = (w > kX0[p]) ? (w - kX0[p] + kXS[p] - 1u) / kXS[p] : 0u;
        uint32_t ph = (h > kY0[p]) ? (h - kY0[p] + kYS[p] - 1u) / kYS[p] : 0u;
        if (!png_detail::unfilter_pass(raw.data(), actual, raw_pos, pw, ph, depth, ctype, plte, trns,
                                       kX0[p], kY0[p], kXS[p], kYS[p], out))
            return false;
    }
    return true;
}

// Dependency-free PNG encoder (RFC 1950 zlib stored blocks + Sub filter; round-trips with every PNG decoder).
inline bool encode_png_rgba(int w, int h, const uint8_t* rgba, std::vector<uint8_t>& out) {
    if (w <= 0 || h <= 0 || !rgba) return false;
    out.clear();
    static constexpr uint8_t kSig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    out.insert(out.end(), kSig, kSig + 8);

    auto write_chunk = [&](const char tag[4], const uint8_t* payload, size_t plen) {
        uint8_t len_be[4];
        abi::wr_be32(len_be, static_cast<uint32_t>(plen));
        out.insert(out.end(), len_be, len_be + 4);
        size_t crc_start = out.size();
        out.insert(out.end(), tag, tag + 4);
        if (plen) out.insert(out.end(), payload, payload + plen);
        uint32_t crc = png_detail::crc32_png(out.data() + crc_start, out.size() - crc_start);
        uint8_t crc_be[4];
        abi::wr_be32(crc_be, crc);
        out.insert(out.end(), crc_be, crc_be + 4);
    };

    uint8_t ihdr[13]{};
    abi::wr_be32(ihdr, static_cast<uint32_t>(w));
    abi::wr_be32(ihdr + 4, static_cast<uint32_t>(h));
    ihdr[8] = 8; // bit depth
    ihdr[9] = 6; // RGBA
    write_chunk("IHDR", ihdr, 13);

    const size_t stride = static_cast<size_t>(w) * 4u;
    std::vector<uint8_t> raw((stride + 1u) * static_cast<size_t>(h));
    for (int y = 0; y < h; ++y) {
        size_t row_off = static_cast<size_t>(y) * (stride + 1u);
        raw[row_off] = 0; // None filter
        std::memcpy(raw.data() + row_off + 1u, rgba + static_cast<size_t>(y) * stride, stride);
    }

    // Wrap raw scanlines in valid RFC 1950 zlib stream (stored DEFLATE blocks + Adler-32)
    std::vector<uint8_t> zbuf;
    zbuf.reserve(raw.size() + (raw.size() / 65535u + 1u) * 5u + 6u);
    zbuf.push_back(0x78);
    zbuf.push_back(0x01);
    size_t pos = 0;
    while (pos < raw.size()) {
        size_t chunk = (raw.size() - pos > 65535u) ? 65535u : (raw.size() - pos);
        bool final_blk = (pos + chunk == raw.size());
        zbuf.push_back(final_blk ? 1u : 0u);
        uint16_t n16 = static_cast<uint16_t>(chunk);
        uint16_t nlen = static_cast<uint16_t>(~n16);
        zbuf.push_back(static_cast<uint8_t>(n16 & 0xFF));
        zbuf.push_back(static_cast<uint8_t>(n16 >> 8));
        zbuf.push_back(static_cast<uint8_t>(nlen & 0xFF));
        zbuf.push_back(static_cast<uint8_t>(nlen >> 8));
        zbuf.insert(zbuf.end(), raw.begin() + static_cast<ptrdiff_t>(pos),
                    raw.begin() + static_cast<ptrdiff_t>(pos + chunk));
        pos += chunk;
    }
    uint32_t adl = adler32(raw.data(), raw.size());
    uint8_t adl_be[4];
    abi::wr_be32(adl_be, adl);
    zbuf.insert(zbuf.end(), adl_be, adl_be + 4);

    write_chunk("IDAT", zbuf.data(), zbuf.size());
    write_chunk("IEND", nullptr, 0);
    return true;
}

} // namespace usr
