// Dependency-free, big-endian-safe PNG & APNG decoder (full spec + Adam7 + W3C APNG) and encoder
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

struct PngFrame {
    ImageRgba image;
    uint32_t  delay_ms = 100;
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

        uint8_t* cur_p = cur.data();
        const uint8_t* prev_p = prev.data();
        const size_t n0 = (bpp < stride) ? bpp : stride;
        switch (filter) {
        case 0: // None
            std::memcpy(cur_p, src, stride);
            break;
        case 1: // Sub
            std::memcpy(cur_p, src, n0);
            for (size_t x = n0; x < stride; ++x) {
                cur_p[x] = static_cast<uint8_t>(src[x] + cur_p[x - bpp]);
            }
            break;
        case 2: // Up
            if (y == 0) {
                std::memcpy(cur_p, src, stride);
            } else {
                for (size_t x = 0; x < stride; ++x) {
                    cur_p[x] = static_cast<uint8_t>(src[x] + prev_p[x]);
                }
            }
            break;
        case 3: // Average
            if (y == 0) {
                std::memcpy(cur_p, src, n0);
                for (size_t x = n0; x < stride; ++x) {
                    cur_p[x] = static_cast<uint8_t>(src[x] + (cur_p[x - bpp] >> 1));
                }
            } else {
                for (size_t x = 0; x < n0; ++x) {
                    cur_p[x] = static_cast<uint8_t>(src[x] + (prev_p[x] >> 1));
                }
                for (size_t x = n0; x < stride; ++x) {
                    cur_p[x] = static_cast<uint8_t>(src[x] + ((static_cast<int>(cur_p[x - bpp]) + prev_p[x]) >> 1));
                }
            }
            break;
        case 4: // Paeth
            if (y == 0) {
                std::memcpy(cur_p, src, n0);
                for (size_t x = n0; x < stride; ++x) {
                    cur_p[x] = static_cast<uint8_t>(src[x] + cur_p[x - bpp]);
                }
            } else {
                for (size_t x = 0; x < n0; ++x) {
                    cur_p[x] = static_cast<uint8_t>(src[x] + prev_p[x]);
                }
                for (size_t x = n0; x < stride; ++x) {
                    cur_p[x] = static_cast<uint8_t>(src[x] + paeth(cur_p[x - bpp], prev_p[x], prev_p[x - bpp]));
                }
            }
            break;
        default:
            return false;
        }

        const uint32_t dy = y0 + y * ystep;
        uint8_t* dst_row = out.rgba.data() + static_cast<size_t>(dy) * out.width * 4u;

        if (depth == 8 && xstep == 1) {
            if (ctype == 6) {
                std::memcpy(dst_row + static_cast<size_t>(x0) * 4u, cur_p, static_cast<size_t>(pw) * 4u);
                cur.swap(prev);
                continue;
            }
            if (ctype == 2 && trns.size() < 6) {
                uint8_t* d = dst_row + static_cast<size_t>(x0) * 4u;
                const uint8_t* s = cur_p;
                for (uint32_t x = 0; x < pw; ++x, d += 4, s += 3) {
                    d[0] = s[0]; d[1] = s[1]; d[2] = s[2]; d[3] = 255;
                }
                cur.swap(prev);
                continue;
            }
        }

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

inline bool decode_png_raw_frame(const uint8_t* zdata, size_t zlen,
                                 uint32_t w, uint32_t h,
                                 uint8_t depth, uint8_t ctype, uint8_t interlace,
                                 const std::vector<uint8_t>& plte,
                                 const std::vector<uint8_t>& trns,
                                 ImageRgba& out) {
    if (!zdata || zlen == 0 || w == 0 || h == 0 || w > 16384 || h > 16384 ||
        static_cast<uint64_t>(w) * h > 67108864ULL) return false;
    if (interlace > 1) return false;
    if (depth != 1 && depth != 2 && depth != 4 && depth != 8 && depth != 16) return false;
    if (ctype == 3 && depth == 16) return false;
    if ((ctype == 2 || ctype == 4 || ctype == 6) && depth < 8) return false;

    int channels = (ctype == 0 || ctype == 3) ? 1 : (ctype == 2 ? 3 : (ctype == 4 ? 2 : (ctype == 6 ? 4 : 0)));
    if (channels == 0) return false;

    static constexpr uint32_t kX0[7] = {0, 4, 0, 2, 0, 1, 0};
    static constexpr uint32_t kY0[7] = {0, 0, 4, 0, 2, 0, 1};
    static constexpr uint32_t kXS[7] = {8, 8, 4, 4, 2, 2, 1};
    static constexpr uint32_t kYS[7] = {8, 8, 8, 4, 4, 2, 2};

    size_t expected_raw = 0;
    if (interlace == 0) {
        size_t stride = (static_cast<size_t>(w) * channels * depth + 7u) / 8u;
        expected_raw = (stride + 1u) * h;
    } else {
        for (int p = 0; p < 7; ++p) {
            uint32_t pw = (w > kX0[p]) ? (w - kX0[p] + kXS[p] - 1u) / kXS[p] : 0u;
            uint32_t ph = (h > kY0[p]) ? (h - kY0[p] + kYS[p] - 1u) / kYS[p] : 0u;
            if (pw && ph) expected_raw += (((static_cast<size_t>(pw) * channels * depth + 7u) / 8u) + 1u) * ph;
        }
    }

    std::vector<uint8_t> raw(expected_raw);
    size_t actual = 0;
    if (!inflate_zlib(zdata, zlen, raw.data(), raw.size(), &actual) || actual < expected_raw)
        return false;

    out.width = static_cast<int>(w);
    out.height = static_cast<int>(h);
    out.rgba.assign(static_cast<size_t>(w) * h * 4u, 0);

    size_t raw_pos = 0;
    if (interlace == 0) {
        return unfilter_pass(raw.data(), actual, raw_pos, w, h, depth, ctype, plte, trns, 0, 0, 1, 1, out);
    }

    for (int p = 0; p < 7; ++p) {
        uint32_t pw = (w > kX0[p]) ? (w - kX0[p] + kXS[p] - 1u) / kXS[p] : 0u;
        uint32_t ph = (h > kY0[p]) ? (h - kY0[p] + kYS[p] - 1u) / kYS[p] : 0u;
        if (!unfilter_pass(raw.data(), actual, raw_pos, pw, ph, depth, ctype, plte, trns,
                           kX0[p], kY0[p], kXS[p], kYS[p], out))
            return false;
    }
    return true;
}

inline void blend_over_rgba(uint8_t* dst, const uint8_t* src) {
    const uint32_t sa = src[3];
    if (sa == 255u) {
        dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2]; dst[3] = 255u;
    } else if (sa > 0u) {
        const uint32_t da = dst[3];
        if (da == 0u) {
            dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2]; dst[3] = static_cast<uint8_t>(sa);
        } else {
            const uint32_t inv_sa = 255u - sa;
            const uint32_t out_a = sa * 255u + da * inv_sa;
            if (out_a == 0u) {
                dst[0] = dst[1] = dst[2] = dst[3] = 0u;
            } else {
                dst[0] = static_cast<uint8_t>((src[0] * sa * 255u + dst[0] * da * inv_sa + out_a / 2u) / out_a);
                dst[1] = static_cast<uint8_t>((src[1] * sa * 255u + dst[1] * da * inv_sa + out_a / 2u) / out_a);
                dst[2] = static_cast<uint8_t>((src[2] * sa * 255u + dst[2] * da * inv_sa + out_a / 2u) / out_a);
                dst[3] = static_cast<uint8_t>((out_a + 127u) / 255u);
            }
        }
    }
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

    return png_detail::decode_png_raw_frame(idat.data(), idat.size(), w, h, depth, ctype, interlace, plte, trns, out);
}

// W3C APNG multi-frame decoder (acTL, fcTL, IDAT, fdAT with full canvas compositing & disposal).
// Falls back to single-frame static PNG decoding if no acTL chunk is present.
inline bool decode_apng_frames(const uint8_t* data, size_t len,
                               std::vector<PngFrame>& out_frames,
                               uint32_t& out_loop_count,
                               size_t max_frames = 0u) {
    out_frames.clear();
    out_loop_count = 0u;

    static constexpr uint8_t kSig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    if (!data || len < 33 || std::memcmp(data, kSig, 8) != 0) return false;

    struct RawApngFrame {
        uint32_t fw = 0, fh = 0, fx = 0, fy = 0;
        uint16_t delay_num = 0, delay_den = 100;
        uint8_t  dispose_op = 0; // 0=NONE, 1=BACKGROUND, 2=PREVIOUS
        uint8_t  blend_op = 0;   // 0=SOURCE, 1=OVER
        bool     uses_idat = false;
        std::vector<uint8_t> zdata;
    };

    uint32_t w = 0, h = 0;
    uint8_t depth = 0, ctype = 0, interlace = 0;
    std::vector<uint8_t> plte, trns, default_idat;

    bool has_actl = false;
    uint32_t num_frames = 0;
    uint32_t num_plays = 0;
    bool seen_idat = false;
    bool idat_is_frame0 = false;
    uint32_t expected_seq = 0;
    bool seq_ok = true;
    std::vector<RawApngFrame> raw_frames;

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
        } else if (std::memcmp(type, "acTL", 4) == 0 && clen >= 8) {
            has_actl = true;
            num_frames = abi::rd_be32(payload);
            num_plays = abi::rd_be32(payload + 4);
        } else if (std::memcmp(type, "fcTL", 4) == 0 && clen >= 26) {
            uint32_t seq = abi::rd_be32(payload);
            if (seq != expected_seq) {
                seq_ok = false;
            }
            ++expected_seq;
            RawApngFrame rf;
            rf.fw = abi::rd_be32(payload + 4);
            rf.fh = abi::rd_be32(payload + 8);
            rf.fx = abi::rd_be32(payload + 12);
            rf.fy = abi::rd_be32(payload + 16);
            rf.delay_num = abi::rd_be16(payload + 20);
            rf.delay_den = abi::rd_be16(payload + 22);
            rf.dispose_op = payload[24];
            rf.blend_op = payload[25];
            if (!seen_idat && raw_frames.empty()) {
                idat_is_frame0 = true;
                rf.uses_idat = true;
            }
            raw_frames.push_back(std::move(rf));
        } else if (std::memcmp(type, "IDAT", 4) == 0) {
            seen_idat = true;
            default_idat.insert(default_idat.end(), payload, payload + clen);
            if (idat_is_frame0 && raw_frames.size() == 1u) {
                raw_frames[0].zdata.insert(raw_frames[0].zdata.end(), payload, payload + clen);
            }
        } else if (std::memcmp(type, "fdAT", 4) == 0 && clen >= 4) {
            uint32_t seq = abi::rd_be32(payload);
            if (seq != expected_seq) {
                seq_ok = false;
            }
            ++expected_seq;
            if (clen > 4 && !raw_frames.empty() && !raw_frames.back().uses_idat) {
                raw_frames.back().zdata.insert(raw_frames.back().zdata.end(), payload + 4, payload + clen);
            }
        } else if (std::memcmp(type, "IEND", 4) == 0) {
            break;
        }
        pos += clen + 4;
    }

    if (w == 0 || h == 0 || w > 16384 || h > 16384 ||
        static_cast<uint64_t>(w) * h > 67108864ULL) return false;

    // Static PNG or invalid APNG sequence -> decode default IDAT as single frame
    if (!has_actl || num_frames <= 1u || raw_frames.size() <= 1u || !seq_ok) {
        ImageRgba img;
        if (!png_detail::decode_png_raw_frame(default_idat.data(), default_idat.size(),
                                              w, h, depth, ctype, interlace, plte, trns, img))
            return false;
        out_frames.push_back({std::move(img), 0u});
        out_loop_count = 0u;
        return true;
    }

    const size_t canvas_bytes = static_cast<size_t>(w) * h * 4u;
    constexpr size_t kMaxFrameCap = 4096u;
    constexpr size_t kMaxTotalBytes = 256u * 1024u * 1024u;
    const size_t frame_limit = (max_frames > 0u) ? max_frames : kMaxFrameCap;

    std::vector<uint8_t> canvas(canvas_bytes, 0);
    std::vector<uint8_t> prev_canvas;

    for (size_t fi = 0; fi < raw_frames.size(); ++fi) {
        const RawApngFrame& rf = raw_frames[fi];
        if (rf.fw == 0 || rf.fh == 0 || rf.fx > w || rf.fy > h ||
            rf.fw > w - rf.fx || rf.fh > h - rf.fy || rf.zdata.empty()) {
            break;
        }

        ImageRgba sub;
        if (!png_detail::decode_png_raw_frame(rf.zdata.data(), rf.zdata.size(),
                                              rf.fw, rf.fh, depth, ctype, interlace, plte, trns, sub)) {
            break;
        }

        uint8_t dispose = rf.dispose_op;
        // W3C APNG spec: APNG_DISPOSE_OP_PREVIOUS on first frame acts as APNG_DISPOSE_OP_BACKGROUND
        if (fi == 0u && dispose == 2u) dispose = 1u;

        if (dispose == 2u) {
            prev_canvas = canvas;
        }

        for (uint32_t y = 0; y < rf.fh; ++y) {
            uint8_t* drow = canvas.data() + (static_cast<size_t>(rf.fy + y) * w + rf.fx) * 4u;
            const uint8_t* srow = sub.rgba.data() + static_cast<size_t>(y) * rf.fw * 4u;
            if (rf.blend_op == 0u) {
                // APNG_BLEND_OP_SOURCE: direct overwrite
                std::memcpy(drow, srow, static_cast<size_t>(rf.fw) * 4u);
            } else {
                // APNG_BLEND_OP_OVER: Porter-Duff SRC_OVER straight alpha blending
                for (uint32_t x = 0; x < rf.fw; ++x) {
                    png_detail::blend_over_rgba(drow + static_cast<size_t>(x) * 4u,
                                                srow + static_cast<size_t>(x) * 4u);
                }
            }
        }

        uint32_t den = (rf.delay_den == 0u) ? 100u : static_cast<uint32_t>(rf.delay_den);
        uint32_t delay_ms = static_cast<uint32_t>(
            (static_cast<uint64_t>(rf.delay_num) * 1000ULL + den / 2u) / den);
        if (delay_ms < 10u) delay_ms = 10u;

        PngFrame pf;
        pf.image.width = static_cast<int>(w);
        pf.image.height = static_cast<int>(h);
        pf.image.rgba = canvas;
        pf.delay_ms = delay_ms;
        out_frames.push_back(std::move(pf));

        if (out_frames.size() >= frame_limit) break;
        if (canvas_bytes > 0 && (out_frames.size() + 1u) > kMaxTotalBytes / canvas_bytes) break;

        if (dispose == 1u) {
            // APNG_DISPOSE_OP_BACKGROUND: clear frame rectangle to transparent black
            for (uint32_t y = 0; y < rf.fh; ++y) {
                std::memset(canvas.data() + (static_cast<size_t>(rf.fy + y) * w + rf.fx) * 4u,
                            0, static_cast<size_t>(rf.fw) * 4u);
            }
        } else if (dispose == 2u) {
            // APNG_DISPOSE_OP_PREVIOUS: restore canvas prior to this frame
            if (prev_canvas.size() == canvas.size()) {
                canvas.swap(prev_canvas);
            }
        }
    }

    if (out_frames.empty()) {
        // Fallback to static default IDAT if animation chunks were malformed
        ImageRgba img;
        if (!png_detail::decode_png_raw_frame(default_idat.data(), default_idat.size(),
                                              w, h, depth, ctype, interlace, plte, trns, img))
            return false;
        out_frames.push_back({std::move(img), 0u});
        out_loop_count = 0u;
        return true;
    }

    out_loop_count = num_plays;
    return true;
}

// Dependency-free PNG encoder (RFC 1950 zlib stored blocks + Sub filter; round-trips with every PNG decoder).
inline bool encode_png_rgba(int w, int h, const uint8_t* rgba, std::vector<uint8_t>& out) {
    if (w <= 0 || h <= 0 || !rgba || static_cast<uint64_t>(w) * static_cast<uint64_t>(h) > 64ULL * 1024u * 1024u)
        return false;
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
