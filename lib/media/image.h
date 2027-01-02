// Generic shared image prober, decoder, and encoder (PNG, JPEG, JXL, GIF, WebP, BMP, PNM, QOI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/types.h"

#include "common/image_gif.h"
#include "common/image_jpeg.h"
#include "common/image_jxl.h"
#include "common/image_png.h"
#include "common/image_webp.h"

#include <cstring>

namespace media {

struct ImageInfo {
    CodecId  codec = CodecId::Unknown;
    uint32_t width = 0;
    uint32_t height = 0;
    bool     has_alpha = false;
};

inline CodecId detect_image_codec(const uint8_t* data, size_t len) {
    if (!data || len < 2) return CodecId::Unknown;
    if (len >= 8 && data[0] == 0x89 && data[1] == 'P' && data[2] == 'N' && data[3] == 'G' &&
        data[4] == 0x0D && data[5] == 0x0A && data[6] == 0x1A && data[7] == 0x0A)
        return CodecId::Png;
    if (len >= 3 && data[0] == 0xFF && data[1] == 0xD8 && data[2] == 0xFF)
        return CodecId::Jpeg;
    if (len >= 12 && std::memcmp(data, "RIFF", 4) == 0 && std::memcmp(data + 8, "WEBP", 4) == 0)
        return CodecId::Webp;
    if (len >= 6 && (std::memcmp(data, "GIF87a", 6) == 0 || std::memcmp(data, "GIF89a", 6) == 0))
        return CodecId::Gif;
    if ((len >= 2 && data[0] == 0xFF && data[1] == 0x0A) ||
        (len >= 12 && data[0] == 0 && data[1] == 0 && data[2] == 0 && data[3] == 0x0C &&
         std::memcmp(data + 4, "JXL ", 4) == 0))
        return CodecId::Jxl;
    if (len >= 14 && std::memcmp(data, "qoif", 4) == 0)
        return CodecId::Qoi;
    if (len >= 26 && data[0] == 'B' && data[1] == 'M')
        return CodecId::Bmp;
    if (len >= 7 && data[0] == 'P' && (data[1] == '5' || data[1] == '6'))
        return CodecId::Pnm;
    return CodecId::Unknown;
}

// Fast header-only probe without allocating or decoding pixels.
inline bool probe_image(const uint8_t* data, size_t len, ImageInfo& out) {
    out = ImageInfo{};
    CodecId c = detect_image_codec(data, len);
    out.codec = c;
    switch (c) {
    case CodecId::Png:
        if (len < 29 || std::memcmp(data + 12, "IHDR", 4) != 0) return false;
        out.width = abi::rd_be32(data + 16);
        out.height = abi::rd_be32(data + 20);
        out.has_alpha = (data[25] == 4 || data[25] == 6);
        return out.width > 0 && out.height > 0;

    case CodecId::Gif:
        if (len < 10) return false;
        out.width = abi::rd_le16(data + 6);
        out.height = abi::rd_le16(data + 8);
        out.has_alpha = true;
        return out.width > 0 && out.height > 0;

    case CodecId::Bmp: {
        if (len < 26) return false;
        const uint32_t dib_sz = abi::rd_le32(data + 14);
        if (dib_sz < 40u) return false;
        int32_t w = static_cast<int32_t>(abi::rd_le32(data + 18));
        int32_t h = static_cast<int32_t>(abi::rd_le32(data + 22));
        if (w <= 0 || h == 0 || h == INT32_MIN) return false;
        out.width = static_cast<uint32_t>(w);
        out.height = static_cast<uint32_t>(h < 0 ? -h : h);
        out.has_alpha = (len >= 30 && abi::rd_le16(data + 28) == 32);
        return true;
    }

    case CodecId::Qoi:
        if (len < 14) return false;
        out.width = abi::rd_be32(data + 4);
        out.height = abi::rd_be32(data + 8);
        out.has_alpha = (data[12] == 4);
        return out.width > 0 && out.height > 0;

    case CodecId::Webp:
        if (len < 25) return false;
        if (std::memcmp(data + 12, "VP8X", 4) == 0 && len >= 30) {
            out.width = 1u + (static_cast<uint32_t>(data[24]) | (static_cast<uint32_t>(data[25]) << 8) | (static_cast<uint32_t>(data[26]) << 16));
            out.height = 1u + (static_cast<uint32_t>(data[27]) | (static_cast<uint32_t>(data[28]) << 8) | (static_cast<uint32_t>(data[29]) << 16));
            out.has_alpha = (data[20] & 0x10u) != 0;
            return true;
        }
        if (std::memcmp(data + 12, "VP8 ", 4) == 0 && len >= 30 &&
            data[23] == 0x9D && data[24] == 0x01 && data[25] == 0x2A) {
            out.width = abi::rd_le16(data + 26) & 0x3FFFu;
            out.height = abi::rd_le16(data + 28) & 0x3FFFu;
            out.has_alpha = false;
            return out.width > 0 && out.height > 0;
        }
        if (std::memcmp(data + 12, "VP8L", 4) == 0 && len >= 25 && data[20] == 0x2F) {
            uint32_t bits = abi::rd_le32(data + 21);
            out.width = (bits & 0x3FFFu) + 1u;
            out.height = ((bits >> 14) & 0x3FFFu) + 1u;
            out.has_alpha = ((bits >> 28) & 1u) != 0;
            return true;
        }
        return false;

    case CodecId::Jpeg: {
        size_t p = 2;
        while (p + 4 <= len) {
            if (data[p] != 0xFF) return false;
            while (p < len && data[p] == 0xFF) ++p;
            if (p >= len) return false;
            uint8_t m = data[p++];
            if (m == 0xD9 || m == 0xDA) break;
            if (m == 0xD8 || (m >= 0xD0 && m <= 0xD7) || m == 0x01) continue;
            if (p + 2 > len) return false;
            uint16_t seg = abi::rd_be16(data + p);
            if (seg < 2 || p + seg > len) return false;
            if ((m >= 0xC0 && m <= 0xC3) || (m >= 0xC5 && m <= 0xC7) ||
                (m >= 0xC9 && m <= 0xCB) || (m >= 0xCD && m <= 0xCF)) {
                if (seg < 7) return false;
                out.height = abi::rd_be16(data + p + 3);
                out.width = abi::rd_be16(data + p + 5);
                out.has_alpha = false;
                return out.width > 0 && out.height > 0;
            }
            p += seg;
        }
        return false;
    }

    case CodecId::Pnm: {
        size_t p = 2;
        auto next_int = [&]() -> int {
            while (p < len) {
                if (data[p] == '#') { while (p < len && data[p] != '\n') ++p; }
                else if (data[p] <= ' ') ++p;
                else break;
            }
            uint64_t v = 0;
            bool any = false;
            while (p < len && data[p] >= '0' && data[p] <= '9') {
                any = true;
                v = v * 10u + static_cast<uint64_t>(data[p++] - '0');
                if (v > 1000000u) return -1;
            }
            return any ? static_cast<int>(v) : -1;
        };
        int w = next_int(), h = next_int(), mv = next_int();
        if (w <= 0 || h <= 0 || mv <= 0) return false;
        out.width = static_cast<uint32_t>(w);
        out.height = static_cast<uint32_t>(h);
        out.has_alpha = false;
        return true;
    }

    case CodecId::Jxl: {
        usr::JxlInfo ji{};
        if (!usr::probe_jxl(data, len, ji)) return false;
        out.width = ji.width;
        out.height = ji.height;
        out.has_alpha = ji.has_alpha;
        return out.width > 0 && out.height > 0;
    }

    default:
        return false;
    }
}

inline bool decode_bmp(const uint8_t* data, size_t len, ImageFrame& out) {
    if (!data || len < 54 || data[0] != 'B' || data[1] != 'M') return false;
    uint32_t dib_sz = abi::rd_le32(data + 14);
    if (dib_sz < 40u) return false;
    uint32_t off = abi::rd_le32(data + 10);
    int32_t w = static_cast<int32_t>(abi::rd_le32(data + 18));
    int32_t h_raw = static_cast<int32_t>(abi::rd_le32(data + 22));
    uint16_t bpp = abi::rd_le16(data + 28);
    uint32_t comp = abi::rd_le32(data + 30);
    if (w <= 0 || h_raw == 0 || h_raw == INT32_MIN || (bpp != 24 && bpp != 32) || comp != 0) return false;
    bool top_down = h_raw < 0;
    uint32_t h = static_cast<uint32_t>(top_down ? -h_raw : h_raw);
    uint32_t uw = static_cast<uint32_t>(w);
    if (uw > 16384 || h > 16384 || static_cast<uint64_t>(uw) * h > 64ULL * 1024u * 1024u) return false;
    size_t row_bytes = ((static_cast<size_t>(uw) * (bpp / 8u) + 3u) & ~size_t{3});
    if (off > len || row_bytes * h > len - off) return false;

    out.width = uw;
    out.height = h;
    out.format = PixelFormat::Rgba8;
    out.pixels.resize(static_cast<size_t>(uw) * h * 4);
    for (uint32_t y = 0; y < h; ++y) {
        uint32_t sy = top_down ? y : (h - 1u - y);
        const uint8_t* s = data + off + static_cast<size_t>(sy) * row_bytes;
        uint8_t* d = out.pixels.data() + static_cast<size_t>(y) * uw * 4;
        for (uint32_t x = 0; x < uw; ++x) {
            d[0] = s[2];
            d[1] = s[1];
            d[2] = s[0];
            d[3] = (bpp == 32) ? s[3] : 255;
            s += bpp / 8u;
            d += 4;
        }
    }
    return true;
}

inline bool decode_pnm(const uint8_t* data, size_t len, ImageFrame& out) {
    if (!data || len < 7 || data[0] != 'P' || (data[1] != '5' && data[1] != '6')) return false;
    const bool gray = (data[1] == '5');
    size_t p = 2;
    auto next_int = [&]() -> int {
        while (p < len) {
            if (data[p] == '#') { while (p < len && data[p] != '\n') ++p; }
            else if (data[p] <= ' ') ++p;
            else break;
        }
        uint64_t v = 0;
        bool any = false;
        while (p < len && data[p] >= '0' && data[p] <= '9') {
            any = true;
            v = v * 10u + static_cast<uint64_t>(data[p++] - '0');
            if (v > 1000000u) return -1;
        }
        return any ? static_cast<int>(v) : -1;
    };
    int w = next_int(), h = next_int(), maxv = next_int();
    if (w <= 0 || h <= 0 || maxv != 255 || w > 16384 || h > 16384 ||
        static_cast<uint64_t>(w) * static_cast<uint64_t>(h) > 64ULL * 1024u * 1024u ||
        p >= len || data[p] > ' ')
        return false;
    ++p; // single whitespace delimiter
    const size_t n_px = static_cast<size_t>(w) * static_cast<size_t>(h);
    const size_t need = n_px * (gray ? 1u : 3u);
    if (need > len - p) return false;

    out.width = static_cast<uint32_t>(w);
    out.height = static_cast<uint32_t>(h);
    out.format = PixelFormat::Rgba8;
    out.pixels.resize(n_px * 4);
    for (size_t i = 0; i < n_px; ++i) {
        if (gray) {
            uint8_t g = data[p + i];
            out.pixels[i * 4 + 0] = g;
            out.pixels[i * 4 + 1] = g;
            out.pixels[i * 4 + 2] = g;
            out.pixels[i * 4 + 3] = 255;
        } else {
            out.pixels[i * 4 + 0] = data[p + i * 3 + 0];
            out.pixels[i * 4 + 1] = data[p + i * 3 + 1];
            out.pixels[i * 4 + 2] = data[p + i * 3 + 2];
            out.pixels[i * 4 + 3] = 255;
        }
    }
    return true;
}

// Quite OK Image (QOI) lossless codec: fast, minimal, big-endian wire format.
inline bool decode_qoi(const uint8_t* data, size_t len, ImageFrame& out) {
    if (!data || len < 22 || std::memcmp(data, "qoif", 4) != 0) return false;
    static constexpr uint8_t kEnd[8] = {0, 0, 0, 0, 0, 0, 0, 1};
    if (std::memcmp(data + len - 8, kEnd, 8) != 0) return false;
    uint32_t w = abi::rd_be32(data + 4);
    uint32_t h = abi::rd_be32(data + 8);
    uint8_t channels = data[12];
    if (w == 0 || h == 0 || w > 16384 || h > 16384 ||
        static_cast<uint64_t>(w) * h > 64ULL * 1024u * 1024u ||
        (channels != 3 && channels != 4))
        return false;

    const size_t n_px = static_cast<size_t>(w) * h;
    out.width = w;
    out.height = h;
    out.format = PixelFormat::Rgba8;
    out.pixels.resize(n_px * 4);

    uint8_t index[64][4]{};
    uint8_t px[4] = {0, 0, 0, 255};
    size_t p = 14;
    const size_t end = len - 8;
    int run = 0;

    for (size_t i = 0; i < n_px; ++i) {
        if (run > 0) {
            --run;
        } else {
            if (p >= end) return false;
            uint8_t b1 = data[p++];
            bool update_idx = true;
            if (b1 == 0xFE) {
                if (p + 3 > end) return false;
                px[0] = data[p++]; px[1] = data[p++]; px[2] = data[p++];
            } else if (b1 == 0xFF) {
                if (p + 4 > end) return false;
                px[0] = data[p++]; px[1] = data[p++]; px[2] = data[p++]; px[3] = data[p++];
            } else if ((b1 & 0xC0u) == 0x00u) {
                std::memcpy(px, index[b1], 4);
                update_idx = false;
            } else if ((b1 & 0xC0u) == 0x40u) {
                px[0] = static_cast<uint8_t>(px[0] + ((b1 >> 4) & 3) - 2);
                px[1] = static_cast<uint8_t>(px[1] + ((b1 >> 2) & 3) - 2);
                px[2] = static_cast<uint8_t>(px[2] + (b1 & 3) - 2);
            } else if ((b1 & 0xC0u) == 0x80u) {
                if (p >= end) return false;
                uint8_t b2 = data[p++];
                int vg = (b1 & 0x3F) - 32;
                px[0] = static_cast<uint8_t>(px[0] + vg - 8 + ((b2 >> 4) & 0x0F));
                px[1] = static_cast<uint8_t>(px[1] + vg);
                px[2] = static_cast<uint8_t>(px[2] + vg - 8 + (b2 & 0x0F));
            } else {
                run = (b1 & 0x3F);
                update_idx = false;
            }
            if (update_idx) {
                unsigned hidx = (static_cast<unsigned>(px[0]) * 3u +
                                 static_cast<unsigned>(px[1]) * 5u +
                                 static_cast<unsigned>(px[2]) * 7u +
                                 static_cast<unsigned>(px[3]) * 11u) & 63u;
                std::memcpy(index[hidx], px, 4);
            }
        }
        std::memcpy(out.pixels.data() + i * 4, px, 4);
    }
    return true;
}

inline bool encode_qoi(const uint8_t* rgba, uint32_t width, uint32_t height, std::vector<uint8_t>& out) {
    if (!rgba || width == 0 || height == 0 || width > 16384 || height > 16384) return false;
    const size_t n_px = static_cast<size_t>(width) * height;
    out.clear();
    out.reserve(14 + n_px * 2 + 8);

    uint8_t hdr[14] = {'q', 'o', 'i', 'f', 0, 0, 0, 0, 0, 0, 0, 0, 4, 0};
    abi::wr_be32(hdr + 4, width);
    abi::wr_be32(hdr + 8, height);
    out.insert(out.end(), hdr, hdr + 14);

    uint8_t index[64][4]{};
    uint8_t prev[4] = {0, 0, 0, 255};
    int run = 0;

    for (size_t i = 0; i < n_px; ++i) {
        const uint8_t* px = rgba + i * 4;
        if (std::memcmp(px, prev, 4) == 0) {
            ++run;
            if (run == 62 || i + 1 == n_px) {
                out.push_back(static_cast<uint8_t>(0xC0u | (run - 1)));
                run = 0;
            }
        } else {
            if (run > 0) {
                out.push_back(static_cast<uint8_t>(0xC0u | (run - 1)));
                run = 0;
            }
            unsigned hidx = (static_cast<unsigned>(px[0]) * 3u +
                             static_cast<unsigned>(px[1]) * 5u +
                             static_cast<unsigned>(px[2]) * 7u +
                             static_cast<unsigned>(px[3]) * 11u) & 63u;
            if (std::memcmp(index[hidx], px, 4) == 0) {
                out.push_back(static_cast<uint8_t>(hidx));
            } else {
                std::memcpy(index[hidx], px, 4);
                if (px[3] == prev[3]) {
                    int8_t vr = static_cast<int8_t>(px[0] - prev[0]);
                    int8_t vg = static_cast<int8_t>(px[1] - prev[1]);
                    int8_t vb = static_cast<int8_t>(px[2] - prev[2]);
                    int8_t vgr = static_cast<int8_t>(vr - vg);
                    int8_t vgb = static_cast<int8_t>(vb - vg);
                    if (vr > -3 && vr < 2 && vg > -3 && vg < 2 && vb > -3 && vb < 2) {
                        out.push_back(static_cast<uint8_t>(0x40u | ((vr + 2) << 4) | ((vg + 2) << 2) | (vb + 2)));
                    } else if (vgr > -9 && vgr < 8 && vg > -33 && vg < 32 && vgb > -9 && vgb < 8) {
                        out.push_back(static_cast<uint8_t>(0x80u | (vg + 32)));
                        out.push_back(static_cast<uint8_t>(((vgr + 8) << 4) | (vgb + 8)));
                    } else {
                        out.push_back(0xFE);
                        out.push_back(px[0]); out.push_back(px[1]); out.push_back(px[2]);
                    }
                } else {
                    out.push_back(0xFF);
                    out.push_back(px[0]); out.push_back(px[1]); out.push_back(px[2]); out.push_back(px[3]);
                }
            }
            std::memcpy(prev, px, 4);
        }
    }
    static const uint8_t kEnd[8] = {0, 0, 0, 0, 0, 0, 0, 1};
    out.insert(out.end(), kEnd, kEnd + 8);
    return true;
}

inline bool decode_image(const uint8_t* data, size_t len, ImageFrame& out, CodecId* detected = nullptr) {
    CodecId c = detect_image_codec(data, len);
    if (detected) *detected = c;

    auto from_usr = [&](const usr::ImageRgba& tmp) -> bool {
        if (!tmp.valid()) return false;
        out.width = static_cast<uint32_t>(tmp.width);
        out.height = static_cast<uint32_t>(tmp.height);
        out.format = PixelFormat::Rgba8;
        out.pixels = tmp.rgba;
        return true;
    };

    switch (c) {
    case CodecId::Png:  { usr::ImageRgba t; return usr::decode_png(data, len, t)  && from_usr(t); }
    case CodecId::Jpeg: { usr::ImageRgba t; return usr::decode_jpeg(data, len, t) && from_usr(t); }
    case CodecId::Jxl:  { usr::ImageRgba t; return usr::decode_jxl(data, len, t)  && from_usr(t); }
    case CodecId::Gif:  { usr::ImageRgba t; return usr::decode_gif(data, len, t)  && from_usr(t); }
    case CodecId::Webp: { usr::ImageRgba t; return usr::decode_webp(data, len, t) && from_usr(t); }
    case CodecId::Bmp:  return decode_bmp(data, len, out);
    case CodecId::Pnm:  return decode_pnm(data, len, out);
    case CodecId::Qoi:  return decode_qoi(data, len, out);
    default:            return false;
    }
}

} // namespace media
