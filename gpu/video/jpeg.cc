// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "jpeg.h"

namespace gpu::video {
namespace {
namespace jpeg {
struct Tables {
    unsigned quant = 0, dc = 0, ac = 0;

    bool quantization(const uint8_t* p, unsigned n) {
        if (!n || n % 65) return false;
        for (; n; n -= 65, p += 65) {
            if (p[0] > 3) return false; // 8-bit precision
            for (unsigned i = 1; i <= 64; ++i) if (!p[i]) return false;
            quant |= 1u << p[0];
        }
        return true;
    }

    bool huffman(const uint8_t* p, unsigned n) {
        if (!n) return false;
        while (n) {
            if (n < 17 || (p[0] & ~0x11u)) return false;
            const bool is_ac = p[0] & 0x10;
            unsigned count = 0, available = 1;
            for (unsigned i = 1; i <= 16; ++i) {
                available *= 2;
                if (p[i] >= available) return false; // reserve the all-ones code
                available -= p[i];
                count += p[i];
            }
            if (!count || count > n - 17 || count > (is_ac ? 162u : 12u)) return false;
            for (unsigned i = 0; i < count; ++i) {
                unsigned sym = p[17 + i];
                if (!is_ac && sym > 11) return false;
                if (is_ac && sym && sym != 0xf0 && (!(sym & 15) || (sym & 15) > 10)) return false;
            }
            (is_ac ? ac : dc) |= 1u << (p[0] & 1);
            n -= 17 + count;
            p += 17 + count;
        }
        return true;
    }
};

bool frame(const uint8_t* p, unsigned n, FrameInfo& h) {
    if (n < 6 || p[0] != 8 || (p[5] != 1 && p[5] != 3) || n != 6u + 3u * p[5]) return false;
    const unsigned w = abi::jpeg::word(p + 3), y = abi::jpeg::word(p + 1);
    if (w < 64 || y < 64 || w > max_width || y > max_height) return false;
    h.visible_width = w;
    h.visible_height = y;
    h.width = (w + 15) & ~15u;
    h.height = (y + 15) & ~15u;
    h.matrix = 6; // JFIF full-range BT.601
    h.full_range = true;
    if (p[5] == 1) {
        h.format = Format::Y8;
        return p[7] == 0x11;
    }
    // Check actual MCU geometry. Equal 1x2 factors signal 4:4:4 but
    // the Navi 23 engine completes without writing the image.
    if (p[10] != p[13] || p[6] == p[9] || p[6] == p[12] || p[9] == p[12]) return false;
    switch ((p[7] << 8) | p[10]) {
    case 0x1111: h.format = Format::YUV444; return true;
    case 0x1211: h.format = Format::YUV440; return !(y & 1);
    case 0x2212: // FFmpeg 4:2:2
    case 0x2111: h.format = Format::YUYV; return !(w & 1);
    case 0x2211: h.format = Format::NV12; return !((w | y) & 1);
    default: return false;
    }
}

bool scan(const uint8_t* sof, const uint8_t* p, unsigned n, const Tables& tables) {
    if (!sof || n != 4u + 2u * sof[5] || p[0] != sof[5]) return false;
    for (unsigned i = 0; i < p[0]; ++i) {
        if (sof[6 + 3*i] != p[1 + 2*i]) return false;
        unsigned q = sof[8 + 3*i], ht = p[2 + 2*i];
        if (q > 3 || (ht & ~0x11u) || !(tables.quant & (1u << q)) ||
            !(tables.dc & (1u << (ht >> 4))) || !(tables.ac & (1u << (ht & 1)))) return false;
    }
    return !p[n-3] && p[n-2] == 63 && !p[n-1];
}
} // namespace jpeg
} // namespace

bool parse_jpeg(const uint8_t* data, uint32_t size, FrameInfo& out) {
    if (!data || size > max_access_unit || size < 2 || abi::jpeg::word(data) != 0xffd8) return false;
    FrameInfo h{};
    unsigned pos = 2;
    jpeg::Tables tables{};
    abi::jpeg::Segment s{};
    const uint8_t* sof = nullptr;
    bool restart = false;
    while (abi::jpeg::next(data, size, pos, s)) {
        const auto* p = s.payload;
        const unsigned n = s.length;
        switch (s.marker) {
        case 0xc0:
            if (sof || !jpeg::frame(p, n, h)) return false;
            sof = p;
            break;
        case 0xc4:
            if (!tables.huffman(p, n)) return false;
            break;
        case 0xdb:
            if (!tables.quantization(p, n)) return false;
            break;
        case 0xdd:
            if (n != 2) return false;
            restart = abi::jpeg::word(p) != 0;
            break;
        case 0xda:
            if (!jpeg::scan(sof, p, n, tables) || abi::jpeg::scan_end(data, size, pos, restart) != size)
                return false;
            out = h;
            return true;
        default:
            if (s.marker != 0xfe && (s.marker < 0xe0 || s.marker > 0xef)) return false;
            // Adobe transform 0 carries RGB/CMYK, not YCbCr.
            if (s.marker == 0xee && n >= 12 && !__builtin_memcmp(p, "Adobe", 5) && p[11] != 1) return false;
        }
    }
    return false;
}
} // namespace gpu::video
