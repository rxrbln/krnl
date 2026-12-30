// Dependency-free, big-endian-safe GIF87a/GIF89a decoder (LZW + transparency + interlace)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "common/image_png.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace usr {

inline bool decode_gif(const uint8_t* data, size_t len, ImageRgba& out) {
    if (!data || len < 14) return false;
    if (std::memcmp(data, "GIF87a", 6) != 0 && std::memcmp(data, "GIF89a", 6) != 0) return false;

    const uint16_t w = abi::rd_le16(data + 6);
    const uint16_t h = abi::rd_le16(data + 8);
    if (w == 0 || h == 0 || w > 16384 || h > 16384) return false;

    const uint8_t packed = data[10];
    size_t pos = 13;
    const uint8_t* gct = nullptr;
    size_t gct_entries = 0;
    if (packed & 0x80u) {
        gct_entries = size_t{1} << ((packed & 7u) + 1u);
        if (pos + gct_entries * 3u > len) return false;
        gct = data + pos;
        pos += gct_entries * 3u;
    }

    int trans_index = -1;
    while (pos < len) {
        uint8_t intro = data[pos++];
        if (intro == 0x3B) break; // Trailer
        if (intro == 0x21) { // Extension
            if (pos >= len) return false;
            uint8_t label = data[pos++];
            if (label == 0xF9 && pos + 5 <= len && data[pos] == 4) { // GCE
                uint8_t gflags = data[pos + 1];
                trans_index = (gflags & 1u) ? static_cast<int>(data[pos + 4]) : -1;
            }
            while (pos < len) {
                uint8_t bsz = data[pos++];
                if (bsz == 0) break;
                if (pos + bsz > len) return false;
                pos += bsz;
            }
            continue;
        }
        if (intro != 0x2C) continue; // Wait for Image Descriptor
        if (pos + 9 > len) return false;

        uint16_t ix = abi::rd_le16(data + pos);
        uint16_t iy = abi::rd_le16(data + pos + 2);
        uint16_t iw = abi::rd_le16(data + pos + 4);
        uint16_t ih = abi::rd_le16(data + pos + 6);
        uint8_t  ip = data[pos + 8];
        pos += 9;
        if (iw == 0 || ih == 0 || static_cast<uint64_t>(iw) * ih > 16384ULL * 16384ULL ||
            static_cast<uint64_t>(w) * h > 16384ULL * 16384ULL) return false;

        const uint8_t* ct = gct;
        size_t ct_entries = gct_entries;
        if (ip & 0x80u) {
            ct_entries = size_t{1} << ((ip & 7u) + 1u);
            if (pos + ct_entries * 3u > len) return false;
            ct = data + pos;
            pos += ct_entries * 3u;
        }
        if (!ct || pos >= len) return false;

        uint8_t min_code = data[pos++];
        if (min_code < 2 || min_code > 11) return false;

        // Collect LZW sub-blocks
        std::vector<uint8_t> lzw;
        while (pos < len) {
            uint8_t bsz = data[pos++];
            if (bsz == 0) break;
            if (pos + bsz > len) return false;
            lzw.insert(lzw.end(), data + pos, data + pos + bsz);
            pos += bsz;
        }

        // LZW decode
        const int clear_code = 1 << min_code;
        const int eoi_code = clear_code + 1;
        int code_size = min_code + 1;
        int next_code = eoi_code + 1;
        int prefix[4096]{};
        uint8_t suffix[4096]{};
        uint8_t stack[4096]{};
        for (int i = 0; i < clear_code; ++i) { prefix[i] = -1; suffix[i] = static_cast<uint8_t>(i); }

        std::vector<uint8_t> indices;
        indices.reserve(static_cast<size_t>(iw) * ih);

        uint32_t bitbuf = 0;
        int bitcnt = 0;
        size_t lpos = 0;
        int prev_code = -1;
        uint8_t first_char = 0;

        while (indices.size() < static_cast<size_t>(iw) * ih) {
            while (bitcnt < code_size && lpos < lzw.size()) {
                bitbuf |= static_cast<uint32_t>(lzw[lpos++]) << bitcnt;
                bitcnt += 8;
            }
            if (bitcnt < code_size) break;
            int code = static_cast<int>(bitbuf & ((1u << code_size) - 1u));
            bitbuf >>= code_size;
            bitcnt -= code_size;

            if (code == clear_code) {
                code_size = min_code + 1;
                next_code = eoi_code + 1;
                prev_code = -1;
                continue;
            }
            if (code == eoi_code) break;

            int in_code = code;
            int sp = 0;
            if (code > next_code) break;
            if (code == next_code) {
                if (prev_code < 0) break;
                stack[sp++] = first_char;
                code = prev_code;
            }
            while (code >= clear_code && sp < 4095) {
                stack[sp++] = suffix[code];
                code = prefix[code];
                if (code < 0) break;
            }
            if (code < 0 || code >= clear_code) break;
            first_char = suffix[code];
            stack[sp++] = first_char;

            while (sp > 0 && indices.size() < static_cast<size_t>(iw) * ih)
                indices.push_back(stack[--sp]);

            if (prev_code >= 0 && next_code < 4096) {
                prefix[next_code] = prev_code;
                suffix[next_code] = first_char;
                ++next_code;
                if (next_code == (1 << code_size) && code_size < 12) ++code_size;
            }
            prev_code = in_code;
        }

        out.width = w;
        out.height = h;
        out.rgba.assign(static_cast<size_t>(w) * h * 4u, 0);

        const bool interlaced = (ip & 0x40u) != 0;
        static constexpr int kPassStart[4] = {0, 4, 2, 1};
        static constexpr int kPassStep[4]  = {8, 8, 4, 2};

        size_t src_row = 0;
        auto write_row = [&](int dy) {
            if (dy < 0 || dy >= h || src_row >= ih) return;
            for (int x = 0; x < iw; ++x) {
                int dx = ix + x;
                if (dx < 0 || dx >= w) continue;
                size_t si = src_row * iw + static_cast<size_t>(x);
                if (si >= indices.size()) break;
                uint8_t idx = indices[si];
                uint8_t* dst = out.rgba.data() + (static_cast<size_t>(dy) * w + static_cast<size_t>(dx)) * 4u;
                if (static_cast<int>(idx) == trans_index) {
                    dst[0] = dst[1] = dst[2] = dst[3] = 0;
                } else if (idx < ct_entries) {
                    dst[0] = ct[idx * 3 + 0];
                    dst[1] = ct[idx * 3 + 1];
                    dst[2] = ct[idx * 3 + 2];
                    dst[3] = 255;
                }
            }
            ++src_row;
        };

        if (!interlaced) {
            for (int y = 0; y < ih; ++y) write_row(iy + y);
        } else {
            for (int pass = 0; pass < 4; ++pass)
                for (int y = kPassStart[pass]; y < ih; y += kPassStep[pass])
                    write_row(iy + y);
        }
        return true; // first frame decoded
    }
    return false;
}

} // namespace usr
