// Dependency-free, big-endian-safe GIF87a/GIF89a multi-frame decoder (LZW + GCE + disposal + interlace)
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

struct GifFrame {
    ImageRgba image;
    uint32_t  delay_ms = 100;
};

inline bool decode_gif_frames(const uint8_t* data, size_t len,
                              std::vector<GifFrame>& out_frames,
                              uint32_t& out_loop_count,
                              size_t max_frames = 0u) {
    out_frames.clear();
    out_loop_count = 1u; // GIF89a without NETSCAPE2.0 plays once by default

    if (!data || len < 14) return false;
    if (std::memcmp(data, "GIF87a", 6) != 0 && std::memcmp(data, "GIF89a", 6) != 0) return false;

    const uint16_t w = abi::rd_le16(data + 6);
    const uint16_t h = abi::rd_le16(data + 8);
    if (w == 0 || h == 0 || w > 16384 || h > 16384 ||
        static_cast<uint64_t>(w) * h > 67108864ULL) return false;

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

    const size_t canvas_bytes = static_cast<size_t>(w) * h * 4u;
    constexpr size_t kMaxFrameCap = 4096u;
    constexpr size_t kMaxTotalBytes = 256u * 1024u * 1024u;
    const size_t frame_limit = (max_frames > 0u) ? max_frames : kMaxFrameCap;

    std::vector<uint8_t> canvas(canvas_bytes, 0);
    std::vector<uint8_t> prev_canvas;

    int trans_index = -1;
    uint8_t disposal = 0;
    uint32_t delay_ms = 100u;

    while (pos < len) {
        uint8_t intro = data[pos++];
        if (intro == 0x3B) break; // Trailer
        if (intro == 0x21) { // Extension
            if (pos >= len) break;
            uint8_t label = data[pos++];
            if (label == 0xF9) { // Graphic Control Extension
                if (pos + 5 <= len && data[pos] == 4) {
                    uint8_t gflags = data[pos + 1];
                    disposal = static_cast<uint8_t>((gflags >> 2) & 0x07u);
                    uint16_t delay_cs = abi::rd_le16(data + pos + 2);
                    // Browser standard: GIF delays < 20ms (0 or 1 centisecond) clamp to 100ms
                    delay_ms = (delay_cs < 2u) ? 100u : static_cast<uint32_t>(delay_cs) * 10u;
                    trans_index = (gflags & 0x01u) ? static_cast<int>(data[pos + 4]) : -1;
                }
                while (pos < len) {
                    uint8_t bsz = data[pos++];
                    if (bsz == 0) break;
                    if (pos + bsz > len) { pos = len; break; }
                    pos += bsz;
                }
            } else if (label == 0xFF) { // Application Extension
                bool is_netscape = false;
                if (pos < len) {
                    uint8_t app_sz = data[pos++];
                    if (pos + app_sz > len) { pos = len; break; }
                    if (app_sz == 11 &&
                        (std::memcmp(data + pos, "NETSCAPE2.0", 11) == 0 ||
                         std::memcmp(data + pos, "ANIMEXTS1.0", 11) == 0)) {
                        is_netscape = true;
                    }
                    pos += app_sz;
                }
                while (pos < len) {
                    uint8_t bsz = data[pos++];
                    if (bsz == 0) break;
                    if (pos + bsz > len) { pos = len; break; }
                    if (is_netscape && bsz >= 3 && data[pos] == 1u) {
                        out_loop_count = abi::rd_le16(data + pos + 1);
                    }
                    pos += bsz;
                }
            } else {
                while (pos < len) {
                    uint8_t bsz = data[pos++];
                    if (bsz == 0) break;
                    if (pos + bsz > len) { pos = len; break; }
                    pos += bsz;
                }
            }
            continue;
        }
        if (intro != 0x2C) continue; // Wait for Image Descriptor
        if (pos + 9 > len) break;

        uint16_t ix = abi::rd_le16(data + pos);
        uint16_t iy = abi::rd_le16(data + pos + 2);
        uint16_t iw = abi::rd_le16(data + pos + 4);
        uint16_t ih = abi::rd_le16(data + pos + 6);
        uint8_t  ip = data[pos + 8];
        pos += 9;
        if (iw == 0 || ih == 0 || static_cast<uint64_t>(iw) * ih > 67108864ULL) break;

        const uint8_t* ct = gct;
        size_t ct_entries = gct_entries;
        if (ip & 0x80u) {
            ct_entries = size_t{1} << ((ip & 7u) + 1u);
            if (pos + ct_entries * 3u > len) break;
            ct = data + pos;
            pos += ct_entries * 3u;
        }
        // A first frame without colors or data is there and transparent: "spacer" images are made that way
        if (pos >= len && !out_frames.empty()) break;
        const uint8_t min_code = pos < len ? data[pos++] : 0u;

        // Collect LZW sub-blocks
        std::vector<uint8_t> lzw;
        while (pos < len) {
            uint8_t bsz = data[pos++];
            if (bsz == 0) break;
            if (pos + bsz > len) { pos = len; break; }
            lzw.insert(lzw.end(), data + pos, data + pos + bsz);
            pos += bsz;
        }

        // LZW decode (GIF89a max min_code is 8)
        const int clear_code = 1 << (min_code <= 8 ? min_code : 0);
        const int eoi_code = clear_code + 1;
        const int first_size = min_code + 1;
        int code_size = first_size;
        int next_code = eoi_code + 1;
        int prefix[4096]{};
        uint8_t suffix[4096]{};
        uint8_t stack[4096]{};
        for (int i = 0; i < clear_code; ++i) { prefix[i] = -1; suffix[i] = static_cast<uint8_t>(i); }

        const size_t n_sub_px = static_cast<size_t>(iw) * ih;
        std::vector<uint8_t> indices;
        if (!lzw.empty()) indices.reserve(n_sub_px);

        uint32_t bitbuf = 0;
        int bitcnt = 0;
        size_t lpos = 0;
        int prev_code = -1;
        uint8_t first_char = 0;

        while (min_code >= 1 && min_code <= 8 && indices.size() < n_sub_px) {
            while (bitcnt < code_size && lpos < lzw.size()) {
                bitbuf |= static_cast<uint32_t>(lzw[lpos++]) << bitcnt;
                bitcnt += 8;
            }
            if (bitcnt < code_size) break;
            int code = static_cast<int>(bitbuf & ((1u << code_size) - 1u));
            bitbuf >>= code_size;
            bitcnt -= code_size;

            if (code == clear_code) {
                code_size = first_size;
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

            while (sp > 0 && indices.size() < n_sub_px)
                indices.push_back(stack[--sp]);

            if (prev_code >= 0 && next_code < 4096) {
                prefix[next_code] = prev_code;
                suffix[next_code] = first_char;
                ++next_code;
                if (next_code >= (1 << code_size) && code_size < 12) ++code_size;
            }
            prev_code = in_code;
        }

        // Save pre-frame canvas if disposal method is 3 (restore to previous)
        if (disposal == 3u) {
            prev_canvas = canvas;
        }

        const bool interlaced = (ip & 0x40u) != 0;
        static constexpr int kPassStart[4] = {0, 4, 2, 1};
        static constexpr int kPassStep[4]  = {8, 8, 4, 2};

        size_t src_row = 0;
        auto composite_row = [&](int dy) {
            if (dy < 0 || dy >= h || src_row >= ih) { ++src_row; return; }
            for (int x = 0; x < iw; ++x) {
                int dx = static_cast<int>(ix) + x;
                if (dx < 0 || dx >= w) continue;
                size_t si = src_row * iw + static_cast<size_t>(x);
                if (si >= indices.size()) break;
                uint8_t idx = indices[si];
                if (static_cast<int>(idx) == trans_index) continue; // preserve underlying canvas
                if (idx < ct_entries) {
                    uint8_t* dst = canvas.data() + (static_cast<size_t>(dy) * w + static_cast<size_t>(dx)) * 4u;
                    dst[0] = ct[idx * 3 + 0];
                    dst[1] = ct[idx * 3 + 1];
                    dst[2] = ct[idx * 3 + 2];
                    dst[3] = 255;
                }
            }
            ++src_row;
        };

        if (!interlaced) {
            for (int y = 0; y < ih; ++y) composite_row(static_cast<int>(iy) + y);
        } else {
            for (int pass = 0; pass < 4; ++pass)
                for (int y = kPassStart[pass]; y < ih; y += kPassStep[pass])
                    composite_row(static_cast<int>(iy) + y);
        }

        GifFrame frame;
        frame.image.width = w;
        frame.image.height = h;
        frame.image.rgba = canvas;
        frame.delay_ms = delay_ms;
        out_frames.push_back(std::move(frame));

        if (out_frames.size() >= frame_limit) break;
        if (canvas_bytes > 0 && (out_frames.size() + 1u) > kMaxTotalBytes / canvas_bytes) break;

        // Post-frame disposal for subsequent frames
        if (disposal == 2u) {
            // Restore sub-frame rectangle to transparent background
            int y0 = static_cast<int>(iy);
            int y1 = static_cast<int>(iy) + static_cast<int>(ih);
            int x0 = static_cast<int>(ix);
            int x1 = static_cast<int>(ix) + static_cast<int>(iw);
            if (x0 < 0) x0 = 0;
            if (y0 < 0) y0 = 0;
            if (x1 > w) x1 = w;
            if (y1 > h) y1 = h;
            for (int y = y0; y < y1; ++y) {
                if (x1 > x0) {
                    std::memset(canvas.data() + (static_cast<size_t>(y) * w + static_cast<size_t>(x0)) * 4u,
                                0, static_cast<size_t>(x1 - x0) * 4u);
                }
            }
        } else if (disposal == 3u) {
            if (prev_canvas.size() == canvas.size()) {
                canvas.swap(prev_canvas);
            }
        }

        // Reset GCE state for next frame
        trans_index = -1;
        disposal = 0;
        delay_ms = 100u;
    }

    return !out_frames.empty();
}

inline bool decode_gif(const uint8_t* data, size_t len, ImageRgba& out) {
    std::vector<GifFrame> frames;
    uint32_t loop_count = 0;
    if (!decode_gif_frames(data, len, frames, loop_count, 1u) || frames.empty()) return false;
    out = std::move(frames[0].image);
    return out.valid();
}

} // namespace usr
