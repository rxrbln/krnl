// Cirrus Logic CL-GD5446 / 543x VGA/SVGA, BitBLT, and 64x64 Cursor emulator
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/cirrus-gd5446/cirrus_regs.h"
#include "drivers/common/vga_io.h"
#include <stdint.h>
#include <string.h>
#include <vector>

namespace cirrus_emu {

using namespace fb::cirrus;

struct CirrusEmu {
    std::vector<uint8_t> vram;
    uint8_t sr[64]{};
    uint8_t gr[64]{};
    uint8_t cr[64]{};
    uint8_t ar[32]{};
    uint8_t dac[256 * 3]{};
    uint8_t cursor_dac[16 * 3]{};
    uint8_t misc = 0u;
    uint8_t pel_mask = 0xFFu;
    uint8_t hidden_dac = 0u;
    uint8_t hdr_count = 0u;
    uint8_t sr_idx = 0, gr_idx = 0, cr_idx = 0, ar_idx = 0;
    bool ar_flipflop = false;
    uint16_t dac_widx = 0, dac_sub = 0;
    uint32_t vretrace_polls = 0;

    // Decoded hardware cursor position (including low 3 bits from SR index)
    uint32_t hw_cursor_x = 0;
    uint32_t hw_cursor_y = 0;

    // Active CPU-to-video BitBLT state
    bool cputovideo_active = false;
    uint32_t c2v_dst = 0, c2v_dst_pitch = 0, c2v_width_bytes = 0, c2v_height = 0;
    uint32_t c2v_cpp = 4, c2v_fg = 0, c2v_bg = 0;
    uint32_t c2v_row_bytes = 0, c2v_cur_y = 0;
    std::vector<uint8_t> c2v_line;

    // Counters
    uint32_t solidfills = 0;
    uint32_t copies_fwd = 0;
    uint32_t copies_bwd = 0;
    uint32_t monos = 0;

    explicit CirrusEmu(size_t vram_bytes = 4u << 20) : vram(vram_bytes, 0u) {
        sr[kSrScratch3] = (vram_bytes >= (4u << 20)) ? 0x04u : 0x03u;
        sr[kSrDramCtrl] = (vram_bytes >= (4u << 20)) ? 0x98u : 0x18u;
    }

    uint32_t fg_color(uint32_t cpp) const {
        uint32_t c = gr[kGrFgColor0];
        if (cpp >= 2u) c |= uint32_t{gr[kGrFgColor1]} << 8;
        if (cpp >= 3u) c |= uint32_t{gr[kGrFgColor2]} << 16;
        if (cpp >= 4u) c |= uint32_t{gr[kGrFgColor3]} << 24;
        return c;
    }

    uint32_t bg_color(uint32_t cpp) const {
        uint32_t c = gr[kGrBgColor0];
        if (cpp >= 2u) c |= uint32_t{gr[kGrBgColor1]} << 8;
        if (cpp >= 3u) c |= uint32_t{gr[kGrBgColor2]} << 16;
        if (cpp >= 4u) c |= uint32_t{gr[kGrBgColor3]} << 24;
        return c;
    }

    void write_pixel(uint32_t addr, uint32_t cpp, uint32_t val) {
        if (addr + cpp > vram.size()) return;
        for (uint32_t i = 0; i < cpp; ++i)
            vram[addr + i] = static_cast<uint8_t>((val >> (i * 8u)) & 0xFFu);
    }

    void blt_start() {
        const uint32_t w_bytes = (uint32_t{gr[kGrBltWidthLo]} | (uint32_t{gr[kGrBltWidthHi]} << 8)) + 1u;
        const uint32_t h = (uint32_t{gr[kGrBltHeightLo]} | (uint32_t{gr[kGrBltHeightHi]} << 8)) + 1u;
        const uint32_t dst_pitch = uint32_t{gr[kGrBltDstPitchLo]} | (uint32_t{gr[kGrBltDstPitchHi]} << 8);
        const uint32_t src_pitch = uint32_t{gr[kGrBltSrcPitchLo]} | (uint32_t{gr[kGrBltSrcPitchHi]} << 8);
        const uint32_t dst_addr = uint32_t{gr[kGrBltDstAddr0]} | (uint32_t{gr[kGrBltDstAddr1]} << 8) |
                                  (uint32_t{gr[kGrBltDstAddr2]} << 16);
        const uint32_t src_addr = uint32_t{gr[kGrBltSrcAddr0]} | (uint32_t{gr[kGrBltSrcAddr1]} << 8) |
                                  (uint32_t{gr[kGrBltSrcAddr2]} << 16);
        const uint8_t mode = gr[kGrBltMode];
        const uint8_t rop = gr[kGrBltRop];
        const uint8_t ext = gr[kGrBltModeExt];
        const uint32_t cpp = ((mode >> 4) & 3u) + 1u;

        if (rop != kBltRopSrc) return;

        // 1. Solid fill
        if ((ext & kBltExtSolidFill) &&
            (mode & (kBltModePatternCopy | kBltModeColorExpand)) == (kBltModePatternCopy | kBltModeColorExpand)) {
            const uint32_t fg = fg_color(cpp);
            const uint32_t w_px = w_bytes / cpp;
            for (uint32_t y = 0; y < h; ++y) {
                for (uint32_t x = 0; x < w_px; ++x) {
                    write_pixel(dst_addr + y * dst_pitch + x * cpp, cpp, fg);
                }
            }
            ++solidfills;
            gr[kGrBltStatus] &= static_cast<uint8_t>(~(kBltStatusBusy | kBltStatusStart));
            return;
        }

        // 2. CPU-to-video mono color expansion
        if ((mode & (kBltModeColorExpand | kBltModeMemSysSrc)) == (kBltModeColorExpand | kBltModeMemSysSrc)) {
            cputovideo_active = true;
            c2v_dst = dst_addr;
            c2v_dst_pitch = dst_pitch;
            c2v_width_bytes = w_bytes;
            c2v_height = h;
            c2v_cpp = cpp;
            c2v_fg = fg_color(cpp);
            c2v_bg = bg_color(cpp);
            const uint32_t w_px = w_bytes / cpp;
            c2v_row_bytes = (w_px + 7u) >> 3;
            c2v_cur_y = 0u;
            c2v_line.clear();
            gr[kGrBltStatus] |= kBltStatusBusy;
            return;
        }

        // 3. Video-to-video copy (forward or backward)
        if ((mode & (kBltModePatternCopy | kBltModeColorExpand | kBltModeMemSysSrc | kBltModeMemSysDst)) == 0u) {
            if (mode & kBltModeBackwards) {
                // Exactly mirrors QEMU cirrus_vga.c backwards byte-by-byte copy
                uint32_t d = dst_addr;
                uint32_t s = src_addr;
                for (uint32_t y = 0; y < h; ++y) {
                    for (uint32_t x = 0; x < w_bytes; ++x) {
                        if (d - x < vram.size() && s - x < vram.size())
                            vram[d - x] = vram[s - x];
                    }
                    d -= dst_pitch;
                    s -= src_pitch;
                }
                ++copies_bwd;
            } else {
                uint32_t d = dst_addr;
                uint32_t s = src_addr;
                for (uint32_t y = 0; y < h; ++y) {
                    for (uint32_t x = 0; x < w_bytes; ++x) {
                        if (d + x < vram.size() && s + x < vram.size())
                            vram[d + x] = vram[s + x];
                    }
                    d += dst_pitch;
                    s += src_pitch;
                }
                ++copies_fwd;
            }
            gr[kGrBltStatus] &= static_cast<uint8_t>(~(kBltStatusBusy | kBltStatusStart));
        }
    }

    void blt_stream_byte(uint8_t b) {
        if (!cputovideo_active) return;
        c2v_line.push_back(b);
        if (c2v_line.size() == c2v_row_bytes) {
            const uint32_t w_px = c2v_width_bytes / c2v_cpp;
            for (uint32_t x = 0; x < w_px; ++x) {
                const bool set = (c2v_line[x >> 3] & (0x80u >> (x & 7u))) != 0u;
                write_pixel(c2v_dst + x * c2v_cpp, c2v_cpp, set ? c2v_fg : c2v_bg);
            }
            c2v_dst += c2v_dst_pitch;
            c2v_line.clear();
            if (++c2v_cur_y >= c2v_height) {
                cputovideo_active = false;
                gr[kGrBltStatus] &= static_cast<uint8_t>(~(kBltStatusBusy | kBltStatusStart));
                ++monos;
            }
        }
    }

    uint8_t vga_in(uintptr_t off) {
        switch (off) {
        case fb::vga::kAttrR: return ar[ar_idx & 0x1Fu];
        case fb::vga::kSrIdx: return sr_idx;
        case fb::vga::kSrIdx + 1u:
            if ((sr_idx & 0x1Fu) == kSrCursorX) return sr[kSrCursorX];
            if ((sr_idx & 0x1Fu) == kSrCursorY) return sr[kSrCursorY];
            return sr[sr_idx & 0x3Fu];
        case fb::vga::kPelMask:
            if (++hdr_count == 5u) { hdr_count = 0; return hidden_dac; }
            return pel_mask;
        case fb::vga::kMiscR: return misc;
        case fb::vga::kGrIdx: return gr_idx;
        case fb::vga::kGrIdx + 1u: return gr[gr_idx & 0x3Fu];
        case fb::vga::kCrIdx: return cr_idx;
        case fb::vga::kCrIdx + 1u: return cr[cr_idx & 0x3Fu];
        case fb::vga::kInStat:
            ar_flipflop = false;
            return (++vretrace_polls & 1u) ? 0x08u : 0x00u;
        default: return 0u;
        }
    }

    void vga_out(uintptr_t off, uint8_t v) {
        if (off != fb::vga::kPelMask) hdr_count = 0u;
        switch (off) {
        case fb::vga::kAttr:
            if (!ar_flipflop) ar_idx = v;
            else ar[ar_idx & 0x1Fu] = v;
            ar_flipflop = !ar_flipflop;
            break;
        case fb::vga::kMiscW: misc = v; break;
        case fb::vga::kSrIdx: sr_idx = v; break;
        case fb::vga::kSrIdx + 1u:
            if ((sr_idx & 0x1Fu) == kSrCursorX) {
                sr[kSrCursorX] = v;
                hw_cursor_x = (uint32_t{v} << 3) | (uint32_t{sr_idx} >> 5);
            } else if ((sr_idx & 0x1Fu) == kSrCursorY) {
                sr[kSrCursorY] = v;
                hw_cursor_y = (uint32_t{v} << 3) | (uint32_t{sr_idx} >> 5);
            } else {
                sr[sr_idx & 0x3Fu] = v;
            }
            break;
        case fb::vga::kPelMask:
            if (hdr_count == 4u) { hidden_dac = v; hdr_count = 0u; }
            else { pel_mask = v; hdr_count = 0u; }
            break;
        case fb::vga::kDacWIdx: dac_widx = v; dac_sub = 0u; break;
        case fb::vga::kDacData:
            if (sr[kSrCursorAttr] & kSr12ExtraDac) {
                if (dac_widx < 16u && dac_sub < 3u) {
                    cursor_dac[dac_widx * 3u + dac_sub] = v;
                    if (++dac_sub == 3u) { dac_sub = 0; dac_widx = (dac_widx + 1u) & 0x0Fu; }
                }
            } else if (dac_widx < 256u && dac_sub < 3u) {
                dac[dac_widx * 3u + dac_sub] = v;
                if (++dac_sub == 3u) { dac_sub = 0; dac_widx = (dac_widx + 1u) & 0xFFu; }
            }
            break;
        case fb::vga::kGrIdx: gr_idx = v; break;
        case fb::vga::kGrIdx + 1u:
            gr[gr_idx & 0x3Fu] = v;
            if (gr_idx == kGrBltStatus) {
                if (v & kBltStatusReset) {
                    cputovideo_active = false;
                    gr[kGrBltStatus] = 0u;
                } else if (v & kBltStatusStart) {
                    blt_start();
                }
            }
            break;
        case fb::vga::kCrIdx: cr_idx = v; break;
        case fb::vga::kCrIdx + 1u:
            if (cr_idx <= 0x07u && (cr[0x11u] & 0x80u) != 0u) return;
            cr[cr_idx & 0x3Fu] = v;
            break;
        default: break;
        }
    }

    uint32_t decoded_start_addr() const {
        const uint32_t addr = (uint32_t{cr[0x0Cu]} << 8) | cr[0x0Du] |
                              ((uint32_t{cr[kCrExtOverlay]} & 0x01u) << 16) |
                              ((uint32_t{cr[kCrExtOverlay]} & 0x0Cu) << 15) |
                              ((uint32_t{cr[kCrExtOverlay2]} & 0x80u) << 12);
        return addr << 2;
    }
};

} // namespace cirrus_emu
