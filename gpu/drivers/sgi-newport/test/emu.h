// Hardware register & framebuffer emulator for SGI Newport (REX3 + DCBMUX + VC2 + XMAP9 + CMAP + Bt445)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/sgi-newport/regs.h"
#include <stdint.h>
#include <string.h>
#include <vector>

namespace fb::newport {

struct Emu {
    uint32_t width = 1280;
    uint32_t height = 1024;
    uint32_t bitplanes = 24; // 8 or 24
    uint32_t board_rev = 2;
    uint32_t rex3_rev = 1;
    uint32_t vc2_rev = 2;
    uint32_t xmap9_rev = 1;
    uint32_t cmap_rev = 1;
    uint32_t bt445_rev = 2;

    // REX3 state registers
    uint32_t drawmode1 = 0;
    uint32_t drawmode0 = 0;
    uint32_t colorback = 0;
    uint32_t wrmask = 0xFFFFFFFFu;
    uint32_t colori = 0;
    uint32_t color_r = 0, color_g = 0, color_b = 0;
    uint32_t xstart = 0;
    uint32_t xymove = 0;
    uint32_t xystarti = 0;
    uint32_t xyendi = 0;
    uint32_t dcbmode = 0;
    uint32_t topscan = 0x3FFu;
    uint32_t xywin = 0;
    uint32_t clipmode = 0;
    uint32_t config = 0;

    // Streaming cursor for ZPATTERN / CHOST
    uint32_t cur_x = 0, cur_y = 0;
    uint32_t rect_x0 = 0, rect_y0 = 0, rect_x1 = 0, rect_y1 = 0;

    // DCB devices
    uint8_t vc2_idx = 0;
    uint16_t vc2_iregs[64]{};
    uint16_t vc2_ram[2048]{};

    uint16_t cmap_addr = 0;
    uint32_t cmap[8192]{}; // 0x00RRGGBB

    uint8_t xmap9_cfg[2]{kXm9CfgPupMode, kXm9CfgPupMode};
    uint8_t xmap9_curs_msb = 0;
    uint32_t xmap9_modes[32]{};
    uint8_t bt445_addr = 0;

    // Hardware VRAM (stores 24-bit BGR or 8-bit index per pixel)
    std::vector<uint32_t> vram;

    uint32_t go_fills = 0;
    uint32_t go_s2s = 0;
    uint32_t go_zpat = 0;
    uint32_t go_host = 0;

    void init(uint32_t w, uint32_t h, uint32_t bp) {
        width = w;
        height = h;
        bitplanes = bp;
        vram.assign(size_t{w} * h, 0u);
        memset(vc2_iregs, 0, sizeof(vc2_iregs));
        memset(vc2_ram, 0, sizeof(vc2_ram));
        memset(cmap, 0, sizeof(cmap));
        memset(xmap9_modes, 0, sizeof(xmap9_modes));
        xmap9_cfg[0] = xmap9_cfg[1] = kXm9CfgPupMode;

        // Populate VC2 timing table so newport_read_screensize() decodes w x h
        vc2_iregs[kVc2IRegConfig] = static_cast<uint16_t>((vc2_rev & 7u) << 5);
        vc2_iregs[kVc2IRegVEntry] = 0x0010u;
        vc2_iregs[kVc2IRegCEntry] = 0x0500u;
        vc2_ram[0x0010u] = 0x0040u; // line descriptor address
        vc2_ram[0x0011u] = static_cast<uint16_t>(h); // line count
        vc2_ram[0x0012u] = 0u;
        vc2_ram[0x0013u] = 0u;
        // Build active pixel chunks (each entry adds (treg >> 7) & 0xFE pixels, bit 0 == 0, bit 7 == 1)
        uint32_t rem = w;
        uint32_t pos = 0x0040u;
        while (rem > 0) {
            const uint32_t chunk = (rem >= 254u) ? 254u : (rem & ~1u);
            rem -= chunk;
            uint16_t entry = static_cast<uint16_t>((chunk << 7) | 0x0080u);
            if (rem == 0) entry |= 0x8000u;
            vc2_ram[pos++] = entry;
        }
    }

    uint32_t& px(uint32_t x, uint32_t y) { return vram[size_t{y % height} * width + (x % width)]; }

    uint32_t fg_pixel() const {
        if ((drawmode1 & kDm1Dd24) == kDm1Dd24) return colori & 0x00FFFFFFu;
        return colori & 0xFFu;
    }

    void exec_go(uint32_t reg, uint32_t v) {
        const uint32_t op = drawmode0 & 3u;
        if (reg == kRegXYEndI) {
            xyendi = v;
            const uint32_t x0 = (xystarti >> 16) & 0xFFFFu;
            const uint32_t y0 = xystarti & 0xFFFFu;
            const uint32_t x1 = (xyendi >> 16) & 0xFFFFu;
            const uint32_t y1 = xyendi & 0xFFFFu;
            if (op == kDm0Draw && !(drawmode0 & (kDm0ZpEnab | kDm0CHost))) {
                const uint32_t lo_x = x0 < x1 ? x0 : x1, hi_x = x0 < x1 ? x1 : x0;
                const uint32_t lo_y = y0 < y1 ? y0 : y1, hi_y = y0 < y1 ? y1 : y0;
                const uint32_t col = fg_pixel() & wrmask;
                for (uint32_t y = lo_y; y <= hi_y && y < height; ++y)
                    for (uint32_t x = lo_x; x <= hi_x && x < width; ++x) px(x, y) = (px(x, y) & ~wrmask) | col;
                ++go_fills;
            } else if (op == kDm0S2S) {
                const int32_t dx = static_cast<int16_t>(xymove >> 16);
                const int32_t dy = static_cast<int16_t>(xymove & 0xFFFFu);
                const int32_t sx_step = (x0 <= x1) ? 1 : -1;
                const int32_t sy_step = (y0 <= y1) ? 1 : -1;
                for (int32_t y = static_cast<int32_t>(y0);; y += sy_step) {
                    for (int32_t x = static_cast<int32_t>(x0);; x += sx_step) {
                        const int32_t tx = x + dx, ty = y + dy;
                        if (x >= 0 && y >= 0 && tx >= 0 && ty >= 0 &&
                            static_cast<uint32_t>(x) < width && static_cast<uint32_t>(y) < height &&
                            static_cast<uint32_t>(tx) < width && static_cast<uint32_t>(ty) < height) {
                            const uint32_t s = px(static_cast<uint32_t>(x), static_cast<uint32_t>(y));
                            px(static_cast<uint32_t>(tx), static_cast<uint32_t>(ty)) =
                                (px(static_cast<uint32_t>(tx), static_cast<uint32_t>(ty)) & ~wrmask) | (s & wrmask);
                        }
                        if (x == static_cast<int32_t>(x1)) break;
                    }
                    if (y == static_cast<int32_t>(y1)) break;
                }
                ++go_s2s;
            }
        } else if (reg == kRegZPattern && op == kDm0Draw && (drawmode0 & kDm0ZpEnab)) {
            const uint32_t fg = fg_pixel() & wrmask;
            const uint32_t bg = (colorback & wrmask);
            const bool opaque = (drawmode0 & kDm0ZOpaque) != 0u;
            const uint32_t span_w = rect_x1 - rect_x0 + 1u;
            for (uint32_t b = 0; b < span_w && b < 32u; ++b) {
                const bool bit = ((v >> (31u - b)) & 1u) != 0u;
                const uint32_t x = rect_x0 + b;
                if (x < width && cur_y < height) {
                    if (bit) px(x, cur_y) = (px(x, cur_y) & ~wrmask) | fg;
                    else if (opaque) px(x, cur_y) = (px(x, cur_y) & ~wrmask) | bg;
                }
            }
            ++cur_y;
            ++go_zpat;
        } else if (reg == kRegHostRw0 && op == kDm0Draw && (drawmode0 & kDm0CHost)) {
            const uint32_t pval = ((drawmode1 & kDm1Dd24) == kDm1Dd24) ? (v & 0x00FFFFFFu) : ((v >> 24) & 0xFFu);
            if (cur_x < width && cur_y < height) px(cur_x, cur_y) = (px(cur_x, cur_y) & ~wrmask) | (pval & wrmask);
            if (++cur_x > rect_x1) {
                cur_x = rect_x0;
                ++cur_y;
            }
            ++go_host;
        }
    }

    void dcb_write(uint32_t v) {
        const uint32_t addr = dcbmode & (0xFu << kDcbAddrShift);
        const uint32_t crs = dcbmode & (0x7u << kDcbCrsShift);
        const uint32_t w = dcbmode & 3u;
        if (addr == kDcbVc2) {
            if (crs == kVc2RegIndex) {
                if (w == kDcbW3) {
                    vc2_idx = static_cast<uint8_t>((v >> 24) & 0x3Fu);
                    vc2_iregs[vc2_idx] = static_cast<uint16_t>((v >> 8) & 0xFFFFu);
                } else if (w == kDcbW1) {
                    vc2_idx = static_cast<uint8_t>(v & 0x3Fu);
                }
            } else if (crs == kVc2RegRam) {
                uint16_t& ra = vc2_iregs[kVc2IRegRAddr];
                if (ra < 2048u) vc2_ram[ra] = static_cast<uint16_t>(v & 0xFFFFu);
                ++ra;
            }
        } else if (addr == kDcbCmapAll || addr == kDcbCmap0 || addr == kDcbCmap1) {
            if (crs == kCmapRegAddr) {
                cmap_addr = static_cast<uint16_t>(v & 0x1FFFu);
            } else if (crs == kCmapRegPBuf) {
                if (cmap_addr < 8192u) cmap[cmap_addr] = (v >> 8) & 0x00FFFFFFu;
            }
        } else if (addr == kDcbXmapAll || addr == kDcbXmap0 || addr == kDcbXmap1) {
            if (crs == kXm9CrsConfig) {
                if (addr == kDcbXmapAll || addr == kDcbXmap0) xmap9_cfg[0] = static_cast<uint8_t>(v & 0xFFu);
                if (addr == kDcbXmapAll || addr == kDcbXmap1) xmap9_cfg[1] = static_cast<uint8_t>(v & 0xFFu);
            } else if (crs == kXm9CrsCursCmapMsb) {
                xmap9_curs_msb = static_cast<uint8_t>(v & 0xFFu);
            } else if (crs == kXm9CrsModeRegData) {
                const uint32_t idx = (v >> 24) & 0x1Fu;
                xmap9_modes[idx] = v & 0xFFFFFFu;
            }
        } else if (addr == kDcbBt445) {
            if (crs == kBt445CrsAddr) bt445_addr = static_cast<uint8_t>(v & 0xFFu);
        }
    }

    uint32_t dcb_read() {
        const uint32_t addr = dcbmode & (0xFu << kDcbAddrShift);
        const uint32_t crs = dcbmode & (0x7u << kDcbCrsShift);
        if (addr == kDcbVc2) {
            if (crs == kVc2RegIReg) return vc2_iregs[vc2_idx & 0x3Fu];
            if (crs == kVc2RegRam) {
                uint16_t& ra = vc2_iregs[kVc2IRegRAddr];
                const uint16_t val = ra < 2048u ? vc2_ram[ra] : 0u;
                ++ra;
                return val;
            }
        } else if (addr == kDcbCmap0 || addr == kDcbCmap1) {
            if (crs == kCmapRegRReg) {
                const uint8_t bp_bit = (bitplanes == 8u) ? 0x80u : 0x00u;
                return static_cast<uint32_t>(bp_bit | ((board_rev & 7u) << 4) | (cmap_rev & 7u));
            }
        } else if (addr == kDcbXmap0 || addr == kDcbXmap1) {
            if (crs == kXm9CrsConfig) return xmap9_cfg[addr == kDcbXmap1 ? 1 : 0];
            if (crs == kXm9CrsRevision) return xmap9_rev & 7u;
            if (crs == kXm9CrsFifoAvail) return kXm9FifoEmpty;
        } else if (addr == kDcbBt445) {
            if (crs == kBt445CrsRevision && bt445_addr == kBt445RevReg) {
                return ((bt445_rev + 0x0Au) << 4);
            }
        }
        return 0u;
    }

    uint32_t read32(uint32_t off) {
        if (off >= kRexCSet && off < kRexCGo) {
            const uint32_t r = off - kRexCSet;
            if (r == kCRegStatus) return rex3_rev & kStatVersMask; // idle: GBUSY=0, BBUSY=0
            if (r == kCRegConfig) return config;
            if (r == kCRegTopScan) return topscan;
            if (r == kCRegXYWin) return xywin;
            if (r == kCRegClipMode) return clipmode;
            return 0u;
        }
        const uint32_t r = (off >= kRexGo) ? (off - kRexGo) : off;
        switch (r) {
        case kRegDrawMode1: return drawmode1;
        case kRegDrawMode0: return drawmode0;
        case kRegXStart: return xstart;
        case kRegDcbData0: return dcb_read();
        default: return 0u;
        }
    }

    void write32(uint32_t off, uint32_t v) {
        if (off >= kRexCSet && off < kRexCGo) {
            const uint32_t r = off - kRexCSet;
            if (r == kCRegTopScan) topscan = v;
            else if (r == kCRegXYWin) xywin = v;
            else if (r == kCRegClipMode) clipmode = v;
            else if (r == kCRegConfig) config = v;
            return;
        }
        const bool is_go = (off >= kRexGo && off < kRexCSet);
        const uint32_t r = is_go ? (off - kRexGo) : off;
        switch (r) {
        case kRegDrawMode1: drawmode1 = v; break;
        case kRegDrawMode0: drawmode0 = v; break;
        case kRegColorBack: colorback = v; break;
        case kRegWrMask: wrmask = v; break;
        case kRegColorI: colori = v; break;
        case kRegColorRed: color_r = v; break;
        case kRegColorGrn: color_g = v; break;
        case kRegColorBlue: color_b = v; break;
        case kRegXStartI: xstart = xsti_to_fxstart(v); break;
        case kRegXYMove: xymove = v; break;
        case kRegXYStartI:
            xystarti = v;
            rect_x0 = (v >> 16) & 0xFFFFu;
            rect_y0 = v & 0xFFFFu;
            cur_x = rect_x0;
            cur_y = rect_y0;
            break;
        case kRegXYEndI:
            xyendi = v;
            rect_x1 = (v >> 16) & 0xFFFFu;
            rect_y1 = v & 0xFFFFu;
            break;
        case kRegDcbMode: dcbmode = v; break;
        case kRegDcbData0: dcb_write(v); break;
        default: break;
        }
        if (is_go) exec_go(r, v);
    }
};

inline Emu* g_emu = nullptr;
inline uint32_t emu_r32(uintptr_t, uint32_t off) { return g_emu->read32(off); }
inline void emu_w32(uintptr_t, uint32_t off, uint32_t v) { g_emu->write32(off, v); }

} // namespace fb::newport
