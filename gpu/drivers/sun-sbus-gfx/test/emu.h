// Hardware register & VRAM emulator for Sun SBus cg6 (TurboGX) and TCX (S24)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/sun-sbus-gfx/regs.h"
#include <stdint.h>
#include <string.h>
#include <vector>

namespace fb::sun_sbus {

inline constexpr uintptr_t kBaseBt     = 0x100000u;
inline constexpr uintptr_t kBaseFhc    = 0x200000u;
inline constexpr uintptr_t kBaseThc    = 0x300000u;
inline constexpr uintptr_t kBaseFbc    = 0x400000u;
inline constexpr uintptr_t kBaseTec    = 0x500000u;
inline constexpr uintptr_t kBaseCPlane = 0x600000u;

struct Emu {
    uint32_t width = 1152;
    uint32_t height = 900;

    // Bt458 RAMDAC
    uint8_t bt_addr = 0;
    uint8_t bt_comp = 0;
    uint8_t bt_ctrl[16]{};
    uint32_t bt_lut[256]{};
    uint32_t bt_curs[4]{};

    // FHC / TEC / THC
    uint32_t fhc = (11u << kFhcRevShift) | kFhcRes1152;
    uint32_t tec[3]{0x1234u, 0x5678u, 0x9ABCu};
    uint32_t thc_misc = kThcMiscVSyncDis | kThcMiscHSyncDis;
    uint32_t thc_cursxy = 0;
    uint32_t thc_cursmask[32]{};
    uint32_t thc_cursbits[32]{};

    // FBC registers
    uint32_t fbc_mode = 0;
    uint32_t fbc_clip = 0;
    uint32_t fbc_fg = 0, fbc_bg = 0, fbc_alu = 0, fbc_pm = 0, fbc_pixelm = 0;
    uint32_t fbc_x0 = 0, fbc_y0 = 0, fbc_x1 = 0, fbc_y1 = 0;
    uint32_t fbc_x2 = 0, fbc_y2 = 0, fbc_x3 = 0, fbc_y3 = 0;
    uint32_t fbc_clipminx = 0, fbc_clipminy = 0, fbc_clipmaxx = 0, fbc_clipmaxy = 0;
    uint32_t arect_x[2]{}, arect_y[2]{};
    uint32_t arect_xi = 0, arect_yi = 0;

    std::vector<uint8_t> ram8;
    std::vector<uint32_t> ram24;
    std::vector<uint32_t> cplane;

    uint32_t draw_ops = 0;
    uint32_t blit_ops = 0;
    uint32_t font_ops = 0;

    void init(uint32_t w, uint32_t h) {
        width = w;
        height = h;
        ram8.assign(size_t{w} * h, 0u);
        ram24.assign(size_t{w} * h, 0u);
        cplane.assign(size_t{w} * h, 0u);
        memset(bt_ctrl, 0, sizeof(bt_ctrl));
        memset(bt_lut, 0, sizeof(bt_lut));
        memset(bt_curs, 0, sizeof(bt_curs));
        memset(thc_cursmask, 0, sizeof(thc_cursmask));
        memset(thc_cursbits, 0, sizeof(thc_cursbits));
        arect_xi = arect_yi = 0;
        draw_ops = blit_ops = font_ops = 0;
    }

    uint32_t read32(uintptr_t base, uint32_t off) {
        if (base == kBaseFhc) return fhc;
        if (base == kBaseThc) {
            if (off == kThcMisc) return thc_misc;
            if (off == kThcCursXy) return thc_cursxy;
            return 0u;
        }
        if (base == kBaseCPlane) {
            const size_t idx = off / 4u;
            return idx < cplane.size() ? cplane[idx] : 0u;
        }
        if (base == kBaseFbc) {
            if (off == kFbcMode) return fbc_mode;
            if (off == kFbcStatus) return 0u; // idle
            if (off == kFbcDraw) {
                const uint32_t x0 = arect_x[0], y0 = arect_y[0];
                const uint32_t x1 = arect_x[1], y1 = arect_y[1];
                const uint8_t col = static_cast<uint8_t>(fbc_fg & fbc_pm);
                for (uint32_t y = y0; y <= y1 && y < height; ++y)
                    for (uint32_t x = x0; x <= x1 && x < width; ++x) ram8[size_t{y} * width + x] = col;
                arect_xi = arect_yi = 0;
                ++draw_ops;
                return 0u;
            }
            if (off == kFbcBlit) {
                const uint32_t w = fbc_x1 - fbc_x0 + 1u;
                const uint32_t h = fbc_y1 - fbc_y0 + 1u;
                std::vector<uint8_t> tmp(size_t{w} * h);
                for (uint32_t j = 0; j < h; ++j)
                    for (uint32_t i = 0; i < w; ++i)
                        tmp[size_t{j} * w + i] = ram8[size_t{fbc_y0 + j} * width + (fbc_x0 + i)];
                for (uint32_t j = 0; j < h; ++j)
                    for (uint32_t i = 0; i < w; ++i)
                        ram8[size_t{fbc_y2 + j} * width + (fbc_x2 + i)] = tmp[size_t{j} * w + i];
                ++blit_ops;
                return 0u;
            }
        }
        return 0u;
    }

    void write32(uintptr_t base, uint32_t off, uint32_t v) {
        if (base == kBaseBt) {
            const uint8_t b = static_cast<uint8_t>(v >> 24);
            if (off == kBtAddr) {
                bt_addr = b;
                bt_comp = 0;
            } else if (off == kBtControl) {
                if (bt_addr < 16u) bt_ctrl[bt_addr] = b;
            } else if (off == kBtColorMap) {
                if (bt_comp == 0) bt_lut[bt_addr] = uint32_t{b} << 16;
                else if (bt_comp == 1) bt_lut[bt_addr] |= uint32_t{b} << 8;
                else bt_lut[bt_addr] |= b;
                if (++bt_comp == 3) {
                    bt_comp = 0;
                    ++bt_addr;
                }
            } else if (off == kBtCursor) {
                if (bt_addr < 4u) {
                    if (bt_comp == 0) bt_curs[bt_addr] = uint32_t{b} << 16;
                    else if (bt_comp == 1) bt_curs[bt_addr] |= uint32_t{b} << 8;
                    else bt_curs[bt_addr] |= b;
                    if (++bt_comp == 3) bt_comp = 0;
                }
            }
            return;
        }
        if (base == kBaseFhc) {
            fhc = v;
            return;
        }
        if (base == kBaseTec) {
            if (off <= kTecVdc) tec[off / 4u] = v;
            return;
        }
        if (base == kBaseThc) {
            if (off == kThcMisc) thc_misc = v;
            else if (off == kThcCursXy) thc_cursxy = v;
            else if (off >= kThcCursMask && off < kThcCursMask + 128u) thc_cursmask[(off - kThcCursMask) / 4u] = v;
            else if (off >= kThcCursBits && off < kThcCursBits + 128u) thc_cursbits[(off - kThcCursBits) / 4u] = v;
            return;
        }
        if (base == kBaseCPlane) {
            const size_t idx = off / 4u;
            if (idx < cplane.size()) cplane[idx] = v;
            return;
        }
        if (base == kBaseFbc) {
            switch (off) {
            case kFbcMode: fbc_mode = v; break;
            case kFbcClip: fbc_clip = v; break;
            case kFbcFg: fbc_fg = v; break;
            case kFbcBg: fbc_bg = v; break;
            case kFbcAlu: fbc_alu = v; break;
            case kFbcPm: fbc_pm = v; break;
            case kFbcPixelM: fbc_pixelm = v; break;
            case kFbcX0: fbc_x0 = v; break;
            case kFbcY0: fbc_y0 = v; break;
            case kFbcX1: fbc_x1 = v; break;
            case kFbcY1: fbc_y1 = v; break;
            case kFbcX2: fbc_x2 = v; break;
            case kFbcY2: fbc_y2 = v; break;
            case kFbcX3: fbc_x3 = v; break;
            case kFbcY3: fbc_y3 = v; break;
            case kFbcClipMinX: fbc_clipminx = v; break;
            case kFbcClipMinY: fbc_clipminy = v; break;
            case kFbcClipMaxX: fbc_clipmaxx = v; break;
            case kFbcClipMaxY: fbc_clipmaxy = v; break;
            case kFbcARectX: arect_x[arect_xi++ & 1u] = v; break;
            case kFbcARectY: arect_y[arect_yi++ & 1u] = v; break;
            case kFbcFont: {
                const uint32_t span_w = fbc_x1 - fbc_x0 + 1u;
                for (uint32_t b = 0; b < span_w && b < 32u; ++b) {
                    const bool fg = ((v >> (31u - b)) & 1u) != 0u;
                    const uint32_t x = fbc_x0 + b;
                    if (x < width && fbc_y0 < height) {
                        ram8[size_t{fbc_y0} * width + x] = static_cast<uint8_t>(fg ? fbc_fg : fbc_bg);
                    }
                }
                ++font_ops;
                break;
            }
            default: break;
            }
        }
    }
};

inline Emu* g_emu = nullptr;
inline uint32_t emu_r32(uintptr_t base, uint32_t off) { return g_emu->read32(base, off); }
inline void emu_w32(uintptr_t base, uint32_t off, uint32_t v) { g_emu->write32(base, off, v); }

} // namespace fb::sun_sbus
