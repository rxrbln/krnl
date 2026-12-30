// Hardware register & VRAM emulator for S3 Trio64 / Vision864 / Vision968
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/vga_io.h"
#include "drivers/s3-trio64/regs.h"
#include <stdint.h>
#include <string.h>
#include <vector>

namespace fb::trio64 {

struct Emu {
    // VGA / S3 extended register banks
    uint8_t cr[256]{};
    uint8_t sr[256]{};
    uint8_t gr[32]{};
    uint8_t attr[32]{};
    uint8_t dac[256 * 3]{};
    uint8_t misc = 0x01u;
    uint8_t pel_mask = 0xFFu;
    uint8_t cr_idx = 0, sr_idx = 0, gr_idx = 0, attr_idx = 0;
    bool attr_data = false;
    uint32_t dac_idx = 0;
    uint32_t vretrace_ctr = 0;
    uint32_t pll_strobes = 0;
    uint8_t last_sr15 = 0;
    uint8_t fg_stack[4]{}, bg_stack[4]{};
    uint32_t fg_sp = 0, bg_sp = 0;

    // 8514/A + S3 Enhanced 2D registers
    uint32_t advfunc = 0;
    uint16_t cur_x = 0, cur_y = 0;
    uint16_t dst_x = 0, dst_y = 0;
    uint16_t maj_axis = 0, min_axis = 0;
    uint16_t scissor_t = 0, scissor_l = 0, scissor_b = 2047, scissor_r = 2047;
    uint16_t pix_cntl = 0;
    uint16_t frgd_mix = 0, bkgd_mix = 0;
    uint32_t frgd_color = 0, bkgd_color = 0, wrt_mask = 0xFFFFFFFFu, rd_mask = 0xFFFFFFFFu;

    // Active 1bpp streaming state
    bool mono_active = false;
    uint32_t mono_x = 0, mono_y = 0, mono_w = 0, mono_h = 0;
    uint32_t mono_col = 0, mono_row = 0;

    std::vector<uint8_t> vram;
    uint32_t rect_ops = 0;
    uint32_t blt_ops = 0;
    uint32_t mono_ops = 0;

    void init(uint32_t vram_bytes) {
        vram.assign(vram_bytes, 0u);
        memset(cr, 0, sizeof(cr));
        memset(sr, 0, sizeof(sr));
        memset(gr, 0, sizeof(gr));
        memset(attr, 0, sizeof(attr));
        memset(dac, 0, sizeof(dac));
        // Encode VRAM size into CR36[7:5]: 4M=0, 2M=4, 1M=6
        cr[0x36] = (vram_bytes >= (4u << 20)) ? 0x00u : (vram_bytes >= (2u << 20)) ? 0x80u : 0xC0u;
        misc = 0x01u;
        advfunc = 0;
        scissor_t = 0;
        scissor_l = 0;
        scissor_b = 2047;
        scissor_r = 2047;
        pll_strobes = 0;
        last_sr15 = 0;
        rect_ops = blt_ops = mono_ops = 0;
        mono_active = false;
    }

    uint32_t cpp() const {
        switch (cr[0x50] & 0x30u) {
        case kCr50Depth8: return 1u;
        case kCr50Depth16: return 2u;
        case kCr50Depth24: return 3u;
        default: return 4u;
        }
    }

    uint32_t pitch() const {
        const uint32_t units = uint32_t{cr[0x13]} | ((uint32_t{cr[0x51]} & 0x30u) << 4);
        return units * 8u;
    }

    void write_pixel(uint32_t x, uint32_t y, uint32_t val) {
        if (x < scissor_l || x > scissor_r || y < scissor_t || y > scissor_b) return;
        const uint32_t p = pitch(), c = cpp();
        const size_t off = size_t{y} * p + size_t{x} * c;
        if (off + c > vram.size()) return;
        for (uint32_t i = 0; i < c; ++i) {
            const uint8_t m = static_cast<uint8_t>((wrt_mask >> (8u * i)) & 0xFFu);
            const uint8_t v = static_cast<uint8_t>((val >> (8u * i)) & 0xFFu);
            vram[off + i] = static_cast<uint8_t>((vram[off + i] & ~m) | (v & m));
        }
    }

    uint32_t read_pixel(uint32_t x, uint32_t y) const {
        const uint32_t p = pitch(), c = cpp();
        const size_t off = size_t{y} * p + size_t{x} * c;
        if (off + c > vram.size()) return 0u;
        uint32_t out = 0;
        for (uint32_t i = 0; i < c; ++i) out |= uint32_t{vram[off + i]} << (8u * i);
        return out;
    }

    void exec_cmd(uint16_t cmd) {
        const uint32_t w = maj_axis + 1u;
        const uint32_t h = min_axis + 1u;
        const uint16_t op = cmd & 0xE000u;
        if (op == kCmdRect && (cmd & kCmdPcData)) {
            mono_active = true;
            mono_x = cur_x;
            mono_y = cur_y;
            mono_w = w;
            mono_h = h;
            mono_col = 0;
            mono_row = 0;
            ++mono_ops;
        } else if (op == kCmdRect) {
            for (uint32_t j = 0; j < h; ++j)
                for (uint32_t i = 0; i < w; ++i) write_pixel(cur_x + i, cur_y + j, frgd_color);
            ++rect_ops;
        } else if (op == kCmdBitBlt) {
            const int32_t sx_step = (cmd & kCmdIncX) ? 1 : -1;
            const int32_t sy_step = (cmd & kCmdIncY) ? 1 : -1;
            for (uint32_t j = 0; j < h; ++j) {
                for (uint32_t i = 0; i < w; ++i) {
                    const uint32_t sx = static_cast<uint32_t>(static_cast<int32_t>(cur_x) + sx_step * static_cast<int32_t>(i));
                    const uint32_t sy = static_cast<uint32_t>(static_cast<int32_t>(cur_y) + sy_step * static_cast<int32_t>(j));
                    const uint32_t dx = static_cast<uint32_t>(static_cast<int32_t>(dst_x) + sx_step * static_cast<int32_t>(i));
                    const uint32_t dy = static_cast<uint32_t>(static_cast<int32_t>(dst_y) + sy_step * static_cast<int32_t>(j));
                    write_pixel(dx, dy, read_pixel(sx, sy));
                }
            }
            ++blt_ops;
        }
    }

    uint8_t vga_in(uintptr_t off) {
        switch (off) {
        case vga::kMiscR: return misc;
        case vga::kSrIdx + 1: return sr[sr_idx];
        case vga::kGrIdx + 1: return gr[gr_idx];
        case vga::kCrIdx + 1:
            if (cr_idx == kCrHgcMode) fg_sp = bg_sp = 0;
            return cr[cr_idx];
        case vga::kAttrR: return attr[attr_idx & 0x1Fu];
        case vga::kInStat:
            attr_data = false;
            return ((++vretrace_ctr) & 1u) ? 0x08u : 0x00u;
        default: return 0u;
        }
    }

    void vga_out(uintptr_t off, uint8_t v) {
        switch (off) {
        case vga::kMiscW: misc = v; break;
        case vga::kPelMask: pel_mask = v; break;
        case vga::kDacWIdx: dac_idx = uint32_t{v} * 3u; break;
        case vga::kDacData:
            if (dac_idx < sizeof(dac)) dac[dac_idx++] = v;
            break;
        case vga::kSrIdx: sr_idx = v; break;
        case vga::kSrIdx + 1:
            if (sr_idx == 0x15u && (last_sr15 & 0x20u) == 0u && (v & 0x20u) != 0u) ++pll_strobes;
            if (sr_idx == 0x15u) last_sr15 = v;
            sr[sr_idx] = v;
            break;
        case vga::kGrIdx: gr_idx = v & 0x1Fu; break;
        case vga::kGrIdx + 1: gr[gr_idx] = v; break;
        case vga::kCrIdx: cr_idx = v; break;
        case vga::kCrIdx + 1:
            if (cr_idx == kCrHgcFgStack && fg_sp < 4u) fg_stack[fg_sp++] = v;
            else if (cr_idx == kCrHgcBgStack && bg_sp < 4u) bg_stack[bg_sp++] = v;
            cr[cr_idx] = v;
            break;
        case vga::kAttr:
            if (!attr_data) attr_idx = v & 0x1Fu, attr_data = true;
            else attr[attr_idx & 0x1Fu] = v, attr_data = false;
            break;
        default: break;
        }
    }

    vga::Io make_io() {
        vga::Io io{};
        io.ctx = this;
        io.base = 0;
        io.in = [](void* c, uintptr_t a) { return static_cast<Emu*>(c)->vga_in(a); };
        io.out = [](void* c, uintptr_t a, uint8_t v) { static_cast<Emu*>(c)->vga_out(a, v); };
        return io;
    }

    uint16_t read16(uint32_t off) {
        if (off == kRegGpStat) return kGpStatAllEmpty; // idle, all 8 FIFO slots free
        return 0u;
    }

    void write16(uint32_t off, uint16_t v) {
        switch (off) {
        case kRegCurX: cur_x = v; break;
        case kRegCurY: cur_y = v; break;
        case kRegDestXDiStp: dst_x = v; break;
        case kRegDestYAxStp: dst_y = v; break;
        case kRegMajAxisCnt: maj_axis = v; break;
        case kRegFrgdColor: frgd_color = v; break;
        case kRegBkgdColor: bkgd_color = v; break;
        case kRegWrtMask: wrt_mask = v; break;
        case kRegRdMask: rd_mask = v; break;
        case kRegFrgdMix: frgd_mix = v; break;
        case kRegBkgdMix: bkgd_mix = v; break;
        case kRegMultiFunc:
            switch (v & 0xF000u) {
            case kMfMinAxisPcnt: min_axis = v & 0x0FFFu; break;
            case kMfScissorsT: scissor_t = v & 0x0FFFu; break;
            case kMfScissorsL: scissor_l = v & 0x0FFFu; break;
            case kMfScissorsB: scissor_b = v & 0x0FFFu; break;
            case kMfScissorsR: scissor_r = v & 0x0FFFu; break;
            case kMfPixCntl: pix_cntl = v & 0x0FFFu; break;
            default: break;
            }
            break;
        case kRegCmd: exec_cmd(v); break;
        case kRegPixTrans:
            if (mono_active && mono_row < mono_h) {
                for (uint32_t b = 0; b < 16u && mono_col < mono_w; ++b, ++mono_col) {
                    const bool fg = ((v >> (15u - b)) & 1u) != 0u;
                    write_pixel(mono_x + mono_col, mono_y + mono_row, fg ? frgd_color : bkgd_color);
                }
                if (mono_col >= mono_w) {
                    mono_col = 0;
                    if (++mono_row >= mono_h) mono_active = false;
                }
            }
            break;
        default: break;
        }
    }

    uint32_t read32(uint32_t off) {
        if (off == kRegAdvFunc) return advfunc;
        return read16(off);
    }

    void write32(uint32_t off, uint32_t v) {
        switch (off) {
        case kRegAdvFunc: advfunc = v; break;
        case kRegFrgdColor: frgd_color = v; break;
        case kRegBkgdColor: bkgd_color = v; break;
        case kRegWrtMask: wrt_mask = v; break;
        case kRegRdMask: rd_mask = v; break;
        default: write16(off, static_cast<uint16_t>(v)); break;
        }
    }
};

inline Emu* g_emu = nullptr;
inline uint16_t emu_r16(uintptr_t, uint32_t off) { return g_emu->read16(off); }
inline void emu_w16(uintptr_t, uint32_t off, uint16_t v) { g_emu->write16(off, v); }
inline uint32_t emu_r32(uintptr_t, uint32_t off) { return g_emu->read32(off); }
inline void emu_w32(uintptr_t, uint32_t off, uint32_t v) { g_emu->write32(off, v); }

} // namespace fb::trio64
