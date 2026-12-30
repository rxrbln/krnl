// Hardware register & VRAM emulator for ATI Mach32 (68800AX)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/ati-mach32/mmio.h"
#include "drivers/ati-mach32/regs.h"
#include <stdint.h>
#include <string.h>
#include <vector>

namespace fb::mach32 {

struct Emu {
    uint16_t scratch0 = 0;
    uint16_t misc_options = 2u << 2; // default 2 MiB VRAM
    uint16_t mem_cfg = 0;
    uint16_t mem_bndry = 0xFFFFu;
    uint16_t subsys_cntl = 0;
    uint16_t advfunc = 0;
    uint16_t clock_sel = 0;
    uint16_t disp_cntl = 0;
    uint16_t ext_ge_cfg = kExtGeDepth8;
    uint16_t crt_pitch = 0, crt_off_lo = 0, crt_off_hi = 0;
    uint16_t ge_pitch = 0, ge_off_lo = 0, ge_off_hi = 0;
    uint8_t h_total = 0, h_disp = 0, h_sync_strt = 0, h_sync_wid = 0;
    uint16_t v_total = 0, v_disp = 0, v_sync_strt = 0;
    uint8_t v_sync_wid = 0;

    uint8_t dac_mask = 0xFFu;
    uint32_t dac_idx = 0;
    uint8_t dac[256 * 3]{};
    uint32_t vblank_ctr = 0;

    // 8514/A 2D registers
    uint16_t cur_x = 0, cur_y = 0, dst_x = 0, dst_y = 0;
    uint16_t maj_axis = 0, min_axis = 0;
    uint16_t frgd_color = 0, bkgd_color = 0, wrt_mask = 0xFFFFu, rd_mask = 0xFFFFu;
    uint16_t frgd_mix = 0, bkgd_mix = 0, pix_cntl = 0;
    uint16_t sc_t = 0, sc_l = 0, sc_b = 2047, sc_r = 2047;

    bool mono_active = false;
    uint32_t mono_x = 0, mono_y = 0, mono_w = 0, mono_h = 0, mono_col = 0, mono_row = 0;

    std::vector<uint8_t> vram;
    uint32_t fill_ops = 0;
    uint32_t blt_ops = 0;
    uint32_t mono_ops = 0;

    void init(uint32_t vram_bytes) {
        vram.assign(vram_bytes, 0u);
        memset(dac, 0, sizeof(dac));
        const uint16_t code = (vram_bytes >= (4u << 20)) ? 3u : (vram_bytes >= (2u << 20)) ? 2u : (vram_bytes >= (1u << 20)) ? 1u : 0u;
        misc_options = static_cast<uint16_t>(code << 2);
        mem_cfg = 0;
        mem_bndry = 0xFFFFu;
        sc_t = 0;
        sc_l = 0;
        sc_b = 2047;
        sc_r = 2047;
        fill_ops = blt_ops = mono_ops = 0;
        mono_active = false;
    }

    uint32_t cpp() const {
        switch (ext_ge_cfg & 0x30u) {
        case 0x10u: return 1u;
        case 0x20u: return 2u;
        case 0x30u: return 3u;
        default: return 1u;
        }
    }

    uint32_t ge_base() const { return (uint32_t{ge_off_lo} | ((uint32_t{ge_off_hi} & 0xFu) << 16)) << 2; }
    uint32_t ge_pitch_bytes() const { return uint32_t{ge_pitch} * 8u * cpp(); }

    void write_pixel(uint32_t x, uint32_t y, uint16_t val) {
        if (x < sc_l || x > sc_r || y < sc_t || y > sc_b) return;
        const uint32_t c = cpp();
        const size_t off = ge_base() + size_t{y} * ge_pitch_bytes() + size_t{x} * c;
        if (off + c > vram.size()) return;
        for (uint32_t i = 0; i < c; ++i) {
            const uint8_t m = static_cast<uint8_t>((wrt_mask >> (8u * i)) & 0xFFu);
            const uint8_t v = static_cast<uint8_t>((val >> (8u * i)) & 0xFFu);
            vram[off + i] = static_cast<uint8_t>((vram[off + i] & ~m) | (v & m));
        }
    }

    uint16_t read_pixel(uint32_t x, uint32_t y) const {
        const uint32_t c = cpp();
        const size_t off = ge_base() + size_t{y} * ge_pitch_bytes() + size_t{x} * c;
        if (off + c > vram.size()) return 0u;
        uint16_t out = 0;
        for (uint32_t i = 0; i < c; ++i) out |= static_cast<uint16_t>(uint16_t{vram[off + i]} << (8u * i));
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
            mono_col = mono_row = 0;
            ++mono_ops;
        } else if (op == kCmdRect) {
            for (uint32_t j = 0; j < h; ++j)
                for (uint32_t i = 0; i < w; ++i) write_pixel(cur_x + i, cur_y + j, frgd_color);
            ++fill_ops;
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

    uint8_t r8(uint16_t p) { return static_cast<uint8_t>(r16(p)); }

    void w8(uint16_t p, uint8_t v) {
        switch (p) {
        case kRegDacMask: dac_mask = v; break;
        case kRegDacWIdx: dac_idx = uint32_t{v} * 3u; break;
        case kRegDacData:
            if (dac_idx < sizeof(dac)) dac[dac_idx++] = v;
            break;
        case kRegHTotal: h_total = v; break;
        case kRegHDisp: h_disp = v; break;
        case kRegHSyncStrt: h_sync_strt = v; break;
        case kRegHSyncWid: h_sync_wid = v; break;
        case kRegVSyncWid: v_sync_wid = v; break;
        default: break;
        }
    }

    uint16_t r16(uint16_t p) {
        switch (p) {
        case kRegDispStatus: return ((++vblank_ctr) & 1u) ? 0x0002u : 0x0000u;
        case kRegGeStat: return 0x0000u; // idle, all FIFO slots free
        case kRegMiscOptions: return misc_options;
        case kRegScratchPad0: return scratch0;
        case kRegMemCfg: return mem_cfg;
        case kRegClockSel: return clock_sel;
        case kRegExtGeConfig: return ext_ge_cfg;
        default: return 0u;
        }
    }

    void w16(uint16_t p, uint16_t v) {
        switch (p) {
        case kRegVTotal: v_total = v; break;
        case kRegVDisp: v_disp = v; break;
        case kRegVSyncStrt: v_sync_strt = v; break;
        case kRegDispCntl: disp_cntl = v; break;
        case kRegSubsysCntl: subsys_cntl = v; break;
        case kRegAdvFuncCntl: advfunc = v; break;
        case kRegMemBndry: mem_bndry = v; break;
        case kRegClockSel: clock_sel = v; break;
        case kRegScratchPad0: scratch0 = v; break;
        case kRegMemCfg: mem_cfg = v; break;
        case kRegCrtPitch: crt_pitch = v; break;
        case kRegCrtOffsetLo: crt_off_lo = v; break;
        case kRegCrtOffsetHi: crt_off_hi = v; break;
        case kRegGePitch: ge_pitch = v; break;
        case kRegGeOffsetLo: ge_off_lo = v; break;
        case kRegGeOffsetHi: ge_off_hi = v; break;
        case kRegExtGeConfig: ext_ge_cfg = v; break;
        case kRegCurX: cur_x = v; break;
        case kRegCurY: cur_y = v; break;
        case kRegDestXDiStp: dst_x = v; break;
        case kRegDestYAxStp: dst_y = v; break;
        case kRegMajAxisPcnt: maj_axis = v; break;
        case kRegFrgdColor: frgd_color = v; break;
        case kRegBkgdColor: bkgd_color = v; break;
        case kRegWrtMask: wrt_mask = v; break;
        case kRegRdMask: rd_mask = v; break;
        case kRegFrgdMix: frgd_mix = v; break;
        case kRegBkgdMix: bkgd_mix = v; break;
        case kRegMultiFunc:
            switch (v & 0xF000u) {
            case kMfMinAxisPcnt: min_axis = v & 0x0FFFu; break;
            case kMfScissorsT: sc_t = v & 0x0FFFu; break;
            case kMfScissorsL: sc_l = v & 0x0FFFu; break;
            case kMfScissorsB: sc_b = v & 0x0FFFu; break;
            case kMfScissorsR: sc_r = v & 0x0FFFu; break;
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

    RegIo make_io() {
        RegIo io{};
        io.ctx = this;
        io.in8 = [](void* c, uint16_t p) { return static_cast<Emu*>(c)->r8(p); };
        io.out8 = [](void* c, uint16_t p, uint8_t v) { static_cast<Emu*>(c)->w8(p, v); };
        io.in16 = [](void* c, uint16_t p) { return static_cast<Emu*>(c)->r16(p); };
        io.out16 = [](void* c, uint16_t p, uint16_t v) { static_cast<Emu*>(c)->w16(p, v); };
        return io;
    }
};

} // namespace fb::mach32
