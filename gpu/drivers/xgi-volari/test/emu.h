// Hardware register, VRAM command-queue, 2D & 3D rasterizer emulator for XGI Volari
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/vga_io.h"
#include "drivers/xgi-volari/hw.h"
#include <stdint.h>
#include <string.h>
#include <vector>

namespace fb::volari {

struct Emu {
    // Relocated VGA / SiS-XGI SR & CR banks
    uint8_t sr[256]{};
    uint8_t cr[256]{};
    uint8_t gr[32]{};
    uint8_t attr[32]{};
    uint8_t dac[256 * 3]{};
    uint8_t misc = 0x01u;
    uint8_t sr_idx = 0, cr_idx = 0, gr_idx = 0, attr_idx = 0;
    bool attr_data = false;
    bool unlocked = false;
    uint32_t dac_idx = 0;
    uint32_t vretrace_ctr = 0;

    // MMIO registers
    uint32_t qbase = 0;
    uint32_t qwp = 0;
    uint32_t qrp = 0;
    uint32_t qmask = kQueueBytes - 1u;
    uint32_t fence = 0;
    uint32_t curs_ctrl = 0, curs_x = 0, curs_y = 0;

    // 2D register state
    uint32_t r2d_src_addr = 0, r2d_src_pitch = 0, r2d_src_xy = 0;
    uint32_t r2d_dst_addr = 0, r2d_dst_pitch = 0, r2d_dst_xy = 0;
    uint32_t r2d_rect = 0, r2d_pat_fg = 0;

    // 3D register state
    uint32_t r3d_en0 = 0, r3d_en1 = 0;
    uint32_t r3d_dst_set = 0, r3d_dst_addr = 0, r3d_dst_mask = 0xFFFFFFFFu;
    uint32_t r3d_z_set = 0, r3d_z_addr = 0;
    uint32_t r3d_clip_x = 0, r3d_clip_y = 0;
    uint32_t r3d_vtx_stride = 0, r3d_vtx_slot0 = 0, r3d_prim = 0;
    uint32_t r3d_tex_ctl[2]{}, r3d_tex_size[2]{}, r3d_tex_lvl0[2]{};

    std::vector<uint8_t> vram;
    uint32_t ops_2d_fill = 0;
    uint32_t ops_2d_copy = 0;
    uint32_t ops_3d_tris = 0;
    uint32_t ops_3d_bursts = 0;

    void init(uint32_t vram_bytes) {
        vram.assign(vram_bytes, 0u);
        memset(sr, 0, sizeof(sr));
        memset(cr, 0, sizeof(cr));
        memset(gr, 0, sizeof(gr));
        memset(attr, 0, sizeof(attr));
        memset(dac, 0, sizeof(dac));
        // Encode VRAM size into SR14[7:4]: 1 MiB << (sr14 >> 4)
        uint8_t shift = 0;
        while ((1u << (20u + shift)) < vram_bytes && shift < 8u) ++shift;
        sr[0x14u] = static_cast<uint8_t>(shift << 4);
        unlocked = false;
        qbase = qwp = qrp = fence = 0;
        curs_ctrl = curs_x = curs_y = 0;
        ops_2d_fill = ops_2d_copy = ops_3d_tris = ops_3d_bursts = 0;
    }

    uint32_t q_read32(uint32_t off) const {
        const size_t at = size_t{qbase} + (off & qmask);
        uint32_t v = 0;
        if (at + 4u <= vram.size()) memcpy(&v, vram.data() + at, 4);
        return v;
    }

    void write_vram_px(uint32_t base, uint32_t pitch, uint32_t cpp, uint32_t x, uint32_t y, uint32_t val) {
        const size_t off = size_t{base} + size_t{y} * pitch + size_t{x} * cpp;
        if (off + cpp > vram.size()) return;
        for (uint32_t i = 0; i < cpp; ++i) vram[off + i] = static_cast<uint8_t>((val >> (8u * i)) & 0xFFu);
    }

    uint32_t read_vram_px(uint32_t base, uint32_t pitch, uint32_t cpp, uint32_t x, uint32_t y) const {
        const size_t off = size_t{base} + size_t{y} * pitch + size_t{x} * cpp;
        if (off + cpp > vram.size()) return 0u;
        uint32_t out = 0;
        for (uint32_t i = 0; i < cpp; ++i) out |= uint32_t{vram[off + i]} << (8u * i);
        return out;
    }

    void exec_2d(uint32_t cmd) {
        const uint32_t w = r2d_rect & 0xFFFFu;
        const uint32_t h = (r2d_rect >> 16) & 0xFFFFu;
        const uint32_t pitch_d = r2d_dst_pitch & 0xFFFFu;
        const uint32_t pitch_s = r2d_src_pitch & 0xFFFFu;
        const uint32_t dcode = (cmd >> 16) & 3u;
        const uint32_t cpp = (dcode == 2u) ? 4u : (dcode == 1u) ? 2u : 1u;
        const uint32_t dx = (r2d_dst_xy >> 16) & 0xFFFFu;
        const uint32_t dy = r2d_dst_xy & 0xFFFFu;
        const uint32_t sx = (r2d_src_xy >> 16) & 0xFFFFu;
        const uint32_t sy = r2d_src_xy & 0xFFFFu;
        const uint32_t rop = (cmd >> 8) & 0xFFu;
        if (rop == 0xF0u) {
            for (uint32_t j = 0; j < h; ++j)
                for (uint32_t i = 0; i < w; ++i) write_vram_px(r2d_dst_addr, pitch_d, cpp, dx + i, dy + j, r2d_pat_fg);
            ++ops_2d_fill;
        } else if (rop == 0xCCu) {
            // Gen 315 / Volari hardware picks overlap direction automatically
            std::vector<uint32_t> tmp(size_t{w} * h);
            for (uint32_t j = 0; j < h; ++j)
                for (uint32_t i = 0; i < w; ++i)
                    tmp[size_t{j} * w + i] = read_vram_px(r2d_src_addr, pitch_s, cpp, sx + i, sy + j);
            for (uint32_t j = 0; j < h; ++j)
                for (uint32_t i = 0; i < w; ++i)
                    write_vram_px(r2d_dst_addr, pitch_d, cpp, dx + i, dy + j, tmp[size_t{j} * w + i]);
            ++ops_2d_copy;
        }
    }

    static float bits_f(uint32_t u) {
        float f;
        memcpy(&f, &u, 4);
        return f;
    }

    void raster_tri(const uint32_t* v0, const uint32_t* v1, const uint32_t* v2) {
        const float x0 = bits_f(v0[0]) + 0.5f, y0 = bits_f(v0[1]) + 0.5f;
        const float x1 = bits_f(v1[0]) + 0.5f, y1 = bits_f(v1[1]) + 0.5f;
        const float x2 = bits_f(v2[0]) + 0.5f, y2 = bits_f(v2[1]) + 0.5f;
        const uint32_t col = (r3d_prim == kPrimClear) ? v0[3] : v0[4];
        const uint32_t dst_off = r3d_dst_addr << 1;
        const uint32_t dst_pitch = (r3d_dst_set & 0xFFFu) * 4u;
        const uint32_t fmt = (r3d_dst_set >> 16) & 0xFFu;
        const uint32_t cpp = (fmt == sis::kDstRgb565) ? 2u : 4u;
        const uint32_t cx0 = (r3d_clip_x >> 13) & 0x1FFFu, cx1 = r3d_clip_x & 0x1FFFu;
        const uint32_t cy0 = (r3d_clip_y >> 13) & 0x1FFFu, cy1 = r3d_clip_y & 0x1FFFu;

        auto edge = [](float ax, float ay, float bx, float by, float px, float py) {
            return (px - ax) * (by - ay) - (py - ay) * (bx - ax);
        };
        const float area = edge(x0, y0, x1, y1, x2, y2);
        if (area == 0.0f) return;
        const float sign = area > 0.0f ? 1.0f : -1.0f;

        for (uint32_t y = cy0; y <= cy1; ++y) {
            for (uint32_t x = cx0; x <= cx1; ++x) {
                const float px = static_cast<float>(x) + 0.5f;
                const float py = static_cast<float>(y) + 0.5f;
                if (edge(x0, y0, x1, y1, px, py) * sign >= 0.0f &&
                    edge(x1, y1, x2, y2, px, py) * sign >= 0.0f &&
                    edge(x2, y2, x0, y0, px, py) * sign >= 0.0f) {
                    const uint32_t cur = read_vram_px(dst_off, dst_pitch, cpp, x, y);
                    const uint32_t out = (cur & ~r3d_dst_mask) | (col & r3d_dst_mask);
                    write_vram_px(dst_off, dst_pitch, cpp, x, y, out);
                }
            }
        }
        ++ops_3d_tris;
    }

    void process_queue() {
        while (qrp != qwp) {
            const uint32_t hdr = q_read32(qrp);
            qrp = (qrp + 4u) & qmask;
            if (hdr == kNil2d || hdr == kNil3d) continue;
            if ((hdr & 0xFFFF0000u) == kReg2d) {
                const uint32_t reg = hdr & 0xFFFFu;
                const uint32_t val = q_read32(qrp);
                qrp = (qrp + 4u) & qmask;
                switch (reg) {
                case sis::k2dSrcAddr: r2d_src_addr = val; break;
                case sis::k2dSrcPitch: r2d_src_pitch = val; break;
                case sis::k2dSrcXY: r2d_src_xy = val; break;
                case sis::k2dDstXY: r2d_dst_xy = val; break;
                case sis::k2dDstAddr: r2d_dst_addr = val; break;
                case sis::k2dDstPitch: r2d_dst_pitch = val; break;
                case sis::k2dRect: r2d_rect = val; break;
                case sis::k2dPatFg: r2d_pat_fg = val; break;
                case sis::k2dCommand: exec_2d(val); break;
                default: break;
                }
            } else if ((hdr & 0xFFFF0000u) == kReg3d) {
                const uint32_t reg = hdr & 0xFFFFu;
                const uint32_t val = q_read32(qrp);
                qrp = (qrp + 4u) & qmask;
                switch (reg) {
                case kFence: fence = val; break;
                case kEnable0: r3d_en0 = val; break;
                case kEnable1: r3d_en1 = val; break;
                case kDstSet: r3d_dst_set = val; break;
                case kDstAddr: r3d_dst_addr = val; break;
                case kDstMask: r3d_dst_mask = val; break;
                case kZSet: r3d_z_set = val; break;
                case kZAddr: r3d_z_addr = val; break;
                case kClipX: r3d_clip_x = val; break;
                case kClipY: r3d_clip_y = val; break;
                case kVtxStride: r3d_vtx_stride = val; break;
                case kVtxSlot0: r3d_vtx_slot0 = val; break;
                case kPrim: r3d_prim = val; break;
                case tex_stage(0) + kTexCtl: r3d_tex_ctl[0] = val; break;
                case tex_stage(0) + kTexSize: r3d_tex_size[0] = val; break;
                case tex_stage(0) + tex_level(0): r3d_tex_lvl0[0] = val; break;
                default: break;
                }
            } else if (hdr == kVertexData) {
                const uint32_t len_w = q_read32(qrp);
                qrp = (qrp + 4u) & qmask;
                const uint32_t dw = len_w & 0xFFFFFu;
                std::vector<uint32_t> buf(dw);
                for (uint32_t i = 0; i < dw; ++i) {
                    buf[i] = q_read32(qrp);
                    qrp = (qrp + 4u) & qmask;
                }
                const uint32_t vdw = (r3d_vtx_stride >> 20) & 0x1Fu;
                if (vdw >= 4u) {
                    const uint32_t nverts = dw / vdw;
                    for (uint32_t i = 0; i + 2u < nverts; i += 3u) {
                        raster_tri(&buf[i * vdw], &buf[(i + 1u) * vdw], &buf[(i + 2u) * vdw]);
                    }
                }
                ++ops_3d_bursts;
            }
        }
    }

    uint8_t vga_in(uintptr_t off) {
        switch (off) {
        case vga::kMiscR: return misc;
        case vga::kSrIdx + 1:
            if (sr_idx == sis::kSrPassword) return unlocked ? sis::kUnlocked : 0x21u;
            return sr[sr_idx];
        case vga::kCrIdx + 1: return cr[cr_idx];
        case vga::kGrIdx + 1: return gr[gr_idx];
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
        case vga::kDacWIdx: dac_idx = uint32_t{v} * 3u; break;
        case vga::kDacData:
            if (dac_idx < sizeof(dac)) dac[dac_idx++] = v;
            break;
        case vga::kSrIdx: sr_idx = v; break;
        case vga::kSrIdx + 1:
            if (sr_idx == sis::kSrPassword) unlocked = (v == sis::kUnlockKey);
            else sr[sr_idx] = v;
            break;
        case vga::kCrIdx: cr_idx = v; break;
        case vga::kCrIdx + 1: cr[cr_idx] = v; break;
        case vga::kGrIdx: gr_idx = v & 0x1Fu; break;
        case vga::kGrIdx + 1: gr[gr_idx] = v; break;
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

    uint32_t read32(uint32_t off) {
        switch (off) {
        case kQReadPtr: return qrp;
        case kQWritePtr: return qwp;
        case kQStatus: return kQsIdle | kQs2dIdle | kQs2dEmpty;
        case kFence: return fence;
        case kCursCtrl: return curs_ctrl;
        case kCursX: return curs_x;
        case kCursY: return curs_y;
        default: return 0u;
        }
    }

    void write32(uint32_t off, uint32_t v) {
        switch (off) {
        case kQBase: qbase = v; break;
        case kQWritePtr:
            qwp = v & qmask;
            process_queue();
            break;
        case kCursCtrl: curs_ctrl = v; break;
        case kCursX: curs_x = v; break;
        case kCursY: curs_y = v; break;
        default: break;
        }
    }
};

inline Emu* g_emu = nullptr;
inline uint32_t emu_r32(uintptr_t, uint32_t off) { return g_emu->read32(off); }
inline void emu_w32(uintptr_t, uint32_t off, uint32_t v) { g_emu->write32(off, v); }

} // namespace fb::volari
