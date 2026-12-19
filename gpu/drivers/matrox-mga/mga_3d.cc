// matrox-mga: mga_3d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mga_internal.h"

namespace fb::mga {


void mga_emit_warp_pipe(MgaDev* m, uint32_t pipe) {
    if (m->warp_active_pipe == pipe) return;
    const uint32_t ucode_pa = mga_warp_pipe_pa_for(m, pipe);
    if (mga_is_g200(m)) {
        // G200 WARP pipe switch requires idle engine (mga_submit.c:285-305, 382-397)
        mga_dma_kick(m);
        mga_dma_wait(m);
        mga_wait_idle_mmio(m->mmio);
        mga_align_block(m);
        mga_emit(m, kMgaWiAddr, 0u);          // MGA_WMODE_SUSPEND
        mga_emit(m, kMgaWVtxSz, 0x00000007u); // 8 dwords/vertex
        mga_emit(m, kMgaWFlag,  0u);
        mga_emit(m, kMgaWr24,   0u);

        mga_emit(m, kMgaWr25,   0x00000100u);
        mga_emit(m, kMgaWr34,   0u);
        mga_emit(m, kMgaWr42,   0x0000FFFFu);
        mga_emit(m, kMgaWr60,   0x0000FFFFu);

        mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
        mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
        mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
        mga_emit(m, kMgaWiAddr, ucode_pa | 3u); // MGA_WMODE_START
        m->warp_active_pipe = pipe;
        m->tex_stages    = 0u;
        return;
    }

    const bool is_t2 = (pipe == kMgaWarpPipeT2 || pipe == kMgaWarpPipeT2F || pipe == kMgaWarpPipeT2SF);
    mga_draw_sync(m); // also for copies to a texture
    mga_align_block(m);
    // Exact G400/G450/G550 WARP pipe-switch DMA_BLOCK sequence (mga_submit.c:312-376)
    mga_emit(m, kMgaWiAddr2, 0u); // MGA_WMODE_SUSPEND
    mga_emit(m, kMgaDmaPad,  0u);
    mga_emit(m, kMgaDmaPad,  0u);
    mga_emit(m, kMgaDmaPad,  0u);

    if (is_t2) {
        mga_emit(m, kMgaWVtxSz,     0x00001E09u);
        mga_emit(m, kMgaDmaPad,     0u);
        mga_emit(m, kMgaDmaPad,     0u);
        mga_emit(m, kMgaDmaPad,     0u);

        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0x1E000000u);
    } else {
        const bool prev_t2 = (m->warp_active_pipe == kMgaWarpPipeT2 ||
                              m->warp_active_pipe == kMgaWarpPipeT2F ||
                              m->warp_active_pipe == kMgaWarpPipeT2SF ||
                              m->warp_active_pipe == 0xFFu);
        if (prev_t2) {
            mga_emit(m, kMgaYDst,    0u);
            mga_emit(m, kMgaFxLeft,  0u);
            mga_emit(m, kMgaFxRight, 1u);
            mga_emit(m, kMgaDwgCtl,  kMgaDwgCtlFlush);

            mga_emit(m, kMgaLen | kMgaExec, 1u);
            mga_emit(m, kMgaDwgSync,        static_cast<uint32_t>(m->seq) << 2);
            mga_emit(m, kMgaTexCtl2,        0x00008000u); // MGA_G400_TC2_MAGIC
            mga_emit(m, kMgaLen | kMgaExec, 0u);

            mga_emit(m, kMgaTexCtl2,        0x00008080u); // MGA_DUALTEX | MGA_G400_TC2_MAGIC
            mga_emit(m, kMgaLen | kMgaExec, 0u);
            mga_emit(m, kMgaTexCtl2,        0x00008000u); // MGA_G400_TC2_MAGIC
            mga_emit(m, kMgaDmaPad,         0u);
            m->last_dwgctl = 0xFFFFFFFFu;
        }
        mga_emit(m, kMgaWVtxSz,     0x00001807u);
        mga_emit(m, kMgaDmaPad,     0u);
        mga_emit(m, kMgaDmaPad,     0u);
        mga_emit(m, kMgaDmaPad,     0u);

        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0x18000000u);
    }
    mga_emit(m, kMgaWFlag,  0u);
    mga_emit(m, kMgaWFlag1, 0u);
    mga_emit(m, kMgaWr56,   0x46480000u); // MGA_G400_WR56_MAGIC (12800.0f)
    mga_emit(m, kMgaDmaPad, 0u);

    mga_emit(m, kMgaWr49,   0u);
    mga_emit(m, kMgaWr57,   0u);
    mga_emit(m, kMgaWr53,   0u);
    mga_emit(m, kMgaWr61,   0u);

    mga_emit(m, kMgaWr54,   0x00000040u); // MGA_G400_WR_MAGIC
    mga_emit(m, kMgaWr62,   0x00000040u);
    mga_emit(m, kMgaWr52,   0x00000040u);
    mga_emit(m, kMgaWr60,   0x00000040u);

    // Hardware bug padding before WIADDR2 start (mga_submit.c:371-376):
    // WIADDR2 MUST land in slot 3 of a DMA_BLOCK preceded by 3x DMAPAD in slots 0..2.
    mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
    mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
    mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
    mga_emit(m, kMgaWiAddr2, ucode_pa | 3u); // MGA_WMODE_START
    m->warp_active_pipe = pipe;
    m->tex_stages    = 0u;
    m->tex_valid_mask = 0u;
}

// Places the microcode of the pipes in use into the DMA memory, at multiples of 256 bytes. The file has Linux ihex_binrec
// records of be32 address, be16 length and data, padded to 4 bytes, one per pipe.
bool mga_install_warp(MgaDev* m, const uint8_t* fw, size_t len) {
    constexpr uint32_t kPipes[6] = {kMgaWarpPipeT1, kMgaWarpPipeT2, kMgaWarpPipeT1F, kMgaWarpPipeT2F, kMgaWarpPipeT1SF, kMgaWarpPipeT2SF};
    const uint32_t count = mga_is_g200(m) ? 8u : 16u;
    auto* dst = reinterpret_cast<uint8_t*>(m->dma_va + m->warp_ucode_off);
    uint32_t used = 0;
    size_t off = 0;
    for (uint32_t i = 0; i < count && off + 6u <= len; ++i) {
        const uint32_t n = static_cast<uint32_t>(fw[off + 4]) << 8 | fw[off + 5];
        if (n == 0u || off + 6u + n > len) break;
        for (uint32_t k = 0; k < 6u; ++k) {
            if (kPipes[k] != i || used + n > m->vtx_off - m->warp_ucode_off) continue;
            for (uint32_t b = 0; b < n; ++b) dst[used + b] = fw[off + 6u + b];
            m->warp_pipe_pa[k] = m->dma_pa + m->warp_ucode_off + used;
            used = (used + n + 255u) & ~255u;
        }
        off = (off + 6u + n + 3u) & ~size_t(3u);
    }
    return m->warp_pipe_pa[0] && (mga_is_g200(m) || m->warp_pipe_pa[1]);
}

bool mga_load_warp_fw(abi::IoRing& ring, MgaDev* m) {
    const bool g200 = mga_is_g200(m);
    const char* const kPaths[2] = {
        g200 ? "/nfs/firmware/matrox/g200_warp.fw" : "/nfs/firmware/matrox/g400_warp.fw",
        g200 ? "/lib/firmware/matrox/g200_warp.fw" : "/lib/firmware/matrox/g400_warp.fw",
    };
    int32_t fd = -1;
    for (const char* p : kPaths) {
        int32_t r = abi::kErrAgain;
        for (uint32_t tries = 0; tries < 256u && r == abi::kErrAgain; ++tries) {
            r = usr::p9_open(ring, p, abi::kOpenRead);
            if (r == abi::kErrAgain) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 138));
            }
        }
        if (r >= 0) { fd = r; break; }
    }
    if (fd < 0) { m->base.hw_warp_info = 2u; return false; }

    const int32_t shmid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096u, 0, 132));
    if (shmid <= 0) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 133));
        m->base.hw_warp_info = 3u;
        return false;
    }
    const uintptr_t shm_va = usr::shm_map(ring, static_cast<uint32_t>(shmid), 4096u);
    if (shm_va == 0) {
        usr::shm_unmap(ring, static_cast<uint32_t>(shmid));
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 133));
        m->base.hw_warp_info = 4u;
        return false;
    }
    static uint8_t fw_buf[20480];
    size_t fw_len = 0;
    const auto* sbuf = reinterpret_cast<const uint8_t*>(shm_va);
    while (fw_len < sizeof(fw_buf)) {
        size_t ch = sizeof(fw_buf) - fw_len;
        if (ch > 1024u) ch = 1024u;
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, static_cast<uint32_t>(ch), 0, 135);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = static_cast<uint32_t>(shmid);
        rd.offset = 0;
        rd.aux[1] = fw_len;
        int32_t rr = abi::kErrAgain;
        for (uint32_t tries = 0; tries < 256u && rr == abi::kErrAgain; ++tries) {
            rr = usr::ring_call(ring, rd);
            if (rr == abi::kErrAgain) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 139));
            }
        }
        if (rr <= 0) break;
        const size_t got = (static_cast<size_t>(rr) < ch) ? static_cast<size_t>(rr) : ch;
        for (size_t i = 0; i < got; ++i) fw_buf[fw_len + i] = sbuf[i];
        fw_len += got;
        if (got < ch) break;
    }
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 136));
    usr::shm_unmap(ring, static_cast<uint32_t>(shmid));

    if (!mga_install_warp(m, fw_buf, fw_len)) { m->base.hw_warp_info = 500000u + static_cast<uint32_t>(fw_len); return false; }
    mga_mb();
    if (!mga_warp_hw_init(m)) return false;
    m->warp_enabled = true;
    return true;
}

bool mga_warp_hw_init(MgaDev* m) {
    // Initialize WARP engine (mga_warp.c:127-160); also called after mga_engine_reset().
    const uintptr_t mmio = m->mmio;
    const bool g200 = mga_is_g200(m);
    mga_wait_idle_mmio(mmio);
    if (g200) {
        w32(mmio, kMgaWiAddr,  0u);          // MGA_WMODE_SUSPEND
        w32(mmio, kMgaWGetMsb, 0x00001606u);
        w32(mmio, kMgaWVtxSz,  7u);
    } else {
        w32(mmio, kMgaWiAddr2,    0u);       // MGA_WMODE_SUSPEND
        w32(mmio, kMgaWGetMsb,    0x00000E00u);
        w32(mmio, kMgaWVtxSz,     0x00001807u);
        w32(mmio, kMgaWAcceptSeq, 0x18000000u);
    }
    w32(mmio, kMgaWMisc, 0x0000000Bu); // WUCODECACHE (1<<0) | WMASTER (1<<1) | WCACHEFLUSH (1<<3)
    const uint32_t wmisc = r32(mmio, kMgaWMisc);
    if (wmisc != 0x00000003u) { m->base.hw_warp_info = 600000u + (wmisc & 0xFFFFu); return false; }
    m->warp_active_pipe = 0xFFu;
    m->tex_valid_mask = 0u;
    m->tex_trans_set = false;
    m->vtx_open = false;
    m->vtx_open_bytes = 0u;
    return true;
}

// --- PipeLevel::kFixed: triangles of the shared T&L layer, clears, textures and blits of the pipe commands ---

// Pixel (0, 0) of a surface and its pitch in pixels
bool mga_surface(const pipe::Surface& s, uint32_t& off, uint32_t& pitch) {
    const uint32_t cpp = pipe::fmt_info(s.fmt).bytes;
    if (s.pitch) {
        off = static_cast<uint32_t>(s.mem.vram), pitch = s.pitch / cpp;
    } else {
        pipe::Texture t;
        t.target = s.target, t.fmt = s.fmt, t.width = s.tex_width, t.height = s.tex_height, t.levels = s.levels;
        off = static_cast<uint32_t>(s.mem.vram) + s.layer * face_size(t) + level_offset(t, s.level), pitch = level_pitch(t, s.level);
    }
    return pitch && !(pitch & 31u) && pitch < 4096u && s.height < 4096u;
}

// Part of a w x h target inside the scissor, false: none
bool mga_clip_rect(const pipe::State& st, uint32_t w, uint32_t h, pipe::Rect& r) {
    r = {0, 0, w, h};
    if (!st.scissor_en) return w && h;
    const pipe::Rect& s = st.scissor;
    if (s.x >= w || s.y >= h || !s.w || !s.h) return false;
    r = {s.x, s.y, s.w < w - s.x ? s.w : w - s.x, s.h < h - s.y ? s.h : h - s.y};
    return true;
}

bool mga_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    const bool all = c.mask & abi::kPipeClearNoMasks;
    uint32_t off, pitch;
    pipe::Rect r;
    if (const pipe::Surface& s = st.color[0]; (c.mask & abi::kPipeClearColor) && st.ncolor && s.valid()) {
        if (!mga_surface(s, off, pitch)) return pipe_decline(*self, "clear: colour pitch", s.width);
        const uint32_t cpp = pipe::fmt_info(s.fmt).bytes, v = pack_constant(c.color);
        uint32_t px = v;
        if (cpp == 2) {
            auto field = [&c](uint32_t i, uint32_t max) { return static_cast<uint32_t>(fm::iround(fm::clamp(c.color[i], 0.0f, 1.0f) * static_cast<float>(max))); };
            px = field(0, 31) << 11 | field(1, 63) << 5 | field(2, 31), px |= px << 16;
        }
        if (mga_clip_rect(st, s.width, s.height, r)) mga_fill(m, off, pitch, cpp, r, px, plane_mask(s.fmt, all ? 15u : st.blend[0].color_mask));
    }
    if (const pipe::Surface& s = st.zs; (c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil)) && s.valid()) {
        if (!mga_surface(s, off, pitch)) return pipe_decline(*self, "clear: depth pitch", s.width);
        const bool z = (c.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write), z16 = s.fmt == PipeFmt::kZ16Unorm;
        const double d = static_cast<double>(fm::clamp(c.depth, 0.0f, 1.0f));
        const uint32_t sten = !z16 && (c.mask & abi::kPipeClearStencil) ? (all ? 255u : st.ds.front.writemask) : 0u;
        uint32_t px = static_cast<uint32_t>(static_cast<int32_t>(d * (z16 ? 65535.0 : 16777215.0) + 0.5));
        px = z16 ? px | px << 16 : px << 8 | uint32_t{c.stencil};
        if (mga_clip_rect(st, s.width, s.height, r)) mga_fill(m, off, pitch, z16 ? 2 : 4, r, px, (z ? z16 ? ~0u : 0xffffff00u : 0u) | sten);
    }
    return true;
}

// False: nothing to draw, or with `failed` set nothing the hardware can do
bool mga_prepare_uncached(MgaDev* m, const pipe::State& st, const tnl::Batch& b, bool warp, MgaDraw& d, bool& failed) {
    const FbDev* dev = &m->base;
    const bool g400 = mga_is_g400(m);
    const pipe::Surface &color = st.color[0], &zs = st.zs;
    const bool has_color = st.ncolor && color.valid();
    uint32_t zpitch = 0;
    failed = true;
    if (has_color && !mga_surface(color, d.dst, d.pitch)) return pipe_decline(*dev, "draw: colour pitch", color.width);
    if (zs.valid() && !mga_surface(zs, d.z, zpitch)) return pipe_decline(*dev, "draw: depth pitch", zs.width);
    if (has_color && zs.valid() && zpitch != d.pitch) return pipe_decline(*dev, "draw: depth pitch differs from colour", zpitch);
    if (!has_color && !zs.valid()) return pipe_decline(*dev, "draw: no target");
    failed = false;
    if (!has_color) d.dst = d.z, d.pitch = zpitch, d.planes = 0; // depth only
    uint32_t w = has_color ? color.width : zs.width, h = has_color ? color.height : zs.height;
    if (has_color && zs.valid()) w = w < zs.width ? w : zs.width, h = h < zs.height ? h : zs.height;
    if (!mga_clip_rect(st, w, h, d.clip)) return false;

    const bool z24 = zs.fmt == PipeFmt::kZ24UnormS8Uint, stencil = st.ds.stencil && z24;
    const uint32_t stipple = b.fill && (st.rs.flags & abi::kPipeRsPolyStipple) ? stipple_index(dev, st, h) : 0u;
    if (!dwgctl(dev, st, stencil, stipple, d.dwgctl)) return false;
    if (stencil) stencil_regs(dev, st, d.stencil, d.stencilctl);
    if (has_color) d.planes = plane_mask(color.fmt, st.blend[0].color_mask);
    d.use_z = zs.valid(), d.zscale = z24 ? 16777215.0f / 16777216.0f : 65535.0f / 65536.0f;
    d.maccess = (pipe::fmt_info(has_color ? color.fmt : zs.fmt).bytes == 2 ? 1u : 2u) | (z24 ? kMgaMaZWidth24 : 0u);

    uint32_t units = tnl::tex_units(st);
    for (uint32_t n = units; n; n &= n - 1) {
        const auto u = static_cast<uint32_t>(__builtin_ctz(n));
        const pipe::Texture& t = st.tex[1][u].tex;
        if (sampled_fmt(t.fmt) && t.driver_layout && !(t.width & (t.width - 1u)) && !(t.height & (t.height - 1u))) continue;
        note(dev, "texture of this size or format"), units &= ~(1u << u);
    }
    d.c = g400 ? combine_g400(dev, st, units, warp) : combine_g200(dev, st, units);
    d.sum = pipe::color_sum(*st.ff) && warp && d.c.stages;
    if (d.sum) d.c.ctl2 |= kTc2Specular;
    else if (pipe::color_sum(*st.ff) && d.c.stages) note(dev, "colour sum without WARP microcode");
    for (uint32_t i = 0; i < d.c.stages; ++i) {
        const pipe::TexBinding& tb = st.tex[1][d.c.unit[i]];
        d.tex[i] = texture_regs(dev, tb, d.c, g400, warp);
        if (d.c.stages == 2) d.tex[i].ctl2 |= kTc2Dual | (i ? kTc2Map1 : 0u);
        if (tb.tex.target == abi::PipeTexTarget::kCube) {
            d.cube_mask |= static_cast<uint8_t>(1u << i);
            d.cube_face_bytes[i] = face_size(tb.tex);
            d.repeat[i][0] = d.repeat[i][1] = false;
        } else {
            for (uint32_t k = 0; k < 2; ++k) d.repeat[i][k] = tb.samp.wrap[k] == abi::PipeWrap::kRepeat || tb.samp.wrap[k] == abi::PipeWrap::kMirroredRepeat;
        }
    }
    d.alphactrl = alphactrl(dev, st, d.c.alpha_sel);
    d.dwgctl |= d.c.stages ? kDwgTexTrap : kDwgTrap;
    if (st.ff->fog != abi::PipeFog::kOff) {
        if (warp) d.fog = true, d.maccess |= kMgaMaFogEn, d.fog_color = pack_constant(st.ff->fog_color) & 0xffffffu;
        else note(dev, "fog without WARP microcode");
    }
    return true;
}

bool mga_prepare(MgaDev* m, const pipe::State& st, const tnl::Batch& b, bool warp, MgaDraw& d, bool& failed) {
    if (&st == m->prep_st && st.gen_render && st.gen_render == m->prep_gen && b.fill == m->prep_fill && warp == m->prep_warp) {
        d = g_prep_draw;
        failed = m->prep_failed;
        return m->prep_ok;
    }
    const bool ok = mga_prepare_uncached(m, st, b, warp, d, failed);
    m->prep_st = &st, m->prep_gen = st.gen_render, m->prep_fill = b.fill, m->prep_warp = warp, m->prep_ok = ok, m->prep_failed = failed;
    if (ok) g_prep_draw = d;
    return ok;
}

// Registers both ways of drawing share, except DWGCTL
void mga_draw_state(MgaDev* m, const MgaDraw& d) {
    if (mga_is_g400(m) && d.c.stages) {
        mga_set_reg(m, m->last_tdual0, kMgaTDualStage0, d.c.td[0]);
        mga_set_reg(m, m->last_tdual1, kMgaTDualStage1, d.c.td[1]);
        if (d.c.bump) {
            mga_set_reg(m, m->last_bump_mat[0], kMgaBumpMat00, d.c.bump_mat[0]);
            mga_set_reg(m, m->last_bump_mat[1], kMgaBumpMat01, d.c.bump_mat[1]);
            mga_set_reg(m, m->last_bump_mat[2], kMgaBumpMat10, d.c.bump_mat[2]);
            mga_set_reg(m, m->last_bump_mat[3], kMgaBumpMat11, d.c.bump_mat[3]);
            mga_set_reg(m, m->last_bump_scale, kMgaBumpScale, d.c.bump_scale);
            mga_set_reg(m, m->last_bump_offset, kMgaBumpOffset, d.c.bump_offset);
        }
    }
    if (d.fog) mga_set_reg(m, m->last_fogcol, kMgaFogCol, d.fog_color);
    if (d.use_z) mga_set_reg(m, m->last_z_off, kMgaZOrg, d.z);
    mga_set_reg(m, m->last_maccess, kMgaMAccess, d.maccess);
    if (mga_is_g400(m)) {
        mga_set_reg(m, m->last_stencil, kMgaStencil, d.stencil);
        mga_set_reg(m, m->last_stencilctl, kMgaStencilCtl, d.stencilctl);
    }
    mga_set_reg(m, m->last_pitch, kMgaPitch, d.pitch);
    mga_set_reg(m, m->last_src_off, kMgaSrcOrg, d.dst);
    mga_set_reg(m, m->last_dst_off, kMgaDstOrg, d.dst);
    mga_set_reg(m, m->last_fcol, kMgaFCol, d.c.fcol);
    mga_set_reg(m, m->last_alphactrl, kMgaAlphaCtrl, d.alphactrl);
}

void mga_tex_regs(MgaDev* m, uint32_t stage, const TexRegs& t, const TexRegs* prev, bool warp, uint32_t& cur_ctl2) {
    if (!prev || cur_ctl2 != t.ctl2) {
        mga_emit(m, kMgaTexCtl2, t.ctl2);
        cur_ctl2 = t.ctl2;
    }
    if (!prev || prev->ctl != t.ctl) mga_emit(m, kMgaTexCtl, t.ctl);
    if (!prev || prev->filter != t.filter) mga_emit(m, kMgaTexFilter, t.filter);
    if (!prev || prev->border != t.border) mga_emit(m, kMgaTexBorder, t.border);
    constexpr uintptr_t kOrg[5] = {kMgaTexOrg, kMgaTexOrg1, kMgaTexOrg2, kMgaTexOrg3, kMgaTexOrg4};
    if (!prev || prev->org[0] != t.org[0]) mga_emit(m, kOrg[0], t.org[0]);
    const bool has_mips = (t.filter & 0x0Fu) != 0u || (prev && (prev->filter & 0x0Fu) != 0u);
    if (has_mips) {
        for (uint32_t i = 1; i < 5; ++i)
            if (!prev || prev->org[i] != t.org[i]) mga_emit(m, kOrg[i], t.org[i]);
    }
    const bool wh_changed = !prev || prev->width != t.width || prev->height != t.height;
    if (!prev || prev->width != t.width) mga_emit(m, kMgaTexWidth, t.width);
    if (!prev || prev->height != t.height) mga_emit(m, kMgaTexHeight, t.height);
    if (wh_changed && warp && mga_is_g200(m)) {
        mga_emit(m, kMgaWr24, t.width);
        mga_emit(m, kMgaWr34, t.height);
    } else if (wh_changed && warp) {
        if (!stage && !prev) mga_emit(m, kMgaWr52, 0x40u), mga_emit(m, kMgaWr60, 0x40u);
        if (!prev || prev->width != t.width) mga_emit(m, stage ? kMgaWr52 : kMgaWr54, t.width);
        if (!prev || prev->height != t.height) mga_emit(m, stage ? kMgaWr60 : kMgaWr62, t.height);
    }
    if (!m->tex_trans_set) {
        mga_emit(m, kMgaTexTrans, 0xffffu);
        mga_emit(m, kMgaTexTransHi, 0xffffu);
        m->tex_trans_set = true;
    }
}

void mga_textures(MgaDev* m, const MgaDraw& d, bool warp) {
    if (!d.c.stages) return;
    if (m->tex_stages != d.c.stages || m->tex_warp != warp) {
        m->tex_valid_mask = 0u;
    }
    if (m->tex_valid_mask == ((1u << d.c.stages) - 1u) && m->tex_set[0] == d.tex[0] &&
        (d.c.stages == 1 || m->tex_set[1] == d.tex[1]))
        return;
    uint32_t cur_ctl2 = (m->tex_valid_mask & 1u) ? m->tex_set[0].ctl2 : 0xFFFFFFFFu;
    for (uint32_t i = 0; i < d.c.stages; ++i) {
        const bool valid = (m->tex_valid_mask & (1u << i)) != 0u;
        if (valid && m->tex_set[i] == d.tex[i]) continue;
        mga_tex_regs(m, i, d.tex[i], valid ? &m->tex_set[i] : nullptr, warp, cur_ctl2);
        m->tex_set[i] = d.tex[i];
        m->tex_valid_mask |= static_cast<uint8_t>(1u << i);
    }
    if (cur_ctl2 != d.tex[0].ctl2) mga_emit(m, kMgaTexCtl2, d.tex[0].ctl2);
    m->tex_stages = d.c.stages, m->tex_warp = warp;
}

uint32_t mga_twice(uint32_t argb) {
    uint32_t r = argb & 0xff000000u;
    for (uint32_t k = 0; k < 24; k += 8) {
        const uint32_t c = (argb >> k & 255u) * 2u;
        r |= (c < 255u ? c : 255u) << k;
    }
    return r;
}
void mga_coords(const FbDev* dev, const MgaDraw& d, const tnl::Batch& b, uint32_t first, MgaCoords& o) {
    for (uint32_t i = 0; i < d.c.stages; ++i) {
        if (d.cube_mask & (1u << i)) {
            float sx = 0.0f, sy = 0.0f, sz = 0.0f;
            float dirs[3][3];
            for (uint32_t k = 0; k < 3; ++k) {
                const float* t = b.tex(first + k, d.c.unit[i]);
                if (!i) o.q[k] = 1.0f;
                dirs[k][0] = t[0], dirs[k][1] = t[1], dirs[k][2] = t[2];
                sx += t[0], sy += t[1], sz += t[2];
            }
            float du = 0.0f, dv = 0.0f;
            const uint32_t face = cube_project(sx, sy, sz, du, dv);
            o.face[i] = static_cast<uint8_t>(face);
            for (uint32_t k = 0; k < 3; ++k) {
                const float x = dirs[k][0], y = dirs[k][1], z = dirs[k][2];
                float ma = 1.0f, sc = 0.0f, tc = 0.0f;
                switch (face) {
                    case 0u: ma = x;  sc = -z; tc = -y; break;
                    case 1u: ma = -x; sc =  z; tc = -y; break;
                    case 2u: ma = y;  sc =  x; tc =  z; break;
                    case 3u: ma = -y; sc =  x; tc = -z; break;
                    case 4u: ma = z;  sc =  x; tc = -y; break;
                    default: ma = -z; sc = -x; tc = -y; break;
                }
                const float inv = 0.5f / (ma > 1e-6f ? ma : 1e-6f);
                o.u[i][k][0] = fm::clamp(sc * inv + 0.5f, 0.0f, 1.0f);
                o.u[i][k][1] = fm::clamp(tc * inv + 0.5f, 0.0f, 1.0f);
            }
            continue;
        }
        for (uint32_t k = 0; k < 3; ++k) {
            const float* t = b.tex(first + k, d.c.unit[i]);
            if (t[3] == 1.0f) {
                if (!i) o.q[k] = 1.0f;
                else if (fm::fabs(1.0f - o.q[k]) > 1e-4f * o.q[k]) note(dev, "projective texture on one of two units");
                o.u[i][k][0] = t[0], o.u[i][k][1] = t[1];
            } else {
                const float q = t[3] > 1e-6f ? t[3] : 1e-6f;
                if (!i) o.q[k] = q;
                else if (fm::fabs(q - o.q[k]) > 1e-4f * q) note(dev, "projective texture on one of two units");
                o.u[i][k][0] = t[0] / q, o.u[i][k][1] = t[1] / q;
            }
        }
        for (uint32_t c = 0; c < 2; ++c) {
            if (!d.repeat[i][c]) continue;
            const float lo = fm::min(fm::min(o.u[i][0][c], o.u[i][1][c]), o.u[i][2][c]);
            if (!(fm::fabs(lo) < 1e6f) || (lo >= 0.0f && lo < 1.0f)) continue;
            const float by = fm::floor(lo);
            for (uint32_t k = 0; k < 3; ++k) o.u[i][k][c] -= by;
        }
    }
}

bool mga_draw_warp(MgaDev* m, const MgaDraw& d, const tnl::Batch& b) {
    const bool two = d.c.stages == 2;
    const uint32_t words = two ? 10u : 8u, tri_bytes = words * 12u, pipe = two ? kMgaWarpPipeT2SF : kMgaWarpPipeT1SF;
    const uint32_t most = kMgaVtxChunk / tri_bytes;
    for (uint32_t done = 0, tris = b.verts / 3u; done < tris;) {
        uint32_t n = tris - done < most ? tris - done : most;
        // Before the vertices, as the G200 sends all and waits here. The switch flushes the units with a pixel at the origin.
        if (m->warp_active_pipe != pipe) {
            mga_set_clip(m, 1, 1, 2, 2, d.pitch, 0);
            mga_emit_warp_pipe(m, pipe);
        }
        // for all registers, too: the buffers must not start again in between
        if (!mga_dma_room(m, 1024u, n * tri_bytes)) return false;
        const uint32_t off = m->vtx_off + m->vtx_tail;
        auto* out = reinterpret_cast<uint32_t*>(m->dma_va + off);
        uint8_t cur_face[2] = {0u, 0u};
        uint32_t emitted = 0u;
        for (uint32_t t = 0; t < n; ++t) {
            MgaCoords tc;
            if (d.c.stages) mga_coords(&m->base, d, b, (done + t) * 3u, tc);
            if (d.cube_mask) {
                if (t == 0u) {
                    cur_face[0] = tc.face[0], cur_face[1] = tc.face[1];
                } else if (((d.cube_mask & 1u) && tc.face[0] != cur_face[0]) ||
                           ((d.cube_mask & 2u) && tc.face[1] != cur_face[1])) {
                    break; // split batch when cube face changes
                }
            }
            for (uint32_t k = 0; k < 3; ++k, out += words) {
                const tnl::Vertex& v = b.vertex((done + t) * 3u + k);
                const uint32_t argb = d.sum ? v.argb : tnl::color_with_spec(v);
                // the WARP samples at integer coordinates, rows 1/8 pixel lower
                out[0] = abi::cpu_to_le32(fm::bits(v.x - 0.5f));
                out[1] = abi::cpu_to_le32(fm::bits(v.y - 0.375f));
                out[2] = abi::cpu_to_le32(fm::bits(v.z * d.zscale));
                out[3] = abi::cpu_to_le32(fm::bits(d.c.stages ? v.rhw * tc.q[k] : v.rhw));
                out[4] = abi::cpu_to_le32(d.c.double_color ? mga_twice(argb) : argb);
                out[5] = abi::cpu_to_le32((d.fog ? v.spec & 0xff000000u : 0xff000000u) | (d.sum ? v.spec & 0xffffffu : 0u));
                if (d.c.stages) {
                    out[6] = abi::cpu_to_le32(fm::bits(tc.u[0][k][0]));
                    out[7] = abi::cpu_to_le32(fm::bits(tc.u[0][k][1]));
                    if (two) {
                        out[8] = abi::cpu_to_le32(fm::bits(tc.u[1][k][0]));
                        out[9] = abi::cpu_to_le32(fm::bits(tc.u[1][k][1]));
                    }
                } else {
                    out[6] = 0u;
                    out[7] = 0u;
                }
            }
            ++emitted;
        }
        const uint32_t bytes = emitted * tri_bytes;
        m->vtx_tail += (bytes + kMgaVtxAlign - 1u) & ~(kMgaVtxAlign - 1u);
        mga_set_clip(m, d.clip.x, d.clip.y, d.clip.x + d.clip.w, d.clip.y + d.clip.h, d.pitch, 0);
        if (d.cube_mask) {
            MgaDraw df = d;
            for (uint32_t i = 0; i < df.c.stages; ++i) {
                if (!(df.cube_mask & (1u << i))) continue;
                const uint32_t foff = cur_face[i] * df.cube_face_bytes[i];
                df.tex[i].org[0] += foff;
                if (!mga_is_g400(m))
                    for (uint32_t l = 1; l < 5; ++l) df.tex[i].org[l] += foff;
            }
            mga_textures(m, df, true);
        } else {
            mga_textures(m, d, true);
        }
        mga_draw_state(m, d);
        mga_set_reg(m, m->last_dwgctl, kMgaDwgCtl, d.dwgctl);
        mga_begin(m, d.planes, 0);
        const uint32_t pa = m->dma_pa + off;
        mga_align_block(m);
        mga_emit(m, kMgaDmaPad, 0u);
        mga_emit(m, kMgaDmaPad, 0u);
        mga_emit(m, kMgaSecAddress, pa | 3u); // MGA_DMA_VERTEX
        mga_emit(m, kMgaSecEnd, pa + bytes);
        mga_end(m, d.planes, 0);
        done += emitted;
        if (m->vtx_tail - m->vtx_start >= kMgaVtxChunk && mga_dma_poll(m)) mga_dma_kick(m); // the card starts while the CPU goes on
    }
    return true;
}

// One triangle through the trapezoid registers, for cards without WARP microcode: edges at whole pixels
void mga_trapezoids(MgaDev* m, const MgaDraw& d, const tnl::Batch& b, uint32_t first) {
    MgaCoords tc;
    mga_coords(&m->base, d, b, first, tc);
    float qmax = 0.0f, q[3];
    for (uint32_t k = 0; k < 3; ++k) q[k] = b.vertex(first + k).rhw * (d.c.stages ? tc.q[k] : 1.0f), qmax = fm::max(qmax, q[k]);
    enum { kZ, kR, kG, kB, kA, kS, kT, kQ, kAttrs };
    struct Corner {
        int32_t x, y;
        double a[kAttrs];
    } c[3];
    for (uint32_t k = 0; k < 3; ++k) {
        const tnl::Vertex& v = b.vertex(first + k);
        uint32_t argb = tnl::color_with_spec(v);
        if (d.c.double_color) argb = mga_twice(argb);
        c[k].x = -fm::ifloor(0.5f - v.x), c[k].y = -fm::ifloor(0.5f - v.y); // first pixel with its centre inside
        // Z in 15 bits above 16 of fraction, colours above 15, coordinates above 24
        c[k].a[kZ] = static_cast<double>(v.z) * 32767.5 * 65536.0;
        for (uint32_t i = 0; i < 4; ++i) c[k].a[kR + i] = static_cast<double>(argb >> (i == 3 ? 24u : 16u - 8u * i) & 255u) * 32768.0;
        const float qn = qmax > 0.0f ? q[k] / qmax : 1.0f;
        for (uint32_t i = 0; i < 2; ++i) c[k].a[kS + i] = d.c.stages ? static_cast<double>(tc.u[0][k][i] * qn) * 16777216.0 : 0.0;
        c[k].a[kQ] = static_cast<double>(qn) * 16777216.0;
    }
    auto order = [&c](uint32_t i, uint32_t j) {
        if (c[i].y <= c[j].y) return;
        const Corner t = c[i];
        c[i] = c[j], c[j] = t;
    };
    order(0, 1), order(1, 2), order(0, 1);
    const int32_t dx1 = c[1].x - c[0].x, dy1 = c[1].y - c[0].y, dx2 = c[2].x - c[0].x, dy2 = c[2].y - c[0].y;
    const int32_t cross = dx1 * dy2 - dx2 * dy1; // corners are within -2049 and 4097 pixels (tnl::kPointReach)
    if (!cross) return;
    const uint32_t from = cross < 0 && !dy1 ? 1 : 0; // the corner the left edge starts at
    const double area = 1.0 / static_cast<double>(cross);
    auto setup = [&](uint32_t i, uintptr_t start, uintptr_t inc_x, uintptr_t inc_y, double max) {
        const double a1 = c[1].a[i] - c[0].a[i], a2 = c[2].a[i] - c[0].a[i], v = c[from].a[i];
        mga_emit(m, start, i >= kS ? clamp_zslope(v) : clamp_z15(v < max ? v : max));
        mga_emit(m, inc_x, clamp_zslope((a1 * dy2 - a2 * dy1) * area));
        mga_emit(m, inc_y, clamp_zslope((dx1 * a2 - dx2 * a1) * area));
    };
    constexpr double kColorMax = 255.0 * 32768.0 + 32767.0;
    if (d.use_z) setup(kZ, kMgaDr0, kMgaDr2, kMgaDr3, 2147483647.0);
    setup(kR, kMgaDr4, kMgaDr6, kMgaDr7, kColorMax);
    setup(kG, kMgaDr8, kMgaDr10, kMgaDr11, kColorMax);
    setup(kB, kMgaDr12, kMgaDr14, kMgaDr15, kColorMax);
    setup(kA, kMgaAlphaStart, kMgaAlphaXInc, kMgaAlphaYInc, kColorMax);
    if (d.c.stages) {
        setup(kS, kMgaTmr6, kMgaTmr0, kMgaTmr1, 0.0);
        setup(kT, kMgaTmr7, kMgaTmr2, kMgaTmr3, 0.0);
        setup(kQ, kMgaTmr8, kMgaTmr4, kMgaTmr5, 0.0);
    }
    const MgaEdge e02 = make_edge(c[0].x, c[0].y, c[2].x, c[2].y), e01 = make_edge(c[0].x, c[0].y, c[1].x, c[1].y),
                  e12 = make_edge(c[1].x, c[1].y, c[2].x, c[2].y);
    mga_emit(m, kMgaYDst, static_cast<uint32_t>(c[0].y));
    if (cross > 0) {
        emit_left_edge(m, e02);
        if (dy1) emit_right_edge(m, e01), emit_trap_run(m, e02, e01, dy1);
        if (c[2].y > c[1].y) emit_right_edge(m, e12), emit_trap_run(m, e02, e12, c[2].y - c[1].y);
    } else {
        emit_right_edge(m, e02);
        if (dy1) emit_left_edge(m, e01), emit_trap_run(m, e01, e02, dy1);
        if (c[2].y > c[1].y) emit_left_edge(m, e12), emit_trap_run(m, e12, e02, c[2].y - c[1].y);
    }
}

void mga_vtx_close(MgaDev* m, bool may_kick) {
    if (!m->vtx_open) return;
    m->vtx_open = false;
    if (m->vtx_open_bytes > 0u) {
        m->vtx_tail += (m->vtx_open_bytes + kMgaVtxAlign - 1u) & ~(kMgaVtxAlign - 1u);
        const uint32_t pa = m->dma_pa + m->vtx_open_off;
        mga_align_block(m);
        mga_emit(m, kMgaDmaPad, 0u);
        mga_emit(m, kMgaDmaPad, 0u);
        mga_emit(m, kMgaSecAddress, pa | 3u); // MGA_DMA_VERTEX
        mga_emit(m, kMgaSecEnd, pa + m->vtx_open_bytes);
        m->vtx_open_bytes = 0u;
    }
    mga_end(m, m->vtx_open_planes, 0);
    if (may_kick && m->vtx_tail - m->vtx_start >= kMgaVtxChunk && mga_dma_poll(m)) mga_dma_kick(m);
}

bool mga_vtx_open_chunk(MgaDev* m, const MgaDraw& d, const pipe::State* st, bool fill, uint32_t pipe, uint32_t words, tnl::DirectSink& sink) {
    const uint32_t tri_bytes = words * 12u;
    const uint32_t most = kMgaVtxChunk / tri_bytes;
    if (!mga_dma_room(m, 1024u, most * tri_bytes)) return pipe_decline(m->base, "draw: engine reset");
    if (m->warp_active_pipe != pipe) {
        mga_set_clip(m, 1, 1, 2, 2, d.pitch, 0);
        mga_emit_warp_pipe(m, pipe);
    }
    mga_set_clip(m, d.clip.x, d.clip.y, d.clip.x + d.clip.w, d.clip.y + d.clip.h, d.pitch, 0);
    mga_textures(m, d, true);
    mga_draw_state(m, d);
    mga_set_reg(m, m->last_dwgctl, kMgaDwgCtl, d.dwgctl);
    mga_begin(m, d.planes, 0);
    m->vtx_open = true;
    m->vtx_open_off = m->vtx_off + m->vtx_tail;
    m->vtx_open_bytes = 0u;
    m->vtx_open_cap = most * tri_bytes;
    m->vtx_open_words = words;
    m->vtx_open_planes = d.planes;
    m->vtx_open_pipe = pipe;
    m->vtx_open_gen = st ? st->gen_render : 0u;
    m->vtx_open_st = st;
    m->vtx_open_fill = fill;
    sink.dst = reinterpret_cast<uint32_t*>(m->dma_va + m->vtx_open_off);
    sink.tri_left = most;
    return true;
}

bool mga_draw_flush_chunk(FbDev* self, tnl::DirectSink& sink, bool more) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (sink.tri_emitted > 0u) {
        m->vtx_open_bytes += sink.tri_emitted * sink.words * 12u;
        sink.tri_emitted = 0u;
    }
    if (more) {
        const MgaDraw& d = *g_direct_draw;
        const pipe::State* st = m->vtx_open_st;
        const bool fill = m->vtx_open_fill;
        const uint32_t pipe = m->vtx_open_pipe;
        mga_vtx_close(m, true);
        return mga_vtx_open_chunk(m, d, st, fill, pipe, sink.words, sink);
    }
    if (m->vtx_open && m->vtx_open_bytes >= m->vtx_open_cap) mga_vtx_close(m, true);
    return true;
}

bool mga_draw_begin(FbDev* self, const pipe::State& st, bool fill, tnl::DirectSink& sink, bool& nothing, bool& failed) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    nothing = false, failed = false;
    const bool warp = m->warp_enabled && m->dma_enabled && m->warp_pipe_pa[4] && (mga_is_g200(m) || m->warp_pipe_pa[5]);
    if (!warp) return false;
    if (&st != m->prep_st || !st.gen_render || st.gen_render != m->prep_gen || fill != m->prep_fill || !m->prep_warp) {
        tnl::Batch dummy{};
        dummy.fill = fill;
        g_prep_draw = MgaDraw{};
        const bool ok = mga_prepare_uncached(m, st, dummy, true, g_prep_draw, failed);
        m->prep_st = &st, m->prep_gen = st.gen_render, m->prep_fill = fill, m->prep_warp = true, m->prep_ok = ok, m->prep_failed = failed;
        if (!ok) {
            nothing = !failed;
            return false;
        }
    } else if (!m->prep_ok) {
        failed = m->prep_failed;
        nothing = !failed;
        return false;
    }
    g_direct_draw = &g_prep_draw;
    const MgaDraw& d = g_prep_draw;
    if (d.cube_mask) return false; // cube maps use per-triangle face selection in mga_draw_warp
    const uint32_t words = d.c.stages == 2 ? 10u : 8u;
    const uint32_t pipe = mga_select_warp_pipe(m, d);
    sink = tnl::DirectSink{};
    sink.words = words;
    sink.stages = d.c.stages;
    sink.unit[0] = d.c.unit[0], sink.unit[1] = d.c.unit[1];
    for (uint32_t i = 0; i < 2u; ++i)
        for (uint32_t c = 0; c < 2u; ++c) sink.repeat[i][c] = d.repeat[i][c];
    sink.sum = d.sum, sink.fog = d.fog, sink.double_color = d.c.double_color;
    sink.zscale = d.zscale;
    sink.x_bias = -0.5f, sink.y_bias = -0.375f;
    sink.flush = mga_draw_flush_chunk;
    if (m->vtx_open && m->vtx_open_st == &st && st.gen_render && m->vtx_open_gen == st.gen_render &&
        m->vtx_open_fill == fill && m->vtx_open_pipe == pipe && m->vtx_open_words == words) {
        const uint32_t tri_bytes = words * 12u;
        const uint32_t rem = (m->vtx_open_cap - m->vtx_open_bytes) / tri_bytes;
        if (rem > 0u) {
            sink.dst = reinterpret_cast<uint32_t*>(m->dma_va + m->vtx_open_off + m->vtx_open_bytes);
            sink.tri_left = rem;
            return true;
        }
    }
    if (m->vtx_open) mga_vtx_close(m, true);
    if (!mga_vtx_open_chunk(m, d, &st, fill, pipe, words, sink)) {
        failed = true;
        return false;
    }
    return true;
}

bool mga_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (m->vtx_open) mga_vtx_close(m, true);
    const bool warp = m->warp_enabled && m->dma_enabled && m->warp_pipe_pa[4] && (mga_is_g200(m) || m->warp_pipe_pa[5]);
    MgaDraw d;
    bool failed;
    if (!mga_prepare(m, st, b, warp, d, failed)) return !failed;
    if (warp) return mga_draw_warp(m, d, b) || pipe_decline(*self, "draw: engine reset");
    const uint32_t org = mga_storm_org(m, d.dst, d.maccess & 2u ? 4u : 2u);
    mga_warp_suspend(m);
    mga_set_clip(m, d.clip.x, d.clip.y, d.clip.x + d.clip.w, d.clip.y + d.clip.h, d.pitch, org);
    mga_textures(m, d, false);
    mga_draw_state(m, d);
    mga_set_reg(m, m->last_dwgctl, kMgaDwgCtl, d.dwgctl);
    mga_begin(m, d.planes, org);
    for (uint32_t i = 0; i + 3 <= b.verts; i += 3) mga_trapezoids(m, d, b, i);
    mga_end(m, d.planes, org);
    m->last_alpha_start = 0xffffffffu, m->alpha_inc_zeroed = false;
    if (!m->dma_enabled) mga_mb();
    return true;
}

// Two texture units, stencil and 24 bits of depth: the trapezoid path has neither
bool mga_dual(const MgaDev* m) { return mga_is_g400(m) && m->warp_pipe_pa[5]; }

bool mga_depth_fmt(const MgaDev* m, PipeFmt f) {
    return f == PipeFmt::kZ16Unorm || (f == PipeFmt::kZ24UnormS8Uint && mga_dual(m));
}

uint64_t mga_pipe_tex_size(FbDev* self, const pipe::Texture& t) {
    const auto* m = reinterpret_cast<const MgaDev*>(self);
    const bool cube = t.target == abi::PipeTexTarget::kCube && mga_is_g400(m);
    const bool flat = t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::k1D || t.target == abi::PipeTexTarget::kRect;
    if (!(flat || cube) || t.samples > 1 || t.width > 2048 || t.height > 2048 || !(sampled_fmt(t.fmt) || mga_depth_fmt(m, t.fmt))) return 0;
    if (flat && t.depth != 1) return 0;
    if (cube && (t.depth != 6 || t.width != t.height)) return 0;
    const bool pow2 = !(t.width & (t.width - 1u)) && !(t.height & (t.height - 1u));
    if (cube) return pow2 ? uint64_t{level_offset(t, t.levels)} * 6u : 0;
    return pow2 || t.levels == 1 ? level_offset(t, t.levels) : 0; // other sizes are render targets only
}

// The card has the stencil value in the low byte of a word, kZ24UnormS8Uint in the high one
uint64_t mga_pipe_zs_size(FbDev*, PipeFmt f, uint32_t, uint32_t h, uint32_t pitch) {
    return f == PipeFmt::kZ24UnormS8Uint ? uint64_t{pitch} * h : 0;
}

// Rows of a level through the aperture, in memory order
bool mga_tex_rows(MgaDev* m, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data, bool write) {
    const uint32_t cpp = pipe::fmt_info(t.fmt).bytes, pitch = level_pitch(t, level) * cpp, row = w * cpp;
    const uint64_t at = t.mem.vram + uint64_t{layer} * face_size(t) + level_offset(t, level);
    if (at + uint64_t{y + h - 1u} * pitch + x * cpp + row > m->base.vram_bytes) return false;
    auto* base = reinterpret_cast<volatile uint8_t*>(m->base.pixels) + at + size_t{y} * pitch + x * cpp;
    for (uint32_t r = 0; r < h; ++r, base += pitch, data += row) {
        if (t.fmt == PipeFmt::kZ24UnormS8Uint) {
            auto* p = reinterpret_cast<volatile uint32_t*>(base);
            for (uint32_t i = 0; i < w; ++i) {
                if (write) {
                    const uint32_t v = abi::rd_le32(data + i * 4u);
                    p[i] = v << 8 | v >> 24;
                } else {
                    const uint32_t v = p[i];
                    abi::wr_le32(data + i * 4u, v >> 8 | v << 24);
                }
            }
            continue;
        }
        uint32_t i = 0;
        auto unit = [&](auto v) {
            auto* p = reinterpret_cast<volatile decltype(v)*>(base + i);
            if (write) {
                __builtin_memcpy(&v, data + i, sizeof(v));
                *p = v;
            } else {
                v = *p;
                __builtin_memcpy(data + i, &v, sizeof(v));
            }
            i += sizeof(v);
        };
        if ((reinterpret_cast<uintptr_t>(base) & 2u) && row) unit(uint16_t{});
        while (i + 4u <= row) unit(uint32_t{});
        if (i < row) unit(uint16_t{});
    }
    return true;
}

// Moves w x h pixels of the image at `at` by the card as bus master, through the vertex buffer: writes become part of
// the list, reads wait for it. zs: depth above stencil there, below it in data. false: not started
bool mga_image_dma(MgaDev* m, uint32_t at, uint32_t pitch, uint32_t cpp, bool zs, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data,
                   bool write) {
    if (m->vtx_open) mga_vtx_close(m, true);
    const uint32_t row = w * cpp;
    if (!m->dma_enabled || mga_is_storm(m) || (cpp != 2u && cpp != 4u) || (at & (kMgaSysAlign - 1u)) || !pitch || (pitch & 31u) || x + w >= 4096u || y + h >= 4096u)
        return false;
    if (at + uint64_t{y + h} * pitch * cpp > m->base.vram_bytes) return false;
    const uint32_t spitch = (w + 31u) & ~31u, sbytes = spitch * cpp;
    if (sbytes + kMgaSysAlign + kMgaVtxAlign > m->vtx_bytes) return false;
    const uint32_t half_rows = m->vtx_bytes > 2u * (kMgaSysAlign + kMgaVtxAlign)
        ? (m->vtx_bytes / 2u - kMgaSysAlign - kMgaVtxAlign) / sbytes : 0u;
    const uint32_t most = fm::max(half_rows ? half_rows : (m->vtx_bytes / 4u / sbytes), 1u);
    auto copy_rows = [&](uint8_t* dst, const uint8_t* src, uint32_t n) {
        if (!zs && sbytes == row) {
            simd::memcpy_fast(dst, src, size_t{n} * row);
            return;
        }
        for (uint32_t r = 0; r < n; ++r) {
            uint8_t* d = dst + size_t{r} * (write ? sbytes : row);
            const uint8_t* s = src + size_t{r} * (write ? row : sbytes);
            if (!zs) {
                simd::memcpy_fast(d, s, row);
            } else {
                for (uint32_t i = 0; i < w; ++i) {
                    const uint32_t v = abi::rd_le32(s + i * 4u);
                    abi::wr_le32(d + i * 4u, write ? v << 8 | v >> 24 : v >> 8 | v << 24);
                }
            }
        }
    };
    // Double-buffered reads: overlap GPU DMA of chunk k+1 with CPU copy of chunk k.
    if (!write && half_rows > 0u && h > half_rows) {
        if (!mga_dma_wait(m)) return false;
        m->vtx_tail = m->vtx_start = 0u;
        const uint32_t half_off[2] = {
            (m->vtx_off + kMgaSysAlign - 1u) & ~(kMgaSysAlign - 1u),
            ((m->vtx_off + m->vtx_bytes / 2u) + kMgaSysAlign - 1u) & ~(kMgaSysAlign - 1u),
        };
        uint32_t cur = 0u, done = 0u;
        uint32_t cur_n = fm::min(h, half_rows);
        mga_copy(m, (m->dma_pa + half_off[0]) | kMgaOrgSystem, spitch, 0, 0, at, pitch, x, y, w, cur_n, cpp);
        mga_dma_kick(m);
        while (done < h) {
            if (!mga_dma_wait(m)) return false;
            mga_mb();
            const uint32_t next_done = done + cur_n;
            const uint32_t next_buf = cur ^ 1u;
            const uint32_t next_n = next_done < h ? fm::min(h - next_done, half_rows) : 0u;
            if (next_n) {
                mga_copy(m, (m->dma_pa + half_off[next_buf]) | kMgaOrgSystem, spitch, 0, 0, at, pitch, x, y + next_done, w, next_n, cpp);
                mga_dma_kick(m);
            }
            copy_rows(data + size_t{done} * row, reinterpret_cast<const uint8_t*>(m->dma_va + half_off[cur]), cur_n);
            done = next_done;
            cur = next_buf;
            cur_n = next_n;
        }
        return true;
    }
    for (uint32_t done = 0; done < h;) {
        const uint32_t n = fm::min(h - done, most), bytes = n * sbytes;
        if (!mga_dma_room(m, 512u, bytes + kMgaSysAlign)) return false;
        m->vtx_tail = (m->vtx_tail + kMgaSysAlign - 1u) & ~(kMgaSysAlign - 1u);
        const uint32_t off = m->vtx_off + m->vtx_tail, sys = (m->dma_pa + off) | kMgaOrgSystem;
        auto* stage = reinterpret_cast<uint8_t*>(m->dma_va + off);
        m->vtx_tail += bytes;
        if (write) {
            copy_rows(stage, data + size_t{done} * row, n);
            mga_copy(m, at, pitch, x, y + done, sys, spitch, 0, 0, w, n, cpp);
            if (m->vtx_tail - m->vtx_start >= kMgaVtxChunk && mga_dma_poll(m)) mga_dma_kick(m);
        } else {
            mga_copy(m, sys, spitch, 0, 0, at, pitch, x, y + done, w, n, cpp);
            mga_dma_kick(m);
            if (!mga_dma_wait(m)) return false;
            mga_mb();
            copy_rows(data + size_t{done} * row, stage, n);
        }
        done += n;
    }
    return true;
}

bool mga_tex_dma(MgaDev* m, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data, bool write) {
    return mga_image_dma(m, static_cast<uint32_t>(t.mem.vram) + layer * face_size(t) + level_offset(t, level), level_pitch(t, level), pipe::fmt_info(t.fmt).bytes,
                         t.fmt == PipeFmt::kZ24UnormS8Uint, x, y, w, h, data, write);
}

bool mga_hw_read_rect(FbDev* self, uint64_t vram_off, uint32_t level_off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                      uint32_t* dst) {
    const uint64_t at = vram_off + level_off;
    if (uint64_t{w} * h <= kMgaReadCpu / 4u || (pitch & 3u) || at >= self->vram_bytes) return false;
    return mga_image_dma(reinterpret_cast<MgaDev*>(self), static_cast<uint32_t>(at), pitch / 4u, 4u, false, x, y, w, h,
                         reinterpret_cast<uint8_t*>(dst), false);
}

bool mga_pipe_tex_write_shm(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                            uint32_t shm_id, uint64_t shm_off) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    const uint32_t cpp = pipe::fmt_info(t.fmt).bytes;
    const uint32_t row = w * cpp;
    if (!m->dma_enabled || mga_is_storm(m) || !m->ring || !shm_id || (cpp != 2u && cpp != 4u) ||
        t.fmt == PipeFmt::kZ24UnormS8Uint || (w & 31u) || (shm_off & (kMgaSysAlign - 1u)) ||
        row == 0u || row > 4096u || (4096u % row) != 0u || uint64_t{row} * h < 4096u)
        return false;
    const uint32_t at = static_cast<uint32_t>(t.mem.vram) + level_offset(t, level) + layer * face_size(t);
    const uint32_t pitch = level_pitch(t, level);
    if ((at & (kMgaSysAlign - 1u)) || !pitch || (pitch & 31u) || x + w >= 4096u || y + h >= 4096u) return false;
    if (uint64_t{at} + uint64_t{y + h} * pitch * cpp > m->base.vram_bytes) return false;
    if (m->vtx_open) mga_vtx_close(m, true);

    const uint32_t rows_per_page = 4096u / row;
    uint32_t done = 0u;
    uint64_t cur_off = shm_off;
    uint64_t pas[abi::kDmaAllocMaxPages]{};
    auto fail = [&]() {
        if (done > 0u) {
            mga_dma_kick(m);
            (void)mga_dma_wait(m);
        }
        return false;
    };
    while (done < h) {
        const uint64_t page_base = cur_off & ~4095ULL;
        const uint32_t first_off = static_cast<uint32_t>(cur_off & 4095ULL);
        const uint32_t rem_rows = h - done;
        const uint64_t rem_bytes = uint64_t{rem_rows} * row;
        uint32_t npages = static_cast<uint32_t>((first_off + rem_bytes + 4095ULL) >> 12);
        if (npages > abi::kDmaAllocMaxPages) npages = abi::kDmaAllocMaxPages;
        abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, shm_id, 0, uint64_t{npages} << 12, abi::kDmaShmPages, 136);
        sqe.offset = page_base;
        sqe.aux[0] = reinterpret_cast<uintptr_t>(pas);
        sqe.aux[2] = 0xFFFFFFFFULL;
        if (usr::ring_call(*m->ring, sqe) != 0) return fail();
        for (uint32_t p = 0u; p < npages && done < h;) {
            const uint32_t p_off = (p == 0u) ? first_off : 0u;
            uint32_t run_pages = 1u;
            while (p + run_pages < npages && pas[p + run_pages] == pas[p + run_pages - 1u] + 4096ULL) ++run_pages;
            const uint32_t run_bytes = run_pages * 4096u - p_off;
            uint32_t run_rows = run_bytes / row;
            if (run_rows > h - done) run_rows = h - done;
            if (pas[p] + p_off + uint64_t{run_rows} * row > 0x100000000ULL) return fail();
            if (!mga_dma_room(m, 512u, 0u)) return fail();
            mga_copy(m, at, pitch, x, y + done, static_cast<uint32_t>(pas[p] + p_off) | kMgaOrgSystem, w, 0, 0, w, run_rows, cpp);
            done += run_rows;
            cur_off += uint64_t{run_rows} * row;
            p += run_pages;
        }
        (void)rows_per_page;
    }
    mga_dma_kick(m);
    return mga_dma_wait(m);
}

bool mga_pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const void* data) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    auto* src = static_cast<const uint8_t*>(data);
    if (mga_tex_dma(m, t, level, layer, x, y, w, h, const_cast<uint8_t*>(src), true)) return true;
    mga_wait_idle(self);
    m->tex_stages = 0; // the next draw loads the texture again
    m->tex_valid_mask = 0u;
    const uint32_t pitch = level_pitch(t, level);
    // the engine writes faster than the CPU
    if (t.fmt == PipeFmt::kB8G8R8A8Unorm && pitch >= 32u && size_t{w} * h >= 16u) {
        gpu::Vec<uint32_t> px;
        if (!px.resize(size_t{w} * h)) return false;
        for (size_t i = 0; i < px.size(); ++i) px[i] = abi::rd_le32(src + i * 4u);
        if (mga_hw_upload_tex(self, static_cast<uint32_t>(t.mem.vram) + layer * face_size(t) + level_offset(t, level), pitch, level_dim(t.height, level), x, y, w, h,
                              px.data()))
            return true;
    }
    return mga_tex_rows(m, t, level, layer, x, y, w, h, const_cast<uint8_t*>(src), true);
}

bool mga_pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       void* data) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    auto* dst = static_cast<uint8_t*>(data);
    if (size_t{w} * h * pipe::fmt_info(t.fmt).bytes > kMgaReadCpu && mga_tex_dma(m, t, level, layer, x, y, w, h, dst, false)) return true;
    mga_wait_idle(self);
    return mga_tex_rows(m, t, level, layer, x, y, w, h, dst, false);
}

// 2D fast path for same-format 1:1 copies; scaled, horizontally mirrored or format-converting
// blits draw a textured quad through the 3D engine when the source pitch is a power of two.
bool mga_pipe_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr,
                   abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    uint32_t dst, dpitch, src, spitch;
    if (!mga_surface(ds, dst, dpitch) || !mga_surface(ss, src, spitch)) return pipe_decline(*self, "blit: pitch");
    if (!mirror_x && ds.fmt == ss.fmt && dr.w == sr.w && dr.h == sr.h) {
        if (mirror_y && dst == src) return pipe_decline(*self, "blit: mirrored in place");
        mga_copy(m, dst, dpitch, dr.x, dr.y, src, spitch, sr.x, sr.y, sr.w, sr.h, pipe::fmt_info(ds.fmt).bytes, mirror_y);
        return true;
    }
    const bool dst_ok = ds.fmt == PipeFmt::kB8G8R8A8Unorm || ds.fmt == PipeFmt::kB5G6R5Unorm;
    const bool src_pow2 = spitch >= 32u && spitch <= 2048u && !(spitch & (spitch - 1u)) && ss.height <= 2048u;
    if (!dst_ok || !sampled_fmt(ss.fmt) || !src_pow2 || dst == src || (src & 31u))
        return pipe_decline(*self, "blit: scaled, mirrored or converting");
    uint32_t th = 8u;
    while (th < ss.height) th <<= 1u;
    const uint32_t scpp = pipe::fmt_info(ss.fmt).bytes;
    if (uint64_t{src} + uint64_t{spitch} * th * scpp > m->base.vram_bytes)
        return pipe_decline(*self, "blit: scaled, mirrored or converting");

    pipe::Fixed ff{};
    ff.unit[0].flags = abi::kPipeEnvEnable;
    ff.unit[0].env.op_rgb = static_cast<uint32_t>(abi::PipeEnvOp::kReplace);
    ff.unit[0].env.op_a = static_cast<uint32_t>(abi::PipeEnvOp::kReplace);
    ff.unit[0].env.src_rgb[0] = static_cast<uint32_t>(abi::PipeEnvSrc::kTexture);
    ff.unit[0].env.src_a[0] = static_cast<uint32_t>(abi::PipeEnvSrc::kTexture);
    ff.unit[0].env.operand_rgb[0] = static_cast<uint32_t>(abi::PipeEnvOperand::kColor);
    ff.unit[0].env.operand_a[0] = static_cast<uint32_t>(abi::PipeEnvOperand::kAlpha);
    pipe::State st{};
    st.ff = &ff;
    st.ncolor = 1u;
    st.color[0] = ds;
    st.blend[0].color_mask = 0xfu;
    st.tex[1][0].tex.target = abi::PipeTexTarget::k2D;
    st.tex[1][0].tex.fmt = ss.fmt;
    st.tex[1][0].tex.width = spitch;
    st.tex[1][0].tex.height = th;
    st.tex[1][0].tex.depth = 1u;
    st.tex[1][0].tex.levels = 1u;
    st.tex[1][0].tex.samples = 1u;
    st.tex[1][0].tex.mem.vram = src;
    st.tex[1][0].tex.mem.size = uint64_t{spitch} * th * scpp;
    st.tex[1][0].tex.driver_layout = true;
    st.tex[1][0].samp.min = filter;
    st.tex[1][0].samp.mag = filter;
    st.tex[1][0].samp.mip = abi::PipeMipFilter::kNone;
    st.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClampToEdge;
    st.tex[1][0].samp.wrap[1] = abi::PipeWrap::kClampToEdge;

    const float x0 = static_cast<float>(dr.x), y0 = static_cast<float>(dr.y);
    const float x1 = static_cast<float>(dr.x + dr.w), y1 = static_cast<float>(dr.y + dr.h);
    float u0 = static_cast<float>(sr.x) / static_cast<float>(spitch);
    float u1 = static_cast<float>(sr.x + sr.w) / static_cast<float>(spitch);
    float v0 = static_cast<float>(sr.y) / static_cast<float>(th);
    float v1 = static_cast<float>(sr.y + sr.h) / static_cast<float>(th);
    if (mirror_x) { const float t = u0; u0 = u1; u1 = t; }
    if (mirror_y) { const float t = v0; v0 = v1; v1 = t; }
    constexpr uint32_t kStride = sizeof(tnl::Vertex) / sizeof(float) + 4u;
    float verts[6 * kStride];
    auto put = [&](uint32_t idx, float x, float y, float u, float v) {
        float* o = verts + idx * kStride;
        auto& vx = *reinterpret_cast<tnl::Vertex*>(o);
        vx.x = x, vx.y = y, vx.z = 0.0f, vx.rhw = 1.0f;
        vx.argb = 0xffffffffu, vx.spec = 0xff000000u;
        o[sizeof(tnl::Vertex) / sizeof(float) + 0] = u;
        o[sizeof(tnl::Vertex) / sizeof(float) + 1] = v;
        o[sizeof(tnl::Vertex) / sizeof(float) + 2] = 0.0f;
        o[sizeof(tnl::Vertex) / sizeof(float) + 3] = 1.0f;
    };
    put(0, x0, y0, u0, v0);
    put(1, x1, y0, u1, v0);
    put(2, x1, y1, u1, v1);
    put(3, x0, y0, u0, v0);
    put(4, x1, y1, u1, v1);
    put(5, x0, y1, u0, v1);
    const tnl::Batch batch{verts, kStride, 6u, 1u, true};
    return mga_draw_tris(self, st, batch);
}

void mga_pipe_caps(FbDev* self, abi::PipeCaps& c) {
    const auto* m = reinterpret_cast<const MgaDev*>(self);
    const bool g400 = mga_is_g400(m);
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed), c.features = abi::kPipeFeatHw | (g400 ? abi::kPipeFeatTexCube : 0u);
    c.max_tex_size = 2048, c.max_fs_units = mga_dual(m) ? 2 : 1, c.max_targets = 1, c.max_attribs = pipe::kMaxAttribs;
    c.max_point_size = c.max_line_width = fm::bits(64.0f);
    auto bit = [](auto e) { return 1u << static_cast<uint32_t>(e); };
    c.env_ops = bit(PipeEnvOp::kReplace) | bit(PipeEnvOp::kModulate) | bit(PipeEnvOp::kInterpolate);
    if (g400) c.env_ops |= bit(PipeEnvOp::kAdd) | bit(PipeEnvOp::kAddSigned) | bit(PipeEnvOp::kSubtract) | (mga_dual(m) ? bit(PipeEnvOp::kBump) : 0u);
    c.blend_src = 0x43f3, c.blend_dst = 0x3cf; // the factors alphactrl() has
    c.blend_eqs = bit(abi::PipeBlendEq::kAdd), c.stencil_ops = mga_dual(m) ? 0xffu : 0u;
    c.tex_wraps = bit(abi::PipeWrap::kRepeat) | bit(abi::PipeWrap::kClampToEdge) | bit(abi::PipeWrap::kClamp);
    c.fixed_flags = abi::kPipeFixedLogicOp | abi::kPipeFixedColorMask;
    c.target_align = 32; // PITCH
}

uint32_t mga_pipe_fmt_caps(FbDev* self, PipeFmt f) {
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u; // the CPU reads vertices
    if (sampled_fmt(f)) c |= abi::kFmtCapFilter;
    if (f == PipeFmt::kB8G8R8A8Unorm || f == PipeFmt::kB5G6R5Unorm) c |= abi::kFmtCapRender | abi::kFmtCapBlend;
    return mga_depth_fmt(reinterpret_cast<const MgaDev*>(self), f) ? c | abi::kFmtCapRender : c;
}

void mga_init_pipe(FbDev& b) {
    b.pipe_caps = mga_pipe_caps, b.pipe_fmt_caps = mga_pipe_fmt_caps;
    b.pipe_tex_size = mga_pipe_tex_size, b.pipe_tex_write = mga_pipe_tex_write, b.pipe_tex_write_shm = mga_pipe_tex_write_shm, b.pipe_tex_read = mga_pipe_tex_read;
    b.pipe_zs_size = mga_pipe_zs_size;
    b.pipe_clear = mga_pipe_clear, b.pipe_blit = mga_pipe_blit, b.draw_tris = mga_draw_tris, b.draw_begin = mga_draw_begin;
}

bool mga_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!argb64x64 || !m->base.pixels || m->base.vram_bytes < 8192u) return false;
    const uint32_t cur_off = static_cast<uint32_t>((m->base.vram_bytes - 4096u) & ~0xFFFu);
    uint8_t enc[1024];
    abi::cursor::encode_2bpp_planes_msb(argb64x64, enc);
    auto* dst = reinterpret_cast<volatile uint8_t*>(m->base.pixels) + cur_off;
    for (size_t i = 0; i < sizeof(enc); ++i) dst[i] = enc[i];
    mga_mb();

    // Program MGA1064 cursor VRAM address & 3-color palette
    w_dac(m->mmio, kDacXCurCtrl, 0x00u);
    w_dac(m->mmio, kDacXCurAddL, static_cast<uint8_t>((cur_off >> 10) & 0xFFu));
    w_dac(m->mmio, kDacXCurAddH, static_cast<uint8_t>((cur_off >> 18) & 0x3Fu));
    w_dac(m->mmio, kDacXCurCol0R, 0x00u); w_dac(m->mmio, kDacXCurCol0G, 0x00u); w_dac(m->mmio, kDacXCurCol0B, 0x00u);
    w_dac(m->mmio, kDacXCurCol1R, 0xFFu); w_dac(m->mmio, kDacXCurCol1G, 0xFFu); w_dac(m->mmio, kDacXCurCol1B, 0xFFu);
    w_dac(m->mmio, kDacXCurCol2R, 0x38u); w_dac(m->mmio, kDacXCurCol2G, 0xB2u); w_dac(m->mmio, kDacXCurCol2B, 0xACu);
    m->cursor_vram_off = cur_off;
    m->cursor_hot_x = hot_x < 64u ? hot_x : 0u;
    m->cursor_hot_y = hot_y < 64u ? hot_y : 0u;
    m->cursor_ready = true;
    return true;
}

bool mga_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!m->cursor_ready) return false;
    int32_t px = x + 64 - static_cast<int32_t>(m->cursor_hot_x);
    int32_t py = y + 64 - static_cast<int32_t>(m->cursor_hot_y);
    if (px < 0) px = 0;
    if (py < 0) py = 0;
    w8(m->mmio, kMgaCurPosXL, static_cast<uint8_t>(px & 0xFF));
    w8(m->mmio, kMgaCurPosXH, static_cast<uint8_t>((px >> 8) & 0x0F));
    w8(m->mmio, kMgaCurPosYL, static_cast<uint8_t>(py & 0xFF));
    w8(m->mmio, kMgaCurPosYH, static_cast<uint8_t>((py >> 8) & 0x0F));
    w_dac(m->mmio, kDacXCurCtrl, visible ? 0x03u : 0x00u);
    return true;
}

size_t mga_probe_vram_bytes(abi::IoRing& ring, volatile uint32_t* fb, size_t max_bytes) {
    if (!fb || max_bytes <= 2u * 1024u * 1024u) return max_bytes;
    constexpr uint32_t kPat0 = 0xA55A5678u;
    constexpr uint32_t kPatP = 0x55AA1234u;
    size_t detected = 2u * 1024u * 1024u;
    for (size_t probe = 2u * 1024u * 1024u; probe < max_bytes; probe <<= 1) {
        const size_t idx = probe >> 2;
        const uint32_t orig0 = fb[0];
        const uint32_t origP = fb[idx];
        fb[0] = kPat0;
        fb[idx] = kPatP;
        mga_mb();
        const uint32_t v0 = fb[0];
        const uint32_t vP = fb[idx];
        fb[idx] = origP;
        fb[0] = orig0;
        mga_mb();
        if (vP != kPatP || v0 != kPat0) {
            usr::KlogLine(ring).s("[mga] vram probe stopped at ").u(probe >> 20).s(" MiB (v0=0x").x(v0).s(" vP=0x").x(vP).s(")");
            return probe;
        }
        detected = probe << 1;
    }
    return (detected < max_bytes) ? detected : max_bytes;
}

} // namespace fb::mga
