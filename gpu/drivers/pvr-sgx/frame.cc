// PowerVR SGX535 / SGX540 3D Frame Builder Implementation
// Ported 1:1 from xpsb_heap.c, xpsb_frame.c, and sgx_context.c of the open-source SGX driver.
// Completely bus-, display-, and OS-agnostic (freestanding C++20).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-sgx/frame.h"

namespace pvr::sgx {
namespace {

constexpr uint32_t kPdsMulIr0Ds1  = 0x67800070u;
constexpr uint32_t kPdsAndIr1Ds10 = 0xCF820030u;
constexpr uint32_t kPdsAndIr1Ds12 = 0xCF820830u;
constexpr uint32_t kPdsTstzP0     = 0x87600000u;
constexpr uint32_t kPdsBra5       = 0x90000005u;
constexpr uint32_t kPdsBra14      = 0x90000014u;

constexpr uint32_t pds_movsa(uint32_t s1, uint32_t s2, uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t dst) {
    return pds_enc(0u, kPdsTypeMovsa, kPdsCcAlways, s1, s2, a, b, c, d, dst);
}
constexpr uint32_t pds_movs_if0(uint32_t s1, uint32_t s2, uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t dst) {
    return pds_enc(0u, kPdsTypeMovs, kPdsCcIf0, s1, s2, a, b, c, d, dst);
}

constexpr uint32_t kPdsProgHalt[] = { kPdsHalt };
constexpr uint32_t kPdsProgUse[] = {
    pds_movs(0u, 0u, kPdsS1L, kPdsS1H, kPdsS2L, kPdsS2L, kPdsPortDoutu),
    kPdsHalt
};
constexpr uint32_t kPdsProgTex[] = {
    pds_movs(0u, 0u, kPdsS1L, kPdsS1H, kPdsS2L, kPdsS2L, kPdsPortDoutu),
    pds_movs(1u, 0u, kPdsS2H, kPdsS1L, kPdsS1H, kPdsS1H, kPdsPortDouti),
    pds_movs(1u, 1u, kPdsS1L, kPdsS1H, kPdsS2L, kPdsS2H, kPdsPortDoutt),
    kPdsHalt
};
constexpr uint32_t kPdsProgConst[] = {
    pds_movs(0u, 24u, kPdsS1L, kPdsS1H, kPdsS1L, kPdsS1H, kPdsPortDoutd),
    pds_movs(1u, 1u, kPdsS1L, kPdsS1H, kPdsS2L, kPdsS2L, kPdsPortDoutu),
    kPdsHalt
};
constexpr uint32_t kPdsProgVtx[] = {
    kPdsMulIr0Ds1,
    pds_movsa(0u, 24u, kPdsS1L, kPdsS1H, kPdsS2L, kPdsS2L, kPdsPortDoutd),
    pds_movs_if0(2u, 0u, kPdsS1L, kPdsS1H, kPdsS2H, kPdsS2H, kPdsPortDoutu),
    kPdsHalt
};
constexpr uint32_t kPdsProgClearA[] = {
    kPdsAndIr1Ds10, kPdsTstzP0, kPdsBra5,
    pds_movs(0u, 0u, kPdsS1L, kPdsS1H, kPdsS2H, kPdsS2H, kPdsPortDoutu),
    kPdsHalt
};
constexpr uint32_t kPdsProgClearB[] = {
    kPdsAndIr1Ds12, kPdsTstzP0, kPdsBra14,
    pds_movs(1u, 1u, kPdsS1L, kPdsS1H, kPdsS2L, kPdsS2H, kPdsPortDoutd),
    0x170086E0u, 0xF7800B31u, 0xCF621031u, 0xC762C070u,
    0xF7800B32u, 0xCF641432u, 0xC764C070u, 0xF7811933u,
    0xCF661833u, 0xC766C070u,
    pds_movs(2u, 24u, kPdsS1L, kPdsS1H, kPdsS2L, kPdsS2L, kPdsPortDoutu),
    kPdsHalt
};

inline void copy_u32(uint32_t* dst, const uint32_t* src, uint32_t n) {
    for (uint32_t i = 0; i < n; ++i) dst[i] = src[i];
}

inline void zero_u32(uint32_t* dst, uint32_t n) {
    for (uint32_t i = 0; i < n; ++i) dst[i] = 0u;
}

inline uint32_t f32_bits(float v) {
    return __builtin_bit_cast(uint32_t, v);
}

inline uint32_t fix124(float v) {
    return static_cast<uint32_t>(static_cast<int32_t>(v * 16.0f) + 0x4000);
}

inline uint32_t pack_xy124(float x, float y) {
    return ((fix124(x) & 0xFFFFu) << 16) | (fix124(y) & 0xFFFFu);
}

inline uint32_t encode_doutu(const CoreDesc& c, UseRegs& use, uint32_t usse_off, uint32_t usse_size,
                             uint32_t dm, uint32_t bg_flags) {
    uint32_t reg = 0u, off = 0u;
    if (!use.grab(c.layout->usse + usse_off, usse_size, dm, reg, off)) {
        return bg_flags;
    }
    return bg_flags
         | (reg & 0xFu)
         | (((off >> 15) << 4) & 0x000000F0u)
         | (((off >> 4) << 8) & 0x0007FF00u);
}

inline uint32_t usse_state_copy_emit(uint32_t* slot, uint32_t n) {
    if (!slot || !n || n > kUsseStateCopyMax) return 0u;
    uint32_t at = 0u, from = 0u;
    while (from < n) {
        const uint32_t k = (n - from > 16u) ? 16u : (n - from);
        slot[at++] = 0xA0000000u | (from << 21) | (from << 7);
        slot[at++] = 0x28A10001u | ((k - 1u) << 12);
        from += k;
    }
    slot[at++] = 0xA0200000u | (n << 7);
    slot[at++] = 0xFB274000u;
    return at * 4u;
}

inline uint32_t usse_vtx_copy_emit(uint32_t* slot, uint32_t dwords) {
    if (!slot || !dwords || dwords > kUsseVtxCopyMax) return 0u;
    uint32_t at = 0u, from = 0u;
    while (from < dwords) {
        const uint32_t k = (dwords - from > 16u) ? 16u : (dwords - from);
        slot[at++] = 0xA0000000u | (from << 21) | (from << 7);
        slot[at++] = 0x28A10001u | ((k - 1u) << 12);
        from += k;
    }
    slot[at++] = 0xA0200000u;
    slot[at++] = 0xFB275000u;
    return at * 4u;
}

inline void usse_set_clear_color(uint32_t* u, uint32_t clear) {
    uint32_t* w = u + (0x0040u / 4u);
    // Avoid reading from WC usse_buf_: base w1 from kUsseBase[0x0040] is 0xFCA7F181 & ~0x0003F1F0 = 0xFCA40001.
    w[0] = clear & 0x001FFFFFu;
    w[1] = 0xFCA40001u | (((clear >> 21) & 0x1Fu) << 4) | (((clear >> 26) & 0x3Fu) << 12);
}

// The second end-of-tile emit where it takes the line stride: pa4 is its third source, the scale is that of the samples
inline void usse_set_emit(uint32_t* u, bool msaa) {
    u[2] = 0x81200080u | 0x20000004u | (msaa ? 1u << 22 : 0u);
}

// Data dword i of a base heap PDS program, numbered as the SGX535 lays its two banks out: eight of ds0, eight of ds1
inline uint32_t prog_dw(const CoreDesc& c, uint32_t i) {
    return pds_ds_dword(c, (i >> 3) & 1u, (i & 7u) | ((i >> 4) << 3));
}

struct PbeTarget {
    uint32_t va, stride_px, fmt;
    uint32_t x0, y0, x1, y1; // clip, inclusive
};

// Pixel back end words at h[0] and the pixel event program (end of tile) that hands them to the emits
void pixel_event(const CoreDesc& c, uint32_t* h, uint32_t h_va, const PbeTarget& t, UseRegs& use) {
    if (c.pbe_line_stride) {
        h[0x000] = (pbe_packmode(t.fmt) << 28) | (64u << 8); // 256 pixels of a tile over four pipes
        h[0x004] = (t.stride_px - 1u) >> 1;
    } else {
        h[0x000] = (pbe_packmode(t.fmt) << 28) | ((t.stride_px - 1u) << 15);
    }
    h[0x001] = (t.va >> 2) << 2;
    h[0x002] = (t.y0 << 12) | t.x0;
    h[0x003] = (t.y1 << 12) | t.x1;

    uint32_t* p = h + 0x008u;
    p[prog_dw(c, 0u)]  = encode_doutu(c, use, 0x020u, 0x08u, kUseDmPixel, 0x00000000u);
    p[prog_dw(c, 2u)]  = h_va;
    p[prog_dw(c, 3u)]  = c.pbe_line_stride ? 0x80000004u : 0x80000003u; // one less than the words above
    p[prog_dw(c, 4u)]  = encode_doutu(c, use, 0x000u, 0x10u, kUseDmPixel, 0x00200000u);
    p[prog_dw(c, 8u)]  = 0x00000008u;
    p[prog_dw(c, 10u)] = 0x00000002u;
    p[prog_dw(c, 11u)] = 0x10000000u;
    p[prog_dw(c, 12u)] = 0x0007F800u; // Max rasterized extent X
    p[prog_dw(c, 13u)] = c.isp_ext_y; // Max rasterized extent Y
    p[prog_dw(c, 14u)] = 0x08000000u;
    copy_u32(h + 0x018, kPdsProgClearA, sizeof(kPdsProgClearA) / 4u);
    copy_u32(h + 0x01D, kPdsProgClearB, sizeof(kPdsProgClearB) / 4u);
}

// Load-back background object PDS + USE (at h+0x120 / +0x160 bytes).
// Load-back copies raw 32-bit pixels (MOV o0, pa0), so 32-bit RGBA targets must
// use kFmt8888 here to preserve raw byte order without R<->B swizzling.
bool loadback_program(const CoreDesc& c, uint32_t* h, uint32_t src_va, uint32_t w, uint32_t hgt, uint32_t stride_px,
                      uint32_t fmt, UseRegs& use) {
    const uint32_t lb_fmt = (fmt == kFmtBgr8888) ? kFmt8888 : fmt;
    SurfaceDesc rt_s{};
    rt_s.w = w; rt_s.h = hgt; rt_s.stride = stride_px * 4u; rt_s.format = lb_fmt;
    rt_s.umode = kWrapClamp; rt_s.vmode = kWrapClamp;
    uint32_t lb_w0 = 0x001E0092u, lb_w1 = 0u;
    const bool ok = tex_state_mode(c, lb_w0, lb_w1, rt_s, kTexCtlXpsb);

    uint32_t* p = h + 0x048u;
    p[prog_dw(c, 0u)]  = encode_doutu(c, use, 0x060u, 0x08u, kUseDmPixel, 0x00100000u);
    p[prog_dw(c, 2u)]  = lb_w0;
    p[prog_dw(c, 3u)]  = surf_fmt_word(lb_fmt) | ((w - 1u) << 12) | (hgt - 1u);
    p[prog_dw(c, 8u)]  = 0x00000020u;
    p[prog_dw(c, 9u)]  = 0x0000F800u;
    p[prog_dw(c, 10u)] = src_va;
    copy_u32(h + 0x054, kPdsProgTex, sizeof(kPdsProgTex) / 4u);
    copy_u32(h + 0x058, kPdsProgHalt, sizeof(kPdsProgHalt) / 4u);
    return ok;
}

// The secondary program of a shader without constants: a bare HALT where the core retires one by itself
inline uint32_t empty_secondary(const CoreDesc& c, uint32_t halt_va) {
    return c.sec_kick ? pds_desc_word(c, c.layout->heap + kHeapSecKickOff, kSecKickData) : pds_desc_word(c, halt_va, 0u);
}

// Synthesize the base parameter heap (0x00000..0x0037F and 0x043E0..0x0453F) with live GPU VAs.
void synth_base_heap(uint32_t* h, const FrameConfig& cfg, UseRegs& use) {
    const CoreDesc& c = *cfg.core;
    const Layout& va = *c.layout;
    // Only zero the two active base heap ranges (avoid zeroing 16 KiB of dead space every frame).
    zero_u32(h, 0x0380u / 4u);
    zero_u32(h + (0x43E0u / 4u), (0x4540u - 0x43E0u) / 4u);

    const uint32_t w = cfg.width;
    const uint32_t hgt = cfg.height;
    const uint32_t sp = cfg.stride_px;

    // 1. Render target PBE / background / tile descriptors
    pixel_event(c, h, va.heap, { cfg.target_va, sp, cfg.target_fmt, 0u, 0u, w - 1u, hgt - 1u }, use);

    // Clear background object PDS + USE (at heap+0x0C0 / +0x100)
    uint32_t* p = h + 0x030u;
    p[prog_dw(c, 0u)] = encode_doutu(c, use, 0x040u, 0x08u, kUseDmPixel, 0x00000000u);
    p[prog_dw(c, 8u)] = 0x00000020u;
    copy_u32(h + 0x03C, kPdsProgUse, sizeof(kPdsProgUse) / 4u);
    copy_u32(h + 0x040, kPdsProgHalt, sizeof(kPdsProgHalt) / 4u);

    (void)loadback_program(c, h, cfg.target_va, w, hgt, sp, cfg.target_fmt, use);
    h[0x059] = 0x00002000u;
    h[0x05A] = (((w + 15u) / 16u) << 16) | ((hgt + 15u) / 16u);

    // Terminate state block at heap+0x180 (referenced by VDM terminator)
    p = h + 0x060u;
    p[prog_dw(c, 0u)] = va.heap + 0x164u;
    p[prog_dw(c, 1u)] = dma_ctl(2u, 0u);
    p[prog_dw(c, 2u)] = encode_doutu(c, use, 0x080u, 0x10u, kUseDmVertex, 0x00200000u);
    copy_u32(h + 0x06C, kPdsProgConst, sizeof(kPdsProgConst) / 4u);

    if (c.sec_kick) {
        pds_gen_sec_kick(h + kHeapSecKickOff / 4u, encode_doutu(c, use, kUsseNopOff, 0x08u, kUseDmPixel, 0u));
    }

    // 2. Setup Record 0 & Record 1 (required by the TA before user draws:
    //    Record 0 initializes MTE RGNCLIP=(0,0) + MTECTRL=pre-transformed and seeds Z/S;
    //    Record 1 completes depth/stencil setup. When depth is loaded/preserved, quads are
    //    collapsed to 0x0 so they emit MTE state without touching any depth pixels.)
    auto write_quad = [&](uint32_t dw, float qw, float qh, float qz) {
        static constexpr float kC[4][2] = { {0.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f} };
        for (uint32_t v = 0; v < 4u; ++v) {
            h[dw + v * 4u + 0u] = f32_bits(kC[v][0] * qw);
            h[dw + v * 4u + 1u] = f32_bits(kC[v][1] * qh);
            h[dw + v * 4u + 2u] = f32_bits(qz);
            h[dw + v * 4u + 3u] = f32_bits(1.0f);
        }
    };
    auto write_quad_idx = [&](uint32_t dw) {
        h[dw + 0u] = 0x00010000u; // {0, 1}
        h[dw + 1u] = 0x00030002u; // {2, 3}
        h[dw + 2u] = 0x00010002u; // {2, 1}
    };

    const bool clear_z = cfg.clear_depth_en;
    const bool clear_s = cfg.clear_stencil_en;
    const float qw = static_cast<float>(w);
    const float qh = static_cast<float>(hgt);
    const float qz = cfg.clear_depth;

    // Record 0 geometry + vertex PDS + primary/secondary PDS + state block + state PDS
    write_quad(0x006Fu, qw, qh, qz);
    write_quad_idx(0x007Fu);
    p = h + 0x088u;
    p[prog_dw(c, 0u)] = va.heap + 0x01BCu;
    p[prog_dw(c, 1u)] = dma_ctl(4u, 0u);
    p[prog_dw(c, 4u)] = encode_doutu(c, use, 0x0A0u, 0x10u, kUseDmVertex, 0x00200000u);
    p[prog_dw(c, 8u)] = 0x00000010u;
    copy_u32(h + 0x094, kPdsProgVtx, sizeof(kPdsProgVtx) / 4u);
    h[0x098] = kPdsHalt;

    p = h + 0x0A0u;
    p[prog_dw(c, 0u)] = encode_doutu(c, use, 0x0C0u, 0x08u, kUseDmPixel, 0x00000000u);
    p[prog_dw(c, 8u)] = 0x00000020u;
    copy_u32(h + 0x0AC, kPdsProgUse, sizeof(kPdsProgUse) / 4u);
    h[0x0B0] = kPdsHalt;

    h[0x0B1] = 0x000054C5u; // ISP A + ISP C + PDS + RGNCLIP + OutSel + MTECTRL + TexSize
    // Bit 20 = DEPTH_WRITE_DISABLE: write clear_depth when clearing Z, preserve Z when loading/keeping Z.
    // Low byte [7:0] = stencil ref; ISP C writes clear_stencil (zpass=REPLACE, wmask=0xFF) when clear_s.
    h[0x0B2] = (clear_z ? 0x01E00100u : 0x01F00100u) | (clear_s ? static_cast<uint32_t>(cfg.clear_stencil) : 0u);
    h[0x0B3] = clear_s ? 0x0E02FFFFu : 0x0E000000u; // ISP C
    h[0x0B4] = empty_secondary(c, va.heap + 0x02C0u);
    h[0x0B5] = 0x00030000u;
    h[0x0B6] = pds_desc_word(c, va.heap + 0x0280u, 12u);
    h[0x0B7] = 0x00000000u; // RGNCLIP 0
    h[0x0B8] = 0x00000000u; // RGNCLIP 1
    h[0x0B9] = 0x04001000u; // OutSel: 4 floats, WPRESENT
    h[0x0BA] = 0x00010000u; // MTECTRL: pre-transformed
    h[0x0BB] = 0x00000000u; // TexSize

    p = h + 0x0C0u;
    p[prog_dw(c, 0u)] = va.heap + 0x02C4u;
    p[prog_dw(c, 1u)] = dma_ctl(11u, 0u);
    p[prog_dw(c, 2u)] = encode_doutu(c, use, 0x0E0u, 0x10u, kUseDmVertex, 0x00200000u);
    copy_u32(h + 0x0CC, kPdsProgConst, sizeof(kPdsProgConst) / 4u);

    // Record 1 geometry + vertex PDS + state block + state PDS
    write_quad(0x10F9u, qw, qh, qz);
    write_quad(0x1109u, qw, qh, qz);
    write_quad_idx(0x1119u);
    p = h + 0x1120u;
    p[prog_dw(c, 0u)] = va.heap + 0x43E4u;
    p[prog_dw(c, 1u)] = dma_ctl(4u, 0u);
    p[prog_dw(c, 4u)] = encode_doutu(c, use, 0x160u, 0x10u, kUseDmVertex, 0x00200000u);
    p[prog_dw(c, 8u)] = 0x00000010u;
    copy_u32(h + 0x112C, kPdsProgVtx, sizeof(kPdsProgVtx) / 4u);
    h[0x1130] = kPdsHalt;

    h[0x1131] = 0x00000045u; // ISP A + ISP C + PDS
    h[0x1132] = 0x07F00100u;
    h[0x1133] = 0x02000000u;
    h[0x1134] = 0x00000000u;
    h[0x1135] = 0x00000000u;
    h[0x1136] = 0x00000000u;

    p = h + 0x1138u;
    p[prog_dw(c, 0u)] = va.heap + 0x44C4u;
    p[prog_dw(c, 1u)] = dma_ctl(6u, 0u);
    p[prog_dw(c, 2u)] = encode_doutu(c, use, 0x180u, 0x10u, kUseDmVertex, 0x00200000u);
    copy_u32(h + 0x1144, kPdsProgConst, sizeof(kPdsProgConst) / 4u);
}

// A background object: secondary and primary program, task sizes, three corners of the rectangle and its coordinates
void background_object(const CoreDesc& c, uint32_t* p, uint32_t halt_va, uint32_t pri_va, bool tex,
                       const float (&xy)[4], const float (&uv)[4]) {
    p[0] = empty_secondary(c, halt_va);
    p[1] = (tex ? 0x00030001u : 0x00030000u) | ((c.pds_task_max & 0x1Fu) << 25);
    p[2] = pds_desc_word(c, pri_va, 12u);
    p[9] = 0x00000002u; // TSP size 2 (u,v)
    uint32_t* v = p + 11u;
    v[0] = pack_xy124(xy[0], xy[1]); v[1] = 0x3F800000u;
    v[2] = pack_xy124(xy[2], xy[1]); v[3] = 0x3F800000u;
    v[4] = pack_xy124(xy[0], xy[3]); v[5] = 0x3F800000u;
    if (!tex) return;
    uint32_t* t = p + 3u;
    t[0] = f32_bits(uv[0]); t[1] = f32_bits(uv[1]);
    t[2] = f32_bits(uv[2]); t[3] = f32_bits(uv[1]);
    t[4] = f32_bits(uv[0]); t[5] = f32_bits(uv[3]);
}

void gen_rastgeom(const CoreDesc& c, uint32_t* b, uint32_t w, uint32_t h) {
    zero_u32(b, 0x120u / 4u);
    const uint32_t heap = c.layout->heap;
    const float xy[4] = { 0.0f, 0.0f, static_cast<float>(w), static_cast<float>(h) };
    constexpr float kUnit[4] = { 0.0f, 0.0f, 1.0f, 1.0f };
    background_object(c, b, heap + 0x100u, heap + 0x0C0u, false, xy, kUnit);                         // clear
    background_object(c, b + kRastgeomRecBytes / 4u, heap + 0x160u, heap + 0x120u, true, xy, kUnit); // load-back
}

struct RasterRegs {
    uint32_t render_type = 0u;
    uint32_t box0 = 0u, box1 = 0u; // first and last tile, x << 16 | y
    uint32_t aa_mode = 0u;
    uint32_t zls_ctl = 0u, zls_base = 0u, zls_off = 0u;
    uint32_t bg_obj = 0u, bg_ctl = 0u;
    float    bg_depth = 1.0f;
    uint32_t msaa_pos = kMsaaPos1x;
    uint32_t pixel_event_va = 0u;
};

// Raster register stream (26 pairs)
void raster_stream(const CoreDesc& c, const RasterRegs& r, uint32_t (&out)[kRasterStreamDwords]) {
    const uint32_t s[kRasterStreamDwords] = {
        0x0400u, c.pixel_be,
        0x0404u, r.render_type,
        0x040Cu, r.box0,
        0x0410u, r.box1,
        0x0414u, 0x00000100u,
        0x0418u, 0x00000001u,
        0x041Cu, 0x0DA24260u,
        0x0420u, 0x00000000u,
        0x0424u, 0x0000FBF4u,
        0x042Cu, r.aa_mode,                                    // EUR_CR_3D_AA_MODE
        0x0480u, r.zls_ctl,
        0x0CB0u, r.zls_base,
        0x0484u, r.zls_off,
        0x0488u, r.zls_off,
        0x048Cu, r.zls_off,
        0x0490u, r.zls_off,
        0x0494u, 0x000000FFu,
        0x04C4u, r.bg_obj,
        0x04BCu, r.bg_ctl,
        0x04B8u, f32_bits(r.bg_depth),
        0x04C8u, r.msaa_pos,                                   // EUR_CR_ISP_MULTISAMPLECTL
        0x04DCu, 0x00000000u,
        0x0800u, 0x00000000u,
        0x0A5Cu, (r.pixel_event_va >> 4) << 4,
        0x0A60u, 0x00000004u,
        0x0A64u, c.pixel_pds_info,
    };
    copy_u32(out, s, kRasterStreamDwords);
}

// USE attribute size of a vertex in fours. With unified temporaries it counts them too and stays off half the stride of
// the register banks.
inline uint32_t vertex_attr_size(const CoreDesc& c, uint32_t attrs, uint32_t temps) {
    uint32_t n = attrs;
    if (c.unified_temps) {
        n += temps;
        if ((((n + 3u) & ~3u) % 8u) == 0u) n += 4u;
    }
    return (n + 3u) / 4u;
}

// Build one per-draw 1 KiB slot in `heap_buf` at `slot_off` and emit its 7-dword VDM draw record.
bool build_draw_slot(uint32_t* heap_buf, uint32_t slot_off,
                     const FrameConfig& cfg, const FrameDrawDesc& d,
                     bool force_mte, bool force_isp_b, UseRegs& use, uint32_t* vdm_rec) {
    const CoreDesc& c = *cfg.core;
    const Layout& va = *c.layout;
    if (slot_off + kHeapDrawSlotBytes > kHeapBytes) return false;
    uint32_t* slot = heap_buf + (slot_off / 4u);
    zero_u32(slot, kHeapDrawSlotBytes / 4u);

    // Sub-layout within the 1 KiB draw slot (all offsets 16-byte aligned):
    //   +0x000..0x05F : MTE state block (up to 24 dwords)
    //   +0x060..0x09F : State DMA descriptor + DOUTU + copy PDS code (4 dwords)
    //   +0x100..0x1FF : Primary PDS program (data + code)
    //   +0x200..0x27F : Vertex-fetch PDS program (data + code)
    //   +0x280..0x3FF : Secondary PDS program + constant block
    const uint32_t state_off    = slot_off + 0x000u;
    const uint32_t state_pds_off = slot_off + 0x060u;
    const uint32_t pri_pds_off  = slot_off + 0x100u;
    const uint32_t vtx_pds_off  = slot_off + 0x200u;
    const uint32_t sec_pds_off  = slot_off + 0x280u;
    const uint32_t sec_const_off = slot_off + 0x2C0u;

    // 1. Secondary PDS program (if shader uses SA constants, else the empty one)
    uint32_t sec_word = 0u;
    if (d.sa_consts && d.sa_dwords > 0u) {
        if (d.sa_dwords > 80u) return false;
        copy_u32(heap_buf + (sec_const_off / 4u), d.sa_consts, d.sa_dwords);
        uint32_t sec_dwords = 0u;
        const uint32_t nop = c.sec_kick ? encode_doutu(c, use, kUsseNopOff, 0x08u, kUseDmPixel, 0u) : 0u;
        if (pds_gen_sec_const(c, heap_buf + (sec_pds_off / 4u),
                              va.heap + sec_const_off, d.sa_dwords, nop, sec_dwords) == 0u) {
            return false;
        }
        sec_word = pds_desc_word(c, va.heap + sec_pds_off, sec_dwords);
    } else {
        heap_buf[sec_pds_off / 4u] = kPdsHalt;
        sec_word = empty_secondary(c, va.heap + sec_pds_off);
    }

    // 2. Primary PDS program (iterated packed color in pa0 + 0..2 pre-iterated textures in pa1..pa2)
    // Always include at least 1 TAG texture issue (dummy unit 0 when ntex==0) for full fillrate!
    const uint32_t ntex_issues = (d.ntex > 0u) ? d.ntex : 1u;
    PdsIssue issues[kMaxFragTexUnits]{};
    const uint32_t flat_corner = (d.raster_word >> 17) & 3u;

    SurfaceDesc dummy_s{};
    dummy_s.w = 32u; dummy_s.h = 32u; dummy_s.stride = 128u; dummy_s.format = kFmt8888;
    uint32_t dummy_w0 = 0u, dummy_w1 = 0u;
    (void)tex_state_mode(c, dummy_w0, dummy_w1, dummy_s, kTexCtlCapture);

    for (uint32_t t = 0; t < ntex_issues; ++t) {
        issues[t].texissue  = static_cast<uint8_t>(t); // 0-based TC0/TC1 matching Group 14 TexSize
        issues[t].texdim    = (t < d.ntex) ? 2u : 1u;  // TEXPROJ_RHW (1) for perspective-correct UVs, none for dummy
        issues[t].useissue  = (t == 0u) ? static_cast<uint8_t>(kDoutiColour0) : static_cast<uint8_t>(kDoutiNone);
        issues[t].usedim    = (t == 0u) ? 4u : 1u;
        issues[t].unpacked  = (t == 0u && d.color_unpacked_f32) ? 1u : 0u;
        issues[t].flatshade = (t == 0u) ? static_cast<uint8_t>(flat_corner) : 0u;
        if (t < d.ntex) {
            issues[t].ctl  = d.tex[t].ctl;
            issues[t].fmt  = d.tex[t].fmt;
            issues[t].addr = d.tex[t].gpu_va;
        } else {
            issues[t].ctl  = dummy_w0;
            issues[t].fmt  = dummy_w1;
            issues[t].addr = cfg.dummy_tex_va;
        }
    }

    uint32_t frag_use[3]{};
    frag_use[0] = encode_doutu(c, use, d.frag_usse_off, d.frag_usse_size, kUseDmPixel,
                               kDoutuIterDep | kDoutuTexDep);
    // EURASIA_PDS_DOUTU1_TEMPS [31:27] allocates per-pixel temporary registers (sgx_context.c:7273).
    // Without this, pixels in a SIMD task alias r0 and clobber each other during blend/colormask!
    frag_use[1] = (d.frag_ntemps & 0x1Fu) << 27;
    frag_use[2] = 0x00000020u | ((d.frag_ntemps >> 5) & 0x1Fu);

    uint32_t pri_data[kPdsMaxData]{};
    uint32_t pri_code[kPdsMaxCode]{};
    uint32_t pri_nd = 0u, pri_nc = 0u, pri_coff = 0u;
    if (!pds_gen_primary_issues(c, ntex_issues, issues, frag_use, pri_data, pri_nd, pri_code, pri_nc, pri_coff, 32u)) {
        return false;
    }
    if (pri_coff + pri_nc * 4u > 0x100u) return false;
    copy_u32(heap_buf + (pri_pds_off / 4u), pri_data, pri_nd);
    copy_u32(heap_buf + ((pri_pds_off + pri_coff) / 4u), pri_code, pri_nc);

    // 3. Build MTE per-draw state block at `state_off`
    // Matches xpsb_heap.c 0x4F41 (15 dwords) when raster_word == 0, adding Group 12
    // (MTECTRL with bit 16 = pre-transformed) only when culling/flatshade is active.
    const bool has_vis = (d.vis_reg >= 0 && d.vis_reg < static_cast<int8_t>(kIspVistestRegs));
    const bool has_b = ((d.isp_ff.a & kIspBpres) != 0u) || has_vis || force_isp_b;
    const bool has_c = (d.isp_ff.a & kIspCpres) != 0u;
    const bool has_2s = (d.isp_ff.a & kIsp2Sided) != 0u;
    const bool has_mte = d.hw_tcl || (d.raster_word != 0u) || force_mte;
    const uint32_t mte_ctrl = d.hw_tcl ? (d.raster_word & ~(1u << 16)) : (d.raster_word | (1u << 16));

    uint32_t mask = (1u << 0)  // ISP A
                  | (1u << 6)  // PDS state ptr (3 dwords)
                  | (1u << 8)  // Viewport (6 floats)
                  | (1u << 9)  // Wrap (1 dword)
                  | (1u << 10) // OutSel (1 dword)
                  | (1u << 11) // WClamp (1 dword)
                  | (1u << 14);// TexSize (1 dword)
    if (has_b) mask |= (1u << 1);
    if (has_c) mask |= (1u << 2);
    if (has_2s) mask |= (1u << 3) | (1u << 4) | (1u << 5);
    if (has_mte) mask |= (1u << 12);

    uint32_t sb[24]{};
    uint32_t sn = 0u;
    sb[sn++] = mask;

    // Group 0..5: ISP A/B/C (and optional back-face A/B/C)
    uint32_t isp_a = d.isp_ff.a;
    if (has_b) isp_a |= kIspBpres;
    if (d.blend_rmw) isp_a |= kIspBlend;
    sb[sn++] = isp_a;
    if (has_b) {
        uint32_t isp_b = (d.isp_ff.a & kIspBpres) ? d.isp_ff.b : kIspBDefault;
        if (has_vis) isp_b = (isp_b & ~kIspBVisRegMask) | kIspBVistest | static_cast<uint32_t>(d.vis_reg);
        sb[sn++] = isp_b;
    }
    if (has_c) sb[sn++] = d.isp_ff.c;
    if (has_2s) {
        uint32_t bf_a = d.blend_rmw ? (d.isp_bf.a | kIspBlend) : d.isp_bf.a;
        uint32_t bf_b = d.isp_bf.b;
        if (has_vis) {
            bf_a |= kIspBpres;
            bf_b = (bf_b & ~kIspBVisRegMask) | kIspBVistest | static_cast<uint32_t>(d.vis_reg);
        }
        sb[sn++] = bf_a;
        sb[sn++] = bf_b;
        sb[sn++] = d.isp_bf.c;
    }

    // Group 6: PDS state pointer triplet (sec, dms_ctl, pri)
    const uint32_t pix_regs = pds_issue_regs(ntex_issues, issues);
    const uint32_t dms = pds_dms_word(c, 0x30030002u, pix_regs, d.frag_ntemps, d.sa_dwords);
    if (!dms) return false;
    sb[sn++] = sec_word;
    sb[sn++] = dms;
    sb[sn++] = pds_desc_word(c, va.heap + pri_pds_off, pri_nd);

    // Group 8: Viewport (centre + scale for HW T&L, identity for pre-transformed path)
    if (d.hw_tcl) {
        sb[sn++] = f32_bits(d.vp_trans[0]);
        sb[sn++] = f32_bits(d.vp_scale[0]);
        sb[sn++] = f32_bits(d.vp_trans[1]);
        sb[sn++] = f32_bits(d.vp_scale[1]);
        sb[sn++] = f32_bits(d.vp_trans[2]);
        sb[sn++] = f32_bits(d.vp_scale[2]);
    } else {
        sb[sn++] = f32_bits(0.0f);
        sb[sn++] = f32_bits(1.0f);
        sb[sn++] = f32_bits(0.0f);
        sb[sn++] = f32_bits(1.0f);
        sb[sn++] = f32_bits(0.0f);
        sb[sn++] = f32_bits(1.0f);
    }

    // Group 9: Wrap
    sb[sn++] = 0u;

    // Group 10: MTE Output Selects (record dwords in [30:24], WPRESENT bit 12, BASECOL bit 11)
    const uint32_t vtx_rec_floats = record_floats(d.vtx_floats);
    if (!vtx_rec_floats || vtx_rec_floats > kUsseVtxCopyMax) return false;
    sb[sn++] = ((vtx_rec_floats & 0x7Fu) << 24) | 0x00001800u;

    // Group 11: WClamp
    sb[sn++] = 0x358637BDu;

    // Group 12: MTE Control (cull / flatshade / pre-transformed)
    if (has_mte) sb[sn++] = mte_ctrl;

    // Group 14: TexSize (3 bits per coordinate set: 5 = UVT 3 floats)
    // We emit 3 floats per texcoord set (u, v, 1.0) matching xpsb_vtx_stride = 8 + 3*ntex.
    uint32_t texsize = 0x00000005u; // 1 set (or 1 dummy set)
    if (d.ntex == 2u) texsize = 0x0000002Du;
    else if (d.ntex == 3u) texsize = 0x0000016Du;
    else if (d.ntex >= 4u) texsize = 0x00000B6Du;
    sb[sn++] = texsize;

    copy_u32(heap_buf + (state_off / 4u), sb, sn);

    // State DMA descriptor + copy PDS program at `state_pds_off`
    uint32_t state_carried = sn;
    uint32_t state_dma = 0u;
    for (uint32_t m = sn; m <= 25u; ++m) {
        state_dma = dma_ctl(m, 0u);
        if (state_dma) { state_carried = m; break; }
    }
    if (!state_dma) return false;
    const uint32_t state_copy_off  = kUsseStateCopyOff + (sn - 1u) * kUsseStateCopySlot;
    const uint32_t state_copy_size = (sn > 16u) ? 24u : 16u;

    uint32_t* spds = heap_buf + (state_pds_off / 4u);
    spds[prog_dw(c, 0u)]  = va.heap + state_off;
    spds[prog_dw(c, 1u)]  = state_dma;
    spds[prog_dw(c, 2u)]  = encode_doutu(c, use, state_copy_off, state_copy_size, kUseDmVertex, 0x00200000u);
    copy_u32(spds + 12u, kPdsProgConst, sizeof(kPdsProgConst) / 4u);

    // 4. Vertex-fetch PDS program at `vtx_pds_off`
    const uint32_t vtx_in_rec = d.hw_tcl ? record_floats(d.vtx_in_floats) : vtx_rec_floats;
    if (!vtx_in_rec || (d.hw_tcl && vtx_in_rec > 32u)) return false;
    const uint32_t vtx_dma = dma_ctl(vtx_in_rec, 0u);
    if (!vtx_dma) return false;

    uint32_t* vpds = heap_buf + (vtx_pds_off / 4u);
    vpds[prog_dw(c, 0u)]  = va.vtx + d.vtx_byte_off;
    vpds[prog_dw(c, 1u)]  = vtx_dma;
    if (d.hw_tcl) {
        if (!d.vtx_usse_off || !d.vtx_usse_size || d.vtx_ntemps > 0x1FFu) return false;
        vpds[prog_dw(c, 4u)] = encode_doutu(c, use, d.vtx_usse_off, d.vtx_usse_size, kUseDmVertex, 0x00200000u);
        vpds[prog_dw(c, 5u)] = (d.vtx_ntemps & 0x1Fu) << 27;
        vpds[prog_dw(c, 9u)] = (d.vtx_ntemps >> 5) & 0xFu;
    } else {
        const uint32_t vtx_copy_off  = kUsseVtxCopyOff + (vtx_rec_floats - 1u) * kUsseVtxCopySlot;
        const uint32_t vtx_copy_size = ((vtx_rec_floats + 15u) / 16u + 1u) * 8u;
        vpds[prog_dw(c, 4u)] = encode_doutu(c, use, vtx_copy_off, vtx_copy_size, kUseDmVertex, 0x00200000u);
    }
    vpds[prog_dw(c, 8u)]  = vtx_in_rec * 4u; // Input vertex stride in bytes
    copy_u32(vpds + 12u, kPdsProgVtx, sizeof(kPdsProgVtx) / 4u);

    // 5. Emit 7-dword VDM draw record
    const uint32_t state_regs   = (state_carried + 3u) / 4u;
    const uint32_t in_granules  = vertex_attr_size(c, vtx_in_rec, d.hw_tcl ? d.vtx_ntemps : 0u);
    const uint32_t out_granules = (vtx_rec_floats + 3u) / 4u;
    const uint32_t draw_kind    = 0x3u | (in_granules << 8) | (out_granules << 25);
    const uint32_t idx_word4    = flat_corner ? (((flat_corner - 1u) & 3u) << 25) : 0u;

    vdm_rec[0] = 0x40000000u | (((va.heap + state_pds_off) >> 4) & 0x0FFFFFFFu);
    vdm_rec[1] = c.vdm_task_ctl | (state_regs & 0xFFu);
    vdm_rec[2] = 0x81400000u | ((d.prim_type & 0xFu) << 26) | (d.idx_count & 0x003FFFFFu);
    vdm_rec[3] = va.vtx + d.idx_byte_off;
    vdm_rec[4] = idx_word4;
    vdm_rec[5] = ((va.heap + vtx_pds_off) >> 4) & 0x0FFFFFFFu;
    vdm_rec[6] = draw_kind;
    return true;
}

} // namespace

void frame_init_usse(const CoreDesc& core, uint32_t* usse_buf, uint32_t clear_argb) {
    struct Slot { uint32_t off; uint64_t insn[2]; };
    static constexpr Slot kSlots[] = {
        { 0x0000u, { 0xFB20000484208180ULL, 0xFB24004481200080ULL } }, // end-of-tile emitpix2
        { 0x0020u, { 0xF834800000000000ULL, 0ULL } },                  // nop.end
        { 0x0040u, { 0xFCA7F18100000000ULL, 0ULL } },                  // clear color (patched below)
        { 0x0060u, { 0x28851001A0000000ULL, 0ULL } },                  // loadback tex copy
        { 0x0080u, { 0x28A11001A0000000ULL, 0xFB274000A0200100ULL } }, // 2-dword state emit (terminate)
        { 0x00A0u, { 0x28A13001A0000000ULL, 0xFB275000A0200000ULL } }, // 4-dword vtx emit
        { 0x00C0u, { 0xFCA7F1810000FF00ULL, 0ULL } },                  // fallback clear
        { 0x00E0u, { 0x28A1A001A0000000ULL, 0xFB274000A0200580ULL } }, // 11-dword state emit
        { 0x0100u, { 0x81840005A0000080ULL, 0ULL } },                  // default fragment
        { 0x0140u, { 0x28A1A001A0000000ULL, 0xFB275000A0200000ULL } }, // 11-dword vtx emit
        { 0x0160u, { 0x28A13001A0000000ULL, 0xFB275000A0200000ULL } }, // 4-dword vtx emit
        { 0x0180u, { 0x28A15001A0000000ULL, 0xFB274000A0200300ULL } }, // 6-dword state emit
        { 0x01A0u, { 0x28A1E001A0000000ULL, 0xFB274000A0200780ULL } }, // 15-dword state emit
        { 0x2000u, { 0xFB20000484208180ULL, 0xFB24004481200080ULL } },
        { 0x2020u, { 0xF834800000000000ULL, 0ULL } },
        { 0x2040u, { 0x28851001A0000000ULL, 0ULL } },
    };

    zero_u32(usse_buf, kUsseFragPoolOff / 4u);
    for (uint32_t k = 1u; k <= kUsseStateCopyMax; ++k) {
        (void)usse_state_copy_emit(usse_buf + (kUsseStateCopyOff + (k - 1u) * kUsseStateCopySlot) / 4u, k);
    }
    for (uint32_t k = 1u; k <= kUsseVtxCopyMax; ++k) {
        (void)usse_vtx_copy_emit(usse_buf + (kUsseVtxCopyOff + (k - 1u) * kUsseVtxCopySlot) / 4u, k);
    }
    for (const auto& s : kSlots) {
        uint32_t* w = usse_buf + (s.off / 4u);
        w[0] = static_cast<uint32_t>(s.insn[0]);
        w[1] = static_cast<uint32_t>(s.insn[0] >> 32);
        w[2] = static_cast<uint32_t>(s.insn[1]);
        w[3] = static_cast<uint32_t>(s.insn[1] >> 32);
    }
    if (core.pbe_line_stride) {
        usse_set_emit(usse_buf, false);
        usse_set_emit(usse_buf + 0x2000u / 4u, false);
    }
    if (core.sec_kick) {
        usse_buf[kUsseNopOff / 4u]      = 0x00000000u;
        usse_buf[kUsseNopOff / 4u + 1u] = 0xF8040140u; // nop.end
    }
    usse_set_clear_color(usse_buf, clear_argb);
}

uint32_t frame_upload_frag(uint32_t* usse_buf, uint32_t& cursor_off,
                           const uint64_t* insns, uint32_t ninsns, uint32_t& out_size) {
    if (!usse_buf || !insns || ninsns == 0u || !usse_program_has_end(insns, ninsns)) return 0u;
    const uint32_t bytes = ninsns * 8u;
    const uint32_t aligned = (cursor_off + 31u) & ~31u;
    if (aligned + bytes > kUsseFragPoolEnd) return 0u;
    uint32_t* dst = usse_buf + (aligned / 4u);
    for (uint32_t i = 0; i < ninsns; ++i) {
        dst[i * 2u]      = static_cast<uint32_t>(insns[i]);
        dst[i * 2u + 1u] = static_cast<uint32_t>(insns[i] >> 32);
    }
    out_size = bytes;
    cursor_off = aligned + ((bytes + 31u) & ~31u);
    return aligned;
}

uint32_t frame_upload_vert(uint32_t* usse_buf, uint32_t& cursor_off,
                           const uint64_t* insns, uint32_t ninsns, uint32_t& out_size) {
    if (!usse_buf || !insns || ninsns == 0u || !usse_program_has_end(insns, ninsns)) return 0u;
    const uint32_t bytes = ninsns * 8u;
    const uint32_t aligned = (cursor_off + 31u) & ~31u;
    if (aligned < kUsseVtxPoolOff || aligned + bytes > kUsseBytes) return 0u;
    uint32_t* dst = usse_buf + (aligned / 4u);
    for (uint32_t i = 0; i < ninsns; ++i) {
        dst[i * 2u]      = static_cast<uint32_t>(insns[i]);
        dst[i * 2u + 1u] = static_cast<uint32_t>(insns[i] >> 32);
    }
    out_size = bytes;
    cursor_off = aligned + ((bytes + 31u) & ~31u);
    return aligned;
}

bool frame_build(const FrameConfig& cfg,
                 const FrameDrawDesc* draws, uint32_t ndraws,
                 uint32_t* heap_buf, uint32_t* rastgeom_buf,
                 uint32_t* usse_buf, uint32_t* vtx_buf,
                 UseRegs& use_regs, FrameStreams& out_streams) {
    if (!cfg.width || !cfg.height || cfg.width > 2048u || cfg.height > 2048u) return false;
    if (ndraws > kMaxFrameDraws) return false;
    const CoreDesc& c = *cfg.core;
    const Layout& va = *c.layout;

    use_regs.reset();
    usse_set_clear_color(usse_buf, cfg.clear_color);
    if (c.pbe_line_stride) usse_set_emit(usse_buf, cfg.samples == kMsaa4x);

    // 1. Base parameter heap + rastgeom clear/loadback records
    synth_base_heap(heap_buf, cfg, use_regs);
    gen_rastgeom(c, rastgeom_buf, cfg.width, cfg.height);

    // 2. Setup VDM records 0 & 1 (required by the TA before user draws)
    //    Matches xpsb_draw_descs[0] and xpsb_draw_descs[1] word-for-word.
    uint32_t* r0 = vtx_buf + 0u;
    r0[0] = 0x40000000u | (((va.heap + 0x0300u) >> 4) & 0x0FFFFFFFu);
    r0[1] = c.vdm_task_ctl | 3u;
    r0[2] = 0x81400006u;
    r0[3] = va.heap + 0x01FCu;
    r0[4] = 0u;
    r0[5] = ((va.heap + 0x0220u) >> 4) & 0x0FFFFFFFu;
    r0[6] = 0x02000103u;

    uint32_t* r1 = vtx_buf + 7u;
    r1[0] = 0x40000000u | (((va.heap + 0x44E0u) >> 4) & 0x0FFFFFFFu);
    r1[1] = c.vdm_task_ctl | 2u;
    r1[2] = 0x81400006u;
    r1[3] = va.heap + 0x4464u;
    r1[4] = 0u;
    r1[5] = ((va.heap + 0x4480u) >> 4) & 0x0FFFFFFFu;
    r1[6] = 0x02000103u;

    // 3. Per-draw heap slots + VDM draw records at vtx_buf[14..]
    // HW doesn't have a default for colormask / vistest (ISP word B), so if any draw emits B, all draws must.
    bool any_isp_b = false;
    for (uint32_t i = 0; i < ndraws; ++i) {
        if ((draws[i].isp_ff.a & kIspBpres) != 0u || draws[i].vis_reg >= 0) { any_isp_b = true; break; }
    }
    bool dirty_mte = false;
    for (uint32_t i = 0; i < ndraws; ++i) {
        const uint32_t slot_off = kHeapDrawBaseOff + i * kHeapDrawSlotBytes;
        if (!build_draw_slot(heap_buf, slot_off, cfg, draws[i], dirty_mte, any_isp_b, use_regs, vtx_buf + (2u + i) * 7u)) {
            return false;
        }
        dirty_mte = draws[i].hw_tcl || (draws[i].raster_word != 0u);
    }

    // 4. VDM terminator record (points to heap+0x180 terminate state block)
    uint32_t* term = vtx_buf + (2u + ndraws) * 7u;
    term[0] = 0x60000000u | (((va.heap + 0x180u) >> 4) & 0x0FFFFFFFu);
    term[1] = c.vdm_task_ctl | 1u;
    term[2] = 0xC0000000u;
    term[3] = 0u;

    const uint32_t msaa_axis = (cfg.samples == kMsaa4x) ? 2u : 1u;
    if (cfg.samples != kMsaa1x && cfg.samples != kMsaa4x) return false;
    const uint32_t msaa_pos = (msaa_axis > 1u) ? kMsaaPos4x : kMsaaPos1x;

    // 4. TA register stream (7 pairs = 14 dwords)
    const uint32_t ta_s[kTaStreamDwords] = {
        0x0204u, (msaa_axis > 1u) ? 0xC0000000u : 0x00000000u, // EUR_CR_TE_AA (2x in X, 2x in Y)
        0x0218u, c.te_psg,
        0x023Cu, 0x00000082u,
        0x0240u, 0x358637BDu,
        0x0244u, 0x358637BDu,
        0x0250u, msaa_pos,                                     // EUR_CR_MTE_MULTISAMPLECTL
        0x0238u, va.vtx,
    };
    copy_u32(out_streams.ta, ta_s, kTaStreamDwords);

    // 5. TA-Raster register stream (26 pairs = 52 dwords)
    uint32_t tx0 = 0u, ty0 = 0u;
    uint32_t tx1 = ((cfg.width + 15u) >> 4) * msaa_axis - 1u;
    uint32_t ty1 = ((cfg.height + 15u) >> 4) * msaa_axis - 1u;
    if (cfg.scissor_en && cfg.sc_w > 0u && cfg.sc_h > 0u) {
        const uint32_t sx1 = (cfg.sc_x + cfg.sc_w > cfg.width) ? cfg.width : (cfg.sc_x + cfg.sc_w);
        const uint32_t sy1 = (cfg.sc_y + cfg.sc_h > cfg.height) ? cfg.height : (cfg.sc_y + cfg.sc_h);
        if (cfg.sc_x < sx1 && cfg.sc_y < sy1) {
            tx0 = (cfg.sc_x >> 4) * msaa_axis;
            ty0 = (cfg.sc_y >> 4) * msaa_axis;
            tx1 = (((sx1 - 1u) >> 4) + 1u) * msaa_axis - 1u;
            ty1 = (((sy1 - 1u) >> 4) + 1u) * msaa_axis - 1u;
        }
    }
    const uint32_t da = c.depth_align;
    const uint32_t zls_tiles = ((cfg.width + da - 1u) / da) * (da / 16u) * msaa_axis - 1u;
    if (tx1 > 0xFFu || ty1 > 0xFFu || zls_tiles > 0xFFu) return false;

    const uint32_t zls_extent = (zls_tiles & 0xFFu) << 8;
    uint32_t zls_ctl = c.zls_ctl | zls_extent; // Format: I24ZI8S load & store + STOREMASK (xpsb_frame.c:3451)
    if (cfg.store_depth) zls_ctl |= kZlsZstoreEn | kZlsForceZstore | kZlsSstoreEn;
    if (cfg.load_depth)  zls_ctl |= kZlsZloadEn | kZlsForceZload | kZlsSloadEn;

    const uint32_t bg_off = cfg.clear_color_en ? 0x00u : kRastgeomRecBytes;
    const uint32_t bg_obj = 0x02000000u | (bg_off >> 4);
    uint32_t bg_ctl = cfg.clear_color_en ? 0x00000200u : 0x00000300u;
    if (cfg.load_depth) bg_ctl &= ~0x00000100u; // Mask plane off on depth-load pass (xpsb_frame.c:3731)
    bg_ctl |= static_cast<uint32_t>(cfg.clear_stencil); // EUR_CR_ISP_BGOBJ[7:0] = background stencil
    const uint32_t depth_rel = cfg.depth_va & ~c.zls_base_mask & ~0xFu;
    const uint32_t zls_base = cfg.depth_va & c.zls_base_mask;
    const RasterRegs regs = {
        .box0 = (tx0 << 16) | ty0, .box1 = (tx1 << 16) | ty1,
        .aa_mode = (msaa_axis > 1u) ? 1u : 0u,
        .zls_ctl = zls_ctl, .zls_base = zls_base, .zls_off = depth_rel,
        .bg_obj = bg_obj, .bg_ctl = bg_ctl, .bg_depth = cfg.clear_depth,
        .msaa_pos = msaa_pos, .pixel_event_va = va.heap + 0x20u,
    };
    raster_stream(c, regs, out_streams.raster);

    // 6. OOM partial-render stream (3 pairs = 6 dwords, switches bg to loadback)
    const uint32_t oom_bg = 0x02000000u | (kRastgeomRecBytes >> 4);
    const uint32_t oom_s[kOomStreamDwords] = {
        0x04C4u, oom_bg,
        0x04BCu, 0x00000300u,
        0x04B8u, f32_bits(cfg.clear_depth),
    };
    copy_u32(out_streams.oom, oom_s, kOomStreamDwords);

    return true;
}

bool frame_build_copy(const CopyConfig& cfg, uint32_t* heap_buf, uint32_t* rastgeom_buf,
                      UseRegs& use_regs, uint32_t (&raster)[kRasterStreamDwords]) {
    const CoreDesc& c = *cfg.core;
    const uint32_t x1 = cfg.dx + cfg.w, y1 = cfg.dy + cfg.h;
    if (!c.transfer_copy || !cfg.w || !cfg.h || x1 > 2048u || y1 > 2048u) return false;
    if (cfg.sx + cfg.w > cfg.src_stride_px || cfg.sy + cfg.h > cfg.src_h || x1 > cfg.dst_stride_px) return false;

    use_regs.reset();
    const uint32_t h_va = c.layout->heap + kHeapCopyOff;
    uint32_t* h = heap_buf + kHeapCopyOff / 4u;
    zero_u32(h, kHeapCopyBytes / 4u);
    pixel_event(c, h, h_va, { cfg.dst_va, cfg.dst_stride_px, kFmt8888, cfg.dx, cfg.dy, x1 - 1u, y1 - 1u }, use_regs);
    // The descriptor has no pitch: the source is as wide as its rows
    if (!loadback_program(c, h, cfg.src_va, cfg.src_stride_px, cfg.src_h, cfg.src_stride_px, kFmt8888, use_regs)) return false;
    if (c.sec_kick) {
        pds_gen_sec_kick(heap_buf + kHeapSecKickOff / 4u, encode_doutu(c, use_regs, kUsseNopOff, 0x08u, kUseDmPixel, 0u));
    }

    const float sw = static_cast<float>(cfg.src_stride_px), sh = static_cast<float>(cfg.src_h);
    const float xy[4] = { static_cast<float>(cfg.dx), static_cast<float>(cfg.dy), static_cast<float>(x1), static_cast<float>(y1) };
    const float uv[4] = { static_cast<float>(cfg.sx) / sw, static_cast<float>(cfg.sy) / sh,
                          static_cast<float>(cfg.sx + cfg.w) / sw, static_cast<float>(cfg.sy + cfg.h) / sh };
    uint32_t* r = rastgeom_buf + kRastgeomCopyOff / 4u;
    zero_u32(r, kRastgeomRecBytes / 4u);
    background_object(c, r, h_va + 0x160u, h_va + 0x120u, true, xy, uv);

    const RasterRegs regs = {
        .render_type = kRenderFastScale,
        .box0 = (cfg.dx >> 4) << 16 | (cfg.dy >> 4), .box1 = ((x1 - 1u) >> 4) << 16 | ((y1 - 1u) >> 4),
        .bg_obj = 0x02000000u | (kRastgeomCopyOff >> 4), .bg_ctl = 0x00000200u, .bg_depth = 1.0f,
        .msaa_pos = kMsaaPos1x, .pixel_event_va = h_va + 0x20u,
    };
    raster_stream(c, regs, raster);
    return true;
}

} // namespace pvr::sgx
