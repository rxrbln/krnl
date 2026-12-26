// Model of celsius, the 3D class of the GeForce 256, GeForce2 and GeForce4 MX (NV10 to NV18), for the host test: its
// methods as rnndb nv10_3d.xml has them, the PGRAPH setup and transform pipe nouveau loads, two texture units, two
// combiner stages with two constant colours, on emu_tcl.h; what rnndb leaves open follows nouveau_vieux nv10_*
// (UNVERIFIED in docs/RIVA.md)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-riva/riva_celsius_regs.h"
#include "drivers/nv-riva/test/emu_tcl.h"

namespace emu {

namespace CV = fb::riva::cv;

struct Celsius : Tcl<Celsius> {
    static constexpr uint32_t kUnits = CV::kUnits, kBeginEnd = CV::kBeginEnd, kVtxPos4f = CV::kVtxPos4f, kVtxCol4i = CV::kVtxCol4i;
    static constexpr uint32_t kVtxCol23i = CV::kVtxCol23i, kVtxFog1f = CV::kVtxFog1f, kRtZ24S8 = CV::kRtZ24S8, kFogCoeff = CV::kFogCoeff;
    static constexpr uint32_t kFogCoordFog = CV::kFogCoordFog, kViewportTranslate = CV::kViewportTranslate;
    static constexpr uint32_t kLogicOpEnable = CV::kLogicOpEnable, kLogicOp = CV::kLogicOp;
    static constexpr double kWindowBias = CV::kWindowBias;
    static constexpr uint32_t vtx_tex4f(uint32_t u) { return CV::vtx_tex4f(u); }

    bool nv15() const { return c->chipset >= 0x11; }
    bool nv17() const { return c->chipset >= 0x17 && c->chipset != 0x1a; }

    // nv10tcl-base (nv10_3d.xml:49-148) and the methods of the class the model knows (:152-478)
    void methods() {
        range(CV::kFlipSetRead, 3), range(TC::kRtHoriz, 6), range(CV::tex_offset(0), 2), range(CV::tex_format(0), 2), range(CV::tex_enable(0), 2);
        range(CV::tex_npot_pitch(0), 2), range(CV::tex_npot_size(0), 2), range(CV::tex_filter(0), 2), range(TC::kRcInAlpha, 12), range(TC::kUnk290, 1), range(TC::kLightModel, 2), range(TC::kFogMode, 4);
        range(TC::kClipMode, 1), range(CV::kColorMaskEnable, 1), range(TC::kClipHoriz, 2 * TC::kClipWindows), range(TC::kAlphaFuncEnable, 11);
        range(TC::kStencilEnable, (TC::kFrontFace - TC::kStencilEnable) / 4 + 1), range(CV::kNormalizeEnable, 1), range(CV::kSeparateSpecular, 2);
        range(CV::kTexGenMode, 8), range(CV::kTexMatrixEnable, 2), range(CV::kViewMatrixEnable, 2), range(CV::kProvokingVertex, 1);
        range(CV::kModelview0, 16), range(CV::kProjection, 16), range(CV::kFogCoeff, 3), range(CV::kViewportTranslate, 4), range(CV::kVtxPos4f, 4);
        range(CV::kVtxCol4i, 1), range(CV::kVtxCol23i, 1), range(CV::vtx_tex4f(0), 4), range(CV::vtx_tex4f(1), 4), range(CV::kVtxFog1f, 1);
        range(CV::kEdgeflagEnable, 1), range(CV::kLogicOpEnable, 2), range(CV::kUnk0d84, 1), range(CV::kBeginEnd, 1);
    }
    // the variants of rnndb: FLIP and COLOR_LOGIC_OP from NV15 (:50, :473), COLOR_MASK_ENABLE and UNK0D84 of NV17 (:457, :435)
    bool method_ok(uint32_t mth) {
        if ((mth >= CV::kFlipSetRead && mth < CV::kFlipSetRead + 12) || mth == CV::kLogicOpEnable || mth == CV::kLogicOp)
            return nv15() || (fail("NV15 method %x", mth), false);
        if (mth == CV::kColorMaskEnable || mth == CV::kUnk0d84) return nv17() || (fail("NV17 method %x", mth), false);
        return true;
    }
    bool vertex_method(uint32_t mth) { return mth >= 0xc00 && mth < 0xcf0; } // constant vertex attributes (:158-209)
    bool action(uint32_t, uint32_t) { return false; }
    bool dma_other(uint32_t mth) { return nv17() && (mth == CV::kUnk01ac || mth == 0x1b0); } // UNK01AC, DMA_HIERZ (:451, :428)
    // VIEWPORT_CLIP: 11 bits and the enable of each side on NV10 to NV17 (:87-102); others than both on are not modelled
    void clip(uint32_t v, int& lo, int& hi) {
        if ((v & CV::kClipEnable) != CV::kClipEnable || (v & 0xf000f000u)) fail("viewport clip %x", v);
        lo = v & 0x7ff, hi = v >> 16 & 0x7ff;
    }
    // window depth clamped to DEPTH_RANGE_NEAR and FAR (nouveau_vieux nv10_state_fb.c:215-217)
    double depth(double z) { return std::clamp(z, f(TC::kDepthRangeNear), f(CV::kDepthRangeFar)); }
    bool stipple(int, int) { return true; }
    // positions by PROJECTION_MATRIX alone, as GL column major: nouveau_vieux puts the viewport scale times the
    // modelview projection there (nv10_state_tnl.c:485-496); MODELVIEW0 gives eye coordinates for lighting and fog
    void transform(const double* pos, double* o) {
        for (int r = 0; r < 4; ++r) {
            o[r] = 0;
            for (int k = 0; k < 4; ++k) o[r] += f(CV::kProjection + 4 * (4 * k + r)) * pos[k];
        }
    }

    // nv10_gr_init (nouveau gr nv10.c:1136-1170), the context of channel 0 loaded (:903-904) and its transform pipe
    // as nv10_gr_create_pipe has it (:630-780)
    void bind() {
        auto reg = [&](uint32_t off) { return c->reg[off / 4]; };
        if (reg(R::kGrDebug1) != 0x00118700 || reg(R::kGrDebug2) != 0x25f92ad9 || reg(R::kGrDebug3) != (0x55de0830u | 1u << 29 | 1u << 31))
            fail("PGRAPH debug 1 %x, 3 %x", reg(R::kGrDebug1), reg(R::kGrDebug3));
        if (reg(CV::kGrDebug4) != (c->chipset >= 0x17 ? 0x1f000000u : 0u) || reg(R::kGrCtxCtl10) != 0x10010100 || (reg(CV::kGrCtxUser) >> 24))
            fail("PGRAPH debug 4 %x, context control %x", reg(CV::kGrDebug4), reg(R::kGrCtxCtl10));
        if (reg(CV::kGrFfintfcSt2) != 0x08000000 || reg(0x400e9c) != 0x4b7fffff || reg(0x400514) != 0x0001ffff) fail("PGRAPH channel context %x", reg(0x400e9c));
        struct W {
            uint32_t at, v;
        };
        static constexpr W kPipe[] = {{0x0040, 0}, {0x64c0, 0}, {0x6400 + 4 * 211, 0x3f800000}, {0x6400 + 4 * 212, 0x40000000}, {0x6400 + 4 * 220, 0x3f000000},
                                      {0x6800 + 4 * 162, 0x3f800000}, {0x6c00 + 4 * 4, 0xbf800000}, {0x7000 + 4 * 12, 0x7149f2ca}, {0x7000 + 4 * 40, 0x7149f2ca},
                                      {0x7000 + 4 * 44, 0}};
        for (const W& w : kPipe)
            if (c->xf_pipe[w.at / 4] != w.v) fail("transform pipe word %x: %x", w.at, c->xf_pipe[w.at / 4]);
        if (reg(CV::kGrXfmode0) || reg(CV::kGrXfmode1)) fail("transform mode %x", reg(CV::kGrXfmode0));
    }

    // Only what the model draws: no lighting, texture generation or matrices, vertex blending, culling, dithering,
    // polygon offset or smoothing
    bool raster_ok(const Target&) {
        const uint32_t view = m[CV::kViewMatrixEnable / 4];
        bool ok = m[TC::kShadeModel / 4] == TC::kShadeSmooth && !m[TC::kCullEnable / 4] && !m[TC::kDitherEnable / 4] && !m[TC::kLightingEnable / 4] &&
                  m[TC::kPolyModeFront / 4] == TC::kPolyFill && m[CV::kPolyModeBack / 4] == TC::kPolyFill && !m[TC::kPolySmoothEnable / 4] &&
                  !m[CV::kVertexWeightEnable / 4] && (view & 5) == CV::kViewProjection && !m[CV::kTexMatrixEnable / 4] && !m[CV::kTexMatrixEnable / 4 + 1];
        for (uint32_t i = 0; i < 3; ++i) ok &= !m[TC::kPolyOffsetPointEnable / 4 + i];
        for (uint32_t i = 0; i < 8; ++i) ok &= !m[CV::kTexGenMode / 4 + i];
        if (nv17() && m[CV::kColorMaskEnable / 4] != 1) ok = false; // nouveau_vieux sets it on NV17 (nv10_context.c:257)
        return ok || (fail("celsius raster state"), false);
    }

    // --- textures (:373-408): TEX_FORMAT without a level count, MIPMAP takes the levels to MIPMAP_MAX_LOD; bits 4-6
    // and 12-14 as nouveau_vieux writes them (nv10_state_tex.c:181-185); levels of detail 4.8 and bias 5.8 fixed point
    // around the whole levels rnndb has (kelvin's layout); no border colour ---
    bool tex_of(uint32_t u, Tex& t) {
        const uint32_t fm = m[CV::tex_format(u) / 4], en = m[CV::tex_enable(u) / 4], fl = m[CV::tex_filter(u) / 4];
        const bool mip = fm & CV::kTfMipmap;
        t.off = m[CV::tex_offset(u) / 4], t.fmt = fm >> CV::kTfFmtShift & 31, t.lw = fm >> CV::kTfLog2UShift & 15, t.lh = fm >> CV::kTfLog2VShift & 15;
        t.cpp = tex_cpp(t.fmt), t.ws = fm >> CV::kTfWrapSShift & 15, t.wt = fm >> CV::kTfWrapTShift & 15, t.minf = fl >> CV::kTfiMinShift & 15;
        t.magf = fl >> CV::kTfiMagShift & 15, t.border = 0;
        t.levels = mip ? std::max(t.lw, t.lh) + 1 : 1;
        t.max_lod = (en >> CV::kTeMaxLodShift & CV::kTeLodMask) / 256.0, t.min_lod = (en >> CV::kTeMinLodShift & CV::kTeLodMask) / 256.0;
        t.bias = static_cast<int32_t>((fl & CV::kTfiBiasMask) << 19) / (256.0 * 524288.0);
        auto wrap_ok = [](uint32_t w) { return w >= TC::kWrapRepeat && w <= TC::kWrapClampGl && w != TC::kWrapBorder; };
        if (t.fmt >= CV::kTfA1R5G5B5Rect && t.fmt <= CV::kTfA8R8G8B8Rect) return rect_of(u, t, fm, en, fl);
        if ((fm & 0x7fu) != (CV::kTfDma0 | CV::kTfOrigins) || (fm & 0x7000u) != CV::kTfLevel1 || !tex_fmt_ok(t.fmt) || !wrap_ok(t.ws) || !wrap_ok(t.wt) ||
            (t.off & 127) || !dma_tex || (en & ~(CV::kTeEnable | CV::kTeLodMask << CV::kTeMaxLodShift | CV::kTeLodMask << CV::kTeMinLodShift)) || (fl & 0x00ffe000u) || !t.minf ||
            t.minf > (mip ? 6u : 2u) || !t.magf || t.magf > 2)
            return fail("texture %u: format %x", u, fm), false;
        if ((mip && t.max_lod > t.levels - 1) || t.min_lod > t.max_lod) fail("texture %u: levels of detail %x", u, en);
        return true;
    }
    // Rectangles (*_RECT, :380): NPOT_PITCH and NPOT_SIZE (:396-401), one level, texel coordinates as nouveau_vieux
    // passes them; rows 64 byte aligned (nouveau_surface.c:66), clamps only as GL has them
    bool rect_of(uint32_t u, Tex& t, uint32_t fm, uint32_t en, uint32_t fl) {
        const uint32_t np = m[CV::tex_npot_pitch(u) / 4], ns = m[CV::tex_npot_size(u) / 4];
        t.rect = true, t.pitch = np >> 16, t.rw = ns >> 16, t.rh = ns & 0xffff, t.levels = 1, t.min_lod = t.max_lod = t.bias = 0;
        t.fmt = t.fmt == CV::kTfA8R8G8B8Rect ? TC::kTfA8R8G8B8 : t.fmt == CV::kTfR5G6B5Rect ? TC::kTfR5G6B5 : TC::kTfA1R5G5B5, t.cpp = tex_cpp(t.fmt);
        auto clamp_ok = [](uint32_t w) { return w == TC::kWrapEdge || w == TC::kWrapClampGl; };
        if ((fm & 0x7fu) != (CV::kTfDma0 | CV::kTfOrigins) || (fm & 0xf000u) != CV::kTfLevel1 || !clamp_ok(t.ws) || !clamp_ok(t.wt) || (np & 0xffff) ||
            (t.pitch & 63) || t.pitch < t.rw * t.cpp || !t.rw || !t.rh || (t.off & 127) || !dma_tex || en != CV::kTeEnable || (fl & 0x00ffffffu) ||
            !t.minf || t.minf > 2 || !t.magf || t.magf > 2)
            return fail("texture %u: rectangle %x", u, fm), false;
        return true;
    }
    bool textures(Tex* tex, bool* used) {
        for (uint32_t u = 0; u < CV::kUnits; ++u)
            if ((used[u] = m[CV::tex_enable(u) / 4] & CV::kTeEnable) && !tex_of(u, tex[u])) return false;
        return true;
    }

    // --- register combiners: OPERATION of the second stage's RGB output runs one or both (nouveau_vieux
    // nv10_state_frag.c:388-393), CONSTANT_COLOR0 and 1 for both ---
    uint32_t stages() const { return (m[CV::rc_out_rgb(1) / 4] >> CV::kRcOpShift & 7) == CV::kRcOpTwo ? 2 : 1; }
    bool combiners_ok() {
        const uint32_t op = m[CV::rc_out_rgb(1) / 4] >> CV::kRcOpShift & 7;
        if ((op != CV::kRcOpTwo && op != CV::kRcOpOne) || (m[CV::rc_out_rgb(0) / 4] >> CV::kRcOpShift) || (m[CV::rc_out_rgb(1) / 4] >> 30))
            return fail("combiner operation %x", m[CV::rc_out_rgb(1) / 4]), false;
        if (op == CV::kRcOpOne && ((m[CV::rc_out_rgb(1) / 4] & 0x3ffffu) || m[CV::rc_out_alpha(1) / 4])) return fail("outputs of a second stage that does not run"), false;
        return true;
    }
    void combine(Regs& g) {
        for (int k = 0; k < 4; ++k) g.r[1].c[k] = Card::argb(m[CV::rc_color(0) / 4]).c[k] / 255.0, g.r[2].c[k] = Card::argb(m[CV::rc_color(1) / 4]).c[k] / 255.0;
        for (uint32_t s = 0; s < stages(); ++s)
            stage(g, s, m[CV::rc_in_rgb(s) / 4], m[CV::rc_out_rgb(s) / 4] & ~(7u << CV::kRcOpShift), m[CV::rc_in_alpha(s) / 4], m[CV::rc_out_alpha(s) / 4], 0);
    }
};

} // namespace emu
