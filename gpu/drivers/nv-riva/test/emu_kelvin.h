// Model of kelvin, the 3D class of the GeForce3 and GeForce4 Ti (NV20, NV25, NV28), for the host test: the PGRAPH
// setup and channel context nouveau writes, transform by the projection matrix, four texture units with the texture
// shader, up to eight combiner stages, polygon stipple, hierarchical depth and CLEAR_BUFFERS on emu_tcl.h
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-riva/riva_kelvin_regs.h"
#include "drivers/nv-riva/test/emu_tcl.h"

namespace emu {

namespace KV = fb::riva::kv;

struct Kelvin : Tcl<Kelvin> {
    static constexpr uint32_t kUnits = KV::kUnits, kBeginEnd = KV::kBeginEnd, kVtxPos4f = KV::kVtxPos4f, kVtxCol4i = KV::kVtxCol4i;
    static constexpr uint32_t kVtxCol23i = KV::kVtxCol23i, kVtxFog1f = KV::kVtxFog1f, kRtZ24S8 = KV::kRtZ24S8, kFogCoeff = KV::kFogCoeff;
    static constexpr uint32_t kFogCoordFog = KV::kFogCoordFog, kViewportTranslate = KV::kViewportTranslate;
    static constexpr uint32_t kLogicOpEnable = KV::kLogicOpEnable, kLogicOp = KV::kLogicOp;
    static constexpr double kWindowBias = 0;
    static constexpr uint32_t vtx_tex4f(uint32_t u) { return KV::vtx_tex4f(u); }

    void methods() {
        range(KV::kNotify, 1), range(KV::kFlipSetRead, 3), range(KV::kRtHoriz, 6), range(KV::kHierzPitch, 2), range(KV::kRcInAlpha, 8);
        range(KV::kRcFinal0, 3), range(KV::kLightModel, 1), range(KV::kFogMode, 4), range(KV::kClipMode, 1), range(KV::kClipHoriz, 16);
        range(KV::kAlphaFuncEnable, 6), range(KV::kPointParamsEnable, 2), range(KV::kLineSmoothEnable, 2), range(KV::kStencilEnable, 5), range(KV::kAlphaFunc, 19);
        range(KV::kPolyOffsetFactor, 4), range(KV::kDepthRangeNear, 2), range(KV::kCullFace, 2), range(KV::kNormalizeEnable, 1);
        range(KV::kSeparateSpecular, 2), range(KV::kTexGenMode, 16), range(KV::kTexMatrixEnable, 4), range(KV::kPointSize, 1);
        range(0x1760, 13), range(0x1818, 1);
        range(KV::kProjection, 16), range(KV::kFogCoeff, 3), range(KV::kUnk9f8, 2), range(KV::kUnka1c, 1), range(KV::kViewportTranslate, 4);
        range(KV::kRcConstColor0, 32), range(KV::kViewportScale, 4), range(KV::kPolyStippleEnable, 33), range(KV::kVtxPos4f, 4);
        range(KV::kVtxCol4i, 1), range(KV::kVtxCol23i, 1), range(KV::kVtxFog1f, 1), range(KV::kEdgeflagEnable, 1), range(KV::kLightTwoSide, 1);
        range(KV::kLogicOpEnable, 2), range(KV::kUnk17cc, 1), range(KV::kUnk17e0, 3), range(KV::kUnk17ec, 3), range(KV::kTexShaderCull, 2);
        range(KV::kVtxAttr4f + 16, 60), range(KV::kDepthClamp, 3), range(KV::kUnk1d84, 2), range(KV::kClearDepthValue, 3);
        range(KV::kUnk1da4, 1), range(KV::kRcColor0, 2), range(KV::kRcOutRgb, 8), range(KV::kRcEnable, 1), range(KV::kUnk1e68, 3);
        range(KV::kEngine, 2);
        for (uint32_t u = 0; u < KV::kUnits; ++u) {
            range(KV::vtx_tex4f(u), 4), range(KV::tex_offset(u), 6), range(KV::tex_border(u), 1);
            range(KV::tex_npot_size(u), 1);
        }
    }
    bool method_ok(uint32_t mth) {
        if ((mth == KV::kHierzPitch || mth == KV::kHierzOffset) && c->chipset < 0x25) return fail("NV25 method %x on NV20", mth), false;
        return true;
    }
    bool vertex_method(uint32_t mth) { return mth >= KV::kVtxPos4f && mth < 0x1700; }
    unsigned word = 0;
    bool action(uint32_t mth, uint32_t v) {
        // Untextured XYZ and packed diffuse colour for the object draw test.
        if (mth == 0x1818) {
            if (m[0x1760 / 4] != 0x32 || m[0x176c / 4] != 0x44) fail("inline format");
            if (word < 3) m[KV::kVtxPos4f / 4 + word] = v;
            else {
                m[KV::kVtxPos4f / 4 + 3] = 0x3f800000;
                m[KV::kVtxCol4i / 4] = v;
                vertex();
            }
            word = (word + 1) % 4;
            return true;
        }
        if (mth != KV::kClearBuffers) return false;
        clear(v);
        return true;
    }
    bool dma_other(uint32_t mth) { return (mth == KV::kDmaHierz || mth == KV::kUnk1ac) && c->chipset >= 0x25; }
    void clip(uint32_t v, int& lo, int& hi) { lo = v & 0xfff, hi = v >> 16 & 0xfff; }
    double depth(double z) { return z; }
    bool stipple(int x, int y) { return !m[KV::kPolyStippleEnable / 4] || (m[KV::kPolyStipple / 4 + (y & 31)] >> (31 - (x & 31)) & 1); }
    // transform: the projection matrix, in hardware row order
    void transform(const double* pos, double* o) {
        for (int r = 0; r < 4; ++r) {
            o[r] = 0;
            for (int k = 0; k < 4; ++k) o[r] += f(KV::kProjection + 4 * (4 * r + k)) * pos[k];
        }
    }

    // The PGRAPH setup and context of channel 0 as nouveau's nv20_gr_init and channel setup leave them
    void bind() {
        const bool nv25 = c->chipset >= 0x25;
        auto reg = [&](uint32_t off) { return c->reg[off / 4]; };
        const uint32_t table = reg(KV::kGrCtxTable) * 16, ctx = c->inst(table) * 16;
        if (table != KV::kCtxTable || ctx != KV::kGrCtx) return fail("context table %x, context %x", table, ctx);
        struct W {
            uint32_t off, v;
        };
        static constexpr W k20[] = {{0x0000, 1}, {0x033c, 0xffff0000}, {0x05a4, 0x4b7fffff}, {0x1c1c, 0x10700ff9}, {0x2494, 0x000c001b}, {0x2880, 0xbf800000}, {0x3578, 0x001c527c}};
        static constexpr W k25[] = {{0x0028, 1}, {0x035c, 0xffff0000}, {0x0630, 0xf0e0d0c0}, {0x1b04, 0x10700ff9}, {0x237c, 0x000c001b}, {0x2768, 0xbf800000}, {0x34a0, 0x001c527c}};
        const W* list = nv25 ? k25 : k20;
        for (uint32_t i = 0; i < 7; ++i)
            if (c->inst(ctx + list[i].off) != list[i].v) fail("channel context word %x: %x", list[i].off, c->inst(ctx + list[i].off));
        if (reg(R::kGrDebug3) != KV::kDebug3AutoCtx || reg(KV::kGrCtxControl) != 0x10000100 || reg(R::kGrIntrEn) != ~0u)
            fail("PGRAPH debug 3 %x, context control %x", reg(R::kGrDebug3), reg(KV::kGrCtxControl));
        if (reg(0x400864) != static_cast<uint32_t>(c->vram.size()) - 2 || reg(0x400868) != reg(0x400864)) fail("PGRAPH memory limit %x", reg(0x400864));
        if (nv25 ? reg(0x400b80) != 0x1cbd3883 || reg(0x400890) != 0x00a8cfff : reg(0x400b80) != 0x45eae20e || reg(0x400880) != 0x0008c7df)
            fail("PGRAPH setup of the chipset %x", reg(0x400b80));
    }
    bool raster_ok(const Target& t) {
        if (m[KV::kEngine / 4] != KV::kEngineFixed || m[KV::kShadeModel / 4] != KV::kShadeSmooth || m[KV::kCullEnable / 4] || m[KV::kDitherEnable / 4] ||
            m[KV::kLightingEnable / 4] || m[KV::kDepthClamp / 4] != 1 || m[KV::kPolyModeFront / 4] != KV::kPolyFill)
            return fail("kelvin raster state"), false;
        if (c->chipset >= 0x25 && (m[KV::kDepthTestEnable / 4] || m[KV::kStencilEnable / 4])) {
            // pitch × rows: the width aligned to 128, the height aligned to 2 (nouveau_vieux
            // nv20_state_fb.c:60-62), over the extent RT_HORIZ/RT_VERT draw
            const uint32_t hp = m[KV::kHierzPitch / 4], ho = m[KV::kHierzOffset / 4], hz = m[KV::kRtHoriz / 4], vt = m[KV::kRtVert / 4];
            const uint32_t w = (hz & 0xffff) + (hz >> 16), h = (vt & 0xffff) + (vt >> 16);
            if (hp < (w + 127) / 128 * 128 || !ho || uint64_t{ho} + uint64_t{hp} * ((h + 1) & ~1u) > c->vram.size() - R::kRaminReserve)
                return fail("hierarchical depth buffer %x pitch %x", ho, hp), false;
        }
        return true;
    }

    void clear(uint32_t bits) {
        Target t;
        if (!target(t)) return;
        if (bits & ~0xf3u) fail("clear bits %x", bits);
        if (c->chipset == 0x28 && (bits & KV::kClearZ) && m[KV::kDepthWrite / 4]) fail("NV28 depth writes enabled during Z clear");
        int x0, y0, x1, y1;
        bounds(t, x0, y0, x1, y1);
        ++clears;
        const uint32_t cv = m[KV::kClearValue / 4], zv = m[KV::kClearDepthValue / 4];
        uint32_t cmask = 0;
        for (int k = 0; k < 4; ++k)
            if (bits >> (4 + k) & 1)
                cmask |= t.cpp == 4 ? 0xffu << (k == 3 ? 24 : 16 - 8 * k) : k == 0 ? 0xf800u : k == 1 ? 0x07e0u : k == 2 ? 0x001fu : 0u;
        if ((bits & 3) && !c->zcomp_fits(t.zeta, true, t.zcpp == 4)) fail("depth buffer %x in a region compressed for another format", t.zeta);
        const uint32_t zmask = (bits & 1 ? (t.zcpp == 4 ? 0xffffff00u : 0xffffu) : 0u) | (bits & 2 && t.zcpp == 4 ? 0xffu : 0u);
        if ((bits & 2) && t.zcpp != 4) fail("stencil clear of a 16 bit depth buffer");
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                if (cmask) {
                    const uint32_t at = color_at(t, x, y);
                    c->store(at, (c->load(at, t.cpp) & ~cmask) | (cv & cmask), t.cpp);
                }
                if (zmask) {
                    const uint32_t at = zeta_at(t, x, y);
                    c->store(at, (c->load(at, t.zcpp) & ~zmask) | (zv & zmask), t.zcpp);
                }
            }
    }

    // --- textures: the units the texture shader samples ---
    bool tex_of(uint32_t u, Tex& t) {
        const uint32_t fm = m[KV::tex_format(u) / 4], en = m[KV::tex_enable(u) / 4], fl = m[KV::tex_filter(u) / 4], wr = m[KV::tex_wrap(u) / 4];
        t.off = m[KV::tex_offset(u) / 4], t.fmt = fm >> 8 & 0xff, t.levels = fm >> 16 & 15, t.lw = fm >> 20 & 15, t.lh = fm >> 24 & 15;
        t.cpp = t.fmt == KV::kTfA8R8G8B8 || t.fmt == KV::kTfX8R8G8B8 ? 4 : 2;
        t.ws = wr & 0xff, t.wt = wr >> 8 & 0xf, t.minf = fl >> 16 & 0x3f, t.magf = fl >> 24 & 15, t.border = m[KV::tex_border(u) / 4];
        t.max_lod = (en >> KV::kTeMaxLodShift & 0xfff) / 256.0, t.min_lod = (en >> KV::kTeMinLodShift & 0xfff) / 256.0;
        t.bias = static_cast<int32_t>((fl & 0x1fff) << 19) / (256.0 * 524288.0);
        if (t.fmt == KV::kTfA8R8G8B8Rect) {
            const uint32_t pitch = m[KV::tex_npot_pitch(u) / 4], size = m[KV::tex_npot_size(u) / 4];
            t.rect = true, t.pitch = pitch >> 16, t.rw = size >> 16, t.rh = size & 0xffff;
            t.fmt = KV::kTfA8R8G8B8, t.cpp = 4;
            if ((pitch & 0xffff) || (t.pitch & 63) || !t.rw || !t.rh || t.pitch < t.rw * t.cpp ||
                uint64_t{t.off} + uint64_t{t.rh - 1} * t.pitch + t.rw * t.cpp > c->vram.size() ||
                (fm & KV::kTfCubic) || (fm >> 4 & 15) != 2 || t.levels != 1 || t.minf != KV::kFilterNearest ||
                t.magf != KV::kFilterNearest || t.ws != KV::kWrapEdge || t.wt != KV::kWrapEdge)
                return fail("texture %u: rectangle %x", u, fm), false;
        }
        const bool fmt_ok = t.fmt == KV::kTfA8R8G8B8 || t.fmt == KV::kTfX8R8G8B8 || t.fmt == KV::kTfR5G6B5 || t.fmt == KV::kTfA4R4G4B4 || t.fmt == KV::kTfA1R5G5B5;
        // cube maps (CUBIC, nv20_3d.xml:441): square, faces +X -X +Y -Y +Z -Z each with all levels, 128 byte aligned
        // (xemu, UNVERIFIED), wrap R as S and T
        t.cube = fm & KV::kTfCubic;
        // 3D (DIMS 3, BASE_SIZE_W): levels one swizzled box each, as NV3x (UNVERIFIED), wrap R as S and T
        const uint32_t dims = fm >> 4 & 15;
        t.vol = dims == 3, t.lp = fm >> 28, t.wr = wr >> 16 & 15;
        if (t.vol && (t.cube || !t.wr || t.wr > 5)) return fail("texture %u: 3D %x", u, fm), false;
        const uint32_t last = t.levels ? t.levels - 1 : 0;
        if (t.cube) t.face = (level_at(t, last) + std::max(1u << t.lw >> last, 1u) * std::max(1u << t.lh >> last, 1u) * t.cpp - t.off + 127) & ~127u;
        if (t.cube && (t.lw != t.lh || (wr >> 16 & 15) < 1 || (wr >> 16 & 15) > 5)) return fail("texture %u: cube map %x", u, fm), false;
        if (!(en & KV::kTeEnable) || (fm & 0x0b) != (KV::kTfDma0 | KV::kTfBorderColor) || (dims != 2 && dims != 3) || !fmt_ok || (!t.vol && t.lp) ||
            !t.levels || t.levels > std::max({t.lw, t.lh, t.vol ? t.lp : 0u}) + 1 || (t.off & 127) || !dma_tex || (fl & 0xe000) != KV::kTfiKernel || !t.minf || t.minf > 6 || !t.magf ||
            t.magf > 2 || !t.ws || t.ws > 5 || !t.wt || t.wt > 5 || (!t.cube && !t.vol && t.wr != KV::kWrapEdge) || (en & 0x8000003f))
            return fail("texture %u: format %x", u, fm), false;
        if (t.max_lod > t.levels - 1) fail("texture %u: largest level of detail beyond its levels", u);
        return true;
    }
    bool textures(Tex* tex, bool* used) {
        const uint32_t op = m[KV::kTexShaderOp / 4];
        if (op >> 20) fail("texture shader %x", op);
        for (uint32_t u = 0; u < KV::kUnits; ++u) {
            const uint32_t o = op >> 5 * u & 31;
            const uint32_t fm = m[KV::tex_format(u) / 4];
            const uint32_t want = fm & KV::kTfCubic ? KV::kShaderTextureCube : (fm >> 4 & 15) == 3 ? KV::kShaderTexture3d : KV::kShaderTexture2d;
            if (o && (o != want || !tex_of(u, tex[u]))) return fail("texture shader %x", op), false;
            if (!o && (m[KV::tex_enable(u) / 4] & KV::kTeEnable)) fail("unit %u enabled without a shader", u);
            used[u] = o;
        }
        return true;
    }

    // --- register combiners: RC_ENABLE stages, the constants of each stage or of the first ---
    bool combiners_ok() {
        const uint32_t ctl = m[KV::kRcEnable / 4], n = ctl & 15;
        if (!n || n > KV::kMaxCombiners || (ctl & ~(15u | KV::kRcUniqueC0 | KV::kRcUniqueC1 | KV::kRcMuxMsb))) return fail("combiner control %x", ctl), false;
        return true;
    }
    void combine(Regs& g) {
        const uint32_t ctl = m[KV::kRcEnable / 4], n = ctl & 15;
        for (uint32_t s = 0; s < n; ++s) {
            const uint32_t k0 = m[KV::kRcConstColor0 / 4 + ((ctl & KV::kRcUniqueC0) ? s : 0)], k1 = m[KV::kRcConstColor1 / 4 + ((ctl & KV::kRcUniqueC1) ? s : 0)];
            for (int k = 0; k < 4; ++k) g.r[1].c[k] = Card::argb(k0).c[k] / 255.0, g.r[2].c[k] = Card::argb(k1).c[k] / 255.0;
            stage(g, s, m[KV::kRcInRgb / 4 + s], m[KV::kRcOutRgb / 4 + s], m[KV::kRcInAlpha / 4 + s], m[KV::kRcOutAlpha / 4 + s], KV::kRcAbBlueToAlpha);
        }
    }
};

} // namespace emu
