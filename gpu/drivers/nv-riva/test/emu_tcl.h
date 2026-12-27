// Model of what celsius (NV1x) and kelvin (NV2x) share, for the host test: the nv10tcl-base methods (rnndb
// nv10_3d.xml:49-148), immediate triangles with perspective, swizzled textures, the register combiners
// (nv_3ddefs.xml:241-343), fog, alpha, stencil and depth tests, blending, logic operations and the colour mask; the
// class (emu_celsius.h, emu_kelvin.h) gives its methods, transform, units and combiner stages
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-riva/riva_tcl_regs.h"
#include "drivers/nv-riva/test/emu.h"

namespace emu {

namespace TC = fb::riva::tcl;

template <class D> struct Tcl {
    static constexpr uint32_t kMaxUnits = 4;
    Card* c = nullptr;
    std::vector<uint32_t> m = std::vector<uint32_t>(0x2000 / 4);
    std::vector<bool> known = std::vector<bool>(0x2000 / 4);
    bool dma_tex = false, dma_color = false, dma_zeta = false, bound = false, in_prim = false;
    struct Vtx {
        double pos[4], tex[kMaxUnits][4], fog;
        uint32_t col, col2;
    };
    std::vector<Vtx> prim;
    uint64_t clears = 0;

    D& cls() { return static_cast<D&>(*this); }
    void attach(Card& card) {
        c = &card;
        card.tcl_method = [this](uint32_t mth, uint32_t v) { method(mth, v); };
        card.tcl_dma = [this](uint32_t mth, uint32_t at) { dma(mth, at); };
        card.tcl_bind = [this] {
            if (!bound) bound = true, cls().bind();
        };
        cls().methods();
    }
    void range(uint32_t at, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) known[at / 4 + i] = true;
    }
    double f(uint32_t mth) const {
        float v;
        memcpy(&v, &m[mth / 4], 4);
        return v;
    }
    void fail(const char* s, uint32_t a = 0, uint32_t b = 0) { c->fail(s, a, b); }

    // DMA objects of textures and the render target; others of the class
    void dma(uint32_t mth, uint32_t at) {
        const uint32_t descriptor = c->chipset >= 0x20 ? 0x303du : 0x3000u;
        const bool vram_dma = (c->inst(at) & 0x00033fffu) == descriptor && c->inst(at + 4) + 1 == c->vram.size();
        if (!vram_dma) return fail("3D DMA object at %x for method %x", at, mth);
        if (mth == TC::kDmaTex0 || mth == TC::kDmaTex1) dma_tex = true;
        else if (mth == TC::kDmaColor) dma_color = true;
        else if (mth == TC::kDmaZeta) dma_zeta = true;
        else if (!cls().dma_other(mth)) fail("3D object method %x", mth);
    }

    void method(uint32_t mth, uint32_t v) {
        if (!bound) fail("3D method %x before the object", mth);
        if (mth >= 0x2000 || !known[mth / 4]) return fail("3D method %x", mth);
        if (!cls().method_ok(mth)) return;
        m[mth / 4] = v;
        if (mth == D::kBeginEnd) {
            if (v == TC::kBeginTriangles) {
                if (in_prim) fail("begin inside a primitive");
                in_prim = true, prim.clear();
            } else if (v == TC::kBeginStop) {
                if (!in_prim || prim.size() % 3) fail("end of %u vertices", static_cast<uint32_t>(prim.size()));
                in_prim = false;
            } else {
                fail("primitive %x", v);
            }
        } else if (mth == D::kVtxPos4f + 12) {
            vertex();
        } else if (!cls().action(mth, v) && in_prim && !cls().vertex_method(mth)) {
            fail("state method %x inside a primitive", mth);
        }
    }

    void vertex() {
        if (!in_prim) return fail("vertex outside a primitive");
        Vtx x;
        for (int i = 0; i < 4; ++i) x.pos[i] = f(D::kVtxPos4f + 4 * i);
        for (uint32_t u = 0; u < D::kUnits; ++u)
            for (int i = 0; i < 4; ++i) x.tex[u][i] = f(D::vtx_tex4f(u) + 4 * i);
        x.col = m[D::kVtxCol4i / 4], x.col2 = m[D::kVtxCol23i / 4], x.fog = f(D::kVtxFog1f);
        prim.push_back(x);
        if (prim.size() % 3 == 0) triangle(&prim[prim.size() - 3]);
    }

    // --- the render target ---
    struct Target {
        uint32_t type, cfmt, zfmt, cpp, zcpp, w, h, color, zeta, cpitch, zpitch;
        bool swz;
    };
    // RT_FORMAT: type, depth and colour format; log2 sizes of swizzled targets in bits 16 and 24, as surfaces 3D of
    // NV04 have them (an assumption, docs/RIVA.md)
    bool target(Target& t) {
        const uint32_t fmt = m[TC::kRtFormat / 4];
        t.type = fmt >> 8 & 15, t.cfmt = fmt & 15, t.zfmt = fmt >> 4 & 3, t.swz = t.type == 2;
        t.cpp = t.cfmt == TC::kRtR5G6B5 ? 2 : 4, t.zcpp = t.zfmt == 1 ? 2 : 4;
        t.color = m[TC::kColorOffset / 4], t.zeta = m[TC::kZetaOffset / 4], t.cpitch = m[TC::kRtPitch / 4] & 0xffff, t.zpitch = m[TC::kRtPitch / 4] >> 16;
        t.w = 1u << (fmt >> 16 & 0xff), t.h = 1u << (fmt >> 24 & 0xff);
        if ((t.type != 1 && t.type != 2) || (t.cfmt != TC::kRtR5G6B5 && t.cfmt != TC::kRtA8R8G8B8) || (t.zfmt != 1 && t.zfmt != D::kRtZ24S8 >> 4) ||
            (t.color & 63) || (t.zeta & 63) || (fmt & 0xc0) || (!t.swz && (fmt >> 16)))
            return fail("render target format %x at %x", fmt, t.color), false;
        if (!t.swz && ((t.cpitch & 63) || (t.zpitch & 63) || !t.cpitch)) return fail("render target pitch %x", m[TC::kRtPitch / 4]), false;
        if (!dma_color || !dma_zeta) return fail("render target without DMA objects"), false;
        if (!c->zcomp_fits(t.color, false, false)) return fail("colour buffer %x in a compressed region", t.color), false;
        return true;
    }
    uint32_t color_at(const Target& t, uint32_t x, uint32_t y) { return t.swz ? t.color + Card::swz(t.w, t.h, x, y) * t.cpp : t.color + y * t.cpitch + x * t.cpp; }
    uint32_t zeta_at(const Target& t, uint32_t x, uint32_t y) { return t.swz ? t.zeta + Card::swz(t.w, t.h, x, y) * t.zcpp : t.zeta + y * t.zpitch + x * t.zcpp; }
    // Pixels the scissor rectangle and window clip leave
    void bounds(const Target& t, int& x0, int& y0, int& x1, int& y1) {
        const uint32_t hz = m[TC::kRtHoriz / 4], vt = m[TC::kRtVert / 4];
        int cl, cr, ct, cb;
        cls().clip(m[TC::kClipHoriz / 4], cl, cr), cls().clip(m[TC::kClipVert / 4], ct, cb);
        x0 = std::max<int>(hz & 0xffff, cl), y0 = std::max<int>(vt & 0xffff, ct);
        x1 = std::min<int>((hz & 0xffff) + (hz >> 16), cr + 1) - 1, y1 = std::min<int>((vt & 0xffff) + (vt >> 16), cb + 1) - 1;
        if (t.swz) x1 = std::min<int>(x1, static_cast<int>(t.w) - 1), y1 = std::min<int>(y1, static_cast<int>(t.h) - 1);
    }

    // --- textures ---
    struct Tex {
        uint32_t off, fmt, cpp, levels, lw, lh, ws, wt, minf, magf, border;
        double min_lod, max_lod, bias;
        bool rect = false; // rows of pitch bytes, texel coordinates
        uint32_t pitch = 0, rw = 0, rh = 0;
        bool cube = false; // six faces of face bytes each, s, t, r a direction
        uint32_t face = 0;
        bool vol = false; // 3D: levels of 1 << lp slices, r wrapped by wr
        uint32_t lp = 0, wr = 0;
    };
    // A texel of a swizzled box (xemu swizzle.c generate_swizzle_masks): from bit 0 one bit of x, y, z in turn, each as
    // long as its dimension has bits left
    static uint32_t swz3(uint32_t w, uint32_t h, uint32_t d, uint32_t x, uint32_t y, uint32_t z) {
        uint32_t mx = 0, my = 0, mz = 0;
        for (uint32_t bit = 1, i = 1, j = 1, k = 1; i < w || j < h || k < d;) {
            if (i < w) mx |= bit, bit <<= 1, i <<= 1;
            if (j < h) my |= bit, bit <<= 1, j <<= 1;
            if (k < d) mz |= bit, bit <<= 1, k <<= 1;
        }
        auto deposit = [](uint32_t v, uint32_t mask) {
            uint32_t o = 0;
            for (uint32_t b = 1; mask; b <<= 1)
                if (mask & b) o |= v & 1 ? b : 0, v >>= 1, mask &= ~b;
            return o;
        };
        return deposit(x, mx) | deposit(y, my) | deposit(z, mz);
    }
    static bool tex_fmt_ok(uint32_t f) { return f == TC::kTfA8R8G8B8 || f == TC::kTfX8R8G8B8 || f == TC::kTfR5G6B5 || f == TC::kTfA4R4G4B4 || f == TC::kTfA1R5G5B5; }
    static uint32_t tex_cpp(uint32_t f) { return f == TC::kTfA8R8G8B8 || f == TC::kTfX8R8G8B8 ? 4 : 2; }
    Card::Rgba decode(const Tex& t, uint32_t v) {
        auto f = [v](int shift, uint32_t bits) { return Card::widen(v >> shift & ((1u << bits) - 1), bits); };
        switch (t.fmt) {
        case TC::kTfA8R8G8B8: return Card::argb(v);
        case TC::kTfX8R8G8B8: return Card::argb(v | 0xff000000u);
        case TC::kTfR5G6B5: return {{f(11, 5), f(5, 6), f(0, 5), 255}};
        case TC::kTfA4R4G4B4: return {{f(8, 4), f(4, 4), f(0, 4), f(12, 4)}};
        default: return {{f(10, 5), f(5, 5), f(0, 5), f(15, 1)}};
        }
    }
    // Levels one after the other, those above 16 bytes 64 byte aligned (nouveau_vieux nouveau_texture.c:536-538)
    uint32_t level_at(const Tex& t, uint32_t level) {
        uint32_t at = t.off;
        for (uint32_t l = 0;; ++l) {
            const uint32_t size = std::max(1u << t.lw >> l, 1u) * std::max(1u << t.lh >> l, 1u) * (t.vol ? std::max(1u << t.lp >> l, 1u) : 1u) * t.cpp;
            if (size > 16) at = (at + 63) & ~63u;
            if (l == level) return at;
            at += size;
        }
    }
    // A texel, or the border colour where the wrap mode leaves the image
    bool texel(const Tex& t, uint32_t level, int x, int y, Card::Rgba& o, int z = 0) {
        const int w = static_cast<int>(t.rect ? t.rw : std::max(1u << t.lw >> level, 1u)), h = static_cast<int>(t.rect ? t.rh : std::max(1u << t.lh >> level, 1u));
        auto wrap = [](int v, int n, uint32_t mode, bool& border) {
            switch (mode) {
            case TC::kWrapRepeat: return v & (n - 1);
            case TC::kWrapMirror: {
                const int k = v & (2 * n - 1);
                return k >= n ? 2 * n - 1 - k : k;
            }
            case TC::kWrapEdge: return std::clamp(v, 0, n - 1);
            default:
                if (v < 0 || v >= n) border = true;
                return std::clamp(v, 0, n - 1);
            }
        };
        bool border = false;
        const int d = t.vol ? static_cast<int>(std::max(1u << t.lp >> level, 1u)) : 1;
        const int tx = wrap(x, w, t.ws, border), ty = wrap(y, h, t.wt, border), tz = t.vol ? wrap(z, d, t.wr, border) : 0;
        if (border) return o = Card::argb(t.border), true;
        const uint32_t at = t.rect ? t.off + ty * t.pitch + tx * t.cpp
                            : t.vol ? level_at(t, level) + swz3(w, h, d, tx, ty, tz) * t.cpp : level_at(t, level) + Card::swz(w, h, tx, ty) * t.cpp;
        o = decode(t, c->load(at, t.cpp));
        return true;
    }
    // GL_CLAMP clamps the coordinate to [0, 1]: a linear filter reaches the border at the edges
    void filter(const Tex& t, uint32_t level, double s, double tt, bool linear, double* o, double r = 0) {
        const double w = t.rect ? t.rw : std::max(1u << t.lw >> level, 1u), h = t.rect ? t.rh : std::max(1u << t.lh >> level, 1u);
        if (t.rect) s /= w, tt /= h;
        if (t.ws == TC::kWrapClampGl) s = std::clamp(s, 0.0, 1.0);
        if (t.wt == TC::kWrapClampGl) tt = std::clamp(tt, 0.0, 1.0);
        if (t.vol) { // the two slices around r, each filtered as an image
            const double d = std::max(1u << t.lp >> level, 1u);
            if (t.wr == TC::kWrapClampGl) r = std::clamp(r, 0.0, 1.0);
            const double z = r * d;
            auto slice = [&](int iz, double* p) {
                Card::Rgba q;
                const int lw = static_cast<int>(w), lh = static_cast<int>(h);
                auto tap = [&](int ix, int iy) { return texel(t, level, ix, iy, q, iz), q; };
                const double x = s * w, y = tt * h;
                if (!linear) {
                    int ix = static_cast<int>(std::floor(x)), iy = static_cast<int>(std::floor(y));
                    if (t.ws == TC::kWrapClampGl) ix = std::min(ix, lw - 1);
                    if (t.wt == TC::kWrapClampGl) iy = std::min(iy, lh - 1);
                    const Card::Rgba c0 = tap(ix, iy);
                    for (int k = 0; k < 4; ++k) p[k] = c0.c[k];
                    return;
                }
                const int x0 = static_cast<int>(std::floor(x - 0.5)), y0 = static_cast<int>(std::floor(y - 0.5));
                const double fx = x - 0.5 - x0, fy = y - 0.5 - y0;
                for (int k = 0; k < 4; ++k) p[k] = 0;
                for (int i = 0; i < 4; ++i) {
                    const Card::Rgba c0 = tap(x0 + (i & 1), y0 + (i >> 1));
                    for (int k = 0; k < 4; ++k) p[k] += c0.c[k] * (i & 1 ? fx : 1 - fx) * (i >> 1 ? fy : 1 - fy);
                }
            };
            if (!linear) {
                int iz = static_cast<int>(std::floor(z));
                if (t.wr == TC::kWrapClampGl) iz = std::min(iz, static_cast<int>(d) - 1);
                return slice(iz, o);
            }
            const int z0 = static_cast<int>(std::floor(z - 0.5));
            const double fz = z - 0.5 - z0;
            double a[4], b[4];
            slice(z0, a), slice(z0 + 1, b);
            for (int k = 0; k < 4; ++k) o[k] = a[k] * (1 - fz) + b[k] * fz;
            return;
        }
        const double x = s * w, y = tt * h;
        Card::Rgba q;
        if (!linear) {
            int ix = static_cast<int>(std::floor(x)), iy = static_cast<int>(std::floor(y));
            if (t.ws == TC::kWrapClampGl) ix = std::min(ix, static_cast<int>(w) - 1);
            if (t.wt == TC::kWrapClampGl) iy = std::min(iy, static_cast<int>(h) - 1);
            texel(t, level, ix, iy, q);
            for (int k = 0; k < 4; ++k) o[k] = q.c[k];
            return;
        }
        const int x0 = static_cast<int>(std::floor(x - 0.5)), y0 = static_cast<int>(std::floor(y - 0.5));
        const double fx = x - 0.5 - x0, fy = y - 0.5 - y0;
        for (int k = 0; k < 4; ++k) o[k] = 0;
        for (int i = 0; i < 4; ++i) {
            texel(t, level, x0 + (i & 1), y0 + (i >> 1), q);
            for (int k = 0; k < 4; ++k) o[k] += q.c[k] * (i & 1 ? fx : 1 - fx) * (i >> 1 ? fy : 1 - fy);
        }
    }
    // The level of detail clamped, then magnification at 0 and below; *_MIPMAP_NEAREST rounds to the nearest level
    void sample(const Tex& t, double s, double tt, double rho, double* o, double r = 0) {
        const double lambda = std::clamp(std::log2(std::max(rho, 1e-12)) + t.bias, t.min_lod, t.max_lod);
        if (lambda <= 0) return filter(t, 0, s, tt, t.magf == TC::kFilterLinear, o, r);
        const bool lin = t.minf == 2 || t.minf == 4 || t.minf == 6;
        if (t.minf <= 2) return filter(t, 0, s, tt, lin, o, r);
        const uint32_t last = t.levels - 1;
        if (t.minf <= 4) return filter(t, std::min(static_cast<uint32_t>(std::max(std::ceil(lambda + 0.5) - 1, 0.0)), last), s, tt, lin, o, r);
        const uint32_t a = std::min(static_cast<uint32_t>(lambda), last);
        if (a == last) return filter(t, a, s, tt, lin, o, r);
        const double fr = lambda - std::floor(lambda);
        double p[4], q[4];
        filter(t, a, s, tt, lin, p, r), filter(t, a + 1, s, tt, lin, q, r);
        for (int k = 0; k < 4; ++k) o[k] = p[k] * (1 - fr) + q[k] * fr;
    }

    // --- register combiners, values in [-1, 1] in steps of 1/255 ---
    struct V {
        double c[4];
    };
    static double q8(double v) { return std::round(std::clamp(v, -1.0, 1.0) * 255.0) / 255.0; }
    static double mapping(double x, uint32_t map) {
        switch (map) {
        case 0: return std::max(0.0, x);
        case 1: return 1 - std::clamp(x, 0.0, 1.0);
        case 2: return 2 * std::max(0.0, x) - 1;
        case 3: return -2 * std::max(0.0, x) + 1;
        case 4: return std::max(0.0, x) - 0.5;
        case 5: return -std::max(0.0, x) + 0.5;
        case 6: return x;
        default: return -x;
        }
    }
    struct Regs {
        V r[16] = {};
        bool written[16] = {};
    };
    // One input: three components for the RGB portion (alpha replicated by the usage), one (alpha or blue) for alpha
    void input(const Regs& g, uint32_t byte, bool alpha, double* o, uint32_t stage) {
        const uint32_t src = byte & 15, map = byte >> 5 & 7;
        if (src == 6 || src == 7 || (src >= TC::kRcSpare0 && src != 0xe && !g.written[src]) || src == 0xf || src == 0xe)
            fail("combiner %u: input %x", stage, byte);
        const V& v = g.r[src];
        for (int k = 0; k < (alpha ? 1 : 3); ++k) o[k] = mapping(byte & TC::kRcAlpha ? v.c[3] : alpha ? v.c[2] : v.c[k], map);
    }
    // A general combiner stage; blue_alpha: the bit of the RGB output that writes the AB dot product to alpha as well
    void stage(Regs& g, uint32_t s, uint32_t in_rgb, uint32_t out_rgb, uint32_t in_a, uint32_t out_a, uint32_t blue_alpha) {
        double in[2][4][3];
        for (int i = 0; i < 4; ++i) input(g, in_rgb >> (24 - 8 * i) & 0xff, false, in[0][i], s), input(g, in_a >> (24 - 8 * i) & 0xff, true, in[1][i], s);
        V res[2][3] = {}; // ab, cd, sum of each portion
        for (int p = 0; p < 2; ++p) {
            const uint32_t out = p ? out_a : out_rgb & ~blue_alpha, n = p ? 1 : 3;
            if ((out & 0x40000u) || (p && (out & (TC::kRcAbDot | TC::kRcCdDot))) || (out >> 18)) fail("combiner %u output %x", s, out);
            for (uint32_t k = 0; k < n; ++k) {
                double ab = in[p][0][k] * in[p][1][k], cd = in[p][2][k] * in[p][3][k];
                if (out & TC::kRcAbDot) ab = in[p][0][0] * in[p][1][0] + in[p][0][1] * in[p][1][1] + in[p][0][2] * in[p][1][2];
                if (out & TC::kRcCdDot) cd = in[p][2][0] * in[p][3][0] + in[p][2][1] * in[p][3][1] + in[p][2][2] * in[p][3][2];
                double sum = out & TC::kRcMux ? (g.r[TC::kRcSpare0].c[3] >= 0.5 ? cd : ab) : ab + cd;
                const double bias = out & TC::kRcBias ? -0.5 : 0, scale[4] = {1, 2, 4, 0.5};
                const double sc = scale[out >> 16 & 3];
                res[p][0].c[k] = q8((ab + bias) * sc), res[p][1].c[k] = q8((cd + bias) * sc), res[p][2].c[k] = q8((sum + bias) * sc);
            }
        }
        V nr[16];
        memcpy(nr, g.r, sizeof(nr));
        bool wrote[16][4] = {};
        auto put = [&](uint32_t reg, const V& v, int k0, int k1, uint32_t out) {
            if (!reg) return;
            if (reg < 4 || reg == 6 || reg == 7 || reg > 13) return fail("combiner %u: output register %x", s, out);
            for (int k = k0; k < k1; ++k) {
                if (wrote[reg][k]) fail("combiner %u: two outputs to register %x", s, reg);
                wrote[reg][k] = true, nr[reg].c[k] = v.c[k - k0];
            }
            g.written[reg] = true;
        };
        for (int p = 0; p < 2; ++p) {
            const uint32_t out = p ? out_a : out_rgb;
            for (int o = 0; o < 3; ++o) {
                const uint32_t reg = out >> (o == 0 ? TC::kRcOutAbShift : o == 1 ? TC::kRcOutCdShift : TC::kRcOutSumShift) & 15;
                p ? put(reg, res[1][o], 3, 4, out) : put(reg, res[0][o], 0, 3, out);
                if (!p && o == 0 && (out & blue_alpha)) {
                    const V b = {{res[0][0].c[2]}};
                    put(reg, b, 3, 4, out);
                }
            }
        }
        memcpy(g.r, nr, sizeof(nr));
    }
    // x = A * B + (1 - A) * C + D with D = E * F possible, alpha G; unsigned inputs only
    void final(const Regs& g, double* out) {
        const uint64_t w = uint64_t{m[TC::kRcFinal1 / 4]} << 32 | m[TC::kRcFinal0 / 4];
        if (w & 0x7f) fail("final combiner flags %x", static_cast<uint32_t>(w & 0x7f));
        Regs h = g;
        const bool clamp = w >> 32 & TC::kRcFinalClampSum;
        for (int k = 0; k < 4; ++k) {
            const double sum = std::max(0.0, g.r[TC::kRcSpare0].c[k]) + std::max(0.0, g.r[TC::kRcSecondary].c[k]);
            h.r[TC::kRcSpare0PlusSecondary].c[k] = clamp ? std::min(sum, 1.0) : sum;
        }
        h.written[TC::kRcSpare0PlusSecondary] = g.written[TC::kRcSpare0];
        auto get = [&](int shift, bool alpha, double* o) {
            const uint32_t b = static_cast<uint32_t>(w >> shift & 0xff), src = b & 15;
            if ((b >> 5) > 1 || src == 6 || src == 7 || src == 0xf || (src >= 0xc && !h.written[src])) fail("final combiner input %x", b);
            for (int k = 0; k < (alpha ? 1 : 3); ++k) {
                const double v = std::clamp(b & TC::kRcAlpha ? h.r[src].c[3] : alpha ? h.r[src].c[2] : h.r[src].c[k], 0.0, 1.0);
                o[k] = b >> 5 ? 1 - v : v;
            }
        };
        double a[3], b[3], cc[3], dd[3], gg[1];
        get(24, false, a), get(16, false, b), get(8, false, cc), get(0, false, dd), get(40, true, gg);
        if (w >> 48 & 0xffff) fail("final combiner E and F %x", static_cast<uint32_t>(w >> 48));
        for (int k = 0; k < 3; ++k) out[k] = std::clamp(a[k] * b[k] + (1 - a[k]) * cc[k] + dd[k], 0.0, 1.0);
        out[3] = gg[0];
    }

    static bool compare(uint32_t gl, uint32_t a, uint32_t b) {
        switch (gl) {
        case 0x200: return false;
        case 0x201: return a < b;
        case 0x202: return a == b;
        case 0x203: return a <= b;
        case 0x204: return a > b;
        case 0x205: return a != b;
        case 0x206: return a >= b;
        default: return true;
        }
    }

    void triangle(const Vtx* v) {
        Target t;
        if (!target(t) || !cls().raster_ok(t)) return;
        if ((m[TC::kDepthTestEnable / 4] || m[TC::kStencilEnable / 4]) && !c->zcomp_fits(t.zeta, true, t.zcpp == 4))
            return fail("depth buffer %x in a region compressed for another format", t.zeta);
        // transform of the class, divide, translation; positions on a 1/16 grid
        double p[3][5], inv_w[3];
        for (int i = 0; i < 3; ++i) {
            double o[4];
            cls().transform(v[i].pos, o);
            if (!(o[3] > 0)) return fail("vertex with w %x", static_cast<uint32_t>(o[3]));
            inv_w[i] = 1 / o[3];
            for (int k = 0; k < 3; ++k) p[i][k] = o[k] * inv_w[i] + f(D::kViewportTranslate + 4 * k) + (k < 2 ? D::kWindowBias : 0.0);
            p[i][2] = cls().depth(p[i][2]);
            p[i][0] = std::round(p[i][0] * 16) / 16, p[i][1] = std::round(p[i][1] * 16) / 16;
            if (!(std::fabs(p[i][0]) <= 4096) || !(std::fabs(p[i][1]) <= 4096)) return fail("vertex outside the setup range");
        }
        auto edge = [](const double* a, const double* b, double x, double y) { return (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]); };
        const double area = edge(p[0], p[1], p[2][0], p[2][1]);
        if (area == 0) return;
        ++c->triangles;
        int x0, y0, x1, y1;
        bounds(t, x0, y0, x1, y1);
        x0 = std::max(x0, static_cast<int>(std::floor(std::min({p[0][0], p[1][0], p[2][0]})))), y0 = std::max(y0, static_cast<int>(std::floor(std::min({p[0][1], p[1][1], p[2][1]}))));
        x1 = std::min(x1, static_cast<int>(std::ceil(std::max({p[0][0], p[1][0], p[2][0]})))), y1 = std::min(y1, static_cast<int>(std::ceil(std::max({p[0][1], p[1][1], p[2][1]}))));
        x0 = std::max(x0, 0), y0 = std::max(y0, 0);
        Tex tex[kMaxUnits];
        bool used[kMaxUnits] = {};
        if (!cls().textures(tex, used) || !cls().combiners_ok()) return;
        auto weights = [&](double x, double y, double* w, bool persp) {
            double sum = 0;
            for (int i = 0; i < 3; ++i) w[i] = edge(p[(i + 1) % 3], p[(i + 2) % 3], x, y) / area * (persp ? inv_w[i] : 1), sum += w[i];
            if (persp)
                for (int i = 0; i < 3; ++i) w[i] /= sum;
        };
        auto strq = [&](double x, double y, uint32_t u, double* o) {
            double w[3];
            weights(x, y, w, true);
            for (int k = 0; k < 4; ++k) {
                o[k] = 0;
                for (int i = 0; i < 3; ++i) o[k] += w[i] * v[i].tex[u][k];
            }
        };
        auto stq = [&](double x, double y, uint32_t u, double& s, double& tt) {
            double o[4];
            strq(x, y, u, o);
            s = o[0] / o[3], tt = o[1] / o[3];
        };
        // A cube map direction (GL 2.1 table 3.21): the face of the largest component, coordinates on it of that face
        auto cube_face = [](const double* r) {
            const double ax = std::fabs(r[0]), ay = std::fabs(r[1]), az = std::fabs(r[2]);
            return ax >= ay && ax >= az ? (r[0] >= 0 ? 0 : 1) : ay >= az ? (r[1] >= 0 ? 2 : 3) : (r[2] >= 0 ? 4 : 5);
        };
        auto cube_st = [](const double* r, int face, double& s, double& tt) {
            static const int kSc[6] = {-3, 3, 1, 1, 1, -1}, kTc[6] = {-2, -2, 3, -3, -2, -2}; // +-axis + 1
            const double ma = std::fabs(r[face >> 1]);
            auto comp = [&](int k) { return (k < 0 ? -1.0 : 1.0) * r[std::abs(k) - 1]; };
            s = (comp(kSc[face]) / ma + 1) / 2, tt = (comp(kTc[face]) / ma + 1) / 2;
        };
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                const double cx = x + 0.5, cy = y + 0.5;
                double w[3];
                weights(cx, cy, w, false);
                bool in = true;
                for (int i = 0; i < 3 && in; ++i) {
                    const double *a = p[(i + 1) % 3], *b = p[(i + 2) % 3];
                    const double ex = (b[0] - a[0]) * (area > 0 ? 1 : -1), ey = (b[1] - a[1]) * (area > 0 ? 1 : -1);
                    in = w[i] > 0 || (w[i] == 0 && (ey < 0 || (ey == 0 && ex > 0)));
                }
                if (!in || !cls().stipple(x, y)) continue;
                double z = 0;
                for (int i = 0; i < 3; ++i) z += w[i] * p[i][2];
                Regs g;
                auto color = [&](int which, V& o) {
                    for (int k = 0; k < 4; ++k) {
                        double r = 0;
                        for (int i = 0; i < 3; ++i) r += w[i] * ((which ? v[i].col2 : v[i].col) >> (k == 3 ? 24 : 8 * k) & 255);
                        o.c[k] = (which && k == 3) ? 0 : std::round(r) / 255; // 8 bits from the interpolators
                    }
                };
                color(0, g.r[TC::kRcPrimary]), color(1, g.r[TC::kRcSecondary]);
                double fogc = 0;
                for (int i = 0; i < 3; ++i) fogc += w[i] * v[i].fog;
                if (m[TC::kFogEnable / 4]) { // linear: the factor k0 + k1 c - 1 (nouveau_vieux nv10_state_tnl.c:110-112)
                    if (m[TC::kFogMode / 4] != TC::kFogLinear || m[TC::kFogCoord / 4] != D::kFogCoordFog) fail("fog mode %x", m[TC::kFogMode / 4]);
                    const uint32_t fc = m[TC::kFogColor / 4];
                    g.r[TC::kRcFog] = {{(fc & 255) / 255.0, (fc >> 8 & 255) / 255.0, (fc >> 16 & 255) / 255.0,
                                        q8(std::clamp(f(D::kFogCoeff) + f(D::kFogCoeff + 4) * fogc - 1, 0.0, 1.0))}};
                }
                for (uint32_t u = 0; u < D::kUnits; ++u) {
                    if (!used[u]) continue;
                    const double qx = (x & ~1) + 0.5, qy = (y & ~1) + 0.5, tw = tex[u].rect ? 1.0 : 1u << tex[u].lw, th = tex[u].rect ? 1.0 : 1u << tex[u].lh;
                    double s, tt, s0, t0, sx, tx, sy, ty;
                    Tex tu = tex[u];
                    if (tu.cube) { // the face of the pixel, the derivatives on its plane
                        double r[4], r0[4], rx[4], ry[4];
                        strq(cx, cy, u, r), strq(qx, qy, u, r0), strq(qx + 1, qy, u, rx), strq(qx, qy + 1, u, ry);
                        const int face = cube_face(r);
                        cube_st(r, face, s, tt), cube_st(r0, face, s0, t0), cube_st(rx, face, sx, tx), cube_st(ry, face, sy, ty);
                        tu.off += static_cast<uint32_t>(face) * tu.face;
                    } else {
                        stq(cx, cy, u, s, tt), stq(qx, qy, u, s0, t0), stq(qx + 1, qy, u, sx, tx), stq(qx, qy + 1, u, sy, ty);
                    }
                    double rho = std::max(std::hypot((sx - s0) * tw, (tx - t0) * th), std::hypot((sy - s0) * tw, (ty - t0) * th)), r = 0;
                    if (tu.vol) { // r over q, its derivative in the scale factor (GL 2.1 equation 3.17)
                        double c[4], c0[4], c1[4], c2[4];
                        strq(cx, cy, u, c), strq(qx, qy, u, c0), strq(qx + 1, qy, u, c1), strq(qx, qy + 1, u, c2);
                        const double td = 1u << tu.lp, rx = (c1[2] / c1[3] - c0[2] / c0[3]) * td, ry = (c2[2] / c2[3] - c0[2] / c0[3]) * td;
                        r = c[2] / c[3];
                        rho = std::max(std::sqrt(std::pow((sx - s0) * tw, 2) + std::pow((tx - t0) * th, 2) + rx * rx),
                                       std::sqrt(std::pow((sy - s0) * tw, 2) + std::pow((ty - t0) * th, 2) + ry * ry));
                    }
                    double o[4];
                    sample(tu, s, tt, rho, o, r);
                    for (int k = 0; k < 4; ++k) g.r[TC::kRcTexture0 + u].c[k] = o[k] / 255;
                    if (c->dbg && c->dbg(x, y)) fprintf(stderr, "DBG unit %u s %.5f t %.5f rho %.4f -> %.0f %.0f %.0f %.0f\n", u, s, tt, rho, o[0], o[1], o[2], o[3]);
                }
                cls().combine(g);
                double out[4];
                final(g, out);
                Card::Rgba col;
                for (int k = 0; k < 4; ++k) col.c[k] = static_cast<uint32_t>(std::lround(std::clamp(out[k], 0.0, 1.0) * 255));
                if (c->dbg && c->dbg(x, y)) fprintf(stderr, "DBG %d,%d z %.3f c %u %u %u %u\n", x, y, z, col.c[0], col.c[1], col.c[2], col.c[3]);
                if (m[TC::kAlphaFuncEnable / 4] && !compare(m[TC::kAlphaFunc / 4], col.c[3], m[TC::kAlphaRef / 4] & 0xff)) continue;
                shade(t, static_cast<uint32_t>(x), static_cast<uint32_t>(y), z, col);
            }
    }

    // Stencil, depth, blending or the logic operation, the colour mask
    void shade(const Target& t, uint32_t x, uint32_t y, double z, Card::Rgba s) {
        const bool zt = m[TC::kDepthTestEnable / 4], st = m[TC::kStencilEnable / 4];
        if (zt || st) {
            const uint32_t za = zeta_at(t, x, y), zw = c->load(za, t.zcpp), bits = t.zcpp == 4 ? 24 : 16;
            uint32_t zv = t.zcpp == 4 ? zw >> 8 : zw, sv = t.zcpp == 4 ? zw & 0xff : 0;
            const uint32_t nz = static_cast<uint32_t>(std::llround(std::clamp(z, 0.0, static_cast<double>((1u << bits) - 1))));
            const bool zpass = !zt || compare(m[TC::kDepthFunc / 4], nz, zv);
            bool spass = true;
            if (st) {
                if (t.zcpp != 4) fail("stencil with a 16 bit depth buffer");
                const uint32_t ref = m[TC::kStencilRef / 4] & 0xff, mask = m[TC::kStencilFuncMask / 4] & 0xff, wm = m[TC::kStencilMask / 4] & 0xff;
                spass = compare(m[TC::kStencilFunc / 4], ref & mask, sv & mask);
                const uint32_t op = m[(!spass ? TC::kStencilOpFail : !zpass ? TC::kStencilOpZfail : TC::kStencilOpZpass) / 4];
                uint32_t ns = sv;
                switch (op) {
                case 0x1e00: break;
                case 0: ns = 0; break;
                case 0x1e01: ns = ref; break;
                case 0x1e02: ns = std::min(sv + 1, 255u); break;
                case 0x1e03: ns = sv ? sv - 1 : 0; break;
                case 0x150a: ns = ~sv & 0xff; break;
                case 0x8507: ns = (sv + 1) & 0xff; break;
                case 0x8508: ns = (sv - 1) & 0xff; break;
                default: fail("stencil operation %x", op);
                }
                sv = (sv & ~wm) | (ns & wm);
            }
            if (spass && zpass && zt && m[TC::kDepthWrite / 4]) zv = nz;
            c->store(za, t.zcpp == 4 ? zv << 8 | sv : zv, t.zcpp);
            if (!spass || !zpass) return;
        }
        const uint32_t ca = color_at(t, x, y), dv = c->load(ca, t.cpp);
        Card::Rgba d = t.cpp == 4 ? Card::argb(dv) : Card::Rgba{{Card::widen(dv >> 11, 5), Card::widen(dv >> 5 & 63, 6), Card::widen(dv & 31, 5), 255}};
        auto pack = [&](const Card::Rgba& v) {
            auto q = [](uint32_t c, uint32_t bits) { return (c * ((1u << bits) - 1) + 127) / 255; };
            return t.cpp == 4 ? v.c[3] << 24 | v.c[0] << 16 | v.c[1] << 8 | v.c[2] : q(v.c[0], 5) << 11 | q(v.c[1], 6) << 5 | q(v.c[2], 5);
        };
        uint32_t px;
        if (D::kLogicOpEnable && m[D::kLogicOpEnable / 4]) {
            const uint32_t op = m[D::kLogicOp / 4] - 0x1500, sp = pack(s);
            if (op > 15) fail("logic operation %x", m[D::kLogicOp / 4]);
            px = 0;
            for (uint32_t b = 0; b < 32; ++b) {
                const uint32_t i = (sp >> b & 1) << 1 | (dv >> b & 1); // GL: bit 0 for source and destination set, bit 3 for none
                px |= (op >> (3 - i) & 1u) << b;
            }
        } else {
            if (m[TC::kBlendEnable / 4]) {
                const Card::Rgba k = Card::argb(m[TC::kBlendColor / 4]);
                auto factor = [&](uint32_t fct, int ch) -> double {
                    const double sa = s.c[3] / 255.0, da = d.c[3] / 255.0;
                    switch (fct) {
                    case 0: return 0;
                    case 1: return 1;
                    case 0x300: return s.c[ch] / 255.0;
                    case 0x301: return 1 - s.c[ch] / 255.0;
                    case 0x302: return sa;
                    case 0x303: return 1 - sa;
                    case 0x304: return da;
                    case 0x305: return 1 - da;
                    case 0x306: return d.c[ch] / 255.0;
                    case 0x307: return 1 - d.c[ch] / 255.0;
                    case 0x308: return ch == 3 ? 1 : std::min(sa, 1 - da);
                    case 0x8001: return k.c[ch] / 255.0;
                    case 0x8002: return 1 - k.c[ch] / 255.0;
                    case 0x8003: return k.c[3] / 255.0;
                    case 0x8004: return 1 - k.c[3] / 255.0;
                    default: fail("blend factor %x", fct); return 0;
                    }
                };
                Card::Rgba o;
                for (int ch = 0; ch < 4; ++ch) {
                    const double a = s.c[ch] * factor(m[TC::kBlendSrc / 4], ch), b = d.c[ch] * factor(m[TC::kBlendDst / 4], ch);
                    double r = 0;
                    switch (m[TC::kBlendEquation / 4]) {
                    case 0x8006: r = a + b; break;
                    case 0x800a: r = a - b; break;
                    case 0x800b: r = b - a; break;
                    case 0x8007: r = std::min(s.c[ch], d.c[ch]); break;
                    case 0x8008: r = std::max(s.c[ch], d.c[ch]); break;
                    default: fail("blend equation %x", m[TC::kBlendEquation / 4]);
                    }
                    o.c[ch] = static_cast<uint32_t>(std::lround(std::clamp(r, 0.0, 255.0)));
                }
                s = o;
            }
            px = pack(s);
        }
        const uint32_t cm = m[TC::kColorMask / 4];
        uint32_t keep = 0;
        if (t.cpp == 4) keep = (cm & 1u << 16 ? 0 : 0xff0000u) | (cm & 1u << 8 ? 0 : 0xff00u) | (cm & 1u ? 0 : 0xffu) | (cm & 1u << 24 ? 0 : 0xff000000u);
        else keep = (cm & 1u << 16 ? 0 : 0xf800u) | (cm & 1u << 8 ? 0 : 0x07e0u) | (cm & 1u ? 0 : 0x001fu);
        c->store(ca, (px & ~keep) | (dv & keep), t.cpp);
    }
};

} // namespace emu
