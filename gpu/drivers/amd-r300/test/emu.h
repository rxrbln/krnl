// Model of the R300 to R500 drawing engines for host tests, from the register references (r3xx, r5xx): command
// processor with microcode, 2D fills and blits, vertices around the vertex shader (TCL bypass) and through it (vertex
// fetch, PVS, clipping, viewport transform), rasterizer, fragment programs of both encodings, texture units, depth,
// stencil, blending, tiled memory and host data path surfaces.
// Precision and level of detail are ideal; the order of bytes in tiles is the model's own, which no document has:
// the driver has to agree with itself among colour, depth, texture units and the CPU's surfaces.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/amd-r300/test/pvs_sim.h"
#include "drivers/common/test/model.h"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <numbers>
#include <string>
#include <vector>

namespace emu {

struct Vec4 {
    double v[4];
};

// Offset in a tiled surface of linear byte offset o: macro tiles of 2 KiB (128 bytes x 16 rows of micro tiles of 16
// bytes x 2 rows, or 256 bytes x 8 rows without), in rows of pitch bytes. The permutations are the model's own.
inline uint64_t tile_at(uint64_t o, uint32_t pitch, bool macro, bool micro) {
    if (!macro) return o;
    const uint32_t tw = micro ? 128 : 256, th = micro ? 16 : 8, tpr = pitch / tw;
    const uint64_t y = o / pitch, ty = y / th;
    const uint32_t xb = static_cast<uint32_t>(o % pitch), ix = xb % tw, iy = static_cast<uint32_t>(y % th);
    uint32_t tx = xb / tw;
    if (!(tpr & 1)) tx ^= static_cast<uint32_t>(ty & 1);
    uint32_t inner;
    if (micro) {
        const uint32_t mi = iy / 2 * 8 + ix / 16, within = (iy & 1) * 16 + ix % 16;
        inner = ((mi * 37 + 11) & 63) * 32 + (within ^ 0x18);
    } else {
        inner = ((iy * 3 + 1) & 7) * 256 + (ix ^ 0x18);
    }
    return (ty * tpr + tx) * 2048 + inner;
}

// --- fragment programs (US) on the four pixels of a quad ---

constexpr int kLanes = 4, kTargets = 4; // lane l at x + (l & 1), y + (l >> 1): 0 top left, 1 top right, 2 bottom left
constexpr double kOmod[8] = {1, 2, 4, 8, 0.5, 0.25, 0.125, 1};

struct UsQuad {
    Vec4 t[kLanes][128] = {};
    Vec4 out[kLanes] = {};               // render target A
    Vec4 mrt[kTargets - 1][kLanes] = {}; // render targets B to D
    double depth[kLanes] = {};           // the W output
    bool killed[kLanes] = {};
    uint32_t written = 0; // output components, bit 4 * target + k; bit 16 the W output
    bool round = true;    // results in the precision of the unit: fp24 on the R300/R400, fp32 on the R500
    bool sem_rule = true; // r5xx 8.5.2: TEX_SEM_ACQUIRE only with TEX_SEM_WAIT
    // r5xx 8.4.3.1: R500 sources take R, G, B from the RGB and A from the alpha addresses; off (for the self-test), each
    // unit reads its own table
    bool mixed_sources = true;
    // op 1: LD, 3: PROJ, 4: LODBIAS (bias in w), 5: LOD (lod in w), 6: DXDY (coord holds 3 * kLanes vectors: the
    // coordinates, d/dx, d/dy); bit 3: UNSCALED
    std::function<void(uint32_t unit, uint32_t op, const Vec4* coord, Vec4* out)> sample;
    std::function<void(const std::string&)> fail;
    void error(const char* f, uint32_t a = 0, uint32_t b = 0) {
        char s[160];
        snprintf(s, sizeof(s), f, a, b);
        fail(s);
    }
    Vec4& target(uint32_t n, int l) { return n ? mrt[n - 1][l] : out[l]; }
    void begin() { written = 0, std::fill(std::begin(killed), std::end(killed), false); }
};

inline double us_mod(double v, uint32_t m) { return m == 1 ? -v : m == 2 ? std::fabs(v) : m == 3 ? -std::fabs(v) : v; }
inline double us_presub(uint32_t op, double s0, double s1) { return op == 0 ? 1 - 2 * s0 : op == 1 ? s1 - s0 : op == 2 ? s1 + s0 : 1 - s0; }
// S16E7 of the R300/R400 (r3xx US_ALU_CONST_R): 16 bits of mantissa rounded to nearest, exponent 1 to 127 with bias 63.
// Beyond the largest value it saturates (UNVERIFIED, the documents give no overflow), below the smallest it is zero.
inline double fp24(double v) {
    if (v == 0 || !std::isfinite(v)) return v;
    int e;
    const double m = std::frexp(v, &e), r = std::ldexp(std::nearbyint(std::ldexp(m, 17)), e - 17), max = std::ldexp(2 - 0x1p-16, 64);
    return std::fabs(r) < 0x1p-62 ? 0.0 * v : std::fabs(r) > max ? std::copysign(max, v) : r;
}
// Scalar operations of the alpha unit but DP, MDH and MDV (r3xx and r5xx US_ALU_ALPHA_INST)
inline double us_alpha_op(UsQuad& q, uint32_t op, double a, double b, double c, bool r500) {
    switch (op) {
    case 0: return a * b + c;
    case 2: return std::min(a, b);
    case 3: return std::max(a, b);
    case 5: return c > 0.5 ? a : b;
    case 6: return c >= 0 ? a : b;
    case 7: return a - std::floor(a);
    case 8: return std::exp2(a);
    case 9: return std::log2(a);
    case 10: return 1 / a;
    case 11: return 1 / std::sqrt(a); // r5xx 8.4.4: an absolute value is the input modifier's
    case 12: if (r500) return std::sin(a * 2 * std::numbers::pi); break;
    case 13: if (r500) return std::cos(a * 2 * std::numbers::pi); break;
    default: break;
    }
    return q.error("alpha operation %u", op), 0.0;
}
// Vector operations of the RGB unit but MDH and MDV: dot is DP3's, DP4's or D2A's result, sop the alpha unit's
inline bool us_rgb_op(uint32_t op, const double* A, const double* B, const double* C, double dot, double sop, double* o) {
    for (int c = 0; c < 3; ++c) {
        switch (op) {
        case 0: o[c] = A[c] * B[c] + C[c]; break;
        case 1: case 2: case 3: o[c] = dot; break;
        case 4: o[c] = std::min(A[c], B[c]); break;
        case 5: o[c] = std::max(A[c], B[c]); break;
        case 7: o[c] = C[c] > 0.5 ? A[c] : B[c]; break;
        case 8: o[c] = C[c] >= 0 ? A[c] : B[c]; break;
        case 9: o[c] = A[c] - std::floor(A[c]); break;
        case 10: o[c] = sop; break;
        default: return false;
        }
    }
    return true;
}
// Inputs A, B, C (bits 0 to 2) each operation reads
constexpr uint8_t kRgbArgs[16] = {7, 3, 3, 7, 3, 3, 0, 7, 7, 1, 0, 7, 7, 0, 0, 0};
constexpr uint8_t kAlphaArgs[16] = {7, 0, 3, 3, 0, 7, 7, 1, 1, 1, 1, 1, 1, 1, 7, 7};
// Render targets the program has to write completely (US_OUT_FMT not UNUSED) and the others not at all; W as US_W_FMT
inline void us_outputs(UsQuad& q, uint32_t targets, bool w) {
    for (uint32_t n = 0; n < kTargets; ++n) {
        const uint32_t m = q.written >> (4 * n) & 15;
        if (targets >> n & 1 ? m != 15 : m != 0) return q.error("the program writes components %x of render target %u", m, n);
    }
    if (w != ((q.written >> 16 & 1) != 0)) q.error(w ? "the program writes no depth, US_W_FMT wants it" : "the program writes depth, US_W_FMT takes none");
}

// R300 and R400 (r3xx US_TEX_INST, US_ALU_RGB_ADDR, US_ALU_ALPHA_ADDR, US_ALU_RGB_INST, US_ALU_ALPHA_INST)
struct R300Prog {
    const uint32_t *tex = nullptr, *raddr = nullptr, *aaddr = nullptr, *rinst = nullptr, *ainst = nullptr;
    uint32_t ntex = 0, nalu = 0;
    const uint32_t* consts = nullptr; // four S16E7 words each
    uint32_t nconst = 0;
    // indirection levels in order (US_CONFIG, US_CODE_ADDR_0-3), indices into the arrays; none: all of them in one
    // level without the check of RGBA_OUT and W_OUT
    struct Level {
        uint32_t tex, ntex, alu, nalu;
        bool rgba_out, w_out;
    };
    std::vector<Level> levels = {};
    uint32_t temps = 32;             // US_PIXSIZE + 1
    uint32_t targets = 1;            // render targets of US_OUT_FMT, bit n
    bool w = false;                  // US_W_FMT takes the program's depth
    const uint8_t* loaded = nullptr; // components written of each constant, bit k; none: all of nconst
};
inline double float24(uint32_t w) {
    const uint32_t e = w >> 16 & 127, m = w & 0xffff;
    if (!e) return 0;
    const double v = std::ldexp(1.0 + m / 65536.0, static_cast<int>(e) - 63);
    return w >> 23 & 1 ? -v : v;
}

inline void us_r300(const R300Prog& p, UsQuad& q) {
    q.begin();
    std::vector<R300Prog::Level> levels = p.levels;
    const bool flags = !levels.empty();
    if (!flags) levels.push_back({0, p.ntex, 0, p.nalu, false, false});
    auto rnd = [&q](double v) { return q.round ? fp24(v) : v; };
    uint32_t prev_written[2] = {~0u, ~0u}; // temporaries the previous instruction wrote
    bool prev_nop = true;
    for (const R300Prog::Level& lv : levels) {
        uint32_t fetched = 0; // temporaries the TEX instructions of this level wrote
        for (uint32_t i = lv.tex; i < lv.tex + lv.ntex; ++i) {
            const uint32_t w = p.tex[i], src = w & 31, dst = w >> 6 & 31, op = w >> 15 & 7;
            if (op > 4 || (w & 0xfffc0020u)) return q.error("TEX instruction %x", w);
            if (!op) continue;
            if (src >= p.temps) return q.error("TEX reads t%u beyond US_PIXSIZE, %u temporaries", src, p.temps);
            if (fetched >> src & 1) return q.error("TEX reads t%u, a texture result of its own indirection level", src);
            Vec4 c[kLanes], r[kLanes];
            for (int l = 0; l < kLanes; ++l) c[l] = q.t[l][src];
            if (op == 2) { // TEXKILL: any component below zero
                for (int l = 0; l < kLanes; ++l)
                    for (const double v : c[l].v) q.killed[l] |= v < 0;
                continue;
            }
            if (dst >= p.temps) return q.error("TEX writes t%u beyond US_PIXSIZE, %u temporaries", dst, p.temps);
            q.sample(w >> 11 & 15, op, c, r);
            for (int l = 0; l < kLanes; ++l)
                for (int k = 0; k < 4; ++k) q.t[l][dst].v[k] = rnd(r[l].v[k]);
            fetched |= 1u << dst;
        }
        bool rgba = false, wout = false;
        for (uint32_t i = lv.alu; i < lv.alu + lv.nalu; ++i) {
            const uint32_t ra = p.raddr[i], aa = p.aaddr[i], ri = p.rinst[i], ai = p.ainst[i];
            const uint32_t rop = ri >> 23 & 15, aop = ai >> 23 & 15, rpre = ri >> 21 & 3, apre = ai >> 21 & 3;
            if (ra >> 31) return q.error("RGB address %x", ra);
            for (int n = 0; n < 3; ++n)
                for (const uint32_t a : {ra >> (6 * n) & 63, aa >> (6 * n) & 63})
                    if ((a & 32) && (a & 31) >= p.nconst) return q.error("constant %u", a & 31);
            if (rop == 6 || rop > 10) return q.error("RGB operation %u", rop);
            if (aop == 4 || aop > 11) return q.error("alpha operation %u", aop);
            if (aop == 1 && (rop < 1 || rop > 3)) return q.error("alpha DP without a dot product in the RGB unit");
            if (rop == 10 && aop < 8) return q.error("RGB SOP of alpha operation %u", aop);
            if ((ri >> 27 & 7) == 7 || (ai >> 27 & 7) == 7) return q.error("output modifier 7, reserved, at %u", i);
            // the slots of the RGB and of the alpha addresses the inputs read; DP4 reads the alpha unit's A and B too
            const uint32_t rargs = kRgbArgs[rop], aargs = kAlphaArgs[aop] | (rop == 2 ? 3u : 0u);
            uint32_t rreads = 0, areads = 0;
            bool srcp[2] = {}; // the presubtract of the RGB and of the alpha sources is read
            for (int k = 0; k < 3; ++k) {
                const uint32_t rs = ri >> (7 * k) & 31, as = ai >> (7 * k) & 31;
                if (as > 18) return q.error("alpha argument %u", as);
                if (rargs >> k & 1) {
                    if (rs < 12) rreads |= 1u << (rs / 4);
                    else if (rs < 15) areads |= 1u << (rs - 12);
                    else if (rs < 19) srcp[0] = true;
                    else if (rs == 19) srcp[1] = true;
                    else if (rs >= 23) rreads |= 1u << ((rs - 23) % 3), areads |= rs >= 29 ? 1u << ((rs - 23) % 3) : 0u;
                }
                if (aargs >> k & 1) {
                    if (as < 9) rreads |= 1u << (as / 3);
                    else if (as < 12) areads |= 1u << (as - 9);
                    else if (as < 15) srcp[0] = true;
                    else if (as == 15) srcp[1] = true;
                }
            }
            if (srcp[0]) rreads |= rpre == 1 || rpre == 2 ? 3u : 1u;
            if (srcp[1]) areads |= apre == 1 || apre == 2 ? 3u : 1u;
            for (int t = 0; t < 2; ++t)
                for (int n = 0; n < 3; ++n) {
                    if (!((t ? areads : rreads) >> n & 1)) continue;
                    const uint32_t a = (t ? aa : ra) >> (6 * n) & 63, need = t ? 8 : 7;
                    if ((a & 32) && p.loaded && (p.loaded[a & 31] & need) != need) return q.error("constant %u read, it was not loaded", a & 31);
                    if (!(a & 32) && a >= p.temps) return q.error("t%u read beyond US_PIXSIZE, %u temporaries", a, p.temps);
                }
            for (int t = 0; t < 2 && !prev_nop; ++t) {
                const uint32_t ad = t ? aa : ra, op = t ? apre : rpre;
                for (int n = 0; srcp[t] && n < (op == 1 || op == 2 ? 2 : 1); ++n) {
                    const uint32_t a = ad >> (6 * n) & 63;
                    if (!(a & 32) && (a == prev_written[0] || a == prev_written[1])) return q.error("presubtract of t%u right after it was written, without NOP", a);
                }
            }
            Vec4 rgb[kLanes];
            double alpha[kLanes];
            for (int l = 0; l < kLanes; ++l) {
                auto reg = [&](uint32_t a) -> Vec4 {
                    if (!(a & 32)) return q.t[l][a & 31];
                    Vec4 v;
                    for (int k = 0; k < 4; ++k) v.v[k] = float24(p.consts[(a & 31) * 4 + k]);
                    return v;
                };
                Vec4 rs[3], as[3];
                for (int n = 0; n < 3; ++n) rs[n] = reg(ra >> (6 * n) & 63), as[n] = reg(aa >> (6 * n) & 63);
                double rsp[3];
                for (int k = 0; k < 3; ++k) rsp[k] = us_presub(rpre, rs[0].v[k], rs[1].v[k]);
                const double asp = us_presub(apre, as[0].v[3], as[1].v[3]);
                auto rgb_arg = [&](int k, double* o) {
                    static constexpr int kRot[3][3] = {{1, 2, 0}, {2, 0, 1}, {3, 2, 1}}; // gbr, brg, abg
                    const uint32_t s = ri >> (7 * k) & 31, m = ri >> (7 * k + 5) & 3;
                    for (int c = 0; c < 3; ++c) {
                        double v;
                        if (s < 12) v = s % 4 ? rs[s / 4].v[s % 4 - 1] : rs[s / 4].v[c];
                        else if (s < 15) v = as[s - 12].v[3];
                        else if (s == 15) v = rsp[c];
                        else if (s < 19) v = rsp[s - 16];
                        else if (s < 23) v = s == 19 ? asp : s == 20 ? 0 : s == 21 ? 1 : 0.5;
                        else {
                            const int n = static_cast<int>(s - 23) % 3, z = kRot[(s - 23) / 3][c];
                            v = z == 3 ? as[n].v[3] : rs[n].v[z];
                        }
                        o[c] = us_mod(v, m);
                    }
                };
                auto alpha_arg = [&](int k) {
                    const uint32_t s = ai >> (7 * k) & 31, m = ai >> (7 * k + 5) & 3;
                    const double v = s < 9 ? rs[s / 3].v[s % 3] : s < 12 ? as[s - 9].v[3] : s < 15 ? rsp[s - 12] : s == 15 ? asp : s == 16 ? 0 : s == 17 ? 1 : 0.5;
                    return us_mod(v, m);
                };
                double A[3], B[3], C[3];
                rgb_arg(0, A), rgb_arg(1, B), rgb_arg(2, C);
                const double a0 = alpha_arg(0), a1 = alpha_arg(1), a2 = alpha_arg(2);
                const double dot3 = A[0] * B[0] + A[1] * B[1] + A[2] * B[2];
                const double dot = rop == 2 ? dot3 + a0 * a1 : rop == 3 ? A[0] * B[0] + A[1] * B[1] + C[2] : dot3;
                const double sop = aop == 1 ? dot : us_alpha_op(q, aop, a0, a1, a2, false); // SOP takes it before OMOD (UNVERIFIED)
                double a = sop * kOmod[ai >> 27 & 7];
                if (ai >> 30 & 1) a = sat(a);
                alpha[l] = rnd(a);
                double v[3];
                us_rgb_op(rop, A, B, C, dot, sop, v);
                for (int c = 0; c < 3; ++c) {
                    v[c] *= kOmod[ri >> 27 & 7];
                    rgb[l].v[c] = rnd(ri >> 30 & 1 ? sat(v[c]) : v[c]);
                }
            }
            const uint32_t rd = ra >> 18 & 31, rmask = ra >> 23 & 7, omask = ra >> 26 & 7, rt = ra >> 29 & 3, ad = aa >> 18 & 31, at = aa >> 25 & 3;
            const bool awrite = aa >> 23 & 1, aout = aa >> 24 & 1, wo = aa >> 27 & 1;
            if (rmask && rd >= p.temps) return q.error("t%u written beyond US_PIXSIZE, %u temporaries", rd, p.temps);
            if (awrite && ad >= p.temps) return q.error("t%u written beyond US_PIXSIZE, %u temporaries", ad, p.temps);
            for (int l = 0; l < kLanes; ++l) {
                for (int c = 0; c < 3; ++c) {
                    if (rmask >> c & 1) q.t[l][rd].v[c] = rgb[l].v[c];
                    if (omask >> c & 1) q.target(rt, l).v[c] = rgb[l].v[c];
                }
                if (awrite) q.t[l][ad].v[3] = alpha[l];
                if (aout) q.target(at, l).v[3] = alpha[l];
                if (wo) q.depth[l] = alpha[l];
            }
            q.written |= omask << (4 * rt) | (aout ? 8u << (4 * at) : 0u) | (wo ? 1u << 16 : 0u);
            rgba |= omask || aout, wout |= wo;
            prev_written[0] = rmask ? rd : ~0u, prev_written[1] = awrite ? ad : ~0u, prev_nop = ri >> 31;
        }
        if (flags && (lv.rgba_out != rgba || lv.w_out != wout))
            return q.error("RGBA_OUT %u and W_OUT %u of US_CODE_ADDR are not what the level writes", lv.rgba_out, lv.w_out);
    }
    us_outputs(q, p.targets, p.w);
}

// R500: six words an instruction (r5xx US_CMN_INST, US_ALU_RGB_ADDR, US_ALU_ALPHA_ADDR, US_ALU_RGB_INST,
// US_ALU_ALPHA_INST, US_ALU_RGBA_INST; US_TEX_INST, US_TEX_ADDR, US_TEX_ADDR_DXDY)
struct R500Prog {
    const uint32_t* inst = nullptr;
    uint32_t start = 0, end = 0;
    const float* consts = nullptr;
    uint32_t nconst = 0;
    uint32_t temps = 128;            // US_PIXSIZE + 1
    uint32_t targets = 1;            // render targets of US_OUT_FMT, bit n
    bool w = false;                  // US_W_FMT takes the program's depth
    const uint8_t* loaded = nullptr; // components written of each constant, bit k; none: all of nconst
};
// An inline constant (r5xx 8.4.1): unsigned, exponent 6:3 with bias 7, mantissa 2:0, denormals, 0 stands for 2^-10.
// The bit order is Mesa's (radeon_inline_literals.c:29-31, UNVERIFIED); Mesa has no denormals there.
inline double us_inline(uint32_t v) {
    const uint32_t e = v >> 3 & 15, m = v & 7;
    return e ? std::ldexp(1 + m / 8.0, static_cast<int>(e) - 7) : m ? std::ldexp(m / 8.0, -6) : 0x1p-10;
}

inline void us_r500(const R500Prog& p, UsQuad& q) {
    q.begin();
    bool pending[128] = {}, acquired = false; // texture results behind the semaphore
    uint32_t prev_written[2] = {~0u, ~0u};
    bool prev_nop = true;
    auto rnd = [&q](double v) { return q.round ? static_cast<double>(static_cast<float>(v)) : v; };
    for (uint32_t pc = p.start;; ++pc) {
        if (pc > p.end || pc >= 512) return q.error("the program runs past its end %u", p.end);
        const uint32_t* w = &p.inst[size_t{pc} * 6];
        const uint32_t type = w[0] & 3;
        if ((w[0] & 4) && acquired) std::fill(std::begin(pending), std::end(pending), false), acquired = false;
        if (type == 2) return q.error("flow control at %u", pc);
        if ((w[0] >> 3 & 7) || (w[0] >> 25 & 7)) return q.error("predication at %u", pc);
        if (type == 3) {
            const uint32_t op = w[1] >> 22 & 7, src = w[2] & 127, dst = w[2] >> 16 & 127;
            const uint32_t mask = (w[0] >> 11 & 7) | (w[0] >> 14 & 1) << 3;
            if (op == 7 || (w[2] & (1u << 7 | 1u << 23)) || (op == 6 && (w[3] & (1u << 7 | 1u << 23)))) return q.error("TEX instruction %x %x", w[1], w[2]);
            if (q.sem_rule && (w[1] >> 25 & 1) && !(w[0] & 4)) return q.error("TEX_SEM_ACQUIRE without TEX_SEM_WAIT at %u", pc);
            if (op) {
                const uint32_t from[3] = {src, w[3] & 127, w[3] >> 16 & 127}, swz[3] = {w[2] >> 8, w[3] >> 8, w[3] >> 24};
                for (uint32_t i = 0; i < (op == 6 ? 3u : 1u); ++i) {
                    if (from[i] >= p.temps) return q.error("TEX reads t%u beyond US_PIXSIZE, %u temporaries", from[i], p.temps);
                    if (pending[from[i]]) return q.error("TEX reads t%u, a texture result, without waiting for it", from[i]);
                }
                if (op == 2) { // KIL: the write masks select the components, the swizzles are ignored
                    for (int l = 0; l < kLanes; ++l)
                        for (int k = 0; k < 4; ++k) q.killed[l] |= (mask >> k & 1) && q.t[l][src].v[k] < 0;
                } else {
                    if (mask && dst >= p.temps) return q.error("TEX writes t%u beyond US_PIXSIZE, %u temporaries", dst, p.temps);
                    std::vector<Vec4> c(size_t{kLanes} * (op == 6 ? 3 : 1));
                    Vec4 r[kLanes];
                    for (size_t i = 0; i < c.size(); ++i)
                        for (int k = 0; k < 4; ++k) c[i].v[k] = q.t[i % kLanes][from[i / kLanes]].v[swz[i / kLanes] >> (2 * k) & 3];
                    q.sample(w[1] >> 16 & 15, op | (w[1] >> 27 & 1) << 3, c.data(), r);
                    for (int l = 0; l < kLanes; ++l)
                        for (int k = 0; k < 4; ++k)
                            if (mask >> k & 1) q.t[l][dst].v[k] = rnd(r[l].v[w[2] >> (24 + 2 * k) & 3]);
                    if (mask) pending[dst] = true;
                }
            }
            acquired |= (w[1] >> 25 & 1) != 0, prev_written[0] = prev_written[1] = ~0u, prev_nop = true;
        } else {
            // sources of the two address words: 8 bits, a constant bit, a relative bit
            uint32_t addr[2][3];
            bool cst[2][3];
            for (int t = 0; t < 2; ++t)
                for (int n = 0; n < 3; ++n) {
                    const uint32_t f = w[1 + t] >> (10 * n);
                    addr[t][n] = f & 0xff, cst[t][n] = f >> 8 & 1;
                    if (f >> 9 & 1) return q.error("relative address at %u", pc);
                    if (cst[t][n] && addr[t][n] >= p.nconst) return q.error("constant %u", addr[t][n]);
                }
            const uint32_t rop = w[5] & 15, aop = w[4] & 15, ro = w[3] >> 26 & 7, ao = w[4] >> 26 & 7;
            const bool rmd = rop == 11 || rop == 12, amd = aop == 14 || aop == 15;
            if (rop == 6 || rop > 12) return q.error("RGB operation %u", rop);
            if (aop == 4) return q.error("alpha operation %u", aop);
            if (aop == 1 && (rop < 1 || rop > 3)) return q.error("alpha DP without a dot product in the RGB unit");
            if (rop == 10 && (aop < 8 || aop > 13)) return q.error("RGB SOP of alpha operation %u", aop);
            if (rop == 2 && amd) return q.error("DP4 with an alpha MDH or MDV at %u", pc);
            if ((ro == 7 && rop != 4 && rop != 5 && rop != 7 && rop != 8) || (ao == 7 && aop != 2 && aop != 3 && aop != 5 && aop != 6))
                return q.error("output modifier disabled for operations %u, %u", rop, aop);
            const uint32_t sel[2][3] = {{w[3] & 3, w[3] >> 13 & 3, w[5] >> 12 & 3}, {w[4] >> 12 & 3, w[4] >> 19 & 3, w[5] >> 25 & 3}};
            const uint32_t swz[2][3] = {{w[3] >> 2 & 0x1ff, w[3] >> 15 & 0x1ff, w[5] >> 14 & 0x1ff}, {w[4] >> 14 & 7, w[4] >> 21 & 7, w[5] >> 27 & 7}};
            const uint32_t mod[2][3] = {{w[3] >> 11 & 3, w[3] >> 24 & 3, w[5] >> 23 & 3}, {w[4] >> 17 & 3, w[4] >> 24 & 3, w[5] >> 30 & 3}};
            // the slots of each address table the inputs read (see mixed_sources); DP4 reads the alpha unit's A and B;
            // MDH and MDV read src0 for A and C
            const uint32_t args[2] = {kRgbArgs[rop], kAlphaArgs[aop] | (rop == 2 ? 3u : 0u)};
            bool reads[2][3] = {}, upre[2] = {};
            for (int u = 0; u < 2; ++u)
                for (int k = 0; k < 3; ++k) {
                    if (!(args[u] >> k & 1)) continue;
                    if ((u ? amd : rmd) && k != 1) {
                        reads[u][0] = true;
                        continue;
                    }
                    for (int c = 0; c < (u ? 1 : 3); ++c) {
                        const uint32_t z = swz[u][k] >> (3 * c) & 7, t = q.mixed_sources ? z == 3 : static_cast<uint32_t>(u);
                        if (z > 3) continue;
                        if (sel[u][k] < 3) reads[t][sel[u][k]] = true;
                        else upre[t] = true;
                    }
                }
            for (int t = 0; t < 2; ++t)
                if (upre[t]) reads[t][0] = true, reads[t][1] |= (w[1 + t] >> 30) == 1 || (w[1 + t] >> 30) == 2;
            auto temp = [&](int t, int n) { return !cst[t][n] && !(addr[t][n] & 128); };
            for (int t = 0; t < 2; ++t)
                for (int n = 0; n < 3; ++n) {
                    if (!reads[t][n]) continue;
                    const uint32_t need = t ? 8 : 7;
                    if (cst[t][n] && p.loaded && (p.loaded[addr[t][n]] & need) != need) return q.error("constant %u read, it was not loaded", addr[t][n]);
                    if (!temp(t, n)) continue;
                    if (addr[t][n] >= p.temps) return q.error("t%u read beyond US_PIXSIZE, %u temporaries", addr[t][n], p.temps);
                    if (pending[addr[t][n]]) return q.error("t%u, a texture result, read without waiting for it", addr[t][n]);
                    const bool pre = upre[t] && (n == 0 || (n == 1 && ((w[1 + t] >> 30) == 1 || (w[1 + t] >> 30) == 2)));
                    if (pre && !prev_nop && (addr[t][n] == prev_written[0] || addr[t][n] == prev_written[1]))
                        return q.error("presubtract of t%u right after it was written, without NOP", addr[t][n]);
                }
            for (int t = 0; t < 2 && !prev_nop; ++t)
                if ((t ? amd : rmd) && temp(t, 0) && (addr[t][0] == prev_written[0] || addr[t][0] == prev_written[1]))
                    return q.error("MDH or MDV of t%u right after it was written, without NOP", addr[t][0]);
            // src0 to src2 and srcp of every pixel as each unit sees them
            Vec4 src[kLanes][2][4];
            for (int l = 0; l < kLanes; ++l) {
                auto val = [&](int t, int n) {
                    Vec4 v;
                    if (cst[t][n])
                        for (int k = 0; k < 4; ++k) v.v[k] = p.consts[addr[t][n] * 4 + k];
                    else if (addr[t][n] & 128)
                        for (double& c : v.v) c = us_inline(addr[t][n]);
                    else
                        v = q.t[l][addr[t][n]];
                    return v;
                };
                for (int u = 0; u < 2; ++u) {
                    for (int n = 0; n < 3; ++n) {
                        const Vec4 c = val(q.mixed_sources ? 0 : u, n), a = val(q.mixed_sources ? 1 : u, n);
                        src[l][u][n] = {{c.v[0], c.v[1], c.v[2], a.v[3]}};
                    }
                    for (int k = 0; k < 4; ++k) src[l][u][3].v[k] = us_presub(w[q.mixed_sources ? (k < 3 ? 1 : 2) : 1 + u] >> 30, src[l][u][0].v[k], src[l][u][1].v[k]);
                }
            }
            Vec4 rgb[kLanes];
            double alpha[kLanes];
            for (int l = 0; l < kLanes; ++l) {
                auto comp = [&](const Vec4& v, uint32_t z) {
                    if (z == 7) q.error("swizzle 7");
                    return z < 4 ? v.v[z] : z == 4 ? 0.0 : z == 5 ? 0.5 : 1.0;
                };
                auto rgb_arg = [&](int k, double* o) {
                    for (int c = 0; c < 3; ++c) o[c] = us_mod(comp(src[l][0][sel[0][k]], swz[0][k] >> (3 * c) & 7), mod[0][k]);
                };
                auto alpha_arg = [&](int k) { return us_mod(comp(src[l][1][sel[1][k]], swz[1][k]), mod[1][k]); };
                double A[3], B[3], C[3];
                rgb_arg(0, A), rgb_arg(1, B), rgb_arg(2, C);
                double a0 = alpha_arg(0), a1 = alpha_arg(1), a2 = alpha_arg(2);
                if (rmd) // A of the top left pixel, C of the top right (MDH) or bottom left (MDV)
                    for (int c = 0; c < 3; ++c) A[c] = us_mod(src[0][0][0].v[c], mod[0][0]), C[c] = us_mod(src[rop == 11 ? 1 : 2][0][0].v[c], mod[0][2]);
                if (amd) a0 = us_mod(src[0][1][0].v[3], mod[1][0]), a2 = us_mod(src[aop == 14 ? 1 : 2][1][0].v[3], mod[1][2]);
                const double dot3 = A[0] * B[0] + A[1] * B[1] + A[2] * B[2];
                const double dot = rop == 2 ? dot3 + a0 * a1 : rop == 3 ? A[0] * B[0] + A[1] * B[1] + C[2] : dot3;
                const double sop = aop == 1 ? dot : amd ? a0 * a1 + a2 : us_alpha_op(q, aop, a0, a1, a2, true);
                double a = ao == 7 ? sop : sop * kOmod[ao];
                if (ao != 7 && (w[0] >> 20 & 1)) a = sat(a);
                alpha[l] = rnd(a);
                double v[3];
                if (rmd)
                    for (int c = 0; c < 3; ++c) v[c] = A[c] * B[c] + C[c];
                else
                    us_rgb_op(rop, A, B, C, dot, sop, v);
                for (int c = 0; c < 3; ++c) {
                    if (ro != 7) v[c] *= kOmod[ro];
                    rgb[l].v[c] = rnd(ro != 7 && (w[0] >> 19 & 1) ? sat(v[c]) : v[c]);
                }
            }
            const uint32_t rd = w[5] >> 4 & 127, ad = w[4] >> 4 & 127, rmask = w[0] >> 11 & 7, omask = w[0] >> 15 & 7, rt = w[3] >> 29 & 3, at = w[4] >> 29 & 3;
            const bool awrite = w[0] >> 14 & 1, aout = w[0] >> 18 & 1, wo = w[4] >> 31;
            if ((w[5] | w[4]) & 1u << 11) return q.error("relative destination at %u", pc);
            if ((omask || aout || wo) && type != 1) return q.error("output of instruction %u of type %u", pc, type);
            if (rmask && rd >= p.temps) return q.error("t%u written beyond US_PIXSIZE, %u temporaries", rd, p.temps);
            if (awrite && ad >= p.temps) return q.error("t%u written beyond US_PIXSIZE, %u temporaries", ad, p.temps);
            for (int l = 0; l < kLanes; ++l) {
                for (int c = 0; c < 3; ++c) {
                    if (rmask >> c & 1) q.t[l][rd].v[c] = rgb[l].v[c];
                    if (omask >> c & 1) q.target(rt, l).v[c] = rgb[l].v[c];
                }
                if (awrite) q.t[l][ad].v[3] = alpha[l];
                if (aout) q.target(at, l).v[3] = alpha[l];
                if (wo) q.depth[l] = alpha[l];
            }
            if (rmask) pending[rd] = false;
            if (awrite) pending[ad] = false;
            q.written |= omask << (4 * rt) | (aout ? 8u << (4 * at) : 0u) | (wo ? 1u << 16 : 0u);
            prev_written[0] = rmask ? rd : ~0u, prev_written[1] = awrite ? ad : ~0u, prev_nop = w[0] >> 9 & 1;
        }
        if (w[0] & 1u << 8) {
            if (pc != p.end) return q.error("last instruction %u before the end %u", pc, p.end);
            if (type != 1) return q.error("the last instruction %u is of type %u, not OUTPUT", pc, type);
            if (acquired) return q.error("the program ends holding the texture semaphore");
            break;
        }
    }
    us_outputs(q, p.targets, p.w);
}

// --- the card ---

struct Card {
    enum Chip { kR300, kRv350, kRs480, kR420, kRv515, kR520 } chip = kRv350;
    bool r500() const { return chip >= kRv515; }
    bool r400_up() const { return chip >= kRs480; }
    std::vector<uint8_t> vram;
    uint32_t base = 0; // address of video memory for the engines
    std::function<void(const std::string&)> error;

    std::vector<uint32_t> reg = std::vector<uint32_t>(0x10000 / 4);
    uint32_t pll[64] = {};
    std::vector<uint64_t> me_ram; // CP microcode
    uint32_t me_addr = 0, me_hi = 0, rptr = 0;
    bool cp_started = false;
    std::vector<uint32_t> us_inst = std::vector<uint32_t>(512 * 6); // R500 fragment program memory
    std::vector<float> us_const = std::vector<float>(256 * 4);
    std::vector<uint8_t> const_loaded = std::vector<uint8_t>(256); // components written of each US constant, bit k
    uint32_t us_index = 0, us_word = 0;
    std::vector<uint32_t> host; // HOST_DATA of a blit that waits for it
    size_t host_need = 0;
    struct Surface {
        bool mapped = false;
        uint32_t lower = 0, upper = 0, pitch = 0;
        bool micro = false;
    } surf[8];
    // what the caches hold and memory has not, what was drawn since the last flush, what the CPU may read old
    bool color_dirty = false, depth_dirty = false, dirty_2d = false, hdp_stale = false;
    uint64_t drawn_lo = ~uint64_t{0}, drawn_hi = 0;
    struct Cached {
        uint64_t at = 0, size = 0, hash = 0;
    } cached[16];
    uint32_t busy = 0;
    uint64_t triangles = 0, pixels = 0, fills = 0, blits = 0, packets = 0, kicks = 0, quads = 0;
    uint64_t zmask_clears = 0, hiz_clears = 0, resolves = 0, pruned = 0;
    // HyperZ. Zmask RAM: a state per tile, 0 cleared, 1 compressed (depth in zside, memory spoilt), 2 in memory, 3 never
    // cleared. Every tile written compressed is compressed when the Z cache is flushed. HiZ RAM: a floor per 4x4 block.
    std::vector<uint8_t> zstate;
    std::vector<std::vector<uint32_t>> zside;
    struct Pending {
        uint32_t slot;
        int x, y;
    };
    std::vector<Pending> zpending;
    uint64_t zowner = ~uint64_t{0}, howner = ~uint64_t{0}; // depth buffers the RAMs were first used with after a clear
    uint32_t zext_w = 0, zext_h = 0; // pixels of zowner the ZB reached since the clear: its extent, not the padding of the zmask
    uint32_t zgeom_pitch = 0, zgeom_tile = 0;
    std::vector<int16_t> hram;
    bool hstale = false;           // the HiZ owner's depth changed without HiZ
    std::vector<uint64_t> hwritten; // depth buffers changed without HiZ since its clear, while it has no owner
    // ZB_ZPASS_DATA of each raster pipe: samples that passed the ZB, whether or not it tests (UNVERIFIED, Mesa
    // r300_emit.c:721-761 counts without depth test)
    uint32_t zpass[4] = {};
    uint64_t zpass_writes = 0;
    UsQuad quad;

    uint32_t R(uint32_t off) const { return reg[off / 4]; }
    void fail(const char* f, uint32_t a = 0, uint32_t b = 0) {
        char t[200];
        snprintf(t, sizeof(t), f, a, b);
        error(t);
    }
    void failf(const char* f, ...) {
        char t[320];
        va_list ap;
        va_start(ap, f);
        vsnprintf(t, sizeof(t), f, ap);
        va_end(ap);
        error(t);
    }
    bool clean() const {
        bool mapped = false;
        for (const Surface& s : surf) mapped |= s.mapped;
        return !color_dirty && !depth_dirty && !dirty_2d && !hdp_stale && !mapped;
    }

    // --- registers ---
    uint32_t read(uint32_t off) {
        switch (off) {
        case 0x0e40: return busy ? --busy, 64u | 1u << 31 : 64u; // RBBM_STATUS: free FIFO entries, GUI_ACTIVE
        case 0x0710: return rptr;
        case 0x000c: return pll[R(0x0008) & 63];
        case 0x342c: case 0x4e4c: case 0x4f18: return 0; // caches not busy
        case 0x402c: return r400_up() ? 1u << 12 : 0u;   // GB_PIPE_SELECT: two pipes
        default: return R(off & 0xfffc);
        }
    }
    void write(uint32_t off, uint32_t v) {
        if (off >= 0x10000 || (off & 3)) return fail("register %x", off);
        switch (off) {
        case 0x07d4: me_addr = v; return;
        case 0x07dc: me_hi = v; return;
        case 0x07e0:
            if (me_ram.size() <= me_addr) me_ram.resize(me_addr + 1);
            me_ram[me_addr++] = uint64_t{me_hi} << 32 | v;
            return;
        case 0x071c: if (R(0x0704) & 1u << 31) rptr = v; return;
        case 0x0714: reg[off / 4] = v, run(); return;
        case 0x0740: reg[off / 4] = v, cp_started = (v >> 28) == 4; return;
        default: poke(off, v, false);
        }
    }

    // Registers of the 3D engine of each generation the model knows, outside of their units
    bool known_3d(uint32_t off) const {
        auto in = [off](uint32_t a, uint32_t b) { return off >= a && off <= b; };
        static constexpr uint16_t kAll[] = {0x2080, 0x2084, 0x2090, 0x2094, 0x20b0, 0x20b4, 0x2140, 0x2180, 0x2184, 0x21dc, 0x221c, 0x2284, 0x2288,
                                            0x4008, 0x4010, 0x4014, 0x4018, 0x401c, 0x4020, 0x4274, 0x4278, 0x4288, 0x428c, 0x4290, 0x42a0, 0x42b4,
                                            0x42b8, 0x42c0, 0x42c4, 0x43a4, 0x43a8, 0x43d0, 0x43e0, 0x43e4, 0x43e8, 0x4300, 0x4304, 0x4100, 0x4104,
                                            0x4600, 0x4604, 0x46b4, 0x4bc0, 0x4bd4, 0x4bd8, 0x4e00, 0x4e04, 0x4e08, 0x4e0c, 0x4e10, 0x4e18, 0x4e28,
                                            0x4e38, 0x4e4c, 0x4e50, 0x4e80, 0x4e84, 0x4e88, 0x4f00, 0x4f04, 0x4f08, 0x4f10, 0x4f14, 0x4f18, 0x4f1c, 0x4f20, 0x4f24,
                                            0x4f28, 0x4f30, 0x4f34, 0x4f44, 0x4f54, 0x4028,
                                            // points, lines, polygon offset (GA, SU)
                                            0x4200, 0x4204, 0x4208, 0x420c, 0x421c, 0x4230, 0x4234, 0x4238, 0x4260, 0x4264, 0x4268,
                                            0x42a4, 0x42a8, 0x42ac, 0x42b0};
        for (const uint16_t a : kAll)
            if (off == a) return true;
        if (in(0x2150, 0x216c) || in(0x21e0, 0x21fc) || in(0x2220, 0x222c) || in(0x4400, 0x45fc) || in(0x46a4, 0x46b0)) return true;
        // TCL (r5xx 7.4): viewport and its aliases, arrays, index clamps, PVS memory port, flow control and code control
        if (in(0x2098, 0x20ac) || in(0x1d98, 0x1dac) || in(0x20c0, 0x2120) || off == 0x2134 || off == 0x2138 || in(0x2200, 0x2208) ||
            in(0x2230, 0x226c) || in(0x2290, 0x22dc))
            return true;
        if (r500() && (off == 0x2088 || in(0x2500, 0x257c))) return true;
        if (in(0x4e2c, 0x4e34) || in(0x4e3c, 0x4e44)) return true; // RB3D_COLOROFFSET1-3, COLORPITCH1-3 (r5xx 10.3.2.2)
        if (off == 0x42c8 || off == 0x4f58 || off == 0x4f5c) return true; // SU_REG_DEST (Mesa r300_reg.h:1198), ZB_ZPASS_DATA/ADDR
        if (r500())
            return off == 0x208c || off == 0x2218 || off == 0x4258 || off == 0x4250 || off == 0x4254 || off == 0x4624 || off == 0x4630 || off == 0x4634 || off == 0x4638 ||
                   off == 0x4ef8 || off == 0x4efc || off == 0x4fd4 || in(0x4074, 0x40b0) || in(0x4320, 0x435c) || in(0x4640, 0x467c);
        return off == 0x4608 || in(0x4310, 0x434c) || in(0x4610, 0x469c) || in(0x46c0, 0x4abc) || in(0x4c00, 0x4dfc);
    }
    void poke(uint32_t off, uint32_t v, bool cp) {
        if (off >= 0x10000 || (off & 3)) return fail("register %x", off);
        const bool r3d = (off >= 0x2000 && off < 0x3000) || (off >= 0x4000 && off < 0x5000) || (off >= 0x1d98 && off <= 0x1dac);
        if (r3d && !known_3d(off)) return fail("3D register %x", off);
        const bool cache = off == 0x4e4c || off == 0x4f18; // flushes the driver may also write after the CP went idle
        if (r3d && !cp && cp_started && !(cache && rptr == R(0x0714))) return fail("3D register %x written without the CP", off);
        const bool target = off == 0x4e28 || off == 0x4e38 || off == 0x4f10 || off == 0x4f20 || off == 0x4f24 || off == 0x4f1c || off == 0x4028 ||
                            off == 0x4f34 || off == 0x4f54;
        if (target && v != R(off) && (color_dirty || depth_dirty)) fail("target register %x changed with dirty caches", off);
        // r5xx 7.5.2 and 7.4.13: slots, controllers and the guard band change only after a PVS flush
        if (pvs_busy && v != R(off) && (off == 0x2080 ? ((v ^ R(off)) & 0xff) != 0 : off >= 0x2220 && off <= 0x222c))
            fail("register %x changed after a TCL draw without VAP_PVS_STATE_FLUSH_REG", off);
        reg[off / 4] = v;
        if (off >= 0x1d98 && off <= 0x1dac) reg[(off + 0x300) / 4] = v; // VAP_VPORT_* aliases
        if (off >= 0x2098 && off <= 0x20ac) reg[(off - 0x300) / 4] = v;
        if (off >= 0x0b04 && off < 0x0b04 + 8 * 16 && (off - 0x0b04) % 16 == 8) return surface_info((off - 0x0b04) / 16, v);
        if (off >= 0x0b04 && off < 0x0b04 + 8 * 16 && surf[(off - 0x0b04) / 16].mapped) return fail("bounds of mapped surface %u changed", (off - 0x0b04) / 16);
        switch (off) {
        case 0x0130: if (v & 1u << 27) hdp_stale = false; break;
        case 0x000c: if (R(0x0008) & 0x80) pll[R(0x0008) & 63] = v; break;
        case 0x143c: blit_2d(); break;
        case 0x17c0: case 0x17e0: host_data(v, off == 0x17e0); break;
        case 0x342c: if ((v & 15) == 15) dirty_2d = false; break;
        case 0x4e4c: if ((v & 0xa) == 0xa) color_dirty = false; break;
        case 0x4f18: if ((v & 3) == 3) zflush(), depth_dirty = false; break;
        case 0x4100: for (Cached& c : cached) c = {}; break;
        case 0x2200: pvs_set_index(v); break;
        case 0x2204: case 0x2208: pvs_data(v, off == 0x2208); break;
        case 0x2284: pvs_busy = false; break;
        case 0x4f58: case 0x4f5c: zpass_reg(off, v); break;
        case 0x4250: us_index = v & 0x1ff, us_word = 0; break;
        case 0x4254: us_data(v); break;
        default: break;
        }
        if (!r500() && off >= 0x4c00 && off < 0x4e00) const_loaded[(off - 0x4c00) / 16] |= uint8_t(1u << (off / 4 & 3));
        if (!color_dirty && !depth_dirty) drawn_lo = ~uint64_t{0}, drawn_hi = 0;
    }
    void us_data(uint32_t v) {
        const bool cst = R(0x4250) & 1u << 16;
        if (us_index >= (cst ? 256u : 512u)) return fail("GA_US_VECTOR_DATA beyond the memory, index %u", us_index);
        if (cst) memcpy(&us_const[us_index * 4 + us_word], &v, 4), const_loaded[us_index] |= uint8_t(1u << us_word);
        else us_inst[us_index * 6 + us_word] = v;
        if (++us_word == (cst ? 4u : 6u)) us_word = 0, ++us_index;
    }

    // --- command processor ---
    void run() {
        ++kicks;
        const uint32_t cntl = R(0x0704), bufsz = cntl & 63, dwords = 1u << (std::clamp(bufsz, 2u, 22u) + 1);
        if (R(0x0714) == rptr) return;
        if (me_ram.empty()) return fail("CP without microcode");
        if (!cp_started) return fail("CP without bus master mode, CSQ_CNTL %x", R(0x0740));
        if (!(cntl & 1u << 27)) return fail("CP writes its read pointer to memory, RB_CNTL %x", cntl);
        const int64_t ring = int64_t{R(0x0700)} - base;
        if (ring < 0 || ring + dwords * 4 > static_cast<int64_t>(vram.size())) return fail("ring at %x", R(0x0700));
        auto at = [&](uint32_t i) {
            uint32_t v;
            memcpy(&v, &vram[static_cast<size_t>(ring) + (i & (dwords - 1)) * 4], 4);
            return v;
        };
        while (rptr != R(0x0714)) {
            const uint32_t h = at(rptr), n = (h >> 16 & 0x3fff) + 1, left = (R(0x0714) - rptr) & (dwords - 1);
            ++packets;
            if (h >> 30 == 2) {
                rptr = (rptr + 1) & (dwords - 1);
                continue;
            }
            if (n + 1 > left) return fail("packet %x of %u dwords cut off", h, n + 1);
            std::vector<uint32_t> w(n);
            for (uint32_t i = 0; i < n; ++i) w[i] = at(rptr + 1 + i);
            if (h >> 30 == 0) {
                if (indx_wait.on) indx_wait.on = false, fail("3D_DRAW_INDX_2 waits for INDX_BUFFER, got packet %x", h);
                for (uint32_t i = 0; i < n; ++i) poke((h & 0x1fff) * 4 + (h & 0x8000 ? 0 : i * 4), w[i], true);
            } else if (h >> 30 != 3 || !packet3(h >> 8 & 255, w.data(), n)) {
                return fail("packet %x", h);
            }
            rptr = (rptr + n + 1) & (dwords - 1);
        }
    }

    // A type 3 packet of n dwords after its header; false: not modelled
    bool packet3(uint32_t op, const uint32_t* w, uint32_t n) {
        if (indx_wait.on && op != 0x33) indx_wait.on = false, fail("3D_DRAW_INDX_2 waits for INDX_BUFFER, got packet %x", op);
        switch (op) {
        case 0x10: return true;
        case 0x35: draw(w, n); return true;
        case 0x34: case 0x36:
            if (R(0x2140) & 1u << 8) fail("3D_DRAW_VBUF_2 and 3D_DRAW_INDX_2 with PVS_BYPASS not modelled, packet %x", op);
            else tcl_draw(op, w, n);
            return true;
        case 0x2f: load_vbpntr(w, n); return true;
        case 0x33: indx_buffer(w, n); return true;
        case 0x32: case 0x37:
            if (n != 3) return false;
            op == 0x32 ? clear_zmask(w[0], w[1], w[2]) : clear_hiz(w[0], w[1], w[2]);
            return true;
        default: return false;
        }
    }

    // --- memory ---
    size_t place(uint64_t at, uint32_t n) {
        if (at < base || at - base + n > vram.size()) return fail("access outside of the memory, %x", static_cast<uint32_t>(at)), 0;
        return static_cast<size_t>(at - base);
    }
    uint32_t load(uint64_t at, uint32_t n) {
        uint32_t v = 0;
        memcpy(&v, &vram[place(at, n)], n);
        return v;
    }
    void store(uint64_t at, uint32_t v, uint32_t n) {
        memcpy(&vram[place(at, n)], &v, n), hdp_stale = true, ++pixels;
        drawn_lo = std::min(drawn_lo, at), drawn_hi = std::max(drawn_hi, at + n);
    }
    uint64_t hash(uint64_t at, uint64_t n) {
        uint64_t h = 1469598103934665603ull;
        const size_t o = place(at, static_cast<uint32_t>(n));
        for (uint64_t i = 0; i < n; ++i) h = (h ^ vram[o + i]) * 1099511628211ull;
        return h | 1;
    }

    // HDP surface n: memory in tiles in its bounds is a linear picture for the CPU while its INFO has tiles. The model
    // rearranges the bytes in place, which is right while the engines keep off the bounds.
    void surface_info(uint32_t n, uint32_t v) {
        Surface& s = surf[n];
        if (s.mapped) remap(s, false), s.mapped = false;
        if (!(v & 3u << 16)) return;
        s.lower = R(0x0b04 + n * 16), s.upper = R(0x0b08 + n * 16), s.pitch = (v & 0xffff) * 8, s.micro = v & 2u << 16;
        const uint32_t tw = s.micro ? 128 : 256, rows = s.micro ? 16 : 8;
        const uint64_t size = uint64_t{s.upper} + 1 - s.lower;
        if (!(v & 1u << 16)) return fail("surface %u with micro tiles only", n);
        if (s.upper < s.lower || (s.lower & 2047) || !s.pitch || s.pitch % tw || size % (uint64_t{s.pitch} * rows) || s.upper >= vram.size())
            return fail("surface %u from %x", n, s.lower), fail("to %x, pitch %u", s.upper, s.pitch);
        for (uint32_t i = 0; i < 8; ++i)
            if (i != n && surf[i].mapped && surf[i].lower <= s.upper && s.lower <= surf[i].upper) return fail("surfaces %u and %u overlap", n, i);
        // the CPU reaches memory only: depth whose tiles are in the zmask is not there
        const uint64_t z = zowner - base;
        if (zowner != ~uint64_t{0} && z >= s.lower && z <= s.upper && zgeom_pitch && zmask_tiles(zext_w, zext_h))
            fail("surface %u over depth with tiles in the zmask", n);
        remap(s, true), s.mapped = true;
    }
    void remap(const Surface& s, bool to_linear) {
        const uint64_t size = uint64_t{s.upper} + 1 - s.lower;
        std::vector<uint8_t> old(vram.begin() + s.lower, vram.begin() + s.lower + static_cast<ptrdiff_t>(size));
        for (uint64_t o = 0; o < size; ++o) {
            const uint64_t t = tile_at(o, s.pitch, true, s.micro);
            if (to_linear) vram[s.lower + o] = old[t];
            else vram[s.lower + t] = old[o];
        }
    }
    bool mapped(uint64_t lo, uint64_t hi) const { // any surface over these video memory offsets
        for (const Surface& s : surf)
            if (s.mapped && s.lower < hi && lo <= s.upper) return true;
        return false;
    }

    // --- occlusion counts (r3xx ZB_ZPASS_ADDR: each pipe writes its count, selected one at a time) ---
    // SU_REG_DEST: pipe 1 of the R300/R350/RV350/RV380 is bit 3 (Mesa r300_emit.c:782-806, UNVERIFIED)
    uint32_t pipe_mask() {
        const uint32_t v = R(0x42c8), n = pipes();
        uint32_t m = 0;
        for (uint32_t p = 0; p < n; ++p) m |= (v >> (p == 1 && !r400_up() ? 3 : p) & 1u) << p;
        return v ? m : (1u << n) - 1u;
    }
    static uint32_t pipe_of(int x, int y, uint32_t n) { return static_cast<uint32_t>((x >> 4) + (y >> 4)) % n; }
    void zpass_reg(uint32_t off, uint32_t v) {
        const uint32_t m = pipe_mask();
        if (off == 0x4f58) {
            for (uint32_t p = 0; p < 4; ++p)
                if (m >> p & 1) zpass[p] = v;
            return;
        }
        if (__builtin_popcount(m) != 1) return fail("ZB_ZPASS_ADDR to pipes %x, which write the same address", m);
        if (v & 3) return fail("ZB_ZPASS_ADDR %x", v);
        store(v, zpass[__builtin_ctz(m)], 4), ++zpass_writes;
    }

    // --- HyperZ ---
    uint32_t pipes() {
        static constexpr uint8_t kPipes[8] = {1, 0, 0, 2, 0, 0, 3, 4}; // GB_TILE_CONFIG.PIPE_COUNT
        const uint32_t n = kPipes[R(0x4018) >> 1 & 7];
        return n ? n : (fail("GB_TILE_CONFIG %x", R(0x4018)), 1u);
    }
    uint32_t zmask_ram() const { return chip == kRv350 || chip == kRs480 ? 5120 : 4096; } // dwords of a pipe (Mesa r300_chipset.c)
    uint32_t hiz_ram() const { return chip == kRv350 || chip == kRs480 ? 0 : 10240; }
    uint64_t zaddr(int x, int y) {
        const uint32_t zp = R(0x4f24), zn = (R(0x4f10) & 15) == 2 ? 4 : 2, pitch = (zp & 0x3ffc) * zn;
        return R(0x4f20) + tile_at(uint64_t(y) * pitch + uint64_t(x) * zn, pitch, zp >> 16 & 1, (zp >> 17 & 3) != 0);
    }
    // The zmask slot of the tile of (x, y): dwords of all pipes cover blocks of 16 tiles a pipe in rows of ZB_ZMASK_PITCH
    // (the order within a block is the model's, Mesa r300_texture_desc.c:329-337 gives the blocks)
    uint32_t zslot(int x, int y, uint32_t pitch, uint32_t tile) {
        static constexpr uint8_t kX[4] = {4, 8, 12, 8}, kY[4] = {4, 4, 4, 8};
        const uint32_t p = pipes(), bw = kX[p - 1] * tile, bh = kY[p - 1] * tile;
        if (!pitch || pitch % bw) return fail("ZB_ZMASK_PITCH %u for blocks of %u", pitch, bw), 0;
        const uint32_t dword = uint32_t(y) / bh * (pitch / bw) + uint32_t(x) / bw;
        if (dword >= zmask_ram()) return fail("zmask dword %u beyond the RAM", dword), 0;
        return dword * 16 * p + (uint32_t(y) % bh / tile) * (bw / tile) + uint32_t(x) % bw / tile;
    }
    void zraw(uint64_t at, uint32_t v) { memcpy(&vram[place(at, 4)], &v, 4), hdp_stale = true; }
    template <typename F> void tile_pixels(int x0, int y0, uint32_t tile, F&& f) {
        for (uint32_t j = 0; j < tile; ++j)
            for (uint32_t i = 0; i < tile; ++i) f(j * tile + i, zaddr(x0 + int(i), y0 + int(j)));
    }
    void clear_zmask(uint32_t start, uint32_t count, uint32_t value) {
        ++zmask_clears;
        const uint32_t p = pipes();
        if (value || !count || start + count > zmask_ram()) return fail("3D_CLEAR_ZMASK %u of %u dwords", start, count);
        if (depth_dirty) return fail("3D_CLEAR_ZMASK with a dirty Z cache");
        zstate.resize(size_t{zmask_ram()} * 16 * 4, 3), zside.resize(zstate.size());
        std::fill(zstate.begin() + start * 16 * p, zstate.begin() + (start + count) * 16 * p, 0);
        zowner = ~uint64_t{0}, zext_w = zext_h = 0;
    }
    void clear_hiz(uint32_t start, uint32_t count, uint32_t value) {
        ++hiz_clears;
        const uint32_t p = pipes();
        if (!hiz_ram() || !count || count > 0x3fff || start + count > hiz_ram()) return fail("3D_CLEAR_HIZ %u of %u dwords", start, count);
        if ((value & 255) * 0x01010101u != value) return fail("3D_CLEAR_HIZ value %x", value);
        hram.resize(size_t{hiz_ram()} * 4 * 4, -1);
        for (uint32_t u = start * p; u < (start + count) * p; ++u)
            for (uint32_t k = 0; k < 4; ++k) hram[u * 4 + k] = int16_t(value & 255);
        howner = ~uint64_t{0}, hstale = false, hwritten.clear();
    }
    // Before the ZB takes (x, y): with fast fill the tile comes to memory from the clear value or its compressed form
    void ztouch(int x, int y) {
        const uint32_t bw = R(0x4f1c);
        if (!(bw & 4)) {
            if (R(0x4f20) == zowner && zgeom_pitch && zstate[zslot(x, y, zgeom_pitch, zgeom_tile)] < 2) fail("compressed depth read without its zmask");
            return;
        }
        if (zstate.empty()) return fail("fast fill without a zmask clear");
        const uint32_t tile = R(0x4028) & 1 ? 8 : 4;
        if (zowner == ~uint64_t{0}) zowner = R(0x4f20), zgeom_pitch = R(0x4f34), zgeom_tile = tile;
        if (zowner != R(0x4f20) || zgeom_pitch != R(0x4f34) || zgeom_tile != tile) return fail("zmask of another depth buffer at %x", R(0x4f20));
        const uint32_t slot = zslot(x, y, zgeom_pitch, tile);
        const int x0 = x / int(tile) * int(tile), y0 = y / int(tile) * int(tile);
        zext_w = std::max(zext_w, uint32_t(x) + 1), zext_h = std::max(zext_h, uint32_t(y) + 1);
        uint8_t& st = zstate[slot];
        if (st == 3) return fail("depth tile at %u, %u of no zmask clear", uint32_t(x0), uint32_t(y0));
        if (st == 1 && !(bw & 8)) return fail("compressed depth tile read without RD_COMP");
        if (st < 2) tile_pixels(x0, y0, tile, [&](uint32_t i, uint64_t at) { zraw(at, st ? zside[slot][i] : R(0x4f28)); });
        if (st != 4 && (bw & 16)) zpending.push_back({slot, x0, y0}), st = 4, depth_dirty = true;
        else if (st < 2) st = 2;
    }
    // Whether a tile of the zmask's buffer in w x h is cleared or compressed, not in memory
    bool zmask_tiles(uint32_t w, uint32_t h) {
        for (uint32_t y = 0; y < h; y += zgeom_tile)
            for (uint32_t x = 0; x < w; x += zgeom_tile) {
                const uint8_t z = zstate[zslot(int(x), int(y), zgeom_pitch, zgeom_tile)];
                if (z < 2 || z == 4) return true;
            }
        return false;
    }
    // A Z cache flush: tiles written with WR_COMP become compressed, their memory is no longer their depth
    void zflush() {
        for (const Pending& t : zpending) {
            const uint32_t tile = zgeom_tile;
            zside[t.slot].resize(tile * tile);
            tile_pixels(t.x, t.y, tile, [&](uint32_t i, uint64_t at) { memcpy(&zside[t.slot][i], &vram[place(at, 4)], 4), zraw(at, 0x5a5a5a5au ^ i); });
            zstate[t.slot] = 1;
        }
        zpending.clear();
    }
    // The depth of (x, y) as the ZB sees it, without changes
    uint32_t zpeek(int x, int y) {
        if ((R(0x4f1c) & 4) && R(0x4f20) == zowner) {
            const uint32_t slot = zslot(x, y, zgeom_pitch, zgeom_tile);
            if (zstate[slot] == 0) return R(0x4f28) >> 8; // the clear value is a word of the buffer
            if (zstate[slot] == 1) return zside[slot][uint32_t(y) % zgeom_tile * zgeom_tile + uint32_t(x) % zgeom_tile] >> 8;
        }
        return load(zaddr(x, y), 4) >> 8;
    }
    int16_t* hblock(int x, int y) {
        const uint32_t hp = R(0x4f54) & 0x3ff0, p = pipes();
        if (!hp || hram.empty()) return fail("HiZ without ZB_HIZ_PITCH or a clear"), nullptr;
        const uint32_t u = uint32_t(y) / 8 * (hp / 8) + uint32_t(x) / 8;
        if (u / p >= hiz_ram()) return fail("HiZ dword %u beyond the RAM", u / p), nullptr;
        return &hram[u * 4 + (x >> 2 & 1) * 2 + (y >> 2 & 1)]; // r3xx ZB_HIZ_DWORD
    }
    // HiZ state of a draw as r5xx 9.3 has it per ZFUNC
    void check_hyperz() {
        const uint32_t bw = R(0x4f1c), sc = R(0x43a4), zc = R(0x4f00), zs = R(0x4f04);
        const bool ff = bw & 4, rd = bw & 8, wr = bw & 16;
        if (bw & ~0x1fu) fail("ZB_BW_CNTL %x", bw);
        if (!((!ff && !rd && !wr) || (ff && (rd || !wr)))) fail("ZB_BW_CNTL %x: no valid fast fill and compression", bw);
        if (ff && ((R(0x4f10) & 15) != 2 || !(R(0x4f24) >> 17 & 3))) fail("fast fill without micro-tiled Z24");
        if ((R(0x4028) & 1) && (chip == kR300 || !rd)) fail("8x8 plane equations, ZB_BW_CNTL %x", bw);
        if ((zc & 7) == 4 && !(ff && rd && !wr)) fail("Z writes without the Z test, ZB_BW_CNTL %x", bw);
        if (!(sc & 1) != !(bw & 1)) return fail("HiZ in only one of SC %x and ZB %x", sc, bw);
        if (!(sc & 1)) return;
        const uint32_t zf = zs & 7, dir = zf == 1 || zf == 2 ? 1 : zf == 4 || zf == 5 ? 2 : 0;
        if (!hiz_ram() || !(zc & 2) || !dir) return fail("HiZ with ZB_CNTL %x, ZFUNC %u", zc, zf);
        if (!(sc & 2) != (dir == 1) || !(bw & 2) != (dir == 1)) fail("HiZ minimum and maximum for ZFUNC %u: SC %x", zf, sc);
        if ((zc & 1) && ((zs >> 6 & 7) || (zs >> 12 & 7))) fail("HiZ prunes fragments that change the stencil, %x", zs);
        if (hstale) fail("HiZ RAM out of date");
        if (howner == ~uint64_t{0} && std::find(hwritten.begin(), hwritten.end(), R(0x4f20)) != hwritten.end()) fail("HiZ RAM out of date");
        if (howner == ~uint64_t{0}) howner = R(0x4f20);
        if (howner != R(0x4f20)) fail("HiZ RAM of another depth buffer at %x", R(0x4f20));
    }
    // The SC drops a quad whose triangle lies behind the block's floor
    bool hiz_prunes(double zmin, double zmax, int qx, int qy) {
        if (!(R(0x43a4) & 1)) return false;
        const int16_t* h = hblock(qx, qy);
        if (!h) return false;
        if (*h < 0) return fail("HiZ block at %u, %u not cleared", uint32_t(qx), uint32_t(qy)), false;
        const bool max = R(0x43a4) & 2;
        const double zt = max ? zmax : zmin;
        const int f = int(static_cast<uint32_t>(std::floor(sat(zt) * 0xffffff + 0.5)) >> 16);
        return max ? f < *h : f > *h;
    }
    // The ZB's update of a block after a depth write: the floor of its maximum or minimum
    void hiz_update(int x, int y) {
        int16_t* h = hblock(x, y);
        if (!h) return;
        uint32_t m = R(0x4f1c) & 2 ? 0xffffff : 0;
        for (int j = 0; j < 4; ++j)
            for (int i = 0; i < 4; ++i) {
                const uint32_t z = zpeek(x / 4 * 4 + i, y / 4 * 4 + j);
                m = R(0x4f1c) & 2 ? std::min(m, z) : std::max(m, z);
            }
        *h = int16_t(m >> 16);
    }

    // --- 2D (the engine of the R100) ---
    struct Rect2d {
        uint64_t at;
        uint32_t pitch;
    };
    Rect2d rect(uint32_t r) const { return {uint64_t{r & 0x3fffff} << 10, (r >> 22) * 64}; }
    void dst_pixel(int x, int y, uint32_t v) {
        const uint32_t m = R(0x16cc);
        const Rect2d d = rect(R(0x142c));
        if (x > 8191 || y > 8191) return fail("2D coordinates %u, %u", static_cast<uint32_t>(x), static_cast<uint32_t>(y));
        const uint64_t at = d.at + uint64_t(y) * d.pitch + uint64_t(x) * 4;
        store(at, (v & m) | (load(at, 4) & ~m), 4);
    }
    void blit_2d() {
        const uint32_t gmc = R(0x146c), rop = gmc >> 16 & 255, src = gmc >> 24 & 7;
        const int w = static_cast<int>(R(0x143c) & 0xffff), h = static_cast<int>(R(0x143c) >> 16);
        const int x = static_cast<int>(R(0x1438) & 0xffff), y = static_cast<int>(R(0x1438) >> 16);
        if (color_dirty || depth_dirty) fail("2D operation while the 3D caches are dirty");
        if (!(gmc & 2) || (gmc >> 8 & 15) != 6) return fail("DP_GUI_MASTER_CNTL %x", gmc);
        if (mapped(rect(R(0x142c)).at - base, rect(R(0x142c)).at - base + uint64_t(y + h) * rect(R(0x142c)).pitch)) fail("2D operation in a mapped surface");
        dirty_2d = true, busy = 20;
        if (rop == 0xf0) {
            if ((gmc >> 4 & 15) != 13) return fail("brush of DP_GUI_MASTER_CNTL %x", gmc);
            ++fills;
            for (int j = 0; j < h; ++j)
                for (int i = 0; i < w; ++i) dst_pixel(x + i, y + j, R(0x147c));
        } else if (rop == 0xcc && src == 2) {
            if (!(gmc & 1) || (gmc >> 12 & 3) != 3) return fail("source of DP_GUI_MASTER_CNTL %x", gmc);
            ++blits;
            const Rect2d s = rect(R(0x1428));
            const int sx = static_cast<int>(R(0x1434) & 0xffff), sy = static_cast<int>(R(0x1434) >> 16), dx = R(0x16c0) & 1 ? 1 : -1, dy = R(0x16c0) & 2 ? 1 : -1;
            for (int j = 0; j < h; ++j)
                for (int i = 0; i < w; ++i) dst_pixel(x + i * dx, y + j * dy, load(s.at + uint64_t(sy + j * dy) * s.pitch + uint64_t(sx + i * dx) * 4, 4));
        } else if (rop == 0xcc && src == 3) {
            host.clear(), host_need = (static_cast<size_t>(w) * static_cast<size_t>(h) + 31) / 32, ++blits;
            if ((w & 7) || (gmc >> 12 & 3) != 0 || !(R(0x16c4) & 1u << 24)) fail("host blit %x", gmc);
        } else {
            fail("DP_GUI_MASTER_CNTL %x", gmc);
        }
    }
    void host_data(uint32_t v, bool last) {
        if (host.size() >= host_need) return fail("host data without a blit");
        host.push_back(v);
        if ((host.size() == host_need) != last) return fail("host data: last word at %u of %u", static_cast<uint32_t>(host.size()), static_cast<uint32_t>(host_need));
        if (!last) return;
        const int w = static_cast<int>(R(0x143c) & 0xffff), h = static_cast<int>(R(0x143c) >> 16);
        for (int i = 0; i < w * h; ++i)
            dst_pixel(static_cast<int>(R(0x1438) & 0xffff) + i % w, static_cast<int>(R(0x1438) >> 16) + i / w,
                      R(host[static_cast<size_t>(i) / 32] >> ((i & 31) ^ 7) & 1 ? 0x15d8 : 0x15dc));
    }

    // --- texture units ---
    struct Unit {
        uint32_t f0, f1, fmt, cpp, block, w, h, levels, faces, depth; // depth: layers of a volume, else 1
        uint32_t sel[4], border;
        bool dxt_bgra, micro, pitched, msb; // msb: R5xx TX_FORMAT2.TXFORMAT_MSB
        uint32_t sign;                      // TX_FORMAT1.SIGNED_COMP0-3
        bool gamma;                         // TX_FORMAT1.GAMMA: colour of texels and border sRGB decoded (UNVERIFIED)
        uint64_t base, size, off[16], face[16];
        uint32_t pitch[16];
        bool macro[16];
    } unit[16];
    static uint32_t pow2_ceil(uint32_t v) {
        uint32_t p = 1;
        while (p < v) p <<= 1;
        return p;
    }
    bool latch(uint32_t u) {
        Unit& t = unit[u];
        const uint32_t f0 = R(0x4400 + 4 * u), f1 = R(0x4440 + 4 * u), fm0 = R(0x4480 + 4 * u), fm1 = R(0x44c0 + 4 * u), fm2 = R(0x4500 + 4 * u), off = R(0x4540 + 4 * u);
        t.f0 = f0, t.f1 = f1, t.fmt = fm1 & 31, t.border = R(0x45c0 + 4 * u), t.msb = fm2 >> 14 & 1;
        // X16, Y16X16, 24_8 of the R5xx (r5xx TX_FORMAT1.TXFORMAT)
        // 16f to 32f_32f_32f_32f at 24 to 29
        static constexpr int8_t kCpp[32] = {1, 2, -1, 2, 4, -1, 2, -1, -1, -1, 2, 2, 4, -1, -1, 8, 16, 16, -1, -1, -1, -1, -1, -1, 2, 4, 8, 4, 8, 16, -1, -1};
        if (t.msb && (!r500() || (t.fmt != 6 && t.fmt != 5))) return fail("unit %u: texture format %u with TXFORMAT_MSB", u, t.fmt), false;
        // ATI1N (5 with TXFORMAT_MSB) and ATI2N (31): blocks of 8 and 16 bytes, R5xx only (r5xx TX_FORMAT1.TXFORMAT)
        const bool ati = (t.msb && t.fmt == 5) || t.fmt == 31;
        if (t.fmt == 31 && !r500()) return fail("unit %u: ATI2N before the R5xx", u), false;
        if (!ati && kCpp[t.fmt] < 0) return fail("unit %u: texture format %u", u, t.fmt), false;
        t.block = (t.fmt >= 15 && t.fmt <= 17) || ati ? 4 : 1, t.cpp = ati ? (t.fmt == 31 ? 16u : 8u) : t.msb ? 4u : static_cast<uint32_t>(kCpp[t.fmt]);
        t.sign = fm1 >> 5 & 15;
        if (t.sign & ~(ati ? (t.fmt == 31 ? 3u : 1u) : 0u)) return fail("unit %u: SIGNED_COMP %x", u, t.sign), false;
        // "Only apply to 8bit or less components"
        t.gamma = fm1 >> 21 & 1;
        if (t.gamma && (t.msb || t.fmt == 1 || t.fmt == 4 || is_float(t))) return fail("unit %u: GAMMA with texture format %u", u, t.fmt), false;
        for (int k = 0; k < 4; ++k) t.sel[k] = fm1 >> (k == 3 ? 9 : 12 + 3 * k) & 7;
        const uint32_t coord = fm1 >> 25 & 3;
        if (coord == 3) return fail("unit %u: TX_FORMAT1 %x", u, fm1), false;
        t.faces = coord == 2 ? 6 : 1;
        // a volume: TXDEPTH log2 of the layers, which follow each other in each level (r5xx 4.7)
        t.depth = coord == 1 ? 1u << (fm0 >> 22 & 15) : 1u;
        if (coord != 1 && (fm0 >> 22 & 15)) return fail("unit %u: TXDEPTH without a volume", u), false;
        t.w = (fm0 & 0x7ff) + 1 + ((fm2 >> 15 & 1) << 11), t.h = (fm0 >> 11 & 0x7ff) + 1 + ((fm2 >> 16 & 1) << 11);
        t.levels = (fm0 >> 26 & 15) + 1, t.pitched = fm0 >> 31;
        t.dxt_bgra = r400_up() && (f1 & 1u << 21);
        t.micro = off & 1u << 3;
        const bool macro = off & 1u << 2, r300_rule = chip == kR300 || (r500() && (f1 & 1u << 20));
        if (off & 0x13) return fail("unit %u: TX_OFFSET %x", u, off), false;
        if ((f0 >> 17 & 15) || (f0 >> 15 & 3)) return fail("unit %u: TX_FILTER0 %x", u, f0), false;
        if (t.pitched && (t.levels > 1 || t.block > 1 || t.depth > 1)) return fail("unit %u: a pitch with levels, blocks or layers", u), false;
        if (t.depth > 1 && (t.w & (t.w - 1) || t.h & (t.h - 1))) return fail("unit %u: a volume %u texels wide or high", u, t.w & (t.w - 1) ? t.w : t.h), false;
        // "When wrapping or mirroring, must be a power of 2" (TX_FORMAT0.TXWIDTH, TXHEIGHT): CLAMP_S/T other than 2, 4, 6
        auto wraps = [](uint32_t m) { return m != 2 && m != 4 && m != 6; };
        if ((t.w & (t.w - 1) && wraps(f0 & 7)) || (t.h & (t.h - 1) && wraps(f0 >> 3 & 7)))
            return fail("unit %u: wrap modes %x of an NPOT texture", u, f0 & 63), false;
        if (chip == kR520) {
            const uint32_t us = R(0x4640 + 4 * u);
            if ((us & 0x3fffff) != ((t.w - 1) | (t.h - 1) << 11)) fail("unit %u: US_FORMAT %x", u, us);
        }
        t.base = off & ~31u;
        uint64_t at = 0;
        for (uint32_t l = 0; l < t.levels; ++l) {
            const uint32_t w = std::max(t.w >> l, 1u), h = std::max(t.h >> l, 1u), tw = (t.micro ? 128 : 256) / t.cpp, th = t.micro ? 16 : 8;
            t.macro[l] = macro && t.block == 1 && (r300_rule ? w > tw && h > th : w >= tw && h >= th);
            if (t.micro && !t.macro[l]) return fail("unit %u: micro tiles without macro tiles in level %u", u, l), false;
            // levels "padded to a power of 2 in memory" (TX_FORMAT0.TXWIDTH; UNVERIFIED: each level's own next power of two)
            const bool padded = t.levels > 1 || t.faces > 1 || t.depth > 1;
            const uint32_t bw = ((padded ? pow2_ceil(w) : w) + t.block - 1) / t.block;
            if (t.pitched) t.pitch[l] = ((fm2 & 0x3fff) + 1) * t.cpp;
            else if (t.macro[l]) t.pitch[l] = (bw * t.cpp + tw * t.cpp - 1) / (tw * t.cpp) * tw * t.cpp;
            else t.pitch[l] = (bw * t.cpp + 31) & ~31u;
            if (t.macro[l] && t.pitch[l] % (tw * t.cpp * (t.pitched ? 2 : 1))) return fail("unit %u: pitch %u of macro tiles", u, t.pitch[l]), false;
            uint32_t rows = padded ? pow2_ceil(h) : h;
            rows = (rows + t.block - 1) / t.block;
            if (t.macro[l]) rows = (rows + th - 1) / th * th;
            t.off[l] = at, t.face[l] = uint64_t{t.pitch[l]} * rows, at += t.face[l] * t.faces * std::max(t.depth >> l, 1u);
        }
        t.size = at;
        return true;
    }
    // Value i of a channel of ATI1N/ATI2N (RGTC, GL 4.6 appendix C.1): two ends, six or four between them
    static double rgtc_channel(const uint8_t* b, bool sign, int i) {
        uint64_t bits = 0;
        for (int k = 7; k >= 0; --k) bits = bits << 8 | b[k];
        const uint32_t s = bits >> (16 + 3 * i) & 7;
        const double lo = sign ? -127 : 0, hi = sign ? 127 : 255;
        auto end = [sign](uint8_t v) { return sign ? std::max(static_cast<double>(static_cast<int8_t>(v)), -127.0) : static_cast<double>(v); };
        const double e0 = end(b[0]), e1 = end(b[1]);
        const double r = s == 0 ? e0 : s == 1 ? e1 : e0 > e1 ? ((8 - s) * e0 + (s - 1) * e1) / 7.0 : s == 6 ? lo : s == 7 ? hi : ((6 - s) * e0 + (s - 1) * e1) / 5.0;
        return r / hi;
    }
    static bool is_float(const Unit& t) { return !t.msb && t.fmt >= 24 && t.fmt <= 29; }
    static double half(uint16_t h) {
        const int e = h >> 10 & 31, m = h & 1023;
        const double v = e == 0 ? std::ldexp(m, -24) : e == 31 ? (m ? NAN : INFINITY) : std::ldexp(1024 + m, e - 25);
        return h >> 15 ? -v : v;
    }
    Color decode(const Unit& t, const uint8_t* p, bool border) {
        double c[4] = {0, 0, 0, 0};
        if (is_float(t)) { // 16f to 32f_32f_32f_32f: components from the low bits, IEEE half and single
            if (border) return fail("the border of float texture format %u, which the driver substitutes", t.fmt), select(t, c);
            const uint32_t n = t.fmt % 3 == 0 ? 1 : t.fmt % 3 == 1 ? 2 : 4;
            for (uint32_t k = 0; k < n; ++k) {
                if (t.fmt <= 26) {
                    uint16_t h;
                    memcpy(&h, p + 2 * k, 2), c[k] = half(h);
                } else {
                    float f;
                    memcpy(&f, p + 4 * k, 4), c[k] = f;
                }
            }
            return select(t, c);
        }
        if (border && t.block > 1 && (t.msb || t.fmt == 31)) { // the border of ATI1N and ATI2N (UNVERIFIED, tx_border)
            if (t.fmt == 31) {
                for (int k = 0; k < 2; ++k) c[k] = t.sign ? std::max(static_cast<int8_t>(p[k]) / 127.0, -1.0) : p[k] / 255.0;
            } else {
                const double v = (p[0] >> 4 & 15) / 15.0;
                c[0] = !t.sign ? v : v < 0.5 ? 2 * v : 2 * v - 2;
            }
            return select(t, c);
        }
        const uint32_t fmt = border && t.block > 1 ? 12 : t.msb ? 32 : t.fmt;
        uint32_t v = 0;
        memcpy(&v, p, border || t.block > 1 ? 4 : t.cpp);
        auto f = [v](int shift, int bits) { return (v >> shift & ((1u << bits) - 1)) / static_cast<double>((1u << bits) - 1); };
        switch (fmt) {
        case 0: c[0] = f(0, 8); break;
        case 1: c[0] = f(0, 16); break;
        case 4: c[0] = f(0, 16), c[1] = f(16, 16); break;
        case 32: c[0] = f(8, 24), c[1] = f(0, 8); break; // 24_8: the 24 bits in X as Mesa samples depth (UNVERIFIED)
        case 3: c[0] = f(0, 8), c[1] = f(8, 8); break;
        case 6: c[0] = f(0, 5), c[1] = f(5, 6), c[2] = f(11, 5); break;
        case 10: c[0] = f(0, 4), c[1] = f(4, 4), c[2] = f(8, 4), c[3] = f(12, 4); break;
        case 11: c[0] = f(0, 5), c[1] = f(5, 5), c[2] = f(10, 5), c[3] = f(15, 1); break;
        default: c[0] = f(0, 8), c[1] = f(8, 8), c[2] = f(16, 8), c[3] = f(24, 8); break;
        }
        degamma(t, c);
        return select(t, c);
    }
    // GL 2.1 3.8.15 on red, green and blue before filtering, alpha linear (UNVERIFIED: the manual names no curve)
    static void degamma(const Unit& t, double* c) {
        if (!t.gamma) return;
        for (int k = 0; k < 3; ++k) c[k] = c[k] <= 0.04045 ? c[k] / 12.92 : std::pow((c[k] + 0.055) / 1.055, 2.4);
    }
    static Color select(const Unit& t, const double* c) {
        Color o;
        for (int k = 0; k < 4; ++k) o.c[k] = t.sel[k] < 4 ? c[t.sel[k]] : t.sel[k] == 5 ? 1 : 0;
        return o;
    }
    // face: of a cube map, or the layer of a volume before CLAMP_R
    Color texel(const Unit& t, uint32_t level, int face, int x, int y) {
        const int w = static_cast<int>(std::max(t.w >> level, 1u)), h = static_cast<int>(std::max(t.h >> level, 1u));
        const int dl = static_cast<int>(std::max(t.depth >> level, 1u));
        auto wrap = [](int v, int n, uint32_t mode) {
            const auto m = [n](int i) { return ((i % n) + n) % n; };
            switch (mode) {
            case 0: return m(v);
            case 1: { const int k = ((v % (2 * n)) + 2 * n) % (2 * n); return k < n ? k : 2 * n - 1 - k; }
            case 2: return std::clamp(v, 0, n - 1);
            case 3: return std::min(v < 0 ? -1 - v : v, n - 1);
            default: return v; // the border
            }
        };
        x = wrap(x, w, t.f0 & 7), y = wrap(y, h, t.f0 >> 3 & 7);
        if (t.depth > 1) face = wrap(face, dl, t.f0 >> 6 & 7);
        if (x < 0 || y < 0 || x >= w || y >= h || face < 0 || face >= (t.depth > 1 ? dl : 6)) {
            uint8_t b[4];
            memcpy(b, &t.border, 4);
            return decode(t, b, true);
        }
        const uint64_t lin = uint64_t(y / static_cast<int>(t.block)) * t.pitch[level] + uint64_t(x / static_cast<int>(t.block)) * t.cpp;
        const uint64_t at = t.base + t.off[level] + uint64_t(face) * t.face[level] + tile_at(lin, t.pitch[level], t.macro[level], t.micro);
        if (t.block == 1 && t.cpp > 8) { // 128 bits in 8-byte pieces, as tile_at orders them for the CPU's view (UNVERIFIED)
            uint8_t b[16];
            for (uint32_t h = 0; h < t.cpp; h += 8) {
                const uint64_t ah = t.base + t.off[level] + uint64_t(face) * t.face[level] + tile_at(lin + h, t.pitch[level], t.macro[level], t.micro);
                memcpy(b + h, &vram[place(ah, 8)], 8);
            }
            return decode(t, b, false);
        }
        if (t.block == 1) return decode(t, &vram[place(at, t.cpp)], false);
        if (t.msb || t.fmt == 31) {
            const uint8_t* b = &vram[place(at, t.cpp)];
            double c[4] = {rgtc_channel(b, t.sign & 1, (y & 3) * 4 + (x & 3)), t.fmt == 31 ? rgtc_channel(b + 8, t.sign & 2, (y & 3) * 4 + (x & 3)) : 0, 0, 0};
            return select(t, c);
        }
        const Color d = dxt_texel(&vram[place(at, t.cpp)], t.fmt == 15 ? 1 : t.fmt == 16 ? 3 : 5, (y & 3) * 4 + (x & 3));
        double c[4] = {d.c[t.dxt_bgra ? 2 : 0], d.c[1], d.c[t.dxt_bgra ? 0 : 2], d.c[3]};
        degamma(t, c);
        return select(t, c);
    }
    // r: the third coordinate of a volume
    Color plane(const Unit& t, uint32_t level, uint32_t face, double s, double v, double r, bool lin) {
        const int w = static_cast<int>(std::max(t.w >> level, 1u)), h = static_cast<int>(std::max(t.h >> level, 1u));
        const int dl = static_cast<int>(std::max(t.depth >> level, 1u));
        const uint32_t ms = t.f0 & 7, mt = t.f0 >> 3 & 7, mr = t.depth > 1 ? t.f0 >> 6 & 7 : 2;
        for (const uint32_t m : {ms, mt, mr})
            if (m == 5 || m == 7) fail("wrap mode %u", m);
        if (!lin && (ms == 4 || mt == 4 || mr == 4)) fail("GL_CLAMP with a point filter, which the R300 has wrong (Mesa r300_state.c:1758)");
        const double x = (ms == 4 ? sat(s) : s) * w, y = (mt == 4 ? sat(v) : v) * h, z = (mr == 4 ? sat(r) : r) * dl;
        if (!lin) {
            const int zi = t.depth > 1 ? static_cast<int>(std::floor(z)) : static_cast<int>(face);
            return texel(t, level, zi, static_cast<int>(std::floor(x)), static_cast<int>(std::floor(y)));
        }
        const int x0 = static_cast<int>(std::floor(x - 0.5)), y0 = static_cast<int>(std::floor(y - 0.5));
        const double fx = x - 0.5 - x0, fy = y - 0.5 - y0;
        const int z0 = t.depth > 1 ? static_cast<int>(std::floor(z - 0.5)) : static_cast<int>(face);
        const double fz = t.depth > 1 ? z - 0.5 - z0 : 0;
        Color o{};
        for (int i = 0; i < (t.depth > 1 ? 8 : 4); ++i) {
            const Color c = texel(t, level, z0 + (i >> 2), x0 + (i & 1), y0 + (i >> 1 & 1));
            const double wgt = (i & 1 ? fx : 1 - fx) * (i >> 1 & 1 ? fy : 1 - fy) * (i >> 2 ? fz : 1 - fz);
            for (int k = 0; k < 4; ++k) o.c[k] += c.c[k] * wgt;
        }
        return o;
    }
    // The face of direction d (OpenGL table 3.21) and s, t on it
    static int cube_face(const double* d, double& s, double& t, int face = -1) {
        const double a[3] = {std::fabs(d[0]), std::fabs(d[1]), std::fabs(d[2])};
        if (face < 0) {
            const int axis = a[0] >= a[1] && a[0] >= a[2] ? 0 : a[1] >= a[2] ? 1 : 2;
            face = axis * 2 + (d[axis] < 0);
        }
        double sc, tc, ma;
        switch (face) {
        case 0: sc = -d[2], tc = -d[1], ma = d[0]; break;
        case 1: sc = d[2], tc = -d[1], ma = -d[0]; break;
        case 2: sc = d[0], tc = d[2], ma = d[1]; break;
        case 3: sc = d[0], tc = -d[2], ma = -d[1]; break;
        case 4: sc = d[0], tc = -d[1], ma = d[2]; break;
        default: sc = -d[0], tc = -d[1], ma = -d[2]; break;
        }
        ma = std::fabs(ma) > 1e-30 ? std::fabs(ma) : 1e-30;
        s = (sc / ma + 1) / 2, t = (tc / ma + 1) / 2;
        return face;
    }
    // A TEX lookup of UsQuad::sample. LD and PROJ take one level of detail for the quad from its first row and column,
    // a cube map's on the face of the first pixel; LODBIAS adds w of each pixel, LOD takes w, DXDY the slopes given.
    void sample(uint32_t u, uint32_t opf, const Vec4* c, Vec4* out) {
        if (!(R(0x4104) >> u & 1)) return fail("TEX of disabled unit %u", u);
        const Unit& t = unit[u];
        const uint32_t op = opf & 7;
        const bool unscaled = opf & 8;
        if ((op != 1 && (op < 3 || op > 6)) || (opf & ~15u)) return fail("TEX operation %u", opf);
        if ((op > 4 || unscaled) && !r500()) return fail("TEX operation %u of the R500", opf);
        if (t.faces == 6 && (unscaled || op == 6)) return fail("unit %u: cube map with unscaled coordinates or slopes", u);
        double s[kLanes], tt[kLanes], rr[kLanes] = {};
        int face[kLanes] = {};
        for (int l = 0; l < kLanes; ++l) {
            if (t.faces == 6) {
                face[l] = cube_face(c[l].v, s[l], tt[l]);
            } else {
                const double q = op == 3 ? c[l].v[3] : 1;
                s[l] = c[l].v[0] / q, tt[l] = c[l].v[1] / q, rr[l] = c[l].v[2] / q;
                if (unscaled) s[l] /= t.w, tt[l] /= t.h; // texels of the first level (UNVERIFIED with levels)
                if (unscaled && t.depth > 1) return fail("unit %u: a volume with unscaled coordinates", u);
            }
        }
        const int32_t raw = static_cast<int32_t>((t.f1 >> 3 & 0x3ff) << 22) >> 22;
        double lod[kLanes];
        if (op == 6) {
            const double sw = unscaled ? 1 : t.w, sh = unscaled ? 1 : t.h;
            for (int l = 0; l < kLanes; ++l) {
                const Vec4 &dx = c[kLanes + l], &dy = c[2 * kLanes + l];
                const double sd = t.depth;
                const double rho = std::max(std::hypot(dx.v[0] * sw, dx.v[1] * sh, dx.v[2] * sd), std::hypot(dy.v[0] * sw, dy.v[1] * sh, dy.v[2] * sd));
                lod[l] = std::log2(std::max(rho, 1e-12)) + raw / 32.0;
            }
        } else {
            double ds[3], dt[3];
            for (int l = 0; l < 3; ++l) {
                if (t.faces == 6) cube_face(c[l].v, ds[l], dt[l], face[0]);
                else ds[l] = s[l], dt[l] = tt[l];
            }
            const double d = t.depth > 1 ? t.depth : 0; // a volume's r scales by its layers (GL 2.1 3.8.8)
            const double rho = std::max(std::hypot((ds[1] - ds[0]) * t.w, (dt[1] - dt[0]) * t.h, (rr[1] - rr[0]) * d),
                                        std::hypot((ds[2] - ds[0]) * t.w, (dt[2] - dt[0]) * t.h, (rr[2] - rr[0]) * d));
            const double quad = std::log2(std::max(rho, 1e-12)) + raw / 32.0;
            for (int l = 0; l < kLanes; ++l) lod[l] = op == 5 ? c[l].v[3] + raw / 32.0 : op == 4 ? quad + c[l].v[3] : quad; // LOD keeps TX_FILTER1's bias (UNVERIFIED)
        }
        const double last = t.levels - 1;
        const uint32_t mag = t.f0 >> 9 & 3, min = t.f0 >> 11 & 3, mip = t.f0 >> 13 & 3;
        if (!mag || mag == 3 || !min || min == 3 || mip == 3) return fail("unit %u: filters of TX_FILTER0 %x", u, t.f0);
        if (is_float(t) && (mag == 2 || min == 2 || mip == 2)) return fail("unit %u: a filter of float format %u, which the TX has not (r5xx 1.2)", u, t.fmt);
        for (int l = 0; l < kLanes; ++l) {
            const double ld = lod[l];
            Color r;
            if (ld <= 0 || mip == 0 || t.levels == 1) {
                r = plane(t, 0, face[l], s[l], tt[l], rr[l], (ld <= 0 ? mag : min) == 2);
            } else {
                const double lv = std::min(ld, last);
                if (mip == 1) {
                    r = plane(t, static_cast<uint32_t>(std::min(std::ceil(lv + 0.5) - 1, last)), face[l], s[l], tt[l], rr[l], min == 2);
                } else {
                    const auto a = static_cast<uint32_t>(std::floor(lv)), b = std::min(a + 1, static_cast<uint32_t>(last));
                    const Color p = plane(t, a, face[l], s[l], tt[l], rr[l], min == 2), q = plane(t, b, face[l], s[l], tt[l], rr[l], min == 2);
                    for (int k = 0; k < 4; ++k) r.c[k] = p.c[k] + (q.c[k] - p.c[k]) * (lv - a);
                }
            }
            for (int k = 0; k < 4; ++k) out[l].v[k] = r.c[k];
        }
    }

    // --- vertices and triangles ---
    struct Vtx {
        double x, y, z, w;
        Vec4 col[4], tex[8];
        double psize = 0; // x of the PVS point size output
    };
    uint32_t ncol = 0, ntex = 0, tex_comps[8] = {};
    void draw(const uint32_t* p, uint32_t dwords) {
        if (!(R(0x2140) & 1u << 8)) return tcl_draw(0x35, p, dwords);
        const uint32_t vf = p[0], n = vf >> 16;
        if ((vf & 0xffff) != (4 | 3 << 4) || n % 3) return fail("VAP_VF_CNTL %x", vf);
        if (!(R(0x2140) & 1u << 8)) return fail("vertices go through the vertex shader");
        if ((R(0x20b0) & 0x73f) != 0x300) return fail("VAP_VTE_CNTL %x", R(0x20b0));
        if (dirty_2d) fail("3D draw while the 2D cache is dirty");
        for (const Surface& s : surf)
            if (s.mapped) return fail("3D draw with a mapped surface at %x", s.lower);
        // the elements of PROG_STREAM_CNTL to their destinations
        struct Elem {
            uint32_t type, dst, ext;
        };
        std::vector<Elem> el;
        uint32_t size = 0;
        for (uint32_t i = 0; i < 16; ++i) {
            const uint32_t e = R(0x2150 + i / 2 * 4) >> (i & 1 ? 16 : 0) & 0xffff, x = R(0x21e0 + i / 2 * 4) >> (i & 1 ? 16 : 0) & 0xffff;
            const uint32_t type = e & 15;
            if ((type != 3 && type != 5) || (e >> 4 & 15)) return fail("vertex element %x", e);
            el.push_back({type, e >> 8 & 31, x}), size += type == 3 ? 4 : 1;
            if (e & 1u << 13) break;
            if (i == 15) return fail("vertex elements without an end");
        }
        if (size != R(0x20b4) || dwords != 1 + n * size) return fail("vertex size %u, VAP_VTX_SIZE %u", size, R(0x20b4));
        const uint32_t f0 = R(0x2090), f1 = R(0x2094);
        ncol = 0, ntex = 0;
        while (f0 >> (1 + ncol) & 1) ++ncol;
        if (!(f0 & 1) || (f0 & ~0x1fu) || (f0 >> (1 + ncol) & 15)) return fail("VAP_OUT_VTX_FMT_0 %x", f0);
        for (uint32_t k = 0; k < 8; ++k) {
            tex_comps[k] = f1 >> (3 * k) & 7;
            if (tex_comps[k]) ntex = k + 1;
        }
        uint32_t have = 0, want = 1 | ((1u << ncol) - 1) << 2;
        for (uint32_t k = 0; k < ntex; ++k) want |= tex_comps[k] ? 1u << (6 + k) : 0;
        for (const Elem& e : el) have |= 1u << e.dst;
        if (have != want) return fail("vertex elements to %x, the output format wants %x", have, want);
        const uint32_t assm = R(0x2184);
        if (!(assm & 1) || !(assm & 4) != !ncol || (assm >> 10 & 0xff) != (want >> 6 & 0xff)) return fail("VAP_VSM_VTX_ASSM %x", assm);
        std::vector<Vtx> v(n);
        const uint32_t tile = R(0x4018), sub = tile & 1u << 16 ? 16 : 12;
        for (Vtx& o : v) {
            Vec4 slot[16];
            for (Vec4& s : slot) s = {{0, 0, 0, 1}};
            for (const Elem& e : el) {
                Vec4 in;
                if (e.type == 3) {
                    for (double& c : in.v) {
                        float f;
                        memcpy(&f, p + 1, 4), ++p, c = f;
                    }
                } else {
                    const uint32_t d = *++p;
                    in = {{(d >> 16 & 255) / 255.0, (d >> 8 & 255) / 255.0, (d & 255) / 255.0, (d >> 24) / 255.0}};
                }
                for (int k = 0; k < 4; ++k) {
                    if (!(e.ext >> (12 + k) & 1)) continue;
                    const uint32_t s = e.ext >> (3 * k) & 7;
                    slot[e.dst].v[k] = s < 4 ? in.v[s] : s == 4 ? 0 : 1;
                }
            }
            auto snap = [&](double c) { return (R(0x428c) & 3 ? std::floor(c * sub + 0.5) : std::floor(c * sub)) / sub; };
            o.x = snap(slot[0].v[0]), o.y = snap(slot[0].v[1]), o.z = slot[0].v[2], o.w = slot[0].v[3];
            for (uint32_t k = 0; k < 4; ++k) o.col[k] = slot[2 + k];
            for (uint32_t k = 0; k < 8; ++k) o.tex[k] = slot[6 + k];
        }
        check_state();
        if (!draw_setup()) return;
        for (uint32_t i = 0; i < n; i += 3)
            if (!culled(area(&v[i]))) triangle(&v[i]); // the SU culls in bypass too (UNVERIFIED, Mesa r300_render_stencilref.c)
    }
    // HyperZ state and the texture units of a draw
    bool draw_setup() {
        check_hyperz();
        if ((R(0x4f00) & 7) == 4) ++resolves;
        for (uint32_t u = 0; u < 16; ++u) {
            if (!(R(0x4104) >> u & 1)) continue;
            if (!latch(u)) return false;
            Unit& t = unit[u];
            if (drawn_lo < t.base + t.size && t.base < drawn_hi) fail("unit %u samples memory drawn to while it is in the caches", u);
            // the TX reads memory, not the cleared and compressed tiles of the zmask
            if (zowner != ~uint64_t{0} && zowner >= t.base && zowner < t.base + t.size && zmask_tiles(t.w, t.h))
                fail("unit %u samples depth with tiles in the zmask", u);
            const uint64_t h = hash(t.base, t.size);
            Cached& c = cached[u];
            if (c.hash && c.at == t.base && c.size == t.size && c.hash != h) fail("unit %u has old texels in its cache", u);
            c = {t.base, t.size, h};
        }
        busy = 40;
        return true;
    }
    // State a draw needs as the model has it; TCL: culling, flat shading and the VAP state of the TCL path
    void check_state(bool tcl = false) {
        auto want = [&](uint32_t off, uint32_t v) {
            if (R(off) != v) fail("register %x is %x", off, R(off));
        };
        if (!tcl) want(0x4288, 0), want(0x42b4, 0), want(0x4008, 0);
        if (!tcl && (R(0x42b8) & ~7u)) fail("SU_CULL_MODE %x", R(0x42b8));
        want(0x4290, 0), want(0x43d0, 0xffff), want(0x42c0, 0x4b7fffff), want(0x42c4, 0);
        if (R(0x4020) & ~7u) fail("GB_AA_CONFIG %x", R(0x4020));
        if (aa_samples() == 1) want(0x43e8, 0xffffff), want(0x4e88, 0);
        else if ((R(0x43e8) >> 24) || (R(0x4e88) & ~1u)) fail("SC_SCREENDOOR %x, RB3D_AARESOLVE_CTL %x (the model has no resolve gamma)", R(0x43e8), R(0x4e88));
        if (!tcl && (R(0x4278) & 0xffff) != 0xaaaa) fail("GA_COLOR_CONTROL %x", R(0x4278));
        if (tcl) check_tcl_state();
        if ((R(0x43a8) & 31) > 15) fail("SC_EDGERULE %x", R(0x43a8));
        if ((R(0x4bd8) & ~1u) || R(0x4bc0)) fail("fog or depth source of the FG");
        if (R(0x4e00)) fail("multiple targets");
        if (aa_samples() > 1 && ((R(0x43a4) & 1) || R(0x4f1c))) fail("HiZ or zmask with AA");
        // depth from the program: FG_DEPTH_SRC from the shader with US_W_FMT W24 of the US (Mesa r300_fs.c:448-453)
        const uint32_t wf = R(0x46b4);
        if (wf & ~1u) fail("US_W_FMT %x: the model has W24 from the program or no W", wf);
        if ((R(0x4bd8) & 1) != (wf & 1)) fail("FG_DEPTH_SRC %x with US_W_FMT %x", R(0x4bd8), wf);
        if ((wf & 1) && (R(0x43a4) & 1)) fail("HiZ with the depth of the program");
        if (us_targets() & ~1u) fail("US_OUT_FMT: render targets %x, the model has one colour buffer", us_targets());
    }
    uint32_t us_targets() const { // render targets US_OUT_FMT_0-3 do not mark UNUSED
        uint32_t m = 0;
        for (uint32_t n = 0; n < kTargets; ++n) m |= (R(0x46a4 + 4 * n) & 31) != 15 ? 1u << n : 0u;
        return m;
    }
    bool quad_back = false; // the quads come from a back-facing primitive (SU_CULL_MODE.FACE), for the stencil
    void triangle(const Vtx* v) {
        ++triangles;
        quad_back = back_facing(area(v));
        raster(v, 3, R(0x43a8) & 31);
    }
    // A convex polygon of n vertices, a triangle or the parallelogram of a point or line, by the rules of the rasterizer;
    // attributes from the plane of the first three. er: the SC_EDGERULE field of the primitive
    void raster(const Vtx* v, size_t n, uint32_t er) {
        for (size_t i = 0; i < n; ++i)
            if (v[i].x < -1440 || v[i].x > 6751 || v[i].y < -1440 || v[i].y > 6751) return fail("vertex outside of the range");
        auto edge = [](const Vtx& a, const Vtx& b, double x, double y) { return (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x); };
        const double area = edge(v[0], v[1], v[2].x, v[2].y);
        if (area == 0) return;
        const uint32_t s0 = R(0x43e0), s1 = R(0x43e4), off = r500() ? 0 : 1440;
        const int sx0 = static_cast<int>(s0 & 0x1fff) - static_cast<int>(off), sy0 = static_cast<int>(s0 >> 13 & 0x1fff) - static_cast<int>(off);
        const int sx1 = static_cast<int>(s1 & 0x1fff) - static_cast<int>(off), sy1 = static_cast<int>(s1 >> 13 & 0x1fff) - static_cast<int>(off);
        if (sx0 < 0 || sy0 < 0 || sx1 > 4095 || sy1 > 4095) return fail("scissor %x %x", s0, s1);
        // the samples of a pixel (GB_MSPOS0/1: X0 Y0 X1 Y1 X2 Y2, X3 Y3 ...); one without AA, values there at sample 0,
        // with AA at the pixel's centre (UNVERIFIED) and depth at each sample
        const uint32_t ns = aa_samples();
        double sxo[6], syo[6];
        for (uint32_t k = 0; k < ns; ++k) {
            const uint32_t r = R(k < 3 ? 0x4010 : 0x4014) >> (8 * (k % 3));
            sxo[k] = (r & 15) / sub(), syo[k] = (r >> 4 & 15) / sub();
        }
        const double ox = ns > 1 ? 0.5 : sxo[0], oy = ns > 1 ? 0.5 : syo[0];
        double lx = v[0].x, hx = v[0].x, ly = v[0].y, hy = v[0].y, lz = v[0].z, hz = v[0].z;
        for (size_t i = 1; i < n; ++i)
            lx = std::min(lx, v[i].x), hx = std::max(hx, v[i].x), ly = std::min(ly, v[i].y), hy = std::max(hy, v[i].y), lz = std::min(lz, v[i].z), hz = std::max(hz, v[i].z);
        const int x0 = std::max(static_cast<int>(std::floor(lx)), sx0) & ~1, y0 = std::max(static_cast<int>(std::floor(ly)), sy0) & ~1;
        const int x1 = std::min(static_cast<int>(std::ceil(hx)), sx1), y1 = std::min(static_cast<int>(std::ceil(hy)), sy1);
        // a sample on an edge, set bits out. 0-15: bit 3 left, 2 right, 1 horizontal top, 0 horizontal bottom; 16-31: bit 3
        // bottom, 2 top, 1 vertical left, 0 vertical right (the POSSIBLE VALUES table; the field text swaps top and bottom)
        auto keep = [er](double ex, double ey) {
            if (er < 16) return ey < 0 ? !(er & 8) : ey > 0 ? !(er & 4) : ex > 0 ? !(er & 2) : !(er & 1);
            return ex > 0 ? !(er & 4) : ex < 0 ? !(er & 8) : ey < 0 ? !(er & 2) : !(er & 1);
        };
        const double sign = area > 0 ? 1 : -1;
        for (int qy = y0; qy <= y1; qy += 2)
            for (int qx = x0; qx <= x1; qx += 2) {
                uint32_t cover[kLanes];
                double w[kLanes][3], zs[kLanes][6];
                bool any = false;
                for (int l = 0; l < kLanes; ++l) {
                    const int x = qx + (l & 1), y = qy + (l >> 1);
                    for (int i = 0; i < 3; ++i) w[l][i] = edge(v[(i + 1) % 3], v[(i + 2) % 3], x + ox, y + oy) / area;
                    cover[l] = 0;
                    for (uint32_t k = 0; k < ns; ++k) {
                        const double px = x + sxo[k], py = y + syo[k];
                        bool in = x >= sx0 && x <= sx1 && y >= sy0 && y <= sy1;
                        for (size_t i = 0; i < n && in; ++i) {
                            const Vtx &a = v[i], &b = v[(i + 1) % n];
                            const double e = edge(a, b, px, py) * sign, ex = (b.x - a.x) * sign, ey = (b.y - a.y) * sign;
                            in = e > 0 || (e == 0 && keep(ex, ey));
                        }
                        zs[l][k] = 0;
                        for (int i = 0; i < 3; ++i) zs[l][k] += edge(v[(i + 1) % 3], v[(i + 2) % 3], px, py) / area * v[i].z;
                        cover[l] |= uint32_t{in} << k;
                    }
                    // SC_SCREENDOOR: six bits per pixel of the quad (Mesa r300_emit.c:960, UNVERIFIED order)
                    if (ns > 1) cover[l] &= R(0x43e8) >> (6 * l);
                    any |= cover[l] != 0;
                }
                if (!any) continue;
                if (hiz_prunes(lz, hz, qx, qy)) {
                    ++pruned;
                    continue;
                }
                shade_quad(v, w, zs, cover, qx, qy);
            }
    }
    double sub() const { return R(0x4018) & 1u << 16 ? 16 : 12; } // subpixels of a pixel (GB_TILE_CONFIG)
    uint32_t aa_samples() const { // GB_AA_CONFIG AA_ENABLE, NUM_AA_SUBSAMPLES
        static constexpr uint32_t kN[4] = {2, 3, 4, 6};
        return R(0x4020) & 1 ? kN[R(0x4020) >> 1 & 3] : 1;
    }
    // Byte offset of sample s of (x, y) in a subsample buffer of n samples and pitch bytes per row of single pixels
    // (layout "proprietary to the CB", r5xx 10.8.1; the model's own: the samples of a pixel side by side, always tiled)
    static uint64_t sample_at(int x, int y, uint32_t s, uint32_t n, uint32_t pitch, uint32_t bytes) {
        return tile_at(uint64_t(y) * pitch * n + (uint64_t(x) * n + s) * bytes, pitch * n, true, true);
    }
    // The fragment program of the registers. R300/R400: US_CONFIG.NLEVEL levels in US_CODE_ADDR_(3-NLEVEL) to 3, each its
    // TEX then its ALU instructions; FIRST_TEX enables the first level's TEX (r3xx US_CONFIG, US_CODE_ADDR_0-3).
    bool us_prog(R300Prog& p) {
        const uint32_t cfg = R(0x4600), co = R(0x4608), nlevel = cfg & 7;
        if ((cfg & ~15u) || nlevel > 3) return fail("US_CONFIG %x", cfg), false;
        const uint32_t* r = reg.data();
        p = {r + 0x4620 / 4, r + 0x46c0 / 4, r + 0x47c0 / 4, r + 0x48c0 / 4, r + 0x49c0 / 4, 32, 64, r + 0x4c00 / 4, 32};
        for (uint32_t i = 3 - nlevel; i < 4; ++i) {
            const uint32_t a = R(0x4610 + 4 * i);
            const uint32_t alu = (co & 63) + (a & 63), nalu = (a >> 6 & 63) + 1, tex = (co >> 13 & 31) + (a >> 12 & 31);
            const uint32_t ntex = i > 3 - nlevel || (cfg & 8) ? (a >> 17 & 31) + 1 : 0; // later levels always have TEX (Mesa r300_fragprog_emit.c:303-313)
            if ((a >> 24) || alu + nalu > (co & 63) + (co >> 6 & 127) + 1 || alu + nalu > 64 ||
                (ntex && (tex + ntex > (co >> 13 & 31) + (co >> 18 & 63) + 1 || tex + ntex > 32)))
                return fail("US code %x, US_CODE_ADDR %x", co, a), false;
            p.levels.push_back({tex, ntex, alu, nalu, (a >> 22 & 1) != 0, (a >> 23 & 1) != 0});
        }
        p.temps = (R(0x4604) & 31) + 1, p.targets = us_targets(), p.w = R(0x46b4) & 1, p.loaded = const_loaded.data();
        return true;
    }
    bool us_prog(R500Prog& p) {
        const uint32_t a = R(0x4630), range = R(0x4634), offset = R(0x4638) & 0x1ff;
        const uint32_t start = (a & 0x1ff) + offset, end = (a >> 16 & 0x1ff) + offset;
        if (start < (range & 0x1ff) || end > (range & 0x1ff) + (range >> 16 & 0x1ff) || R(0x4624)) return fail("US code %x range %x", a, range), false;
        p = {us_inst.data(), start, end, us_const.data(), 256, (R(0x4604) & 127) + 1, us_targets(), (R(0x46b4) & 1) != 0, const_loaded.data()};
        return true;
    }
    // The rasterizer's values to the registers of the fragment program, the program, the pixels that are covered and not
    // killed with the colour of target A and the depth of the program or of the rasterizer
    void shade_quad(const Vtx* v, const double (*w)[3], const double (*zs)[6], const uint32_t* cover, int qx, int qy) {
        ++quads;
        UsQuad& q = quad;
        for (int l = 0; l < kLanes; ++l) std::fill(std::begin(q.t[l]), std::end(q.t[l]), Vec4{});
        q.begin();
        const uint32_t count = R(0x4300), insts = (R(0x4304) & 15) + 1, it = count & 127, ic = count >> 7 & 15;
        const uint32_t temps = r500() ? (R(0x4604) & 127) + 1 : (R(0x4604) & 31) + 1;
        auto prec = [&](double x) { return !q.round ? x : r500() ? static_cast<double>(static_cast<float>(x)) : fp24(x); };
        uint32_t comps = 0;
        for (uint32_t k = 0; k < ntex; ++k) comps += tex_comps[k];
        if (it != comps || ic != ncol || !(count & 1u << 18)) return fail("RS_COUNT %x", count);
        for (int l = 0; l < kLanes; ++l) {
            double pw[3], d = 0;
            for (int i = 0; i < 3; ++i) pw[i] = w[l][i] * v[i].w, d += pw[i];
            double tc[32] = {}, col[4][4] = {};
            uint32_t at = 0;
            for (uint32_t k = 0; k < ntex; ++k)
                for (uint32_t c = 0; c < tex_comps[k]; ++c, ++at)
                    for (int i = 0; i < 3; ++i) tc[at] += pw[i] * v[i].tex[k].v[c] / d;
            for (uint32_t k = 0; k < ncol; ++k)
                for (int c = 0; c < 4; ++c)
                    for (int i = 0; i < 3; ++i) col[k][c] += pw[i] * v[i].col[k].v[c] / d;
            for (uint32_t i = 0; i < insts; ++i) {
                const uint32_t ip = r500() ? R(0x4074 + 4 * i) : R(0x4310 + 4 * i), in = r500() ? R(0x4320 + 4 * i) : R(0x4330 + 4 * i);
                const bool tex_cn = r500() ? in >> 4 & 1 : in >> 3 & 1, col_cn = r500() ? (in >> 16 & 3) == 1 : in >> 14 & 1;
                if (r500() && (in >> 16 & 3) == 3) return fail("RS_INST %x: COL_CN write backface not modelled", in);
                const bool fbuf = r500() && (in >> 16 & 3) == 2; // the pixel's x, y, 0, 0 (UNVERIFIED: integer, top left)
                const uint32_t tex_addr = r500() ? in >> 5 & 127 : in >> 6 & 31, col_addr = r500() ? in >> 18 & 127 : in >> 17 & 31;
                const uint32_t col_ptr = r500() ? ip >> 24 & 7 : ip >> 6 & 7, col_fmt = r500() ? ip >> 27 & 15 : ip >> 9 & 15;
                if ((tex_cn && tex_addr >= temps) || ((col_cn || fbuf) && col_addr >= temps)) return fail("RS writes beyond US_PIXSIZE, %u temporaries", temps);
                if (fbuf) q.t[l][col_addr] = {{double(qx + (l & 1)), double(qy + (l >> 1)), 0, 0}};
                if (tex_cn) {
                    for (int k = 0; k < 4; ++k) {
                        uint32_t sel, ptr;
                        if (r500()) {
                            sel = ip >> (6 * k) & 63, ptr = sel;
                            if (sel >= 62) { q.t[l][tex_addr].v[k] = sel - 62; continue; }
                        } else {
                            sel = ip >> (13 + 3 * k) & 7, ptr = (ip & 63) + sel;
                            if (sel >= 4) { q.t[l][tex_addr].v[k] = sel == 5 ? 1 : 0; continue; }
                        }
                        if (ptr >= comps) return fail("RS reads texture component %u of %u", ptr, comps);
                        q.t[l][tex_addr].v[k] = prec(tc[ptr]);
                    }
                }
                if (col_cn) {
                    if (col_ptr >= ncol || col_fmt) return fail("RS colour %u format %u", col_ptr, col_fmt);
                    for (int k = 0; k < 4; ++k) q.t[l][col_addr].v[k] = prec(col[col_ptr][k]);
                }
            }
        }
        q.sample = [this](uint32_t u, uint32_t op, const Vec4* c, Vec4* o) { sample(u, op, c, o); };
        q.fail = [this](const std::string& s) { error("fragment program: " + s); };
        bool w_out = false;
        if (r500()) {
            R500Prog p;
            if (!us_prog(p)) return;
            us_r500(p, q), w_out = p.w;
        } else {
            R300Prog p;
            if (!us_prog(p)) return;
            us_r300(p, q), w_out = p.w;
        }
        const uint32_t ns = aa_samples(), am = R(0x4bd4);
        if ((am >> 16 & 1) && (ns == 1 || (am >> 17 & 1) != (ns == 3 || ns == 6))) return fail("FG_ALPHA_FUNC %x with %u samples", am, ns);
        for (int l = 0; l < kLanes; ++l) {
            uint32_t m = cover[l];
            if (!m || q.killed[l]) continue;
            // alpha to mask: round(alpha n) samples in order (UNVERIFIED: the hardware's pattern is undocumented)
            if (am >> 16 & 1) m &= (1u << static_cast<uint32_t>(std::floor(sat(q.out[l].v[3]) * ns + 0.5))) - 1;
            for (uint32_t k = 0; k < ns; ++k) {
                if (!(m >> k & 1)) continue;
                const double z = w_out ? q.depth[l] : ns > 1 ? zs[l][k] : w[l][0] * v[0].z + w[l][1] * v[1].z + w[l][2] * v[2].z;
                fragment(qx + (l & 1), qy + (l >> 1), z, q.out[l], k);
            }
        }
    }

    // --- TCL: vertex fetch, programmable vertex shader, clipping and viewport transform (r5xx chapter 7) ---
    // PVS vector memory in octwords (7.4.10): code from 0, then constants and the clip vectors. The doc's table of the
    // starts is garbled; these are Mesa's (r300_reg.h:402-411, UNVERIFIED).
    uint32_t pvs_insts() const { return r500() ? 1024 : 256; }
    uint32_t pvs_const_start() const { return r500() ? 1024 : 512; }
    uint32_t pvs_clip_start() const { return r500() ? 1536 : 1024; }
    static constexpr uint32_t kPvsConsts = 256, kPvsClip = 8; // UCP 0-5, point sprite scale, point texture corners (7.4.11)
    std::vector<uint32_t> pvs_code;
    std::vector<float> pvs_const, pvs_clip;
    std::vector<uint8_t> pvs_code_loaded, pvs_const_loaded, pvs_clip_loaded; // words written of each vector, bit k
    uint32_t pvs_index = 0, pvs_dword = 0, pvs_wide = 0, pvs_acc[4] = {};
    bool pvs_past = false; // the index ran off the end of its memory, where the hardware would wrap
    bool pvs_busy = false; // a TCL draw since the last VAP_PVS_STATE_FLUSH_REG
    uint32_t pvs_code_used[2] = {1, 0}, pvs_const_used[2] = {1, 0}; // code and constants of the last TCL draw
    struct IndxWait {
        bool on = false;
        uint32_t vf = 0, n = 0;
    } indx_wait;                    // a 3D_DRAW_INDX_2 without indices waits for INDX_BUFFER (6.2.3.11)
    bool tcl_strict_outputs = true; // fail on never written components of outputs the GA takes
    std::function<bool(uint64_t at, uint64_t bytes)> fetch_ok; // the test's vertex buffers; empty: memory bounds only
    std::function<bool(const Vtx*)> tcl_tap; // each triangle after VTE, culling, two-sided colours and offset; false: not drawn
    std::function<bool(const Vtx*, size_t, int)> ga_tap; // the parallelogram of each point (0) and line (1); false: not drawn
    uint64_t tcl_vertices = 0, tcl_clipped = 0, tcl_culled = 0, ga_points = 0, ga_lines = 0;
    uint32_t ga_vcol = 0; // colours the VAP sends the GA

    float Rf(uint32_t off) const {
        float f;
        const uint32_t v = R(off);
        memcpy(&f, &v, 4);
        return f;
    }
    void pvs_mem() {
        if (pvs_code.size() == size_t{pvs_insts()} * 4) return;
        pvs_code.assign(size_t{pvs_insts()} * 4, 0), pvs_code_loaded.assign(pvs_insts(), 0);
        pvs_const.assign(kPvsConsts * 4, 0), pvs_const_loaded.assign(kPvsConsts, 0);
        pvs_clip.assign(kPvsClip * 4, 0), pvs_clip_loaded.assign(kPvsClip, 0);
    }
    // VAP_PVS_VECTOR_INDX_REG: the octword, the dword counter reset (7.4.10)
    void pvs_set_index(uint32_t v) {
        if (pvs_wide) fail("VAP_PVS_VECTOR_INDX_REG after %u words of a DATA_REG_128 octword", pvs_wide);
        if (v & ~0x7ffu) fail("VAP_PVS_VECTOR_INDX_REG %x", v);
        pvs_index = v & 0x7ff, pvs_dword = 0, pvs_wide = 0, pvs_past = false;
    }
    void pvs_word(uint32_t k, uint32_t v) {
        pvs_mem();
        const uint32_t i = pvs_index, cs = pvs_const_start(), us = pvs_clip_start();
        if (pvs_past) return fail("PVS vector upload runs off the end of its memory to octword %u", i);
        // 7.4.11: code and constants are single-buffered, a flush has to separate them from the last draw's
        auto used = [&](const uint32_t* r, uint32_t a) { return pvs_busy && a >= r[0] && a <= r[1]; };
        float f;
        memcpy(&f, &v, 4);
        if (i < pvs_insts()) {
            if (used(pvs_code_used, i)) fail("PVS instruction %u replaced under the last draw without VAP_PVS_STATE_FLUSH_REG", i);
            pvs_code[size_t{i} * 4 + k] = v, pvs_code_loaded[i] |= uint8_t(1u << k);
        } else if (i >= cs && i < cs + kPvsConsts) {
            if (used(pvs_const_used, i - cs)) fail("PVS constant %u replaced under the last draw without VAP_PVS_STATE_FLUSH_REG", i - cs);
            pvs_const[(i - cs) * 4 + k] = f, pvs_const_loaded[i - cs] |= uint8_t(1u << k);
        } else if (i >= us && i < us + kPvsClip) {
            pvs_clip[(i - us) * 4 + k] = f, pvs_clip_loaded[i - us] |= uint8_t(1u << k);
        } else {
            fail("PVS vector data to octword %u, outside of the code, constant and clip memories", i);
        }
    }
    // Next octword; the model refuses where the hardware wraps (7.4.11: code at its end, constants at 256 vectors per
    // the model's reading, clip vectors after the point sprite scale)
    void pvs_next() {
        const uint32_t i = ++pvs_index;
        pvs_past = i == pvs_insts() || i == pvs_const_start() + kPvsConsts || i == pvs_clip_start() + kPvsClip - 1;
    }
    // DATA_REG counts dwords; DATA_REG_128 collects whole octwords, written as four dwords to the one register
    // (UNVERIFIED: the doc gives a 128-bit path only, Mesa writes it dword by dword, r300_emit.c:1255-1257)
    void pvs_data(uint32_t v, bool wide) {
        if (!wide) {
            if (pvs_wide) return fail("VAP_PVS_VECTOR_DATA_REG after %u words of a DATA_REG_128 octword", pvs_wide);
            pvs_word(pvs_dword, v);
            if (++pvs_dword == 4) pvs_dword = 0, pvs_next();
            return;
        }
        if (pvs_dword) return fail("VAP_PVS_VECTOR_DATA_REG_128 in the middle of an octword, at word %u", pvs_dword);
        pvs_acc[pvs_wide] = v;
        if (++pvs_wide < 4) return;
        pvs_wide = 0;
        for (uint32_t k = 0; k < 4; ++k) pvs_word(k, pvs_acc[k]);
        pvs_next();
    }

    // 3D_LOAD_VBPNTR (6.2.3.9): VAP_VTX_NUM_ARRAYS, then attributes and addresses of each pair of arrays
    void load_vbpntr(const uint32_t* w, uint32_t n) {
        const uint32_t na = w[0] & 31;
        if (!na || na > 16) return fail("3D_LOAD_VBPNTR: VTX_NUM_ARRAYS %x", w[0]);
        if (n != 1 + na / 2 * 3 + na % 2 * 2) return fail("3D_LOAD_VBPNTR of %u dwords for %u arrays", n, na);
        for (uint32_t i = 0; i < n; ++i) poke(0x20c0 + 4 * i, w[i], true);
    }
    // Indices of a draw: 16-bit ones two to a dword, the first in the low half (6.2.3.6). NUM_VERTICES of them
    // (UNVERIFIED: 7.4.1 says NUM_VERTICES - 1, Mesa sends NUM_VERTICES, r300_render.c:468-484).
    bool indices(uint32_t vf, uint32_t n, const uint32_t* w, size_t words, std::vector<uint32_t>& idx) {
        const bool i32 = vf & 1u << 11;
        const size_t need = i32 ? n : (size_t{n} + 1) / 2;
        if (words != need) return failf("%zu words of indices, %u %u-bit indices take %zu", words, n, i32 ? 32u : 16u, need), false;
        idx.resize(n);
        for (uint32_t i = 0; i < n; ++i) idx[i] = i32 ? w[i] : w[i / 2] >> (16 * (i & 1)) & 0xffff;
        return true;
    }
    // INDX_BUFFER (6.2.3.11): the indices of the waiting 3D_DRAW_INDX_2 from memory to VAP_PORT_IDX0
    void indx_buffer(const uint32_t* w, uint32_t n) {
        if (!indx_wait.on) return fail("INDX_BUFFER without a 3D_DRAW_INDX_2 waiting for it");
        const IndxWait iw = indx_wait;
        indx_wait.on = false;
        if (n != 3) return fail("INDX_BUFFER of %u dwords", n);
        const uint32_t skip = w[0] >> 16 & 7, size = w[2] & 0x7fffff;
        if ((w[0] & 0x1fff) != 0x2040 / 4 || (w[0] & 0x7ff8e000u) || (w[2] >> 23)) return fail("INDX_BUFFER %x, size %x", w[0], w[2]);
        if (!(w[0] >> 31) && size > 16) return fail("INDX_BUFFER of %u dwords without ONE_REG_WR runs past VAP_PORT_IDX15", size);
        const uint64_t at = w[1] & ~3u;
        if ((w[1] & 3) || at < base || at - base + uint64_t{size} * 4 > vram.size() || skip > size)
            return failf("INDX_BUFFER at %x of %u dwords, skipping %u, outside of the memory", w[1], size, skip);
        std::vector<uint32_t> words(size - skip);
        if (!words.empty()) memcpy(words.data(), &vram[static_cast<size_t>(at - base) + skip * 4], words.size() * 4);
        std::vector<uint32_t> idx;
        if (indices(iw.vf, iw.n, words.data(), words.size(), idx)) tcl_run(iw.vf, iw.n, nullptr, 0, idx);
    }

    // A draw with PVS_BYPASS clear: op 0x35 3D_DRAW_IMMD_2, 0x34 3D_DRAW_VBUF_2, 0x36 3D_DRAW_INDX_2 (6.2.3, 7.4.1)
    void tcl_draw(uint32_t op, const uint32_t* p, uint32_t dwords) {
        const uint32_t vf = p[0], prim = vf & 15, walk = vf >> 4 & 3, want = op == 0x35 ? 3 : op == 0x34 ? 2 : 1;
        if (walk != want) return failf("VAP_VF_CNTL %x: PRIM_WALK %u in packet %x", vf, walk, op);
        if ((vf & 0x7c0) || (vf & 1u << 13)) return failf("VAP_VF_CNTL %x: reserved bits or DUAL_INDEX_MODE (not modelled)", vf);
        if ((vf & 1u << 12) && walk != 1) return failf("VAP_VF_CNTL %x: VTX_REUSE_DIS without indices", vf);
        if ((vf & 1u << 14) && !r500()) return failf("VAP_VF_CNTL %x: USE_ALT_NUM_VERTS of the R500", vf);
        const uint32_t n = vf & 1u << 14 ? R(0x2088) & 0xffffff : vf >> 16;
        // quads, quad strips and polygons: the documents give no decomposition or provoking vertex
        if (!prim || (prim > 6 && prim < 12)) return failf("primitive type %u not modelled in TCL mode", prim);
        if (!n || (prim == 4 && n % 3) || (prim == 2 && n % 2) || (prim == 13 && n % 4) || (prim == 14 && n % 2)) return failf("VAP_VF_CNTL %x: %u vertices", vf, n);
        std::vector<uint32_t> idx;
        if (walk == 1) {
            if (dwords == 1) {
                indx_wait = {true, vf, n};
                return;
            }
            if (!indices(vf, n, p + 1, dwords - 1, idx)) return;
        } else if (walk == 2) {
            idx.resize(n);
            for (uint32_t i = 0; i < n; ++i) idx[i] = i;
        }
        tcl_run(vf, n, walk == 3 ? p + 1 : nullptr, dwords - 1, idx);
    }

    // PROG_STREAM_CNTL element (7.4.7): DATA_TYPE 3:0, SKIP_DWORDS 7:4, DST_VEC_LOC 12:8, LAST_VEC 13, SIGNED 14,
    // NORMALIZE 15; the EXT word: swizzles of 3 bits for X to W, WRITE_ENA 15:12; SGN_NORM_METHOD of the element
    struct Psc {
        uint32_t type, size, skip, dst, sgn, norm, method, swz[4], we;
    };
    static uint32_t psc_size(uint32_t type) {
        static constexpr uint8_t kSize[13] = {1, 2, 3, 4, 1, 1, 1, 2, 1, 1, 8, 1, 2};
        return type < 13 ? kSize[type] : 0;
    }
    bool psc_elements(std::vector<Psc>& el, uint32_t& dwords) {
        el.clear(), dwords = 0;
        for (uint32_t i = 0; i < 16; ++i) {
            const uint32_t e = R(0x2150 + i / 2 * 4) >> (i & 1 ? 16 : 0) & 0xffff, x = R(0x21e0 + i / 2 * 4) >> (i & 1 ? 16 : 0) & 0xffff;
            const Psc p{e & 15, psc_size(e & 15), e >> 4 & 15, e >> 8 & 31, e >> 14 & 1, e >> 15 & 1, R(0x21dc) >> (2 * i) & 3,
                        {x & 7, x >> 3 & 7, x >> 6 & 7, x >> 9 & 7}, x >> 12 & 15};
            if (!p.size || p.type == 10) return fail("vertex element %u: data type %u not modelled", i, p.type), false; // FLOAT_8
            if (p.type > 10 && !r500()) return fail("vertex element %u: data type %u, the r3xx reference has none", i, p.type), false;
            if (p.sgn && p.norm && p.method == 3) return fail("vertex element %u: SGN_NORM_METHOD 3", i), false;
            el.push_back(p), dwords += p.size + p.skip;
            if (e & 1u << 13) return true;
        }
        return fail("vertex elements without an end"), false;
    }
    // SE5M10 with bias 15 and denormals (7.4.7); infinity and NaN as IEEE half (UNVERIFIED)
    static double half(uint32_t h) {
        const uint32_t e = h >> 10 & 31, m = h & 1023;
        const double v = e == 31 ? (m ? NAN : INFINITY) : e ? std::ldexp(1 + m / 1024.0, static_cast<int>(e) - 15) : std::ldexp(m / 1024.0, -14);
        return h & 0x8000 ? -v : v;
    }
    // Fixed point of n bits to float per SIGNED, NORMALIZE and the SGN_NORM_METHOD (VAP_PSC_SGN_NORM_CNTL)
    static double psc_fixed(const Psc& p, uint32_t v, uint32_t n) {
        const uint32_t m = (1u << n) - 1;
        v &= m;
        if (!p.sgn) return p.norm ? v / double(m) : v;
        const int32_t s = static_cast<int32_t>(v << (32 - n)) >> (32 - n);
        if (!p.norm) return s;
        if (p.method == 2) return (2.0 * s + 1) / m; // the doc's example (-128 gives -255/255); its formula divides by 2^n
        const double r = s / double(m >> 1);
        return p.method == 1 ? std::max(r, -1.0) : r;
    }
    // Element e from words w to the components of input register in that its write enables select
    bool psc_fetch(const Psc& p, uint32_t e, const uint32_t* w, float* in) {
        double c[4] = {0, 0, 0, 1};
        uint32_t have = 15; // components the data type defines; FLOAT_1-3 leave the others undefined in the doc
        switch (p.type) {
        case 0: case 1: case 2: case 3:
            for (uint32_t k = 0; k < p.size; ++k) {
                float f;
                memcpy(&f, &w[k], 4), c[k] = f;
            }
            have = (1u << p.size) - 1;
            break;
        case 4: for (int k = 0; k < 4; ++k) c[k] = psc_fixed(p, w[0] >> (8 * k), 8); break;
        case 5: for (int k = 0; k < 4; ++k) c[k] = psc_fixed(p, w[0] >> (k == 3 ? 24 : 16 - 8 * k), 8); break; // D3DCOLOR
        case 6: c[0] = psc_fixed(p, w[0], 16), c[1] = psc_fixed(p, w[0] >> 16, 16); break;
        case 7: for (int k = 0; k < 4; ++k) c[k] = psc_fixed(p, w[k / 2] >> (16 * (k & 1)), 16); break;
        case 8: for (int k = 0; k < 3; ++k) c[k] = psc_fixed(p, w[0] >> (10 * k), 10); break;
        case 9: c[0] = psc_fixed(p, w[0], 11), c[1] = psc_fixed(p, w[0] >> 11, 11), c[2] = psc_fixed(p, w[0] >> 22, 10); break;
        case 11: c[0] = half(w[0] & 0xffff), c[1] = half(w[0] >> 16); break;
        default: for (int k = 0; k < 4; ++k) c[k] = half(w[k / 2] >> (16 * (k & 1)) & 0xffff); break;
        }
        for (int k = 0; k < 4; ++k) {
            if (!(p.we >> k & 1)) continue;
            const uint32_t s = p.swz[k];
            if (s > 5) return fail("vertex element %u: reserved swizzle %u", e, s), false;
            if (s < 4 && !(have >> s & 1)) return fail("vertex element %u: a swizzle selects component %u, undefined for its data type", e, s), false;
            in[k] = static_cast<float>(s < 4 ? c[s] : s - 4.0);
        }
        return true;
    }
    // The dwords of vertex `index` from the arrays of VAP_VTX_NUM_ARRAYS / AOS_ATTR / AOS_ADDR (7.2, register reference),
    // in array order; ends: where each array's dwords end
    bool fetch(uint32_t index, std::vector<uint32_t>& words, std::vector<size_t>& ends) {
        const uint32_t lo = R(0x2138) & 0xffffff, hi = R(0x2134) & 0xffffff, na = R(0x20c0) & 31;
        if (index < lo || index > hi) return failf("vertex index %u outside of VAP_VF_MIN_VTX_INDX %u to MAX %u, the fetcher clamps it", index, lo, hi), false;
        // INDEX_OFFSET after the clamps (UNVERIFIED: Mesa programs the clamps without the bias, r300_render.c:101-124)
        const int64_t at_index = int64_t{index} + (r500() ? static_cast<int32_t>(R(0x208c) << 7) >> 7 : 0);
        if (at_index < 0) return failf("vertex index %u with VAP_INDEX_OFFSET %x below 0", index, R(0x208c)), false;
        if (!na || na > 16) return fail("VAP_VTX_NUM_ARRAYS %x", R(0x20c0)), false;
        words.clear(), ends.clear();
        for (uint32_t a = 0; a < na; ++a) {
            const uint32_t attr = R(0x20c4 + a / 2 * 12) >> (a & 1 ? 16 : 0), count = attr & 127, stride = attr >> 8 & 127;
            const uint32_t addr = R(0x20c8 + a / 2 * 12 + (a & 1) * 4);
            const uint64_t at = addr + static_cast<uint64_t>(at_index) * stride * 4, bytes = uint64_t{count} * 4;
            if (addr & 3) return failf("VTX_AOS_ADDR%u %x", a, addr), false;
            if (at < base || at - base + bytes > vram.size()) return failf("vertex %u: array %u at %llx outside of the memory", index, a, (unsigned long long)at), false;
            if (fetch_ok && !fetch_ok(at, bytes)) return failf("vertex %u: array %u at %llx, %u dwords, outside of its buffer", index, a, (unsigned long long)at, count), false;
            if (count && drawn_lo < at + bytes && at < drawn_hi) fail("vertex fetch from memory drawn to while it is in the caches");
            for (uint32_t k = 0; k < count; ++k) {
                uint32_t v;
                memcpy(&v, &vram[static_cast<size_t>(at - base) + k * 4], 4);
                words.push_back(v);
            }
            ends.push_back(words.size());
        }
        return true;
    }

    // What a program uses from its first to its last instruction (absolute addresses; 7.5.9 fields)
    struct PvsUse {
        uint32_t inputs = 0, ivm = 0, ovm = 0, trm = 0, atrm = 0;
        bool rel_const = false;
    };
    bool pvs_scan(uint32_t first, uint32_t last, uint32_t cbase, uint32_t maxc, PvsUse& u) {
        for (uint32_t pc = first; pc <= last; ++pc) {
            const uint32_t* w = &pvs_code[size_t{pc} * 4];
            const uint32_t d = w[0], op = d & 63, type = d >> 8 & 15, off = d >> 13 & 127;
            const bool math = d >> 6 & 1, macro = d >> 7 & 1, rel = (d >> 12 & 1) || (d >> 31);
            if (!(!macro && op == 0) && !rel && (d >> 20 & 15)) {
                if (type == 0) u.trm = std::max(u.trm, off + 1);
                else if (type == 2 || type == 3) u.ovm = std::max(u.ovm, off + 1);
                else if (type == 4) u.atrm = std::max(u.atrm, off + 1);
            }
            const uint32_t ns = math || macro ? 3 : pvssim::vec_srcs(op);
            for (uint32_t k = 0; k < ns; ++k) {
                const pvssim::Src s = pvssim::decode_src(w[1 + k]);
                bool reads = false;
                for (const uint32_t z : s.swz) reads |= z < 4;
                if (!reads) continue;
                if (s.mode) {
                    u.rel_const |= s.type == 2;
                    continue;
                }
                if (s.type == 0) {
                    u.trm = std::max(u.trm, s.offset + 1);
                } else if (s.type == 1) {
                    if (s.offset < 32) u.inputs |= 1u << s.offset;
                    u.ivm = std::max(u.ivm, s.offset + 1);
                } else if (s.type == 3) {
                    u.atrm = std::max(u.atrm, s.offset + 1);
                } else if (s.offset > maxc) {
                    return failf("PVS instruction %u reads constant %u beyond PVS_MAX_CONST_ADDR %u, which reads 0 (7.5.1)", pc, s.offset, maxc), false;
                } else if (pvs_const_loaded[cbase + s.offset] != 15) {
                    return failf("PVS instruction %u reads constant %u (memory %u), which was not uploaded", pc, s.offset, cbase + s.offset), false;
                }
            }
        }
        for (uint32_t c = 0; u.rel_const && c <= maxc; ++c)
            if (pvs_const_loaded[cbase + c] != 15) return failf("relative constant reads, constant %u of 0 to %u not uploaded", c, maxc), false;
        return true;
    }
    // r5xx 7.5.2 with the memory sizes of 7.5.1 (72 vectors before the R500): NUM_SLOTS <= min(10, IVM / inputs,
    // OVM / outputs), NUM_CNTLRS <= min(5, TRM / temporaries, 20 / alternate temporaries); 7.4.2 says 6 controllers
    bool vap_cntl(uint32_t ivm, uint32_t ovm, uint32_t trm, uint32_t atrm) {
        const uint32_t vc = R(0x2080), slots = vc & 15, cntlrs = vc >> 4 & 15, mem = r500() ? 128 : 72;
        const uint32_t ms = std::min({10u, mem / std::max(ivm, 1u), mem / std::max(ovm, 1u)});
        const uint32_t mc = std::min({5u, mem / std::max(trm, 1u), atrm ? 20 / atrm : 5u});
        if (ivm > 32 || trm > 32) return failf("%u input and %u temporary vectors a vertex, 32 at most (7.4.2)", ivm, trm), false;
        if (!slots || slots > ms) return failf("VAP_CNTL %x: PVS_NUM_SLOTS %u, at most %u for %u input and %u output vectors", vc, slots, ms, ivm, ovm), false;
        if (!cntlrs || cntlrs > mc)
            return failf("VAP_CNTL %x: PVS_NUM_CNTLRS %u, at most %u for %u temporaries and %u alternate temporaries", vc, cntlrs, mc, trm, atrm), false;
        if (!(vc >> 8 & 15)) return failf("VAP_CNTL %x: PVS_NUM_FPUS 0", vc), false;
        return true;
    }
    // VAP, GA and SU state of a TCL draw
    void check_tcl_state() {
        const uint32_t vte = R(0x20b0), cl = R(0x221c), cm = R(0x42b8), cc = R(0x4278);
        if (vte & ~0xf3fu) failf("VAP_VTE_CNTL %x", vte);
        if (cl & 3u << 20) failf("VAP_CLIP_CNTL %x: COLOR2/3_IS_TEXTURE not modelled", cl);
        else if (cl & ~(0x3fu | 3u << 14 | 7u << 16)) failf("VAP_CLIP_CNTL %x", cl);
        if (cm & ~7u) failf("SU_CULL_MODE %x", cm);
        for (uint32_t k = 0; k < 8; ++k)
            if ((cc >> (2 * k) & 3) != 1 && (cc >> (2 * k) & 3) != 2) failf("GA_COLOR_CONTROL %x: shading of field %u, the model has flat and Gouraud", cc, k);
        if (cc >> 18) failf("GA_COLOR_CONTROL %x", cc);
        // R5xx flat texture vectors 0-7 (7.4.16): GA_COLOR_CONTROL_PS3 flat (1) or Gouraud (2) for the GA, with
        // VAP_TEX_TO_COLOR_CNTL RGB and ALPHA shade functions for the clipper; both or neither (UNVERIFIED: 1 is flat)
        if (r500()) {
            const uint32_t ps3 = R(0x4258), t2c = R(0x2218);
            if (ps3 >> 16) failf("GA_COLOR_CONTROL_PS3 %x: textures 8-10 or colour overrides not modelled", ps3);
            for (uint32_t k = 0; k < 8; ++k) {
                const uint32_t sh = ps3 >> 2 * k & 3, fn = t2c >> 4 * k & 15;
                if (sh != 1 && sh != 2) failf("GA_COLOR_CONTROL_PS3 %x: shading %u of texture %u", ps3, sh, k);
                else if (fn != (sh == 1 ? 3u : 0u)) failf("VAP_TEX_TO_COLOR_CNTL %x: texture %u against GA shading %u not modelled", t2c, k, sh);
            }
        }
        // GA_POLY_MODE: POLY_MODE 1:0 (2, 3 reserved), FRONT_PTYPE 6:4, BACK_PTYPE 9:7 (3-7 reserved)
        const uint32_t pm = R(0x4288);
        if ((pm & ~0x3f3u) || (pm & 3) > 1 || ((pm & 3) && ((pm >> 4 & 7) > 2 || (pm >> 7 & 7) > 2))) failf("GA_POLY_MODE %x", pm);
        if (R(0x42b4) & ~7u) failf("SU_POLY_OFFSET_ENABLE %x", R(0x42b4));
        if (R(0x4234) >> (r500() ? 19 : 18)) failf("GA_LINE_CNTL %x", R(0x4234)); // SORT 18 on the R520 and up
        if ((R(0x4238) & 3) == 3) failf("GA_LINE_STIPPLE_CONFIG %x: LINE_RESET 3", R(0x4238));
        // GB_ENABLE: point and line stuffing, sources 0 replicate, 1 (S,T), 2 (S,T,R); 7.4.5: a stuffed set has no VAP output
        const uint32_t gb = R(0x4008), f1 = R(0x2094);
        if (gb & 0xfffcu) failf("GB_ENABLE %x: triangle stuffing (polygon stipple), STENCIL_AUTO or reserved bits not modelled", gb);
        for (uint32_t k = 0; k < 8; ++k) {
            const uint32_t src = gb >> (16 + 2 * k) & 3;
            if (src == 3) failf("GB_ENABLE %x: TEX%u_SOURCE 3", gb, k);
            else if (src && (f1 >> (3 * k) & 7)) failf("GB_ENABLE %x: TEX%u_SOURCE stuffs a set VAP_OUT_VTX_FMT_1 has", gb, k);
        }
    }

    // Planes as (a, b, c, d): inside where a x + b y + c z + d w >= 0
    struct ClipSetup {
        bool on = false;
        std::vector<Vec4> clip, discard, ucp; // clip: the six frustum planes first; ucp: the enabled user planes
    };
    // The frustum per DX_CLIP_SPACE_DEF with the guard band of VAP_GB_*_CLIP_ADJ for clipping and of *_DISC_ADJ for
    // discarding whole triangles, and the user planes of VAP_CLIP_CNTL from the clip vectors. Where the hardware clips
    // a triangle that leaves the band is not documented: the model clips at the band (UNVERIFIED, Mesa's guard band is a
    // distance in clip space, r300_state.c:95-118); user planes keep a dot (plane, position) >= 0 (UNVERIFIED, Mesa
    // loads gallium's clip-space planes as they are, r300_state.c:846-852).
    bool clip_setup(ClipSetup& cs) {
        const uint32_t cl = R(0x221c), vte = R(0x20b0);
        cs = {};
        cs.on = !(cl & 1u << 16);
        if (!cs.on) return true;
        if ((vte & 0x700) != 0x400) return failf("clipping with VAP_VTE_CNTL %x: the model clips homogeneous positions only", vte), false;
        const double gv = Rf(0x2220), dv = Rf(0x2224), gh = Rf(0x2228), dh = Rf(0x222c);
        for (const double g : {gv, dv, gh, dh})
            if (!(g >= 1.0) || !std::isfinite(g)) return failf("guard band VAP_GB_* %g %g %g %g: below 1.0, which is no guard band", gv, dv, gh, dh), false;
        cs.clip = {{{-1, 0, 0, gh}}, {{1, 0, 0, gh}}, {{0, -1, 0, gv}}, {{0, 1, 0, gv}}};
        cs.discard = {{{-1, 0, 0, dh}}, {{1, 0, 0, dh}}, {{0, -1, 0, dv}}, {{0, 1, 0, dv}}};
        const Vec4 far{{0, 0, -1, 1}}, near = R(0x2080) & 1u << 22 ? Vec4{{0, 0, 1, 0}} : Vec4{{0, 0, 1, 1}};
        for (std::vector<Vec4>* l : {&cs.clip, &cs.discard}) l->push_back(far), l->push_back(near);
        for (uint32_t k = 0; k < 6; ++k) {
            if (!(cl >> k & 1)) continue;
            if (pvs_clip_loaded[k] != 15) return fail("user clip plane %u enabled, it was not uploaded", k), false;
            const Vec4 p{{pvs_clip[k * 4], pvs_clip[k * 4 + 1], pvs_clip[k * 4 + 2], pvs_clip[k * 4 + 3]}};
            cs.discard.push_back(p), cs.ucp.push_back(p);
            if (!(cl & 1u << 17)) cs.clip.push_back(p); // UCP_CULL_ONLY_ENA
        }
        return true;
    }
    static double plane(const Vec4& p, const Vtx& v) { return p.v[0] * v.x + p.v[1] * v.y + p.v[2] * v.z + p.v[3] * v.w; }
    static Vtx lerp(const Vtx& a, const Vtx& b, double t) {
        auto l = [t](double x, double y) { return x + (y - x) * t; };
        Vtx r{l(a.x, b.x), l(a.y, b.y), l(a.z, b.z), l(a.w, b.w), {}, {}, l(a.psize, b.psize)};
        for (int k = 0; k < 4; ++k)
            for (int c = 0; c < 4; ++c) r.col[k].v[c] = l(a.col[k].v[c], b.col[k].v[c]);
        for (int k = 0; k < 8; ++k)
            for (int c = 0; c < 4; ++c) r.tex[k].v[c] = l(a.tex[k].v[c], b.tex[k].v[c]);
        return r;
    }
    // Sutherland-Hodgman against one plane, interpolated from the inside vertex so shared edges get the same point. f: the
    // edge flag of the edge from each vertex (7.4.3): fragments of an edge keep its flag, edges along the plane get boundary.
    static void clip_poly(std::vector<Vtx>& p, std::vector<uint8_t>& f, const Vec4& pl, bool boundary) {
        std::vector<Vtx> o;
        std::vector<uint8_t> of;
        for (size_t i = 0; i < p.size(); ++i) {
            const Vtx &a = p[i], &b = p[(i + 1) % p.size()];
            const double da = plane(pl, a), db = plane(pl, b);
            if (da >= 0) o.push_back(a), of.push_back(f[i]);
            if ((da >= 0) != (db >= 0))
                o.push_back(da >= 0 ? lerp(a, b, da / (da - db)) : lerp(b, a, db / (db - da))), of.push_back(da >= 0 ? boundary : f[i]);
        }
        p.swap(o), f.swap(of);
    }
    // VAP_VTE_CNTL (register reference, 7.4.17): 1/W0, perspective divide, viewport scale and offset; then subpixels as
    // the bypass path has them. w becomes 1/W0, the weight of perspective-correct interpolation.
    bool vte(Vtx& v) {
        const uint32_t c = R(0x20b0);
        const double rw = c & 1u << 10 ? 1 / v.w : v.w;
        double x = c & 1u << 8 ? v.x : v.x * rw, y = c & 1u << 8 ? v.y : v.y * rw, z = c & 1u << 9 ? v.z : v.z * rw;
        if (c & 1) x *= Rf(0x2098);
        if (c & 2) x += Rf(0x209c);
        if (c & 4) y *= Rf(0x20a0);
        if (c & 8) y += Rf(0x20a4);
        if (c & 16) z *= Rf(0x20a8);
        if (c & 32) z += Rf(0x20ac);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(rw))
            return failf("vertex after the viewport transform (%g %g %g, 1/w %g) not finite", x, y, z, rw), false;
        const double sub = R(0x4018) & 1u << 16 ? 16 : 12;
        auto snap = [&](double t) { return (R(0x428c) & 3 ? std::floor(t * sub + 0.5) : std::floor(t * sub)) / sub; };
        v.x = snap(x), v.y = snap(y), v.z = z, v.w = rw;
        return true;
    }
    // SU_CULL_MODE: FACE XOR the sign of the cross product gives the facing. The doc has no formula for the cross
    // product: the model takes the one of its rasterizer, positive with FACE 0 for front (UNVERIFIED). Zero area is front.
    bool back_facing(double area) const { return area != 0 && (area > 0) == ((R(0x42b8) & 4) != 0); }
    bool culled(double area) const {
        const uint32_t m = R(0x42b8);
        return area != 0 && (back_facing(area) ? m & 2 : m & 1);
    }
    static double area(const Vtx* t) { return (t[1].x - t[0].x) * (t[2].y - t[0].y) - (t[1].y - t[0].y) * (t[2].x - t[0].x); }
    // Two-sided colours (7.5.1): back faces take colours 2/3 for 0/1, always when present, the RS gets 0 and 1 (UNVERIFIED,
    // the doc names no enable; Mesa r300_state_derived.c:362-385 leaves 2/3 out when it wants no selection)
    void two_sided(Vtx& v, bool back) const {
        for (uint32_t k = 0; back && k < 2 && k + 2 < ga_vcol; ++k) v.col[k] = v.col[k + 2];
    }
    // SU_POLY_OFFSET_*: scale * slope per subpixel + offset in the 0 to 2^24-1 range, as a 0-1 depth change; face 2 a
    // parallelogram (PARA with FRONT_ENABLE). Slope max(|dz/dx|, |dz/dy|) (UNVERIFIED, no formula in the doc; GL 2.1 3.5.5)
    double poly_offset(const Vtx* t, int face) const {
        static constexpr double kZRange = 16777215.0;
        const uint32_t en = R(0x42b4), at = face == 1 ? 0x42ac : 0x42a4;
        if (face == 2 ? (en & 5) != 5 : !(en >> face & 1)) return 0;
        const double a = area(t);
        double m = 0;
        if (a != 0) {
            const double dzdx = ((t[1].z - t[0].z) * (t[2].y - t[0].y) - (t[2].z - t[0].z) * (t[1].y - t[0].y)) / a;
            const double dzdy = ((t[2].z - t[0].z) * (t[1].x - t[0].x) - (t[1].z - t[0].z) * (t[2].x - t[0].x)) / a;
            m = std::max(std::fabs(dzdx), std::fabs(dzdy)) * kZRange / sub();
        }
        return (Rf(at) * m + Rf(at + 4)) / kZRange;
    }
    // GB_ENABLE stuffing (10.7.1-10.7.5) of corners q, st their (S, T): source 1 (S, T) of points with POINT_STUFF;
    // source 2 (S, T, 0) of points, (S, T, 1) of lines, S and T 0 without POINT_STUFF / LINE_STUFF
    bool ga_stuff(Vtx* q, bool line, const double (*st)[2]) {
        const uint32_t gb = R(0x4008);
        const bool on = gb >> (line ? 1 : 0) & 1;
        for (uint32_t k = 0; k < 8; ++k) {
            const uint32_t src = gb >> (16 + 2 * k) & 3;
            if (!src) continue;
            if (src == 1 && (line || !on))
                return failf("GB_ENABLE %x: TEX%u_SOURCE (S,T) on %s, the doc gives no values", gb, k, line ? "lines" : "points without POINT_STUFF_ENABLE"), false;
            for (int i = 0; i < 4; ++i) q[i].tex[k] = {{on ? st[i][0] : 0, on ? st[i][1] : 0, line ? 1.0 : 0.0, 1}};
        }
        return true;
    }
    // Subpixels of a float as the GA takes geometry, GA_ROUND_MODE.GEOMETRY_ROUND (UNVERIFIED for the point size output)
    double ga_fixed(double v) const { return R(0x428c) & 3 ? std::floor(v + 0.5) : std::floor(v); }
    // GA point (10.7.1): GA_POINT_SIZE half height 15:0, half width 31:16 in subpixels, or PT_SIZE_PRESENT x as a diameter
    // in pixels to a radius clamped to GA_POINT_MINMAX (UNVERIFIED unit, Mesa r300_vs.c:39-40 and r300_state.c:1500-1516).
    // V0 LLC (min x, max y), V1, V2 URC, V3 (UNVERIFIED y direction, Mesa r300_render.c:1296-1300); zoff of poly mode.
    void ga_point(const Vtx& c, const double* zoff) {
        double hw, hh;
        if (R(0x2090) >> 16 & 1) {
            const uint32_t mm = R(0x4230), lo = mm & 0xffff, hi = mm >> 16;
            if (std::isnan(c.psize) && tcl_strict_outputs) return fail("point size output never written");
            if (lo > hi) return fail("GA_POINT_MINMAX %x: MIN_SIZE above MAX_SIZE", mm);
            const double r = std::isnan(c.psize) ? lo : std::clamp(ga_fixed(c.psize * sub() / 2), double(lo), double(hi));
            hw = hh = r / sub();
        } else {
            hh = (R(0x421c) & 0xffff) / sub(), hw = (R(0x421c) >> 16) / sub();
        }
        Vtx q[4] = {c, c, c, c};
        static constexpr int kX[4] = {-1, 1, 1, -1}, kY[4] = {1, 1, -1, -1};
        for (int i = 0; i < 4; ++i) q[i].x = c.x + kX[i] * hw, q[i].y = c.y + kY[i] * hh;
        const double s0 = Rf(0x4200), t0 = Rf(0x4204), s1 = Rf(0x4208), t1 = Rf(0x420c);
        const double st[4][2] = {{s0, t0}, {s1, t0}, {s1, t1}, {s0, t1}};
        if (!ga_stuff(q, false, st)) return;
        const double dz = zoff ? *zoff : poly_offset(q, 2);
        for (Vtx& v : q) v.z += dz;
        if (ga_tap && !ga_tap(q, 4, 0)) return;
        ++ga_points;
        raster(q, 4, R(0x43a8) >> 5 & 31);
    }
    // GA line a to b: half width o in subpixels along the ends, END_TYPE 0 in x, 1 in y, 2 in y if |dx| >= |dy| else x, 3
    // perpendicular; V0 a - o, V1 a + o, V2 b + o, V3 b - o. S from LINE_S0 at V0 to S1 at V2, across; T the accumulator in
    // subpixels of the major axis times STIPPLE_SCALE, reset to 0 (UNVERIFIED: shape, tie, S direction, length, reset value).
    void ga_line(Vtx a, Vtx b, const double* zoff) {
        const uint32_t lc = R(0x4234), sc = R(0x4238);
        if ((lc >> 18 & 1) && (b.x < a.x || (b.x == a.x && b.y < a.y))) std::swap(a, b); // SORT (R520+)
        const double dx = b.x - a.x, dy = b.y - a.y, hw = (lc & 0xffff) / sub(), len = std::hypot(dx, dy);
        const uint32_t et = lc >> 16 & 3;
        double ox = 0, oy = 0;
        if (et == 3) ox = len ? -dy / len * hw : 0, oy = len ? dx / len * hw : 0;
        else if (et == 0 || (et == 2 && std::fabs(dx) < std::fabs(dy))) ox = hw;
        else oy = hw;
        Vtx q[4] = {a, a, b, b};
        static constexpr int kSide[4] = {-1, 1, 1, -1};
        for (int i = 0; i < 4; ++i) q[i].x += kSide[i] * ox, q[i].y += kSide[i] * oy;
        if ((sc & 3) == 1) reg[0x4260 / 4] = 0;
        float scale;
        const uint32_t sb = sc & ~3u;
        memcpy(&scale, &sb, 4);
        const uint32_t acc = R(0x4260) & 0xffffff, steps = static_cast<uint32_t>(std::lround(std::max(std::fabs(dx), std::fabs(dy)) * sub()));
        const double ta = acc * double(scale), tb = (double(acc) + steps) * double(scale), ls0 = Rf(0x4264), ls1 = Rf(0x4268);
        reg[0x4260 / 4] = (acc + steps) & 0xffffff;
        const double st[4][2] = {{ls0, ta}, {ls1, ta}, {ls1, tb}, {ls0, tb}};
        if (!ga_stuff(q, true, st)) return;
        const double dz = zoff ? *zoff : poly_offset(q, 2);
        for (Vtx& v : q) v.z += dz;
        if (ga_tap && !ga_tap(q, 4, 1)) return;
        ++ga_lines;
        // ER_LINE_LR, RL, TB, BT by the direction of the major axis (UNVERIFIED: the doc does not say how lines classify)
        const uint32_t ers = std::fabs(dx) >= std::fabs(dy) ? (dx > 0 ? 10 : 15) : (dy > 0 ? 20 : 25);
        raster(q, 4, R(0x43a8) >> ers & 31);
    }
    // A filled triangle after facing: colours, offset, the test's tap, the rasterizer
    void fill_triangle(const Vtx* t, bool back) {
        Vtx q[3] = {t[0], t[1], t[2]};
        if (R(0x4008) & 0xffff0000u) return fail("GB_ENABLE %x: stuffed texture coordinates of triangles not modelled", R(0x4008));
        for (Vtx& v : q) two_sided(v, back);
        const double dz = poly_offset(q, back ? 1 : 0);
        for (Vtx& v : q) v.z += dz;
        if (tcl_tap && !tcl_tap(q)) return;
        triangle(q);
    }
    // A triangle: clipping with edge flags, VTE, filled, or with GA_POLY_MODE the FRONT/BACK_PTYPE of the clipped polygon's
    // facing: points and lines of set edge flags with its colours and offset, front with PARA (UNVERIFIED beyond 7.4.3;
    // GL 2.1 3.5.4-3.5.5, Mesa r300_state.c:1537-1543 enables FRONT/BACK offset for point and line mode)
    void tcl_triangle(const Vtx* in, const ClipSetup& cs, const uint8_t* edges = nullptr) {
        std::vector<Vtx> poly(in, in + 3);
        std::vector<uint8_t> flag(3, 1); // 7.4.3: all three set for triangles, the exterior ones of quads and polygons
        if (edges) flag.assign(edges, edges + 3);
        if (cs.on) {
            for (const Vec4& p : cs.discard)
                if (plane(p, poly[0]) < 0 && plane(p, poly[1]) < 0 && plane(p, poly[2]) < 0) {
                    ++tcl_culled;
                    return;
                }
            bool clipped = false;
            for (size_t k = 0; k < cs.clip.size() && poly.size() >= 3; ++k) {
                bool out = false;
                for (const Vtx& v : poly) out |= plane(cs.clip[k], v) < 0;
                if (out) clip_poly(poly, flag, cs.clip[k], R(0x221c) >> 18 & 1), clipped = true;
            }
            tcl_clipped += clipped;
        }
        if (poly.size() < 3) return;
        for (Vtx& v : poly)
            if (!vte(v)) return;
        const uint32_t pm = R(0x4288);
        if (!(pm & 3)) {
            for (size_t i = 1; i + 1 < poly.size(); ++i) {
                const Vtx t[3] = {poly[0], poly[i], poly[i + 1]};
                const double a = area(t);
                if (culled(a)) {
                    ++tcl_culled;
                    continue;
                }
                fill_triangle(t, back_facing(a));
            }
            return;
        }
        double a = 0;
        for (size_t i = 0; i < poly.size(); ++i) {
            const Vtx &p = poly[i], &q = poly[(i + 1) % poly.size()];
            a += p.x * q.y - q.x * p.y;
        }
        if (culled(a)) {
            ++tcl_culled;
            return;
        }
        const bool back = back_facing(a);
        const uint32_t type = back ? pm >> 7 & 7 : pm >> 4 & 7;
        if (type == 2) {
            for (size_t i = 1; i + 1 < poly.size(); ++i) {
                const Vtx t[3] = {poly[0], poly[i], poly[i + 1]};
                fill_triangle(t, back);
            }
            return;
        }
        size_t pi = 1;
        for (; pi + 2 < poly.size(); ++pi) {
            const Vtx t[3] = {poly[0], poly[pi], poly[pi + 1]};
            if (area(t) != 0) break;
        }
        const Vtx pt[3] = {poly[0], poly[pi], poly[pi + 1]};
        const double dz = poly_offset(pt, R(0x42b4) & 4 ? 2 : back ? 1 : 0);
        for (Vtx& v : poly) two_sided(v, back);
        quad_back = back;
        for (size_t i = 0; i < poly.size(); ++i) {
            if (!flag[i]) continue;
            if (type == 1) ga_line(poly[i], poly[(i + 1) % poly.size()], &dz);
            else ga_point(poly[i], &dz);
        }
    }
    // A point: culled by its centre against the clip band frustum (UNVERIFIED) and user planes (PS_UCP_MODE 0); modes 1-3
    // need the point sprite vector of the clip memory, not modelled
    void tcl_point(Vtx v, const ClipSetup& cs) {
        if (cs.on) {
            if (!cs.ucp.empty() && (R(0x221c) >> 14 & 3)) return failf("VAP_CLIP_CNTL %x: points with user planes in PS_UCP_MODE %u not modelled", R(0x221c), R(0x221c) >> 14 & 3);
            bool out = false;
            for (size_t k = 0; k < 6; ++k) out |= plane(cs.clip[k], v) < 0;
            for (const Vec4& p : cs.ucp) out |= plane(p, v) < 0;
            if (out) {
                ++tcl_culled;
                return;
            }
        }
        quad_back = false;
        if (vte(v)) ga_point(v, nullptr);
    }
    // A line: discarded with both ends outside a discard plane, else clipped at each clip plane from the inside end
    void tcl_line(Vtx a, Vtx b, const ClipSetup& cs) {
        quad_back = false;
        if (cs.on) {
            for (const Vec4& p : cs.discard)
                if (plane(p, a) < 0 && plane(p, b) < 0) {
                    ++tcl_culled;
                    return;
                }
            bool clipped = false;
            for (const Vec4& p : cs.clip) {
                const double da = plane(p, a), db = plane(p, b);
                if (da < 0 && db < 0) {
                    ++tcl_culled;
                    return;
                }
                if (da < 0) a = lerp(b, a, db / (db - da)), clipped = true;
                else if (db < 0) b = lerp(a, b, da / (da - db)), clipped = true;
            }
            tcl_clipped += clipped;
        }
        if (vte(a) && vte(b)) ga_line(a, b, nullptr);
    }

    // Vertices of a TCL draw: imm the data of 3D_DRAW_IMMD_2 (words dwords), else idx the indices into the arrays
    void tcl_run(uint32_t vf, uint32_t n, const uint32_t* imm, size_t words_in, const std::vector<uint32_t>& idx) {
        if (R(0x2080) & 1u << 17) return; // VAP_NO_RENDER
        if (dirty_2d) fail("3D draw while the 2D cache is dirty");
        for (const Surface& s : surf)
            if (s.mapped) return fail("3D draw with a mapped surface at %x", s.lower);
        if (pvs_wide) return fail("draw after %u words of a DATA_REG_128 octword", pvs_wide);
        if (R(0x2140) & 3) return fail("VAP_CNTL_STATUS %x: VC_SWAP not modelled", R(0x2140));
        pvs_mem();
        std::vector<Psc> el;
        uint32_t size = 0, in_mask[32] = {}, ivm = 0;
        if (!psc_elements(el, size)) return;
        for (const Psc& e : el) in_mask[e.dst] |= e.we, ivm = std::max(ivm, e.dst + 1);
        if (imm && (size != (R(0x20b4) & 127) || words_in != size_t{n} * size))
            return failf("vertex elements of %u dwords, VAP_VTX_SIZE %u, %zu dwords for %u vertices", size, R(0x20b4) & 127, words_in, n);
        // the program (7.5): code range, constants, inputs
        const uint32_t c0 = R(0x22d0), c1 = R(0x22d8), cc = R(0x22d4);
        const uint32_t first = c0 & 0x3ff, last = c0 >> 20 & 0x3ff, cbase = cc & 0xff, maxc = cc >> 16 & 0xff;
        if (last >= pvs_insts() || first > last || (c0 >> 30) || (c1 >> 10) || (cc & 0xff00ff00u))
            return failf("VAP_PVS_CODE_CNTL_0 %x, _1 %x, CONST_CNTL %x", c0, c1, cc);
        for (uint32_t pc = first; pc <= last; ++pc)
            if (pvs_code_loaded[pc] != 15) return failf("the draw runs PVS instruction %u, which was not uploaded", pc);
        if (cbase + maxc >= kPvsConsts) return failf("VAP_PVS_CONST_CNTL %x: constants beyond the %u of the memory", cc, kPvsConsts);
        PvsUse use;
        if (!pvs_scan(first, last, cbase, maxc, use)) return;
        for (uint32_t r = 0; r < 32; ++r)
            if ((use.inputs >> r & 1) && !in_mask[r]) return failf("the program reads input %u, which no vertex element writes", r);
        // outputs (7.4.5, 7.5.1): position, point size, colours, texture coordinates, each a vector in this order
        const uint32_t f0 = R(0x2090), f1 = R(0x2094);
        if (!(f0 & 1) || (f0 & ~0x1001fu) || (f1 >> 24)) return failf("VAP_OUT_VTX_FMT_0 %x, _1 %x", f0, f1);
        uint32_t vcol = 0;
        while (vcol < 4 && (f0 >> (1 + vcol) & 1)) ++vcol;
        if (f0 >> (1 + vcol) & 15) return failf("VAP_OUT_VTX_FMT_0 %x: colours not from 0 up, not modelled", f0);
        const bool psize = f0 >> 16 & 1;
        uint32_t vec = psize ? 2 : 1, col_vec[4] = {}, tex_vec[8] = {};
        for (uint32_t k = 0; k < vcol; ++k) col_vec[k] = vec++;
        ntex = 0;
        for (uint32_t k = 0; k < 8; ++k) {
            tex_comps[k] = f1 >> (3 * k) & 7;
            if (tex_comps[k] > 4) return failf("VAP_OUT_VTX_FMT_1 %x", f1);
            if (tex_comps[k]) tex_vec[k] = vec++, ntex = k + 1;
        }
        if (use.ovm > vec) return failf("the program writes output vector %u, VAP_OUT_VTX_FMT_0/1 have %u", use.ovm - 1, vec);
        if (!vap_cntl(std::max(ivm, use.ivm), std::max(use.ovm, vec), use.trm, use.atrm)) return;
        check_state(true);
        ClipSetup cs;
        if (!clip_setup(cs)) return;
        // each vertex through the PVS
        std::vector<uint32_t> code(pvs_code), words;
        std::vector<float> consts(pvs_const.begin() + cbase * 4, pvs_const.begin() + (cbase + maxc + 1) * 4);
        std::vector<size_t> ends;
        std::vector<Vtx> cv(n);
        for (uint32_t i = 0; i < n; ++i) {
            if (imm) words.assign(imm + size_t{i} * size, imm + size_t{i + 1} * size), ends.assign(1, size);
            else if (!fetch(idx[i], words, ends)) return;
            float in[32][4];
            for (auto& r : in) std::fill(std::begin(r), std::end(r), NAN); // components no element writes
            size_t at = 0;
            for (size_t e = 0; e < el.size(); ++e) {
                size_t part = 0;
                while (part < ends.size() && ends[part] <= at) ++part;
                if (part == ends.size() || at + el[e].size > ends[part])
                    return failf("vertex element %zu at dword %zu runs past its array (the vertex has %zu dwords)", e, at, words.size());
                if (!psc_fetch(el[e], static_cast<uint32_t>(e), &words[at], in[el[e].dst])) return;
                at += el[e].size + el[e].skip;
            }
            if (at != words.size()) return failf("vertex elements take %zu dwords, the vertex has %zu", at, words.size());
            pvssim::Machine m;
            m.r500 = r500(), m.code.swap(code), m.consts.swap(consts), m.code_cntl0 = c0, m.code_cntl1 = c1, m.fc_opc = R(0x22dc);
            for (uint32_t k = 0; k < 16; ++k) {
                if (r500()) m.fc_addr[k] = R(0x2500 + 8 * k), m.fc_uw[k] = R(0x2504 + 8 * k);
                else m.fc_addr[k] = R(0x2230 + 4 * k);
                m.fc_loop_index[k] = R(0x2290 + 4 * k);
            }
            memcpy(m.in, in, sizeof(in));
            const bool ok = m.run();
            m.code.swap(code), m.consts.swap(consts);
            if (!ok) return failf("vertex shader, vertex %u: %s", i, m.err.c_str());
            Vtx& o = cv[i];
            o = Vtx{m.out[0][0], m.out[0][1], m.out[0][2], m.out[0][3], {}, {}, psize ? m.out[1][0] : 0};
            if (!std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.z) || !std::isfinite(o.w))
                return failf("vertex %u: position (%g %g %g %g) not finite or not written", i, o.x, o.y, o.z, o.w);
            for (uint32_t k = 0; k < 4; ++k)
                for (uint32_t c = 0; c < 4; ++c) {
                    if (k < vcol) o.col[k].v[c] = m.out[col_vec[k]][c];
                    if (k < vcol && tcl_strict_outputs && std::isnan(o.col[k].v[c])) return failf("vertex %u: colour %u component %u never written", i, k, c);
                }
            for (uint32_t k = 0; k < 8; ++k)
                for (uint32_t c = 0; c < 4 && tex_comps[k]; ++c) {
                    o.tex[k].v[c] = m.out[tex_vec[k]][c];
                    if (c < tex_comps[k] && tcl_strict_outputs && std::isnan(o.tex[k].v[c])) return failf("vertex %u: texture coordinate %u component %u never written", i, k, c);
                }
            ++tcl_vertices;
        }
        // the GA: colours 0 and 1 after two-sided selection, stuffed texture coordinates in the RS input (10.7.5)
        ga_vcol = vcol, ncol = std::min(vcol, 2u);
        for (uint32_t k = 0; k < 8; ++k)
            if (const uint32_t src = R(0x4008) >> (16 + 2 * k) & 3) tex_comps[k] = src == 1 ? 2 : 3, ntex = std::max(ntex, k + 1);
        if (!draw_setup()) return;
        // primitives (VAP_VF_CNTL.PRIM_TYPE): the provoking vertex counts in the order the vertices came, odd strip
        // triangles turn for the winding (UNVERIFIED: the doc has no order; Mesa's choice of FIRST, SECOND and LAST for
        // GL's provoking vertices, r300_render.c:63-97, fits it). Lines: FIRST the first end, the others the second
        // (UNVERIFIED for THIRD); a loop closes from the last vertex to the first.
        const uint32_t prim = vf & 15, color = R(0x4278), pv = std::min(color >> 16 & 3, 2u);
        const uint32_t ps3 = r500() ? R(0x4258) : 0xaaaau;
        auto flat = [&](Vtx* v, uint32_t nv, const Vtx& p) {
            for (uint32_t i = 0; i < nv; ++i) {
                for (uint32_t k = 0; k < vcol; ++k)
                    for (uint32_t c = 0; c < 4; ++c)
                        if ((color >> (4 * k + (c == 3 ? 2 : 0)) & 3) == 1) v[i].col[k].v[c] = p.col[k].v[c];
                for (uint32_t k = 0; k < 8; ++k)
                    if ((ps3 >> 2 * k & 3) == 1) v[i].tex[k] = p.tex[k];
            }
        };
        if ((R(0x4238) & 3) == 2) reg[0x4260 / 4] = 0; // stipple reset per packet
        if (prim == 1) {
            for (uint32_t i = 0; i < n; ++i) tcl_point(cv[i], cs);
        } else if (prim == 2 || prim == 3 || prim == 12) {
            const uint32_t lines = prim == 2 ? n / 2 : prim == 3 ? n - 1 : n >= 2 ? n : 0;
            for (uint32_t l = 0; l < lines; ++l) {
                Vtx e[2] = {cv[prim == 2 ? 2 * l : l], cv[prim == 2 ? 2 * l + 1 : (l + 1) % n]};
                flat(e, 2, e[pv ? 1 : 0]);
                tcl_line(e[0], e[1], cs);
            }
        } else if (prim >= 13) {
            // quads, quad strips, polygons (VAP_VF_CNTL PRIM_TYPE 13-15): fans from the first vertex of each polygon with
            // the edge flags of its exterior edges (7.4.3; UNVERIFIED: the split is not documented). Provoking vertex
            // only LAST: a quad's fourth vertex in the order sent, a polygon's first (UNVERIFIED, Mesa r300_render.c:66-79)
            if ((color >> 16 & 3) != 3) return failf("GA_COLOR_CONTROL %x: provoking vertex of quads and polygons other than LAST not modelled", color);
            auto polygon = [&](const uint32_t* s, uint32_t nv, uint32_t prov) {
                for (uint32_t i = 1; i + 1 < nv; ++i) {
                    Vtx tri[3] = {cv[s[0]], cv[s[i]], cv[s[i + 1]]};
                    const uint8_t e[3] = {static_cast<uint8_t>(i == 1), 1, static_cast<uint8_t>(i + 2 == nv)};
                    flat(tri, 3, cv[prov]);
                    tcl_triangle(tri, cs, e);
                }
            };
            if (prim == 13)
                for (uint32_t q = 0; q + 4 <= n; q += 4) {
                    const uint32_t s[4] = {q, q + 1, q + 2, q + 3};
                    polygon(s, 4, q + 3);
                }
            else if (prim == 14)
                for (uint32_t q = 0; q + 4 <= n; q += 2) {
                    const uint32_t s[4] = {q, q + 1, q + 3, q + 2};
                    polygon(s, 4, q + 3);
                }
            else if (n >= 3) {
                std::vector<uint32_t> s(n);
                for (uint32_t i = 0; i < n; ++i) s[i] = i;
                polygon(s.data(), n, 0);
            }
        } else {
            const uint32_t tris = prim == 4 ? n / 3 : n >= 3 ? n - 2 : 0;
            for (uint32_t t = 0; t < tris; ++t) {
                const uint32_t s[3] = {prim == 4 ? 3 * t : prim == 6 ? t : 0, prim == 4 ? 3 * t + 1 : t + 1, prim == 4 ? 3 * t + 2 : t + 2};
                Vtx tri[3] = {cv[s[0]], cv[s[1]], cv[s[2]]};
                flat(tri, 3, cv[s[pv]]);
                if (prim == 6 && (t & 1)) std::swap(tri[0], tri[1]);
                tcl_triangle(tri, cs);
            }
        }
        pvs_busy = true;
        pvs_code_used[0] = first, pvs_code_used[1] = last, pvs_const_used[0] = cbase, pvs_const_used[1] = cbase + maxc;
    }

    // --- fragments ---
    static bool compare_gl(uint32_t f, double a, double b) { // never, less, equal, lequal, greater, notequal, gequal, always
        switch (f & 7) {
        case 0: return false;
        case 1: return a < b;
        case 2: return a == b;
        case 3: return a <= b;
        case 4: return a > b;
        case 5: return a != b;
        case 6: return a >= b;
        default: return true;
        }
    }
    static bool compare_zs(uint32_t f, double a, double b) { // never, less, lequal, equal, gequal, greater, notequal, always
        static constexpr uint8_t kGl[8] = {0, 1, 3, 2, 6, 4, 5, 7};
        return compare_gl(kGl[f & 7], a, b);
    }
    static uint32_t stencil_op(uint32_t op, uint32_t s, uint32_t ref) {
        switch (op & 7) {
        case 1: return 0;
        case 2: return ref;
        case 3: return std::min(s + 1, 255u);
        case 4: return s ? s - 1 : 0;
        case 5: return ~s & 255;
        case 6: return (s + 1) & 255;
        case 7: return (s - 1) & 255;
        default: return s;
        }
    }
    // Resolve mode (r5xx 10.8.2): a pixel drawn (all its samples at the centre, no depth) takes the mean of red, green
    // and blue of its samples and the alpha of sample 0 into the resolve buffer, tiled as RB3D_COLORPITCH0 says
    void resolve(int x, int y, uint32_t sample) {
        const uint32_t ns = aa_samples(), cp = R(0x4e38), rp = R(0x4e84);
        if (ns == 1 || (R(0x4f00) & 3) || (cp >> 21 & 15) != 6 || (rp & ~0x3ffeu) || (R(0x4e80) & 31)) return fail("resolve: RB3D_COLORPITCH0 %x, AARESOLVE_PITCH %x", cp, rp);
        const uint32_t p0 = R(0x4010) & 0xff;
        if ((R(0x4010) >> 8 & 0xff) != p0 || (R(0x4010) >> 16 & 0xff) != p0 || (R(0x4014) & 0xff) != p0)
            return fail("resolve with samples 0 to 3 apart, GB_MSPOS %x %x", R(0x4010), R(0x4014));
        if (sample) return;
        const uint32_t pitch = (cp & 0x3ffe) * 4;
        uint32_t sum[3] = {}, a = 0;
        for (uint32_t k = 0; k < ns; ++k) {
            const uint32_t v = load(R(0x4e28) + sample_at(x, y, k, ns, pitch, 4), 4);
            for (int c = 0; c < 3; ++c) sum[c] += v >> (8 * c) & 255;
            if (!k) a = v >> 24;
        }
        uint32_t o = a << 24;
        for (int c = 0; c < 3; ++c) o |= (sum[c] + ns / 2) / ns << (8 * c); // rounded to nearest (UNVERIFIED)
        const uint32_t rpitch = (rp & 0x3ffe) * 4;
        store(R(0x4e80) + tile_at(uint64_t(y) * rpitch + uint64_t(x) * 4, rpitch, cp >> 16 & 1, (cp >> 17 & 3) != 0), o, 4), color_dirty = true;
    }
    // IEEE half of v, rounded to nearest even; the CB has no Inf and NaN (r5xx 10.1.17), which the model refuses
    uint16_t to_half(double v) {
        if (!std::isfinite(v) || std::fabs(v) >= 65520) return fail("FP16 target value %x out of range", static_cast<uint32_t>(static_cast<int32_t>(v))), 0;
        const uint16_t s = v < 0 ? 0x8000 : 0;
        const double a = std::fabs(v);
        if (a < std::ldexp(1, -14)) return static_cast<uint16_t>(s | static_cast<uint16_t>(std::nearbyint(a * std::ldexp(1, 24))));
        int e;
        const double m = std::frexp(a, &e); // a = m 2^e, m in [0.5, 1)
        uint32_t q = static_cast<uint32_t>(std::nearbyint(m * 2048)); // 11 bits
        if (q == 2048) q = 1024, ++e;
        return static_cast<uint16_t>(s | static_cast<uint32_t>(e + 14) << 10 | (q - 1024));
    }
    void fragment_float(int x, int y, const Vec4& c, uint32_t cp, uint32_t cf, uint32_t of, uint32_t n, uint32_t pitch, uint32_t mask) {
        if (cp >> 17 & 3) return fail("micro tiles of a float target, RB3D_COLORPITCH0 %x", cp);
        const bool h = cf == 10;
        static constexpr int kComp[4] = {3, 0, 1, 2}; // selects A, R, G, B
        double src[4], dst[4], k[4], o[4];
        uint8_t px[16];
        for (uint32_t p = 0; p < n; p += 8) memcpy(px + p, &vram[place(R(0x4e28) + tile_at(uint64_t(y) * pitch + uint64_t(x) * n + p, pitch, cp >> 16 & 1, false), 8)], 8);
        for (int i = 0; i < 4; ++i) {
            src[i] = c.v[kComp[of >> (8 + 2 * i) & 3]];
            if (h) {
                uint16_t v;
                memcpy(&v, px + 2 * i, 2), dst[i] = half(v);
            } else {
                float v;
                memcpy(&v, px + 4 * i, 4), dst[i] = v;
            }
        }
        // the constant in FP16 for an FP16 target: red, alpha in AR, blue, green in GB; C0 to C3 are R, G, B, A
        const uint32_t ar = R(0x4ef8), gb = R(0x4efc);
        k[0] = half(ar & 0xffff), k[1] = half(gb >> 16), k[2] = half(gb & 0xffff), k[3] = half(ar >> 16);
        for (int i = 0; i < 4; ++i) o[i] = src[i];
        const uint32_t bc = R(0x4e04);
        if (bc & 1) {
            if (!h) return fail("blending of an ARGB32323232 target, %x", bc);
            if (!(bc & 4)) return fail("blending without reading the target, %x", bc);
            for (int i = 0; i < 4; ++i) {
                const uint32_t b = i == 3 && (bc & 2) ? R(0x4e08) : bc, sf = b >> 16 & 63, df = b >> 24 & 63, fcn = b >> 12 & 7;
                auto fa = [&](uint32_t fi) {
                    if (fi == 42) return i == 3 ? 1.0 : std::min(src[3], 1 - dst[3]);
                    if (fi >= 43 && fi <= 46) return fi == 43 ? k[i] : fi == 44 ? 1 - k[i] : fi == 45 ? k[3] : 1 - k[3];
                    if (fi < 32 || fi > 41) return fail("blend factor %u", fi), 0.0;
                    const double kF[10] = {0, 1, src[i], 1 - src[i], dst[i], 1 - dst[i], src[3], 1 - src[3], dst[3], 1 - dst[3]};
                    return kF[fi - 32];
                };
                const double a = src[i] * fa(sf), d = dst[i] * fa(df);
                switch (fcn) {
                case 0: o[i] = sat(a + d); break;
                case 1: o[i] = a + d; break;
                case 2: o[i] = sat(a - d); break;
                case 3: o[i] = a - d; break;
                case 4: o[i] = std::min(src[i], dst[i]); break;
                case 5: o[i] = std::max(src[i], dst[i]); break;
                case 6: o[i] = sat(d - a); break;
                default: o[i] = d - a; break;
                }
            }
        }
        if (R(0x4e18) & 4) return fail("logic op on a float target, RB3D_ROPCNTL %x", R(0x4e18));
        for (int i = 0; i < 4; ++i) {
            if (!(mask >> i & 1)) continue;
            if (h) {
                const uint16_t v = to_half(o[i]);
                memcpy(px + 2 * i, &v, 2);
            } else {
                const float v = static_cast<float>(o[i]);
                memcpy(px + 4 * i, &v, 4);
            }
        }
        for (uint32_t p = 0; p < n; p += 8) {
            const uint64_t a = R(0x4e28) + tile_at(uint64_t(y) * pitch + uint64_t(x) * n + p, pitch, cp >> 16 & 1, false);
            memcpy(&vram[place(a, 8)], px + p, 8), drawn_lo = std::min(drawn_lo, a), drawn_hi = std::max(drawn_hi, a + 8);
        }
        hdp_stale = true, ++pixels, color_dirty = true;
    }
    void fragment(int x, int y, double z01, const Vec4& c, uint32_t sample = 0) {
        const uint32_t ns = aa_samples();
        if (R(0x4e88) & 1) return resolve(x, y, sample);
        const uint32_t af = R(0x4bd4);
        if (af & 1u << 11) {
            if (!(af & 1u << 12)) return fail("alpha test without 8 bits");
            if (!compare_gl(af >> 8, std::floor(sat(c.v[3]) * 255 + 0.5), af & 255)) return;
        }
        const uint32_t zc = R(0x4f00), zs = R(0x4f04);
        if ((zc & 7) == 4) return ztouch(x, y); // the zmask's tiles to memory
        if (zc & 3) {
            const uint32_t zf = R(0x4f10) & 15, zp = R(0x4f24);
            const bool z24 = zf == 2, stencil = zc & 1, ztest = zc & 2;
            if (zf != 0 && zf != 2) return fail("depth format %u", zf);
            if (stencil && !z24) return fail("stencil without a stencil buffer");
            if (zc & ~0x57u) return fail("ZB_CNTL %x", zc);
            const uint32_t zn = z24 ? 4 : 2, max = z24 ? 0xffffff : 0xffff, pitch = (zp & 0x3ffc) * zn;
            if (!pitch || (zp & ~0x7fffcu)) return fail("ZB_DEPTHPITCH %x", zp);
            if ((zc & 0x40) && !r500()) return fail("STENCIL_REFMASK_FRONT_BACK on the R300/R400");
            const uint64_t at = R(0x4f20) + (ns > 1 ? sample_at(x, y, sample, ns, pitch, zn)
                                                    : tile_at(uint64_t(y) * pitch + uint64_t(x) * zn, pitch, zp >> 16 & 1, (zp >> 17 & 3) != 0));
            ztouch(x, y);
            // back-facing quads: STENCILFUNC_BF to STENCILZFAIL_BF at 17:15 to 26:24 (the field table of r3xx/r5xx
            // ZB_ZSTENCILCNTL lists names and bits apart; Mesa r300_reg.h:2568-2575), ZB_STENCILREFMASK_BF on the R500
            const bool bf = quad_back && (zc & 0x10);
            const uint32_t sops = bf ? zs >> 12 : zs;
            // Z24: "24-bit Integer Z, 8 bit Stencil (LSBs)" (r3xx and r5xx ZB_FORMAT)
            const uint32_t old = load(at, zn), old_z = z24 ? old >> 8 : old, old_s = z24 ? old & 255 : 0, sr = R(quad_back && (zc & 0x40) ? 0x4fd4 : 0x4f08);
            const auto nz = static_cast<uint32_t>(std::floor(sat(z01) * max + 0.5));
            const uint32_t ref = sr & 255, mask = sr >> 8 & 255, wm = sr >> 16 & 255;
            const bool sp = !stencil || compare_zs(sops >> 3, ref & mask, old_s & mask);
            const bool zpass = !ztest || compare_zs(zs, nz, old_z);
            uint32_t s = old_s;
            if (stencil) s = stencil_op(!sp ? sops >> 6 : zpass ? sops >> 9 : sops >> 12, old_s, ref), s = (s & wm) | (old_s & ~wm);
            const uint32_t nv = sp && zpass && ztest && (zc & 4) ? nz : old_z;
            if (nv != old_z || s != old_s) store(at, z24 ? nv << 8 | s : nv, zn), depth_dirty = true;
            if (nv != old_z && R(0x4f1c) & 1) hiz_update(x, y);
            else if (nv != old_z && R(0x4f20) == howner) hstale = true;
            else if (nv != old_z && howner == ~uint64_t{0} && std::find(hwritten.begin(), hwritten.end(), R(0x4f20)) == hwritten.end())
                hwritten.push_back(R(0x4f20));
            if (!sp || !zpass) return;
        }
        ++this->zpass[pipe_of(x, y, pipes())];
        const uint32_t mask = R(0x4e0c) & 15;
        if (!mask || (R(0x46a4) & 31) == 15) return; // the CB discards the quads; target A unused
        const uint32_t cp = R(0x4e38), cf = cp >> 21 & 15, of = R(0x46a4);
        // ARGB16161616 and ARGB32323232: floats of C0 to C3 of C4_16_FP and C4_32_FP, blending FP16 only (r5xx 10.1.17)
        const bool fl = cf == 10 || cf == 7;
        const uint32_t n = cf == 6 ? 4 : cf == 3 || cf == 4 || cf == 15 ? 2 : cf == 10 ? 8 : cf == 7 ? 16 : 0, pitch = (cp & 0x3ffe) * n;
        if (!n || !pitch || (cp & 0xfe1c0001u)) return fail("RB3D_COLORPITCH0 %x", cp);
        if (fl && !r500()) return fail("float target before the R5xx, RB3D_COLORPITCH0 %x", cp);
        if ((of & 31) != (cf == 10 ? 18u : cf == 7 ? 21u : 0u) || (of >> 16)) return fail("US_OUT_FMT_0 %x", of);
        if (fl) return fragment_float(x, y, c, cp, cf, of, n, pitch, mask);
        if (ns > 1 && cf != 6) return fail("AA of a colour format below 32 bits (r5xx 10.8.1), RB3D_COLORPITCH0 %x", cp);
        const uint64_t at = R(0x4e28) + (ns > 1 ? sample_at(x, y, sample, ns, pitch, n)
                                                : tile_at(uint64_t(y) * pitch + uint64_t(x) * n, pitch, cp >> 16 & 1, (cp >> 17 & 3) != 0));
        // C0 to C3 of the output, of the target and of the constant
        double src[4], dst[4], k[4];
        static constexpr int kComp[4] = {3, 0, 1, 2}; // selects A, R, G, B
        for (int i = 0; i < 4; ++i) src[i] = sat(c.v[kComp[of >> (8 + 2 * i) & 3]]);
        const uint32_t dv = load(at, n);
        auto f = [dv](int shift, int bits) { return (dv >> shift & ((1u << bits) - 1)) / static_cast<double>((1u << bits) - 1); };
        static constexpr int kBits[16][4] = {{}, {}, {}, {5, 5, 5, 1}, {5, 6, 5, 0}, {}, {8, 8, 8, 8}, {}, {}, {}, {}, {}, {}, {}, {}, {4, 4, 4, 4}};
        int shift = 0;
        for (int i = 0; i < 4; ++i) dst[i] = kBits[cf][i] ? f(shift, kBits[cf][i]) : 1, shift += kBits[cf][i];
        if (r500()) {
            const uint32_t ar = R(0x4ef8), gb = R(0x4efc);
            k[0] = (gb & 0xffff) / 1023.0, k[1] = (gb >> 16) / 1023.0, k[2] = (ar & 0xffff) / 1023.0, k[3] = (ar >> 16) / 1023.0;
        } else {
            for (int i = 0; i < 4; ++i) k[i] = (R(0x4e10) >> (8 * i) & 255) / 255.0;
        }
        double o[4] = {src[0], src[1], src[2], src[3]};
        const uint32_t bc = R(0x4e04);
        if (bc & 1) {
            if (!(bc & 4)) return fail("blending without reading the target, %x", bc);
            for (int i = 0; i < 4; ++i) {
                const uint32_t b = i == 3 && (bc & 2) ? R(0x4e08) : bc, sf = b >> 16 & 63, df = b >> 24 & 63, fcn = b >> 12 & 7;
                auto fa = [&](uint32_t fi) {
                    if ((fi == 40 || fi == 41 || fi == 42) && !kBits[cf][3]) fail("destination alpha of a target without alpha");
                    if (fi == 42) return i == 3 ? 1.0 : std::min(src[3], 1 - dst[3]);
                    if (fi >= 43 && fi <= 46) return fi == 43 ? k[i] : fi == 44 ? 1 - k[i] : fi == 45 ? k[3] : 1 - k[3];
                    if (fi < 32 || fi > 41) return fail("blend factor %u", fi), 0.0;
                    const double kF[10] = {0, 1, src[i], 1 - src[i], dst[i], 1 - dst[i], src[3], 1 - src[3], dst[3], 1 - dst[3]};
                    return kF[fi - 32];
                };
                const double a = src[i] * fa(sf), d = dst[i] * fa(df);
                switch (fcn) {
                case 0: o[i] = sat(a + d); break;
                case 1: o[i] = a + d; break;
                case 2: o[i] = sat(a - d); break;
                case 3: o[i] = a - d; break;
                case 4: o[i] = std::min(src[i], dst[i]); break;
                case 5: o[i] = std::max(src[i], dst[i]); break;
                case 6: o[i] = sat(d - a); break;
                default: o[i] = d - a; break;
                }
            }
        }
        const uint32_t dither = R(0x4e50);
        uint32_t val = 0, keep = 0;
        shift = 0;
        for (int i = 0; i < 4; ++i) {
            const int bits = kBits[cf][i];
            if (!bits) continue;
            const uint32_t m = (1u << bits) - 1, mode = i == 3 ? dither >> 2 & 3 : dither & 3;
            if (mode > 1) fail("dither mode %x", dither);
            val |= static_cast<uint32_t>(sat(o[i]) * m + (mode ? 0.5 : 0)) << shift;
            if (!(mask >> i & 1)) keep |= m << shift;
            shift += bits;
        }
        const uint32_t rc = R(0x4e18);
        if (rc & 4) {
            const uint32_t rop = rc >> 8 & 15;
            val = (rop & 1 ? ~val & ~dv : 0) | (rop & 2 ? ~val & dv : 0) | (rop & 4 ? val & ~dv : 0) | (rop & 8 ? val & dv : 0);
        }
        if (n == 2) keep &= 0xffff, val &= 0xffff;
        store(at, (val & ~keep) | (dv & keep), n), color_dirty = true;
    }
};

} // namespace emu
