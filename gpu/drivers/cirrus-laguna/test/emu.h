// Model of the Cirrus Logic CL-GD5465 (Laguna3D) for the host test: the display registers, the BitBLT engine in byte
// addresses of the tiled frame buffer and the 3D engine's triangle setup words through the data port
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// From docs/cl-gd5465 of mesa-remeber and the hardware lessons there. Where the documents leave the hardware open, the
// model takes GL's rules (docs/LAGUNA.md lists them): spans hold the pixel centres from the left edge up to the right one,
// attributes are exact at the pixel centres, the alpha byte of 32 bpp pixels keeps its value.

#pragma once

#include "drivers/cirrus-laguna/laguna_regs.h"
#include "drivers/common/test/model.h"
#include <cmath>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

namespace emu {

namespace R = fb::laguna;

struct Card {
    uint16_t device = R::kDev5465;
    std::vector<uint8_t> vram;
    std::vector<uint8_t> mmio = std::vector<uint8_t>(R::kMmioSize);
    uint32_t reg3d[0x200] = {}; // 0x4000-0x47fc
    bool reg3d_set[0x200] = {};
    uint32_t palette[256] = {}, pal_at = 0;
    std::function<void(const std::string&)> error;
    std::function<bool(int, int)> dbg;
    bool retrace = false;
    // the data port: a packet in progress
    std::vector<uint32_t> pkt;
    uint32_t pkt_left = 0;
    uint64_t triangles = 0, pixels = 0, fills = 0, copies = 0, packets = 0, perspective = 0;

    uint32_t mmio_size() const { return device == R::kDev5465 ? R::kMmioSize : R::kMmioSize5464; }

    void fail(const char* f, uint32_t a = 0, uint32_t b = 0) {
        char s[200];
        snprintf(s, sizeof(s), f, a, b);
        if (error) error(s);
    }
    uint32_t m8(uint32_t off) const { return mmio[off]; }
    uint32_t m16(uint32_t off) const { return mmio[off] | uint32_t{mmio[off + 1]} << 8; }
    uint32_t m32(uint32_t off) const { return m16(off) | m16(off + 2) << 16; }
    uint32_t& R3(uint32_t reg) { return reg3d[(reg - R::k3dParam) / 4]; }
    // The global pitch as the tile registers set it
    uint32_t pitch() const { return (m8(R::kTile) & 0x3f) * (m16(R::kControl) & R::kCtlTile256 ? 256u : 128u); }

    // --- host side ---
    uint32_t read(uint32_t off, uint32_t n) {
        if (off + n > mmio_size() || off % n) return fail("read of %x", off), 0;
        if (device != R::kDev5465 && off == R::kTileCtrl) return fail("TILECTRL read on 5464/5464BD"), 0;
        if (off == R::kEngStatus) return (retrace = !retrace) ? R::kEsRetrace : 0u; // idle, the retrace toggles
        if (off == R::kStatus) return 0;
        if (off == R::kQfree) return R::kQueueSlots + 7;
        if (off == R::kPalData && n == 1) return palette[pal_at / 3] >> (16 - 8 * (pal_at % 3)) & 0xff;
        uint32_t v = 0;
        for (uint32_t i = 0; i < n; ++i) v |= uint32_t{mmio[off + i]} << 8 * i;
        return v;
    }
    void write(uint32_t off, uint32_t v, uint32_t n) {
        if (off + n > mmio_size() || off % n) return fail("write of %x", off);
        if (device != R::kDev5465 && off == R::kTileCtrl) return fail("TILECTRL written on 5464/5464BD");
        if (off == R::kPort) return port(v);
        if (off == R::kEngClock && n == 4) return;
        if (off >= R::k3dParam && off < R::kPort) {
            if (off >= 0x4200 && off < 0x4400) return fail("direct write of 3D register %x", off);
            return fail("3D register %x written outside the data port", off);
        }
        for (uint32_t i = 0; i < n; ++i) mmio[off + i] = static_cast<uint8_t>(v >> 8 * i);
        if (off == R::kPalWa && n == 1) pal_at = (v & 0xff) * 3;
        if (off == R::kPalData && n == 1 && pal_at < 768) {
            const uint32_t i = pal_at / 3, k = pal_at % 3;
            palette[i] = (palette[i] & ~(0xffu << (16 - 8 * k))) | (v & 0xff) << (16 - 8 * k), ++pal_at;
        }
        if (off == R::kMbltextEx) blt();
    }

    uint8_t& at(uint64_t a) {
        static uint8_t dummy;
        if (a >= vram.size()) return fail("access beyond memory at %x", static_cast<uint32_t>(a)), dummy;
        return vram[a];
    }

    // --- BitBLT engine: byte addresses y << 16 | x in lines of the global pitch ---
    void blt() {
        const uint32_t dbd = m32(R::kDrawDef), ext = m32(R::kMbltextEx), op0 = m32(R::kOp0Mrdram), p = pitch();
        const uint32_t w = ext & 0xffff, h = ext >> 16, dx = op0 & 0xffff, dy = op0 >> 16;
        if (!p) return fail("BitBLT without a pitch");
        const bool up = dbd & R::kDbdBlitUp;
        if (!w || !h || dx + w > p) return fail("BitBLT of %u bytes at x %u", w, dx);
        const uint32_t top = up ? dy - (h - 1) : dy;
        if (up && dy < h - 1) return fail("BITBLT up from line %u", dy);
        if (uint64_t{top + h} * p > vram.size()) return fail("BitBLT beyond memory at line %u", top + h);
        const uint32_t mask = m32(R::kBitMask);
        if ((dbd & ~R::kDbdBlitUp) == R::kDbdFill && !up) {
            ++fills;
            const uint32_t pat = m32(R::kBgColor);
            for (uint32_t y = 0; y < h; ++y)
                for (uint32_t x = dx; x < dx + w; ++x) {
                    const uint64_t a = uint64_t{dy + y} * p + x;
                    const uint32_t sh = 8 * (a & 3), m = mask >> sh & 0xff;
                    uint8_t& b = at(a);
                    b = static_cast<uint8_t>((b & ~m) | (pat >> sh & m));
                }
            return;
        }
        if ((dbd & ~R::kDbdBlitUp) != R::kDbdCopy) return fail("BitBLT operation %x", dbd);
        if (mask != ~0u) return fail("copy with the plane mask %x", mask);
        ++copies;
        const uint32_t op1 = m32(R::kOp1Mrdram), sx = op1 & 0xffff, sy = op1 >> 16;
        if (sx + w > p || (up && sy < h - 1)) return fail("BitBLT source at %u, %u", sx, sy);
        const uint32_t stop = up ? sy - (h - 1) : sy;
        if (uint64_t{stop + h} * p > vram.size()) return fail("BitBLT source beyond memory");
        // no right to left: tile columns from the left, each one from the first line (INFERRED from the vendor's stripes)
        const uint32_t tw = m16(R::kControl) & R::kCtlTile256 ? 256 : 128;
        for (uint32_t c0 = dx; c0 < dx + w; c0 = (c0 / tw + 1) * tw) {
            const uint32_t c1 = std::min(dx + w, (c0 / tw + 1) * tw);
            for (uint32_t i = 0; i < h; ++i) {
                const uint32_t y = up ? h - 1 - i : i;
                for (uint32_t x = c0; x < c1; ++x) at(uint64_t{top + y} * p + x) = at(uint64_t{stop + y} * p + sx + (x - dx));
            }
        }
    }

    // --- the 3D data port ---
    void port(uint32_t v) {
        if (!pkt_left) {
            pkt.clear(), pkt.push_back(v), ++packets;
            if ((v & 0xf8000000u) == 0x18000000u) {
                pkt_left = v & 15;
                if (!pkt_left) fail("register packet without registers %x", v);
                return;
            }
            if ((v & R::kPrimOpMask) != R::kPrimTriangle) return fail("port packet %x", v);
            pkt_left = v & R::kPrimCount;
            if (!pkt_left) fail("primitive without words %x", v);
            return;
        }
        pkt.push_back(v);
        if (--pkt_left) return;
        const uint32_t h = pkt[0];
        if ((h & 0xf8000000u) == 0x18000000u) {
            const uint32_t first = R::k3dParam + ((h & 0xffff) >> 4);
            for (uint32_t i = 1; i < pkt.size(); ++i) {
                const uint32_t r = first + 4 * (i - 1);
                if (r > R::kRegLast || !known(r)) return fail("3D register %x", r);
                R3(r) = pkt[i], reg3d_set[(r - R::k3dParam) / 4] = true;
            }
            return;
        }
        triangle();
    }
    static bool known(uint32_t r) {
        switch (r) {
        case R::k3d4100: case R::kRender: case 0x4108: case 0x410c: case 0x4110: case R::kRtX: case R::kBaseY: case R::kTexCtl:
        case R::kTexBase: case R::kKeyLow: case R::kKeyHigh: case R::kFogColor: case 0x4134: case 0x4138: case R::kClipX:
        case R::kClipY: case R::kClipMin: case R::kBlendSrc: case R::kBlendDst: case R::kWidthStart: return true;
        default: return false;
        }
    }
    static uint32_t words(uint32_t f) {
        const uint32_t alpha = f & R::kPrimAlpha ? 1u : 0u;
        return 11 + (f & R::kPrimGouraud ? 6u : 0u) + (f & R::kPrimZ ? 3u : 0u) + (f & R::kPrimTexture ? (f & R::kPrimPersp ? 12u : 6u) : 0u) + 3 * alpha +
               (f & R::kPrimSpecular ? 9 + alpha : 0u);
    }
    static double fx(uint32_t w) { return static_cast<int32_t>(w) / 65536.0; }

    struct Texel {
        uint32_t c[4];
    };
    Texel texel(uint32_t tc, uint32_t base, int i, int j) {
        const uint32_t sw = 16u << (tc & 7), sh = 16u << (tc >> 4 & 7), fmt = tc >> 8 & 15;
        i = tc & R::kTcClampU ? std::clamp(i, 0, static_cast<int>(sw) - 1) : i & static_cast<int>(sw - 1);
        j = tc & R::kTcClampV ? std::clamp(j, 0, static_cast<int>(sh) - 1) : j & static_cast<int>(sh - 1);
        const uint32_t bx = base & 0x1fe0, by = (base >> 20) << 4, cpp = fmt == R::kTf8888 ? 4 : fmt == R::kTf332 ? 1 : 2;
        if (bx + sw * cpp > pitch()) fail("texture of %u bytes at x %u beyond the pitch", sw * cpp, bx);
        const uint64_t a = uint64_t{by + j} * pitch() + bx + i * cpp;
        const uint32_t v = at(a) | (cpp > 1 ? at(a + 1) << 8 : 0u) | (cpp == 4 ? at(a + 2) << 16 | uint32_t{at(a + 3)} << 24 : 0u);
        auto ex = [](uint32_t x, int bits) { return bits == 2 ? x * 0x55 : bits == 3 ? (x << 5 | x << 2 | x >> 1) : bits == 4 ? x * 17 : bits == 5 ? (x << 3 | x >> 2) : bits == 6 ? (x << 2 | x >> 4) : x ? 255u : 0u; };
        switch (fmt) {
        case R::kTf565: return {{ex(v >> 11, 5), ex(v >> 5 & 63, 6), ex(v & 31, 5), 255}};
        case R::kTf1555: return {{ex(v >> 10 & 31, 5), ex(v >> 5 & 31, 5), ex(v & 31, 5), ex(v >> 15, 1)}};
        case R::kTf4444: return {{ex(v >> 8 & 15, 4), ex(v >> 4 & 15, 4), ex(v & 15, 4), ex(v >> 12, 4)}};
        case R::kTf8888: return {{v >> 16 & 255, v >> 8 & 255, v & 255, v >> 24}};
        case R::kTf332: return {{ex(v >> 5, 3), ex(v >> 2 & 7, 3), ex(v & 3, 2), 255}};
        default: return fail("texture format %u", fmt), Texel{};
        }
    }
    // Nearest: the texel under the coordinate; bilinear: GL's four around it, weights of 8 bits
    Texel sample(double u, double v) {
        const uint32_t tc = R3(R::kTexCtl), base = R3(R::kTexBase);
        if (!(tc & R::kTcBilinear)) return texel(tc, base, static_cast<int>(std::floor(u)), static_cast<int>(std::floor(v)));
        const double fu = u - 0.5, fv = v - 0.5;
        const int i = static_cast<int>(std::floor(fu)), j = static_cast<int>(std::floor(fv));
        const uint32_t a = static_cast<uint32_t>((fu - i) * 256), b = static_cast<uint32_t>((fv - j) * 256);
        const Texel t00 = texel(tc, base, i, j), t10 = texel(tc, base, i + 1, j), t01 = texel(tc, base, i, j + 1), t11 = texel(tc, base, i + 1, j + 1);
        Texel o;
        for (int k = 0; k < 4; ++k)
            o.c[k] = ((t00.c[k] * (256 - a) + t10.c[k] * a) * (256 - b) + (t01.c[k] * (256 - a) + t11.c[k] * a) * b + 32768) >> 16;
        return o;
    }

    void triangle() {
        const uint32_t h = pkt[0], f = h & 0x00fff000u, n = h & R::kPrimCount;
        constexpr uint32_t kKnown = R::kPrimGouraud | R::kPrimZ | R::kPrimSpecular | R::kPrimPersp | R::kPrimTexture | R::kPrimModulate | R::kPrimDither |
                                    R::kPrimAlpha | R::kPrimBlend;
        if (f & ~kKnown) return fail("primitive flags %x", f);
        if (n != words(f)) return fail("primitive of %u words, flags want %u", n, words(f));
        if ((f & R::kPrimPersp) && !(f & R::kPrimTexture)) return fail("perspective without texture %x", f);
        if ((f & R::kPrimModulate) && !(f & R::kPrimTexture)) return fail("modulate without texture %x", f);
        static constexpr uint32_t kNeed[] = {R::kRender, R::kRtX, R::kBaseY, R::kClipX, R::kClipY, R::kTexCtl};
        for (const uint32_t r : kNeed)
            if (!reg3d_set[(r - R::k3dParam) / 4]) return fail("triangle before register %x", r);
        ++triangles;
        perspective += (f & R::kPrimPersp) != 0;
        const uint32_t* w = &pkt[1];
        const uint32_t render = R3(R::kRender), depth = render & 7, blend = render & R::kRcBlendMask, tc = R3(R::kTexCtl);
        if (depth != R::kRcDepth16 && depth != R::kRcDepth32) return fail("render depth %u", depth);
        if ((f & R::kPrimTexture) && !(tc & R::kTcEnable)) return fail("texture primitive without a texture");
        if (blend && blend != R::kRcBlendIter && blend != R::kRcBlendTex && blend != R::kRcBlendConst && blend != R::kRcFog) return fail("render blend %x", blend);
        if ((blend == R::kRcBlendIter || blend == R::kRcBlendTex || blend == R::kRcFog) && !(f & R::kPrimAlpha)) return fail("blend %x without alpha words", blend);
        if (blend == R::kRcBlendTex && !(f & R::kPrimTexture)) return fail("texel alpha blend without texture");
        if (!(render & R::kRcZAlways) && !(f & R::kPrimZ)) return fail("depth test without depth words");
        if ((f & R::kPrimZ) && (render & R::kRcZAlways) && (render & R::kRcZWriteOff)) return fail("depth words for nothing");
        const uint32_t cpp = depth == R::kRcDepth16 ? 2 : 4, p = pitch(), rtx = R3(R::kRtX), by = R3(R::kBaseY);
        if (rtx & 0x803f) return fail("render target x %x", rtx);
        const uint32_t cx = R3(R::kClipX), cy = R3(R::kClipY);
        if (!(cx & R::kClipOn) || !(cy & R::kClipOn) || (cx & 0xffff) || (cy & 0xffff) || R3(R::kClipMin)) return fail("clip %x %x", cx, cy);
        const int xmax = static_cast<int>(cx >> 16 & 0xfff), ymax = static_cast<int>(cy >> 16 & 0xfff);
        // the words after the setup of the long edge
        uint32_t i = R::kTwMain;
        const bool g = f & R::kPrimGouraud;
        double col[3][3]; // start, edge, dx
        for (int k = 0; k < 3; ++k) col[k][0] = fx(w[R::kTwR + k]), col[k][1] = g ? fx(w[R::kTwMain + k]) : 0, col[k][2] = g ? fx(w[R::kTwMain + 3 + k]) : 0;
        if (g) i += 6;
        double z[3] = {}, tex[2][6] = {}, al[3] = {}, sp[3][3] = {};
        uint32_t z0 = 0;
        if (f & R::kPrimZ) z0 = w[i], z[1] = fx(w[i + 1]), z[2] = fx(w[i + 2]), i += 3;
        const bool persp = f & R::kPrimPersp;
        if (f & R::kPrimTexture) {
            if (persp) {
                for (int k = 0; k < 2; ++k) // V then U: F, FE, FX, DDE, DDX, DXE
                    tex[k][0] = fx(w[i + k]), tex[k][1] = fx(w[i + 2 + k]), tex[k][2] = fx(w[i + 4 + k]), tex[k][3] = fx(w[i + 6 + k]) / 256,
                    tex[k][4] = fx(w[i + 8 + k]) / 256, tex[k][5] = fx(w[i + 10 + k]) / 256;
                i += 12;
            } else {
                for (int k = 0; k < 2; ++k) tex[k][0] = fx(w[i + k]), tex[k][1] = fx(w[i + 2 + k]), tex[k][2] = fx(w[i + 4 + k]);
                i += 6;
            }
        }
        if (f & R::kPrimAlpha) al[0] = fx(w[i]), al[1] = fx(w[i + 1]), al[2] = fx(w[i + 2]), i += 3;
        if (f & R::kPrimSpecular) {
            if ((f & R::kPrimAlpha) && w[i++]) return fail("specular block without its zero word");
            for (int k = 0; k < 3; ++k) sp[k][0] = fx(w[i + k]), sp[k][1] = fx(w[i + 3 + k]), sp[k][2] = fx(w[i + 6 + k]);
            i += 9;
        }
        if (i != n) return fail("decoded %u of %u words", i, n);

        // rows from the first one, spans from the long edge
        const bool right = w[R::kTwX] & R::kXRight;
        if ((w[R::kTwX] & 0x70000000u) != R::kXFlags) return fail("X flags %x", w[R::kTwX]);
        const int32_t xraw = static_cast<int32_t>((w[R::kTwX] & 0x0fffffffu) << 4) >> 4;
        const double x0 = (xraw - static_cast<int32_t>(R::kXBias)) / 65536.0, slope = fx(w[R::kTwSlope]);
        const int ys = static_cast<int16_t>(w[R::kTwY] >> 16);
        if (w[R::kTwY] & 0xffff) return fail("Y word %x", w[R::kTwY]);
        const uint32_t upper = w[R::kTwRows] & 0xffff, lower = w[R::kTwRows] >> 16;
        const double w0 = fx(w[R::kTwW0]), wm = fx(w[R::kTwWm]), dwu = fx(w[R::kTwDwUp]), dwl = fx(w[R::kTwDwLo]);
        const uint32_t rows = upper + 1 + lower;
        if (rows > 4096) return fail("%u rows", rows);
        for (uint32_t k = 0; k < rows; ++k) {
            const int y = ys + static_cast<int>(k);
            const double xe = x0 + slope * k, wd = k <= upper ? w0 + dwu * k : wm + dwl * (k - upper - 1);
            const double lo = right ? xe - (wd - 1) : xe, hi = right ? xe : xe + (wd - 1);
            for (int px = static_cast<int>(std::ceil(lo)); px < hi; ++px) {
                if (px < 0 || y < 0 || px > xmax || y > ymax) return fail("pixel %u, %u outside the clip rectangle", static_cast<uint32_t>(px), static_cast<uint32_t>(y));
                const double s = right ? xe - px : px - xe; // pixel steps from the long edge
                shade(f, render, tc, cpp, p, rtx, by, px, y, k, s, col, z0, z, tex, persp, al, sp);
            }
        }
    }

    void shade(uint32_t f, uint32_t render, uint32_t tc, uint32_t cpp, uint32_t p, uint32_t rtx, uint32_t by, int px, int y, uint32_t k, double s,
               const double (*col)[3], uint32_t z0, const double* z, const double (*tex)[6], bool persp, const double* al, const double (*sp)[3]) {
        ++pixels;
        auto lin = [&](const double* a) { return a[0] + a[1] * k + a[2] * s; };
        auto byte = [](double v) { return static_cast<uint32_t>(std::clamp(std::floor(v), 0.0, 255.0)); };
        const bool dbg_px = dbg && dbg(px, y);
        // depth
        const uint32_t zy = by >> 16, ry = by & 0xffff;
        const uint64_t za = uint64_t{zy + static_cast<uint32_t>(y)} * p + static_cast<uint32_t>(px) * 2;
        if (f & R::kPrimZ) {
            const double zz = z0 / 65536.0 + z[1] * k + z[2] * s;
            const uint32_t zv = static_cast<uint32_t>(std::clamp(std::floor(zz), 0.0, 65535.0)), old = at(za) | at(za + 1) << 8;
            if (!(render & R::kRcZAlways)) {
                bool pass = false;
                switch (render >> R::kRcZShift & 7) {
                case R::kZGequal: pass = zv >= old; break;
                case R::kZGreater: pass = zv > old; break;
                case R::kZLequal: pass = zv <= old; break;
                case R::kZLess: pass = zv < old; break;
                case R::kZNotequal: pass = zv != old; break;
                case R::kZEqual: pass = zv == old; break;
                default: fail("depth function %u", render >> R::kRcZShift & 7);
                }
                if (dbg_px) printf("  model %d,%d: z %u old %u pass %d\n", px, y, zv, old, pass);
                if (!pass) return;
            }
            if (!(render & R::kRcZWriteOff)) at(za) = static_cast<uint8_t>(zv), at(za + 1) = static_cast<uint8_t>(zv >> 8);
        }
        uint32_t c[3];
        for (int i = 0; i < 3; ++i) c[i] = byte(lin(col[i]));
        Texel t{};
        if (f & R::kPrimTexture) {
            double uv[2];
            for (int i = 0; i < 2; ++i)
                uv[i] = persp ? tex[i][0] + tex[i][1] * k + tex[i][3] * k * (k - 1.0) / 2 + (tex[i][2] + tex[i][5] * k) * s + tex[i][4] * s * (s - 1) / 2 : lin(tex[i]);
            t = sample(uv[1], uv[0]);
            if (dbg_px) printf("  model %d,%d: u %g v %g texel %02x%02x%02x%02x\n", px, y, uv[1], uv[0], t.c[3], t.c[0], t.c[1], t.c[2]);
            for (int i = 0; i < 3; ++i) c[i] = f & R::kPrimModulate ? (c[i] * t.c[i] + 127) / 255 : t.c[i];
        }
        if (f & R::kPrimSpecular)
            for (int i = 0; i < 3; ++i) c[i] = std::min(255u, c[i] + byte(lin(sp[i])));
        const uint32_t blend = render & R::kRcBlendMask;
        const uint32_t a = f & R::kPrimAlpha ? static_cast<uint32_t>(std::clamp(std::floor(lin(al)), 0.0, 256.0)) : 256;
        if (blend == R::kRcFog) {
            const uint32_t fc = R3(R::kFogColor);
            for (int i = 0; i < 3; ++i) c[i] = (c[i] * a + (fc >> (16 - 8 * i) & 255) * (256 - a)) >> 8;
        }
        const uint64_t ca = uint64_t{ry + static_cast<uint32_t>(y)} * p + rtx + static_cast<uint32_t>(px) * cpp;
        uint32_t d[3];
        if (cpp == 2) {
            const uint32_t v = at(ca) | at(ca + 1) << 8;
            d[0] = (v >> 11) << 3 | v >> 13, d[1] = (v >> 5 & 63) << 2 | (v >> 9 & 3), d[2] = (v & 31) << 3 | (v >> 2 & 7);
        } else {
            for (int i = 0; i < 3; ++i) d[i] = at(ca + 2 - i);
        }
        if (blend == R::kRcBlendIter || blend == R::kRcBlendTex) {
            uint32_t ba = a;
            if (blend == R::kRcBlendTex) ba = tc & 0x00300000 ? (t.c[3] ? 256 : 0) : t.c[3] + 1;
            for (int i = 0; i < 3; ++i) c[i] = (c[i] * ba + d[i] * (256 - ba)) >> 8;
        } else if (blend == R::kRcBlendConst) {
            const uint32_t bs = R3(R::kBlendSrc), bd = R3(R::kBlendDst);
            for (int i = 0; i < 3; ++i) {
                const uint32_t fs = bs >> (16 - 8 * i) & 255, fd = bd >> (16 - 8 * i) & 255;
                if ((fs != 0 && fs != 255) || (fd != 0 && fd != 255)) fail("constant blend factors %x %x", bs, bd);
                c[i] = std::min(255u, (fs ? c[i] : 0) + (fd ? d[i] : 0));
            }
        }
        if (dbg_px) printf("  model %d,%d: colour %02x%02x%02x alpha %u dst %02x%02x%02x\n", px, y, c[0], c[1], c[2], a, d[0], d[1], d[2]);
        if (cpp == 2) {
            const uint32_t v = (c[0] >> 3) << 11 | (c[1] >> 2) << 5 | c[2] >> 3;
            at(ca) = static_cast<uint8_t>(v), at(ca + 1) = static_cast<uint8_t>(v >> 8);
        } else {
            for (int i = 0; i < 3; ++i) at(ca + 2 - i) = static_cast<uint8_t>(c[i]);
        }
    }
};

} // namespace emu
