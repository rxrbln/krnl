// Model of the Intel Gen3 drawing engines for host tests, from the command definitions and texture layouts in Mesa: ring
// buffer, 2D fills and copies, triangles from inline vertices, pixel shaders, samplers, stencil and blending. It stands
// for the documented behaviour, not for a real chip: level of detail and precision are ideal.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/test/model.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace emu {

// A pixel shader: declarations, texture and arithmetic instructions of three dwords each
struct Shader {
    struct Reg {
        Color v;
    };
    std::vector<uint32_t> dw;
    uint32_t declared_t = 0, declared_s = 0, sampler_type[16] = {};
    uint8_t t_mask[11] = {};
    std::function<void(const char*, uint32_t, uint32_t)> fail;

    // Checks what does not depend on the pixel
    void verify() {
        uint32_t alu = 0, tex = 0, dcl = 0;
        for (size_t i = 0; i + 2 < dw.size(); i += 3) {
            const uint32_t op = dw[i] >> 24 & 31, type = dw[i] >> 19 & 7, nr = dw[i] >> 14 & 15;
            if (op == 0x19) {
                ++dcl;
                if (alu || tex) fail("declaration after instructions", 0, 0);
                if (type == 3) declared_s |= 1u << nr, sampler_type[nr] = dw[i] >> 22 & 3;
                else if (type == 1 && nr < 11) declared_t |= 1u << nr, t_mask[nr] = dw[i] >> 10 & 15;
                else fail("declaration of register type %u, %u", type, nr);
            } else if (op >= 0x15 && op <= 0x18) {
                ++tex;
            } else {
                ++alu;
            }
        }
        if (alu > 64 || tex > 32 || dcl > 27 || dw.size() % 3 || dw.empty()) fail("program of %u arithmetic and %u texture instructions", alu, tex);
    }
    // t: interpolated registers, sample: unit, register of the coordinates, projected
    Color run(const Color* t, const Color* constants, uint32_t have, const std::function<Color(uint32_t, uint32_t, bool, const Color*)>& sample,
              bool* killed = nullptr, bool* wrote_depth = nullptr, double* out_depth = nullptr) const {
        Color r[16] = {}, u[4] = {}, out = {};
        uint32_t written[16] = {}, u_written[4] = {}, out_mask = 0;
        if (killed) *killed = false;
        if (wrote_depth) *wrote_depth = false;
        for (size_t i = 0; i + 2 < dw.size(); i += 3) {
            const uint32_t a0 = dw[i], a1 = dw[i + 1], a2 = dw[i + 2], op = a0 >> 24 & 31, dt = a0 >> 19 & 7, dn = a0 >> 14 & 15;
            if (op == 0x19 || op == 0) continue;
            Color v{};
            uint32_t mask = a0 >> 10 & 15;
            if (op == 0x18) { // TEXKILL
                const uint32_t ct = a1 >> 24 & 7, cn = a1 >> 17 & 15;
                const Color& kv = (ct == 0) ? r[cn & 15] : (ct == 1 && cn < 11) ? t[cn] : (fail("texkill reg %u %u", ct, cn), r[0]);
                for (int k = 0; k < 4; ++k) u_written[k] = 0; // texture ops invalidate unpreserved U regs
                if (kv.c[0] < 0.0 || kv.c[1] < 0.0 || kv.c[2] < 0.0 || kv.c[3] < 0.0) {
                    if (killed) *killed = true;
                    return out;
                }
                continue;
            }
            if (op == 0x15 || op == 0x16 || op == 0x17) {
                const uint32_t unit = a0 & 15, ct = a1 >> 24 & 7, cn = a1 >> 17 & 15;
                if ((ct == 0 ? (written[cn] & 3) != 3 : ct != 1 || !(declared_t >> cn & 1)) || !(declared_s >> unit & 1) || dt) return fail("texture instruction %x %x", a0, a1), out;
                for (int k = 0; k < 4; ++k) u_written[k] = 0; // texture ops invalidate unpreserved U regs
                v = sample(unit, cn, op == 0x16, ct ? nullptr : &r[cn]), mask = 15;
            } else {
                int constant = -1;
                auto src = [&](uint32_t type, uint32_t nr, uint32_t sel) {
                    Color base{}, c{};
                    uint32_t valid = 15;
                    if (type == 0) base = r[nr & 15], valid = written[nr & 15];
                    else if (type == 1 && nr < 11 && (declared_t >> nr & 1)) base = t[nr], valid = t_mask[nr];
                    else if (type == 2 && (have >> nr & 1)) base = constants[nr];
                    else if (type == 6 && nr < 3) base = u[nr], valid = u_written[nr];
                    else fail("source register type %u, %u", type, nr);
                    if (type == 2 && constant >= 0 && constant != static_cast<int>(nr)) fail("constants %u and %u in one instruction", nr, static_cast<uint32_t>(constant));
                    if (type == 2) constant = static_cast<int>(nr);
                    for (int k = 0; k < 4; ++k) {
                        const uint32_t s = sel >> (12 - 4 * k) & 15, ch = s & 7;
                        if (ch > 5 || (ch < 4 && !(valid >> ch & 1) && reads(op, mask, k))) fail("component %u of register %u is not there", ch, type << 8 | nr);
                        c.c[k] = (ch < 4 ? base.c[ch] : ch == 5 ? 1 : 0) * (s & 8 ? -1 : 1);
                    }
                    return c;
                };
                const int n = (op == 2 || op == 8 || op == 9 || op == 10 || op == 11 || op == 12 || op == 16 || op == 17 || op == 18) ? 1
                            : (op == 4 || op == 5 || op == 13) ? 3 : 2;
                const Color a = src(a0 >> 7 & 7, a0 >> 2 & 31, a1 >> 16);
                const Color b = n > 1 ? src(a1 >> 13 & 7, a1 >> 8 & 31, (a1 & 255) << 8 | a2 >> 24) : Color{};
                const Color c = n > 2 ? src(a2 >> 21 & 7, a2 >> 16 & 31, a2 & 0xffff) : Color{};
                const double dot2 = a.c[0] * b.c[0] + a.c[1] * b.c[1];
                const double dot3 = dot2 + a.c[2] * b.c[2];
                for (int k = 0; k < 4; ++k) {
                    switch (op) {
                    case 1: v.c[k] = a.c[k] + b.c[k]; break;
                    case 2: v.c[k] = a.c[k]; break;
                    case 3: v.c[k] = a.c[k] * b.c[k]; break;
                    case 4: v.c[k] = a.c[k] * b.c[k] + c.c[k]; break;
                    case 5: v.c[k] = dot2 + c.c[k]; break;
                    case 6: v.c[k] = dot3; break;
                    case 7: v.c[k] = dot3 + a.c[3] * b.c[3]; break;
                    case 8: v.c[k] = a.c[k] - std::floor(a.c[k]); break;
                    case 9: v.c[k] = a.c[0] != 0.0 ? (1.0 / a.c[0]) : 0.0; break;
                    case 10: v.c[k] = a.c[0] != 0.0 ? (1.0 / std::sqrt(std::fabs(a.c[0]))) : 0.0; break;
                    case 11: v.c[k] = std::exp2(a.c[0]); break;
                    case 12: v.c[k] = a.c[0] != 0.0 ? std::log2(std::fabs(a.c[0])) : -1e30; break;
                    case 13: v.c[k] = a.c[k] >= 0.0 ? b.c[k] : c.c[k]; break;
                    case 14: v.c[k] = std::min(a.c[k], b.c[k]); break;
                    case 15: v.c[k] = std::max(a.c[k], b.c[k]); break;
                    case 16: v.c[k] = std::floor(a.c[k]); break;
                    case 17: v.c[k] = std::fmod(a.c[k], 1.0); break;
                    case 18: v.c[k] = std::trunc(a.c[k]); break;
                    case 19: v.c[k] = a.c[k] >= b.c[k] ? 1.0 : 0.0; break;
                    case 20: v.c[k] = a.c[k] < b.c[k] ? 1.0 : 0.0; break;
                    default: return fail("operation %u", op, 0), out;
                    }
                    if (a0 & 1u << 22) v.c[k] = sat(v.c[k]);
                }
            }
            if (dt == 5 && !dn) { // oD depth output (.w)
                if ((mask & 8u) && wrote_depth && out_depth) *wrote_depth = true, *out_depth = v.c[3];
                continue;
            }
            if (dt == 6 && dn < 3) {
                for (int k = 0; k < 4; ++k)
                    if (mask >> k & 1) u[dn].c[k] = v.c[k];
                u_written[dn] |= mask;
                continue;
            }
            if (dt != 0 && !(dt == 4 && !dn)) return fail("destination register type %u, %u", dt, dn), out;
            Color& to = dt ? out : r[dn];
            for (int k = 0; k < 4; ++k)
                if (mask >> k & 1) to.c[k] = v.c[k];
            (dt ? out_mask : written[dn]) |= mask;
        }
        if (out_mask != 15 && !(wrote_depth && *wrote_depth)) fail("components %x of the colour", out_mask, 0);
        for (double& k : out.c) k = sat(k);
        return out;
    }
    static bool reads(uint32_t op, uint32_t mask, int k) {
        if (op == 5) return k < 2 || (mask >> k & 1);
        if (op == 6) return k < 3;
        if (op == 7) return true;
        if (op >= 9 && op <= 12) return k == 0;
        return (mask >> k & 1) != 0;
    }
};

struct Card {
    bool i945 = false;
    std::vector<uint8_t> vram;
    bool status_in_gtt = false; // G33 and Pineview have the status page in graphics memory, the others in system memory
    uint8_t* system = nullptr;  // memory at the physical address system_pa
    uint32_t system_pa = 0, system_size = 0;
    std::function<void(const std::string&)> error;

    std::map<uint32_t, uint32_t> reg;
    uint32_t head = 0, busy = 0;
    bool render_dirty = false, blit_dirty = false; // caches
    struct Range {
        uint32_t from, to;
    };
    std::vector<Range> drawn; // since the map cache was dropped
    std::map<uint32_t, uint64_t> cached; // content of a texture by address, since then
    uint64_t triangles = 0, packets = 0, kicks = 0, fills = 0, blits = 0, flushes = 0;

    void fail(const char* f, uint32_t a = 0, uint32_t b = 0) {
        char t[160];
        snprintf(t, sizeof(t), f, a, b);
        error(t);
    }
    bool clean() const { return !render_dirty && !blit_dirty; }

    // --- registers and ring ---
    uint32_t read(uint32_t off) {
        if (off != 0x2034) return reg[off];
        if (busy) --busy; // the head moves on after some reads
        return busy ? reg[0x12034] : head;
    }
    void write(uint32_t off, uint32_t v) {
        reg[off] = v;
        if (off == 0x2034) head = v & 0x1ffffc;
        if (off == 0x2030 && (reg[0x203c] & 1)) run(v);
    }
    uint32_t load(uint64_t at, uint32_t n) {
        uint32_t v = 0;
        if (at + n > vram.size()) return fail("access outside of the memory, %x", static_cast<uint32_t>(at)), 0;
        memcpy(&v, &vram[at], n);
        return v;
    }
    void store(uint64_t at, uint32_t v, uint32_t n) {
        if (at + n > vram.size()) return fail("access outside of the memory, %x", static_cast<uint32_t>(at));
        memcpy(&vram[at], &v, n);
    }
    void run(uint32_t tail) {
        ++kicks;
        const uint32_t size = (reg[0x203c] & 0x1ff000) + 4096, start = reg[0x2038];
        if (tail & 7) return fail("ring tail %x", tail);
        reg[0x12034] = head, busy = 8;
        std::vector<uint32_t> dw;
        while (head != tail) dw.push_back(load(start + head, 4)), head = (head + 4) & (size - 1);
        for (size_t i = 0; i < dw.size();) {
            const uint32_t n = length(dw[i]);
            if (!n) return fail("command %x", dw[i]);
            if (i + n > dw.size()) return fail("command %x of %u dwords is cut off", dw[i], n);
            ++packets, execute(&dw[i], n);
            i += n;
        }
    }
    static uint32_t length(uint32_t c) {
        const uint32_t op = c >> 24 & 31;
        switch (c >> 29) {
        case 0: return (c >> 23) == 0x21 ? (c & 63) + 2 : (c >> 23) < 0x10 ? 1 : 0;
        case 2: return (c & 255) + 2;
        case 3: break;
        default: return 0;
        }
        if (op < 0x1d) return 1;
        if (op == 0x1f) return c >> 18 & 63 ? 0 : (c & 0x3ffff) + 2; // triangle lists with their vertices
        if (op != 0x1d) return 0;
        switch (c >> 16 & 255) {
        case 0x04: return (c & 15) + 2;
        case 0x05: return (c & 511) + 2;
        default: return (c & 63) + 2;
        }
    }

    // --- commands ---
    uint32_t s[7] = {}, seen = 0; // immediate state, what has been sent of the state that has no default
    uint32_t color_buf[2] = {}, depth_buf[2] = {}, dst_vars = 0, draw_rect[4] = {}, scissor[2] = {}, stipple = 0, blend_color = 0;
    bool scissor_on = false;
    uint32_t logic = 0xc, test_mask = 255, write_mask = 255;
    uint32_t back = 0, back_masks = 0, alpha_blend = 0; // fields as in their commands
    uint32_t map[16][3] = {}, sampler[16][3] = {}, maps = 0, samplers = 0, constants_set = 0;
    Color constants[32] = {};
    Shader shader;

    static void modify(uint32_t& to, uint32_t v, uint32_t enable, uint32_t field) {
        if (v & enable) to = (to & ~field) | (v & field);
    }
    void execute(const uint32_t* p, uint32_t n) {
        const uint32_t c = p[0];
        if (!(c >> 29)) {
            switch (c >> 23) {
            case 0: case 2: break;
            case 4:
                ++flushes;
                if (!(c & 4)) render_dirty = blit_dirty = false;
                if (c & 1) cached.clear(), drawn.clear();
                break;
            case 0x21: {
                const uint32_t page = reg[0x2080], at = page + (p[1] & 0xffc);
                if (page & 0xfff) fail("status page %x", page);
                if (status_in_gtt) store(at, p[2], 4);
                else if (at >= system_pa && at - system_pa + 4 <= system_size) memcpy(system + (at - system_pa), &p[2], 4);
                else fail("status page %x is not in the memory of the driver", page);
                break;
            }
            default: fail("command %x", c);
            }
            return;
        }
        if (c >> 29 == 2) return blit(p, n);
        if (c >> 24 == 0x7f) return draw(p + 1, n - 1);
        switch (c >> 24 & 31) {
        case 0x06: case 0x07: seen |= c >> 24 == 0x66 ? 1 : 2; return;
        case 0x08: modify(back, c, 1u << 23, 255u << 15), modify(back, c, 1u << 14, 0xfffu << 2), modify(back, c, 2, 1); return;
        case 0x09: modify(back_masks, c, 1u << 17, 0xff00), modify(back_masks, c, 1u << 16, 0xff); return;
        case 0x0b:
            modify(alpha_blend, c, 1u << 23, 1u << 22), modify(alpha_blend, c, 1u << 21, 7u << 16);
            modify(alpha_blend, c, 1u << 11, 15u << 6), modify(alpha_blend, c, 1u << 5, 15);
            return;
        case 0x0d:
            if (c & 1u << 23) logic = c >> 18 & 15;
            if (c & 1u << 17) test_mask = c >> 8 & 255;
            if (c & 1u << 16) write_mask = c & 255;
            return;
        case 0x16:
            if (c != (0x76000000u | 7u << 21 | 6u << 18 | 5u << 15 | 4u << 12 | 3u << 9 | 2u << 6 | 1u << 3)) fail("coordinate sets %x", c);
            seen |= 4;
            return;
        case 0x1c:
            if ((c >> 19 & 31) == 0x10) scissor_on = c & 2 ? c & 1 : scissor_on;
            else if ((c >> 19 & 31) == 0x11) { if (c & 1) fail("depth rectangle %x", c); }
            else fail("command %x", c);
            return;
        case 0x1d: break;
        default: return fail("command %x", c);
        }
        switch (c >> 16 & 255) {
        case 0x00: case 0x01: {
            auto& to = c >> 16 & 1 ? sampler : map;
            uint32_t at = 2;
            for (uint32_t u = 0; u < 16; ++u)
                for (uint32_t i = 0; i < 3 && (p[1] >> u & 1); ++i) at < n ? void(to[u][i] = p[at++]) : fail("length of %x", c);
            if (at != n) fail("length of %x", c);
            (c >> 16 & 1 ? samplers : maps) = p[1];
            break;
        }
        case 0x04: {
            uint32_t at = 1;
            for (uint32_t i = 0; i < 8; ++i)
                if (c >> (4 + i) & 1) {
                    if (i == 7 || at >= n) return fail("immediate state %x", c);
                    s[i] = p[at++], seen |= 0x100u << i;
                }
            if (at != n) fail("length of %x", c);
            break;
        }
        case 0x05:
            shader = {};
            shader.fail = [this](const char* f, uint32_t a, uint32_t b) { fail(f, a, b); };
            shader.dw.assign(p + 1, p + n), shader.verify();
            break;
        case 0x06: {
            uint32_t at = 2;
            for (uint32_t i = 0; i < 32; ++i)
                for (int k = 0; k < 4 && (p[1] >> i & 1); ++k) {
                    if (at >= n) return fail("length of %x", c);
                    constants[i].c[k] = f32(p[at++]);
                }
            constants_set |= p[1];
            if (at != n) fail("length of %x", c);
            break;
        }
        case 0x07: if (n != 2 || p[1]) fail("indirect state"); break;
        case 0x80: memcpy(draw_rect, p + 1, 16), seen |= 8; break;
        case 0x81: scissor[0] = p[1], scissor[1] = p[2]; break;
        case 0x83: stipple = p[1]; break;
        case 0x85: dst_vars = p[1], seen |= 16; break;
        case 0x88: blend_color = p[1]; break;
        case 0x8e:
            if ((p[1] & 0x00f00003) || (p[2] & 3) || (p[1] >> 24 != 3 && p[1] >> 24 != 7)) return fail("buffer %x at %x", p[1], p[2]);
            memcpy(p[1] >> 24 == 3 ? color_buf : depth_buf, p + 1, 8);
            break;
        case 0x98: case 0x99: case 0x9a: break;
        default: fail("command %x", c);
        }
    }
    static double f32(uint32_t b) {
        float f;
        memcpy(&f, &b, 4);
        return f;
    }

    // --- 2D ---
    void blit(const uint32_t* p, uint32_t n) {
        const uint32_t op = p[0] >> 22 & 127, depth = p[1] >> 24 & 3, cpp = depth == 3 ? 4 : depth ? 2 : 1, rop = p[1] >> 16 & 255;
        const uint32_t mask = cpp == 4 ? (p[0] & 1u << 20 ? 0xffffffu : 0) | (p[0] & 1u << 21 ? 0xff000000u : 0) : ~0u;
        const uint32_t pitch = p[1] & 0xffff, x0 = p[2] & 0xffff, y0 = p[2] >> 16, x1 = p[3] & 0xffff, y1 = p[3] >> 16;
        if (render_dirty) fail("2D operation while the render cache is dirty");
        if (pitch >= 0x8000 || x0 >= x1 || y0 >= y1) return fail("2D rectangle %x to %x", p[2], p[3]);
        auto put = [&](uint32_t x, uint32_t y, uint32_t v) {
            const uint64_t at = uint64_t{p[4]} + uint64_t{y} * pitch + x * cpp;
            store(at, (v & mask) | (load(at, cpp) & ~mask), cpp);
        };
        blit_dirty = true;
        const uint32_t w = x1 - x0, h = y1 - y0;
        if (op == 0x50 && n == 6 && rop == 0xf0) {
            ++fills;
            for (uint32_t y = 0; y < h; ++y)
                for (uint32_t x = 0; x < w; ++x) put(x0 + x, y0 + y, p[5]);
        } else if (op == 0x53 && n == 8 && rop == 0xcc) {
            ++blits;
            const uint32_t sx = p[5] & 0xffff, sy = p[5] >> 16, sp = p[6] & 0xffff;
            auto pixel = [&](uint32_t x, uint32_t y) { return load(uint64_t{p[7]} + uint64_t{sy + y} * sp + (sx + x) * cpp, cpp); };
            std::vector<uint32_t> px;
            if (p[4] == p[7]) // the order follows the coordinates of one surface
                for (uint32_t i = 0; i < w * h; ++i) px.push_back(pixel(i % w, i / w));
            for (uint32_t i = 0; i < w * h; ++i) put(x0 + i % w, y0 + i / w, px.empty() ? pixel(i % w, i / w) : px[i]);
        } else if (op == 0x71 && rop == 0xcc) {
            ++blits;
            const uint32_t row = (w + 15) / 16 * 2;
            if (7 + (row * h + 3) / 4 > n) return fail("data of an immediate copy");
            const auto* bits = reinterpret_cast<const uint8_t*>(p + 7);
            for (uint32_t y = 0; y < h; ++y)
                for (uint32_t x = 0; x < w; ++x) put(x0 + x, y0 + y, bits[y * row + x / 8] >> (7 - (x & 7)) & 1 ? p[6] : p[5]);
        } else {
            fail("2D command %x %x", p[0], p[1]);
        }
    }

    // --- textures ---
    struct Tmu {
        uint32_t at, fmt, pitch, max_lod, ss2, ss3, border, type, cpp; // type: 2D, cube, volume
        int w, h, d;
        bool block, rect;
        int dxt;
    } tmu[16];
    static int part(int v, uint32_t l) { return std::max(v >> l, 1); }

    // Where a level and face or slice is, in texels from the first one, as Mesa's miptree layouts place them
    void place(const Tmu& t, uint32_t level, int layer, int& x, int& y) const {
        x = y = 0;
        const int ah = t.block ? 4 : 2, aw = 4;
        auto up = [](int v, int a) { return (v + a - 1) / a * a; };
        if (t.type == 1 && i945 && t.block) {
            static constexpr int kBottom[6] = {16, 40, 24, 48, 32, 56}; // +x -x +y -y +z -z
            const int dim = t.w, total = dim >= 4 ? dim * 4 + 4 : 4;
            static constexpr int kFirst[6][2] = {{0, 0}, {0, 2}, {1, 0}, {1, 2}, {1, 1}, {1, 3}}, kStep[6][2] = {{0, 2}, {0, 2}, {-1, 2}, {-1, 2}, {-1, 1}, {-1, 1}};
            x = kFirst[layer][0] * dim, y = kFirst[layer][1] * dim;
            if (dim == 4 && layer >= 4) y = total - 4, x = (layer - 4) * 8;
            else if (dim < 4) y = total - 4, x = layer * 8;
            for (int d = dim; level; --level) {
                d >>= 1;
                if (d == 4 && layer >= 4) y = total - 4, x = (layer - 4) * 8;
                else if (d == 4 && layer >= 2) y += 12, x -= 8;
                else if (d == 2) y = total - 4, x = kBottom[layer];
                else if (d == 1) x += 48;
                else x += kStep[layer][0] * d, y += kStep[layer][1] * d;
            }
        } else if (t.type == 1) {
            static constexpr int kFirst[6][2] = {{0, 0}, {0, 2}, {1, 0}, {1, 2}, {1, 1}, {1, 3}}, kStep[6][2] = {{0, 2}, {0, 2}, {-1, 2}, {-1, 2}, {-1, 1}, {-1, 1}};
            const int dim = t.block ? std::max(t.w, 4) : t.w; // faces of less than a block are one apart, as in Gallium
            x = kFirst[layer][0] * dim, y = kFirst[layer][1] * dim;
            for (int d = t.w; level; --level) d >>= 1, x += kStep[layer][0] * d, y += kStep[layer][1] * d;
        } else if (t.type == 2 && !i945) {
            int slice = 0;
            for (uint32_t l = 0; l < 9; ++l) {
                if (l == level) y = slice;
                slice += std::max(2, up(part(t.h, l), ah));
            }
            y += layer * slice;
        } else if (t.type == 2) {
            int px = t.w, nx = 1, py = std::max(t.h, 2);
            for (uint32_t l = 0; l < level; ++l) {
                y += (part(t.d, l) + nx - 1) / nx * up(py, 2);
                if (px > 4) px >>= 1, nx <<= 1;
                if (py > 2) py >>= 1;
            }
            y += layer / nx * up(py, 2), x = layer % nx * up(px, 4);
        } else {
            for (uint32_t l = 0; l < level; ++l) {
                if (i945 && l == 1) x += up(part(t.w, 1), aw);
                else y += up(part(t.h, l), ah);
            }
        }
    }
    void latch(uint32_t u) {
        Tmu& t = tmu[u];
        if (!(maps >> u & 1) || !(samplers >> u & 1)) return fail("unit %u without a map", u);
        t.at = map[u][0], t.fmt = map[u][1] >> 3 & 0x7f, t.h = static_cast<int>(map[u][1] >> 21) + 1, t.w = static_cast<int>(map[u][1] >> 10 & 0x7ff) + 1;
        t.pitch = ((map[u][2] >> 21) + 1) * 4, t.max_lod = map[u][2] >> 9 & 63, t.d = static_cast<int>(map[u][2] & 0xff) + 1;
        t.ss2 = sampler[u][0], t.ss3 = sampler[u][1], t.border = sampler[u][2], t.type = shader.sampler_type[u], t.rect = !(t.ss3 & 32);
        const uint32_t surface = t.fmt >> 4, kind = t.fmt & 15;
        t.block = surface == 6, t.cpp = surface == 3 ? 4 : surface == 2 ? 2 : 0, t.dxt = kind == 0 ? 1 : kind == 1 ? 3 : 5;
        if (t.block ? kind > 2 : surface == 3 ? kind > 3 : surface != 2 || kind > 2) return fail("map format %x", map[u][1]);
        if (t.block) t.cpp = t.dxt == 1 ? 8 : 16;
        if (map[u][1] & 7) fail("map %x is tiled", map[u][1]);
        if (t.at & 3) fail("map at %x", t.at);
        if ((t.ss3 >> 1 & 15) != u) fail("sampler %u has another map", u);
        if (t.type == 1 && ((map[u][2] >> 15 & 63) != 63 || (t.ss3 >> 6 & 0x1ff) != 0222 || t.w != t.h || t.w & (t.w - 1))) fail("cube map of unit %u", u);
        if (t.rect && (t.ss2 >> 20 & 3)) fail("levels of a rectangle");
        uint64_t h = 1469598103934665603ull;
        for (int y = 0; y < (t.block ? (t.h + 3) / 4 : t.h); ++y)
            for (uint32_t x = 0; x + 2 <= (t.block ? static_cast<uint32_t>(t.w + 3) / 4 : static_cast<uint32_t>(t.w)) * t.cpp; x += 2) h = (h ^ load(t.at + static_cast<uint32_t>(y) * t.pitch + x, 2)) * 1099511628211ull;
        auto [it, fresh] = cached.emplace(t.at, h);
        if (!fresh && it->second != h) fail("unit %u has an older content of the texture in its cache", u);
    }
    Color texel(const Tmu& t, uint32_t level, int face, int x, int y, int z) {
        const int n[3] = {part(t.w, level), part(t.h, level), t.type == 2 ? part(t.d, level) : 1};
        int v[3] = {x, y, z};
        if (t.type == 1) {
            over_edge(v[0], v[1], n[0]), v[2] = face;
        } else {
            for (int i = 0; i < (t.type == 2 ? 3 : 2); ++i) {
                const uint32_t mode = t.ss3 >> (12 - 3 * i) & 7;
                int& c = v[i];
                const int m = n[i];
                switch (mode) {
                case 0: c = ((c % m) + m) % m; break;
                case 1: c = ((c % (2 * m)) + 2 * m) % (2 * m), c = c < m ? c : 2 * m - 1 - c; break;
                case 2: c = std::clamp(c, 0, m - 1); break;
                case 5: c = std::min(c < 0 ? -1 - c : c, m - 1); break;
                case 4:
                    if (t.type != 2 && (c < 0 || c >= m)) return unpack(t.border);
                    c = std::clamp(c, 0, m - 1); // volumes have none
                    break;
                default: fail("wrap mode %u", mode);
                }
            }
        }
        int px, py;
        place(t, level, v[2], px, py);
        px += v[0], py += v[1];
        const uint64_t at = t.at + (t.block ? static_cast<uint64_t>(py / 4) * t.pitch + static_cast<uint64_t>(px / 4) * t.cpp : static_cast<uint64_t>(py) * t.pitch + static_cast<uint64_t>(px) * t.cpp);
        for (const Range& r : drawn)
            if (at >= r.from && at < r.to) return fail("a texture at %x that was drawn to, without a flush", t.at), Color{};
        if (t.block) return load(at + t.cpp - 4, 4), dxt_texel(&vram[std::min<uint64_t>(at, vram.size() - 16)], t.dxt, (v[1] & 3) * 4 + (v[0] & 3));
        const uint32_t p = load(at, t.cpp);
        auto f = [p](int shift, int bits) { return (p >> shift & ((1u << bits) - 1)) / static_cast<double>((1u << bits) - 1); };
        if (t.cpp == 4) { // MT_32BIT_ARGB8888, ABGR8888, XRGB8888, XBGR8888 (Mesa i915_reg.h)
            const Color c = unpack(p);
            const bool bgr = t.fmt & 1, opaque = t.fmt & 2;
            return {{bgr ? c.c[2] : c.c[0], c.c[1], bgr ? c.c[0] : c.c[2], opaque ? 1 : c.c[3]}};
        }
        switch (t.fmt & 15) {
        case 0: return {{f(11, 5), f(5, 6), f(0, 5), 1}};
        case 1: return {{f(10, 5), f(5, 5), f(0, 5), f(15, 1)}};
        default: return {{f(8, 4), f(4, 4), f(0, 4), f(12, 4)}};
        }
    }
    // Directions of a face: the major axis, s and t (GL 2.1 table 3.21)
    static const int (&axes(int face))[3][3] {
        static constexpr int k[6][3][3] = {{{1, 0, 0}, {0, 0, -1}, {0, -1, 0}}, {{-1, 0, 0}, {0, 0, 1}, {0, -1, 0}}, {{0, 1, 0}, {1, 0, 0}, {0, 0, 1}},
                                           {{0, -1, 0}, {1, 0, 0}, {0, 0, -1}}, {{0, 0, 1}, {1, 0, 0}, {0, -1, 0}}, {{0, 0, -1}, {-1, 0, 0}, {0, -1, 0}}};
        return k[face];
    }
    // CLAMP_EDGE on all three axes of a cube map keeps the filter inside of the face
    static void over_edge(int& x, int& y, int n) { x = std::clamp(x, 0, n - 1), y = std::clamp(y, 0, n - 1); }
    static int face_of(const double* c) {
        const double a[3] = {std::fabs(c[0]), std::fabs(c[1]), std::fabs(c[2])};
        const int axis = a[0] >= a[1] && a[0] >= a[2] ? 0 : a[1] >= a[2] ? 1 : 2;
        return axis * 2 + (c[axis] < 0);
    }
    static void on_face(const double* c, int face, double* o) {
        double v[3] = {};
        for (int i = 0; i < 3; ++i)
            for (int k = 0; k < 3; ++k) v[i] += axes(face)[i][k] * c[k];
        o[0] = (v[1] / v[0] + 1) / 2, o[1] = (v[2] / v[0] + 1) / 2, o[2] = 0;
    }
    Color plane(const Tmu& t, uint32_t level, int face, const double* c, bool lin) {
        const int n[3] = {part(t.w, level), part(t.h, level), t.type == 2 ? part(t.d, level) : 1}, dims = t.type == 2 ? 3 : 2;
        int i0[3] = {};
        double f[3] = {};
        for (int i = 0; i < dims; ++i) {
            const double v = c[i] * (t.rect ? 1 : n[i]) - (lin ? 0.5 : 0);
            i0[i] = static_cast<int>(std::floor(v)), f[i] = lin ? v - i0[i] : 0;
        }
        Color r{};
        for (int k = 0; k < (lin ? 1 << dims : 1); ++k) {
            double w = 1;
            for (int i = 0; i < dims; ++i) w *= k >> i & 1 ? f[i] : 1 - f[i];
            if (w == 0) continue;
            const Color x = texel(t, level, face, i0[0] + (k & 1), i0[1] + (k >> 1 & 1), i0[2] + (k >> 2));
            for (int q = 0; q < 4; ++q) r.c[q] += x.c[q] * w;
        }
        return r;
    }
    // c: coordinates at the pixel and at the three pixels that give the level of detail
    Color sample(uint32_t u, const double c[4][3]) {
        const Tmu& t = tmu[u];
        const int face = t.type == 1 ? face_of(c[0]) : 0;
        double p[4][3], rho = 0;
        for (int i = 0; i < 4; ++i) t.type == 1 ? on_face(c[i], face, p[i]) : void(memcpy(p[i], c[i], sizeof(p[i])));
        const double size[3] = {t.rect ? 1.0 : t.w, t.rect ? 1.0 : t.h, t.type == 2 ? static_cast<double>(t.d) : 0.0};
        for (int i = 2; i < 4; ++i) {
            double d = 0;
            for (int k = 0; k < 3; ++k) d += std::pow((p[i][k] - p[1][k]) * size[k], 2);
            rho = std::max(rho, std::sqrt(d));
        }
        const uint32_t mip = t.ss2 >> 20 & 3, mag = t.ss2 >> 17 & 7, min = t.ss2 >> 14 & 7;
        if (mip == 2 || mag > 1 || min > 1) return fail("filter %x is not modelled", t.ss2), Color{};
        const double bias = static_cast<int32_t>((t.ss2 >> 5 & 0x1ff) << 23) / static_cast<double>(1 << 23) / 16;
        const double lo = (t.ss3 >> 24) / 16.0, hi = t.max_lod / 4.0;
        const double lod = std::min(std::max(std::log2(std::max(rho, 1e-9)) + bias, lo), hi);
        // Magnified at a level of detail of 0 at most for all filters, as Intel documents its sampler (DG1 PRM vol 9,
        // "Min/Mag Determination"), not GL 1.x's 0.5 for a linear magnification with nearest mipmaps
        const bool minify = lod > 0;
        const bool lin = minify ? min : mag;
        if (!minify || !mip) return plane(t, 0, face, p[0], lin);
        if (mip == 1) return plane(t, static_cast<uint32_t>(std::ceil(lod + 0.5) - 1), face, p[0], lin);
        const double l = std::floor(lod);
        Color a = plane(t, static_cast<uint32_t>(l), face, p[0], lin);
        if (lod == l) return a;
        const Color b = plane(t, static_cast<uint32_t>(l) + 1, face, p[0], lin);
        for (int k = 0; k < 4; ++k) a.c[k] += (b.c[k] - a.c[k]) * (lod - l);
        return a;
    }

    // --- triangles ---
    struct Vtx {
        double x, y, z, w;
        Color t[11]; // as the interpolated registers: coordinates, diffuse, specular, fog in w
    };
    void draw(const uint32_t* p, uint32_t dwords) {
        if ((seen & 0x7c1f) != 0x7c1f) fail("draw before all of the state, %x", seen);
        if ((s[4] >> 6 & 7) != 2 || (s[4] >> 13 & 3) != 1 || !(s[4] & 1u << 10) || s[3]) return fail("vertices %x", s[4]);
        if (blit_dirty) fail("triangles while the 2D engine writes");
        if ((dst_vars >> 16 & 0xff) != 0x88) fail("pixel centres %x", dst_vars);
        uint32_t size = 5 + (s[4] >> 11 & 1) + (s[4] >> 2 & 1), comps[8] = {};
        for (uint32_t u = 0; u < 8; ++u) {
            const uint32_t k = s[2] >> (4 * u) & 15;
            if (k != 15 && k > 2) fail("coordinates %x", s[2]);
            size += comps[u] = k == 15 ? 0 : k + 2;
        }
        if (!dwords || dwords % (size * 3)) return fail("%u dwords of triangles with %u per vertex", dwords, size);
        for (uint32_t u = 0; u < 8; ++u) {
            if (shader.declared_s >> u & 1) latch(u);
            static constexpr uint32_t kNeeds[5] = {0, 0, 3, 7, 15};
            if ((shader.declared_t >> u & 1) && (shader.t_mask[u] & ~kNeeds[comps[u]])) fail("coordinates %u of %u components", u, comps[u]);
        }
        if ((shader.declared_t >> 9 & 1) > (s[4] >> 11 & 1) || (shader.declared_t >> 10 & 1) > (s[4] >> 2 & 1)) fail("specular or fog is not in the vertices");
        const bool depth = (s[6] >> 19 & 1) || (s[5] >> 2 & 3);
        const uint32_t cw = (s[6] >> 2 & 1), ch = draw_rect[2] >> 16;
        if (cw) drawn.push_back({color_buf[1], color_buf[1] + (color_buf[0] & 0x3ffc) * (ch + 1)});
        if (depth) drawn.push_back({depth_buf[1], depth_buf[1] + (depth_buf[0] & 0x3ffc) * (ch + 1)});
        render_dirty = true;
        std::vector<Vtx> v(dwords / size);
        for (Vtx& o : v) {
            o = {};
            o.x = f32(*p++), o.y = f32(*p++), o.z = f32(*p++), o.w = f32(*p++), o.t[8] = unpack(*p++);
            if (s[4] >> 11 & 1) o.t[9] = unpack(*p++);
            if (s[4] >> 2 & 1) o.t[10].c[3] = f32(*p++);
            for (uint32_t u = 0; u < 8; ++u) {
                o.t[u].c[3] = 1;
                for (uint32_t k = 0; k < comps[u]; ++k) o.t[u].c[k] = f32(*p++);
            }
        }
        for (size_t i = 0; i < v.size(); i += 3) triangle(&v[i]);
    }
    void triangle(const Vtx* v) {
        ++triangles;
        auto edge = [](const Vtx& a, const Vtx& b, double x, double y) { return (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x); };
        const double area = edge(v[0], v[1], v[2].x, v[2].y);
        if (area == 0) return;
        for (int i = 0; i < 3; ++i)
            if (std::fabs(v[i].x) > 4200 || std::fabs(v[i].y) > 4200) return fail("vertex outside of the range");
        int lo[2] = {0, 0}, hi[2] = {static_cast<int>(draw_rect[2] & 0xffff), static_cast<int>(draw_rect[2] >> 16)};
        if (scissor_on)
            for (int i = 0; i < 2; ++i) lo[i] = std::max(lo[i], static_cast<int>(scissor[0] >> 16 * i & 0xffff)), hi[i] = std::min(hi[i], static_cast<int>(scissor[1] >> 16 * i & 0xffff));
        lo[0] = std::max(lo[0], static_cast<int>(std::floor(std::min({v[0].x, v[1].x, v[2].x})))), hi[0] = std::min(hi[0], static_cast<int>(std::ceil(std::max({v[0].x, v[1].x, v[2].x}))));
        lo[1] = std::max(lo[1], static_cast<int>(std::floor(std::min({v[0].y, v[1].y, v[2].y})))), hi[1] = std::min(hi[1], static_cast<int>(std::ceil(std::max({v[0].y, v[1].y, v[2].y}))));
        auto weights = [&](double x, double y, double* w) {
            for (int i = 0; i < 3; ++i) w[i] = edge(v[(i + 1) % 3], v[(i + 2) % 3], x, y) / area;
        };
        for (int y = lo[1]; y <= hi[1]; ++y)
            for (int x = lo[0]; x <= hi[0]; ++x) {
                double w[3];
                weights(x + 0.5, y + 0.5, w);
                bool in = true;
                for (int i = 0; i < 3 && in; ++i) {
                    const Vtx &a = v[(i + 1) % 3], &b = v[(i + 2) % 3];
                    const double ex = (b.x - a.x) * (area > 0 ? 1 : -1), ey = (b.y - a.y) * (area > 0 ? 1 : -1);
                    in = w[i] > 0 || (w[i] == 0 && (ey < 0 || (ey == 0 && ex > 0))); // left and top edges
                }
                if (!in) continue;
                if ((stipple & 1u << 16) && !(stipple >> (4 * (y & 3) + 3 - (x & 3)) & 1)) continue;
                Color t[11] = {};
                for (int i = 0; i < 3; ++i) // colours and fog are linear on the screen
                    for (int r = 8; r < 11; ++r)
                        for (int k = 0; k < 4; ++k) t[r].c[k] += w[i] * v[i].t[r].c[k];
                auto texture = [&](uint32_t unit, uint32_t reg, bool project, const Color* dependent) {
                    double c[4][3];
                    const int qx = x & ~1, qy = y & ~1;
                    const double at[4][2] = {{x + 0.5, y + 0.5}, {qx + 0.5, qy + 0.5}, {qx + 1.5, qy + 0.5}, {qx + 0.5, qy + 1.5}};
                    // The dependent-read probe has constant coordinates and no mipmaps.
                    if (dependent) {
                        for (auto& row : c)
                            for (unsigned k = 0; k < 3; ++k) row[k] = dependent->c[k];
                        return sample(unit, c);
                    }
                    for (int i = 0; i < 4; ++i) {
                        double pw[3], o[4] = {}, d = 0;
                        weights(at[i][0], at[i][1], pw);
                        for (int j = 0; j < 3; ++j) {
                            const double q = pw[j] * v[j].w;
                            d += q;
                            for (int k = 0; k < 4; ++k) o[k] += q * v[j].t[reg].c[k];
                        }
                        for (int k = 0; k < 3; ++k) c[i][k] = o[k] / (project ? o[3] : d);
                    }
                    return sample(unit, c);
                };
                for (unsigned u = 0; u < 8; ++u) {
                    double denom = 0;
                    for (unsigned j = 0; j < 3; ++j) {
                        const double f = w[j] * v[j].w;
                        denom += f;
                        for (unsigned k = 0; k < 4; ++k) t[u].c[k] += f * v[j].t[u].c[k];
                    }
                    for (unsigned k = 0; k < 4; ++k) t[u].c[k] /= denom;
                }
                bool killed = false, wrote_depth = false;
                double out_depth = 0.0;
                const Color c = shader.run(t, constants, constants_set, texture, &killed, &wrote_depth, &out_depth);
                if (killed) continue;
                const double z = wrote_depth ? out_depth : (w[0] * v[0].z + w[1] * v[1].z + w[2] * v[2].z);
                shade(x, y, z, c, area > 0);
            }
    }
    static bool compare(uint32_t mode, double a, double b) {
        switch (mode & 7) {
        case 1: return false;
        case 2: return a < b;
        case 3: return a == b;
        case 4: return a <= b;
        case 5: return a > b;
        case 6: return a != b;
        case 7: return a >= b;
        default: return true;
        }
    }
    static uint32_t stencil_op(uint32_t op, uint32_t v, uint32_t ref) {
        switch (op & 7) {
        case 1: return 0;
        case 2: return ref;
        case 3: return std::min(v + 1, 255u);
        case 4: return v ? v - 1 : 0;
        case 5: return (v + 1) & 255;
        case 6: return (v - 1) & 255;
        case 7: return ~v & 255;
        default: return v;
        }
    }
    void shade(int x, int y, double z01, Color c, bool cw) {
        const uint32_t s5 = s[5], s6 = s[6];
        if ((s6 >> 31) && !compare(s6 >> 28, std::floor(c.c[3] * 255 + 0.5), s6 >> 20 & 255)) return;
        if ((s6 >> 19 & 1) || (s5 >> 2 & 1)) {
            const bool z24 = (dst_vars >> 2 & 7) == 2, stencil = s5 >> 2 & 1, ztest = s6 >> 19 & 1;
            if (!z24 && (dst_vars >> 2 & 7)) fail("depth format %x", dst_vars);
            if (stencil && !z24) fail("stencil without a stencil buffer");
            const uint32_t n = z24 ? 4 : 2, max = z24 ? 0xffffff : 0xffff;
            const uint64_t at = uint64_t{depth_buf[1]} + static_cast<uint32_t>(y) * (depth_buf[0] & 0x3ffc) + static_cast<uint32_t>(x) * n;
            const uint32_t old = load(at, n), old_z = old & max, old_s = z24 ? old >> 24 : 0, nz = static_cast<uint32_t>(std::floor(sat(z01) * max + 0.5));
            uint32_t ref = s5 >> 16 & 255, ops = s5 >> 4 & 0xfff, tm = test_mask, wm = write_mask;
            if (!cw && (back & 1)) ref = back >> 15 & 255, ops = back >> 2 & 0xfff, tm = back_masks >> 8 & 255, wm = back_masks & 255;
            const bool sp = !stencil || compare(ops >> 9, ref & tm, old_s & tm), zp = !ztest || compare(s6 >> 16, nz, old_z);
            uint32_t v = old_s;
            if (stencil && (s5 & 8)) v = stencil_op(!sp ? ops >> 6 : zp ? ops : ops >> 3, old_s, ref), v = (v & wm) | (old_s & ~wm);
            const uint32_t nv = sp && zp && ztest && (s6 & 8) ? nz : old_z;
            store(at, z24 ? nv | v << 24 : nv, n);
            if (!sp || !zp) return;
        }
        if (!(s6 & 4)) return;
        const uint32_t format = dst_vars >> 8 & 15, n = format == 3 ? 4 : 2;
        if (format != 3 && format != 2) return fail("colour format %x", dst_vars);
        const uint64_t at = uint64_t{color_buf[1]} + static_cast<uint32_t>(y) * (color_buf[0] & 0x3ffc) + static_cast<uint32_t>(x) * n;
        const uint32_t dv = load(at, n);
        const Color d = n == 4 ? unpack(dv) : Color{{(dv >> 11) / 31.0, (dv >> 5 & 63) / 63.0, (dv & 31) / 31.0, 1}};
        if (s6 & 1u << 15) {
            const Color src = c, k = unpack(blend_color);
            for (int i = 0; i < 4; ++i) {
                const bool own = i == 3 && (alpha_blend & 1u << 22);
                const uint32_t fn = own ? alpha_blend >> 16 & 7 : s6 >> 12 & 7, sf = own ? alpha_blend >> 6 & 15 : s6 >> 8 & 15, df = own ? alpha_blend & 15 : s6 >> 4 & 15;
                const double sa = src.c[3], da = d.c[3];
                const double f[16] = {0, 0, 1, src.c[i], 1 - src.c[i], sa, 1 - sa, da, 1 - da, d.c[i], 1 - d.c[i], i == 3 ? 1 : std::min(sa, 1 - da), k.c[i], 1 - k.c[i], k.c[3], 1 - k.c[3]};
                if (!sf || !df || fn > 4) return fail("blending %x %x", s6, alpha_blend);
                const double a = src.c[i] * f[sf], b = d.c[i] * f[df];
                if (fn > 2 && (sf != 2 || df != 2)) fail("factors with minimum or maximum, %x", s6);
                c.c[i] = sat(fn == 0 ? a + b : fn == 1 ? a - b : fn == 2 ? b - a : fn == 3 ? std::min(a, b) : std::max(a, b));
            }
        }
        auto q = [](double v, int m) { return static_cast<uint32_t>(v * m + 0.5); };
        uint32_t v = n == 4 ? q(c.c[3], 255) << 24 | q(c.c[0], 255) << 16 | q(c.c[1], 255) << 8 | q(c.c[2], 255) : q(c.c[0], 31) << 11 | q(c.c[1], 63) << 5 | q(c.c[2], 31);
        if (s5 & 1) v = (logic & 1 ? ~v & ~dv : 0) | (logic & 2 ? ~v & dv : 0) | (logic & 4 ? v & ~dv : 0) | (logic & 8 ? v & dv : 0);
        uint32_t keep = 0; // alpha, red, green, blue
        const uint32_t kField[4] = {n == 4 ? 0xffu : 0x1fu, n == 4 ? 0xff00u : 0x7e0u, n == 4 ? 0xff0000u : 0xf800u, n == 4 ? 0xff000000u : 0u};
        for (int i = 0; i < 4; ++i) keep |= s5 >> (28 + i) & 1 ? kField[i] : 0;
        store(at, (v & ~keep) | (dv & keep), n);
    }
};

} // namespace emu
