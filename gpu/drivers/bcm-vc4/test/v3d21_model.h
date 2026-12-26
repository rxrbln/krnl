// VideoCore IV V3D model for host tests: registers, control lists, rasterizer, texture units and tile buffer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "qpu_sim.h"

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>

// Written from the VideoCore IV 3D Architecture Reference Guide, not with the helpers of the driver, so that a wrong
// packet, layout or shader gives a wrong picture. Memory the driver has not allocated, or gave back, is an error, as
// are packets out of place.
namespace v3d21 {

using vc4sim::f;
using vc4sim::kLanes;
using vc4sim::L16;
using vc4sim::u;

struct Memory {
    uint32_t alias = 0xc0000000u, base = 0x01000000u;
    std::vector<uint8_t> ram = std::vector<uint8_t>(96u << 20, 0xa5);
    struct Block {
        uint32_t bytes;
        std::string tag;
    };
    std::map<uint32_t, Block> blocks; // by physical address
    std::string error;

    void fail(const std::string& e) {
        if (error.empty()) error = e;
    }
    uint32_t alloc(uint32_t bytes, uint32_t below = 0x40000000u, uint32_t align = 4096) {
        uint32_t at = base;
        for (auto& [a, b] : blocks) {
            if (a >= at && a - at >= bytes + 4096) break; // a gap behind each block
            at = std::max(at, (a + b.bytes + 4096 + align - 1) & ~(align - 1));
        }
        if (at + bytes > base + ram.size() || at + bytes > below) return 0;
        blocks[at] = {bytes, ""};
        std::memset(ram.data() + (at - base), 0xa5, bytes);
        return at;
    }
    void release(uint32_t phys) {
        auto it = blocks.find(phys);
        if (it == blocks.end()) return fail("free of unknown memory");
        std::memset(ram.data() + (phys - base), 0xdb, it->second.bytes); // jobs that still use it show
        blocks.erase(it);
    }
    uint8_t* cpu(uint32_t phys) { return ram.data() + (phys - base); }
    // Bytes at a bus address, nullptr (and an error) outside of what is allocated
    uint8_t* at(uint32_t bus, uint32_t bytes, const char* what) {
        const uint32_t phys = bus & 0x3fffffffu;
        auto it = blocks.upper_bound(phys);
        if ((bus & 0xc0000000u) == alias && it != blocks.begin()) {
            --it;
            if (phys - it->first <= it->second.bytes && bytes <= it->second.bytes - (phys - it->first)) return cpu(phys);
        }
        char b[96];
        std::snprintf(b, sizeof b, "%s at %08x + %x outside of memory", what, bus, bytes);
        return fail(b), nullptr;
    }
    // What is left of the block from a bus address on
    const uint8_t* rest(uint32_t bus, uint32_t& bytes) {
        const uint32_t phys = bus & 0x3fffffffu;
        auto it = blocks.upper_bound(phys);
        if ((bus & 0xc0000000u) != alias || it == blocks.begin() || phys - (--it)->first >= it->second.bytes) return nullptr;
        return bytes = it->second.bytes - (phys - it->first), cpu(phys);
    }
    uint32_t r8(uint32_t a, const char* w) { const uint8_t* p = at(a, 1, w); return p ? p[0] : 0; }
    uint32_t r16(uint32_t a, const char* w) { const uint8_t* p = at(a, 2, w); return p ? p[0] | p[1] << 8 : 0; }
    uint32_t r32(uint32_t a, const char* w) { const uint8_t* p = at(a, 4, w); return p ? p[0] | p[1] << 8 | p[2] << 16 | uint32_t(p[3]) << 24 : 0; }
    void w32(uint32_t a, uint32_t v, const char* w) {
        if (uint8_t* p = at(a, 4, w)) p[0] = uint8_t(v), p[1] = uint8_t(v >> 8), p[2] = uint8_t(v >> 16), p[3] = uint8_t(v >> 24);
    }
};

// ---- memory formats (guide pages 105 - 107), pixel by pixel

inline uint32_t mt_w(uint32_t cpp) { return cpp <= 2 ? 8 : 4; }
inline uint32_t mt_h(uint32_t cpp) { return cpp == 1 ? 8 : 4; }
inline uint32_t round_up(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }
// width: pixels of a row in memory; fmt 0 raster, 1 T, 2 LT
inline uint32_t texel_at(uint32_t fmt, uint32_t width, uint32_t cpp, uint32_t x, uint32_t y) {
    const uint32_t mw = mt_w(cpp), mh = mt_h(cpp), in = ((y % mh) * mw + x % mw) * cpp;
    if (fmt == 0) return (y * width + x) * cpp;
    if (fmt == 2) return (y / mh * (width / mw) + x / mw) * 64 + in;
    const uint32_t tw = 8 * mw, th = 8 * mh, tiles = width / tw, ty = y / th;
    uint32_t tx = x / tw;
    // even rows of 4 KiB tiles run right and have their 1 KiB subtiles in the order lower left, upper left, upper right,
    // lower right; odd rows run left in the opposite order
    const uint32_t sx = x % tw / (4 * mw), sy = y % th / (4 * mh);
    uint32_t sub;
    if (ty % 2 == 0) sub = sx == 0 ? (sy == 0 ? 0 : 1) : (sy == 0 ? 3 : 2);
    else tx = tiles - 1 - tx, sub = sx == 0 ? (sy == 0 ? 2 : 3) : (sy == 0 ? 1 : 0);
    return (ty * tiles + tx) * 4096 + sub * 1024 + ((y % (4 * mh)) / mh * 4 + (x % (4 * mw)) / mw) * 64 + in;
}

// ---- texture units

struct Tmu {
    Memory& m;
    struct Img {
        uint32_t addr, w, h, stride, fmt; // stride in texels
    };

    static uint32_t cpp_of(uint32_t type) {
        switch (type) {
        case 0: case 1: case 16: return 4;
        case 2: case 3: case 4: case 7: return 2;
        case 5: case 6: return 1;
        default: return 0;
        }
    }
    static uint32_t pot(uint32_t v) {
        uint32_t p = 1;
        while (p < v) p *= 2;
        return p;
    }
    Img level(uint32_t p0, uint32_t w, uint32_t h, uint32_t type, uint32_t want) const {
        const uint32_t cpp = cpp_of(type), mw = mt_w(cpp), mh = mt_h(cpp);
        Img i{p0 & ~0xfffu, w, h, w, 0};
        if (type == 16) return w == pot(w) ? void() : m.fail("HW-2898: width of a raster texture"), i;
        for (uint32_t l = 0;; ++l) {
            // sizes in memory of the smaller levels are those of the next power of two
            const uint32_t sw = l ? std::max(pot(w) >> l, 1u) : w, sh = l ? std::max(pot(h) >> l, 1u) : h;
            const bool lt = sw <= 4 * mw || sh <= 4 * mh;
            const uint32_t aw = round_up(sw, lt ? mw : 8 * mw), ah = round_up(sh, lt ? mh : 8 * mh);
            if (l) i.addr -= aw * ah * cpp;
            i.w = std::max(w >> l, 1u), i.h = std::max(h >> l, 1u), i.stride = aw, i.fmt = lt ? 2 : 1;
            if (l == want) return i;
        }
    }
    // R, G, B, A in bytes 0 to 3
    uint32_t fetch(const Img& i, uint32_t type, uint32_t x, uint32_t y) const {
        const uint32_t cpp = cpp_of(type), a = i.addr + texel_at(i.fmt, i.stride, cpp, x, y);
        const uint32_t v = cpp == 4 ? m.r32(a, "texel") : cpp == 2 ? m.r16(a, "texel") : m.r8(a, "texel");
        auto e4 = [](uint32_t c) { return (c & 15) * 17; };
        auto e5 = [](uint32_t c) { return c &= 31, c << 3 | c >> 2; };
        auto e6 = [](uint32_t c) { return c &= 63, c << 2 | c >> 4; };
        auto pack = [](uint32_t r, uint32_t g, uint32_t b, uint32_t al) { return r | g << 8 | b << 16 | al << 24; };
        switch (type) {
        case 1: return v | 0xff000000u;
        case 2: return pack(e4(v >> 12), e4(v >> 8), e4(v >> 4), e4(v));
        case 3: return pack(e5(v >> 11), e5(v >> 6), e5(v >> 1), v & 1 ? 255 : 0);
        case 4: return pack(e5(v >> 11), e6(v >> 5), e5(v), 255);
        case 5: return pack(v, v, v, 255);
        case 6: return pack(0, 0, 0, v);
        case 7: return pack(v & 255, v & 255, v & 255, v >> 8);
        default: return v;
        }
    }
    // The border comes in the byte order of the texel's fields in memory (only source: Mesa vc4_uniforms.c write_texture_border_color)
    static uint32_t border_of(uint32_t type, uint32_t v) {
        if (type == 2 || type == 3) return __builtin_bswap32(v);
        if (type == 4) return (v & 0xff00ff00u) | (v & 255) << 16 | (v >> 16 & 255);
        return v;
    }
    static int wrap(uint32_t mode, int c, int n) { // -1: border
        switch (mode) {
        case 0: return ((c % n) + n) % n;
        case 1: return std::clamp(c, 0, n - 1);
        case 2: return c = ((c % (2 * n)) + 2 * n) % (2 * n), c < n ? c : 2 * n - 1 - c;
        default: return c < 0 || c >= n ? -1 : c;
        }
    }
    void sample(const Img& i, uint32_t type, uint32_t ws, uint32_t wt, bool linear, float s, float t, uint32_t border, float out[4]) const {
        auto get = [&](int x, int y, float weight) {
            const int a = wrap(ws, x, int(i.w)), b = wrap(wt, y, int(i.h));
            const uint32_t v = a < 0 || b < 0 ? border : fetch(i, type, uint32_t(a), uint32_t(b));
            for (int c = 0; c < 4; ++c) out[c] += weight * float(v >> 8 * c & 255);
        };
        const float x = s * float(i.w), y = t * float(i.h);
        if (!(std::fabs(x) < 1e6f) || !(std::fabs(y) < 1e6f)) return; // no texel to check
        if (!linear) return get(int(std::floor(x)), int(std::floor(y)), 1.0f);
        const float fx = std::floor(x - 0.5f), fy = std::floor(y - 0.5f), ax = x - 0.5f - fx, ay = y - 0.5f - fy;
        const int x0 = int(fx), y0 = int(fy);
        get(x0, y0, (1 - ax) * (1 - ay)), get(x0 + 1, y0, ax * (1 - ay)), get(x0, y0 + 1, (1 - ax) * ay), get(x0 + 1, y0 + 1, ax * ay);
    }

    L16 lookup(const vc4sim::Lookup& q) const {
        namespace wr = vc4sim::wr;
        L16 out{};
        const L16 *s = q.reg(wr::kTmu0S), *t = q.reg(wr::kTmu0T), *r = q.reg(wr::kTmu0R), *b = q.reg(wr::kTmu0B);
        if (q.direct) {
            for (int l = 0; l < kLanes; ++l) out[l] = (*s)[l] & 3 ? (m.fail("unaligned lookup"), 0) : m.r32((*s)[l], "memory lookup");
            return out;
        }
        if (!s || !t || q.config.size() != q.coord.size()) return m.fail("lookup setup"), out;
        const uint32_t p0 = q.config[0], p1 = q.config[1], p2 = q.config.size() > 2 ? q.config[2] : 0;
        const uint32_t type = (p0 >> 4 & 15) | (p1 >> 31) << 4, levels = p0 & 15;
        const uint32_t w = p1 >> 8 & 2047 ? p1 >> 8 & 2047 : 2048, h = p1 >> 20 & 2047 ? p1 >> 20 & 2047 : 2048;
        const bool cube = p0 >> 9 & 1, mag_linear = !(p1 >> 7 & 1), own_lod = p2 >> 30 == 1 && (p2 & 1);
        const uint32_t minf = p1 >> 4 & 7;
        if (!cpp_of(type) || (p0 >> 10 & 3) || (p0 >> 8 & 1) || p2 >> 30 > 1 || minf > 5) return m.fail("texture configuration"), out;
        if (cube && p2 >> 30 != 1) return m.fail("cube map without stride"), out;
        if (q.config.size() > 3 && q.config[3]) return m.fail("fourth configuration word"), out;
        for (int g = 0; g < kLanes; g += 4) {
            float x[4], y[4];
            uint32_t face[4] = {};
            for (int l = 0; l < 4; ++l) {
                x[l] = f((*s)[g + l]), y[l] = f((*t)[g + l]);
                if (!cube) continue;
                const float rx = x[l], ry = y[l], rz = r ? f((*r)[g + l]) : 0, ax = std::fabs(rx), ay = std::fabs(ry), az = std::fabs(rz);
                float sc, tc, ma;
                if (ax >= ay && ax >= az) face[l] = rx < 0, ma = ax, sc = rx < 0 ? rz : -rz, tc = -ry;
                else if (ay >= az) face[l] = 2 + (ry < 0), ma = ay, sc = rx, tc = ry < 0 ? -rz : rz;
                else face[l] = 4 + (rz < 0), ma = az, sc = rz < 0 ? -rx : rx, tc = -ry;
                if (ma > 0 && std::fabs(ma - 1.0f) > 1e-3f) m.fail("cube map vector whose major axis is not 1");
                x[l] = (sc / ma + 1) / 2, y[l] = (tc / ma + 1) / 2;
            }
            float lod = 0;
            if (!own_lod) {
                float rho = 0;
                for (int d = 1; d <= 2; ++d) {
                    const float dx = (x[d] - x[0]) * float(w), dy = (y[d] - y[0]) * float(h);
                    rho = std::max(rho, dx * dx + dy * dy);
                }
                lod = rho > 0 ? 0.5f * std::log2(rho) : -100.0f;
            }
            for (int l = 0; l < 4; ++l) {
                const float at = lod + (b ? f((*b)[g + l]) : 0.0f);
                const uint32_t border = r && !cube ? border_of(type, (*r)[0]) : 0, base = p0 + face[l] * (p2 & 0x3ffff000u);
                float c[4] = {};
                const uint32_t ws = p1 & 3, wt = p1 >> 2 & 3;
                auto one = [&](uint32_t n, bool lin, float (&o)[4]) { sample(level(base, w, h, type, n), type, ws, wt, lin, x[l], y[l], border, o); };
                if (at <= 0) {
                    one(0, own_lod && minf >= 2 ? minf >= 4 && mag_linear : mag_linear, c);
                } else if (minf < 2) {
                    one(0, minf == 0, c);
                } else {
                    const bool lin = minf >= 4;
                    const float top = std::min(at, float(levels));
                    if (minf & 1) {
                        const uint32_t n = uint32_t(top), n1 = std::min(n + 1, levels);
                        float c0[4] = {}, c1[4] = {};
                        one(n, lin, c0), one(n1, lin, c1);
                        for (int k = 0; k < 4; ++k) c[k] = c0[k] + (c1[k] - c0[k]) * (top - float(n));
                    } else {
                        one(std::min(uint32_t(top + 0.5f), levels), lin, c);
                    }
                }
                for (int k = 0; k < 4; ++k) out[g + l] |= uint32_t(std::clamp(c[k] + 0.5f, 0.0f, 255.0f)) << 8 * k;
            }
        }
        return out;
    }
};

// ---- the 3D pipeline

struct State3d {
    uint32_t config = 0, flat = 0;
    float point = 1, line = 1, off_factor = 0, off_units = 0;
    uint32_t clip[4] = {0, 0, 0, 0};
    float cx = 0, cy = 0, half_w = 0, half_h = 0, zscale = 0, zoffset = 0;
    uint32_t record = 0, attribs = 0;
};
struct Vert {
    float xs = 0, ys = 0, zs = 0, iw = 0, c[4] = {}, size = 0; // window relative to the viewport centre, clip coordinates
};
struct DrawData { // vertices of one primitive packet
    State3d st;
    std::map<uint32_t, Vert> pos;                    // from the coordinate shader
    std::map<uint32_t, std::vector<uint32_t>> rows;  // from the vertex shader, run by the first tile
};
struct ShadedPrim {
    std::shared_ptr<DrawData> draw;
    uint32_t n = 0;     // 1 point, 2 line, 3 triangle
    uint32_t idx[3] = {};
};

struct Model {
    Memory mem;
    uint32_t reg[0x1000 / 4] = {};
    bool present = true;
    uint32_t delay = 3;           // polls until a started list has run
    uint32_t left[2] = {};
    bool pending[2] = {};
    uint32_t intctl = 0, intena = 0, semaphore = 0;
    uint64_t us = 0;
    uint64_t frames = 0, bins = 0, prims = 0, tiles_done = 0, loads = 0, stores = 0, quads = 0;
    std::map<uint32_t, std::vector<ShadedPrim>> lists; // tile lists by the id written to tile memory
    uint32_t next_id = 0x5111;
    std::vector<uint32_t> draws; // packets of the last binning list

    void fail(const std::string& e) { mem.fail(e); }

    uint32_t rd(uint32_t r) {
        if (!present) return 0;
        ++us;
        switch (r) {
        case 0x000: return 0x02443356u;
        case 0x004: return 0x01010000u | 2u << 12 | 4u << 8 | 3u << 4 | 1u | 12u << 28;
        case 0x030: tick(); return intctl;
        default: return reg[r / 4];
        }
    }
    void wr(uint32_t r, uint32_t v) {
        if (!present) return;
        switch (r) {
        case 0x030: intctl &= ~v; return;
        case 0x034: intena |= v; return;
        case 0x038: intena &= ~v; return;
        case 0x108: case 0x10c: {
            const uint32_t t = (r - 0x108) / 4;
            if (pending[t]) fail("list started while the thread runs");
            reg[r / 4] = v, pending[t] = true, left[t] = delay;
            return;
        }
        default: reg[r / 4] = v;
        }
    }
    void tick() {
        for (uint32_t t = 0; t < 2; ++t) {
            if (!pending[t] || left[t]--) continue;
            pending[t] = false;
            const uint32_t ca = reg[(0x110 + 4 * t) / 4], ea = reg[(0x108 + 4 * t) / 4];
            if (t) render(ca, ea), intctl |= 1;
            else bin(ca, ea), intctl |= 2;
            reg[(0x110 + 4 * t) / 4] = ea;
        }
    }

    // ---- shaders

    // Rows of the VPM for vertices idx[0 .. n) of a shader state record
    std::vector<L16> run_vertices(const State3d& st, const std::vector<uint32_t>& idx, bool coord) {
        const uint32_t rec = st.record, at = rec + (coord ? 24 : 12);
        const uint32_t select = mem.r8(at + 2, "record"), total = mem.r8(at + 3, "record"), code = mem.r32(at + 4, "record");
        if (total & 3 || !select) fail("vertex attributes of the record");
        std::vector<L16> in(total / 4);
        for (auto& row : in) row.fill(0x7fc0dead);
        for (uint32_t a = 0; a < st.attribs; ++a) {
            if (!(select >> a & 1)) continue;
            const uint32_t p = rec + 36 + 8 * a, base = mem.r32(p, "record"), bytes = mem.r8(p + 4, "record") + 1, stride = mem.r8(p + 5, "record");
            const uint32_t to = mem.r8(p + (coord ? 7 : 6), "record");
            if ((to & 3) || to + bytes > total) { fail("attribute outside of its VPM space"); continue; }
            for (size_t v = 0; v < idx.size(); ++v)
                for (uint32_t k = 0; k < bytes; k += 4) {
                    uint32_t w = 0;
                    for (uint32_t i = k; i < std::min(k + 4, bytes); ++i) w |= mem.r8(base + idx[v] * stride + i, "vertex") << 8 * (i - k);
                    in[(to + k) / 4][v] = w;
                }
        }
        vc4sim::Sim s;
        s.vpm_in = in;
        run_sim(s, code, mem.r32(at + 8, "record"));
        return s.vpm_out;
    }
    void run_sim(vc4sim::Sim& s, uint32_t code, uint32_t stream) {
        if (code & 7) fail("code address");
        for (uint32_t a = code;; a += 8) { // up to the program end and its two delay slots
            const uint64_t w = mem.r32(a, "code") | uint64_t(mem.r32(a + 4, "code")) << 32;
            s.code.push_back(w);
            if (!mem.error.empty()) return;
            vc4sim::qpu::Instr in;
            if (!vc4sim::qpu::decode(w, in)) return fail("instruction");
            if (in.sig == vc4sim::Sig::kEnd) {
                for (int k = 1; k < 3; ++k) s.code.push_back(mem.r32(a + 8 * k, "code") | uint64_t(mem.r32(a + 8 * k + 4, "code")) << 32);
                break;
            }
        }
        s.stream_base = stream;
        // the stream's length is not in the record: take what is mapped
        uint32_t words = 0;
        const uint8_t* p = mem.rest(stream, words);
        words = std::min(words / 4, 2048u);
        if (!p) return fail("uniforms outside of memory");
        for (uint32_t i = 0; i < words; ++i, p += 4) s.uniforms.push_back(p[0] | p[1] << 8 | p[2] << 16 | uint32_t(p[3]) << 24);
        Tmu tmu{mem};
        s.tmu = [&](const vc4sim::Lookup& q) { return tmu.lookup(q); };
        s.limit = 1u << 20;
        if (!s.run()) fail("QPU: " + s.error);
    }

    // ---- binning

    struct Packets { // walks a list over its branches
        Memory& m;
        uint32_t at, end;
        uint8_t op = 0;
        uint32_t p = 0;
        bool next() {
            if (at == end || !m.error.empty()) return false;
            p = at, op = uint8_t(m.r8(at, "control list"));
            const uint32_t n = bytes(op);
            if (!n) {
                char b[64];
                std::snprintf(b, sizeof b, "packet %u at %08x", op, at);
                return m.fail(b), false;
            }
            at += n;
            if (op == 16) at = u32(1), op = 1;
            return true;
        }
        static uint32_t bytes(uint8_t op) { // table 38
            static const std::map<uint8_t, uint32_t> kBytes = {
                {0, 1}, {1, 1}, {4, 1}, {5, 1}, {6, 1}, {7, 1}, {8, 1}, {16, 5}, {17, 5}, {18, 1}, {24, 1}, {25, 1}, {28, 7}, {29, 7}, {32, 14},
                {33, 10}, {56, 2}, {64, 5}, {96, 4}, {97, 5}, {98, 5}, {99, 5}, {101, 5}, {102, 9}, {103, 5}, {104, 9}, {105, 9}, {106, 9}, {112, 16},
                {113, 11}, {114, 14}, {115, 3}};
            auto it = kBytes.find(op);
            return it == kBytes.end() ? 0 : it->second;
        }
        uint32_t u8(uint32_t o) { return m.r8(p + o, "control list"); }
        uint32_t u16(uint32_t o) { return m.r8(p + o, "control list") | m.r8(p + o + 1, "control list") << 8; }
        uint32_t u32(uint32_t o) { return u16(o) | u16(o + 2) << 16; }
        float f32(uint32_t o) { return f(u32(o)); }
    };

    void bin(uint32_t start, uint32_t end) {
        ++bins, draws.clear();
        Packets c{mem, start, end};
        State3d st;
        uint32_t alloc = 0, alloc_bytes = 0, tstate = 0, tx = 0, ty = 0;
        bool started = false, flushed = false;
        std::vector<std::vector<ShadedPrim>> tiles;
        while (c.next()) {
            if (flushed) return fail("packet behind the flush");
            switch (c.op) {
            case 1: break;
            case 112:
                alloc = c.u32(1), alloc_bytes = c.u32(5), tstate = c.u32(9), tx = c.u8(13), ty = c.u8(14);
                if (alloc & 0xfff || !tx || !ty || (c.u8(15) & 0x83)) return fail("binning configuration");
                if (!(c.u8(15) & 4)) return fail("tile state without initialization");
                mem.at(tstate, 48 * tx * ty, "tile state"), mem.at(alloc, alloc_bytes, "tile lists");
                if (alloc_bytes < 32 * tx * ty || (alloc ^ (alloc + alloc_bytes - 1)) >> 28) return fail("tile list memory");
                tiles.assign(tx * ty, {});
                break;
            case 6: started = tx; if (!started) return fail("binning without configuration"); break;
            case 56: if (c.u8(1) != 0x12) return fail("primitive list format"); break;
            case 7: ++semaphore; break;
            case 4: flushed = true; break;
            case 64: st.record = c.u32(1) & ~15u, st.attribs = c.u32(1) & 7 ? c.u32(1) & 7 : 8; break;
            case 96: st.config = c.u8(1) | c.u8(2) << 8 | c.u8(3) << 16; break;
            case 97: st.flat = c.u32(1); break;
            case 98: st.point = c.f32(1); if (st.point < 0.125f) fail("point size"); break;
            case 99: st.line = c.f32(1); break;
            case 101: st.off_factor = f(c.u16(1) << 16), st.off_units = f(c.u16(3) << 16); break;
            case 102: for (int i = 0; i < 4; ++i) st.clip[i] = c.u16(1 + 2 * i); if (!st.clip[2] || !st.clip[3]) fail("empty clip window"); break;
            case 103: st.cx = float(int16_t(c.u16(1))) / 16.0f, st.cy = float(int16_t(c.u16(3))) / 16.0f; break;
            case 105: st.half_w = c.f32(1), st.half_h = c.f32(5); break;
            case 106: st.zscale = c.f32(1), st.zoffset = c.f32(5); break;
            case 32: case 33: {
                if (!started) return fail("primitives before the start of binning");
                std::vector<uint32_t> idx;
                const uint32_t mode = c.u8(1), n = c.u32(2);
                if (!n) return fail("empty primitive list");
                draws.push_back(uint32_t(c.op) << 24 | n);
                if (c.op == 33) {
                    if (c.u32(6) || n > 65535) return fail("vertex numbers beyond 16 bits (GFXH-515)");
                    for (uint32_t i = 0; i < n; ++i) idx.push_back(i);
                } else {
                    for (uint32_t i = 0; i < n; ++i) {
                        idx.push_back(mode >> 4 & 1 ? mem.r16(c.u32(6) + 2 * i, "indices") : mem.r8(c.u32(6) + i, "indices"));
                        if (idx.back() > c.u32(10)) return fail("index beyond the maximum");
                    }
                }
                assemble(st, mode & 15, idx, tiles, tx, ty);
                break;
            }
            default: return fail("packet " + std::to_string(c.op) + " in a binning list");
            }
        }
        if (!flushed) return fail("binning list without a flush");
        for (uint32_t i = 0; i < tx * ty; ++i) {
            mem.w32(alloc + 32 * i, next_id, "tile lists"), mem.w32(alloc + 32 * i + 28, ~next_id, "tile lists");
            lists[next_id++] = std::move(tiles[i]);
        }
    }

    std::map<uint32_t, Vert> shade_positions(const State3d& st, const std::vector<uint32_t>& idx) {
        std::vector<uint32_t> todo = idx;
        std::sort(todo.begin(), todo.end());
        todo.erase(std::unique(todo.begin(), todo.end()), todo.end());
        const bool psize = mem.r16(st.record, "record") >> 1 & 1;
        std::map<uint32_t, Vert> out;
        for (size_t i = 0; i < todo.size() && mem.error.empty(); i += kLanes) {
            const std::vector<uint32_t> some(todo.begin() + long(i), todo.begin() + long(std::min(i + kLanes, todo.size())));
            const auto rows = run_vertices(st, some, true);
            if (rows.size() != 7u + psize) { fail("rows of the coordinate shader"); break; }
            for (size_t l = 0; l < some.size(); ++l) {
                Vert v;
                for (int k = 0; k < 4; ++k) v.c[k] = f(rows[size_t(k)][l]);
                v.xs = float(int16_t(rows[4][l])) / 16.0f, v.ys = float(int16_t(rows[4][l] >> 16)) / 16.0f;
                v.zs = f(rows[5][l]), v.iw = f(rows[6][l]);
                if (psize) v.size = f(rows[7][l]);
                if (psize && !(v.size >= 0.125f)) fail("HW-2726: point size");
                out[some[l]] = v;
            }
        }
        return out;
    }

    void assemble(const State3d& st, uint32_t mode, const std::vector<uint32_t>& idx, std::vector<std::vector<ShadedPrim>>& tiles, uint32_t tx, uint32_t ty) {
        const auto draw = std::make_shared<DrawData>();
        draw->st = st, draw->pos = shade_positions(st, idx);
        if (!mem.error.empty()) return;
        const uint32_t n = uint32_t(idx.size());
        auto emit = [&](uint32_t cnt, uint32_t a, uint32_t b = 0, uint32_t c = 0) {
            ShadedPrim p{draw, cnt, {idx[a], idx[b], idx[c]}};
            std::vector<Frag3> geo = setup(p);
            ++prims;
            // conservative: the tiles of the bounding box
            float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
            for (auto& g : geo) x0 = std::min(x0, g.x0), y0 = std::min(y0, g.y0), x1 = std::max(x1, g.x1), y1 = std::max(y1, g.y1);
            for (uint32_t t = 0; t < ty; ++t)
                for (uint32_t s = 0; s < tx; ++s)
                    if (x1 >= float(s * 64) && x0 <= float(s * 64 + 64) && y1 >= float(t * 64) && y0 <= float(t * 64 + 64)) tiles[t * tx + s].push_back(p);
        };
        switch (mode) {
        case 0: for (uint32_t i = 0; i < n; ++i) emit(1, i); break;
        case 1: if (n % 2) fail("odd vertices of lines"); for (uint32_t i = 0; i + 1 < n; i += 2) emit(2, i, i + 1); break;
        case 2: for (uint32_t i = 0; i < n; ++i) emit(2, i, (i + 1) % n); break;
        case 3: for (uint32_t i = 0; i + 1 < n; ++i) emit(2, i, i + 1); break;
        case 4: if (n % 3) fail("vertices of a part of a triangle"); for (uint32_t i = 0; i + 2 < n; i += 3) emit(3, i, i + 1, i + 2); break;
        case 5: for (uint32_t i = 0; i + 2 < n; ++i) i & 1 ? emit(3, i + 1, i, i + 2) : emit(3, i, i + 1, i + 2); break;
        case 6: for (uint32_t i = 1; i + 1 < n; ++i) emit(3, 0, i, i + 1); break;
        default: fail("primitive mode");
        }
    }

    // ---- setup: convex pieces in window coordinates whose corners know their share of the primitive's vertices

    struct Corner {
        float x, y, z, iw, b[3];
    };
    struct Frag3 { // a triangle, or a rectangle of a point or line as two of them
        Corner c[3];
        float x0, y0, x1, y1;
        bool back = false;
        float s[3] = {}, t[3] = {}; // point coordinates
        float zoff = 0;
    };

    static void bounds(Frag3& g) {
        g.x0 = std::min({g.c[0].x, g.c[1].x, g.c[2].x}), g.x1 = std::max({g.c[0].x, g.c[1].x, g.c[2].x});
        g.y0 = std::min({g.c[0].y, g.c[1].y, g.c[2].y}), g.y1 = std::max({g.c[0].y, g.c[1].y, g.c[2].y});
    }

    std::vector<Frag3> setup(const ShadedPrim& p) {
        std::vector<Frag3> out;
        const State3d& st = p.draw->st;
        const bool clipping = mem.r16(st.record, "record") >> 2 & 1;
        struct Cv { float c[4], b[3]; };
        std::vector<Cv> poly;
        bool inside = true;
        const Vert* v[3];
        for (uint32_t i = 0; i < p.n; ++i) {
            v[i] = &p.draw->pos.at(p.idx[i]);
            Cv q{};
            for (int k = 0; k < 4; ++k) q.c[k] = v[i]->c[k];
            q.b[i] = 1;
            poly.push_back(q);
            const float w = v[i]->c[3];
            inside &= w > 0 && std::fabs(v[i]->c[2]) <= w && std::fabs(v[i]->c[0]) <= 8 * w && std::fabs(v[i]->c[1]) <= 8 * w;
        }
        std::vector<Corner> win;
        if (inside) {
            for (uint32_t i = 0; i < p.n; ++i) {
                Corner c{v[i]->xs + st.cx, v[i]->ys + st.cy, v[i]->zs, v[i]->iw, {}};
                c.b[i] = 1;
                win.push_back(c);
            }
        } else {
            if (!clipping || p.n == 1) return out;
            // against w > 0, both depth planes and the view volume
            for (int plane = 0; plane < 7 && !poly.empty(); ++plane) {
                auto dist = [&](const Cv& q) {
                    if (plane == 0) return q.c[3] - 1e-5f;
                    const int a = (plane - 1) / 2;
                    return (plane - 1) % 2 ? q.c[3] * (a == 2 ? 1.0f : 1.001f) - q.c[a] : q.c[3] * (a == 2 ? 1.0f : 1.001f) + q.c[a];
                };
                std::vector<Cv> r;
                const size_t n = poly.size();
                for (size_t i = 0; i < (n == 2 ? 1 : n); ++i) {
                    const Cv &a = poly[i], &b = poly[(i + 1) % n];
                    const float da = dist(a), db = dist(b);
                    if (da >= 0) r.push_back(a);
                    if ((da >= 0) != (db >= 0)) {
                        const float t = da / (da - db);
                        Cv m;
                        for (int k = 0; k < 4; ++k) m.c[k] = a.c[k] + (b.c[k] - a.c[k]) * t;
                        for (int k = 0; k < 3; ++k) m.b[k] = a.b[k] + (b.b[k] - a.b[k]) * t;
                        r.push_back(m);
                    }
                    if (n == 2 && db >= 0) r.push_back(b);
                }
                poly = r;
            }
            for (const Cv& q : poly) {
                const float iw = 1.0f / q.c[3];
                Corner c{q.c[0] * iw * st.half_w / 16.0f + st.cx, q.c[1] * iw * st.half_h / 16.0f + st.cy, q.c[2] * iw * st.zscale + st.zoffset, iw, {}};
                for (int k = 0; k < 3; ++k) c.b[k] = q.b[k];
                win.push_back(c);
            }
        }
        auto rect = [&](const Corner (&c)[4], const float (&s)[4], const float (&t)[4]) {
            for (int h = 0; h < 2; ++h) {
                Frag3 g{{c[0], c[1 + h], c[2 + h]}, 0, 0, 0, 0};
                g.s[0] = s[0], g.s[1] = s[1 + h], g.s[2] = s[2 + h], g.t[0] = t[0], g.t[1] = t[1 + h], g.t[2] = t[2 + h];
                bounds(g), out.push_back(g);
            }
        };
        if (p.n == 1 && win.size() == 1) {
            const float h = (mem.r16(st.record, "record") >> 1 & 1 ? v[0]->size : st.point) / 2;
            Corner c[4] = {win[0], win[0], win[0], win[0]};
            c[0].x -= h, c[0].y -= h, c[1].x += h, c[1].y -= h, c[2].x += h, c[2].y += h, c[3].x -= h, c[3].y += h;
            rect(c, {0, 1, 1, 0}, {1, 1, 0, 0}); // T counts against the rows, see Mesa vc4 and STATE_FB_PNTC_Y_TRANSFORM
        } else if (p.n == 2 && win.size() == 2) {
            const bool steep = std::fabs(win[1].y - win[0].y) > std::fabs(win[1].x - win[0].x);
            const float h = st.line / 2;
            Corner c[4] = {win[0], win[1], win[1], win[0]};
            for (int i = 0; i < 4; ++i) (steep ? c[i].x : c[i].y) += i < 2 ? -h : h;
            rect(c, {0, 0, 1, 1}, {0, 0, 0, 0});
        } else if (p.n == 3 && win.size() >= 3) {
            float area = 0;
            for (size_t i = 0; i < win.size(); ++i) {
                const Corner &a = win[i], &b = win[(i + 1) % win.size()];
                area += a.x * b.y - b.x * a.y;
            }
            if (area == 0) return out;
            // rows count upwards for the hardware: a positive area is counterclockwise
            const bool cw = area < 0, front = cw == bool(st.config >> 2 & 1);
            if (!(st.config >> (front ? 0 : 1) & 1)) return out;
            for (size_t i = 1; i + 1 < win.size(); ++i) {
                Frag3 g{{win[0], win[i], win[i + 1]}, 0, 0, 0, 0};
                g.back = !front;
                bounds(g);
                if (st.config >> 3 & 1) {
                    const Corner &a = g.c[0], &b = g.c[1], &c = g.c[2];
                    const float d = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
                    const float zx = ((b.z - a.z) * (c.y - a.y) - (c.z - a.z) * (b.y - a.y)) / d, zy = ((b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z)) / d;
                    g.zoff = st.off_factor * std::max(std::fabs(zx), std::fabs(zy)) + st.off_units / 16777215.0f; // the guide has no unit
                }
                out.push_back(g);
            }
        }
        return out;
    }

    // ---- rendering

    struct TileBuffer {
        uint32_t color[64 * 64], zs[64 * 64], early[64 * 64]; // early: the FEP's shadow of the depth (guide page 15)
    } tb;
    uint32_t cfg_addr = 0, cfg_w = 0, cfg_h = 0, cfg_fmt = 0;

    static uint32_t from565(uint32_t v) {
        const uint32_t r = v >> 11 & 31, g = v >> 5 & 63, b = v & 31;
        return (r << 3 | r >> 2) | (g << 2 | g >> 4) << 8 | (b << 3 | b >> 2) << 16 | 0xff000000u;
    }
    static uint32_t to565(uint32_t v) { return (v >> 3 & 31) << 11 | (v >> 10 & 63) << 5 | (v >> 19 & 31); }

    void transfer(uint32_t buffer, uint32_t fmt, uint32_t px, uint32_t addr, uint32_t x, uint32_t y, bool store) {
        const uint32_t cpp = buffer == 1 && px ? 2 : 4;
        uint32_t w = cfg_w;
        if (fmt == 0) {
            if (w * cpp % 16) return fail("stride of a raster image");
        } else {
            w = round_up(w, mt_w(cpp) * (fmt == 1 ? 8 : 1));
        }
        if (addr & (fmt == 1 ? 4095 : 15)) return fail("address of an image");
        ++(store ? stores : loads);
        for (uint32_t j = 0; j < 64 && y * 64 + j < cfg_h; ++j)
            for (uint32_t i = 0; i < 64 && x * 64 + i < cfg_w; ++i) {
                const uint32_t a = addr + texel_at(fmt, w, cpp, x * 64 + i, y * 64 + j);
                uint32_t& t = buffer == 1 ? tb.color[j * 64 + i] : tb.zs[j * 64 + i];
                uint8_t* p = mem.at(a, cpp, store ? "tile store" : "tile load");
                if (!p) return;
                if (store) {
                    const uint32_t v = cpp == 2 ? to565(t) : t;
                    for (uint32_t k = 0; k < cpp; ++k) p[k] = uint8_t(v >> 8 * k);
                } else {
                    t = cpp == 2 ? from565(p[0] | p[1] << 8) : p[0] | p[1] << 8 | p[2] << 16 | uint32_t(p[3]) << 24;
                    if (buffer != 1) tb.early[j * 64 + i] = t >> 8;
                }
            }
    }

    void render(uint32_t start, uint32_t end) {
        ++frames;
        for (uint32_t i = 0; i < 64 * 64; ++i) tb.color[i] = 0x5e5e5e5eu, tb.zs[i] = 0x37373737u, tb.early[i] = 0x373737u;
        uint32_t ccolor = 0x6b6b6b6bu, czs = 0x29292929u, tx = 0, ty = 0;
        bool have_tile = false, configured = false, eof = false;
        struct Load { uint32_t buffer, fmt, px, addr; };
        std::vector<Load> waiting;
        std::vector<uint32_t> used;
        Packets c{mem, start, end};
        auto wipe = [&](bool color, bool zs) {
            for (uint32_t i = 0; i < 64 * 64; ++i) {
                if (color) tb.color[i] = ccolor;
                if (zs) tb.zs[i] = czs, tb.early[i] = czs >> 8;
            }
        };
        while (c.next()) {
            if (eof) return fail("packet behind the end of the frame");
            switch (c.op) {
            case 1: break;
            case 114:
                ccolor = c.u32(1), czs = (c.u32(9) & 0xffffff) << 8 | c.u8(13);
                if (c.u32(5) != ccolor) fail("clear colours of odd and even pixels");
                break;
            case 113:
                cfg_addr = c.u32(1), cfg_w = c.u16(5), cfg_h = c.u16(7), cfg_fmt = c.u16(9), configured = true;
                if (!cfg_w || !cfg_h || cfg_w > 2048 || cfg_h > 2048 || (cfg_fmt >> 2 & 3) < 1 || (cfg_fmt >> 2 & 3) > 2 || (cfg_fmt & ~0xccu)) return fail("rendering configuration");
                break;
            case 115:
                tx = c.u8(1), ty = c.u8(2), have_tile = true;
                if (waiting.size() > 1) return fail("two loads for one tile coordinate");
                for (auto& l : waiting) transfer(l.buffer, l.fmt, l.px, l.addr, tx, ty, false);
                waiting.clear();
                break;
            case 29: {
                const uint32_t w = c.u16(1), a = c.u32(3);
                if ((w & 7) == 0) break;
                if ((w & 7) > 2 || !configured) return fail("load of a tile");
                waiting.push_back({w & 7, w >> 4 & 3, w >> 8 & 3, a & ~15u});
                break;
            }
            case 28: {
                const uint32_t w = c.u16(1), a = c.u32(3), b = w & 7;
                if (!have_tile || !waiting.empty()) return fail("store without its tile coordinates");
                if (b > 2) return fail("store of a tile");
                if (b) transfer(b, w >> 4 & 3, w >> 8 & 3, a & ~15u, tx, ty, true);
                wipe(!(w >> 13 & 1), !(w >> 14 & 1));
                have_tile = false, eof = a >> 3 & 1;
                break;
            }
            case 24: case 25:
                if (!have_tile || !waiting.empty() || !configured) return fail("store without its tile coordinates");
                transfer(1, cfg_fmt >> 6 & 3, (cfg_fmt >> 2 & 3) == 2 ? 2 : 0, cfg_addr, tx, ty, true);
                wipe(true, true);
                have_tile = false, eof = c.op == 25;
                break;
            case 8:
                if (!semaphore) return fail("rendering waits for a binning that does not come");
                --semaphore;
                break;
            case 17: {
                if (!have_tile || !waiting.empty()) return fail("tile list before the tile coordinates");
                const uint32_t id = mem.r32(c.u32(1), "tile lists");
                if (mem.r32(c.u32(1) + 28, "tile lists") != ~id || !lists.count(id)) return fail("tile lists overwritten");
                used.push_back(id), ++tiles_done;
                for (const ShadedPrim& p : lists[id]) raster(p, tx, ty);
                break;
            }
            default: return fail("packet " + std::to_string(c.op) + " in a rendering list");
            }
        }
        if (!eof) return fail("rendering list without end of frame");
        for (uint32_t id : used) lists.erase(id);
    }

    void shade_vertices(DrawData& d, uint32_t want) {
        std::vector<uint32_t> some;
        auto go = [&] {
            const auto r = run_vertices(d.st, some, false);
            if (!mem.error.empty()) return;
            if (r.size() != want) return fail("rows of the vertex shader");
            for (size_t i = 0; i < some.size(); ++i) {
                std::vector<uint32_t>& out = d.rows[some[i]];
                for (const L16& row : r) out.push_back(row[i]);
                const Vert& v = d.pos.at(some[i]);
                if (v.c[3] > 0 && (out[0] != ((uint32_t(int32_t(v.xs * 16)) & 0xffff) | uint32_t(int32_t(v.ys * 16)) << 16) || f(out[1]) != v.zs))
                    return fail("vertex and coordinate shader differ");
            }
            some.clear();
        };
        for (auto& [i, v] : d.pos) {
            some.push_back(i);
            if (some.size() == kLanes) go();
        }
        if (!some.empty()) go();
    }

    static bool test(uint32_t fn, uint32_t a, uint32_t b) { // guide: never, lt, eq, le, gt, ne, ge, always
        switch (fn) {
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
    static uint32_t stencil_op(uint32_t op, uint32_t s, uint32_t ref) {
        switch (op) {
        case 0: return 0;
        case 1: return s;
        case 2: return ref;
        case 3: return s < 255 ? s + 1 : 255;
        case 4: return s ? s - 1 : 0;
        case 5: return ~s & 255;
        case 6: return (s + 1) & 255;
        default: return (s - 1) & 255;
        }
    }

    struct Pixel {
        uint32_t x, y; // in the tile
        bool covered;
        float w, z, pc[2], b[3];
    };

    static uint32_t z24(float z) { return uint32_t(std::clamp(double(z), 0.0, 1.0) * 16777215.0 + 0.5); }

    void raster(const ShadedPrim& p, uint32_t tx, uint32_t ty) {
        if (!mem.error.empty()) return;
        const State3d& st = p.draw->st;
        const std::vector<Frag3> geo = setup(p);
        if (geo.empty()) return;
        const uint32_t nvary = mem.r8(st.record + 3, "record"), head = 3 + (mem.r16(st.record, "record") >> 1 & 1);
        if (p.draw->rows.empty()) shade_vertices(*p.draw, head + nvary);
        if (!mem.error.empty()) return;
        frame_x_ = tx * 64, frame_y_ = ty * 64;
        for (const Frag3& g : geo) {
            const int ox = int(tx * 64), oy = int(ty * 64);
            const int x0 = std::max({int(std::floor(g.x0)) - 1, ox, int(st.clip[0])}) & ~1, y0 = std::max({int(std::floor(g.y0)) - 1, oy, int(st.clip[1])}) & ~1;
            const int x1 = std::min({int(std::ceil(g.x1)) + 1, ox + 64, int(st.clip[0] + st.clip[2])}), y1 = std::min({int(std::ceil(g.y1)) + 1, oy + 64, int(st.clip[1] + st.clip[3])});
            const Corner &a = g.c[0], &b = g.c[1], &c = g.c[2];
            const double d = double(b.x - a.x) * double(c.y - a.y) - double(c.x - a.x) * double(b.y - a.y);
            if (d == 0) continue;
            auto edge_owns = [&](const Corner& p0, const Corner& p1) { // ties: left and upper edges
                const double ex = (d > 0 ? 1 : -1) * double(p1.x - p0.x), ey = (d > 0 ? 1 : -1) * double(p1.y - p0.y);
                return ey < 0 || (ey == 0 && ex > 0);
            };
            const bool own[3] = {edge_owns(b, c), edge_owns(c, a), edge_owns(a, b)};
            std::vector<Pixel> batch;
            for (int y = y0; y < y1; y += 2)
                for (int x = x0; x < x1; x += 2) {
                    Pixel q[4];
                    bool any = false;
                    for (int l = 0; l < 4; ++l) {
                        const int px = x + (l & 1), py = y + (l >> 1);
                        const double fx = px + 0.5, fy = py + 0.5;
                        const double e0 = ((b.x - fx) * (c.y - fy) - (c.x - fx) * (b.y - fy)) / d, e1 = ((c.x - fx) * (a.y - fy) - (a.x - fx) * (c.y - fy)) / d;
                        const double e2 = 1 - e0 - e1;
                        const double e[3] = {e0, e1, e2};
                        bool in = px >= x0 && px < x1 && py < y1 && px >= int(st.clip[0]) && py >= int(st.clip[1]) && px >= ox && py >= oy;
                        for (int k = 0; k < 3; ++k) in &= e[k] > 1e-9 || (std::fabs(e[k]) <= 1e-9 && own[k]);
                        const double iw = e0 * a.iw + e1 * b.iw + e2 * c.iw;
                        q[l] = {uint32_t(px - ox), uint32_t(py - oy), in, float(1 / iw), float(e0 * a.z + e1 * b.z + e2 * c.z) + g.zoff, {}, {}};
                        q[l].pc[0] = float(e0 * g.s[0] + e1 * g.s[1] + e2 * g.s[2]), q[l].pc[1] = float(e0 * g.t[0] + e1 * g.t[1] + e2 * g.t[2]);
                        // share of each vertex over w
                        for (int k = 0; k < 3; ++k) q[l].b[k] = float(e0 * a.iw * a.b[k] + e1 * b.iw * b.b[k] + e2 * c.iw * c.b[k]);
                        if ((st.config >> 16 & 1) && in && z24(q[l].z) > tb.early[q[l].y * 64 + q[l].x]) q[l].covered = in = false, ++early_killed;
                        any |= in;
                    }
                    if (!any) continue;
                    batch.insert(batch.end(), q, q + 4), ++quads;
                    if (batch.size() == kLanes) shade(p, g, head, nvary, batch), batch.clear();
                }
            if (!batch.empty()) shade(p, g, head, nvary, batch);
        }
    }

    void shade(const ShadedPrim& p, const Frag3& g, uint32_t head, uint32_t nvary, const std::vector<Pixel>& px) {
        if (!mem.error.empty()) return;
        const State3d& st = p.draw->st;
        const std::vector<uint32_t>* rows[3] = {};
        for (uint32_t i = 0; i < p.n; ++i) rows[i] = &p.draw->rows.at(p.idx[i]);
        vc4sim::Sim s;
        s.fs = true, s.threaded = !(mem.r16(st.record, "record") & 1);
        L16 w{}, z{};
        for (int l = 0; l < kLanes; ++l) {
            const Pixel& q = px[size_t(l) < px.size() ? size_t(l) : 0];
            const bool on = size_t(l) < px.size() && q.covered;
            s.ms[l] = on ? 0xf : 0, s.rev[l] = g.back, s.x[l] = q.x + frame_x_, s.y[l] = q.y + frame_y_, s.zpass[l] = 1;
            s.dest[l] = tb.color[q.y * 64 + q.x], w[l] = u(q.w);
            z[l] = z24(q.z);
        }
        s.ra[15] = w, s.rb[15] = z;
        auto vary = [&](auto&& value, bool flat) { // value(vertex), interpolated: partial * W + C
            L16 a{}, c{};
            float base = value(p.n - 1);
            for (uint32_t k = 0; !flat && k + 1 < p.n; ++k) base = k ? base : (base + value(k)) * 0.5f;
            for (int l = 0; l < kLanes; ++l) {
                const Pixel& q = px[size_t(l) < px.size() ? size_t(l) : 0];
                float t = 0;
                for (uint32_t k = 0; k < p.n; ++k) t += q.b[k] * (value(k) - base);
                a[l] = u(t), c[l] = u(base);
            }
            s.varyings.push_back({a, c});
        };
        for (uint32_t k = 0; p.n < 3 && k < (p.n == 1 ? 2u : 1u); ++k) {
            L16 a{}, c{};
            for (int l = 0; l < kLanes; ++l) {
                const Pixel& q = px[size_t(l) < px.size() ? size_t(l) : 0];
                a[l] = u((q.pc[k] - 0.5f) / q.w), c[l] = u(0.5f);
            }
            s.varyings.push_back({a, c});
        }
        for (uint32_t i = 0; i < nvary; ++i) {
            const bool flat = st.flat >> i & 1; // of the last vertex
            vary([&](uint32_t k) { return f((*rows[flat ? p.n - 1 : k])[head + i]); }, flat);
        }
        auto cell = [&](int l) { return px[size_t(l)].y * 64 + px[size_t(l)].x; };
        s.on_z = [&](vc4sim::Sim& q) {
            uint32_t word = 0, wmask = 0xff;
            const bool stencil = !q.stencil.empty();
            static const uint32_t kMasks[4] = {1, 3, 15, 255};
            for (uint32_t sw : q.stencil) {
                const uint32_t sel = sw >> 30;
                if (!sel) wmask = sw >> (g.back ? 8 : 0) & 255;
                else if (sel >> (g.back ? 1 : 0) & 1) word = sw, wmask = kMasks[sw >> 28 & 3];
            }
            if (q.stencil.size() > 1 && q.stencil[0] >> 30 == 1 && q.stencil[1] >> 30 == 2) two_sided[g.back] = true; // HW-2924 with both
            for (int l = 0; l < kLanes && size_t(l) < px.size(); ++l) {
                if (!q.z_mask[l]) continue;
                uint32_t& t = tb.zs[cell(l)];
                const uint32_t old = t & 255, ref = word >> 8 & 255, m = word & 255, nz = q.z_value[l] & 0xffffff;
                const bool sp = !stencil || test(word >> 16 & 7, ref & m, old & m), zp = test(st.config >> 12 & 7, nz, t >> 8);
                if (stencil) {
                    const uint32_t v = stencil_op(!sp ? word >> 19 & 7 : zp ? word >> 22 & 7 : word >> 25 & 7, old, ref);
                    t = (t & ~255u) | (old & ~wmask) | (v & wmask);
                }
                q.zpass[l] = sp && zp;
                if (sp && zp && (st.config >> 15 & 1)) t = (t & 255) | nz << 8, tb.early[cell(l)] = st.config >> 17 & 1 ? nz : tb.early[cell(l)];
            }
        };
        run_sim(s, mem.r32(st.record + 4, "record"), mem.r32(st.record + 8, "record"));
        if (!mem.error.empty()) return;
        if (!s.unlocked && (s.z_written || s.color_written)) fail("tile buffer access without the scoreboard");
        if (!s.z_written && (st.config >> 12 & 7) != 7) fail("depth test without the shader's depth write");
        for (int l = 0; l < kLanes && size_t(l) < px.size(); ++l)
            if (s.color_written && s.color_mask[l]) tb.color[cell(l)] = s.color[l];
    }
    uint64_t early_killed = 0;
    bool two_sided[2] = {}; // two stencil configurations were set for front, for back faces
    uint32_t frame_x_ = 0, frame_y_ = 0; // pixels before the tile
};

} // namespace v3d21
