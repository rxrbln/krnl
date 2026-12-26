// Model of the Vivante GC 3D pipe for host tests: vertex fetch, VS, PA, SE/RA, PS and PE on the state array
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

// Included at the end of model.h. Written from the rnndb (Mesa src/etnaviv/hw/state.xml.h, state_3d.xml.h,
// cmdstream.xml.h) and Mesa etnaviv's documented use of the states; register numbers are spelled out here once
// more. Behaviour that no document pins down follows GL and is marked UNVERIFIED (docs/vivante-gc.md).
#include "drivers/vivante-gc/test/gc_sim.h"
#include <algorithm>
#include <cmath>

namespace gcm {

namespace m3 {

constexpr uint32_t kSub = 16; // subpixel steps of the rasterizer (UNVERIFIED: 4 bits chosen, GL's minimum)

inline float f32(uint32_t u) { return std::bit_cast<float>(u); }
inline uint32_t u32(float f) { return std::bit_cast<uint32_t>(f); }
inline float fixp(uint32_t v) { return static_cast<float>(static_cast<int32_t>(v)) / 65536.0f; }

// GL compare function order of PE_DEPTH_CONFIG.DEPTH_FUNC, the stencil and alpha functions
inline bool compare(uint32_t f, uint32_t a, uint32_t b) {
    switch (f & 7u) {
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

inline uint32_t stencil_op(uint32_t op, uint32_t s, uint32_t ref) {
    switch (op & 7u) {
    case 0: return s;
    case 1: return 0;
    case 2: return ref & 0xffu;
    case 3: return s < 255 ? s + 1 : 255;
    case 4: return s ? s - 1 : 0;
    case 5: return ~s & 0xffu;
    case 6: return (s + 1) & 0xffu;
    default: return (s - 1) & 0xffu;
    }
}

// Blend factor (BLEND_FUNC_*) of one component c (3: alpha)
inline float blend_factor(uint32_t f, const float* s, const float* d, const float* k, uint32_t c) {
    switch (f & 15u) {
    case 0: return 0;
    case 1: return 1;
    case 2: return s[c];
    case 3: return 1 - s[c];
    case 4: return s[3];
    case 5: return 1 - s[3];
    case 6: return d[3];
    case 7: return 1 - d[3];
    case 8: return d[c];
    case 9: return 1 - d[c];
    case 10: return c == 3 ? 1.0f : std::min(s[3], 1 - d[3]);
    case 11: return k[3];
    case 12: return 1 - k[3];
    case 13: return k[c];
    default: return 1 - k[c];
    }
}

inline float blend_eq(uint32_t eq, float s, float d, float sf, float df) {
    switch (eq & 7u) {
    case 0: return s * sf + d * df;
    case 1: return s * sf - d * df;
    case 2: return d * df - s * sf;
    case 3: return std::min(s, d);
    default: return std::max(s, d);
    }
}

inline uint32_t logic_op(uint32_t op, uint32_t s, uint32_t d) {
    switch (op & 15u) {
    case 0: return 0;
    case 1: return ~(s | d);
    case 2: return ~s & d;
    case 3: return ~s;
    case 4: return s & ~d;
    case 5: return ~d;
    case 6: return s ^ d;
    case 7: return ~(s & d);
    case 8: return s & d;
    case 9: return ~(s ^ d);
    case 10: return d;
    case 11: return ~s | d;
    case 12: return s;
    case 13: return s | ~d;
    case 14: return s | d;
    default: return ~0u;
    }
}

// PE colour formats (PE_FORMAT_*): bits of R, G, B, A from the lowest bit up in the order B, G, R, A; 0: none
struct PeFmt {
    uint32_t cpp, bits[4]; // R, G, B, A
};
inline bool pe_format(uint32_t f, PeFmt& o) {
    switch (f) {
    case 0x00: o = {2, {4, 4, 4, 0}}; return true; // X4R4G4B4
    case 0x01: o = {2, {4, 4, 4, 4}}; return true; // A4R4G4B4
    case 0x02: o = {2, {5, 5, 5, 0}}; return true; // X1R5G5B5
    case 0x03: o = {2, {5, 5, 5, 1}}; return true; // A1R5G5B5
    case 0x04: o = {2, {5, 6, 5, 0}}; return true; // R5G6B5
    case 0x05: o = {4, {8, 8, 8, 0}}; return true; // X8R8G8B8
    case 0x06: o = {4, {8, 8, 8, 8}}; return true; // A8R8G8B8
    default: return false;
    }
}
// Shift of component c: B lowest, then G, R and A
inline uint32_t pe_shift(const PeFmt& f, uint32_t c) {
    const uint32_t b = f.bits[2], g = f.bits[1], r = f.bits[0];
    return c == 2 ? 0 : c == 1 ? b : c == 0 ? b + g : b + g + r;
}

} // namespace m3

// Masked state writes of the PE and PA: a set mask bit keeps the field it guards (rnndb *_MASK bits)
inline void Gpu::masked_load(uint32_t reg, uint32_t v) {
    struct Field {
        uint32_t reg, field, mask;
    };
    static const Field kFields[] = {
        {0x0a34, 0x00000004, 0x00000008}, {0x0a34, 0x00000010, 0x00000020}, {0x0a34, 0x00000300, 0x00000400},
        {0x0a34, 0x00003000, 0x00004000}, {0x0a34, 0x00030000, 0x00040000}, {0x0a34, 0x00400000, 0x00800000},
        {0x1400, 0x00000003, 0x00000008}, {0x1400, 0x00000010, 0x00000020}, {0x1400, 0x00000700, 0x00000800},
        {0x1400, 0x00001000, 0x00002000}, {0x1400, 0x00010000, 0x00020000}, {0x1400, 0x00040000, 0x00080000},
        {0x1400, 0x00100000, 0x00200000}, {0x1400, 0x01000000, 0x02000000}, {0x1400, 0x04000000, 0x08000000},
        {0x1418, 0x00000007, 0x00000008}, {0x1418, 0x00000070, 0x00000080}, {0x1418, 0x00000700, 0x00000800},
        {0x1418, 0x00007000, 0x00008000}, {0x1418, 0x00070000, 0x00080000}, {0x1418, 0x00700000, 0x00800000},
        {0x1418, 0x07000000, 0x08000000}, {0x1418, 0x70000000, 0x80000000}, {0x141c, 0x00000003, 0x00000010},
        {0x141c, 0x0000ff00, 0x00000020}, {0x141c, 0x00ff0000, 0x00000040}, {0x141c, 0xff000000, 0x00000080},
        {0x1420, 0x00000001, 0x00000002}, {0x1420, 0x00000070, 0x00000080}, {0x1420, 0x0000ff00, 0x00010000},
        {0x1428, 0x00000001, 0x00000002}, {0x1428, 0x000000f0, 0x00000004}, {0x1428, 0x00000f00, 0x00000008},
        {0x1428, 0x00007000, 0x00008000}, {0x1428, 0x00010000, 0x00020000}, {0x1428, 0x00f00000, 0x00040000},
        {0x1428, 0x0f000000, 0x00080000}, {0x1428, 0x70000000, 0x80000000}, {0x142c, 0x0000000f, 0x00000010},
        {0x142c, 0x00000f00, 0x00001000}, {0x142c, 0x00010000, 0x00020000}, {0x142c, 0x00100000, 0x00200000},
        {0x142c, 0x7f000000, 0x80000000}, {0x14a0, 0x000000ff, 0x00000100}, {0x14a4, 0x0000000f, 0x00000010},
        {0x14a4, 0x00000060, 0x00000400}, {0x14a4, 0x00000300, 0x00000080}, {0x3818, 0x00000003, 0x00000008},
        {0x3818, 0x000000f0, 0x00000100}, {0x3818, 0x00007000, 0x00008000}, {0x3818, 0x00030000, 0x00080000},
    };
    // A new sample count clobbers PS_INPUT_COUNT and PS_TEMP_REGISTER_CONTROL (Mesa etnaviv_emit.c:356-359)
    if (reg == 0x3818 && !(v & 8u) && (v & 3u) != (state[reg / 4] & 3u)) ps_clobbered = 3;
    if (reg == 0x1008 || reg == 0x100c) ps_clobbered &= reg == 0x1008 ? 2u : 1u;
    uint32_t keep = 0, guards = 0;
    bool any = false;
    for (const Field& f : kFields) {
        if (f.reg != reg) continue;
        any = true, guards |= f.mask;
        if (v & f.mask) keep |= f.field;
    }
    if (!any) return void(state[reg / 4] = v);
    state[reg / 4] = (state[reg / 4] & keep) | (v & ~keep & ~guards);
}

// Vertex fetch of one vertex into the VS inputs (FE_VERTEX_ELEMENT_CONFIG, streams, VS_INPUT)
inline bool Gpu::fetch(uint32_t vertex, float in[16][4]) {
    const uint32_t n = st(0x0808) & 0x1fu;
    if (n > 16) return error("VS_INPUT_COUNT above 16"), false;
    uint32_t stretch = 0;
    bool fresh = true;
    for (uint32_t e = 0; e < n; ++e) {
        const uint32_t c = st(0x0600 + 4 * e);
        const uint32_t type = c & 0xfu, stream = c >> 8 & 0xfu, num = c >> 12 & 3u ? c >> 12 & 3u : 4u;
        const uint32_t norm = c >> 14 & 3u, start = c >> 16 & 0xffu, end = c >> 24;
        if (c >> 4 & 3u) return error("vertex element endian swap is not modelled"), false;
        if (stream >= core.streams) return error("vertex element of a missing stream"), false;
        if (norm == 1) return error("vertex normalize SIGN_EXTEND is not modelled"), false;
        uint32_t base = 0, ctl = 0;
        // HALTI2 streams with a divisor fetch element instance / divisor (L state.xml NFE_VERTEX_STREAMS_VERTEX_DIVISOR)
        uint32_t at_vertex = vertex;
        // Strides beyond their field (L state.xml.h NFE_VERTEX_STREAMS_CONTROL, FE_VERTEX_STREAM_CONTROL) are errors,
        // as is the divisor of FE_VERTEX_STREAM_CONTROL (bits 16-23), which the driver does not use
        if (core.halti >= 2) {
            base = st(0x14600 + 4 * stream), ctl = st(0x14640 + 4 * stream);
            if (const uint32_t div = st(0x14680 + 4 * stream)) at_vertex = instance / div;
            if (ctl & ~0xfffu) return error("NFE_VERTEX_STREAMS_CONTROL " + hex(ctl)), false;
        } else {
            base = core.streams > 1 ? st(0x0680 + 4 * stream) : st(0x064c), ctl = core.streams > 1 ? st(0x06a0 + 4 * stream) : st(0x0650);
            if (ctl & ~0xffu) return error("FE_VERTEX_STREAM_CONTROL " + hex(ctl)), false;
        }
        static const uint8_t kSize[16] = {1, 1, 2, 2, 4, 4, 0, 0, 4, 2, 0, 4, 0, 0, 0, 0};
        const uint32_t sz = kSize[type];
        if (!sz || type == 0xb) return error("vertex data type " + std::to_string(type) + " is not modelled"), false;
        // A stretch of consecutive elements is fetched from its first start to END bytes past it (Mesa etnaviv_state.c)
        if (fresh) stretch = start;
        if (start < stretch || start + num * sz > stretch + end || end > 255)
            return error("vertex element outside its fetched stretch"), false;
        fresh = c & 0x80u;
        const uint64_t at = uint64_t{base} + uint64_t{at_vertex} * ctl + start;
        for (uint32_t k = 0; k < 4; ++k) {
            float v = k == 3 ? 1.0f : 0.0f;
            if (k < num) {
                uint8_t b[4] = {};
                vrd(at + k * sz, b, sz);
                const uint32_t u = b[0] | b[1] << 8 | b[2] << 16 | static_cast<uint32_t>(b[3]) << 24;
                switch (type) {
                case 0: v = norm ? std::max(static_cast<int8_t>(u) / 127.0f, -1.0f) : static_cast<int8_t>(u); break;
                case 1: v = norm ? u / 255.0f : static_cast<float>(u); break;
                case 2: v = norm ? std::max(static_cast<int16_t>(u) / 32767.0f, -1.0f) : static_cast<int16_t>(u); break;
                case 3: v = norm ? u / 65535.0f : static_cast<float>(u); break;
                case 4: v = norm ? std::max(static_cast<int32_t>(u) / 2147483647.0f, -1.0f) : static_cast<float>(static_cast<int32_t>(u)); break;
                case 5: v = norm ? static_cast<float>(u / 4294967295.0) : static_cast<float>(u); break;
                case 8: v = m3::f32(u); break;
                default: v = gcsim::detail::half_to_float(u); break;
                }
            }
            in[e][k] = v;
        }
    }
    if (!fresh && n) return error("last vertex element not marked NONCONSECUTIVE"), false;
    return true;
}

// Instruction memory and uniforms of a stage, as the core addresses them
inline void Gpu::shader_code(bool ps, std::vector<uint32_t>& code, std::vector<uint32_t>& uni, uint32_t& temps) {
    const uint32_t start = st(ps ? 0x1018 : 0x0838), end = st(ps ? 0x1000 : 0x0800);
    temps = st(ps ? 0x100c : 0x080c) & 0x3fu;
    uint32_t base = ps ? 0x6000 : 0x4000, low = 0, high = 255;
    if (core.icache) {
        base = 0xc000;
        low = st(ps ? 0x087c : 0x0874), high = st(ps ? 0x0880 : 0x0878);
    } else if (core.instructions > 256) {
        base = 0xc000;
        const uint32_t r = st(ps ? 0x101c : 0x085c);
        low = r & 0xffffu, high = r >> 16;
    }
    if (start != 0 || end <= start) error(std::string(ps ? "PS" : "VS") + " start/end PC");
    if (low + end - 1 > high || high >= core.instructions)
        error(std::string(ps ? "PS" : "VS") + " code beyond its range: end " + std::to_string(end) + " range " +
              std::to_string(low) + "-" + std::to_string(high));
    code.assign(size_t{end} * 4, 0);
    for (uint32_t i = 0; i < end * 4; ++i) code[i] = state[(base + (low * 16)) / 4 + i];
    const uint32_t nuni = core.sh.uniforms;
    uni.assign(size_t{nuni} * 4, 0);
    if (core.halti >= 1) {
        const uint32_t ub = st(ps ? 0x1024 : 0x0864);
        for (uint32_t i = 0; i < nuni * 4 && 0xc000 + ub * 4 + i < state.size(); ++i) uni[i] = state[0xc000 + ub * 4 + i];
    } else {
        for (uint32_t i = 0; i < nuni * 4 && i < 1024; ++i) uni[i] = state[(ps ? 0x7000 : 0x5000) / 4 + i];
    }
}

// PE surface addresses: one per pipe half of split layouts (two pixel pipes without SINGLE_BUFFER). Colour targets
// past the first: PE_RT_ADDR_4/8 PIPE(rt - 1, pipe) and RT_CONFIG (stride, SUPER_TILED) of PE_RT_CONFIG_4/8
inline Layout Gpu::pe_layout(bool depth, uint32_t cpp, uint32_t rt) const {
    Layout l;
    l.tiled = true, l.cpp = cpp;
    l.multi = pixel_pipes > 1 && !single_buffer;
    if (rt) {
        const uint32_t cfg = st((core.rts == 8 ? 0x14900 : 0x1580) + 4 * (rt - 1)), a = (core.rts == 8 ? 0x14800 : 0x1500) + 0x20 * (rt - 1);
        l.super = cfg & 0x10000000u, l.stride = cfg & 0xffffu, l.base0 = st(a), l.base1 = st(a + 4);
        return l;
    }
    l.super = depth ? st(0x1400) & 0x04000000u : st(0x142c) & 0x00100000u;
    l.stride = st(depth ? 0x1414 : 0x1434);
    if (core.pipe_addr) l.base0 = st(depth ? 0x1480 : 0x1460), l.base1 = st(depth ? 0x1484 : 0x1464);
    else l.base0 = l.base1 = st(depth ? 0x1410 : 0x1430);
    return l;
}

// Tile status of a PE surface: a cleared tile reads the clear value; the first write fills the tile with it and marks
// it written (status 0, UNVERIFIED)
inline void Gpu::pe_ts_touch(bool depth, uint64_t addr, bool write) {
    const uint32_t cfg = st(0x1654);
    if (!(cfg & (depth ? 1u : 2u))) return;
    const uint64_t surf = st(depth ? 0x1668 : 0x165c), status = st(depth ? 0x1664 : 0x1658);
    if (addr < surf) return;
    const uint64_t tile = (addr - surf) / 64;
    const uint32_t per = 8 / ts_bits, sh = static_cast<uint32_t>(tile % per) * ts_bits;
    const uint32_t byte = vrd8(status + tile / per), s = byte >> sh & ((1u << ts_bits) - 1u);
    if (s != 1u) return;
    const uint64_t v = depth ? st(0x166c) : (st(0x1660) | uint64_t{st(0x16bc)} << 32);
    const uint64_t t0 = surf + tile * 64;
    for (uint32_t b = 0; b < 64; ++b) {
        const uint8_t x = static_cast<uint8_t>(v >> (8 * (b % 4)));
        vwr(t0 + b, &x, 1);
    }
    if (!write) return;
    const uint8_t nb = static_cast<uint8_t>(byte & ~(((1u << ts_bits) - 1u) << sh));
    vwr(status + tile / per, &nb, 1);
}

// The count is of primitives (Mesa etnaviv_context.c:404 and 652): the vertices that make them
inline void Gpu::draw(uint64_t pc, bool indexed) {
    draw_prims(vrd32(pc + 4) & 0xffu, vrd32(pc + 8), vrd32(pc + 12), indexed ? vrd32(pc + 16) : 0, indexed, 0);
}

// DRAW_INSTANCED (HALTI2): 24 bits of instances and vertices; indexed draws start at the index base with the index
// bias in the third word (L cmdstream.xml.h:248-275, Mesa etnaviv_context.c:501 and etnaviv_emit.h:131-148)
inline void Gpu::draw_instanced(uint64_t pc) {
    if (core.halti < 2) return error("DRAW_INSTANCED before HALTI2");
    const uint32_t h = vrd32(pc), w1 = vrd32(pc + 4), w2 = vrd32(pc + 8);
    const bool indexed = h & 0x100000u;
    const uint32_t n = (h & 0xffffu) | (w1 >> 24) << 16;
    if (h & 0x07e00000u) return error("DRAW_INSTANCED header bits " + hex(h));
    if (!n) return error("DRAW_INSTANCED without instances");
    ++instanced;
    draw_prims(h >> 16 & 0xfu, indexed ? 0 : w2, w1 & 0xffffffu, indexed ? w2 : 0, indexed, n);
}

// ninst 0: DRAW_PRIMITIVES / DRAW_INDEXED_PRIMITIVES, n primitives of instance 0; else n vertices of each instance
inline void Gpu::draw_prims(uint32_t prim, uint32_t start, uint32_t n, uint32_t offset, bool indexed, uint32_t ninst) {
    ++draws;
    tex_ok_ps = tex_flushed_ps, tex_ok_vs = tex_flushed_vs, tex_flushed_ps = tex_flushed_vs = false;
    if (st(0x3800) != 0) return error("draw with the 2D pipe selected");
    if (prim < 1 || prim > 7) return error("primitive type " + std::to_string(prim) + " is not modelled");
    if (!n) return error(ninst ? "DRAW_INSTANCED of no vertices" : "draw of no primitives");
    const uint32_t count = ninst ? n : prim == 1 || prim == 7 ? n : prim == 2 ? 2 * n : prim == 3 ? n + 1 : prim == 4 ? 3 * n : n + 2;
    if (prim == 7 && !core.line_loop) return error("line loop without LINE_LOOP");
    const bool psz = st(0x0a34) & 4u;
    if ((st(0x0a34) & 0x400000u) && !core.wide_line) return error("PA_CONFIG WIDE_LINE without the feature");
    const bool lineprim = prim == 2 || prim == 3 || prim == 7;
    if (lineprim && m3::f32(st(0x0a18)) != 0.5f && !(st(0x0a34) & 0x400000u)) return error("line width without WIDE_LINE");
    if (lineprim && (st(0x0a34) & 0x400000u) && (st(0x0a38) != st(0x0a18) || st(0x0a3c) != st(0x0a18)))
        return error("PA_WIDE_LINE_WIDTH0/1 other than PA_LINE_WIDTH");
    const uint32_t ictl = st(0x0648), isz = (ictl & 3u) == 0 ? 1 : (ictl & 3u) == 1 ? 2 : 4;
    const bool restart = indexed && (ictl & 0x100u);
    const uint32_t restart_index = st(0x0674);
    if (indexed && (ictl & 3u) == 3) return error("index type 3");

    // VS: four vertices per run, results kept per vertex index of this draw
    std::vector<uint32_t> vcode, vuni;
    uint32_t vtemps = 0;
    shader_code(false, vcode, vuni, vtemps);
    if (!errors.empty()) return;
    const uint32_t nin = st(0x0808) & 0x1fu, nout = st(0x0804) & 0xffu;
    const uint32_t nvar = st(0x0a30) >> 8 & 0xffu;
    if (!nout || nvar + 1 + psz != nout || nvar > 16) return error("VS outputs and PA attributes do not match");
    auto out_reg = [&](uint32_t i) { return st(0x0810 + 4 * (i / 4)) >> (8 * (i % 4)) & 0xffu; };
    auto in_reg = [&](uint32_t i) { return st(0x0820 + 4 * (i / 4)) >> (8 * (i % 4)) & 0xffu; };
    std::map<uint32_t, m3::Vert> cache;
    gcsim::Machine vs;
    vs.cfg = core.sh, vs.cfg.temps = vtemps, vs.uniforms = vuni;
    vs.tex = [this](const gcsim::TexReq& q, uint32_t o[4][gcsim::kLanes]) { texture(q, o, false); };
    vs.mem = [this](uint32_t a, uint32_t& o) { return shader_load(a, o); };
    auto shade = [&](const std::vector<uint32_t>& ids) {
        for (size_t at = 0; at < ids.size(); at += 4) {
            vs.reset();
            uint32_t lanes = 0;
            for (uint32_t l = 0; l < 4 && at + l < ids.size(); ++l) {
                float in[16][4] = {};
                if (!fetch(ids[at + l], in)) return false;
                for (uint32_t i = 0; i < nin; ++i)
                    for (uint32_t c = 0; c < 4; ++c) vs.reg(in_reg(i), c, l) = m3::u32(in[i][c]);
                lanes |= 1u << l;
            }
            if (!vs.run(vcode.data(), static_cast<uint32_t>(vcode.size() / 4), lanes)) {
                for (auto& e : vs.errors) error("VS: " + e);
                return false;
            }
            for (uint32_t l = 0; l < 4 && at + l < ids.size(); ++l) {
                m3::Vert v;
                for (uint32_t c = 0; c < 4; ++c) v.pos[c] = m3::f32(vs.reg(out_reg(0), c, l));
                for (uint32_t i = 0; i < nvar; ++i)
                    for (uint32_t c = 0; c < 4; ++c) v.var[i][c] = m3::f32(vs.reg(out_reg(i + 1), c, l));
                if (psz) v.psize = m3::f32(vs.reg(out_reg(nvar + 1), 0, l));
                cache[ids[at + l]] = v;
            }
        }
        return true;
    };
    // Vertex indices of the draw, ~0u where an index restarts the primitive
    std::vector<uint32_t> idx(count);
    for (uint32_t i = 0; i < count; ++i) {
        if (!indexed) {
            idx[i] = start + i;
            continue;
        }
        uint8_t b[4] = {};
        vrd(uint64_t{st(0x0644)} + uint64_t{start + i} * isz, b, isz);
        const uint32_t v = b[0] | b[1] << 8 | b[2] << 16 | static_cast<uint32_t>(b[3]) << 24;
        // UNVERIFIED: FE_PRIMITIVE_RESTART_INDEX compared in the index width (Mesa never sets a wider one); the model
        // takes the narrow compare, under which a wider index would restart
        const uint32_t rmask = isz >= 4 ? ~0u : (1u << 8 * isz) - 1u;
        idx[i] = restart && v == (restart_index & rmask) ? ~0u : v + offset;
    }
    std::vector<uint32_t> todo;
    for (uint32_t v : idx)
        if (v != ~0u && !cache.count(v)) cache[v], todo.push_back(v);
    // Each instance shades the vertices anew: streams with a divisor fetch its elements
    const uint32_t reps = ninst ? ninst : 1;
    for (instance = 0; instance < reps; ++instance) {
        ++instances;
        cache.clear();
        if (!shade(todo)) return;

        // Primitive assembly in GL's vertex order; the provoking vertex is the last unless PA_SYSTEM_MODE says first
        const bool last = st(0x0a28) & 1u;
        uint32_t run_start = 0;
        for (uint32_t i = 0; i <= count; ++i) {
            if (i < count && idx[i] != ~0u) continue;
            const uint32_t n = i - run_start;
            const uint32_t* rr = idx.data() + run_start;
            for (uint32_t k = 0; prim == 1 && k < n; ++k) point(cache[rr[k]]);
            for (uint32_t k = 0; prim >= 2 && prim <= 3 && k + 1 < n; k += prim == 2 ? 2 : 1)
                line(cache[rr[k]], cache[rr[k + 1]], cache[last ? rr[k + 1] : rr[k]]);
            for (uint32_t k = 0; prim == 7 && n >= 2 && k < n; ++k) {
                const uint32_t a = rr[k], b = rr[(k + 1) % n];
                line(cache[a], cache[b], cache[last ? b : a]);
            }
            if (errors.size() > 4) return;
            for (uint32_t k = 0; prim >= 4 && prim <= 6 && n >= 3 && k + 2 < n; ++k) {
                uint32_t a, b, c, p;
                const uint32_t* r = idx.data() + run_start;
                if (prim == 4) {
                    if (k % 3) continue;
                    a = r[k], b = r[k + 1], c = r[k + 2], p = last ? c : a;
                } else if (prim == 5) {
                    a = k & 1u ? r[k + 1] : r[k], b = k & 1u ? r[k] : r[k + 1], c = r[k + 2], p = last ? r[k + 2] : r[k];
                } else {
                    a = r[0], b = r[k + 1], c = r[k + 2], p = last ? c : r[k + 1];
                }
                triangle(cache[a], cache[b], cache[c], cache[p]);
                if (errors.size() > 4) return;
            }
            run_start = i + 1;
        }
    }
    instance = 0;
}

// Clipping against -w <= x, y <= w, 0 <= z <= w and w >= PA_W_CLIP_LIMIT, then setup
inline void Gpu::triangle(const m3::Vert& a, const m3::Vert& b, const m3::Vert& c, const m3::Vert& prov) {
    ++triangles;
    std::vector<m3::Vert> poly = {a, b, c}, next;
    const float wlim = m3::f32(st(0x0a2c));
    for (uint32_t plane = 0; plane < 7 && poly.size() >= 3; ++plane) {
        auto dist = [&](const m3::Vert& v) {
            const float* p = v.pos;
            switch (plane) {
            case 0: return p[3] + p[0];
            case 1: return p[3] - p[0];
            case 2: return p[3] + p[1];
            case 3: return p[3] - p[1];
            case 4: return p[2];
            case 5: return p[3] - p[2];
            default: return p[3] - wlim;
            }
        };
        next.clear();
        for (size_t i = 0; i < poly.size(); ++i) {
            const m3::Vert &u = poly[i], &v = poly[(i + 1) % poly.size()];
            const float du = dist(u), dv = dist(v);
            if (du >= 0) next.push_back(u);
            if ((du >= 0) != (dv >= 0)) {
                const float t = du / (du - dv);
                m3::Vert m;
                for (uint32_t k = 0; k < 4; ++k) m.pos[k] = u.pos[k] + t * (v.pos[k] - u.pos[k]);
                for (uint32_t j = 0; j < 16; ++j)
                    for (uint32_t k = 0; k < 4; ++k) m.var[j][k] = u.var[j][k] + t * (v.var[j][k] - u.var[j][k]);
                next.push_back(m);
            }
        }
        poly.swap(next);
    }
    for (size_t i = 1; i + 1 < poly.size(); ++i) setup(poly[0], poly[i], poly[i + 1], prov);
}

inline bool Gpu::window(const m3::Vert& v, float& wx, float& wy, float& wz, float& iw) const {
    iw = 1.0f / v.pos[3];
    wx = v.pos[0] * iw * m3::fixp(st(0x0a00)) + m3::fixp(st(0x0a0c));
    wy = v.pos[1] * iw * m3::fixp(st(0x0a04)) + m3::fixp(st(0x0a10));
    wz = v.pos[2] * iw * m3::f32(st(0x0a08)) + m3::f32(st(0x0a14));
    return true;
}

inline int64_t snap(float w) { return std::llround(static_cast<double>(w) * m3::kSub); }

// Viewport transform of one triangle, then its edge functions
inline void Gpu::setup(const m3::Vert& a, const m3::Vert& b, const m3::Vert& c, const m3::Vert& prov) {
    const m3::Vert* v[3] = {&a, &b, &c};
    float wx[3], wy[3], wz[3], iw[3];
    int64_t X[3], Y[3];
    for (uint32_t i = 0; i < 3; ++i) window(*v[i], wx[i], wy[i], wz[i], iw[i]), X[i] = snap(wx[i]), Y[i] = snap(wy[i]);
    raster(v, X, Y, wz, iw, prov, Kind::kTri);
}

// Lines clipped to the view volume, then a parallelogram (GL non-strict lines, UNVERIFIED for the PA): the
// width of PA_LINE_WIDTH * 2 across the minor axis, both ends 1/256 pixel back along the major axis (diamond exit)
inline void Gpu::line(const m3::Vert& a0, const m3::Vert& b0, const m3::Vert& prov) {
    ++lines;
    m3::Vert a = a0, b = b0;
    const float wlim = m3::f32(st(0x0a2c));
    float t0 = 0.0f, t1 = 1.0f;
    for (uint32_t plane = 0; plane < 7; ++plane) {
        auto dist = [&](const m3::Vert& v) {
            const float* p = v.pos;
            switch (plane) {
            case 0: return p[3] + p[0];
            case 1: return p[3] - p[0];
            case 2: return p[3] + p[1];
            case 3: return p[3] - p[1];
            case 4: return p[2];
            case 5: return p[3] - p[2];
            default: return p[3] - wlim;
            }
        };
        const float da = dist(a0), db = dist(b0);
        if (da < 0 && db < 0) return;
        if (da < 0) t0 = std::max(t0, da / (da - db));
        if (db < 0) t1 = std::min(t1, da / (da - db));
    }
    if (t0 > t1) return;
    auto lerp = [&](float t, m3::Vert& m) {
        for (uint32_t k = 0; k < 4; ++k) m.pos[k] = a0.pos[k] + t * (b0.pos[k] - a0.pos[k]);
        for (uint32_t j = 0; j < 16; ++j)
            for (uint32_t k = 0; k < 4; ++k) m.var[j][k] = a0.var[j][k] + t * (b0.var[j][k] - a0.var[j][k]);
    };
    if (t0 > 0) lerp(t0, a);
    if (t1 < 1) lerp(t1, b);
    float wx[2], wy[2], wz[2], iw[2];
    window(a, wx[0], wy[0], wz[0], iw[0]), window(b, wx[1], wy[1], wz[1], iw[1]);
    const float dx = wx[1] - wx[0], dy = wy[1] - wy[0];
    if (dx == 0.0f && dy == 0.0f) return;
    const float h = m3::f32(st(0x0a18));
    const bool xmajor = std::fabs(dx) >= std::fabs(dy);
    const float ox = xmajor ? 0.0f : h, oy = xmajor ? h : 0.0f;
    const int64_t bx = xmajor ? (dx > 0 ? 1 : -1) : 0, by = xmajor ? 0 : (dy > 0 ? 1 : -1);
    const uint32_t ends[4] = {0, 1, 1, 0};
    const float sgn[4] = {-1, -1, 1, 1};
    int64_t X[4], Y[4];
    for (uint32_t k = 0; k < 4; ++k)
        X[k] = snap(wx[ends[k]] + sgn[k] * ox), Y[k] = snap(wy[ends[k]] + sgn[k] * oy);
    // Each corner has the values at its t = (p - pa).(pb - pa) / |pb - pa|^2 (GL 4.6 equations 14.5 to 14.7, UNVERIFIED
    // for the PA)
    m3::Vert c[4];
    float cz[4], cw[4];
    const double ax = double(snap(wx[0])), ay = double(snap(wy[0])), ex = double(snap(wx[1])) - ax, ey = double(snap(wy[1])) - ay;
    for (uint32_t k = 0; k < 4; ++k) {
        const double px = double(X[k]), py = double(Y[k]);
        const float t = static_cast<float>(((px - ax) * ex + (py - ay) * ey) / (ex * ex + ey * ey));
        cw[k] = iw[0] + t * (iw[1] - iw[0]), cz[k] = wz[0] + t * (wz[1] - wz[0]);
        const float sp = cw[k] != 0.0f ? t * iw[1] / cw[k] : t;
        c[k] = a;
        for (uint32_t j = 0; j < 16; ++j)
            for (uint32_t q = 0; q < 4; ++q) c[k].var[j][q] = a.var[j][q] + sp * (b.var[j][q] - a.var[j][q]);
    }
    constexpr uint32_t kTris[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (const auto& t : kTris) {
        const m3::Vert* v[3];
        int64_t tx[3], ty[3];
        float tz[3], tw[3];
        for (uint32_t k = 0; k < 3; ++k) v[k] = &c[t[k]], tx[k] = X[t[k]], ty[k] = Y[t[k]], tz[k] = cz[t[k]], tw[k] = cw[t[k]];
        raster(v, tx, ty, tz, tw, prov, Kind::kLine, bx, by);
    }
}

// Points: dropped when the centre is outside the view volume, else a square of PA_POINT_SIZE * 2 or the VS size
inline void Gpu::point(const m3::Vert& v) {
    ++points;
    const float* p = v.pos;
    if (!(p[0] >= -p[3] && p[0] <= p[3] && p[1] >= -p[3] && p[1] <= p[3] && p[2] >= 0 && p[2] <= p[3] &&
          p[3] >= m3::f32(st(0x0a2c))))
        return;
    float wx, wy, wz, iw;
    window(v, wx, wy, wz, iw);
    const float size = st(0x0a34) & 4u ? v.psize : m3::f32(st(0x0a1c)) * 2.0f, h = size * 0.5f;
    pt_x = wx, pt_y = wy, pt_size = size;
    const float cx[4] = {wx - h, wx + h, wx + h, wx - h}, cy[4] = {wy - h, wy - h, wy + h, wy + h};
    constexpr uint32_t kTris[2][3] = {{0, 1, 2}, {0, 2, 3}};
    const m3::Vert* vv[3] = {&v, &v, &v};
    const float tz[3] = {wz, wz, wz}, tw[3] = {iw, iw, iw};
    for (const auto& t : kTris) {
        int64_t X[3], Y[3];
        for (uint32_t k = 0; k < 3; ++k) X[k] = snap(cx[t[k]]), Y[k] = snap(cy[t[k]]);
        raster(vv, X, Y, tz, tw, v, Kind::kPoint);
    }
}

// Cull and the edge functions of one triangle with the top-left fill rule at pixel centres
inline void Gpu::raster(const m3::Vert* const* vin, const int64_t* Xin, const int64_t* Yin, const float* wzin,
                        const float* iwin, const m3::Vert& prov, Kind k, int64_t sx, int64_t sy) {
    const m3::Vert* v[3] = {vin[0], vin[1], vin[2]};
    int64_t X[3] = {Xin[0], Xin[1], Xin[2]}, Y[3] = {Yin[0], Yin[1], Yin[2]};
    float wz[3] = {wzin[0], wzin[1], wzin[2]}, iw[3] = {iwin[0], iwin[1], iwin[2]};
    kind = k;
    // GL_MULTI_SAMPLE_CONFIG MSAA_SAMPLES: none, 2x, 4x
    const uint32_t msc = st(0x3818) & 3u;
    if (msc == 3) return error("GL_MULTI_SAMPLE_CONFIG MSAA_SAMPLES 3");
    ms_samples = msc == 2 ? 4 : msc == 1 ? 2 : 1;
    int64_t area = (X[1] - X[0]) * (Y[2] - Y[0]) - (X[2] - X[0]) * (Y[1] - Y[0]);
    if (!area) return;
    // Positive area is clockwise with y down (UNVERIFIED which orientation the PA calls CW). Whether the PA culls
    // the triangles of points and lines is not known: it does here, so the driver turns culling off for them.
    const uint32_t cull = st(0x0a34) >> 8 & 3u;
    const bool cw = k != Kind::kTri || area > 0;
    if ((cull == 1 && area > 0) || (cull == 2 && area < 0)) return;
    if ((st(0x0a34) >> 12 & 3u) != 2) return error("PA fill mode other than solid is not modelled");
    if (area < 0) std::swap(v[1], v[2]), std::swap(X[1], X[2]), std::swap(Y[1], Y[2]), std::swap(wz[1], wz[2]),
                  std::swap(iw[1], iw[2]), area = -area;
    // Depth offset in window z: SE_DEPTH_SCALE times the larger slope plus SE_DEPTH_BIAS
    float bias = m3::f32(st(0x0c14));
    if (const float scale = m3::f32(st(0x0c10)); scale != 0.0f) {
        const double fx = static_cast<double>(area) / (m3::kSub * m3::kSub);
        const double dzx = ((wz[1] - wz[0]) * (Y[2] - Y[0]) - (wz[2] - wz[0]) * (Y[1] - Y[0])) / m3::kSub / fx;
        const double dzy = ((wz[2] - wz[0]) * (X[1] - X[0]) - (wz[1] - wz[0]) * (X[2] - X[0])) / m3::kSub / fx;
        bias += static_cast<float>(scale * std::max(std::fabs(dzx), std::fabs(dzy)));
    }
    const bool half = st(0x0a28) & 0x10u;
    int64_t x0 = std::min({X[0], X[1], X[2]}) / m3::kSub - 1, x1 = std::max({X[0], X[1], X[2]}) / m3::kSub + 1;
    int64_t y0 = std::min({Y[0], Y[1], Y[2]}) / m3::kSub - 1, y1 = std::max({Y[0], Y[1], Y[2]}) / m3::kSub + 1;
    // Scissor (left/top inclusive) and clip rectangle, 16.16 fixed point: a pixel lies left of the integer part
    const int64_t sl = st(0x0c00) >> 16, stp = st(0x0c04) >> 16;
    const int64_t sr = std::min<int64_t>(st(0x0c08) >> 16, st(0x0c20) >> 16), sb = std::min<int64_t>(st(0x0c0c) >> 16, st(0x0c24) >> 16);
    x0 = std::max(x0, sl), y0 = std::max(y0, stp), x1 = std::min(x1, sr - 1), y1 = std::min(y1, sb - 1);
    if (x0 > x1 || y0 > y1) return;
    x0 &= ~int64_t{1}, y0 &= ~int64_t{1};
    // top-left rule; lines of major direction (sx, sy): a tie is in where the edge's inward normal points along it (the
    // software pipe's rule: the first column in, the last out; UNVERIFIED for the PA)
    auto edge = [&](uint32_t i, uint32_t j, int64_t px, int64_t py, bool& in) {
        const int64_t dx = X[j] - X[i], dy = Y[j] - Y[i], d = dx * sy - dy * sx;
        const int64_t e = dx * (py - Y[i]) - dy * (px - X[i]);
        in = e > 0 || (e == 0 && (d ? d > 0 : (dy < 0 || (dy == 0 && dx > 0))));
        return e;
    };
    // Inside test and barycentrics at a point
    auto at = [&](int64_t cx, int64_t cy, double* lam) {
        bool i0, i1, i2;
        const int64_t e0 = edge(1, 2, cx, cy, i0), e1 = edge(2, 0, cx, cy, i1), e2 = edge(0, 1, cx, cy, i2);
        lam[0] = static_cast<double>(e0) / area, lam[1] = static_cast<double>(e1) / area, lam[2] = static_cast<double>(e2) / area;
        return i0 && i1 && i2;
    };
    // Multisampling: coverage and depth at the samples of RA_MULTISAMPLE_UNK00E10, x | y << 4 in 1/16 pixel per
    // sample (UNVERIFIED); a pixel with any covered sample is shaded once, at its centre
    const uint32_t ms_pos = st(0x0e10), ms_en = st(0x3818) >> 4 & 0xfu;
    for (int64_t qy = y0; qy <= y1; qy += 2)
        for (int64_t qx = x0; qx <= x1; qx += 2) {
            Frag f[4];
            uint32_t cover = 0;
            for (uint32_t l = 0; l < 4; ++l) {
                const int64_t px = qx + (l & 1u), py = qy + (l >> 1);
                f[l].x = static_cast<int32_t>(px), f[l].y = static_cast<int32_t>(py);
                const int64_t cx = px * m3::kSub + (half ? m3::kSub / 2 : 0), cy = py * m3::kSub + (half ? m3::kSub / 2 : 0);
                double* b = f[l].bary;
                bool in = at(cx, cy, b);
                f[l].zd = b[0] * wz[0] + b[1] * wz[1] + b[2] * wz[2] + bias, f[l].z = static_cast<float>(f[l].zd);
                f[l].x_c = static_cast<float>(cx) / m3::kSub, f[l].y_c = static_cast<float>(cy) / m3::kSub;
                if (ms_samples > 1) {
                    f[l].smask = 0;
                    for (uint32_t s = 0; s < ms_samples; ++s) {
                        double lam[3];
                        if (at(px * m3::kSub + (ms_pos >> (8 * s) & 15u), py * m3::kSub + (ms_pos >> (8 * s + 4) & 15u), lam) &&
                            (ms_en >> s & 1u))
                            f[l].smask |= 1u << s;
                        f[l].szd[s] = lam[0] * wz[0] + lam[1] * wz[1] + lam[2] * wz[2] + bias;
                    }
                    in = f[l].smask != 0;
                }
                if (in && px >= sl && py >= stp && px < sr && py < sb) cover |= 1u << l;
            }
            if (cover) quad(f, cover, v, iw, prov, cw);
        }
}

// Varyings, PS and PE of a 2x2 quad; lane l = x + 2 * y, lanes outside the triangle are helpers
inline void Gpu::quad(Frag* f, uint32_t cover, const m3::Vert* const* v, const float* iw, const m3::Vert& prov, bool cw) {
    if (ps_cache_draw != draws) {
        shader_code(true, ps_code, ps_uni, ps_temps);
        ps_cache_draw = draws;
    }
    const std::vector<uint32_t>& pcode = ps_code;
    const uint32_t ptemps = ps_temps;
    const uint32_t nvar = st(0x0a30) >> 8 & 0xffu, nps = st(0x1008) & 0x1fu, ms = ms_samples > 1 ? 1 : 0;
    // Multisampling adds an input (Mesa etnaviv_shader.c:309-312; what the PS finds there is not known: 0 here)
    if (ps_clobbered) return error("PS_INPUT_COUNT and PS_TEMP_REGISTER_CONTROL not written after GL_MULTI_SAMPLE_CONFIG");
    if (nps != nvar + 1 + ms) return error("PS_INPUT_COUNT is not the varyings, the position and the multisample input");
    if (ptemps < nps) return error("PS temps below its inputs");
    // Varying layout: GL_VARYING_NUM_COMPONENTS (4 bits per varying, two words) and the total, padded to even
    uint32_t total = 0, ncomp[16] = {};
    for (uint32_t i = 0; i < nvar; ++i) {
        ncomp[i] = st(i < 8 ? 0x3820 : 0x3834) >> (4 * (i % 8)) & 7u;
        if (!ncomp[i] || ncomp[i] > 4) return error("varying without components");
        total += ncomp[i];
    }
    if ((st(0x381c) & 0xffu) != ((total + 1) & ~1u)) return error("GL_VARYING_TOTAL_COMPONENTS");
    // GL_VARYING_COMPONENT_USE: 2 bits per component, 16 per word at 0x3828, 0x382c, 0x3838, 0x3854; 0 is unused
    constexpr uint32_t kUse[4] = {0x3828, 0x382c, 0x3838, 0x3854};
    uint32_t use[64] = {};
    for (uint32_t i = 0; i < 64; ++i) {
        use[i] = st(kUse[i / 16]) >> (2 * (i % 16)) & 3u;
        if ((use[i] != 0) != (i < total)) return error("use of varying component " + std::to_string(i) + " against the total");
        if (use[i] >= 2 && (kind != Kind::kPoint || !(st(0x0a34) & 0x10u)))
            return error("point coordinate without a point sprite");
    }
    if (nvar && ((st(0x0e00) & 2u) != 0) != (ncomp[nvar - 1] <= 2)) return error("RA_CONTROL LAST_VARYING_2X");
    const bool flat_model = (st(0x0a34) >> 16 & 3u) == 0;
    gcsim::Machine ps;
    // Multisampling takes one of the PS temps (Mesa etnaviv_shader.c:313 adds one; which one is not known)
    ps.cfg = core.sh, ps.cfg.temps = ptemps - ms, ps.uniforms = ps_uni;
    ps.tex = [this](const gcsim::TexReq& q, uint32_t o[4][gcsim::kLanes]) { texture(q, o, true); };
    ps.mem = [this](uint32_t a, uint32_t& o) { return shader_load(a, o); };
    ps.reset();
    for (uint32_t l = 0; l < 4; ++l) {
        const double* b = f[l].bary;
        const double w = b[0] * iw[0] + b[1] * iw[1] + b[2] * iw[2];
        const float pos[4] = {f[l].x_c, f[l].y_c, f[l].z, static_cast<float>(w)};
        for (uint32_t c = 0; c < 4; ++c) ps.reg(0, c, l) = m3::u32(pos[c]);
        // The front face in internal register 0: 1.0 for clockwise triangles (as the PA culls them), else 0.0
        for (uint32_t c = 0; c < 4; ++c) ps.internal[c][l] = m3::u32(cw ? 1.0f : 0.0f);
        for (uint32_t i = 0, at = 0; i < nvar; at += ncomp[i++]) {
            const bool flat = flat_model && !(st(0x0a40 + 4 * i) & 1u);
            for (uint32_t c = 0; c < 4; ++c) {
                float val = 0.0f;
                // POINTCOORD_X / _Y: the sample position in the point square, from its top left
                if (c < ncomp[i] && use[at + c] >= 2) {
                    const float o = use[at + c] == 2 ? f[l].x_c - (pt_x - pt_size * 0.5f) : f[l].y_c - (pt_y - pt_size * 0.5f);
                    val = o / pt_size;
                } else if (c < ncomp[i]) {
                    if (flat) val = prov.var[i][c];
                    else val = static_cast<float>((b[0] * iw[0] * v[0]->var[i][c] + b[1] * iw[1] * v[1]->var[i][c] +
                                                   b[2] * iw[2] * v[2]->var[i][c]) / w);
                }
                ps.reg(i + 1, c, l) = m3::u32(val);
            }
        }
    }
    if (!ps.run(pcode.data(), static_cast<uint32_t>(pcode.size() / 4), 0xfu)) {
        for (auto& e : ps.errors) error("PS: " + e);
        return;
    }
    // Render targets of PS_CONTROL RT_COUNT: output registers and SATURATE_RTn of PS_OUTPUT_REG and PS_CONTROL, past
    // the fourth of PS_OUTPUT_REG2; PS_CONTROL_EXT output modes other than NORMAL (integer and 32-bit) are not modelled
    const uint32_t pctl = st(0x1010), nrt = (pctl >> 8 & 7u) + 1;
    if (nrt > core.rts) return error("PS_CONTROL RT_COUNT beyond the render targets of the core");
    if (core.halti >= 0 && st(0x1030) != 0) return error("PS_CONTROL_EXT output mode is not modelled");
    if (core.rts < 8 && st(0x102c) != 0) return error("PS_OUTPUT_REG2 on a core without 8 render targets");
    uint32_t out[8];
    bool sat[8];
    for (uint32_t i = 0; i < nrt; ++i) {
        const uint32_t w = i < 4 ? st(0x1004) >> (8 * i) : st(0x102c) >> (8 * (i - 4));
        out[i] = w & 0x7fu, sat[i] = i < 4 ? pctl >> (1 + i) & 1u : w >> 7 & 1u;
    }
    for (uint32_t l = 0; l < 4; ++l) {
        if (!(cover >> l & 1u) || (ps.killed >> l & 1u)) continue;
        float col[8][4];
        for (uint32_t i = 0; i < nrt; ++i)
            for (uint32_t c = 0; c < 4; ++c) {
                col[i][c] = m3::f32(ps.reg(out[i], c, l));
                if (sat[i]) col[i][c] = std::isnan(col[i][c]) ? 0.0f : std::clamp(col[i][c], 0.0f, 1.0f);
            }
        // The PE takes the depth from t0.z after the shader (Mesa etnaviv_compiler_nir_ra.c REG_FRAG_DEPTH)
        Frag g = f[l];
        const bool zout = ps.reg(0, 2, l) != m3::u32(f[l].z);
        if (zout) g.zd = m3::f32(ps.reg(0, 2, l));
        // Sample s of a pixel at column s % 2 and row s / 2 of its block of the target (UNVERIFIED)
        if (ms_samples > 1) {
            const uint32_t xs = 2, ys = ms_samples / 2;
            for (uint32_t s = 0; s < ms_samples; ++s) {
                if (!(f[l].smask >> s & 1u)) continue;
                Frag h = g;
                h.x = f[l].x * static_cast<int32_t>(xs) + static_cast<int32_t>(s % xs);
                h.y = f[l].y * static_cast<int32_t>(ys) + static_cast<int32_t>(s / xs);
                if (!zout) h.zd = f[l].szd[s];
                pe(h, col, nrt, sat, cw);
            }
        } else {
            pe(g, col, nrt, sat, cw);
        }
        ++fragments;
    }
}

// Depth and stencil tests, blending and the colour writes of one fragment. Targets past the first take their format
// and layout from RT_CONFIG and share the component mask, blending, logic op and dithering of the first (UNVERIFIED;
// per-target states come with HALTI5), without tile status
inline void Gpu::pe(const Frag& f, const float (*cols)[4], uint32_t nrt, const bool* sats, bool cw) {
    const uint32_t dcfg = st(0x1400);
    const bool zs = (dcfg & 3u) != 0 && !(dcfg & 0x01000000u);
    if ((dcfg & 3u) == 2) return error("W depth is not modelled");
    if (zs) {
        const bool d24 = dcfg & 0x10u;
        const uint32_t cpp = d24 ? 4 : 2;
        const Layout l = pe_layout(true, cpp);
        const uint64_t at = l.addr(static_cast<uint32_t>(f.x), static_cast<uint32_t>(f.y));
        pe_ts_touch(true, at, false);
        uint8_t raw[4] = {};
        vrd(at, raw, cpp);
        uint32_t word = raw[0] | raw[1] << 8 | raw[2] << 16 | static_cast<uint32_t>(raw[3]) << 24;
        const float norm = m3::f32(st(0x140c));
        const double zc = std::clamp(f.zd, 0.0, 1.0);
        const uint32_t z = static_cast<uint32_t>(std::floor(zc * norm + 0.5));
        const uint32_t dold = d24 ? word >> 8 : word & 0xffffu;
        const bool dpass = m3::compare(dcfg >> 8 & 7u, z, dold);
        // Stencil: TWO_SIDED takes the back states for counter-clockwise triangles (Mesa etnaviv_zsa.c)
        const uint32_t scfg = st(0x141c), sop = st(0x1418), smode = scfg & 3u;
        bool spass = true;
        uint32_t s = word & 0xffu;
        if (d24 && smode) {
            const bool back = smode == 2 && !cw;
            const uint32_t ref = back ? st(0x14a0) & 0xffu : scfg >> 8 & 0xffu;
            const uint32_t mask = back ? st(0x14b8) & 0xffu : scfg >> 16 & 0xffu;
            const uint32_t wmask = back ? st(0x14b8) >> 8 & 0xffu : scfg >> 24;
            const uint32_t o = back ? sop >> 16 : sop;
            spass = m3::compare(o & 7u, ref & mask, s & mask);
            const uint32_t op = !spass ? o >> 8 & 7u : !dpass ? o >> 12 & 7u : o >> 4 & 7u;
            const uint32_t ns = m3::stencil_op(op, s, ref);
            s = (s & ~wmask) | (ns & wmask);
        } else if (smode) {
            return error("stencil without a D24S8 depth buffer");
        }
        uint32_t nword = word;
        if (d24 && smode) nword = (nword & ~0xffu) | s;
        if (spass && dpass && (dcfg & 0x1000u)) nword = d24 ? (nword & 0xffu) | z << 8 : z;
        if (nword != word) {
            pe_ts_touch(true, at, true);
            for (uint32_t b = 0; b < cpp; ++b) raw[b] = static_cast<uint8_t>(nword >> (8 * b));
            vwr(at, raw, cpp);
        }
        if (!spass || !dpass) return;
    }
    const uint32_t cfmt = st(0x142c);
    if (st(0x14a8) != ~0u || st(0x14ac) != ~0u) return error("PE dithering is not modelled");
    const uint32_t comps = cfmt >> 8 & 0xfu;
    for (uint32_t rt = 0; rt < nrt; ++rt) {
        const float* col = cols[rt];
        const bool sat = sats[rt];
        m3::PeFmt pf;
        const uint32_t cfg = rt ? st((core.rts == 8 ? 0x14900 : 0x1580) + 4 * (rt - 1)) : 0;
        if (cfg & 0x44000000u) return error("RT_CONFIG SRGB or SUPER_TILED_NEW is not modelled");
        const uint32_t fmt = rt ? cfg >> 20 & 0x3fu : cfmt & 0x10u ? cfmt >> 24 & 0x7fu : cfmt & 0xfu;
        if (!m3::pe_format(fmt, pf)) return error("PE colour format " + std::to_string(fmt) + " is not modelled");
        const Layout l = pe_layout(false, pf.cpp, rt);
        const uint64_t at = l.addr(static_cast<uint32_t>(f.x), static_cast<uint32_t>(f.y));
        const uint32_t acfg = st(0x1428), lop = st(0x14a4) & 0xfu;
        const bool overwrite = cfmt & 0x10000u, blend = acfg & 1u;
        if (overwrite && (blend || lop != 12 || comps != 0xfu))
            return error("PE OVERWRITE with blending, a logic op or a partial mask");
        for (uint32_t c = 0; c < 4; ++c)
            if (!sat && (col[c] < 0.0f || col[c] > 1.0f || std::isnan(col[c])))
                return error("unsaturated PS output outside [0, 1]");
        if (!rt) pe_ts_touch(false, at, true);
        uint8_t raw[4] = {};
        vrd(at, raw, pf.cpp);
        const uint32_t old = raw[0] | raw[1] << 8 | raw[2] << 16 | static_cast<uint32_t>(raw[3]) << 24;
        float dst[4];
        for (uint32_t c = 0; c < 4; ++c) {
            const uint32_t n = pf.bits[c], mx = (1u << n) - 1u;
            dst[c] = n ? static_cast<float>(old >> m3::pe_shift(pf, c) & mx) / static_cast<float>(mx) : 1.0f;
        }
        float res[4] = {col[0], col[1], col[2], col[3]};
        if (blend) {
            const uint32_t k = st(0x1424);
            const float kc[4] = {(k >> 16 & 0xffu) / 255.0f, (k >> 8 & 0xffu) / 255.0f, (k & 0xffu) / 255.0f, (k >> 24) / 255.0f};
            const bool sep = acfg & 0x10000u;
            for (uint32_t c = 0; c < 4; ++c) {
                const bool a = c == 3 && sep;
                const uint32_t sf = a ? acfg >> 20 & 15u : acfg >> 4 & 15u, df = a ? acfg >> 24 & 15u : acfg >> 8 & 15u;
                const uint32_t eq = a ? acfg >> 28 & 7u : acfg >> 12 & 7u;
                res[c] = std::clamp(m3::blend_eq(eq, col[c], dst[c], m3::blend_factor(sf, col, dst, kc, c),
                                                 m3::blend_factor(df, col, dst, kc, c)), 0.0f, 1.0f);
            }
        }
        uint32_t word = old;
        for (uint32_t c = 0; c < 4; ++c) {
            const uint32_t n = pf.bits[c], mx = (1u << n) - 1u, sh = m3::pe_shift(pf, c);
            if (!n || !(comps >> c & 1u)) continue;
            uint32_t q = static_cast<uint32_t>(std::floor(static_cast<double>(res[c]) * mx + 0.5));
            if (lop != 12) q = m3::logic_op(lop, q, old >> sh & mx) & mx;
            word = (word & ~(mx << sh)) | q << sh;
        }
        for (uint32_t b = 0; b < pf.cpp; ++b) raw[b] = static_cast<uint8_t>(word >> (8 * b));
        vwr(at, raw, pf.cpp);
    }
}

} // namespace gcm
