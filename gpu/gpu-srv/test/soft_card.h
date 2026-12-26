// Card of PipeLevel::kFixed for host tests: what the hardware does in software
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/glsl.h"
#include "core/shader/ir.h"
#include "core/util/sw_pipe.h"
#include "drivers/common/tnl.h"
#include "gpu-srv/pipe_srv.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace soft {

constexpr uint32_t kUnits = abi::kPipeFixedUnits; // texture units at most

namespace P = gpu::pipe;
namespace G = gpu::shader::glsl;
using abi::PipeFmt;
using abi::PipePrim;

inline bool g_full = false; // every mode of GL 1.3 in place of those of a simple card
inline uint32_t g_units = 2; // texture units the card reports, at most kUnits
inline uint8_t* g_mem = nullptr; // where VRAM address 0 is
inline size_t g_mem_size = ~size_t{0};
inline bool (*g_batch_hook)(const P::State&, const fb::tnl::Batch&) = nullptr; // false: the batch is not drawn

inline uint32_t card_fmt_caps(fb::FbDev*, PipeFmt f);

// Driver-layout textures that the card placed (bo_place_kinds with kTexLayout): its key to the address of the texels
struct Keyed {
    uint64_t key, at, bytes;
};
inline std::vector<Keyed> g_keyed;
inline uint64_t texels_at(uint64_t vram) {
    for (const Keyed& k : g_keyed)
        if (k.key == vram) return k.at;
    return vram;
}

inline uint64_t card_tex_size(fb::FbDev*, const P::Texture& t) {
    const bool ok = t.fmt == PipeFmt::kB8G8R8A8Unorm || t.fmt == PipeFmt::kB5G6R5Unorm || t.fmt == PipeFmt::kZ24UnormS8Uint;
    const bool target = t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::kRect;
    const bool more = g_full && t.target <= abi::PipeTexTarget::kCube && card_fmt_caps(nullptr, t.fmt);
    return ((ok && target) || more) && t.width <= 2048 && t.height <= 2048
               ? P::linear_size(t.fmt, t.target, t.width, t.height, t.depth, t.levels, t.samples) : 0;
}
inline bool card_tex_rows(const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                          uint8_t* data, bool write) {
    const uint32_t b = P::fmt_info(t.fmt).bytes, lw = std::max(t.width >> level, 1u);
    auto* at = g_mem + texels_at(t.mem.vram) + P::linear_offset(t, level, layer);
    for (uint32_t r = 0; r < h; ++r) {
        uint8_t* p = at + (size_t{y + r} * lw + x) * b;
        write ? memcpy(p, data + size_t{r} * w * b, w * b) : memcpy(data + size_t{r} * w * b, p, w * b);
    }
    return true;
}
inline bool card_tex_write(fb::FbDev*, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                           uint32_t h, const void* data) {
    return card_tex_rows(t, level, layer, x, y, w, h, const_cast<uint8_t*>(static_cast<const uint8_t*>(data)), true);
}
inline bool card_tex_read(fb::FbDev*, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                          uint32_t h, void* data) {
    return card_tex_rows(t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false);
}
inline P::Surface tight(P::Surface s) {
    if (!s.valid()) return s;
    P::Texture t;
    t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height, t.depth = s.depth, t.levels = s.levels;
    s.pitch = s.width * P::fmt_info(s.fmt).bytes;
    s.mem.vram = texels_at(s.mem.vram) + P::linear_offset(t, s.level, s.layer), s.mem.size = uint64_t{s.pitch} * s.height;
    s.sample_stride = s.mem.size;
    return s;
}
inline bool card_clear(fb::FbDev*, P::State& st, const P::Clear& c) {
    auto s = std::make_unique<P::State>(st);
    s->color[0] = tight(st.color[0]), s->zs = tight(st.zs);
    return gpu::sw::sw_pipe_clear(g_mem, g_mem_size, *s, c);
}
inline bool card_blit(fb::FbDev*, const P::Surface& d, const P::Rect& dr, const P::Surface& s, const P::Rect& sr, abi::PipeFilter f,
                      bool mx, bool my) {
    if (mx || my || d.fmt != s.fmt || dr.w != sr.w || dr.h != sr.h) return false;
    return gpu::sw::sw_pipe_blit(g_mem, g_mem_size, tight(d), dr, tight(s), sr, f);
}
inline void card_caps(fb::FbDev*, abi::PipeCaps& c) {
    c.level = c.hw_level = static_cast<uint32_t>(abi::PipeLevel::kFixed), c.features = abi::kPipeFeatHw;
    c.max_tex_size = 2048, c.max_fs_units = g_units, c.max_targets = 1, c.max_attribs = 16;
    c.env_ops = 0xff;
    if (!g_full) return;
    c.features |= abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    c.max_tex3d_size = 256, c.max_cube_size = 2048;
    c.max_point_size = c.max_line_width = __builtin_bit_cast(uint32_t, 64.0f);
    c.blend_src = c.blend_dst = (1u << static_cast<uint32_t>(abi::PipeBlendFactor::kSrc1Color)) - 1, c.blend_eqs = 0x1f, c.stencil_ops = 0xff, c.tex_wraps = 0x3f;
    c.fixed_flags = abi::kPipeFixedCrossbar | abi::kPipeFixedSepAlpha | abi::kPipeFixedLogicOp | abi::kPipeFixedPolyStipple |
                    abi::kPipeFixedColorMask | abi::kPipeFixedTwoStencil;
}
inline uint32_t card_fmt_caps(fb::FbDev*, PipeFmt f) {
    const bool more = f == PipeFmt::kB5G6R5Unorm || f == PipeFmt::kB5G5R5A1Unorm || f == PipeFmt::kB4G4R4A4Unorm ||
                      f == PipeFmt::kZ24UnormS8Uint || f == PipeFmt::kZ16Unorm || f == PipeFmt::kB2G3R3Unorm || f == PipeFmt::kB8G8R8Unorm;
    return f == PipeFmt::kB8G8R8A8Unorm || (g_full && more) ? gpu::sw::sw_pipe_fmt_caps(f) : 0;
}
inline std::string num(double v) {
    char b[40];
    snprintf(b, sizeof(b), "%.9g", v);
    if (!strpbrk(b, ".en")) strcat(b, ".0");
    return v < 0 ? "(" + std::string(b) + ")" : b;
}
inline std::string vec(const float* v, int n) {
    std::string s = "vec" + std::to_string(n) + "(";
    for (int i = 0; i < n; ++i) s += (i ? "," : "") + num(v[i]);
    return s + ")";
}
inline std::string mat(const P::Mat4& m) {
    std::string s = "mat4(";
    for (int i = 0; i < 16; ++i) s += (i ? "," : "") + num(m.m[i]);
    return s + ")";
}

// What the card does with a fragment (GL 2.1 sections 3.8.13, 3.9, 3.10, 4.1.4)
inline std::string fragment_glsl(const P::Fixed& f, uint32_t units, const abi::PipeTexTarget* targets = nullptr) {
    std::string s = "#version 120\n#extension GL_ARB_texture_rectangle : enable\n";
    auto kind = [&](uint32_t u) {
        static const char* const kKinds[] = {"1D", "2D", "3D", "Cube"};
        const auto t = targets ? static_cast<uint32_t>(targets[u]) : 1u;
        return std::string(t < 4 ? kKinds[t] : "2DRect");
    };
    for (uint32_t u = 0; u < kUnits; ++u)
        if (units >> u & 1) s += "uniform sampler" + kind(u) + " t" + std::to_string(u) + ";\n";
    s += "void main() {\n vec4 p = gl_Color, c = p;\n";
    for (uint32_t u = 0; u < kUnits; ++u)
        if (units >> u & 1) s += " vec4 x" + std::to_string(u) + " = texture" + kind(u) + (kind(u) == "Cube" ? "(t" : "Proj(t") + std::to_string(u) +
                                 ", gl_TexCoord[" + std::to_string(u) + "]" + (kind(u) == "Cube" ? ".xyz" : "") + ");\n";
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (!(units >> u & 1)) continue;
        const abi::PipeTexEnv& e = f.unit[u].env;
        auto arg = [&](uint32_t src, uint32_t operand, bool alpha) {
            const auto k = static_cast<abi::PipeEnvSrc>(src);
            std::string v = k == abi::PipeEnvSrc::kTexture ? "x" + std::to_string(u) : k == abi::PipeEnvSrc::kConstant ? vec(e.constant, 4)
                          : k == abi::PipeEnvSrc::kPrimary ? "p" : k == abi::PipeEnvSrc::kPrevious ? "c" : "x" + std::to_string(src - 8);
            const bool a = alpha || operand >= 2;
            v += a ? ".a" : ".rgb";
            if (operand & 1) v = "(1.0 - " + v + ")";
            return a && !alpha ? "vec3(" + v + ")" : v;
        };
        auto combine = [&](uint32_t op, const uint32_t* src, const uint32_t* operand, uint32_t shift, bool alpha) {
            std::string a[3];
            for (int i = 0; i < 3; ++i) a[i] = arg(src[i], operand[i], alpha);
            const std::string half = alpha ? "0.5" : "vec3(0.5)", dot = "4.0 * dot(" + a[0] + " - 0.5, " + a[1] + " - 0.5)";
            std::string r;
            switch (static_cast<abi::PipeEnvOp>(op)) {
            case abi::PipeEnvOp::kReplace: r = a[0]; break;
            case abi::PipeEnvOp::kModulate: r = a[0] + " * " + a[1]; break;
            case abi::PipeEnvOp::kAdd: r = a[0] + " + " + a[1]; break;
            case abi::PipeEnvOp::kAddSigned: r = a[0] + " + " + a[1] + " - " + half; break;
            case abi::PipeEnvOp::kInterpolate: r = "mix(" + a[1] + ", " + a[0] + ", " + a[2] + ")"; break;
            case abi::PipeEnvOp::kSubtract: r = a[0] + " - " + a[1]; break;
            default: r = "vec3(" + dot + ")"; break;
            }
            return "clamp((" + r + ") * " + num(1 << shift) + ", 0.0, 1.0)";
        };
        s += " { vec3 rgb = " + combine(e.op_rgb, e.src_rgb, e.operand_rgb, e.shift_rgb, false) + ";\n";
        // GL 2.1 3.8.13: "The RGB and ALPHA results of the texture function are then multiplied by the values of RGB SCALE
        // and ALPHA SCALE, respectively." The ALPHA result of DOT3_RGBA is the dot product (table 3.23)
        s += "   float a = " + (e.op_rgb == static_cast<uint32_t>(abi::PipeEnvOp::kDot3Rgba)
                                    ? combine(e.op_rgb, e.src_rgb, e.operand_rgb, e.shift_a, false) + ".r"
                                    : combine(e.op_a, e.src_a, e.operand_a, e.shift_a, true)) + ";\n   c = vec4(rgb, a); }\n";
    }
    if (P::color_sum(f)) s += " c.rgb = min(c.rgb + gl_SecondaryColor.rgb, 1.0);\n";
    static const char* const kPass[] = {"false", "<", "==", "<=", ">", "!=", ">=", "true"};
    const auto af = static_cast<uint32_t>(f.alpha_func);
    if (af == 0) s += " discard;\n";
    else if (af < 7) s += std::string(" if (!(c.a ") + kPass[af] + " " + num(f.alpha_ref) + ")) discard;\n";
    if (f.fog != abi::PipeFog::kOff) s += " c.rgb = mix(" + vec(f.fog_color, 3) + ", c.rgb, gl_FogFragCoord);\n";
    return s + " gl_FragColor = c;\n}\n";
}

struct Prog {
    G::Program p;
    std::vector<uint8_t> wire[2];
    int unit[kUnits]; // IR sampler of each t<u>
    Prog() { std::fill(std::begin(unit), std::end(unit), -1); }
};
// Samplers are named <prefix><unit>
inline std::unique_ptr<Prog> build(const std::string& vs, const std::string& fs, const char* prefix = "t") {
    G::Shader a, b;
    G::Options o;
    o.max_version = 130;
    auto r = std::make_unique<Prog>();
    static const std::vector<std::string> kTc = [] {
        std::vector<std::string> n;
        for (uint32_t u = 0; u < kUnits; ++u) n.push_back("a_tc" + std::to_string(u));
        return n;
    }();
    static const std::vector<G::AttribBinding> kBind = [] {
        std::vector<G::AttribBinding> b = {{"a_pos", 0}, {"a_nrm", 2}, {"a_col", 3}, {"a_sec", 4}, {"a_fog", 5}};
        for (uint32_t u = 0; u < kUnits; ++u) b.push_back({kTc[u].c_str(), 8 + u});
        return b;
    }();
    if (!G::compile(gpu::shader::Stage::kVertex, vs.c_str(), vs.size(), o, a) || !G::compile(gpu::shader::Stage::kFragment, fs.c_str(), fs.size(), o, b) ||
        !G::link(a, b, kBind.data(), static_cast<uint32_t>(kBind.size()), r->p)) {
        printf("%s\n%s\n%s\n%s\n%s\n", vs.c_str(), fs.c_str(), a.log.data() ? a.log.data() : "", b.log.data() ? b.log.data() : "", r->p.log.data() ? r->p.log.data() : "");
        abort();
    }
    for (const G::SamplerUnit& s : r->p.samplers)
        r->unit[atoi(r->p.str(r->p.uniforms[s.uniform].name) + strlen(prefix))] = s.unit[1];
    const gpu::shader::Module* m[2] = {&r->p.vs, &r->p.fs};
    for (int i = 0; i < 2; ++i) {
        gpu::Vec<uint8_t> w;
        if (!gpu::shader::serialize(*m[i], w)) abort();
        r->wire[i].assign(w.begin(), w.end());
    }
    return r;
}

// The pass-through vertex shader of card_draw: tnl has transformed, lit and clipped the vertices
inline std::string vertex_glsl() {
    std::string vs = "#version 120\nattribute vec4 a_pos, a_col";
    for (uint32_t u = 0; u < kUnits; ++u) vs += ", a_tc" + std::to_string(u);
    vs += "; attribute vec3 a_sec; attribute float a_fog;\nvoid main() {\n gl_Position = a_pos;\n"
          " gl_FrontColor = a_col; gl_FrontSecondaryColor = vec4(a_sec, 0.0); gl_FogFragCoord = a_fog;";
    for (uint32_t u = 0; u < kUnits; ++u) vs += " gl_TexCoord[" + std::to_string(u) + "] = a_tc" + std::to_string(u) + ";";
    return vs + "\n}\n";
}

constexpr uint32_t kVertexFloats = 12 + 4 * kUnits; // position, colour, secondary colour, fog, texture coordinates
constexpr float kView = 4096.0f;                    // viewport of the screen positions

// The vertices of a batch as vertex_glsl() takes them, positions undivided in clip space of a kView viewport
inline void pack_vertices(const fb::tnl::Batch& b, std::vector<float>& data) {
    data.assign(size_t{b.verts} * kVertexFloats, 0.0f);
    for (uint32_t i = 0; i < b.verts; ++i) {
        const fb::tnl::Vertex& v = b.vertex(i);
        float* o = &data[size_t{i} * kVertexFloats];
        const float w = 1.0f / v.rhw;
        o[0] = v.x / kView * w, o[1] = v.y / kView * w, o[2] = v.z * w, o[3] = w;
        for (int c = 0; c < 4; ++c) o[4 + c] = static_cast<float>(v.argb >> (c == 3 ? 24 : 16 - 8 * c) & 255) / 255.0f;
        for (int c = 0; c < 3; ++c) o[8 + c] = static_cast<float>(v.spec >> (16 - 8 * c) & 255) / 255.0f;
        o[11] = static_cast<float>(v.spec >> 24) / 255.0f;
        for (uint32_t u = 0; u < b.units && u < kUnits; ++u) memcpy(o + 12 + 4 * u, b.tex(i, u), 16);
    }
}

// The state of a draw of pack_vertices() data in vertex buffer 0: no fixed function, the raster work done by tnl
inline void pass_state(P::State& s, const fb::tnl::Batch& b) {
    const uint32_t front_ccw = s.rs.flags & abi::kPipeRsFrontCcw;
    s.ff = nullptr, s.edge = {}, s.ib = {};
    s.vp = {-kView, -kView, 2 * kView, 2 * kView, 0.0f, 1.0f};
    const uint32_t bits = s.rs.subpixel_bits, floor = s.rs.snap_floor;
    s.rs = {}, s.rs.flags = abi::kPipeRsClipHalfZ | front_ccw, s.rs.subpixel_bits = bits, s.rs.snap_floor = floor;
    // points and lines have no facing: the state of the polygon's face
    if (!b.fill && b.back) s.ds.front = s.ds.back;
    else if (!b.fill) s.ds.back = s.ds.front;
    s.vb[0] = {{}, kVertexFloats * 4, 0};
    s.nattrib = 0;
    s.attrib[s.nattrib++] = {0, 0, PipeFmt::kR32G32B32A32Float, 0};
    s.attrib[s.nattrib++] = {3, 0, PipeFmt::kR32G32B32A32Float, 4 * 4u};
    s.attrib[s.nattrib++] = {4, 0, PipeFmt::kR32G32B32Float, 8 * 4u};
    s.attrib[s.nattrib++] = {5, 0, PipeFmt::kR32Float, 11 * 4u};
    for (uint32_t u = 0; u < kUnits; ++u) s.attrib[s.nattrib++] = {static_cast<uint8_t>(8 + u), 0, PipeFmt::kR32G32B32A32Float, (12 + 4 * u) * 4u};
}

// Rasterizes the triangles with perspective-correct colours as the software pipe does, so that only the work of the
// shared layer can make a difference
inline bool card_draw(fb::FbDev*, const P::State& st, const fb::tnl::Batch& b) {
    if (g_batch_hook && !g_batch_hook(st, b)) return true;
    const uint32_t used = fb::tnl::tex_units(st);
    static std::map<std::string, std::pair<std::unique_ptr<Prog>, std::array<void*, 2>>> cache;
    abi::PipeTexTarget targets[kUnits];
    for (uint32_t u = 0; u < kUnits; ++u) targets[u] = st.tex[1][u].tex.target;
    const std::string fs = fragment_glsl(*st.ff, used, targets);
    auto& e = cache[fs];
    if (!e.first) {
        if (cache.size() > 64) {
            for (auto& c : cache)
                if (c.second.first && &c.second != &e) for (void* p : c.second.second) gpusrv::g_sw_backend.shader_destroy(p);
            cache.clear();
            return card_draw(nullptr, st, b);
        }
        e.first = build(vertex_glsl(), fs);
        e.second = {gpusrv::g_sw_backend.shader_create(e.first->p.vs), gpusrv::g_sw_backend.shader_create(e.first->p.fs)};
    }
    std::vector<float> data;
    pack_vertices(b, data);
    auto s = std::make_unique<P::State>(st);
    const auto base = reinterpret_cast<uintptr_t>(g_mem);
    pass_state(*s, b);
    s->color[0] = tight(st.color[0]), s->zs = tight(st.zs);
    s->color[0].mem.vram += base, s->zs.mem.vram += base;
    s->vs = static_cast<P::Shader*>(e.second[0]), s->fs = static_cast<P::Shader*>(e.second[1]), s->vs_ir = &e.first->p.vs, s->fs_ir = &e.first->p.fs;
    s->vb[0].mem = {reinterpret_cast<uintptr_t>(data.data()), data.size() * 4};
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (e.first->unit[u] < 0) continue;
        P::TexBinding& t = s->tex[1][e.first->unit[u]];
        t = st.tex[1][u], t.tex.driver_layout = false, t.tex.mem.vram = texels_at(t.tex.mem.vram) + base;
    }
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.first = 0, d.count = b.verts, d.instances = 1;
    return gpusrv::g_sw_backend.draw(nullptr, ~uint64_t{0}, *s, d, nullptr, nullptr);
}

inline void card_hooks(fb::FbDev& d) {
    d.pipe_caps = card_caps, d.pipe_fmt_caps = card_fmt_caps, d.pipe_tex_size = card_tex_size;
    d.pipe_tex_write = card_tex_write, d.pipe_tex_read = card_tex_read, d.pipe_clear = card_clear;
    d.pipe_blit = card_blit, d.draw_tris = card_draw;
}

} // namespace soft
