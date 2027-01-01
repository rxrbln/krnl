// Host test: software pipeline rasterization, clipping, fragment ops, formats, texturing and performance
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "core/shader/interp.h"
#include "core/util/draw_constant.h"
#include "core/util/fallback_geom.h"
#include "core/util/geom_rules.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_pipe.h"
#include "core/util/sw_pipe_fixed.h"
#include "core/util/sw_tex.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <numeric>
#include <random>
#include <string>
#include <vector>

using namespace gpu;
using namespace gpu::shader;
using abi::PipeFmt;
namespace ip = gpu::shader::interp;

static int fails, checks;
#define CHECK(c)                                                                                                       \
    do {                                                                                                               \
        ++checks;                                                                                                      \
        if (!(c)) {                                                                                                    \
            printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c);                                                         \
            ++fails;                                                                                                   \
        }                                                                                                              \
    } while (0)
#define CHECKM(c, ...)                                                                                                 \
    do {                                                                                                               \
        ++checks;                                                                                                      \
        if (!(c)) {                                                                                                    \
            printf("FAIL %s:%d %s: ", __FILE__, __LINE__, #c);                                                         \
            printf(__VA_ARGS__);                                                                                       \
            printf("\n");                                                                                              \
            ++fails;                                                                                                   \
        }                                                                                                              \
    } while (0)

static uint32_t f2u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float bf(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }

// ---------------------------------------------------------------------------------------------
// VRAM, surfaces, buffers

static std::vector<uint8_t> vram(96u << 20);
static uint64_t vtop;
static bool keep_ppm = getenv("SWPIPE_PPM") != nullptr;

static void vreset() { vtop = 4096; }
static uint64_t vmalloc(uint64_t n) {
    const uint64_t o = (vtop + 255) & ~255ull;
    vtop = o + n;
    if (vtop > vram.size()) { printf("vram exhausted\n"); exit(1); }
    memset(vram.data() + o, 0, n);
    return o;
}
static pipe::Mem buf(const void* p, size_t n) {
    pipe::Mem m{vmalloc(n), n};
    memcpy(vram.data() + m.vram, p, n);
    return m;
}
static pipe::Surface surf(PipeFmt f, uint32_t w, uint32_t h) {
    pipe::Surface s;
    s.fmt = f, s.width = w, s.height = h, s.pitch = w * pipe::fmt_info(f).bytes;
    s.mem = {vmalloc(uint64_t(s.pitch) * h), uint64_t(s.pitch) * h};
    return s;
}
static uint8_t* px(const pipe::Surface& s, uint32_t x, uint32_t y) {
    return vram.data() + s.mem.vram + uint64_t(y) * s.pitch + uint64_t(x) * pipe::fmt_info(s.fmt).bytes;
}
static float half_to_float(uint16_t h) {
    const int e = (h >> 10) & 31, m = h & 1023;
    float v = e == 0 ? std::ldexp(float(m), -24) : e == 31 ? (m ? NAN : INFINITY) : std::ldexp(float(m | 1024), e - 25);
    return h & 0x8000 ? -v : v;
}
// Independent decoder of render target formats
static void rd(const pipe::Surface& s, uint32_t x, uint32_t y, float o[4]) {
    const uint8_t* p = px(s, x, y);
    uint32_t v32;
    uint16_t v16;
    memcpy(&v32, p, 4 <= pipe::fmt_info(s.fmt).bytes ? 4 : pipe::fmt_info(s.fmt).bytes);
    memcpy(&v16, p, 2 <= pipe::fmt_info(s.fmt).bytes ? 2 : 1);
    o[0] = o[1] = o[2] = 0, o[3] = 1;
    switch (s.fmt) {
    case PipeFmt::kB8G8R8A8Unorm: o[0] = p[2] / 255.f, o[1] = p[1] / 255.f, o[2] = p[0] / 255.f, o[3] = p[3] / 255.f; break;
    case PipeFmt::kR8G8B8A8Unorm: for (int i = 0; i < 4; ++i) o[i] = p[i] / 255.f; break;
    case PipeFmt::kB5G6R5Unorm: o[0] = (v16 >> 11) / 31.f, o[1] = ((v16 >> 5) & 63) / 63.f, o[2] = (v16 & 31) / 31.f; break;
    case PipeFmt::kB4G4R4A4Unorm: o[0] = ((v16 >> 8) & 15) / 15.f, o[1] = ((v16 >> 4) & 15) / 15.f, o[2] = (v16 & 15) / 15.f, o[3] = (v16 >> 12) / 15.f; break;
    case PipeFmt::kB5G5R5A1Unorm: o[0] = ((v16 >> 10) & 31) / 31.f, o[1] = ((v16 >> 5) & 31) / 31.f, o[2] = (v16 & 31) / 31.f, o[3] = float(v16 >> 15); break;
    case PipeFmt::kR8Unorm: o[0] = p[0] / 255.f; break;
    case PipeFmt::kR8G8Unorm: o[0] = p[0] / 255.f, o[1] = p[1] / 255.f; break;
    case PipeFmt::kR16G16B16A16Float: for (int i = 0; i < 4; ++i) { uint16_t h; memcpy(&h, p + 2 * i, 2); o[i] = half_to_float(h); } break;
    case PipeFmt::kR32G32B32A32Float: memcpy(o, p, 16); break;
    case PipeFmt::kR32Float: memcpy(o, p, 4); break;
    case PipeFmt::kR16Float: o[0] = half_to_float(v16); break;
    case PipeFmt::kR10G10B10A2Unorm: o[0] = (v32 & 1023) / 1023.f, o[1] = ((v32 >> 10) & 1023) / 1023.f, o[2] = ((v32 >> 20) & 1023) / 1023.f, o[3] = (v32 >> 30) / 3.f; break;
    default: break;
    }
}
static float rdz(const pipe::Surface& s, uint32_t x, uint32_t y) {
    const uint8_t* p = px(s, x, y);
    uint32_t v = 0;
    memcpy(&v, p, s.fmt == PipeFmt::kZ16Unorm ? 2 : 4);
    if (s.fmt == PipeFmt::kZ16Unorm) return (v & 0xffff) / 65535.f;
    if (s.fmt == PipeFmt::kZ24UnormS8Uint) return float((v & 0xffffff) / 16777215.0);
    return bf(v);
}
static uint32_t rds(const pipe::Surface& s, uint32_t x, uint32_t y) { return px(s, x, y)[s.fmt == PipeFmt::kZ32FloatS8X24Uint ? 4 : 3]; }

static void ppm(const char* name, const pipe::Surface& s) {
    if (!keep_ppm) return;
    std::string path = std::string("objs/host/swpipe-test/out/") + name + ".ppm";
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return;
    fprintf(f, "P6 %u %u 255\n", s.width, s.height);
    for (uint32_t y = 0; y < s.height; ++y)
        for (uint32_t x = 0; x < s.width; ++x) {
            float c[4];
            rd(s, x, y, c);
            for (int i = 0; i < 3; ++i) fputc(int(std::fmin(std::fmax(c[i], 0.f), 1.f) * 255 + 0.5f), f);
        }
    fclose(f);
}

// ---------------------------------------------------------------------------------------------
// Shader builders

struct Sh {
    std::unique_ptr<Module> m = std::make_unique<Module>();
    pipe::Shader* h = nullptr;
    ~Sh() { sw::sw_shader_destroy(h); }
};
static std::vector<std::unique_ptr<Sh>> shaders;
static pipe::Shader* finish(std::unique_ptr<Sh> s) {
    const char* err = nullptr;
    if (!validate(*s->m, &err)) { printf("invalid module: %s\n", err); exit(1); }
    s->h = sw::sw_shader_create(*s->m);
    if (!s->h) { printf("shader create failed\n"); exit(1); }
    pipe::Shader* h = s->h;
    shaders.push_back(std::move(s));
    return h;
}

// VS: in0 = position, in1..n = varyings -> out Generic 0..n-1 (optionally extra hooks)
static pipe::Shader* vs_pass(uint32_t nvary, const std::function<void(Module&, uint32_t pos_in)>& extra = {}) {
    auto s = std::make_unique<Sh>();
    Module& m = *s->m;
    m.stage = Stage::kVertex;
    const uint32_t pin = m.input(Sem::kGeneric, 0), pout = m.output(Sem::kPosition);
    m.emit(Op::kMov, odst(pout), isrc(pin));
    for (uint32_t i = 0; i < nvary; ++i) m.emit(Op::kMov, odst(m.output(Sem::kGeneric, uint8_t(i))), isrc(m.input(Sem::kGeneric, uint8_t(i + 1))));
    if (extra) extra(m, pin);
    return finish(std::move(s));
}
// FS: color0 = varying idx with the given interpolation
static pipe::Shader* fs_vary(uint32_t idx = 0, Interp in = Interp::kSmooth) {
    auto s = std::make_unique<Sh>();
    Module& m = *s->m;
    m.stage = Stage::kFragment;
    m.emit(Op::kMov, odst(m.output(Sem::kColor, 0)), isrc(m.input(Sem::kGeneric, uint8_t(idx), in)));
    return finish(std::move(s));
}
static pipe::Shader* fs_const(float r, float g, float b, float a) {
    auto s = std::make_unique<Sh>();
    Module& m = *s->m;
    m.stage = Stage::kFragment;
    m.emit(Op::kMov, odst(m.output(Sem::kColor, 0)), msrc(m.imm_f(r, g, b, a)));
    return finish(std::move(s));
}
static pipe::Shader* fs_custom(const std::function<void(Module&)>& body) {
    auto s = std::make_unique<Sh>();
    s->m->stage = Stage::kFragment;
    body(*s->m);
    return finish(std::move(s));
}
static pipe::Shader* vs_custom(const std::function<void(Module&)>& body) {
    auto s = std::make_unique<Sh>();
    s->m->stage = Stage::kVertex;
    body(*s->m);
    return finish(std::move(s));
}

// ---------------------------------------------------------------------------------------------
// Scene: state with interleaved vec4 float attributes (location i at offset 16 i)

struct Scene {
    pipe::State st;
    uint32_t w, h;
    Scene(uint32_t w_, uint32_t h_, PipeFmt cf = PipeFmt::kR32G32B32A32Float, PipeFmt zf = PipeFmt::kNone) : w(w_), h(h_) {
        vreset();
        if (cf != PipeFmt::kNone) st.color[0] = surf(cf, w, h), st.ncolor = 1;
        if (zf != PipeFmt::kNone) st.zs = surf(zf, w, h);
        st.vp = {0, 0, float(w), float(h), 0, 1};
        st.rs.flags = abi::kPipeRsFrontCcw;
    }
    void verts(const std::vector<float>& v, uint32_t nattr) {
        st.vb[0].mem = buf(v.data(), v.size() * 4);
        st.vb[0].stride = 16 * nattr;
        st.nattrib = nattr;
        for (uint32_t i = 0; i < nattr; ++i) st.attrib[i] = {uint8_t(i), 0, PipeFmt::kR32G32B32A32Float, 16 * i};
    }
    void shaders(pipe::Shader* vs, pipe::Shader* fs) { st.vs = vs, st.fs = fs; }
    bool draw(abi::PipePrim prim, uint32_t count, uint32_t first = 0) {
        pipe::Draw d;
        d.prim = prim, d.count = count, d.first = first;
        return sw::sw_pipe_draw(vram.data(), vram.size(), st, d);
    }
    bool clear(float r, float g, float b, float a, float z = 1.0f, uint8_t s = 0, uint32_t mask = 7) {
        pipe::Clear c;
        c.mask = mask, c.color[0] = r, c.color[1] = g, c.color[2] = b, c.color[3] = a, c.depth = z, c.stencil = s;
        return sw::sw_pipe_clear(vram.data(), vram.size(), st, c);
    }
    void c(uint32_t x, uint32_t y, float o[4], uint32_t rt = 0) const { rd(st.color[rt], x, y, o); }
};

// Pixel-center NDC for a w x h viewport at the origin (positive height: +y down in the framebuffer)
static float ndcx(float x, float w) { return (x + 0.5f) / w * 2 - 1; }
static float ndcy(float y, float h) { return (y + 0.5f) / h * 2 - 1; }

// ---------------------------------------------------------------------------------------------
// Tests

// A specialized fragment shader may consume a non-contiguous subset of
// the original interpolators. Keep the shared vertex path in that order.
static void test_specialized_inputs() {
    Scene sc(16, 16);
    auto fs = std::make_unique<Sh>();
    auto& m = *fs->m;
    m.stage = Stage::kFragment;
    for (unsigned i = 0; i < 5; ++i) m.input(Sem::kGeneric, i);
    m.emit(Op::kAdd, odst(m.output(Sem::kColor)), isrc(4), isrc(1));
    sc.shaders(vs_pass(5), finish(std::move(fs)));
    std::vector<float> verts;
    for (unsigned i = 0; i < 3; ++i) {
        verts.insert(verts.end(), {i == 1 ? 1.f : -.5f, i == 2 ? 1.f : -.5f, 0.f, 1.f});
        for (unsigned j = 0; j < 5; ++j) verts.insert(verts.end(), {float(j), 0.f, 0.f, 1.f});
    }
    sc.verts(verts, 6);
    auto& st = sc.st;
    st.vb[0].mem.vram += uintptr_t(vram.data());
    st.color[0].mem.vram += uintptr_t(vram.data());
    pipe::Draw d{};
    d.count = 3;
    sw::RasterBatch b;
    b.prims = true;
    b.limit = 32;
    b.selected = 2;
    b.selection[0] = 4;
    b.selection[1] = 1;
    CHECK(sw::prepare_triangles(st, d, b));
    CHECK(b.vertices.size() == 3 && b.ninputs == 2 && b.extra.size() == 12);
    if (b.vertices.size() == 3 && b.extra.size() == 12) {
        for (unsigned i = 0; i < 3; ++i) CHECK(b.vertices[i].value[0] == 4 && b.extra[i * 4] == 1);
    }
    // Compare the direct triangle list with the restart-aware assembler
    // across a batch boundary, including an incomplete triangle at the end.
    {
        uint16_t ids[1030];
        for (unsigned i = 0; i < 1030; ++i) ids[i] = abi::cpu_to_le16(i % 3);
        auto mesh = st;
        mesh.ib = {{uintptr_t(ids), sizeof(ids)}, 2, false, 65535};
        auto list = d;
        list.indexed = true;
        list.count = 1030;
        b.limit = 1030;
        sw::RasterBatch ref;
        ref.prims = true;
        ref.selected = b.selected;
        ref.selection[0] = b.selection[0];
        ref.selection[1] = b.selection[1];
        ref.limit = b.limit;
        CHECK(sw::prepare_triangles(mesh, list, b));
        mesh.ib.restart = true;
        CHECK(sw::prepare_triangles(mesh, list, ref));
        CHECK(b.vertices.size() == 1029 && b.extra.size() == 1029 * 4);
        CHECK(ref.vertices.size() == b.vertices.size() && ref.extra.size() == b.extra.size());
        if (ref.vertices.size() == b.vertices.size() && ref.extra.size() == b.extra.size()) {
            CHECK(!__builtin_memcmp(ref.vertices.data(), b.vertices.data(), b.vertices.size() * sizeof(sw::RasterVertex)));
            CHECK(!__builtin_memcmp(ref.extra.data(), b.extra.data(), b.extra.size() * sizeof(float)));
        }
    }
    b.selection[0] = 5;
    CHECK(!sw::prepare_triangles(st, d, b));
    b.selected = 0;
    CHECK(!sw::prepare_triangles(st, d, b));
}

static void test_draw_constants() {
    Scene sc(16, 16);
    auto& st = sc.st;
    Module vs, fs;
    vs.stage = Stage::kVertex;
    vs.emit(Op::kMov, odst(vs.output(Sem::kGeneric, 3)), isrc(vs.input(Sem::kGeneric, 1)));
    fs.stage = Stage::kFragment;
    fs.input(Sem::kGeneric, 3, Interp::kFlat);
    st.fs_ir = &fs;
    st.vs_ir = &vs;
    uint32_t data[] = {abi::cpu_to_le32(17), 0, 0, 0};
    uint8_t indices[] = {0, 1, 255, 2};
    st.vb[0].mem = {uintptr_t(data), sizeof(data)};
    st.vb[0].stride = 4;
    st.attrib[0] = {1, 0, PipeFmt::kR32Uint, 0};
    st.nattrib = 1;
    st.ib.mem = {uintptr_t(indices), sizeof(indices)};
    st.ib.index_bytes = 1;
    st.ib.restart = true;
    st.ib.restart_index = 255;
    pipe::Draw d{};
    d.indexed = true;
    d.base_vertex = 1;
    d.count = 4;
    pipe::DrawConstant read{st, d};
    uint32_t bits = 123;
    CHECK(read(isrc(0), 0, bits) && bits == 0);
    d.base_vertex = 0;
    CHECK(!read(isrc(0), 0, bits));
    d.base_vertex = 1;
    st.ib.restart = false;
    CHECK(!read(isrc(0), 0, bits));
    d.indexed = false;
    d.first = 1;
    d.count = 3;
    CHECK(read(isrc(0), 0, bits) && bits == 0);
    data[3] = 1;
    CHECK(!read(isrc(0), 0, bits));
    unsigned split = 0;
    d.first = 0;
    d.count = 4;
    data[0] = 0;
    pipe::DrawConstant runs{st, d, &split};
    CHECK(!runs(isrc(0), 0, bits) && split == 3);
    split = 0;
    d.prim = abi::PipePrim::kTriangleStrip;
    CHECK(!runs(isrc(0), 0, bits) && !split);
    d.prim = abi::PipePrim::kTriangles;
    data[2] = 1;
    CHECK(!runs(isrc(0), 0, bits) && !split);
    data[2] = 0;
    fs.input(Sem::kPrimitiveId);
    CHECK(!runs(isrc(0), 0, bits) && !split);
    data[0] = abi::cpu_to_le32(17);
    auto& cb = st.cb[pipe::kStageFs][1];
    cb.cpu = reinterpret_cast<const uint8_t*>(data);
    cb.bytes = sizeof(data);
    CHECK(read(csrc(1, 0), 0, bits) && bits == 17);
    CHECK(!read(csrc(1, 1), 0, bits));

    auto& binding = st.tex[pipe::kStageFs][3];
    binding.tex.fmt = PipeFmt::kR8G8B8A8Unorm;
    auto folded = [&](bool reuse = false) {
        Module m;
        m.stage = Stage::kFragment;
        m.temps = 2;
        m.emit(Op::kTex, rdst(0), isrc(0)).unit = 3;
        m.emit(Op::kMul, rdst(1), rsrc(0), csrc(1, 0));
        if (reuse) m.emit(Op::kAdd, rdst(1), rsrc(0), rsrc(1));
        pipe::prune_zero_samples(m, read);
        return m.code.size() == 1 && m.code[0].op == Op::kMov &&
               m.code[0].src[0].file == File::kConst;
    };
    CHECK(!folded());
    data[0] = data[3] = 0;
    CHECK(folded());
    CHECK(!folded(true));
    data[2] = abi::cpu_to_le32(0x80000000u);
    CHECK(!folded());
    data[2] = 0;
    binding.samp.wrap[1] = abi::PipeWrap::kClampToBorder;
    CHECK(!folded());
    binding.samp.wrap[1] = abi::PipeWrap::kRepeat;
    binding.tex.fmt = PipeFmt::kR32Float;
    CHECK(!folded());

    auto sum_size = [&](bool reuse) {
        Module m;
        m.stage = Stage::kFragment;
        m.temps = 2;
        m.emit(Op::kTex, rdst(0), isrc(0)).unit = 3;
        m.emit(Op::kMov, rdst(1), csrc(1, 0));
        m.emit(Op::kAdd, rdst(0), rsrc(0), rsrc(1));
        if (reuse) m.emit(Op::kMov, odst(0), rsrc(1));
        pipe::prune_zero_samples(m, read);
        return m.code.size();
    };
    CHECK(sum_size(false) == 3);
    binding.tex.fmt = PipeFmt::kR8G8B8A8Unorm;
    CHECK(sum_size(false) == 1);
    CHECK(sum_size(true) == 3);
    data[1] = abi::cpu_to_le32(0x80000000u);
    CHECK(sum_size(false) == 3);

    auto power = [&](unsigned exponent, uint8_t swizzle, bool clamp) {
        Module m;
        m.stage = Stage::kFragment;
        data[2] = abi::cpu_to_le32(exponent);
        auto dst = odst(0, 7);
        dst.sat = clamp;
        m.emit(Op::kPow, dst, vosrc(0, 0, swizzle), csrc(1, 0, swz_rep(2)));
        pipe::prune_zero_samples(m, read);
        return m.code.empty() ? Op::kNop : m.code[0].op;
    };
    CHECK(power(0x3f800000u, swz(0, 1, 2, 2), false) == Op::kNop);
    CHECK(power(0x3f800001u, kSwzId, false) == Op::kPow);
    CHECK(power(0x3f800000u, swz_rep(1), false) == Op::kMov);
    CHECK(power(0x3f800000u, kSwzId, true) == Op::kMov);
}

static size_t g_view_bytes;
static void test_tri_interp() {
    Scene sc(64, 64);
    sc.shaders(vs_pass(1), fs_vary(0));
    sc.verts({-1, -1, 0, 1, 1, 0, 0, 1, /**/ 1, -1, 0, 1, 0, 1, 0, 1, /**/ -1, 1, 0, 1, 0, 0, 1, 1}, 2);
    CHECK(sc.draw(abi::PipePrim::kTriangles, 3));
    int bad = 0, covered = 0, expect = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) {
            const float u = (ndcx(x, 64) + 1) / 2, v = (ndcy(y, 64) + 1) / 2;
            float o[4];
            sc.c(x, y, o);
            const bool in = o[3] == 1.0f;
            covered += in, expect += u + v < 1.0f;
            if (u + v < 0.999f && (!in || std::fabs(o[0] - (1 - u - v)) > 1e-5f || std::fabs(o[1] - u) > 1e-5f || std::fabs(o[2] - v) > 1e-5f)) ++bad;
            if (u + v > 1.001f && in) ++bad;
        }
    CHECKM(bad == 0 && std::abs(covered - expect) <= 64, "bad %d covered %d expect %d", bad, covered, expect);
    ppm("tri_interp", sc.st.color[0]);
}

// Jittered grid mesh drawn with additive blending: interior pixels must be hit exactly once.
static void test_fill_rule() {
    for (int variant = 0; variant < 3; ++variant) {
        Scene sc(96, 96, PipeFmt::kR32Float);
        sc.shaders(vs_pass(0), fs_const(1, 0, 0, 1));
        sc.st.blend[0].enable = true, sc.st.blend[0].dst_rgb = abi::PipeBlendFactor::kOne, sc.st.blend[0].dst_a = abi::PipeBlendFactor::kOne;
        std::mt19937 rng(7 + variant);
        const int n = 12;
        std::vector<float> grid((n + 1) * (n + 1) * 2);
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i) {
                float jx = (i > 0 && i < n) ? std::uniform_real_distribution<float>(-0.25f, 0.25f)(rng) : 0;
                float jy = (j > 0 && j < n) ? std::uniform_real_distribution<float>(-0.25f, 0.25f)(rng) : 0;
                float px_ = 8 + i * 80.0f / n + jx * 80.0f / n, py_ = 8 + j * 80.0f / n + jy * 80.0f / n;
                if (variant == 1) px_ = std::round(px_), py_ = std::round(py_);         // integer vertices: edges through centers
                if (variant == 2) px_ = std::round(px_) + 0.5f, py_ = std::round(py_) + 0.5f; // vertices on pixel centers
                grid[(j * (n + 1) + i) * 2] = px_ / 48 - 1, grid[(j * (n + 1) + i) * 2 + 1] = py_ / 48 - 1;
            }
        std::vector<float> v;
        auto vert = [&](int i, int j) { v.insert(v.end(), {grid[(j * (n + 1) + i) * 2], grid[(j * (n + 1) + i) * 2 + 1], 0, 1}); };
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                if ((i + j) & 1) vert(i, j), vert(i + 1, j), vert(i + 1, j + 1), vert(i, j), vert(i + 1, j + 1), vert(i, j + 1);
                else vert(i, j), vert(i + 1, j), vert(i, j + 1), vert(i + 1, j), vert(i + 1, j + 1), vert(i, j + 1);
            }
        int flipped = 0; // the mesh itself must be a valid tessellation
        for (size_t t = 0; t < v.size(); t += 12) {
            const float a = (v[t + 4] - v[t]) * (v[t + 9] - v[t + 1]) - (v[t + 8] - v[t]) * (v[t + 5] - v[t + 1]);
            flipped += a <= 0;
        }
        CHECK(flipped == 0);
        sc.verts(v, 1);
        CHECK(sc.draw(abi::PipePrim::kTriangles, uint32_t(v.size() / 4)));
        int twice = 0, holes = 0, total = 0;
        for (uint32_t y = 0; y < 96; ++y)
            for (uint32_t x = 0; x < 96; ++x) {
                float o[4];
                sc.c(x, y, o);
                if (o[0] > 1.0f && !twice++) printf("  double hit at %u,%u\n", x, y);
                total += o[0] > 0;
                if (x >= 8 && x < 88 && y >= 8 && y < 88 && o[0] != 1.0f && !holes++) printf("  hole at %u,%u\n", x, y);
            }
        CHECKM(twice == 0 && holes == 0 && total == 80 * 80, "variant %d: twice %d holes %d total %d", variant, twice, holes, total);
    }
}

static void test_perspective() {
    // Window positions chosen in pixels; clip = (ndc * w, z, w) with distinct w per vertex.
    const float wx[3] = {4.0f, 60.0f, 20.0f}, wy[3] = {6.0f, 18.0f, 58.0f}, ww[3] = {1.0f, 3.0f, 0.5f}, at[3] = {0.0f, 10.0f, 100.0f};
    for (int mode = 0; mode < 3; ++mode) {
        Scene sc(64, 64);
        const Interp in = mode == 0 ? Interp::kSmooth : mode == 1 ? Interp::kNoPerspective : Interp::kFlat;
        sc.shaders(vs_pass(1), fs_vary(0, in));
        if (mode == 2) sc.st.rs.flags |= abi::kPipeRsFlatFirst;
        std::vector<float> v;
        for (int i = 0; i < 3; ++i) {
            const float nx = wx[i] / 32 - 1, ny = wy[i] / 32 - 1;
            v.insert(v.end(), {nx * ww[i], ny * ww[i], 0.5f * ww[i], ww[i], at[i], 0, 0, 1});
        }
        sc.verts(v, 2);
        CHECK(sc.draw(abi::PipePrim::kTriangles, 3));
        int bad = 0, n = 0;
        for (uint32_t y = 0; y < 64; ++y)
            for (uint32_t x = 0; x < 64; ++x) {
                const double X = x + 0.5, Y = y + 0.5;
                const double A = (wx[1] - wx[0]) * (wy[2] - wy[0]) - (wx[2] - wx[0]) * (wy[1] - wy[0]);
                const double l1 = ((X - wx[0]) * (wy[2] - wy[0]) - (wx[2] - wx[0]) * (Y - wy[0])) / A;
                const double l2 = ((wx[1] - wx[0]) * (Y - wy[0]) - (X - wx[0]) * (wy[1] - wy[0])) / A, l0 = 1 - l1 - l2;
                if (l0 < 0.01 || l1 < 0.01 || l2 < 0.01) continue;
                double e;
                if (mode == 0) e = (l0 * at[0] / ww[0] + l1 * at[1] / ww[1] + l2 * at[2] / ww[2]) / (l0 / ww[0] + l1 / ww[1] + l2 / ww[2]);
                else if (mode == 1) e = l0 * at[0] + l1 * at[1] + l2 * at[2];
                else e = at[0];
                float o[4];
                sc.c(x, y, o);
                ++n;
                if (std::fabs(o[0] - e) > 2e-4 * (1 + std::fabs(e))) ++bad;
            }
        CHECKM(bad == 0 && n > 300, "mode %d bad %d of %d", mode, bad, n);
    }
}

// Visually counter-clockwise triangle in the y-down framebuffer; FS outputs FrontFace.
// Flat integer varyings keep their bits (NaN patterns, negative zero) through near clipping
static void test_flat_int_bits() {
    Scene sc(16, 16);
    sc.shaders(vs_pass(0, [](Module& m, uint32_t) {
        m.emit(Op::kMov, odst(m.output(Sem::kGeneric, 0)), msrc(m.imm_u(0x7f800001u, 0xffbfffffu, 0x80000000u, 0x7fc00123u)));
    }), fs_vary(0, Interp::kFlat));
    sc.verts({-1, -1, -2, 1, 3, -1, 0, 1, -1, 3, 0.5f, 1}, 1);
    CHECK(sc.draw(abi::PipePrim::kTriangles, 3));
    uint32_t got[4];
    memcpy(got, px(sc.st.color[0], 8, 8), 16);
    CHECKM(got[0] == 0x7f800001u && got[1] == 0xffbfffffu && got[2] == 0x80000000u && got[3] == 0x7fc00123u, "%08x %08x %08x %08x",
           got[0], got[1], got[2], got[3]);
}

static void test_cull_winding() {
    auto fs = fs_custom([](Module& m) {
        const uint32_t ff = m.input(Sem::kFrontFace), o = m.output(Sem::kColor, 0);
        m.emit(Op::kSel, odst(o), isrc(ff, swz_rep(0)), msrc(m.imm_f(1, 1, 1, 1)), msrc(m.imm_f(0, 0, 0, 1)));
    });
    // Window (8,8) -> (8,56) -> (56,8): down then up-right: counter-clockwise on screen
    const std::vector<float> ccw = {8 / 32.f - 1, 8 / 32.f - 1, 0, 1, 8 / 32.f - 1, 56 / 32.f - 1, 0, 1, 56 / 32.f - 1, 8 / 32.f - 1, 0, 1};
    struct Case { uint32_t flags; abi::PipeCull cull; bool flip; int expect; }; // -1 culled, 1 front, 0 back
    const Case cases[] = {
        {abi::kPipeRsFrontCcw, abi::PipeCull::kNone, false, 1}, {0, abi::PipeCull::kNone, false, 0},
        {abi::kPipeRsFrontCcw, abi::PipeCull::kBack, false, 1}, {abi::kPipeRsFrontCcw, abi::PipeCull::kFront, false, -1},
        {0, abi::PipeCull::kBack, false, -1}, {abi::kPipeRsFrontCcw, abi::PipeCull::kNone, true, 0},
        {0, abi::PipeCull::kFront, true, -1}, {abi::kPipeRsFrontCcw, abi::PipeCull::kFrontAndBack, false, -1},
    };
    for (const Case& k : cases) {
        Scene sc(64, 64);
        sc.shaders(vs_pass(0), fs);
        sc.verts(ccw, 1);
        sc.st.rs.flags = k.flags, sc.st.rs.cull = k.cull;
        if (k.flip) sc.st.vp = {0, 64, 64, -64, 0, 1};
        sc.draw(abi::PipePrim::kTriangles, 3);
        float o[4];
        sc.c(k.flip ? 20 : 20, k.flip ? 43 : 20, o);
        const int got = o[3] == 0 ? -1 : o[0] == 1 ? 1 : 0;
        CHECKM(got == k.expect, "flags %u cull %u flip %d: got %d expect %d", k.flags, unsigned(k.cull), k.flip, got, k.expect);
    }
    // Area definition check against drm.h: a = -1/2 sum(x_i y_i+1 - x_i+1 y_i) > 0 is front with FrontCcw
    const float X[3] = {8, 8, 56}, Y[3] = {8, 56, 8};
    float a = 0;
    for (int i = 0; i < 3; ++i) a += X[i] * Y[(i + 1) % 3] - X[(i + 1) % 3] * Y[i];
    CHECK(-0.5f * a > 0);
}

// Ground plane crossing the near plane, compared with a per-pixel ray cast (coverage and eye-space x/z).
static void test_clip_near() {
    for (int hz = 0; hz < 2; ++hz) {
        Scene sc(128, 128);
        sc.shaders(vs_pass(1), fs_vary(0));
        if (hz) sc.st.rs.flags |= abi::kPipeRsClipHalfZ;
        const float n = 0.5f, fa = 100.0f, f = 1.0f / std::tan(0.6f);
        auto proj = [&](float x, float y, float z, std::vector<float>& v) {
            const float cz = hz ? (fa / (n - fa)) * z + (fa * n / (n - fa)) : ((fa + n) / (n - fa)) * z + (2 * fa * n / (n - fa));
            v.insert(v.end(), {f * x, f * y, cz, -z, x, z, 0, 1});
        };
        std::vector<float> v;
        const float q[4][2] = {{-4, 3}, {4, 3}, {4, -20}, {-4, -20}};
        const int idx[6] = {0, 1, 2, 0, 2, 3};
        for (int i : idx) proj(q[i][0], -1, q[i][1], v);
        sc.verts(v, 2);
        CHECK(sc.draw(abi::PipePrim::kTriangles, 6));
        int mism = 0, bad = 0, cov = 0;
        for (uint32_t y = 0; y < 128; ++y)
            for (uint32_t x = 0; x < 128; ++x) {
                const double xn = ndcx(x, 128), yn = ndcy(y, 128);
                bool hit = false;
                double ex = 0, ez = 0;
                if (yn < 0) {
                    const double t = -1.0 / (yn / f);
                    ex = t * xn / f, ez = -t;
                    hit = ez <= -n && ez >= -fa && ex >= -4 && ex <= 4 && ez >= -20 && ez <= 3;
                }
                float o[4];
                sc.c(x, y, o);
                const bool got = o[3] == 1;
                cov += got;
                if (got != hit) {
                    const double t = -1.0 / (yn / f), bx = t * xn / f, bz = -t;
                    const bool edge = std::fabs(std::fabs(bx) - 4) < 0.15 * t || std::fabs(bz + 20) < 0.5 || std::fabs(bz + n) < 0.02 || std::fabs(yn) < 0.02;
                    if (!edge) ++mism;
                } else if (got && (std::fabs(o[0] - ex) > 2e-3 * (1 + std::fabs(ex)) || std::fabs(o[1] - ez) > 2e-3 * (1 + std::fabs(ez)))) {
                    ++bad;
                }
            }
        CHECKM(mism == 0 && bad == 0 && cov > 2000, "halfz %d: mismatched coverage %d, bad varyings %d, covered %d", hz, mism, bad, cov);
        ppm(hz ? "clip_near_halfz" : "clip_near", sc.st.color[0]);
    }
}

static void test_user_clip() {
    Scene sc(64, 64);
    // ClipDist0.x = pos.x (keep x >= 0), .y = -1 (disabled by mask), ClipDist1.x = 0.5 - pos.y
    auto vs = vs_pass(0, [](Module& m, uint32_t pin) {
        const uint32_t cd0 = m.output(Sem::kClipDist, 0), cd1 = m.output(Sem::kClipDist, 1);
        m.emit(Op::kMov, odst(cd0, 0x1), isrc(pin, swz_rep(0)));
        m.emit(Op::kMov, odst(cd0, 0xe), msrc(m.imm_f(-1, -1, -1, -1)));
        m.emit(Op::kAdd, odst(cd1), neg(isrc(pin, swz_rep(1))), msrc(m.imm_f(0.5f, 0.5f, 0.5f, 0.5f)));
    });
    sc.shaders(vs, fs_const(0, 1, 0, 1));
    sc.st.rs.clip_mask = 0x11;
    sc.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    CHECK(sc.draw(abi::PipePrim::kTriangles, 3));
    int bad = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) {
            float o[4];
            sc.c(x, y, o);
            const bool expect = ndcx(x, 64) >= 0 && ndcy(y, 64) <= 0.5f;
            if ((o[3] == 1) != expect && !bad++) printf("  user clip first mismatch %u,%u got %g\n", x, y, o[3]);
        }
    CHECKM(bad == 0, "user clip mismatches %d", bad);
}

static void test_guard_band() {
    Scene sc(64, 64);
    sc.shaders(vs_pass(1), fs_vary(0));
    // Huge triangle far outside the guard band; attribute = NDC x
    const float B = 1e5f;
    sc.verts({-B, -B, 0, 1, -B, 0, 0, 1, B, -B, 0, 1, B, 0, 0, 1, 0, B, 0, 1, 0, 0, 0, 1}, 2);
    CHECK(sc.draw(abi::PipePrim::kTriangles, 3));
    int bad = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) {
            float o[4];
            sc.c(x, y, o);
            if (o[3] != 1 || std::fabs(o[0] - ndcx(x, 64)) > 1e-3f) ++bad;
        }
    CHECKM(bad == 0, "guard band bad %d", bad);
}

static void test_depth() {
    const PipeFmt zf[4] = {PipeFmt::kZ16Unorm, PipeFmt::kZ24UnormS8Uint, PipeFmt::kZ32Float, PipeFmt::kZ32FloatS8X24Uint};
    for (PipeFmt z : zf) {
        Scene sc(32, 32, PipeFmt::kR32G32B32A32Float, z);
        sc.st.ds.depth_test = sc.st.ds.depth_write = true;
        sc.clear(0, 0, 0, 0, 1.0f);
        auto quad = [&](float zz, float x0, float x1, float r, float g, float b) {
            sc.shaders(vs_pass(1), fs_vary(0));
            sc.verts({x0, -1, zz, 1, r, g, b, 1, x1, -1, zz, 1, r, g, b, 1, x0, 1, zz, 1, r, g, b, 1, x1, 1, zz, 1, r, g, b, 1}, 2);
            sc.draw(abi::PipePrim::kTriangleStrip, 4);
        };
        quad(0.0f, -1, 0.5f, 1, 0, 0);   // window z 0.5 (GL depth range)
        quad(-0.5f, -0.5f, 1, 0, 1, 0);  // z 0.25, overlaps the right part
        quad(0.5f, -1, 1, 0, 0, 1);      // z 0.75 behind everything
        float o[4];
        sc.c(2, 10, o);
        CHECK(o[0] == 1 && o[2] == 0);
        sc.c(20, 10, o);
        CHECK(o[1] == 1);
        sc.c(30, 10, o);
        CHECK(o[1] == 1);
        CHECK(std::fabs(rdz(sc.st.zs, 2, 2) - 0.5f) < 2e-5f && std::fabs(rdz(sc.st.zs, 20, 2) - 0.25f) < 2e-5f);
        // Each compare function against a stored 0.5 with fragments at 0.25 / 0.5 / 0.75
        const abi::PipeCompare fns[8] = {abi::PipeCompare::kNever, abi::PipeCompare::kLess, abi::PipeCompare::kEqual, abi::PipeCompare::kLessEqual,
                                         abi::PipeCompare::kGreater, abi::PipeCompare::kNotEqual, abi::PipeCompare::kGreaterEqual, abi::PipeCompare::kAlways};
        const bool exp[8][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {0, 0, 1}, {1, 0, 1}, {0, 1, 1}, {1, 1, 1}};
        for (int fi = 0; fi < 8; ++fi)
            for (int zi = 0; zi < 3; ++zi) {
                sc.st.ds.depth_func = abi::PipeCompare::kAlways;
                sc.clear(0, 0, 0, 0, 0.5f, 0, abi::kPipeClearColor | abi::kPipeClearDepth);
                sc.st.ds.depth_func = fns[fi];
                sc.st.ds.depth_write = false;
                quad(-0.5f + 0.5f * zi, -1, 1, 1, 1, 1);
                sc.st.ds.depth_write = true;
                sc.c(5, 5, o);
                CHECKM((o[3] == 1) == exp[fi][zi], "fmt %u func %d z %d", unsigned(z), fi, zi);
            }
        CHECK(std::fabs(rdz(sc.st.zs, 5, 5) - 0.5f) < 2e-5f); // depth_write false kept the cleared value
        // Window z 1 and beyond store the largest depth; unorm conversion must not wrap to 0
        for (const float zz : {1.0f, 1.0f + 1.0f / 1024.0f}) {
            sc.st.ds.depth_func = abi::PipeCompare::kAlways;
            sc.clear(0, 0, 0, 0, 0.5f, 0, abi::kPipeClearColor | abi::kPipeClearDepth);
            sc.st.rs.flags |= abi::kPipeRsDepthClamp * (zz > 1.0f);
            quad(2.0f * zz - 1.0f, -1, 1, 1, 1, 1);
            sc.st.rs.flags &= ~abi::kPipeRsDepthClamp;
            CHECKM(rdz(sc.st.zs, 5, 5) == 1.0f, "fmt %u window z %g stored %g", unsigned(z), double(zz), double(rdz(sc.st.zs, 5, 5)));
        }
    }
}

// Depth words of a driver's encoding (pipe::DepthCodec), tested and written in place
static uint32_t ub(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static uint32_t ld32(const uint8_t* p) { uint32_t u; memcpy(&u, p, 4); return u; }
static uint32_t codec_unorm24(float z) { return sw::unorm24(z); }
static float codec_unorm24_z(uint32_t b) { return float(b / 16777215.0); }
static uint32_t codec_e7m17(float z) { // unsigned float of SiS 315 Z24S8 buffers, mantissa truncated
    if (!(z > 0.0f)) return 0;
    if (z >= 1.0f) return 64u << 17;
    const uint32_t b = ub(z);
    const int32_t e = int32_t(b >> 23 & 0xff) - 127 + 64;
    return e <= 0 ? 0 : uint32_t(e) << 17 | (b & 0x7fffff) >> 6;
}
static float codec_e7m17_z(uint32_t w) { return w >> 17 ? bf((((w >> 17) - 64 + 127) << 23) | (w & 0x1ffff) << 6) : 0.0f; }
static uint32_t codec_d28(float z) { // D28S4 of the Kyro: a zero marker above every depth, so words are not ordered
    const uint32_t b = ub(z);
    if (!(b & 0x7fffffff)) return 0x80800000u;
    return (((b >> 23) - 101) & 511) << 23 | (b >> 1 & 0x3ffff0);
}
static float codec_d28_z(uint32_t w) {
    int32_t e = int32_t(w >> 23);
    if (e == 257 || e == 511) return 0.0f;
    if (e & 256) e -= 512;
    e += 101;
    return e <= 0 ? 0.0f : bf(uint32_t(e < 255 ? e : 254) << 23 | (w & 0x3ffff0) << 1);
}

static void test_depth_codec() {
    static const pipe::DepthCodec unorm24{codec_unorm24, codec_unorm24_z, 0xffffffu, 24, 8, true};
    static const pipe::DepthCodec e7m17{codec_e7m17, codec_e7m17_z, 0xffffffu, 24, 8, true};
    static const pipe::DepthCodec d28{codec_d28, codec_d28_z, 0xfffffff0u, 0, 4, false};
    auto quads = [](Scene& sc, uint32_t seed) { // overlapping quads at random depths, depth funcs and stencil operations
        sc.shaders(vs_pass(1), fs_vary(0));
        for (uint32_t i = 0; i < 24; ++i) {
            seed = seed * 1103515245u + 12345u;
            const float x0 = float(seed >> 8 & 15) / 16 * 2 - 1, y0 = float(seed >> 12 & 15) / 16 * 2 - 1, zz = float(seed >> 16 & 1023) / 1024 * 2 - 1;
            const float r = float(i) / 24, x1 = x0 + 0.75f, y1 = y0 + 0.75f;
            sc.st.ds.depth_func = static_cast<abi::PipeCompare>(1 + (seed >> 26) % 6);
            sc.st.ds.front.zpass = sc.st.ds.back.zpass = static_cast<abi::PipeStencilOp>(seed >> 29);
            sc.verts({x0, y0, zz, 1, r, 1 - r, 0, 1, x1, y0, zz, 1, r, 1 - r, 0, 1, x0, y1, zz, 1, r, 1 - r, 0, 1, x1, y1, zz, 1, r, 1 - r, 0, 1}, 2);
            sc.draw(abi::PipePrim::kTriangleStrip, 4);
        }
    };
    auto setup = [](Scene& sc, const pipe::DepthCodec* c) {
        sc.st.ds.depth_test = sc.st.ds.depth_write = sc.st.ds.stencil = true;
        sc.st.ds.front = sc.st.ds.back = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kIncrSat, 3, 0xff, 0xff};
        sc.clear(0, 0, 0, 0, 1.0f, 0);
        if (c) { // the clear in the codec's words
            for (uint32_t y = 0; y < sc.h; ++y)
                for (uint32_t x = 0; x < sc.w; ++x) {
                    const uint32_t w = c->enc(1.0f);
                    memcpy(px(sc.st.zs, x, y), &w, 4);
                }
            sc.st.zs.codec = c;
        }
    };
    // unorm24 as a codec draws what Z24S8 draws
    for (uint32_t seed = 1; seed < 6; ++seed) {
        Scene a(48, 48, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kZ24UnormS8Uint), b(48, 48, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kZ24UnormS8Uint);
        setup(a, nullptr), setup(b, &unorm24);
        quads(a, seed), quads(b, seed);
        uint32_t bad = 0;
        for (uint32_t y = 0; y < 48; ++y)
            bad += memcmp(px(a.st.color[0], 0, y), px(b.st.color[0], 0, y), 48 * 4) != 0 || memcmp(px(a.st.zs, 0, y), px(b.st.zs, 0, y), 48 * 4) != 0;
        CHECKM(bad == 0, "unorm24 codec seed %u: %u rows differ", seed, bad);
    }
    // floating depth: a second pass with EQUAL meets the first one's words, LESS keeps the nearer quad
    for (const pipe::DepthCodec* c : {&e7m17, &d28}) {
        Scene sc(32, 32, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kZ24UnormS8Uint);
        setup(sc, c);
        sc.st.ds.stencil = false;
        auto quad = [&](float z0, float z1, float g) {
            sc.shaders(vs_pass(1), fs_vary(0));
            sc.verts({-1, -1, z0, 1, 0, g, 0, 1, 1, -1, z0, 1, 0, g, 0, 1, -1, 1, z1, 1, 0, g, 0, 1, 1, 1, z1, 1, 0, g, 0, 1}, 2);
            sc.draw(abi::PipePrim::kTriangleStrip, 4);
        };
        sc.st.ds.depth_func = abi::PipeCompare::kLess;
        quad(-0.99f, 0.3f, 0.5f);
        sc.st.ds.depth_func = abi::PipeCompare::kEqual;
        quad(-0.99f, 0.3f, 1.0f);
        uint32_t miss = 0;
        for (uint32_t y = 0; y < 32; ++y)
            for (uint32_t x = 0; x < 32; ++x) miss += (ld32(px(sc.st.color[0], x, y)) >> 8 & 255) != 255;
        CHECKM(miss == 0, "codec %s: %u pixels failed the equal pass", c == &d28 ? "D28S4" : "E7M17", miss);
        sc.st.ds.depth_func = abi::PipeCompare::kLess;
        quad(0.5f, 0.5f, 0.0f); // behind
        quad(-1.0f, -1.0f, 0.25f); // window z 0: the D28S4 zero marker sorts first through dec()
        const uint32_t g = ld32(px(sc.st.color[0], 16, 16)) >> 8 & 255;
        CHECKM(g == 64, "codec %s: green %u after the nearer and farther quads", c == &d28 ? "D28S4" : "E7M17", g);
    }
    // four stencil bits: increments saturate at 15, the bits above the stencil stay
    Scene sc(16, 16, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kZ24UnormS8Uint);
    setup(sc, &d28);
    sc.st.ds.depth_test = false;
    sc.shaders(vs_pass(1), fs_vary(0));
    sc.verts({-1, -1, 0, 1, 1, 1, 1, 1, 1, -1, 0, 1, 1, 1, 1, 1, -1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1}, 2);
    for (int i = 0; i < 20; ++i) sc.draw(abi::PipePrim::kTriangleStrip, 4);
    const uint32_t w = ld32(px(sc.st.zs, 8, 8));
    CHECKM((w & 15) == 15 && (w & ~15u) == (codec_d28(1.0f) & ~15u), "D28S4 word %08x after 20 increments", w);
    // clears in the codec's words: Z24 above the stencil (R3xx ZB_FORMAT), scissored, depth or stencil alone
    static const pipe::DepthCodec z24s8_hi{[](float z) { return sw::unorm24(z) << 8; }, [](uint32_t b) { return float((b >> 8) / 16777215.0); },
                                           0xffffff00u, 0, 8, true};
    Scene cs(16, 16, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kZ24UnormS8Uint);
    cs.st.zs.codec = &z24s8_hi;
    cs.st.ds.depth_write = true, cs.st.ds.front.writemask = 0xff;
    cs.clear(0, 0, 0, 0, 1.0f, 0x5a, 7);
    cs.st.scissor_en = true, cs.st.scissor = {4, 4, 8, 8};
    cs.clear(0, 0, 0, 0, 0.5f, 0, abi::kPipeClearDepth);
    cs.st.scissor = {6, 6, 2, 2};
    cs.clear(0, 0, 0, 0, 0.0f, 0x13, abi::kPipeClearStencil);
    uint32_t cbad = 0;
    for (uint32_t y = 0; y < 16; ++y)
        for (uint32_t x = 0; x < 16; ++x) {
            const bool in = x >= 4 && x < 12 && y >= 4 && y < 12, sin = x >= 6 && x < 8 && y >= 6 && y < 8;
            const uint32_t want = (in ? sw::unorm24(0.5f) << 8 : 0xffffff00u) | (sin ? 0x13u : 0x5au);
            cbad += ld32(px(cs.st.zs, x, y)) != want;
        }
    CHECKM(cbad == 0, "clears in the R3xx Z24S8 words: %u pixels differ", cbad);
}

static void test_stencil(PipeFmt zfmt) {
    Scene sc(32, 32, PipeFmt::kR32G32B32A32Float, zfmt);
    sc.clear(0, 0, 0, 0, 1.0f, 0);
    auto draw = [&](float x0, float x1, bool ccw) {
        sc.shaders(vs_pass(0), fs_const(1, 1, 1, 1));
        if (ccw) sc.verts({x0, -1, 0, 1, x0, 1, 0, 1, x1, -1, 0, 1, x1, 1, 0, 1}, 1);
        else sc.verts({x0, -1, 0, 1, x1, -1, 0, 1, x0, 1, 0, 1, x1, 1, 0, 1}, 1);
        sc.draw(abi::PipePrim::kTriangleStrip, 4);
    };
    pipe::DepthStencil& ds = sc.st.ds;
    ds.stencil = true;
    ds.front.func = ds.back.func = abi::PipeCompare::kAlways;
    ds.front.zpass = ds.back.zpass = abi::PipeStencilOp::kReplace;
    ds.front.ref = ds.back.ref = 5;
    draw(-1, 0, true);
    CHECK(rds(sc.st.zs, 4, 4) == 5 && rds(sc.st.zs, 20, 4) == 0);
    sc.clear(0, 0, 0, 0, 1.0f, 0, abi::kPipeClearColor);
    ds.front.func = ds.back.func = abi::PipeCompare::kEqual;
    ds.front.zpass = ds.back.zpass = abi::PipeStencilOp::kKeep;
    draw(-1, 1, true);
    float o[4];
    sc.c(4, 4, o);
    CHECK(o[3] == 1);
    sc.c(20, 4, o);
    CHECK(o[3] == 0);
    // Two-sided: front faces increment, back faces decrement with wrap; masks and writemask
    ds.front = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kIncrSat, 0, 0xff, 0xff};
    ds.back = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kDecrWrap, 0, 0xff, 0xff};
    draw(-1, 1, true);  // front: 5 -> 6 (left), 0 -> 1 (right)
    draw(-1, 1, false); // back: 6 -> 5, 1 -> 0
    draw(-1, 1, false); // back: 5 -> 4, 0 -> 255
    CHECK(rds(sc.st.zs, 4, 4) == 4 && rds(sc.st.zs, 20, 4) == 255);
    ds.back = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kInvert, 0, 0xff, 0x0f};
    draw(-1, 1, false); // invert low nibble only: 4 -> 11, 255 -> 240
    CHECK(rds(sc.st.zs, 4, 4) == 11 && rds(sc.st.zs, 20, 4) == 240);
    // Depth fail / stencil fail paths
    ds.depth_test = true, ds.depth_func = abi::PipeCompare::kNever;
    ds.front = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kZero, abi::PipeStencilOp::kKeep, 0, 0xff, 0xff};
    draw(-1, 0, true);
    CHECK(rds(sc.st.zs, 4, 4) == 0 && rds(sc.st.zs, 20, 4) == 240);
    ds.depth_func = abi::PipeCompare::kAlways;
    ds.front = {abi::PipeCompare::kLess, abi::PipeStencilOp::kIncrWrap, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kDecrSat, 0xf0, 0xf0, 0xff};
    draw(-1, 1, true); // left: ref&m 0xf0 < 0 false -> fail: 0 -> 1; right: 0xf0 < 0xf0 false -> 240 -> 241
    CHECK(rds(sc.st.zs, 4, 4) == 1 && rds(sc.st.zs, 20, 4) == 241);
    ds.front = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep, 0, 0xff, 0xff};
    ds.depth_write = true;
    draw(-1, 1, true); // depth written, stencil bits of the shared Z24S8 word kept
    CHECK(std::fabs(rdz(sc.st.zs, 20, 4) - 0.5f) < 1e-6f && rds(sc.st.zs, 4, 4) == 1 && rds(sc.st.zs, 20, 4) == 241);
}

static float ref_factor(abi::PipeBlendFactor f, int c, const float* s, const float* d, const float* k) {
    using F = abi::PipeBlendFactor;
    switch (f) {
    case F::kZero: return 0; case F::kOne: return 1;
    case F::kSrcColor: return s[c]; case F::kOneMinusSrcColor: return 1 - s[c];
    case F::kDstColor: return d[c]; case F::kOneMinusDstColor: return 1 - d[c];
    case F::kSrcAlpha: return s[3]; case F::kOneMinusSrcAlpha: return 1 - s[3];
    case F::kDstAlpha: return d[3]; case F::kOneMinusDstAlpha: return 1 - d[3];
    case F::kConstColor: return k[c]; case F::kOneMinusConstColor: return 1 - k[c];
    case F::kConstAlpha: return k[3]; case F::kOneMinusConstAlpha: return 1 - k[3];
    case F::kSrcAlphaSaturate: return c == 3 ? 1 : std::fmin(s[3], 1 - d[3]);
    }
    return 0;
}

static void test_blend() {
    const float src[4] = {0.8f, 0.3f, 0.6f, 0.7f}, dst[4] = {0.2f, 0.9f, 0.5f, 0.4f}, k[4] = {0.25f, 0.5f, 0.75f, 0.1f};
    auto fs = fs_const(src[0], src[1], src[2], src[3]);
    auto vs = vs_pass(0);
    int bad32 = 0, bad8 = 0, n = 0;
    for (PipeFmt cf : {PipeFmt::kR32G32B32A32Float, PipeFmt::kR8G8B8A8Unorm}) {
        Scene sc(4, 4, cf);
        sc.shaders(vs, fs);
        sc.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
        memcpy(sc.st.blend_color, k, 16);
        for (int sf = 0; sf < 15; ++sf)
            for (int df = 0; df < 15; ++df)
                for (int eq = 0; eq < 5; ++eq) {
                    pipe::Blend& b = sc.st.blend[0];
                    b.enable = true;
                    b.src_rgb = abi::PipeBlendFactor(sf), b.dst_rgb = abi::PipeBlendFactor(df), b.eq_rgb = abi::PipeBlendEq(eq);
                    b.src_a = abi::PipeBlendFactor((sf + 3) % 15), b.dst_a = abi::PipeBlendFactor((df + 7) % 15), b.eq_a = abi::PipeBlendEq((eq + 2) % 5);
                    sc.clear(dst[0], dst[1], dst[2], dst[3]);
                    float d[4];
                    sc.c(1, 1, d); // quantized destination for the unorm target
                    sc.draw(abi::PipePrim::kTriangles, 3);
                    float o[4];
                    sc.c(1, 1, o);
                    for (int c = 0; c < 4; ++c) {
                        const bool a = c == 3;
                        const float fs_ = ref_factor(a ? b.src_a : b.src_rgb, c, src, d, k), fd = ref_factor(a ? b.dst_a : b.dst_rgb, c, src, d, k);
                        float e;
                        switch (a ? b.eq_a : b.eq_rgb) {
                        case abi::PipeBlendEq::kAdd: e = src[c] * fs_ + d[c] * fd; break;
                        case abi::PipeBlendEq::kSubtract: e = src[c] * fs_ - d[c] * fd; break;
                        case abi::PipeBlendEq::kReverseSubtract: e = d[c] * fd - src[c] * fs_; break;
                        case abi::PipeBlendEq::kMin: e = std::fmin(src[c], d[c]); break;
                        default: e = std::fmax(src[c], d[c]); break;
                        }
                        ++n;
                        if (cf == PipeFmt::kR32G32B32A32Float) bad32 += std::fabs(o[c] - e) > 1e-6f;
                        else bad8 += std::fabs(o[c] - std::fmin(std::fmax(e, 0.f), 1.f)) > 0.5f / 255 + 1e-6f;
                    }
                }
    }
    CHECKM(bad32 == 0 && bad8 == 0, "blend mismatches f32 %d unorm8 %d of %d", bad32, bad8, n);
    // Color write mask
    Scene sc(4, 4, PipeFmt::kB8G8R8A8Unorm);
    sc.shaders(vs, fs_const(1, 1, 1, 1));
    sc.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    sc.clear(0, 0, 0, 0);
    sc.st.blend[0].color_mask = 0x5; // R and B
    sc.draw(abi::PipePrim::kTriangles, 3);
    const uint8_t* p = px(sc.st.color[0], 2, 2);
    CHECK(p[0] == 255 && p[1] == 0 && p[2] == 255 && p[3] == 0);
    // Logic op on the packed bits replaces blending, the write mask still applies; float targets ignore it
    Scene lo(4, 4, PipeFmt::kB8G8R8A8Unorm);
    lo.shaders(vs, fs_const(1, 0.5f, 0, 1)); // packs to 0xff 0x80 0x00 0xff (R G B A)
    lo.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    lo.clear(0, 1, 1, 0);
    lo.st.blend[0].enable = true, lo.st.blend[0].dst_rgb = abi::PipeBlendFactor::kOne;
    lo.st.blend[0].logic = true, lo.st.blend[0].logic_op = abi::PipeLogicOp::kXor, lo.st.blend[0].color_mask = 0x7;
    lo.draw(abi::PipePrim::kTriangles, 3);
    p = px(lo.st.color[0], 1, 1); // B G R A bytes
    CHECKM(p[2] == 0xff && p[1] == 0x7f && p[0] == 0xff && p[3] == 0, "xor %02x %02x %02x %02x", p[2], p[1], p[0], p[3]);
    Scene lf(4, 4, PipeFmt::kR32Float);
    lf.shaders(vs, fs_const(0.25f, 0, 0, 1));
    lf.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    lf.clear(0.5f, 0, 0, 0);
    lf.st.blend[0].logic = true, lf.st.blend[0].logic_op = abi::PipeLogicOp::kClear;
    lf.draw(abi::PipePrim::kTriangles, 3);
    float fv[4];
    lf.c(1, 1, fv);
    CHECK(fv[0] == 0.25f);
    // GL 4.6 17.3.9: float and sRGB targets take no logic op and stay unblended, the colour is stored
    const auto logic_blend = [](Scene& sc, abi::PipeLogicOp op) {
        pipe::Blend& b = sc.st.blend[0];
        b.enable = true, b.src_rgb = b.dst_rgb = b.src_a = b.dst_a = abi::PipeBlendFactor::kOne;
        b.logic = true, b.logic_op = op;
    };
    for (PipeFmt f : {PipeFmt::kR32Float, PipeFmt::kR16G16B16A16Float, PipeFmt::kR32G32B32A32Float}) {
        Scene lb(4, 4, f);
        lb.shaders(vs, fs_const(0.25f, 0.5f, 1, 0.75f));
        lb.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
        lb.clear(0.5f, 0.5f, 0.5f, 0.5f);
        logic_blend(lb, abi::PipeLogicOp::kXor);
        lb.draw(abi::PipePrim::kTriangles, 3);
        lb.c(1, 1, fv);
        const bool one = f == PipeFmt::kR32Float;
        CHECKM(fv[0] == 0.25f && (one || (fv[1] == 0.5f && fv[2] == 1 && fv[3] == 0.75f)), "float logic fmt %u: %g %g %g %g",
               static_cast<unsigned>(f), fv[0], fv[1], fv[2], fv[3]);
    }
    Scene ls(4, 4, PipeFmt::kR8G8B8A8Srgb);
    ls.shaders(vs, fs_const(1, 0.25f, 0, 0.25f)); // encodes to 0xff 0x89 0x00, linear alpha 0x40
    ls.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    ls.clear(0, 0, 1, 1);
    logic_blend(ls, abi::PipeLogicOp::kXor);
    ls.draw(abi::PipePrim::kTriangles, 3);
    p = px(ls.st.color[0], 1, 1);
    CHECKM(p[0] == 0xff && p[1] == 0x89 && p[2] == 0 && p[3] == 0x40, "srgb logic %02x %02x %02x %02x", p[0], p[1], p[2], p[3]);
    // Signed normalized targets take it on the packed bits
    Scene ln(4, 4, PipeFmt::kR8G8B8A8Snorm);
    ln.shaders(vs, fs_const(1, -1, 0, 1)); // packs to 0x7f 0x81 0x00 0x7f
    ln.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    ln.clear(0, 0, 0, 0);
    logic_blend(ln, abi::PipeLogicOp::kCopyInverted);
    ln.draw(abi::PipePrim::kTriangles, 3);
    p = px(ln.st.color[0], 1, 1);
    CHECKM(p[0] == 0x80 && p[1] == 0x7e && p[2] == 0xff && p[3] == 0x80, "snorm logic %02x %02x %02x %02x", p[0], p[1], p[2], p[3]);
}

// Every render target format: clear, solid draw, exact packing of known values
// sRGB encoding of 8-bit targets: each decision point of srgb_encode8 against the exact transfer function in double
// (rounded to nearest, GL 4.6 section 17.3.9), so that every float between them encodes alike; out of range clamps
static void test_srgb_encode8() {
    auto f = [](double c) { return c <= 0.0031308 ? c * 12.92 : 1.055 * std::pow(c, 1.0 / 2.4) - 0.055; };
    int bad = 0;
    for (uint32_t k = 1; k < 256; ++k) {
        const float t = sw::kSrgb8Up[k], below = std::nextafter(t, 0.0f);
        bad += !(255.0 * f(t) >= k - 0.5 && 255.0 * f(below) < k - 0.5);
        bad += sw::srgb_encode8(t) != k || sw::srgb_encode8(below) != k - 1;
    }
    CHECKM(bad == 0, "sRGB encode: %d of 255 decision points off", bad);
    CHECK(sw::srgb_encode8(1.0f) == 255 && sw::srgb_encode8(2.0f) == 255 && sw::srgb_encode8(INFINITY) == 255);
    CHECK(sw::srgb_encode8(0.0f) == 0 && sw::srgb_encode8(-0.0f) == 0 && sw::srgb_encode8(-1.0f) == 0 && sw::srgb_encode8(NAN) == 0);
}

static void test_formats() {
    const PipeFmt fmts[] = {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB5G6R5Unorm, PipeFmt::kB4G4R4A4Unorm,
                            PipeFmt::kB5G5R5A1Unorm, PipeFmt::kR8Unorm, PipeFmt::kR8G8Unorm, PipeFmt::kR16G16B16A16Float,
                            PipeFmt::kR32G32B32A32Float, PipeFmt::kR32Float, PipeFmt::kR16Float, PipeFmt::kR10G10B10A2Unorm};
    const float col[4] = {0.2f, 0.6f, 0.9f, 0.4f};
    for (PipeFmt f : fmts) {
        Scene sc(8, 8, f);
        sc.shaders(vs_pass(0), fs_const(col[0], col[1], col[2], col[3]));
        sc.verts({-1, -1, 0, 1, 0, -1, 0, 1, -1, 1, 0, 1}, 1);
        sc.clear(0.1f, 0.3f, 0.5f, 0.7f);
        sc.draw(abi::PipePrim::kTriangles, 3);
        const pipe::FmtInfo& fi = pipe::fmt_info(f);
        float a[4], b[4];
        sc.c(0, 0, a);
        sc.c(7, 7, b);
        // Expected through an independent quantizer
        auto q = [&](float v, int bits) { const double m = double((1 << bits) - 1); return float(std::floor(double(v) * m + 0.5) / m); };
        // or with the product rounded to float first (GL 4.6 2.3.4.1 allows that error): 0.9f * 255 is 229.5f
        auto qf = [&](float v, int bits) { const float m = float((1 << bits) - 1); return float(std::floor(double(v * m) + 0.5) / m); };
        int bits[4] = {8, 8, 8, 8};
        int nc = 4;
        switch (f) {
        case PipeFmt::kB5G6R5Unorm: bits[0] = 5, bits[1] = 6, bits[2] = 5, nc = 3; break;
        case PipeFmt::kB4G4R4A4Unorm: bits[0] = bits[1] = bits[2] = bits[3] = 4; break;
        case PipeFmt::kB5G5R5A1Unorm: bits[0] = bits[1] = bits[2] = 5, bits[3] = 1; break;
        case PipeFmt::kR8Unorm: nc = 1; break;
        case PipeFmt::kR8G8Unorm: nc = 2; break;
        case PipeFmt::kR10G10B10A2Unorm: bits[0] = bits[1] = bits[2] = 10, bits[3] = 2; break;
        case PipeFmt::kR32Float: case PipeFmt::kR16Float: nc = 1; break;
        default: break;
        }
        int bad = 0;
        for (int c = 0; c < nc; ++c) {
            float ea, eb;
            if (fi.kind == pipe::kFloat) {
                const bool h = f == PipeFmt::kR16G16B16A16Float || f == PipeFmt::kR16Float;
                ea = h ? half_to_float(sw::f2h(col[c])) : col[c];
                eb = h ? half_to_float(sw::f2h((c == 0 ? 0.1f : c == 1 ? 0.3f : c == 2 ? 0.5f : 0.7f))) : (c == 0 ? 0.1f : c == 1 ? 0.3f : c == 2 ? 0.5f : 0.7f);
            } else {
                ea = q(col[c], bits[c]), eb = q(c == 0 ? 0.1f : c == 1 ? 0.3f : c == 2 ? 0.5f : 0.7f, bits[c]);
            }
            const bool fa = fi.kind != pipe::kFloat && std::fabs(a[c] - qf(col[c], bits[c])) <= 1e-6f;
            const bool fb = fi.kind != pipe::kFloat && std::fabs(b[c] - qf(c == 0 ? 0.1f : c == 1 ? 0.3f : c == 2 ? 0.5f : 0.7f, bits[c])) <= 1e-6f;
            if ((std::fabs(a[c] - ea) > 1e-6f && !fa) || (std::fabs(b[c] - eb) > 1e-6f && !fb)) ++bad, printf("  c%d expect %.9g %.9g\n", c, ea, eb);
        }
        CHECKM(bad == 0, "format %u: got (%g %g %g %g) / (%g %g %g %g)", unsigned(f), a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]);
    }
    // Half float conversion corner cases (round to nearest even, denormals, overflow, NaN)
    CHECK(sw::f2h(0.1f) == 0x2e66 && sw::f2h(65504.0f) == 0x7bff && sw::f2h(65520.0f) == 0x7c00 && sw::f2h(-70000.0f) == 0xfc00);
    CHECK(sw::f2h(1e-5f) == 0x00a8 && sw::f2h(std::ldexp(1.0f, -25)) == 0 && sw::f2h(std::ldexp(1.5f, -25)) == 1 && sw::f2h(NAN) >= 0x7e00);
    CHECK(sw::f2h(1.0f + std::ldexp(1.0f, -11)) == 0x3c00 && sw::f2h(1.0f + 3 * std::ldexp(1.0f, -11)) == 0x3c02);
    int hbad = 0;
    for (uint32_t h = 0; h < 0x10000; ++h)
        if (((h >> 10) & 31) != 31 && sw::f2h(sw::h2f(uint16_t(h))) != h) ++hbad;
    CHECK(hbad == 0);
    // unorm rounding: 0.5/255 boundary
    CHECK(sw::unorm(127.5f / 255, 255) == 128 && sw::unorm(127.49f / 255, 255) == 127 && sw::unorm(-1, 255) == 0 && sw::unorm(NAN, 255) == 0);
    CHECK(sw::unorm(INFINITY, 255) == 255 && sw::unorm(-INFINITY, 255) == 0 && sw::unorm(-0.0f, 255) == 0 && sw::unorm(1e-40f, 255) == 0);
    // Exact against the real-number rounding for every channel width, incl. all rounding boundaries of 8 bits
    int ubad = 0;
    std::mt19937 rng(3);
    for (uint32_t max : {1u, 3u, 15u, 31u, 63u, 255u, 1023u, 65535u, 16777215u}) {
        for (int i = 0; i < 200000; ++i) {
            uint32_t u = rng() % 0x3f800001u;
            if (i < 512 && max == 255) { // floats adjacent to k + 0.5 boundaries
                const float b = float((i / 2 + 0.5) / 255.0);
                u = f2u(b) + (i & 1) - 1 + (i % 3 == 0);
            }
            const float f = bf(u);
            if (sw::unorm(f, max) != uint32_t(std::floor(double(f) * max + 0.5))) ++ubad;
        }
    }
    CHECKM(ubad == 0, "unorm mismatches %d", ubad);
}

static void test_mrt() {
    Scene sc(16, 16, PipeFmt::kR32G32B32A32Float);
    sc.st.color[1] = surf(PipeFmt::kB8G8R8A8Unorm, 16, 16);
    sc.st.color[2] = surf(PipeFmt::kR16Float, 16, 16);
    sc.st.ncolor = 3;
    sc.shaders(vs_pass(0), fs_custom([](Module& m) {
        m.emit(Op::kMov, odst(m.output(Sem::kColor, 0)), msrc(m.imm_f(1, 0, 0, 1)));
        m.emit(Op::kMov, odst(m.output(Sem::kColor, 2)), msrc(m.imm_f(0.25f, 0, 0, 1)));
        m.emit(Op::kMov, odst(m.output(Sem::kColor, 1)), msrc(m.imm_f(0, 1, 0, 1)));
    }));
    sc.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    sc.draw(abi::PipePrim::kTriangles, 3);
    float a[4], b[4], c[4];
    sc.c(5, 5, a, 0), sc.c(5, 5, b, 1), sc.c(5, 5, c, 2);
    CHECK(a[0] == 1 && a[1] == 0 && b[1] == 1 && b[0] == 0 && c[0] == 0.25f);
    // color0_all (gl_FragColor): kColor 0 to every target with per-target blend and write mask
    for (int all = 0; all < 2; ++all) {
        sc.clear(0.5f, 0.5f, 0.5f, 0.5f);
        sc.shaders(vs_pass(0), fs_custom([&](Module& m) {
            m.color0_all = all;
            m.emit(Op::kMov, odst(m.output(Sem::kColor, 0)), msrc(m.imm_f(0.25f, 0.75f, 1, 1)));
        }));
        sc.st.blend[1].enable = true, sc.st.blend[1].dst_rgb = abi::PipeBlendFactor::kOne; // add
        sc.st.blend[2].color_mask = 0;
        sc.draw(abi::PipePrim::kTriangles, 3);
        sc.c(5, 5, a, 0), sc.c(5, 5, b, 1), sc.c(5, 5, c, 2);
        CHECK(a[0] == 0.25f && a[1] == 0.75f);
        if (all) CHECKM(std::fabs(b[0] - 0.75f) < 3e-3f && b[1] == 1 && b[2] == 1 && c[0] == 0.5f, "b %g %g %g c %g", b[0], b[1], b[2], c[0]);
        else CHECKM(std::fabs(b[0] - 0.5f) < 3e-3f && std::fabs(b[1] - 0.5f) < 3e-3f && c[0] == 0.5f, "b %g %g c %g", b[0], b[1], c[0]);
        sc.st.blend[1] = {}, sc.st.blend[2] = {};
    }
}

static void test_points_lines() {
    // Points: size 3 centered on a pixel center, size 2 on a pixel corner, PointCoord
    {
        Scene sc(32, 32);
        sc.shaders(vs_pass(0), fs_custom([](Module& m) {
            const uint32_t pc = m.input(Sem::kPointCoord), o = m.output(Sem::kColor, 0);
            m.emit(Op::kMov, odst(o, 0x3), isrc(pc));
            m.emit(Op::kMov, odst(o, 0xc), msrc(m.imm_f(0, 0, 0, 1)));
        }));
        sc.st.rs.point_size = 3;
        auto P = [](float x, float y) { return std::vector<float>{(x) / 16 - 1, (y) / 16 - 1, 0, 1}; };
        std::vector<float> v = P(10.5f, 10.5f);
        sc.verts(v, 1);
        sc.draw(abi::PipePrim::kPoints, 1);
        int n = 0;
        for (uint32_t y = 0; y < 32; ++y)
            for (uint32_t x = 0; x < 32; ++x) {
                float o[4];
                sc.c(x, y, o);
                if (o[3] == 1) { ++n; CHECK(x >= 9 && x <= 11 && y >= 9 && y <= 11); }
            }
        CHECK(n == 9);
        float o[4];
        sc.c(9, 11, o);
        CHECK(std::fabs(o[0] - 1 / 6.f) < 1e-6f && std::fabs(o[1] - 5 / 6.f) < 1e-6f);
        sc.st.rs.flags |= abi::kPipeRsPointSpriteLowerLeft;
        sc.st.rs.point_size = 2;
        sc.verts(P(20, 20), 1);
        sc.draw(abi::PipePrim::kPoints, 1);
        n = 0;
        for (uint32_t y = 18; y < 23; ++y)
            for (uint32_t x = 18; x < 23; ++x) {
                sc.c(x, y, o);
                if (o[3] == 1) { ++n; CHECK(x >= 19 && x <= 20 && y >= 19 && y <= 20); }
            }
        CHECK(n == 4);
        sc.c(19, 19, o);
        CHECK(o[0] == 0.25f && o[1] == 0.75f);
        // Point outside the view volume is clipped even when its square would reach the viewport
        sc.clear(0, 0, 0, 0);
        sc.st.rs.point_size = 8;
        sc.verts(P(33, 10), 1);
        sc.draw(abi::PipePrim::kPoints, 1);
        sc.c(31, 10, o);
        CHECK(o[3] == 0);
    }
    // Programmable point size
    {
        Scene sc(32, 32);
        sc.shaders(vs_pass(0, [](Module& m, uint32_t) { m.emit(Op::kMov, odst(m.output(Sem::kPointSize), 0x1), msrc(m.imm_f(5, 0, 0, 0))); }),
                   fs_const(1, 1, 1, 1));
        sc.st.rs.flags |= abi::kPipeRsProgPointSize;
        sc.verts({0.5f / 16, 0.5f / 16, 0, 1}, 1);
        sc.draw(abi::PipePrim::kPoints, 1);
        int n = 0;
        for (uint32_t y = 0; y < 32; ++y)
            for (uint32_t x = 0; x < 32; ++x) { float o[4]; sc.c(x, y, o); n += o[3] == 1; }
        CHECK(n == 25);
    }
    // Lines: half-open horizontal line, one pixel per column on a diagonal, strips without double hits, loops, wide lines
    {
        Scene sc(64, 64, PipeFmt::kR32Float);
        sc.shaders(vs_pass(0), fs_const(1, 0, 0, 1));
        sc.st.blend[0].enable = true, sc.st.blend[0].dst_rgb = abi::PipeBlendFactor::kOne;
        auto P = [](float x, float y) { return std::vector<float>{x / 32 - 1, y / 32 - 1, 0, 1}; };
        std::vector<float> v = P(2.5f, 5.5f), w = P(12.5f, 5.5f);
        v.insert(v.end(), w.begin(), w.end());
        sc.verts(v, 1);
        sc.draw(abi::PipePrim::kLines, 2);
        int n = 0;
        for (uint32_t x = 0; x < 64; ++x) { float o[4]; sc.c(x, 5, o); if (o[0] > 0) { ++n; CHECK(x >= 2 && x <= 11); } }
        CHECK(n == 10);
        // Strip: zig-zag with shared vertices, every column exactly once per segment
        sc.clear(0, 0, 0, 0);
        v.clear();
        const float pts[5][2] = {{3.2f, 20.3f}, {20.7f, 30.1f}, {40.1f, 22.6f}, {60.4f, 40.2f}, {61.0f, 60.5f}};
        for (auto& p : pts) { auto q = P(p[0], p[1]); v.insert(v.end(), q.begin(), q.end()); }
        sc.verts(v, 1);
        sc.draw(abi::PipePrim::kLineStrip, 5);
        int twice = 0, tot = 0;
        for (uint32_t y = 0; y < 64; ++y)
            for (uint32_t x = 0; x < 64; ++x) { float o[4]; sc.c(x, y, o); twice += o[0] > 1; tot += o[0] > 0; }
        // x-major segments cover |dx| columns, the y-major last segment |dy| rows
        const int expect = 17 + 20 + 20 + 20; // columns 3..19, 20..39, 40..59, rows 40..59 for the last
        CHECKM(twice == 0 && std::abs(tot - expect) <= 1, "strip twice %d total %d expect %d", twice, tot, expect);
        // Loop: closing segment drawn
        sc.clear(0, 0, 0, 0);
        v.clear();
        const float lp[3][2] = {{10.5f, 10.5f}, {50.5f, 10.5f}, {30.5f, 50.5f}};
        for (auto& p : lp) { auto q = P(p[0], p[1]); v.insert(v.end(), q.begin(), q.end()); }
        sc.verts(v, 1);
        sc.draw(abi::PipePrim::kLineLoop, 3);
        float o[4];
        sc.c(30, 10, o);
        CHECK(o[0] == 1);
        sc.c(20, 30, o);
        CHECK(o[0] == 1);
        sc.c(40, 30, o);
        CHECK(o[0] == 1);
        // Wide line
        sc.clear(0, 0, 0, 0);
        sc.st.rs.line_width = 3;
        v = P(4.5f, 30.5f), w = P(40.5f, 30.5f);
        v.insert(v.end(), w.begin(), w.end());
        sc.verts(v, 1);
        sc.draw(abi::PipePrim::kLines, 2);
        n = 0;
        for (uint32_t y = 0; y < 64; ++y) { sc.c(20, y, o); if (o[0] > 0) { ++n; CHECK(y >= 29 && y <= 31); } }
        CHECK(n == 3);
        ppm("lines", sc.st.color[0]);
        // Line stipple: counter along the major axis, continued across a strip; start pixel of a
        // downward segment is drawn (diamond exit), factor scales the pattern
        sc.clear(0, 0, 0, 0);
        sc.st.rs.line_width = 1;
        sc.st.rs.flags |= abi::kPipeRsLineStipple, sc.st.rs.line_factor = 2, sc.st.rs.line_pattern = 0x00ff;
        v.clear();
        const float sp[3][2] = {{0.5f, 2.5f}, {24.5f, 2.5f}, {24.5f, 40.5f}};
        for (auto& p : sp) { auto q = P(p[0], p[1]); v.insert(v.end(), q.begin(), q.end()); }
        sc.verts(v, 1);
        sc.draw(abi::PipePrim::kLineStrip, 3);
        int bad = 0;
        for (uint32_t x = 0; x < 24; ++x) { sc.c(x, 2, o); bad += (o[0] > 0) != (((x / 2) & 15) < 8); }
        for (uint32_t y = 2; y < 40; ++y) { sc.c(24, y, o); bad += (o[0] > 0) != ((((22 + y) / 2) & 15) < 8); }
        CHECKM(bad == 0, "line stipple mismatches %d", bad);
        // A line wide enough for the band-parallel workers: the stipple on every row
        sc.clear(0, 0, 0, 0);
        sc.st.rs.line_width = 40;
        v = P(2.5f, 32.5f), w = P(62.5f, 32.5f);
        v.insert(v.end(), w.begin(), w.end());
        sc.verts(v, 1);
        sc.draw(abi::PipePrim::kLines, 2);
        bad = 0;
        for (uint32_t y = 14; y < 51; ++y)
            for (uint32_t x = 2; x < 62; ++x) { sc.c(x, y, o); bad += (o[0] > 0) != ((((x - 2) / 2) & 15) < 8); }
        CHECKM(bad == 0, "wide line stipple mismatches %d", bad);
        sc.st.rs.line_width = 1;
        sc.st.rs.flags &= ~abi::kPipeRsLineStipple;
    }
    // PointCoord of a point large enough for the band-parallel workers
    {
        Scene sc(64, 64);
        sc.shaders(vs_pass(0), fs_custom([](Module& m) {
            const uint32_t pc = m.input(Sem::kPointCoord), o = m.output(Sem::kColor, 0);
            m.emit(Op::kMov, odst(o, 0x3), isrc(pc));
            m.emit(Op::kMov, odst(o, 0xc), msrc(m.imm_f(0, 0, 0, 1)));
        }));
        sc.st.rs.point_size = 48;
        sc.verts({0, 0, 0, 1}, 1);
        sc.draw(abi::PipePrim::kPoints, 1);
        int bad = 0;
        for (uint32_t y = 8; y < 56; ++y)
            for (uint32_t x = 8; x < 56; ++x) {
                float o[4];
                sc.c(x, y, o);
                const float s = 0.5f + (static_cast<float>(x) + 0.5f - 32.0f) / 48.0f, t = 0.5f + (static_cast<float>(y) + 0.5f - 32.0f) / 48.0f;
                bad += o[3] != 1 || std::fabs(o[0] - s) > 1e-6f || std::fabs(o[1] - t) > 1e-6f;
            }
        CHECKM(bad == 0, "PointCoord of a large point: %d pixels wrong", bad);
    }
    // Polygon stipple: window-anchored rows, bit 31 - x; row 0 at the bottom with the lower-left origin
    {
        Scene sc(64, 64, PipeFmt::kR32Float);
        sc.shaders(vs_pass(0), fs_const(1, 0, 0, 1));
        sc.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
        sc.st.rs.flags |= abi::kPipeRsPolyStipple | abi::kPipeRsFragCoordLowerLeft;
        for (uint32_t i = 0; i < 32; ++i) sc.st.rs.poly_stipple[i] = i == 0 ? 0x80000001u : 0;
        sc.draw(abi::PipePrim::kTriangles, 3);
        int n = 0, bad = 0;
        for (uint32_t y = 0; y < 64; ++y)
            for (uint32_t x = 0; x < 64; ++x) {
                float o[4];
                sc.c(x, y, o);
                const uint32_t gy = 63 - y;
                const bool want = (gy & 31) == 0 && ((x & 31) == 0 || (x & 31) == 31);
                n += o[0] > 0, bad += (o[0] > 0) != want;
            }
        CHECKM(n == 8 && bad == 0, "polygon stipple %d pixels, %d wrong", n, bad);
    }
}

// Polygon modes line and point of a triangle larger than the viewport: the view volume clips the polygon (GL 4.6
// section 13.7), so neither its edges nor its vertices are drawn outside the viewport beyond half a line width, and GL
// 2.1 points (section 3.4.1) half a pixel more; the vertices clipping adds start boundary edges
static void test_poly_mode_clip() {
    Scene sc(64, 64, PipeFmt::kR32G32B32A32Float);
    sc.shaders(vs_pass(0), fs_const(1, 1, 1, 1));
    sc.st.vp = {16, 16, 32, 32, 0, 1};
    sc.verts({-0.46875f, -0.46875f, 0, 1, 1.5f, -0.46875f, 0, 1, -0.46875f, 1.5f, 0, 1}, 1); // vertex 0 at (24.5, 24.5)
    auto outside = [&](int& n, uint32_t hi) {
        int out = 0;
        n = 0;
        for (uint32_t y = 0; y < 64; ++y)
            for (uint32_t x = 0; x < 64; ++x) {
                float o[4];
                sc.c(x, y, o);
                n += o[0] > 0, out += o[0] > 0 && (x < 15 || x > hi || y < 15 || y > hi);
            }
        return out;
    };
    int n;
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kLine;
    sc.draw(abi::PipePrim::kTriangles, 3);
    int out = outside(n, 48);
    CHECKM(out == 0 && n > 40, "line mode: %d of %d pixels outside the viewport", out, n);
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kPoint;
    sc.st.rs.point_size = 3;
    for (int sprite = 0; sprite < 2; ++sprite) {
        sc.clear(0, 0, 0, 0);
        sc.st.rs.flags = (sc.st.rs.flags & ~abi::kPipeRsPointSprite) | (sprite ? abi::kPipeRsPointSprite : 0u);
        sc.draw(abi::PipePrim::kTriangles, 3);
        out = outside(n, sprite ? 48 : 49);
        // vertex 0 and the four clip vertices (48, 24.5), (48, 32.5), (32.5, 48), (24.5, 48), which start boundary edges
        CHECKM(out == 0 && n == 45, "point mode, sprite %d: %d of %d pixels outside the viewport", sprite, out, n);
    }
}

// A triangle through w = 0 with depth clamping: noperspective values that are an affine function of the window position
// at the vertices are that function at every pixel (GL 4.6 section 13.7.1), also where the view volume clips the polygon
// Depth clamp keeps a triangle through w = 0: vertices far out on the guard band must not cost the depth of the
// pixels its precision (amd-r600 pipe test, RV730 clipping with depth clamp: 2.5e-4 off before). Exact depth from the
// plane z = a x + b y + c w; vertices rounded to the subpixel grid move it by up to 1/512 pixel.
static void test_depth_clamp_plane() {
    Scene sc(64, 48, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kZ32Float);
    sc.shaders(vs_pass(1), fs_vary(0));
    sc.st.rs.flags |= abi::kPipeRsDepthClamp;
    sc.st.vp.znear = 0.2f, sc.st.vp.zfar = 0.8f;
    sc.st.ds.depth_test = sc.st.ds.depth_write = true;
    const double c[3][4] = {{-0x1.14f7a8p-1, 0x1.312018p+0, 0x1.33425cp+1, -0x1.d30668p-4},
                            {0x1.0cd27p-2, -0x1.5d022cp+0, -0x1.2f5fep+1, 0x1.f7cdfp+0},
                            {0x1.87334cp+0, 0x1.eb836p+0, 0x1.0d04ap+0, 0x1.eb0e58p-3}};
    std::vector<float> v;
    for (const auto& p : c) v.insert(v.end(), {float(p[0]), float(p[1]), float(p[2]), float(p[3]), 1, 1, 1, 1});
    sc.verts(v, 2);
    sc.clear(0, 0, 0, 0, 1.0f);
    sc.draw(abi::PipePrim::kTriangles, 3);
    auto det = [&](int i, int j, int k, int r) { // columns i, j, k of rows x, y, w with column r replaced by z
        double m[3][3];
        for (int t = 0; t < 3; ++t) {
            const int col[3] = {i, j, k};
            for (int u = 0; u < 3; ++u) m[t][u] = u == r ? c[t][2] : c[t][col[u]];
        }
        return m[0][0] * (m[1][1] * m[2][2] - m[2][1] * m[1][2]) - m[1][0] * (m[0][1] * m[2][2] - m[2][1] * m[0][2]) +
               m[2][0] * (m[0][1] * m[1][2] - m[1][1] * m[0][2]);
    };
    const double d = det(0, 1, 3, -1), a = det(0, 1, 3, 0) / d, b = det(0, 1, 3, 1) / d, e = det(0, 1, 3, 2) / d;
    const double tol = (std::fabs(0.3 * a / 32) + std::fabs(0.3 * b / 24)) / 512 + 1e-6;
    int n = 0, bad = 0;
    double worst = 0;
    for (uint32_t y = 0; y < 48; ++y)
        for (uint32_t x = 0; x < 64; ++x) {
            const float got = rdz(sc.st.zs, x, y);
            if (got == 1.0f) continue;
            ++n;
            const double zn = a * ((x + 0.5) / 32.0 - 1.0) + b * ((y + 0.5) / 24.0 - 1.0) + e;
            const double want = std::min(0.8, std::max(0.2, 0.5 + 0.3 * zn)), err = std::fabs(got - want);
            worst = std::max(worst, err);
            bad += !(err <= tol);
        }
    CHECKM(n > 50 && bad == 0, "depth clamp through w = 0: %d of %d depths off, at most %g (allowed %g)", bad, n, worst, tol);
}

static void test_clip_noperspective() {
    Scene sc(64, 64, PipeFmt::kR32G32B32A32Float);
    sc.shaders(vs_pass(1), fs_vary(0, Interp::kNoPerspective));
    sc.st.rs.flags |= abi::kPipeRsDepthClamp;
    const float clip[3][4] = {{-0.5f, -0.6f, 0.2f, 1}, {0.7f, -0.4f, 0.3f, 1}, {0.3f, 0.9f, 0.1f, -0.5f}};
    std::vector<float> v;
    for (const auto& c : clip) { // the varying: (window x, window y) of the projected position, w < 0 included
        const float wx = 32.0f + 32.0f * c[0] / c[3], wy = 32.0f + 32.0f * c[1] / c[3];
        v.insert(v.end(), {c[0], c[1], c[2], c[3], wx, wy, 0, 1});
    }
    sc.verts(v, 2);
    for (const auto mode : {abi::PipePolyMode::kFill, abi::PipePolyMode::kLine}) {
        sc.clear(0, 0, 0, 0);
        sc.st.rs.poly_front = sc.st.rs.poly_back = mode;
        sc.draw(abi::PipePrim::kTriangles, 3);
        int n = 0, bad = 0;
        for (uint32_t y = 0; y < 64; ++y)
            for (uint32_t x = 0; x < 64; ++x) {
                float o[4];
                sc.c(x, y, o);
                if (o[3] != 1) continue;
                ++n;
                // fill: float steps of values at guard-band vertices; lines: along the line, not at the pixel centre
                const float tol = mode == abi::PipePolyMode::kFill ? 0.125f : 1.0f;
                bad += !(std::fabs(o[0] - (static_cast<float>(x) + 0.5f)) <= tol && std::fabs(o[1] - (static_cast<float>(y) + 0.5f)) <= tol);
            }
        CHECKM(n > 20 && bad == 0, "noperspective through w = 0, mode %u: %d of %d pixels wrong", static_cast<uint32_t>(mode), bad, n);
    }
}

static void test_poly_mode_offset() {
    Scene sc(64, 64, PipeFmt::kR32G32B32A32Float, PipeFmt::kZ24UnormS8Uint);
    sc.shaders(vs_pass(0), fs_const(1, 1, 1, 1));
    const std::vector<float> tri = {-0.8f, -0.8f, 0.2f, 1, 0.8f, -0.6f, -0.4f, 1, -0.2f, 0.9f, 0.6f, 1};
    sc.verts(tri, 1);
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kLine;
    sc.draw(abi::PipePrim::kTriangles, 3);
    int n = 0, interior = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) { float o[4]; sc.c(x, y, o); n += o[3] == 1; }
    float o[4];
    sc.c(28, 30, o); // interior of the triangle
    interior = o[3] == 1;
    CHECKM(n > 100 && n < 200 && !interior, "line mode pixels %d interior %d", n, interior);
    ppm("poly_line", sc.st.color[0]);
    sc.clear(0, 0, 0, 0);
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kPoint;
    sc.st.rs.point_size = 1;
    sc.draw(abi::PipePrim::kTriangles, 3);
    n = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) { sc.c(x, y, o); n += o[3] == 1; }
    CHECK(n == 3);
    // Polygon offset: second pass with Less fails without offset, passes with negative units / factor
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kFill;
    sc.st.ds.depth_test = sc.st.ds.depth_write = true;
    for (int k = 0; k < 3; ++k) {
        sc.st.rs.flags &= ~abi::kPipeRsOffsetFill;
        sc.st.ds.depth_func = abi::PipeCompare::kAlways;
        sc.clear(0, 0, 0, 0, 1.0f);
        sc.draw(abi::PipePrim::kTriangles, 3);
        sc.clear(0, 0, 0, 0, 1.0f, 0, abi::kPipeClearColor);
        sc.st.ds.depth_func = abi::PipeCompare::kLess;
        if (k) sc.st.rs.flags |= abi::kPipeRsOffsetFill;
        sc.st.rs.offset_units = k == 1 ? -2.0f : 0.0f, sc.st.rs.offset_factor = k == 2 ? -1.0f : 0.0f;
        sc.draw(abi::PipePrim::kTriangles, 3);
        n = 0;
        for (uint32_t y = 0; y < 64; ++y)
            for (uint32_t x = 0; x < 64; ++x) { sc.c(x, y, o); n += o[3] == 1; }
        CHECKM(k == 0 ? n == 0 : n > 1000, "offset case %d: %d pixels", k, n);
    }
    // Offset clamp limits the shift: a large negative factor clamped to -1e-6 still fails against a 2^-24 step
    sc.st.rs.offset_units = 0, sc.st.rs.offset_factor = -1000, sc.st.rs.offset_clamp = -1e-9f;
    sc.clear(0, 0, 0, 0, 1.0f, 0, abi::kPipeClearColor);
    sc.draw(abi::PipePrim::kTriangles, 3);
    n = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) { sc.c(x, y, o); n += o[3] == 1; }
    CHECK(n == 0);
    // One positive unit pushes every fragment behind the first pass, also at window z = 0.5
    sc.verts({-0.8f, -0.8f, 0, 1, 0.8f, -0.6f, 0, 1, -0.2f, 0.9f, 0, 1}, 1);
    sc.st.rs.flags &= ~abi::kPipeRsOffsetFill;
    sc.st.ds.depth_func = abi::PipeCompare::kAlways;
    sc.clear(0, 0, 0, 0, 1.0f);
    sc.draw(abi::PipePrim::kTriangles, 3);
    sc.st.rs.flags |= abi::kPipeRsOffsetFill;
    sc.st.rs.offset_units = 1.0f, sc.st.rs.offset_factor = 0.0f, sc.st.rs.offset_clamp = 0.0f;
    sc.st.ds.depth_func = abi::PipeCompare::kLessEqual;
    sc.clear(0, 0, 0, 0, 1.0f, 0, abi::kPipeClearColor);
    sc.draw(abi::PipePrim::kTriangles, 3);
    n = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) { sc.c(x, y, o); n += o[3] == 1; }
    CHECKM(n == 0, "one offset unit: %d pixels not behind", n);
}

// Polygon offset of the software pipe against the CPU geometry fallback re-rasterised without offset: slivers below a
// pixel, zero area and ordinary triangles on the 1/16 grid of the hardware, some leaving the depth range in part. The
// fallback either leaves the clamp to the rasterizer or splits the triangle where the depth leaves the range.
static void test_offset_paths() {
    constexpr uint32_t kW = 512, kH = 256;
    Scene sc(kW, kH, PipeFmt::kR32Float, PipeFmt::kZ32Float);
    pipe::Shader* vs = vs_pass(0);
    const Module& vm = *shaders.back()->m;
    ip::Program* prog = ip::create(vm);
    CHECK(prog);
    if (!prog) return;
    sc.shaders(vs, fs_const(1, 0, 0, 1));
    sc.st.vs_ir = &vm;
    sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kAlways;
    sc.st.rs.flags |= abi::kPipeRsOffsetFill;
    sc.st.rs.offset_factor = 1.5f, sc.st.rs.offset_units = 64.0f;
    fb::fallback::Params fp;
    fp.mem = [](const pipe::Mem& m) -> const uint8_t* { return vram.data() + m.vram; };
    fp.cbuf = [](const pipe::CBuf&, uint32_t& bytes) -> const uint8_t* { return bytes = 0, nullptr; };
    fb::fallback::Output out;
    std::vector<float> za(kW * kH), zb(kW * kH), ca(kW * kH), cb(kW * kH);
    auto grab = [&](std::vector<float>& z, std::vector<float>& c) {
        for (uint32_t y = 0; y < kH; ++y)
            for (uint32_t x = 0; x < kW; ++x) {
                float o[4];
                sc.c(x, y, o);
                z[y * kW + x] = rdz(sc.st.zs, x, y), c[y * kW + x] = o[0];
            }
    };
    for (int mode = 0; mode < 4; ++mode) {
        // with depth clamp (GL 4.6 17.3.4) the fragments clamp to the depth range, here [0.25, 0.75]
        const bool split = mode & 1, dclamp = mode & 2;
        const float lo = dclamp ? 0.25f : 0.0f, hi = dclamp ? 0.75f : 1.0f;
        fp.clamps_depth = !split;
        sc.st.vp.znear = lo, sc.st.vp.zfar = hi;
        sc.st.rs.flags = dclamp ? sc.st.rs.flags | abi::kPipeRsDepthClamp : sc.st.rs.flags & ~abi::kPipeRsDepthClamp;
        std::mt19937 rng(23);
        auto grid = [&](float lo, float hi) { return std::round(std::uniform_real_distribution<float>(lo, hi)(rng) * 16.0f) / 16.0f; };
        int tested = 0, culled = 0, clamped = 0, partial = 0, bad_cov = 0, bad_z = 0, nonfinite = 0;
        double worst = 0.0;
        for (int t = 0; t < 400; ++t) {
            float x[3], y[3], z[3];
            const int kind = t % 4;
            x[0] = grid(8, kW - 8), y[0] = grid(8, kH - 8);
            if (kind == 3) { // general
                for (int k = 1; k < 3; ++k) x[k] = grid(8, kW - 8), y[k] = grid(8, kH - 8);
            } else {
                // a long edge, the third vertex on it (zero area) or up to half a pixel off it
                const float ex = grid(-400, 400), ey = grid(-20, 20);
                x[1] = std::fmin(std::fmax(x[0] + ex, 0.0f), float(kW)), y[1] = std::fmin(std::fmax(y[0] + ey, 0.0f), float(kH));
                const float dx = (x[1] - x[0]) * 16.0f, dy = (y[1] - y[0]) * 16.0f;
                if (kind == 0) {
                    const int g = std::gcd(int(dx), int(dy));
                    const int j = g > 1 ? int(rng() % uint32_t(g - 1)) + 1 : 0;
                    x[2] = x[0] + (g ? dx / float(g) * float(j) : 0.0f) / 16.0f, y[2] = y[0] + (g ? dy / float(g) * float(j) : 0.0f) / 16.0f;
                } else {
                    const float s = std::uniform_real_distribution<float>(0.1f, 0.9f)(rng);
                    x[2] = std::round((x[0] + s * (x[1] - x[0])) * 16.0f) / 16.0f;
                    y[2] = std::round((y[0] + s * (y[1] - y[0])) * 16.0f) / 16.0f + float(int(rng() % 17) - 8) / (kind == 1 ? 16.0f : 64.0f);
                    y[2] = std::round(y[2] * 16.0f) / 16.0f;
                }
            }
            for (int k = 0; k < 3; ++k) z[k] = std::round(std::uniform_real_distribution<float>(0.25f, 0.75f)(rng) * 4096.0f) / 4096.0f;
            float zw[3];
            for (int k = 0; k < 3; ++k) zw[k] = lo + (hi - lo) * z[k];
            // the slope and whether the offset moves some vertices out of the depth range
            int32_t X[3], Y[3];
            for (int k = 0; k < 3; ++k) X[k] = geom_rules::snap(x[k]), Y[k] = geom_rules::snap(y[k]);
            uint32_t bi;
            const int64_t area = geom_rules::fan_area(X, Y, 3, bi);
            int out_of_range = 0;
            double m = 0.0;
            if (area) {
                const float o = geom_rules::offset(X, Y, zw, 0.0f, 0.75f, sc.st.rs);
                nonfinite += !std::isfinite(o);
                for (int k = 0; k < 3; ++k) out_of_range += zw[k] + o > hi || zw[k] + o < lo;
                const double a = (double(x[1]) - x[0]) * (double(y[2]) - y[0]) - (double(x[2]) - x[0]) * (double(y[1]) - y[0]);
                const double gx = ((double(zw[1]) - zw[0]) * (double(y[2]) - y[0]) - (double(zw[2]) - zw[0]) * (double(y[1]) - y[0])) / a;
                const double gy = ((double(zw[2]) - zw[0]) * (double(x[1]) - x[0]) - (double(zw[1]) - zw[0]) * (double(x[2]) - x[0])) / a;
                m = std::fmax(std::fabs(gx), std::fabs(gy));
            }
            const std::vector<float> v = {x[0] / 256 - 1, y[0] / 128 - 1, 2 * z[0] - 1, 1, x[1] / 256 - 1, y[1] / 128 - 1, 2 * z[1] - 1, 1,
                                          x[2] / 256 - 1, y[2] / 128 - 1, 2 * z[2] - 1, 1};
            sc.verts(v, 1);
            sc.clear(0, 0, 0, 0, 0.0f);
            CHECK(sc.draw(abi::PipePrim::kTriangles, 3));
            grab(za, ca);
            pipe::Draw d;
            d.prim = abi::PipePrim::kTriangles, d.count = 3;
            CHECK(fb::fallback::run(sc.st, d, prog, fp, out));
            const pipe::State keep = sc.st;
            const uint32_t nv = out.stride ? uint32_t(out.words.size() / out.stride) : 0u;
            sc.st.vb[0].mem = buf(out.words.data(), out.words.size() * 4), sc.st.vb[0].stride = out.stride * 4;
            sc.st.rs.flags &= ~abi::kPipeRsOffsetFill;
            if (!split) sc.st.rs.flags |= abi::kPipeRsDepthClamp; // a rasterizer that clamps each fragment
            sc.clear(0, 0, 0, 0, 0.0f);
            if (nv) CHECK(sc.draw(abi::PipePrim::kTriangles, nv));
            grab(zb, cb);
            sc.st = keep;
            if (!area) {
                ++culled;
                bool any = nv != 0;
                for (size_t i = 0; i < ca.size(); ++i) any |= ca[i] != 0.0f;
                CHECKM(!any, "zero area triangle %d drawn", t);
                continue;
            }
            const bool part = out_of_range && out_of_range < 3;
            partial += part, clamped += out_of_range == 3;
            ++tested;
            // both interpolate in float, (z1 + o) - (z0 + o) against z1 - z0; split cut vertices are snapped by up to
            // 1/512 pixel in x and y, which moves the depth by up to m / 256
            const double tol = out_of_range == 3 ? 0.0 : 0x1p-22 + (split && part ? m / 256.0 : 0.0);
            // and the edges of the pieces with them: a pixel centre that close to an edge may change sides
            auto at_edge = [&](size_t i) {
                const double px = double(i % kW) + 0.5, py = double(i / kW) + 0.5;
                double dmin = 1e30;
                for (int k = 0; k < 3; ++k) {
                    const double ex = double(x[(k + 1) % 3]) - x[k], ey = double(y[(k + 1) % 3]) - y[k], len = std::hypot(ex, ey);
                    if (len > 0.0) dmin = std::fmin(dmin, std::fabs(ex * (py - y[k]) - ey * (px - x[k])) / len);
                }
                return dmin <= std::sqrt(2.0) / 512.0;
            };
            for (size_t i = 0; i < ca.size(); ++i) {
                if (ca[i] != cb[i] && !(split && part && at_edge(i)) && ++bad_cov <= 4)
                    printf("  mode %d, triangle %d pixel %zu,%zu: covered %g fallback %g\n", mode, t, i % kW, i / kW, ca[i], cb[i]);
                if (ca[i] == 0.0f || cb[i] == 0.0f) continue;
                const double e = std::fabs(double(za[i]) - double(zb[i]));
                worst = std::fmax(worst, e);
                if (e > tol && ++bad_z <= 4)
                    printf("  mode %d, triangle %d pixel %zu,%zu: depth %.9g fallback %.9g\n", mode, t, i % kW, i / kW, za[i], zb[i]);
            }
        }
        CHECKM(bad_cov == 0 && bad_z == 0 && nonfinite == 0 && tested > 200 && culled > 50 && clamped > 20 && partial > 5,
               "%s%s: %d tested (%d clamped, %d partly), %d culled: %d pixels covered differently, %d depths differ (worst %g), %d non-finite",
               split ? "split" : "clamping", dclamp ? ", depth clamp" : "", tested, clamped, partial, culled, bad_cov, bad_z, worst, nonfinite);
    }
    ip::destroy(prog);
}

// Clip distances in the software pipe against the CPU geometry fallback re-rasterised without them: triangles and
// strips on the 1/16 grid with w a power of two, clipped by two distances, colour and coverage bit for bit
static void test_clip_paths() {
    constexpr uint32_t kW = 256, kH = 128;
    Scene sc(kW, kH);
    pipe::Shader* vs = vs_pass(1, [](Module& m, uint32_t) {
        const uint32_t cd = m.output(Sem::kClipDist, 0), in = m.input(Sem::kGeneric, 2);
        m.emit(Op::kMov, odst(cd), isrc(in));
    });
    const Module& vm = *shaders.back()->m;
    ip::Program* prog = ip::create(vm);
    CHECK(prog);
    if (!prog) return;
    pipe::Shader* pass = vs_pass(1);
    sc.shaders(vs, fs_vary(0));
    sc.st.vs_ir = &vm;
    sc.st.rs.clip_mask = 0x3;
    fb::fallback::Params fp;
    fp.mem = [](const pipe::Mem& m) -> const uint8_t* { return vram.data() + m.vram; };
    fp.cbuf = [](const pipe::CBuf&, uint32_t& bytes) -> const uint8_t* { return bytes = 0, nullptr; };
    fb::fallback::Output out;
    std::mt19937 rng(41);
    auto uni = [&](float lo, float hi) { return std::uniform_real_distribution<float>(lo, hi)(rng); };
    std::vector<float> a(kW * kH * 4), b(kW * kH * 4);
    auto grab = [&](std::vector<float>& c) {
        for (uint32_t y = 0; y < kH; ++y)
            for (uint32_t x = 0; x < kW; ++x) sc.c(x, y, &c[(y * kW + x) * 4]);
    };
    int bad = 0, clipped = 0;
    for (int t = 0; t < 300; ++t) {
        const abi::PipePrim prim = t % 2 ? abi::PipePrim::kTriangleStrip : abi::PipePrim::kTriangles;
        const uint32_t n = 6;
        std::vector<float> v;
        for (uint32_t i = 0; i < n; ++i) {
            const float w = float(1u << (rng() % 3)) * 0.5f;
            const float xw = std::round(uni(0, kW) * 16) / 16, yw = std::round(uni(0, kH) * 16) / 16;
            v.insert(v.end(), {(xw / (kW / 2) - 1) * w, (yw / (kH / 2) - 1) * w, uni(-0.9f, 0.9f) * w, w});
            v.insert(v.end(), {uni(0, 1), uni(0, 1), uni(0, 1), 1});
            v.insert(v.end(), {uni(-1, 1), uni(-1, 1), 0, 0});
        }
        sc.verts(v, 3);
        sc.clear(0, 0, 0, 0);
        CHECK(sc.draw(prim, n));
        grab(a);
        pipe::Draw d;
        d.prim = prim, d.count = n;
        CHECK(fb::fallback::run(sc.st, d, prog, fp, out));
        const pipe::State keep = sc.st;
        const uint32_t nv = out.stride ? uint32_t(out.words.size() / out.stride) : 0u;
        sc.st.vb[0].mem = buf(out.words.data(), out.words.size() * 4), sc.st.vb[0].stride = out.stride * 4;
        sc.st.nattrib = 2, sc.st.rs.clip_mask = 0, sc.st.vs = pass;
        sc.clear(0, 0, 0, 0);
        if (nv) CHECK(sc.draw(abi::PipePrim::kTriangles, nv));
        grab(b);
        sc.st = keep;
        clipped += nv != (prim == abi::PipePrim::kTriangles ? n : 3 * (n - 2));
        for (size_t i = 0; i < a.size(); i += 4)
            if (memcmp(&a[i], &b[i], 16) && ++bad <= 4)
                printf("  clip paths: draw %d pixel %zu,%zu: %.9g %.9g %.9g %g fallback %.9g %.9g %.9g %g\n", t, i / 4 % kW, i / 4 / kW,
                       a[i], a[i + 1], a[i + 2], a[i + 3], b[i], b[i + 1], b[i + 2], b[i + 3]);
    }
    ip::destroy(prog);
    CHECKM(bad == 0 && clipped > 100, "%d pixels differ, %d draws clipped", bad, clipped);
}

// Polygon modes LINE and POINT in the software pipe against the CPU geometry fallback re-rasterised as its lines and
// points: triangles on the 1/16 grid crossing the view volume and two clip distances, or of zero area inside (back faces,
// drawn in these modes), coverage bit for bit (GL 4.6 compatibility 13.7: the edges along every clip plane are drawn)
static void test_poly_mode_paths() {
    constexpr uint32_t kW = 256, kH = 128;
    Scene sc(kW, kH);
    pipe::Shader* vs = vs_pass(1, [](Module& m, uint32_t) {
        const uint32_t cd = m.output(Sem::kClipDist, 0), in = m.input(Sem::kGeneric, 2);
        m.emit(Op::kMov, odst(cd), isrc(in));
    });
    const Module& vm = *shaders.back()->m;
    ip::Program* prog = ip::create(vm);
    CHECK(prog);
    if (!prog) return;
    pipe::Shader* pass = vs_pass(1);
    sc.shaders(vs, fs_vary(0));
    sc.st.vs_ir = &vm;
    fb::fallback::Params fp;
    fp.mem = [](const pipe::Mem& m) -> const uint8_t* { return vram.data() + m.vram; };
    fp.cbuf = [](const pipe::CBuf&, uint32_t& bytes) -> const uint8_t* { return bytes = 0, nullptr; };
    fb::fallback::Output out;
    std::mt19937 rng(43);
    auto uni = [&](float lo, float hi) { return std::uniform_real_distribution<float>(lo, hi)(rng); };
    std::vector<float> a(kW * kH * 4), b(kW * kH * 4);
    auto grab = [&](std::vector<float>& c) {
        for (uint32_t y = 0; y < kH; ++y)
            for (uint32_t x = 0; x < kW; ++x) sc.c(x, y, &c[(y * kW + x) * 4]);
    };
    using M = abi::PipePolyMode;
    int bad = 0, flat = 0, clipped = 0;
    for (int t = 0; t < 300; ++t) {
        const uint32_t n = 6;
        std::vector<float> v;
        float xs[n], ys[n];
        for (uint32_t i = 0; i < n; ++i) {
            const float out = t % 4 ? 0.4f : 0.0f; // zero area unclipped: clipped vertices are no longer collinear
            xs[i] = std::round(uni(-out * kW, (1 + out) * kW) * 16) / 16, ys[i] = std::round(uni(-out * kH, (1 + out) * kH) * 16) / 16;
            if (t % 4 == 0 && i % 3 == 2) xs[i] = (xs[i - 2] + xs[i - 1]) * 0.5f, ys[i] = (ys[i - 2] + ys[i - 1]) * 0.5f; // zero area
            const float w = float(1u << (rng() % 3)) * 0.5f;
            v.insert(v.end(), {(xs[i] / (kW / 2) - 1) * w, (ys[i] / (kH / 2) - 1) * w, uni(-0.9f, 0.9f) * w, w});
            v.insert(v.end(), {1, 1, 1, 1});
            v.insert(v.end(), {uni(-0.5f, 1), uni(-0.5f, 1), 0, 0});
        }
        flat += t % 4 == 0;
        sc.verts(v, 3);
        sc.st.rs.clip_mask = t % 4 && t % 3 ? 0x3 : 0;
        sc.st.rs.poly_front = rng() % 2 ? M::kLine : M::kPoint;
        sc.st.rs.poly_back = rng() % 2 ? M::kLine : M::kPoint;
        sc.clear(0, 0, 0, 0);
        CHECK(sc.draw(abi::PipePrim::kTriangles, n));
        grab(a);
        pipe::Draw d;
        d.prim = abi::PipePrim::kTriangles, d.count = n;
        CHECK(fb::fallback::run(sc.st, d, prog, fp, out));
        const pipe::State keep = sc.st;
        sc.st.vb[0].mem = buf(out.words.data(), out.words.size() * 4), sc.st.vb[0].stride = out.stride * 4;
        sc.st.nattrib = 2, sc.st.rs.clip_mask = 0, sc.st.vs = pass;
        sc.st.rs.poly_front = sc.st.rs.poly_back = M::kFill;
        sc.clear(0, 0, 0, 0);
        for (const fb::fallback::Run& r : out.runs) {
            const abi::PipePrim rp = r.kind == fb::fallback::Kind::kLines ? abi::PipePrim::kLines
                                     : r.kind == fb::fallback::Kind::kPoints ? abi::PipePrim::kPoints : abi::PipePrim::kTriangles;
            CHECK(sc.draw(rp, r.count, r.first));
        }
        grab(b);
        sc.st = keep;
        for (uint32_t i = 0; i < n; ++i) clipped += xs[i] < 0 || xs[i] > kW || ys[i] < 0 || ys[i] > kH;
        for (size_t i = 0; i < a.size(); i += 4)
            if ((a[i + 3] != 0.0f) != (b[i + 3] != 0.0f) && ++bad <= 4)
                printf("  poly mode paths: draw %d pixel %zu,%zu: %g fallback %g\n", t, i / 4 % kW, i / 4 / kW, a[i + 3], b[i + 3]);
    }
    ip::destroy(prog);
    CHECKM(bad == 0 && clipped > 100 && flat > 50, "%d pixels differ, %d vertices outside, %d draws with zero area", bad, clipped, flat);
}

// geom_rules::grid_cut: the dash ends of every border of lines of all slopes and both directions on a grid of 4, 12 and
// 16 lie strictly between the two pixel centres around the border, on the grid, no farther from the grid than the
// border itself; the major axis pixels (line_span) of the pieces before and after the cut are those of the line
static void test_grid_cut() {
    std::mt19937 rng(91);
    auto uni = [&](float lo, float hi) { return std::uniform_real_distribution<float>(lo, hi)(rng); };
    namespace gr = geom_rules;
    int bad = 0, cuts = 0, moved = 0;
    for (int t = 0; t < 20000; ++t) {
        const uint32_t sub = t % 3 == 0 ? 4u : t % 3 == 1 ? 12u : 16u;
        // slopes |minor / major| <= 1: steep lines are the same with the axes swapped; exact 0, 1/2 and 1 too
        const float a0 = uni(-50, 300), len = uni(0.1f, 120) * (t & 1 ? 1.0f : -1.0f), a1 = uni(-50, 300);
        const float s = t % 7 == 0 ? 0.5f * float(t % 3) * (t & 2 ? 1.0f : -1.0f) : uni(-1, 1);
        const float b0 = a0 + len, b1 = a1 + len * s;
        const gr::LineSpan sp = gr::line_span(a0, b0);
        for (uint32_t i = 1; i < sp.count; ++i) {
            const int32_t k = sp.first + static_cast<int32_t>(i) * sp.step;
            const float border = static_cast<float>(sp.step > 0 ? k : k + 1), m = gr::grid_cut(border, a0, b0, a1, b1, sub);
            const float j = (m - border) * static_cast<float>(sub);
            auto off = [&](float x) {
                const float y = (a1 + (x - a0) * (b1 - a1) / (b0 - a0)) * static_cast<float>(sub);
                return std::fabs(y - std::nearbyint(y));
            };
            const gr::LineSpan p0 = gr::line_span(a0, m), p1 = gr::line_span(m, b0);
            const bool ok = m > border - 0.5f && m < border + 0.5f && std::fabs(j - std::nearbyint(j)) < 1e-3f && off(m) <= off(border) + 1e-3f &&
                            p0.count == i && p1.count == sp.count - i && p1.first == k;
            ++cuts, moved += m != border;
            if (!ok && ++bad <= 4)
                printf("  grid cut %u: %.9g,%.9g to %.9g,%.9g border %g: %.9g, pieces %u+%u of %u\n", sub, a0, a1, b0, b1, border, m, p0.count,
                       p1.count, sp.count);
        }
    }
    // the r300 rig's RV515 line: slope 1/2, borders half a step of 1/16 off the grid, a sixteenth away on it
    const float m = gr::grid_cut(242.0f, 242.3125f, 126.0625f, 121.875f, 63.75f, 16);
    CHECKM(bad == 0 && cuts > 100000 && moved * 2 > cuts && m == 241.9375f, "grid cuts: %d of %d wrong (%d moved off the border), slope 1/2 at %.9g",
           bad, cuts, moved, m);
}

// Line stipple in the software pipe against the CPU geometry fallback's dashes re-rasterised without it: strips, loops
// and polygon outlines with ends anywhere, so that the fragments of a segment are not its rounded length. sub: the
// stippled lines on a card's grid of sub per pixel (Raster::subpixel_bits), the dashes of Params::subpixels cut near the
// grid on the line between the snapped ends, which must light the same fragments with the same pattern bits
// Raster::snap_floor: vertices truncated onto the grid of subpixel_bits, toward -inf, instead of rounded. A rectangle
// from x = 10.57 (84.56 eighths) covers pixel column 10 with its left edge on 10.5 when truncated, not on 10.625
static void test_snap_floor() {
    namespace gr = geom_rules;
    CHECKM(gr::snap_floor(10.57f, 3) == 84 * 32 && gr::snap(10.57f, 3) == 85 * 32 && gr::snap_floor(-0.01f, 3) == -32 && gr::snap(-0.01f, 3) == 0 &&
               gr::snap_floor(9.999999f, 3) == 79 * 32 && gr::snap_floor(10.0f, 3) == 80 * 32,
           "snap_floor %d %d %d %d", gr::snap_floor(10.57f, 3), gr::snap_floor(-0.01f, 3), gr::snap_floor(9.999999f, 3), gr::snap_floor(10.0f, 3));
    // negative window coordinates (guard band, viewport partly off the target) floor away from zero, exact ones stay
    CHECKM(gr::snap_floor(-100.3f, 3) == -803 * 32 && gr::snap_floor(-2.0f, 3) == -16 * 32 && gr::snap_floor(-1000.99f, 4) == -16016 * 16 &&
               gr::snap(-100.3f, 3) == -802 * 32,
           "snap_floor negative %d %d %d", gr::snap_floor(-100.3f, 3), gr::snap_floor(-2.0f, 3), gr::snap_floor(-1000.99f, 4));
    constexpr uint32_t kW = 32, kH = 8;
    Scene sc(kW, kH, PipeFmt::kR32Float);
    sc.shaders(vs_pass(0), fs_const(1, 0, 0, 1));
    const float x0 = 10.57f / (kW / 2) - 1, x1 = 20.0f / (kW / 2) - 1;
    sc.verts({x0, -1, 0, 1, x1, -1, 0, 1, x0, 1, 0, 1, x1, -1, 0, 1, x1, 1, 0, 1, x0, 1, 0, 1}, 1);
    sc.st.rs.subpixel_bits = 3;
    bool col[2], next[2];
    for (const uint32_t fl : {0u, 1u}) {
        sc.st.rs.snap_floor = fl;
        sc.clear(0, 0, 0, 0);
        CHECK(sc.draw(abi::PipePrim::kTriangles, 6));
        float o[4], p[4];
        sc.c(10, 4, o), sc.c(11, 4, p);
        col[fl] = o[0] == 1, next[fl] = p[0] == 1;
    }
    sc.st.rs.subpixel_bits = 0, sc.st.rs.snap_floor = 0;
    CHECKM(!col[0] && col[1] && next[0] && next[1], "column 10 rounded %d truncated %d, column 11 %d %d", col[0], col[1], next[0], next[1]);
}

static void test_stipple_paths(uint32_t sub) {
    constexpr uint32_t kW = 256, kH = 128;
    Scene sc(kW, kH, PipeFmt::kR32Float);
    pipe::Shader* vs = vs_pass(0);
    const Module& vm = *shaders.back()->m;
    ip::Program* prog = ip::create(vm);
    CHECK(prog);
    if (!prog) return;
    sc.shaders(vs, fs_const(1, 0, 0, 1));
    sc.st.vs_ir = &vm;
    sc.st.blend[0].enable = true, sc.st.blend[0].dst_rgb = abi::PipeBlendFactor::kOne; // overlaps count
    fb::fallback::Params fp;
    fp.mem = [](const pipe::Mem& m) -> const uint8_t* { return vram.data() + m.vram; };
    fp.cbuf = [](const pipe::CBuf&, uint32_t& bytes) -> const uint8_t* { return bytes = 0, nullptr; };
    fp.subpixels = sub;
    sc.st.rs.subpixel_bits = sub ? static_cast<uint32_t>(__builtin_ctz(sub)) : 0u;
    fb::fallback::Output out;
    std::mt19937 rng(57);
    auto uni = [&](float lo, float hi) { return std::uniform_real_distribution<float>(lo, hi)(rng); };
    std::vector<float> a(kW * kH), b(kW * kH);
    auto grab = [&](std::vector<float>& c) {
        for (uint32_t y = 0; y < kH; ++y)
            for (uint32_t x = 0; x < kW; ++x) {
                float o[4];
                sc.c(x, y, o);
                c[y * kW + x] = o[0];
            }
    };
    int bad = 0, lit = 0, ties = 0;
    // the last: a line of slope 1/2 whose pixel borders are half a grid step off it (r300 rig, RV515 "line stipple")
    for (int t = 0; t <= 240; ++t) {
        const int kind = t == 240 ? 0 : t % 3;
        const abi::PipePrim prim = kind == 0 ? abi::PipePrim::kLineStrip : kind == 1 ? abi::PipePrim::kLineLoop : abi::PipePrim::kTriangles;
        const uint32_t n = t == 240 ? 2 : kind == 2 ? 6 : 7;
        std::vector<float> v;
        for (uint32_t i = 0; i < n; ++i) {
            // short segments too: ends 0.6 and 2.4 give one fragment, not two
            float xw = t % 2 ? uni(4, kW - 4) : std::floor(uni(4, 24)) + uni(0, 1), yw = uni(4, kH - 4);
            if (t == 240) xw = i ? 126.0625f : 242.3125f, yw = i ? 63.75f : 121.875f;
            v.insert(v.end(), {xw / (kW / 2) - 1, yw / (kH / 2) - 1, 0, 1});
        }
        sc.verts(v, 1);
        sc.st.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsLineStipple;
        sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kLine;
        sc.st.rs.line_factor = uint16_t(1 + rng() % 3), sc.st.rs.line_pattern = uint16_t(rng() | 1);
        if (t == 240) sc.st.rs.line_factor = 1, sc.st.rs.line_pattern = 0x5555;
        sc.clear(0, 0, 0, 0);
        CHECK(sc.draw(prim, n));
        grab(a);
        pipe::Draw d;
        d.prim = prim, d.count = n;
        CHECK(fb::fallback::run(sc.st, d, prog, fp, out));
        const pipe::State keep = sc.st;
        const uint32_t nv = out.stride ? uint32_t(out.words.size() / out.stride) : 0u;
        sc.st.vb[0].mem = buf(out.words.data(), out.words.size() * 4), sc.st.vb[0].stride = out.stride * 4;
        sc.st.rs.flags &= ~abi::kPipeRsLineStipple, sc.st.rs.subpixel_bits = 0; // the dashes as the fallback put them
        sc.clear(0, 0, 0, 0);
        for (const fb::fallback::Run& r : out.runs) {
            CHECK(r.kind == fb::fallback::Kind::kLines);
            CHECK(sc.draw(abi::PipePrim::kLines, r.count, r.first));
        }
        grab(b);
        sc.st = keep;
        (void)nv;
        // the dashes' cut points are snapped off the line: a fragment may move to the neighbour across the line
        auto swapped = [&](size_t i, size_t j) { return a[j] != b[j] && b[j] - a[j] == a[i] - b[i]; };
        for (size_t i = 0; i < a.size(); ++i) {
            lit += a[i] != 0.0f;
            if (a[i] == b[i]) continue;
            const size_t x = i % kW, y = i / kW;
            if ((x > 0 && swapped(i, i - 1)) || (x + 1 < kW && swapped(i, i + 1)) || (y > 0 && swapped(i, i - kW)) || (y + 1 < kH && swapped(i, i + kW))) {
                ++ties;
                continue;
            }
            if (++bad <= 4) printf("  stipple paths: draw %d pixel %zu,%zu: %g fallback %g\n", t, x, y, a[i], b[i]);
        }
    }
    // the span is what the rasteriser lights: single unstippled lines in all directions
    int miscount = 0;
    sc.st.rs.flags = abi::kPipeRsFrontCcw, sc.st.blend[0].enable = false, sc.st.rs.subpixel_bits = 0;
    for (int t = 0; t < 400; ++t) {
        const float x0 = uni(8, kW - 8), y0 = uni(8, kH - 8), len = t % 4 ? uni(0, 4) : uni(0, 60), ang = uni(0, 6.2832f);
        const float x1 = std::fmin(std::fmax(x0 + len * std::cos(ang), 1.0f), kW - 1.0f), y1 = std::fmin(std::fmax(y0 + len * std::sin(ang), 1.0f), kH - 1.0f);
        sc.verts({x0 / (kW / 2) - 1, y0 / (kH / 2) - 1, 0, 1, x1 / (kW / 2) - 1, y1 / (kH / 2) - 1, 0, 1}, 1);
        sc.clear(0, 0, 0, 0);
        CHECK(sc.draw(abi::PipePrim::kLines, 2));
        grab(a);
        uint32_t n = 0;
        for (float c : a) n += c != 0.0f;
        const bool ymajor = std::fabs(x1 - x0) < std::fabs(y1 - y0);
        const geom_rules::LineSpan sp = (x0 == x1 && y0 == y1) ? geom_rules::LineSpan{0, 1, 0} : ymajor ? geom_rules::line_span(y0, y1) : geom_rules::line_span(x0, x1);
        if (n != sp.count && ++miscount <= 4) printf("  line %.9g,%.9g to %.9g,%.9g: %u pixels, span %u\n", x0, y0, x1, y1, n, sp.count);
    }
    ip::destroy(prog);
    CHECKM(bad == 0 && ties * 200 < lit && lit > 5000 && miscount == 0, "grid %u: %d pixels differ of %d lit (%d minor axis ties), %d spans miscounted", sub, bad, lit,
           ties, miscount);
}

// Quads, quad strips and polygons: outlines without the split diagonals, one point per vertex, in both conventions
static void test_quad_prims(bool first) {
    Scene sc(64, 64, PipeFmt::kR32Float);
    if (first) sc.st.rs.flags |= abi::kPipeRsFlatFirst; // the split differs, the outline not
    sc.shaders(vs_pass(0), fs_const(1, 0, 0, 1));
    sc.st.blend[0].enable = true, sc.st.blend[0].dst_rgb = abi::PipeBlendFactor::kOne;
    auto P = [](std::vector<float>& v, float x, float y) { v.insert(v.end(), {x / 32 - 1, y / 32 - 1, 0, 1}); };
    auto count = [&](float& mx) {
        int n = 0;
        mx = 0;
        for (uint32_t y = 0; y < 64; ++y)
            for (uint32_t x = 0; x < 64; ++x) { float o[4]; sc.c(x, y, o); n += o[0] > 0; mx = std::max(mx, o[0]); }
        return n;
    };
    std::vector<float> q;
    P(q, 8.5f, 8.5f), P(q, 40.5f, 8.5f), P(q, 40.5f, 40.5f), P(q, 8.5f, 40.5f);
    sc.verts(q, 1);
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kLine;
    float mx = 0;
    for (abi::PipePrim p : {abi::PipePrim::kQuads, abi::PipePrim::kPolygon}) {
        sc.clear(0, 0, 0, 0);
        sc.draw(p, 4);
        float o[4];
        sc.c(24, 24, o); // the diagonal would cross the centre
        const int n = count(mx);
        CHECKM(n == 4 * 32 && o[0] == 0 && mx == 1, "prim %u outline %d pixels centre %g max %g", unsigned(p), n, o[0], mx);
    }
    sc.clear(0, 0, 0, 0);
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kPoint;
    sc.draw(abi::PipePrim::kQuads, 4);
    CHECK(count(mx) == 4 && mx == 1);
    // Quad strip of two quads: 7 boundary edges, the shared middle edge once
    std::vector<float> s;
    P(s, 8.5f, 8.5f), P(s, 8.5f, 40.5f), P(s, 24.5f, 8.5f), P(s, 24.5f, 40.5f), P(s, 40.5f, 8.5f), P(s, 40.5f, 40.5f);
    sc.verts(s, 1);
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kLine;
    sc.clear(0, 0, 0, 0);
    sc.draw(abi::PipePrim::kQuadStrip, 6);
    float o[4];
    sc.c(16, 24, o);
    const int n = count(mx);
    CHECKM(std::abs(n - 5 * 32) <= 2 && o[0] == 0 && mx == 2, "quad strip %d pixels max %g", n, mx); // middle edge from both quads
    // Edge flags: polygon with the verticals flagged off draws only the horizontals; points follow the flags
    sc.verts(q, 1);
    const uint8_t ef[4] = {1, 0, 1, 0};
    sc.st.edge.mem = buf(ef, 4), sc.st.edge.stride = 1, sc.st.edge.on = true;
    for (abi::PipePrim p : {abi::PipePrim::kPolygon, abi::PipePrim::kQuads}) {
        sc.clear(0, 0, 0, 0);
        sc.draw(p, 4);
        float l[4], b[4];
        sc.c(8, 24, l), sc.c(24, 8, b);
        CHECKM(count(mx) == 2 * 32 && l[0] == 0 && b[0] == 1, "edge flags prim %u", unsigned(p));
    }
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kPoint;
    sc.clear(0, 0, 0, 0);
    sc.draw(abi::PipePrim::kTriangles, 3);
    CHECK(count(mx) == 2); // vertices 0 and 2
    sc.st.edge.stride = 0; // one flag (1) for all vertices of a strip-free list
    sc.clear(0, 0, 0, 0);
    sc.draw(abi::PipePrim::kTriangles, 3);
    CHECK(count(mx) == 3);
    sc.st.edge = {};
    // Filled quad covers its area exactly once
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kFill;
    sc.verts(q, 1);
    sc.clear(0, 0, 0, 0);
    sc.draw(abi::PipePrim::kQuads, 4);
    CHECK(count(mx) == 32 * 32 && mx == 1);
}

// Flat shading of quads and quad strips: both halves of a quad take its first vertex, or its last (GL 3.2 table 2.12)
static void test_quad_provoking() {
    for (int first = 0; first < 2; ++first)
        for (abi::PipePrim p : {abi::PipePrim::kQuads, abi::PipePrim::kQuadStrip}) {
            Scene sc(64, 64);
            sc.shaders(vs_pass(1), fs_vary(0, Interp::kFlat));
            if (first) sc.st.rs.flags |= abi::kPipeRsFlatFirst;
            const bool strip = p == abi::PipePrim::kQuadStrip;
            std::vector<float> v;
            auto V = [&](float x, float y) {
                const float id = float(v.size() / 8);
                v.insert(v.end(), {x / 32 - 1, y / 32 - 1, 0, 1, id, 0, 0, 1});
            };
            // three quads side by side: strips share their vertical edges
            for (int q = 0; q < 3; ++q) {
                const float x0 = 4.0f + 19.0f * float(q), x1 = x0 + (strip ? 19.0f : 17.0f);
                if (strip) {
                    if (!q) V(x0, 8), V(x0, 56);
                    V(x1, 8), V(x1, 56);
                } else V(x0, 8), V(x1, 10), V(x1, 54), V(x0, 56);
            }
            sc.verts(v, 2);
            const uint32_t n = uint32_t(v.size() / 8);
            CHECK(sc.draw(p, n));
            int bad = 0, hit = 0;
            for (uint32_t y = 0; y < 64; ++y)
                for (uint32_t x = 0; x < 64; ++x) {
                    float o[4];
                    sc.c(x, y, o);
                    if (o[3] != 1) continue;
                    ++hit;
                    const int q = int(x - 4) / 19;
                    const float want = strip ? float(first ? 2 * q : 2 * q + 3) : float(first ? 4 * q : 4 * q + 3);
                    bad += o[0] != want && (strip || (x - 4) % 19 < 17);
                }
            CHECKM(bad == 0 && hit > 2000, "prim %u first %d: %d of %d pixels from another vertex", unsigned(p), first, bad, hit);
        }
}

// Indexed draws with restart, base vertex, instancing, divisors, attribute values, ids and OOB fetches
static void test_indexed_instanced() {
    Scene sc(64, 64);
    // VS: pos = in0.xy * 0.1 + in1 (per-instance offset); color = (in2 constant attribute, VertexId, InstanceId)
    auto vs = vs_custom([](Module& m) {
        const uint32_t p = m.input(Sem::kGeneric, 0), off = m.input(Sem::kGeneric, 1), cv = m.input(Sem::kGeneric, 2);
        const uint32_t vid = m.input(Sem::kVertexId), iid = m.input(Sem::kInstanceId);
        const uint32_t op = m.output(Sem::kPosition), oc = m.output(Sem::kGeneric, 0), t = m.temp();
        m.emit(Op::kMad, odst(op, 0x3), isrc(p), msrc(m.imm_f(0.1f, 0.1f, 0, 0)), isrc(off));
        m.emit(Op::kMov, odst(op, 0xc), msrc(m.imm_f(0, 0, 0, 1)));
        m.emit(Op::kMov, odst(oc, 0x1), isrc(cv, swz_rep(0)));
        m.emit(Op::kI2F, rdst(t, 0x1), isrc(vid, swz_rep(0)));
        m.emit(Op::kI2F, rdst(t, 0x2), isrc(iid, swz_rep(0)));
        m.emit(Op::kMov, odst(oc, 0x6), rsrc(t, swz(0, 0, 1, 1)));
        m.emit(Op::kMov, odst(oc, 0x8), msrc(m.imm_f(1, 1, 1, 1)));
    });
    sc.shaders(vs, fs_vary(0, Interp::kFlat));
    // 8 vertices of unit squares (2 per row); only xy used
    std::vector<float> pos;
    for (int i = 0; i < 8; ++i) pos.insert(pos.end(), {float(i & 1), float((i >> 1) & 1), 0, 1});
    const float offs[3][2] = {{-0.9f, -0.9f}, {0.1f, -0.9f}, {-0.9f, 0.1f}};
    std::vector<float> ov;
    for (auto& o : offs) ov.insert(ov.end(), {o[0], o[1], 0, 0});
    sc.st.vb[0].mem = buf(pos.data(), pos.size() * 4), sc.st.vb[0].stride = 16;
    sc.st.vb[1].mem = buf(ov.data(), ov.size() * 4), sc.st.vb[1].stride = 16, sc.st.vb[1].divisor = 1;
    sc.st.nattrib = 2;
    sc.st.attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0};
    sc.st.attrib[1] = {1, 1, PipeFmt::kR32G32B32A32Float, 0};
    sc.st.attrib_value[2][0] = f2u(0.75f);
    // Two quads per instance as strips separated by restart; second strip uses indices 4..7 via base_vertex trick
    const uint16_t idx[] = {0, 1, 2, 3, 0xffff, 0, 1, 2, 3};
    sc.st.ib.mem = buf(idx, sizeof idx), sc.st.ib.index_bytes = 2, sc.st.ib.restart = true, sc.st.ib.restart_index = 0xffff;
    pipe::Draw d;
    d.prim = abi::PipePrim::kTriangleStrip, d.indexed = true, d.count = 9, d.instances = 2, d.base_instance = 1, d.base_vertex = 0;
    sc.st.rs.flags |= abi::kPipeRsFlatFirst;
    CHECK(sw::sw_pipe_draw(vram.data(), vram.size(), sc.st, d));
    // Instance 0 uses offset[1] (base_instance), instance 1 offset[2]
    auto at = [&](float nx, float ny, float o[4]) { sc.c(uint32_t((nx + 1) * 32), uint32_t((ny + 1) * 32), o); };
    float o[4];
    at(0.15f, -0.85f, o);
    CHECKM(o[3] == 1 && o[0] == 0.75f && o[2] == 0.0f, "inst0 %g %g %g %g", o[0], o[1], o[2], o[3]);
    at(-0.85f, 0.15f, o);
    CHECKM(o[3] == 1 && o[2] == 1.0f, "inst1 %g %g %g %g", o[0], o[1], o[2], o[3]);
    at(-0.85f, -0.85f, o);
    CHECK(o[3] == 0); // offset[0] unused
    // VertexId includes base_vertex; out-of-range vertex fetch reads 0: base_vertex 6 -> vertices 6..9 (8, 9 OOB -> pos 0)
    sc.clear(0, 0, 0, 0);
    const uint16_t idx2[] = {0, 1, 2};
    sc.st.ib.mem = buf(idx2, sizeof idx2);
    d.prim = abi::PipePrim::kTriangles, d.count = 3, d.instances = 1, d.base_instance = 0, d.base_vertex = 5;
    sc.st.rs.flags &= ~abi::kPipeRsFlatFirst; // provoking = last vertex (id 7)
    CHECK(sw::sw_pipe_draw(vram.data(), vram.size(), sc.st, d));
    int n = 0;
    float last[4] = {};
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) { sc.c(x, y, o); if (o[3] == 1) ++n, memcpy(last, o, 16); }
    CHECKM(n > 0 && last[1] == 7.0f, "vid draw %d px, vid %g", n, last[1]);
    // OOB: vertices 6, 7, 8 -> 8 is outside the buffer and reads position (0,0,0,1)
    sc.clear(0, 0, 0, 0);
    d.base_vertex = 6;
    CHECK(sw::sw_pipe_draw(vram.data(), vram.size(), sc.st, d));
    // Triangle (0,1)*0.1+off, (1,1)*0.1+off, (0,0)+off with off = offset[0]
    n = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) { sc.c(x, y, o); n += o[3] == 1; }
    CHECK(n > 0);
    // 32-bit and 8-bit indices, large index with a post-transform cache across batch boundaries
    Scene sb(64, 64);
    sb.shaders(vs_pass(1), fs_vary(0));
    std::vector<float> grid;
    const int G = 40;
    for (int j = 0; j <= G; ++j)
        for (int i = 0; i <= G; ++i) grid.insert(grid.end(), {i * 2.0f / G - 1, j * 2.0f / G - 1, 0, 1, float(i), float(j), 0, 1});
    sb.verts(grid, 2);
    std::vector<uint32_t> ind;
    for (int j = 0; j < G; ++j)
        for (int i = 0; i < G; ++i) {
            const uint32_t a = j * (G + 1) + i;
            ind.insert(ind.end(), {a, a + 1, a + G + 1, a + 1, a + G + 2, a + G + 1});
        }
    sb.st.ib.mem = buf(ind.data(), ind.size() * 4), sb.st.ib.index_bytes = 4;
    pipe::Draw d2;
    d2.prim = abi::PipePrim::kTriangles, d2.indexed = true, d2.count = uint32_t(ind.size());
    CHECK(sw::sw_pipe_draw(vram.data(), vram.size(), sb.st, d2));
    int bad = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x) {
            float c[4];
            sb.c(x, y, c);
            if (c[3] != 1 || std::fabs(c[0] - (ndcx(x, 64) + 1) * G / 2) > 1e-3f) ++bad;
        }
    CHECKM(bad == 0, "indexed grid bad %d", bad);
    const uint8_t i8[] = {0, 1, uint8_t(G + 1), 0xff};
    sb.clear(0, 0, 0, 0);
    sb.st.ib.mem = buf(i8, 4), sb.st.ib.index_bytes = 1, sb.st.ib.restart = true, sb.st.ib.restart_index = 0xff;
    d2.count = 4;
    CHECK(sw::sw_pipe_draw(vram.data(), vram.size(), sb.st, d2));
    sb.c(0, 0, o);
    CHECK(o[3] == 1);
}

static void test_fragcoord_kill_derivs() {
    for (int lower = 0; lower < 2; ++lower) {
        Scene sc(32, 32);
        sc.st.rs.flags |= lower ? abi::kPipeRsFragCoordLowerLeft : 0;
        sc.shaders(vs_pass(0), fs_custom([](Module& m) {
            const uint32_t fc = m.input(Sem::kFragCoord), o = m.output(Sem::kColor, 0), t = m.temp();
            m.emit(Op::kSlt, rdst(t), isrc(fc, swz_rep(0)), msrc(m.imm_f(8, 8, 8, 8)));
            m.emit(Op::kKill, {}, rsrc(t));
            m.emit(Op::kMul, rdst(t), isrc(fc), isrc(fc));
            m.emit(Op::kDdx, odst(o, 0x1), rsrc(t, swz_rep(0)));
            m.emit(Op::kDdy, odst(o, 0x2), rsrc(t, swz_rep(1)));
            m.emit(Op::kMov, odst(o, 0x4), isrc(fc, swz_rep(1)));
            m.emit(Op::kMov, odst(o, 0x8), isrc(fc, swz_rep(3)));
        }));
        sc.verts({-2, -2, 0, 2, 6, -2, 0, 2, -2, 6, 0, 2}, 1);
        sc.draw(abi::PipePrim::kTriangles, 3);
        float o[4];
        sc.c(4, 4, o);
        CHECK(o[3] == 0);
        sc.c(10, 4, o);
        const float y = lower ? 32 - 4.5f : 4.5f;
        CHECKM(o[0] == 2 * 10.5f + 1 && o[1] == (lower ? -(2 * y - 1) : 2 * y + 1) && o[2] == y && o[3] == 0.5f,
               "lower %d: %g %g %g %g", lower, o[0], o[1], o[2], o[3]);
    }
}

// Graphics storage buffers (State::gfx_sbuf): VS reads near the end of an 80 KiB range and past it (0), FS its own
static void test_gfx_sbuf() {
    constexpr uint32_t kBytes = 80 * 1024;
    Scene sc(16, 16);
    std::vector<uint32_t> vbuf(kBytes / 4 + 16, 0x7f7f7f7f), fbuf(4);
    const float tail[4] = {1, 2, 3, 4}, frag[4] = {0.5f, 0.25f, 0.125f, 8};
    memcpy(&vbuf[kBytes / 4 - 4], tail, 16), memcpy(fbuf.data(), frag, 16);
    sc.st.gfx_sbuf[0][2] = buf(vbuf.data(), vbuf.size() * 4);
    sc.st.gfx_sbuf[0][2].size = kBytes; // the words after the range stay unread
    sc.st.gfx_sbuf[1][0] = buf(fbuf.data(), 16);
    pipe::Shader* vs = vs_custom([&](Module& m) {
        m.sbuf(2, false);
        const uint32_t pin = m.input(Sem::kGeneric, 0), t = m.temp(), u = m.temp();
        m.emit(Op::kMov, odst(m.output(Sem::kPosition)), isrc(pin));
        m.emit(Op::kLdG, rdst(t), msrc(m.imm_u(kBytes - 16, 0, 0, 0))).unit = 2;
        m.emit(Op::kLdG, rdst(u), msrc(m.imm_u(kBytes, 0, 0, 0))).unit = 2;
        m.emit(Op::kMov, odst(m.output(Sem::kGeneric, 0)), rsrc(t));
        m.emit(Op::kMov, odst(m.output(Sem::kGeneric, 1)), rsrc(u));
    });
    pipe::Shader* fs = fs_custom([](Module& m) {
        m.sbuf(0, false);
        const uint32_t t = m.temp(), o = m.output(Sem::kColor, 0);
        m.emit(Op::kLdG, rdst(t), msrc(m.imm_u(0, 0, 0, 0))).unit = 0;
        m.emit(Op::kAdd, rdst(t), rsrc(t), isrc(m.input(Sem::kGeneric, 0, Interp::kFlat)));
        m.emit(Op::kAdd, odst(o), rsrc(t), isrc(m.input(Sem::kGeneric, 1, Interp::kFlat)));
    });
    sc.shaders(vs, fs);
    sc.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    CHECK(sc.draw(abi::PipePrim::kTriangles, 3));
    float o[4];
    sc.c(8, 8, o);
    CHECKM(o[0] == 1.5f && o[1] == 2.25f && o[2] == 3.125f && o[3] == 12, "gfx sbuf %g %g %g %g", o[0], o[1], o[2], o[3]);
}

// Stores of fragment shaders: every covered pixel once, none of the pixels that only serve derivatives, whatever quads
// are shaded together and whichever lanes leave or discard
static void test_fragment_stores() {
    constexpr uint32_t kW = 64, kH = 64;
    const std::vector<float> tris = {-1, -1, 0, 1, 0.9f, -0.7f, 0, 1, -0.6f, 0.8f, 0, 1, 0.1f, 0.2f, 0, 1, 0.13f, 0.21f, 0, 1, 0.11f, 0.9f, 0, 1};
    for (uint32_t mode = 0; mode < 8; ++mode) {
        const bool derivs = mode & 1, kill = mode & 2, early = mode & 4;
        Scene sc(kW, kH, PipeFmt::kR32Float);
        const std::vector<uint32_t> zero(kW * kH * 2);
        const pipe::Mem sb = buf(zero.data(), kW * kH * 4), im = buf(zero.data(), kW * kH * 4), n = buf(zero.data(), 8);
        sc.st.gfx_sbuf[1][1] = sb, sc.st.gfx_sbuf[1][2] = n;
        pipe::Texture& t = sc.st.gfx_img[1][3].tex;
        t.mem = im, t.fmt = PipeFmt::kR32Uint, t.target = abi::PipeTexTarget::k2D, t.width = kW, t.height = kH, t.depth = t.levels = 1;
        sc.shaders(vs_pass(0), fs_custom([&](Module& m) {
            m.sbuf(1, true), m.sbuf(2, true), m.image(3, TexTarget::k2D, TexRet::kUint, true);
            m.early_depth = early;
            const uint32_t fc = m.input(Sem::kFragCoord), o = m.output(Sem::kColor, 0), p = m.temp(), a = m.temp(), r = m.temp(), one = m.imm_u(1, 1, 1, 1);
            m.emit(Op::kF2I, rdst(p), isrc(fc));
            m.emit(Op::kIMul, rdst(a, 1), rsrc(p, swz_rep(1)), msrc(m.imm_u(kW, kW, kW, kW)));
            m.emit(Op::kIAdd, rdst(a, 1), rsrc(a, swz_rep(0)), rsrc(p, swz_rep(0)));
            m.emit(Op::kShl, rdst(a, 2), rsrc(a, swz_rep(0)), msrc(m.imm_u(2, 2, 2, 2)));
            auto add = [&](uint32_t unit, Src at) {
                Inst& i = m.emit(Op::kAtomG, rdst(r, 1), at, msrc(one), msrc(one));
                i.unit = uint8_t(unit), i.atom = AtomOp::kAdd;
            };
            add(2, msrc(m.imm_u(0, 0, 0, 0)));
            if (kill) {
                m.emit(Op::kAnd, rdst(r, 2), rsrc(p, swz_rep(0)), msrc(m.imm_u(4, 4, 4, 4)));
                m.emit(Op::kKill, {}, rsrc(r, swz_rep(1)));
                m.emit(Op::kAnd, rdst(r, 2), rsrc(p, swz_rep(1)), msrc(one));
                m.emit(Op::kKill, {}, rsrc(r, swz_rep(1)));
            }
            add(1, rsrc(a, swz_rep(1)));
            Inst& i = m.emit(Op::kAtomImg, rdst(r, 1), rsrc(p), msrc(one), msrc(one));
            i.unit = 3, i.atom = AtomOp::kAdd, i.target = TexTarget::k2D;
            add(2, msrc(m.imm_u(4, 4, 4, 4)));
            if (derivs) m.emit(Op::kDdx, rdst(r, 4), isrc(fc, swz_rep(0)));
            m.emit(Op::kMov, odst(o), msrc(m.imm_f(1, 1, 1, 1)));
        }));
        sc.st.blend[0].enable = true, sc.st.blend[0].dst_rgb = abi::PipeBlendFactor::kOne;
        sc.verts(tris, 1);
        CHECK(sc.draw(abi::PipePrim::kTriangles, 6));
        const uint32_t* s = reinterpret_cast<const uint32_t*>(vram.data() + sb.vram);
        const uint32_t* g = reinterpret_cast<const uint32_t*>(vram.data() + im.vram);
        const uint32_t* c = reinterpret_cast<const uint32_t*>(vram.data() + n.vram);
        uint32_t bad = 0, drawn = 0;
        for (uint32_t y = 0; y < kH; ++y)
            for (uint32_t x = 0; x < kW; ++x) {
                float px[4];
                sc.c(x, y, px);
                const uint32_t want = uint32_t(px[0]);
                bad += s[y * kW + x] != want || g[y * kW + x] != want, drawn += want;
            }
        CHECKM(!bad && drawn > 400 && c[1] == drawn && (kill ? c[0] > drawn : c[0] == drawn), "mode %u: %u wrong, %u drawn, counted %u and %u", mode, bad, drawn, c[0], c[1]);
    }
}

// Runaway shaders: fragment lanes killed, vertices clipped; the draw still finishes
static void test_budget() {
    Scene sc(16, 16);
    auto spin = [](Module& m) {
        const uint32_t t = m.temp();
        m.emit(Op::kLoop);
        m.emit(Op::kAdd, rdst(t), rsrc(t), msrc(m.imm_f(1, 1, 1, 1)));
        m.emit(Op::kEndLoop);
    };
    sc.shaders(vs_pass(0), fs_custom([&](Module& m) {
        const uint32_t fc = m.input(Sem::kFragCoord), o = m.output(Sem::kColor, 0), t = m.temp();
        m.emit(Op::kMov, odst(o), msrc(m.imm_f(1, 1, 1, 1)));
        m.emit(Op::kSlt, rdst(t), isrc(fc, swz_rep(0)), msrc(m.imm_f(2, 2, 2, 2)));
        m.emit(Op::kIf, {}, rsrc(t));
        spin(m);
        m.emit(Op::kEndIf);
    }));
    sc.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    const auto t0 = std::chrono::steady_clock::now();
    sc.draw(abi::PipePrim::kTriangles, 3);
    float o[4];
    sc.c(0, 5, o);
    CHECK(o[3] == 0);
    sc.c(1, 5, o);
    CHECK(o[3] == 0);
    sc.c(2, 5, o); // same quad as killed lanes? x=2 starts the next quad
    CHECK(o[3] == 1);
    sc.c(9, 9, o);
    CHECK(o[3] == 1);
    sc.clear(0, 0, 0, 0);
    sc.shaders(vs_custom([&](Module& m) {
        const uint32_t p = m.input(Sem::kGeneric, 0);
        m.emit(Op::kMov, odst(m.output(Sem::kPosition)), isrc(p));
        spin(m);
    }), fs_const(1, 1, 1, 1));
    sc.draw(abi::PipePrim::kTriangles, 3);
    sc.c(5, 5, o);
    CHECK(o[3] == 0);
    printf("budget draws: %.1f ms\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
}

static void test_scissor_clear() {
    Scene sc(32, 32, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kZ24UnormS8Uint);
    sc.clear(0, 0, 1, 1, 0.25f, 7, 7 | abi::kPipeClearNoMasks);
    sc.st.scissor_en = true, sc.st.scissor = {4, 8, 10, 6};
    sc.st.blend[0].color_mask = 0x3; // R, G
    sc.st.ds.depth_write = false;     // depth clear masked
    sc.st.ds.front.writemask = 0x0f;
    sc.clear(1, 1, 0, 0, 0.75f, 0xf0);
    const uint8_t* p = px(sc.st.color[0], 5, 9);
    CHECK(p[0] == 255 && p[1] == 255 && p[2] == 255 && p[3] == 255);
    p = px(sc.st.color[0], 3, 9);
    CHECK(p[0] == 255 && p[1] == 0 && p[2] == 0);
    CHECK(std::fabs(rdz(sc.st.zs, 5, 9) - 0.25f) < 1e-6f && rds(sc.st.zs, 5, 9) == 0x00 && rds(sc.st.zs, 14, 9) == 7);
    pipe::Clear c;
    c.mask = abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks, c.depth = 0.5f, c.stencil = 3;
    sw::sw_pipe_clear(vram.data(), vram.size(), sc.st, c);
    CHECK(std::fabs(rdz(sc.st.zs, 5, 9) - 0.5f) < 1e-6f && rds(sc.st.zs, 5, 9) == 3 && rds(sc.st.zs, 2, 2) == 7);
    // Draw with scissor
    sc.st.scissor_en = true, sc.st.scissor = {10, 10, 5, 5};
    sc.st.blend[0].color_mask = 0xf;
    sc.shaders(vs_pass(0), fs_const(0, 1, 0, 1));
    sc.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    sc.draw(abi::PipePrim::kTriangles, 3);
    int n = 0;
    for (uint32_t y = 0; y < 32; ++y)
        for (uint32_t x = 0; x < 32; ++x) { p = px(sc.st.color[0], x, y); n += p[1] == 255 && p[0] == 0; }
    CHECK(n == 25);
    // Surfaces with a Mem range shorter than width x height: rows beyond it are untouched
    Scene sd(16, 16, PipeFmt::kR32Float);
    sd.st.color[0].mem.size = 16 * 4 * 5 + 8; // 5 full rows (+ a partial one)
    vram[sd.st.color[0].mem.vram + 16 * 4 * 5 + 8] = 0xab;
    sd.clear(1, 1, 1, 1);
    sd.shaders(vs_pass(0), fs_const(1, 0, 0, 1));
    sd.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    sd.draw(abi::PipePrim::kTriangles, 3);
    CHECK(vram[sd.st.color[0].mem.vram + 16 * 4 * 5 + 8] == 0xab);
}

// Viewport indices differ within a primitive: that of the provoking vertex counts, as if it were the only viewport
static void test_viewport_index() {
    const pipe::View v[3] = {{{0, 0, 64, 64, 0, 1}, true, {2, 2, 60, 61}}, {{32, 8, 24, 40, 0.5f, 1}, false, {}}, {{4, 60, 50, -30, 1, 0}, true, {0, 0, 40, 64}}};
    const std::vector<float> tv = {-1.5f, -1, 0, 1, 1, 0, 0, 1, /**/ 1, -0.75f, -3, 1.5f, 0, 1, 0, 1, /**/ -1, 1, 0.5f, 1, 0, 0, 1, 1, /**/ 3, 2, 0, 1.25f, 1, 1, 0, 1};
    auto index_vs = [](int add) {
        return vs_pass(1, [=](Module& m, uint32_t) {
            const uint32_t t = m.temp();
            m.emit(Op::kIAdd, rdst(t), swizzled(isrc(m.input(Sem::kVertexId)), swz(0, 0, 0, 0)), msrc(m.imm_u(add, 0, 0, 0)));
            m.emit(Op::kUMod, odst(m.output(Sem::kViewport), 1), rsrc(t), msrc(m.imm_u(4, 1, 1, 1))); // 3 is out of range
        });
    };
    for (int add = 0; add < 4; ++add)
        for (uint32_t first = 0; first < 2; ++first)
            for (abi::PipePrim prim : {abi::PipePrim::kTriangles, abi::PipePrim::kLines, abi::PipePrim::kPoints}) {
                const uint32_t n = prim == abi::PipePrim::kTriangles ? 3 : prim == abi::PipePrim::kLines ? 2 : 1;
                for (uint32_t at = 0; at + n <= 4; ++at) {
                    std::vector<uint8_t> got[2];
                    for (uint32_t ref = 0; ref < 2; ++ref) {
                        Scene sc(64, 64);
                        sc.verts(tv, 2);
                        if (first) sc.st.rs.flags |= abi::kPipeRsFlatFirst;
                        sc.st.rs.line_width = 3, sc.st.rs.point_size = 9;
                        const uint32_t want = (at + (first ? 0 : n - 1) + add) % 4;
                        sc.shaders(ref ? vs_pass(1) : index_vs(add), fs_custom([&](Module& m) {
                            const uint32_t o = m.output(Sem::kColor, 0), t = m.temp();
                            m.emit(Op::kMul, rdst(t), isrc(m.input(Sem::kFragCoord)), msrc(m.imm_f(1, 1, 1, 1)));
                            m.emit(Op::kAdd, odst(o), rsrc(t), isrc(m.input(Sem::kGeneric, 0)));
                            if (ref) m.emit(Op::kI2F, odst(o, 8), msrc(m.imm_u(0, 0, 0, want % 3)));
                            else m.emit(Op::kI2F, odst(o, 8), swizzled(isrc(m.input(Sem::kViewport, 0, Interp::kFlat)), swz(0, 0, 0, 0)));
                        }));
                        const pipe::View& r = v[ref ? want % 3 : 0];
                        sc.st.vp = r.vp, sc.st.scissor_en = r.scissor_en, sc.st.scissor = r.scissor;
                        if (!ref) sc.st.views = 3, sc.st.more_views[0] = v[1], sc.st.more_views[1] = v[2];
                        CHECK(sc.clear(0, 0, 0, 0) && sc.draw(prim, n, at));
                        got[ref].assign(px(sc.st.color[0], 0, 0), px(sc.st.color[0], 0, 63) + 64 * 16);
                    }
                    size_t set = 0;
                    for (uint8_t b : got[1]) set += b != 0;
                    CHECKM(got[0] == got[1], "prim %d at %u add %d first %u", int(prim), at, add, first);
                    if (got[0] != got[1]) for (size_t i = 0, k = 0; i < got[0].size() && k < 6; i += 4)
                        if (memcmp(&got[0][i], &got[1][i], 4)) { float a, b; memcpy(&a, &got[0][i], 4), memcpy(&b, &got[1][i], 4); printf("  %zu,%zu.%zu: %g %g\n", i / 16 % 64, i / 1024, i / 4 % 4, a, b); ++k; }
                    g_view_bytes += set;
                }
            }
    CHECK(g_view_bytes > 100000);
}

static void test_early_depth() {
    // An occluded FS that would spin until the budget must never run when early depth applies.
    Scene sc(32, 32, PipeFmt::kR32Float, PipeFmt::kZ16Unorm);
    sc.st.ds.depth_test = sc.st.ds.depth_write = true;
    sc.clear(0, 0, 0, 0, 0.0f);
    sc.shaders(vs_pass(0), fs_custom([](Module& m) {
        const uint32_t t = m.temp();
        m.emit(Op::kMov, odst(m.output(Sem::kColor, 0)), msrc(m.imm_f(1, 1, 1, 1)));
        m.emit(Op::kLoop);
        m.emit(Op::kAdd, rdst(t), rsrc(t), msrc(m.imm_f(1, 1, 1, 1)));
        m.emit(Op::kEndLoop);
    }));
    sc.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
    const double t0 = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    sc.draw(abi::PipePrim::kTriangles, 3);
    const double ms = 1e3 * (std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count() - t0);
    float o[4];
    sc.c(3, 3, o);
    CHECKM(o[0] == 0 && ms < 50, "early depth: %g, %.1f ms", o[0], ms);
}

// Occlusion counting: samples that pass depth/stencil and are not discarded, with masked colour and depth-only draws
static void test_samples_passed() {
    Scene sc(32, 32, PipeFmt::kR32Float, PipeFmt::kZ24UnormS8Uint);
    auto draw = [&](float z, uint64_t& n) {
        sc.verts({-1, -1, z, 1, 3, -1, z, 1, -1, 3, z, 1}, 1);
        pipe::Draw d;
        d.prim = abi::PipePrim::kTriangles, d.count = 3;
        return sw::sw_pipe_draw(vram.data(), vram.size(), sc.st, d, &n);
    };
    sc.shaders(vs_pass(0), fs_const(1, 0, 0, 1));
    sc.clear(0, 0, 0, 0, 0.5f, 0, 7 | abi::kPipeClearNoMasks);
    sc.st.ds.depth_test = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
    uint64_t front = 0, behind = 0;
    CHECK(draw(-0.5f, front) && draw(0.5f, behind));
    CHECKM(front == 32 * 32 && behind == 0, "depth: %llu %llu", (unsigned long long)front, (unsigned long long)behind);
    // Stencil failures do not count; colour masks and missing colour outputs do not matter
    sc.st.ds.stencil = true, sc.st.ds.front.func = sc.st.ds.back.func = abi::PipeCompare::kEqual;
    sc.st.ds.front.ref = sc.st.ds.back.ref = 1;
    uint64_t sfail = 0, masked = 0, nofs = 0, kill = 0;
    CHECK(draw(-0.5f, sfail));
    sc.st.ds.stencil = false, sc.st.blend[0].color_mask = 0, sc.st.ds.depth_test = false;
    CHECK(draw(0.5f, masked));
    sc.st.fs = nullptr;
    CHECK(draw(0.5f, nofs));
    sc.shaders(vs_pass(0), fs_custom([](Module& m) {
        const uint32_t fc = m.input(Sem::kFragCoord), t = m.temp();
        m.emit(Op::kMov, odst(m.output(Sem::kColor, 0)), msrc(m.imm_f(1, 1, 1, 1)));
        m.emit(Op::kSlt, rdst(t), isrc(fc, swz_rep(0)), msrc(m.imm_f(8, 8, 8, 8)));
        m.emit(Op::kKill, {}, rsrc(t));
    }));
    CHECK(draw(0.5f, kill));
    CHECKM(sfail == 0 && masked == 32 * 32 && nofs == 32 * 32 && kill == 24 * 32, "stencil %llu masked %llu no fs %llu kill %llu",
           (unsigned long long)sfail, (unsigned long long)masked, (unsigned long long)nofs, (unsigned long long)kill);
}

// A 32 x 32 RGBA float target of n samples, the planes one after the other
static void ms_target(Scene& sc, uint32_t n, PipeFmt f = PipeFmt::kR32G32B32A32Float) {
    pipe::Surface& s = sc.st.color[0];
    s = surf(f, 32, 32);
    s.samples = n, s.sample_stride = s.mem.size;
    s.mem = {s.mem.vram, s.mem.size * n};
    vmalloc(s.mem.size - s.sample_stride);
}
static std::vector<float> ms_plane(const Scene& sc, uint32_t i) {
    std::vector<float> v(32 * 32 * 4);
    const pipe::Surface p = pipe::sample_plane(sc.st.color[0], i);
    for (uint32_t y = 0; y < 32; ++y)
        for (uint32_t x = 0; x < 32; ++x) rd(p, x, y, &v[(y * 32 + x) * 4]);
    return v;
}

// Multisample rasterization of smooth lines and round points: GL ignores LINE_SMOOTH (GL 4.6 section 14.5.4, GL 2.1
// section 3.4.4) and covers the samples inside the point's circle (GL 2.1 section 3.3.3), alpha unchanged
static void test_ms_smooth() {
    auto P = [](float x, float y) { return std::vector<float>{x / 16 - 1, y / 16 - 1, 0, 1}; };
    const float(*pos)[2] = pipe::sample_positions(4);
    for (const bool msr : {true, false}) {
        Scene sc(32, 32);
        ms_target(sc, 4);
        sc.shaders(vs_pass(0), fs_const(1, 1, 1, 1));
        const uint32_t base = abi::kPipeRsFrontCcw | (msr ? abi::kPipeRsMultisample : 0u);
        std::vector<float> v = P(3.3f, 5.1f), w = P(28.6f, 17.9f);
        v.insert(v.end(), w.begin(), w.end());
        std::vector<float> planes[2][4];
        for (const bool smooth : {false, true}) {
            sc.clear(0, 0, 0, 0);
            sc.st.rs.flags = base | (smooth ? abi::kPipeRsLineSmooth : 0u);
            sc.st.rs.line_width = 2.6f;
            sc.verts(v, 1);
            CHECK(sc.draw(abi::PipePrim::kLines, 2));
            for (uint32_t i = 0; i < 4; ++i) planes[smooth][i] = ms_plane(sc, i);
        }
        uint32_t partial = 0, same = 1;
        for (uint32_t i = 0; i < 4; ++i) {
            same &= planes[0][i] == planes[1][i];
            for (uint32_t k = 3; k < planes[1][i].size(); k += 4) partial += planes[1][i][k] > 0 && planes[1][i][k] < 1;
        }
        CHECKM(msr ? same && !partial : partial > 0, "multisample %d: smooth line as others %u, partial alpha %u", msr, same, partial);
        // Round point of size 5.1 at (16.25, 15.625): the samples within 2.55 of the centre, smooth or not; a sprite
        // covers the square (GL 2.1 section 3.3.3)
        for (const uint32_t kind : {uint32_t(abi::kPipeRsPointSmooth), 0u, uint32_t(abi::kPipeRsPointSprite)}) {
            sc.clear(0, 0, 0, 0);
            sc.st.rs.flags = base | kind;
            sc.st.rs.point_size = 5.1f;
            sc.verts(P(16.25f, 15.625f), 1);
            CHECK(sc.draw(abi::PipePrim::kPoints, 1));
            uint32_t bad = 0, covered = 0;
            for (uint32_t i = 0; msr && i < 4; ++i) {
                const std::vector<float> p = ms_plane(sc, i);
                for (uint32_t y = 0; y < 32; ++y)
                    for (uint32_t x = 0; x < 32; ++x) {
                        const float dx = float(x) + pos[i][0] - 16.25f, dy = float(y) + pos[i][1] - 15.625f;
                        const bool in = kind == abi::kPipeRsPointSprite ? std::fabs(dx) < 2.55f && std::fabs(dy) < 2.55f
                                                                         : dx * dx + dy * dy <= 2.55f * 2.55f;
                        const float a = p[(y * 32 + x) * 4 + 3];
                        bad += a != (in ? 1.0f : 0.0f), covered += a == 1.0f;
                    }
            }
            CHECKM(!msr || (!bad && covered > 4 * 16), "multisampled point %#x: %u samples differ from its region, %u covered", kind, bad,
                   covered);
        }
    }
}

// Alpha to coverage takes the alpha after the antialiasing coverage (GL 4.6 sections 17.1, 17.3.1): sample s of a
// smooth line's pixel stays only where coverage >= (s + 0.5) / n
static void test_a2c_after_aa() {
    auto P = [](float x, float y) { return std::vector<float>{x / 16 - 1, y / 16 - 1, 0, 1}; };
    for (const uint32_t n : {1u, 4u}) {
        Scene sc(32, 32);
        if (n > 1) ms_target(sc, n);
        sc.shaders(vs_pass(0), fs_const(1, 1, 1, 1));
        sc.clear(0, 0, 0, 0);
        sc.st.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsLineSmooth;
        sc.st.rs.line_width = 1.7f;
        sc.st.ms.alpha_to_coverage = true;
        std::vector<float> v = P(2.2f, 4.9f), w = P(29.1f, 21.3f);
        v.insert(v.end(), w.begin(), w.end());
        sc.verts(v, 1);
        CHECK(sc.draw(abi::PipePrim::kLines, 2));
        uint32_t bad = 0, kept = 0;
        for (uint32_t i = 0; i < n; ++i) {
            const std::vector<float> p = n > 1 ? ms_plane(sc, i) : std::vector<float>();
            for (uint32_t k = 0; k < 32 * 32; ++k) {
                float o[4];
                if (n > 1) memcpy(o, &p[k * 4], 16);
                else sc.c(k % 32, k / 32, o);
                bad += o[3] > 0 && o[3] < (float(i) + 0.5f) / float(n), kept += o[3] > 0;
            }
        }
        CHECKM(!bad && kept > 20, "%u samples: %u kept below their alpha threshold, %u kept", n, bad, kept);
    }
}

// Without multisample rasterization sample shading has no effect (GL 4.6 section 14.3.1.1): the shader sees the pixel
// centre, sample 0 and only bit 0 of the sample mask (GL 4.6 section 15.2.2)
static void test_sample_shading_off() {
    for (const bool msr : {false, true}) {
        Scene sc(32, 32);
        ms_target(sc, 4, PipeFmt::kR32G32B32A32Uint);
        sc.shaders(vs_pass(0), fs_custom([](Module& m) {
            const uint32_t o = m.output(Sem::kColor, 0), fc = m.input(Sem::kFragCoord), t = m.temp();
            m.emit(Op::kMov, odst(o, 0x1), isrc(m.input(Sem::kSampleMask), swz_rep(0)));
            m.emit(Op::kMov, odst(o, 0x2), isrc(m.input(Sem::kSampleId), swz_rep(0)));
            m.emit(Op::kFract, rdst(t, 0x3), isrc(fc));
            m.emit(Op::kMul, rdst(t, 0x3), rsrc(t), msrc(m.imm_f(256, 256, 0, 0)));
            m.emit(Op::kF2U, odst(o, 0xc), rsrc(t, swz(0, 1, 0, 1)));
        }));
        sc.st.rs.flags = abi::kPipeRsFrontCcw | (msr ? abi::kPipeRsMultisample : 0u);
        sc.st.ms.min_shading = 1.0f;
        sc.verts({-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}, 1);
        CHECK(sc.draw(abi::PipePrim::kTriangles, 3));
        const float(*pos)[2] = pipe::sample_positions(4);
        uint32_t bad = 0;
        for (uint32_t i = 0; i < 4; ++i) {
            const pipe::Surface p = pipe::sample_plane(sc.st.color[0], i);
            uint32_t got[4];
            memcpy(got, px(p, 5, 9), 16);
            const uint32_t want[4] = {msr ? 1u << i : 1u, msr ? i : 0u, msr ? uint32_t(pos[i][0] * 256) : 128u, msr ? uint32_t(pos[i][1] * 256) : 128u};
            bad += memcmp(got, want, 16) != 0;
        }
        CHECKM(!bad, "multisample %d, sample shading: %u samples with other mask, id or position", msr, bad);
    }
}

// ---- texture sampling through the sampler interface (4 lanes)
struct TexEnv {
    pipe::TexBinding tb[pipe::kMaxUnits];
    std::unique_ptr<sw::TexStage> ts = std::make_unique<sw::TexStage>();
    void init() { sw::tex_stage_init(*ts, vram.data(), vram.size(), tb); }
    void sample(Op op, TexTarget tgt, const float c[4][4], float out[4][4], const float* s1 = nullptr, bool quad = false,
                TexRet ret = TexRet::kFloat, const float* ddx = nullptr, const float* ddy = nullptr, const int8_t* off = nullptr) {
        ip::Reg a{}, b{}, cc{}, r{};
        for (int k = 0; k < 4; ++k)
            for (int l = 0; l < 4; ++l) a.v[k][l] = f2u(c[l][k]);
        for (int l = 0; l < 4; ++l)
            for (int k = 0; k < 4; ++k) {
                if (s1) b.v[k][l] = f2u(s1[l]);
                if (ddx) b.v[k][l] = f2u(ddx[k]);
                if (ddy) cc.v[k][l] = f2u(ddy[k]);
            }
        ip::TexReq q{op, 0, tgt, ret, 0xf, quad, {&a, &b, &cc}, &r, off};
        sw::tex_sample(ts.get(), q);
        for (int k = 0; k < 4; ++k)
            for (int l = 0; l < 4; ++l) out[l][k] = bf(r.v[k][l]);
    }
};

static pipe::Texture mktex(PipeFmt f, abi::PipeTexTarget tgt, uint32_t w, uint32_t h, uint32_t d, uint32_t levels,
                           const std::function<void(uint32_t l, uint32_t layer, uint32_t x, uint32_t y, uint8_t* p)>& texel) {
    pipe::Texture t;
    t.fmt = f, t.target = tgt, t.width = w, t.height = h, t.depth = d, t.levels = levels;
    const uint64_t size = pipe::linear_size(f, tgt, w, h, d, levels);
    t.mem = {vmalloc(size), size};
    const uint32_t bpp = pipe::fmt_info(f).bytes;
    for (uint32_t l = 0; l < levels; ++l) {
        const uint32_t lw = std::max(1u, w >> l), lh = std::max(1u, h >> l), ld = tgt == abi::PipeTexTarget::k3D ? std::max(1u, d >> l) : d;
        for (uint32_t z = 0; z < ld; ++z) {
            uint8_t* base = vram.data() + t.mem.vram + pipe::linear_offset(t, l, z);
            if (pipe::fmt_info(f).compressed) { texel(l, z, 0, 0, base); continue; }
            for (uint32_t y = 0; y < lh; ++y)
                for (uint32_t x = 0; x < lw; ++x) texel(l, z, x, y, base + (uint64_t(y) * lw + x) * bpp);
        }
    }
    return t;
}

// A custom row pitch with padded rows (Texture::row_align): the level spans pitch * (h - 1) + row bytes
static void test_tex_custom_pitch() {
    for (const uint64_t size : {3000u, 3088u}) {
        vreset();
        TexEnv te;
        pipe::Texture& t = te.tb[0].tex;
        t.fmt = PipeFmt::kR8G8B8A8Unorm, t.target = abi::PipeTexTarget::k2D, t.width = t.height = 4, t.depth = t.levels = 1;
        t.row_align = 256, t.pitch = 1024, t.mem = {vmalloc(4096), size};
        for (uint32_t y = 0; y < 4; ++y) vram[t.mem.vram + y * 1024 + 12] = uint8_t(10 + y);
        pipe::Sampler& sp = te.tb[0].samp;
        sp.min = sp.mag = abi::PipeFilter::kNearest, sp.mip = abi::PipeMipFilter::kNone;
        te.init();
        float c[4][4] = {}, out[4][4];
        for (int l = 0; l < 4; ++l) c[l][0] = 3.5f / 4.0f, c[l][1] = (float(l) + 0.5f) / 4.0f;
        te.sample(Op::kTex, TexTarget::k2D, c, out);
        const sw::TexLevel& lv = te.ts->unit[0].lv[0];
        CHECKM(lv.ok == (size == 3088) && lv.pitch == 1024, "custom pitch %llu: ok %d pitch %u slice %llu", (unsigned long long)size, lv.ok,
               lv.pitch, (unsigned long long)lv.slice);
        if (size == 3088)
            for (int l = 0; l < 4; ++l) CHECKM(int(out[l][0] * 255.0f + 0.5f) == 10 + l, "custom pitch texel %d: %f", l, out[l][0]);
    }
}

// Texel offsets: added to the integer texel coordinates of each level (GL 4.6 equation 8.10)
static void test_tex_offsets() {
    vreset();
    TexEnv te;
    te.tb[0].tex = mktex(PipeFmt::kR32Float, abi::PipeTexTarget::k2D, 8, 8, 1, 2, [](uint32_t l, uint32_t, uint32_t x, uint32_t y, uint8_t* p) {
        const float v = float(x + 10 * y + 100 * l);
        memcpy(p, &v, 4);
    });
    pipe::Sampler& sp = te.tb[0].samp;
    sp.min = sp.mag = abi::PipeFilter::kNearest, sp.mip = abi::PipeMipFilter::kNearest;
    sp.wrap[0] = sp.wrap[1] = abi::PipeWrap::kRepeat;
    sp.min_lod = -1000.0f, sp.max_lod = 1000.0f;
    te.init();
    const int8_t offs[][3] = {{-8, 7, 0}, {3, -1, 0}, {7, -8, 0}, {0, 0, 0}};
    for (const auto& o : offs) {
        bool ok_l = true, ok_f = true, ok_lin = true;
        for (uint32_t lv = 0; lv < 2; ++lv) {
            const uint32_t n = 8 >> lv;
            float c[4][4], out[4][4], lod[4];
            for (int l = 0; l < 4; ++l) {
                c[l][0] = (float(l) + 0.5f) / float(n), c[l][1] = (float(3 - l) + 0.5f) / float(n), c[l][2] = c[l][3] = 0.0f;
                lod[l] = float(lv);
            }
            te.sample(Op::kTxl, TexTarget::k2D, c, out, lod, false, TexRet::kFloat, nullptr, nullptr, o);
            for (int l = 0; l < 4; ++l) {
                const int32_t x = ((l + o[0]) % int32_t(n) + int32_t(n)) % int32_t(n), y = ((3 - l + o[1]) % int32_t(n) + int32_t(n)) % int32_t(n);
                ok_l = ok_l && out[l][0] == float(x + 10 * y + 100 * int32_t(lv));
            }
            // Fetch: in-range texels only, others read zero
            float ic[4][4], fo[4][4], fl[4];
            for (int l = 0; l < 4; ++l) {
                const int32_t xi = 4 + l - 2, yi = 3;
                const uint32_t ux = uint32_t(xi), uy = uint32_t(yi);
                std::memcpy(&ic[l][0], &ux, 4), std::memcpy(&ic[l][1], &uy, 4), ic[l][2] = ic[l][3] = 0.0f;
                const uint32_t ul = lv;
                std::memcpy(&fl[l], &ul, 4);
            }
            {
                ip::Reg a{}, b{}, cc{}, r{};
                for (int l = 0; l < 4; ++l) {
                    for (int k = 0; k < 4; ++k) std::memcpy(&a.v[k][l], &ic[l][k], 4);
                    for (int k = 0; k < 4; ++k) std::memcpy(&b.v[k][l], &fl[l], 4);
                }
                ip::TexReq q{Op::kTxf, 0, TexTarget::k2D, TexRet::kFloat, 0xf, false, {&a, &b, &cc}, &r, o};
                sw::tex_sample(te.ts.get(), q);
                for (int l = 0; l < 4; ++l) fo[l][0] = bf(r.v[0][l]);
            }
            for (int l = 0; l < 4; ++l) {
                const int32_t x = 4 + l - 2 + o[0], y = 3 + o[1];
                const bool in = x >= 0 && y >= 0 && x < int32_t(n) && y < int32_t(n);
                ok_f = ok_f && fo[l][0] == (in ? float(x + 10 * y + 100 * int32_t(lv)) : 0.0f);
            }
            // Linear: an offset equals a coordinate shift by whole texels of the level sampled
            sp.min = sp.mag = abi::PipeFilter::kLinear;
            te.init();
            float sh[4][4], a2[4][4], b2[4][4];
            for (int l = 0; l < 4; ++l) {
                for (int k = 0; k < 4; ++k) sh[l][k] = c[l][k];
                c[l][0] += 0.3f / float(n), c[l][1] += 0.2f / float(n);
                sh[l][0] = c[l][0] + float(o[0]) / float(n), sh[l][1] = c[l][1] + float(o[1]) / float(n);
            }
            te.sample(Op::kTxl, TexTarget::k2D, c, a2, lod, false, TexRet::kFloat, nullptr, nullptr, o);
            te.sample(Op::kTxl, TexTarget::k2D, sh, b2, lod, false);
            for (int l = 0; l < 4; ++l) ok_lin = ok_lin && std::fabs(a2[l][0] - b2[l][0]) < 1e-3f;
            sp.min = sp.mag = abi::PipeFilter::kNearest;
            te.init();
        }
        CHECKM(ok_l && ok_f && ok_lin, "texel offsets (%d, %d): lod %d fetch %d linear %d", o[0], o[1], ok_l, ok_f, ok_lin);
    }
}

// Seamless cube filtering lowered for backends without it (shader::lower_gather_lodq with seam units): the
// lowered program reading the footprint's nearest texels on a second unit matches sw_tex's seamless filtering
static void test_seamless_cube_lowering() {
    vreset();
    std::mt19937 rng(77);
    auto uf = [&](float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); };
    const pipe::Texture col = mktex(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::kCube, 64, 64, 6, 7,
                                    [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* p) { for (int k = 0; k < 4; ++k) p[k] = uint8_t(rng()); });
    auto depth = [&](PipeFmt f) {
        return mktex(f, abi::PipeTexTarget::kCube, 16, 16, 6, 5, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* p) {
            const float v = uf(0.0f, 1.0f);
            if (f == PipeFmt::kZ32Float) memcpy(p, &v, 4);
            else { const uint16_t u = uint16_t(v * 65535.0f); memcpy(p, &u, 2); }
        });
    };
    const pipe::Texture dz16 = depth(PipeFmt::kZ16Unorm), dz32 = depth(PipeFmt::kZ32Float);
    // directions on a face near its edges and corners, the quad spread by (sx, sy) in face coordinates
    auto quad_dirs = [&](float spread, float d[4][4]) {
        for (;;) {
            const int f = int(rng() % 6);
            auto edge = [&] { return rng() % 3 ? (rng() & 1 ? 1.0f : -1.0f) * (1.0f - uf(0.0f, 0.08f)) : uf(-1.0f, 1.0f); };
            const float s0 = edge(), t0 = edge(), ex[2] = {spread * uf(0.2f, 1.0f), spread * uf(-0.3f, 0.3f)};
            const float ey[2] = {spread * uf(-0.3f, 0.3f), spread * uf(0.2f, 1.0f)};
            bool same = true;
            for (int l = 0; l < 4; ++l) {
                const float sc = s0 + (l & 1) * ex[0] + (l >> 1) * ey[0], tc = t0 + (l & 1) * ex[1] + (l >> 1) * ey[1];
                if (std::fabs(sc) >= 1.0f || std::fabs(tc) >= 1.0f) same = false;
                const float ma = f & 1 ? -1.0f : 1.0f;
                float* v = d[l];
                switch (f >> 1) { // a direction on face f with face coordinates (sc, tc), GL table 3.21 inverted
                case 0: v[0] = ma, v[1] = -tc, v[2] = -sc * ma; break;
                case 1: v[0] = sc, v[1] = ma, v[2] = tc * ma; break;
                default: v[0] = sc * ma, v[1] = -tc, v[2] = ma; break;
                }
                const float k = uf(0.5f, 3.0f);
                for (int c = 0; c < 3; ++c) v[c] *= l ? 1.0f : k;
                if (!l) for (int c = 0; c < 3; ++c) v[c] /= k;
                v[3] = uf(-0.2f, 1.2f);
            }
            if (same) return;
        }
    };
    struct Case {
        Op op;
        bool shadow;
        abi::PipeFilter min, mag;
        abi::PipeMipFilter mip;
    };
    using F = abi::PipeFilter;
    using M = abi::PipeMipFilter;
    const Case cases[] = {
        {Op::kTex, false, F::kLinear, F::kLinear, M::kLinear},   {Op::kTex, false, F::kLinear, F::kLinear, M::kNearest},
        {Op::kTex, false, F::kLinear, F::kLinear, M::kNone},     {Op::kTex, false, F::kNearest, F::kLinear, M::kNearest},
        {Op::kTex, false, F::kLinear, F::kNearest, M::kLinear},  {Op::kTxb, false, F::kLinear, F::kLinear, M::kLinear},
        {Op::kTxl, false, F::kLinear, F::kLinear, M::kLinear},   {Op::kTxl, false, F::kLinear, F::kLinear, M::kNearest},
        {Op::kTxd, false, F::kLinear, F::kLinear, M::kLinear},   {Op::kTex, true, F::kLinear, F::kLinear, M::kLinear},
        {Op::kTxl, true, F::kLinear, F::kLinear, M::kNearest},   {Op::kTxd, true, F::kLinear, F::kLinear, M::kNone},
    };
    const uint8_t swz[3][4] = {{0, 0, 0, 5}, {4, 4, 4, 0}, {0, 4, 4, 5}}; // depth modes luminance, alpha, red
    uint32_t n = 0, bad = 0, crossed = 0, loose_bad = 0, off_bad = 0;
    for (uint32_t ci = 0; ci < sizeof(cases) / sizeof(cases[0]); ++ci) {
        const Case& cs = cases[ci];
        const TexTarget tt = cs.shadow ? TexTarget::kShadowCube : TexTarget::kCube;
        Module a;
        a.stage = Stage::kFragment;
        const uint32_t in0 = a.input(Sem::kGeneric, 0), in1 = a.input(Sem::kGeneric, 1), in2 = a.input(Sem::kGeneric, 2);
        const uint32_t o = a.output(Sem::kColor, 0);
        a.sampler(0, tt);
        const uint8_t ns = op_info(cs.op).srcs;
        Inst& ti = a.emit(cs.op, odst(o), isrc(in0), ns > 1 ? isrc(in1) : Src{}, ns > 2 ? isrc(in2) : Src{});
        ti.unit = 0, ti.target = tt;
        const uint8_t gu[32] = {}, su[32] = {1};
        Module b;
        CHECK(lower_gather_lodq(a, gu, 0, b, su));
        const char* err = nullptr;
        CHECKM(validate(a, &err), "seamless module: %s", err ? err : "");
        CHECKM(validate(b, &err), "lowered seamless module: %s", err ? err : "");
        ip::Program* pa = ip::create(a);
        ip::Program* pb = ip::create(b);
        ip::Machine ma, mb;
        CHECK(pa && pb && ma.bind(pa) && mb.bind(pb));
        for (uint32_t trial = 0; trial < 300; ++trial) {
            TexEnv ref, low, faces;
            pipe::TexBinding tb;
            tb.tex = cs.shadow ? (trial & 1 ? dz16 : dz32) : col;
            if (cs.shadow) memcpy(tb.tex.swizzle, swz[trial % 3], 4);
            tb.tex.base_level = trial % 4 == 3 ? 1 : 0, tb.tex.max_level = trial % 5 == 4 ? 3 : 1000;
            tb.samp.min = cs.min, tb.samp.mag = cs.mag, tb.samp.mip = cs.mip;
            tb.samp.lod_bias = trial % 3 == 2 ? uf(-1.0f, 1.0f) : 0.0f;
            tb.samp.min_lod = trial % 7 == 6 ? 1.0f : -1000.0f, tb.samp.max_lod = trial % 6 == 5 ? 2.5f : 1000.0f;
            tb.samp.compare = cs.shadow ? uint32_t(1 + trial % 6) : abi::kPipeNone;
            tb.samp.cube_faces = false;
            ref.tb[0] = tb, low.tb[0] = tb;
            low.tb[1].tex = pipe::seam_texture(tb.tex, cs.shadow), low.tb[1].samp = pipe::seam_sampler(tb.samp);
            ref.init(), low.init();
            float par[kLodqVec4sPerUnit * 4];
            pipe::lodq_params(tb, par, true);
            // with the sampler keeping faces apart the lowered program samples as before
            const bool sep = trial % 10 == 9;
            pipe::TexBinding tf = tb;
            tf.samp.cube_faces = true;
            faces.tb[0] = tf, faces.tb[1] = low.tb[1];
            faces.init();
            float fpar[kLodqVec4sPerUnit * 4];
            pipe::lodq_params(tf, fpar, true);
            mb.set_cbuf(0, reinterpret_cast<const uint8_t*>(sep ? fpar : par), sizeof par);
            ma.set_tex(sw::tex_sample, sep ? faces.ts.get() : ref.ts.get());
            mb.set_tex(sw::tex_sample, sep ? faces.ts.get() : low.ts.get());
            float d[4][4];
            const float spread = std::exp2(uf(-12.0f, -1.0f));
            quad_dirs(spread, d);
            for (int l = 0; l < 4; ++l)
                for (int k = 0; k < 4; ++k) {
                    const float e = cs.op == Op::kTxd ? uf(-1.0f, 1.0f) * std::exp2(uf(-9.0f, 0.0f)) : uf(-1.0f, 4.0f);
                    const float e2 = uf(-1.0f, 1.0f) * std::exp2(uf(-9.0f, 0.0f));
                    for (ip::Machine* m : {&ma, &mb}) {
                        m->in(in0)->v[k][l] = f2u(d[l][k]), m->in(in1)->v[k][l] = f2u(e), m->in(in2)->v[k][l] = f2u(e2);
                    }
                }
            CHECK(ma.run(0xf, true) == 0xf && mb.run(0xf, true) == 0xf);
            // implicit derivatives: sw_tex takes the LOD of the quad from lane 0, the program per lane
            const bool per_lane = cs.op == Op::kTxl || cs.op == Op::kTxd;
            for (int l = 0; l < 4; ++l) {
                float dm = 0;
                for (int k = 0; k < 4; ++k) dm = std::fmax(dm, std::fabs(bf(ma.out(o)->v[k][l]) - bf(mb.out(o)->v[k][l])));
                ++n;
                if (sep) off_bad += dm > 1e-4f;
                else if (per_lane || l == 0) {
                    if (dm > 1e-4f && bad < 8)
                        printf("seamless %u trial %u lane %d: diff %g ref %g low %g dir %g %g %g\n", ci, trial, l, dm, bf(ma.out(o)->v[0][l]),
                               bf(mb.out(o)->v[0][l]), d[l][0], d[l][1], d[l][2]);
                    bad += dm > 1e-4f;
                } else {
                    loose_bad += dm > 0.25f;
                }
            }
            // footprints across an edge: the per-face result differs
            if (!sep) {
                float fo[4][4], c4[4][4];
                for (int l = 0; l < 4; ++l)
                    for (int k = 0; k < 4; ++k) c4[l][k] = d[l][k];
                float lod[4];
                for (int l = 0; l < 4; ++l) lod[l] = bf(ma.in(in1)->v[0][l]);
                faces.sample(Op::kTxl, tt, c4, fo, lod);
                if (cs.op == Op::kTxl)
                    for (int l = 0; l < 4; ++l) crossed += std::fabs(fo[l][0] - bf(ma.out(o)->v[0][l])) > 1e-3f;
            }
        }
        ip::destroy(pa), ip::destroy(pb);
    }
    printf("seamless cube lowering: %u lanes, %u across edges, %u loose\n", n, crossed, loose_bad);
    CHECKM(bad == 0 && off_bad == 0 && loose_bad < n / 50 && crossed > 50, "seamless cube lowering: %u of %u differ (%u per face, %u loose), %u across edges",
           bad, n, off_bad, loose_bad, crossed);
}

static void test_textures() {
    vreset();
    TexEnv te;
    // 4x4 R32F texture, value = x + 10 y
    te.tb[0].tex = mktex(PipeFmt::kR32Float, abi::PipeTexTarget::k2D, 4, 4, 1, 1, [](uint32_t, uint32_t, uint32_t x, uint32_t y, uint8_t* p) {
        const float v = float(x + 10 * y);
        memcpy(p, &v, 4);
    });
    te.tb[0].samp.min = te.tb[0].samp.mag = abi::PipeFilter::kNearest;
    te.tb[0].samp.mip = abi::PipeMipFilter::kNone;
    const float border[4] = {7, 8, 9, 10};
    memcpy(te.tb[0].samp.border, border, 16);
    struct W { abi::PipeWrap w; float s[4]; float e[4]; };
    // s in texel units / 4; t = 0.125 (row 0)
    const W wraps[] = {
        {abi::PipeWrap::kRepeat, {-0.125f, 1.125f, 2.375f, -1.875f}, {3, 0, 1, 0}},
        {abi::PipeWrap::kMirroredRepeat, {-0.125f, 1.125f, 1.875f, -1.125f}, {0, 3, 0, 3}},
        {abi::PipeWrap::kClampToEdge, {-0.125f, 1.125f, 0.6f, 5.0f}, {0, 3, 2, 3}},
        {abi::PipeWrap::kClampToBorder, {-0.125f, 1.125f, 0.6f, 0.99f}, {7, 7, 2, 3}},
        {abi::PipeWrap::kMirrorClampToEdge, {-0.125f, -0.375f, -5.0f, 1.5f}, {0, 1, 3, 3}},
    };
    for (const W& w : wraps) {
        te.tb[0].samp.wrap[0] = te.tb[0].samp.wrap[1] = w.w;
        te.init();
        float c[4][4], o[4][4];
        for (int l = 0; l < 4; ++l) c[l][0] = w.s[l], c[l][1] = 0.125f, c[l][2] = c[l][3] = 0;
        te.sample(Op::kTxl, TexTarget::k2D, c, o, std::vector<float>(4, 0.0f).data());
        for (int l = 0; l < 4; ++l) CHECKM(o[l][0] == w.e[l], "wrap %u lane %d: %g expect %g", unsigned(w.w), l, o[l][0], w.e[l]);
    }
    // Bilinear: center between texels (1,1),(2,1),(1,2),(2,2) -> 16.5; border blend with clamp to border
    te.tb[0].samp.wrap[0] = te.tb[0].samp.wrap[1] = abi::PipeWrap::kClampToEdge;
    te.tb[0].samp.min = te.tb[0].samp.mag = abi::PipeFilter::kLinear;
    te.init();
    {
        float c[4][4] = {{0.5f, 0.5f}, {0.375f, 0.375f}, {0.0f, 0.125f}, {0.4375f, 0.5f}}, o[4][4];
        te.sample(Op::kTxl, TexTarget::k2D, c, o, std::vector<float>(4, 0.0f).data());
        CHECK(std::fabs(o[0][0] - 16.5f) < 1e-5f && std::fabs(o[1][0] - 11.0f) < 1e-5f && std::fabs(o[2][0] - 0.0f) < 1e-5f &&
              std::fabs(o[3][0] - 16.25f) < 1e-5f);
        CHECK(o[0][1] == 0 && o[0][3] == 1); // R32F: (r, 0, 0, 1)
    }
    // Swizzle with 0/1 selectors
    te.tb[0].tex.swizzle[0] = abi::kPipeSwz1, te.tb[0].tex.swizzle[1] = abi::kPipeSwzR, te.tb[0].tex.swizzle[2] = abi::kPipeSwz0, te.tb[0].tex.swizzle[3] = abi::kPipeSwzR;
    te.init();
    {
        float c[4][4] = {{0.125f, 0.375f}}, o[4][4];
        te.sample(Op::kTxl, TexTarget::k2D, c, o, std::vector<float>(4, 0.0f).data());
        CHECK(o[0][0] == 1 && o[0][1] == 10 && o[0][2] == 0 && o[0][3] == 10);
    }
    // Mipmaps: 8x8 RGBA8 with level value encoded in red (level l = 50 l / 255)
    auto mip = mktex(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k2D, 8, 8, 1, 4, [](uint32_t l, uint32_t, uint32_t, uint32_t, uint8_t* p) {
        p[0] = uint8_t(50 * l), p[1] = 0, p[2] = 0, p[3] = 255;
    });
    te.tb[0].tex = mip;
    pipe::Sampler& sm = te.tb[0].samp;
    sm.min = sm.mag = abi::PipeFilter::kNearest, sm.mip = abi::PipeMipFilter::kNearest;
    te.init();
    auto lvl = [&](Op op, const float* lod, bool quad, float scale) {
        float c[4][4] = {{0.5f, 0.5f}, {0.5f + scale / 8, 0.5f}, {0.5f, 0.5f + scale / 8}, {0.5f + scale / 8, 0.5f + scale / 8}}, o[4][4];
        te.sample(op, TexTarget::k2D, c, o, lod, quad);
        return o[0][0] * 255 / 50;
    };
    const float l0[4] = {0, 0, 0, 0}, l13[4] = {1.3f, 1.3f, 1.3f, 1.3f}, l17[4] = {1.7f, 1.7f, 1.7f, 1.7f}, l9[4] = {9, 9, 9, 9};
    CHECK(std::fabs(lvl(Op::kTxl, l0, false, 0) - 0) < 1e-4f && std::fabs(lvl(Op::kTxl, l13, false, 0) - 1) < 1e-4f &&
          std::fabs(lvl(Op::kTxl, l17, false, 0) - 2) < 1e-4f && std::fabs(lvl(Op::kTxl, l9, false, 0) - 3) < 1e-4f);
    // Implicit: derivative of 4 texels per pixel -> lod 2; bias +1 -> 3; min_lod / max_lod / base / max level clamps
    CHECK(std::fabs(lvl(Op::kTex, nullptr, true, 4) - 2) < 1e-4f);
    CHECK(std::fabs(lvl(Op::kTxb, (const float[4]){1, 1, 1, 1}, true, 4) - 3) < 1e-4f);
    CHECK(std::fabs(lvl(Op::kTex, nullptr, true, 1) - 0) < 1e-4f);
    sm.max_lod = 1;
    te.init();
    CHECK(std::fabs(lvl(Op::kTex, nullptr, true, 4) - 1) < 1e-4f);
    sm.max_lod = 1000, sm.min_lod = 2.2f;
    te.init();
    CHECK(std::fabs(lvl(Op::kTex, nullptr, true, 1) - 2) < 1e-4f);
    sm.min_lod = -1000, sm.lod_bias = 1;
    te.init();
    CHECK(std::fabs(lvl(Op::kTxl, l0, false, 0) - 1) < 1e-4f);
    sm.lod_bias = 0;
    te.tb[0].tex.base_level = 1, te.tb[0].tex.max_level = 2;
    te.init();
    CHECK(std::fabs(lvl(Op::kTxl, l0, false, 0) - 1) < 1e-4f && std::fabs(lvl(Op::kTxl, l9, false, 0) - 2) < 1e-4f);
    te.tb[0].tex.base_level = 0, te.tb[0].tex.max_level = 1000;
    sm.mip = abi::PipeMipFilter::kLinear;
    te.init();
    CHECK(std::fabs(lvl(Op::kTxl, l13, false, 0) - 1.3f) < 2e-2f);
    sm.mip = abi::PipeMipFilter::kNone;
    te.init();
    CHECK(std::fabs(lvl(Op::kTxl, l17, false, 0) - 0) < 1e-4f);
    // Gradients (TXD): ddx = 2 texels -> lod 1
    sm.mip = abi::PipeMipFilter::kNearest;
    te.init();
    {
        float c[4][4] = {{0.5f, 0.5f}, {0.5f, 0.5f}, {0.5f, 0.5f}, {0.5f, 0.5f}}, o[4][4];
        const float dx[4] = {2.0f / 8, 0, 0, 0}, dy[4] = {0, 0.5f / 8, 0, 0};
        te.sample(Op::kTxd, TexTarget::k2D, c, o, nullptr, false, TexRet::kFloat, dx, dy);
        CHECK(std::fabs(o[0][0] * 255 / 50 - 1) < 1e-4f);
    }
    // Txs / Txf with integer results
    {
        float c[4][4] = {}, o[4][4];
        uint32_t lods[4] = {0, 1, 3, 7};
        for (int l = 0; l < 4; ++l) memcpy(&c[l][0], &lods[l], 4);
        te.sample(Op::kTxs, TexTarget::k2D, c, o);
        uint32_t r[4][4];
        memcpy(r, o, sizeof r);
        CHECK(r[0][0] == 8 && r[0][1] == 8 && r[0][3] == 4 && r[1][0] == 4 && r[2][0] == 1 && r[3][0] == 0 && r[3][3] == 0);
        uint32_t xy[4][2] = {{1, 1}, {7, 7}, {8, 0}, {0, 0}};
        for (int l = 0; l < 4; ++l) memcpy(&c[l][0], xy[l], 8);
        float lodf[4];
        uint32_t lv[4] = {0, 0, 0, 2};
        memcpy(lodf, lv, 16);
        te.sample(Op::kTxf, TexTarget::k2D, c, o, lodf);
        CHECK(o[0][3] == 1 && o[1][3] == 1 && o[2][3] == 0 && std::fabs(o[3][0] * 255 - 100) < 1e-3f);
        te.sample(Op::kTxf, TexTarget::k2D, c, o, lodf, false, TexRet::kInt);
        memcpy(r, o, sizeof r);
        CHECK(r[0][3] == 1 && r[2][3] == 0);
    }
    // Shadow compare on a Z16 texture: depth = x / 3, LessEqual; PCF with linear filtering
    {
        TexEnv ts;
        ts.tb[0].tex = mktex(PipeFmt::kZ16Unorm, abi::PipeTexTarget::k2D, 4, 1, 1, 1, [](uint32_t, uint32_t, uint32_t x, uint32_t, uint8_t* p) {
            const uint16_t v = uint16_t(x * 65535 / 3);
            memcpy(p, &v, 2);
        });
        ts.tb[0].samp.compare = uint32_t(abi::PipeCompare::kLessEqual);
        ts.tb[0].samp.min = ts.tb[0].samp.mag = abi::PipeFilter::kNearest, ts.tb[0].samp.mip = abi::PipeMipFilter::kNone;
        ts.tb[0].samp.wrap[0] = abi::PipeWrap::kClampToEdge;
        ts.init();
        float c[4][4] = {{0.125f, 0.5f, 0.2f}, {0.375f, 0.5f, 0.2f}, {0.625f, 0.5f, 0.9f}, {0.875f, 0.5f, 2.0f}}, o[4][4];
        ts.sample(Op::kTex, TexTarget::kShadow2D, c, o);
        CHECK(o[0][0] == 0 && o[1][0] == 1 && o[2][0] == 0 && o[3][0] == 1 && o[0][3] == 1);
        ts.tb[0].samp.min = ts.tb[0].samp.mag = abi::PipeFilter::kLinear;
        ts.init();
        float c2[4][4] = {{0.25f, 0.5f, 0.2f}};
        ts.sample(Op::kTxl, TexTarget::kShadow2D, c2, o, std::vector<float>(4, 0).data());
        CHECK(std::fabs(o[0][0] - 0.5f) < 1e-6f);
        // Depth texture without compare reads (d, 0, 0, 1)
        ts.tb[0].samp.compare = abi::kPipeNone, ts.tb[0].samp.min = ts.tb[0].samp.mag = abi::PipeFilter::kNearest;
        ts.init();
        ts.sample(Op::kTex, TexTarget::k2D, c, o);
        CHECK(std::fabs(o[1][0] - 1 / 3.f) < 1e-4f && o[1][1] == 0 && o[1][3] == 1);
    }
    // Cube map: face index in red; directions along each axis
    {
        TexEnv tc;
        tc.tb[0].tex = mktex(PipeFmt::kR8Unorm, abi::PipeTexTarget::kCube, 2, 2, 6, 1, [](uint32_t, uint32_t f, uint32_t x, uint32_t y, uint8_t* p) {
            p[0] = uint8_t(f * 40 + x * 10 + y * 20);
        });
        tc.tb[0].samp.min = tc.tb[0].samp.mag = abi::PipeFilter::kNearest, tc.tb[0].samp.mip = abi::PipeMipFilter::kNone;
        tc.init();
        const float dirs[6][3] = {{1, 0.1f, 0.2f}, {-1, 0.1f, 0.2f}, {0.1f, 1, 0.2f}, {0.1f, -1, 0.2f}, {0.1f, 0.2f, 1}, {0.1f, 0.2f, -1}};
        // expected texel (x, y) per face from the GL major axis table
        const int ex[6][2] = {{0, 0}, {1, 0}, {1, 1}, {1, 0}, {1, 0}, {0, 0}};
        for (int fc = 0; fc < 6; fc += 4) {
            float c[4][4], o[4][4];
            for (int l = 0; l < 4; ++l)
                for (int k = 0; k < 3; ++k) c[l][k] = dirs[std::min(fc + l, 5)][k], c[l][3] = 0;
            tc.sample(Op::kTex, TexTarget::kCube, c, o);
            for (int l = 0; l < 4 && fc + l < 6; ++l) {
                const int f = fc + l;
                const float e = (f * 40 + ex[f][0] * 10 + ex[f][1] * 20) / 255.f;
                CHECKM(std::fabs(o[l][0] - e) < 1e-6f, "cube face %d: %g expect %g", f, o[l][0] * 255, e * 255);
            }
        }
    }
    // 3D texture trilinear, 2D array layer selection with clamping, 1D, rect
    {
        TexEnv t3;
        t3.tb[0].tex = mktex(PipeFmt::kR32Float, abi::PipeTexTarget::k3D, 2, 2, 2, 1, [](uint32_t, uint32_t z, uint32_t x, uint32_t y, uint8_t* p) {
            const float v = float(x + 2 * y + 4 * z);
            memcpy(p, &v, 4);
        });
        t3.tb[0].samp.mip = abi::PipeMipFilter::kNone, t3.tb[0].samp.min = abi::PipeFilter::kLinear;
        t3.tb[0].samp.wrap[0] = t3.tb[0].samp.wrap[1] = t3.tb[0].samp.wrap[2] = abi::PipeWrap::kClampToEdge;
        t3.init();
        float c[4][4] = {{0.5f, 0.5f, 0.5f}, {0.25f, 0.25f, 0.75f}}, o[4][4];
        t3.sample(Op::kTex, TexTarget::k3D, c, o);
        CHECK(std::fabs(o[0][0] - 3.5f) < 1e-5f && std::fabs(o[1][0] - 4.0f) < 1e-5f);
        TexEnv ta;
        ta.tb[0].tex = mktex(PipeFmt::kR32Float, abi::PipeTexTarget::k2DArray, 2, 2, 3, 1, [](uint32_t, uint32_t z, uint32_t x, uint32_t, uint8_t* p) {
            const float v = float(100 * z + x);
            memcpy(p, &v, 4);
        });
        ta.tb[0].samp.min = ta.tb[0].samp.mag = abi::PipeFilter::kNearest, ta.tb[0].samp.mip = abi::PipeMipFilter::kNone;
        ta.init();
        float ca[4][4] = {{0.75f, 0.25f, 1.4f}, {0.25f, 0.25f, 1.6f}, {0.25f, 0.25f, -3}, {0.25f, 0.25f, 9}};
        ta.sample(Op::kTex, TexTarget::k2DArray, ca, o);
        CHECK(o[0][0] == 101 && o[1][0] == 200 && o[2][0] == 0 && o[3][0] == 200);
        TexEnv tr;
        tr.tb[0].tex = mktex(PipeFmt::kR32Float, abi::PipeTexTarget::kRect, 5, 3, 1, 1, [](uint32_t, uint32_t, uint32_t x, uint32_t y, uint8_t* p) {
            const float v = float(x + 10 * y);
            memcpy(p, &v, 4);
        });
        tr.tb[0].samp.min = tr.tb[0].samp.mag = abi::PipeFilter::kNearest, tr.tb[0].samp.mip = abi::PipeMipFilter::kNone;
        tr.tb[0].samp.wrap[0] = tr.tb[0].samp.wrap[1] = abi::PipeWrap::kClampToEdge;
        tr.init();
        float cr[4][4] = {{4.5f, 2.5f}, {0.2f, 1.9f}, {7, 0}, {2.5f, 0.5f}};
        tr.sample(Op::kTex, TexTarget::kRect, cr, o);
        CHECK(o[0][0] == 24 && o[1][0] == 10 && o[2][0] == 4 && o[3][0] == 2);
        TexEnv t1;
        t1.tb[0].tex = mktex(PipeFmt::kR8G8Unorm, abi::PipeTexTarget::k1D, 4, 1, 1, 1, [](uint32_t, uint32_t, uint32_t x, uint32_t, uint8_t* p) {
            p[0] = uint8_t(x * 60), p[1] = 255;
        });
        t1.tb[0].samp.min = t1.tb[0].samp.mag = abi::PipeFilter::kNearest, t1.tb[0].samp.mip = abi::PipeMipFilter::kNone;
        t1.init();
        float c1[4][4] = {{0.6f, 99}, {0.1f}, {0.9f}, {-0.1f}};
        t1.sample(Op::kTxp, TexTarget::k1D, (const float[4][4]){{0.6f, 99, 0, 2}, {0.1f, 0, 0, 1}, {0.9f, 0, 0, 1}, {0.9f, 0, 0, 0.5f}}, o);
        CHECK(std::fabs(o[0][0] - 60 / 255.f) < 1e-6f && o[0][1] == 1 && o[0][2] == 0 && std::fabs(o[2][0] - 180 / 255.f) < 1e-6f &&
              std::fabs(o[3][0] - 180 / 255.f) < 1e-6f);
        (void)c1;
    }
    // BC1 / BC2 / BC3 decode against hand-computed texels
    {
        TexEnv tb;
        // BC1 4-color: c0 = pure red (0xf800), c1 = pure blue (0x001f); indices: texel 0 -> 0, 1 -> 1, 2 -> 2, 3 -> 3
        const uint8_t bc1[8] = {0x00, 0xf8, 0x1f, 0x00, 0xe4, 0x00, 0x00, 0x00};
        tb.tb[0].tex = mktex(PipeFmt::kBc1Unorm, abi::PipeTexTarget::k2D, 4, 4, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* p) { memcpy(p, bc1, 8); });
        tb.tb[0].samp.min = tb.tb[0].samp.mag = abi::PipeFilter::kNearest, tb.tb[0].samp.mip = abi::PipeMipFilter::kNone;
        tb.init();
        float c[4][4] = {{0.125f, 0.125f}, {0.375f, 0.125f}, {0.625f, 0.125f}, {0.875f, 0.125f}}, o[4][4];
        tb.sample(Op::kTex, TexTarget::k2D, c, o);
        CHECK(o[0][0] == 1 && o[0][2] == 0 && o[1][0] == 0 && o[1][2] == 1 && std::fabs(o[2][0] - 2 / 3.f) < 1e-6f &&
              std::fabs(o[3][2] - 2 / 3.f) < 1e-6f && o[3][3] == 1);
        // BC1 3-color + transparent: c0 < c1
        const uint8_t bc1t[8] = {0x1f, 0x00, 0x00, 0xf8, 0xe4, 0x00, 0x00, 0x00};
        tb.tb[0].tex = mktex(PipeFmt::kBc1Unorm, abi::PipeTexTarget::k2D, 4, 4, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* p) { memcpy(p, bc1t, 8); });
        tb.init();
        tb.sample(Op::kTex, TexTarget::k2D, c, o);
        CHECK(o[2][0] == 0.5f && o[2][2] == 0.5f && o[3][3] == 0 && o[3][0] == 0);
        // BC2: explicit alpha nibbles 0..15 for texels 0..15
        uint8_t bc2[16];
        for (int i = 0; i < 8; ++i) bc2[i] = uint8_t((2 * i) | (2 * i + 1) << 4);
        memcpy(bc2 + 8, bc1, 8);
        tb.tb[0].tex = mktex(PipeFmt::kBc2Unorm, abi::PipeTexTarget::k2D, 4, 4, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* p) { memcpy(p, bc2, 16); });
        tb.init();
        tb.sample(Op::kTex, TexTarget::k2D, c, o);
        CHECK(o[0][3] == 0 && std::fabs(o[3][3] - 3 / 15.f) < 1e-6f && o[0][0] == 1);
        // BC3: a0 = 255, a1 = 0, texel i index i & 7 (3 bits each)
        uint8_t bc3[16] = {255, 0};
        uint64_t bits = 0;
        for (int i = 0; i < 16; ++i) bits |= uint64_t(i & 7) << (3 * i);
        for (int i = 0; i < 6; ++i) bc3[2 + i] = uint8_t(bits >> (8 * i));
        memcpy(bc3 + 8, bc1, 8);
        tb.tb[0].tex = mktex(PipeFmt::kBc3Unorm, abi::PipeTexTarget::k2D, 4, 4, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* p) { memcpy(p, bc3, 16); });
        tb.init();
        float c3[4][4] = {{0.125f, 0.125f}, {0.375f, 0.125f}, {0.625f, 0.125f}, {0.875f, 0.375f}}, o3[4][4]; // texels 0, 1, 2, 7
        tb.sample(Op::kTex, TexTarget::k2D, c3, o3);
        CHECK(o3[0][3] == 1 && o3[1][3] == 0 && std::fabs(o3[2][3] - (6 * 255 / 7.f) / 255) < 1e-6f && std::fabs(o3[3][3] - (255 / 7.f) / 255) < 1e-6f);
    }
    // Unbound unit and out-of-range texture memory: (0, 0, 0, 1) / zeros, never a fault
    {
        TexEnv tu;
        tu.init();
        float c[4][4] = {}, o[4][4];
        tu.sample(Op::kTex, TexTarget::k2D, c, o);
        CHECK(o[0][0] == 0 && o[0][3] == 1);
        tu.tb[0].tex = mktex(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k2D, 64, 64, 1, 1, [](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* p) { p[0] = 255; });
        tu.tb[0].tex.mem.vram = vram.size() - 100; // past the end of VRAM
        tu.init();
        tu.sample(Op::kTex, TexTarget::k2D, c, o);
        CHECK(o[0][0] == 0);
    }
}

// End-to-end textured quad (mipmapped checker) with PPM output
static void test_textured_draw() {
    Scene sc(128, 128, PipeFmt::kB8G8R8A8Unorm);
    auto tex = mktex(PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 64, 64, 1, 7, [](uint32_t l, uint32_t, uint32_t x, uint32_t y, uint8_t* p) {
        const bool on = ((x >> 2) ^ (y >> 2)) & 1;
        p[0] = uint8_t(on ? 255 : 30 * l), p[1] = uint8_t(on ? 255 : 0), p[2] = uint8_t(on ? 255 : 200), p[3] = 255;
    });
    sc.st.tex[1][0].tex = tex;
    sc.st.tex[1][0].samp.min = abi::PipeFilter::kLinear;
    sc.shaders(vs_pass(1), fs_custom([](Module& m) {
        m.sampler(0, TexTarget::k2D);
        Inst& in = m.emit(Op::kTex, odst(m.output(Sem::kColor, 0)), isrc(m.input(Sem::kGeneric, 0)));
        in.unit = 0, in.target = TexTarget::k2D;
    }));
    // Perspective floor
    std::vector<float> v;
    const float P[4][3] = {{-1, -1, 1}, {1, -1, 1}, {-0.1f, 0.6f, 8}, {0.1f, 0.6f, 8}};
    const float T[4][2] = {{0, 0}, {4, 0}, {0, 16}, {4, 16}};
    for (int i = 0; i < 4; ++i) v.insert(v.end(), {P[i][0] * P[i][2], P[i][1] * P[i][2], 0, P[i][2], T[i][0], T[i][1], 0, 1});
    sc.verts(v, 2);
    CHECK(sc.draw(abi::PipePrim::kTriangleStrip, 4));
    float o[4];
    sc.c(64, 2, o);
    CHECK(o[3] == 1);
    ppm("textured", sc.st.color[0]);

    // Reusing a draw context must not reuse the last index lookup or
    // sampled image when both bindings change under the same shader.
    const uint16_t indices[] = {0, 1, 2, 3};
    sc.st.ib.mem = buf(indices, sizeof indices);
    sc.st.ib.index_bytes = 2;
    pipe::Draw d;
    d.prim = abi::PipePrim::kTriangleStrip, d.indexed = true, d.count = 4;
    for (unsigned i = 0; i < 3; ++i) {
        sc.st.tex[1][0].tex = mktex(PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 1, 1, 1, 1,
            [i](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* p) {
                p[0] = p[1] = p[2] = 0;
                p[2 - i] = p[3] = 255;
            });
        const float x = i == 1 ? 0.0f : -1.0f;
        sc.verts({x, -1, 0, 1, 0, 0, 0, 1, x + 1, -1, 0, 1, 1, 0, 0, 1,
                  x, 1, 0, 1, 0, 1, 0, 1, x + 1, 1, 0, 1, 1, 1, 0, 1}, 2);
        sc.clear(0, 0, 0, 0);
        CHECK(sw::sw_pipe_draw(vram.data(), vram.size(), sc.st, d));
        sc.c(i == 1 ? 96 : 32, 64, o);
        CHECK(o[i] == 1 && o[3] == 1);
        sc.c(i == 1 ? 32 : 96, 64, o);
        CHECK(o[3] == 0);
    }
}

// ---- performance
static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

static void bench() {
    // Large triangles: full-screen quad, color interpolation, 1024x1024 B8G8R8A8
    {
        Scene sc(1024, 1024, PipeFmt::kB8G8R8A8Unorm);
        sc.shaders(vs_pass(1), fs_vary(0));
        sc.verts({-1, -1, 0, 1, 1, 0, 0, 1, 1, -1, 0, 1, 0, 1, 0, 1, -1, 1, 0, 1, 0, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1}, 2);
        const int n = 20;
        const double t0 = now();
        for (int i = 0; i < n; ++i) sc.draw(abi::PipePrim::kTriangleStrip, 4);
        const double s = now() - t0;
        printf("bench fill (varying color, 1 RT):        %7.1f Mpix/s\n", n * 1024.0 * 1024 / s / 1e6);
        // with depth test + blend
        sc.st.zs = surf(PipeFmt::kZ24UnormS8Uint, 1024, 1024);
        sc.st.ds.depth_test = sc.st.ds.depth_write = true;
        sc.st.ds.depth_func = abi::PipeCompare::kAlways;
        sc.st.blend[0].enable = true, sc.st.blend[0].src_rgb = abi::PipeBlendFactor::kSrcAlpha, sc.st.blend[0].dst_rgb = abi::PipeBlendFactor::kOneMinusSrcAlpha;
        const double t1 = now();
        for (int i = 0; i < n; ++i) sc.draw(abi::PipePrim::kTriangleStrip, 4);
        printf("bench fill (+Z24 test/write, alpha blend): %7.1f Mpix/s\n", n * 1024.0 * 1024 / (now() - t1) / 1e6);
    }
    // Bilinear mipmapped texturing
    {
        Scene sc(1024, 1024, PipeFmt::kB8G8R8A8Unorm);
        auto tex = mktex(PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 256, 256, 1, 9, [](uint32_t, uint32_t, uint32_t x, uint32_t y, uint8_t* p) {
            p[0] = uint8_t(x), p[1] = uint8_t(y), p[2] = uint8_t(x ^ y), p[3] = 255;
        });
        sc.st.tex[1][0].tex = tex;
        sc.st.tex[1][0].samp.min = sc.st.tex[1][0].samp.mag = abi::PipeFilter::kLinear;
        sc.shaders(vs_pass(1), fs_custom([](Module& m) {
            m.sampler(0, TexTarget::k2D);
            Inst& in = m.emit(Op::kTex, odst(m.output(Sem::kColor, 0)), isrc(m.input(Sem::kGeneric, 0)));
            in.unit = 0;
        }));
        sc.verts({-1, -1, 0, 1, 0, 0, 0, 1, 1, -1, 0, 1, 2, 0, 0, 1, -1, 1, 0, 1, 0, 2, 0, 1, 1, 1, 0, 1, 2, 2, 0, 1}, 2);
        const int n = 10;
        const double t0 = now();
        for (int i = 0; i < n; ++i) sc.draw(abi::PipePrim::kTriangleStrip, 4);
        printf("bench fill (bilinear+mip nearest tex):   %7.1f Mpix/s\n", n * 1024.0 * 1024 / (now() - t0) / 1e6);
        sc.st.tex[1][0].samp.mip = abi::PipeMipFilter::kLinear;
        const double t1 = now();
        for (int i = 0; i < n; ++i) sc.draw(abi::PipePrim::kTriangleStrip, 4);
        printf("bench fill (trilinear tex):              %7.1f Mpix/s\n", n * 1024.0 * 1024 / (now() - t1) / 1e6);
    }
    // Small triangles: indexed grid, ~8 pixels per triangle, typical transform VS
    {
        Scene sc(1024, 1024, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kZ16Unorm);
        sc.st.ds.depth_test = sc.st.ds.depth_write = true;
        auto vs = vs_custom([](Module& m) {
            const uint32_t p = m.input(Sem::kGeneric, 0), c = m.input(Sem::kGeneric, 1);
            const uint32_t op = m.output(Sem::kPosition), oc = m.output(Sem::kGeneric, 0);
            m.cbuf(0, 4);
            for (uint32_t r = 0; r < 4; ++r) m.emit(Op::kDp4, odst(op, uint8_t(1u << r)), csrc(0, r), isrc(p));
            m.emit(Op::kMov, odst(oc), isrc(c));
        });
        sc.shaders(vs, fs_vary(0));
        const float mvp[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        sc.st.cb[0][0].cpu = reinterpret_cast<const uint8_t*>(mvp), sc.st.cb[0][0].bytes = 64;
        const int G = 256; // 2 * 256^2 = 131072 triangles of 8 pixels
        std::vector<float> grid;
        for (int j = 0; j <= G; ++j)
            for (int i = 0; i <= G; ++i) grid.insert(grid.end(), {i * 2.0f / G - 1, j * 2.0f / G - 1, 0.5f, 1, i / float(G), j / float(G), 0.5f, 1});
        sc.verts(grid, 2);
        std::vector<uint32_t> ind;
        for (int j = 0; j < G; ++j)
            for (int i = 0; i < G; ++i) {
                const uint32_t a = j * (G + 1) + i;
                ind.insert(ind.end(), {a, a + 1, a + G + 1, a + 1, a + G + 2, a + G + 1});
            }
        sc.st.ib.mem = buf(ind.data(), ind.size() * 4), sc.st.ib.index_bytes = 4;
        pipe::Draw d;
        d.prim = abi::PipePrim::kTriangles, d.indexed = true, d.count = uint32_t(ind.size());
        const int n = 5;
        const double t0 = now();
        for (int i = 0; i < n; ++i) {
            sc.clear(0, 0, 0, 0, 1.0f, 0, 3);
            sw::sw_pipe_draw(vram.data(), vram.size(), sc.st, d);
        }
        const double s = now() - t0;
        printf("bench small tris (8 px, indexed, Z16):   %7.2f Mtris/s, %6.1f Mpix/s\n", n * 2.0 * G * G / s / 1e6, n * 1024.0 * 1024 / s / 1e6);
        ppm("bench_grid", sc.st.color[0]);
    }
    // Lightmapped and fogged world as in Quake: transformed grid, base texture times lightmap, linear fog by multiply-add
    {
        Scene sc(1024, 1024, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kZ16Unorm);
        sc.st.ds.depth_test = sc.st.ds.depth_write = true;
        auto base = mktex(PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 64, 64, 1, 7, [](uint32_t l, uint32_t, uint32_t x, uint32_t y, uint8_t* p) {
            p[0] = uint8_t(x * 4 + l), p[1] = uint8_t(y * 4), p[2] = uint8_t((x ^ y) * 4), p[3] = 255;
        });
        auto light = mktex(PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 16, 16, 1, 1, [](uint32_t, uint32_t, uint32_t x, uint32_t y, uint8_t* p) {
            p[0] = p[1] = p[2] = uint8_t(64 + x * 8 + y * 4), p[3] = 255;
        });
        sc.st.tex[1][0].tex = base, sc.st.tex[1][1].tex = light;
        sc.st.tex[1][0].samp.min = sc.st.tex[1][0].samp.mag = sc.st.tex[1][1].samp.min = sc.st.tex[1][1].samp.mag = abi::PipeFilter::kLinear;
        sc.st.tex[1][0].samp.mip = abi::PipeMipFilter::kNearest;
        auto vs = vs_custom([](Module& m) {
            const uint32_t p = m.input(Sem::kGeneric, 0), t = m.input(Sem::kGeneric, 1);
            const uint32_t op = m.output(Sem::kPosition), ot = m.output(Sem::kGeneric, 0), of = m.output(Sem::kGeneric, 1);
            m.cbuf(0, 4);
            for (uint32_t r = 0; r < 4; ++r) m.emit(Op::kDp4, odst(op, uint8_t(1u << r)), csrc(0, r), isrc(p));
            m.emit(Op::kMov, odst(ot), isrc(t));
            m.emit(Op::kMad, odst(of), isrc(p, swz_rep(2)), msrc(m.imm_f(-0.8f, -0.8f, -0.8f, -0.8f)), msrc(m.imm_f(1, 1, 1, 1)));
        });
        auto fs = fs_custom([](Module& m) {
            m.sampler(0, TexTarget::k2D), m.sampler(1, TexTarget::k2D);
            const uint32_t tc = m.input(Sem::kGeneric, 0), f = m.input(Sem::kGeneric, 1), o = m.output(Sem::kColor, 0);
            const uint32_t a = m.temp(), b = m.temp(), fog = m.imm_f(0.3f, 0.25f, 0.2f, 1);
            m.emit(Op::kTex, rdst(a), isrc(tc)).unit = 0;
            Inst& lt = m.emit(Op::kTex, rdst(b), isrc(tc, swz(2, 3, 2, 3)));
            lt.unit = 1;
            m.emit(Op::kMul, rdst(a), rsrc(a), rsrc(b));
            m.emit(Op::kMad, rdst(a), rsrc(a), msrc(m.imm_f(2, 2, 2, 1)), neg(msrc(fog)));
            m.emit(Op::kMad, odst(o), rsrc(a), isrc(f), msrc(fog));
        });
        sc.shaders(vs, fs);
        const float mvp[16] = {0.9f, 0.1f, 0, 0, -0.1f, 0.9f, 0, 0, 0, 0, 0.5f, 0.25f, 0, 0, 0, 1};
        sc.st.cb[0][0].cpu = reinterpret_cast<const uint8_t*>(mvp), sc.st.cb[0][0].bytes = 64;
        const int G = 128; // 2 * 128^2 triangles of 32 pixels
        std::vector<float> grid;
        for (int j = 0; j <= G; ++j)
            for (int i = 0; i <= G; ++i)
                grid.insert(grid.end(), {i * 2.2f / G - 1.1f, j * 2.2f / G - 1.1f, float((i * 7 + j * 3) % 16) / 16, 1, i / 8.0f, j / 8.0f, i / 64.0f, j / 64.0f});
        sc.verts(grid, 2);
        std::vector<uint32_t> ind;
        for (int j = 0; j < G; ++j)
            for (int i = 0; i < G; ++i) {
                const uint32_t a = j * (G + 1) + i;
                ind.insert(ind.end(), {a, a + 1, a + G + 1, a + 1, a + G + 2, a + G + 1});
            }
        sc.st.ib.mem = buf(ind.data(), ind.size() * 4), sc.st.ib.index_bytes = 4;
        pipe::Draw d;
        d.prim = abi::PipePrim::kTriangles, d.indexed = true, d.count = uint32_t(ind.size());
        const int n = 10;
        const double t0 = now();
        for (int i = 0; i < n; ++i) {
            sc.clear(0, 0, 0, 0, 1.0f, 0, 3);
            sw::sw_pipe_draw(vram.data(), vram.size(), sc.st, d);
        }
        const double s = now() - t0;
        printf("bench lightmap+fog (32 px, 2 tex, Z16):  %7.2f Mtris/s, %6.1f Mpix/s\n", n * 2.0 * G * G / s / 1e6, n * 1024.0 * 1024 / s / 1e6);
        ppm("bench_lightmap", sc.st.color[0]);
    }
}

// Blit: exact copy, nearest 2x upscale, linear downscale with conversion, CPU-address mode (null base)
static void test_blit() {
    using namespace gpu;
    std::vector<uint8_t> mem(1u << 16);
    pipe::Surface src, dst;
    src.fmt = abi::PipeFmt::kR8G8B8A8Unorm, src.width = 4, src.height = 4, src.pitch = 16, src.mem = {0, 64};
    for (uint32_t i = 0; i < 16; ++i) mem[i * 4] = uint8_t(i * 16), mem[i * 4 + 1] = 0, mem[i * 4 + 2] = 255, mem[i * 4 + 3] = 255;
    dst = src, dst.mem = {4096, 64};
    CHECK(sw::sw_pipe_blit(mem.data(), mem.size(), dst, {0, 0, 4, 4}, src, {0, 0, 4, 4}, abi::PipeFilter::kNearest));
    CHECK(memcmp(&mem[0], &mem[4096], 64) == 0);
    pipe::Surface big = src;
    big.width = big.height = 8, big.pitch = 32, big.mem = {8192, 256};
    CHECK(sw::sw_pipe_blit(mem.data(), mem.size(), big, {0, 0, 8, 8}, src, {0, 0, 4, 4}, abi::PipeFilter::kNearest));
    CHECK(mem[8192 + 3 * 32 + 5 * 4] == mem[1 * 16 + 2 * 4]); // dst (5,3) <- src (2,1)
    pipe::Surface sm = src;
    sm.fmt = abi::PipeFmt::kB8G8R8A8Unorm, sm.width = sm.height = 2, sm.pitch = 8, sm.mem = {12288, 16};
    CHECK(sw::sw_pipe_blit(mem.data(), mem.size(), sm, {0, 0, 2, 2}, src, {0, 0, 4, 4}, abi::PipeFilter::kLinear));
    // dst (0,0) averages src texels 0,1,4,5: red 0,16,64,80 -> 40; BGRA puts red at byte 2, blue 255 at byte 0
    CHECK(mem[12288 + 2] == 40 && mem[12288] == 255 && mem[12288 + 3] == 255);
    CHECK(!sw::sw_pipe_blit(mem.data(), mem.size(), dst, {2, 2, 4, 4}, src, {0, 0, 4, 4}, abi::PipeFilter::kNearest));
    pipe::Surface cs = src, cd = dst;
    cs.mem = {reinterpret_cast<uintptr_t>(mem.data()), 64}, cd.mem = {reinterpret_cast<uintptr_t>(mem.data() + 20000), 64};
    CHECK(sw::sw_pipe_blit(nullptr, ~uint64_t{0}, cd, {0, 0, 4, 4}, cs, {0, 0, 4, 4}, abi::PipeFilter::kNearest));
    CHECK(memcmp(&mem[0], &mem[20000], 64) == 0);
}

// Stream output: captured primitives, holes, overflow, discard and drawing without targets
static void test_stream_out() {
    const std::vector<float> v = {-1, -1, 0, 1, 10, 11, 12, 13, 1, -1, 0, 1, 20, 21, 22, 23, -1, 1, 0, 1, 30, 31, 32, 33,
                                  1,  1,  0, 1, 40, 41, 42, 43, 0, 2, 0, 1, 50, 51, 52, 53};
    const pipe::StreamDecl decl[3] = {{Sem::kGeneric, 0, 1, 2, 0, 4}, {Sem::kPosition, 0, 0, 4, 1, 0}, {Sem::kGeneric, 5, 0, 1, 0, 12}};
    for (int mode = 0; mode < 4; ++mode) { // 0 drawn, 1 discarded, 2 no targets, 3 short second buffer
        Scene sc(16, 16, mode == 2 ? PipeFmt::kNone : PipeFmt::kR32G32B32A32Float);
        sc.shaders(vs_pass(1), fs_const(1, 1, 1, 1));
        sc.verts(v, 2);
        std::vector<float> fill(64, -7.0f);
        const pipe::Mem a = buf(fill.data(), 256), b = buf(fill.data(), 256);
        sc.st.so.nbuf = 2, sc.st.so.ndecl = 3, sc.st.so.decl = decl;
        sc.st.so.buf[0] = {{a.vram, 9 * 16}, 16}, sc.st.so.buf[1] = {{b.vram, mode == 3 ? 100u : 144u}, 16};
        if (mode == 1) sc.st.rs.flags |= abi::kPipeRsDiscard;
        CHECK(sc.draw(abi::PipePrim::kTriangleStrip, 5));
        const float* oa = reinterpret_cast<const float*>(vram.data() + a.vram);
        const float* ob = reinterpret_cast<const float*>(vram.data() + b.vram);
        const int order[9] = {0, 1, 2, 2, 1, 3, 2, 3, 4}, n = mode == 3 ? 6 : 9;
        int bad = 0;
        for (int i = 0; i < 9; ++i) {
            const float* src = &v[order[i] * 8];
            const bool w = i < n;
            bad += oa[i * 4] != -7.0f || oa[i * 4 + 1] != (w ? src[5] : -7.0f) || oa[i * 4 + 2] != (w ? src[6] : -7.0f);
            bad += oa[i * 4 + 3] != (w ? 0.0f : -7.0f); // output the program does not write
            for (int c = 0; c < 4; ++c) bad += ob[i * 4 + c] != (w ? src[c] : -7.0f);
        }
        CHECKM(bad == 0, "mode %d: %d wrong", mode, bad);
        if (mode != 2) {
            float o[4];
            sc.c(8, 8, o);
            CHECK(o[0] == (mode == 1 ? 0.0f : 1.0f));
        }
    }
    // More vertices than a shading batch holds, two instances
    Scene sc(16, 16, PipeFmt::kNone);
    sc.shaders(vs_pass(0), nullptr);
    std::vector<float> many;
    const uint32_t n = 5000;
    for (uint32_t i = 0; i < n; ++i) many.insert(many.end(), {float(i), 0, 0, 1});
    sc.verts(many, 1);
    const pipe::StreamDecl d{Sem::kPosition, 0, 0, 1, 0, 0};
    const std::vector<float> zero((n - 1) * 4);
    const pipe::Mem m = buf(zero.data(), zero.size() * 4);
    sc.st.so.nbuf = sc.st.so.ndecl = 1, sc.st.so.decl = &d, sc.st.so.buf[0] = {m, 4};
    pipe::Draw dr;
    dr.prim = abi::PipePrim::kLineStrip, dr.count = n, dr.instances = 2;
    CHECK(sw::sw_pipe_draw(vram.data(), vram.size(), sc.st, dr));
    const float* o = reinterpret_cast<const float*>(vram.data() + m.vram);
    int bad = 0;
    for (uint32_t i = 0; i < 2 * (n - 1); ++i) bad += o[i * 2] != float(i % (n - 1)) || o[i * 2 + 1] != float(i % (n - 1) + 1);
    CHECKM(bad == 0, "%d wrong", bad);
}

#include "tess.inc"
#include "frag_conf.inc"
#include "jit_conv.inc"
#include "raster_conf.inc"

int main(int argc, char** argv) {
    const bool perf = !(argc > 1 && !strcmp(argv[1], "noperf"));
    if (argc > 1 && !strcmp(argv[1], "bench")) { // the benchmarks alone
        bench();
        shaders.clear();
        return 0;
    }
    test_specialized_inputs();
    test_draw_constants();
    test_tri_interp();
    test_fill_rule();
    test_perspective();
    test_flat_int_bits();
    test_cull_winding();
    test_clip_near();
    test_user_clip();
    test_guard_band();
    test_depth();
    test_depth_codec();
    test_stencil(PipeFmt::kZ24UnormS8Uint);
    test_stencil(PipeFmt::kZ32FloatS8X24Uint);
    test_blend();
    test_formats();
    test_srgb_encode8();
    test_mrt();
    test_points_lines();
    test_poly_mode_clip();
    test_clip_noperspective();
    test_depth_clamp_plane();
    test_poly_mode_offset();
    test_offset_paths();
    test_clip_paths();
    test_poly_mode_paths();
    test_grid_cut();
    test_snap_floor();
    test_stipple_paths(0);
    test_stipple_paths(16);
    test_quad_prims(false);
    test_quad_prims(true);
    test_quad_provoking();
    test_indexed_instanced();
    test_fragcoord_kill_derivs();
    test_budget();
    test_gfx_sbuf();
    test_fragment_stores();
    test_tess_stores();
    test_scissor_clear();
    test_viewport_index();
    test_early_depth();
    test_samples_passed();
    test_ms_smooth();
    test_a2c_after_aa();
    test_sample_shading_off();
    test_stream_out();
    test_tessellation();
    test_tess_barrier();
    test_tess_geometry();
    test_textures();
    test_tex_offsets();
    test_tex_custom_pitch();
    test_seamless_cube_lowering();
    test_textured_draw();
    test_blit();
    test_frag_conformance();
    jit_conv::test();
    test_raster_conformance();
    if (perf) bench();
    shaders.clear();
    printf(fails ? "SWPIPE TEST FAILED (%d of %d)\n" : "SWPIPE TEST PASS (%d checks)\n", fails ? fails : checks, checks);
    return fails != 0;
}
