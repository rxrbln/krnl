// Host test of the bcm-vc4 pipe: draws through the hooks on the V3D model, pictures compared with the software pipe
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_pipe.h"
#include "drivers/bcm-vc4/pipe.h"
#include "drivers/bcm-vc4/texture.h"
#include "v3d21_model.h"
#include "../../../../tests/host/caps_file.h"

#include <cstdlib>
#include <memory>
#include <random>

using namespace fb::vc4;
using fb::FbDev;
using abi::PipeFmt;
using abi::PipePrim;
namespace P = gpu::pipe;
namespace S = gpu::shader;
using S::Op;

namespace {

int g_fail = 0, g_checks = 0;
std::string g_test;
#define CHECK(c, ...) \
    do { \
        ++g_checks; \
        if (!(c)) ++g_fail, std::printf("FAIL %s:%d [%s] %s: ", __FILE__, __LINE__, g_test.c_str(), #c), std::printf("" __VA_ARGS__), std::printf("\n"); \
    } while (0)

v3d21::Model* g_model = nullptr;
bool g_quiet = false;
int g_reports = 0;

bool firmware(void*, uint32_t, uint32_t* v, uint32_t n) {
    if (n == 2 && !v[1]) v[1] = 250000000;
    return true;
}

} // namespace

// ---- the hardware part of the device, on the model
namespace fb::vc4 {
uint32_t Device::rd(uint32_t r) const { return g_model->rd(r); }
void Device::wr(uint32_t r, uint32_t v) const { g_model->wr(r, v); }
uint64_t Device::now_us() const { return g_model->us; }
void write_barrier() {}
void read_barrier() {}
void pause(Device&, uint32_t) { g_model->us += 10; }
void log_ident(const Device&) {}
void still_working(Device&) {}
void report(const Device&, const char* what, uint32_t a, uint32_t b) {
    ++g_reports;
    if (!g_quiet) std::printf("report [%s]: %s %08x %08x\n", g_test.c_str(), what, a, b);
}
void report(const Device&, const char* what) {
    ++g_reports;
    if (!g_quiet) std::printf("report [%s]: %s\n", g_test.c_str(), what);
}
bool pages_alloc(Device& d, uint32_t bytes, uint32_t below, Bo& out) {
    const uint32_t size = (bytes + 4095u) & ~4095u, at = g_model->mem.alloc(size, below);
    if (!at) return false;
    out = {g_model->mem.cpu(at), at | d.alias, size, 1};
    return true;
}
void bo_free(Device& d, Bo& bo) {
    if (bo.shm) g_model->mem.release(bo.gpu & ~d.alias);
    bo = {};
}
} // namespace fb::vc4

namespace {

constexpr uint32_t kDispW = 320, kDispH = 200;

struct Rig {
    v3d21::Model model;
    Device d;
    std::unique_ptr<FbDev> fb = std::make_unique<FbDev>();
    Rig(uint32_t alias) {
        g_model = &model;
        model.mem.alias = alias;
        d.alias = alias, d.firmware = firmware, d.ready = true;
        const uint32_t vram = model.mem.alloc(kDispW * kDispH * 4);
        fb->pixels = reinterpret_cast<volatile uint32_t*>(model.mem.cpu(vram));
        fb->vram_bytes = kDispW * kDispH * 4, fb->vram_bus = vram | alias, fb->pitch = kDispW * 4;
        attach_memory(*fb, d), attach_draw(*fb), attach_queries(*fb);
        hw_init(d);
    }
};
Rig* g_rig = nullptr;

// ---- resources of both sides

struct Buf {
    P::Mem hw, sw;
    std::vector<P::Mem> old; // queued work may still read them
    std::vector<uint8_t> data;
    void set(const void* p, size_t n) {
        const uint8_t* b = static_cast<const uint8_t*>(p);
        data.assign(b, b + n);
        data.resize((n + 19) & ~size_t{3});
        uint8_t* cpu = nullptr;
        FbDev& fb = *g_rig->fb;
        old.push_back(hw);
        CHECK(fb.hw_sys_take(&fb, data.size(), hw.vram, cpu));
        std::memcpy(cpu, data.data(), data.size());
        hw.size = sw.size = n, sw.vram = reinterpret_cast<uintptr_t>(data.data());
    }
    ~Buf() {
        FbDev& fb = *g_rig->fb;
        fb.hw_wait_idle(&fb);
        old.push_back(hw);
        for (const P::Mem& m : old)
            if (m.size) fb.hw_sys_give(&fb, m.vram);
    }
};

// A colour or depth image as target of both sides
struct Target {
    P::Surface hw, sw;
    std::vector<uint8_t> mem;
    fb::ColorSurf cs;
    uint32_t cpp = 4;
    Target(uint32_t w, uint32_t h, PipeFmt fmt) {
        FbDev& fb = *g_rig->fb;
        uint8_t* cpu = nullptr;
        cpp = P::fmt_info(fmt).bytes;
        hw.fmt = sw.fmt = fmt, hw.width = sw.width = w, hw.height = sw.height = h;
        if (P::fmt_info(fmt).kind == P::kDepth) {
            hw.mem.size = fb.pipe_zs_size(&fb, fmt, w, h, 1), hw.driver_zs = true;
        } else {
            cs.fmt = fmt, cs.width = w, cs.height = h, cs.use = abi::kTexUseTarget;
            CHECK(fb.color_layout(&fb, cs));
            hw.mem.size = cs.bytes, hw.tiling = cs.tiling, hw.pitch = cs.pitch;
        }
        CHECK(fb.hw_sys_take(&fb, hw.mem.size, hw.mem.vram, cpu));
        cs.vram_off = hw.mem.vram;
        sw.pitch = w * cpp, mem.resize(size_t{sw.pitch} * h), sw.mem = {reinterpret_cast<uintptr_t>(mem.data()), mem.size()};
        fill();
    }
    ~Target() {
        g_rig->fb->hw_wait_idle(g_rig->fb.get());
        g_rig->fb->hw_sys_give(g_rig->fb.get(), hw.mem.vram);
    }
    P::Texture zs_tex() const {
        P::Texture t;
        t.mem = hw.mem, t.fmt = hw.fmt, t.width = hw.width, t.height = hw.height, t.driver_zs = true;
        return t;
    }
    // A pattern, so that a missing load of the tile buffer shows
    void fill() {
        for (size_t i = 0; i < mem.size(); ++i) mem[i] = uint8_t(i * 37 + (i >> 7) * 11);
        FbDev& fb = *g_rig->fb;
        if (hw.driver_zs) {
            CHECK(fb.pipe_tex_write(&fb, zs_tex(), 0, 0, 0, 0, hw.width, hw.height, mem.data()));
        } else {
            fb::CpuRows r;
            const P::Rect all{0, 0, hw.width, hw.height};
            CHECK(fb.color_cpu_begin(&fb, cs, all, false, r));
            for (uint32_t y = 0; y < hw.height; ++y) std::memcpy(r.at + size_t{y} * r.pitch, mem.data() + size_t{y} * sw.pitch, sw.pitch);
            fb.color_cpu_end(&fb, cs, all, true);
        }
    }
    std::vector<uint8_t> read() {
        std::vector<uint8_t> out(mem.size());
        FbDev& fb = *g_rig->fb;
        if (hw.driver_zs) CHECK(fb.pipe_tex_read(&fb, zs_tex(), 0, 0, 0, 0, hw.width, hw.height, out.data()));
        else CHECK(fb.color_read(&fb, cs, {0, 0, hw.width, hw.height}, out.data(), sw.pitch));
        return out;
    }
};

struct Tex {
    P::TexBinding hw, sw;
    std::vector<uint8_t> mem;
    Tex(abi::PipeTexTarget target, PipeFmt fmt, uint32_t w, uint32_t h, uint32_t levels, uint32_t seed, bool smooth = true) {
        FbDev& fb = *g_rig->fb;
        const uint32_t faces = target == abi::PipeTexTarget::kCube ? 6 : 1, cpp = P::fmt_info(fmt).bytes;
        P::Texture& t = hw.tex;
        t.fmt = fmt, t.target = target, t.width = w, t.height = h, t.levels = levels, t.depth = faces;
        sw.tex = t;
        mem.resize(P::linear_size(fmt, target, w, h, faces, levels) + 16);
        sw.tex.mem = {reinterpret_cast<uintptr_t>(mem.data()), mem.size()};
        t.driver_layout = true, t.mem.size = fb.pipe_tex_size(&fb, t);
        CHECK(t.mem.size);
        uint8_t* cpu = nullptr;
        CHECK(fb.hw_sys_take(&fb, t.mem.size, t.mem.vram, cpu));
        std::mt19937 rng(seed);
        for (uint32_t f = 0; f < faces; ++f)
            for (uint32_t l = 0; l < levels; ++l) {
                const uint32_t lw = std::max(w >> l, 1u), lh = std::max(h >> l, 1u);
                uint8_t* at = mem.data() + P::linear_offset(sw.tex, l, f);
                for (uint32_t y = 0; y < lh; ++y)
                    for (uint32_t x = 0; x < lw; ++x)
                        for (uint32_t b = 0; b < cpp; ++b)
                            at[(y * lw + x) * cpp + b] = smooth && cpp == 4 && fmt != PipeFmt::kZ24UnormS8Uint ? uint8_t(40 * l + 30 * f + (b & 1 ? 150 * x / lw : 120 * y / lh) + 8 * b) : uint8_t(rng());
                CHECK(fb.pipe_tex_write(&fb, t, l, f, 0, 0, lw, lh, at));
            }
    }
    ~Tex() {
        g_rig->fb->hw_wait_idle(g_rig->fb.get());
        g_rig->fb->hw_sys_give(g_rig->fb.get(), hw.tex.mem.vram);
    }
    P::Sampler& samp() { return hw.samp; }
};

struct Prog {
    S::Module m;
    P::Shader *hw = nullptr, *sw = nullptr;
    void make() {
        CHECK(!m.failed() && S::validate(m));
        hw = g_rig->fb->pipe_shader_create(g_rig->fb.get(), m), sw = gpu::sw::sw_shader_create(m);
        CHECK(hw && sw);
    }
    ~Prog() {
        g_rig->fb->hw_wait_idle(g_rig->fb.get());
        g_rig->fb->pipe_shader_destroy(g_rig->fb.get(), hw), gpu::sw::sw_shader_destroy(sw);
    }
};

struct Vtx {
    float p[4], c[4], t[4];
};

// Position, colour and coordinate through; fragment shaders to choose from
struct Programs {
    Prog vs, vs_sides, color, tex, texmod, coord, face, point, kill, depth;
    Prog cube, shadow;
    Programs() {
        const uint32_t in[3] = {vs.m.input(S::Sem::kGeneric, 0), vs.m.input(S::Sem::kGeneric, 1), vs.m.input(S::Sem::kGeneric, 2)};
        vs.m.stage = S::Stage::kVertex;
        vs.m.emit(Op::kMov, S::odst(vs.m.output(S::Sem::kPosition)), S::isrc(in[0]));
        vs.m.emit(Op::kMov, S::odst(vs.m.output(S::Sem::kColor, 0)), S::isrc(in[1]));
        vs.m.emit(Op::kMov, S::odst(vs.m.output(S::Sem::kGeneric, 0)), S::isrc(in[2]));
        vs.m.emit(Op::kMov, S::odst(vs.m.output(S::Sem::kPointSize), 1), S::isrc(in[2], S::swz_rep(3)));
        vs.make();
        {
            // position in the last location; back colour and a clip distance
            S::Module& m = vs_sides.m;
            m.stage = S::Stage::kVertex;
            const uint32_t c = m.input(S::Sem::kGeneric, 0), t = m.input(S::Sem::kGeneric, 1), p = m.input(S::Sem::kGeneric, 2);
            m.emit(Op::kMov, S::odst(m.output(S::Sem::kPosition)), S::isrc(p));
            m.emit(Op::kMov, S::odst(m.output(S::Sem::kColor, 0)), S::isrc(c));
            m.emit(Op::kMov, S::odst(m.output(S::Sem::kBackColor, 0)), S::isrc(c, S::swz(2, 0, 3, 1)));
            m.emit(Op::kAdd, S::odst(m.output(S::Sem::kClipDist, 0)), S::isrc(t), S::msrc(m.imm_f(-1, -0.5f, -0.25f, 0)));
            vs_sides.make();
        }
        auto out = [](Prog& p) { return p.m.stage = S::Stage::kFragment, S::odst(p.m.output(S::Sem::kColor, 0)); };
        color.m.emit(Op::kMov, out(color), S::isrc(color.m.input(S::Sem::kColor, 0)));
        color.make();
        auto sample = [&](Prog& p, S::TexTarget t) {
            p.m.stage = S::Stage::kFragment;
            p.m.sampler(0, t);
            const uint32_t r = p.m.temp(), i = p.m.input(S::Sem::kGeneric, 0);
            S::Inst& s = p.m.emit(Op::kTex, S::rdst(r), S::isrc(i));
            s.unit = 0, s.target = t;
            return r;
        };
        uint32_t r = sample(tex, S::TexTarget::k2D);
        tex.m.emit(Op::kMov, out(tex), S::rsrc(r));
        tex.make();
        r = sample(texmod, S::TexTarget::k2D);
        texmod.m.emit(Op::kMul, out(texmod), S::rsrc(r), S::isrc(texmod.m.input(S::Sem::kColor, 0)));
        texmod.make();
        r = sample(cube, S::TexTarget::kCube);
        cube.m.emit(Op::kMov, out(cube), S::rsrc(r));
        cube.make();
        r = sample(shadow, S::TexTarget::kShadow2D);
        shadow.m.emit(Op::kMov, out(shadow), S::rsrc(r));
        shadow.make();
        {
            S::Module& m = coord.m;
            const S::Dst o = out(coord);
            const uint32_t fc = m.input(S::Sem::kFragCoord, 0);
            m.emit(Op::kMul, o, S::isrc(fc), S::msrc(m.imm_f(1.0f / 128, 1.0f / 128, 1.0f, 0.25f)));
            coord.make();
        }
        {
            S::Module& m = face.m;
            const S::Dst o = out(face);
            const uint32_t ff = m.input(S::Sem::kFrontFace, 0, S::Interp::kSmooth, 1);
            m.emit(Op::kSel, o, S::isrc(ff, S::swz_rep(0)), S::msrc(m.imm_f(1, 0, 0, 1)), S::msrc(m.imm_f(0, 0, 1, 1)));
            face.make();
        }
        {
            S::Module& m = point.m;
            const S::Dst o = out(point);
            m.emit(Op::kMov, o, S::isrc(m.input(S::Sem::kPointCoord, 0)));
            point.make();
        }
        {
            S::Module& m = kill.m;
            const S::Dst o = out(kill);
            const uint32_t c = m.input(S::Sem::kColor, 0), t = m.temp();
            m.emit(Op::kSlt, S::rdst(t), S::isrc(c), S::msrc(m.imm_f(0.5f, 0.5f, 0.5f, 0.5f)));
            m.emit(Op::kKill, S::Dst{}, S::rsrc(t, S::swz_rep(0)));
            m.emit(Op::kMov, o, S::isrc(c));
            kill.make();
        }
        {
            S::Module& m = depth.m;
            const S::Dst o = out(depth);
            const uint32_t c = m.input(S::Sem::kColor, 0);
            m.emit(Op::kMov, o, S::isrc(c));
            m.emit(Op::kMov, S::odst(m.output(S::Sem::kDepth), 1), S::isrc(c, S::swz_rep(1)));
            depth.make();
        }
    }
};
Programs* g_prog = nullptr;

// ---- one picture on both sides

struct Scene {
    std::unique_ptr<P::State> hw = std::make_unique<P::State>(), sw = std::make_unique<P::State>();
    Target color, zs;
    Buf vb, ib;
    uint32_t off_edges = 0; // pixels allowed to differ in coverage, in 1/1000 of the picture
    int tol = 3, ztol = 24;

    Scene(uint32_t w, uint32_t h, PipeFmt cf = PipeFmt::kR8G8B8A8Unorm, PipeFmt zf = PipeFmt::kZ24UnormS8Uint) : color(w, h, cf), zs(w, h, zf) {
        for (P::State* s : both()) {
            const bool m = s == hw.get();
            s->color[0] = m ? color.hw : color.sw, s->ncolor = 1;
            s->zs = m ? zs.hw : zs.sw;
            s->vp = {0, 0, float(w), float(h), 0, 1};
            for (uint8_t i = 0; i < 3; ++i) s->attrib[i] = {i, 0, PipeFmt::kR32G32B32A32Float, 16u * i};
            s->nattrib = 3;
        }
        sw->rs.subpixel_bits = 4;
        program(g_prog->color);
    }
    std::array<P::State*, 2> both() { return {hw.get(), sw.get()}; }
    template <class F> void set(F&& f) { f(*hw), f(*sw); }
    void program(const Prog& fs) {
        hw->vs = g_prog->vs.hw, hw->fs = fs.hw, sw->vs = g_prog->vs.sw, sw->fs = fs.sw;
        set([&](P::State& s) { s.vs_ir = &g_prog->vs.m, s.fs_ir = &fs.m; });
    }
    void vertices(const std::vector<Vtx>& v) {
        vb.set(v.data(), v.size() * sizeof(Vtx));
        hw->vb[0].mem = vb.hw, sw->vb[0].mem = vb.sw;
        set([](P::State& s) { s.vb[0].stride = sizeof(Vtx); });
    }
    template <class T> void indices(const std::vector<T>& v) {
        ib.set(v.data(), v.size() * sizeof(T));
        hw->ib.mem = ib.hw, sw->ib.mem = ib.sw;
        set([](P::State& s) { s.ib.index_bytes = sizeof(T); });
    }
    void texture(Tex& t) {
        t.sw.samp = t.hw.samp;
        for (int i = 0; i < 4; ++i) t.sw.tex.swizzle[i] = t.hw.tex.swizzle[i];
        t.sw.tex.base_level = t.hw.tex.base_level, t.sw.tex.max_level = t.hw.tex.max_level;
        hw->tex[1][0] = t.hw, sw->tex[1][0] = t.sw;
    }
    bool draw(PipePrim prim, uint32_t first, uint32_t count, bool indexed = false, int32_t base = 0) {
        P::Draw d;
        d.prim = prim, d.first = first, d.count = count, d.indexed = indexed, d.base_vertex = base;
        FbDev& fb = *g_rig->fb;
        const bool ok = fb.pipe_draw(&fb, *hw, d);
        CHECK(ok, "declined: %s %u", fb.pipe_reason ? fb.pipe_reason : "?", fb.pipe_reason_val);
        CHECK(gpu::sw::sw_pipe_draw(nullptr, ~0ull, *sw, d));
        return ok;
    }
    void clear(uint32_t mask, float r, float g, float b, float a, float z = 1.0f, uint8_t s = 0) {
        P::Clear c;
        c.mask = mask, c.color[0] = r, c.color[1] = g, c.color[2] = b, c.color[3] = a, c.depth = z, c.stencil = s;
        FbDev& fb = *g_rig->fb;
        CHECK(fb.pipe_clear(&fb, *hw, c), "declined: %s", fb.pipe_reason ? fb.pipe_reason : "?");
        CHECK(gpu::sw::sw_pipe_clear(nullptr, ~0ull, *sw, c));
    }
    void compare(Target& t, const char* what) { // depth: positions rounded differently show in the slope
        const std::vector<uint8_t> got = t.read();
        uint32_t bad = 0;
        std::string first;
        for (uint32_t y = 0; y < t.hw.height; ++y)
            for (uint32_t x = 0; x < t.hw.width; ++x) {
                const uint8_t *g = got.data() + y * t.sw.pitch + x * t.cpp, *w = t.mem.data() + y * t.sw.pitch + x * t.cpp;
                bool same = true;
                if (t.hw.driver_zs) {
                    if (t.cpp == 2) {
                        same = std::abs(int(g[0] | g[1] << 8) - int(w[0] | w[1] << 8)) <= 1;
                    } else {
                        const uint32_t a = g[0] | g[1] << 8 | g[2] << 16, b = w[0] | w[1] << 8 | w[2] << 16;
                        same = std::abs(int(a) - int(b)) <= ztol && g[3] == w[3];
                    }
                } else if (t.cpp == 2) {
                    const uint32_t a = g[0] | g[1] << 8, b = w[0] | w[1] << 8;
                    same = std::abs(int(a >> 11) - int(b >> 11)) <= 1 && std::abs(int(a >> 5 & 63) - int(b >> 5 & 63)) <= 1 && std::abs(int(a & 31) - int(b & 31)) <= 1;
                } else {
                    for (int k = 0; k < 4; ++k) same &= std::abs(g[k] - w[k]) <= tol;
                }
                if (same) continue;
                if (!bad++) {
                    char b[128];
                    std::snprintf(b, sizeof b, "(%u, %u) %02x%02x%02x%02x want %02x%02x%02x%02x", x, y, g[0], g[1], t.cpp > 2 ? g[2] : 0, t.cpp > 2 ? g[3] : 0, w[0], w[1],
                                  t.cpp > 2 ? w[2] : 0, t.cpp > 2 ? w[3] : 0);
                    first = b;
                }
            }
        CHECK(uint64_t{bad} * 1000 <= uint64_t{off_edges} * t.hw.width * t.hw.height, "%s: %u pixels differ, first %s", what, bad, first.c_str());
    }
    void check() {
        compare(color, "colour"), compare(zs, "depth");
        CHECK(g_model->mem.error.empty(), "model: %s", g_model->mem.error.c_str());
        g_model->mem.error.clear();
    }
};

std::vector<Vtx> quad(float x0, float y0, float x1, float y1, float z, std::array<float, 4> c, float s = 1.0f) {
    auto v = [&](float x, float y, float a, float b) { return Vtx{{x, y, z, 1}, {c[0], c[1], c[2], c[3]}, {a * s, b * s, 0.5f, 5}}; };
    return {v(x0, y0, 0, 0), v(x1, y0, 1, 0), v(x0, y1, 0, 1), v(x1, y1, 1, 1)};
}
// Random triangles whose corners lie in front of the near plane; w varies
std::vector<Vtx> soup(uint32_t n, uint32_t seed, float reach = 0.9f) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> d(-reach, reach), c(0, 1), w(0.5f, 3.0f);
    std::vector<Vtx> v;
    for (uint32_t i = 0; i < n; ++i) {
        const float q = w(rng);
        v.push_back({{d(rng) * q, d(rng) * q, (c(rng) * 1.6f - 0.8f) * q, q}, {c(rng), c(rng), c(rng), c(rng)}, {c(rng) * 2, c(rng) * 2, c(rng), 1 + 9 * c(rng)}});
    }
    return v;
}
constexpr uint32_t kAll = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil;

void test(const char* name) { g_test = name; }

void clears() {
    test("clear");
    for (PipeFmt f : {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm}) {
        Scene s(150, 100, f);
        s.clear(kAll, 0.2f, 0.4f, 0.6f, 0.8f, 0.25f, 0x5a);
        s.check();
        s.set([](P::State& st) { st.scissor_en = true, st.scissor = {33, 17, 70, 60}; });
        s.clear(kAll, 1, 0, 0.5f, 1, 0.75f, 0x11);
        s.check();
        s.set([](P::State& st) { st.scissor_en = false, st.blend[0].color_mask = 5, st.ds.front.writemask = 0x3c, st.ds.back.writemask = 0x3c, st.ds.depth_write = true; });
        s.clear(kAll, 0, 1, 0, 0, 0.5f, 0xff);
        s.clear(abi::kPipeClearStencil | abi::kPipeClearNoMasks, 0, 0, 0, 0, 0, 7);
        s.check();
        s.clear(abi::kPipeClearDepth, 0, 0, 0, 0, 0.125f, 7);
        s.check();
        // the tile buffer's own clear, whole, then each part that a mask forbids it
        test("tile clear");
        const uint64_t quads = g_model->quads;
        s.set([](P::State& st) { st.blend[0].color_mask = 15, st.ds.front.writemask = st.ds.back.writemask = 0xff; });
        s.clear(kAll, 0.9f, 0.3f, 0.1f, 0.5f, 0.375f, 0x42);
        s.check();
        CHECK(g_model->quads == quads, "drawn");
        s.set([](P::State& st) { st.blend[0].color_mask = 13; });
        s.clear(kAll, 0.1f, 0.9f, 0.7f, 0.2f, 0.5f, 0x43);
        s.check();
        s.set([](P::State& st) { st.blend[0].color_mask = 15, st.ds.front.writemask = 0x0f; });
        s.clear(kAll, 0.4f, 0.8f, 0.2f, 0.3f, 0.625f, 0x3c);
        s.check();
        s.set([](P::State& st) { st.ds.front.writemask = 0xff, st.ds.depth_write = false; });
        s.clear(kAll, 0.3f, 0.1f, 0.6f, 0.7f, 0.75f, 0x44);
        s.check();
        s.clear(kAll | abi::kPipeClearNoMasks, 0.6f, 0.5f, 0.4f, 0.3f, 0.875f, 0x45);
        s.vertices(quad(-0.5f, -0.5f, -0.4f, -0.4f, 0, {1, 0, 1, 1}));
        s.set([](P::State& st) { st.scissor_en = true, st.scissor = {30, 20, 20, 20}; }); // touches one tile only
        s.draw(PipePrim::kTriangleStrip, 0, 4);
        s.check();
        test("clear");
    }
}

void triangles() {
    test("triangles");
    Scene s(200, 130);
    s.off_edges = 4;
    s.vertices(soup(90, 1));
    s.draw(PipePrim::kTriangles, 0, 89); // over what the target held; the last one has a vertex too few
    s.check();
    s.clear(kAll, 0, 0, 0, 1);
    s.set([](P::State& st) { st.ds.depth_test = st.ds.depth_write = true; });
    s.draw(PipePrim::kTriangles, 0, 60);
    s.draw(PipePrim::kTriangleStrip, 60, 20);
    s.draw(PipePrim::kTriangleFan, 80, 7);
    s.check();
    for (int k = 0; k < 8; ++k) {
        s.set([&](P::State& st) { st.ds.depth_func = abi::PipeCompare(k), st.ds.depth_write = k & 1; });
        s.draw(PipePrim::kTriangles, 3u * uint32_t(k), 30);
        s.check();
    }
}

void clipping() {
    test("clipping");
    Scene s(128, 128);
    s.off_edges = 12, s.ztol = 20000;
    s.set([](P::State& st) { st.ds.depth_test = st.ds.depth_write = true; });
    for (int half = 0; half < 2; ++half) {
        s.clear(kAll, 0, 0, 0, 1);
        s.vertices(soup(60, 77, 2.2f));
        s.set([&](P::State& st) { st.rs.flags = abi::kPipeRsFrontCcw | (half ? abi::kPipeRsClipHalfZ : 0u); });
        s.draw(PipePrim::kTriangles, 0, 60);
        s.check();
    }
    std::vector<Vtx> v = soup(60, 5, 2.0f);
    for (size_t i = 0; i < v.size(); i += 3) v[i].p[3] = -0.5f, v[i].p[2] = -1.0f; // behind the eye
    s.vertices(v);
    s.set([&](P::State& st) { st.rs.flags = abi::kPipeRsFrontCcw; });
    s.draw(PipePrim::kTriangles, 0, 60);
    s.check();
}

void faces() {
    test("faces");
    Scene s(128, 96);
    s.off_edges = 6;
    s.vertices(soup(45, 9));
    s.program(g_prog->face);
    for (uint32_t flags : {0u, abi::kPipeRsFrontCcw})
        for (int cull = 0; cull < 4; ++cull) {
            s.clear(kAll, 0, 0, 0, 1);
            s.set([&](P::State& st) { st.rs.flags = flags, st.rs.cull = abi::PipeCull(cull); });
            s.draw(PipePrim::kTriangles, 0, 45);
            s.check();
        }
    test("flat shading");
    s.program(g_prog->color);
    for (uint32_t first : {0u, abi::kPipeRsFlatFirst})
        for (PipePrim p : {PipePrim::kTriangles, PipePrim::kTriangleStrip, PipePrim::kTriangleFan, PipePrim::kQuads, PipePrim::kQuadStrip}) {
            s.clear(kAll, 0, 0, 0, 1);
            s.set([&](P::State& st) { st.rs.cull = abi::PipeCull::kNone, st.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsFlatShade | first; });
            s.draw(p, 0, 12);
            s.check();
        }
    test("back colours and clip planes");
    s.off_edges = 12;
    s.set([&](P::State& st) {
        const bool m = &st == s.hw.get();
        st.vs = m ? g_prog->vs_sides.hw : g_prog->vs_sides.sw, st.vs_ir = &g_prog->vs_sides.m;
        st.attrib[0].offset = 16, st.attrib[1].offset = 32, st.attrib[2].offset = 0;
    });
    for (uint32_t planes : {0u, 1u, 6u}) {
        s.clear(kAll, 0, 0, 0, 1);
        s.set([&](P::State& st) { st.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsTwoSide, st.rs.clip_mask = planes; });
        s.draw(PipePrim::kTriangles, 0, 45);
        s.check();
    }
}

void offsets() {
    test("viewport, scissor, depth offset, FragCoord");
    Scene s(180, 120);
    s.off_edges = 5;
    s.vertices(soup(30, 3));
    s.clear(kAll, 0, 0, 0, 1);
    s.set([](P::State& st) {
        st.vp = {20.5f, 110, 140, -90, 0.25f, 0.75f}, st.scissor_en = true, st.scissor = {30, 25, 101, 70};
        st.ds.depth_test = st.ds.depth_write = true;
    });
    s.draw(PipePrim::kTriangles, 0, 30);
    s.check();
    for (uint32_t low : {0u, abi::kPipeRsFragCoordLowerLeft}) {
        s.program(g_prog->coord);
        s.tol = 4;
        s.set([&](P::State& st) { st.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsOffsetFill | low, st.rs.offset_factor = -1.5f, st.rs.offset_units = -64.0f; });
        s.draw(PipePrim::kTriangles, 0, 30);
        s.check();
    }
}

void blending() {
    test("blending");
    for (PipeFmt f : {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm}) {
        Scene s(96, 96, f);
        s.off_edges = 6, s.tol = 5;
        s.vertices(soup(30, 21));
        s.clear(kAll, 0.3f, 0.6f, 0.1f, 0.5f);
        using F = abi::PipeBlendFactor;
        const F src[4] = {F::kSrcAlpha, F::kOne, F::kDstColor, F::kConstColor}, dst[4] = {F::kOneMinusSrcAlpha, F::kOne, F::kZero, F::kOneMinusDstAlpha};
        for (int k = 0; k < 4; ++k) {
            s.set([&](P::State& st) {
                P::Blend& b = st.blend[0];
                b.enable = true, b.src_rgb = b.src_a = src[k], b.dst_rgb = b.dst_a = dst[k], b.eq_rgb = k == 3 ? abi::PipeBlendEq::kReverseSubtract : abi::PipeBlendEq::kAdd;
                st.blend_color[0] = 0.5f, st.blend_color[1] = 0.25f, st.blend_color[2] = 0.75f, st.blend_color[3] = 1;
                b.color_mask = k == 1 ? 0xb : 0xf;
            });
            s.draw(PipePrim::kTriangles, 0, 6); // few layers: rounding adds up
            s.check();
        }
    }
}

void stencil() {
    test("stencil");
    Scene s(128, 128);
    s.off_edges = 6, s.ztol = 8000;
    s.vertices(soup(60, 33));
    s.clear(kAll, 0, 0, 0, 1, 1.0f, 3);
    using O = abi::PipeStencilOp;
    s.set([](P::State& st) {
        st.ds.depth_test = st.ds.depth_write = st.ds.stencil = true;
        st.ds.front = {abi::PipeCompare::kGreaterEqual, O::kInvert, O::kIncrSat, O::kReplace, 0x25, 0x3f, 0xff};
        st.ds.back = {abi::PipeCompare::kNotEqual, O::kZero, O::kDecrWrap, O::kIncrWrap, 0x03, 0xff, 0xff};
    });
    s.draw(PipePrim::kTriangles, 0, 30);
    s.check();
    s.set([](P::State& st) { st.ds.front.writemask = 0x5a, st.ds.back.writemask = 0x0f; }); // needs the third word
    s.draw(PipePrim::kTriangles, 30, 30);
    s.check();
    s.set([](P::State& st) { st.ds.back = st.ds.front, st.ds.back.writemask = st.ds.front.writemask = 3, st.ds.depth_test = false; });
    s.draw(PipePrim::kTriangles, 0, 60);
    s.check();
    s.set([](P::State& st) { st.ds.depth_test = true, st.ds.back.writemask = 0x70, st.ds.back.ref = 0xa5; }); // a mask of the back only
    s.draw(PipePrim::kTriangles, 0, 60);
    s.check();
    test("stencil of failing depth"); // early Z must not take the fragments
    s.clear(kAll, 0, 0, 0, 1, 0.5f, 3);
    s.set([](P::State& st) {
        st.ds.depth_test = true, st.ds.depth_write = false, st.ds.depth_func = abi::PipeCompare::kLess;
        st.ds.front = st.ds.back = {abi::PipeCompare::kAlways, O::kKeep, O::kIncrWrap, O::kKeep, 0, 0xff, 0xff};
    });
    s.draw(PipePrim::kTriangles, 0, 60);
    s.check();
    test("shadow volume");
    g_model->two_sided[0] = g_model->two_sided[1] = false;
    s.set([](P::State& st) { st.blend[0].color_mask = 0, st.ds.back.zfail = O::kDecrWrap; });
    s.draw(PipePrim::kTriangles, 0, 60);
    s.check();
    for (abi::PipeCull c : {abi::PipeCull::kBack, abi::PipeCull::kFront}) {
        s.set([&](P::State& st) { st.rs.cull = c, st.ds.front.func = abi::PipeCompare::kNotEqual, st.ds.back.zpass = O::kInvert, st.ds.back.mask = 1; });
        s.draw(PipePrim::kTriangles, 0, 60);
        s.check();
    }
    CHECK(!(g_model->two_sided[0] && g_model->two_sided[1]), "HW-2924");
}

void shaders() {
    test("early Z");
    {
        Scene s(100, 100);
        s.off_edges = 6, s.ztol = 8000;
        s.vertices(soup(90, 45));
        s.set([](P::State& st) { st.ds.depth_test = st.ds.depth_write = true; });
        const uint64_t before = g_model->early_killed;
        // the direction of the test changes between draws, the shadow has to follow
        for (abi::PipeCompare f : {abi::PipeCompare::kLess, abi::PipeCompare::kGreater, abi::PipeCompare::kLessEqual, abi::PipeCompare::kAlways, abi::PipeCompare::kLess}) {
            s.set([&](P::State& st) { st.ds.depth_func = f; });
            s.draw(PipePrim::kTriangles, 15u * (uint32_t(f) % 5), 30);
        }
        s.check();
        CHECK(g_model->early_killed > before, "no early Z");
    }
    test("discard and depth output");
    Scene s(100, 100);
    s.off_edges = 6;
    s.vertices(soup(30, 41));
    s.clear(kAll, 0, 0, 0, 1);
    s.set([](P::State& st) { st.ds.depth_test = st.ds.depth_write = true; });
    s.program(g_prog->kill);
    s.draw(PipePrim::kTriangles, 0, 30);
    s.check();
    s.program(g_prog->depth);
    s.draw(PipePrim::kTriangles, 0, 30);
    s.check();
}

void textures() {
    test("textures");
    using W = abi::PipeWrap;
    using M = abi::PipeMipFilter;
    constexpr auto kLin = abi::PipeFilter::kLinear, kNear = abi::PipeFilter::kNearest;
    Scene s(160, 160);
    s.program(g_prog->tex);
    s.tol = 4, s.off_edges = 3;
    struct Case {
        PipeFmt fmt;
        uint32_t w, h, levels;
    };
    const Case cases[] = {{PipeFmt::kR8G8B8A8Unorm, 64, 64, 7}, {PipeFmt::kB8G8R8A8Unorm, 100, 37, 1}, {PipeFmt::kB5G6R5Unorm, 32, 128, 1}, {PipeFmt::kB4G4R4A4Unorm, 16, 16, 1},
                          {PipeFmt::kB5G5R5A1Unorm, 40, 24, 1}, {PipeFmt::kR8Unorm, 70, 70, 1}, {PipeFmt::kR8G8Unorm, 33, 90, 1}, {PipeFmt::kR8G8B8A8Unorm, 100, 60, 6}};
    for (const Case& c : cases) {
        Tex t(abi::PipeTexTarget::k2D, c.fmt, c.w, c.h, c.levels, 5);
        for (int k = 0; k < 6; ++k) {
            static const W kWrap[6] = {W::kRepeat, W::kClampToEdge, W::kMirroredRepeat, W::kClampToBorder, W::kClamp, W::kMirrorClampToEdge};
            // a power of two the texel grid shares with the pixels: nearest samples stay off its edges
            s.vertices(quad(-0.97f, -0.93f, 0.91f, 0.95f, 0, {1, 1, 1, 1}, k == 1 ? 1.0f : k == 2 ? 0.31f : 2.13f));
            t.samp().wrap[0] = kWrap[k], t.samp().wrap[1] = kWrap[(k * 5 + 1) % 6];
            t.samp().min = t.samp().mag = k & 1 ? kNear : kLin, t.samp().mip = c.levels > 1 ? (k < 3 ? M::kLinear : M::kNearest) : M::kNone;
            t.samp().border[0] = 1, t.samp().border[1] = 0.5f, t.samp().border[2] = 0.25f, t.samp().border[3] = 0.75f;
            t.hw.tex.base_level = c.levels > 1 ? uint32_t(k) % 3 : 0, t.hw.tex.max_level = c.levels > 1 && k == 4 ? 3 : 1000;
            t.samp().min_lod = k == 5 ? 0.75f : -1000.0f;
            t.hw.tex.swizzle[0] = k == 3 ? abi::kPipeSwzB : abi::kPipeSwzR, t.hw.tex.swizzle[2] = k == 3 ? abi::kPipeSwz1 : abi::kPipeSwzB;
            s.texture(t);
            s.clear(kAll, 0, 0, 0, 1);
            s.draw(PipePrim::kTriangleStrip, 0, 4);
            g_test = "texture " + std::to_string(c.w) + "x" + std::to_string(c.h) + " sampler " + std::to_string(k);
            s.check();
        }
    }
    test("LOD limits and bias");
    {
        Tex t(abi::PipeTexTarget::k2D, PipeFmt::kR8G8B8A8Unorm, 128, 128, 8, 5);
        t.samp().min = t.samp().mag = kNear, t.samp().mip = M::kNearest;
        const float lods[][3] = {{1.75f, 1000, 0}, {-1000, 1.25f, 0}, {-1000, 1000, 1.6f}, {1.8f, 2.3f, -3}};
        for (const auto& l : lods) {
            t.samp().min_lod = l[0], t.samp().max_lod = l[1], t.samp().lod_bias = l[2];
            for (float scale : {1.0f, 3.7f}) {
                s.vertices(quad(-0.97f, -0.93f, 0.91f, 0.95f, 0, {1, 1, 1, 1}, scale));
                s.texture(t);
                s.draw(PipePrim::kTriangleStrip, 0, 4);
                s.check();
            }
        }
    }
    test("mirrored once, sRGB border");
    {
        Tex t(abi::PipeTexTarget::k2D, PipeFmt::kR8G8B8A8Srgb, 32, 32, 1, 5);
        t.samp().mip = M::kNone, t.samp().min = t.samp().mag = kNear;
        t.samp().border[0] = 0.7f, t.samp().border[1] = 0.2f, t.samp().border[2] = 0.05f, t.samp().border[3] = 0.5f;
        s.vertices(quad(-0.97f, -0.93f, 0.91f, 0.95f, 0, {1, 1, 1, 1}, -1.31f));
        for (W w : {W::kMirrorClampToEdge, W::kClampToBorder}) {
            t.samp().wrap[0] = t.samp().wrap[1] = w;
            s.texture(t);
            s.draw(PipePrim::kTriangleStrip, 0, 4);
            s.check();
        }
    }
    test("texture and colour");
    {
        Tex t(abi::PipeTexTarget::k2D, PipeFmt::kR8G8B8A8Unorm, 128, 32, 1, 5);
        s.program(g_prog->texmod);
        t.samp().mip = M::kNone, t.samp().min = kLin;
        s.texture(t);
        s.vertices(soup(12, 13));
        s.draw(PipePrim::kTriangles, 0, 12);
        s.check();
    }
    test("cube map");
    {
        Tex t(abi::PipeTexTarget::kCube, PipeFmt::kR8G8B8A8Unorm, 32, 32, 6, 5);
        s.program(g_prog->cube);
        t.samp().mip = M::kNearest, t.samp().min = t.samp().mag = kNear, t.samp().cube_faces = true;
        s.texture(t);
        for (int f = 0; f < 6; ++f) {
            std::vector<Vtx> v = quad(-0.9f, -0.9f, 0.9f, 0.9f, 0, {1, 1, 1, 1});
            for (Vtx& q : v) {
                const float a = q.t[0] * 1.9f - 0.95f, b = q.t[1] * 1.8f - 0.9f, m = f & 1 ? -1.0f : 1.0f;
                const float d[3][3] = {{m, a, b}, {a, m, b}, {a, b, m}};
                std::copy(d[f / 2], d[f / 2] + 3, q.t);
            }
            s.vertices(v);
            s.draw(PipePrim::kTriangleStrip, 0, 4);
            s.check();
        }
    }
    test("shadow map");
    {
        Tex t(abi::PipeTexTarget::k2D, PipeFmt::kZ24UnormS8Uint, 64, 64, 1, 5);
        s.program(g_prog->shadow);
        t.samp().mip = M::kNone, t.samp().min = t.samp().mag = kNear, t.samp().compare = uint32_t(abi::PipeCompare::kLessEqual);
        s.texture(t);
        s.vertices(quad(-0.97f, -0.93f, 0.91f, 0.95f, 0, {1, 1, 1, 1}));
        s.draw(PipePrim::kTriangleStrip, 0, 4);
        s.check();
    }
}

void indexing() {
    test("indices");
    Scene s(140, 90);
    s.off_edges = 5;
    s.vertices(soup(300, 51, 0.9f));
    s.clear(kAll, 0, 0, 0, 1);
    std::mt19937 rng(8);
    std::vector<uint8_t> i8;
    std::vector<uint16_t> i16;
    std::vector<uint32_t> i32;
    for (int i = 0; i < 60; ++i) i8.push_back(uint8_t(rng() % 200)), i16.push_back(uint16_t(rng() % 300)), i32.push_back(rng() % 300);
    s.indices(i8), s.draw(PipePrim::kTriangles, 3, 24, true, 7), s.check();
    s.indices(i16), s.draw(PipePrim::kTriangleStrip, 1, 20, true), s.check();
    s.indices(i32), s.draw(PipePrim::kTriangles, 0, 30, true), s.check();
    s.indices(i32), s.draw(PipePrim::kQuads, 0, 32, true), s.check();
    i16[9] = i16[20] = 0xffff;
    s.set([](P::State& st) { st.ib.restart = true, st.ib.restart_index = 0xffff; });
    s.indices(i16), s.draw(PipePrim::kTriangleStrip, 0, 40, true), s.check();
    test("primitives of the CPU");
    s.set([](P::State& st) { st.ib.restart = false; });
    s.draw(PipePrim::kQuads, 0, 16), s.draw(PipePrim::kQuadStrip, 20, 9), s.draw(PipePrim::kPolygon, 40, 6), s.check();
}

void large() {
    test("more vertices than 16 bits");
    Scene s(128, 128);
    s.off_edges = 5;
    // tiny triangles far beyond 65535 vertices
    std::vector<Vtx> v;
    std::mt19937 rng(2);
    std::uniform_real_distribution<float> d(-0.9f, 0.9f);
    for (int i = 0; i < 24000; ++i) {
        const float x = d(rng), y = d(rng);
        for (int k = 0; k < 3; ++k) v.push_back({{x + (k == 1) * 0.04f, y + (k == 2) * 0.04f, 0, 1}, {float(i % 7) / 6, float(i % 5) / 4, float(i % 3) / 2, 1}, {}});
    }
    s.vertices(v);
    s.clear(kAll, 0, 0, 0, 1);
    s.draw(PipePrim::kTriangles, 0, uint32_t(v.size()));
    s.check();
    s.draw(PipePrim::kTriangleStrip, 100, 66001);
    s.off_edges = 12;
    s.check();
    test("strips cut in pieces"); // all that shows lies around the cut
    {
        std::vector<Vtx> w(66001, Vtx{{0, 0, 0, 1}, {}, {}});
        const std::vector<Vtx> big = soup(24, 8);
        std::copy(big.begin(), big.end(), w.begin() + 65535 - 12);
        s.vertices(w);
        s.set([](P::State& st) { st.rs.cull = abi::PipeCull::kBack; });
        for (uint32_t first = 0; first < 4; ++first) {
            s.clear(kAll, 0, 0, 0, 1);
            s.draw(PipePrim::kTriangleStrip, first, 66001 - first);
            s.check();
            s.clear(kAll, 0, 0, 0, 1);
            s.draw(PipePrim::kLineStrip, first, 66001 - first);
            s.off_edges = 1; // less than one line
            s.check();
            s.off_edges = 12;
        }
        s.set([](P::State& st) { st.rs.cull = abi::PipeCull::kNone; });
        s.vertices(v);
    }
    test("many draws");
    s.clear(kAll, 0, 0, 0, 1);
    for (uint32_t i = 0; i < 9000; ++i) s.draw(PipePrim::kTriangles, 3 * i, 3);
    s.check();
}

void lines_points() {
    test("points");
    Scene s(128, 128);
    std::vector<Vtx> v;
    std::mt19937 rng(4);
    // corners between the pixel centres
    for (int i = 0; i < 24; ++i) {
        auto at = [&] { return (float(rng() % 100 + 14) + 0.25f) / 64.0f - 1.0f; };
        v.push_back({{at(), at(), 0, 1}, {float(i & 1), float(i >> 1 & 1), 0.5f, 1}, {0, 0, 0, float(2 + i % 9)}});
    }
    s.vertices(v);
    for (uint32_t prog : {0u, abi::kPipeRsProgPointSize})
        for (uint32_t low : {0u, abi::kPipeRsPointSpriteLowerLeft}) {
            s.clear(kAll, 0, 0, 0, 1);
            s.program(g_prog->point);
            s.set([&](P::State& st) { st.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsPointSprite | prog | low, st.rs.point_size = 7; });
            s.draw(PipePrim::kPoints, 0, 24);
            s.check();
        }
    test("points without a size"); // reference and hardware may draw a pixel or none
    for (Vtx& p : v) p.t[3] = 0;
    s.vertices(v);
    s.off_edges = 3;
    s.clear(kAll, 0, 0, 0, 1);
    s.draw(PipePrim::kPoints, 0, 24);
    s.check();
    test("lines");
    s.program(g_prog->color);
    s.off_edges = 12;
    for (PipePrim p : {PipePrim::kLines, PipePrim::kLineStrip, PipePrim::kLineLoop})
        for (float width : {1.0f, 3.0f}) {
            s.clear(kAll, 0, 0, 0, 1);
            s.set([&](P::State& st) { st.rs.flags = abi::kPipeRsFrontCcw, st.rs.line_width = width; });
            s.draw(p, 0, 8);
            s.draw(PipePrim::kLineLoop, 10, 2);
            s.check();
        }
    test("stippled lines and outlines");
    s.off_edges = 25;
    s.clear(kAll, 0, 0, 0, 1);
    s.set([&](P::State& st) { st.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsLineStipple, st.rs.line_width = 1, st.rs.line_pattern = 0x0f0f, st.rs.line_factor = 2; });
    s.draw(PipePrim::kLineStrip, 0, 6);
    s.set([&](P::State& st) { st.rs.flags = abi::kPipeRsFrontCcw, st.rs.poly_front = st.rs.poly_back = abi::PipePolyMode::kLine; });
    s.vertices(soup(30, 71));
    s.draw(PipePrim::kTriangles, 0, 9);
    s.set([&](P::State& st) { st.rs.poly_front = abi::PipePolyMode::kFill, st.rs.poly_back = abi::PipePolyMode::kLine; });
    s.draw(PipePrim::kTriangles, 9, 13); // and a vertex too many
    s.check();
    test("outlines with stencil and offset");
    s.set([&](P::State& st) {
        using O = abi::PipeStencilOp;
        st.ds.stencil = true, st.ds.depth_test = st.ds.depth_write = true, st.ds.depth_func = abi::PipeCompare::kLessEqual;
        st.ds.front = {abi::PipeCompare::kAlways, O::kKeep, O::kKeep, O::kReplace, 0x21, 0xff, 0xff};
        st.ds.back = {abi::PipeCompare::kAlways, O::kKeep, O::kKeep, O::kReplace, 0x42, 0xff, 0xff};
        st.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetFill, st.rs.offset_units = 4000, st.rs.offset_factor = 0;
    });
    s.ztol = 20000;
    s.clear(kAll | abi::kPipeClearNoMasks, 0, 0, 0, 1);
    s.draw(PipePrim::kTriangles, 0, 30);
    s.off_edges = 3;
    s.check();
    s.set([](P::State& st) { st.ds.stencil = st.ds.depth_test = false; });
    test("polygon stipple");
    s.off_edges = 8;
    s.set([&](P::State& st) {
        st.rs.poly_front = st.rs.poly_back = abi::PipePolyMode::kFill, st.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsPolyStipple;
        for (uint32_t i = 0; i < 32; ++i) st.rs.poly_stipple[i] = i & 2 ? 0xf0f01234u : 0x0ff0c3a5u;
    });
    s.clear(kAll, 0, 0, 0, 1);
    s.draw(PipePrim::kTriangles, 0, 12);
    s.check();
}

void targets() {
    test("Z16 and no depth");
    {
        Scene s(77, 55, PipeFmt::kR8G8B8A8Unorm, PipeFmt::kZ16Unorm);
        s.off_edges = 8;
        s.vertices(soup(30, 61));
        s.set([](P::State& st) { st.ds.depth_test = st.ds.depth_write = true; });
        s.clear(kAll, 0, 0, 0, 1);
        s.draw(PipePrim::kTriangles, 0, 30);
        s.check();
        s.set([](P::State& st) { st.zs = {}; });
        s.draw(PipePrim::kTriangles, 0, 12);
        s.check();
        s.set([&](P::State& st) { st.zs = &st == s.hw.get() ? s.zs.hw : s.zs.sw, st.ncolor = 0, st.color[0] = {}; });
        s.draw(PipePrim::kTriangles, 9, 12);
        s.check();
    }
    test("faces of a cube map as targets");
    {
        Tex t(abi::PipeTexTarget::kCube, PipeFmt::kR8G8B8A8Unorm, 64, 64, 3, 19);
        for (uint32_t face = 0; face < 6; ++face) {
            const uint32_t l = face % 3, n = 64u >> l;
            Scene s(n, n);
            P::Surface& h = s.hw->color[0];
            h = {}, h.mem = t.hw.tex.mem, h.fmt = t.hw.tex.fmt, h.width = h.height = n, h.tex_width = h.tex_height = 64, h.levels = 3, h.level = l, h.layer = face;
            h.target = abi::PipeTexTarget::kCube;
            s.clear(kAll | abi::kPipeClearNoMasks, 0.1f * float(face), 1, 0, 1);
            std::vector<uint8_t> got(size_t{n} * n * 4);
            CHECK(g_rig->fb->pipe_tex_read(g_rig->fb.get(), t.hw.tex, l, face, 0, 0, n, n, got.data()));
            CHECK(got == s.color.mem, "face %u", face);
        }
    }
    test("levels of a texture with a depth image");
    for (uint32_t w : {100u, 128u}) {
        Tex t(abi::PipeTexTarget::k2D, PipeFmt::kR8G8B8A8Unorm, w, 200, 5, 9);
        for (uint32_t l = 0; l < 4; ++l) {
            Scene s(w >> l, 200u >> l);
            s.off_edges = 20;
            s.vertices(soup(30, 62));
            P::Surface &h = s.hw->color[0], &q = s.sw->color[0];
            h = {}, h.mem = t.hw.tex.mem, h.fmt = t.hw.tex.fmt, h.width = w >> l, h.height = 200 >> l, h.tex_width = w, h.tex_height = 200, h.levels = 5, h.level = l;
            q.mem = {t.sw.tex.mem.vram + P::linear_offset(t.sw.tex, l, 0), size_t{w >> l} * 4 * (200 >> l)}, q.pitch = (w >> l) * 4;
            s.set([](P::State& st) { st.ds.depth_test = st.ds.depth_write = true, st.ds.depth_func = abi::PipeCompare::kLessEqual; });
            s.clear(abi::kPipeClearDepth, 0, 0, 0, 1);
            s.draw(PipePrim::kTriangles, 0, 30);
            std::vector<uint8_t> got(size_t{w >> l} * 4 * (200 >> l));
            CHECK(g_rig->fb->pipe_tex_read(g_rig->fb.get(), t.hw.tex, l, 0, 0, 0, w >> l, 200 >> l, got.data()));
            uint32_t bad = 0;
            const uint8_t* want = reinterpret_cast<const uint8_t*>(uintptr_t(q.mem.vram));
            for (size_t i = 0; i < got.size(); i += 4) {
                bool same = true;
                for (size_t k = 0; k < 4; ++k) same &= std::abs(got[i + k] - want[i + k]) <= 4;
                bad += !same;
            }
            CHECK(bad * 1000 <= 20 * got.size() / 4, "level %u of width %u: %u pixels differ", l, w, bad);
            s.check();
        }
    }
}

void blits() {
    test("blits");
    FbDev& fb = *g_rig->fb;
    Scene s(kDispW, kDispH);
    s.vertices(soup(30, 15)), s.off_edges = 4;
    s.clear(kAll, 0.1f, 0.2f, 0.3f, 1);
    s.draw(PipePrim::kTriangles, 0, 30);
    // to the linear rows of the display
    P::Surface disp;
    disp.mem = {0, fb.vram_bytes}, disp.width = kDispW, disp.height = kDispH, disp.pitch = kDispW * 4, disp.fmt = PipeFmt::kR8G8B8A8Unorm;
    auto want = [&](uint32_t x, uint32_t y) { return s.color.mem.data() + (y * kDispW + x) * 4; };
    auto shown = [&](uint32_t x, uint32_t y) { return reinterpret_cast<const uint8_t*>(const_cast<const uint32_t*>(fb.pixels)) + (y * kDispW + x) * 4; };
    const P::Rect all{0, 0, kDispW, kDispH};
    auto differ = [&](bool mx, bool my) {
        uint32_t bad = 0;
        for (uint32_t y = 0; y < kDispH; ++y)
            for (uint32_t x = 0; x < kDispW; ++x)
                for (int k = 0; k < 4; ++k) bad += std::abs(shown(x, y)[k] - want(mx ? kDispW - 1 - x : x, my ? kDispH - 1 - y : y)[k]) > 3;
        return bad;
    };
    CHECK(fb.pipe_blit(&fb, disp, all, s.color.hw, all, abi::PipeFilter::kNearest, false, false));
    fb.hw_wait_idle(&fb);
    CHECK(differ(false, false) < 900, "%u", differ(false, false));
    CHECK(fb.pipe_blit(&fb, disp, all, s.color.hw, all, abi::PipeFilter::kNearest, true, true));
    fb.hw_wait_idle(&fb);
    CHECK(differ(true, true) < 900, "%u", differ(true, true));
    // and back, from linear rows
    s.color.fill();
    CHECK(fb.pipe_blit(&fb, s.color.hw, all, disp, all, abi::PipeFilter::kNearest, true, true));
    for (size_t i = 0; i < s.color.mem.size(); ++i) s.color.mem[i] = 0;
    std::vector<uint8_t> got = s.color.read();
    uint32_t bad = 0;
    for (uint32_t y = 0; y < kDispH; ++y)
        for (uint32_t x = 0; x < kDispW; ++x) bad += std::memcmp(got.data() + (y * kDispW + x) * 4, shown(kDispW - 1 - x, kDispH - 1 - y), 4) != 0;
    CHECK(!bad, "%u", bad);
    test("depth copies");
    Target other(kDispW, kDispH, PipeFmt::kZ24UnormS8Uint);
    CHECK(fb.pipe_blit(&fb, other.hw, {10, 20, 200, 100}, s.zs.hw, {30, 5, 200, 100}, abi::PipeFilter::kNearest, false, false));
    CHECK(gpu::sw::sw_pipe_blit(nullptr, ~0ull, other.sw, {10, 20, 200, 100}, s.zs.sw, {30, 5, 200, 100}, abi::PipeFilter::kNearest));
    const uint32_t edges = s.off_edges;
    s.off_edges = edges, s.compare(other, "copied depth");
    CHECK(g_model->mem.error.empty(), "model: %s", g_model->mem.error.c_str());
    g_model->mem.error.clear();
}

void order() {
    test("render to texture, buffers changed between draws");
    FbDev& fb = *g_rig->fb;
    Scene a(64, 64), b(128, 128);
    a.vertices(soup(12, 90)), a.off_edges = 5, b.off_edges = 5, b.tol = 4;
    Tex t(abi::PipeTexTarget::k2D, PipeFmt::kR8G8B8A8Unorm, 64, 64, 1, 1);
    for (int i = 0; i < 5; ++i) {
        a.clear(kAll, 0.2f * float(i), 0.5f, 0, 1);
        a.draw(PipePrim::kTriangles, 0, 12);
        P::TexBinding h, w;
        h.tex.mem = a.color.hw.mem, h.tex.fmt = PipeFmt::kR8G8B8A8Unorm, h.tex.width = h.tex.height = 64, h.tex.tiling = a.color.hw.tiling;
        h.samp.wrap[0] = h.samp.wrap[1] = abi::PipeWrap::kClampToEdge;
        h.samp.min = h.samp.mag = abi::PipeFilter::kNearest, h.samp.mip = abi::PipeMipFilter::kNone;
        w = h, w.tex.mem = a.color.sw.mem, w.tex.tiling = 0;
        b.hw->tex[1][0] = h, b.sw->tex[1][0] = w;
        b.program(g_prog->tex);
        b.vertices(quad(-0.922f + 0.09375f * float(i), -0.9f, 0.4f, 0.9f, 0, {1, 1, 1, 1}));
        b.draw(PipePrim::kTriangleStrip, 0, 4);
        // the GPU still reads the vertices: the write has to wait, or come behind the draw
        std::vector<Vtx> v = soup(12, 91 + uint32_t(i));
        CHECK(fb.pipe_write(&fb, a.vb.hw.vram, v.data(), uint32_t(v.size() * sizeof(Vtx))));
        std::memcpy(a.vb.data.data(), v.data(), v.size() * sizeof(Vtx));
    }
    b.check(), a.check();
    test("fences");
    P::Query* q = fb.pipe_query_create(&fb, abi::PipeQueryType::kFence, 0);
    CHECK(q && fb.pipe_query_begin(&fb, q));
    a.draw(PipePrim::kTriangles, 0, 12);
    const uint64_t frames = g_model->frames;
    CHECK(fb.pipe_query_end(&fb, q));
    uint64_t v = 0;
    CHECK(fb.pipe_query_result(&fb, q, true, v) == fb::QueryState::kReady && v == 1);
    CHECK(g_model->frames > frames, "the fence is before its work");
    fb.pipe_query_destroy(&fb, q);
    a.check();
    const uint64_t token = fb.hw_fence(&fb);
    for (int i = 0; i < 100 && !fb.hw_fence_passed(&fb, token); ++i) {}
    CHECK(fb.hw_fence_passed(&fb, token));
}

int run(uint32_t alias, const std::string& only) {
    struct {
        const char* name;
        void (*run)();
    } tests[] = {{"clears", clears},     {"triangles", triangles}, {"clipping", clipping}, {"faces", faces}, {"offsets", offsets}, {"blending", blending}, {"stencil", stencil},
                 {"shaders", shaders},   {"textures", textures},   {"indexing", indexing}, {"large", large}, {"lines", lines_points}, {"targets", targets}, {"blits", blits},
                 {"order", order}};
    Rig rig(alias);
    g_rig = &rig;
    // VC4_CAPS_OUT=file: the caps for gl_glsl_test caps (tests/host/run_tests.sh)
    if (const char* out = std::getenv("VC4_CAPS_OUT")) {
        abi::PipeCaps caps{};
        rig.fb->pipe_caps(rig.fb.get(), caps);
        CHECK(write_caps_file(out, caps, [&](PipeFmt f) { return rig.fb->pipe_fmt_caps(rig.fb.get(), f); }));
    }
    test("self test");
    CHECK(selftest(rig.d, g_pipe.queue));
    {
        Programs progs;
        g_prog = &progs;
        for (auto& t : tests)
            if (only.empty() || only == t.name) t.run();
    }
    rig.fb->hw_wait_idle(rig.fb.get());
    test("end");
    CHECK(!rig.fb->sys_used, "%llu bytes not given back", (unsigned long long)rig.fb->sys_used);
    CHECK(!g_pipe.queue.hangs && !g_reports, "hangs %u reports %d", g_pipe.queue.hangs, g_reports);
    std::printf("alias %08x: %llu frames, %llu binnings, %llu primitives, %llu tiles, %llu loads, %llu stores, %llu quads\n", alias, (unsigned long long)rig.model.frames,
                (unsigned long long)rig.model.bins, (unsigned long long)rig.model.prims, (unsigned long long)rig.model.tiles_done, (unsigned long long)rig.model.loads,
                (unsigned long long)rig.model.stores, (unsigned long long)rig.model.quads);
    std::printf("%s: %d checks, %d failures\n", g_fail ? "FAIL" : "PASS", g_checks, g_fail);
    return g_fail != 0;
}

} // namespace

// draw_test [test [alias]]: the BCM2835 has another bus alias than its successors
int main(int argc, char** argv) {
    return run(argc > 2 ? uint32_t(std::strtoul(argv[2], nullptr, 16)) : 0xc0000000u, argc > 1 ? argv[1] : "");
}
