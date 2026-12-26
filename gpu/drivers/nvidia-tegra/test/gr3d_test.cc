// Host tests of the Tegra20/30 3D part: register streams of draws, uploads, texture layouts and descriptors, clears
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "host_alloc.h"
#include "emu.h"
#include "core/shader/glsl.h"
#include "drivers/nvidia-tegra/accel2d.h"
#include "drivers/nvidia-tegra/gr3d_draw.h"
#include <memory>
#include <random>

using namespace fb::tegra;
using namespace fb::tegra::gr3d;
namespace P = gpu::pipe;
namespace S = gpu::shader;
using abi::PipeFmt;
using abi::PipePrim;

static int g_fail = 0, g_checks = 0;
#define CHECK(c)                                                                            \
    do {                                                                                    \
        ++g_checks;                                                                         \
        if (!(c)) ++g_fail, std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c);    \
    } while (0)
#define CHECK_EQ(a, b)                                                                                            \
    do {                                                                                                          \
        ++g_checks;                                                                                               \
        const auto va_ = (a);                                                                                     \
        const auto vb_ = (b);                                                                                     \
        if (!(va_ == vb_))                                                                                        \
            ++g_fail, std::fprintf(stderr, "%s:%d: %s == %s: 0x%llx != 0x%llx\n", __FILE__, __LINE__, #a, #b,     \
                                   static_cast<unsigned long long>(va_), static_cast<unsigned long long>(vb_));   \
    } while (0)

namespace {

uint32_t f2u(float f) { return __builtin_bit_cast(uint32_t, f); }

// ---- GR3D decoder: register files of both units, upload memories, the fetched FP chunk blocks ----

struct Mem {
    std::vector<uint32_t> w;
    uint32_t at = 0;
    void put(uint32_t v) {
        if (w.size() <= at) w.resize(at + 1u);
        w[at++] = v;
    }
};

struct Snapshot {
    std::vector<uint32_t> regs; // unit 0
    std::vector<uint32_t> regs1;
    std::vector<uint32_t> vp_const;
};

struct G3 {
    emu::Model* m = nullptr;
    size_t done = 0;
    uint32_t mask = 3;
    std::vector<uint32_t> r[2] = {std::vector<uint32_t>(0x1000), std::vector<uint32_t>(0x1000)};
    Mem vp_inst, vp_const;
    Mem pseq, msched, mfu, tex, asched, alu, comp, dw;
    std::vector<Snapshot> draws;
    struct Chunk {
        std::vector<uint32_t> pseq, msched, mfu, tex, asched, alu, comp, dw, consts;
    };
    std::vector<Chunk> chunks;
    uint32_t unit_setup[2] = {};
    std::string error;

    void reset_fp() { pseq.at = msched.at = tex.at = asched.at = comp.at = dw.at = 0; }
    void write(uint32_t reg, uint32_t v) {
        if (reg >= 0x1000) return void(error = "register out of range");
        if (reg == 0xb00) mask = v & 3u;
        for (uint32_t u = 0; u < 2; ++u)
            if (mask >> u & 1u || reg == 0xb00) r[u][reg] = v;
        if (reg == 0xe41) {
            for (uint32_t u = 0; u < 2; ++u)
                if (mask >> u & 1u) unit_setup[u] = v;
        }
        switch (reg) {
        case 0x205: vp_inst.at = v * 4u; break;
        case 0x206: vp_inst.put(v); break;
        case 0x207: vp_const.at = v; break;
        case 0x208: vp_const.put(v); break;
        case 0xe22: reset_fp(); break;
        case 0x603: mfu.at = 0; break;
        case 0x803: alu.at = 0; break;
        case 0x541: pseq.put(v); break;
        case 0x601: msched.put(v); break;
        case 0x604: mfu.put(v); break;
        case 0x701: tex.put(v); break;
        case 0x801: asched.put(v); break;
        case 0x804: alu.put(v); break;
        case 0x806: comp.put(v); break;
        case 0x901: dw.put(v); break;
        case 0x123: draw(); break;
        default: break;
        }
    }
    // the program sequencer fetches the register blocks of 0x520's list
    void fetch() {
        for (uint32_t e = 0; e < 8; ++e) {
            const uint32_t hdr = r[0][0x520 + e * 4u];
            if (hdr >> 28 != 1) break;
            const uint32_t words = hdr & 0xffffu, at = r[0][0x521 + e * 4u];
            std::vector<uint32_t> blk(words);
            for (uint32_t i = 0; i < words; ++i)
                if (!m->host_read(at + i * 4u, blk[i])) return void(error = "block fetch");
            pseq.w.clear(), msched.w.clear(), mfu.w.clear(), tex.w.clear(), asched.w.clear(), alu.w.clear();
            comp.w.clear(), dw.w.clear();
            for (uint32_t i = 0; i < words;) {
                const uint32_t op = blk[i++], opc = op >> 28, reg = op >> 16 & 0xfffu, n = op & 0xffffu;
                if (opc != 1 && opc != 2) return void(error = "block opcode");
                for (uint32_t k = 0; k < n && i < words; ++k) write(opc == 1 ? reg + k : reg, blk[i++]);
            }
            Chunk c{pseq.w, msched.w, mfu.w, tex.w, asched.w, alu.w, comp.w, dw.w, {}};
            c.consts.assign(r[0].begin() + 0x820, r[0].begin() + 0x840);
            chunks.push_back(c);
        }
    }
    void draw() {
        if (r[0][0x520] >> 28 == 1) fetch();
        draws.push_back({r[0], r[1], vp_const.w});
    }
    void sync() {
        for (; done < m->gr3d.size(); ++done) write(m->gr3d[done].reg, m->gr3d[done].value);
    }
};

Soc soc_of(bool t30) {
    Soc s;
    s.chip = t30 ? Chip::kTegra30 : Chip::kTegra20;
    s.car = emu::kCar, s.pmc = emu::kPmc, s.mc = emu::kMc;
    return s;
}

constexpr uint32_t kVram = 16u << 20;
bool g_t30 = true; // chip of the Rigs

struct Rig {
    emu::Model m;
    Driver drv;
    fb::FbDev fb;
    G3 g3;
    uint64_t next = 1u << 20; // vram offsets handed out by take()
    explicit Rig(bool t30 = g_t30) : m(96u << 20, t30) {
        emu::install(m);
        drv.dev.soc = soc_of(t30);
        drv.dev.host.base = emu::kHost1x;
        drv.dev.pages = emu::page_source(m);
        CHECK(drv.dev.mmu.init(drv.dev.soc, emu::table_alloc(m)) && device_init(drv.dev));
        CHECK(bo_alloc(drv.dev, kVram, drv.vram));
        CHECK(t30 || (drv.vram.iova >= gart::kBase && drv.vram.iova - gart::kBase + kVram <= gart::kSize));
        fb.vram_bytes = kVram, fb.width = 640, fb.height = 480, fb.pitch = 2560;
        attach_2d(fb, drv);
        g_gr3d = Gr3d{};
        attach_gr3d(fb, drv);
        g3.m = &m;
    }
    ~Rig() {
        g_gr3d.job.arena.release(drv.dev);
        device_fini(drv.dev);
    }
    uint64_t take(uint64_t bytes, uint64_t align = 4096) {
        next = (next + align - 1u) & ~(align - 1u);
        const uint64_t at = next;
        next += bytes;
        CHECK(next <= kVram);
        return at;
    }
    void flush() {
        fb.hw_flush(&fb);
        g3.sync();
    }
};

// ---- GLSL programs ----

struct Prog {
    std::unique_ptr<S::glsl::Program> p = std::make_unique<S::glsl::Program>();
    P::Shader* vs = nullptr;
    P::Shader* fs = nullptr;
    bool ok = false;
};

bool build(Rig& r, const char* vs, const char* fs, Prog& out) {
    S::glsl::Options o;
    o.max_version = 130, o.instancing = true;
    auto v = std::make_unique<S::glsl::Shader>(), f = std::make_unique<S::glsl::Shader>();
    if (!S::glsl::compile(S::Stage::kVertex, vs, std::strlen(vs), o, *v) ||
        !S::glsl::compile(S::Stage::kFragment, fs, std::strlen(fs), o, *f)) {
        std::fprintf(stderr, "glsl: %s%s\n", v->log.data() ? v->log.data() : "", f->log.data() ? f->log.data() : "");
        return false;
    }
    const S::glsl::AttribBinding binds[] = {{"pos", 0}, {"col", 1}, {"shift", 2}};
    if (!S::glsl::link(*v, *f, binds, 3, *out.p)) {
        std::fprintf(stderr, "link: %s\n", out.p->log.data() ? out.p->log.data() : "");
        return false;
    }
    out.vs = r.fb.pipe_shader_create(&r.fb, out.p->vs);
    out.fs = r.fb.pipe_shader_create(&r.fb, out.p->fs);
    if (!out.vs || !out.fs) std::fprintf(stderr, "create: %s\n", r.fb.pipe_reason ? r.fb.pipe_reason : "?");
    return out.ok = out.vs && out.fs;
}

uint32_t uniform_word(const Prog& p, const char* name, uint32_t stage) {
    for (size_t i = 0; i < p.p->uniforms.size(); ++i)
        if (!std::strcmp(p.p->strings.data() + p.p->uniforms[i].name, name)) return p.p->uniforms[i].offset[stage];
    return S::glsl::kNoSlot;
}

const char* kVs = "#version 120\nattribute vec4 pos;\nattribute vec4 col;\nuniform vec4 off;\nvarying vec4 c;\n"
                  "void main() { gl_Position = pos + off; c = col; }\n";
const char* kFs = "#version 120\nvarying vec4 c;\nvoid main() { gl_FragColor = c; }\n";
const char* kFsTex = "#version 120\nvarying vec4 c;\nuniform sampler2D t;\nuniform sampler2D u;\n"
                     "void main() { gl_FragColor = c * texture2D(t, c.xy) + texture2D(u, c.zw); }\n";
const char* kVsInst = "#version 130\n#extension GL_ARB_draw_instanced : require\nin vec4 pos;\nin vec4 shift;\nout vec4 c;\n"
                      "void main() { gl_Position = pos + shift; c = vec4(float(gl_InstanceID)); }\n";
const char* kFsInst = "#version 130\nin vec4 c;\nvoid main() { gl_FragColor = c; }\n";

// A state with one linear BGRA target of w x h and float4 attributes pos (location 0) and col (1)
struct Scene {
    P::State st;
    std::vector<float> cb0;
    uint64_t rt = 0, vb = 0;
};

void scene(Rig& r, Prog& p, Scene& s, uint32_t w = 64, uint32_t h = 64, uint32_t verts = 16) {
    s.rt = r.take(uint64_t{w} * 4u * h);
    s.vb = r.take(uint64_t{verts} * 32u);
    P::Surface& c = s.st.color[0];
    c.mem = {s.rt, uint64_t{w} * 4u * h}, c.width = w, c.height = h, c.pitch = w * 4u, c.fmt = PipeFmt::kB8G8R8A8Unorm;
    s.st.ncolor = 1;
    s.st.vp = {0, 0, static_cast<float>(w), static_cast<float>(h), 0, 1};
    s.st.vs = p.vs, s.st.fs = p.fs, s.st.vs_ir = &p.p->vs, s.st.fs_ir = &p.p->fs;
    s.st.vb[0].mem = {s.vb, uint64_t{verts} * 32u}, s.st.vb[0].stride = 32;
    s.st.attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0};
    s.st.attrib[1] = {1, 0, PipeFmt::kR32G32B32A32Float, 16};
    s.st.nattrib = 2;
    s.cb0.assign(std::max<uint32_t>(p.p->uniform_vec4s[S::glsl::kLinkVertex], 1u) * 4u, 0.0f);
    const uint32_t off = uniform_word(p, "off", S::glsl::kLinkVertex);
    if (off != S::glsl::kNoSlot)
        for (uint32_t k = 0; k < 4; ++k) s.cb0[off + k] = 0.25f * static_cast<float>(k + 1u);
    s.st.cb[0][0].cpu = reinterpret_cast<const uint8_t*>(s.cb0.data());
    s.st.cb[0][0].bytes = static_cast<uint32_t>(s.cb0.size() * 4u);
    s.st.rs.flags = abi::kPipeRsFrontCcw;
}

bool run(Rig& r, Scene& s, const P::Draw& d) {
    const bool ok = r.fb.pipe_draw(&r.fb, s.st, d);
    if (!ok) std::fprintf(stderr, "draw declined: %s\n", r.fb.pipe_reason ? r.fb.pipe_reason : "?");
    r.flush();
    CHECK(r.m.error.empty());
    CHECK(r.g3.error.empty());
    return ok;
}

std::vector<uint8_t> read_iova(Rig& r, uint32_t iova, uint32_t n) {
    std::vector<uint8_t> out(n);
    CHECK(r.m.access(iova, out.data(), n, false, 0x250, 0x228, 22));
    return out;
}

// ---- tests ----

bool logged(const emu::Model& m, const char* e) {
    for (const auto& l : m.log)
        if (l == e) return true;
    return false;
}

void test_power() {
    {
        // Tegra20: one partition without MC flush and no gr3d2 (the device tests run once per chip)
        emu::Model m(16u << 20, false);
        emu::install(m);
        Driver drv;
        drv.dev.soc = soc_of(false);
        fb::FbDev fb;
        g_gr3d = Gr3d{};
        attach_gr3d(fb, drv);
        CHECK(drv.gr3d_on);
        CHECK(logged(m, "pmc 30=00000101") && !logged(m, "pmc 30=0000010d"));
        CHECK(!logged(m, "mc 200=00001000"));
        CHECK(!fb.pipe_draw);
        g_gr3d = Gr3d{};
    }
    Rig r;
    CHECK(r.drv.gr3d_on);
    CHECK(logged(r.m, "pmc 30=00000101") && logged(r.m, "pmc 30=0000010d"));
    CHECK(logged(r.m, "mc 200=00001000") && logged(r.m, "mc 200=00002000"));
    CHECK(r.fb.pipe_draw && r.fb.pipe_clear && r.fb.hw_fence && r.drv.scanout_layout);
}

void test_layouts() {
    TexLayout l;
    P::Texture t;
    t.fmt = PipeFmt::kR8G8B8A8Unorm, t.width = 64, t.height = 64, t.levels = 4;
    CHECK(tex_layout(t, l));
    CHECK(l.layout == Layout::kBlocked);
    CHECK_EQ(l.pitch[0], 256u);
    CHECK(l.tiles(0) && l.tiles(1) && l.tiles(2) && !l.tiles(3));
    CHECK_EQ(l.pitch[3], 32u);
    CHECK_EQ(l.rows[3], 8u);
    CHECK_EQ(l.chain_off[1], 256u * 64u);
    // every texel of every level lands on its own byte
    std::vector<uint8_t> seen(l.bytes);
    bool unique = true;
    for (uint32_t lv = 0; lv < l.levels; ++lv)
        for (uint32_t y = 0; y < (64u >> lv); ++y)
            for (uint32_t xb = 0; xb < (256u >> lv); ++xb) {
                const uint64_t o = l.offset(lv, 0) + texel_offset(l, lv, xb, y);
                if (o >= seen.size() || seen[o]) unique = false;
                else seen[o] = 1;
            }
    CHECK(unique);

    t = {};
    t.fmt = PipeFmt::kR8Unorm, t.width = 100, t.height = 50;
    CHECK(tex_layout(t, l) && l.layout == Layout::kBlocked && l.tiles(0) && l.cpp == 1);
    CHECK_EQ(l.pitch[0], 128u);
    CHECK_EQ(l.rows[0], 64u);

    t = {};
    t.fmt = PipeFmt::kB8G8R8A8Unorm, t.target = abi::PipeTexTarget::kCube, t.width = t.height = 64, t.depth = 6,
    t.levels = 2;
    CHECK(tex_layout(t, l) && l.layout == Layout::kLinear && l.layers == 6);
    CHECK_EQ(l.offset(1, 0), 256u * 64u);
    CHECK_EQ(l.offset(0, 1), (256u * 64u + 128u * 32u + 1023u) & ~1023u);

    CHECK(zs_layout(PipeFmt::kZ24UnormS8Uint, 100, 60, l));
    CHECK(l.layout == Layout::kTiled && l.stencil);
    CHECK_EQ(l.pitch[0], 256u);
    CHECK_EQ(l.rows[0], 64u);
    CHECK_EQ(l.s_pitch, 256u);
    CHECK_EQ(l.bytes, 256u * 64u + 256u * 64u);

    t = {};
    t.fmt = PipeFmt::kBc1Unorm, t.width = 64, t.height = 64, t.levels = 3;
    CHECK(tex_layout(t, l) && l.layout == Layout::kLinear && l.compressed);
    CHECK_EQ(l.pitch[0], 128u);
    CHECK_EQ(l.rows[0], 16u);
    CHECK_EQ(l.chain_off[2], 128u * 16u + 64u * 8u);

    // depth textures: the D16 plane linear when sampled
    t = {};
    t.fmt = PipeFmt::kZ16Unorm, t.width = 32, t.height = 32, t.use = abi::kTexUseSampled | abi::kTexUseDepth;
    CHECK(tex_layout(t, l) && l.layout == Layout::kLinear && l.depth);
    t.use = abi::kTexUseDepth;
    CHECK(tex_layout(t, l) && l.layout == Layout::kTiled);
    t = {};
    t.fmt = PipeFmt::kR16G16B16A16Float, t.width = t.height = 16;
    CHECK(!tex_layout(t, l));
}

void test_descriptors() {
    TexLayout l;
    TexDesc d;
    P::TexBinding b;
    b.tex.fmt = PipeFmt::kR8G8B8A8Unorm, b.tex.width = b.tex.height = 64, b.tex.levels = 3, b.tex.driver_layout = true;
    b.samp.min = b.samp.mag = abi::PipeFilter::kLinear, b.samp.mip = abi::PipeMipFilter::kLinear;
    CHECK(tex_layout(b.tex, l) && tex_desc(b, l, false, d));
    CHECK_EQ(d.desc1, 0xdu << 8 | 0x10000000u | 0x08000000u | 0x20000000u | 0x50u);
    CHECK_EQ(d.desc2, 0x66000000u | 32u << 8);
    CHECK_EQ(d.desc3, 0u);
    CHECK_EQ(d.offset, 0u);
    // the LOD clamps in 4.4 fixed point
    b.samp.min_lod = 0.5f, b.samp.max_lod = 1.25f;
    CHECK(tex_desc(b, l, false, d));
    CHECK_EQ(d.desc2, 0x66000000u | 20u << 8 | 8u << 16);
    // base level 1: the descriptor starts at level 1, 32 byte aligned
    b.samp.min_lod = -1000.0f, b.samp.max_lod = 1000.0f, b.tex.base_level = 1;
    CHECK(tex_desc(b, l, false, d));
    CHECK_EQ(d.offset, l.chain_off[1]);
    CHECK_EQ(d.desc2 >> 24, 0x55u);

    // NPOT, one level, clamped: tiles of the blocked layout
    b = {};
    b.tex.fmt = PipeFmt::kR8G8B8A8Unorm, b.tex.width = 100, b.tex.height = 50, b.tex.driver_layout = true;
    b.samp.wrap[0] = b.samp.wrap[1] = abi::PipeWrap::kClampToEdge, b.samp.mag = abi::PipeFilter::kNearest;
    CHECK(tex_layout(b.tex, l) && tex_desc(b, l, false, d));
    CHECK_EQ(d.desc1, 0xdu << 8 | 0x3u | 0x50u);
    CHECK_EQ(d.desc2, 0x80u | 0x40u | 100u << 20 | 50u << 8);
    // NPOT repeat is done by the program
    b.samp.wrap[0] = abi::PipeWrap::kRepeat;
    CHECK(tex_wrap(b, 0) == fp::Wrap::kRepeat && tex_wrap(b, 1) == fp::Wrap::kHw);

    // NPOT mipmaps: DESC3 with ceil log2 sizes and the LOD clamps
    b = {};
    b.tex.fmt = PipeFmt::kR8G8B8A8Unorm, b.tex.width = 100, b.tex.height = 50, b.tex.levels = 3, b.tex.driver_layout = true;
    CHECK(tex_layout(b.tex, l) && l.npot_chain && tex_desc(b, l, false, d));
    CHECK_EQ(d.desc2, 0xc0u | 100u << 20 | 50u << 8);
    CHECK_EQ(d.desc3, 7u << 20 | 6u << 16 | 0u << 8 | 32u);

    // cube map, POT, one level
    b = {};
    b.tex.fmt = PipeFmt::kR8G8B8A8Unorm, b.tex.target = abi::PipeTexTarget::kCube, b.tex.width = b.tex.height = 32;
    b.tex.depth = 6, b.tex.driver_layout = true, b.samp.mag = b.samp.min = abi::PipeFilter::kLinear;
    b.samp.wrap[0] = abi::PipeWrap::kMirroredRepeat;
    CHECK(tex_layout(b.tex, l) && tex_desc(b, l, false, d));
    CHECK_EQ(d.desc1, 0xdu << 8 | 0x30000000u | 0x80u | 0x3u);
    CHECK_EQ(d.desc2, 0x80u | 5u << 28 | 5u << 24 | 5u);
    // cube map NPOT
    b.tex.width = b.tex.height = 24;
    CHECK(tex_layout(b.tex, l) && tex_desc(b, l, false, d));
    CHECK_EQ(d.desc3, 5u << 20 | 5u << 16 | 0x1000000u | 1u);

    // depth: nearest only
    b = {};
    b.tex.fmt = PipeFmt::kZ16Unorm, b.tex.width = b.tex.height = 16, b.tex.driver_layout = true;
    b.tex.use = abi::kTexUseSampled;
    b.samp.mag = abi::PipeFilter::kLinear;
    CHECK(tex_layout(b.tex, l) && tex_desc(b, l, false, d));
    CHECK_EQ(d.desc1, uint32_t{kFmtLA88} << 8);
    // a POT texture in an NPOT draw takes NPOT fields
    b = {};
    b.tex.fmt = PipeFmt::kB5G6R5Unorm, b.tex.width = b.tex.height = 8, b.tex.driver_layout = true;
    CHECK(tex_layout(b.tex, l) && tex_desc(b, l, true, d));
    CHECK_EQ(d.desc2, 0x80u | 0x40u | 8u << 20 | 8u << 8);

    // key swizzles of formats the sampler stores in other lanes
    P::Texture t;
    uint8_t sw[4];
    t.fmt = PipeFmt::kR8G8Unorm;
    tex_key_swizzle(t, sw);
    CHECK(sw[0] == 0 && sw[1] == 3u + 1u && sw[2] == abi::kPipeSwz0 + 1u && sw[3] == abi::kPipeSwz1 + 1u);
    t.fmt = PipeFmt::kB4G4R4A4Unorm;
    tex_key_swizzle(t, sw);
    CHECK(sw[0] == 2 && sw[1] == 3 && sw[2] == 4 && sw[3] == 1);
}

void test_rows() {
    std::mt19937 rng(7);
    for (PipeFmt f : {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kR8Unorm, PipeFmt::kB5G6R5Unorm}) {
        P::Texture t;
        t.fmt = f, t.width = 100, t.height = 70, t.levels = 2;
        TexLayout l;
        CHECK(tex_layout(t, l) && l.layout == Layout::kBlocked);
        std::vector<uint8_t> mem(l.bytes), in(l.cpp * 37u * 23u), out(in.size());
        for (auto& b : in) b = static_cast<uint8_t>(rng());
        tex_rows(l, mem.data(), 0, 0, 13, 9, 37, 23, in.data(), 37u * l.cpp, false);
        tex_rows(l, mem.data(), 0, 0, 13, 9, 37, 23, out.data(), 37u * l.cpp, true);
        CHECK(in == out);
        // texel (13, 9) is where texel_offset puts it
        CHECK(!std::memcmp(mem.data() + texel_offset(l, 0, 13u * l.cpp, 9), in.data(), l.cpp));
    }
    // B5G5R5A1 lies in memory as A1B5G5R5
    P::Texture t;
    t.fmt = PipeFmt::kB5G5R5A1Unorm, t.width = t.height = 4;
    TexLayout l;
    CHECK(tex_layout(t, l));
    std::vector<uint8_t> mem(l.bytes);
    const uint8_t px[2] = {0x1f, 0x80}; // blue 31, alpha 1
    uint8_t back[2] = {};
    tex_rows(l, mem.data(), 0, 0, 1, 1, 1, 1, const_cast<uint8_t*>(px), 2, false);
    const uint8_t* p = mem.data() + texel_offset(l, 0, 2, 1);
    CHECK_EQ(p[0] | p[1] << 8, 0x3fu);
    tex_rows(l, mem.data(), 0, 0, 1, 1, 1, 1, back, 2, true);
    CHECK(back[0] == px[0] && back[1] == px[1]);
}

void test_first_job() {
    Rig r;
    Prog p;
    CHECK(build(r, kVs, kFs, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 3;
    CHECK(run(r, s, d));
    // the job starts with the wait, the init table and the unit setup
    CHECK(!r.m.gr3d.empty() && r.m.gr3d[0].reg == 0x00d);
    CHECK_EQ(r.g3.unit_setup[0], 1u);
    CHECK_EQ(r.g3.unit_setup[1], 3u);
    CHECK_EQ(r.g3.draws.size(), 1u);
    if (r.g3.draws.empty()) return;
    const std::vector<uint32_t>& g = r.g3.draws[0].regs;
    CHECK_EQ(g[0xe80], 0x0f00u);
    CHECK_EQ(g[0xa07], g_t30 ? 0x30u : 0x1ffu);
    CHECK_EQ(g[kDrawParams], draw_params(kIndexNone, true, kPrimTriangles));
    CHECK_EQ(g[kDrawPrimitives], 2u << 20);
    // 0xe27 = 2 right after every DRAW_PRIMITIVES
    for (size_t i = 0; i + 1u < r.m.gr3d.size(); ++i)
        if (r.m.gr3d[i].reg == kDrawPrimitives) CHECK(r.m.gr3d[i + 1u].reg == kTexCacheCtl && r.m.gr3d[i + 1u].value == 2u);
    CHECK_EQ(g[attrib_ptr(0)], r.drv.iova(s.vb));
    CHECK_EQ(g[attrib_ptr(1)], r.drv.iova(s.vb + 16u));
    CHECK_EQ(g[attrib_mode(0)], attrib_mode_val(kAttribFloat32, 4, 32));
    CHECK_EQ(g[rt_ptr(1)], r.drv.iova(s.rt));
    CHECK_EQ(g[rt_params(1)], rt_params_val(kFmtRGBA8888, 256));
    CHECK_EQ(g[kRtEnable], 1u << 1);
    CHECK_EQ(g[kDepthTestParams], 0x200u | 1u << 4);
    // both units get the state (broadcast)
    CHECK(g == r.g3.draws[0].regs1 || g[kRtEnable] == r.g3.draws[0].regs1[kRtEnable]);
    // the VP program and its constants
    vp::Program vp;
    const char* why = nullptr;
    CHECK(vp::compile(p.p->vs, vp::kTegra, vp, &why));
    CHECK(r.g3.vp_inst.w.size() >= vp.words.size());
    bool same = true;
    for (size_t i = 0; i < vp.words.size(); ++i) same &= r.g3.vp_inst.w[i] == vp.words[i];
    CHECK(same);
    const uint32_t off = uniform_word(p, "off", S::glsl::kLinkVertex);
    bool found = false;
    for (size_t i = 0; i < vp.consts.size(); ++i)
        if (vp.consts[i].kind == vp::ConstKind::kUniform && vp.consts[i].index * 4u == off) {
            found = true;
            for (uint32_t k = 0; k < 4; ++k) CHECK_EQ(r.g3.draws[0].vp_const[i * 4u + k], f2u(0.25f * (k + 1u)));
        }
    CHECK(found);
    CHECK_EQ(g[kVpAttribInOutSelect] >> 16, 3u);
    // viewport: 16x scaled x/y, guardband
    CHECK_EQ(g[kViewportXBias], f2u(32.0f * 16.0f));
    CHECK_EQ(g[kViewportXBias + 3u], f2u(32.0f * 16.0f));
    CHECK_EQ(g[kGuardbandWidth], f2u((3967.0f - 32.0f) / 32.0f));
    CHECK_EQ(g[kDepthRangeNear], 0u);
    CHECK_EQ(g[kDepthRangeFar], 0xfffffu);
    CHECK_EQ(g[kScissorHoriz], 64u);
    CHECK_EQ(g[kScissorVert], 64u);
    // the fragment program by PIO
    CHECK(!r.g3.pseq.w.empty() && !r.g3.dw.w.empty());
    CHECK_EQ(g[kFpPseqEngineInst] & 0xffff0000u, 0x20000000u);
    CHECK_EQ(g[kLateTest], 0x48u);
    // a second draw in the same job sends no program again
    const size_t before = r.m.gr3d.size();
    CHECK(run(r, s, d));
    size_t uploads = 0;
    for (size_t i = before; i < r.m.gr3d.size(); ++i) uploads += r.m.gr3d[i].reg == kVpUploadInst || r.m.gr3d[i].reg == 0x541;
    // new job (flushed): the program is sent again with the job
    CHECK(uploads > 0);
    r.fb.pipe_shader_destroy(&r.fb, p.vs);
    r.fb.pipe_shader_destroy(&r.fb, p.fs);
}

void test_split_and_convert() {
    Rig r;
    Prog p;
    CHECK(build(r, kVs, kFs, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s, 64, 64, 8192);
    P::Draw d;
    d.prim = PipePrim::kPoints, d.count = 5000, d.first = 10;
    CHECK(run(r, s, d));
    CHECK_EQ(r.g3.draws.size(), 3u);
    if (r.g3.draws.size() == 3) {
        const uint32_t n[3] = {2047, 2047, 906}, at[3] = {0, 2047, 4094};
        for (uint32_t i = 0; i < 3; ++i) {
            CHECK_EQ(r.g3.draws[i].regs[kDrawPrimitives], (n[i] - 1u) << 20);
            CHECK_EQ(r.g3.draws[i].regs[attrib_ptr(0)], r.drv.iova(s.vb + (10u + at[i]) * 32u));
        }
    }
    // strips restart at even vertices
    r.g3.draws.clear();
    d.prim = PipePrim::kTriangleStrip, d.first = 0;
    CHECK(run(r, s, d));
    CHECK_EQ(r.g3.draws.size(), 3u);
    if (r.g3.draws.size() == 3) {
        CHECK_EQ(r.g3.draws[1].regs[attrib_ptr(0)], r.drv.iova(s.vb + 2044u * 32u));
        CHECK_EQ(r.g3.draws[2].regs[kDrawPrimitives], (5000u - 4088u - 1u) << 20);
    }
    // indexed u16 triangles: the index pointer moves
    const uint64_t ib = r.take(6000u * 2u);
    for (uint32_t i = 0; i < 6000; ++i) {
        const uint16_t v = static_cast<uint16_t>(i % 4000u);
        std::memcpy(r.drv.cpu(ib) + i * 2u, &v, 2);
    }
    s.st.ib.mem = {ib, 12000}, s.st.ib.index_bytes = 2;
    r.g3.draws.clear();
    d = {};
    d.prim = PipePrim::kTriangles, d.indexed = true, d.count = 6000, d.base_vertex = 3;
    CHECK(run(r, s, d));
    CHECK_EQ(r.g3.draws.size(), 3u);
    if (r.g3.draws.size() == 3) {
        CHECK_EQ(r.g3.draws[0].regs[kDrawParams], draw_params(kIndexU16, true, kPrimTriangles));
        CHECK_EQ(r.g3.draws[1].regs[kIndexPtr], r.drv.iova(ib + 2046u * 2u));
        CHECK_EQ(r.g3.draws[1].regs[attrib_ptr(0)], r.drv.iova(s.vb + 3u * 32u));
    }
    // quads become triangles with the provoking vertex last
    r.g3.draws.clear();
    d = {};
    d.prim = PipePrim::kQuads, d.count = 8, d.first = 4;
    CHECK(run(r, s, d));
    CHECK_EQ(r.g3.draws.size(), 1u);
    if (!r.g3.draws.empty()) {
        const auto& g = r.g3.draws[0].regs;
        CHECK_EQ(g[kDrawParams], draw_params(kIndexU16, true, kPrimTriangles));
        CHECK_EQ(g[kDrawPrimitives], 11u << 20);
        CHECK_EQ(g[attrib_ptr(0)], r.drv.iova(s.vb + 4u * 32u));
        const std::vector<uint8_t> b = read_iova(r, g[kIndexPtr], 24);
        const uint16_t want[12] = {0, 1, 3, 1, 2, 3, 4, 5, 7, 5, 6, 7};
        CHECK(!std::memcmp(b.data(), want, 24));
    }
    // primitive restart: the strips become a triangle list
    const uint64_t ib2 = r.take(64);
    const uint16_t strip[8] = {0, 1, 2, 3, 0xffff, 4, 5, 6};
    std::memcpy(r.drv.cpu(ib2), strip, sizeof strip);
    s.st.ib.mem = {ib2, 16}, s.st.ib.restart = true, s.st.ib.restart_index = 0xffff;
    r.g3.draws.clear();
    d = {};
    d.prim = PipePrim::kTriangleStrip, d.indexed = true, d.count = 8;
    CHECK(run(r, s, d));
    if (!r.g3.draws.empty()) {
        const auto& g = r.g3.draws[0].regs;
        CHECK_EQ(g[kDrawPrimitives], 8u << 20);
        const std::vector<uint8_t> b = read_iova(r, g[kIndexPtr], 18);
        const uint16_t want[9] = {0, 1, 2, 2, 1, 3, 4, 5, 6};
        CHECK(!std::memcmp(b.data(), want, 18));
    }
    // a negative index bias is rebased on the CPU
    const uint64_t ib3 = r.take(64);
    const uint8_t idx8[3] = {5, 6, 7};
    std::memcpy(r.drv.cpu(ib3), idx8, 3);
    s.st.ib.mem = {ib3, 3}, s.st.ib.index_bytes = 1, s.st.ib.restart = false;
    r.g3.draws.clear();
    d = {};
    d.prim = PipePrim::kTriangles, d.indexed = true, d.count = 3, d.base_vertex = -5;
    CHECK(run(r, s, d));
    if (!r.g3.draws.empty()) {
        const auto& g = r.g3.draws[0].regs;
        CHECK_EQ(g[kDrawParams], draw_params(kIndexU16, true, kPrimTriangles));
        CHECK_EQ(g[attrib_ptr(0)], r.drv.iova(s.vb));
        const std::vector<uint8_t> b = read_iova(r, g[kIndexPtr], 6);
        const uint16_t want[3] = {0, 1, 2};
        CHECK(!std::memcmp(b.data(), want, 6));
    }
    d.base_vertex = -6;
    CHECK(!r.fb.pipe_draw(&r.fb, s.st, d));
    // an unfilled polygon draws its outline
    s.st.rs.poly_front = s.st.rs.poly_back = abi::PipePolyMode::kLine;
    r.g3.draws.clear();
    d = {};
    d.prim = PipePrim::kPolygon, d.count = 4;
    CHECK(run(r, s, d));
    if (!r.g3.draws.empty()) {
        const auto& g = r.g3.draws[0].regs;
        CHECK_EQ(g[kDrawParams], draw_params(kIndexU16, true, kPrimLines));
        const std::vector<uint8_t> b = read_iova(r, g[kIndexPtr], 16);
        const uint16_t want[8] = {0, 1, 1, 2, 2, 3, 3, 0};
        CHECK(!std::memcmp(b.data(), want, 16));
        CHECK_EQ(g[kCullFaceLinkerSetup] & 0x30000u, 0u);
    }
    // differing modes go to the fallback
    s.st.rs.poly_back = abi::PipePolyMode::kFill;
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    s.st.rs.poly_front = abi::PipePolyMode::kFill;
    // both faces culled: nothing
    s.st.rs.cull = abi::PipeCull::kFrontAndBack;
    r.g3.draws.clear();
    d.prim = PipePrim::kTriangles, d.count = 3;
    CHECK(run(r, s, d));
    CHECK(r.g3.draws.empty());
    // back faces with CCW front faces: grate's cull bits of gallium's front_ccw, FRONT_CW set
    s.st.rs.cull = abi::PipeCull::kBack;
    CHECK(run(r, s, d));
    if (!r.g3.draws.empty()) {
        CHECK_EQ(r.g3.draws[0].regs[kCullFaceLinkerSetup] >> 16 & 3u, kCullCcw);
        CHECK(r.g3.draws[0].regs[kCullFaceLinkerSetup] & kFrontCw);
    }
    r.fb.pipe_shader_destroy(&r.fb, p.vs);
    r.fb.pipe_shader_destroy(&r.fb, p.fs);
}

void test_instancing() {
    Rig r;
    Prog p;
    CHECK(build(r, kVsInst, kFsInst, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    s.st.attrib[1] = {2, 1, PipeFmt::kR32G32B32A32Float, 0};
    const uint64_t inst = r.take(256);
    s.st.vb[1].mem = {inst, 256}, s.st.vb[1].stride = 16, s.st.vb[1].divisor = 1;
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 3, d.instances = 3, d.base_instance = 2;
    CHECK(run(r, s, d));
    CHECK_EQ(r.g3.draws.size(), 3u);
    vp::Program vp;
    const char* why = nullptr;
    CHECK(vp::compile(p.p->vs, vp::kTegra, vp, &why));
    int slot = -1;
    for (size_t i = 0; i < vp.consts.size(); ++i)
        if (vp.consts[i].kind == vp::ConstKind::kInstanceId) slot = static_cast<int>(i);
    CHECK(slot >= 0);
    for (uint32_t i = 0; i < r.g3.draws.size() && i < 3; ++i) {
        CHECK_EQ(r.g3.draws[i].regs[attrib_ptr(2)], r.drv.iova(inst + (2u + i) * 16u));
        CHECK_EQ(r.g3.draws[i].regs[attrib_mode(2)], attrib_mode_val(kAttribFloat32, 4, 0));
        if (slot >= 0) CHECK_EQ(r.g3.draws[i].vp_const[slot * 4u], f2u(static_cast<float>(i)));
    }
}

void test_depth_stencil() {
    Rig r;
    Prog p;
    CHECK(build(r, kVs, kFs, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    const uint64_t zs_bytes = r.fb.pipe_zs_size(&r.fb, PipeFmt::kZ24UnormS8Uint, 64, 64, 256);
    CHECK_EQ(zs_bytes, 2u * 256u * 64u);
    const uint64_t zs = r.take(zs_bytes);
    s.st.zs.mem = {zs, zs_bytes}, s.st.zs.width = s.st.zs.height = 64, s.st.zs.fmt = PipeFmt::kZ24UnormS8Uint;
    s.st.zs.driver_zs = true;
    s.st.ds.depth_test = s.st.ds.depth_write = s.st.ds.stencil = true;
    s.st.ds.depth_func = abi::PipeCompare::kLess;
    s.st.ds.front.func = abi::PipeCompare::kEqual, s.st.ds.front.ref = 5, s.st.ds.front.mask = 0x0f;
    s.st.ds.front.zpass = abi::PipeStencilOp::kIncrWrap, s.st.ds.front.fail = abi::PipeStencilOp::kZero;
    s.st.ds.back = s.st.ds.front;
    s.st.scissor_en = true, s.st.scissor = {10, 20, 100, 30};
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 3;
    CHECK(run(r, s, d));
    if (r.g3.draws.empty()) return;
    const auto& g = r.g3.draws[0].regs;
    CHECK_EQ(g[kDepthTestParams], 1u << 4 | 0x200u | 0x8u | 0x100u);
    CHECK_EQ(g[kStencilFront1], 0x0fu | 2u << 8);
    CHECK_EQ(g[kStencilParams], 0x20u | 0x40u | 0x8u);
    CHECK_EQ(g[kStencilFront2], uint32_t{kOpZero} | kOpKeep << 3 | kOpIncrWrap << 6 | 0xffu << 9 | 5u << 17);
    CHECK_EQ(g[kRtEnable], 1u << 1 | 1u | 0x10000u | 4u);
    CHECK_EQ(g[rt_params(0)], rt_params_val(kFmtD16Linear, 256) | kRtTiled);
    CHECK_EQ(g[rt_params(2)], rt_params_val(kFmtS8, 256) | kRtTiled);
    CHECK_EQ(g[rt_ptr(2)], r.drv.iova(zs + 256u * 64u));
    CHECK_EQ(g[kScissorHoriz], 10u << 16 | 64u);
    CHECK_EQ(g[kScissorVert], 20u << 16 | 50u);
    CHECK_EQ(g[kFdcControl], 0xe00u);
    CHECK_EQ(g[kFdcControl + 8u], 0x100u);
    bool zs_update = false;
    for (const auto& w : r.m.gr3d) zs_update |= w.reg == kZsUpdate && w.value == 6;
    CHECK(zs_update);
}

void test_textures() {
    Rig r;
    Prog p;
    CHECK(build(r, kVs, kFsTex, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    P::TexBinding& b = s.st.tex[1][0];
    b.tex.fmt = PipeFmt::kR8G8B8A8Unorm, b.tex.width = b.tex.height = 64, b.tex.levels = 1, b.tex.driver_layout = true;
    const uint64_t bytes = r.fb.pipe_tex_size(&r.fb, b.tex);
    CHECK(bytes >= 64u * 64u * 4u);
    const uint64_t at = r.take(bytes, r.fb.pipe_tex_align(&r.fb, b.tex));
    b.tex.mem = {at, bytes};
    std::vector<uint32_t> px(64 * 64);
    for (uint32_t i = 0; i < px.size(); ++i) px[i] = i * 2654435761u;
    CHECK(r.fb.pipe_tex_write(&r.fb, b.tex, 0, 0, 0, 0, 64, 64, px.data()));
    std::vector<uint32_t> back(px.size());
    CHECK(r.fb.pipe_tex_read(&r.fb, b.tex, 0, 0, 0, 0, 64, 64, back.data()));
    CHECK(back == px);
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 3;
    // the binding of gpu-srv's kPipeSetTexture (pipe_srv.cc): all layers of the texture are a range, not a view
    b.tex.first_layer = 0, b.tex.layers = b.tex.depth;
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    CHECK(run(r, s, d));
    if (r.g3.draws.empty()) return;
    const auto& g = r.g3.draws[0].regs;
    TexLayout l;
    TexDesc td;
    CHECK(tex_layout(b.tex, l) && tex_desc(b, l, false, td));
    CHECK_EQ(g[texture_pointer(0)], r.drv.iova(at));
    CHECK_EQ(g[texture_desc1(0)], td.desc1);
    CHECK_EQ(g[texture_desc1(0) + 1u], td.desc2);
    // the unbound unit samples the dummy texel
    CHECK_EQ(g[texture_pointer(1)], g_gr3d.dummy.iova);
    CHECK_EQ(g[texture_desc1(1)], uint32_t{kFmtRGBA8888} << 8);

    // Z24S8 texture data is split into the D16 and S8 planes
    P::Texture z;
    z.fmt = PipeFmt::kZ24UnormS8Uint, z.width = z.height = 8, z.driver_layout = true, z.use = abi::kTexUseSampled;
    const uint64_t zb = r.fb.pipe_tex_size(&r.fb, z), zat = r.take(zb, 1024);
    z.mem = {zat, zb};
    std::vector<uint32_t> zin(64), zout(64);
    for (uint32_t i = 0; i < 64; ++i) zin[i] = (i * 0x10101u) << 8 | (0xabu + i) << 24 | 0x77u;
    CHECK(r.fb.pipe_tex_write(&r.fb, z, 0, 0, 0, 0, 8, 8, zin.data()));
    CHECK(r.fb.pipe_tex_read(&r.fb, z, 0, 0, 0, 0, 8, 8, zout.data()));
    bool zok = true;
    for (uint32_t i = 0; i < 64; ++i) {
        const uint32_t z16 = (zin[i] & 0xffffffu) >> 8;
        zok &= zout[i] == ((z16 << 8 | z16 >> 8) | (zin[i] & 0xff000000u));
    }
    CHECK(zok);
}

void test_fp_dma() {
    Rig r;
    // a split program of two chunks with made up instruction words
    fp::Program p;
    p.num_exec = 6, p.num_mfu = 2, p.num_alu = 3, p.alu_buffer_size = 2, p.num_chunks = 2, p.chunk_start[1] = 3;
    p.pseq_to_dw_exec_nb = 6;
    for (uint32_t e = 0; e < 6; ++e) {
        CHECK(p.pseq.push(0x1000u + e) && p.tex.push(0x2000u + e) && p.alu_complement.push(0x3000u + e) &&
              p.dw.push(0x4000u + e));
        // MFU instruction e / 3, ALU instruction e / 2 of each chunk, one each
        CHECK(p.mfu_sched.push(e % 3u == 0 ? (e / 3u) << 2 | 1u : 0u));
        CHECK(p.alu_sched.push(e % 2u == 0 ? (e / 2u) << 2 | 1u : 0u));
    }
    for (uint32_t i = 0; i < 4; ++i) CHECK(p.mfu.push(0x5000u + i));
    for (uint32_t i = 0; i < 24; ++i) CHECK(p.alu.push(0x6000u + i));
    CHECK(p.consts.resize(2u * fp::kNumConsts * 2u));
    p.consts[0] = {fp::ConstType::kImmediate, false, 0, 1.0f};
    p.consts[fp::kNumConsts * 2u] = {fp::ConstType::kImmediate, false, 0, 2.0f};
    FpConstCtx cx;
    FpEmit e;
    e.id = 99, e.t30 = true, e.consts = &cx;
    Bo spill[2];
    for (auto& s : spill) CHECK(bo_alloc(r.drv.dev, kPixelSpillBytes, s));
    e.pixel_spill[0] = spill[0].iova, e.pixel_spill[1] = spill[1].iova;
    Job& j = g_gr3d.job;
    CHECK(job_room(j, 2048));
    CHECK(emit_fp(j, p, e));
    job_reg(j, kDrawPrimitives, 0);
    CHECK(job_submit(j));
    r.g3.sync();
    CHECK(r.m.error.empty() && r.g3.error.empty());
    CHECK_EQ(r.g3.chunks.size(), 2u);
    if (r.g3.chunks.size() != 2) return;
    const auto& c0 = r.g3.chunks[0];
    const auto& c1 = r.g3.chunks[1];
    CHECK((c0.pseq == std::vector<uint32_t>{0x1000, 0x1001, 0x1002}));
    CHECK((c1.pseq == std::vector<uint32_t>{0x1003, 0x1004, 0x1005}));
    CHECK((c1.dw == std::vector<uint32_t>{0x4003, 0x4004, 0x4005}));
    // instruction memories rebased per chunk: chunk 1 holds MFU 1 and ALU 2 at address 0
    CHECK((c1.msched == std::vector<uint32_t>{1, 0, 0}));
    CHECK((c1.mfu == std::vector<uint32_t>{0x5002, 0x5003}));
    CHECK((c1.asched == std::vector<uint32_t>{0, 1, 0}));
    CHECK_EQ(c1.alu.size(), 8u);
    if (c1.alu.size() == 8) CHECK_EQ(c1.alu[0], 0x6010u);
    CHECK((c0.asched == std::vector<uint32_t>{1, 0, 1u << 2 | 1u}));
    CHECK_EQ(c0.alu.size(), 16u);
    CHECK_EQ(c0.consts[0], fp::fp20_from_float(1.0f));
    CHECK_EQ(c1.consts[0], fp::fp20_from_float(2.0f));
    const auto& g = r.g3.draws.back();
    CHECK_EQ(g.regs[0x520], 0x10000000u | fp_chunk_words(p, 0, 3, true));
    CHECK_EQ(g.regs[0x522], 0x20000000u | 0x2000u | 3u);
    CHECK_EQ(g.regs[0x526], 0x20000000u | 0x4000u | 3u);
    CHECK_EQ(g.regs[0x528], 0x40000000u | (0x20u - 4u));
    CHECK_EQ(g.regs[kPixelSpill], spill[0].iova);
    CHECK_EQ(g.regs1[kPixelSpill], spill[1].iova);
    CHECK_EQ(g.regs[kFpPseqCfg], 0u | pseq_slots(true) << 4 | 0x7u | 0x8u);
    CHECK_EQ(g.regs[kAluBufferSize], 1u | ((356u - 1u) / 8u) << 24);
    CHECK_EQ(g.regs[kFpPseqDwCfg], 3u << 6);
}

void test_clear_and_layout() {
    Rig r;
    fb::ColorSurf cs;
    cs.fmt = PipeFmt::kB8G8R8A8Unorm, cs.width = 100, cs.height = 40, cs.use = abi::kTexUseTarget;
    CHECK(r.fb.color_layout(&r.fb, cs));
    CHECK_EQ(cs.tiling, kTilingTiled);
    CHECK_EQ(cs.pitch, 512u);
    CHECK_EQ(cs.bytes, 512u * 48u);
    CHECK(!cs.shows);
    cs.vram_off = r.take(cs.bytes);
    P::State st;
    st.ncolor = 1;
    P::Surface& c = st.color[0];
    c.mem = {cs.vram_off, cs.bytes}, c.width = 100, c.height = 40, c.pitch = cs.pitch, c.fmt = cs.fmt, c.tiling = cs.tiling;
    st.scissor_en = true, st.scissor = {90, 30, 50, 50};
    P::Clear cl;
    cl.mask = abi::kPipeClearColor, cl.color[0] = 1.0f, cl.color[2] = 0.5f, cl.color[3] = 1.0f;
    CHECK(r.fb.pipe_clear(&r.fb, st, cl));
    CHECK(r.m.error.empty());
    fb::CpuRows rows;
    CHECK(r.fb.color_cpu_begin(&r.fb, cs, {0, 0, 100, 40}, true, rows));
    uint32_t in = 0, out = 0;
    std::memcpy(&in, rows.at + 35u * rows.pitch + 95u * 4u, 4);
    std::memcpy(&out, rows.at + 29u * rows.pitch + 95u * 4u, 4);
    CHECK_EQ(in, 0xffff0080u);
    CHECK_EQ(out, 0u);
    // a CPU write through the view lands in the tiles
    const uint32_t v = 0x12345678u;
    std::memcpy(rows.at + 3u * rows.pitch + 17u * 4u, &v, 4);
    r.fb.color_cpu_end(&r.fb, cs, {0, 0, 100, 40}, true);
    uint32_t t = 0;
    std::memcpy(&t, r.drv.cpu(cs.vram_off) + tiled_offset(cs.pitch, 17u * 4u, 3), 4);
    CHECK_EQ(t, v);
    // masked clears are declined
    st.blend[0].color_mask = 0x7;
    CHECK(!r.fb.pipe_clear(&r.fb, st, cl));
    st.blend[0].color_mask = 0xf;
    // depth and stencil planes
    const uint64_t zb = r.fb.pipe_zs_size(&r.fb, PipeFmt::kZ24UnormS8Uint, 32, 32, 128);
    st.zs.mem = {r.take(zb), zb}, st.zs.width = st.zs.height = 32, st.zs.fmt = PipeFmt::kZ24UnormS8Uint, st.zs.driver_zs = true;
    st.scissor_en = false;
    cl.mask = abi::kPipeClearDepth | abi::kPipeClearStencil, cl.depth = 0.5f, cl.stencil = 0x5a;
    CHECK(r.fb.pipe_clear(&r.fb, st, cl));
    r.fb.hw_wait_idle(&r.fb);
    const uint8_t* zp = r.drv.cpu(st.zs.mem.vram);
    CHECK_EQ(zp[tiled_offset(256, 62, 31)] | zp[tiled_offset(256, 63, 31)] << 8, 0x8000u);
    CHECK_EQ(zp[256u * 32u + tiled_offset(256, 31, 31)], 0x5au);
    // tiled scanout: registered when shown
    fb::ColorSurf sc;
    sc.fmt = PipeFmt::kB8G8R8A8Unorm, sc.width = 640, sc.height = 480, sc.use = abi::kTexUseTarget | abi::kTexUseScanout;
    CHECK(r.fb.color_layout(&r.fb, sc) && sc.shows && sc.pitch == 2560u);
    bool tiled = false;
    uint32_t pitch = 0;
    CHECK(!r.drv.scanout_layout(1u << 22, tiled, pitch));
}

void test_fences_and_2d() {
    Rig r;
    Prog p;
    CHECK(build(r, kVs, kFs, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 3;
    CHECK(r.fb.pipe_draw(&r.fb, s.st, d));
    CHECK(g_gr3d.job.open && g_gr3d.pending3d);
    // a 2D fill after the draw submits the 3D job first
    fb::Area a;
    a.off = s.rt, a.pitch = 256;
    const uint32_t fills = r.m.fills;
    CHECK(r.fb.hw_fill_area(&r.fb, a, 8, 8, 4, 0x11223344u));
    CHECK(!g_gr3d.job.open && !g_gr3d.pending3d && g_gr3d.pending2d);
    const uint64_t tok = r.fb.hw_fence(&r.fb);
    CHECK(r.m.fills == fills + 1u);
    CHECK(tok != 0 && r.fb.hw_fence_passed(&r.fb, tok));
    CHECK_EQ(static_cast<uint32_t>(tok), r.drv.dev.gr3d.fence);
    CHECK_EQ(static_cast<uint32_t>(tok >> 32), r.drv.dev.gr2d.fence);
    // the next draw waits for the 2D engine
    CHECK(r.fb.pipe_draw(&r.fb, s.st, d));
    CHECK(!g_gr3d.pending2d);
    r.fb.hw_wait_idle(&r.fb);
    CHECK(r.m.error.empty());
    CHECK(!r.fb.hw_fence_passed(&r.fb, uint64_t{r.drv.dev.gr2d.fence + 1u} << 32 | r.drv.dev.gr3d.fence));
}

// ---- draw fallback: the vertices of the pass-through draws ----

const char* kVsClip = "#version 130\nin vec4 pos;\nin vec4 col;\nout vec4 c;\n"
                      "void main() { gl_Position = pos; c = col; gl_ClipDistance[0] = pos.x; }\n";
const char* kFsClip = "#version 130\nin vec4 c;\nvoid main() { gl_FragColor = c; }\n";
const char* kVsTwo = "#version 120\nattribute vec4 pos;\nattribute vec4 col;\n"
                     "void main() { gl_Position = pos; gl_FrontColor = col; gl_BackColor = vec4(1.0) - col; }\n";
const char* kFsTwo = "#version 120\nvoid main() { gl_FragColor = gl_Color; }\n";

// Window position of the viewport (0, 0, 64, 64) to clip space with w = 1
float clip_of(float win) { return (win - 32.0f) / 32.0f; }

void put_vertex(Rig& r, Scene& s, uint32_t i, const float (&pos)[4], const float (&col)[4]) {
    std::memcpy(r.drv.cpu(s.vb) + i * 32u, pos, 16);
    std::memcpy(r.drv.cpu(s.vb) + i * 32u + 16u, col, 16);
}
void put_window(Rig& r, Scene& s, uint32_t i, float x, float y, const float (&col)[4]) {
    put_vertex(r, s, i, {clip_of(x), clip_of(y), 0.0f, 1.0f}, col);
}

// A draw of the hardware: its primitive, its vertices as attribute 0 reads them
struct Pass {
    uint32_t params = 0, count = 0, stride = 0; // stride in floats
    std::vector<float> v;
    const float* at(uint32_t i, uint32_t word = 0) const { return v.data() + size_t{i} * stride + word; }
};

std::vector<Pass> passes(Rig& r) {
    std::vector<Pass> out;
    for (const Snapshot& g : r.g3.draws) {
        Pass p;
        p.params = g.regs[kDrawParams], p.count = (g.regs[kDrawPrimitives] >> 20) + 1u;
        p.stride = (g.regs[attrib_mode(0)] >> 8) / 4u;
        const std::vector<uint8_t> b = read_iova(r, g.regs[attrib_ptr(0)], p.count * p.stride * 4u);
        p.v.resize(size_t{p.count} * p.stride);
        std::memcpy(p.v.data(), b.data(), b.size());
        out.push_back(std::move(p));
    }
    return out;
}

bool near(float a, float b, float tol = 1e-5f) { return std::fabs(a - b) <= tol; }

// The window position of a vertex: the pass-through program exports attribute 0 as the clip position
bool at_window(const Pass& p, uint32_t i, float x, float y, float tol = 1e-4f) {
    const float* v = p.at(i);
    const bool ok = near(v[0] / v[3] * 32.0f + 32.0f, x, tol) && near(v[1] / v[3] * 32.0f + 32.0f, y, tol);
    if (!ok) std::fprintf(stderr, "vertex %u at %g, %g, want %g, %g\n", i, v[0] / v[3] * 32.0f + 32.0f,
                          v[1] / v[3] * 32.0f + 32.0f, x, y);
    return ok;
}

const float kRed[4] = {1, 0, 0, 1}, kGreen[4] = {0, 1, 0, 1}, kBlue[4] = {0, 0, 1, 1}, kBlack[4] = {0, 0, 0, 1};
const uint32_t kTris = draw_params(kIndexNone, true, kPrimTriangles), kLines = draw_params(kIndexNone, true, kPrimLines),
               kPts = draw_params(kIndexNone, true, kPrimPoints);

// user clip planes clip the geometry; unfilled outlines gain the edges on them, not those on frustum planes
void test_fallback_clip() {
    Rig r;
    Prog p;
    CHECK(build(r, kVsClip, kFsClip, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    put_vertex(r, s, 0, {-0.5f, -0.5f, 0, 1}, kBlack);
    put_vertex(r, s, 1, {0.5f, -0.5f, 0, 1}, kRed);
    put_vertex(r, s, 2, {0.5f, 0.5f, 0, 1}, kGreen);
    s.st.rs.clip_mask = 1;
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 3;
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    CHECK(run(r, s, d));
    std::vector<Pass> ps = passes(r);
    CHECK_EQ(ps.size(), 1u);
    if (ps.size() == 1) {
        const Pass& q = ps[0];
        CHECK_EQ(q.params, kTris);
        CHECK_EQ(q.count, 6u);
        CHECK_EQ(q.stride, 8u);
        // the fan of (0, -0.5), v1, v2, (0, 0)
        const float want[6][2] = {{32, 16}, {48, 16}, {48, 48}, {32, 16}, {48, 48}, {32, 32}};
        for (uint32_t i = 0; i < q.count && i < 6; ++i) CHECK(at_window(q, i, want[i][0], want[i][1]));
        CHECK(near(*q.at(0, 4), 0.5f) && near(*q.at(0, 5), 0.0f) && near(*q.at(0, 7), 1.0f));
        CHECK(near(*q.at(5, 4), 0.0f) && near(*q.at(5, 5), 0.5f));
        for (uint32_t i = 0; i < q.count; ++i) CHECK(*q.at(i) >= 0.0f);
    }
    // the outline: three kept or cut edges and the one on the clip plane
    s.st.rs.poly_front = s.st.rs.poly_back = abi::PipePolyMode::kLine;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    CHECK_EQ(ps.size(), 1u);
    if (ps.size() == 1) {
        CHECK_EQ(ps[0].params, kLines);
        CHECK_EQ(ps[0].count, 8u);
        // (0, 0) to (0, -0.5) on the plane runs down y: a sixteenth up
        if (ps[0].count == 8) CHECK(at_window(ps[0], 6, 32, 32 + 1.0f / 16) && at_window(ps[0], 7, 32, 16 + 1.0f / 16));
    }
    // a frustum plane: x beyond 1 is cut with an edge on it (GL 4.6 compatibility 13.7), edge 1 to 2 is all outside
    put_vertex(r, s, 1, {1.5f, -0.5f, 0, 1}, kRed);
    put_vertex(r, s, 2, {1.5f, 0.5f, 0, 1}, kGreen);
    put_vertex(r, s, 0, {0.5f, -0.5f, 0, 1}, kBlack);
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    CHECK_EQ(ps.size(), 1u);
    if (ps.size() == 1) {
        CHECK_EQ(ps[0].count, 6u);
        if (ps[0].count == 6) CHECK(at_window(ps[0], 2, 64, 16, 0) && at_window(ps[0], 3, 64, 32, 0));
    }
    // all outside the user plane: nothing
    put_vertex(r, s, 0, {-0.5f, -0.5f, 0, 1}, kBlack);
    put_vertex(r, s, 1, {-0.25f, -0.5f, 0, 1}, kRed);
    put_vertex(r, s, 2, {-0.25f, 0.5f, 0, 1}, kGreen);
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    CHECK(r.g3.draws.empty());
    r.fb.pipe_shader_destroy(&r.fb, p.vs);
    r.fb.pipe_shader_destroy(&r.fb, p.fs);
}

// polygon modes per face, culled unfilled polygons, edge flags, offset of outlines, two-sided outlines
void test_fallback_polygons() {
    Rig r;
    Prog p;
    CHECK(build(r, kVs, kFs, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    std::memset(s.cb0.data(), 0, s.cb0.size() * 4u);
    // a front face (window area positive with kPipeRsFrontCcw) and a back face
    put_window(r, s, 0, 16, 16, kRed), put_window(r, s, 1, 48, 48, kGreen), put_window(r, s, 2, 48, 16, kBlue);
    put_window(r, s, 3, 16, 16, kRed), put_window(r, s, 4, 48, 16, kGreen), put_window(r, s, 5, 48, 48, kBlue);
    s.st.rs.poly_back = abi::PipePolyMode::kLine;
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 6;
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    CHECK(run(r, s, d));
    std::vector<Pass> ps = passes(r);
    CHECK_EQ(ps.size(), 2u);
    if (ps.size() == 2) {
        CHECK_EQ(ps[0].params, kTris);
        CHECK_EQ(ps[0].count, 3u);
        CHECK(at_window(ps[0], 1, 48, 48));
        CHECK_EQ(ps[1].params, kLines);
        CHECK_EQ(ps[1].count, 6u);
        // the edges in order; the last runs down x and moves a sixteenth
        const float want[6][2] = {{16, 16}, {48, 16}, {48, 16}, {48, 48}, {48 + 1.0f / 16, 48}, {16 + 1.0f / 16, 16}};
        for (uint32_t i = 0; i < ps[1].count && i < 6; ++i) CHECK(at_window(ps[1], i, want[i][0], want[i][1]));
        CHECK(near(*ps[1].at(5, 4), 1.0f) && near(*ps[1].at(5, 5), 0.0f));
        CHECK_EQ(r.g3.draws[1].regs[kCullFaceLinkerSetup] >> 16 & 3u, kCullNone);
    }
    // points for front faces
    s.st.rs.poly_front = abi::PipePolyMode::kPoint, s.st.rs.poly_back = abi::PipePolyMode::kFill;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    CHECK_EQ(ps.size(), 2u);
    if (ps.size() == 2) CHECK(ps[0].params == kPts && ps[0].count == 3u && ps[1].params == kTris && ps[1].count == 3u);
    // culled outlines; the edge flag of vertex 1 drops the edge from it
    s.st.rs.poly_front = s.st.rs.poly_back = abi::PipePolyMode::kLine;
    s.st.rs.cull = abi::PipeCull::kBack;
    const uint64_t ef = r.take(64);
    const uint8_t flags[6] = {1, 0, 1, 1, 1, 1};
    std::memcpy(r.drv.cpu(ef), flags, 6);
    s.st.edge.mem = {ef, 6}, s.st.edge.stride = 1, s.st.edge.on = true;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    CHECK_EQ(ps.size(), 1u);
    if (ps.size() == 1) {
        CHECK_EQ(ps[0].count, 4u);
        if (ps[0].count == 4) CHECK(at_window(ps[0], 0, 16, 16) && at_window(ps[0], 1, 48, 48) && at_window(ps[0], 2, 48 + 1.0f / 16, 16));
    }
    s.st.edge.on = false;
    // offset: two steps of the 16 bit depth buffer per unit
    s.st.rs.flags |= abi::kPipeRsOffsetLine, s.st.rs.offset_units = 1.0f;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    if (ps.size() == 1) CHECK(near(*ps[0].at(0, 2), 4.0f / 65535.0f, 1e-7f) && near(*ps[0].at(3, 2), 4.0f / 65535.0f, 1e-7f));
    // flat shading leaves generic varyings smooth; the outlines of each face are a pass
    s.st.rs.flags |= abi::kPipeRsFlatShade, s.st.rs.cull = abi::PipeCull::kNone;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    CHECK_EQ(ps.size(), 2u);
    if (ps.size() == 2 && ps[0].count == 6u) CHECK(near(*ps[0].at(0, 4), 1.0f) && near(*ps[0].at(1, 5), 1.0f));
    if (ps.size() == 2) CHECK_EQ(ps[1].count, 6u);
    r.fb.pipe_shader_destroy(&r.fb, p.vs);
    r.fb.pipe_shader_destroy(&r.fb, p.fs);

    // two-sided: outlines of back faces take the back colour, as lines have no face
    Prog t;
    CHECK(build(r, kVsTwo, kFsTwo, t));
    if (!t.ok) return;
    Scene s2;
    scene(r, t, s2);
    put_window(r, s2, 0, 16, 16, kRed), put_window(r, s2, 1, 48, 16, kGreen), put_window(r, s2, 2, 48, 48, kBlue);
    s2.st.rs.flags |= abi::kPipeRsTwoSide;
    s2.st.rs.poly_back = abi::PipePolyMode::kLine;
    gpu::Vec<uint32_t> outs;
    CHECK(fb::fallback::carried(t.p->vs, outs));
    uint32_t front = ~0u;
    for (uint32_t i = 0; i < outs.size(); ++i)
        if (t.p->vs.outputs[outs[i]].sem == S::Sem::kColor) front = i;
    CHECK(front != ~0u);
    d.count = 3;
    r.g3.draws.clear();
    CHECK(run(r, s2, d));
    ps = passes(r);
    CHECK_EQ(ps.size(), 1u);
    if (ps.size() == 1 && front != ~0u) {
        CHECK_EQ(ps[0].count, 6u);
        // vertex 0 (red) ends the last edge: 1 - red
        const float* c = ps[0].at(5, 4 + front * 4u);
        CHECK(near(c[0], 0.0f) && near(c[1], 1.0f) && near(c[2], 1.0f) && near(c[3], 0.0f));
        CHECK(!(r.g3.draws[0].regs[kCullFaceLinkerSetup] & 0x30000u));
    }
    // flat-shaded outlines: the colour of the provoking vertex, blue
    s2.st.rs.flags = (s2.st.rs.flags & ~abi::kPipeRsTwoSide) | abi::kPipeRsFlatShade;
    s2.st.rs.poly_front = s2.st.rs.poly_back = abi::PipePolyMode::kLine;
    r.g3.draws.clear();
    CHECK(run(r, s2, d));
    ps = passes(r);
    CHECK_EQ(ps.size(), 1u);
    if (ps.size() == 1 && front != ~0u) {
        CHECK_EQ(ps[0].count, 6u);
        for (uint32_t i = 0; i < ps[0].count; ++i) CHECK(near(*ps[0].at(i, 6 + front * 4u), 1.0f) && near(*ps[0].at(i, 4 + front * 4u), 0.0f));
    }
    r.fb.pipe_shader_destroy(&r.fb, t.vs);
    r.fb.pipe_shader_destroy(&r.fb, t.fs);
}

// line stipple (draw_pipe_stipple.c): a pattern bit per pixel of the major axis, the counter across a strip
void test_fallback_stipple() {
    Rig r;
    Prog p;
    CHECK(build(r, kVs, kFs, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    std::memset(s.cb0.data(), 0, s.cb0.size() * 4u);
    put_window(r, s, 0, 8, 10.5f, kRed), put_window(r, s, 1, 40, 10.5f, kGreen);
    s.st.rs.flags |= abi::kPipeRsLineStipple, s.st.rs.line_pattern = 0x00ff, s.st.rs.line_factor = 1;
    P::Draw d;
    d.prim = PipePrim::kLines, d.count = 2;
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    CHECK(run(r, s, d));
    std::vector<Pass> ps = passes(r);
    CHECK_EQ(ps.size(), 1u);
    if (ps.size() == 1) {
        CHECK_EQ(ps[0].params, kLines);
        CHECK_EQ(ps[0].count, 4u);
        const float want[4] = {8, 16, 24, 32};
        for (uint32_t i = 0; i < ps[0].count && i < 4; ++i) CHECK(at_window(ps[0], i, want[i], 10.5f));
        // the colour interpolated along the line
        if (ps[0].count == 4) CHECK(near(*ps[0].at(1, 4), 0.75f) && near(*ps[0].at(1, 5), 0.25f));
    }
    // a strip goes on with the pattern: 8 to 12 on, 12 to 16 on (bits 4 to 7), 16 to 20 off
    put_window(r, s, 1, 12, 10.5f, kGreen), put_window(r, s, 2, 20, 10.5f, kBlue);
    d.prim = PipePrim::kLineStrip, d.count = 3;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    if (ps.size() == 1) {
        CHECK_EQ(ps[0].count, 4u);
        if (ps[0].count == 4) CHECK(at_window(ps[0], 2, 12, 10.5f) && at_window(ps[0], 3, 16, 10.5f));
    }
    // separate lines restart it: 12 to 20 all on
    put_window(r, s, 2, 12, 10.5f, kGreen), put_window(r, s, 3, 20, 10.5f, kBlue);
    d.prim = PipePrim::kLines, d.count = 4;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    if (ps.size() == 1) {
        CHECK_EQ(ps[0].count, 4u);
        if (ps[0].count == 4) CHECK(at_window(ps[0], 2, 12, 10.5f) && at_window(ps[0], 3, 20, 10.5f));
    }
    // factor 3: three pixels a bit
    s.st.rs.line_pattern = 0x0005, s.st.rs.line_factor = 3;
    put_window(r, s, 1, 40, 10.5f, kGreen);
    d.count = 2;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    if (ps.size() == 1) {
        CHECK_EQ(ps[0].count, 4u);
        const float want[4] = {8, 11, 14, 17};
        for (uint32_t i = 0; i < ps[0].count && i < 4; ++i) CHECK(at_window(ps[0], i, want[i], 10.5f));
    }
    // stippled outlines go on across the edges and restart per polygon: 60 pixels, dashes 0 to 8 and 16 to 20,
    // 20 to 24 and 32 to 40, 48 to 56
    s.st.rs.line_pattern = 0x00ff, s.st.rs.line_factor = 1;
    s.st.rs.poly_front = s.st.rs.poly_back = abi::PipePolyMode::kLine;
    put_window(r, s, 0, 16, 16, kRed), put_window(r, s, 1, 36, 16, kGreen), put_window(r, s, 2, 36, 36, kBlue);
    put_window(r, s, 3, 16, 16, kRed), put_window(r, s, 4, 36, 16, kGreen), put_window(r, s, 5, 36, 36, kBlue);
    d.prim = PipePrim::kTriangles, d.count = 6;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    if (ps.size() == 1) {
        CHECK_EQ(ps[0].count, 20u);
        if (ps[0].count == 20) {
            CHECK(at_window(ps[0], 2, 32, 16) && at_window(ps[0], 4, 36, 16) && at_window(ps[0], 5, 36, 20));
            CHECK(at_window(ps[0], 6, 36, 28) && at_window(ps[0], 8, 28 + 1.0f / 16, 28));
            CHECK(at_window(ps[0], 10, 16, 16) && at_window(ps[0], 11, 24, 16));
        }
    }
    r.fb.pipe_shader_destroy(&r.fb, p.vs);
    r.fb.pipe_shader_destroy(&r.fb, p.fs);
}

// flat-shaded lines: the provoking vertex's colour, also where a clip plane cuts; smooth lines as quads
void test_fallback_lines() {
    Rig r;
    Prog p;
    CHECK(build(r, kVsTwo, kFsTwo, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    gpu::Vec<uint32_t> outs;
    CHECK(fb::fallback::carried(p.p->vs, outs));
    CHECK_EQ(outs.size(), 2u);
    uint32_t col = 4;
    for (uint32_t i = 0; i < outs.size(); ++i)
        if (p.p->vs.outputs[outs[i]].sem == S::Sem::kColor) col = 4 + i * 4u;
    // indexed strips with a restart, the window x beyond the target cut
    put_window(r, s, 0, 40, 10.5f, kRed), put_window(r, s, 1, 8, 10.5f, kGreen), put_window(r, s, 2, 8, 40.5f, kBlue);
    put_window(r, s, 3, 100, 20.5f, kRed), put_window(r, s, 4, 32, 20.5f, kGreen);
    const uint64_t ib = r.take(64);
    const uint16_t idx[6] = {0, 1, 2, 0xffff, 3, 4};
    std::memcpy(r.drv.cpu(ib), idx, sizeof idx);
    s.st.ib.mem = {ib, sizeof idx}, s.st.ib.index_bytes = 2, s.st.ib.restart = true, s.st.ib.restart_index = 0xffff;
    s.st.rs.flags |= abi::kPipeRsFlatShade;
    P::Draw d;
    d.prim = PipePrim::kLineStrip, d.count = 6, d.indexed = true;
    CHECK(run(r, s, d));
    std::vector<Pass> ps = passes(r);
    CHECK_EQ(ps.size(), 1u);
    if (ps.size() == 1) {
        CHECK_EQ(ps[0].params, kLines);
        CHECK_EQ(ps[0].count, 6u);
        if (ps[0].count == 6) {
            // down x: a sixteenth on x; the second line runs up y; the third is cut at x = 64
            CHECK(at_window(ps[0], 0, 40 + 1.0f / 16, 10.5f) && at_window(ps[0], 1, 8 + 1.0f / 16, 10.5f));
            CHECK(at_window(ps[0], 2, 8, 10.5f) && at_window(ps[0], 3, 8, 40.5f));
            CHECK(at_window(ps[0], 4, 64 + 1.0f / 16, 20.5f) && at_window(ps[0], 5, 32 + 1.0f / 16, 20.5f));
            const uint32_t want[6] = {1, 1, 2, 2, 1, 1}; // green, blue, green
            for (uint32_t i = 0; i < 6; ++i) CHECK(near(*ps[0].at(i, col + want[i]), 1.0f) && near(*ps[0].at(i, col), 0.0f));
        }
    }
    s.st.ib.restart = false;
    s.st.rs.flags &= ~abi::kPipeRsFlatShade;
    // smooth: (across, half width, along, half length) at the corners, half a pixel beyond the ends
    put_window(r, s, 0, 8, 10.5f, kRed), put_window(r, s, 1, 40, 10.5f, kGreen);
    s.st.rs.flags |= abi::kPipeRsLineSmooth, s.st.rs.line_width = 1.0f;
    d = {};
    d.prim = PipePrim::kLines, d.count = 2;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    CHECK_EQ(ps.size(), 1u);
    if (ps.size() == 1) {
        CHECK_EQ(ps[0].params, kTris);
        CHECK_EQ(ps[0].count, 6u);
        CHECK_EQ(ps[0].stride, 16u);
        // corners 2, 1, 0, 3, 1, 2 of grate's aaline_quad
        const float want[6][6] = {{40.5f, 11.5f, -1, 1, 16.5f, 16.5f}, {7.5f, 9.5f, 1, 1, -16.5f, 16.5f},
                                  {7.5f, 11.5f, -1, 1, -16.5f, 16.5f}, {40.5f, 9.5f, 1, 1, 16.5f, 16.5f},
                                  {7.5f, 9.5f, 1, 1, -16.5f, 16.5f},   {40.5f, 11.5f, -1, 1, 16.5f, 16.5f}};
        for (uint32_t i = 0; i < ps[0].count && i < 6; ++i) {
            CHECK(at_window(ps[0], i, want[i][0], want[i][1]));
            for (uint32_t k = 0; k < 4; ++k) CHECK(near(*ps[0].at(i, 12 + k), want[i][2 + k]));
        }
    }
    bool aa = false;
    const ShaderObj* fs = obj(p.fs);
    for (size_t i = 0; i < fs->variants.size(); ++i) aa |= fs->variants[i]->key.aaline >= 0;
    CHECK(aa);
    // wide: half the width plus half a pixel
    s.st.rs.line_width = 3.0f;
    r.g3.draws.clear();
    CHECK(run(r, s, d));
    ps = passes(r);
    if (ps.size() == 1 && ps[0].count == 6) CHECK(at_window(ps[0], 0, 40.5f, 12.5f) && near(*ps[0].at(0, 13), 2.0f));
    r.fb.pipe_shader_destroy(&r.fb, p.vs);
    r.fb.pipe_shader_destroy(&r.fb, p.fs);
}

void test_declines() {
    Rig r;
    Prog p;
    CHECK(build(r, kVs, kFs, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 3;
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    s.st.attrib[1].fmt = PipeFmt::kR10G10B10A2Unorm;
    CHECK(!r.fb.pipe_draw_supported(&r.fb, s.st, d));
    s.st.attrib[1].fmt = PipeFmt::kR32G32B32A32Float;
    // line stipple has no part in triangles, polygon stipple is declined
    s.st.rs.flags |= abi::kPipeRsLineStipple;
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    s.st.rs.flags ^= abi::kPipeRsLineStipple | abi::kPipeRsPolyStipple;
    CHECK(!r.fb.pipe_draw_supported(&r.fb, s.st, d));
    s.st.rs.flags &= ~abi::kPipeRsPolyStipple;
    s.st.blend[0].logic = true, s.st.blend[0].logic_op = abi::PipeLogicOp::kXor;
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    s.st.color[0].fmt = PipeFmt::kB5G6R5Unorm;
    CHECK(!r.fb.pipe_draw_supported(&r.fb, s.st, d));
    s.st.color[0].fmt = PipeFmt::kB8G8R8A8Unorm;
    s.st.blend[0].logic = false;
    // clip planes go to the fallback, which needs the IR
    s.st.rs.clip_mask = 1;
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    s.st.vs_ir = nullptr;
    CHECK(!r.fb.pipe_draw_supported(&r.fb, s.st, d));
    s.st.vs_ir = &p.p->vs;
    s.st.rs.clip_mask = 0;
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    // a view of one cube face is declined, the whole cube as gpu-srv binds it is not
    P::TexBinding& tb = s.st.tex[1][0];
    tb.tex.fmt = PipeFmt::kR8G8B8A8Unorm, tb.tex.target = abi::PipeTexTarget::kCube, tb.tex.width = tb.tex.height = 16;
    tb.tex.depth = 6, tb.tex.levels = 1, tb.tex.driver_layout = true, tb.tex.layers = 6;
    const uint64_t cb = r.fb.pipe_tex_size(&r.fb, tb.tex);
    tb.tex.mem = {r.take(cb, r.fb.pipe_tex_align(&r.fb, tb.tex)), cb};
    CHECK(r.fb.pipe_draw_supported(&r.fb, s.st, d));
    tb.tex.target = abi::PipeTexTarget::k2D, tb.tex.first_layer = 2, tb.tex.layers = 1;
    CHECK(!r.fb.pipe_draw_supported(&r.fb, s.st, d));
    tb = P::TexBinding{};
    // caps and formats
    abi::PipeCaps caps{};
    r.fb.pipe_caps(&r.fb, caps);
    CHECK_EQ(caps.level, static_cast<uint32_t>(abi::PipeLevel::kSm2));
    CHECK_EQ(caps.max_tex_size, 2048u);
    CHECK(r.fb.pipe_fmt_caps(&r.fb, PipeFmt::kB8G8R8A8Unorm) & abi::kFmtCapRender);
    CHECK(r.fb.pipe_fmt_caps(&r.fb, PipeFmt::kR32G32B32A32Float) & abi::kFmtCapVertex);
    CHECK(!(r.fb.pipe_fmt_caps(&r.fb, PipeFmt::kR10G10B10A2Unorm) & abi::kFmtCapVertex));
    CHECK(!(r.fb.pipe_fmt_caps(&r.fb, PipeFmt::kZ16Unorm) & abi::kFmtCapFilter));
}

// glLogicOp: the table on the last unit holds f(x = src, y = dst) in the sampler layout
void test_logic_op() {
    using L = abi::PipeLogicOp;
    auto gl = [](L op, uint32_t s, uint32_t d) -> uint32_t {
        constexpr L order[16] = {L::kClear, L::kAnd, L::kAndReverse, L::kCopy, L::kAndInverted, L::kNoop, L::kXor, L::kOr,
                                 L::kNor, L::kEquiv, L::kInvert, L::kOrReverse, L::kCopyInverted, L::kOrInverted, L::kNand, L::kSet};
        // GL_CLEAR..GL_SET are 0x1500 + the index here: bit 3 - (2 s + d) of the index is the result of a bit pair
        uint32_t i = 0;
        while (order[i] != op) ++i;
        uint32_t r = 0;
        for (uint32_t b = 0; b < 8; ++b) r |= (i >> (3u - ((s >> b & 1u) << 1 | (d >> b & 1u))) & 1u) << b;
        return r;
    };
    bool all = true;
    for (uint32_t op = 0; op < 16; ++op)
        for (uint32_t s = 0; s < 256; ++s)
            for (uint32_t d = 0; d < 256; ++d) all &= logic_op(L(op), uint8_t(s), uint8_t(d)) == gl(L(op), s, d);
    CHECK(all);

    Rig r;
    Prog p;
    CHECK(build(r, kVs, kFs, p));
    if (!p.ok) return;
    Scene s;
    scene(r, p, s);
    s.st.blend[0].logic = true, s.st.blend[0].logic_op = L::kAndReverse;
    s.st.blend[0].enable = true;
    s.st.blend[0].src_rgb = s.st.blend[0].src_a = abi::PipeBlendFactor::kSrcAlpha;
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 3;
    CHECK(run(r, s, d));
    if (r.g3.draws.empty()) return;
    const auto g = r.g3.draws[0].regs;
    const Bo& t = g_gr3d.logic_table[uint32_t(L::kAndReverse)];
    CHECK(t.valid());
    const P::TexBinding tb = logic_table_binding();
    TexLayout l;
    TexDesc td;
    CHECK(tex_layout(tb.tex, l) && tex_desc(tb, l, false, td));
    CHECK(l.layout == Layout::kBlocked);
    CHECK_EQ(g[texture_pointer(fp::kLogicOpUnit)], t.iova + uint32_t(td.offset));
    CHECK_EQ(g[texture_desc1(fp::kLogicOpUnit)], td.desc1);
    CHECK_EQ(g[texture_desc1(fp::kLogicOpUnit)] >> 8 & 0xffu, uint32_t{kFmtL8});
    CHECK_EQ(g[texture_desc1(fp::kLogicOpUnit) + 1u], td.desc2);
    const std::vector<uint8_t> bytes = read_iova(r, t.iova, static_cast<uint32_t>(l.bytes));
    bool table = true;
    for (uint32_t y = 0; y < 256; ++y)
        for (uint32_t x = 0; x < 256; ++x) table &= bytes[texel_offset(l, 0, x, y)] == gl(L::kAndReverse, x, y);
    CHECK(table);
    // the logic op disables blending, kCopy included; another function gets its own table
    const char* why = nullptr;
    const Variant* v = fs_variant(g_gr3d, s.st, *obj(s.st.fs), d.prim, &why);
    CHECK(v && v->key.logicop && !v->key.rt[0].blend && v->key.logicop_func == uint8_t(L::kAndReverse));
    s.st.blend[0].logic_op = L::kCopy;
    v = fs_variant(g_gr3d, s.st, *obj(s.st.fs), d.prim, &why);
    CHECK(v && !v->key.logicop && !v->key.rt[0].blend);
    s.st.blend[0].logic_op = L::kNand;
    CHECK(run(r, s, d));
    CHECK(g_gr3d.logic_table[uint32_t(L::kNand)].valid());
    CHECK(r.g3.draws.size() == 2);
    if (r.g3.draws.size() == 2)
        CHECK_EQ(r.g3.draws[1].regs[texture_pointer(fp::kLogicOpUnit)], g_gr3d.logic_table[uint32_t(L::kNand)].iova + uint32_t(td.offset));
}

} // namespace

int main() {
    test_power();
    for (bool t30 : {true, false}) {
        g_t30 = t30;
        std::fprintf(stderr, "gr3d: Tegra%s\n", t30 ? "30" : "20");
        test_layouts();
        test_descriptors();
        test_rows();
        test_first_job();
        test_split_and_convert();
        test_instancing();
        test_depth_stencil();
        test_textures();
        test_fp_dma();
        test_clear_and_layout();
        test_fences_and_2d();
        test_fallback_clip();
        test_fallback_polygons();
        test_fallback_stipple();
        test_fallback_lines();
        test_declines();
        test_logic_op();
    }
    std::printf("gr3d: %d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
