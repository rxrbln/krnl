// Host test of the AMD R600/R700 programmable pipe (prog.cc) on the card model emu.h: GLSL programs drawn by the
// driver and by the software pipe, compared pixel by pixel, on an R600-class (RV670) and an R700-class (RV730) card
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gpu-srv/test/mock_kernel.h"
#include "core/shader/glsl.h"
#include "core/util/sw_pipe.h"
#include "core/util/sw_fmt.h"
#include "drivers/amd-r600/driver.cc"
#include "drivers/amd-r600/cp.cc"
#include "drivers/amd-r600/engine.cc"
#include "drivers/amd-r600/fixed.cc"
#include "drivers/amd-r600/pipe.cc"
#include "drivers/amd-r600/prog.cc"
#include "drivers/amd-r600/query.cc"
#include "drivers/amd-r600/msaa.cc"
#include "drivers/amd-r600/r600_2d.cc"
#include "drivers/amd-r600/r600_display.cc"
namespace fb { using namespace r600; }
#include "drivers/amd-r600/test/emu.h"

#include <cmath>
#include <cstdarg>
#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <vector>

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}
fb::FbDev* fb::probe_fb(abi::IoRing&) { return nullptr; }
namespace i2c {
void udelay(uint32_t) {}
} // namespace i2c

static emu::r600::Card g_emu;

namespace fb::r600 {
uint32_t r32(uintptr_t, uintptr_t off) { return g_emu.read(static_cast<uint32_t>(off)); }
void w32(uintptr_t, uintptr_t off, uint32_t v) { g_emu.write(static_cast<uint32_t>(off), v); }
} // namespace fb::r600

namespace {

namespace P = gpu::pipe;
namespace S = gpu::shader;
namespace G = gpu::shader::glsl;
using abi::PipeFmt;
using abi::PipePrim;
using Chip = emu::r600::Chip;
using fb::r600::Family;

int g_checks, g_failed;
int g_xfailed = -1; // within an expected failure: its failed checks, which do not count
std::string g_where;
uint64_t g_pixels; // compared

bool check(bool ok, const char* fmt, ...) {
    ++g_checks;
    if (ok) return true;
    if (g_xfailed >= 0 ? ++g_xfailed <= 60 : ++g_failed <= 60) {
        va_list ap;
        va_start(ap, fmt);
        printf("%s %s: ", g_xfailed >= 0 ? "  expected" : "FAIL", g_where.c_str());
        vprintf(fmt, ap);
        printf("\n");
        va_end(ap);
    }
    return false;
}

// ---------------------------------------------------------------- the card and its memory

constexpr uint64_t kMcBase = 0xa0000000;
constexpr size_t kVramBytes = 96u << 20; // room for a GSVS ring of 1024-vertex geometry shaders
constexpr uint64_t kBufEnd = 32u << 20; // test buffers below, programs above

enum CardKind { kRv670, kRv730, kCards };
const struct {
    const char* name;
    Chip chip;
    Family family;
    uint16_t device;
    uint32_t ramcfg;
} kCard[kCards] = {
    {"RV670", Chip::kRv670, Family::kRv670, abi::kPciDevAmdRv670Xt, 1u | 2u << 2},
    {"RV730", Chip::kRv730, Family::kRv730, abi::kPciDevAmdRv730Xt, 1u | 2u << 3},
};

fb::FbDev* dev() { return &fb::g_r600.base; }
uint64_t g_next;                     // bump allocator of the test's buffers
std::map<uint64_t, uint64_t> g_free; // the programs' memory: offset -> bytes
std::vector<uint8_t> g_ref(kVramBytes);

uint64_t fake_clock(fb::R600Dev*) {
    static uint64_t t;
    return t += 100;
}

std::vector<uint8_t> firmware(size_t words, uint32_t seed) {
    std::vector<uint8_t> v(words * 4);
    for (size_t i = 0; i < words; ++i) abi::wr_be32(&v[i * 4], static_cast<uint32_t>(i * 0x9e3779b9u) ^ seed);
    return v;
}

bool vram_take(fb::FbDev*, uint64_t bytes, uint64_t align, uint64_t& off) {
    for (auto it = g_free.begin(); it != g_free.end(); ++it) {
        const uint64_t at = (it->first + align - 1) & ~(align - 1), end = it->first + it->second;
        if (at + bytes > end) continue;
        const uint64_t start = it->first;
        g_free.erase(it);
        if (at > start) g_free[start] = at - start;
        if (end > at + bytes) g_free[at + bytes] = end - at - bytes;
        off = at;
        return true;
    }
    return false;
}

void vram_give(fb::FbDev*, uint64_t off, uint64_t bytes) {
    auto it = g_free.emplace(off, bytes).first;
    auto next = std::next(it);
    if (next != g_free.end() && off + bytes == next->first) it->second += next->second, g_free.erase(next);
    if (it != g_free.begin()) {
        auto prev = std::prev(it);
        if (prev->first + prev->second == it->first) prev->second += it->second, g_free.erase(it);
    }
}

uint64_t alloc(uint64_t bytes, uint64_t align = 4096) {
    const uint64_t at = (g_next + align - 1) & ~(align - 1);
    g_next = at + bytes;
    if (!check(g_next <= kBufEnd, "test memory full")) return 0;
    return at;
}

bool open_card(CardKind k) {
    g_emu.reset(kCard[k].chip, kVramBytes, kMcBase, kCard[k].ramcfg);
    g_emu.error = [](const std::string& s) { check(false, "card: %s", s.c_str()); };
    fb::R600Dev& d = fb::g_r600;
    d = fb::R600Dev{};
    d.mmio = 0x1000, d.family = kCard[k].family, d.device_id = kCard[k].device, d.clock_us = fake_clock;
    d.vram_mc_base = kMcBase;
    d.area = static_cast<uint32_t>((kVramBytes - fb::r600::kAreaBytes) & ~uint64_t{0xffff});
    d.vram = g_emu.vram.data();
    d.base.name = fb::r600::chip_name(d.family), d.base.hw_present = true;
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(d.vram), d.base.vram_bytes = d.area;
    d.base.width = 64, d.base.height = 48, d.base.pitch = 256, d.base.bpp = 32;
    d.base.vram_take = vram_take, d.base.vram_give = vram_give;
    g_next = 0, g_free.clear(), g_free[kBufEnd] = d.area - kBufEnd;
    std::fill(g_ref.begin(), g_ref.end(), 0);
    const bool r7 = fb::r600::is_r700(d.family);
    const std::vector<uint8_t> pfp = firmware(r7 ? 848 : 576, 0x50465000), me = firmware(r7 ? 1360 : 1792 * 3, 0x4d450000);
    g_where = std::string(kCard[k].name) + ", start";
    const bool ok = fb::r600::start(&d, pfp.data(), pfp.size(), me.data(), me.size());
    check(ok, "driver start failed in state %s", d.state);
    if (ok) fb::r600::init_prog(&d);
    return ok;
}

void finish() {
    fb::r600::wait_idle(dev());
    std::string why;
    const bool clean = g_emu.clean(&why); // before why.c_str(): argument order is unspecified
    check(clean, "%s", why.c_str());
}

// Bytes at the same offset in the card's memory and the reference's
uint64_t buffer(const void* data, size_t n, uint64_t align = 256) {
    const uint64_t at = alloc(n, align);
    memcpy(g_emu.vram.data() + at, data, n);
    memcpy(g_ref.data() + at, data, n);
    return at;
}
template <class T> P::Mem buf(const std::vector<T>& v) {
    const size_t n = v.size() * sizeof(T);
    return {buffer(v.data(), n), n};
}

// Large data in memory of the card's heap, given back at the end of the scope
struct HeapBuf {
    P::Mem mem{};
    template <class T> explicit HeapBuf(const std::vector<T>& v) {
        const size_t n = v.size() * sizeof(T);
        if (!check(vram_take(nullptr, n, 256, mem.vram), "test heap full")) return;
        memcpy(g_emu.vram.data() + mem.vram, v.data(), n), memcpy(g_ref.data() + mem.vram, v.data(), n);
        mem.size = n;
    }
    ~HeapBuf() { if (mem.size) vram_give(nullptr, mem.vram, mem.size); }
};

// ---------------------------------------------------------------- textures and targets

struct Tex {
    P::Texture card, ref;
};

// Texel bytes of (level, layer, x, y)
using TexelFn = std::function<void(uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint8_t* out)>;

Tex texture(PipeFmt fmt, abi::PipeTexTarget target, uint32_t w, uint32_t h, uint32_t depth, uint32_t levels, const TexelFn& fn) {
    Tex t;
    P::Texture& c = t.card;
    c.fmt = fmt, c.target = target, c.width = w, c.height = h, c.depth = depth, c.levels = levels, c.driver_layout = true;
    const uint64_t bytes = dev()->pipe_tex_size(dev(), c);
    check(bytes != 0, "pipe_tex_size of format %u target %u", static_cast<uint32_t>(fmt), static_cast<uint32_t>(target));
    const uint64_t align = dev()->pipe_tex_align ? dev()->pipe_tex_align(dev(), c) : 4096;
    c.mem = {alloc(bytes, align ? align : 4096), bytes};
    t.ref = c;
    t.ref.driver_layout = false;
    const uint64_t rbytes = P::linear_size(fmt, target, w, h, depth, levels);
    t.ref.mem = {alloc(rbytes), rbytes};
    const P::FmtInfo& fi = P::fmt_info(fmt);
    const uint32_t bpe = fi.bytes, block = fi.compressed ? 4 : 1; // fn fills a texel or a 4x4 block
    const bool vol = target == abi::PipeTexTarget::k3D;
    for (uint32_t l = 0; l < levels; ++l) {
        const uint32_t lw = std::max(1u, w >> l), lh = std::max(1u, h >> l), ld = vol ? std::max(1u, depth >> l) : depth;
        const uint32_t bw = (lw + block - 1) / block, bh = (lh + block - 1) / block;
        std::vector<uint8_t> rows(size_t{bw} * bh * bpe);
        for (uint32_t z = 0; z < ld; ++z) {
            for (uint32_t y = 0; y < bh; ++y)
                for (uint32_t x = 0; x < bw; ++x) fn(l, z, x, y, &rows[(size_t{y} * bw + x) * bpe]);
            check(dev()->pipe_tex_write(dev(), c, l, z, 0, 0, lw, lh, rows.data()), "pipe_tex_write level %u layer %u", l, z);
            const uint64_t at = t.ref.mem.vram + P::linear_offset(t.ref, l, z);
            const uint32_t pitch = P::linear_pitch(t.ref, l);
            for (uint32_t y = 0; y < bh; ++y) memcpy(&g_ref[at + uint64_t{y} * pitch], &rows[size_t{y} * bw * bpe], size_t{bw} * bpe);
        }
    }
    return t;
}

P::Surface target(PipeFmt fmt, uint32_t w, uint32_t h) {
    P::Surface s;
    const uint32_t bpe = P::fmt_info(fmt).bytes;
    s.fmt = fmt, s.width = w, s.height = h, s.pitch = ((w + 63) & ~63u) * bpe;
    s.mem = {alloc(uint64_t{s.pitch} * ((h + 7) & ~7u)), uint64_t{s.pitch} * h};
    return s;
}

struct Zs {
    P::Surface card, ref;
};

Zs depth_target(PipeFmt fmt, uint32_t w, uint32_t h) {
    Zs z;
    const uint32_t bpe = P::fmt_info(fmt).bytes;
    z.card.fmt = z.ref.fmt = fmt, z.card.width = z.ref.width = w, z.card.height = z.ref.height = h;
    const uint64_t bytes = dev()->pipe_zs_size(dev(), fmt, w, h, w * bpe);
    check(bytes != 0, "pipe_zs_size");
    const uint64_t align = dev()->pipe_zs_align ? dev()->pipe_zs_align(dev(), fmt, w, h, w * bpe) : 4096;
    z.card.driver_zs = true, z.card.mem = {alloc(bytes, align ? align : 4096), bytes};
    z.ref.pitch = w * bpe, z.ref.mem = {alloc(uint64_t{w} * bpe * h), uint64_t{w} * bpe * h};
    return z;
}

// A multisampled 2D target: in the driver's layout on the card, sample planes in the reference
struct MsSurf {
    P::Surface card, ref;
};
MsSurf ms_target(PipeFmt fmt, uint32_t w, uint32_t h, uint32_t samples) {
    MsSurf m;
    P::Texture t;
    t.fmt = fmt, t.width = w, t.height = h, t.samples = samples, t.driver_layout = true;
    const uint64_t bytes = dev()->pipe_tex_size(dev(), t);
    check(bytes != 0, "pipe_tex_size of format %u, %u samples", static_cast<uint32_t>(fmt), samples);
    const uint64_t align = dev()->pipe_tex_align ? dev()->pipe_tex_align(dev(), t) : 4096;
    P::Surface& c = m.card;
    c.fmt = fmt, c.width = c.tex_width = w, c.height = c.tex_height = h, c.samples = samples;
    c.mem = {alloc(bytes ? bytes : 4096, align ? align : 4096), bytes};
    const uint32_t bpe = P::fmt_info(fmt).bytes;
    P::Surface& r = m.ref;
    r.fmt = fmt, r.width = w, r.height = h, r.samples = samples, r.pitch = w * bpe;
    r.sample_stride = uint64_t{r.pitch} * h;
    r.mem = {alloc(r.sample_stride * samples), r.sample_stride * samples};
    return m;
}

// ---------------------------------------------------------------- programs

// Link stages vertex, fragment, geometry and their pipe stages
constexpr uint32_t kLinkStages = 3, kPipeStage[kLinkStages] = {0, 1, P::kStageGs};

struct Prog {
    G::Program p;
    P::Shader *cvs = nullptr, *cfs = nullptr, *svs = nullptr, *sfs = nullptr, *cgs = nullptr, *sgs = nullptr;
    std::vector<uint32_t> cb[kLinkStages];
    bool ok = false;
    ~Prog() {
        if (cvs) dev()->pipe_shader_destroy(dev(), cvs);
        if (cfs) dev()->pipe_shader_destroy(dev(), cfs);
        if (cgs) dev()->pipe_shader_destroy(dev(), cgs);
        if (svs) gpu::sw::sw_shader_destroy(svs);
        if (sfs) gpu::sw::sw_shader_destroy(sfs);
        if (sgs) gpu::sw::sw_shader_destroy(sgs);
    }
};

bool program(Prog& pr, const char* vs, const char* fs, const char* gs = nullptr, uint32_t version = 0) {
    G::Options opt;
    opt.max_version = version ? version : gs ? 150 : 140, opt.instancing = true, opt.texture_array = true, opt.uniform_blocks = true;
    opt.texture_lod = true, opt.texture_ms = true, opt.max_uniform_vec4s = 247;
    abi::PipeCaps caps{};
    dev()->pipe_caps(dev(), caps);
    opt.max_geometry_vertices = caps.max_gs_vertices, opt.max_geometry_components = caps.max_gs_vec4s * 4;
    opt.gpu_shader5 = gs != nullptr, opt.max_dual_source_draw_buffers = caps.features & abi::kPipeFeatDualSrc ? 1 : 0;
    G::Shader v, f, g;
    auto log = [](const auto& l) { return l.size() ? l.data() : "-"; };
    if (!check(G::compile(S::Stage::kVertex, vs, strlen(vs), opt, v), "GLSL vertex shader: %s", log(v.log)) ||
        !check(G::compile(S::Stage::kFragment, fs, strlen(fs), opt, f), "GLSL fragment shader: %s", log(f.log)) ||
        (gs && !check(G::compile(S::Stage::kGeometry, gs, strlen(gs), opt, g), "GLSL geometry shader: %s", log(g.log))) ||
        !check(G::link(v, f, nullptr, 0, pr.p, nullptr, 0, {}, gs ? &g : nullptr), "GLSL link: %s", log(pr.p.log)))
        return false;
    for (uint32_t s = 0; s < kLinkStages; ++s) {
        pr.cb[s].assign(size_t{pr.p.uniform_vec4s[s]} * 4 + 4, 0);
        for (uint32_t i = 0; i < pr.p.defaults[s].size() && i < pr.cb[s].size(); ++i) pr.cb[s][i] = pr.p.defaults[s][i];
    }
    dev()->pipe_reason = nullptr;
    pr.cvs = dev()->pipe_shader_create(dev(), pr.p.vs);
    check(pr.cvs, "vertex shader declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
    pr.cfs = dev()->pipe_shader_create(dev(), pr.p.fs);
    check(pr.cfs, "fragment shader declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
    pr.svs = gpu::sw::sw_shader_create(pr.p.vs), pr.sfs = gpu::sw::sw_shader_create(pr.p.fs);
    if (gs) {
        pr.cgs = dev()->pipe_shader_create(dev(), pr.p.gs);
        check(pr.cgs, "geometry shader declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
        pr.sgs = gpu::sw::sw_shader_create(pr.p.gs);
        if (!pr.cgs || !pr.sgs) return false;
    }
    return pr.ok = pr.cvs && pr.cfs && pr.svs && pr.sfs;
}

bool named(const G::Program& p, uint32_t name, const char* want) {
    const char* n = p.str(name);
    const size_t l = strlen(want);
    return !strncmp(n, want, l) && (n[l] == 0 || n[l] == '[');
}

// Words of a uniform: elements, columns, rows in that order
void set_uniform(Prog& pr, const char* name, const std::vector<uint32_t>& w) {
    for (const G::Uniform& u : pr.p.uniforms) {
        if (!named(pr.p, u.name, name) || u.block != G::kNoSlot) continue;
        for (uint32_t s = 0; s < kLinkStages; ++s) {
            if (u.offset.v[s] == G::kNoSlot) continue;
            uint32_t i = 0;
            for (uint32_t k = 0; k < u.array; ++k)
                for (uint32_t c = 0; c < u.cols; ++c)
                    for (uint32_t r = 0; r < u.rows && i < w.size(); ++r, ++i) {
                        const size_t at = u.offset.v[s] + (size_t{k} * u.cols + c) * u.col_slots() * 4 + r;
                        if (at < pr.cb[s].size()) pr.cb[s][at] = w[i];
                    }
        }
        return;
    }
    check(false, "no uniform %s", name);
}
uint32_t fbits(float f) {
    uint32_t u;
    memcpy(&u, &f, 4);
    return u;
}
void set_f(Prog& pr, const char* name, std::initializer_list<float> v) {
    std::vector<uint32_t> w;
    for (float f : v) w.push_back(fbits(f));
    set_uniform(pr, name, w);
}
void set_i(Prog& pr, const char* name, std::initializer_list<int32_t> v) {
    std::vector<uint32_t> w;
    for (int32_t i : v) w.push_back(static_cast<uint32_t>(i));
    set_uniform(pr, name, w);
}

int32_t attrib_loc(const Prog& pr, const char* name) {
    for (const G::Attribute& a : pr.p.attribs)
        if (named(pr.p, a.name, name)) return a.location;
    check(false, "no attribute %s", name);
    return -1;
}

// ---------------------------------------------------------------- scenes

struct Scene {
    P::State st;
    Prog* prog = nullptr;
    const Zs* zs = nullptr;
    P::Surface ref_color[8]; // the software's colour where it differs from the card's: multisampled targets
    struct Bind {
        uint32_t stage, unit;
        const Tex* tex;
        P::Sampler samp;
        uint8_t swizzle[4] = {0, 1, 2, 3};
    };
    std::vector<Bind> tex;
    struct Ubo {
        uint32_t stage, binding;
        P::Mem mem;
    };
    std::vector<Ubo> ubo;
    uint32_t w = 64, h = 48;
    explicit Scene(uint32_t width = 64, uint32_t height = 48) : w(width), h(height) {
        st.vp = {0, 0, static_cast<float>(w), static_cast<float>(h), 0, 1};
    }
    void color(uint32_t i, PipeFmt f) {
        st.color[i] = target(f, w, h);
        st.ncolor = std::max(st.ncolor, i + 1);
    }
    void attrib(const char* name, uint32_t slot, PipeFmt f, uint32_t offset = 0) {
        const int32_t loc = attrib_loc(*prog, name);
        if (loc < 0) return;
        P::Attrib& a = st.attrib[st.nattrib++];
        a.location = static_cast<uint8_t>(loc), a.slot = static_cast<uint8_t>(slot), a.fmt = f, a.offset = offset;
    }
    void vbuf(uint32_t slot, P::Mem m, uint32_t stride, uint32_t divisor = 0) { st.vb[slot] = {m, stride, divisor, 0}; }
    // The texture of a sampler uniform in both stages that use it
    void sampler(const char* name, const Tex& t, const P::Sampler& s, const uint8_t* swz = nullptr) {
        for (const G::Uniform& u : prog->p.uniforms) {
            if (!named(prog->p, u.name, name) || u.sampler == G::kNoSlot) continue;
            bind(prog->p.samplers[u.sampler], t, s, swz);
            return;
        }
        check(false, "no sampler %s", name);
    }
    void bind(const G::SamplerUnit& su, const Tex& t, const P::Sampler& s, const uint8_t* swz) {
        for (uint32_t st_ = 0; st_ < kLinkStages; ++st_) {
            if (!(su.stages >> st_ & 1)) continue;
            Bind b;
            b.stage = kPipeStage[st_], b.unit = su.unit[st_], b.tex = &t, b.samp = s;
            if (swz) memcpy(b.swizzle, swz, 4);
            tex.push_back(b);
        }
    }
    void block(const char* name, P::Mem m) {
        for (const G::UniformBlock& b : prog->p.blocks)
            if (named(prog->p, b.name, name)) {
                for (uint32_t s = 0; s < kLinkStages; ++s)
                    if (b.cbuf[s]) ubo.push_back({kPipeStage[s], b.cbuf[s], m});
                return;
            }
        check(false, "no block %s", name);
    }
    // The states of both sides
    void states(P::State& a, P::State& b) const {
        a = st, b = st;
        a.vs = prog->cvs, a.fs = prog->cfs, b.vs = prog->svs, b.fs = prog->sfs;
        a.vs_ir = b.vs_ir = &prog->p.vs, a.fs_ir = b.fs_ir = &prog->p.fs;
        if (prog->cgs) a.gs = prog->cgs, b.gs = prog->sgs, a.gs_ir = b.gs_ir = &prog->p.gs;
        for (uint32_t s = 0; s < kLinkStages; ++s) {
            P::CBuf c;
            c.cpu = reinterpret_cast<const uint8_t*>(prog->cb[s].data()), c.bytes = static_cast<uint32_t>(prog->cb[s].size() * 4);
            a.cb[kPipeStage[s]][0] = b.cb[kPipeStage[s]][0] = c;
        }
        for (const Ubo& u : ubo) {
            P::CBuf c;
            c.mem = u.mem, c.bytes = static_cast<uint32_t>(u.mem.size);
            a.cb[u.stage][u.binding] = b.cb[u.stage][u.binding] = c;
        }
        for (const Bind& t : tex) {
            a.tex[t.stage][t.unit] = {t.tex->card, t.samp};
            b.tex[t.stage][t.unit] = {t.tex->ref, t.samp};
            memcpy(a.tex[t.stage][t.unit].tex.swizzle, t.swizzle, 4);
            memcpy(b.tex[t.stage][t.unit].tex.swizzle, t.swizzle, 4);
        }
        if (zs) a.zs = zs->card, b.zs = zs->ref;
        for (uint32_t i = 0; i < 8; ++i)
            if (ref_color[i].valid()) b.color[i] = ref_color[i];
    }
    void clear(uint32_t mask, std::initializer_list<float> c = {0, 0, 0, 0}, float depth = 1.0f, uint8_t stencil = 0,
               const uint32_t* bits = nullptr) {
        P::State a, b;
        states(a, b);
        P::Clear cl;
        cl.mask = mask | abi::kPipeClearNoMasks, cl.depth = depth, cl.stencil = stencil;
        uint32_t i = 0;
        for (float f : c) cl.color[i] = f, cl.color_bits[i] = fbits(f), ++i;
        if (bits) memcpy(cl.color_bits, bits, 16);
        a.scissor_en = b.scissor_en = false;
        check(dev()->pipe_clear(dev(), a, cl), "clear declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
        // the software clears one layer: each layer of layered targets on its own, as gpu-srv does
        uint32_t layers = b.zs.valid() ? b.zs.layers : 1;
        for (uint32_t i = 0; i < b.ncolor; ++i) layers = std::max(layers, b.color[i].layers);
        for (uint32_t l = 0; l < layers; ++l) {
            P::State c = b;
            auto at = [l](P::Surface& sf) {
                if (!sf.valid() || sf.layers <= 1) return;
                if (l >= sf.layers) sf = P::Surface{};
                else sf.mem.vram += l * sf.layer_stride, sf.mem.size = uint64_t{sf.pitch} * sf.height, sf.layers = 1;
            };
            for (uint32_t i = 0; i < c.ncolor; ++i) at(c.color[i]);
            at(c.zs);
            check(gpu::sw::sw_pipe_clear(g_ref.data(), g_ref.size(), c, cl), "software clear");
        }
    }
    void draw(PipePrim prim, uint32_t count, uint32_t first = 0, uint32_t instances = 1, bool indexed = false,
              int32_t base_vertex = 0, uint32_t base_instance = 0, P::PrimCount* prims = nullptr, uint64_t* samples = nullptr) {
        P::Draw d;
        d.prim = prim, d.count = count, d.first = first, d.instances = instances, d.indexed = indexed;
        d.base_vertex = base_vertex, d.base_instance = base_instance;
        P::State a, b;
        states(a, b);
        b.rs.line_major = 1; // the PA's line parameters as the model has them (UNVERIFIED, emu.h line())
        dev()->pipe_reason = nullptr;
        const bool ok = dev()->pipe_draw_supported(dev(), a, d);
        if (!check(ok, "draw declined: %s %u", dev()->pipe_reason ? dev()->pipe_reason : "-", dev()->pipe_reason_val)) return;
        d.supported = true;
        const bool drawn = dev()->pipe_draw(dev(), a, d);
        check(drawn, "draw failed: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
        d.supported = false;
        check(gpu::sw::sw_pipe_draw(g_ref.data(), g_ref.size(), b, d, samples, prims), "software draw");
    }
};

// ---------------------------------------------------------------- comparison

double half_to_float(uint16_t h) {
    const int e = h >> 10 & 31, m = h & 1023;
    const double v = e == 0 ? std::ldexp(m, -24) : e == 31 ? (m ? NAN : INFINITY) : std::ldexp(m + 1024, e - 25);
    return h & 0x8000 ? -v : v;
}

// Component c of a texel as a number, its tolerance next to it
double component(PipeFmt f, const uint8_t* p, uint32_t c, double& tol) {
    const P::FmtInfo& fi = P::fmt_info(f);
    if (f == PipeFmt::kR11G11B10Float) { // 6 and 5 mantissa bits
        uint32_t v;
        float o[3];
        memcpy(&v, p, 4), gpu::sw::unpack_r11g11b10f(v, o);
        return tol = 1.0 / 32, o[c];
    }
    if (f == PipeFmt::kR10G10B10A2Unorm || f == PipeFmt::kR10G10B10A2Uint) {
        uint32_t v;
        memcpy(&v, p, 4);
        const uint32_t bits = c == 3 ? 2 : 10, raw = v >> 10 * c & ((1u << bits) - 1);
        if (f == PipeFmt::kR10G10B10A2Uint) return tol = 0, double(raw);
        return tol = 2.5 / 1023, double(raw) / double((1u << bits) - 1);
    }
    const uint32_t size = fi.bytes / fi.comps;
    uint64_t raw = 0;
    memcpy(&raw, p + c * size, size);
    switch (fi.kind) {
    case P::kUnorm: tol = size == 1 ? 2.5 / 255 : 8.0 / 65535; return double(raw) / double((1ull << (8 * size)) - 1);
    case P::kSnorm: {
        const int64_t s = static_cast<int64_t>(raw << (64 - 8 * size)) >> (64 - 8 * size);
        tol = size == 1 ? 2.5 / 127 : 8.0 / 32767;
        return std::max(-1.0, double(s) / double((1ll << (8 * size - 1)) - 1));
    }
    case P::kSint: tol = 0; return double(static_cast<int64_t>(raw << (64 - 8 * size)) >> (64 - 8 * size));
    case P::kUint: tol = 0; return double(raw);
    case P::kFloat:
        if (size == 2) return tol = 2e-3, half_to_float(static_cast<uint16_t>(raw));
        {
            float v;
            memcpy(&v, &raw, 4);
            tol = 2e-5;
            return v;
        }
    default: tol = 0; return double(raw);
    }
}

// Each target of the scene on the card against the software; at most `allowed` pixels differ
// tol: the components' tolerance as a multiple of the format's
void compare(const Scene& sc, const char* what, uint32_t allowed = 0, double tol_scale = 1.0, bool need_change = true) {
    finish();
    for (uint32_t t = 0; t < sc.st.ncolor; ++t) {
        const P::Surface& s = sc.st.color[t];
        if (!s.valid()) continue;
        const P::FmtInfo& fi = P::fmt_info(s.fmt);
        uint32_t bad = 0, shown = 0, changed = 0;
        for (uint32_t y = 0; y < s.height; ++y)
            for (uint32_t x = 0; x < s.width; ++x) {
                const uint64_t at = s.mem.vram + uint64_t{y} * s.pitch + uint64_t{x} * fi.bytes;
                const uint8_t *c = g_emu.vram.data() + at, *r = g_ref.data() + at;
                bool same = true;
                for (uint32_t k = 0; k < fi.comps; ++k) {
                    double tol;
                    const double a = component(s.fmt, c, k, tol), b = component(s.fmt, r, k, tol);
                    tol *= tol_scale;
                    const double lim = fi.kind == P::kFloat ? tol * std::max(1.0, std::fabs(b)) : tol + 1e-9;
                    if (!(std::fabs(a - b) <= lim) && !(std::isnan(a) && std::isnan(b))) same = false;
                }
                if (memcmp(r, g_ref.data() + s.mem.vram, fi.bytes)) ++changed;
                ++g_pixels;
                if (same) continue;
                ++bad;
                if (bad > allowed && shown++ < 4) {
                    std::string cs, rs;
                    for (uint32_t k = 0; k < fi.comps; ++k) {
                        double tol;
                        char b[64];
                        snprintf(b, sizeof(b), " %g", component(s.fmt, c, k, tol)), cs += b;
                        snprintf(b, sizeof(b), " %g", component(s.fmt, r, k, tol)), rs += b;
                    }
                    printf("  %s target %u (%u,%u): card%s, software%s\n", what, t, x, y, cs.c_str(), rs.c_str());
                }
            }
        check(bad <= allowed, "%s: target %u, %u pixels differ (%u allowed)", what, t, bad, allowed);
        if (need_change && t == 0) check(changed > 0, "%s: nothing drawn", what);
    }
}

// ---------------------------------------------------------------- vertex data helpers

uint32_t g_rng = 1;
uint32_t rnd() { return g_rng = g_rng * 1664525u + 1013904223u; }
float frand(float lo, float hi) { return lo + (hi - lo) * float(rnd() >> 8) / float(1u << 24); }

uint64_t g_run_seed = 1;

// Each case draws from a stream of its own, so that new cases leave the scenes of the others alone, and the outer
// stream goes on unchanged after it; R600_CASE="<where>=<seed>;..." replays the seeds failed cases printed
struct CaseStream {
    uint32_t outer = g_rng;
    uint64_t seed;
    int failed = g_failed;
    std::string where;
    CaseStream(const std::string& w, uint32_t round, const uint64_t* pinned = nullptr) : where(w) {
        seed = (g_run_seed + uint64_t{round} * 0x9e3779b97f4a7c15ull) ^ 0xcbf29ce484222325ull; // FNV-1a, murmur3 finaliser
        for (const char c : where) seed = (seed ^ static_cast<uint8_t>(c)) * 0x100000001b3ull;
        seed ^= seed >> 33, seed *= 0xff51afd7ed558ccdull, seed ^= seed >> 33;
        if (pinned) seed = *pinned;
        if (const char* e = getenv("R600_CASE"))
            for (std::string_view l = e; !l.empty();) {
                const size_t end = std::min(l.find(';'), l.size()), eq = l.substr(0, end).rfind('=');
                if (eq != std::string_view::npos && l.substr(0, eq) == where)
                    seed = strtoull(std::string(l.substr(eq + 1, end - eq - 1)).c_str(), nullptr, 0);
                l.remove_prefix(std::min(end + 1, l.size()));
            }
        g_rng = static_cast<uint32_t>(seed ^ seed >> 32);
    }
    ~CaseStream() {
        if (g_failed != failed) printf("%s: R600_CASE=\"%s=%#llx\"\n", where.c_str(), where.c_str(), static_cast<unsigned long long>(seed));
        g_rng = outer;
    }
};

// x, y in pixels of a w x h target to clip space
void ndc(float px, float py, uint32_t w, uint32_t h, float& x, float& y) {
    x = px / float(w) * 2.0f - 1.0f, y = py / float(h) * 2.0f - 1.0f;
}

const char* kVsColor = "#version 130\nin vec4 pos; in vec4 col; out vec4 v;\nvoid main() { v = col; gl_Position = pos; }\n";
const char* kFsColor = "#version 130\nin vec4 v; out vec4 c;\nvoid main() { c = v; }\n";

// ---------------------------------------------------------------- cases

// Random triangles in and beyond the view volume, perspective, RGBA8 colours: clipping and interpolation
void case_triangles() {
    g_where += ", triangles";
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 24; ++i) {
        const float w = frand(0.5f, 2.0f);
        pos.insert(pos.end(), {frand(-1.4f, 1.4f) * w, frand(-1.4f, 1.4f) * w, frand(-1.3f, 1.3f) * w, w});
        col.push_back(rnd());
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor, {0.1f, 0.2f, 0.3f, 1.0f});
    sc.draw(PipePrim::kTriangles, 3 * 24);
    compare(sc, "triangles", 6);
}

// One point per vertex at a pixel centre, the attribute in the colour of an RGBA32F target
struct AttrCase {
    PipeFmt fmt;
    uint32_t bytes;
    const char* type; // GLSL type of the input
};

void case_attributes() {
    const AttrCase cases[] = {
        {PipeFmt::kR32Float, 4, "vec4"}, {PipeFmt::kR32G32Float, 8, "vec4"}, {PipeFmt::kR32G32B32Float, 12, "vec4"},
        {PipeFmt::kR16G16Float, 4, "vec4"}, {PipeFmt::kR16G16B16A16Float, 8, "vec4"}, {PipeFmt::kR8Unorm, 1, "vec4"},
        {PipeFmt::kR8G8Unorm, 2, "vec4"}, {PipeFmt::kB8G8R8A8Unorm, 4, "vec4"}, {PipeFmt::kR8G8B8A8Snorm, 4, "vec4"},
        {PipeFmt::kR16G16Snorm, 4, "vec4"}, {PipeFmt::kR16G16B16A16Unorm, 8, "vec4"}, {PipeFmt::kR8G8B8A8Uscaled, 4, "vec4"},
        {PipeFmt::kR16G16B16A16Sscaled, 8, "vec4"}, {PipeFmt::kR8G8B8A8Uint, 4, "uvec4"}, {PipeFmt::kR16G16Sint, 4, "ivec4"},
        {PipeFmt::kR32G32B32A32Sint, 16, "ivec4"}, {PipeFmt::kR32Uint, 4, "uvec4"}, {PipeFmt::kR32G32B32Sint, 12, "ivec4"},
    };
    const std::string base = g_where;
    for (const AttrCase& ac : cases) {
        char name[64];
        snprintf(name, sizeof(name), ", attribute format %u", static_cast<uint32_t>(ac.fmt));
        g_where = base + name;
        char vs[400];
        snprintf(vs, sizeof(vs),
                 "#version 130\nin vec2 pos; in %s a; out vec4 v;\nvoid main() { v = vec4(a) * 0.01; gl_Position = vec4(pos, 0.0, 1.0); }\n",
                 ac.type);
        Prog pr;
        if (!program(pr, vs, kFsColor)) continue;
        Scene sc(16, 8);
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR32G32B32A32Float);
        std::vector<float> pos;
        std::vector<uint8_t> data(16 * 8 * ac.bytes);
        for (uint32_t i = 0; i < 16 * 8; ++i) {
            float x, y;
            ndc(float(i % 16) + 0.5f, float(i / 16) + 0.5f, 16, 8, x, y);
            pos.insert(pos.end(), {x, y});
        }
        for (auto& b : data) b = static_cast<uint8_t>(rnd() >> 24);
        if (P::fmt_info(ac.fmt).kind == P::kFloat && ac.bytes / P::fmt_info(ac.fmt).comps == 4)
            for (size_t i = 0; i < data.size(); i += 4) {
                const float f = frand(-100, 100);
                memcpy(&data[i], &f, 4);
            }
        if (P::fmt_info(ac.fmt).kind == P::kFloat && ac.bytes / P::fmt_info(ac.fmt).comps == 2)
            for (size_t i = 0; i < data.size(); i += 2) data[i + 1] &= 0x5f; // finite halves
        sc.vbuf(0, buf(pos), 8), sc.vbuf(1, buf(data), ac.bytes);
        sc.attrib("pos", 0, PipeFmt::kR32G32Float), sc.attrib("a", 1, ac.fmt);
        sc.clear(abi::kPipeClearColor, {-7, -7, -7, -7});
        sc.draw(PipePrim::kPoints, 16 * 8);
        compare(sc, "attribute");
    }
    g_where = base;
}

// Locations without an attribute read State::attrib_value
void case_attrib_value() {
    g_where += ", attribute values";
    Prog pr;
    if (!program(pr, "#version 130\nin vec2 pos; in vec4 k; in ivec4 n; out vec4 v;\n"
                     "void main() { v = k + vec4(n); gl_Position = vec4(pos, 0.0, 1.0); }\n",
                 kFsColor))
        return;
    Scene sc(16, 8);
    sc.prog = &pr;
    sc.color(0, PipeFmt::kR32G32B32A32Float);
    std::vector<float> pos = {-0.9f, -0.9f, 0.1f, 0.3f, 0.6f, -0.2f};
    sc.vbuf(0, buf(pos), 8);
    sc.attrib("pos", 0, PipeFmt::kR32G32Float);
    const int32_t k = attrib_loc(pr, "k"), n = attrib_loc(pr, "n");
    const float kv[4] = {0.25f, -1.5f, 3.0f, 0.125f};
    for (int c = 0; c < 4; ++c) sc.st.attrib_value[k][c] = fbits(kv[c]), sc.st.attrib_value[n][c] = static_cast<uint32_t>(c * 7 - 5);
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 0});
    sc.draw(PipePrim::kTriangles, 3);
    compare(sc, "attribute values", 2);
}

// Index sizes, base vertex, first index, primitive restart; restart 2: a restart index wider than the index type,
// whose low bits appear as indices and must not restart (GL 4.6 section 10.3.6)
void case_indices() {
    const std::string base = g_where;
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 40; ++i) {
        pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), frand(-0.9f, 0.9f), 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    for (uint32_t bytes : {1u, 2u, 4u})
        for (uint32_t restart = 0; restart < (bytes < 4 ? 3u : 2u); ++restart) {
            char name[64];
            snprintf(name, sizeof(name), ", %u-byte indices%s", bytes, restart == 2 ? " with a wider restart index" : restart ? " with restart" : "");
            g_where = base + name;
            Prog pr;
            if (!program(pr, kVsColor, kFsColor)) return;
            Scene sc;
            sc.prog = &pr;
            sc.color(0, PipeFmt::kR8G8B8A8Unorm);
            sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
            sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
            const uint32_t n = 30, cut = restart == 2 ? (1u << 8 * bytes) + 5 : bytes == 1 ? 0xff : bytes == 2 ? 0xffff : 0xffffffffu;
            std::vector<uint8_t> idx(size_t{n + 4} * bytes);
            for (uint32_t i = 0; i < n + 4; ++i) {
                uint32_t v = rnd() % 30;
                if (restart && i % 7 == 6) v = cut;
                memcpy(&idx[size_t{i} * bytes], &v, bytes);
            }
            sc.st.ib.mem = buf(idx), sc.st.ib.index_bytes = bytes, sc.st.ib.restart = restart, sc.st.ib.restart_index = cut;
            sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
            sc.draw(restart ? PipePrim::kTriangleStrip : PipePrim::kTriangles, n, 2, 1, true, restart ? 0 : 7);
            compare(sc, "indices", 8);
        }
    g_where = base;
}

// Hardware checklist: a long gradient line, 1 and 3 pixels wide, ends on pixel centres and off the grid. With the
// PA's major-axis parameters (UNVERIFIED, emu.h line()) the pixels across the minor axis of a column match; with
// GL 4.6 equation 14.5 they step by the slope
void case_line_params() {
    const std::string base = g_where;
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    const float ends[2][4] = {{4.5f, 10.5f, 59.5f, 30.5f}, {3.3f, 40.8f, 60.7f, 17.1f}};
    for (uint32_t e = 0; e < 2; ++e)
        for (float w : {1.0f, 3.0f}) {
            char name[80];
            snprintf(name, sizeof(name), ", line parameters %s, width %g", e ? "off the grid" : "on pixel centres", w);
            g_where = base + name;
            Scene sc;
            sc.prog = &pr;
            sc.color(0, PipeFmt::kR8G8B8A8Unorm);
            float x0, y0, x1, y1;
            ndc(ends[e][0], ends[e][1], 64, 48, x0, y0), ndc(ends[e][2], ends[e][3], 64, 48, x1, y1);
            sc.vbuf(0, buf(std::vector<float>{x0, y0, 0.0f, 1.0f, x1, y1, 0.5f, 1.0f}), 16);
            sc.vbuf(1, buf(std::vector<uint32_t>{0xff00ff00u, 0xff0000ffu}), 4); // green to red
            sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
            sc.st.rs.line_width = w;
            sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
            sc.draw(PipePrim::kLines, 2);
            compare(sc, "line parameters", 0);
        }
    g_where = base;
}

// Every primitive type, points and lines in several sizes
void case_primitives() {
    const std::string base = g_where;
    struct Pr {
        PipePrim prim;
        uint32_t count;
        float size;
        uint32_t allowed;
    } const prims[] = {
        {PipePrim::kPoints, 40, 1, 0},       {PipePrim::kPoints, 40, 5, 4},       {PipePrim::kLines, 40, 1, 0},
        {PipePrim::kLines, 40, 3, 0},        {PipePrim::kLineStrip, 30, 1, 0},    {PipePrim::kLineLoop, 20, 1, 0},
        {PipePrim::kTriangleStrip, 20, 1, 8}, {PipePrim::kTriangleFan, 12, 1, 8}, {PipePrim::kQuads, 24, 1, 8},
        {PipePrim::kQuadStrip, 14, 1, 8},     {PipePrim::kPolygon, 8, 1, 6},
    };
    for (const Pr& p : prims) {
        char name[64];
        snprintf(name, sizeof(name), ", primitive %u size %g", static_cast<uint32_t>(p.prim), p.size);
        g_where = base + name;
        Prog pr;
        if (!program(pr, kVsColor, kFsColor)) return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        std::vector<float> pos;
        std::vector<uint32_t> col;
        const bool quads = p.prim == PipePrim::kQuads || p.prim == PipePrim::kQuadStrip;
        std::vector<float> fcol;
        for (uint32_t i = 0; quads && i < p.count; ++i) {
            float px, py;
            if (p.prim == PipePrim::kQuads) { // convex: corners at rising angles around a centre
                const float cx = 8.0f + float(i / 4 % 3) * 20.0f, cy = 8.0f + float(i / 12) * 24.0f;
                const float a = 1.5707963f * float(i % 4) + frand(0.1f, 1.2f), r = frand(4, 9);
                px = cx + r * std::cos(a), py = cy + r * std::sin(a);
            } else { // a band with x rising
                px = 2.0f + float(i / 2) * 9.0f + frand(0, 3), py = i % 2 ? frand(30, 46) : frand(2, 18);
            }
            float x, y;
            ndc(px, py, 64, 48, x, y);
            pos.insert(pos.end(), {x, y, 0.25f * x, 1.0f});
            fcol.insert(fcol.end(), {0.5f + 0.4f * x, 0.5f + 0.4f * y, 0.5f - 0.3f * x + 0.2f * y, 1.0f});
        }
        for (uint32_t i = 0; !quads && i < p.count; ++i) {
            float x, y;
            if (p.prim == PipePrim::kPolygon || p.prim == PipePrim::kTriangleFan) { // convex: a circle
                const float a = 6.2831853f * float(i) / float(p.count);
                x = 0.8f * std::cos(a), y = 0.8f * std::sin(a);
            } else {
                // off any grid: x- or y-major ties and pixel-centre ties are not compared
                ndc(frand(2.0f, 62.0f), frand(2.0f, 46.0f), 64, 48, x, y);
            }
            pos.insert(pos.end(), {x, y, frand(-0.5f, 0.5f), 1.0f});
            col.push_back(rnd() | 0xff000000u);
        }
        sc.vbuf(0, buf(pos), 16);
        if (quads) sc.vbuf(1, buf(fcol), 16);
        else sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, quads ? PipeFmt::kR32G32B32A32Float : PipeFmt::kR8G8B8A8Unorm);
        sc.st.rs.point_size = p.size, sc.st.rs.line_width = p.size;
        sc.st.rs.flags |= abi::kPipeRsFlatFirst;
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.draw(p.prim, p.count);
        compare(sc, "primitive", p.allowed);
    }
    g_where = base;
}

// Line stipple: lists (the counter restarts per line), strips and loops (it goes on), the adjacency kinds as their
// main vertices, widths 1-3, factors 1-256; inside the viewport, off the pixel grid
// Smooth lines as line_gs() quads: lists, strips and loops of the vertex shader alone (line_pass_gs), stippled lists, a
// flat varying, blending; a geometry shader's strips, stippled
void case_line_smooth() {
    g_where += ", smooth lines";
    Prog pr, pg;
    const char* vs = "#version 150\nin vec4 pos; in vec4 col; out vec4 vc; flat out float fl;\n"
                     "void main() { vc = col; fl = col.z; gl_Position = pos; }\n";
    const char* fs = "#version 150\nin vec4 vc; flat in float fl; out vec4 c;\nvoid main() { c = vec4(vc.x + 0.25 * fl, vc.yzw); }\n";
    if (!program(pr, vs, fs, nullptr, 150) ||
        !program(pg, vs, "#version 150\nin vec4 gvc; flat in float gfl; out vec4 c;\nvoid main() { c = vec4(gvc.x + 0.25 * gfl, gvc.yzw); }\n",
                 "#version 150\nlayout(lines) in; layout(line_strip, max_vertices = 6) out;\nin vec4 vc[]; flat in float fl[];\n"
                 "out vec4 gvc; flat out float gfl;\n"
                 "void main() { for (int s = 0; s < 2; ++s) { for (int i = 0; i < 3; ++i) { int j = (s + i) % 2; gvc = vc[j]; gfl = fl[j];\n"
                 "  gl_Position = gl_in[j].gl_Position + vec4(0.03 * float(i) - 0.03, 0.04 * float(s) - 0.02 * float(i), 0.0, 0.0);\n"
                 "  EmitVertex(); }\n  EndPrimitive(); } }\n"))
        return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 48; ++i) {
        float x, y;
        ndc(frand(2.0f, 62.0f), frand(2.0f, 46.0f), 64, 48, x, y);
        pos.insert(pos.end(), {x, y, frand(-0.5f, 0.5f), 1.0f});
        col.push_back(rnd() | 0x80000000u);
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.st.rs.flags |= abi::kPipeRsLineSmooth;
    P::Blend& b = sc.st.blend[0];
    for (uint32_t k = 0; k < 4; ++k) {
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        b.enable = k != 0, b.src_rgb = b.src_a = abi::PipeBlendFactor::kSrcAlpha;
        b.dst_rgb = b.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
        sc.st.rs.line_width = 0.5f + frand(0.0f, 5.0f);
        sc.st.rs.flags = (sc.st.rs.flags & ~abi::kPipeRsFlatFirst) | (k == 3 ? abi::kPipeRsFlatFirst : 0u);
        sc.prog = &pr;
        sc.st.rs.flags &= ~abi::kPipeRsLineStipple;
        sc.draw(PipePrim::kLineStrip, 6, 10), sc.draw(PipePrim::kLineLoop, 5, 16);
        sc.st.rs.flags |= k & 1 ? abi::kPipeRsLineStipple : 0u;
        sc.st.rs.line_pattern = static_cast<uint16_t>(rnd() | 1), sc.st.rs.line_factor = static_cast<uint16_t>(1 + rnd() % 4);
        sc.draw(PipePrim::kLines, 10, 0);
        sc.draw(k & 1 ? PipePrim::kLinesAdj : PipePrim::kLineStripAdj, 8, 32); // GL draws the inner vertices
        sc.prog = &pg;
        sc.draw(PipePrim::kLines, 8, 24);
        char what[96];
        snprintf(what, sizeof(what), "smooth lines width %g%s%s", static_cast<double>(sc.st.rs.line_width), k & 1 ? ", stippled" : "",
                 k == 3 ? ", first provokes" : "");
        // unblended: a fragment of coverage near 0 at a quad edge, alpha 0 in the software pipe, may be left out
        compare(sc, what, k ? 0 : 4);
    }
}

// Smooth points: point_aa_fs() on the PA's sprite squares, alone and blended, from the program's size, of polygons drawn as
// points; smooth points with filled faces are declined. Sizes on the PA's 1/8 pixel steps (PA_SU_POINT_SIZE 12.4 half
// sizes); polygons inside the view volume, as the model draws points at the unclipped vertices only (emu.h triangle())
void case_point_smooth() {
    g_where += ", smooth points";
    Prog pr, pp;
    if (!program(pr, kVsColor, kFsColor) ||
        !program(pp, "#version 130\nin vec4 pos; in vec4 col; out vec4 v;\n"
                 "void main() { v = col; gl_Position = pos; gl_PointSize = floor(8.0 + 72.0 * col.w) / 8.0; }\n",
                 kFsColor))
        return;
    for (uint32_t k = 0; k < 4; ++k) {
        Scene sc;
        sc.prog = k == 3 ? &pp : &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t i = 0; i < 18; ++i) {
            float x, y;
            const float e = k == 2 ? 2.0f : -4.0f;
            ndc(frand(e, 64.0f - e), frand(e, 48.0f - e), 64, 48, x, y);
            pos.insert(pos.end(), {x, y, frand(-0.9f, 0.9f), 1.0f});
            col.push_back(rnd() | 0x40000000u);
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.clear(abi::kPipeClearColor, {0.2f, 0.1f, 0.4f, 1});
        sc.st.rs.flags |= abi::kPipeRsPointSmooth | (k == 3 ? abi::kPipeRsProgPointSize : 0u);
        sc.st.rs.point_size = static_cast<float>(8 + rnd() % 88) / 8.0f;
        P::Blend& b = sc.st.blend[0];
        b.enable = k > 0;
        b.src_rgb = b.src_a = abi::PipeBlendFactor::kSrcAlpha, b.dst_rgb = b.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
        if (k == 2) {
            sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kPoint;
            sc.draw(PipePrim::kTriangles, 18);
        } else {
            sc.draw(PipePrim::kPoints, 18);
        }
        char what[96];
        snprintf(what, sizeof(what), "smooth points %g%s%s", static_cast<double>(sc.st.rs.point_size), k ? ", blended" : "",
                 k == 2 ? ", polygons" : k == 3 ? ", program size" : "");
        // unblended: a fragment of coverage near 0 at the circle, alpha 0 in the software pipe, may be left out
        compare(sc, what, k ? 0 : 4);
        if (k == 2) {
            sc.st.rs.poly_back = abi::PipePolyMode::kFill;
            P::Draw dr;
            dr.prim = PipePrim::kTriangles, dr.count = 3;
            P::State a, rb;
            sc.states(a, rb);
            check(!dev()->pipe_draw_supported(dev(), a, dr), "smooth points with filled faces declined");
        }
    }
}

// Polygon stipple: poly_stipple_fs() and a texture of the pattern, two patterns, rows from the top and (FragCoord lower
// left) from the bottom, with depth; line faces with stipple are declined
void case_poly_stipple() {
    g_where += ", polygon stipple";
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    for (uint32_t k = 0; k < 3; ++k) {
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        const Zs z = depth_target(PipeFmt::kZ24UnormS8Uint, sc.w, sc.h);
        sc.zs = &z;
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t i = 0; i < 3 * 10; ++i) {
            const float w = frand(0.6f, 1.8f);
            pos.insert(pos.end(), {frand(-1.2f, 1.2f) * w, frand(-1.2f, 1.2f) * w, frand(-0.9f, 0.9f) * w, w});
            col.push_back(rnd() | 0xff000000u);
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth, {0, 0, 0, 1}, 1.0f);
        sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
        sc.st.rs.flags |= abi::kPipeRsPolyStipple | (k == 1 ? abi::kPipeRsFragCoordLowerLeft : 0u);
        for (uint32_t r = 0; r < 32; ++r) sc.st.rs.poly_stipple[r] = rnd();
        sc.draw(PipePrim::kTriangles, 15);
        if (k == 2)
            for (uint32_t r = 0; r < 32; ++r) sc.st.rs.poly_stipple[r] = 0x0f0f0f0fu << (r & 3);
        sc.draw(PipePrim::kTriangleStrip, 15, 15);
        char what[96];
        snprintf(what, sizeof(what), "polygon stipple%s", k == 1 ? ", rows from the bottom" : k == 2 ? ", two patterns" : "");
        compare(sc, what);
        if (k == 2) {
            sc.st.rs.poly_back = abi::PipePolyMode::kLine;
            P::Draw dr;
            dr.prim = PipePrim::kTriangles, dr.count = 3;
            P::State a, rb;
            sc.states(a, rb);
            check(!dev()->pipe_draw_supported(dev(), a, dr), "polygon stipple with line faces declined");
        }
    }
}

void case_line_stipple() {
    g_where += ", line stipple";
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 48; ++i) {
        float x, y;
        ndc(frand(2.0f, 62.0f), frand(2.0f, 46.0f), 64, 48, x, y);
        pos.insert(pos.end(), {x, y, frand(-0.5f, 0.5f), 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.st.rs.flags |= abi::kPipeRsLineStipple;
    for (uint32_t k = 0; k < 3; ++k) {
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.st.rs.line_pattern = static_cast<uint16_t>(rnd() | 1);
        sc.st.rs.line_factor = static_cast<uint16_t>(k == 2 ? 1 + rnd() % 256 : 1 + rnd() % 4);
        sc.st.rs.line_width = static_cast<float>(1 + (k == 1 ? 1 + rnd() % 2 : 0));
        sc.draw(PipePrim::kLines, 10, 0);
        sc.draw(PipePrim::kLineStrip, 8, 10);
        sc.draw(PipePrim::kLineLoop, 6, 18);
        sc.draw(PipePrim::kLinesAdj, 8, 24);
        sc.draw(PipePrim::kLineStripAdj, 8, 32);
        char what[96];
        snprintf(what, sizeof(what), "line stipple 0x%04x x%u, width %g", sc.st.rs.line_pattern, sc.st.rs.line_factor,
                 static_cast<double>(sc.st.rs.line_width));
        compare(sc, what);
    }
    // restarted strips and loops and instances begin primitives of their own (GL 4.6 sections 10.3.6, 10.5)
    Prog pi;
    if (!program(pi, "#version 140\nin vec4 pos; in vec4 col; in vec4 icol; out vec4 v;\n"
                     "void main() { v = col * icol; float i = float(gl_InstanceID);\n"
                     "  gl_Position = pos + vec4(0.031 * i, 0.043 * i, 0.0, 0.0); }\n",
                 kFsColor))
        return;
    std::vector<uint16_t> idx;
    for (uint32_t i = 0; i < 24; ++i) idx.push_back(i % 7 == 6 ? 0xffff : static_cast<uint16_t>(i + 20));
    std::vector<uint32_t> icol;
    for (uint32_t i = 0; i < 5; ++i) icol.push_back(rnd() | 0xff808080u);
    sc.prog = &pi;
    sc.vbuf(2, buf(icol), 4, 1);
    sc.attrib("icol", 2, PipeFmt::kR8G8B8A8Unorm);
    sc.st.ib.mem = buf(idx), sc.st.ib.index_bytes = 2, sc.st.ib.restart = true, sc.st.ib.restart_index = 0xffff;
    sc.st.rs.line_pattern = static_cast<uint16_t>(rnd() | 1), sc.st.rs.line_factor = static_cast<uint16_t>(1 + rnd() % 3);
    sc.st.rs.line_width = 1;
    for (uint32_t k = 0; k < 3; ++k) {
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        const PipePrim p = k == 1 ? PipePrim::kLineLoop : k == 2 ? PipePrim::kLineStripAdj : PipePrim::kLineStrip;
        sc.draw(p, 24, 0, 1, true);
        sc.draw(PipePrim::kLineStrip, 8, 10, 3, false, 0, 1);
        sc.draw(p, 12, 0, 2, true, 0, 2);
        char what[96];
        snprintf(what, sizeof(what), "line stipple 0x%04x x%u, restarts and instances of primitive %u", sc.st.rs.line_pattern,
                 sc.st.rs.line_factor, static_cast<uint32_t>(p));
        compare(sc, what);
    }
    // polygon edges in line mode, the counter restarting per polygon (GL 2.1 section 3.5.4), with edge flags; quads and
    // polygons only with every pattern bit set: the PA decomposes them, and whether its counter goes on across their
    // triangles is a hardware check (docs/R600.md)
    sc.prog = &pr;
    sc.st.ib = {};
    std::vector<uint8_t> flags(48);
    for (uint8_t& f : flags) f = rnd() % 4 ? 1 : 0;
    sc.st.edge.mem = buf(flags), sc.st.edge.stride = 1;
    sc.st.rs.poly_front = abi::PipePolyMode::kLine, sc.st.rs.poly_back = abi::PipePolyMode::kLine;
    for (uint32_t k = 0; k < 3; ++k) {
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.st.rs.line_pattern = static_cast<uint16_t>(rnd() | 1), sc.st.rs.line_factor = static_cast<uint16_t>(1 + rnd() % 4);
        sc.st.rs.line_width = static_cast<float>(1 + k % 2), sc.st.edge.on = k == 2;
        sc.draw(PipePrim::kTriangles, 15, 0);
        sc.st.rs.line_pattern = 0xffff;
        sc.draw(PipePrim::kQuads, 12, 16), sc.draw(PipePrim::kPolygon, 6, 30);
        char what[96];
        snprintf(what, sizeof(what), "line stipple x%u of polygon edges%s", sc.st.rs.line_factor, k == 2 ? ", edge flags" : "");
        compare(sc, what);
    }
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kFill, sc.st.edge.on = false;
    // geometry shader strips: the counter restarts with each strip and goes on across its segments
    Prog pg;
    if (!program(pg, "#version 150\nin vec4 pos; in vec4 col; out vec4 vc;\nvoid main() { vc = col; gl_Position = pos; }\n",
                 "#version 150\nin vec4 v; out vec4 c;\nvoid main() { c = v; }\n",
                 "#version 150\nlayout(lines) in; layout(line_strip, max_vertices = 6) out;\nin vec4 vc[]; out vec4 v;\n"
                 "void main() { for (int s = 0; s < 2; ++s) { for (int i = 0; i < 3; ++i) { int j = (s + i) % 2; v = vc[j];\n"
                 "  gl_Position = gl_in[j].gl_Position + vec4(0.03 * float(i) - 0.03, 0.04 * float(s) - 0.02 * float(i), 0.0, 0.0);\n"
                 "  EmitVertex(); }\n  EndPrimitive(); } }\n"))
        return;
    sc.prog = &pg;
    for (uint32_t k = 0; k < 3; ++k) {
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.st.rs.line_pattern = static_cast<uint16_t>(rnd() | 1);
        sc.st.rs.line_factor = static_cast<uint16_t>(k == 2 ? 1 + rnd() % 256 : 1 + rnd() % 4);
        sc.st.rs.line_width = static_cast<float>(1 + k % 2);
        sc.draw(PipePrim::kLines, 16, 0), sc.draw(PipePrim::kLineStrip, 8, 20);
        char what[96];
        snprintf(what, sizeof(what), "line stipple 0x%04x x%u of geometry shader strips", sc.st.rs.line_pattern, sc.st.rs.line_factor);
        compare(sc, what);
    }
}

// Per-instance attributes with divisors, gl_InstanceID, gl_VertexID, base instance
void case_instancing() {
    g_where += ", instancing";
    Prog pr;
    if (!program(pr, "#version 130\n#extension GL_ARB_draw_instanced : require\nin vec4 pos; in vec2 off; in vec4 col; out vec4 v;\n"
                     "void main() { v = col * vec4(float(gl_InstanceID % 3) * 0.3 + 0.4, float(gl_VertexID % 5) * 0.2, 1.0, 1.0);\n"
                     "  gl_Position = pos + vec4(off, 0.0, 0.0); }\n",
                 kFsColor))
        return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos = {-1, -1, 0, 1, -0.6f, -1, 0, 1, -1, -0.5f, 0, 1, -0.7f, -0.6f, 0, 1, -0.95f, -0.7f, 0, 1, -0.5f, -0.9f, 0, 1};
    std::vector<float> off;
    for (uint32_t i = 0; i < 16; ++i) off.insert(off.end(), {float(i % 4) * 0.45f, float(i / 4) * 0.45f});
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 16; ++i) col.push_back(rnd() | 0xff000000u);
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(off), 8, 1), sc.vbuf(2, buf(col), 4, 2);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("off", 1, PipeFmt::kR32G32Float);
    sc.attrib("col", 2, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
    sc.draw(PipePrim::kTriangles, 6, 0, 10, false, 0, 3);
    compare(sc, "instancing", 8);
}

// Matrices, arrays, integer uniforms and a uniform block in video memory
void case_uniforms() {
    g_where += ", uniforms";
    Prog pr;
    if (!program(pr, "#version 130\n#extension GL_ARB_uniform_buffer_object : require\n"
                     "in vec4 pos; in vec4 col; out vec4 v; uniform mat4 m; uniform vec4 k[3]; uniform int sel;\n"
                     "layout(std140) uniform B { vec4 tint; mat2 r; };\n"
                     "void main() { v = col * k[sel] + tint; vec4 p = m * pos; p.xy = r * p.xy; gl_Position = p; }\n",
                 "#version 130\nin vec4 v; out vec4 c; uniform vec4 bias; uniform ivec2 q;\n"
                 "void main() { c = v + bias * float(q.x - q.y); }\n"))
        return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kR16G16B16A16Float);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 8; ++i) {
        pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), frand(-0.5f, 0.5f), 1.0f});
        col.push_back(rnd());
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    set_f(pr, "m", {0.9f, 0.1f, 0, 0, -0.1f, 0.8f, 0, 0, 0, 0, 1, 0, 0.05f, -0.1f, 0, 1});
    set_f(pr, "k", {1, 0, 0, 1, 0.5f, 0.5f, 2, 1, 0.1f, 0.9f, 0.4f, 0.5f});
    set_i(pr, "sel", {1});
    set_f(pr, "bias", {0.125f, -0.25f, 0.5f, 0});
    set_i(pr, "q", {5, 3});
    const std::vector<float> block = {0.1f, 0.0f, -0.2f, 0.0f, 0.95f, 0.2f, 0, 0, -0.2f, 0.95f, 0, 0};
    sc.block("B", buf(block));
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
    sc.draw(PipePrim::kTriangles, 3 * 8);
    compare(sc, "uniforms", 6);
}

// A full-target quad of two triangles with texture coordinates from -0.6 to 1.6
void quad(Scene& sc, float lo = -0.6f, float hi = 1.6f) {
    const std::vector<float> v = {-1, -1, lo, lo, 1, -1, hi, lo, -1, 1, lo, hi, 1, -1, hi, lo, 1, 1, hi, hi, -1, 1, lo, hi};
    sc.vbuf(0, buf(v), 16);
    sc.attrib("pos", 0, PipeFmt::kR32G32Float, 0), sc.attrib("uv", 0, PipeFmt::kR32G32Float, 8);
}

void rgba8_texel(uint32_t l, uint32_t z, uint32_t x, uint32_t y, uint8_t* o) {
    o[0] = static_cast<uint8_t>(x * 37 + l * 80), o[1] = static_cast<uint8_t>(y * 23 + z * 50);
    o[2] = static_cast<uint8_t>((x ^ y) * 16), o[3] = static_cast<uint8_t>(255 - l * 40);
}

// 2D textures: mipmaps, filters, wrap modes, swizzles, float and integer formats; 3D, cube and array textures;
// vertex shader texture fetches
void case_textures() {
    const std::string base = g_where;
    const char* vs2 = "#version 130\nin vec2 pos; in vec2 uv; out vec2 t;\nvoid main() { t = uv; gl_Position = vec4(pos, 0.0, 1.0); }\n";
    struct W {
        abi::PipeWrap wrap;
        abi::PipeFilter filter;
        abi::PipeMipFilter mip;
        float bias;
    } const ws[] = {
        {abi::PipeWrap::kRepeat, abi::PipeFilter::kNearest, abi::PipeMipFilter::kNone, 0},
        {abi::PipeWrap::kRepeat, abi::PipeFilter::kLinear, abi::PipeMipFilter::kNone, 0},
        {abi::PipeWrap::kClampToEdge, abi::PipeFilter::kLinear, abi::PipeMipFilter::kNearest, 1.3f},
        {abi::PipeWrap::kMirroredRepeat, abi::PipeFilter::kLinear, abi::PipeMipFilter::kLinear, 0.6f},
        {abi::PipeWrap::kClampToBorder, abi::PipeFilter::kNearest, abi::PipeMipFilter::kNearest, 2.0f},
    };
    {
        Tex t2 = texture(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k2D, 32, 16, 1, 6, rgba8_texel);
        uint32_t i = 0;
        for (const W& w : ws) {
            g_where = base + ", 2D texture " + std::to_string(i++);
            Prog pr;
            if (!program(pr, vs2, "#version 130\nin vec2 t; out vec4 c; uniform sampler2D s; uniform float b;\n"
                                  "void main() { c = texture(s, t, b); }\n"))
                return;
            Scene sc;
            sc.prog = &pr;
            sc.color(0, PipeFmt::kB8G8R8A8Unorm);
            quad(sc);
            P::Sampler s;
            s.wrap[0] = s.wrap[1] = s.wrap[2] = w.wrap, s.min = s.mag = w.filter, s.mip = w.mip;
            s.border[0] = 0.25f, s.border[1] = 0.5f, s.border[2] = 0.75f, s.border[3] = 1.0f;
            const uint8_t swz[4] = {abi::kPipeSwzB, abi::kPipeSwzR, abi::kPipeSwzG, i == 3 ? abi::kPipeSwz1 : abi::kPipeSwzA};
            sc.sampler("s", t2, s, i >= 3 ? swz : nullptr);
            set_f(pr, "b", {w.bias});
            sc.clear(abi::kPipeClearColor);
            sc.draw(PipePrim::kTriangles, 6);
            compare(sc, "2D texture", 24);
        }
    }
    static const char* const kFsTex = "#version 130\nin vec2 t; out vec4 c; uniform sampler2D s;\nvoid main() { c = texture(s, t); }\n";
    struct Fmt {
        PipeFmt fmt;
        const char* fs;
        PipeFmt target;
    } const fmts[] = {
        {PipeFmt::kR32Float, "#version 130\nin vec2 t; out vec4 c; uniform sampler2D s;\nvoid main() { c = texture(s, t); }\n",
         PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kR16G16B16A16Float, "#version 130\nin vec2 t; out vec4 c; uniform sampler2D s;\nvoid main() { c = texture(s, t); }\n",
         PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kR16G16Snorm, "#version 130\nin vec2 t; out vec4 c; uniform sampler2D s;\nvoid main() { c = texture(s, t); }\n",
         PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kR8G8B8A8Uint,
         "#version 130\nin vec2 t; out vec4 c; uniform usampler2D s;\nvoid main() { c = vec4(texelFetch(s, ivec2(t * 8.0) & 7, 0)) / 255.0; }\n",
         PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kR16G16B16A16Sint,
         "#version 130\nin vec2 t; out vec4 c; uniform isampler2D s;\nvoid main() { c = vec4(texture(s, t)) * 0.001; }\n",
         PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kR11G11B10Float, kFsTex, PipeFmt::kR32G32B32A32Float}, {PipeFmt::kR9G9B9E5Float, kFsTex, PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kBc4Unorm, kFsTex, PipeFmt::kR32G32B32A32Float}, {PipeFmt::kBc4Snorm, kFsTex, PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kBc5Unorm, kFsTex, PipeFmt::kR32G32B32A32Float}, {PipeFmt::kBc5Snorm, kFsTex, PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kR8Snorm, kFsTex, PipeFmt::kR32G32B32A32Float}, {PipeFmt::kR16Unorm, kFsTex, PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kR10G10B10A2Unorm, kFsTex, PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kR8G8B8A8Srgb, kFsTex, PipeFmt::kR32G32B32A32Float}, {PipeFmt::kB8G8R8A8Srgb, kFsTex, PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kBc1Srgb, kFsTex, PipeFmt::kR32G32B32A32Float}, {PipeFmt::kBc3Srgb, kFsTex, PipeFmt::kR32G32B32A32Float},
        {PipeFmt::kR10G10B10A2Uint,
         "#version 130\nin vec2 t; out vec4 c; uniform usampler2D s;\nvoid main() { c = vec4(texelFetch(s, ivec2(t * 8.0) & 7, 0)) / 1023.0; }\n",
         PipeFmt::kR32G32B32A32Float},
    };
    for (const Fmt& f : fmts) {
        g_where = base + ", texture format " + std::to_string(static_cast<uint32_t>(f.fmt));
        const uint32_t bpe = P::fmt_info(f.fmt).bytes;
        Tex t = texture(f.fmt, abi::PipeTexTarget::k2D, 8, 8, 1, 1, [&](uint32_t, uint32_t, uint32_t x, uint32_t y, uint8_t* o) {
            for (uint32_t i = 0; i < bpe; ++i) o[i] = static_cast<uint8_t>((x * 131 + y * 71 + i * 29) & 0xff);
            if (f.fmt == PipeFmt::kR32Float) {
                const float v = float(x) * 0.7f - float(y) * 1.3f;
                memcpy(o, &v, 4);
            }
            if (f.fmt == PipeFmt::kR16G16B16A16Float)
                for (uint32_t i = 1; i < 8; i += 2) o[i] &= 0x3f;
            if (f.fmt == PipeFmt::kR11G11B10Float) o[1] &= 0xfb, o[2] &= 0xdf, o[3] &= 0x7f; // finite: no exponent of 31
        });
        Prog pr;
        if (!program(pr, vs2, f.fs)) return;
        Scene sc(32, 32);
        sc.prog = &pr;
        sc.color(0, f.target);
        quad(sc, 0.0f, 1.0f);
        P::Sampler s;
        s.min = s.mag = abi::PipeFilter::kNearest, s.mip = abi::PipeMipFilter::kNone;
        sc.sampler("s", t, s);
        sc.clear(abi::kPipeClearColor);
        sc.draw(PipePrim::kTriangles, 6);
        compare(sc, "texture format", 4);
    }
    // 3D, cube and 2D array textures
    {
        g_where = base + ", 3D texture";
        Tex t = texture(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k3D, 8, 8, 4, 1, rgba8_texel);
        Prog pr;
        if (!program(pr, vs2, "#version 130\nin vec2 t; out vec4 c; uniform sampler3D s;\n"
                              "void main() { c = texture(s, vec3(t, t.x * 0.7 + t.y * 0.2)); }\n"))
            return;
        Scene sc(32, 32);
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR8G8B8A8Unorm);
        quad(sc, 0.0f, 1.0f);
        P::Sampler s;
        s.min = s.mag = abi::PipeFilter::kLinear, s.mip = abi::PipeMipFilter::kNone;
        sc.sampler("s", t, s);
        sc.clear(abi::kPipeClearColor);
        sc.draw(PipePrim::kTriangles, 6);
        compare(sc, "3D texture", 16);
    }
    {
        g_where = base + ", cube texture";
        Tex t = texture(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::kCube, 8, 8, 6, 1, rgba8_texel);
        Prog pr;
        if (!program(pr, vs2, "#version 130\nin vec2 t; out vec4 c; uniform samplerCube s;\n"
                              "void main() { vec2 a = t * 6.2831853; c = texture(s, vec3(cos(a.x) * sin(a.y), sin(a.x) * sin(a.y), cos(a.y))); }\n"))
            return;
        Scene sc(32, 32);
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR8G8B8A8Unorm);
        quad(sc, 0.0f, 1.0f);
        P::Sampler s;
        s.min = s.mag = abi::PipeFilter::kNearest, s.mip = abi::PipeMipFilter::kNone;
        s.wrap[0] = s.wrap[1] = s.wrap[2] = abi::PipeWrap::kClampToEdge;
        sc.sampler("s", t, s);
        sc.clear(abi::kPipeClearColor);
        sc.draw(PipePrim::kTriangles, 6);
        compare(sc, "cube texture", 16);
    }
    {
        g_where = base + ", 2D array texture";
        Tex t = texture(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k2DArray, 8, 8, 5, 1, rgba8_texel);
        Prog pr;
        if (!program(pr, vs2, "#version 130\n#extension GL_EXT_texture_array : require\nin vec2 t; out vec4 c; uniform sampler2DArray s;\n"
                              "void main() { c = texture(s, vec3(t, floor(t.x * 5.0))); }\n"))
            return;
        Scene sc(32, 32);
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR8G8B8A8Unorm);
        quad(sc, 0.0f, 1.0f);
        P::Sampler s;
        s.min = s.mag = abi::PipeFilter::kNearest, s.mip = abi::PipeMipFilter::kNone;
        sc.sampler("s", t, s);
        sc.clear(abi::kPipeClearColor);
        sc.draw(PipePrim::kTriangles, 6);
        compare(sc, "2D array texture", 4);
    }
    {
        g_where = base + ", vertex texture";
        Tex t = texture(PipeFmt::kR32Float, abi::PipeTexTarget::k2D, 4, 4, 1, 1, [](uint32_t, uint32_t, uint32_t x, uint32_t y, uint8_t* o) {
            const float v = float(x + y * 4) * 0.05f - 0.4f;
            memcpy(o, &v, 4);
        });
        Prog pr;
        if (!program(pr, "#version 130\nin vec2 pos; in vec2 uv; out vec4 v; uniform sampler2D h;\n"
                         "void main() { float z = textureLod(h, uv, 0.0).x; v = vec4(z + 0.5, uv, 1.0); gl_Position = vec4(pos + z * 0.3, 0.0, 1.0); }\n",
                     kFsColor))
            return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        quad(sc, 0.1f, 0.9f);
        P::Sampler s;
        s.min = s.mag = abi::PipeFilter::kNearest, s.mip = abi::PipeMipFilter::kNone;
        sc.sampler("h", t, s);
        sc.clear(abi::kPipeClearColor);
        sc.draw(PipePrim::kTriangles, 6);
        compare(sc, "vertex texture", 8);
    }
    g_where = base;
}

// Buffer textures (GL 3.1): texelFetch and textureSize in both stages, the formats of the VTX fetch, view swizzles,
// unaligned views shorter than their buffer, and fetches past the end of four component views
void case_tex_buffers() {
    const std::string base = g_where;
    constexpr uint8_t R = abi::kPipeSwzR, G = abi::kPipeSwzG, B = abi::kPipeSwzB, A = abi::kPipeSwzA, O = abi::kPipeSwz0,
                      I = abi::kPipeSwz1;
    struct V {
        PipeFmt fmt;
        uint8_t swz[4];
    } const vs[] = {
        {PipeFmt::kR8Unorm, {R, G, B, A}}, {PipeFmt::kR16G16Float, {R, G, B, A}}, {PipeFmt::kR32G32B32Float, {R, G, B, A}},
        {PipeFmt::kR8G8B8A8Snorm, {R, G, B, A}}, {PipeFmt::kR16Sint, {R, G, B, A}}, {PipeFmt::kR32G32B32A32Uint, {R, G, B, A}},
        {PipeFmt::kR8G8B8A8Uint, {B, A, R, G}}, {PipeFmt::kR32Float, {R, R, R, I}}, {PipeFmt::kR16G16Unorm, {R, R, R, G}},
        {PipeFmt::kR32G32B32Sint, {O, O, O, R}}, {PipeFmt::kR16G16B16A16Unorm, {R, G, B, A}}, {PipeFmt::kR32G32Uint, {I, G, R, O}},
    };
    uint32_t v = 0;
    for (const V& f : vs) {
        g_where = base + ", buffer texture " + std::to_string(v);
        const P::FmtInfo& fi = P::fmt_info(f.fmt);
        const bool sint = fi.kind == P::kSint, uint = fi.kind == P::kUint;
        const uint32_t n = 300 + rnd() % 200, cs = fi.bytes / fi.comps, skip = 16 * (1 + rnd() % 4);
        std::vector<uint8_t> data(skip + size_t{n + 37} * fi.bytes);
        for (size_t at = 0; at + cs <= data.size(); at += cs) {
            uint32_t w = rnd();
            if (fi.kind == P::kFloat && cs == 4) {
                const float x = frand(-4.0f, 4.0f);
                memcpy(&w, &x, 4);
            } else if (fi.kind == P::kFloat) {
                w = (w & 0x83ff) | (1 + rnd() % 29) << 10; // finite normal halves
            } else if (cs == 4 && (sint || uint)) {
                w = sint ? static_cast<uint32_t>(static_cast<int32_t>(w % (1u << 24)) - (1 << 23)) : w % (1u << 24); // exact in floats
            }
            memcpy(&data[at], &w, cs);
        }
        const uint64_t at = buffer(data.data(), data.size());
        Tex t;
        t.card.fmt = f.fmt, t.card.target = abi::PipeTexTarget::kBuffer, t.card.width = n;
        t.card.height = t.card.depth = t.card.levels = t.card.layers = 1;
        t.card.mem = {at + skip, uint64_t{n} * fi.bytes}; // the view's range, as gpu-srv passes it
        t.ref = t.card;
        const bool four = fi.comps == 4;
        const uint32_t m = four ? n + 9 : n; // past the end: zeros of the whole texel (CLAMP_X 0; GL leaves it undefined)
        const char* type = sint ? "isamplerBuffer" : uint ? "usamplerBuffer" : "samplerBuffer";
        char fs[512], vsrc[512];
        const bool vtx = v % 3 == 2; // read in the vertex shader
        if (vtx) {
            snprintf(vsrc, sizeof vsrc,
                     "#version 140\nin vec2 pos; out vec4 w; uniform %s s;\n"
                     "void main() { w = vec4(texelFetch(s, gl_VertexID * 37 %% %u)) + (textureSize(s) == %u ? vec4(0.0) : vec4(1e6));\n"
                     "gl_Position = vec4(pos, 0.0, 1.0); }\n", type, m, n);
            snprintf(fs, sizeof fs, "#version 140\nin vec4 w; out vec4 c;\nvoid main() { c = w; }\n");
        } else {
            snprintf(vsrc, sizeof vsrc, "#version 140\nin vec2 pos;\nvoid main() { gl_Position = vec4(pos, 0.0, 1.0); }\n");
            snprintf(fs, sizeof fs,
                     "#version 140\nout vec4 c; uniform %s s;\n"
                     "void main() { int i = (int(gl_FragCoord.x) + 64 * int(gl_FragCoord.y)) %% %u;\n"
                     "c = vec4(texelFetch(s, i)) + (textureSize(s) == %u ? vec4(0.0) : vec4(1e6)); }\n", type, m, n);
        }
        ++v;
        Prog pr;
        if (!program(pr, vsrc, fs)) return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR32G32B32A32Float);
        if (vtx) { // points: one vertex a pixel
            std::vector<float> pos;
            for (uint32_t i = 0; i < 3 * 64; ++i)
                pos.insert(pos.end(), {(static_cast<float>(i % 64) + 0.5f) / 32.0f - 1.0f, (static_cast<float>(i / 64) + 0.5f) / 24.0f - 1.0f});
            sc.vbuf(0, buf(pos), 8);
            sc.attrib("pos", 0, PipeFmt::kR32G32Float);
        } else {
            sc.vbuf(0, buf(std::vector<float>{-1, -1, 1, -1, -1, 1, 1, -1, 1, 1, -1, 1}), 8);
            sc.attrib("pos", 0, PipeFmt::kR32G32Float);
        }
        P::Sampler s;
        s.min = s.mag = abi::PipeFilter::kNearest, s.mip = abi::PipeMipFilter::kNone;
        sc.sampler("s", t, s, f.swz);
        sc.clear(abi::kPipeClearColor);
        if (vtx) sc.draw(PipePrim::kPoints, 3 * 64);
        else sc.draw(PipePrim::kTriangles, 6);
        compare(sc, "buffer texture", 0);
    }
    g_where = base;
}

// Four targets of different formats with blending of their own, and one colour written to all of three targets
void case_mrt() {
    const std::string base = g_where;
    {
        g_where = base + ", MRT";
        Prog pr;
        if (!program(pr, kVsColor, "#version 130\nin vec4 v;\nvoid main() { gl_FragData[0] = v; gl_FragData[1] = v.yzxw * 2.0 - 0.5;\n"
                                   "  gl_FragData[2] = vec4(v.x * 100.0); gl_FragData[3] = v.wzyx; }\n"))
            return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm), sc.color(1, PipeFmt::kR16G16B16A16Float), sc.color(2, PipeFmt::kR32Float);
        sc.color(3, PipeFmt::kR16G16Unorm);
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t i = 0; i < 3 * 10; ++i) {
            pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), 0, 1});
            col.push_back(rnd());
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        P::Blend& b0 = sc.st.blend[0];
        b0.enable = true, b0.src_rgb = b0.src_a = abi::PipeBlendFactor::kSrcAlpha;
        b0.dst_rgb = b0.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
        P::Blend& b1 = sc.st.blend[1];
        b1.enable = true, b1.src_rgb = b1.dst_rgb = b1.src_a = b1.dst_a = abi::PipeBlendFactor::kOne;
        sc.st.blend[3].color_mask = 0x5;
        sc.clear(abi::kPipeClearColor, {0.2f, 0.4f, 0.6f, 0.8f});
        sc.draw(PipePrim::kTriangles, 3 * 10);
        compare(sc, "MRT", 8);
    }
    {
        g_where = base + ", colour to all targets";
        Prog pr;
        if (!program(pr, kVsColor, "#version 120\nvarying vec4 v;\nvoid main() { gl_FragColor = v * 0.5 + 0.25; }\n")) return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR8G8B8A8Unorm), sc.color(1, PipeFmt::kR16G16B16A16Float), sc.color(2, PipeFmt::kB8G8R8A8Unorm);
        std::vector<float> pos = {-1, -1, 0, 1, 1, -1, 0, 1, -1, 1, 0, 1, 0.5f, 0.9f, 0, 1, 0.9f, -0.8f, 0, 1, -0.2f, 0.1f, 0, 1};
        std::vector<uint32_t> col = {0xff0000ffu, 0xff00ff00u, 0xffff0000u, 0x80808080u, 0x40c0a020u, 0xffffffffu};
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 0});
        sc.draw(PipePrim::kTriangles, 6);
        compare(sc, "colour to all targets", 6);
    }
    g_where = base;
}

// Blend equations and factors, the constant colour, colour masks, logic operations
void case_blend() {
    const std::string base = g_where;
    using F = abi::PipeBlendFactor;
    using E = abi::PipeBlendEq;
    struct B {
        F src, dst;
        E eq;
        bool logic;
        abi::PipeLogicOp op;
    } const bs[] = {
        {F::kSrcAlpha, F::kOneMinusSrcAlpha, E::kAdd, false, {}}, {F::kOne, F::kOne, E::kSubtract, false, {}},
        {F::kDstColor, F::kSrcColor, E::kReverseSubtract, false, {}}, {F::kOne, F::kOne, E::kMin, false, {}},
        {F::kOne, F::kOne, E::kMax, false, {}}, {F::kConstColor, F::kOneMinusConstAlpha, E::kAdd, false, {}},
        {F::kSrcAlphaSaturate, F::kOneMinusDstAlpha, E::kAdd, false, {}}, {F::kOne, F::kZero, E::kAdd, true, abi::PipeLogicOp::kXor},
        {F::kOne, F::kZero, E::kAdd, true, abi::PipeLogicOp::kAndInverted},
    };
    uint32_t i = 0;
    for (const B& b : bs) {
        g_where = base + ", blend " + std::to_string(i++);
        Prog pr;
        if (!program(pr, kVsColor, kFsColor)) return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        std::vector<float> pos;
        std::vector<uint32_t> col;
        // logic operations on exact source bytes: one colour per triangle
        for (uint32_t k = 0; k < 3 * 8; ++k) {
            pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), 0, 1});
            col.push_back(b.logic && k % 3 ? col.back() : rnd());
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        P::Blend& bl = sc.st.blend[0];
        bl.enable = !b.logic, bl.src_rgb = b.src, bl.dst_rgb = b.dst, bl.eq_rgb = b.eq;
        bl.src_a = b.src == F::kSrcAlphaSaturate ? F::kOne : b.src, bl.dst_a = b.dst, bl.eq_a = b.eq;
        bl.logic = b.logic, bl.logic_op = b.op, bl.color_mask = i == 3 ? 0xb : 0xf;
        sc.st.blend_color[0] = 0.3f, sc.st.blend_color[1] = 0.6f, sc.st.blend_color[2] = 0.9f, sc.st.blend_color[3] = 0.4f;
        sc.clear(abi::kPipeClearColor, {0.3f, 0.5f, 0.7f, 0.5f});
        sc.draw(PipePrim::kTriangles, 3 * 8);
        compare(sc, "blend", 8);
    }
    g_where = base;
}

// Dual source blending: the second colour of index 1 in the factors of target 0, on 8-bit and half float targets
void case_dual_source() {
    const std::string base = g_where;
    using F = abi::PipeBlendFactor;
    using E = abi::PipeBlendEq;
    struct B {
        F src, dst, src_a, dst_a;
        E eq;
    } const bs[] = {
        {F::kSrc1Color, F::kOneMinusSrc1Color, F::kSrc1Alpha, F::kOneMinusSrc1Alpha, E::kAdd},
        {F::kOne, F::kSrc1Alpha, F::kOneMinusSrc1Alpha, F::kSrc1Color, E::kAdd},
        {F::kOneMinusSrc1Alpha, F::kSrc1Color, F::kOne, F::kOne, E::kReverseSubtract},
        {F::kSrcColor, F::kSrcAlphaSaturate, F::kSrc1Alpha, F::kZero, E::kAdd},
    };
    Prog pr;
    if (!program(pr, kVsColor,
                 "#version 150\n#extension GL_ARB_explicit_attrib_location : require\nin vec4 v;\n"
                 "layout(location = 0, index = 0) out vec4 c; layout(location = 0, index = 1) out vec4 b;\n"
                 "void main() { c = v; b = v.wzxy * 0.8 + 0.1; }\n", nullptr, 150))
        return;
    uint32_t i = 0;
    for (const PipeFmt fmt : {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kR16G16B16A16Float})
        for (const B& b : bs) {
            g_where = base + ", dual source blend " + std::to_string(i++);
            Scene sc;
            sc.prog = &pr;
            sc.color(0, fmt);
            std::vector<float> pos;
            std::vector<uint32_t> col;
            for (uint32_t k = 0; k < 3 * 8; ++k) {
                pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), 0, 1});
                col.push_back(rnd());
            }
            sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
            sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
            P::Blend& bl = sc.st.blend[0];
            bl.enable = true, bl.src_rgb = b.src, bl.dst_rgb = b.dst, bl.src_a = b.src_a, bl.dst_a = b.dst_a;
            bl.eq_rgb = bl.eq_a = b.eq, bl.color_mask = i == 3 ? 0xd : 0xf;
            sc.clear(abi::kPipeClearColor, {0.3f, 0.5f, 0.7f, 0.5f});
            sc.draw(PipePrim::kTriangles, 3 * 8);
            compare(sc, "dual source blend", 8);
        }
    g_where = base;
}

// Depth tests on each depth format, stencil writes then tests, polygon offset
void case_depth_stencil() {
    const std::string base = g_where;
    for (PipeFmt zf : {PipeFmt::kZ16Unorm, PipeFmt::kZ24UnormS8Uint, PipeFmt::kZ32Float, PipeFmt::kZ32FloatS8X24Uint}) {
        g_where = base + ", depth format " + std::to_string(static_cast<uint32_t>(zf));
        Prog pr;
        if (!program(pr, kVsColor, kFsColor)) return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        const Zs z = depth_target(zf, sc.w, sc.h);
        sc.zs = &z;
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t k = 0; k < 3 * 16; ++k) {
            pos.insert(pos.end(), {frand(-1.1f, 1.1f), frand(-1.1f, 1.1f), frand(-0.95f, 0.95f), 1});
            col.push_back(rnd() | 0xff000000u);
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil, {0, 0, 0, 1}, 0.9f, 0);
        sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
        const bool stencil = P::fmt_has_stencil(zf);
        if (stencil) {
            sc.st.ds.stencil = true;
            sc.st.ds.front.func = abi::PipeCompare::kAlways, sc.st.ds.front.zpass = abi::PipeStencilOp::kIncrSat;
            sc.st.ds.front.zfail = abi::PipeStencilOp::kInvert, sc.st.ds.front.ref = 3;
            sc.st.ds.back = sc.st.ds.front, sc.st.ds.back.zpass = abi::PipeStencilOp::kReplace;
        }
        sc.draw(PipePrim::kTriangles, 3 * 12);
        if (stencil) { // the last triangles only where the stencil is 1
            sc.st.ds.front.func = sc.st.ds.back.func = abi::PipeCompare::kEqual;
            sc.st.ds.front.ref = sc.st.ds.back.ref = 1;
            sc.st.ds.front.zpass = sc.st.ds.back.zpass = abi::PipeStencilOp::kKeep;
            sc.st.ds.depth_func = abi::PipeCompare::kAlways;
        } else { // offset towards the viewer: equal depths pass
            sc.st.ds.depth_func = abi::PipeCompare::kLessEqual;
            sc.st.rs.flags |= abi::kPipeRsOffsetFill, sc.st.rs.offset_units = -4, sc.st.rs.offset_factor = -1;
        }
        sc.draw(PipePrim::kTriangles, 3 * 4, 3 * 12);
        compare(sc, "depth and stencil", 12);
        if (zf == PipeFmt::kZ16Unorm || zf == PipeFmt::kZ24UnormS8Uint) { // the words of the depth buffer as the pipe defines them (Z24S8: Z in bits 23:0)
            finish();
            P::Texture zt;
            fb::r600::zs_texture(z.card, zt);
            const uint32_t bpe = zf == PipeFmt::kZ16Unorm ? 2 : 4, zmax = bpe == 2 ? 0xffffu : 0xffffffu;
            std::vector<uint8_t> rows(size_t{sc.w} * sc.h * bpe);
            check(dev()->pipe_tex_read(dev(), zt, 0, 0, 0, 0, sc.w, sc.h, rows.data()), "depth readback");
            uint32_t bad = 0;
            for (uint32_t i = 0; i < sc.w * sc.h; ++i) {
                uint32_t c = 0, r = 0;
                memcpy(&c, &rows[size_t{i} * bpe], bpe), memcpy(&r, &g_ref[z.ref.mem.vram + uint64_t{i} * bpe], bpe);
                const int64_t dz = int64_t(c & zmax) - int64_t(r & zmax);
                if ((c >> 24) != (r >> 24) || dz > int64_t(zmax >> 12) || dz < -int64_t(zmax >> 12)) ++bad;
            }
            check(bad <= 12, "depth words: %u differ", bad);
        }
    }
    // Depth from the shader, with and without a conservative depth layout: an early Z test of the interpolated depth
    // gives other pixels (GL_ARB_conservative_depth lets the driver ignore the layout)
    const char* const fsz[] = {
        "#version 130\nin vec4 v;\nvoid main() { gl_FragColor = v; gl_FragDepth = 1.0 - gl_FragCoord.z * 0.8; }\n",
        "#version 130\n#extension GL_ARB_conservative_depth : require\nlayout(depth_greater) out float gl_FragDepth;\nin vec4 v;\n"
        "void main() { gl_FragColor = v; gl_FragDepth = min(gl_FragCoord.z + 0.3 * v.x, 1.0); if (v.y > 0.8) discard; }\n",
    };
    for (uint32_t k = 0; k < 2; ++k) {
        g_where = base + ", shader depth " + std::to_string(k);
        Prog pz, pr;
        if (!program(pz, kVsColor, fsz[k]) || !program(pr, kVsColor, kFsColor)) return;
        Scene sc;
        sc.prog = &pz;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        const Zs z = depth_target(PipeFmt::kZ24UnormS8Uint, sc.w, sc.h);
        sc.zs = &z;
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t t = 0; t < 3 * 16; ++t) {
            pos.insert(pos.end(), {frand(-1.1f, 1.1f), frand(-1.1f, 1.1f), frand(-0.95f, 0.95f), 1});
            col.push_back(rnd() | 0xff000000u);
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth, {0, 0, 0, 1}, 0.95f, 0);
        sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
        sc.draw(PipePrim::kTriangles, 3 * 12);
        sc.prog = &pr; // interpolated depth against the shader's
        sc.draw(PipePrim::kTriangles, 3 * 4, 3 * 12);
        compare(sc, "shader depth", 12);
    }
    g_where = base;
}

// Depth textures the DB wrote, read plain and through shadow samplers: Z16 and Z32F in the DB's tiles, Z24S8 and
// Z32F_S8X24 from the driver's colour copy (and in place with zs_direct); depth drawn again must reach the next read
void case_shadow() {
    const std::string base = g_where;
    const char* kFsShadow = "#version 130\nuniform sampler2D d; uniform sampler2DShadow s; in vec4 v; out vec4 c;\n"
                            "void main() { c = vec4(texture(d, v.xy).r, texture(s, v.xyz), 0.0, 1.0); }\n";
    struct Run {
        PipeFmt fmt;
        bool direct;
    };
    const Run runs[] = {{PipeFmt::kZ16Unorm, false},          {PipeFmt::kZ24UnormS8Uint, false}, {PipeFmt::kZ32Float, false},
                        {PipeFmt::kZ32FloatS8X24Uint, false}, {PipeFmt::kZ24UnormS8Uint, true},  {PipeFmt::kZ32FloatS8X24Uint, true}};
    for (const Run& r : runs) {
        g_where = base + ", shadow format " + std::to_string(static_cast<uint32_t>(r.fmt)) + (r.direct ? " in place" : "");
        fb::g_r600.zs_direct = r.direct;
        const uint32_t w = 64, h = 48, bpe = P::fmt_info(r.fmt).bytes;
        Tex t;
        t.card.fmt = r.fmt, t.card.target = abi::PipeTexTarget::k2D, t.card.width = w, t.card.height = h;
        t.card.driver_layout = true;
        const uint64_t bytes = dev()->pipe_tex_size(dev(), t.card);
        if (!check(bytes != 0, "depth texture size")) continue;
        t.card.mem = {alloc(bytes, dev()->pipe_tex_align(dev(), t.card)), bytes};
        t.ref = t.card, t.ref.driver_layout = false, t.ref.mem = {alloc(uint64_t{w} * h * bpe), uint64_t{w} * h * bpe};
        Zs z;
        z.card.fmt = z.ref.fmt = r.fmt, z.card.width = z.ref.width = w, z.card.height = z.ref.height = h;
        z.card.mem = t.card.mem, z.card.tex_width = w, z.card.tex_height = h;
        z.ref.mem = t.ref.mem, z.ref.pitch = w * bpe;
        Prog pd, ps;
        if (!program(pd, kVsColor, kFsColor) || !program(ps, kVsColor, kFsShadow)) return;
        // Depth of random triangles over a cleared texture
        Scene sz(w, h);
        sz.prog = &pd;
        sz.color(0, PipeFmt::kB8G8R8A8Unorm);
        sz.zs = &z;
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t k = 0; k < 3 * 24; ++k) {
            pos.insert(pos.end(), {frand(-1.1f, 1.1f), frand(-1.1f, 1.1f), frand(-0.9f, 0.9f), 1});
            col.push_back(rnd() | 0xff000000u);
        }
        sz.vbuf(0, buf(pos), 16), sz.vbuf(1, buf(col), 4);
        sz.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sz.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sz.clear(abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil, {0, 0, 0, 1}, 0.8f, 0x5a);
        sz.st.ds.depth_test = sz.st.ds.depth_write = true, sz.st.ds.depth_func = abi::PipeCompare::kLess;
        sz.draw(PipePrim::kTriangles, 3 * 12);
        // A quad over the texture: the depth, and the shadow test of a reference across it
        std::vector<float> quad, uvr;
        const float corner[6][2] = {{-1, -1}, {1, -1}, {-1, 1}, {1, -1}, {1, 1}, {-1, 1}};
        for (const auto& k : corner) {
            const float u = (k[0] + 1) / 2, v = (k[1] + 1) / 2;
            quad.insert(quad.end(), {k[0], k[1], 0, 1}), uvr.insert(uvr.end(), {u, v, 0.1f + 0.4f * u + 0.4f * v, 1});
        }
        const P::Mem qm = buf(quad), um = buf(uvr);
        P::Sampler near;
        near.min = near.mag = abi::PipeFilter::kNearest, near.mip = abi::PipeMipFilter::kNone;
        near.wrap[0] = near.wrap[1] = near.wrap[2] = abi::PipeWrap::kClampToEdge;
        P::Sampler cmp = near;
        cmp.compare = static_cast<uint32_t>(abi::PipeCompare::kLessEqual);
        auto read = [&](const char* what) {
            Scene sr(w, h);
            sr.prog = &ps;
            sr.color(0, PipeFmt::kR32G32B32A32Float);
            sr.vbuf(0, qm, 16), sr.vbuf(1, um, 16);
            sr.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sr.attrib("col", 1, PipeFmt::kR32G32B32A32Float);
            sr.sampler("d", t, near), sr.sampler("s", t, cmp);
            sr.clear(abi::kPipeClearColor, {0, 0, 0, 0});
            sr.draw(PipePrim::kTriangles, 6);
            compare(sr, what, 8, r.fmt == PipeFmt::kZ16Unorm ? 3.0 : 1.0); // depth within 4 steps of Z16
        };
        read("shadow read");
        // More depth after the read: the next read sees it
        sz.st.ds.depth_func = abi::PipeCompare::kAlways;
        sz.draw(PipePrim::kTriangles, 3 * 6, 3 * 12);
        read("shadow read after depth writes");
        if (P::fmt_has_stencil(r.fmt)) {
            const bool held = !fb::g_r600.zs_copies.empty();
            check(held != r.direct, "a colour copy %s", r.direct ? "in place" : "missing");
            finish();
            dev()->hw_vram_free(dev(), t.card.mem.vram, t.card.mem.size);
            check(fb::g_r600.zs_copies.empty(), "the copy outlives its texture");
        }
    }
    fb::g_r600.zs_direct = false;
    g_where = base;
}

// Clip distances, primitives crossing every plane of the view volume, the D3D depth range; depth clamp (no near and
// far clipping, depths clamped to the depth range)
void case_clipping() {
    const std::string base = g_where;
    for (uint32_t mode = 0; mode < 3; ++mode) {
        const bool half_z = mode == 1, clamp = mode == 2;
        g_where = base + (clamp ? ", depth clamp" : half_z ? ", clipping with half z" : ", clipping");
        Prog pr;
        if (!program(pr, "#version 130\nin vec4 pos; in vec4 col; out vec4 v; uniform vec4 plane[2];\n"
                         "void main() { v = col; gl_Position = pos; gl_ClipDistance[0] = dot(pos, plane[0]);\n"
                         "  gl_ClipDistance[1] = dot(pos, plane[1]); }\n",
                     kFsColor))
            return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        const PipeFmt zf = clamp ? PipeFmt::kZ32Float : PipeFmt::kZ24UnormS8Uint;
        const Zs z = depth_target(zf, sc.w, sc.h);
        sc.zs = &z;
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t k = 0; k < 3 * 20; ++k) {
            const float w = frand(-0.3f, 2.0f);
            pos.insert(pos.end(), {frand(-2, 2), frand(-2, 2), frand(-2.5f, 2.5f), w});
            col.push_back(rnd() | 0xff000000u);
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        set_f(pr, "plane", {0.6f, 0.3f, 0, 0.5f, -0.2f, 0.7f, 0.1f, 0.6f});
        sc.st.rs.clip_mask = half_z ? 1u : 3u;
        if (half_z) sc.st.rs.flags |= abi::kPipeRsClipHalfZ;
        if (clamp) sc.st.rs.flags |= abi::kPipeRsDepthClamp;
        sc.st.vp.znear = 0.2f, sc.st.vp.zfar = 0.8f;
        sc.st.ds.depth_test = sc.st.ds.depth_write = true;
        sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth, {0, 0, 0, 1}, 1.0f);
        sc.draw(PipePrim::kTriangles, 3 * 20);
        compare(sc, "clipping", 16);
        if (clamp) { // the depths written: within the depth range, beyond it where clipping would have cut
            finish();
            P::Texture zt;
            fb::r600::zs_texture(z.card, zt);
            std::vector<float> d(size_t{sc.w} * sc.h);
            check(dev()->pipe_tex_read(dev(), zt, 0, 0, 0, 0, sc.w, sc.h, d.data()), "depth readback");
            uint32_t bad = 0, at_limit = 0;
            for (uint32_t i = 0; i < sc.w * sc.h; ++i) {
                float r;
                memcpy(&r, &g_ref[z.ref.mem.vram + uint64_t{i} * 4], 4);
                bad += !(std::fabs(d[i] - r) <= 1.0f / 4096); // the depth words' rule of case_depth_stencil
                at_limit += r == 0.2f || r == 0.8f;
            }
            check(bad <= 16, "clamped depths: %u differ", bad);
            check(at_limit > 0, "clamped depths: none at the depth range");
        }
    }
    g_where = base;
}

// Stream output of a draw into two buffers, one not 256-byte aligned, components moved down in the second,
// appended over two draws until the buffers are full; primitives generated and written as queries. Variant 1
// discards the primitives in the rasterizer, variant 2 has an empty scissor, variant 3 draws smooth lines (line_draw after
// a pass for the stream output)
void stream_out_scene(Prog& pr, const S::Module& last, PipePrim prim, uint32_t variant, const std::vector<float>& pos,
                      const std::vector<float>& col) {
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kR8G8B8A8Unorm);
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 16);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR32G32B32A32Float);
    uint8_t gen = 0;
    for (const S::Io& io : last.outputs)
        if (io.sem == S::Sem::kGeneric) gen = io.index;
    const P::StreamDecl decl[] = {{S::Sem::kPosition, 0, 0, 4, 0, 0, 0}, {S::Sem::kGeneric, gen, 1, 2, 0, 16, 0},
                                  {S::Sem::kGeneric, gen, 2, 2, 1, 0, 0}, {S::Sem::kGeneric, gen, 0, 1, 1, 8, 0}};
    // room for 40 and 31 vertices: the second buffer ends the capture
    const std::vector<uint8_t> fill0(24 * 40 + 64, 0xcd), fill1(12 * 31 + 84, 0xcd);
    const P::Mem m0 = buf(fill0), m1 = buf(fill1);
    sc.st.so.buf[0] = {{m0.vram, 24 * 40}, 24, 0};
    sc.st.so.buf[1] = {{m1.vram + 20, 12 * 31}, 12, 0};
    sc.st.so.nbuf = 2, sc.st.so.ndecl = 4, sc.st.so.decl = decl;
    if (variant == 1) sc.st.rs.flags |= abi::kPipeRsFlatFirst | abi::kPipeRsDiscard;
    if (variant == 2) sc.st.scissor_en = true, sc.st.scissor = {3, 3, 0, 0};
    if (variant == 3) sc.st.rs.flags |= abi::kPipeRsLineSmooth, sc.st.rs.line_width = 2.5f;
    P::Query* q[2] = {dev()->pipe_query_create(dev(), abi::PipeQueryType::kPrimsGenerated, 0),
                      dev()->pipe_query_create(dev(), abi::PipeQueryType::kPrimsWritten, 0)};
    if (!check(q[0] && q[1], "primitive queries declined")) return;
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
    for (P::Query* x : q) check(dev()->pipe_query_begin(dev(), x), "query begin");
    sc.st.count_prims = true;
    P::PrimCount sum;
    for (uint32_t k = 0; k < 2; ++k) {
        P::PrimCount pc;
        sc.st.so.append = k > 0, sc.st.so.vertices[0] = k ? sum.stream[0].vertices : 0;
        sc.draw(prim, k ? 34 : 17, k ? 21 : 2, 1, false, 0, 0, &pc);
        sum.stream[0].generated += pc.stream[0].generated, sum.stream[0].written += pc.stream[0].written;
        sum.stream[0].vertices += pc.stream[0].vertices;
    }
    for (P::Query* x : q) check(dev()->pipe_query_end(dev(), x), "query end");
    uint64_t got[2] = {~0ull, ~0ull};
    for (uint32_t i = 0; i < 2; ++i)
        check(dev()->pipe_query_result(dev(), q[i], true, got[i]) == fb::QueryState::kReady, "query result");
    check(got[0] == sum.stream[0].generated && got[1] == sum.stream[0].written,
          "primitives generated %lu, written %lu; software %lu, %lu", static_cast<unsigned long>(got[0]),
          static_cast<unsigned long>(got[1]), static_cast<unsigned long>(sum.stream[0].generated),
          static_cast<unsigned long>(sum.stream[0].written));
    check(sum.stream[0].written < sum.stream[0].generated, "the buffers did not fill");
    for (P::Query* x : q) dev()->pipe_query_destroy(dev(), x);
    fb::r600::wait_idle(dev());
    std::string why;
    const bool clean = g_emu.clean(&why);
    check(clean, "%s", why.c_str());
    for (const P::Mem& m : {m0, m1})
        for (uint64_t i = 0; i < m.size; ++i)
            if (g_emu.vram[m.vram + i] != g_ref[m.vram + i]) {
                check(false, "stream buffer at %#lx byte %lu: card %02x, software %02x", static_cast<unsigned long>(m.vram),
                      static_cast<unsigned long>(i), g_emu.vram[m.vram + i], g_ref[m.vram + i]);
                break;
            }
    compare(sc, "stream out", 10, 1.0, variant == 0);
}

std::vector<float> so_positions() {
    std::vector<float> pos;
    for (uint32_t k = 0; k < 64; ++k) pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), frand(-0.9f, 0.9f), 1.0f});
    return pos;
}
std::vector<float> so_colours() { // float colours: the captured words are the fetched ones
    std::vector<float> col;
    for (uint32_t k = 0; k < 64; ++k) col.insert(col.end(), {frand(0, 1), frand(0, 1), frand(0, 1), 1.0f});
    return col;
}

// Stream output of every GL primitive type
void case_stream_out() {
    const std::string base = g_where;
    const std::vector<float> pos = so_positions(), col = so_colours();
    const PipePrim prims[] = {PipePrim::kPoints, PipePrim::kLines, PipePrim::kLineStrip, PipePrim::kLineLoop,
                              PipePrim::kTriangles, PipePrim::kTriangleStrip, PipePrim::kTriangleFan};
    for (PipePrim prim : prims)
        for (uint32_t variant = 0; variant < (prim == PipePrim::kLines || prim == PipePrim::kLineStrip ? 4u : 3u); ++variant) {
            char name[80];
            snprintf(name, sizeof(name), ", stream out of primitive %u variant %u", static_cast<uint32_t>(prim), variant);
            g_where = base + name;
            Prog pr;
            if (!program(pr, kVsColor, kFsColor)) return;
            stream_out_scene(pr, pr.p.vs, prim, variant, pos, col);
        }
    g_where = base;
}

// Samples passed of draws behind an occluder: depth and stencil failures, scissored and discarded fragments, a
// colour mask writing nothing; draws outside the query do not count
void case_occlusion() {
    const std::string base = g_where;
    for (uint32_t variant = 0; variant < 4; ++variant) {
        char name[64];
        snprintf(name, sizeof(name), ", occlusion variant %u", variant);
        g_where = base + name;
        Prog pr;
        if (!program(pr, kVsColor, "#version 130\nin vec4 v; out vec4 c;\nvoid main() { if (v.g > 0.8) discard; c = v; }\n")) return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR8G8B8A8Unorm);
        const Zs z = depth_target(PipeFmt::kZ24UnormS8Uint, sc.w, sc.h);
        sc.zs = &z;
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t k = 0; k < 3 * 24; ++k) {
            pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), frand(-0.9f, 0.9f), 1.0f});
            col.push_back(rnd() | 0xff000000u);
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
        sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil, {0, 0, 0, 1}, 1.0f, 0);
        if (variant == 1) { // stencil: the first draw marks, the counted ones pass only where it is unmarked
            sc.st.ds.stencil = true;
            sc.st.ds.front = sc.st.ds.back = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep,
                                              abi::PipeStencilOp::kReplace, 1, 0xff, 0xff};
        }
        if (variant == 2) sc.st.scissor_en = true, sc.st.scissor = {5, 7, 37, 29};
        sc.draw(PipePrim::kTriangles, 3 * 8); // not counted
        if (variant == 1)
            sc.st.ds.front = sc.st.ds.back = {abi::PipeCompare::kNotEqual, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep,
                                              abi::PipeStencilOp::kKeep, 1, 0xff, 0};
        if (variant == 3) sc.st.blend[0].color_mask = 0, sc.st.ds.depth_write = false;
        P::Query* q = dev()->pipe_query_create(dev(), abi::PipeQueryType::kSamplesPassed, 0);
        if (!check(q, "occlusion query declined")) return;
        check(dev()->pipe_query_begin(dev(), q), "query begin");
        sc.st.count_samples = true;
        uint64_t want = 0;
        sc.draw(PipePrim::kTriangles, 3 * 8, 3 * 8, 1, false, 0, 0, nullptr, &want);
        sc.draw(PipePrim::kTriangleStrip, 3 * 8, 3 * 16, 1, false, 0, 0, nullptr, &want);
        sc.st.count_samples = false;
        check(dev()->pipe_query_end(dev(), q), "query end");
        sc.draw(PipePrim::kTriangles, 3 * 4, 3 * 20); // not counted
        uint64_t got = ~0ull;
        check(dev()->pipe_query_result(dev(), q, true, got) == fb::QueryState::kReady, "query result");
        check(got == want && want > 0, "samples passed %lu, software %lu", static_cast<unsigned long>(got), static_cast<unsigned long>(want));
        dev()->pipe_query_destroy(dev(), q);
        compare(sc, "occlusion", 8);
    }
    g_where = base;
}

// Loops, conditions and discard of the fragment shader with uniform bounds
void case_flow() {
    g_where += ", flow control";
    Prog pr;
    if (!program(pr, kVsColor,
                 "#version 130\nin vec4 v; out vec4 c; uniform int n;\n"
                 "void main() { vec4 s = vec4(0.0); for (int i = 0; i < n; ++i) { if (i == 2) continue; s += v * float(i);\n"
                 "    if (s.x > 3.0) break; }\n"
                 "  if (fract(gl_FragCoord.x * 0.25) < 0.3 && v.y > 0.5) discard;\n"
                 "  c = s.x > 1.5 ? s * 0.1 : vec4(v.zyx, 1.0); }\n"))
        return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kR8G8B8A8Unorm);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t k = 0; k < 3 * 10; ++k) {
        pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), 0, 1});
        col.push_back(rnd());
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    set_i(pr, "n", {7});
    sc.clear(abi::kPipeClearColor, {0.5f, 0.5f, 0.5f, 1});
    sc.draw(PipePrim::kTriangles, 3 * 10);
    compare(sc, "flow control", 8);
}

// Programs of more GPRs than gpu_init gives their stage: indexed temporary arrays (GPR arrays) in both stages
void case_registers() {
    g_where += ", registers";
    Prog pr;
    if (!program(pr,
                 "#version 130\nin vec4 pos; in vec4 col; out vec4 v; uniform int k;\n"
                 "void main() { vec4 t[48]; for (int i = 0; i < 48; ++i) t[i] = col * float(i + 1) + pos.xxyy;\n"
                 "  v = t[k] * 0.02 + t[47 - k] * 0.003; gl_Position = pos; }\n",
                 "#version 130\nin vec4 v; out vec4 c; uniform int k;\n"
                 "void main() { vec4 t[52]; for (int i = 0; i < 52; ++i) t[i] = v * float(52 - i);\n"
                 "  c = t[k] * 0.02 + t[51 - k] * 0.001; }\n"))
        return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kR32G32B32A32Float);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 8; ++i) {
        pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), 0, 1});
        col.push_back(rnd());
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    set_i(pr, "k", {static_cast<int32_t>(rnd() % 48)});
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
    sc.draw(PipePrim::kTriangles, 3 * 8);
    compare(sc, "registers", 8);
    sc.draw(PipePrim::kTriangles, 3 * 4); // the engine's clear and copies between, then the split as before
    sc.clear(abi::kPipeClearColor, {0.25f, 0, 0, 1});
    sc.draw(PipePrim::kTriangles, 3 * 8);
    compare(sc, "registers after clear", 8);
}

// Geometry shaders: points to quads, triangles with a second strip and the primitive id from lists, strips, fans and
// restarts, lines to line strips by relative vertices, texels, the vertex limit and invocations
const char* kVsGs = "#version 150\nin vec4 pos; in vec4 col; out vec4 vc;\nvoid main() { vc = col; gl_Position = pos; }\n";
const char* kFsGs = "#version 150\nin vec4 v; out vec4 c;\nvoid main() { c = v; }\n";

void case_geometry() {
    const std::string base = g_where;
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 40; ++i) {
        pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), frand(-0.9f, 0.9f), 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    auto scene = [&](Scene& sc, Prog& pr) {
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR8G8B8A8Unorm);
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
    };
    {
        g_where = base + ", points to quads";
        Prog pr;
        if (!program(pr, kVsGs, kFsGs,
                     "#version 150\nlayout(points) in; layout(triangle_strip, max_vertices = 4) out;\n"
                     "in vec4 vc[]; out vec4 v; uniform float sz;\n"
                     "void main() { for (int i = 0; i < 4; ++i) { v = vc[0] * float(i + 1) * 0.25;\n"
                     "  gl_Position = gl_in[0].gl_Position + vec4(float(i & 1) * sz, float(i >> 1) * sz, 0.0, 0.0); EmitVertex(); }\n"
                     "  EndPrimitive(); }\n"))
            return;
        Scene sc;
        scene(sc, pr);
        set_f(pr, "sz", {0.15f});
        sc.draw(PipePrim::kPoints, 40);
        compare(sc, "points to quads", 12);
        // triangles stay within the viewport's pixels, unlike points
        sc.st.vp = {8, 6, 40, 30, 0, 1};
        set_f(pr, "sz", {0.4f});
        sc.draw(PipePrim::kPoints, 40);
        compare(sc, "points to quads in a viewport", 12);
    }
    {
        Prog pr;
        if (!program(pr, kVsGs, kFsGs,
                     "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 6) out;\n"
                     "in vec4 vc[]; out vec4 v; uniform float k;\n"
                     "void main() { vec4 c = vec4(float(gl_PrimitiveIDIn % 7) / 7.0, 0.0, 0.0, 1.0);\n"
                     "  for (int i = 0; i < 3; ++i) { v = vc[i]; gl_Position = gl_in[i].gl_Position; EmitVertex(); }\n"
                     "  EndPrimitive();\n"
                     "  vec4 m = (gl_in[0].gl_Position + gl_in[1].gl_Position + gl_in[2].gl_Position) / 3.0;\n"
                     "  for (int i = 0; i < 3; ++i) { v = c + (vc[i] + vc[0]) * k; gl_Position = mix(m, gl_in[i].gl_Position, 0.5); EmitVertex(); } }\n"))
            return;
        // strips and fans with the first vertex provoking reach the GS as lists in GL's order
        const struct {
            PipePrim prim;
            const char* name;
            uint32_t index_bytes, count;
            bool first;
        } kDraws[] = {{PipePrim::kTriangles, ", triangle list", 0, 30, false}, {PipePrim::kTriangleStrip, ", triangle strip", 0, 12, false},
                      {PipePrim::kTriangleFan, ", triangle fan", 0, 12, false}, {PipePrim::kTriangleStrip, ", strips with restart", 2, 30, false},
                      {PipePrim::kTriangleStrip, ", strip, first vertex", 0, 12, true}, {PipePrim::kTriangleFan, ", fan, first vertex", 0, 12, true},
                      {PipePrim::kTriangleStrip, ", strips with restart, first vertex", 1, 30, true},
                      {PipePrim::kTriangleFan, ", fans with restart, first vertex", 4, 30, true},
                      {PipePrim::kTriangleStrip, ", long strip, first vertex", 4, 24000, true}};
        for (const auto& dr : kDraws) {
            g_where = base + dr.name;
            Scene sc;
            scene(sc, pr);
            set_f(pr, "k", {0.3f});
            if (dr.first) sc.st.rs.flags |= abi::kPipeRsFlatFirst;
            if (dr.index_bytes) {
                // a long strip of degenerate triangles but for its last ones, which show the primitive ids
                const uint32_t cut = dr.index_bytes == 1 ? 0xff : dr.index_bytes == 2 ? 0xffff : 0xffffffffu;
                std::vector<uint32_t> idx;
                for (uint32_t i = 0; i < dr.count; ++i)
                    idx.push_back(dr.count > 30 && i + 12 < dr.count ? 0u : i % 8 == 7 ? cut : rnd() % 40);
                std::vector<uint8_t> bytes;
                for (uint32_t v : idx)
                    for (uint32_t b = 0; b < dr.index_bytes; ++b) bytes.push_back(static_cast<uint8_t>(v >> 8 * b));
                const HeapBuf ib(bytes);
                sc.st.ib.mem = ib.mem, sc.st.ib.index_bytes = static_cast<uint8_t>(dr.index_bytes);
                sc.st.ib.restart = true, sc.st.ib.restart_index = cut;
                sc.draw(dr.prim, dr.count, 0, 1, true);
                compare(sc, "triangles", 12);
            } else {
                sc.draw(dr.prim, dr.count, 3, 2);
                compare(sc, "triangles", 12);
            }
        }
    }
    {
        g_where = base + ", lines to line strips";
        Prog pr;
        if (!program(pr, kVsGs, kFsGs,
                     "#version 150\nlayout(lines) in; layout(line_strip, max_vertices = 3) out;\n"
                     "in vec4 vc[]; out vec4 v; uniform int first;\n"
                     "void main() { for (int i = 0; i < 3; ++i) { int j = (first + i) % 2; v = vc[j];\n"
                     "  gl_Position = gl_in[j].gl_Position + vec4(0.0, float(i) * 0.05, 0.0, 0.0); EmitVertex(); } }\n"))
            return;
        Scene sc;
        scene(sc, pr);
        set_i(pr, "first", {1});
        sc.draw(PipePrim::kLines, 20);
        sc.draw(PipePrim::kLineStrip, 10, 20);
        compare(sc, "lines to line strips", 12);
        // line loops as lists with the closing line, also across restarts
        g_where = base + ", line loops";
        Scene lp;
        scene(lp, pr);
        set_i(pr, "first", {0});
        lp.draw(PipePrim::kLineLoop, 7, 30, 2);
        const std::vector<uint16_t> idx = {3, 9, 14, 0xffff, 20, 25, 2, 33, 0xffff, 5, 0xffff, 7, 8};
        lp.st.ib.mem = buf(idx), lp.st.ib.index_bytes = 2, lp.st.ib.restart = true, lp.st.ib.restart_index = 0xffff;
        lp.draw(PipePrim::kLineLoop, static_cast<uint32_t>(idx.size()), 0, 1, true);
        compare(lp, "line loops", 12);
    }
    {
        // adjacency: the outputs depend on the adjacent vertices and the primitive id; strips with adjacency as lists
        Prog pl, pt;
        if (!program(pl, kVsGs, kFsGs,
                     "#version 150\nlayout(lines_adjacency) in; layout(line_strip, max_vertices = 2) out; in vec4 vc[]; out vec4 v;\n"
                     "void main() { for (int i = 1; i < 3; ++i) { v = vc[i] * 0.5 + vc[i == 1 ? 0 : 3] * 0.4 +\n"
                     "  vec4(float(gl_PrimitiveIDIn % 5) * 0.1, 0.0, 0.0, 0.0); gl_Position = gl_in[i].gl_Position; EmitVertex(); } }\n") ||
            !program(pt, kVsGs, kFsGs,
                     "#version 150\nlayout(triangles_adjacency) in; layout(triangle_strip, max_vertices = 3) out; in vec4 vc[]; out vec4 v;\n"
                     "void main() { for (int i = 0; i < 6; i += 2) { v = vc[i] * 0.5 + vc[i + 1] * 0.4 +\n"
                     "  vec4(0.0, 0.0, float(gl_PrimitiveIDIn % 7) / 7.0, 0.0); gl_Position = gl_in[i].gl_Position; EmitVertex(); } }\n"))
            return;
        Prog pn; // flat: the provoking vertex of each listed primitive shows
        if (!program(pn, "#version 130\nin vec4 pos; in vec4 col; flat out vec4 v;\nvoid main() { v = col; gl_Position = pos; }\n",
                     "#version 130\nflat in vec4 v; out vec4 c;\nvoid main() { c = v; }\n"))
            return;
        const struct {
            Prog* pr;
            PipePrim prim;
            const char* name;
            uint32_t count;
            bool first, restart;
        } kAdj[] = {{&pl, PipePrim::kLinesAdj, ", lines with adjacency", 24, false, false},
                    {&pl, PipePrim::kLineStripAdj, ", line strips with adjacency", 30, false, true},
                    {&pt, PipePrim::kTrianglesAdj, ", triangles with adjacency", 36, false, true},
                    {&pt, PipePrim::kTriangleStripAdj, ", triangle strip with adjacency", 14, false, false},
                    {&pt, PipePrim::kTriangleStripAdj, ", triangle strip with adjacency, odd count", 15, false, false},
                    {&pt, PipePrim::kTriangleStripAdj, ", triangle strips with adjacency, restart", 34, false, true},
                    {&pt, PipePrim::kTriangleStripAdj, ", triangle strip with adjacency, first vertex", 16, true, false},
                    {&pn, PipePrim::kLinesAdj, ", lines with adjacency, no GS", 24, false, false},
                    {&pn, PipePrim::kLineStripAdj, ", line strips with adjacency, no GS", 30, true, true},
                    {&pn, PipePrim::kTrianglesAdj, ", triangles with adjacency, no GS", 36, true, false},
                    {&pn, PipePrim::kTriangleStripAdj, ", triangle strips with adjacency, no GS", 34, false, true},
                    {&pn, PipePrim::kTriangleStripAdj, ", triangle strip with adjacency, no GS, first vertex", 16, true, false}};
        for (const auto& dr : kAdj) {
            g_where = base + dr.name;
            Scene sc;
            scene(sc, *dr.pr);
            if (dr.first) sc.st.rs.flags |= abi::kPipeRsFlatFirst;
            if (dr.restart) {
                std::vector<uint16_t> idx;
                for (uint32_t i = 0; i < dr.count; ++i) idx.push_back(i % 11 == 10 ? 0xffff : static_cast<uint16_t>(rnd() % 40));
                sc.st.ib.mem = buf(idx), sc.st.ib.index_bytes = 2, sc.st.ib.restart = true, sc.st.ib.restart_index = 0xffff;
                sc.draw(dr.prim, dr.count, 0, 2, true);
            } else {
                sc.draw(dr.prim, dr.count, 2, 2);
            }
            compare(sc, "adjacency", 12);
        }
    }
    {
        g_where = base + ", texels, vertex limit, invocations";
        Prog pr;
        if (!program(pr, kVsGs, kFsGs,
                     "#version 150\n#extension GL_ARB_gpu_shader5 : enable\n"
                     "layout(points, invocations = 2) in; layout(points, max_vertices = 3) out;\n"
                     "in vec4 vc[]; out vec4 v; uniform int n; uniform vec2 d; uniform sampler2D t;\n"
                     "void main() { for (int i = 0; i < n; ++i) { v = texelFetch(t, ivec2(i, gl_InvocationID), 0) + vc[0] * 0.25;\n"
                     "  gl_Position = gl_in[0].gl_Position + vec4(float(i) * d.x, float(gl_InvocationID) * d.y, 0.0, 0.0);\n"
                     "  EmitVertex(); } }\n"))
            return;
        Scene sc;
        scene(sc, pr);
        std::vector<float> centres;
        for (uint32_t i = 0; i < 12; ++i) {
            float x, y;
            ndc(float(4 + (i % 4) * 14) + 0.5f, float(4 + (i / 4) * 14) + 0.5f, sc.w, sc.h, x, y);
            centres.insert(centres.end(), {x, y, 0, 1});
        }
        sc.vbuf(0, buf(centres), 16);
        Tex t = texture(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k2D, 8, 2, 1, 1, rgba8_texel);
        P::Sampler s;
        sc.sampler("t", t, s);
        set_i(pr, "n", {5});
        set_f(pr, "d", {4 * 2.0f / float(sc.w), 4 * 2.0f / float(sc.h)});
        sc.draw(PipePrim::kPoints, 12);
        compare(sc, "texels, vertex limit, invocations", 0);
    }
    {
        g_where = base + ", filtered texture, 130 vertices";
        Prog pr;
        if (!program(pr, kVsGs, kFsGs,
                     "#version 150\nlayout(points) in; layout(points, max_vertices = 130) out;\n"
                     "in vec4 vc[]; out vec4 v; uniform int n; uniform vec2 d; uniform sampler2D t;\n"
                     "void main() { for (int i = 0; i < n; ++i) { v = texture(t, vec2(float(i % 13) * 0.37 - 1.5, 0.3)) + vc[0] * 0.125;\n"
                     "  gl_Position = gl_in[0].gl_Position + vec4(float(i % 13) * d.x, float(i / 13) * d.y, 0.0, 0.0);\n"
                     "  EmitVertex(); } }\n"))
            return;
        Scene sc;
        scene(sc, pr);
        std::vector<float> centres;
        for (uint32_t i = 0; i < 2; ++i) {
            float x, y;
            ndc(1.5f + float(i) * 26.0f, 1.5f + float(i) * 2.0f, sc.w, sc.h, x, y);
            centres.insert(centres.end(), {x, y, 0, 1});
        }
        sc.vbuf(0, buf(centres), 16);
        Tex t = texture(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k2D, 8, 2, 1, 1, rgba8_texel);
        P::Sampler s;
        s.min = s.mag = abi::PipeFilter::kLinear;
        s.wrap[0] = s.wrap[1] = abi::PipeWrap::kMirroredRepeat;
        sc.sampler("t", t, s);
        set_i(pr, "n", {140});
        set_f(pr, "d", {2 * 2.0f / float(sc.w), 4 * 2.0f / float(sc.h)});
        sc.draw(PipePrim::kPoints, 2);
        compare(sc, "filtered texture, 130 vertices", 0);
    }
    g_where = base;
}

// Culling, front faces, two-sided colours, flat and linear interpolation, provoking vertex, gl_FragCoord with both
// Points without sprite rules (GL 2.1 3.4.1): sizes rounded to integers, centres on GL's pixel grid in both row
// directions, from fixed and shader sizes and from a geometry shader; centres on pixel edges and centres included
void case_point_grid() {
    const std::string base = g_where;
    std::vector<float> pos, sz;
    std::vector<uint32_t> col;
    for (uint32_t k = 0; k < 40; ++k) {
        float x, y;
        const bool exact = k < 24; // quarter pixels: edges, centres and between, at W 2
        ndc(exact ? float(rnd() % 240 + 8) * 0.25f : frand(2, 62), exact ? float(rnd() % 160 + 8) * 0.25f : frand(2, 46), 64, 48, x, y);
        const float w = exact ? 2.0f : frand(0.6f, 1.8f);
        pos.insert(pos.end(), {x * w, y * w, frand(-0.9f, 0.9f) * w, w});
        col.push_back(rnd() | 0xff000000u);
        static constexpr float kSizes[] = {0.6f, 1.0f, 1.4f, 2.0f, 2.5f, 3.0f, 3.5f, 4.49f, 5.0f, 6.0f, 7.2f};
        sz.push_back(kSizes[k % (sizeof(kSizes) / sizeof(kSizes[0]))]);
    }
    const char* vs = "#version 130\nin vec4 pos; in vec4 col; in vec4 sz; out vec4 v;\n"
                     "void main() { v = col; gl_PointSize = sz.x; gl_Position = pos; }\n";
    const char* vs_gs = "#version 130\nin vec4 pos; in vec4 col; in vec4 sz; out vec4 vc; out float s;\n"
                        "void main() { vc = col; s = sz.x; gl_Position = pos; }\n";
    const char* gs = "#version 150\nlayout(points) in; layout(points, max_vertices = 2) out;\n"
                     "in vec4 vc[]; in float s[]; out vec4 v;\n"
                     "void main() { for (int i = 0; i < 2; ++i) { v = vc[0].zxyw;\n"
                     "  gl_PointSize = s[0] + float(i) * 1.5; gl_Position = gl_in[0].gl_Position + vec4(float(i) * 0.15, 0.0, 0.0, 0.0);\n"
                     "  EmitVertex(); EndPrimitive(); } }\n";
    struct V {
        const char* name;
        float size; // 0: the shader's
        bool lower, gs;
    } const vs_[] = {{"size 1", 1, false, false},     {"size 2", 2, false, false},     {"size 3", 3, true, false},
                     {"size 4", 4, true, false},      {"size 5.4", 5.4f, false, false}, {"size 5.4 lower left", 5.4f, true, false},
                     {"size 0.3", 0.3f, true, false}, {"shader sizes", 0, false, false}, {"shader sizes lower left", 0, true, false},
                     {"geometry shader", 0, false, true}, {"geometry shader lower left", 0, true, true}};
    for (const V& t : vs_) {
        g_where = base + ", point grid " + t.name;
        Prog pr;
        if (!program(pr, t.gs ? vs_gs : vs, kFsColor, t.gs ? gs : nullptr)) return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4), sc.vbuf(2, buf(sz), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.attrib("sz", 2, PipeFmt::kR32Float);
        sc.st.rs.flags = (t.lower ? abi::kPipeRsWindowLowerLeft : 0u) | (t.size ? 0u : abi::kPipeRsProgPointSize);
        sc.st.rs.point_size = t.size ? t.size : 1.0f;
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.draw(PipePrim::kPoints, 40);
        compare(sc, "point grid", 0);
    }
    g_where = base;
}

// Stencil writes of the outlines and vertices of unfilled polygons with the state of their face (GL 2.1 4.1.5),
// then where each value landed
void case_unfilled_stencil() {
    g_where += ", unfilled stencil";
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    const Zs z = depth_target(PipeFmt::kZ24UnormS8Uint, sc.w, sc.h);
    sc.zs = &z;
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t k = 0; k < 3 * 16; ++k) {
        pos.insert(pos.end(), {frand(-1.0f, 1.0f), frand(-1.0f, 1.0f), 0.0f, 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    for (uint32_t k = 0; k < 2; ++k) { // a triangle over the target for each stencil value
        pos.insert(pos.end(), {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1});
        col.insert(col.end(), 3, k ? 0xff20e040u : 0xff4020e0u);
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor | abi::kPipeClearStencil, {0, 0, 0, 1}, 1.0f, 0);
    sc.st.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsPointSprite, sc.st.rs.point_size = 3;
    sc.st.rs.poly_front = abi::PipePolyMode::kLine, sc.st.rs.poly_back = abi::PipePolyMode::kPoint;
    P::DepthStencil& ds = sc.st.ds;
    ds.stencil = true;
    ds.front.func = ds.back.func = abi::PipeCompare::kAlways, ds.front.zpass = ds.back.zpass = abi::PipeStencilOp::kReplace;
    ds.front.ref = 1, ds.back.ref = 2;
    sc.draw(PipePrim::kTriangles, 3 * 16);
    sc.st.rs.poly_front = sc.st.rs.poly_back = abi::PipePolyMode::kFill;
    ds.front.func = ds.back.func = abi::PipeCompare::kEqual, ds.front.zpass = ds.back.zpass = abi::PipeStencilOp::kKeep;
    for (uint32_t k = 0; k < 2; ++k) {
        ds.front.ref = ds.back.ref = static_cast<uint8_t>(k + 1);
        sc.draw(PipePrim::kTriangles, 3, 3 * 16 + 3 * k);
    }
    compare(sc, "unfilled stencil", 10); // the end columns of lines (case_primitives)
}

// origins, point sprites, viewport and scissor
void case_raster() {
    const std::string base = g_where;
    struct R {
        const char* name;
        uint32_t flags;
        abi::PipeCull cull;
        bool sprite, scissor;
        abi::PipePolyMode front = abi::PipePolyMode::kFill, back = abi::PipePolyMode::kFill;
    } const rs[] = {
        {"polygon modes", abi::kPipeRsFrontCcw, abi::PipeCull::kNone, false, false, abi::PipePolyMode::kLine, abi::PipePolyMode::kPoint},
        {"cull back", abi::kPipeRsFrontCcw, abi::PipeCull::kBack, false, false},
        {"cull front, clockwise", 0, abi::PipeCull::kFront, false, false},
        {"two-sided", abi::kPipeRsFrontCcw | abi::kPipeRsTwoSide, abi::PipeCull::kNone, false, false},
        {"flat colours, first vertex", abi::kPipeRsFrontCcw | abi::kPipeRsFlatShade | abi::kPipeRsFlatFirst, abi::PipeCull::kNone, false, false},
        {"frag coord lower left, scissor", abi::kPipeRsFrontCcw | abi::kPipeRsFragCoordLowerLeft, abi::PipeCull::kNone, false, true},
        {"point sprites", abi::kPipeRsFrontCcw | abi::kPipeRsPointSprite | abi::kPipeRsProgPointSize, abi::PipeCull::kNone, true, false},
        {"point sprites lower left", abi::kPipeRsFrontCcw | abi::kPipeRsPointSprite | abi::kPipeRsPointSpriteLowerLeft, abi::PipeCull::kNone,
         true, false},
    };
    for (const R& r : rs) {
        g_where = base + ", " + r.name;
        Prog pr;
        // point sizes on the card's grid: radii in 12.4 (PA_SU_POINT_MINMAX), the software pipe draws any size
        const char* vs = "#version 130\nin vec4 pos; in vec4 col; noperspective out vec4 lin; flat out vec4 fl;\n"
                         "void main() { gl_FrontColor = col; gl_BackColor = col.zxyw; lin = col.yzxw; fl = col.wzyx;\n"
                         "  gl_PointSize = floor(16.0 + col.x * 48.0) / 8.0; gl_Position = pos; }\n";
        const char* fs = r.sprite ? "#version 130\nvoid main() { gl_FragColor = vec4(gl_PointCoord, gl_Color.z, 1.0); }\n"
                         : !strcmp(r.name, "frag coord lower left, scissor")
                             ? "#version 130\nnoperspective in vec4 lin; flat in vec4 fl;\n"
                               "void main() { gl_FragColor = vec4(gl_FragCoord.xy / vec2(64.0, 48.0), gl_FragCoord.z, 1.0) * 0.5 + lin * 0.25 + fl * 0.25; }\n"
                             : "#version 130\nnoperspective in vec4 lin;\nvoid main() { gl_FragColor = gl_FrontFacing ? gl_Color : gl_Color * 0.5 + lin * 0.5; }\n";
        if (!program(pr, vs, fs)) return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        std::vector<float> pos;
        std::vector<uint32_t> col;
        const uint32_t n = r.sprite ? 30 : 3 * 12;
        for (uint32_t k = 0; k < n; ++k) {
            const float w = frand(0.6f, 1.8f);
            // polygon modes inside the view volume: the model does not draw the edges along clip planes (emu.h triangle())
            const float e = r.front != abi::PipePolyMode::kFill ? 0.95f : 1.1f;
            pos.insert(pos.end(), {frand(-e, e) * w, frand(-e, e) * w, frand(-0.9f, 0.9f) * w, w});
            col.push_back(rnd() | 0xff000000u);
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.st.rs.flags = r.flags, sc.st.rs.cull = r.cull, sc.st.rs.point_size = r.back == abi::PipePolyMode::kPoint ? 3 : 7;
        sc.st.rs.poly_front = r.front, sc.st.rs.poly_back = r.back;
        if (r.scissor) {
            sc.st.scissor_en = true, sc.st.scissor = {5, 7, 41, 30};
            sc.st.vp = {4, -3, 50, 44, 0, 1};
        }
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.draw(r.sprite ? PipePrim::kPoints : PipePrim::kTriangles, n);
        compare(sc, r.name, r.sprite ? 2 : 10); // polygon modes: the end columns of lines (case_primitives)
    }
    g_where = base;
}

// Polygon edge flags: separate triangles, quads and polygons as lines and points keep the edges whose first vertex
// has its flag; strips ignore them. Inside the view volume (the model does not draw the edges along clip planes)
void case_edge_flags() {
    const std::string base = g_where;
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t k = 0; k < 36; ++k) {
        float x, y;
        ndc(frand(3.0f, 61.0f), frand(3.0f, 45.0f), 64, 48, x, y);
        pos.insert(pos.end(), {x, y, frand(-0.5f, 0.5f), 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    // stride 3: the flag in the first byte of each vertex's three
    std::vector<uint8_t> flags(36 * 3);
    for (uint32_t k = 0; k < 36; ++k) flags[3 * k] = rnd() % 3 ? static_cast<uint8_t>(1 + rnd() % 255) : 0, flags[3 * k + 1] = 0xff;
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.st.edge.mem = buf(flags), sc.st.edge.stride = 3, sc.st.edge.on = true;
    const struct {
        PipePrim prim;
        uint32_t count;
    } draws[] = {{PipePrim::kTriangles, 12}, {PipePrim::kQuads, 12}, {PipePrim::kPolygon, 6}, {PipePrim::kTriangleStrip, 6}};
    for (uint32_t mode = 0; mode < 2; ++mode) {
        g_where = base + (mode ? ", edge flags, points" : ", edge flags, lines");
        sc.st.rs.poly_front = sc.st.rs.poly_back = mode ? abi::PipePolyMode::kPoint : abi::PipePolyMode::kLine;
        sc.st.rs.point_size = 3;
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        uint32_t first = 0;
        for (const auto& d : draws) sc.draw(d.prim, d.count, first), first += d.count;
        compare(sc, "edge flags");
    }
    g_where = base;
}

// Linear filtering of a float32 texture, blending into the 1 and 2 component, packed float, float32 and sRGB targets
void case_formats() {
    const std::string base = g_where;
    {
        g_where = base + ", float32 linear filter";
        Tex t = texture(PipeFmt::kR32G32B32A32Float, abi::PipeTexTarget::k2D, 8, 8, 1, 1, [](uint32_t, uint32_t, uint32_t x, uint32_t y, uint8_t* o) {
            const float v[4] = {float(x) * 3.1f - 9.0f, float(y) * 0.5f + 100.0f, float(x + y) * 250.0f + 3000.0f, 0.25f};
            memcpy(o, v, 16);
        });
        Prog pr;
        if (!program(pr, "#version 130\nin vec2 pos; in vec2 uv; out vec2 t;\nvoid main() { t = uv; gl_Position = vec4(pos, 0.0, 1.0); }\n",
                     "#version 130\nin vec2 t; out vec4 c; uniform sampler2D s;\nvoid main() { c = texture(s, t * 0.9 + 0.03); }\n"))
            return;
        Scene sc(32, 32);
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR32G32B32A32Float);
        quad(sc, 0.0f, 1.0f);
        P::Sampler s;
        s.min = s.mag = abi::PipeFilter::kLinear, s.mip = abi::PipeMipFilter::kNone;
        sc.sampler("s", t, s);
        sc.clear(abi::kPipeClearColor);
        sc.draw(PipePrim::kTriangles, 6);
        compare(sc, "float32 linear filter", 8, 400.0); // the model's 8-bit weights against the software's exact ones
    }
    {
        g_where = base + ", sRGB linear filter";
        Tex t = texture(PipeFmt::kR8G8B8A8Srgb, abi::PipeTexTarget::k2D, 8, 8, 1, 1, [](uint32_t, uint32_t, uint32_t x, uint32_t y, uint8_t* o) {
            o[0] = static_cast<uint8_t>(x * 36), o[1] = static_cast<uint8_t>(y * 36), o[2] = static_cast<uint8_t>((x ^ y) * 36), o[3] = 200;
        });
        Prog pr;
        if (!program(pr, "#version 130\nin vec2 pos; in vec2 uv; out vec2 t;\nvoid main() { t = uv; gl_Position = vec4(pos, 0.0, 1.0); }\n",
                     "#version 130\nin vec2 t; out vec4 c; uniform sampler2D s;\nvoid main() { c = texture(s, t * 0.9 + 0.03); }\n"))
            return;
        Scene sc(32, 32);
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR32G32B32A32Float);
        quad(sc, 0.0f, 1.0f);
        P::Sampler s;
        s.min = s.mag = abi::PipeFilter::kLinear, s.mip = abi::PipeMipFilter::kNone;
        sc.sampler("s", t, s);
        sc.clear(abi::kPipeClearColor);
        sc.draw(PipePrim::kTriangles, 6);
        compare(sc, "sRGB linear filter", 8, 200.0);
    }
    for (const PipeFmt f : {PipeFmt::kR8Unorm, PipeFmt::kR8G8Unorm, PipeFmt::kR8Snorm, PipeFmt::kR8G8Snorm, PipeFmt::kR11G11B10Float,
                            PipeFmt::kR32G32B32A32Float, PipeFmt::kR16G16Float, PipeFmt::kR10G10B10A2Unorm,
                            PipeFmt::kR8G8B8A8Srgb, PipeFmt::kB8G8R8A8Srgb}) {
        g_where = base + ", target format " + std::to_string(static_cast<uint32_t>(f));
        Prog pr;
        // half and smaller floats: sources exact at the 12 mantissa bits the CB blends without BLEND_FLOAT32, alpha
        // at most 1 so that ties the CB rounds by half (ROUND_MODE) and the software to even do not grow over layers
        const bool f16 = f == PipeFmt::kR16G16Float || f == PipeFmt::kR11G11B10Float;
        if (!program(pr, kVsColor, f16 ? "#version 130\nin vec4 v; out vec4 c;\n"
                                         "void main() { c = floor(vec4(v.xyz * 2.5 - vec3(0.5, 0.25, 0.0), v.w) * 64.0) / 64.0; }\n"
                                       : "#version 130\nin vec4 v; out vec4 c;\nvoid main() { c = v * 2.5 - vec4(0.5, 0.25, 0.0, 0.0); }\n"))
            return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, f);
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t k = 0; k < 3 * 8; ++k) {
            pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), 0, 1});
            col.push_back(rnd());
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        P::Blend& bl = sc.st.blend[0];
        bl.enable = true, bl.src_rgb = bl.src_a = abi::PipeBlendFactor::kSrcAlpha, bl.dst_rgb = bl.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
        sc.clear(abi::kPipeClearColor, {0.3f, 0.5f, 0.7f, 0.5f});
        sc.draw(PipePrim::kTriangles, 3 * 8);
        compare(sc, "target format", 8);
    }
    g_where = base;
}

// A level and layer of a tiled texture as a surface of the card and of the linear reference, in a view format
struct LevelSurf {
    P::Surface card, ref;
};
LevelSurf level_surf(const Tex& t, uint32_t level, uint32_t layer, PipeFmt view) {
    LevelSurf s;
    const uint32_t w = std::max(1u, t.card.width >> level), h = std::max(1u, t.card.height >> level);
    s.card.fmt = s.ref.fmt = view, s.card.width = s.ref.width = w, s.card.height = s.ref.height = h;
    s.card.mem = t.card.mem, s.card.level = level, s.card.layer = layer, s.card.target = t.card.target;
    s.card.tex_width = t.card.width, s.card.tex_height = t.card.height, s.card.depth = t.card.depth, s.card.levels = t.card.levels;
    s.ref.pitch = P::linear_pitch(t.ref, level);
    const uint64_t at = P::linear_offset(t.ref, level, layer);
    s.ref.mem = {t.ref.mem.vram + at, uint64_t{s.ref.pitch} * h};
    return s;
}

// Every level and layer of the card's texture read back against the reference bytes
void same_texels(const Tex& t, const char* what) {
    finish();
    const uint32_t bpe = P::fmt_info(t.card.fmt).bytes;
    uint32_t bad = 0;
    for (uint32_t l = 0; l < t.card.levels; ++l)
        for (uint32_t z = 0; z < t.card.depth; ++z) {
            const uint32_t w = std::max(1u, t.card.width >> l), h = std::max(1u, t.card.height >> l);
            std::vector<uint8_t> rows(size_t{w} * h * bpe);
            check(dev()->pipe_tex_read(dev(), t.card, l, z, 0, 0, w, h, rows.data()), "%s: pipe_tex_read level %u layer %u", what, l, z);
            const uint64_t at = t.ref.mem.vram + P::linear_offset(t.ref, l, z);
            for (uint32_t y = 0; y < h; ++y)
                if (memcmp(&rows[size_t{y} * w * bpe], &g_ref[at + uint64_t{y} * P::linear_pitch(t.ref, l)], size_t{w} * bpe)) {
                    if (!bad++) printf("  %s: level %u layer %u row %u differs\n", what, l, z, y);
                }
        }
    check(!bad, "%s: %u rows differ", what, bad);
}

// Layers first to first + n - 1 of a 2D array texture as a layered target: the card's view of its tiles, the
// reference's linear layers
P::Surface layered_card(const P::Texture& t, uint32_t first, uint32_t n, uint32_t level = 0) {
    P::Surface s;
    s.fmt = t.fmt, s.width = std::max(1u, t.width >> level), s.height = std::max(1u, t.height >> level);
    s.tex_width = t.width, s.tex_height = t.height, s.depth = t.depth, s.levels = t.levels, s.level = level;
    s.mem = t.mem, s.target = t.target, s.layer = first, s.layers = n;
    return s;
}
P::Surface layered_ref(const P::Texture& t, uint32_t first, uint32_t n, uint32_t level = 0) {
    P::Surface s;
    s.fmt = t.fmt, s.width = std::max(1u, t.width >> level), s.height = std::max(1u, t.height >> level);
    s.pitch = P::linear_pitch(t, level), s.layers = n;
    s.layer_stride = P::linear_offset(t, level, 1) - P::linear_offset(t, level, 0);
    s.mem = {t.mem.vram + P::linear_offset(t, level, first), s.layer_stride * n};
    return s;
}

// Stream output of a geometry shader's strips of each output type, with cuts, strips too short to count and
// threads without output (GL 3.2 section 2.15)
void case_gs_stream_out() {
    const std::string base = g_where;
    const std::vector<float> pos = so_positions(), col = so_colours();
    static const char* const kGs[3] = {
        "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 8) out;\n"
        "in vec4 vc[]; out vec4 v;\n"
        "void main() { int n = 2 + gl_PrimitiveIDIn % 4;\n"
        "  for (int i = 0; i < n; ++i) { v = vc[i % 3] * (0.5 + 0.1 * float(i)); gl_Position = gl_in[i % 3].gl_Position + vec4(0.05 * float(i), 0.0, 0.0, 0.0); EmitVertex(); }\n"
        "  EndPrimitive(); v = vc[1]; gl_Position = gl_in[1].gl_Position; EmitVertex();\n"
        "  v = vc[2]; gl_Position = gl_in[2].gl_Position; EmitVertex(); v = vc[0]; gl_Position = gl_in[0].gl_Position; EmitVertex(); }\n",
        "#version 150\nlayout(triangles) in; layout(line_strip, max_vertices = 6) out;\n"
        "in vec4 vc[]; out vec4 v;\n"
        "void main() { int n = gl_PrimitiveIDIn % 5;\n"
        "  for (int i = 0; i < n; ++i) { v = vc[i % 3]; gl_Position = gl_in[i % 3].gl_Position; EmitVertex(); }\n"
        "  EndPrimitive(); v = vc[0].yxzw; gl_Position = gl_in[0].gl_Position.yxzw; EmitVertex();\n"
        "  v = vc[2]; gl_Position = gl_in[2].gl_Position; EmitVertex(); }\n",
        "#version 150\nlayout(triangles) in; layout(points, max_vertices = 6) out;\n"
        "in vec4 vc[]; out vec4 v;\n"
        "void main() { for (int i = 0; i < gl_PrimitiveIDIn % 7; ++i) {\n"
        "  v = vc[i % 3]; gl_Position = gl_in[i % 3].gl_Position + vec4(0.0, 0.04 * float(i), 0.0, 0.0); EmitVertex(); } }\n",
    };
    for (uint32_t out = 0; out < 3; ++out)
        for (uint32_t variant = 0; variant < 3; ++variant) {
            char name[80];
            snprintf(name, sizeof(name), ", stream out of geometry output %u variant %u", out, variant);
            g_where = base + name;
            Prog pr;
            if (!program(pr, kVsGs, kFsGs, kGs[out])) return;
            stream_out_scene(pr, pr.p.gs, PipePrim::kTriangles, variant, pos, col);
        }
    g_where = base;
}

// A geometry shader at the limits the caps report: 16 vec4 inputs of 6 adjacent vertices, 1024 vertices of 4 vec4s
// (max_gs_vertices, max_gs_vec4s), and 24 vec4 outputs that the fragment shader reads (max_varyings)
void case_gs_limits() {
    const std::string base = g_where;
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 48; ++i) {
        pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), frand(-0.9f, 0.9f), 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    auto scene = [&](Scene& sc, Prog& pr) {
        sc.prog = &pr;
        sc.color(0, PipeFmt::kR8G8B8A8Unorm);
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
    };
    {
        g_where = base + ", 16 inputs of adjacent vertices";
        std::string vs = "#version 150\nin vec4 pos; in vec4 col;\n", gs, sum;
        for (int k = 0; k < 16; ++k) vs += "out vec4 w" + std::to_string(k) + ";\n";
        vs += "void main() { gl_Position = pos;\n";
        for (int k = 0; k < 16; ++k)
            vs += "  w" + std::to_string(k) + " = col * " + std::to_string(0.03 * (k + 1)) + " + pos.yxzw * " + std::to_string(0.01 * k) + ";\n";
        vs += "}\n";
        gs = "#version 150\nlayout(triangles_adjacency) in; layout(triangle_strip, max_vertices = 3) out;\n";
        for (int k = 0; k < 16; ++k) gs += "in vec4 w" + std::to_string(k) + "[];\n";
        // the adjacent vertex by a uniform: relative vertex indices
        gs += "out vec4 v; uniform int sh;\nvoid main() { for (int i = 0; i < 3; ++i) { vec4 s = vec4(0.0);\n";
        for (int k = 0; k < 16; ++k)
            gs += "  s += w" + std::to_string(k) + "[2 * i] - w" + std::to_string(k) + "[(2 * i + 1 + sh) % 6] * 0.25;\n";
        gs += "  v = s * 0.25; gl_Position = gl_in[2 * i].gl_Position; EmitVertex(); } }\n";
        Prog pr;
        if (!program(pr, vs.c_str(), kFsGs, gs.c_str())) return;
        Scene sc;
        scene(sc, pr);
        set_i(pr, "sh", {2});
        sc.draw(PipePrim::kTrianglesAdj, 48);
        compare(sc, "16 inputs of adjacent vertices", 0);
    }
    {
        g_where = base + ", 1024 vertices of 4 vec4s";
        Prog pr;
        if (!program(pr, kVsGs,
                     "#version 150\nin vec4 v; in vec4 a; in vec4 b; out vec4 c;\nvoid main() { c = v * 0.5 + a * 0.3 + b * 0.2; }\n",
                     "#version 150\nlayout(points) in; layout(points, max_vertices = 1024) out;\n"
                     "in vec4 vc[]; out vec4 v; out vec4 a; out vec4 b;\n"
                     "void main() { for (int i = 0; i < 1024; ++i) { float x = float(i & 31) / 16.0 - 1.0, y = float(i >> 5) / 16.0 - 1.0;\n"
                     "  v = vc[0]; a = vec4(x, y, 0.5, 1.0) * 0.5 + 0.5; b = vc[0].wzyx * float(i & 7) / 7.0;\n"
                     "  gl_Position = vec4(gl_in[0].gl_Position.xy * 0.03 + vec2(x, y), gl_in[0].gl_Position.zw); EmitVertex(); } }\n"))
            return;
        Scene sc;
        scene(sc, pr);
        sc.draw(PipePrim::kPoints, 3);
        compare(sc, "1024 vertices of 4 vec4s", 0);
    }
    {
        g_where = base + ", 24 outputs";
        std::string gs = "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 3) out;\nin vec4 vc[];\n",
                    fs = "#version 150\nout vec4 c;\n";
        for (int k = 0; k < 24; ++k) gs += "out vec4 o" + std::to_string(k) + ";\n", fs += "in vec4 o" + std::to_string(k) + ";\n";
        gs += "void main() { for (int i = 0; i < 3; ++i) {\n";
        for (int k = 0; k < 24; ++k) gs += "  o" + std::to_string(k) + " = vc[i].wzyx * " + std::to_string(0.04 * (k + 1)) + ";\n";
        gs += "  gl_Position = gl_in[i].gl_Position; EmitVertex(); } }\n";
        fs += "void main() { c = vec4(0.0);\n";
        for (int k = 0; k < 24; ++k) fs += "  c += o" + std::to_string(k) + (k & 1 ? " * 0.05;\n" : " * 0.03;\n");
        fs += "}\n";
        Prog pr;
        if (!program(pr, kVsGs, fs.c_str(), gs.c_str())) return;
        Scene sc;
        scene(sc, pr);
        sc.draw(PipePrim::kTriangles, 48);
        compare(sc, "24 outputs", 0);
    }
    {
        // no outputs: the primitives are only counted
        g_where = base + ", no outputs";
        Prog pr;
        if (!program(pr, kVsGs, "#version 150\nout vec4 c;\nvoid main() { c = vec4(1.0); }\n",
                     "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 4) out;\n"
                     "void main() { for (int i = 0; i < 4; ++i) EmitVertex(); }\n"))
            return;
        Scene sc;
        scene(sc, pr);
        sc.st.rs.flags |= abi::kPipeRsDiscard;
        P::Query* q = dev()->pipe_query_create(dev(), abi::PipeQueryType::kPrimsGenerated, 0);
        if (!check(q, "primitive query declined")) return;
        check(dev()->pipe_query_begin(dev(), q), "query begin");
        sc.st.count_prims = true;
        P::PrimCount pc;
        sc.draw(PipePrim::kTriangles, 48, 0, 1, false, 0, 0, &pc);
        check(dev()->pipe_query_end(dev(), q), "query end");
        uint64_t got = ~0ull;
        check(dev()->pipe_query_result(dev(), q, true, got) == fb::QueryState::kReady, "query result");
        check(got == pc.stream[0].generated && got == 32, "primitives generated %lu, software %lu", static_cast<unsigned long>(got),
              static_cast<unsigned long>(pc.stream[0].generated));
        dev()->pipe_query_destroy(dev(), q);
    }
    g_where = base;
}

// Every layer of level 0 of the card's texture against the reference, within the tolerance of compare()
void same_layers(const Tex& t, const char* what, uint32_t level = 0) {
    finish();
    const P::FmtInfo& fi = P::fmt_info(t.card.fmt);
    const uint32_t w = std::max(1u, t.card.width >> level), h = std::max(1u, t.card.height >> level);
    const uint32_t d = t.card.target == abi::PipeTexTarget::k3D ? std::max(1u, t.card.depth >> level) : t.card.depth;
    std::vector<uint8_t> rows(size_t{w} * h * fi.bytes);
    uint32_t bad = 0;
    for (uint32_t z = 0; z < d; ++z) {
        check(dev()->pipe_tex_read(dev(), t.card, level, z, 0, 0, w, h, rows.data()), "%s: pipe_tex_read layer %u", what, z);
        const uint64_t at = t.ref.mem.vram + P::linear_offset(t.ref, level, z);
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                const uint8_t* c = &rows[(size_t{y} * w + x) * fi.bytes];
                const uint8_t* r = &g_ref[at + uint64_t{y} * P::linear_pitch(t.ref, level) + uint64_t{x} * fi.bytes];
                for (uint32_t k = 0; k < fi.comps; ++k) {
                    double tol;
                    const double a = component(t.card.fmt, c, k, tol), b = component(t.card.fmt, r, k, tol);
                    if (std::fabs(a - b) <= tol + 1e-9) continue;
                    if (!bad++) printf("  %s: layer %u (%u, %u) component %u card %g software %g\n", what, z, x, y, k, a, b);
                    break;
                }
                ++g_pixels;
            }
    }
    check(!bad, "%s: %u pixels differ", what, bad);
}

// Layered rendering: a geometry shader selects the layer (gl_Layer) of colour and depth array targets, clears reach
// every layer of the view, and a view from layer 1 adds its first layer (CB_COLOR*_VIEW, DB_DEPTH_VIEW SLICE_START)
void case_layers() {
    const std::string base = g_where;
    const uint32_t w = 48, h = 32, layers = 4;
    Prog pr;
    if (!program(pr, kVsGs, kFsGs,
                 "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 18) out;\n"
                 "in vec4 vc[]; out vec4 v; uniform int n;\n"
                 "void main() { for (int l = 0; l < n; ++l) { for (int i = 0; i < 3; ++i) {\n"
                 "  v = vc[i] * (0.4 + 0.2 * float(l)); gl_Layer = l;\n"
                 "  gl_Position = gl_in[i].gl_Position + vec4(0.1 * float(l), 0.0, 0.3 * float(l & 1) - 0.15, 0.0); EmitVertex(); }\n"
                 "  EndPrimitive(); } }\n"))
        return;
    Prog pp; // the size and the layer in one exported vector
    if (!program(pp, kVsGs, kFsGs,
                 "#version 150\nlayout(triangles) in; layout(points, max_vertices = 3) out;\n"
                 "in vec4 vc[]; out vec4 v; uniform int n;\n"
                 "void main() { for (int i = 0; i < 3; ++i) {\n"
                 "  v = vc[i]; gl_Layer = (gl_PrimitiveIDIn + i) % n; gl_PointSize = 2.0 + 3.0 * float(i);\n"
                 "  gl_Position = gl_in[i].gl_Position; EmitVertex(); } }\n"))
        return;
    const Tex col = texture(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k2DArray, w, h, layers, 1,
                            [](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) { memset(o, 0, 4); });
    P::Texture zc;
    zc.fmt = PipeFmt::kZ32Float, zc.target = abi::PipeTexTarget::k2DArray, zc.width = w, zc.height = h, zc.depth = layers;
    zc.driver_layout = true;
    const uint64_t zbytes = dev()->pipe_tex_size(dev(), zc);
    if (!check(zbytes != 0, "pipe_tex_size of a depth array")) return;
    zc.mem = {alloc(zbytes, dev()->pipe_tex_align ? dev()->pipe_tex_align(dev(), zc) : 4096), zbytes};
    P::Texture zr = zc;
    zr.driver_layout = false;
    const uint64_t zrb = P::linear_size(zr.fmt, zr.target, w, h, layers, 1);
    zr.mem = {alloc(zrb), zrb};
    std::vector<float> pos;
    std::vector<uint32_t> cl;
    for (uint32_t k = 0; k < 3 * 10; ++k) {
        pos.insert(pos.end(), {frand(-1.1f, 0.9f), frand(-1.1f, 1.1f), frand(-0.6f, 0.6f), 1.0f});
        cl.push_back(rnd() | 0xff000000u);
    }
    for (uint32_t pass = 0; pass < 3; ++pass) { // all layers, layers 1 and 2, then points on layers 1 to 3
        const uint32_t first = pass ? 1 : 0, n = pass == 1 ? 2 : pass ? 3 : layers;
        static const char* const kWhat[3] = {"layers", "layers from 1", "layered points"};
        g_where = base + ", " + kWhat[pass];
        Scene sc(w, h);
        Prog& p = pass == 2 ? pp : pr;
        sc.prog = &p;
        if (pass == 2) sc.st.rs.flags |= abi::kPipeRsPointSprite | abi::kPipeRsProgPointSize;
        sc.st.color[0] = layered_card(col.card, first, n), sc.ref_color[0] = layered_ref(col.ref, first, n), sc.st.ncolor = 1;
        Zs z;
        z.card = layered_card(zc, first, n), z.ref = layered_ref(zr, first, n);
        sc.zs = &z;
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(cl), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
        sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth, {0.1f, 0.2f, 0.3f, 1}, pass ? 0.8f : 1.0f);
        set_i(p, "n", {static_cast<int32_t>(n)});
        sc.draw(PipePrim::kTriangles, 3 * 10);
        same_layers(col, kWhat[pass]);
    }
    // the layers of cube maps, 3D textures and a level of an array as layered colour targets
    struct Kind {
        const char* what;
        abi::PipeTexTarget target;
        uint32_t w, h, depth, levels, level, layers;
    } const kKinds[] = {{"layered cube map", abi::PipeTexTarget::kCube, 32, 32, 6, 1, 0, 6},
                        {"layered 3D texture", abi::PipeTexTarget::k3D, 40, 24, 4, 1, 0, 4},
                        {"layered level 1 of an array", abi::PipeTexTarget::k2DArray, 64, 48, 3, 2, 1, 3},
                        {"layered level 1 of a 3D texture", abi::PipeTexTarget::k3D, 64, 32, 8, 2, 1, 4}};
    for (const Kind& k : kKinds) {
        g_where = base + ", " + k.what;
        const Tex t = texture(PipeFmt::kR8G8B8A8Unorm, k.target, k.w, k.h, k.depth, k.levels,
                              [](uint32_t l, uint32_t z, uint32_t x, uint32_t y, uint8_t* o) {
                                  o[0] = static_cast<uint8_t>(x * 7 + l), o[1] = static_cast<uint8_t>(y * 5), o[2] = static_cast<uint8_t>(z * 40), o[3] = 255;
                              });
        Scene sc(std::max(1u, k.w >> k.level), std::max(1u, k.h >> k.level));
        sc.prog = &pr;
        sc.st.color[0] = layered_card(t.card, 0, k.layers, k.level), sc.ref_color[0] = layered_ref(t.ref, 0, k.layers, k.level);
        sc.st.ncolor = 1;
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(cl), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        set_i(pr, "n", {static_cast<int32_t>(k.layers)});
        sc.draw(PipePrim::kTriangles, 3 * 10);
        same_layers(t, k.what, k.level);
    }
    g_where = base;
}

// gl_PrimitiveID of the fragment shader: without a geometry shader the VGT's count (lists, strips and fans with
// restarts, instances), with one the value it writes
void case_prim_id() {
    const std::string base = g_where;
    const char* fs = "#version 150\nin vec4 v; out vec4 c;\n"
                     "void main() { c = vec4(float(gl_PrimitiveID & 7) / 7.0, float(gl_PrimitiveID >> 3 & 7) / 7.0, v.b, 1.0); }\n";
    Prog pv, pg;
    if (!program(pv, "#version 150\nin vec4 pos; in vec4 col; out vec4 v;\nvoid main() { v = col; gl_Position = pos; }\n", fs, nullptr, 150))
        return;
    if (!program(pg, kVsGs, fs,
                 "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 3) out;\n"
                 "in vec4 vc[]; out vec4 v;\n"
                 "void main() { for (int i = 0; i < 3; ++i) {\n"
                 "  v = vc[i]; gl_PrimitiveID = gl_PrimitiveIDIn * 3 + 5; gl_Position = gl_in[i].gl_Position; EmitVertex(); } }\n"))
        return;
    std::vector<float> pos;
    std::vector<uint32_t> cl;
    for (uint32_t k = 0; k < 40; ++k) {
        pos.insert(pos.end(), {frand(-1.1f, 1.1f), frand(-1.1f, 1.1f), 0, 1});
        cl.push_back(rnd());
    }
    std::vector<uint16_t> idx;
    for (uint32_t k = 0; k < 30; ++k) idx.push_back(k % 9 == 8 ? 0xffff : static_cast<uint16_t>(rnd() % 40));
    struct Var {
        const char* what;
        PipePrim prim;
        uint32_t count, instances, allowed;
        bool indexed, gs;
    };
    static const Var kVars[] = {
        {"primitive id, triangles", PipePrim::kTriangles, 36, 1, 0, false, false},
        {"primitive id, strip", PipePrim::kTriangleStrip, 20, 2, 0, false, false},
        {"primitive id, fan", PipePrim::kTriangleFan, 14, 1, 0, false, false},
        {"primitive id, indexed strip with restarts", PipePrim::kTriangleStrip, 30, 1, 0, true, false},
        {"primitive id, lines", PipePrim::kLineStrip, 24, 1, 0, false, false},
        {"primitive id of a geometry shader", PipePrim::kTriangleStrip, 20, 2, 0, false, true},
    };
    for (const Var& va : kVars) {
        g_where = base + ", " + va.what;
        Scene sc;
        sc.prog = va.gs ? &pg : &pv;
        sc.color(0, PipeFmt::kR8G8B8A8Unorm);
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(cl), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        if (va.indexed) sc.st.ib.mem = buf(idx), sc.st.ib.index_bytes = 2, sc.st.ib.restart = true, sc.st.ib.restart_index = 0xffff;
        sc.clear(abi::kPipeClearColor, {0.2f, 0.2f, 0.2f, 1});
        sc.draw(va.prim, va.count, 0, va.instances, va.indexed);
        compare(sc, va.what, va.allowed);
    }
    g_where = base;
}

// GL_ARB_copy_image and GL_ARB_clear_texture as libGL does them: raw view formats of the texel size, levels and layers of
// tiled array textures (gl_image.cc copy_texels, glsl_clear_rect)
void case_images() {
    const std::string base = g_where;
    auto noise = [](uint32_t l, uint32_t z, uint32_t x, uint32_t y, uint8_t* o, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) o[i] = static_cast<uint8_t>((x * 37 + y * 101 + z * 53 + l * 71 + i * 29) & 0xff);
    };
    Tex a = texture(PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k2DArray, 24, 20, 3, 3,
                    [&](uint32_t l, uint32_t z, uint32_t x, uint32_t y, uint8_t* o) { noise(l, z, x, y, o, 4); });
    Tex b = texture(PipeFmt::kR32Float, abi::PipeTexTarget::k2DArray, 24, 20, 2, 3,
                    [&](uint32_t l, uint32_t z, uint32_t x, uint32_t y, uint8_t* o) { noise(l, z, y, x, o, 4); });
    Tex c = texture(PipeFmt::kR16G16B16A16Float, abi::PipeTexTarget::k2D, 16, 16, 1, 2,
                    [&](uint32_t l, uint32_t z, uint32_t x, uint32_t y, uint8_t* o) { noise(l, z, x, y, o, 8); });
    struct Copy {
        Tex *dst, *src;
        uint32_t dl, dz, sl, sz;
        PipeFmt view;
        P::Rect dr, sr;
    } const copies[] = {
        {&b, &a, 1, 1, 1, 2, PipeFmt::kR32Uint, {2, 1, 9, 7}, {3, 2, 9, 7}},
        {&a, &b, 0, 0, 0, 1, PipeFmt::kR32Uint, {0, 0, 24, 20}, {0, 0, 24, 20}},
        {&a, &a, 2, 1, 1, 0, PipeFmt::kR32Uint, {1, 0, 5, 5}, {6, 4, 5, 5}},
        {&c, &c, 1, 0, 0, 0, PipeFmt::kR32G32Uint, {0, 0, 8, 8}, {4, 5, 8, 8}},
    };
    uint32_t i = 0;
    for (const Copy& k : copies) {
        g_where = base + ", image copy " + std::to_string(i++);
        const LevelSurf d = level_surf(*k.dst, k.dl, k.dz, k.view), s = level_surf(*k.src, k.sl, k.sz, k.view);
        check(dev()->pipe_blit(dev(), d.card, k.dr, s.card, k.sr, abi::PipeFilter::kNearest, false, false), "blit declined: %s",
              dev()->pipe_reason ? dev()->pipe_reason : "-");
        check(gpu::sw::sw_pipe_blit(g_ref.data(), g_ref.size(), d.ref, k.dr, s.ref, k.sr, abi::PipeFilter::kNearest), "software blit");
        same_texels(*k.dst, "image copy");
    }
    struct Fill {
        Tex* t;
        uint32_t level, layer;
        PipeFmt view;
        uint32_t bits[4];
    } const fills[] = {
        {&a, 1, 2, PipeFmt::kR32Uint, {0x80c0a0ffu}}, {&b, 2, 0, PipeFmt::kR32Uint, {0x3f800000u}},
        {&c, 0, 0, PipeFmt::kR32G32Uint, {0x12345678u, 0x9abcdef0u}}, {&a, 0, 1, PipeFmt::kR32Uint, {7}},
    };
    i = 0;
    for (const Fill& f : fills) {
        g_where = base + ", texture clear " + std::to_string(i++);
        const LevelSurf l = level_surf(*f.t, f.level, f.layer, f.view);
        P::State sa, sb;
        sa.ncolor = sb.ncolor = 1, sa.color[0] = l.card, sb.color[0] = l.ref;
        sa.scissor_en = sb.scissor_en = true;
        sa.scissor = sb.scissor = {1, 1, l.card.width - 2, l.card.height - 1}; // a sub rectangle, as glClearTexSubImage
        P::Clear cl;
        cl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
        memcpy(cl.color_bits, f.bits, 16);
        check(dev()->pipe_clear(dev(), sa, cl), "clear declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
        check(gpu::sw::sw_pipe_clear(g_ref.data(), g_ref.size(), sb, cl), "software clear");
        same_texels(*f.t, "texture clear");
    }
    g_where = base;
}

// The texels of a single-level 2D card texture against the reference with the tolerance of compare()
void near_texels(const Tex& t, const char* what, uint32_t allowed) {
    finish();
    const P::FmtInfo& fi = P::fmt_info(t.card.fmt);
    const uint32_t w = t.card.width, h = t.card.height, pitch = P::linear_pitch(t.ref, 0);
    std::vector<uint8_t> rows(size_t{w} * h * fi.bytes);
    check(dev()->pipe_tex_read(dev(), t.card, 0, 0, 0, 0, w, h, rows.data()), "%s: pipe_tex_read", what);
    uint32_t bad = 0;
    for (uint32_t y = 0; y < h; ++y)
        for (uint32_t x = 0; x < w; ++x) {
            const uint8_t *c = &rows[(size_t{y} * w + x) * fi.bytes], *r = &g_ref[t.ref.mem.vram + uint64_t{y} * pitch + uint64_t{x} * fi.bytes];
            for (uint32_t k = 0; k < fi.comps; ++k) {
                double tol;
                const double a = component(t.card.fmt, c, k, tol), b = component(t.card.fmt, r, k, tol);
                const double lim = fi.kind == P::kFloat ? tol * std::max(1.0, std::fabs(b)) : tol + 1e-9;
                if (!(std::fabs(a - b) <= lim)) {
                    if (bad++ == allowed) printf("  %s (%u,%u) component %u: card %g, software %g\n", what, x, y, k, a, b);
                    break;
                }
            }
            ++g_pixels;
        }
    check(bad <= allowed, "%s: %u texels differ (%u allowed)", what, bad, allowed);
}

// Multisampled colour and depth: coverage and depth at the sample locations, sample masks, alpha to coverage and
// to one, clears, resolves into linear and tiled targets, occlusion counts of samples. Flat colours: the software
// shades each sample at its location, the card once per pixel
void case_msaa() {
    const std::string base = g_where;
    const char* fs_flat = "#version 130\nflat in vec4 v; out vec4 c;\nvoid main() { c = v; }\n";
    const char* vs_flat = "#version 130\nin vec4 pos; in vec4 col; flat out vec4 v;\nvoid main() { v = col; gl_Position = pos; }\n";
    for (const uint32_t ns : {2u, 4u, 8u})
        for (uint32_t variant = 0; variant < 8; ++variant) {
            char name[64];
            snprintf(name, sizeof(name), ", msaa %ux variant %u", ns, variant);
            g_where = base + name;
            Prog pr;
            // 7: a depth output beside the alpha of alpha to coverage in the Z export
            if (!program(pr, vs_flat, variant == 7 ? "#version 130\nflat in vec4 v; out vec4 c;\nvoid main() { c = v; gl_FragDepth = v.g * 0.5 + 0.2; }\n" : fs_flat))
                return;
            Scene sc(variant == 3 ? 150 : 64, variant == 3 ? 37 : 48); // 3: padded beyond its macro tiles
            sc.prog = &pr;
            const PipeFmt fmt = variant == 4 ? PipeFmt::kR16G16B16A16Float : PipeFmt::kR8G8B8A8Unorm;
            const MsSurf ms = ms_target(fmt, sc.w, sc.h, ns);
            sc.st.color[0] = ms.card, sc.ref_color[0] = ms.ref, sc.st.ncolor = 1;
            sc.st.rs.flags |= variant == 5 ? 0u : abi::kPipeRsMultisample; // 5: every sample follows the pixel centre
            Zs z;
            const PipeFmt zf = variant == 1 ? PipeFmt::kZ24UnormS8Uint : variant == 3 ? PipeFmt::kZ16Unorm : PipeFmt::kZ32FloatS8X24Uint;
            if (variant == 1 || variant == 3 || variant == 5 || variant == 7) {
                const MsSurf d = ms_target(zf, sc.w, sc.h, ns);
                z.card = d.card, z.ref = d.ref;
                sc.zs = &z;
                sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
            }
            std::vector<float> pos;
            std::vector<uint32_t> col;
            // 3: Z16 depths constant per triangle (the strip's all alike) at whole steps: the model and the software
            // pipe interpolate and round sample depths differently, which decides near ties of a 16-bit test
            float zk = 0;
            for (uint32_t k = 0; k < 3 * 24; ++k) {
                if (variant == 3 && k % 3 == 0 && k <= 3 * 12) zk = 2.0f * static_cast<float>(rnd() % 56000 + 4000) / 65535.0f - 1.0f;
                pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), variant == 3 ? zk : frand(-0.9f, 0.9f), 1.0f});
                col.push_back(rnd() | (variant == 2 || variant == 4 || variant >= 6 ? 0u : 0xff000000u));
            }
            // 4: sources exact at the 12 mantissa bits the CB blends without BLEND_FLOAT32 (R6xx registers
            // CB_COLOR*_INFO), sums exact in half floats; the software pipe blends at 32 bits
            std::vector<float> colf;
            for (uint32_t c : col)
                for (int k = 0; k < 4; ++k) colf.push_back(static_cast<float>(c >> (8 * k) & 63) / 64.0f);
            sc.vbuf(0, buf(pos), 16);
            if (variant == 4) sc.vbuf(1, buf(colf), 16);
            else sc.vbuf(1, buf(col), 4);
            sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float);
            sc.attrib("col", 1, variant == 4 ? PipeFmt::kR32G32B32A32Float : PipeFmt::kR8G8B8A8Unorm);
            sc.clear(abi::kPipeClearColor | (sc.zs ? abi::kPipeClearDepth | abi::kPipeClearStencil : 0u), {0.125f, 0.25f, 0.75f, 1}, 1.0f, 0);
            if (variant == 2) sc.st.ms.alpha_to_coverage = true;
            if (variant >= 6) sc.st.ms.alpha_to_coverage = sc.st.ms.alpha_to_one = true; // coverage of the alpha before one
            if (variant == 3) {
                sc.st.scissor_en = true, sc.st.scissor = {3, 5, 41, 33}, sc.st.ms.mask = 0x5b; // sample 0 in: the depth resolve reads it
            }
            if (variant == 1 || variant == 5 || variant == 7) { // layers counted, a constant reference
                sc.st.ds.stencil = true;
                sc.st.ds.front = sc.st.ds.back = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep,
                                                  variant == 1 ? abi::PipeStencilOp::kIncrWrap : abi::PipeStencilOp::kReplace,
                                                  variant == 1 ? uint8_t{0} : uint8_t{0xa5}, 0xff, 0xff};
            }
            if (variant == 4) {
                sc.st.blend[0].enable = true;
                sc.st.blend[0].src_rgb = sc.st.blend[0].dst_rgb = abi::PipeBlendFactor::kOne; // additive; alpha 1 from alpha_to_one
                sc.st.blend[0].src_a = abi::PipeBlendFactor::kSrcAlpha, sc.st.blend[0].dst_a = abi::PipeBlendFactor::kZero;
                sc.st.ms.alpha_to_one = true;
            }
            P::Query* q = nullptr;
            uint64_t want = 0;
            if (variant == 1) {
                q = dev()->pipe_query_create(dev(), abi::PipeQueryType::kSamplesPassed, 0);
                if (!check(q, "occlusion query declined") || !check(dev()->pipe_query_begin(dev(), q), "query begin")) return;
                sc.st.count_samples = true;
            }
            sc.draw(PipePrim::kTriangles, 3 * 12, 0, 1, false, 0, 0, nullptr, q ? &want : nullptr);
            sc.draw(PipePrim::kTriangleStrip, 3 * 12, 3 * 12, 1, false, 0, 0, nullptr, q ? &want : nullptr);
            if (q) {
                sc.st.count_samples = false;
                check(dev()->pipe_query_end(dev(), q), "query end");
                uint64_t got = ~0ull;
                check(dev()->pipe_query_result(dev(), q, true, got) == fb::QueryState::kReady, "query result");
                check(got == want && want > 0, "samples passed %lu, software %lu", static_cast<unsigned long>(got),
                      static_cast<unsigned long>(want));
                dev()->pipe_query_destroy(dev(), q);
            }
            if (sc.zs) { // sample 0 of depth and stencil into a single-sampled depth buffer
                const Zs r = depth_target(zf, sc.w, sc.h);
                const bool st = zf != PipeFmt::kZ16Unorm;
                P::Blit zb;
                zb.dst[2] = zb.src[2] = static_cast<int32_t>(sc.w), zb.dst[3] = zb.src[3] = static_cast<int32_t>(sc.h);
                zb.clip = {2, 1, sc.w - 4, sc.h - 3}, zb.mask = abi::kPipeBlitDepth | (st ? abi::kPipeBlitStencil : 0u);
                dev()->pipe_reason = nullptr;
                check(dev()->pipe_blit_region(dev(), r.card, z.card, zb), "depth resolve declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
                check(gpu::sw::sw_pipe_blit_region(g_ref.data(), g_ref.size(), r.ref, z.ref, zb), "software depth resolve");
                finish();
                P::Texture zt;
                fb::r600::zs_texture(r.card, zt);
                const uint32_t zb_bytes = P::fmt_info(zf).bytes;
                std::vector<uint8_t> rows(size_t{sc.w} * sc.h * zb_bytes);
                check(dev()->pipe_tex_read(dev(), zt, 0, 0, 0, 0, sc.w, sc.h, rows.data()), "resolved depth readback");
                uint32_t bad = 0, marked = 0;
                for (uint32_t i = 0; i < sc.w * sc.h; ++i) {
                    uint32_t c[2] = {}, f[2] = {};
                    memcpy(c, &rows[size_t{i} * zb_bytes], zb_bytes), memcpy(f, &g_ref[r.ref.mem.vram + uint64_t{i} * zb_bytes], zb_bytes);
                    bool same;
                    if (zf == PipeFmt::kZ32FloatS8X24Uint) {
                        float a, e;
                        memcpy(&a, &c[0], 4), memcpy(&e, &f[0], 4);
                        same = std::fabs(a - e) <= 1.0f / 4096 && (c[1] & 0xff) == (f[1] & 0xff);
                        marked += (f[1] & 0xff) != 0;
                    } else {
                        const uint32_t zmax = zf == PipeFmt::kZ16Unorm ? 0xffffu : 0xffffffu;
                        const int64_t dz = int64_t(c[0] & zmax) - int64_t(f[0] & zmax);
                        same = dz <= int64_t(zmax >> 12) && dz >= -int64_t(zmax >> 12) && (!st || c[0] >> 24 == f[0] >> 24);
                        marked += st && f[0] >> 24;
                    }
                    bad += !same;
                }
                check(bad <= 12, "resolved depth and stencil: %u words differ", bad);
                // exact against the card's own sample 0 inside the clip; the drawn depths differ in rounding
                fb::r600::Depth md;
                check(fb::r600::depth_image(reinterpret_cast<fb::R600Dev*>(dev()), z.card, md), "multisampled depth layout");
                uint32_t other = 0;
                for (uint32_t y = 1; y < sc.h - 2; ++y)
                    for (uint32_t x = 2; x < sc.w - 2; ++x)
                        other += memcmp(&rows[(size_t{y} * sc.w + x) * zb_bytes],
                                        g_emu.tiled_at(md.img.off, md.img.pitch, md.img.rows, zb_bytes * ns, 1, x, y), zb_bytes) != 0;
                check(!other, "resolved depth and stencil: %u words other than the card's sample 0", other);
                if (st) check(marked > 0, "resolved stencil: nothing marked");
            }
            // resolves: in place into a linear target, at an offset, into a tiled texture
            const uint32_t bpe = P::fmt_info(fmt).bytes;
            Scene out(sc.w, sc.h);
            out.color(0, fmt);
            P::Blit b;
            b.dst[2] = b.src[2] = static_cast<int32_t>(sc.w), b.dst[3] = b.src[3] = static_cast<int32_t>(sc.h);
            b.clip = {0, 0, sc.w, sc.h};
            for (uint32_t pass = 0; pass < 2; ++pass) {
                if (pass) b.dst[0] = 5, b.dst[1] = 3, b.dst[2] = 37, b.dst[3] = 29, b.src[0] = 9, b.src[1] = 1, b.src[2] = 41, b.src[3] = 27;
                dev()->pipe_reason = nullptr;
                check(dev()->pipe_blit_region && dev()->pipe_blit_region(dev(), out.st.color[0], ms.card, b), "resolve declined: %s",
                      dev()->pipe_reason ? dev()->pipe_reason : "-");
                check(gpu::sw::sw_pipe_blit_region(g_ref.data(), g_ref.size(), out.st.color[0], ms.ref, b), "software resolve");
            }
            compare(out, "msaa resolve");
            Tex t = texture(fmt, abi::PipeTexTarget::k2D, sc.w, sc.h, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
                memset(o, 0, bpe);
            });
            const LevelSurf l = level_surf(t, 0, 0, fmt);
            b.dst[0] = b.src[0] = 0, b.dst[1] = b.src[1] = 0;
            b.dst[2] = b.src[2] = static_cast<int32_t>(sc.w), b.dst[3] = b.src[3] = static_cast<int32_t>(sc.h);
            b.clip = {2, 1, sc.w - 4, sc.h - 3};
            check(dev()->pipe_blit_region(dev(), l.card, ms.card, b), "tiled resolve declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
            check(gpu::sw::sw_pipe_blit_region(g_ref.data(), g_ref.size(), l.ref, ms.ref, b), "software resolve");
            near_texels(t, "msaa tiled resolve", 0);
        }
    g_where = base;
}

// Storage of a multisampled texture: the card's in its layout, the reference a plane per layer and sample; the
// surfaces of one layer
struct MsTex {
    Tex t;
    P::Surface card, ref;
};
MsTex ms_tex(PipeFmt fmt, uint32_t w, uint32_t h, uint32_t layers, uint32_t layer, uint32_t ns) {
    MsTex m;
    P::Texture& c = m.t.card;
    c.fmt = fmt, c.target = layers > 1 ? abi::PipeTexTarget::k2DArray : abi::PipeTexTarget::k2D;
    c.width = w, c.height = h, c.depth = layers, c.samples = ns, c.driver_layout = true;
    const uint64_t bytes = dev()->pipe_tex_size(dev(), c);
    if (!check(bytes != 0, "multisampled texture size")) return m;
    c.mem = {alloc(bytes, dev()->pipe_tex_align(dev(), c)), bytes};
    const uint32_t bpe = P::fmt_info(fmt).bytes;
    const uint64_t plane = uint64_t{w} * h * bpe;
    m.t.ref = c, m.t.ref.driver_layout = false, m.t.ref.mem = {alloc(plane * ns * layers), plane * ns * layers};
    m.card.fmt = m.ref.fmt = fmt, m.card.width = m.ref.width = w, m.card.height = m.ref.height = h;
    m.card.samples = m.ref.samples = ns;
    m.card.tex_width = w, m.card.tex_height = h, m.card.depth = layers, m.card.layer = layer, m.card.target = c.target;
    m.card.mem = c.mem;
    m.ref.pitch = w * bpe, m.ref.sample_stride = plane;
    m.ref.mem = {m.t.ref.mem.vram + plane * ns * layer, plane * ns};
    m.t.card.target = m.t.ref.target = layers > 1 ? abi::PipeTexTarget::k2DMSArray : abi::PipeTexTarget::k2DMS;
    return m;
}

// Multisampled layered colour and depth targets, which the driver draws a layer per pass: every sample of every
// layer, primitives generated and samples passed counted once; clears per layer
void case_layers_ms() {
    const std::string base = g_where;
    const uint32_t w = 40, h = 24, layers = 3, ns = 4;
    Prog pr;
    if (!program(pr, kVsGs, "#version 150\nflat in vec4 v; out vec4 c;\nvoid main() { c = v; }\n",
                 "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 12) out;\n"
                 "in vec4 vc[]; flat out vec4 v; uniform int n;\n"
                 "void main() { for (int l = 0; l < n; ++l) { for (int i = 0; i < 3; ++i) {\n"
                 "  v = vc[(2 + l) % 3]; gl_Layer = l;\n"
                 "  gl_Position = gl_in[i].gl_Position + vec4(0.12 * float(l), 0.05 * float(l), 0.2 * float(l) - 0.3, 0.0); EmitVertex(); }\n"
                 "  EndPrimitive(); } }\n"))
        return;
    const MsTex col = ms_tex(PipeFmt::kR8G8B8A8Unorm, w, h, layers, 0, ns);
    const MsTex dep = ms_tex(PipeFmt::kZ24UnormS8Uint, w, h, layers, 0, ns);
    if (!col.t.card.mem.size || !dep.t.card.mem.size) return;
    auto layered = [&](const MsTex& m, P::Surface& card, P::Surface& ref) {
        card = m.card, ref = m.ref;
        card.layer = 0, card.layers = layers;
        ref.layers = layers, ref.layer_stride = ref.sample_stride * ns, ref.mem = m.t.ref.mem;
    };
    g_where = base + ", multisampled layers";
    Scene sc(w, h);
    sc.prog = &pr;
    layered(col, sc.st.color[0], sc.ref_color[0]), sc.st.ncolor = 1;
    Zs z;
    layered(dep, z.card, z.ref);
    sc.zs = &z;
    sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
    sc.st.rs.flags |= abi::kPipeRsMultisample;
    std::vector<float> pos;
    std::vector<uint32_t> cl;
    for (uint32_t k = 0; k < 3 * 10; ++k) {
        pos.insert(pos.end(), {frand(-1.2f, 1.0f), frand(-1.2f, 1.1f), frand(-0.6f, 0.6f), 1.0f});
        cl.push_back(rnd() | 0xff000000u);
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(cl), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth, {0.125f, 0.25f, 0.75f, 1}, 1.0f);
    set_i(pr, "n", {static_cast<int32_t>(layers)});
    P::Query* q[2] = {dev()->pipe_query_create(dev(), abi::PipeQueryType::kPrimsGenerated, 0),
                      dev()->pipe_query_create(dev(), abi::PipeQueryType::kSamplesPassed, 0)};
    if (!check(q[0] && q[1], "queries declined")) return;
    for (P::Query* x : q) check(dev()->pipe_query_begin(dev(), x), "query begin");
    sc.st.count_prims = sc.st.count_samples = true;
    P::PrimCount pc;
    uint64_t samples = 0;
    sc.draw(PipePrim::kTriangles, 3 * 10, 0, 1, false, 0, 0, &pc, &samples);
    sc.st.count_prims = sc.st.count_samples = false;
    for (P::Query* x : q) check(dev()->pipe_query_end(dev(), x), "query end");
    uint64_t got[2] = {~0ull, ~0ull};
    for (uint32_t i = 0; i < 2; ++i) check(dev()->pipe_query_result(dev(), q[i], true, got[i]) == fb::QueryState::kReady, "query result");
    check(got[0] == pc.stream[0].generated && got[1] == samples && samples > 0,
          "primitives generated %lu, samples passed %lu; software %lu, %lu", static_cast<unsigned long>(got[0]),
          static_cast<unsigned long>(got[1]), static_cast<unsigned long>(pc.stream[0].generated), static_cast<unsigned long>(samples));
    for (P::Query* x : q) dev()->pipe_query_destroy(dev(), x);
    // every sample of every layer: the one of (x + y + k) % ns at each pixel
    char fs[512];
    snprintf(fs, sizeof fs,
             "#version 150\nout vec4 c; uniform sampler2DMSArray s; uniform int k, l;\n"
             "void main() { ivec2 p = ivec2(gl_FragCoord.xy); c = texelFetch(s, ivec3(p, l), (p.x + p.y + k) %% %u); }\n", ns);
    Prog rd;
    if (!program(rd, "#version 150\nin vec2 pos;\nvoid main() { gl_Position = vec4(pos, 0.0, 1.0); }\n", fs, nullptr, 150)) return;
    for (uint32_t l = 0; l < layers; ++l)
        for (uint32_t k = 0; k < ns; ++k) {
            g_where = base + ", multisampled layer " + std::to_string(l) + " sample offset " + std::to_string(k);
            Scene out(w, h);
            out.prog = &rd;
            out.color(0, PipeFmt::kR32G32B32A32Float);
            out.vbuf(0, buf(std::vector<float>{-1, -1, 1, -1, -1, 1, 1, -1, 1, 1, -1, 1}), 8);
            out.attrib("pos", 0, PipeFmt::kR32G32Float);
            P::Sampler smp;
            smp.min = smp.mag = abi::PipeFilter::kNearest, smp.mip = abi::PipeMipFilter::kNone;
            out.sampler("s", col.t, smp);
            set_i(rd, "k", {static_cast<int32_t>(k)}), set_i(rd, "l", {static_cast<int32_t>(l)});
            out.clear(abi::kPipeClearColor);
            out.draw(PipePrim::kTriangles, 6);
            compare(out, "multisampled layers", 0);
        }
    g_where = base;
}

// A blit of all of src into dst, by the driver and the software pipe
void blit_all(const P::Surface& dst, const P::Surface& dst_ref, const P::Surface& src, const P::Surface& src_ref, uint32_t mask,
              const char* what) {
    P::Blit b;
    b.dst[2] = b.src[2] = static_cast<int32_t>(dst.width), b.dst[3] = b.src[3] = static_cast<int32_t>(dst.height);
    b.clip = {0, 0, dst.width, dst.height}, b.mask = mask;
    dev()->pipe_reason = nullptr;
    check(dev()->pipe_blit_region(dev(), dst, src, b), "%s declined: %s", what, dev()->pipe_reason ? dev()->pipe_reason : "-");
    check(gpu::sw::sw_pipe_blit_region(g_ref.data(), g_ref.size(), dst_ref, src_ref, b), "software %s", what);
}

// Multisampled textures (GL_ARB_texture_multisample): colour, integers and depth drawn with MSAA, then every sample
// read by texelFetch, textureSize; a layer of an array; copies into multisampled textures, integer resolves. Colour
// needs SPECIAL_EXPAND_SAMPLES before the reads
void case_tex_ms() {
    const std::string base = g_where;
    for (const uint32_t ns : {2u, 4u, 8u})
        for (uint32_t variant = 0; variant < 5; ++variant) {
            g_where = base + ", multisample texture " + std::to_string(ns) + "x variant " + std::to_string(variant);
            const uint32_t w = 40, h = 24, layers = variant == 3 ? 3 : 1, layer = variant == 3 ? 2 : 0;
            const bool depth = variant == 2, ints = variant == 4;
            const PipeFmt fmt = variant == 1 ? PipeFmt::kR16G16B16A16Float : depth ? PipeFmt::kZ24UnormS8Uint
                                : ints   ? PipeFmt::kR8G8B8A8Uint : PipeFmt::kR8G8B8A8Unorm;
            const MsTex a = ms_tex(fmt, w, h, layers, layer, ns);
            if (!a.t.card.mem.size) return;
            {
                // flat colours: the CB stores one per covered sample, wherever the interpolation takes place
                Prog pr;
                if (!program(pr, "#version 130\nin vec4 pos; in vec4 col; flat out vec4 v;\nvoid main() { v = col; gl_Position = pos; }\n",
                             ints ? "#version 130\nflat in vec4 v; out uvec4 c;\nvoid main() { c = uvec4(v * 255.0 + 0.5); }\n"
                                  : "#version 130\nflat in vec4 v; out vec4 c;\nvoid main() { c = v; }\n"))
                    return;
                Scene sc(w, h);
                sc.prog = &pr;
                Zs z;
                if (depth) {
                    const MsSurf col = ms_target(PipeFmt::kR8G8B8A8Unorm, w, h, ns);
                    z.card = a.card, z.ref = a.ref;
                    sc.zs = &z;
                    sc.st.color[0] = col.card, sc.ref_color[0] = col.ref, sc.st.ncolor = 1;
                    sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
                } else {
                    sc.st.color[0] = a.card, sc.ref_color[0] = a.ref, sc.st.ncolor = 1;
                }
                sc.st.rs.flags |= abi::kPipeRsMultisample;
                std::vector<float> pos;
                std::vector<uint32_t> cl;
                for (uint32_t k = 0; k < 3 * 16; ++k) {
                    pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), frand(-0.9f, 0.9f), 1.0f});
                    cl.push_back(rnd() | 0xff000000u);
                }
                sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(cl), 4);
                sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
                const uint32_t bits[4] = {3, 70, 200, 255};
                sc.clear(abi::kPipeClearColor | (depth ? abi::kPipeClearDepth : 0u), {0.125f, 0.25f, 0.75f, 1}, 1.0f, 0, ints ? bits : nullptr);
                sc.draw(PipePrim::kTriangles, 3 * 16);
            }
            // every sample: the one of (x + y) % ns at each pixel, then the others by a uniform
            auto fetch_all = [&](const Tex& t, const char* what) {
                const bool arr = t.card.target == abi::PipeTexTarget::k2DMSArray;
                char fs[640];
                snprintf(fs, sizeof fs,
                         "#version 140\n#extension GL_ARB_texture_multisample : require\nout vec4 c; uniform %ssampler2DMS%s s; uniform int k;\n"
                         "void main() { ivec2 p = ivec2(gl_FragCoord.xy); int i = (p.x + p.y + k) %% %u;\n"
                         "  c = vec4(texelFetch(s, %s, i)) * %s + (textureSize(s).xy == ivec2(%u, %u) ? vec4(0.0) : vec4(1e6)); }\n",
                         ints ? "u" : "", arr ? "Array" : "", ns, arr ? "ivec3(p, 2)" : "p", ints ? "(1.0 / 255.0)" : "1.0", w, h);
                Prog pr;
                if (!program(pr, "#version 140\nin vec2 pos;\nvoid main() { gl_Position = vec4(pos, 0.0, 1.0); }\n", fs)) return;
                for (uint32_t k = 0; k < 2; ++k) {
                    Scene sc(w, h);
                    sc.prog = &pr;
                    sc.color(0, PipeFmt::kR32G32B32A32Float);
                    sc.vbuf(0, buf(std::vector<float>{-1, -1, 1, -1, -1, 1, 1, -1, 1, 1, -1, 1}), 8);
                    sc.attrib("pos", 0, PipeFmt::kR32G32Float);
                    P::Sampler s;
                    s.min = s.mag = abi::PipeFilter::kNearest, s.mip = abi::PipeMipFilter::kNone;
                    sc.sampler("s", t, s);
                    set_i(pr, "k", {static_cast<int32_t>(k * (ns / 2 + 1))});
                    sc.clear(abi::kPipeClearColor);
                    sc.draw(PipePrim::kTriangles, 6);
                    compare(sc, what, 0);
                }
            };
            if (layers > 1) {
                fetch_all(a.t, "multisample texture");
                continue;
            }
            // before the reads, which expand: sample by sample into another multisampled texture, integer resolves
            const MsTex b = ms_tex(fmt, w, h, 1, 0, ns);
            blit_all(b.card, b.ref, a.card, a.ref, depth ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor, "multisampled copy");
            if (ints) { // integers resolve to sample 0
                Scene out(w, h);
                out.color(0, fmt);
                blit_all(out.st.color[0], out.st.color[0], a.card, a.ref, abi::kPipeBlitColor, "integer resolve");
                compare(out, "integer resolve", 0);
            }
            fetch_all(a.t, "multisample texture");
            fetch_all(b.t, "multisampled copy");
            if (depth) continue;
            // single-sampled into every sample
            Tex src = texture(fmt, abi::PipeTexTarget::k2D, w, h, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
                const uint32_t v = rnd();
                memcpy(o, &v, 4);
                if (variant == 1) memcpy(o + 4, &v, 4), o[1] &= 0x3b, o[3] &= 0x3b, o[5] &= 0x3b, o[7] &= 0x3b; // finite halves
            });
            const LevelSurf l = level_surf(src, 0, 0, fmt);
            blit_all(b.card, b.ref, l.card, l.ref, abi::kPipeBlitColor, "copy into samples");
            fetch_all(b.t, "copy into samples");
        }
    g_where = base;
}

// Integer and wide float targets: their clears and integer fragment outputs
void case_targets() {
    g_where += ", integer targets";
    Prog pr;
    if (!program(pr, "#version 130\nin vec4 pos; in ivec4 col; flat out ivec4 v;\nvoid main() { v = col; gl_Position = pos; }\n",
                 "#version 130\nflat in ivec4 v; out ivec4 c;\nvoid main() { c = v * 3 - 100; }\n"))
        return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kR32G32B32A32Sint);
    std::vector<float> pos;
    std::vector<int32_t> col;
    for (uint32_t k = 0; k < 3 * 6; ++k) {
        pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), 0, 1});
        for (int c = 0; c < 4; ++c) col.push_back(static_cast<int32_t>(rnd()) >> 4);
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 16);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR32G32B32A32Sint);
    const uint32_t bits[4] = {7, 0xfffffff0u, 123456, 0x80000000u};
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 0}, 1, 0, bits);
    sc.draw(PipePrim::kTriangles, 3 * 6);
    compare(sc, "integer targets", 6);
    // the 2 and 1 component and the packed integer formats, in range: GL leaves out of range values undefined
    const std::string base = g_where;
    for (const PipeFmt f : {PipeFmt::kR8Uint, PipeFmt::kR8G8Sint, PipeFmt::kR10G10B10A2Uint}) {
        g_where = base + " " + std::to_string(static_cast<uint32_t>(f));
        Prog pu;
        const bool sgn = f == PipeFmt::kR8G8Sint;
        if (!program(pu, "#version 130\nin vec4 pos; in ivec4 col; flat out ivec4 v;\nvoid main() { v = col; gl_Position = pos; }\n",
                     sgn ? "#version 130\nflat in ivec4 v; out ivec4 c;\nvoid main() { c = (v & 255) - 128; }\n"
                         : "#version 130\nflat in ivec4 v; out uvec4 c;\nvoid main() { c = uvec4(v) & uvec4(255u, 1023u, 1023u, 3u); }\n"))
            return;
        Scene su;
        su.prog = &pu;
        su.color(0, f);
        su.vbuf(0, buf(pos), 16), su.vbuf(1, buf(col), 16);
        su.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), su.attrib("col", 1, PipeFmt::kR32G32B32A32Sint);
        const uint32_t ubits[4] = {3, 2, 1, 1};
        su.clear(abi::kPipeClearColor, {0, 0, 0, 0}, 1, 0, ubits);
        su.draw(PipePrim::kTriangles, 3 * 6);
        compare(su, "small integer targets", 6);
    }
    g_where = base;
}

} // namespace

// R600_CAPS_OUT=file: PipeCaps, the PipeFmt count and the caps of each format of the card (gl_glsl_test caps)
static int dump_caps(const char* path, CardKind k) {
    if (!open_card(k)) return 1;
    abi::PipeCaps caps{};
    dev()->pipe_caps(dev(), caps);
    FILE* f = fopen(path, "wb");
    if (!f) return 1;
    const uint32_t n = static_cast<uint32_t>(abi::PipeFmt::kCount);
    fwrite(&caps, sizeof(caps), 1, f), fwrite(&n, 4, 1, f);
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t fc = dev()->pipe_fmt_caps ? dev()->pipe_fmt_caps(dev(), static_cast<abi::PipeFmt>(i)) : 0u;
        fwrite(&fc, 4, 1, f);
    }
    return fclose(f) ? 1 : 0;
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    if (const char* out = getenv("R600_CAPS_OUT")) return dump_caps(out, argc > 1 && !strcmp(argv[1], "RV730") ? kRv730 : kRv670);
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 1;
    g_run_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_rng = static_cast<uint32_t>(g_run_seed);
    for (uint32_t round = 0; round < rounds; ++round)
        for (uint32_t k = 0; k < kCards; ++k) {
            if (!open_card(static_cast<CardKind>(k))) continue;
            abi::PipeCaps caps{};
            dev()->pipe_caps(dev(), caps);
            check(caps.level == static_cast<uint32_t>(abi::PipeLevel::kSm4), "level %u", caps.level);
            const std::string card = kCard[k].name;
            auto run = [&](const char* name, void (*f)()) {
                g_where = card;
                const CaseStream stream(card + ", " + name, round);
                f();
            };
#define run(f) run(#f + 5, f)
            run(case_triangles);
            run(case_attributes);
            run(case_attrib_value);
            run(case_indices);
            run(case_primitives);
            run(case_point_grid);
            run(case_line_params);
            run(case_line_stipple);
            run(case_edge_flags);
            run(case_line_smooth);
            run(case_point_smooth);
            run(case_poly_stipple);
            run(case_instancing);
            run(case_uniforms);
            run(case_textures);
            run(case_tex_buffers);
            run(case_mrt);
            run(case_blend);
            run(case_dual_source);
            run(case_formats);
            run(case_images);
            run(case_depth_stencil);
            run(case_unfilled_stencil);
            run(case_shadow);
            run(case_clipping);
            run(case_stream_out);
            run(case_occlusion);
            run(case_flow);
            run(case_registers);
            run(case_raster);
            run(case_targets);
            run(case_msaa);
            run(case_tex_ms);
            run(case_geometry);
            run(case_layers);
            run(case_layers_ms);
            run(case_prim_id);
            run(case_gs_stream_out);
            run(case_gs_limits);
#undef run
            // Scenes of the old single stream kept as cases of their own: the old stream's state at the case. xfail:
            // an expected failure, reported and not counted; passing fails (XPASS), the fix removes the mark
            static const struct {
                const char* card;
                void (*f)();
                const char* name;
                uint64_t seed;
                const char* xfail;
            } kPinned[] = {
                // a triangle clipped at W with depth clamp (vertex 3 at W -0.114): the software pipe's depths were
                // 2.5e-4 too high, the card's within 1.2e-5 of the exact value
                {"RV730", case_clipping, "clipping", 0x62e5d1a8, nullptr},
                // a line strip vertex snapped onto the centre of pixel (2,21) on the y-major segment's start edge
                {"RV730", case_prim_id, "line start on a pixel centre", 0x7fefb604bb81cdd, nullptr},
                // a line beyond the viewport 1e-4 pixels from a minor axis tie at column 32: clipped, not in the guard band
                {"RV730", case_prim_id, "line clipped at the viewport", 0x4a2de3bdd2036dc1, nullptr},
                // 8x Z24 stencil counts: a depth 0.459 steps above a whole one, a half step above it as fp32
                {"RV670", case_msaa, "unorm depth rounded from fp32", 0x1, nullptr},
            };
            for (const auto& p : kPinned) {
                // on a card of its own as a replay: the round's test buffers would not leave room for a case such as msaa
                if (card != p.card || !open_card(static_cast<CardKind>(k))) continue;
                const std::string where = card + ", pinned " + p.name;
                g_where = card;
                if (p.xfail) g_xfailed = 0;
                {
                    const CaseStream stream(where, round, &p.seed);
                    p.f();
                }
                if (!p.xfail) continue;
                const int x = g_xfailed;
                g_xfailed = -1, g_where = where;
                if (x) printf("XFAIL %s: %s (%d checks)\n", where.c_str(), p.xfail, x);
                else check(false, "XPASS: %s; remove the xfail mark", p.xfail);
            }
            g_where = card;
            finish();
            const auto& c = g_emu.count;
            printf("%s: %lu packets, %lu draws, %lu triangles, %lu lines, %lu points, %lu pixels\n", kCard[k].name,
                   static_cast<unsigned long>(c.packets), static_cast<unsigned long>(c.draws), static_cast<unsigned long>(c.triangles),
                   static_cast<unsigned long>(c.lines), static_cast<unsigned long>(c.points), static_cast<unsigned long>(c.pixels));
        }
    printf("%lu pixels compared\n", static_cast<unsigned long>(g_pixels));
    printf("R600 PIPE TEST %s (%d checks, %d failed)\n", g_failed ? "FAIL" : "PASS", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
