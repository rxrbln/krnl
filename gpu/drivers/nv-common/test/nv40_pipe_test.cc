// Host test of the NV30 / NV40 pipe layer (nv40_pipe.h): GLSL scenes drawn through the FbDev hooks on the method-level
// model (nv40_3d_model.h) and by the software pipe, compared pixel by pixel. Devices: an NV43 (nv-curie), an NV34, and
// one with the RSX traits (big-endian GPU and vertex fetch, push ring in the GART, no colour broadcast).
// nv40_pipe_test [rounds [seed [device]]]
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nvidia-tegra/test/host_alloc.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

#include "core/shader/glsl.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_pipe.h"
#include "drivers/nv-common/nv40_pipe.h"
#include "drivers/nv-common/test/nv40_3d_model.h"

namespace {

struct DevCfg {
    const char* name;
    bool curie, be, no_broadcast;
    uint32_t push_base, ring_words;
    bool push_in_gart;
};
const DevCfg kDevs[] = {
    {"nv43", true, false, false, 0, 16384, false},
    {"nv34", false, false, false, 0, 16384, false},
    {"rsx", true, true, true, 0x0d008000, 8192, true},
};

constexpr uint32_t kVram = 16u << 20, kGart = 1u << 20;
constexpr uint32_t kBufEnd = 12u << 20, kFpArena = 13u << 20, kFpArenaBytes = 64u << 10, kPushOff = 15u << 20;
constexpr uint32_t kQueryArea = kFpArena + kFpArenaBytes, kQueryBytes = 4096, kDmaQuery = 0x71757279;
constexpr uint32_t kScratch = kQueryArea + kQueryBytes, kScratchEnd = kPushOff; // FbDev::vram_take for the driver

} // namespace

// The test device and its hooks, found by argument-dependent lookup (external linkage: not all are used)
namespace rig {

struct Dev {
    fb::FbDev base;
    fb::nv40::PipeCtx p3d;
    uint32_t put = 0, cur = 0, free = 0;
    bool dead = false;
    abi::IoRing* ring = nullptr;
    uint64_t fills = 0, blits = 0;
    fb::nv04::State2d s2d;
    const DevCfg* c = nullptr;
    nv40model::Model* m = nullptr;
    uint32_t get = 0;
    uint64_t clock = 0, fence = 0;
    std::string lock;
};
uint32_t mem_off(const Dev* d) { return d->c->push_in_gart ? 0x8000 : kPushOff; }
std::vector<uint8_t>& push_mem(Dev* d) { return d->c->push_in_gart ? d->m->gart : d->m->vram; }
uint32_t ring_get(Dev* d) { return d->get; }
void ring_put(Dev* d, uint32_t words) {
    d->put = words;
    if (!d->m->run(d->get, words, d->c->ring_words)) d->dead = true;
    d->get = words;
}
void ring_word(Dev* d, uint32_t v) { d->m->wr32(push_mem(d), mem_off(d) + 4ull * d->cur++, v, d->c->be); }
uint32_t ring_words(const Dev* d) { return d->c->ring_words - 1; }
uint32_t ring_base(const Dev* d) { return d->c->push_base; }
uint64_t now_us(Dev* d) { return d->clock += 1000; }
void sleep_ms(Dev*, uint32_t) {}
void lockup(Dev* d, const char* where) { d->dead = true, d->lock = where; }
uint64_t vram_usable(const Dev*) { return kBufEnd; }
bool curie(const Dev* d) { return d->c->curie; }
uint32_t obj_3d(const Dev*) { return 0x31337000; }
uint32_t dma_vram(const Dev*) { return 0xfeed0000; }
uint32_t dma_gart(const Dev*) { return 0xfeed0001; }
uint32_t dma_sem(const Dev*) { return 0x66626660; }
volatile uint8_t* vram_cpu(Dev* d, uint32_t off) { return d->m->vram.data() + off; }
void fp_arena(const Dev*, uint32_t& off, uint32_t& bytes) { off = kFpArena, bytes = kFpArenaBytes; }
bool gpu_big_endian(const Dev* d) { return d->c->be; }
bool vertex_fetch_be(const Dev* d) { return d->c->be; }
bool rt_r8_as_b8(const Dev* d) { return d->c->be; }
bool no_rt_broadcast(const Dev* d) { return d->c->no_broadcast; }
bool vp_psize_params(const Dev* d) { return d->c->be; } // the RSX
bool z16_reads_x16(const Dev* d) { return d->c->be; }
bool stipple_rsx(const Dev* d) { return d->c->be; }
bool identity_remap(const Dev* d) { return d->c->be; }
bool x16_unsigned(const Dev* d) { return d->c->be; }
bool query_area(const Dev*, uint32_t& dma, uint32_t& off, uint32_t& bytes) { return dma = kDmaQuery, off = kQueryArea, bytes = kQueryBytes, true; }

} // namespace rig

namespace {

namespace P = gpu::pipe;
namespace S = gpu::shader;
namespace G = gpu::shader::glsl;
namespace n = fb::nv40;
using abi::PipeFmt;
using abi::PipePrim;
using rig::Dev;

int g_checks, g_failed;
std::string g_where;
uint64_t g_pixels;

bool check(bool ok, const char* fmt, ...) {
    ++g_checks;
    if (ok) return true;
    if (++g_failed <= 60) {
        va_list ap;
        va_start(ap, fmt);
        std::printf("FAIL %s: ", g_where.c_str());
        std::vprintf(fmt, ap);
        std::printf("\n");
        va_end(ap);
    }
    return false;
}

// ---------------------------------------------------------------- the device

const DevCfg* g_cfg;
nv40model::Model* g_m;
Dev* g_dev;
std::vector<uint8_t> g_ref(kVram);
uint64_t g_next;

fb::FbDev* dev() { return &g_dev->base; }

uint64_t fence(fb::FbDev* b) { return ++reinterpret_cast<Dev*>(b)->fence; }
bool fence_passed(fb::FbDev* b, uint64_t t) {
    Dev* d = reinterpret_cast<Dev*>(b);
    fb::nv04::push_kick(d);
    return t <= d->fence; // the model runs each kick to its end
}
void wait_idle(fb::FbDev* b) { fb::nv04::push_kick(reinterpret_cast<Dev*>(b)); }
// gpu-srv's video memory for the driver: ranges below the push buffer, first fit
std::vector<std::pair<uint64_t, uint64_t>> g_scratch; // taken ranges by offset: start, bytes
bool vram_take(fb::FbDev*, uint64_t bytes, uint64_t align, uint64_t& off) {
    off = (kScratch + align - 1) & ~(align - 1);
    size_t i = 0;
    for (; i < g_scratch.size() && off + bytes > g_scratch[i].first; ++i)
        off = std::max(off, (g_scratch[i].first + g_scratch[i].second + align - 1) & ~(align - 1));
    if (off + bytes > kScratchEnd) return false;
    g_scratch.insert(g_scratch.begin() + ptrdiff_t(i), {off, bytes});
    return true;
}
void vram_give(fb::FbDev*, uint64_t off, uint64_t bytes) {
    for (size_t i = 0; i < g_scratch.size(); ++i)
        if (g_scratch[i].first == off && g_scratch[i].second == bytes) return void(g_scratch.erase(g_scratch.begin() + ptrdiff_t(i)));
    check(false, "vram_give of a range not taken");
}

void open_dev(const DevCfg& c) {
    delete g_dev;
    delete g_m;
    nv40model::Config mc;
    mc.curie = c.curie, mc.gpu_be = c.be, mc.vertex_fetch_be = c.be, mc.psize_params = c.be, mc.stipple_rsx = c.be, mc.depth_alias_faults = c.be, mc.identity_remap = c.be, mc.x16_unsigned = c.be, mc.depth_bounds = c.curie, mc.rt_change_kick = c.curie && !c.be;
    mc.obj_3d = 0x31337000, mc.dma_vram = 0xfeed0000, mc.dma_gart = 0xfeed0001, mc.dma_sem = 0x66626660;
    mc.dma_query = kDmaQuery, mc.query_base = kQueryArea, mc.query_bytes = kQueryBytes;
    mc.push_base = c.push_base, mc.push_in_gart = c.push_in_gart, mc.push_off = c.push_in_gart ? 0x8000 : kPushOff;
    g_m = new nv40model::Model(mc);
    g_m->vram.assign(kVram, 0), g_m->gart.assign(kGart, 0), g_m->sem.assign(4096, 0);
    g_dev = new Dev();
    Dev& d = *g_dev;
    d.c = g_cfg = &c, d.m = g_m;
    d.put = d.cur = d.get = fb::nv04::kPushSkips, d.free = ring_words(&d) - d.cur;
    d.base.hw_present = true, d.base.hw_fence = fence, d.base.hw_fence_passed = fence_passed, d.base.hw_wait_idle = wait_idle;
    d.base.vram_take = vram_take, d.base.vram_give = vram_give, g_scratch.clear();
    n::PipeHooks<Dev>::attach(d.base);
    g_next = 0;
    std::fill(g_ref.begin(), g_ref.end(), 0);
}

void finish() {
    fb::nv04::push_kick(g_dev);
    check(g_m->err.empty(), "model: %s", g_m->err.c_str());
    check(!g_dev->dead, "device lost: %s", g_dev->lock.c_str());
    g_m->err.clear(), g_dev->dead = false;
}

uint64_t alloc(uint64_t bytes, uint64_t align = 256) {
    const uint64_t at = (g_next + align - 1) & ~(align - 1);
    g_next = at + bytes;
    if (!check(g_next <= kBufEnd, "test memory full")) return 0;
    return at;
}
// Bytes at the same offset of the card's memory and the reference's; elem: bytes the GPU swaps when it reads big-endian
uint64_t buffer(const void* data, size_t bytes, uint32_t elem) {
    const uint64_t at = alloc(bytes);
    const uint8_t* s = static_cast<const uint8_t*>(data);
    std::memcpy(&g_ref[at], s, bytes);
    for (size_t i = 0; i < bytes; ++i) g_m->vram[at + i] = s[g_cfg->be ? (i / elem * elem + elem - 1 - i % elem) : i];
    return at;
}
template <class T> P::Mem buf(const std::vector<T>& v, uint32_t elem = sizeof(T)) {
    const size_t b = v.size() * sizeof(T);
    return {buffer(v.data(), b, elem), b};
}

uint32_t g_rng = 1;
uint32_t rnd() { return g_rng = g_rng * 1664525u + 1013904223u; }
float frand(float lo, float hi) { return lo + (hi - lo) * float(rnd() >> 8) / float(1u << 24); }
uint32_t fbits(float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}

// ---------------------------------------------------------------- textures and targets

struct Tex {
    P::Texture card, ref;
};
using TexelFn = std::function<void(uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint8_t* out)>;
Tex texture(PipeFmt fmt, abi::PipeTexTarget target, uint32_t w, uint32_t h, uint32_t depth, uint32_t levels, const TexelFn& fn,
            uint32_t use = 0) {
    Tex t;
    P::Texture& c = t.card;
    c.fmt = fmt, c.target = target, c.width = w, c.height = h, c.depth = depth, c.levels = levels, c.driver_layout = true, c.use = use;
    const uint64_t bytes = dev()->pipe_tex_size(dev(), c);
    check(bytes != 0, "pipe_tex_size of format %u target %u", unsigned(fmt), unsigned(target));
    c.mem = {alloc(bytes, dev()->pipe_tex_align(dev(), c)), bytes};
    t.ref = c;
    t.ref.driver_layout = false;
    const uint64_t rbytes = P::linear_size(fmt, target, w, h, depth, levels);
    t.ref.mem = {alloc(rbytes), rbytes};
    const uint32_t bpe = P::fmt_info(fmt).bytes, bs = P::fmt_info(fmt).compressed ? 4 : 1; // compressed: fn per 4x4 block
    const bool vol = target == abi::PipeTexTarget::k3D;
    for (uint32_t l = 0; l < levels; ++l) {
        const uint32_t lw = std::max(1u, w >> l), lh = std::max(1u, h >> l), ld = vol ? std::max(1u, depth >> l) : depth;
        const uint32_t bw = (lw + bs - 1) / bs, bh = (lh + bs - 1) / bs;
        std::vector<uint8_t> rows(size_t{bw} * bh * bpe);
        for (uint32_t z = 0; z < ld; ++z) {
            for (uint32_t y = 0; y < bh; ++y)
                for (uint32_t x = 0; x < bw; ++x) fn(l, z, x, y, &rows[(size_t{y} * bw + x) * bpe]);
            check(dev()->pipe_tex_write(dev(), c, l, z, 0, 0, lw, lh, rows.data()), "pipe_tex_write level %u layer %u", l, z);
            std::vector<uint8_t> back(rows.size());
            check(dev()->pipe_tex_read(dev(), c, l, z, 0, 0, lw, lh, back.data()) && back == rows, "pipe_tex_read level %u", l);
            const uint64_t at = t.ref.mem.vram + P::linear_offset(t.ref, l, z);
            const uint32_t pitch = P::linear_pitch(t.ref, l);
            for (uint32_t y = 0; y < bh; ++y) std::memcpy(&g_ref[at + uint64_t{y} * pitch], &rows[size_t{y} * bw * bpe], size_t{bw} * bpe);
        }
    }
    return t;
}
P::Surface target(PipeFmt fmt, uint32_t w, uint32_t h) {
    P::Surface s;
    const uint32_t bpe = P::fmt_info(fmt).bytes;
    s.fmt = fmt, s.width = w, s.height = h, s.pitch = (w * bpe + 63) & ~63u;
    s.mem = {alloc(uint64_t{s.pitch} * h), uint64_t{s.pitch} * h};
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
    z.card.driver_zs = true, z.card.mem = {alloc(bytes, dev()->pipe_zs_align(dev(), fmt, w, h, w * bpe)), bytes};
    std::fill_n(g_m->vram.begin() + int64_t(z.card.mem.vram), bytes, 0); // gpu-srv clears new depth BOs
    z.ref.pitch = w * bpe, z.ref.mem = {alloc(uint64_t{w} * bpe * h), uint64_t{w} * bpe * h};
    return z;
}

// ---------------------------------------------------------------- programs

struct Prog {
    G::Program p;
    P::Shader *cvs = nullptr, *cfs = nullptr, *svs = nullptr, *sfs = nullptr;
    std::vector<uint32_t> cb[2];
    bool ok = false;
    ~Prog() {
        if (cvs) dev()->pipe_shader_destroy(dev(), cvs);
        if (cfs) dev()->pipe_shader_destroy(dev(), cfs);
        if (svs) gpu::sw::sw_shader_destroy(svs);
        if (sfs) gpu::sw::sw_shader_destroy(sfs);
    }
};
bool program(Prog& pr, const char* vs, const char* fs) {
    G::Options opt;
    opt.max_version = 120, opt.texture_lod = true;
    opt.max_texture_coords = g_cfg->curie ? 10 : 8;
    G::Shader v, f;
    auto log = [](const auto& l) { return l.size() ? l.data() : "-"; };
    if (!check(G::compile(S::Stage::kVertex, vs, std::strlen(vs), opt, v), "GLSL vertex shader: %s", log(v.log)) ||
        !check(G::compile(S::Stage::kFragment, fs, std::strlen(fs), opt, f), "GLSL fragment shader: %s", log(f.log)) ||
        !check(G::link(v, f, nullptr, 0, pr.p), "GLSL link: %s", log(pr.p.log)))
        return false;
    for (uint32_t s = 0; s < 2; ++s) {
        pr.cb[s].assign(size_t{pr.p.uniform_vec4s[s]} * 4 + 4, 0);
        for (uint32_t i = 0; i < pr.p.defaults[s].size() && i < pr.cb[s].size(); ++i) pr.cb[s][i] = pr.p.defaults[s][i];
    }
    dev()->pipe_reason = nullptr;
    pr.cvs = dev()->pipe_shader_create(dev(), pr.p.vs);
    check(pr.cvs, "vertex shader declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
    pr.cfs = dev()->pipe_shader_create(dev(), pr.p.fs);
    check(pr.cfs, "fragment shader declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
    pr.svs = gpu::sw::sw_shader_create(pr.p.vs), pr.sfs = gpu::sw::sw_shader_create(pr.p.fs);
    return pr.ok = pr.cvs && pr.cfs && pr.svs && pr.sfs;
}
bool named(const G::Program& p, uint32_t name, const char* want) {
    const char* nm = p.str(name);
    const size_t l = std::strlen(want);
    return !std::strncmp(nm, want, l) && (nm[l] == 0 || nm[l] == '[');
}
// Words of a uniform: elements, columns, rows in that order
void set_uniform(Prog& pr, const char* name, const std::vector<uint32_t>& w) {
    for (const G::Uniform& u : pr.p.uniforms) {
        if (!named(pr.p, u.name, name) || u.block != G::kNoSlot) continue;
        for (uint32_t s = 0; s < 2; ++s) {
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
void set_f(Prog& pr, const char* name, std::initializer_list<float> v) {
    std::vector<uint32_t> w;
    for (float f : v) w.push_back(fbits(f));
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
    struct Bind {
        uint32_t unit;
        const Tex* tex;
        P::Sampler samp;
        uint8_t swizzle[4] = {0, 1, 2, 3};
    };
    std::vector<Bind> tex;
    P::Surface ref_color[P::kMaxTargets]; // the software pipe's target where it differs from the card's (driver layouts)
    bool ref_set[P::kMaxTargets] = {};
    uint32_t w, h;
    uint64_t ref_samples = 0; // the software pipe's count of draws with State::count_samples
    explicit Scene(uint32_t width = 64, uint32_t height = 48) : w(width), h(height) {
        st.vp = {0, 0, float(w), float(h), 0, 1};
    }
    void color(uint32_t i, PipeFmt f) {
        st.color[i] = target(f, w, h);
        st.ncolor = std::max(st.ncolor, i + 1);
    }
    // A level and layer of a texture as target: on the card in its driver layout as gpu-srv describes it, linear rows
    // of the reference for the software pipe
    void color_tex(uint32_t i, const Tex& t, uint32_t level, uint32_t layer) {
        P::Surface& c = st.color[i];
        c = {};
        c.fmt = t.card.fmt, c.width = std::max(1u, t.card.width >> level), c.height = std::max(1u, t.card.height >> level);
        c.target = t.card.target, c.level = level, c.layer = layer, c.mem = t.card.mem;
        c.tex_width = t.card.width, c.tex_height = t.card.height, c.depth = t.card.depth, c.levels = t.card.levels, c.use = t.card.use;
        P::Surface& r = ref_color[i];
        r = {};
        r.fmt = c.fmt, r.width = c.width, r.height = c.height, r.pitch = P::linear_pitch(t.ref, level);
        r.mem = {t.ref.mem.vram + P::linear_offset(t.ref, level, layer), uint64_t{r.pitch} * r.height};
        ref_set[i] = true, st.ncolor = std::max(st.ncolor, i + 1);
    }
    void attrib(const char* name, uint32_t slot, PipeFmt f, uint32_t offset = 0) {
        const int32_t loc = attrib_loc(*prog, name);
        if (loc < 0) return;
        P::Attrib& a = st.attrib[st.nattrib++];
        a.location = uint8_t(loc), a.slot = uint8_t(slot), a.fmt = f, a.offset = offset;
    }
    void vbuf(uint32_t slot, P::Mem m, uint32_t stride) { st.vb[slot] = {m, stride, 0, 0}; }
    void sampler(const char* name, const Tex& t, const P::Sampler& s, const uint8_t* swz = nullptr) {
        for (const G::Uniform& u : prog->p.uniforms) {
            if (!named(prog->p, u.name, name) || u.sampler == G::kNoSlot) continue;
            Bind b;
            b.unit = prog->p.samplers[u.sampler].unit[1], b.tex = &t, b.samp = s;
            if (swz) std::memcpy(b.swizzle, swz, 4);
            tex.push_back(b);
            return;
        }
        check(false, "no sampler %s", name);
    }
    void states(P::State& a, P::State& b) const {
        a = st, b = st;
        a.vs = prog->cvs, a.fs = prog->cfs, b.vs = prog->svs, b.fs = prog->sfs;
        a.vs_ir = b.vs_ir = &prog->p.vs, a.fs_ir = b.fs_ir = &prog->p.fs;
        for (uint32_t s = 0; s < 2; ++s) {
            P::CBuf c;
            c.cpu = reinterpret_cast<const uint8_t*>(prog->cb[s].data()), c.bytes = uint32_t(prog->cb[s].size() * 4);
            a.cb[s][0] = b.cb[s][0] = c;
        }
        for (const Bind& t : tex) {
            a.tex[1][t.unit] = {t.tex->card, t.samp};
            b.tex[1][t.unit] = {t.tex->ref, t.samp};
            std::memcpy(a.tex[1][t.unit].tex.swizzle, t.swizzle, 4);
            std::memcpy(b.tex[1][t.unit].tex.swizzle, t.swizzle, 4);
        }
        if (zs) a.zs = zs->card, b.zs = zs->ref;
        refs(b);
    }
    void refs(P::State& b) const {
        for (uint32_t i = 0; i < P::kMaxTargets; ++i)
            if (ref_set[i]) b.color[i] = ref_color[i];
    }
    void clear(uint32_t mask, std::initializer_list<float> c = {0, 0, 0, 0}, float depth = 1.0f, uint8_t stencil = 0, bool scissor = false,
               bool masks = false) {
        P::State a, b;
        if (prog) states(a, b);
        else {
            a = b = st;
            if (zs) a.zs = zs->card, b.zs = zs->ref;
            refs(b);
        }
        P::Clear cl;
        cl.mask = mask | (masks ? 0u : abi::kPipeClearNoMasks), cl.depth = depth, cl.stencil = stencil;
        uint32_t i = 0;
        for (float f : c) cl.color[i] = f, cl.color_bits[i] = fbits(f), ++i;
        a.scissor_en = b.scissor_en = scissor;
        dev()->pipe_reason = nullptr;
        check(dev()->pipe_clear(dev(), a, cl), "clear declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
        check(gpu::sw::sw_pipe_clear(g_ref.data(), g_ref.size(), b, cl), "software clear");
    }
    void draw(PipePrim prim, uint32_t count, uint32_t first = 0, bool indexed = false, int32_t base_vertex = 0) {
        P::Draw d;
        d.prim = prim, d.count = count, d.first = first, d.indexed = indexed, d.base_vertex = base_vertex;
        P::State a, b;
        states(a, b);
        dev()->pipe_reason = nullptr;
        const bool ok = dev()->pipe_draw_supported(dev(), a, d);
        const char* why = nullptr;
        n::DrawPlan p;
        if (!ok) n::plan_draw(g_dev, a, d, p, why); // pipe_decline keeps no reason
        if (!check(ok, "draw declined: %s", why ? why : "-")) return;
        d.supported = true;
        const bool drawn = dev()->pipe_draw(dev(), a, d); // before the reason: argument order is unspecified
        check(drawn, "draw failed: %s %s", dev()->pipe_reason ? dev()->pipe_reason : "-", g_m->err.c_str());
        d.supported = false;
        check(gpu::sw::sw_pipe_draw(g_ref.data(), g_ref.size(), b, d, b.count_samples ? &ref_samples : nullptr, nullptr), "software draw");
    }
};

// ---------------------------------------------------------------- comparison

bool g_float_exact = false; // float targets: FP32 exact, FP16 one ulp
uint32_t g_float_ulps = 0;  // float targets: FP32 within this many ulps (when not exact)
double g_float_abs = 0;     // float targets: FP32 within this absolute difference (when set)

// Component c of a pixel as a number, with the format's tolerance
double component(PipeFmt f, const uint8_t* p, uint32_t c, double& tol) {
    if (f == PipeFmt::kB5G6R5Unorm) {
        const uint32_t v = p[0] | p[1] << 8;
        if (c == 3) return tol = 0, 1.0;
        const uint32_t bits = c == 1 ? 6 : 5, sh = c == 0 ? 11 : c == 1 ? 5 : 0;
        tol = 1.5 / ((1 << bits) - 1);
        return double(v >> sh & ((1u << bits) - 1)) / ((1 << bits) - 1);
    }
    // floats: 2.5 / 255 as for unorm, relative beyond 1; the software pipe's 1/256 vertex grid moves thin triangles' gradients
    if (f == PipeFmt::kR16G16B16A16Float) {
        const double v = gpu::sw::h2f(uint16_t(p[2 * c] | p[2 * c + 1] << 8));
        if (g_float_exact) return tol = std::ldexp(1.0, std::max(v ? std::ilogb(v) : -14, -14) - 10), v;
        return tol = std::fmax(std::fabs(v), 1.0) * (2.5 / 255), v;
    }
    if (f == PipeFmt::kR32G32B32A32Float || f == PipeFmt::kR32Float) {
        if (f == PipeFmt::kR32Float && c) return tol = 0, c == 3 ? 1.0 : 0.0;
        uint32_t b = uint32_t(p[4 * c]) | uint32_t(p[4 * c + 1]) << 8 | uint32_t(p[4 * c + 2]) << 16 | uint32_t(p[4 * c + 3]) << 24;
        float v;
        std::memcpy(&v, &b, 4);
        if (g_float_abs > 0) return tol = g_float_abs, v;
        if (g_float_ulps) return tol = g_float_ulps * std::ldexp(1.0, std::max(v ? std::ilogb(v) : -126, -126) - 23), v;
        return tol = g_float_exact ? 0.0 : std::fmax(std::fabs(double(v)), 1.0) * (2.5 / 255), v;
    }
    const P::FmtInfo& fi = P::fmt_info(f);
    uint32_t at = c;
    if (fi.bgra && c < 3) at = 2 - c;
    tol = 2.5 / 255;
    return double(p[at]) / 255.0;
}
// The card's pixel in the reference's byte order: float formats element by element, the others as one word
void card_pixel(PipeFmt f, uint64_t at, uint8_t* out) {
    const uint32_t bpe = P::fmt_info(f).bytes;
    const uint32_t elem = f == PipeFmt::kR16G16B16A16Float ? 2 : f == PipeFmt::kR32G32B32A32Float ? 4 : bpe;
    for (uint32_t i = 0; i < bpe; ++i) out[i] = g_m->vram[at + (g_cfg->be ? i / elem * elem + elem - 1 - i % elem : i)];
}
void compare(const Scene& sc, const char* what, uint32_t allowed = 0, double tol_scale = 1.0) {
    finish();
    for (uint32_t t = 0; t < sc.st.ncolor; ++t) {
        const P::Surface& s = sc.st.color[t];
        const P::FmtInfo& fi = P::fmt_info(s.fmt);
        uint32_t bad = 0, shown = 0, changed = 0;
        for (uint32_t y = 0; y < s.height; ++y)
            for (uint32_t x = 0; x < s.width; ++x) {
                const uint64_t at = s.mem.vram + uint64_t{y} * s.pitch + uint64_t{x} * fi.bytes;
                uint8_t c[16];
                card_pixel(s.fmt, at, c);
                const uint8_t* r = &g_ref[at];
                bool same = true;
                const uint32_t comps = s.fmt == PipeFmt::kB5G6R5Unorm ? 3 : fi.comps;
                for (uint32_t k = 0; k < comps; ++k) {
                    double tol;
                    const double a = component(s.fmt, c, k, tol), b = component(s.fmt, r, k, tol);
                    if (!(a == b || std::fabs(a - b) <= tol * tol_scale + 1e-9)) same = false;
                }
                if (std::memcmp(r, &g_ref[s.mem.vram], fi.bytes)) ++changed;
                ++g_pixels;
                if (same) continue;
                if ((++bad > allowed || std::getenv("NV3D_SHOW")) && shown++ < (std::getenv("NV3D_SHOW") ? 200u : 4u)) {
                    std::string cs, rs;
                    for (uint32_t k = 0; k < comps; ++k) {
                        double tol;
                        char b[32];
                        std::snprintf(b, sizeof(b), " %.3f", component(s.fmt, c, k, tol)), cs += b;
                        std::snprintf(b, sizeof(b), " %.3f", component(s.fmt, r, k, tol)), rs += b;
                    }
                    std::printf("  %s target %u (%u,%u): card%s, software%s\n", what, t, x, y, cs.c_str(), rs.c_str());
                }
            }
        if (std::getenv("NV3D_COUNTS")) std::printf("count %s: target %u, %u pixels\n", what, t, bad); // allowance measurements
        check(bad <= allowed, "%s: target %u, %u pixels differ (%u allowed)", what, t, bad, allowed);
        if (t == 0) check(changed > 0, "%s: nothing drawn", what);
    }
}


const char* kVsColor = "attribute vec4 pos; attribute vec4 col; varying vec4 v;\nvoid main() { v = col; gl_Position = pos; }\n";
const char* kFsColor = "varying vec4 v;\nvoid main() { gl_FragColor = v; }\n";

// ---------------------------------------------------------------- cases

// Random triangles in and beyond the view volume, perspective, RGBA8 colours: clipping and interpolation. Allowance:
// one pixel (seed 7920 round 5): a clipped sliver folds when its vertices snap to the grid; the reference fills the
// polygon by all its edges, the model by a fan of triangles as the hardware takes them. Else exact.
void case_triangles(PipeFmt fmt) {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, fmt);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 24; ++i) {
        const float w = frand(0.5f, 2.0f);
        pos.insert(pos.end(), {frand(-1.4f, 1.4f) * w, frand(-1.4f, 1.4f) * w, frand(-1.3f, 1.3f) * w, w});
        col.push_back(rnd());
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor, {0.1f, 0.2f, 0.3f, 1.0f});
    sc.draw(PipePrim::kTriangles, 3 * 24);
    compare(sc, fmt == PipeFmt::kB5G6R5Unorm ? "triangles 565" : "triangles", 1);
}

// User clip planes: gl_ClipVertex against gl_ClipPlane, eight distances, on triangles, lines and points: six enabled,
// three, and three with 6 and 7 (packed into the hardware's six slots by a program variant); a distance enabled but
// not written is declined. Allowance: the line end shift of case_points_lines (none without the lines), at most 4 over
// 10 seeds x 8 rounds, plus one
void case_clip_distances() {
    Prog pr, none;
    if (!program(pr, "attribute vec4 pos; attribute vec4 col; varying vec4 v;\n"
                     "void main() { v = col; gl_Position = pos; gl_ClipVertex = pos; }\n", kFsColor) ||
        !program(none, kVsColor, kFsColor))
        return;
    std::vector<uint32_t> plw;
    for (uint32_t i = 0; i < 8; ++i) {
        const float a = frand(0, 6.28f);
        for (const float f : {std::cos(a), std::sin(a), frand(-0.3f, 0.3f), frand(0.2f, 0.7f)}) plw.push_back(fbits(f));
    }
    set_uniform(pr, "gl_ClipPlane", plw);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 24 + 2 * 16 + 24; ++i) {
        const float w = frand(0.5f, 2.0f);
        pos.insert(pos.end(), {frand(-1.2f, 1.2f) * w, frand(-1.2f, 1.2f) * w, frand(-0.9f, 0.9f) * w, w});
        col.push_back(rnd());
    }
    for (const uint32_t mask : {0x3fu, 0x2du, 0xc1u}) {
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.st.rs.clip_mask = mask;
        sc.st.rs.point_size = 3.0f;
        sc.clear(abi::kPipeClearColor, {0.1f, 0.2f, 0.3f, 1.0f});
        sc.draw(PipePrim::kTriangles, 3 * 24);
        sc.draw(PipePrim::kLines, 2 * 16, 3 * 24);
        sc.draw(PipePrim::kPoints, 24, 3 * 24 + 2 * 16);
        char what[48];
        std::snprintf(what, sizeof(what), "clip planes 0x%02x", mask);
        compare(sc, what, 5);
    }
    Scene sc;
    sc.prog = &none;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.st.rs.clip_mask = 1;
    P::State a, b;
    sc.states(a, b);
    P::Draw dr;
    dr.prim = PipePrim::kTriangles, dr.count = 3;
    check(!dev()->pipe_draw_supported(dev(), a, dr), "clip distance enabled, not written: declined");
}

// Every attribute format of the vertex fetch as a colour, scaled into [0, 1]: missing components as 0, 0, 1; SNORM8
// and UNORM16, which the fetch has no type for, normalized in the program from U8_USCALED and V16_SSCALED
void case_attrib_formats() {
    Prog pr;
    if (!program(pr, "attribute vec4 pos; attribute vec4 col; uniform vec4 s, o; varying vec4 v;\n"
                     "void main() { v = col * s + o; gl_Position = pos; }\n", kFsColor))
        return;
    enum Kind { kFloat, kHalf, kNorm, kScaled };
    struct F {
        PipeFmt fmt;
        uint32_t comps, bytes;
        Kind kind;
        bool sign;
    };
    const F fmts[] = {
        {PipeFmt::kR32Float, 1, 4, kFloat, true}, {PipeFmt::kR32G32Float, 2, 4, kFloat, true},
        {PipeFmt::kR32G32B32Float, 3, 4, kFloat, true}, {PipeFmt::kR32G32B32A32Float, 4, 4, kFloat, true},
        {PipeFmt::kR16Float, 1, 2, kHalf, true}, {PipeFmt::kR16G16Float, 2, 2, kHalf, true},
        {PipeFmt::kR16G16B16A16Float, 4, 2, kHalf, true}, {PipeFmt::kR8Unorm, 1, 1, kNorm, false},
        {PipeFmt::kR8G8Unorm, 2, 1, kNorm, false}, {PipeFmt::kR8G8B8A8Unorm, 4, 1, kNorm, false},
        {PipeFmt::kB8G8R8A8Unorm, 4, 1, kNorm, false}, {PipeFmt::kR8G8B8A8Snorm, 4, 1, kNorm, true},
        {PipeFmt::kR16G16Snorm, 2, 2, kNorm, true}, {PipeFmt::kR16G16B16A16Snorm, 4, 2, kNorm, true},
        {PipeFmt::kR16G16Unorm, 2, 2, kNorm, false}, {PipeFmt::kR16G16B16A16Unorm, 4, 2, kNorm, false},
        {PipeFmt::kR16G16Sscaled, 2, 2, kScaled, true}, {PipeFmt::kR16G16B16A16Sscaled, 4, 2, kScaled, true},
        {PipeFmt::kR8G8B8A8Uscaled, 4, 1, kScaled, false},
    };
    const uint32_t tris = 12;
    std::vector<float> pos;
    for (uint32_t i = 0; i < 3 * tris; ++i) pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), 0, 1});
    for (const F& f : fmts) {
        const uint32_t stride = (f.comps * f.bytes + 3) & ~3u;
        std::vector<uint8_t> col(3 * tris * stride);
        for (uint32_t t = 0; t < tris; ++t) // one colour per triangle
            for (uint32_t c = 0; c < f.comps; ++c) {
                uint8_t e[4];
                if (f.kind == kFloat) {
                    const float v = frand(-1, 1);
                    std::memcpy(e, &v, 4);
                } else {
                    for (uint32_t k = 0; k < f.bytes; ++k) e[k] = uint8_t(rnd() >> 24);
                    if (f.kind == kHalf) e[1] = uint8_t((e[1] & 0x80) | (0x30 + (rnd() >> 29))); // finite, 0.125 .. 1 either sign
                }
                for (uint32_t k = 0; k < 3; ++k) std::memcpy(&col[(3 * t + k) * stride + c * f.bytes], e, f.bytes);
            }
        const float sc = f.kind == kScaled ? (f.sign ? 0.5f / 32768 : 1.0f / 255) : 0.5f, of = f.kind == kScaled && !f.sign ? 0.0f : 0.5f;
        set_f(pr, "s", {sc, sc, sc, sc}), set_f(pr, "o", {of, of, of, of});
        Scene sc2;
        sc2.prog = &pr;
        sc2.color(0, PipeFmt::kB8G8R8A8Unorm);
        sc2.vbuf(0, buf(pos), 16), sc2.vbuf(1, buf(col, f.bytes), stride);
        sc2.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc2.attrib("col", 1, f.fmt);
        sc2.clear(abi::kPipeClearColor, {0.1f, 0.2f, 0.3f, 1.0f});
        sc2.draw(PipePrim::kTriangles, 3 * tris);
        char what[48];
        std::snprintf(what, sizeof(what), "attribute format %u", unsigned(f.fmt));
        compare(sc2, what, 0);
    }
}

// Strips, fans, quads and polygons, then indexed draws of 16 and 32 bits with a base vertex
void case_primitives() {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos;
    // groups of 8 on a circle each in order: convex quads and polygons, as GL requires
    float cx = 0, cy = 0, r = 0;
    for (uint32_t i = 0; i < 64; ++i) {
        if (i % 8 == 0) cx = frand(-0.5f, 0.5f), cy = frand(-0.5f, 0.5f), r = frand(0.3f, 0.6f);
        const float a = float(i % 8) * 0.785f + frand(0, 0.5f);
        // colours affine in the position: quads and polygons split along either diagonal draw the same (GL leaves it open)
        float x = cx + r * std::cos(a), y = cy + r * std::sin(a);
        if (i / 8 == 3) x = cx + float(i % 8 / 2) * 0.2f - 0.3f, y = cy + (i & 1 ? r : -r); // the quad strip zigzags
        pos.insert(pos.end(), {x, y, frand(-0.9f, 0.9f), 1.0f, 0.5f + 0.45f * x, 0.5f - 0.3f * y, 0.4f + 0.2f * x + 0.25f * y, 1.0f});
    }
    sc.vbuf(0, buf(pos, 4), 32);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 0, PipeFmt::kR32G32B32A32Float, 16);
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
    sc.draw(PipePrim::kTriangleStrip, 6, 0);
    sc.draw(PipePrim::kTriangleFan, 5, 8);
    sc.draw(PipePrim::kQuads, 8, 16);
    sc.draw(PipePrim::kQuadStrip, 6, 24);
    sc.draw(PipePrim::kPolygon, 5, 32);
    compare(sc, "primitives", 0);
    std::vector<uint16_t> i16;
    std::vector<uint32_t> i32;
    for (int i = 0; i < 12; ++i) i16.push_back(uint16_t(rnd() % 40)), i32.push_back(rnd() % 40);
    sc.st.ib.mem = buf(i16), sc.st.ib.index_bytes = 2;
    sc.draw(PipePrim::kTriangles, 9, 1, true, 3);
    sc.st.ib.mem = buf(i32), sc.st.ib.index_bytes = 4;
    sc.draw(PipePrim::kTriangleStrip, 8, 2, true, 10);
    compare(sc, "indexed", 0);
}

// Depth and two-sided stencil over overlapping triangles of both windings, culling
void case_depth_stencil(PipeFmt zfmt) {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, zfmt == PipeFmt::kZ16Unorm ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm);
    Zs z = depth_target(zfmt, sc.w, sc.h);
    sc.zs = &z;
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 16; ++i) {
        pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), frand(-1, 1), 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil, {0.2f, 0.2f, 0.2f, 1}, 0.75f, 3);
    P::DepthStencil& ds = sc.st.ds;
    ds.depth_test = ds.depth_write = true, ds.depth_func = abi::PipeCompare::kLess;
    sc.draw(PipePrim::kTriangles, 24);
    ds.depth_func = abi::PipeCompare::kGreaterEqual, ds.depth_write = false;
    ds.stencil = true;
    ds.front = {abi::PipeCompare::kLessEqual, abi::PipeStencilOp::kIncrSat, abi::PipeStencilOp::kInvert, abi::PipeStencilOp::kReplace, 2, 0xff, 0xff};
    ds.back = {abi::PipeCompare::kNotEqual, abi::PipeStencilOp::kDecrWrap, abi::PipeStencilOp::kZero, abi::PipeStencilOp::kIncrWrap, 7, 0x0f, 0xf0};
    sc.st.rs.cull = abi::PipeCull::kNone;
    sc.draw(PipePrim::kTriangles, 24, 24);
    // what the stencil holds now decides
    ds.depth_test = false, ds.front.func = ds.back.func = abi::PipeCompare::kEqual, ds.front.ref = ds.back.ref = 3;
    ds.front.mask = ds.back.mask = 0xff;
    ds.front.fail = ds.front.zfail = ds.front.zpass = ds.back.fail = ds.back.zfail = ds.back.zpass = abi::PipeStencilOp::kKeep;
    sc.st.rs.cull = abi::PipeCull::kBack;
    sc.draw(PipePrim::kTriangles, 48);
    compare(sc, zfmt == PipeFmt::kZ16Unorm ? "depth Z16" : "depth and stencil", 0);
}

// Depth bounds on the stored depth: random bounds over a drawn depth buffer, stencil counting the passing samples (no
// updates where the bounds fail), with and without a depth test, and a pass that shows the stencil (Z24S8); declined
// without the class's methods (NV30, NV34)
void case_depth_bounds(PipeFmt zfmt) {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, zfmt == PipeFmt::kZ16Unorm ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm);
    Zs z = depth_target(zfmt, sc.w, sc.h);
    sc.zs = &z;
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 40; ++i) {
        pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), frand(-1, 1), 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    for (uint32_t i = 0; i < 6; ++i) // a full-screen quad of two triangles
        pos.insert(pos.end(), {i == 1 || i >= 4 ? 3.0f : -1.0f, i == 2 || i == 5 ? 3.0f : -1.0f, 0.9f, 1.0f}), col.push_back(0xff40c0ffu);
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil, {0.2f, 0.2f, 0.2f, 1}, 0.75f, 0);
    P::DepthStencil& ds = sc.st.ds;
    sc.st.rs.cull = abi::PipeCull::kNone;
    ds.depth_test = ds.depth_write = true, ds.depth_func = abi::PipeCompare::kLess;
    sc.draw(PipePrim::kTriangles, 48);
    const bool has = g_cfg->curie;
    abi::PipeCaps pc{};
    dev()->pipe_caps(dev(), pc);
    check(has == ((pc.features2 & abi::kPipeFeat2DepthBounds) != 0), "depth bounds cap");
    ds.bounds = true;
    ds.stencil = true;
    ds.front = ds.back = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kIncrSat, abi::PipeStencilOp::kIncrSat, 0, 0xff, 0xff};
    for (uint32_t i = 0; i < 4; ++i) {
        // off the depth values' grid: the bounds compare to the normalized stored depth, a tie either way
        ds.zmin = frand(0.0f, 0.6f) + 1.3e-4f, ds.zmax = ds.zmin + frand(0.05f, 0.5f);
        ds.depth_test = i & 1, ds.depth_write = i == 1;
        ds.depth_func = abi::PipeCompare::kGreater;
        if (!has) {
            P::State a, b;
            sc.states(a, b);
            P::Draw dr;
            dr.prim = PipePrim::kTriangles, dr.count = 24;
            return void(check(!dev()->pipe_draw_supported(dev(), a, dr), "depth bounds declined without the methods"));
        }
        sc.draw(PipePrim::kTriangles, 24, 48 + 12 * i);
    }
    ds.bounds = false, ds.depth_test = false;
    ds.front.func = ds.back.func = abi::PipeCompare::kLess, ds.front.ref = ds.back.ref = 0, ds.front.zpass = ds.back.zpass = abi::PipeStencilOp::kKeep;
    if (zfmt != PipeFmt::kZ16Unorm) sc.draw(PipePrim::kTriangles, 6, 120); // where some bounds passed (Z24S8)
    compare(sc, zfmt == PipeFmt::kZ16Unorm ? "depth bounds Z16" : "depth bounds", 0);
}

// Triangles through the near and far planes: clipped, then with depth clamp to a depth range, also reversed; points
// and lines beyond the planes kept with the clamp. Allowance (lines only): the line end shift of case_points_lines, at
// most 3 over seeds 5-12, 100, 11, 2026, 7920 x 8 rounds, plus one
void case_depth_clip() {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    abi::PipeCaps pc{};
    dev()->pipe_caps(dev(), pc);
    check(pc.features & abi::kPipeFeatDepthClamp, "depth clamp cap");
    static const float kRange[3][2] = {{0.0f, 1.0f}, {0.2f, 0.7f}, {0.8f, 0.3f}};
    for (uint32_t round = 0; round < 4; ++round) {
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        Zs z = depth_target(PipeFmt::kZ24UnormS8Uint, sc.w, sc.h);
        sc.zs = &z;
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t i = 0; i < 3 * 24 + 16 + 16; ++i) {
            const float w = frand(0.5f, 2.0f);
            pos.insert(pos.end(), {frand(-w, w), frand(-w, w), frand(-2.2f, 2.2f) * w, w});
            col.push_back(rnd() | 0xff000000u);
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth, {0.2f, 0.2f, 0.2f, 1}, 1.0f, 0);
        const float* r = kRange[round % 3];
        sc.st.vp.znear = r[0], sc.st.vp.zfar = r[1];
        if (round) sc.st.rs.flags |= abi::kPipeRsDepthClamp;
        sc.st.rs.cull = abi::PipeCull::kNone;
        P::DepthStencil& ds = sc.st.ds;
        ds.depth_test = ds.depth_write = true, ds.depth_func = round == 3 ? abi::PipeCompare::kLessEqual : abi::PipeCompare::kLess;
        sc.draw(PipePrim::kTriangles, 72);
        if (round == 3) sc.st.rs.point_size = 3.0f, sc.draw(PipePrim::kPoints, 16, 72), sc.draw(PipePrim::kLines, 16, 88);
        char what[64];
        std::snprintf(what, sizeof(what), "depth %s, range %.1f %.1f%s", round ? "clamp" : "clip", r[0], r[1], round == 3 ? ", points and lines" : "");
        compare(sc, what, round == 3 ? 4 : 0);
    }
}

// Blend factors and equations with colour masks
void case_blend() {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 32; ++i) pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), 0, 1}), col.push_back(rnd());
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor, {0.5f, 0.25f, 0.75f, 0.5f});
    for (uint32_t i = 0; i < 8; ++i) {
        P::Blend& b = sc.st.blend[0];
        b.enable = true;
        b.src_rgb = abi::PipeBlendFactor(rnd() % 15), b.dst_rgb = abi::PipeBlendFactor(rnd() % 14);
        b.src_a = abi::PipeBlendFactor(rnd() % 15), b.dst_a = abi::PipeBlendFactor(rnd() % 14);
        b.eq_rgb = abi::PipeBlendEq(rnd() % 5), b.eq_a = g_cfg->curie ? abi::PipeBlendEq(rnd() % 5) : b.eq_rgb;
        b.color_mask = uint8_t(rnd() % 16);
        for (float& k : sc.st.blend_color) k = float(rnd() % 256) / 255.0f;
        sc.draw(PipePrim::kTriangles, 12, 12 * i);
    }
    compare(sc, "blend", 0, 2.0);
}

// Every logic op over drawn colours, with random colour masks; blending enabled on odd ops (the logic op replaces it).
// One colour per triangle, on the target's grid (5 and 6 bits for R5G6B5): the bit operations turn a one-LSB
// difference into any other value, and FP16 colour exports may round a colour between two grid steps either way
void case_logic_op(PipeFmt fmt) {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, fmt);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    const bool b16 = fmt == PipeFmt::kB5G6R5Unorm;
    auto grid = [](uint32_t bits) { const uint32_t m = (1u << bits) - 1; return (rnd() % (m + 1) * 255 + m / 2) / m; };
    for (uint32_t i = 0; i < 3 * 8 * 17; ++i) {
        pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), 0, 1});
        col.push_back(i % 3 ? col.back() : b16 ? grid(5) | grid(6) << 8 | grid(5) << 16 | 0xffu << 24 : rnd());
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor, {0.5f, 0.25f, 0.75f, 0.5f});
    sc.draw(PipePrim::kTriangles, 24);
    for (uint32_t op = 0; op < 16; ++op) {
        P::Blend& b = sc.st.blend[0];
        b.logic = true, b.logic_op = abi::PipeLogicOp(op);
        b.enable = op & 1, b.src_rgb = abi::PipeBlendFactor::kSrcAlpha, b.dst_rgb = abi::PipeBlendFactor::kOne;
        b.color_mask = op % 3 ? 0xf : uint8_t(rnd() % 16);
        sc.draw(PipePrim::kTriangles, 24, 24 * (op + 1));
    }
    compare(sc, fmt == PipeFmt::kB5G6R5Unorm ? "logic op 565" : "logic op", 0);
}

// Textures: formats, layouts (swizzled powers of two, linear rows), mipmaps, wraps, filters, swizzles
void case_textures() {
    struct T {
        PipeFmt fmt;
        abi::PipeTexTarget target;
        uint32_t w, h, d, levels;
        bool curie_only;
    };
    const T cases[] = {
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 16, 8, 1, 4, false},
        {PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k2D, 32, 32, 1, 6, false},
        {PipeFmt::kB5G6R5Unorm, abi::PipeTexTarget::k2D, 8, 16, 1, 1, false},
        {PipeFmt::kB4G4R4A4Unorm, abi::PipeTexTarget::k2D, 16, 16, 1, 1, false},
        {PipeFmt::kB5G5R5A1Unorm, abi::PipeTexTarget::k2D, 16, 16, 1, 1, false},
        {PipeFmt::kR8Unorm, abi::PipeTexTarget::k2D, 16, 16, 1, 1, false},
        {PipeFmt::kR8G8Unorm, abi::PipeTexTarget::k2D, 16, 16, 1, 1, false},
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 13, 7, 1, 3, true}, // linear rows
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::kRect, 20, 12, 1, 1, true},
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k1D, 32, 1, 1, 1, false},
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k3D, 8, 8, 4, 1, false},
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::kCube, 8, 8, 6, 1, false},
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::kCube, 16, 16, 6, 3, false}, // levels sampled without mipmaps too
        {PipeFmt::kR16G16B16A16Float, abi::PipeTexTarget::k2D, 8, 8, 1, 1, true},
        {PipeFmt::kR32G32B32A32Float, abi::PipeTexTarget::k2D, 8, 4, 1, 1, true},
        {PipeFmt::kR16G16Float, abi::PipeTexTarget::k2D, 16, 8, 1, 3, true},
        {PipeFmt::kR32Float, abi::PipeTexTarget::k2D, 8, 16, 1, 1, true},
        {PipeFmt::kB8G8R8A8Srgb, abi::PipeTexTarget::k2D, 16, 8, 1, 4, false},
        {PipeFmt::kR8G8B8A8Srgb, abi::PipeTexTarget::k2D, 16, 16, 1, 1, false},
        {PipeFmt::kB8G8R8A8Srgb, abi::PipeTexTarget::kRect, 20, 12, 1, 1, true},
        // DXT: random blocks (DXT1 of both modes), levels down to 1x1, linear rows of the NV4x NPOT sizes, cube faces
        {PipeFmt::kBc1Unorm, abi::PipeTexTarget::k2D, 16, 16, 1, 5, false},
        {PipeFmt::kBc2Unorm, abi::PipeTexTarget::k2D, 32, 8, 1, 6, false},
        {PipeFmt::kBc3Unorm, abi::PipeTexTarget::k2D, 8, 32, 1, 3, false},
        {PipeFmt::kBc1Unorm, abi::PipeTexTarget::k2D, 20, 12, 1, 3, true},
        {PipeFmt::kBc3Unorm, abi::PipeTexTarget::k2D, 13, 7, 1, 1, true},
        {PipeFmt::kBc3Unorm, abi::PipeTexTarget::kCube, 8, 8, 6, 1, false},
        {PipeFmt::kBc1Srgb, abi::PipeTexTarget::k2D, 16, 8, 1, 4, false},
        {PipeFmt::kBc2Srgb, abi::PipeTexTarget::k2D, 4, 4, 1, 3, false},
    };
    for (const T& c : cases) {
        if (c.curie_only && !g_cfg->curie) continue;
        char where[96];
        std::snprintf(where, sizeof(where), "texture format %u target %u %ux%ux%u", unsigned(c.fmt), unsigned(c.target), c.w, c.h, c.d);
        const std::string base = g_where;
        g_where += std::string(", ") + where;
        const char* sampler = c.target == abi::PipeTexTarget::k1D ? "sampler1D" : c.target == abi::PipeTexTarget::k3D ? "sampler3D"
                              : c.target == abi::PipeTexTarget::kCube ? "samplerCube" : c.target == abi::PipeTexTarget::kRect ? "sampler2DRect" : "sampler2D";
        const char* look = c.target == abi::PipeTexTarget::k1D ? "texture1D(t, v.x)" : c.target == abi::PipeTexTarget::k3D ? "texture3D(t, v.xyz)"
                           : c.target == abi::PipeTexTarget::kCube ? "textureCube(t, ax * 1.5 + (v.x * 1.6 - 0.8) * u1 + (v.y * 1.6 - 0.8) * u2)"
                           : c.target == abi::PipeTexTarget::kRect ? "texture2DRect(t, v.xy * vec2(20.0, 12.0))" : "texture2D(t, v.xy)";
        char fs[320];
        // cube maps: directions with one major axis per round, a face of its own each
        std::snprintf(fs, sizeof(fs), "%s%s t; %svarying vec4 v;\nvoid main() { gl_FragColor = %s; }\n",
                      c.target == abi::PipeTexTarget::kRect ? "#extension GL_ARB_texture_rectangle : enable\nuniform " : "uniform ", sampler,
                      c.target == abi::PipeTexTarget::kCube ? "uniform vec3 ax, u1, u2; " : "", look);
        Prog pr;
        if (!program(pr, kVsColor, fs)) {
            g_where = base;
            continue;
        }
        const uint32_t bpe = P::fmt_info(c.fmt).bytes;
        Tex t = texture(c.fmt, c.target, c.w, c.h, c.target == abi::PipeTexTarget::kCube ? 6 : c.d, c.levels,
                        [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
                            for (uint32_t k = 0; k < bpe; ++k) o[k] = uint8_t(rnd() >> 24);
                            if (c.fmt == PipeFmt::kR16G16B16A16Float || c.fmt == PipeFmt::kR16G16Float)
                                for (uint32_t k = 0; k < bpe / 2; ++k) o[2 * k + 1] = uint8_t(0x30 + (rnd() >> 29)); // finite, 0.125 .. 1
                            if (c.fmt == PipeFmt::kR32G32B32A32Float || c.fmt == PipeFmt::kR32Float)
                                for (uint32_t k = 0; k < bpe / 4; ++k) {
                                    const float v = float(rnd() >> 8) / 16777216.0f;
                                    std::memcpy(o + 4 * k, &v, 4);
                                }
                        });
        for (uint32_t round = 0; round < 3; ++round) {
            Scene sc(32, 32);
            sc.prog = &pr;
            sc.color(0, PipeFmt::kB8G8R8A8Unorm);
            P::Sampler s;
            const bool fl = (c.fmt != PipeFmt::kR16G16B16A16Float && c.fmt != PipeFmt::kR16G16Float) || round != 1;
            s.min = round == 1 && fl ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
            s.mag = round == 2 && fl ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
            s.mip = c.levels > 1 && c.target != abi::PipeTexTarget::kRect ? (round == 2 ? abi::PipeMipFilter::kNearest : abi::PipeMipFilter::kNone)
                                                                          : abi::PipeMipFilter::kNone;
            const bool cube = c.target == abi::PipeTexTarget::kCube;
            const abi::PipeWrap wraps[] = {abi::PipeWrap::kRepeat, abi::PipeWrap::kMirroredRepeat, abi::PipeWrap::kClampToEdge};
            for (auto& w : s.wrap) w = cube || c.target == abi::PipeTexTarget::kRect ? abi::PipeWrap::kClampToEdge : wraps[rnd() % 3];
            s.cube_faces = true;
            uint8_t swz[4] = {0, 1, 2, 3};
            if (round == 1) swz[0] = 2, swz[2] = 0, swz[3] = abi::kPipeSwz1;
            if (round == 2) swz[2] = abi::kPipeSwz0, swz[3] = abi::kPipeSwz1; // constants only: the RSX's identity remap takes them
            sc.sampler("t", t, s, swz);
            if (cube) {
                static const float kAx[3][9] = {{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, -1, 0, 1, 0, 0, 0, 0, -1}, {0, 0, 1, 0, 1, 0, -1, 0, 0}};
                const float* a = kAx[round];
                set_f(pr, "ax", {a[0], a[1], a[2]}), set_f(pr, "u1", {a[3], a[4], a[5]}), set_f(pr, "u2", {a[6], a[7], a[8]});
            }
            std::vector<float> pos, col;
            const float span = c.target == abi::PipeTexTarget::kRect ? 1.0f : round == 2 ? 0.4f : 2.3f; // levels of detail away from 0, where the filter choice may go either way
            float qd[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
            const float tc[4][2] = {{-0.3f, -0.2f}, {span, -0.2f}, {span, span}, {-0.3f, span}};
            for (int k = 0; k < 4; ++k) {
                pos.insert(pos.end(), {qd[k][0], qd[k][1], 0, 1});
                col.insert(col.end(), {tc[k][0] + 0.013f, tc[k][1] + 0.007f, 0.37f + 0.1f * k, 1});
            }
            if (c.target == abi::PipeTexTarget::kRect || cube)
                for (int k = 0; k < 4; ++k) col[4 * k] = std::fmin(std::fmax(col[4 * k], 0.02f), 0.98f), col[4 * k + 1] = std::fmin(std::fmax(col[4 * k + 1], 0.02f), 0.98f);
            sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 16);
            sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR32G32B32A32Float);
            sc.clear(abi::kPipeClearColor, {0, 0, 0, 0});
            sc.draw(PipePrim::kQuads, 4);
            // nearest texel picks at texel edges and level boundaries may round either way
            compare(sc, "texture", 0, 3.0);
        }
        g_where = base;
    }
    // NV4x floats filterable: FP32 in the program (fp32_filter_draws)
    if (g_cfg->curie)
        for (const PipeFmt f : {PipeFmt::kR16G16Float, PipeFmt::kR32Float, PipeFmt::kR32G32B32A32Float})
            check(dev()->pipe_fmt_caps(dev(), f) & abi::kFmtCapFilter, "format %u filterable in the caps", unsigned(f));
    // DXT: advertised; 3D ones (VTC layout) and NV3x linear ones not made
    abi::PipeCaps pc{};
    dev()->pipe_caps(dev(), pc);
    P::Texture d3;
    d3.fmt = PipeFmt::kBc1Unorm, d3.target = abi::PipeTexTarget::k3D, d3.width = d3.height = d3.depth = 8, d3.levels = 1, d3.driver_layout = true;
    P::Texture np = d3;
    np.target = abi::PipeTexTarget::k2D, np.width = 12, np.depth = 1;
    check((pc.features & abi::kPipeFeatTexCompressed) && !dev()->pipe_tex_size(dev(), d3) && (g_cfg->curie || !dev()->pipe_tex_size(dev(), np)),
          "DXT caps and layouts");
    // a slice of a swizzled 3D texture is no colour target: no kPipeFeat2Tex3dTarget (libGL draws through a copy) and
    // a clear into one declines
    P::Texture v3;
    v3.fmt = PipeFmt::kB8G8R8A8Unorm, v3.target = abi::PipeTexTarget::k3D, v3.width = v3.height = 8, v3.depth = 4, v3.levels = 1, v3.driver_layout = true;
    const uint64_t vb = dev()->pipe_tex_size(dev(), v3);
    P::State vs;
    vs.ncolor = 1;
    P::Surface& sl = vs.color[0];
    sl.fmt = v3.fmt, sl.target = v3.target, sl.width = sl.tex_width = 8, sl.height = sl.tex_height = 8, sl.depth = 4, sl.layer = 1;
    sl.mem = {alloc(vb, 128), vb};
    P::Clear vc;
    vc.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
    check((pc.features & abi::kPipeFeatTex3d) && !(pc.features2 & abi::kPipeFeat2Tex3dTarget) && vb && !dev()->pipe_clear(dev(), vs, vc),
          "3D texture slices as colour targets");
}

// Wrap modes with coordinates beyond [0, 1]: repeats, edge, border colours, GL_CLAMP and the NV4x mirror clamp to
// edge (TEX_WRAP 5 / 6), nearest and linear; NV3x declines the mirror clamp
void case_wrap_modes() {
    using W = abi::PipeWrap;
    struct T {
        PipeFmt fmt;
        abi::PipeTexTarget target;
        uint32_t w, h, d;
        bool curie_only;
    };
    const T cases[] = {
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 8, 8, 1, false},
        {PipeFmt::kR8G8B8A8Unorm, abi::PipeTexTarget::k2D, 16, 4, 1, false},
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k1D, 16, 1, 1, false},
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k3D, 4, 4, 4, false},
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 13, 7, 1, true}, // linear rows
        {PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::kRect, 20, 12, 1, true},
        {PipeFmt::kR16G16B16A16Float, abi::PipeTexTarget::k2D, 8, 8, 1, true},
        {PipeFmt::kR8G8Unorm, abi::PipeTexTarget::k2D, 8, 8, 1, false},
        {PipeFmt::kB5G6R5Unorm, abi::PipeTexTarget::k2D, 8, 8, 1, false},
    };
    const bool c40 = g_cfg->curie;
    for (const T& c : cases) {
        if (c.curie_only && !c40) continue;
        const bool rect = c.target == abi::PipeTexTarget::kRect;
        char fs[256];
        std::snprintf(fs, sizeof(fs), "%suniform %s t; varying vec4 v;\nvoid main() { gl_FragColor = %s; }\n",
                      rect ? "#extension GL_ARB_texture_rectangle : enable\n" : "",
                      c.target == abi::PipeTexTarget::k1D ? "sampler1D" : c.target == abi::PipeTexTarget::k3D ? "sampler3D" : rect ? "sampler2DRect" : "sampler2D",
                      c.target == abi::PipeTexTarget::k1D ? "texture1D(t, v.x)" : c.target == abi::PipeTexTarget::k3D ? "texture3D(t, v.xyz)"
                      : rect ? "texture2DRect(t, v.xy * vec2(20.0, 12.0))" : "texture2D(t, v.xy)");
        Prog pr;
        if (!program(pr, kVsColor, fs)) continue;
        const uint32_t bpe = P::fmt_info(c.fmt).bytes;
        Tex t = texture(c.fmt, c.target, c.w, c.h, c.d, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
            for (uint32_t k = 0; k < bpe; ++k) o[k] = uint8_t(rnd() >> 24);
            if (c.fmt == PipeFmt::kR16G16B16A16Float)
                for (uint32_t k = 0; k < 4; ++k) o[2 * k + 1] = uint8_t(0x30 + (rnd() >> 29)); // finite, 0.125 .. 1
        });
        const W all[] = {W::kRepeat, W::kMirroredRepeat, W::kClampToEdge, W::kClampToBorder, W::kClamp, W::kMirrorClampToEdge};
        const W clamps[] = {W::kClampToEdge, W::kClampToBorder, W::kClamp};
        for (uint32_t round = 0; round < 6; ++round) {
            Scene sc(32, 32);
            sc.prog = &pr;
            sc.color(0, PipeFmt::kB8G8R8A8Unorm);
            P::Sampler s;
            s.min = s.mag = round & 1 ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
            for (auto& w : s.wrap) w = rect ? clamps[rnd() % 3] : all[rnd() % (c40 ? 6 : 5)];
            for (float& b : s.border) b = float(rnd() >> 24) / 255.0f; // on the byte grid of the packed border
            sc.sampler("t", t, s);
            std::vector<float> pos, col;
            const float qd[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
            const float tc[4][2] = {{-1.3f, -1.2f}, {2.3f, -1.2f}, {2.3f, 2.2f}, {-1.3f, 2.2f}};
            for (int k = 0; k < 4; ++k) {
                pos.insert(pos.end(), {qd[k][0], qd[k][1], 0, 1});
                // r below 0.5 at two corners, above at the others: the 3D texture's interior is always crossed (all
                // corners beyond 1 drew only the border colour: round seed 7920 once line stipple shifted the numbers)
                col.insert(col.end(), {tc[k][0] + 0.013f, tc[k][1] + 0.007f, k & 1 ? frand(0.5f, 1.6f) : frand(-0.6f, 0.5f), 1});
            }
            sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 16);
            sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR32G32B32A32Float);
            sc.clear(abi::kPipeClearColor, {0, 0, 0, 0});
            sc.draw(PipePrim::kQuads, 4);
            char what[96];
            std::snprintf(what, sizeof(what), "wrap %u %u %u, %s, target %u %ux%ux%u", unsigned(s.wrap[0]), unsigned(s.wrap[1]),
                          unsigned(s.wrap[2]), round & 1 ? "linear" : "nearest", unsigned(c.target), c.w, c.h, c.d);
            // nearest texel picks at texel edges may round either way
            compare(sc, what, 0, 3.0);
        }
        if (c40 || c.target != abi::PipeTexTarget::k2D) continue;
        Scene sc(32, 32);
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        P::Sampler s;
        s.wrap[0] = W::kMirrorClampToEdge;
        sc.sampler("t", t, s);
        const std::vector<float> v(16, 0.5f);
        sc.vbuf(0, buf(v), 16), sc.vbuf(1, buf(v), 16);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR32G32B32A32Float);
        P::State a, b;
        sc.states(a, b);
        P::Draw dr;
        dr.prim = PipePrim::kTriangles, dr.count = 3;
        n::DrawPlan p;
        const char* why = nullptr;
        const bool ok = dev()->pipe_draw_supported(dev(), a, dr);
        n::plan_draw(g_dev, a, dr, p, why);
        check(!ok && why && !std::strcmp(why, "draw: wrap mode"), "mirror clamp to edge (NV30): declined (%s)", why ? why : "-");
        break;
    }
}

// Uniforms of both stages over many draws: constant uploads that change and the fragment program arena cycling
void case_uniforms() {
    Prog pr;
    if (!program(pr, "attribute vec4 pos; uniform vec4 off; uniform mat2 rot; varying vec4 v;\n"
                     "void main() { v = off; gl_Position = vec4(rot * pos.xy + off.xy, 0.0, 1.0); }\n",
                 "uniform vec4 tint; uniform float k[3]; varying vec4 v;\n"
                 "void main() { gl_FragColor = tint * vec4(k[0], k[1], k[2], 1.0) + v * 0.25; }\n"))
        return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos = {-0.2f, -0.2f, 0, 1, 0.2f, -0.2f, 0, 1, 0.0f, 0.25f, 0, 1};
    sc.vbuf(0, buf(pos), 16);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float);
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
    for (uint32_t i = 0; i < 300; ++i) {
        const float a = frand(0, 6.28f);
        set_f(pr, "off", {frand(-0.8f, 0.8f), frand(-0.8f, 0.8f), frand(0, 1), frand(0, 1)});
        set_f(pr, "rot", {std::cos(a), std::sin(a), -std::sin(a), std::cos(a)});
        set_f(pr, "tint", {frand(0, 1), frand(0, 1), frand(0, 1), 1});
        set_f(pr, "k", {frand(0, 1), frand(0, 1), frand(0, 1)});
        sc.draw(PipePrim::kTriangles, 3);
    }
    compare(sc, "uniforms", 0);
}

// A uniform array indexed by an attribute (ARL): every element at its slot, the NV4x indexed read window included
void case_uniform_index() {
    Prog pr;
    if (!program(pr, "attribute vec4 pos; attribute float idx; uniform vec4 u[40]; varying vec4 v;\n"
                     "void main() { v = u[int(idx)]; gl_Position = pos; }\n", kFsColor))
        return;
    Scene sc(40, 8);
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> u, pos, idx;
    for (uint32_t i = 0; i < 40; ++i) u.insert(u.end(), {frand(0.1f, 1), frand(0.1f, 1), frand(0.1f, 1), 1});
    std::vector<uint32_t> w;
    for (float f : u) w.push_back(fbits(f));
    set_uniform(pr, "u", w);
    for (uint32_t i = 0; i < 40; ++i) { // one column per element
        const float x0 = float(i) / 20.0f - 1.0f, x1 = float(i + 1) / 20.0f - 1.0f;
        const float q[6][2] = {{x0, -1}, {x1, -1}, {x1, 1}, {x0, -1}, {x1, 1}, {x0, 1}};
        for (const auto& p : q) pos.insert(pos.end(), {p[0], p[1], 0, 1}), idx.push_back(float(i) + 0.25f);
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(idx), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("idx", 1, PipeFmt::kR32Float);
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 0});
    sc.draw(PipePrim::kTriangles, 240);
    compare(sc, "uniform array index", 0);
}

// Target switches: desktop NV4x submit before targets that really change after drawing, never for the same ones
// (the model fails a change in the same submission)
void case_target_switch() {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene a(32, 16), b(16, 32);
    for (Scene* sc : {&a, &b}) sc->prog = &pr, sc->color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 8; ++i) pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), 0, 1}), col.push_back(rnd());
    for (Scene* sc : {&a, &b}) {
        sc->vbuf(0, buf(pos), 16), sc->vbuf(1, buf(col, 1), 4);
        sc->attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc->attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    }
    const uint64_t start = g_dev->p3d.rt_kicks;
    a.clear(abi::kPipeClearColor, {0.1f, 0.2f, 0.3f, 1});
    a.draw(PipePrim::kTriangles, 6);
    a.draw(PipePrim::kTriangles, 6, 6); // same targets: no submission
    b.clear(abi::kPipeClearColor, {0.4f, 0.2f, 0.1f, 1});
    b.draw(PipePrim::kTriangles, 6, 12);
    a.draw(PipePrim::kTriangles, 6, 18);
    const unsigned long long kicks = g_dev->p3d.rt_kicks - start, want = g_cfg->curie && !g_cfg->be ? 2 : 0;
    check(kicks == want, "target switches: %llu submissions, %llu expected", kicks, want);
    compare(a, "target switch, first", 0);
    compare(b, "target switch, second", 0);
}

void compare_tex(const Scene& sc, uint32_t i, const Tex& t, uint32_t level, uint32_t layer, const char* what, uint32_t allowed);
// Levels of swizzled 4x16 and 2x64 textures as targets, a draw and a partial clear each: 2x8 directly, those 1 pixel
// wide and taller (DATA_ERROR RT_FORMAT on the RSX and the G70, the model fails them on NV4x) and those off 64-byte
// offsets through scratch copies, levels under 64 bytes within one row of 64, larger ones over several
void case_tall_levels() {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    for (const uint32_t w0 : {4u, 2u})
        for (const PipeFmt fmt : {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm}) {
            const uint32_t bpe = P::fmt_info(fmt).bytes, h0 = w0 == 4 ? 16u : 64u, levels = fb::nv40::ilog2(h0) + 1;
            Tex t = texture(fmt, abi::PipeTexTarget::k2D, w0, h0, 1, levels,
                            [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) { for (uint32_t k = 0; k < bpe; ++k) o[k] = uint8_t(rnd()); });
            std::vector<float> pos = {-1, -1, 0, 1, 1, -1, 0, 1, 1, 1, 0, 1, -1, -1, 0, 1, 1, 1, 0, 1, -1, 1, 0, 1};
            std::vector<uint32_t> col;
            for (uint32_t k = 0; k < 6; ++k) col.push_back(rnd());
            const uint64_t start = g_dev->p3d.tall_copies;
            unsigned long long want = 0;
            uint32_t off = w0 * h0 * bpe;
            for (uint32_t level = 1; level < levels; ++level) {
                const uint32_t w = std::max(1u, w0 >> level), h = h0 >> level;
                want += w == 1 && ((curie(g_dev) && h > 1) || (off & 63)) ? 2 : 0; // the draw and the clear
                off += w * h * bpe;
                Scene sc(w, h);
                sc.prog = &pr;
                sc.color_tex(0, t, level, 0);
                sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
                sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
                sc.draw(PipePrim::kTriangles, 6);
                sc.st.scissor = {0, h / 2, 1, std::max(1u, h / 4)};
                sc.clear(abi::kPipeClearColor, {0.25f, 0.5f, 0.75f, 1}, 1, 0, true);
                char what[64];
                std::snprintf(what, sizeof(what), "level %u of a %ux%u texture", level, w0, h0);
                compare_tex(sc, 0, t, level, 0, what, 0);
            }
            const unsigned long long n = g_dev->p3d.tall_copies - start;
            check(n == want, "tall levels: %llu scratch copies, %llu expected", n, want);
        }
}

// Two targets with their own colours, and gl_FragColor to both (hardware broadcast or a program copy)
void case_mrt() {
    Prog pr, all;
    if (!program(pr, kVsColor, "varying vec4 v;\nvoid main() { gl_FragData[0] = v; gl_FragData[1] = v.bgra * 0.5; }\n")) return;
    if (!program(all, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm), sc.color(1, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 12; ++i) pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), 0, 1}), col.push_back(rnd());
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor, {0.1f, 0.1f, 0.1f, 1});
    sc.draw(PipePrim::kTriangles, 18);
    compare(sc, "two targets", 0);
    sc.prog = &all;
    if (g_cfg->curie) sc.st.blend[1].color_mask = 0x5;
    sc.draw(PipePrim::kTriangles, 18, 18);
    compare(sc, "gl_FragColor to two targets", 0);
}

// Scissored clears with colour masks, constant attributes, flat shading and FragCoord
void case_misc() {
    Prog pr;
    if (!program(pr, "attribute vec4 pos; attribute vec4 k; varying vec4 v;\nvoid main() { v = k; gl_Position = pos; }\n",
                 "varying vec4 v;\nvoid main() { gl_FragColor = vec4(v.xy, fract(gl_FragCoord.x / 7.0), fract(gl_FragCoord.y / 5.0)); }\n"))
        return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    sc.clear(abi::kPipeClearColor, {0.3f, 0.6f, 0.9f, 1});
    sc.st.scissor = {5, 7, 20, 13};
    sc.clear(abi::kPipeClearColor, {1, 0, 0.5f, 0.25f}, 1, 0, true);
    std::vector<float> pos = {-0.9f, -0.9f, 0, 1, 0.8f, -0.7f, 0, 1, -0.5f, 0.9f, 0, 1, 0.9f, 0.9f, 0, 1};
    sc.vbuf(0, buf(pos), 16);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float);
    const int32_t k = attrib_loc(pr, "k");
    const float kv[4] = {0.25f, 0.75f, 0.5f, 1};
    for (int c = 0; c < 4; ++c) sc.st.attrib_value[k][c] = fbits(kv[c]);
    sc.st.scissor_en = true, sc.st.scissor = {3, 2, 50, 40};
    sc.draw(PipePrim::kTriangleStrip, 4);
    sc.st.scissor_en = false;
    sc.st.rs.flags |= abi::kPipeRsFragCoordLowerLeft;
    sc.st.vp = {8, 4, 40, 30, 0, 1};
    sc.draw(PipePrim::kTriangles, 3, 1);
    compare(sc, "clears, constant attributes, FragCoord", 0);
}

// Derivatives with both FragCoord origins: DDY runs along the target's rows either way
void case_derivatives() {
    Prog pr;
    if (!program(pr, kVsColor,
                 "varying vec4 v;\nvoid main() { gl_FragColor = vec4(dFdx(v.x) * 8.0 + 0.5, dFdy(v.y) * 8.0 + 0.5, "
                 "dFdy(v.z) * 8.0 + 0.5, fract(gl_FragCoord.y / 9.0)); }\n"))
        return;
    for (uint32_t ll = 0; ll < 2; ++ll) {
        Scene sc(32, 32);
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        if (ll) sc.st.rs.flags |= abi::kPipeRsFragCoordLowerLeft;
        std::vector<float> pos, col;
        const float q[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
        const float dx = frand(-1, 1), dy = frand(-1, 1), dz = frand(-1, 1);
        for (const auto& p : q) {
            pos.insert(pos.end(), {p[0], p[1], 0, 1});
            col.insert(col.end(), {0.5f + dx * p[0], 0.5f + dy * p[1], 0.5f + dz * p[1], 1});
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 16);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR32G32B32A32Float);
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 0});
        sc.draw(PipePrim::kQuads, 4);
        compare(sc, ll ? "derivatives, FragCoord lower left" : "derivatives", 0);
    }
}

// Aliased points, sprites with both origins, lines, strips and loops of widths 1-4. Allowances (lines only): the sw
// pipe shifts line ends 1/256 pixel back, the model not; maxima over 10 seeds x 8 rounds and the full run of seed
// 7920, plus one; wide lines re-measured over seeds 100-129 x 8 rounds (6).
void case_points_lines() {
    std::vector<float> pos;
    for (uint32_t i = 0; i < 48; ++i) {
        const float x = frand(-1.1f, 1.1f), y = frand(-1.1f, 1.1f);
        pos.insert(pos.end(), {x, y, frand(-0.9f, 0.9f), 1.0f, frand(0, 1), frand(0, 1), frand(0, 1), 1.0f, frand(1.0f, 9.0f)});
    }
    const P::Mem vb = buf(pos, 4);
    {
        Prog pr;
        if (!program(pr, kVsColor, kFsColor)) return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        sc.vbuf(0, vb, 36);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 0, PipeFmt::kR32G32B32A32Float, 16);
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.st.rs.point_size = float(1 + rnd() % 6);
        sc.draw(PipePrim::kPoints, 12, 0);
        compare(sc, "points", 0);
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.st.rs.line_width = 1.0f;
        sc.draw(PipePrim::kLines, 8, 12);
        sc.draw(PipePrim::kLineStrip, 6, 20);
        compare(sc, "lines", 7);
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.st.rs.line_width = float(2 + rnd() % 3);
        sc.draw(PipePrim::kLineLoop, 5, 26);
        sc.st.rs.flags |= abi::kPipeRsFlatShade;
        sc.draw(PipePrim::kLines, 6, 31);
        compare(sc, "wide lines", 7);
    }
    for (uint32_t lower = 0; lower < 2; ++lower) {
        Prog pr;
        const char* vs = "attribute vec4 pos; attribute float psz; void main() { gl_PointSize = psz; gl_Position = pos; }\n";
        const char* fs = "void main() { gl_FragColor = vec4(gl_PointCoord, 0.5, 1.0); }\n";
        if (!program(pr, vs, fs)) return;
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        sc.vbuf(0, vb, 36);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("psz", 0, PipeFmt::kR32Float, 32);
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.st.rs.flags |= abi::kPipeRsPointSprite | (lower ? abi::kPipeRsPointSpriteLowerLeft : 0u);
        sc.st.rs.flags |= abi::kPipeRsProgPointSize;
        sc.draw(PipePrim::kPoints, 10, 37);
        compare(sc, lower ? "sprites, lower left" : "sprites", 0);
        sc.st.rs.flags &= ~abi::kPipeRsProgPointSize; // the program's size is ignored (NV3x: its writes stripped)
        sc.st.rs.point_size = 4.0f;
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.draw(PipePrim::kPoints, 10, 37);
        compare(sc, "sprites, fixed size", 0);
    }
}

// Points without sprite rules on GL 2.1's grid (section 3.4.1): centres exactly on pixel edges and centres, and between,
// at W 1 and 2, fixed sizes and the program's with ties of the rounding (2.5, 3.5) and below 1, with GL's y along and
// against the rows. The viewport's scale is a power of two, so that the ties stay exact in the window transform
void case_point_grid() {
    std::vector<float> pos;
    const uint32_t n = 48;
    for (uint32_t i = 0; i < n; ++i) {
        const float t[3] = {float(1 + rnd() % 62), float(1 + rnd() % 62) + 0.5f, frand(1.0f, 63.0f)}; // edge, centre, other
        const float x = t[i % 3], y = t[(i / 3) % 3] - (i % 7 == 0 ? 0.5f : 0.0f), w = i & 1 ? 2.0f : 1.0f;
        static const float kSize[8] = {0.3f, 1.0f, 2.0f, 2.5f, 3.0f, 3.5f, 4.6f, 5.4f};
        pos.insert(pos.end(), {(x - 32.0f) / 32.0f * w, (y - 32.0f) / 32.0f * w, 0.0f, w, frand(0, 1), frand(0, 1), frand(0, 1), 1.0f,
                               kSize[rnd() % 8]});
    }
    const P::Mem vb = buf(pos, 4);
    Prog pf, pv;
    const char* vs = "attribute vec4 pos; attribute vec4 col; attribute float psz; varying vec4 v;\n"
                     "void main() { gl_PointSize = psz; gl_Position = pos; v = col; }\n";
    if (!program(pf, kVsColor, kFsColor) || !program(pv, vs, kFsColor)) return;
    for (uint32_t lower = 0; lower < 2; ++lower) {
        Scene sc(64, 64);
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        sc.vbuf(0, vb, 36);
        sc.st.rs.flags = lower ? abi::kPipeRsWindowLowerLeft : 0u;
        sc.prog = &pf;
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 0, PipeFmt::kR32G32B32A32Float, 16);
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        static const float kFixed[4] = {0.4f, 2.5f, 3.5f, 5.0f};
        for (uint32_t k = 0; k < 4; ++k) sc.st.rs.point_size = kFixed[k], sc.draw(PipePrim::kPoints, n / 4, k * n / 4);
        compare(sc, lower ? "grid points, fixed sizes, GL y against the rows" : "grid points, fixed sizes", 0);
        Scene sv(64, 64);
        sv.color(0, PipeFmt::kB8G8R8A8Unorm);
        sv.vbuf(0, vb, 36);
        sv.st.rs.flags = abi::kPipeRsProgPointSize | (lower ? abi::kPipeRsWindowLowerLeft : 0u);
        sv.prog = &pv;
        sv.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sv.attrib("col", 0, PipeFmt::kR32G32B32A32Float, 16);
        sv.attrib("psz", 0, PipeFmt::kR32Float, 32);
        sv.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sv.draw(PipePrim::kPoints, n);
        compare(sv, lower ? "grid points, program sizes, GL y against the rows" : "grid points, program sizes", 0);
    }
}

// Polygon stipple through the program's discard and through POLYGON_STIPPLE_PATTERN (set polystipple_hw, or a
// program sampling all 16 units), both origins, heights not multiples of 32, a program sampling a texture of its own;
// lines are not stippled
void case_poly_stipple() {
    std::string fs16 = "varying vec4 v;\n";
    for (int u = 0; u < 16; ++u) fs16 += "uniform sampler2D s" + std::to_string(u) + ";\n";
    fs16 += "void main() { vec4 t = vec4(0.0);\n";
    for (int u = 0; u < 16; ++u) fs16 += "  t += texture2D(s" + std::to_string(u) + ", v.xy) * 0.0625;\n";
    fs16 += "  gl_FragColor = v * t; }\n";
    Prog pc, pt, pa;
    if (!program(pc, kVsColor, kFsColor) ||
        !program(pt, kVsColor, "uniform sampler2D s; varying vec4 v;\nvoid main() { gl_FragColor = v * texture2D(s, v.xy); }\n") ||
        !program(pa, kVsColor, fs16.c_str()))
        return;
    const Tex t = texture(PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 8, 8, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
        for (int c = 0; c < 4; ++c) o[c] = uint8_t(rnd());
    }, abi::kTexUseSampled);
    fb::FbDev* b = dev();
    for (uint32_t k = 0; k < 8; ++k) {
        const bool lower = k & 1, tex = k / 2 == 1, all = k >= 6, hw = k / 2 == 2 || all;
        Scene sc(17 + rnd() % 60, 33 + rnd() % 60);
        if (sc.h % 32 == 0) ++sc.h;
        // inside the view on the software pipe's grid (see case_query): clipped slivers fold apart (case_triangles)
        std::vector<float> pos;
        for (uint32_t i = 0; i < 24; ++i) {
            const float x = std::round((frand(-1, 1) + 1) * 128 * sc.w) / (128 * sc.w) - 1, y = std::round((frand(-1, 1) + 1) * 128 * sc.h) / (128 * sc.h) - 1;
            pos.insert(pos.end(), {x, y, frand(-0.9f, 0.9f), 1.0f, frand(0, 1), frand(0, 1), frand(0, 1), 1.0f});
        }
        sc.prog = all ? &pa : tex ? &pt : &pc;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        sc.vbuf(0, buf(pos, 4), 32);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 0, PipeFmt::kR32G32B32A32Float, 16);
        P::Sampler smp;
        smp.min = smp.mag = abi::PipeFilter::kNearest, smp.mip = abi::PipeMipFilter::kNone;
        if (tex) sc.sampler("s", t, smp);
        for (int u = 0; u < 16 && all; ++u) sc.sampler(("s" + std::to_string(u)).c_str(), t, smp);
        sc.st.rs.flags |= abi::kPipeRsPolyStipple | (lower ? abi::kPipeRsFragCoordLowerLeft : 0u);
        for (uint32_t& r : sc.st.rs.poly_stipple) r = rnd() & rnd();
        check(b->hw_set && b->hw_set(b, "polystipple_hw", 14, hw && !all), "set polystipple_hw");
        const uint64_t fp0 = g_dev->p3d.stipple_fp_draws, hw0 = g_dev->p3d.stipple_hw_draws;
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.draw(PipePrim::kTriangles, 12, 0);
        sc.draw(PipePrim::kTriangleStrip, 8, 12);
        sc.draw(PipePrim::kLineStrip, 4, 20);
        const uint64_t fp = g_dev->p3d.stipple_fp_draws - fp0, hwd = g_dev->p3d.stipple_hw_draws - hw0;
        check(hw ? hwd == 2 && !fp : fp == 2 && !hwd, "stipple draws: %llu program, %llu POLYGON_STIPPLE_PATTERN", (unsigned long long)fp, (unsigned long long)hwd);
        char what[96];
        std::snprintf(what, sizeof(what), "polygon stipple%s%s%s, %ux%u", all ? " 16 units" : hw ? " hw" : "", tex ? " textured" : "", lower ? " lower left" : "", sc.w, sc.h);
        compare(sc, what, 0);
    }
    b->hw_set(b, "polystipple_hw", 14, 0);
}

// Smooth points: the program's coverage variant (prim_aa point_aa_fs), alone and blended, polygons drawn as points;
// smooth lines: LINE_SMOOTH_ENABLE checked as state only (the model has no smooth lines)
void case_smooth() {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    for (uint32_t k = 0; k < 3; ++k) {
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        std::vector<float> pos;
        for (uint32_t i = 0; i < 18; ++i) { // on the software pipe's grid (see case_query)
            const float x = std::round((frand(-1, 1) + 1) * 128 * sc.w) / (128 * sc.w) - 1, y = std::round((frand(-1, 1) + 1) * 128 * sc.h) / (128 * sc.h) - 1;
            pos.insert(pos.end(), {x, y, frand(-0.9f, 0.9f), 1.0f, frand(0, 1), frand(0, 1), frand(0, 1), frand(0.3f, 1)});
        }
        sc.vbuf(0, buf(pos, 4), 32);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 0, PipeFmt::kR32G32B32A32Float, 16);
        sc.clear(abi::kPipeClearColor, {0.2f, 0.1f, 0.4f, 1});
        sc.st.rs.flags |= abi::kPipeRsPointSmooth;
        sc.st.rs.point_size = frand(1.0f, 12.0f);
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
        std::snprintf(what, sizeof(what), "smooth points %g%s%s", double(sc.st.rs.point_size), k ? ", blended" : "", k == 2 ? ", polygons" : "");
        compare(sc, what, 0);
    }
    // smooth lines: the state, the draw left out by the model
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    const std::vector<float> pos = {-0.5f, -0.5f, 0, 1, 1, 1, 1, 1, 0.5f, 0.7f, 0, 1, 1, 1, 1, 1};
    sc.vbuf(0, buf(pos, 4), 32);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 0, PipeFmt::kR32G32B32A32Float, 16);
    sc.st.rs.flags |= abi::kPipeRsLineSmooth;
    sc.st.rs.line_width = 2.5f;
    g_m->smooth_line_state = true;
    const uint32_t before = g_m->smooth_line_draws;
    sc.draw(PipePrim::kLines, 2, 0, false);
    fb::nv04::push_kick(g_dev);
    check(g_m->smooth_line_draws == before + 1 && g_m->state(n::kLineSmoothEnable) == 1 && g_m->state(n::kLineWidth) == 20,
          "smooth lines: %u draws, LINE_SMOOTH_ENABLE %u, LINE_WIDTH %u", g_m->smooth_line_draws - before, g_m->state(n::kLineSmoothEnable), g_m->state(n::kLineWidth));
    g_m->smooth_line_state = false;
    // smooth points with filled back faces are declined
    sc.st.rs.flags = abi::kPipeRsPointSmooth, sc.st.rs.poly_front = abi::PipePolyMode::kPoint;
    P::Draw dr;
    dr.prim = PipePrim::kTriangles, dr.count = 3;
    fb::FbDev* fbd = dev();
    check(!fbd->pipe_draw_supported(fbd, sc.st, dr), "smooth points with filled faces declined");
}

// Two-sided colours: back faces take gl_BackColor / gl_BackSecondaryColor with VERTEX_TWO_SIDE_ENABLE, front ones and
// all without it the front colours; both windings, culling off
void case_two_side() {
    Prog pr;
    if (!program(pr, "attribute vec4 pos; attribute vec4 col; void main() { gl_FrontColor = col; gl_BackColor = col.bgra * 0.5;\n"
                     "  gl_FrontSecondaryColor = col.gbra; gl_BackSecondaryColor = vec4(1.0) - col; gl_Position = pos; }\n",
                 "void main() { gl_FragColor = gl_Color * 0.75 + gl_SecondaryColor * 0.25; }\n"))
        return;
    for (uint32_t k = 0; k < 4; ++k) {
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        std::vector<float> pos;
        for (uint32_t i = 0; i < 24; ++i) { // inside the view on the software pipe's grid (see case_query)
            const float x = std::round((frand(-1, 1) + 1) * 128 * sc.w) / (128 * sc.w) - 1, y = std::round((frand(-1, 1) + 1) * 128 * sc.h) / (128 * sc.h) - 1;
            pos.insert(pos.end(), {x, y, frand(-0.9f, 0.9f), 1.0f, frand(0, 1), frand(0, 1), frand(0, 1), frand(0, 1)});
        }
        sc.vbuf(0, buf(pos, 4), 32);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 0, PipeFmt::kR32G32B32A32Float, 16);
        if (k & 1) sc.st.rs.flags |= abi::kPipeRsTwoSide;
        if (k & 2) sc.st.rs.flags |= abi::kPipeRsFrontCcw;
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.draw(PipePrim::kTriangles, 24);
        compare(sc, k & 1 ? "two-sided colours" : "one-sided colours", 0);
    }
}

// 32-bit float textures filtered in the program (NV4x, fp::FiltF32): 1D, 2D, rectangle, 3D, cube (directions over
// several faces, each filtered on its own with the program's wrap); linear, mixed and nearest
// filters with mipmaps none / nearest / linear; every wrap mode, GL_CLAMP's border included; TEX, TXP, TXB, TXL; LOD
// bias and clamps; spans from magnified to past the last level; RGBA32F and R32F. The explicit LODs miss the ties of
// the nearest mipmap (x.5) and the cube directions the face ties (|x| = |y| through pixel centres), which a rounding of
// the interpolation decides either way
void case_fp32_filter() {
    if (!g_cfg->curie) return;
    struct T {
        abi::PipeTexTarget target;
        uint32_t w, h, d, levels;
    };
    const T kinds[] = {{abi::PipeTexTarget::k2D, 16, 8, 1, 5}, {abi::PipeTexTarget::k1D, 32, 1, 1, 6},
                       {abi::PipeTexTarget::kRect, 20, 12, 1, 1}, {abi::PipeTexTarget::k3D, 8, 8, 4, 4},
                       {abi::PipeTexTarget::kCube, 8, 8, 6, 4}};
    const char* look[5][4] = {
        {"texture2D(t, v.xy)", "texture2DProj(t, vec3(v.xy * v.w, v.w))", "texture2D(t, v.xy, v.z * 4.0 - 2.0)", "texture2DLod(t, v.xy, v.z * 5.0 - 1.03)"},
        {"texture1D(t, v.x)", "texture1DProj(t, vec2(v.x * v.w, v.w))", "texture1D(t, v.x, v.z * 4.0 - 2.0)", "texture1DLod(t, v.x, v.z * 5.0 - 1.03)"},
        {"texture2DRect(t, v.xy * vec2(20.0, 12.0))", "texture2DRectProj(t, vec3(v.xy * vec2(20.0, 12.0) * v.w, v.w))", "", ""},
        {"texture3D(t, v.xyz)", "texture3DProj(t, vec4(v.xyz * v.w, v.w))", "texture3D(t, v.xyz, v.z * 4.0 - 2.0)", "texture3DLod(t, v.xyz, v.z * 5.0 - 1.03)"},
        {"textureCube(t, v.xyz * 2.0 - vec3(1.031, 0.913, 0.717))", "textureCube(t, vec3(v.x * 2.0 - 1.0, 0.813 - v.w * 0.41, v.y * 2.0 - 1.097))",
         "textureCube(t, v.xyz * 2.0 - vec3(1.031, 0.913, 0.717), v.z * 4.0 - 2.0)", "textureCubeLod(t, v.xyz * 2.0 - vec3(1.031, 0.913, 0.717), v.z * 5.0 - 1.03)"}};
    const char* sampler[5] = {"sampler2D", "sampler1D", "sampler2DRect", "sampler3D", "samplerCube"};
    for (const PipeFmt fmt : {PipeFmt::kR32G32B32A32Float, PipeFmt::kR32Float})
        for (uint32_t ki = 0; ki < 5; ++ki) {
            const T& k = kinds[ki];
            const bool rect = k.target == abi::PipeTexTarget::kRect;
            const uint32_t comps = P::fmt_info(fmt).bytes / 4;
            const Tex t = texture(fmt, k.target, k.w, k.h, k.d, k.levels, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
                for (uint32_t c = 0; c < comps; ++c) {
                    const float v = float(rnd() >> 8) / 16777216.0f;
                    std::memcpy(o + 4 * c, &v, 4);
                }
            });
            for (uint32_t op = 0; op < (rect ? 2u : 4u); ++op) {
                char fs[400];
                std::snprintf(fs, sizeof(fs), "%suniform %s t; varying vec4 v;\nvoid main() { gl_FragColor = %s; }\n",
                              rect ? "#extension GL_ARB_texture_rectangle : enable\n" : op == 3 ? "#extension GL_ARB_shader_texture_lod : enable\n" : "",
                              sampler[ki], look[ki][op]);
                Prog pr;
                if (!program(pr, kVsColor, fs)) continue;
                for (uint32_t round = 0; round < 4; ++round) {
                    Scene sc(32, 32);
                    sc.prog = &pr;
                    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
                    P::Sampler s;
                    s.cube_faces = true; // GL 2.x cube maps: each face on its own
                    const uint32_t fm = rnd() % 3; // linear both, min only, mag only (the other nearest)
                    s.min = fm != 2 ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
                    s.mag = fm != 1 ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
                    s.mip = rect ? abi::PipeMipFilter::kNone : static_cast<abi::PipeMipFilter>(rnd() % 3);
                    if (round == 3 && !rect) s.min = s.mag = abi::PipeFilter::kNearest, s.mip = abi::PipeMipFilter::kLinear;
                    const abi::PipeWrap wraps[] = {abi::PipeWrap::kRepeat, abi::PipeWrap::kMirroredRepeat, abi::PipeWrap::kClampToEdge,
                                                   abi::PipeWrap::kClampToBorder, abi::PipeWrap::kMirrorClampToEdge, abi::PipeWrap::kClamp};
                    const bool r32 = fmt == PipeFmt::kR32Float; // no border wraps: R32F borders UNVERIFIED, declined
                    for (auto& w : s.wrap)
                        w = rect ? (rnd() & 1 && !r32 ? abi::PipeWrap::kClamp : abi::PipeWrap::kClampToEdge) : r32 ? wraps[rnd() % 3] : wraps[rnd() % 6];
                    for (int c = 0; c < 4; ++c) s.border[c] = float(rnd() % 256) / 255.0f;
                    if (round == 2) s.lod_bias = float(int(rnd() % 9) - 4) * 0.5f, s.min_lod = 0.5f, s.max_lod = 2.5f;
                    sc.sampler("t", t, s);
                    // spans from magnified to minified past the last level, a perspective of w 1 to 2.5 for the projections
                    const float span = rect ? 1.2f : round == 0 ? 0.35f : round == 1 ? 2.3f : 7.0f;
                    std::vector<float> pos, col;
                    const float qd[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
                    const float tc[4][2] = {{-0.3f, -0.2f}, {span, -0.25f}, {span * 0.8f, span}, {-0.2f, span * 1.1f}};
                    for (int j = 0; j < 4; ++j) {
                        pos.insert(pos.end(), {qd[j][0], qd[j][1], 0, 1});
                        col.insert(col.end(), {tc[j][0] + 0.013f, tc[j][1] + 0.007f, 0.2f + 0.2f * j, 1.0f + 0.5f * j});
                    }
                    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 16);
                    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR32G32B32A32Float);
                    sc.clear(abi::kPipeClearColor, {0, 0, 0, 0});
                    const uint64_t n0 = g_dev->p3d.fp32_filter_draws;
                    sc.draw(PipePrim::kQuads, 4);
                    check(g_dev->p3d.fp32_filter_draws == n0 + 1, "filtered in the program");
                    char what[128];
                    std::snprintf(what, sizeof(what), "fp32 filter: format %u target %u op %u round %u filters %u%u%u wraps %u%u%u", unsigned(fmt),
                                  unsigned(k.target), op, round, unsigned(s.min), unsigned(s.mag), unsigned(s.mip), unsigned(s.wrap[0]),
                                  unsigned(s.wrap[1]), unsigned(s.wrap[2]));
                    compare(sc, what, 0);
                }
            }
        }
}

// Signed and 16-bit textures (TEX_FILTER SIGNED bits, A16): the most negative and the next value in texels 0 and 1 of
// every texture; red, green, alpha as t * 0.5 + 0.5, blue (t.r + 1.02) * 25: -1 at 0.5, -128 / 127 0.30 (X16 texels
// reach the program at FP16 precision, -32768 / 32767 is -1 there); nearest and linear, edges clamped (no border). The
// RSX declines signed X16 (SIGNED ignored there)
void case_signed_textures() {
    Prog pr;
    if (!program(pr, kVsColor, "uniform sampler2D t; varying vec4 v;\nvoid main() { vec4 c = texture2D(t, v.xy);\n"
                               "  gl_FragColor = vec4(c.rg * 0.5 + 0.5, (c.r + 1.02) * 25.0, c.a * 0.5 + 0.5); }\n"))
        return;
    const PipeFmt fmts[] = {PipeFmt::kR8G8B8A8Snorm, PipeFmt::kR8G8Snorm, PipeFmt::kR8Snorm, PipeFmt::kR16Snorm, PipeFmt::kR16Unorm};
    for (const PipeFmt f : fmts) {
        const P::FmtInfo& fi = P::fmt_info(f);
        const uint32_t cb = fi.bytes / fi.comps; // bytes per component
        uint32_t n = 0;
        const Tex t = texture(f, abi::PipeTexTarget::k2D, 8, 8, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
            for (uint32_t k = 0; k < fi.bytes; k += cb, ++n)
                for (uint32_t b = 0; b < cb; ++b) // little-endian components: 0x80..00 and 0x80..01 first
                    o[k + b] = n < 2 * fi.comps ? uint8_t(b == cb - 1 ? 0x80 : 0) | uint8_t(b == 0 ? n / fi.comps : 0) : uint8_t(rnd() >> 24);
        });
        for (uint32_t round = 0; round < 2; ++round) {
            Scene sc(32, 32);
            sc.prog = &pr;
            sc.color(0, PipeFmt::kB8G8R8A8Unorm);
            P::Sampler s;
            s.min = s.mag = round ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest, s.mip = abi::PipeMipFilter::kNone;
            for (auto& w : s.wrap) w = abi::PipeWrap::kClampToEdge;
            sc.sampler("t", t, s);
            std::vector<float> pos, col;
            const float qd[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
            for (int k = 0; k < 4; ++k) {
                pos.insert(pos.end(), {qd[k][0], qd[k][1], 0, 1});
                col.insert(col.end(), {qd[k][0] * 0.5f + 0.5f + 0.007f, qd[k][1] * 0.5f + 0.5f + 0.013f, 0, 1});
            }
            sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 16);
            sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR32G32B32A32Float);
            char what[64];
            std::snprintf(what, sizeof(what), "format %u%s", unsigned(f), round ? ", linear" : "");
            if (f == PipeFmt::kR16Snorm && g_cfg->be) {
                P::State a, b;
                sc.states(a, b);
                P::Draw dr;
                dr.prim = PipePrim::kQuads, dr.count = 4;
                n::DrawPlan p;
                const char* why = nullptr;
                const bool ok = dev()->pipe_draw_supported(dev(), a, dr);
                n::plan_draw(g_dev, a, dr, p, why);
                check(!ok && why && !std::strcmp(why, "draw: signed X16 texture"), "%s: declined (%s)", what, why ? why : "-");
                check(!(dev()->pipe_fmt_caps(dev(), f) & abi::kFmtCapFilter), "%s: not filterable in the caps", what);
                continue;
            }
            sc.clear(abi::kPipeClearColor, {0, 0, 0, 0});
            sc.draw(PipePrim::kQuads, 4);
            compare(sc, what, 0);
        }
    }
}

// Line stipple: lines (the counter restarts per segment), strips and loops (it goes on), widths 1-3, factors 1-256.
// Allowance as case_points_lines (the line end shift): at most 6 over seeds 5-12, 2026, 7920 x 8 rounds, the same
// lines without stipple too, plus one
void case_line_stipple() {
    std::vector<float> pos;
    for (uint32_t i = 0; i < 40; ++i) {
        const float x = frand(-1.1f, 1.1f), y = frand(-1.1f, 1.1f);
        pos.insert(pos.end(), {x, y, frand(-0.9f, 0.9f), 1.0f, frand(0, 1), frand(0, 1), frand(0, 1), 1.0f});
    }
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    sc.vbuf(0, buf(pos, 4), 32);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 0, PipeFmt::kR32G32B32A32Float, 16);
    sc.st.rs.flags |= abi::kPipeRsLineStipple;
    for (uint32_t k = 0; k < 3; ++k) {
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.st.rs.line_pattern = uint16_t(rnd() | 1), sc.st.rs.line_factor = uint16_t(k == 2 ? 1 + rnd() % 256 : 1 + rnd() % 4);
        sc.st.rs.line_width = float(1 + (k == 1 ? 1 + rnd() % 2 : 0));
        sc.draw(PipePrim::kLines, 10, 0);
        sc.draw(PipePrim::kLineStrip, 8, 10);
        sc.draw(PipePrim::kLineLoop, 6, 18);
        char what[96];
        std::snprintf(what, sizeof(what), "line stipple 0x%04x x%u, width %g", sc.st.rs.line_pattern, sc.st.rs.line_factor, double(sc.st.rs.line_width));
        compare(sc, what, 7);
    }
}

// Polygon offset of filled, line and point faces over coplanar copies; polygon modes on triangles, quads and polygons
// (no diagonals), both faces, flat shading; hidden lines. Allowances: the line end shift (case_points_lines) moves a
// whole near-axis edge; maxima over 10 seeds x 8 rounds and the full run of seed 7920, plus one.
void case_polygon(PipeFmt zfmt) {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, zfmt == PipeFmt::kZ16Unorm ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm); // Z16 needs 16-bit colour
    Zs z = depth_target(zfmt, sc.w, sc.h);
    sc.zs = &z;
    std::vector<float> pos;
    float cx = 0, cy = 0, r = 0, pz = 0, px = 0, py = 0;
    // inside the view volume: the card draws no polygon mode edges where clipping cuts (GL 4.6 compatibility 13.7 asks for them)
    for (uint32_t i = 0; i < 48; ++i) { // groups of 8 on a circle in order, each on its own plane: convex planar quads, polygons
        if (i % 8 == 0)
            cx = frand(-0.35f, 0.35f), cy = frand(-0.35f, 0.35f), r = frand(0.3f, 0.6f), pz = frand(-0.4f, 0.4f), px = frand(-0.4f, 0.4f),
            py = frand(-0.4f, 0.4f);
        const float a = float(i % 8) * 0.785f + frand(0, 0.5f);
        float x = cx + r * std::cos(a), y = cy + r * std::sin(a);
        if (i / 8 == 4) // the quad strip zigzags, edges off the axes: a grid tie would move a whole edge
            x = cx + float(i % 8 / 2) * 0.2f - 0.3f + frand(-0.04f, 0.04f), y = cy + (i & 1 ? r : -r) + frand(-0.04f, 0.04f);
        pos.insert(pos.end(), {x, y, pz + px * (x - cx) + py * (y - cy), 1.0f});
    }
    std::vector<uint32_t> col[3];
    for (auto& c : col)
        for (uint32_t i = 0; i < 48; ++i) c.push_back(rnd() | 0xff000000u);
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col[0], 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    P::DepthStencil& ds = sc.st.ds;
    P::Raster& rs = sc.st.rs;
    ds.depth_test = ds.depth_write = true, ds.depth_func = abi::PipeCompare::kLess;
    rs.cull = abi::PipeCull::kNone;
    sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth, {0, 0, 0, 1}, 1.0f);
    sc.draw(PipePrim::kTriangles, 15);
    sc.vbuf(1, buf(col[1], 1), 4); // towards the viewer: the copy wins
    rs.flags |= abi::kPipeRsOffsetFill, rs.offset_factor = -1.0f, rs.offset_units = -2.0f;
    sc.draw(PipePrim::kTriangles, 15);
    sc.vbuf(1, buf(col[2], 1), 4); // away: it loses
    rs.offset_factor = 1.5f, rs.offset_units = 4.0f;
    sc.draw(PipePrim::kTriangles, 15);
    compare(sc, "polygon offset", 0);
    // polygon modes, line and point faces offset towards the viewer over the filled copies; points with sprite rules:
    // the driver does not snap the vertices of polygon mode POINT to GL 2.1's grid (deviation, as amd-r600)
    sc.vbuf(1, buf(col[1], 1), 4);
    rs.flags = abi::kPipeRsPointSprite | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint, rs.offset_factor = -1.0f, rs.offset_units = -2.0f;
    rs.poly_front = abi::PipePolyMode::kLine, rs.poly_back = abi::PipePolyMode::kPoint;
    rs.line_width = float(1 + rnd() % 3), rs.point_size = float(2 + rnd() % 3);
    sc.draw(PipePrim::kTriangles, 15);
    sc.draw(PipePrim::kQuads, 8, 16);
    sc.draw(PipePrim::kPolygon, 6, 24);
    rs.flags |= abi::kPipeRsFlatShade;
    rs.poly_front = abi::PipePolyMode::kPoint, rs.poly_back = abi::PipePolyMode::kLine;
    sc.draw(PipePrim::kQuadStrip, 8, 32);
    sc.draw(PipePrim::kTriangleFan, 6, 40);
    compare(sc, "polygon modes", 7);
    // hidden lines: the filled faces pushed back, the edges of the same faces on top
    rs.flags = abi::kPipeRsOffsetFill, rs.offset_factor = 1.0f, rs.offset_units = 1.0f, rs.line_width = 1.0f;
    rs.poly_front = rs.poly_back = abi::PipePolyMode::kFill;
    sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth, {0, 0, 0, 1}, 1.0f);
    sc.vbuf(1, buf(col[0], 1), 4);
    sc.draw(PipePrim::kQuads, 16, 16);
    rs.flags = 0, rs.poly_front = rs.poly_back = abi::PipePolyMode::kLine;
    ds.depth_func = abi::PipeCompare::kLessEqual;
    sc.vbuf(1, buf(col[2], 1), 4);
    sc.draw(PipePrim::kQuads, 16, 16);
    compare(sc, zfmt == PipeFmt::kZ16Unorm ? "hidden lines Z16" : "hidden lines", 5);
}

// 8-bit indices (odd and even counts), primitive restart with 8, 16 and 32-bit indices on strips, fans and line strips:
// NV4x restarts in hardware, NV3x and 8-bit indices split in the driver; identical images on all three devices.
// Allowances: the line end shift as in case_points_lines on the line strips (snapped line ends: at most 1 over
// 40 seeds x 8 rounds); unsnapped at most 6 there and 8 in the full runs of seeds 2026 and 7920, plus one.
// Float targets (NV4x): values beyond [0, 1] and below 0, drawn colour clears (no CLEAR_SURFACE colour), masked and
// scissored ones, FP16 blending with the half blend colour, FP32 exports of one and two targets; FP32 blending refused
const char* kVsFloat = "attribute vec4 pos; attribute vec4 col; varying vec4 v;\nvoid main() { v = col * 4.0 - 1.0; gl_Position = pos; }\n";
void case_float(PipeFmt fmt, uint32_t targets, float base) {
    if (!g_cfg->curie) return;
    Prog pr;
    if (!program(pr, kVsFloat, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    for (uint32_t i = 0; i < targets; ++i) sc.color(i, fmt);
    std::vector<float> pos, col;
    for (uint32_t i = 0; i < 3 * 24; ++i) {
        pos.insert(pos.end(), {frand(-1.2f, 1.2f), frand(-1.2f, 1.2f), 0, 1});
        for (int k = 0; k < 4; ++k) col.push_back(base + frand(0, 1)); // small gradients: the 1/256 grid moves them
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col), 16);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR32G32B32A32Float);
    sc.clear(abi::kPipeClearColor, {-2.5f, 0.375f, 3.25f + 4 * base, 70000.0f});
    sc.draw(PipePrim::kTriangles, 3 * 8);
    // a masked, scissored clear over part of it
    for (uint32_t i = 0; i < targets; ++i) sc.st.blend[i].color_mask = 0x5;
    sc.st.scissor = {9, 7, 30, 21};
    sc.clear(abi::kPipeClearColor, {1.5f + 4 * base, -7.0f, 0.0f, -0.5f}, 1.0f, 0, true, true);
    for (uint32_t i = 0; i < targets; ++i) sc.st.blend[i].color_mask = 0xf;
    const bool fp32 = fmt != PipeFmt::kR16G16B16A16Float;
    P::Blend& b = sc.st.blend[0];
    b.enable = true;
    b.src_rgb = b.src_a = abi::PipeBlendFactor::kOne, b.dst_rgb = abi::PipeBlendFactor::kConstColor, b.dst_a = abi::PipeBlendFactor::kConstAlpha;
    const float k[4] = {0.5f, 2.0f, -1.0f, 0.25f};
    std::memcpy(sc.st.blend_color, k, sizeof(k));
    P::State a, r;
    sc.states(a, r);
    P::Draw d;
    d.prim = PipePrim::kTriangles, d.count = 3 * 8, d.first = 3 * 8;
    if (fp32) {
        check(!dev()->pipe_draw_supported(dev(), a, d), "blending into FP32 accepted");
        b.enable = false;
    }
    sc.draw(PipePrim::kTriangles, 3 * 8, 3 * 8);
    b.enable = false;
    sc.draw(PipePrim::kTriangles, 3 * 8, 3 * 16);
    const uint32_t caps = dev()->pipe_fmt_caps(dev(), fmt);
    check((caps & abi::kFmtCapRender) && !(caps & abi::kFmtCapBlend) == fp32, "format caps %#x", caps);
    abi::PipeCaps pc{};
    dev()->pipe_caps(dev(), pc);
    check(pc.features & abi::kPipeFeatRtFloat, "float targets not in the caps");
    compare(sc, "float", 0);
}

// Float targets where the vertex grid cannot matter: one triangle over the whole target with a uniform colour, then
// FP16 blending of known values; FP32 exact, FP16 to one ulp (H against R exports, half rounding)
void case_float_exact(PipeFmt fmt) {
    if (!g_cfg->curie) return;
    Prog pr;
    if (!program(pr, "attribute vec4 pos;\nvoid main() { gl_Position = pos; }\n", "uniform vec4 c;\nvoid main() { gl_FragColor = c; }\n"))
        return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, fmt);
    const std::vector<float> pos = {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1};
    sc.vbuf(0, buf(pos), 16);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float);
    const bool fp16 = fmt == PipeFmt::kR16G16B16A16Float;
    sc.clear(abi::kPipeClearColor, {0.0f, 0.0f, 0.0f, 0.0f});
    sc.st.scissor_en = true, sc.st.scissor = {1, 0, sc.w - 1, sc.h}; // column 0 keeps the clear: something drawn shows
    if (fp16) set_f(pr, "c", {-2.5f, 0.375f, 1000.0f, 3.0f / 7.0f}); // the last one rounds to a half
    else set_f(pr, "c", {70000.5f, -3.25f, 1e-7f, 123456.789f});
    sc.draw(PipePrim::kTriangles, 3);
    if (fp16) {
        P::Blend& b = sc.st.blend[0];
        b.enable = true;
        b.src_rgb = b.src_a = abi::PipeBlendFactor::kOne, b.dst_rgb = abi::PipeBlendFactor::kConstColor, b.dst_a = abi::PipeBlendFactor::kConstAlpha;
        const float k[4] = {0.5f, 2.0f, -1.0f, 0.25f};
        std::memcpy(sc.st.blend_color, k, sizeof(k));
        set_f(pr, "c", {1.25f, -0.125f, 24.0f, 0.5f});
        sc.draw(PipePrim::kTriangles, 3);
    }
    g_float_exact = true;
    compare(sc, "float exact", 0);
    g_float_exact = false;
}

// Shadow samplers: a depth buffer written through the CPU, sampled with each comparison, nearest and linear
// (compare before filtering), projected, swizzled to luminance; never / always as remap constants
Tex depth_texture(PipeFmt fmt, uint32_t w, uint32_t h, const std::function<double(uint32_t, uint32_t)>& depth) {
    Tex t;
    P::Texture& c = t.card;
    const uint32_t bpe = P::fmt_info(fmt).bytes;
    c.fmt = fmt, c.target = abi::PipeTexTarget::k2D, c.width = w, c.height = h, c.levels = 1, c.driver_zs = true;
    const uint64_t bytes = dev()->pipe_zs_size(dev(), fmt, w, h, w * bpe);
    check(bytes != 0, "pipe_zs_size");
    c.mem = {alloc(bytes, dev()->pipe_zs_align(dev(), fmt, w, h, w * bpe)), bytes};
    std::fill_n(g_m->vram.begin() + int64_t(c.mem.vram), bytes, 0); // gpu-srv clears new depth BOs
    t.ref = c;
    t.ref.driver_zs = false, t.ref.pitch = w * bpe, t.ref.mem = {alloc(uint64_t{w} * bpe * h), uint64_t{w} * bpe * h};
    std::vector<uint8_t> rows(size_t{w} * h * bpe);
    for (uint32_t y = 0; y < h; ++y)
        for (uint32_t x = 0; x < w; ++x) {
            const double v = depth(x, y);
            uint8_t* p = &rows[(size_t{y} * w + x) * bpe];
            if (bpe == 2) {
                const uint16_t b = uint16_t(std::lround(v * 65535.0));
                std::memcpy(p, &b, 2);
            } else {
                const uint32_t b = uint32_t(std::lround(v * 16777215.0)) | uint32_t(rnd() & 255) << 24; // stencil above
                std::memcpy(p, &b, 4);
            }
        }
    check(dev()->pipe_tex_write(dev(), c, 0, 0, 0, 0, w, h, rows.data()), "pipe_tex_write depth");
    std::memcpy(&g_ref[t.ref.mem.vram], rows.data(), rows.size());
    return t;
}
void compare_tex(const Scene& sc, uint32_t i, const Tex& t, uint32_t level, uint32_t layer, const char* what, uint32_t allowed);

// The depth texture dt bound as a depth target (depth test, no writes), as an application renders it; with a
// swizzled colour texture of its size the buffer is copied into the swizzled layout first, once
void zs_pass(const Tex& dt, bool swz) {
    const PipeFmt zfmt = dt.card.fmt, cf = zfmt == PipeFmt::kZ16Unorm ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm;
    const uint32_t w = dt.card.width, h = dt.card.height;
    Prog flat;
    if (!program(flat, "attribute vec4 pos;\nvoid main() { gl_Position = pos; }\n", "void main() { gl_FragColor = vec4(0.5, 0.25, 1.0, 1.0); }\n")) return;
    Scene pre(w, h);
    pre.prog = &flat;
    Tex ct;
    if (swz) {
        ct = texture(cf, abi::PipeTexTarget::k2D, w, h, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
            std::memset(o, 0x40, P::fmt_info(cf).bytes);
        }, abi::kTexUseSampled);
        pre.color_tex(0, ct, 0, 0);
    } else {
        pre.color(0, cf);
    }
    Zs z;
    z.card.fmt = z.ref.fmt = zfmt, z.card.width = z.ref.width = w, z.card.height = z.ref.height = h;
    z.card.driver_zs = true, z.card.mem = dt.card.mem, z.ref.pitch = dt.ref.pitch, z.ref.mem = dt.ref.mem;
    pre.zs = &z;
    pre.vbuf(0, buf(std::vector<float>{-1, -1, 0.5f, 1, 1, -1, 0.5f, 1, -1, 1, 0.5f, 1}), 16);
    pre.attrib("pos", 0, PipeFmt::kR32G32B32A32Float);
    pre.st.ds.depth_test = true, pre.st.ds.depth_func = abi::PipeCompare::kAlways;
    const uint64_t moves = g_dev->p3d.zs_relayouts;
    pre.draw(PipePrim::kTriangles, 3);
    if (swz) compare_tex(pre, 0, ct, 0, 0, "depth pass, swizzled colour", 0);
    else compare(pre, "depth pass", 0);
    check(g_dev->p3d.zs_relayouts == moves + (swz ? 1 : 0), "depth pass: %llu layout copies", (unsigned long long)(g_dev->p3d.zs_relayouts - moves));
}

void case_shadow(PipeFmt zfmt, bool swz) {
    for (int proj = 0; proj < 2; ++proj) {
        Prog pr;
        const char* fs = proj ? "uniform sampler2DShadow s; varying vec4 v;\nvoid main() { gl_FragColor = shadow2DProj(s, v); }\n"
                              : "uniform sampler2DShadow s; varying vec4 v;\nvoid main() { gl_FragColor = shadow2D(s, v.xyz); }\n";
        if (!program(pr, "attribute vec4 pos; attribute vec4 tc; varying vec4 v;\nvoid main() { v = tc; gl_Position = pos; }\n", fs)) return;
        const double fx = frand(0.1f, 0.4f), fy = frand(0.1f, 0.4f);
        // a ramp under a small wave: no flat area where a reference ties with several texels at once
        const Tex dt = depth_texture(zfmt, 32, 16, [&](uint32_t x, uint32_t y) {
            return 0.25 + 0.012 * x + 0.015 * y + 0.02 * std::sin(x * fx) * std::cos(y * fy);
        });
        if (swz) zs_pass(dt, true);
        Scene sc;
        sc.prog = &pr;
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        sc.clear(abi::kPipeClearColor, {0.2f, 0.4f, 0.6f, 0.8f});
        for (uint32_t i = 0; i < 8; ++i) {
            // a quad per comparison over a band of the target, texcoords beyond [0, 1] for the wraps, the reference a plane
            const float y0 = -1.0f + 0.25f * float(i), y1 = y0 + 0.25f;
            std::vector<float> pos = {-1, y0, 0, 1, 1, y0, 0, 1, 1, y1, 0, 1, -1, y0, 0, 1, 1, y1, 0, 1, -1, y1, 0, 1};
            std::vector<float> tc;
            float r0 = frand(0.05f, 0.95f), r1 = frand(0.05f, 0.95f), r2 = frand(0.05f, 0.95f);
            // EQUAL and NOTEQUAL: an interpolated r equal to a stored depth is a tie of float rounding (Z16 seed 15849
            // round, r 0.678797603 on the texel); a constant r below (above, projected) all depths of 0.23 .. 0.87
            if (i == uint32_t(abi::PipeCompare::kEqual) || i == uint32_t(abi::PipeCompare::kNotEqual)) r0 = r1 = r2 = proj ? 0.95f : 0.1f;
            // corners off the texel grid: pixel centres exactly on a texel edge flip the nearest texel on rounding
            const float corner[4][3] = {{-0.1537f, -0.0917f, r0}, {1.1291f, -0.0917f, r1}, {1.1291f, 1.1063f, r2}, {-0.1537f, 1.1063f, r0 + r2 - r1}};
            for (int k : {0, 1, 2, 0, 2, 3}) {
                const float w = proj ? frand(0.5f, 2.0f) : 1.0f;
                tc.insert(tc.end(), {corner[k][0] * w, corner[k][1] * w, corner[k][2] * w, w});
            }
            sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(tc), 16);
            sc.st.nattrib = 0;
            sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("tc", 1, PipeFmt::kR32G32B32A32Float);
            P::Sampler smp;
            smp.compare = i;
            smp.min = smp.mag = rnd() & 1 ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
            smp.mip = abi::PipeMipFilter::kNone;
            const abi::PipeWrap wr = rnd() & 1 && g_cfg->curie ? abi::PipeWrap::kRepeat : abi::PipeWrap::kClampToEdge; // NV3x: edge only
            smp.wrap[0] = smp.wrap[1] = wr;
            sc.tex.clear();
            static const uint8_t kLum[4] = {abi::kPipeSwzR, abi::kPipeSwzR, abi::kPipeSwzR, abi::kPipeSwz1};
            sc.sampler("s", dt, smp, i & 1 ? kLum : nullptr);
            sc.draw(PipePrim::kTriangles, 6);
        }
        compare(sc, proj ? "shadow projected" : "shadow", 0);
    }
}

// Depth buffers read without comparison (Z24S8 through A8R8G8B8 bytes, Z16 through A8L8, on the RSX X16 at FP16
// precision): nearest to 1 ulp of the stored value over 2^24 - 1 (2^16 - 1) on FP32 targets, bilinear by four taps
// (X16: the unit), view swizzles, after a pass with the buffer as depth target; NV3x into unorm
// channels as d, fract(256 d), fract(65536 d) (nearest)
void case_zread(PipeFmt zfmt, bool swz) {
    const bool c40 = g_cfg->curie;
    Prog pr;
    const char* fs = c40 ? "uniform sampler2D s; varying vec4 v;\nvoid main() { gl_FragColor = texture2D(s, v.xy); }\n"
                         : "uniform sampler2D s; uniform vec2 k; varying vec4 v;\nvoid main() { vec4 t = texture2D(s, v.xy);\n"
                           "  gl_FragColor = vec4(t.r, fract(t.r * k.x), fract(t.r * k.y), t.a); }\n";
    if (!program(pr, "attribute vec4 pos; attribute vec4 tc; varying vec4 v;\nvoid main() { v = tc; gl_Position = pos; }\n", fs)) return;
    // the lower bytes away from 0 and 255: the NV3x fract channels do not wrap at a ulp
    const Tex dt = depth_texture(zfmt, 32, 16, [&](uint32_t, uint32_t) {
        return double((rnd() & 255) << 16 | (32 + rnd() % 192) << 8 | (32 + rnd() % 192)) / 16777215.0;
    });
    zs_pass(dt, swz);
    for (int lin = 0; lin < 2; ++lin) {
        Scene sc;
        sc.prog = &pr;
        sc.color(0, c40 ? PipeFmt::kR32G32B32A32Float : PipeFmt::kB8G8R8A8Unorm);
        sc.clear(abi::kPipeClearColor, {0.25f, 0.5f, 0.75f, 1.0f});
        const std::vector<float> pos = {-1, -1, 0, 1, 1, -1, 0, 1, 1, 1, 0, 1, -1, -1, 0, 1, 1, 1, 0, 1, -1, 1, 0, 1};
        // off the texel grid (see case_shadow); linear: beyond the edges for the wraps
        const float s0 = lin ? -0.1537f : 0.0071f, s1 = lin ? 1.1291f : 0.9913f, t0 = lin ? -0.0917f : 0.0113f, t1 = lin ? 1.1063f : 0.9877f;
        const std::vector<float> tc = {s0, t0, 0, 1, s1, t0, 0, 1, s1, t1, 0, 1, s0, t0, 0, 1, s1, t1, 0, 1, s0, t1, 0, 1};
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(tc), 16);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("tc", 1, PipeFmt::kR32G32B32A32Float);
        P::Sampler smp;
        smp.min = smp.mag = lin ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
        smp.mip = abi::PipeMipFilter::kNone;
        smp.wrap[0] = smp.wrap[1] = lin && c40 && rnd() & 1 ? abi::PipeWrap::kRepeat : abi::PipeWrap::kClampToEdge;
        static const uint8_t kSwz[3][4] = {{0, 1, 2, 3}, {0, 0, 0, abi::kPipeSwz1}, {abi::kPipeSwz0, abi::kPipeSwz0, abi::kPipeSwz0, 0}};
        sc.sampler("s", dt, smp, kSwz[rnd() % 3]);
        if (!c40) set_f(pr, "k", {lin ? 1.0f : 256.0f, lin ? 1.0f : 65536.0f}); // bilinear: the low bits of the weights differ
        sc.draw(PipePrim::kTriangles, 6);
        // X16 (RSX Z16): the texel at FP16 precision, 11 significant bits, within half an FP16 ulp: 2^12 FP32 ulps
        // of the value, below 1 at most 2^-12 absolute
        const bool x16 = g_cfg->be && zfmt == PipeFmt::kZ16Unorm;
        g_float_ulps = x16 ? 4097 : 1; // nearest: the depth times a rounded 1 / (2^n - 1)
        // bilinear: interpolated coordinates a few ulps apart, times 32 texels and depth steps up to 1 (measured < 8e-6)
        g_float_abs = lin ? 1e-5 + (x16 ? std::ldexp(1.0, -12) : 0.0) : 0.0;
        compare(sc, lin ? "depth read linear" : "depth read", 0);
        g_float_ulps = 0, g_float_abs = 0;
    }
    // a rectangle, its coordinate computed; NV3x reads rectangles of linear buffers only, a swizzled one goes back first
    Prog rp;
    if (!program(rp, "attribute vec4 pos; attribute vec4 tc; varying vec4 v;\nvoid main() { v = tc; gl_Position = pos; }\n",
                 "#extension GL_ARB_texture_rectangle : enable\nuniform sampler2DRect s; uniform vec2 k; varying vec4 v;\n"
                 "void main() { vec4 t = texture2DRect(s, v.xy * vec2(32.0, 16.0));\n"
                 "  gl_FragColor = vec4(t.r, fract(t.r * k.x), fract(t.r * k.y), t.a); }\n"))
        return;
    Tex rt = dt;
    rt.card.target = rt.ref.target = abi::PipeTexTarget::kRect;
    Scene sc;
    sc.prog = &rp;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    sc.clear(abi::kPipeClearColor, {0.25f, 0.5f, 0.75f, 1.0f});
    sc.vbuf(0, buf(std::vector<float>{-1, -1, 0, 1, 1, -1, 0, 1, 1, 1, 0, 1, -1, -1, 0, 1, 1, 1, 0, 1, -1, 1, 0, 1}), 16);
    sc.vbuf(1, buf(std::vector<float>{0.0071f, 0.0113f, 0, 1, 0.9913f, 0.0113f, 0, 1, 0.9913f, 0.9877f, 0, 1,
                                      0.0071f, 0.0113f, 0, 1, 0.9913f, 0.9877f, 0, 1, 0.0071f, 0.9877f, 0, 1}), 16);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("tc", 1, PipeFmt::kR32G32B32A32Float);
    P::Sampler smp;
    smp.min = smp.mag = abi::PipeFilter::kNearest, smp.mip = abi::PipeMipFilter::kNone;
    smp.wrap[0] = smp.wrap[1] = abi::PipeWrap::kClampToEdge;
    sc.sampler("s", rt, smp);
    set_f(rp, "k", {c40 ? 1.0f : 256.0f, c40 ? 1.0f : 65536.0f});
    g_float_ulps = g_cfg->be && zfmt == PipeFmt::kZ16Unorm ? 4097 : 1; // as above
    const uint64_t moves = g_dev->p3d.zs_relayouts;
    sc.draw(PipePrim::kTriangles, 6);
    compare(sc, "depth read rectangle", 0);
    g_float_ulps = 0;
    check(g_dev->p3d.zs_relayouts == moves + (swz && !c40 ? 1 : 0), "rectangle read: %llu layout copies", (unsigned long long)(g_dev->p3d.zs_relayouts - moves));
}

// A depth buffer with a swizzled colour texture, then a linear colour target, then the texture again: a clear of all
// of it sets the layout, each later change of layout is one copy that the next draws keep (RT_FORMAT has one type
// for colour and zeta)
void case_zs_layout(PipeFmt zfmt) {
    const bool z16 = zfmt == PipeFmt::kZ16Unorm;
    const PipeFmt cf = z16 ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm;
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    const Tex t = texture(cf, abi::PipeTexTarget::k2D, 32, 32, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
        std::memset(o, 0x30, P::fmt_info(cf).bytes);
    }, abi::kTexUseSampled);
    Zs z = depth_target(zfmt, 32, 32);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 3 * 36; ++i) { // on the software pipe's grid (see case_query)
        const float x = std::round((frand(-1, 1) + 1) * 4096) / 4096 - 1, y = std::round((frand(-1, 1) + 1) * 4096) / 4096 - 1;
        pos.insert(pos.end(), {x, y, frand(-1, 1), 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    auto setup = [&](Scene& sc) {
        sc.prog = &pr, sc.zs = &z;
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
    };
    const uint64_t start = g_dev->p3d.zs_relayouts;
    auto copies = [&] { return (unsigned long long)(g_dev->p3d.zs_relayouts - start); };
    Scene sw(32, 32), lin(32, 32);
    sw.color_tex(0, t, 0, 0), setup(sw);
    lin.color(0, cf), setup(lin);
    sw.clear(abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil, {0.25f, 0.5f, 0.75f, 1.0f}, 0.8f, 0x5a);
    sw.draw(PipePrim::kTriangles, 18), sw.draw(PipePrim::kTriangles, 18, 18);
    compare_tex(sw, 0, t, 0, 0, "swizzled depth", 0);
    check(copies() == 0, "a whole clear sets the layout: %llu copies", copies());
    lin.clear(abi::kPipeClearColor, {0.5f, 0.25f, 0.0f, 1.0f});
    lin.draw(PipePrim::kTriangles, 18, 36), lin.draw(PipePrim::kTriangles, 18, 54);
    compare(lin, "depth buffer made linear", 0);
    check(copies() == 1, "to linear: %llu copies", copies());
    sw.draw(PipePrim::kTriangles, 18, 72), sw.draw(PipePrim::kTriangles, 18, 90);
    compare_tex(sw, 0, t, 0, 0, "depth buffer swizzled again", 0);
    check(copies() == 2, "swizzled again: %llu copies", copies());
    // depth alone keeps the layout it has
    Scene dz(32, 32);
    setup(dz);
    dz.draw(PipePrim::kTriangles, 18, 18);
    sw.draw(PipePrim::kTriangles, 18, 36);
    compare_tex(sw, 0, t, 0, 0, "after a depth-only draw", 0);
    check(copies() == 2, "depth-only draw: %llu copies", copies());
    // a depth-only clear of part of it keeps the rest: a copy
    lin.st.scissor.x = 4, lin.st.scissor.y = 6, lin.st.scissor.w = 20, lin.st.scissor.h = 17;
    lin.clear(abi::kPipeClearColor | abi::kPipeClearDepth, {0.0f, 0.5f, 0.25f, 1.0f}, 0.3f, 0, true);
    check(copies() == 3, "partial clear: %llu copies", copies());
    lin.draw(PipePrim::kTriangles, 36, 0);
    compare(lin, "after a partial clear", 0);
    // a size other than the swizzled colour's: declined, the layout unchanged
    Zs big = depth_target(zfmt, 64, 32);
    sw.zs = &big;
    P::State a, b;
    sw.states(a, b);
    P::Draw dr;
    dr.prim = PipePrim::kTriangles, dr.count = 3;
    check(!dev()->pipe_draw_supported(dev(), a, dr), "swizzled colour with a larger depth buffer declined");
}

// Every value through both copies and back, in both ROP rounding modes: Z16 all 2^16 words, Z24S8 a dense sweep
void case_zs_exact(PipeFmt zfmt) {
    const bool z16 = zfmt == PipeFmt::kZ16Unorm;
    const PipeFmt cf = z16 ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm;
    const uint32_t w = z16 ? 256 : 128, h = z16 ? 256 : 128, bpe = z16 ? 2 : 4;
    Prog flat;
    if (!program(flat, "attribute vec4 pos;\nvoid main() { gl_Position = pos; }\n", "void main() { gl_FragColor = vec4(1.0); }\n")) return;
    std::vector<uint8_t> rows(size_t{w} * h * bpe), back(rows.size());
    for (uint32_t i = 0; i < w * h; ++i) {
        if (z16) {
            const uint16_t v = uint16_t(i);
            std::memcpy(&rows[2 * i], &v, 2);
        } else {
            const uint32_t v = (i << 10 | ((i * 0x9e3779b1u) >> 22)) & 0xffffffu; // all upper 14 bits, low bits spread
            const uint32_t word = v | ((i * 151u + (i >> 8)) & 255u) << 24;   // stencil above
            std::memcpy(&rows[4 * i], &word, 4);
        }
    }
    for (int down = 0; down < 2; ++down) {
        g_m->cfg.round_down = down;
        const Tex ct = texture(cf, abi::PipeTexTarget::k2D, w, h, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
            std::memset(o, 0, bpe);
        }, abi::kTexUseSampled);
        Zs z = depth_target(zfmt, w, h);
        P::Texture zt;
        zt.fmt = zfmt, zt.width = w, zt.height = h, zt.driver_zs = true, zt.mem = z.card.mem;
        check(dev()->pipe_tex_write(dev(), zt, 0, 0, 0, 0, w, h, rows.data()), "pipe_tex_write depth");
        const uint64_t moves = g_dev->p3d.zs_relayouts;
        for (int pass = 0; pass < 2; ++pass) {
            // a draw that passes nothing: only the layout changes
            Scene sc(w, h);
            sc.prog = &flat, sc.zs = &z;
            if (!pass) sc.color_tex(0, ct, 0, 0);
            else sc.color(0, cf);
            sc.vbuf(0, buf(std::vector<float>{-1, -1, 0.5f, 1, 1, -1, 0.5f, 1, -1, 1, 0.5f, 1}), 16);
            sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float);
            sc.st.ds.depth_test = true, sc.st.ds.depth_func = abi::PipeCompare::kNever;
            sc.draw(PipePrim::kTriangles, 3);
            finish();
            check(dev()->pipe_tex_read(dev(), zt, 0, 0, 0, 0, w, h, back.data()), "pipe_tex_read depth");
            uint32_t bad = 0, first = 0;
            for (uint32_t i = 0; i < w * h; ++i)
                if (std::memcmp(&rows[i * bpe], &back[i * bpe], bpe) && !bad++) first = i;
            check(!bad, "%s, rounding %s: %u of %u values differ, first %u", pass ? "to linear" : "to swizzled", down ? "down" : "nearest", bad, w * h, first);
            check(g_dev->p3d.zs_relayouts == moves + pass + 1, "one copy per change");
        }
    }
    g_m->cfg.round_down = false;
}

// A level and layer of a texture as blit surface: the card's in its driver layout, the reference's linear rows
void tex_surfaces(const Tex& t, uint32_t level, uint32_t layer, P::Surface& c, P::Surface& r) {
    c = {}, r = {};
    c.fmt = r.fmt = t.card.fmt, c.width = r.width = std::max(1u, t.card.width >> level), c.height = r.height = std::max(1u, t.card.height >> level);
    c.target = t.card.target, c.level = level, c.layer = layer, c.mem = t.card.mem;
    c.tex_width = t.card.width, c.tex_height = t.card.height, c.depth = t.card.depth, c.levels = t.card.levels, c.use = t.card.use;
    r.pitch = P::linear_pitch(t.ref, level);
    r.mem = {t.ref.mem.vram + P::linear_offset(t.ref, level, layer), uint64_t{r.pitch} * r.height};
}

// Colour blits as draws (pipe_blit_region, pipe_blit) against the software pipe's: sources swizzled and linear
// levels, cube faces, 3D slices and linear surfaces; unscaled nearest copies exact under rounding and truncating
// stores, scaled, mirrored and clipped ones nearest and linear, format conversions, linear and texture destinations
void case_blits() {
    const bool c40 = g_cfg->curie;
    const PipeFmt srcs[] = {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB5G6R5Unorm, PipeFmt::kB4G4R4A4Unorm,
                            PipeFmt::kB5G5R5A1Unorm, PipeFmt::kR8G8Unorm, PipeFmt::kR16G16B16A16Float};
    const PipeFmt dsts[] = {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kB5G6R5Unorm, PipeFmt::kR16G16B16A16Float};
    auto fill = [](PipeFmt f) {
        return [f](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
            const uint32_t bpe = P::fmt_info(f).bytes;
            for (uint32_t k = 0; k < bpe; ++k) o[k] = uint8_t(rnd() >> 24);
            if (f == PipeFmt::kR16G16B16A16Float)
                for (uint32_t k = 0; k < 4; ++k) o[2 * k + 1] = uint8_t(0x30 + (rnd() >> 29)); // finite, 0.125 .. 1
        };
    };
    for (uint32_t round = 0; round < 12; ++round) {
        const PipeFmt sf = srcs[rnd() % (c40 ? 7 : 6)], df = round < 4 ? (sf == PipeFmt::kB5G6R5Unorm ? sf : PipeFmt::kB8G8R8A8Unorm)
                                                                       : dsts[rnd() % (c40 ? 3 : 2)];
        // the source: 0 swizzled 2D level, 1 linear (NPOT on NV4x, a rectangle on NV3x), 2 cube face, 3 3D slice
        const uint32_t kind = rnd() % 4;
        const uint32_t sw = kind == 1 ? (c40 ? 13u + rnd() % 8 : 16u) : 16u, sh = kind == 1 ? 9u + rnd() % 8 : 16u;
        const abi::PipeTexTarget tg = kind == 1 ? (c40 ? abi::PipeTexTarget::k2D : abi::PipeTexTarget::kRect)
                                      : kind == 2 ? abi::PipeTexTarget::kCube : kind == 3 ? abi::PipeTexTarget::k3D : abi::PipeTexTarget::k2D;
        // float textures: no 3D layout; float cube faces are swizzled, a 2D view of them would be linear (declined)
        if (kind >= 2 && sf == PipeFmt::kR16G16B16A16Float) continue;
        const uint32_t levels = kind == 1 ? 1 : 3, depth = kind == 2 ? 6 : kind == 3 ? 4 : 1;
        const Tex t = texture(sf, tg, sw, sh, depth, levels, fill(sf), kind == 1 && c40 ? abi::kTexUseTarget : 0u);
        const uint32_t level = kind == 1 ? 0 : rnd() % 2, layer = kind == 2 ? rnd() % 6 : kind == 3 ? rnd() % std::max(1u, depth >> level) : 0;
        P::Surface sc, sr;
        tex_surfaces(t, level, layer, sc, sr);
        const uint32_t w = sc.width, h = sc.height;
        Scene dst(24, 20);
        dst.color(0, df);
        dst.clear(abi::kPipeClearColor, {0.3f, 0.6f, 0.1f, 0.8f});
        P::Blit bl;
        const bool exact = round < 4;
        bl.filter = !exact && rnd() % 2 ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
        int32_t bw = 1 + int32_t(rnd() % w), bh = 1 + int32_t(rnd() % h);
        // scaled nearest: odd source spans put no pixel centre on a texel edge ((2x + 1) bw / 2 dw is no integer), where
        // the hardware's interpolated coordinate and the reference's integer steps may pick either texel
        if (!exact && bl.filter == abi::PipeFilter::kNearest) bw -= 1 - (bw & 1), bh -= 1 - (bh & 1);
        const int32_t sx = int32_t(rnd() % (w - bw + 1)), sy = int32_t(rnd() % (h - bh + 1));
        // scaled: a destination of another size, partly outside the target; mirrored by swapped source edges
        const int32_t dw = exact ? bw : 1 + int32_t(rnd() % 30), dh = exact ? bh : 1 + int32_t(rnd() % 26);
        const int32_t dx = int32_t(rnd() % 24) - (exact ? 0 : std::min(4, dw - 1)), dy = int32_t(rnd() % 20) - (exact ? 0 : std::min(4, dh - 1));
        const bool mx = rnd() % 3 == 0, my = rnd() % 3 == 0;
        bl.dst[0] = dx, bl.dst[1] = dy, bl.dst[2] = dx + dw, bl.dst[3] = dy + dh;
        bl.src[0] = mx ? sx + bw : sx, bl.src[2] = mx ? sx : sx + bw, bl.src[1] = my ? sy + bh : sy, bl.src[3] = my ? sy : sy + bh;
        bl.clip = {0, 0, 24, 20};
        for (int down = 0; down < (exact ? 2 : 1); ++down) {
            g_m->cfg.round_down = down;
            dev()->pipe_reason = nullptr;
            const uint64_t before = g_dev->p3d.blit_draws;
            check(dev()->pipe_blit_region(dev(), dst.st.color[0], sc, bl), "blit declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
            check(gpu::sw::sw_pipe_blit_region(g_ref.data(), g_ref.size(), dst.st.color[0], sr, bl), "software blit");
            check(g_dev->p3d.blit_draws == before + 1 || P::blit_span(bl, 0, 24, w).empty() || P::blit_span(bl, 1, 20, h).empty(), "blit drawn");
            char what[128];
            std::snprintf(what, sizeof(what), "blit fmt %u to %u, kind %u, %dx%d at %d,%d from %dx%d at %d,%d%s%s%s%s", unsigned(sf), unsigned(df),
                          kind, dw, dh, dx, dy, bw, bh, sx, sy, mx ? ", mirrored x" : "", my ? ", mirrored y" : "",
                          bl.filter == abi::PipeFilter::kLinear ? ", linear" : "", down ? ", truncating" : "");
            // copies bit exact where the texels convert to the target's fields exactly (8 and 4-bit channels, R5G6B5 to
            // itself); 5-bit channels into 8 bits within an LSB: 20 / 31 is 164.516 of 255, and FP16 texels (RSX 16-bit
            // formats) land below 164.5 (seed 7930)
            const bool bits = sf == df || sf == PipeFmt::kB8G8R8A8Unorm || sf == PipeFmt::kR8G8B8A8Unorm || sf == PipeFmt::kR8G8Unorm ||
                              sf == PipeFmt::kB4G4R4A4Unorm;
            compare(dst, what, 0, exact && bits ? 0.0 : 1.0);
        }
        g_m->cfg.round_down = false;
    }
    // pipe_blit, into a swizzled level, mirrored
    const Tex src = texture(PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 16, 16, 1, 1, fill(PipeFmt::kB8G8R8A8Unorm));
    const Tex out = texture(PipeFmt::kB8G8R8A8Unorm, abi::PipeTexTarget::k2D, 16, 8, 1, 2, fill(PipeFmt::kB8G8R8A8Unorm));
    P::Surface sc, sr, oc, orf;
    tex_surfaces(src, 0, 0, sc, sr), tex_surfaces(out, 0, 0, oc, orf);
    const P::Rect dr{2, 1, 12, 6}, srr{3, 4, 12, 6};
    dev()->pipe_reason = nullptr;
    check(dev()->pipe_blit(dev(), oc, dr, sc, srr, abi::PipeFilter::kNearest, true, false), "pipe_blit declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
    check(gpu::sw::sw_pipe_blit_region(g_ref.data(), g_ref.size(), orf, sr, n::blit_of(dr, srr, abi::PipeFilter::kNearest, true, false)),
          "software pipe_blit");
    Scene sc2(16, 8);
    sc2.color_tex(0, out, 0, 0);
    compare_tex(sc2, 0, out, 0, 0, "pipe_blit into a swizzled level", 0);
}

// The depth buffer z read back against its reference words
void compare_zs(const Zs& z, const char* what) {
    finish();
    const uint32_t bpe = P::fmt_info(z.card.fmt).bytes, n = z.card.width * z.card.height;
    std::vector<uint8_t> back(size_t{n} * bpe);
    P::Texture zt;
    zt.fmt = z.card.fmt, zt.width = z.card.width, zt.height = z.card.height, zt.driver_zs = true, zt.mem = z.card.mem;
    check(dev()->pipe_tex_read(dev(), zt, 0, 0, 0, 0, zt.width, zt.height, back.data()), "pipe_tex_read depth");
    uint32_t bad = 0, first = 0;
    for (uint32_t i = 0; i < n; ++i)
        if (std::memcmp(&back[size_t{i} * bpe], &g_ref[z.ref.mem.vram + uint64_t{i} * bpe], bpe) && !bad++) first = i;
    check(!bad, "%s: %u of %u words differ, first at %u,%u", what, bad, n, first % zt.width, first / zt.width);
}

// Depth and stencil blits (pipe_blit_region, pipe_blit) as colour draws of the depth words against the software pipe's:
// Z16 and Z24S8, linear and swizzled buffers, depth, stencil or both, unscaled and scaled nearest (odd source spans, as
// in case_blits), mirrored; bit exact under both store roundings
void case_zs_blits() {
    Prog flat;
    if (!program(flat, "attribute vec4 pos;\nvoid main() { gl_Position = pos; }\n", "void main() { gl_FragColor = vec4(1.0); }\n")) return;
    // a w x h buffer of random words, swizzled by a draw that passes nothing with a swizzled colour texture bound
    auto buffer = [&](PipeFmt f, uint32_t w, uint32_t h, bool swz) {
        Zs z = depth_target(f, w, h);
        if (swz) {
            const PipeFmt cf = f == PipeFmt::kZ16Unorm ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm;
            const Tex ct = texture(cf, abi::PipeTexTarget::k2D, w, h, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
                std::memset(o, 0, P::fmt_info(cf).bytes);
            }, abi::kTexUseSampled);
            Scene sc(w, h);
            sc.prog = &flat, sc.zs = &z;
            sc.color_tex(0, ct, 0, 0);
            sc.vbuf(0, buf(std::vector<float>{-1, -1, 0.5f, 1, 1, -1, 0.5f, 1, -1, 1, 0.5f, 1}), 16);
            sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float);
            sc.st.ds.depth_test = true, sc.st.ds.depth_func = abi::PipeCompare::kNever;
            sc.draw(PipePrim::kTriangles, 3);
            check(n::zs_swizzled(g_dev, z.card.mem, f, w, h), "depth blits: swizzled buffer");
        }
        std::vector<uint8_t> v(size_t{w} * h * P::fmt_info(f).bytes);
        for (uint8_t& b : v) b = uint8_t(rnd() >> 24);
        P::Texture zt;
        zt.fmt = f, zt.width = w, zt.height = h, zt.driver_zs = true, zt.mem = z.card.mem;
        check(dev()->pipe_tex_write(dev(), zt, 0, 0, 0, 0, w, h, v.data()), "pipe_tex_write depth");
        std::memcpy(&g_ref[z.ref.mem.vram], v.data(), v.size());
        return z;
    };
    for (uint32_t round = 0; round < 16; ++round) {
        const PipeFmt f = rnd() % 2 ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kZ16Unorm;
        const bool sswz = rnd() % 2, dswz = rnd() % 2, exact = round < 6;
        const uint32_t sw = sswz ? 16u : 13u + rnd() % 8, sh = sswz ? 8u : 9u + rnd() % 8, dw0 = dswz ? 32u : 20u + rnd() % 9, dh0 = dswz ? 16u : 14u + rnd() % 5;
        const uint32_t m = f == PipeFmt::kZ16Unorm ? 1u : 1u + rnd() % 3; // depth, stencil or both
        for (int down = 0; down < 2; ++down) {
            g_m->cfg.round_down = down;
            const Zs src = buffer(f, sw, sh, sswz), dst = buffer(f, dw0, dh0, dswz);
            P::Blit bl;
            bl.mask = (m & 1 ? abi::kPipeBlitDepth : 0u) | (m & 2 ? abi::kPipeBlitStencil : 0u);
            int32_t bw = 1 + int32_t(rnd() % sw), bh = 1 + int32_t(rnd() % sh);
            if (!exact) bw -= 1 - (bw & 1), bh -= 1 - (bh & 1);
            const int32_t sx = int32_t(rnd() % (sw - bw + 1)), sy = int32_t(rnd() % (sh - bh + 1));
            const int32_t dw = exact ? bw : 1 + int32_t(rnd() % dw0), dh = exact ? bh : 1 + int32_t(rnd() % dh0);
            const int32_t dx = int32_t(rnd() % (dw0 - std::min<uint32_t>(dw0 - 1, dw) + 0)), dy = int32_t(rnd() % (dh0 - std::min<uint32_t>(dh0 - 1, dh)));
            const bool mx = rnd() % 3 == 0, my = rnd() % 3 == 0;
            bl.dst[0] = dx, bl.dst[1] = dy, bl.dst[2] = dx + dw, bl.dst[3] = dy + dh;
            bl.src[0] = mx ? sx + bw : sx, bl.src[2] = mx ? sx : sx + bw, bl.src[1] = my ? sy + bh : sy, bl.src[3] = my ? sy : sy + bh;
            bl.clip = {0, 0, dw0, dh0};
            dev()->pipe_reason = nullptr;
            const uint64_t before = g_dev->p3d.blit_draws;
            check(dev()->pipe_blit_region(dev(), dst.card, src.card, bl), "depth blit declined: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
            check(gpu::sw::sw_pipe_blit_region(g_ref.data(), g_ref.size(), dst.ref, src.ref, bl), "software depth blit");
            check(g_dev->p3d.blit_draws == before + 1, "depth blit drawn");
            char what[160];
            std::snprintf(what, sizeof(what), "depth blit fmt %u, %s, %s to %s, %dx%d at %d,%d from %dx%d at %d,%d%s%s%s", unsigned(f),
                          m == 1 ? "depth" : m == 2 ? "stencil" : "both", sswz ? "swizzled" : "linear", dswz ? "swizzled" : "linear",
                          dw, dh, dx, dy, bw, bh, sx, sy, mx ? ", mirrored x" : "", my ? ", mirrored y" : "", down ? ", truncating" : "");
            compare_zs(dst, what);
        }
    }
    g_m->cfg.round_down = false;
    // pipe_blit copies depth texels as a whole: linear into swizzled, mirrored in y
    const Zs src = buffer(PipeFmt::kZ24UnormS8Uint, 19, 11, false), dst = buffer(PipeFmt::kZ24UnormS8Uint, 16, 16, true);
    const P::Rect dr{1, 2, 13, 9}, sr{4, 1, 13, 9};
    dev()->pipe_reason = nullptr;
    check(dev()->pipe_blit(dev(), dst.card, dr, src.card, sr, abi::PipeFilter::kNearest, false, true), "depth pipe_blit declined: %s",
          dev()->pipe_reason ? dev()->pipe_reason : "-");
    P::Blit bl = n::blit_of(dr, sr, abi::PipeFilter::kNearest, false, true);
    bl.mask = abi::kPipeBlitDepth | abi::kPipeBlitStencil;
    check(gpu::sw::sw_pipe_blit_region(g_ref.data(), g_ref.size(), dst.ref, src.ref, bl), "software depth blit");
    compare_zs(dst, "depth pipe_blit");
}

// Clears CLEAR_SURFACE can't take, drawn: per-target colour masks (NV4x; NV3x declines), unorm under both store
// roundings and FP16; a partial stencil write mask, alone and with colour and depth; depth with writes off untouched
void case_masked_clears() {
    const bool c40 = g_cfg->curie;
    for (int down = 0; down < 2; ++down) {
        g_m->cfg.round_down = down;
        const PipeFmt f = c40 && down && rnd() % 2 ? PipeFmt::kR16G16B16A16Float : rnd() % 2 ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm;
        const uint32_t n = c40 ? 2 + rnd() % 3 : 2;
        Scene sc(24, 20);
        for (uint32_t i = 0; i < n; ++i) sc.color(i, f);
        sc.clear(abi::kPipeClearColor, {0.1f, 0.2f, 0.3f, 0.4f});
        for (uint32_t i = 0; i < n; ++i) sc.st.blend[i].color_mask = uint8_t(i ? rnd() % 16 : 0x5 + (rnd() % 2) * 8);
        sc.st.blend[1].color_mask = uint8_t(sc.st.blend[0].color_mask ^ (1 + rnd() % 15)); // masks differ
        sc.st.scissor = {uint32_t(rnd() % 8), uint32_t(rnd() % 6), 6 + uint32_t(rnd() % 12), 5 + uint32_t(rnd() % 10)};
        const float c[4] = {float(rnd() % 1000) / 999.0f, float(rnd() % 1000) / 999.0f, float(rnd() % 1000) / 999.0f, float(rnd() % 1000) / 999.0f};
        if (!c40) {
            P::State a = sc.st;
            P::Clear cl;
            cl.mask = abi::kPipeClearColor;
            for (uint32_t i = 0; i < 4; ++i) cl.color[i] = c[i];
            a.scissor_en = true;
            check(!dev()->pipe_clear(dev(), a, cl), "per-target masks declined on NV3x");
            continue;
        }
        const uint64_t draws = g_dev->p3d.clear_draws;
        sc.clear(abi::kPipeClearColor, {c[0], c[1], c[2], c[3]}, 1.0f, 0, true, true);
        check(g_dev->p3d.clear_draws == draws + 1, "per-target masks drawn");
        char what[96];
        std::snprintf(what, sizeof(what), "per-target masks, fmt %u, %u targets%s", unsigned(f), n, down ? ", truncating" : "");
        compare(sc, what, 0);
    }
    g_m->cfg.round_down = false;
    for (uint32_t round = 0; round < 4; ++round) {
        Scene sc(24, 20);
        sc.color(0, PipeFmt::kB8G8R8A8Unorm);
        Zs z = depth_target(PipeFmt::kZ24UnormS8Uint, 24, 20);
        sc.zs = &z;
        sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil, {0, 0, 0, 1}, 0.25f, uint8_t(rnd()));
        const uint8_t wm = uint8_t(1 + rnd() % 254), sv = uint8_t(rnd());
        sc.st.ds.front.writemask = sc.st.ds.back.writemask = wm;
        sc.st.ds.depth_write = round & 1;
        sc.st.blend[0].color_mask = 0xf;
        sc.st.scissor = {uint32_t(rnd() % 8), uint32_t(rnd() % 6), 6 + uint32_t(rnd() % 12), 5 + uint32_t(rnd() % 10)};
        const uint32_t mask = abi::kPipeClearStencil | (round >= 2 ? abi::kPipeClearColor | abi::kPipeClearDepth : 0u);
        const uint64_t draws = g_dev->p3d.clear_draws;
        sc.clear(mask, {0.5f, 0.25f, 0.75f, 1}, 0.75f, sv, round >= 2, true);
        check(g_dev->p3d.clear_draws == draws + 1, "stencil write mask drawn");
        char what[96];
        std::snprintf(what, sizeof(what), "stencil write mask 0x%02x%s%s%s", wm, round >= 2 ? ", colour and depth" : "",
                      round & 1 ? "" : ", depth writes off", round >= 2 ? ", scissored" : "");
        if (round >= 2) compare(sc, what, 0); // colour untouched by stencil alone
        compare_zs(z, what);
    }
    // NV3x has one COLOR_MASK: per-target masks (EXT_draw_buffers2) are not in its caps
    abi::PipeCaps pc{};
    dev()->pipe_caps(dev(), pc);
    check(!(pc.features & (abi::kPipeFeatIndepEnable | abi::kPipeFeatIndepBlend)) == !g_cfg->curie, "per-target masks in the caps");
}

// The copy program alone on the fragment program model, its real words: every R5G6B5 word, A8R8G8B8 words of all
// byte values in every channel, texels and registers at FP16 rounded to nearest and toward zero, unorm stores
// rounding and truncating
bool copy_sweep() {
    uint32_t bad = 0;
    for (int nv40 = 0; nv40 < 2; ++nv40)
        for (int b16 = 0; b16 < 2; ++b16)
            for (int down = 0; down < 2; ++down) {
                uint32_t words[n::kCopyFpWords];
                const uint32_t nw = n::copy_fp(nv40, b16, !nv40 && down, 16, 8, words);
                const std::vector<uint32_t> mem(words, words + nw);
                fpsim::Machine m;
                m.cfg.nv40 = nv40, m.cfg.round_down = down;
                const uint32_t total = b16 ? 1u << 16 : 1u << 20;
                uint32_t vals[4];
                const fpsim::TexFn tex = [&](uint32_t, uint8_t, const float (*)[4], const float (*)[4], const float (*)[4], float (*res)[4]) {
                    for (int l = 0; l < 4; ++l) {
                        const uint32_t v = vals[l];
                        const float c[4] = {b16 ? float(v & 31) / 31 : float(v & 255) / 255, b16 ? float(v >> 5 & 63) / 63 : float(v >> 8 & 255) / 255,
                                            b16 ? float(v >> 11 & 31) / 31 : float(v >> 16 & 255) / 255, b16 ? 1.0f : float(v >> 24) / 255};
                        for (int k = 0; k < 4; ++k) res[l][k] = fpsim::half_conv(c[k], down);
                    }
                };
                auto unorm = [&](float v, uint32_t bits) {
                    const float x = std::fmin(std::fmax(v, 0.0f), 1.0f) * float((1u << bits) - 1);
                    return uint32_t(down ? std::floor(x) : std::lround(x));
                };
                fpsim::Quad q{};
                for (uint32_t i = 0; i < total; i += 4) {
                    for (uint32_t l = 0; l < 4; ++l) {
                        const uint32_t j = i + l;
                        vals[l] = b16 ? j : j * 0x0001010fu ^ (j >> 4) * 0x01000000u ^ (j & 15) << 20; // every byte in every channel
                    }
                    if (!m.run(mem, n::copy_fp_control(nv40), q, tex)) return check(false, "copy program: %s", m.err.c_str());
                    for (uint32_t l = 0; l < 4; ++l) {
                        const float* c = m.color[0][l];
                        const uint32_t got = b16 ? unorm(c[0], 5) << 11 | unorm(c[1], 6) << 5 | unorm(c[2], 5)
                                                 : unorm(c[3], 8) << 24 | unorm(c[0], 8) << 16 | unorm(c[1], 8) << 8 | unorm(c[2], 8);
                        if (got != vals[l] && bad++ < 4)
                            check(false, "copy program %s %s rounding %s: %08x became %08x", nv40 ? "NV40" : "NV30", b16 ? "R5G6B5" : "A8R8G8B8",
                                  down ? "down" : "nearest", vals[l], got);
                    }
                }
            }
    return check(!bad, "copy program: %u values changed", bad);
}

// Occlusion queries: intervals of draws that count (depth and stencil tests, discards), draws that do not and
// clears between them, two intervals of one query summed, and more ended intervals than the area has reports
// sRGB textures decoded when sampled, dark texels (the steep part of the curve): NV4x on FP32 targets within half
// an FP16 ulp (fixed-point texels reach the program as FP16), NV3x amplified 4 times into unorm channels
void case_srgb(PipeFmt fmt) {
    const bool c40 = g_cfg->curie;
    Prog pr;
    if (!program(pr, "attribute vec4 pos; attribute vec4 tc; varying vec4 v;\nvoid main() { v = tc; gl_Position = pos; }\n",
                 c40 ? "uniform sampler2D s; varying vec4 v;\nvoid main() { gl_FragColor = texture2D(s, v.xy); }\n"
                     : "uniform sampler2D s; varying vec4 v;\nvoid main() { vec4 t = texture2D(s, v.xy); gl_FragColor = vec4(t.rgb * 4.0, t.a); }\n"))
        return;
    const Tex tx = texture(fmt, abi::PipeTexTarget::k2D, 16, 16, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) {
        for (int k = 0; k < 3; ++k) o[k] = uint8_t(c40 ? rnd() >> 24 : rnd() % 131); // NV3x: 4 times the decoded value below 1
        o[3] = uint8_t(rnd() >> 24);
    });
    for (int lin = 0; lin < 2; ++lin) {
        Scene sc;
        sc.prog = &pr;
        sc.color(0, c40 ? PipeFmt::kR32G32B32A32Float : PipeFmt::kB8G8R8A8Unorm);
        const std::vector<float> pos = {-1, -1, 0, 1, 1, -1, 0, 1, 1, 1, 0, 1, -1, -1, 0, 1, 1, 1, 0, 1, -1, 1, 0, 1};
        const std::vector<float> tc = {0.0071f, 0.0113f, 0, 1, 0.9913f, 0.0113f, 0, 1, 0.9913f, 0.9877f, 0, 1,
                                       0.0071f, 0.0113f, 0, 1, 0.9913f, 0.9877f, 0, 1, 0.0071f, 0.9877f, 0, 1};
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(tc), 16);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("tc", 1, PipeFmt::kR32G32B32A32Float);
        P::Sampler smp;
        smp.min = smp.mag = lin ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
        smp.mip = abi::PipeMipFilter::kNone;
        smp.wrap[0] = smp.wrap[1] = abi::PipeWrap::kClampToEdge;
        sc.sampler("s", tx, smp);
        sc.draw(PipePrim::kTriangles, 6);
        // half an FP16 ulp: 2^12 FP32 ulps; bilinear: of the larger texel, and weights a few ulps apart (see case_zread)
        g_float_ulps = 4097, g_float_abs = lin ? std::ldexp(1.0, -12) + 1e-5 : 0.0;
        compare(sc, lin ? "srgb linear" : "srgb", 0);
        g_float_ulps = 0, g_float_abs = 0;
    }
}

// Render targets that are textures in the driver layout: linear rows (NV4x 2D textures made as targets, rectangles,
// NPOT sizes), swizzled levels and cube faces, read back through pipe_tex_read against the software pipe's rows
void compare_tex(const Scene& sc, uint32_t i, const Tex& t, uint32_t level, uint32_t layer, const char* what, uint32_t allowed) {
    finish();
    const P::Surface& r = sc.ref_color[i];
    const P::FmtInfo& fi = P::fmt_info(r.fmt);
    std::vector<uint8_t> card(size_t{r.width} * r.height * fi.bytes);
    if (!check(dev()->pipe_tex_read(dev(), t.card, level, layer, 0, 0, r.width, r.height, card.data()), "%s: pipe_tex_read", what)) return;
    uint32_t bad = 0, changed = 0;
    for (uint32_t y = 0; y < r.height; ++y)
        for (uint32_t x = 0; x < r.width; ++x) {
            const uint8_t* c = &card[(size_t{y} * r.width + x) * fi.bytes];
            const uint8_t* f = &g_ref[r.mem.vram + uint64_t{y} * r.pitch + uint64_t{x} * fi.bytes];
            bool same = true;
            for (uint32_t k = 0; k < fi.comps; ++k) {
                double tol;
                const double a = component(r.fmt, c, k, tol), b = component(r.fmt, f, k, tol);
                if (!(a == b || std::fabs(a - b) <= tol + 1e-9)) same = false;
            }
            changed += std::memcmp(f, &g_ref[r.mem.vram], fi.bytes) != 0;
            ++g_pixels;
            if (!same && ++bad <= allowed + 4 && bad > allowed) {
                std::string cs, fs; // the pixel's bytes only
                for (uint32_t k = 0; k < fi.bytes; ++k) {
                    char b[8];
                    std::snprintf(b, sizeof(b), "%02x", c[k]), cs += b;
                    std::snprintf(b, sizeof(b), "%02x", f[k]), fs += b;
                }
                std::printf("  %s (%u,%u): card %s, software %s\n", what, x, y, cs.c_str(), fs.c_str());
            }
        }
    check(bad <= allowed, "%s: %u pixels differ (%u allowed)", what, bad, allowed);
    check(changed > 0 || r.width * r.height == 1, "%s: nothing drawn", what); // one pixel: no second colour
}

void case_rt_texture() {
    const bool c40 = g_cfg->curie;
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    struct T {
        abi::PipeTexTarget target;
        uint32_t w, h, levels, use, level, layer;
        bool curie_only, depth;
        PipeFmt fmt = PipeFmt::kB8G8R8A8Unorm;
    };
    const T cases[] = {
        {abi::PipeTexTarget::k2D, 48, 20, 1, 0, 0, 0, true, false},                    // NPOT: linear (NV4x)
        {abi::PipeTexTarget::k2D, 32, 32, 3, abi::kTexUseTarget, 1, 0, true, true},    // target hint: linear (NV4x)
        {abi::PipeTexTarget::kRect, 40, 24, 1, 0, 0, 0, false, true},                  // rectangle: linear
        {abi::PipeTexTarget::k2D, 32, 16, 3, abi::kTexUseSampled, 1, 0, false, false}, // swizzled level
        {abi::PipeTexTarget::kCube, 16, 16, 1, abi::kTexUseSampled, 0, 3, false, false}, // swizzled face
        {abi::PipeTexTarget::k2D, 16, 16, 1, abi::kTexUseSampled, 0, 0, true, true, PipeFmt::kR16G16B16A16Float}, // float: linear
    };
    for (const T& c : cases) {
        if (c.curie_only && !c40) continue;
        char where[96];
        std::snprintf(where, sizeof(where), "rt texture target %u %ux%u level %u layer %u", unsigned(c.target), c.w, c.h, c.level, c.layer);
        const std::string base = g_where;
        g_where += std::string(", ") + where;
        const Tex t = texture(c.fmt, c.target, c.w, c.h, c.target == abi::PipeTexTarget::kCube ? 6 : 1, c.levels,
                              [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) { std::memset(o, 0x30, P::fmt_info(c.fmt).bytes); }, c.use);
        const uint32_t lw = std::max(1u, c.w >> c.level), lh = std::max(1u, c.h >> c.level);
        Scene sc(lw, lh);
        sc.prog = &pr;
        sc.color_tex(0, t, c.level, c.layer);
        Zs z;
        if (c.depth) z = depth_target(PipeFmt::kZ24UnormS8Uint, lw, lh), sc.zs = &z;
        std::vector<float> pos;
        std::vector<uint32_t> col;
        for (uint32_t i = 0; i < 3 * 12; ++i) {
            // on the software pipe's grid (see case_query): 1/256 pixel of this size
            const float x = std::round((frand(-1, 1) + 1) * 128 * lw) / (128 * lw) - 1, y = std::round((frand(-1, 1) + 1) * 128 * lh) / (128 * lh) - 1;
            pos.insert(pos.end(), {x, y, frand(-1, 1), 1.0f});
            col.push_back(rnd() | 0xff000000u);
        }
        sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
        sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
        sc.clear(abi::kPipeClearColor | (c.depth ? abi::kPipeClearDepth : 0u), {0.25f, 0.5f, 0.75f, 1.0f}, 0.8f);
        if (c.depth) sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = abi::PipeCompare::kLess;
        sc.draw(PipePrim::kTriangles, 36);
        compare_tex(sc, 0, t, c.level, c.layer, "rt texture", 0);
        g_where = base;
    }
}

void case_query() {
    Prog pr;
    if (!program(pr, kVsColor, "varying vec4 v;\nvoid main() { if (v.g > 0.75) discard; gl_FragColor = v; }\n")) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    Zs z = depth_target(PipeFmt::kZ24UnormS8Uint, sc.w, sc.h);
    sc.zs = &z;
    std::vector<float> pos;
    std::vector<uint32_t> col;
    // positions on the software pipe's 1/256 pixel grid of the 64 x 48 window, exact in float through the viewport:
    // its snap moves nothing, both rasterize the same triangles (64 / 2 * 256 = 8192, 48 / 2 * 256 / 3 = 2048); one
    // depth per triangle, all different: interpolated depths of two triangles came within 3 of 2^24 (seed 23768
    // nv34), where the model's and the software pipe's float rounding order them differently
    std::vector<uint32_t> order(48);
    for (uint32_t t = 0; t < 48; ++t) order[t] = t;
    for (uint32_t t = 47; t > 0; --t) std::swap(order[t], order[rnd() % (t + 1)]);
    for (uint32_t i = 0; i < 3 * 48; ++i) {
        const float x = std::round((frand(-1, 1) + 1) * 8192) / 8192 - 1, y = std::round((frand(-1, 1) + 1) * 2048) / 2048 - 1;
        pos.insert(pos.end(), {x, y, -0.95f + 1.9f * float(order[i / 3]) / 47.0f, 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor | abi::kPipeClearDepth, {0.2f, 0.2f, 0.2f, 1}, 0.75f);
    P::DepthStencil& ds = sc.st.ds;
    ds.depth_test = ds.depth_write = true, ds.depth_func = abi::PipeCompare::kLess;
    fb::FbDev* b = dev();
    P::Query* q = b->pipe_query_create(b, abi::PipeQueryType::kSamplesPassed, 0);
    if (!check(q != nullptr, "query create")) return;
    uint64_t want = 0;
    for (uint32_t round = 0; round < 2; ++round) {
        check(b->pipe_query_begin(b, q), "query begin");
        sc.st.count_samples = true, sc.ref_samples = 0;
        sc.draw(PipePrim::kTriangles, 24, 72 * round);
        sc.st.count_samples = false;
        sc.draw(PipePrim::kTriangles, 24, 72 * round + 24); // outside the count
        sc.clear(abi::kPipeClearDepth, {}, 0.9f);
        sc.st.count_samples = true;
        sc.draw(PipePrim::kTriangles, 24, 72 * round + 48);
        want += sc.ref_samples;
        check(b->pipe_query_end(b, q), "query end");
    }
    sc.st.count_samples = false;
    uint64_t got = ~0ull;
    check(b->pipe_query_result(b, q, true, got) == fb::QueryState::kReady, "query result");
    finish();
    check(got == want, "samples passed: card %llu, software %llu", (unsigned long long)got, (unsigned long long)want);
    // more intervals than report slots, nothing read in between: slots come back from the ended ones; the sum equals
    // one interval over the same draws (exact: the same rasterization, unlike the software pipe's grid)
    P::Query* r = b->pipe_query_create(b, abi::PipeQueryType::kSamplesPassed, 0);
    P::Query* one = b->pipe_query_create(b, abi::PipeQueryType::kSamplesPassed, 0);
    if (!check(r && one, "query create")) return;
    const uint32_t n = kQueryBytes / 16 + 40;
    ds.depth_test = false;
    for (uint32_t i = 0; i < n; ++i) {
        check(b->pipe_query_begin(b, r), "query begin %u", i);
        sc.st.count_samples = true;
        sc.draw(PipePrim::kTriangles, 3, 3 * (i % 48));
        sc.st.count_samples = false;
        check(b->pipe_query_end(b, r), "query end %u", i);
    }
    check(b->pipe_query_begin(b, one), "query begin");
    sc.st.count_samples = true;
    for (uint32_t i = 0; i < n; ++i) sc.draw(PipePrim::kTriangles, 3, 3 * (i % 48));
    sc.st.count_samples = false;
    check(b->pipe_query_end(b, one), "query end");
    uint64_t got_r = ~0ull, got_one = ~1ull;
    check(b->pipe_query_result(b, r, true, got_r) == fb::QueryState::kReady, "query result");
    check(b->pipe_query_result(b, one, false, got_one) == fb::QueryState::kReady, "query result");
    check(got_r == got_one && got_r > 0, "samples passed, %u intervals %llu, one interval %llu", n, (unsigned long long)got_r,
          (unsigned long long)got_one);
    b->pipe_query_destroy(b, one);
    b->pipe_query_destroy(b, q), b->pipe_query_destroy(b, r);
    compare(sc, "query", 0);
}

void case_indices() {
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc;
    sc.prog = &pr;
    sc.color(0, PipeFmt::kB8G8R8A8Unorm);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 40; ++i) {
        pos.insert(pos.end(), {frand(-1, 1), frand(-1, 1), frand(-0.9f, 0.9f), 1.0f});
        col.push_back(rnd() | 0xff000000u);
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.st.rs.cull = abi::PipeCull::kNone;
    std::vector<uint8_t> i8;
    for (int i = 0; i < 16; ++i) i8.push_back(uint8_t(rnd() % 38)); // base vertex 2 stays in the buffer
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
    sc.st.ib.mem = buf(i8), sc.st.ib.index_bytes = 1;
    sc.draw(PipePrim::kTriangles, 9, 1, true);
    sc.draw(PipePrim::kTriangleStrip, 6, 10, true, 2);
    compare(sc, "8-bit indices", 0);
    // a restart index every few entries
    auto with_restart = [&](uint32_t bytes, uint32_t restart, uint32_t n) {
        std::vector<uint32_t> v;
        for (uint32_t i = 0; i < n; ++i) v.push_back(rnd() % 5 == 0 ? restart : rnd() % 40);
        std::vector<uint8_t> raw(size_t{n} * bytes);
        for (uint32_t i = 0; i < n; ++i)
            for (uint32_t k = 0; k < bytes; ++k) raw[size_t{i} * bytes + k] = uint8_t(v[i] >> (8 * k));
        return buf(raw, bytes);
    };
    sc.st.ib.restart = true;
    const PipePrim prims[3] = {PipePrim::kTriangleStrip, PipePrim::kTriangleFan, PipePrim::kLineStrip};
    const uint32_t sizes[3] = {1, 2, 4}, restarts[3] = {0xff, 0xffff, 7};
    for (uint32_t k = 0; k < 3; ++k) {
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.st.ib.index_bytes = sizes[k], sc.st.ib.restart_index = restarts[k];
        for (uint32_t j = 0; j < 3; ++j) {
            sc.st.ib.mem = with_restart(sizes[k], restarts[k], 24);
            sc.draw(prims[j], 21 + j, 1, true);
        }
        compare(sc, k == 0 ? "restart, 8-bit" : k == 1 ? "restart, 16-bit" : "restart, 32-bit", 9);
    }
    // a restart index wider than the indices never matches (GL 4.6 section 10.3.6): 0x10007 and 0x107 with 16 and
    // 8-bit indices holding 7, the restart index's low bits and a vertex in the buffer, draw every primitive
    for (uint32_t k = 0; k < 2; ++k) {
        sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
        sc.st.ib.index_bytes = sizes[k], sc.st.ib.restart_index = k ? 0x10007 : 0x107;
        std::vector<uint8_t> raw;
        for (uint32_t i = 0; i < 21; ++i) {
            const uint32_t v = i % 4 == 3 ? 7u : rnd() % 40;
            for (uint32_t b = 0; b < sizes[k]; ++b) raw.push_back(uint8_t(v >> (8 * b)));
        }
        sc.st.ib.mem = buf(raw, sizes[k]);
        sc.draw(PipePrim::kTriangleStrip, 21, 0, true);
        compare(sc, k ? "restart index wider than 16-bit indices" : "restart index wider than 8-bit indices", 0);
    }
    sc.st.ib.restart = false;
    // indices the engine wrote: a cleared target as the 8-bit index buffer of the next draw, read while the clear may
    // still be queued (the RSX's target words are big-endian, the reference's not: little-endian devices only)
    if (g_cfg->be) return;
    Scene ix(16, 1);
    ix.color(0, PipeFmt::kB8G8R8A8Unorm);
    ix.clear(abi::kPipeClearColor, {12 / 255.0f, 7 / 255.0f, 3 / 255.0f, 20 / 255.0f}); // bytes 3, 7, 12, 20
    sc.clear(abi::kPipeClearColor, {0, 0, 0, 1});
    sc.st.ib.mem = ix.st.color[0].mem, sc.st.ib.index_bytes = 1;
    sc.draw(PipePrim::kTriangles, 12, 4, true);
    compare(sc, "indices from a cleared target", 0);
}

// A multisampled texture of the driver's layout as a target, its memory 0xa5
P::Texture ms_texture(uint32_t ns, PipeFmt f, uint32_t w, uint32_t h, P::Surface& sf) {
    P::Texture t;
    t.fmt = f, t.target = abi::PipeTexTarget::k2D, t.width = w, t.height = h, t.samples = ns, t.driver_layout = true;
    t.use = abi::kTexUseTarget;
    const uint64_t bytes = dev()->pipe_tex_size(dev(), t);
    if (!check(bytes >= uint64_t{(2 * w * P::fmt_info(f).bytes + 63) & ~63u} * (ns == 4 ? 2 * h : h), "multisampled texture size")) return t;
    t.mem = {alloc(bytes, dev()->pipe_tex_align(dev(), t)), bytes};
    std::fill_n(g_m->vram.begin() + int64_t(t.mem.vram), bytes, 0xa5);
    sf = {};
    sf.mem = t.mem, sf.fmt = f, sf.width = sf.tex_width = w, sf.height = sf.tex_height = h, sf.samples = ns, sf.use = t.use;
    return t;
}
// Sample i of pixel (x, y) of such a colour texture: 2 x 1 or 2 x 2 texels per pixel
void ms_card_sample(const P::Texture& t, uint32_t ns, uint32_t i, uint32_t x, uint32_t y, uint8_t* c) {
    const uint32_t bpe = P::fmt_info(t.fmt).bytes, pitch = (2 * t.width * bpe + 63) & ~63u;
    const uint32_t ry = ns == 4 ? 2 * y + i / 2 : y, rx = 2 * x + (i & 1);
    card_pixel(t.fmt, t.mem.vram + uint64_t{ry} * pitch + uint64_t{rx} * bpe, c);
}

// Multisampled points, smooth or without sprite rules (GL 2.1 section 3.3.3): the samples inside the circle of the
// point's size are covered, alpha unchanged. Fixed and program sizes, polygons drawn as points, a random sample mask,
// blending, alpha to coverage, counted by an occlusion query; pc: a program reading PointCoord with the lower left origin, which flips the
// sample offsets' y. The reference: one single sampled plane per sample with the viewport moved by its position
// (case_msaa), sprites whose program discards outside the circle at PointCoord, and with alpha to coverage below the
// sample's threshold (s + 1/2) / n (the reference's, UNVERIFIED on hardware)
void case_msaa_points(uint32_t ns, bool smooth, bool pcl) {
    abi::PipeCaps caps{};
    dev()->pipe_caps(dev(), caps);
    const PipeFmt fmt = PipeFmt::kB8G8R8A8Unorm;
    const uint32_t w = 64, h = 48, bpe = P::fmt_info(fmt).bytes;
    P::Surface cs;
    const P::Texture ct = ms_texture(ns, fmt, w, h, cs);
    std::vector<P::Surface> rc(ns);
    for (uint32_t i = 0; i < ns; ++i) rc[i] = target(fmt, w, h);
    const char* vs = "attribute vec4 pos; attribute vec4 col; attribute float psz; varying vec4 v; varying float s;\n"
                     "void main() { gl_PointSize = psz; gl_Position = pos; v = col; s = psz; }\n";
    // pcl: PointCoord read without changing the colour, which the card takes at the pixel centre, the reference at the sample
    const bool a2c = rnd() % 2;
    const char* fs_pc = "varying vec4 v;\nvoid main() { if (gl_PointCoord.y > 2.0) discard; gl_FragColor = v; }\n";
    Prog pc;
    std::vector<Prog> pr(ns);
    if (!program(pc, vs, pcl ? fs_pc : kFsColor)) return;
    for (uint32_t i = 0; i < ns; ++i) {
        char fs[320];
        std::snprintf(fs, sizeof(fs), "varying vec4 v; varying float s;\nvoid main() { vec2 d = (gl_PointCoord - 0.5) * s;\n"
                      "  if (dot(d, d) > s * s * 0.25 || v.a < %.9f) discard; gl_FragColor = v; }\n", a2c ? (double(i) + 0.5) / ns : -1.0);
        if (!program(pr[i], vs, fs)) return;
    }
    // parts of 12: fixed sizes (the attribute holds it for the reference), program sizes, polygons as points; the squares
    // within the window, as the reference planes' moved viewports bound the points (seed 11: samples at x 63, y 0)
    std::vector<float> pos;
    float fixed[4];
    for (float& f : fixed) f = float(1 + rnd() % 8) + frand(0.1f, 0.9f);
    for (uint32_t i = 0; i < 48; ++i)
        pos.insert(pos.end(), {frand(-0.78f, 0.78f), frand(-0.78f, 0.78f), 0.0f, 1.0f, frand(0, 1), frand(0, 1), frand(0, 1), frand(0.3f, 1),
                               i / 12 == 2 ? frand(1.2f, 9.0f) : fixed[i / 12]});
    Scene sc(w, h);
    sc.prog = &pc;
    sc.st.color[0] = cs, sc.st.ncolor = 1;
    sc.vbuf(0, buf(pos, 4), 36);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 0, PipeFmt::kR32G32B32A32Float, 16);
    sc.attrib("psz", 0, PipeFmt::kR32Float, 32);
    const uint32_t lower = pcl ? abi::kPipeRsPointSpriteLowerLeft : 0u;
    sc.st.rs.flags = abi::kPipeRsMultisample | (smooth ? abi::kPipeRsPointSmooth : 0u) | lower;
    sc.st.rs.cull = abi::PipeCull::kNone;
    if (rnd() % 2) sc.st.ms.mask = 1 + rnd() % ((1u << ns) - 1);
    sc.st.ms.alpha_to_coverage = a2c;
    if (rnd() % 2) {
        P::Blend& b = sc.st.blend[0];
        b.enable = true, b.src_rgb = b.src_a = abi::PipeBlendFactor::kSrcAlpha, b.dst_rgb = b.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    }
    auto states = [&](P::State& a, P::State& b, uint32_t i) {
        P::State r;
        sc.prog = &pc;
        sc.states(a, r);
        sc.prog = &pr[i];
        sc.states(r, b);
        b.ms.alpha_to_coverage = false;
        b.color[0] = rc[i], b.rs.flags = abi::kPipeRsPointSprite | abi::kPipeRsProgPointSize | lower, b.ms.mask = ~0u;
        b.count_samples = a.count_samples;
        float xy[2];
        P::sample_position(caps, ns, i, xy);
        b.vp.x -= xy[0] - 0.5f, b.vp.y -= xy[1] - 0.5f;
        return (sc.st.ms.mask >> i & 1) != 0;
    };
    {
        P::State a, b;
        P::Clear cl;
        cl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
        const float cc[4] = {0.1f, 0.3f, 0.6f, 0.8f};
        for (uint32_t k = 0; k < 4; ++k) cl.color[k] = cc[k], cl.color_bits[k] = fbits(cc[k]);
        for (uint32_t i = 0; i < ns; ++i) {
            states(a, b, i);
            if (!i) check(dev()->pipe_clear(dev(), a, cl), "multisampled clear: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
            check(gpu::sw::sw_pipe_clear(g_ref.data(), g_ref.size(), b, cl), "software clear");
        }
    }
    fb::FbDev* fd = dev();
    P::Query* q = fd->pipe_query_create(fd, abi::PipeQueryType::kSamplesPassed, 0);
    if (!check(q != nullptr, "query create")) return;
    check(fd->pipe_query_begin(fd, q), "query begin");
    sc.st.count_samples = true;
    uint64_t want = 0, passes = g_dev->p3d.ms_point_passes, draws = 0;
    for (uint32_t part = 0; part < 4; ++part) {
        P::Draw d;
        d.prim = part == 3 ? PipePrim::kTriangles : PipePrim::kPoints, d.count = 12, d.first = 12 * part;
        sc.st.rs.poly_front = sc.st.rs.poly_back = part == 3 ? abi::PipePolyMode::kPoint : abi::PipePolyMode::kFill;
        if (part == 3 && pcl) continue; // the point coordinate with mixed polygon modes: the faces are points only
        if (part == 2) sc.st.rs.flags |= abi::kPipeRsProgPointSize;
        else sc.st.rs.flags &= ~abi::kPipeRsProgPointSize, sc.st.rs.point_size = fixed[part];
        P::State a, b;
        states(a, b, 0);
        const char* why = nullptr;
        n::DrawPlan p;
        if (!check(dev()->pipe_draw_supported(dev(), a, d) || (n::plan_draw(g_dev, a, d, p, why), false), "multisampled points declined: %s", why ? why : "-"))
            return;
        d.supported = true;
        check(dev()->pipe_draw(dev(), a, d), "multisampled points: %s %s", dev()->pipe_reason ? dev()->pipe_reason : "-", g_m->err.c_str());
        d.supported = false, ++draws;
        for (uint32_t i = 0; i < ns; ++i)
            if (states(a, b, i)) check(gpu::sw::sw_pipe_draw(g_ref.data(), g_ref.size(), b, d, &want, nullptr), "software draw");
    }
    check(fd->pipe_query_end(fd, q), "query end");
    sc.st.count_samples = false;
    uint64_t got = ~0ull;
    check(fd->pipe_query_result(fd, q, true, got) == fb::QueryState::kReady, "query result");
    fd->pipe_query_destroy(fd, q);
    finish();
    check(got == want, "multisampled points: %llu samples counted, the reference %llu", (unsigned long long)got, (unsigned long long)want);
    const uint32_t set = uint32_t(__builtin_popcount(sc.st.ms.mask & ((1u << ns) - 1)));
    check(g_dev->p3d.ms_point_passes == passes + draws * set, "a pass per sample of the mask");
    uint32_t bad = 0, changed = 0;
    for (uint32_t i = 0; i < ns; ++i)
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                uint8_t c[16];
                ms_card_sample(ct, ns, i, x, y, c);
                const uint8_t* r = &g_ref[rc[i].mem.vram + uint64_t{y} * rc[i].pitch + uint64_t{x} * bpe];
                if (std::memcmp(r, &g_ref[rc[i].mem.vram], bpe)) ++changed;
                ++g_pixels;
                bool same = true;
                for (uint32_t k = 0; k < 4; ++k) {
                    double tol;
                    same = same && std::fabs(component(fmt, c, k, tol) - component(fmt, r, k, tol)) <= tol + 1e-9;
                }
                if (same) continue;
                if (++bad <= 4) std::printf("  msaa points sample %u (%u,%u): card %02x%02x%02x%02x, software %02x%02x%02x%02x\n", i, x, y, c[3], c[2], c[1], c[0], r[3], r[2], r[1], r[0]);
            }
    check(!bad, "multisampled %s points: %u samples differ", smooth ? "smooth" : "aliased", bad);
    check(changed > 0, "multisampled points: nothing drawn");
}

// Multisampled targets (2x, 4x): a colour texture with a multisampled depth texture or none, cleared, flat coloured
// triangles with depth, blending, sample masks and multisample rasterization on or off. The reference: one single
// sampled plane per sample, drawn with the viewport moved by that sample's position from the caps, so the card's
// samples compare one by one (within the colour tolerance of the other scenes: blending and R5G6B5 round). Then
// resolves (whole or a part, mirrored) into a single sampled texture against the means of the card's samples, rounded
// half up.
void case_msaa(uint32_t ns, PipeFmt fmt, PipeFmt zfmt) {
    abi::PipeCaps caps{};
    dev()->pipe_caps(dev(), caps);
    if (!check(caps.sample_counts == 7u, "sample counts %u", caps.sample_counts)) return;
    check(dev()->pipe_fmt_caps(dev(), fmt) & abi::kFmtCapMultisample, "multisample format cap");
    check(!(dev()->pipe_fmt_caps(dev(), PipeFmt::kR16G16B16A16Float) & abi::kFmtCapMultisample), "no multisampled float targets");
    const uint32_t w = 64, h = 48, bpe = P::fmt_info(fmt).bytes;
    P::Surface cs, zs;
    const P::Texture ct = ms_texture(ns, fmt, w, h, cs);
    std::vector<uint8_t> row(size_t{w} * bpe);
    check(!dev()->pipe_tex_write(dev(), ct, 0, 0, 0, 0, w, 1, row.data()), "multisampled texture written by the CPU");
    if (zfmt != PipeFmt::kNone) ms_texture(ns, zfmt, w, h, zs);
    // the planes of the reference
    std::vector<P::Surface> rc(ns), rz(ns);
    for (uint32_t i = 0; i < ns; ++i) {
        rc[i] = target(fmt, w, h);
        if (zfmt == PipeFmt::kNone) continue;
        const uint32_t zb = P::fmt_info(zfmt).bytes;
        rz[i].fmt = zfmt, rz[i].width = w, rz[i].height = h, rz[i].pitch = w * zb, rz[i].mem = {alloc(uint64_t{w} * zb * h), uint64_t{w} * zb * h};
    }
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc(w, h);
    sc.prog = &pr;
    sc.st.color[0] = cs, sc.st.ncolor = 1;
    const bool ms_raster = rnd() % 4 != 0;
    if (ms_raster) sc.st.rs.flags |= abi::kPipeRsMultisample;
    if (rnd() % 3 == 0) sc.st.ms.mask = 1 + rnd() % ((1u << ns) - 1);
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t i = 0; i < 24; ++i) { // flat colours: shading at the pixel centre or at the sample is the same
        const uint32_t c = rnd() | (rnd() % 2 ? 0xff000000u : 0);
        // depth slopes in disjoint ranges per triangle: the reference's moved viewport rounds the interpolated depth
        // otherwise than the plane at the sample, ties of intersecting triangles flip (Z16 seed 17864)
        const float zb = float(i * 7 % 24) * 0.075f - 0.9f;
        for (uint32_t k = 0; k < 3; ++k) {
            // on the 1/256 grid and exact through the viewport, also moved by quarter pixels (see case_query)
            const float x = std::round((frand(-1.1f, 1.1f) + 1) * 8192) / 8192 - 1, y = std::round((frand(-1.1f, 1.1f) + 1) * 2048) / 2048 - 1;
            pos.insert(pos.end(), {x, y, zb + (frand(-0.9f, 0.9f) + 0.9f) * (0.05f / 1.8f), 1.0f});
            col.push_back(c);
        }
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    if (zfmt != PipeFmt::kNone) {
        sc.st.ds.depth_test = sc.st.ds.depth_write = true, sc.st.ds.depth_func = rnd() % 2 ? abi::PipeCompare::kLess : abi::PipeCompare::kGreater;
        if (zfmt == PipeFmt::kZ24UnormS8Uint && rnd() % 2) {
            P::Stencil& f = sc.st.ds.front;
            sc.st.ds.stencil = true, f.func = abi::PipeCompare::kAlways, f.zpass = abi::PipeStencilOp::kIncrWrap, f.writemask = f.mask = 0xff;
            sc.st.ds.back = f;
        }
    }
    if (rnd() % 3 == 0) {
        P::Blend& b = sc.st.blend[0];
        b.enable = true, b.src_rgb = b.src_a = abi::PipeBlendFactor::kSrcAlpha, b.dst_rgb = b.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    }
    // the card's state and that of plane i
    auto states = [&](P::State& a, P::State& b, uint32_t i) {
        sc.states(a, b);
        if (zfmt != PipeFmt::kNone) a.zs = zs, b.zs = rz[i];
        b.color[0] = rc[i], b.rs.flags &= ~abi::kPipeRsMultisample, b.ms.mask = ~0u;
        float xy[2];
        P::sample_position(caps, ns, i, xy);
        if (ms_raster) b.vp.x -= xy[0] - 0.5f, b.vp.y -= xy[1] - 0.5f;
        return !ms_raster || (sc.st.ms.mask >> i & 1);
    };
    {
        P::State a, b;
        P::Clear cl;
        cl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks | (zfmt != PipeFmt::kNone ? abi::kPipeClearDepth | abi::kPipeClearStencil : 0u);
        const float cc[4] = {0.1f, 0.3f, 0.6f, 0.8f};
        for (uint32_t k = 0; k < 4; ++k) cl.color[k] = cc[k], cl.color_bits[k] = fbits(cc[k]);
        cl.depth = sc.st.ds.depth_func == abi::PipeCompare::kLess ? 1.0f : 0.0f, cl.stencil = 3;
        for (uint32_t i = 0; i < ns; ++i) {
            states(a, b, i);
            if (!i) check(dev()->pipe_clear(dev(), a, cl), "multisampled clear: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
            check(gpu::sw::sw_pipe_clear(g_ref.data(), g_ref.size(), b, cl), "software clear");
        }
    }
    for (uint32_t part = 0; part < 2; ++part) {
        P::Draw d;
        d.prim = PipePrim::kTriangles, d.count = 36, d.first = 36 * part;
        P::State a, b;
        states(a, b, 0);
        const char* why = nullptr;
        n::DrawPlan p;
        if (!check(dev()->pipe_draw_supported(dev(), a, d) || (n::plan_draw(g_dev, a, d, p, why), false), "multisampled draw declined: %s", why ? why : "-"))
            return;
        d.supported = true;
        check(dev()->pipe_draw(dev(), a, d), "multisampled draw: %s %s", dev()->pipe_reason ? dev()->pipe_reason : "-", g_m->err.c_str());
        d.supported = false;
        for (uint32_t i = 0; i < ns; ++i)
            if (states(a, b, i)) check(gpu::sw::sw_pipe_draw(g_ref.data(), g_ref.size(), b, d, nullptr, nullptr), "software draw");
    }
    finish();
    // the samples one by one
    auto same = [&](const uint8_t* x, const uint8_t* y) {
        for (uint32_t k = 0; k < (fmt == PipeFmt::kB5G6R5Unorm ? 3u : 4u); ++k) {
            double tol;
            const double u = component(fmt, x, k, tol), v = component(fmt, y, k, tol);
            if (std::fabs(u - v) > tol + 1e-9) return false;
        }
        return true;
    };
    uint32_t bad = 0, changed = 0;
    for (uint32_t i = 0; i < ns; ++i)
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                uint8_t c[16];
                ms_card_sample(ct, ns, i, x, y, c);
                const uint8_t* r = &g_ref[rc[i].mem.vram + uint64_t{y} * rc[i].pitch + uint64_t{x} * bpe];
                if (std::memcmp(r, &g_ref[rc[i].mem.vram], bpe)) ++changed;
                ++g_pixels;
                if (same(c, r)) continue;
                if (++bad <= 4) std::printf("  msaa sample %u (%u,%u): card %02x%02x%02x%02x, software %02x%02x%02x%02x\n", i, x, y, c[3], c[2], c[1], c[0], r[3], r[2], r[1], r[0]);
            }
    check(!bad, "multisampled draw: %u samples differ", bad);
    check(changed > 0, "multisampled draw: nothing drawn");
    // resolves: NV3x has no linear 2D targets but rectangles
    const abi::PipeTexTarget dt = g_cfg->curie ? abi::PipeTexTarget::k2D : abi::PipeTexTarget::kRect;
    for (uint32_t round = 0; round < 3; ++round) {
        Tex out = texture(fmt, dt, w, h, 1, 1, [&](uint32_t, uint32_t, uint32_t, uint32_t, uint8_t* o) { std::memset(o, 0x5a, bpe); }, abi::kTexUseTarget);
        P::Surface os;
        os.mem = out.card.mem, os.fmt = fmt, os.width = os.tex_width = w, os.height = os.tex_height = h, os.target = dt, os.use = out.card.use;
        P::Blit bl;
        uint32_t bw = w, bh = h, dx = 0, dy = 0, sx = 0, sy = 0;
        if (round) bw = 1 + rnd() % w, bh = 1 + rnd() % h, dx = rnd() % (w - bw + 1), dy = rnd() % (h - bh + 1), sx = rnd() % (w - bw + 1), sy = rnd() % (h - bh + 1);
        const bool mx = round == 2 && rnd() % 2, my = round == 2;
        bl.dst[0] = int32_t(dx), bl.dst[1] = int32_t(dy), bl.dst[2] = int32_t(dx + bw), bl.dst[3] = int32_t(dy + bh);
        bl.src[0] = int32_t(mx ? sx + bw : sx), bl.src[1] = int32_t(my ? sy + bh : sy), bl.src[2] = int32_t(mx ? sx : sx + bw), bl.src[3] = int32_t(my ? sy : sy + bh);
        bl.clip = {0, 0, w, h};
        dev()->pipe_reason = nullptr;
        check(dev()->pipe_blit_region(dev(), os, cs, bl), "resolve: %s", dev()->pipe_reason ? dev()->pipe_reason : "-");
        finish();
        std::vector<uint8_t> got(size_t{w} * h * bpe);
        check(dev()->pipe_tex_read(dev(), out.card, 0, 0, 0, 0, w, h, got.data()), "resolved texture read");
        uint32_t rbad = 0;
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                uint8_t want[4];
                std::memset(want, 0x5a, sizeof want);
                if (x >= dx && x < dx + bw && y >= dy && y < dy + bh) {
                    const uint32_t px = mx ? sx + bw - 1 - (x - dx) : sx + x - dx, py = my ? sy + bh - 1 - (y - dy) : sy + y - dy;
                    // the mean of each channel's integers, rounded half up
                    uint32_t sum[4] = {};
                    for (uint32_t i = 0; i < ns; ++i) {
                        uint8_t r[16];
                        ms_card_sample(ct, ns, i, px, py, r);
                        if (fmt == PipeFmt::kB5G6R5Unorm) {
                            const uint32_t v = r[0] | r[1] << 8;
                            sum[0] += v >> 11, sum[1] += v >> 5 & 63, sum[2] += v & 31;
                        } else {
                            for (uint32_t k = 0; k < 4; ++k) sum[k] += r[k];
                        }
                    }
                    for (uint32_t k = 0; k < 4; ++k) sum[k] = (2 * sum[k] + ns) / (2 * ns);
                    if (fmt == PipeFmt::kB5G6R5Unorm) {
                        const uint32_t v = sum[0] << 11 | sum[1] << 5 | sum[2];
                        want[0] = uint8_t(v), want[1] = uint8_t(v >> 8);
                    } else {
                        for (uint32_t k = 0; k < 4; ++k) want[k] = uint8_t(sum[k]);
                    }
                }
                const uint8_t* g = &got[(size_t{y} * w + x) * bpe];
                if (!std::memcmp(g, want, bpe)) continue;
                if (++rbad > 4) continue;
                std::printf("  resolve %u (%u,%u): card %02x%02x%02x%02x, expected %02x%02x%02x%02x from", round, x, y, g[bpe - 1], g[bpe > 2 ? 2 : 0], g[1],
                            g[0], want[bpe - 1], want[bpe > 2 ? 2 : 0], want[1], want[0]);
                const uint32_t px = mx ? sx + bw - 1 - (x - dx) : sx + x - dx, py = my ? sy + bh - 1 - (y - dy) : sy + y - dy;
                for (uint32_t i = 0; i < ns; ++i) {
                    uint8_t r[16];
                    ms_card_sample(ct, ns, i, px, py, r);
                    std::printf(" %02x%02x%02x%02x", r[bpe - 1], r[bpe > 2 ? 2 : 0], r[1], r[0]);
                }
                std::printf("\n");
            }
        check(!rbad, "resolve %u (%u x %u at %u,%u from %u,%u%s%s): %u pixels differ", round, bw, bh, dx, dy, sx, sy, mx ? ", mirrored x" : "", my ? ", mirrored y" : "", rbad);
    }
}

// Alpha to coverage and to one on a multisampled target: quads over all of it, flat colours of random alphas, so every
// sample is covered wherever the positions lie and the reference draws multisampled itself (its sample s is the card's)
void case_msaa_alpha(uint32_t ns) {
    const PipeFmt fmt = PipeFmt::kB8G8R8A8Unorm;
    const uint32_t w = 32, h = 16, bpe = 4;
    P::Texture t;
    t.fmt = fmt, t.target = abi::PipeTexTarget::k2D, t.width = w, t.height = h, t.samples = ns, t.driver_layout = true, t.use = abi::kTexUseTarget;
    const uint64_t bytes = dev()->pipe_tex_size(dev(), t);
    if (!check(bytes != 0, "multisampled texture")) return;
    t.mem = {alloc(bytes, dev()->pipe_tex_align(dev(), t)), bytes};
    P::Surface cs;
    cs.mem = t.mem, cs.fmt = fmt, cs.width = cs.tex_width = w, cs.height = cs.tex_height = h, cs.samples = ns, cs.use = t.use;
    P::Surface rs;
    rs.fmt = fmt, rs.width = w, rs.height = h, rs.pitch = w * bpe, rs.samples = ns, rs.sample_stride = uint64_t{w} * bpe * h;
    rs.mem = {alloc(rs.sample_stride * ns), rs.sample_stride * ns};
    Prog pr;
    if (!program(pr, kVsColor, kFsColor)) return;
    Scene sc(w, h);
    sc.prog = &pr;
    sc.st.color[0] = cs, sc.st.ncolor = 1, sc.ref_color[0] = rs, sc.ref_set[0] = true;
    sc.st.rs.flags |= abi::kPipeRsMultisample;
    sc.st.ms.alpha_to_coverage = rnd() % 4 != 0, sc.st.ms.alpha_to_one = rnd() % 2;
    if (rnd() % 2) {
        P::Blend& b = sc.st.blend[0];
        b.enable = true, b.src_rgb = b.src_a = abi::PipeBlendFactor::kSrcAlpha, b.dst_rgb = b.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    }
    std::vector<float> pos;
    std::vector<uint32_t> col;
    for (uint32_t q = 0; q < 6; ++q) {
        const uint32_t c = rnd();
        const float v[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
        for (const auto& p : v) pos.insert(pos.end(), {p[0], p[1], 0, 1}), col.push_back(c);
    }
    sc.vbuf(0, buf(pos), 16), sc.vbuf(1, buf(col, 1), 4);
    sc.attrib("pos", 0, PipeFmt::kR32G32B32A32Float), sc.attrib("col", 1, PipeFmt::kR8G8B8A8Unorm);
    sc.clear(abi::kPipeClearColor, {0.2f, 0.4f, 0.6f, 0.5f});
    sc.draw(PipePrim::kTriangles, 36);
    finish();
    const uint32_t pitch = (2 * w * bpe + 63) & ~63u;
    uint32_t bad = 0;
    for (uint32_t i = 0; i < ns; ++i)
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                uint8_t c[4];
                card_pixel(fmt, t.mem.vram + uint64_t{ns == 4 ? 2 * y + i / 2 : y} * pitch + uint64_t{2 * x + (i & 1)} * bpe, c);
                const uint8_t* r = &g_ref[rs.mem.vram + i * rs.sample_stride + uint64_t{y} * rs.pitch + uint64_t{x} * bpe];
                ++g_pixels;
                bool same = true;
                for (uint32_t k = 0; k < 4; ++k) same = same && std::abs(int(c[k]) - int(r[k])) <= 2; // blending rounds
                if (same) continue;
                if (++bad <= 4) std::printf("  msaa alpha sample %u (%u,%u): card %02x%02x%02x%02x, software %02x%02x%02x%02x\n", i, x, y, c[3], c[2], c[1], c[0], r[3], r[2], r[1], r[0]);
            }
    check(!bad, "alpha to coverage %u, to one %u: %u samples differ", sc.st.ms.alpha_to_coverage, sc.st.ms.alpha_to_one, bad);
}

void run_device(const DevCfg& c, uint32_t seed, bool first) {
    g_where = std::string(c.name) + " seed " + std::to_string(seed);
    g_rng = seed;
    const std::string base = g_where;
    const char* only = std::getenv("NV3D_CASE");
    // each case draws from a stream of its own, so that new cases leave the others' scenes alone; the outer stream
    // goes on unchanged. A failed case prints NV40_CASE="<device>, <case>=<seed>" (';' separated list): those alone
    // replay, in the first round
    const char* replay = std::getenv("NV40_CASE");
    auto run = [&](const char* name, const std::function<void()>& f) {
        if (only && std::strcmp(only, name)) return;
        const std::string key = std::string(c.name) + ", " + name;
        uint64_t h = 0xcbf29ce484222325ull ^ seed; // FNV-1a of the name, then the murmur3 finaliser
        for (const char* q = name; *q; ++q) h = (h ^ static_cast<uint8_t>(*q)) * 0x100000001b3ull;
        h ^= h >> 33, h *= 0xff51afd7ed558ccdull, h ^= h >> 33;
        uint32_t cs = static_cast<uint32_t>(h ^ h >> 32);
        if (replay) {
            bool hit = false;
            for (std::string_view l = replay; !l.empty();) {
                const size_t end = std::min(l.find(';'), l.size()), eq = l.substr(0, end).rfind('=');
                if (eq != std::string_view::npos && l.substr(0, eq) == key)
                    hit = true, cs = uint32_t(std::strtoul(std::string(l.substr(eq + 1, end - eq - 1)).c_str(), nullptr, 0));
                l.remove_prefix(std::min(end + 1, l.size()));
            }
            if (!hit || !first) return;
        }
        open_dev(c);
        g_where = base + ", " + name;
        const uint32_t outer = g_rng;
        const int failed = g_failed;
        g_rng = cs;
        f();
        if (g_failed != failed) std::printf("%s: NV40_CASE=\"%s=%#x\"\n", g_where.c_str(), key.c_str(), cs);
        g_rng = outer;
        g_where = base;
    };
    run("triangles", [] { case_triangles(PipeFmt::kB8G8R8A8Unorm); });
    run("triangles 565", [] { case_triangles(PipeFmt::kB5G6R5Unorm); });
    run("primitives", case_primitives);
    run("attribute formats", case_attrib_formats);
    run("clip distances", case_clip_distances);
    run("depth", [] { case_depth_stencil(PipeFmt::kZ24UnormS8Uint); });
    run("depth Z16", [] { case_depth_stencil(PipeFmt::kZ16Unorm); });
    run("depth bounds", [] { case_depth_bounds(PipeFmt::kZ24UnormS8Uint); });
    run("depth bounds Z16", [] { case_depth_bounds(PipeFmt::kZ16Unorm); });
    run("depth clip and clamp", case_depth_clip);
    run("blend", case_blend);
    run("logic op", [] { case_logic_op(PipeFmt::kB8G8R8A8Unorm); case_logic_op(PipeFmt::kB5G6R5Unorm); });
    run("textures", case_textures);
    run("filtered FP32 textures", case_fp32_filter);
    run("blits", case_blits);
    run("depth blits", case_zs_blits);
    run("masked clears", case_masked_clears);
    run("line stipple", case_line_stipple);
    run("polygon stipple", case_poly_stipple);
    run("smooth points and lines", case_smooth);
    run("two-sided colours", case_two_side);
    run("signed and 16-bit textures", case_signed_textures);
    run("wrap modes", case_wrap_modes);
    run("uniform index", case_uniform_index);
    run("derivatives", case_derivatives);
    run("target switch", case_target_switch);
    run("tall levels", case_tall_levels);
    run("uniforms", case_uniforms);
    run("mrt", case_mrt);
    run("misc", case_misc);
    run("points and lines", case_points_lines);
    run("points on ties", case_point_grid);
    run("indices", case_indices);
    run("polygon", [] { case_polygon(PipeFmt::kZ24UnormS8Uint); });
    run("polygon Z16", [] { case_polygon(PipeFmt::kZ16Unorm); });
    run("float FP16", [] { case_float(PipeFmt::kR16G16B16A16Float, 1, 0.0f); });
    run("float FP32", [] { case_float(PipeFmt::kR32G32B32A32Float, 1, 20000.0f); }); // beyond FP16's 65504
    run("float FP32 MRT", [] { case_float(PipeFmt::kR32G32B32A32Float, 2, -0.5f); });
    run("float R32", [] { case_float(PipeFmt::kR32Float, 1, 300.0f); });
    run("float exact FP16", [] { case_float_exact(PipeFmt::kR16G16B16A16Float); });
    run("float exact FP32", [] { case_float_exact(PipeFmt::kR32G32B32A32Float); });
    run("float exact R32", [] { case_float_exact(PipeFmt::kR32Float); });
    run("shadow", [] { case_shadow(PipeFmt::kZ24UnormS8Uint, false); });
    run("shadow Z16", [] { case_shadow(PipeFmt::kZ16Unorm, false); });
    run("shadow swizzled", [] { case_shadow(PipeFmt::kZ24UnormS8Uint, true); });
    run("shadow swizzled Z16", [] { case_shadow(PipeFmt::kZ16Unorm, true); });
    run("query", case_query);
    run("rt texture", case_rt_texture);
    run("srgb", [] { case_srgb(PipeFmt::kB8G8R8A8Srgb); });
    run("srgb rgba", [] { case_srgb(PipeFmt::kR8G8B8A8Srgb); });
    run("depth read", [] { case_zread(PipeFmt::kZ24UnormS8Uint, false); });
    run("depth read Z16", [] { case_zread(PipeFmt::kZ16Unorm, false); });
    run("depth read swizzled", [] { case_zread(PipeFmt::kZ24UnormS8Uint, true); });
    run("depth read swizzled Z16", [] { case_zread(PipeFmt::kZ16Unorm, true); });
    run("depth layout", [] { case_zs_layout(PipeFmt::kZ24UnormS8Uint); });
    run("depth layout Z16", [] { case_zs_layout(PipeFmt::kZ16Unorm); });
    run("msaa 2x", [] { case_msaa(2, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kNone); });
    run("msaa 4x", [] { case_msaa(4, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kZ24UnormS8Uint); });
    run("msaa 2x Z16", [] { case_msaa(2, PipeFmt::kB5G6R5Unorm, PipeFmt::kZ16Unorm); });
    run("msaa 4x 565", [] { case_msaa(4, PipeFmt::kB5G6R5Unorm, PipeFmt::kNone); });
    run("msaa alpha 2x", [] { case_msaa_alpha(2); });
    run("msaa alpha 4x", [] { case_msaa_alpha(4); });
    run("msaa points 2x", [] { case_msaa_points(2, false, false); });
    run("msaa points 4x", [] { case_msaa_points(4, false, false); });
    run("msaa smooth points 4x", [] { case_msaa_points(4, true, false); });
    run("msaa points 4x PointCoord lower left", [] { case_msaa_points(4, false, true); });
    if (first) {
        run("depth layout exact", [] { case_zs_exact(PipeFmt::kZ24UnormS8Uint); });
        run("depth layout exact Z16", [] { case_zs_exact(PipeFmt::kZ16Unorm); });
    }
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? uint32_t(std::atoi(argv[1])) : 3, seed = argc > 2 ? uint32_t(std::atoi(argv[2])) : 1;
    const char* only = argc > 3 ? argv[3] : nullptr;
    g_where = "copy program";
    if (!std::getenv("NV3D_CASE")) copy_sweep();
    for (const DevCfg& c : kDevs) {
        if (only && std::strcmp(only, c.name)) continue;
        for (uint32_t r = 0; r < rounds; ++r) run_device(c, seed + r * 7919, r == 0);
    }
    delete g_dev;
    delete g_m;
    std::printf("NV40 PIPE TEST %s (%d checks, %d failures, %llu pixels)\n", g_failed ? "FAIL" : "PASS", g_checks, g_failed,
                static_cast<unsigned long long>(g_pixels));
    return g_failed ? 1 : 0;
}
