// pipe_draw backend: general vertex and pixel shaders, render state and linear targets
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/amd-rdna/rdna_depth.h"
#include "drivers/amd-rdna/rdna_format.h"
#include "drivers/amd-rdna/rdna_vertex.h"
#include "drivers/common/pm4.h"
#include "core/mem.h"
#include "core/util/sw_pipe.h"
#include "core/util/sw_fmt.h"
#include "core/shader/fmath.h"
#include "core/shader/linear_image.h"

namespace fb::rdna {
namespace {
namespace P = gpu::pipe;
namespace S = gpu::shader;
using F = abi::PipeFmt;

constexpr uint32_t kMaxVariants = 32;

struct PsVariant {
    PixelKey key;
    S::LinearImages imgs;
    PixelShader ps;
    uint64_t mc = 0;
    uint32_t gen = 0;
};

struct VsVariant {
    gpu::Vec<uint32_t> key;
    S::LinearImages imgs;
    VertexShader vs;
    uint64_t mc = 0;
    uint32_t gen = 0;
};

struct Program : ShaderBase {
    const S::Module* ir = nullptr;
    gpu::Vec<PsVariant*> ps;
    gpu::Vec<VsVariant*> vs;
    Program() { graphics = true; }
    ~Program() {
        for (auto* v : ps) gpu::destroy(v);
        for (auto* v : vs) gpu::destroy(v);
    }
};

Program* prog(P::Shader* sh) { return reinterpret_cast<Program*>(sh); }

template <typename T>
void evict(gpu::Vec<T*>& list) {
    if (list.size() < kMaxVariants) return;
    gpu::destroy(list[0]);
    for (size_t i = 1; i < list.size(); ++i) list[i - 1] = list[i];
    list.pop();
}

const PsVariant* pixel_variant(Device& d, Program& p, const PixelKey& key, const S::LinearImages& imgs, const char*& why) {
    for (auto* v : p.ps)
        if (v->key == key && v->imgs == imgs) return v->ps.fs.code.empty() ? (why = v->ps.fs.why, nullptr) : v;
    evict(p.ps);
    auto* v = gpu::make<PsVariant>();
    if (!v || !p.ps.push(v)) {
        gpu::destroy(v);
        why = "out of memory";
        return nullptr;
    }
    v->key = key;
    v->imgs = imgs;
    S::Module lowered;
    const S::Module* ir = p.ir;
    if (!p.ir->images.empty()) {
        if (!imgs.lower(*p.ir, lowered)) {
            why = "pixel image lowering";
            v->ps.fs.code.clear();
            v->ps.fs.why = why;
            return nullptr;
        }
        ir = &lowered;
    }
    if (!compile_pixel(d.isa, *ir, key, v->ps) || v->ps.fs.code.empty()) {
        why = v->ps.fs.why ? v->ps.fs.why : "pixel shader";
        v->ps.fs.code.clear();
        v->ps.fs.why = why;
        return nullptr;
    }
    return v;
}

// The VS depends on the linked FS inputs, which inputs are bound and their
// instance divisors, and the raster flags compile_vertex reads; formats and
// strides are in the descriptors.
bool vertex_key(const P::State& st, const PixelShader& ps, gpu::Vec<uint32_t>& key) {
    const auto& fs = *st.fs_ir;
    bool ok = key.push(static_cast<uint32_t>(ps.params.size())) && key.push(st.rs.flags & abi::kPipeRsTwoSide) &&
              key.push(st.rs.clip_mask);
    for (uint8_t p : ps.params) ok &= key.push(uint32_t{static_cast<uint8_t>(fs.inputs[p].sem)} << 8 | fs.inputs[p].index);
    for (const auto& in : st.vs_ir->inputs) {
        uint32_t w = static_cast<uint32_t>(in.sem) << 28, div = 0;
        for (uint32_t a = 0; a < st.nattrib && in.sem == S::Sem::kGeneric; ++a) {
            const auto& at = st.attrib[a];
            if (at.location != in.index || at.slot >= P::kMaxVertexBuffers) continue;
            w |= 1u, div = st.vb[at.slot].divisor;
        }
        ok &= key.push(w) && key.push(div);
    }
    return ok;
}

const VsVariant* vertex_variant(Device& d, Program& p, const P::State& st, const PixelShader& ps,
                                const S::LinearImages& imgs, const char*& why) {
    gpu::Vec<uint32_t> key;
    if (!vertex_key(st, ps, key)) {
        why = "out of memory";
        return nullptr;
    }
    auto same = [&](const gpu::Vec<uint32_t>& k) {
        if (k.size() != key.size()) return false;
        for (size_t i = 0; i < k.size(); ++i)
            if (k[i] != key[i]) return false;
        return true;
    };
    for (auto* v : p.vs)
        if (same(v->key) && v->imgs == imgs) return v->vs.code.empty() ? (why = v->vs.why, nullptr) : v;
    evict(p.vs);
    auto* v = gpu::make<VsVariant>();
    if (!v || !p.vs.push(v)) {
        gpu::destroy(v);
        why = "out of memory";
        return nullptr;
    }
    v->key = static_cast<gpu::Vec<uint32_t>&&>(key);
    v->imgs = imgs;
    S::Module lowered;
    P::State st_low;
    const P::State* stp = &st;
    if (!st.vs_ir->images.empty()) {
        if (!imgs.lower(*st.vs_ir, lowered)) {
            why = "vertex image lowering";
            v->vs.code.clear();
            v->vs.why = why;
            return nullptr;
        }
        st_low = st;
        st_low.vs_ir = &lowered;
        stp = &st_low;
    }
    if (!compile_vertex(d.isa, *stp, ps.params.data(), static_cast<uint32_t>(ps.params.size()), v->vs) || v->vs.code.empty()) {
        why = v->vs.why ? v->vs.why : "vertex shader";
        v->vs.code.clear();
        v->vs.why = why;
        return nullptr;
    }
    return v;
}

// Code lives in its own heap until the heap is reset as a whole. Wait for
// queued work before resetting the heap.
bool upload(Device& d, const gpu::Vec<uint32_t>& code, uint64_t& mc, uint32_t& gen) {
    if (gen == d.code_gen && mc) return true;
    // GFX10 and GFX11 prefetch past S_ENDPGM: keep 256 bytes of slack.
    const uint32_t bytes = (static_cast<uint32_t>(code.size()) * 4u + 256u + 255u) & ~255u;
    if (bytes > d.code_bytes) return false;
    if (d.code_used + bytes > d.code_bytes) {
        if (!gfx_ring_wait_idle(d, d.gfx)) return false;
        d.code_used = 0, ++d.code_gen;
    }
    auto* dst = reinterpret_cast<uint8_t*>(d.vram + d.code + d.code_used);
    for (size_t i = 0; i < code.size(); ++i) abi::wr_le32(dst + 4 * i, code[i]);
    __builtin_memset(dst + 4 * code.size(), 0, bytes - 4 * code.size());
    mc = d.mc + d.code + d.code_used;
    gen = d.code_gen;
    d.code_used += bytes;
    return true;
}

// Per-draw descriptors and staged data, bump-allocated in d.render after the
// resident depth tiles; waits idle on wrap so async draws never alias.
struct Frame {
    Device& d;
    uint32_t floor = 0;
    uint32_t& used;
    Frame(Device& dev, uint32_t base = 0) : d(dev), floor(base), used(dev.frame_used) {
        if (used < floor) used = floor;
    }
    uint8_t* alloc(uint64_t size, uint64_t& mc, uint32_t align = 256) {
        if (!size) return nullptr;
        uint32_t pos = (used + align - 1) & ~(align - 1);
        if (pos >= d.render_bytes || size > d.render_bytes - pos) {
            if (!gfx_ring_wait_idle(d, d.gfx)) return nullptr;
            used = floor;
            pos = (used + align - 1) & ~(align - 1);
            if (pos >= d.render_bytes || size > d.render_bytes - pos) return nullptr;
        }
        mc = d.mc + d.render + pos;
        used = pos + static_cast<uint32_t>(size);
        return reinterpret_cast<uint8_t*>(d.vram + d.render + pos);
    }
};

// GPU address of a hardware-mode VRAM offset
uint64_t vram_mc(const Device& d, uint64_t off) {
    return d.mc + (reinterpret_cast<uintptr_t>(d.base.pixels) - d.vram) + off;
}

bool in_vram(const Device& d, const P::Mem& m) {
    return m.size && m.vram < d.base.vram_bytes && m.size <= d.base.vram_bytes - m.vram;
}

P::Surface host_surface(const Device& d, P::Surface s) {
    s.mem.vram = host_address(d, s.mem.vram);
    return s;
}

bool target_format(F fmt, const FormatInfo*& f) {
    f = format_info(fmt);
    return f && f->cb;
}

bool ms_surf_ok(const Device& d, const P::Surface& s, uint32_t samples, MsLayout& ml) {
    return s.samples == samples && !s.pitch && s.tex_width == s.width && s.tex_height == s.height && s.level == 0 &&
           s.layers == 1 && s.layer < s.depth && in_vram(d, s.mem) &&
           ms_layout(s.fmt, samples, s.tex_width, s.tex_height, s.depth, ml) && ml.bytes <= s.mem.size;
}

// Everything pipe_draw_supported decides; pipe_draw fills the DrawState from it.
struct Plan {
    const PsVariant* ps = nullptr;
    const VsVariant* vs = nullptr;
    uint32_t width = 0, height = 0, ntargets = 0;
    uint8_t samples = 1;
    bool depth = false, stencil = false, noop = false;
};

const char* plan_draw(Device& d, const P::State& st, const P::Draw& draw, Plan& pl) {
    if (!d.gfx.ready) return "graphics ring lost";
    if (!st.vs || !st.fs || !st.vs_ir || !st.fs_ir) return "fixed function";
    if (st.gs_ir || st.tcs_ir || st.tes_ir) return "geometry or tessellation stage";
    if (st.so.nbuf) return "stream output";
    if (st.count_prims) return "queries";
    if (st.views != 1) return "viewports";
    const uint32_t rs = st.rs.flags;
    if (rs & abi::kPipeRsDiscard) {
        if (!st.gfx_stores && !st.count_stats) {
            pl.noop = true;
            return nullptr;
        }
    }
    const bool is_pt = draw.prim == abi::PipePrim::kPoints;
    const bool is_line = draw.prim == abi::PipePrim::kLines || draw.prim == abi::PipePrim::kLineStrip ||
                         draw.prim == abi::PipePrim::kLineLoop;
    if (draw.prim > abi::PipePrim::kPolygon) return "primitive type";
    const uint32_t min_verts = is_pt ? 1u : is_line ? 2u
                               : (draw.prim == abi::PipePrim::kQuads || draw.prim == abi::PipePrim::kQuadStrip) ? 4u : 3u;
    if (draw.count < min_verts) {
        pl.noop = true;
        return nullptr;
    }
    const bool poly_pt = st.rs.poly_front == abi::PipePolyMode::kPoint || st.rs.poly_back == abi::PipePolyMode::kPoint;
    const bool poly_line = st.rs.poly_front == abi::PipePolyMode::kLine || st.rs.poly_back == abi::PipePolyMode::kLine;
    if ((is_pt || poly_pt) && (rs & (abi::kPipeRsPointSmooth | abi::kPipeRsProgPointSize))) return "point state";
    if ((is_line || poly_line) && (rs & (abi::kPipeRsLineSmooth | abi::kPipeRsLineStipple))) return "line state";
    if (rs & abi::kPipeRsPolyStipple) return "polygon stipple";
    const uint32_t samples = P::target_samples(st);
    if (samples != 1 && samples != 2 && samples != 4 && samples != 8) return "multisampling";
    pl.samples = static_cast<uint8_t>(samples);
    if (samples == 1 && !(st.ms.mask & 1)) return "sample mask";
    if (st.ds.stencil && samples == 1) return "stencil";
    if (st.stencil.valid()) return "separate stencil";
    if (st.ib.restart && draw.indexed && st.ib.index_bytes == 1) return "8-bit restart";
    // Targets: linear 256-byte aligned (1x) or native 64 KiB tiled (2x/4x/8x) in VRAM.
    pl.width = pl.height = UINT32_MAX;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
        const auto& c = st.color[i];
        if (!c.valid()) continue;
        const FormatInfo* f;
        if (!target_format(c.fmt, f)) return "target format";
        if (samples > 1) {
            MsLayout ml;
            if (!ms_surf_ok(d, c, samples, ml) || ml.depth) return "multisampled target layout";
        } else {
            if (c.tiling || c.driver_zs || !c.pitch || c.layers != 1) return "target layout";
            if (c.pitch & 255) return "target pitch";
            if (!in_vram(d, c.mem)) return "target memory";
            if (vram_mc(d, c.mem.vram) & 255) return "target alignment";
            if (c.width > 16384 || c.height > 16384 || uint64_t{c.pitch} * (c.height - 1) + uint64_t{c.width} * P::fmt_info(c.fmt).bytes > c.mem.size)
                return "target extent";
        }
        const auto& b = st.blend[i];
        uint32_t ctl;
        const char* why = nullptr;
        if (i && b.dual_source()) return "dual-source blending on target";
        if (!P::fmt_is_integer(c.fmt) && !b.logic && !blend_control(b, ctl, why)) return why;
        if (b.logic && P::fmt_info(c.fmt).kind == P::kFloat) return "logic op on float target";
        if (c.width < pl.width) pl.width = c.width;
        if (c.height < pl.height) pl.height = c.height;
        pl.ntargets = i + 1;
    }
    pl.depth = st.zs.valid() && (st.ds.depth_test || st.ds.bounds || st.ds.stencil);
    if (pl.depth) {
        const auto& z = st.zs;
        if (samples > 1) {
            MsLayout ml;
            if (!ms_surf_ok(d, z, samples, ml) || (!ml.depth && !ml.stencil)) return "multisampled depth layout";
            if (st.ds.stencil && !ml.stencil) return "stencil format";
            pl.stencil = ml.stencil;
        } else {
            if (z.fmt != F::kZ24UnormS8Uint && z.fmt != F::kZ32Float && z.fmt != F::kZ32FloatS8X24Uint) return "depth format";
            if (z.tiling || z.driver_zs || !z.pitch || z.layers != 1 || !in_vram(d, z.mem)) return "depth layout";
        }
        if (!pl.ntargets) pl.width = z.width, pl.height = z.height;
        if (z.width != pl.width || z.height != pl.height) return "depth size";
    }
    if (!pl.ntargets && !pl.depth) {
        if (rs & abi::kPipeRsDiscard) pl.width = pl.height = 1;
        else return "no targets";
    }
    if (pl.width > 16384 || pl.height > 16384 || !pl.width || !pl.height) return "target size";
    // Viewport within the signed rasterizer range.
    const auto& vp = st.vp;
    auto fits = [](float v) { return v >= -32768.0f && v < 32768.0f; };
    if (!(vp.w > 0) || vp.h == 0 || !fits(vp.x) || !fits(vp.y) || !fits(vp.x + vp.w) || !fits(vp.y + vp.h) ||
        !(vp.znear >= 0 && vp.znear <= 1 && vp.zfar >= 0 && vp.zfar <= 1)) return "viewport";
    // Textures of both vertex and pixel shaders.
    for (uint32_t stg = 0; stg < 2; ++stg) {
        const auto& smps = stg ? st.fs_ir->samplers : st.vs_ir->samplers;
        for (const auto& smp : smps) {
            if (smp.unit >= P::kMaxUnits) return "texture unit";
            const auto& b = st.tex[stg][smp.unit];
            if (!b.bound()) continue;
            uint64_t off, bytes;
            uint32_t samp[4];
            const char* why = nullptr;
            if (!image_view(b.tex, off, bytes, why) || !sampler_descriptor(d.isa, b, samp, why)) return why;
            if (!in_vram(d, b.tex.mem)) return "texture memory";
            const uint32_t last = b.tex.max_level < b.tex.levels - 1 ? b.tex.max_level : b.tex.levels - 1;
            if (last > b.tex.base_level && b.samp.mip != abi::PipeMipFilter::kNone) return "mipmapped texture";
        }
    }
    // Vertex buffers in VRAM, formats, strides and alignment the typed V# takes.
    for (uint32_t a = 0; a < st.nattrib; ++a) {
        const auto& at = st.attrib[a];
        if (at.slot >= P::kMaxVertexBuffers) return "vertex buffer";
        const auto& vb = st.vb[at.slot];
        if (!in_vram(d, vb.mem)) return "vertex buffer memory";
        uint32_t w[4];
        const char* why = nullptr;
        if (!vertex_descriptor(d.isa, at.fmt, vb.stride, vram_mc(d, vb.mem.vram) + at.offset, vb.mem.size, w, why)) return why;
    }
    if (draw.indexed) {
        const uint32_t n = st.ib.index_bytes;
        const uint64_t first = uint64_t{draw.first} * n;
        if (!in_vram(d, st.ib.mem) || (n != 1 && n != 2 && n != 4) ||
            first > st.ib.mem.size || uint64_t{draw.count} * n > st.ib.mem.size - first)
            return "index buffer memory";
    }
    S::LinearImages stage_imgs[2]{};
    for (uint32_t s = 0; s < 2; ++s) {
        const auto& ir = *(s ? st.fs_ir : st.vs_ir);
        for (const auto& u : ir.cbufs) {
            if (u.binding >= P::kMaxCbufs) return "constant buffer";
            const auto& c = st.cb[s][u.binding];
            if (!c.cpu && c.bytes && !in_vram(d, c.mem)) return "constant buffer memory";
        }
        for (const auto& sb : ir.sbufs) {
            if (sb.binding >= P::kMaxGfxStorageBufs) return "storage buffer";
            const auto& b = st.gfx_sbuf[s][sb.binding];
            if (b.size && !in_vram(d, b)) return "storage buffer memory";
        }
        if (!ir.images.empty()) {
            if (!stage_imgs[s].plan(ir, st.gfx_img[s])) return "storage image";
            for (const auto& im : ir.images) {
                const auto& m = st.gfx_img[s][im.unit].tex.mem;
                if (m.size && !in_vram(d, m)) return "storage image memory";
            }
        }
    }
    PixelKey key;
    key.flat_colors = rs & abi::kPipeRsFlatShade;
    key.alpha_to_one = st.ms.alpha_to_one;
    key.flip_y = P::coord_rows(st.rs.flags, st.rs.coord_row, pl.height).scale < 0.0f;
    key.samples = pl.samples;
    key.targets = static_cast<uint8_t>(pl.ntargets ? pl.ntargets : 1);
    const char* why = nullptr;
    pl.ps = pixel_variant(d, *prog(st.fs), key, stage_imgs[1], why);
    if (!pl.ps) return why;
    pl.vs = vertex_variant(d, *prog(st.vs), st, pl.ps->ps, stage_imgs[0], why);
    return pl.vs ? nullptr : why;
}

bool supported(FbDev* self, const P::State& st, const P::Draw& draw) {
    auto& d = *reinterpret_cast<Device*>(self);
    Plan pl;
    const char* why = plan_draw(d, st, draw, pl);
    if (why) self->pipe_reason = why;
    return !why;
}

void raw_descriptor(Isa isa, uint8_t* dst, uint64_t mc, uint64_t bytes) {
    raw_buffer(isa, dst, mc, bytes > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(bytes));
}

// Constant buffer table: one raw V# per binding of the stage.
bool constants(Frame& f, const P::State& st, uint32_t stage, const S::Module& ir, uint64_t& table) {
    auto* t = f.alloc(16 * P::kMaxCbufs, table);
    if (!t) return false;
    __builtin_memset(t, 0, 16 * P::kMaxCbufs);
    for (const auto& u : ir.cbufs) {
        const auto& c = st.cb[stage][u.binding];
        if (!c.bytes) continue;
        uint64_t mc;
        if (c.cpu) {
            auto* dst = f.alloc(c.bytes, mc, 16);
            if (!dst) return false;
            __builtin_memcpy(dst, c.cpu, c.bytes);
        } else {
            mc = vram_mc(f.d, c.mem.vram);
        }
        raw_descriptor(f.d.isa, t + 16 * u.binding, mc, c.cpu ? c.bytes : c.mem.size < c.bytes ? c.mem.size : c.bytes);
    }
    return true;
}

bool storage_bufs(Frame& f, const P::State& st, uint32_t stage, const S::Module& ir,
                  const S::LinearImages& imgs, uint64_t& table) {
    table = 0;
    if (ir.sbufs.empty() && ir.images.empty()) return true;
    constexpr uint32_t kSlots = 32;
    auto* t = f.alloc(16 * kSlots, table);
    if (!t) return false;
    __builtin_memset(t, 0, 16 * kSlots);
    for (const auto& sb : ir.sbufs) {
        const auto& b = st.gfx_sbuf[stage][sb.binding];
        if (!b.size) continue;
        raw_descriptor(f.d.isa, t + 16 * sb.binding, vram_mc(f.d, b.vram), b.size & ~3ull);
    }
    for (const auto& im : ir.images) {
        const auto& v = imgs.views[im.unit];
        const auto& m = st.gfx_img[stage][im.unit].tex.mem;
        if (!m.size || !v.slice || !v.d) continue;
        raw_descriptor(f.d.isa, t + 16 * imgs.slot[im.unit], vram_mc(f.d, m.vram) + v.offset, (v.slice * v.d) & ~3ull);
    }
    return true;
}

// Vertex input table. Descriptors start at the draw's first record, so the
// hardware vertex index counts from it (sequential first or base vertex), and
// instance rate ones at the base instance.
bool inputs(Frame& f, const P::State& st, const P::Draw& draw, int64_t base, uint64_t& table) {
    const auto& ir = *st.vs_ir;
    const uint32_t n = static_cast<uint32_t>(ir.inputs.size());
    auto* t = f.alloc(16 * n + 16, table);
    if (!t) return false;
    __builtin_memset(t, 0, 16 * n + 16);
    abi::wr_le32(t + 16 * n, static_cast<uint32_t>(base));
    for (uint32_t i = 0; i < n; ++i) {
        const auto& io = ir.inputs[i];
        if (io.sem != S::Sem::kGeneric) continue;
        const P::Attrib* attr = nullptr;
        for (uint32_t a = 0; a < st.nattrib; ++a)
            if (st.attrib[a].location == io.index) attr = &st.attrib[a];
        uint64_t mc;
        if (attr) {
            const auto& vb = st.vb[attr->slot];
            const int64_t start = (vb.divisor ? int64_t{draw.base_instance} : base) * vb.stride + attr->offset;
            if (start < 0) return false;
            const uint64_t at = static_cast<uint64_t>(start);
            const uint64_t span = at < vb.mem.size ? vb.mem.size - at : 0;
            uint32_t w[4];
            const char* why;
            if (!vertex_descriptor(f.d.isa, attr->fmt, vb.stride, vram_mc(f.d, vb.mem.vram) + at, span, w, why)) return false;
            for (uint32_t j = 0; j < 4; ++j) abi::wr_le32(t + 16 * i + 4 * j, w[j]);
        } else {
            auto* dst = f.alloc(16, mc, 16);
            if (!dst || io.index >= P::kMaxAttribs) return false;
            for (uint32_t j = 0; j < 4; ++j) abi::wr_le32(dst + 4 * j, st.attrib_value[io.index][j]);
            raw_descriptor(f.d.isa, t + 16 * i, mc, 16);
        }
    }
    return true;
}

// T# and S# of every sampler unit for a stage, kImageStride bytes apart.
bool images(Frame& f, const P::State& st, uint32_t stage, const S::Module& ir, uint64_t& table) {
    table = 0;
    if (stage == 0 && ir.samplers.empty()) return true;
    uint32_t units = 1;
    for (const auto& s : ir.samplers)
        if (s.unit + 1 > units) units = s.unit + 1;
    auto* t = f.alloc(uint64_t{kImageStride} * units, table);
    if (!t) return false;
    __builtin_memset(t, 0, kImageStride * units);
    for (const auto& s : ir.samplers) {
        const auto& b = st.tex[stage][s.unit];
        if (!b.bound()) continue;
        ImageView v;
        uint32_t samp[4];
        const char* why;
        if (!image_descriptor(f.d.isa, b.tex, vram_mc(f.d, b.tex.mem.vram), v, why) ||
            !sampler_descriptor(f.d.isa, b, samp, why)) return false;
        uint8_t* dst = t + kImageStride * s.unit;
        for (uint32_t i = 0; i < 8; ++i) abi::wr_le32(dst + 4 * i, v.words[i]);
        for (uint32_t i = 0; i < 4; ++i) abi::wr_le32(dst + 32 + 4 * i, samp[i]);
    }
    return true;
}

// Index data: resident 16/32-bit indices directly, otherwise rewritten with
// the base vertex applied. Returns the vertex base the descriptors add.
bool indices(Frame& f, const P::State& st, const P::Draw& draw, DrawState& s, int64_t& base) {
    const auto& ib = st.ib;
    const uint32_t n = ib.index_bytes;
    base = draw.indexed ? draw.base_vertex : draw.first;
    if (!draw.indexed) return true;
    const uint64_t first = uint64_t{draw.first} * n;
    if ((n != 1 && n != 2 && n != 4) || first > ib.mem.size || uint64_t{draw.count} * n > ib.mem.size - first) return false;
    s.restart = ib.restart;
    if (n != 1 && draw.base_vertex >= 0 && !((ib.mem.vram + first) & (n - 1))) {
        s.index_mc = vram_mc(f.d, ib.mem.vram) + first;
        s.index_bytes = n;
        s.restart_index = n == 2 ? ib.restart_index & 0xffffu : ib.restart_index;
        return true;
    }
    // Rewrite: apply a negative base vertex, widen 8-bit indices.
    const auto* src = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(host_address(f.d, ib.mem.vram))) + first;
    const uint32_t restart = ib.restart_index & (n == 1 ? 0xffu : n == 2 ? 0xffffu : ~0u);
    s.index_bytes = 4;
    s.restart_index = ~0u;
    auto* dst = f.alloc(uint64_t{draw.count} * 4, s.index_mc);
    if (!dst) return false;
    for (uint32_t i = 0; i < draw.count; ++i, src += n) {
        const uint32_t raw = n == 1 ? *src : n == 2 ? abi::rd_le16(src) : abi::rd_le32(src);
        if (ib.restart && raw == restart) {
            abi::wr_le32(dst + 4 * i, ~0u);
            continue;
        }
        const int64_t id = int64_t{raw} + draw.base_vertex;
        // Negative vertices are undefined in GL and Vulkan: fetch vertex 0.
        abi::wr_le32(dst + 4 * i, id < 0 ? 0 : static_cast<uint32_t>(id));
    }
    base = 0;
    return true;
}

// Linear depth stays in native tiles at the start of the render arena while
// only this backend touches it; every other access resolves it first.
uint32_t depth_reserve(const Device& d) {
    if (!d.cached_z.valid()) return 0;
    DepthLayout l;
    return l.init(d.isa, d.read(d.regs.gb_addr_config), d.cached_z.width, d.cached_z.height) ? l.bytes : d.render_bytes;
}

void overlap_resolve(Device& d, uint64_t off, uint64_t size) {
    if (size && depth_overlaps(d, static_cast<uintptr_t>(host_address(d, off)), size)) (void)depth_resolve(d);
}

bool draw(FbDev* self, P::State& st, const P::Draw& draw) {
    auto& d = *reinterpret_cast<Device*>(self);
    Plan pl;
    if (const char* why = plan_draw(d, st, draw, pl)) {
        self->pipe_reason = why;
        return false;
    }
    if (pl.noop || !draw.count || !draw.instances) {
        ++d.hw_noop;
        return true;
    }
    // Memory the draw reads or writes other than its own depth buffer.
    for (uint32_t i = 0; i < pl.ntargets; ++i)
        if (st.color[i].valid()) overlap_resolve(d, st.color[i].mem.vram, st.color[i].mem.size);
    for (uint32_t stg = 0; stg < 2; ++stg) {
        const auto& ir = *(stg ? st.fs_ir : st.vs_ir);
        for (const auto& smp : ir.samplers) overlap_resolve(d, st.tex[stg][smp.unit].tex.mem.vram, st.tex[stg][smp.unit].tex.mem.size);
        for (const auto& sb : ir.sbufs) overlap_resolve(d, st.gfx_sbuf[stg][sb.binding].vram, st.gfx_sbuf[stg][sb.binding].size);
        for (const auto& im : ir.images) overlap_resolve(d, st.gfx_img[stg][im.unit].tex.mem.vram, st.gfx_img[stg][im.unit].tex.mem.size);
    }
    for (uint32_t a = 0; a < st.nattrib; ++a) overlap_resolve(d, st.vb[st.attrib[a].slot].mem.vram, st.vb[st.attrib[a].slot].mem.size);
    if (draw.indexed) overlap_resolve(d, st.ib.mem.vram, st.ib.mem.size);
    DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0};
    s.width = pl.width, s.height = pl.height;
    s.samples = pl.samples;
    s.msaa_en = pl.samples > 1 && (st.rs.flags & abi::kPipeRsMultisample);
    s.sample_mask = st.ms.mask;
    const bool int0 = pl.ntargets && st.color[0].valid() && P::fmt_is_integer(st.color[0].fmt);
    s.alpha_to_cov = st.ms.alpha_to_coverage && !int0 && (!pl.ntargets || (st.blend[0].color_mask & 15) != 0);
    if (pl.depth) {
        if (pl.samples > 1) {
            MsLayout ml;
            ms_layout(st.zs.fmt, pl.samples, st.zs.tex_width, st.zs.tex_height, st.zs.depth, ml);
            const uint64_t base = ml.align_mc(vram_mc(d, st.zs.mem.vram));
            s.depth = ml.depth ? base + ml.slice_bytes * st.zs.layer : 0;
            s.stencil = ml.stencil ? base + ml.s_off + ml.s_slice_bytes * st.zs.layer : 0;
            s.z_format_db = ml.db_fmt;
            s.stencil_en = st.ds.stencil;
            if (s.stencil_en) {
                auto sf = [](const P::Stencil& f) {
                    return DrawState::StencilFace{f.func, f.fail, f.zfail, f.zpass, f.ref, f.mask, f.writemask};
                };
                s.st_front = sf(st.ds.front);
                s.st_back = sf(st.ds.back);
            }
        } else {
            DepthLayout layout;
            const P::Surface zs = host_surface(d, st.zs);
            if (!layout.init(d.isa, d.read(d.regs.gb_addr_config), zs.width, zs.height) || layout.bytes > d.render_bytes / 2) {
                self->pipe_reason = "depth size";
                return false;
            }
            if (!depth_acquire(d, zs, layout)) return false;
            s.depth = d.mc + d.render;
        }
        s.depth_func = st.ds.depth_func;
        s.depth_write = st.ds.depth_write;
        s.depth_test = st.ds.depth_test;
        s.depth_bounds = st.ds.bounds;
        s.zmin = st.ds.zmin, s.zmax = st.ds.zmax;
    }
    Frame f{d, (depth_reserve(d) + 65535u) & ~65535u};
    auto* ps = const_cast<PsVariant*>(pl.ps);
    auto* vs = const_cast<VsVariant*>(pl.vs);
    if (!upload(d, ps->ps.fs.code, ps->mc, ps->gen) || !upload(d, vs->vs.code, vs->mc, vs->gen) ||
        ps->gen != d.code_gen) {
        // A reset during the second upload invalidated the first: retry once.
        if (!upload(d, ps->ps.fs.code, ps->mc, ps->gen) || !upload(d, vs->vs.code, vs->mc, vs->gen)) {
            self->pipe_reason = "shader too large";
            return false;
        }
    }
    s.vs = vs->mc, s.ps = ps->mc;
    int64_t base;
    uint64_t in_table, vs_cb, ps_cb, vs_sb, ps_sb, vs_img, img;
    if (!indices(f, st, draw, s, base) || !inputs(f, st, draw, base, in_table) ||
        !constants(f, st, 0, *st.vs_ir, vs_cb) || !constants(f, st, 1, *st.fs_ir, ps_cb) ||
        !storage_bufs(f, st, 0, *st.vs_ir, vs->imgs, vs_sb) || !storage_bufs(f, st, 1, *st.fs_ir, ps->imgs, ps_sb) ||
        !images(f, st, 0, *st.vs_ir, vs_img) || !images(f, st, 1, *st.fs_ir, img)) {
        self->pipe_reason = "draw memory";
        return false;
    }
    s.vs_user[0] = static_cast<uint32_t>(in_table), s.vs_user[1] = static_cast<uint32_t>(in_table >> 32);
    s.vs_user[2] = static_cast<uint32_t>(vs_cb), s.vs_user[3] = static_cast<uint32_t>(vs_cb >> 32);
    if (vs_img) {
        s.vs_user[4] = static_cast<uint32_t>(vs_sb), s.vs_user[5] = static_cast<uint32_t>(vs_sb >> 32);
        s.vs_user[6] = static_cast<uint32_t>(vs_img), s.vs_user[7] = static_cast<uint32_t>(vs_img >> 32);
        s.vs_user_count = 8;
    } else if (vs_sb) {
        s.vs_user[4] = static_cast<uint32_t>(vs_sb), s.vs_user[5] = static_cast<uint32_t>(vs_sb >> 32);
        s.vs_user_count = 6;
    } else {
        s.vs_user_count = 4;
    }
    const uint32_t min_vgprs = d.isa == Isa::kGfx11 && vs->vs.instance_id ? 9u : 8u;
    s.vs_vgprs = vs->vs.num_vgprs < min_vgprs ? min_vgprs : vs->vs.num_vgprs;
    const auto rows = P::coord_rows(st.rs.flags, st.rs.coord_row, s.height);
    s.ps_user[0] = static_cast<uint32_t>(img), s.ps_user[1] = static_cast<uint32_t>(img >> 32);
    s.ps_user[2] = static_cast<uint32_t>(ps_cb), s.ps_user[3] = static_cast<uint32_t>(ps_cb >> 32);
    s.ps_user[4] = gpu::fmath::bits(rows.scale), s.ps_user[5] = gpu::fmath::bits(rows.offset);
    s.ps_user[6] = static_cast<uint32_t>(ps_sb), s.ps_user[7] = static_cast<uint32_t>(ps_sb >> 32);
    s.ps_user_count = kPixelUserSgprs;
    const auto& pso = ps->ps;
    s.ps_general = true;
    s.ps_vgprs = pso.fs.num_vgprs;
    s.ps_input_ena = pso.input_ena;
    s.sample_shading = pso.per_sample || st.ms.per_sample(pl.samples);
    s.col_format = pso.col_format;
    s.z_format = pso.z_format;
    s.db_shader = pso.db_control;
    s.vs_params = s.ps_params = static_cast<uint32_t>(pso.params.size());
    for (uint32_t p = 0; p < pso.params.size(); ++p) {
        const auto& in = st.fs_ir->inputs[pso.params[p]];
        bool linked = false;
        for (const auto& o : st.vs_ir->outputs) linked |= o.sem == in.sem && o.index == in.index;
        // Unwritten inputs read (0, 0, 0, 1) as in the software pipe.
        s.ps_input_cntl[p] = (linked ? p : 0x20u | (1u << 8)) | (uint32_t{pso.flat[p]} << 10);
    }
    // Colour targets
    s.ntargets = pl.ntargets ? pl.ntargets : 1;
    s.shader_mask = 0;
    bool logic = false;
    for (uint32_t i = 0; i < pl.ntargets; ++i) {
        const auto& c = st.color[i];
        if (!c.valid()) continue;
        const FormatInfo* fi;
        target_format(c.fmt, fi);
        auto& t = s.targets[i];
        const bool exported = pso.mrt_mask >> i & 1;
        if (pl.samples > 1) {
            MsLayout ml;
            ms_layout(c.fmt, pl.samples, c.tex_width, c.tex_height, c.depth, ml);
            t.mc = ml.align_mc(vram_mc(d, c.mem.vram)) + ml.slice_bytes * c.layer;
            t.pitch = 0, t.sw_mode = static_cast<uint8_t>(ml.sw_mode);
        } else {
            t.mc = vram_mc(d, c.mem.vram), t.pitch = c.pitch;
        }
        t.bytes = P::fmt_info(c.fmt).bytes;
        t.format = fi->cb, t.number = fi->number, t.swap = fi->swap;
        t.mask = exported ? st.blend[i].color_mask & 15 : 0;
        const char* why;
        if (!P::fmt_is_integer(c.fmt) && !st.blend[i].logic) blend_control(st.blend[i], t.blend, why);
        logic |= st.blend[i].logic;
        if (exported) s.shader_mask |= 15u << (4 * i);
    }
    if (pl.ntargets && st.color[0].valid() && !P::fmt_is_integer(st.color[0].fmt) && !st.blend[0].logic &&
        st.blend[0].dual_source()) {
        s.dual_source = true;
        if (pso.mrt_mask & 2u) s.shader_mask |= 15u << 4;
        if (!(pso.mrt_mask & 3u)) s.targets[0].mask = 0; // no export at all hangs dual-source
    }
    if (logic) s.rop3 = rop3(st.blend[0].logic_op);
    for (uint32_t c = 0; c < 4; ++c) s.blend_color[c] = st.blend_color[c];
    s.clip_mask = static_cast<uint8_t>(vs->vs.clip_mask & st.rs.clip_mask);
    s.cull_mask = vs->vs.cull_mask;
    // Raster state
    s.native_vs = true;
    s.prim = draw.prim;
    s.vertices = draw.count;
    if (!s.restart) {
        if (draw.prim == abi::PipePrim::kLines) s.vertices -= s.vertices % 2u;
        else if (draw.prim == abi::PipePrim::kTriangles) s.vertices -= s.vertices % 3u;
        else if (draw.prim == abi::PipePrim::kQuads) s.vertices -= s.vertices % 4u;
        else if (draw.prim == abi::PipePrim::kQuadStrip) s.vertices -= s.vertices % 2u;
    }
    s.instances = draw.instances;
    s.instance_id = vs->vs.instance_id;
    s.cull = st.rs.cull;
    s.front_ccw = st.rs.flags & abi::kPipeRsFrontCcw;
    s.half_z = st.rs.flags & abi::kPipeRsClipHalfZ;
    s.flat_first = st.rs.flags & abi::kPipeRsFlatFirst;
    s.depth_clamp = st.rs.flags & abi::kPipeRsDepthClamp;
    s.raster_discard = (st.rs.flags & abi::kPipeRsDiscard) != 0;
    s.count_samples = st.count_samples;
    s.poly_front = st.rs.poly_front, s.poly_back = st.rs.poly_back;
    auto face_off = [&](abi::PipePolyMode m) {
        const uint32_t f = m == abi::PipePolyMode::kFill ? abi::kPipeRsOffsetFill
                           : m == abi::PipePolyMode::kLine ? abi::kPipeRsOffsetLine : abi::kPipeRsOffsetPoint;
        return (st.rs.flags & f) != 0u;
    };
    s.offset_front = face_off(st.rs.poly_front);
    s.offset_back = face_off(st.rs.poly_back);
    if (s.offset_front || s.offset_back) {
        const bool zfloat = st.zs.valid() && st.zs.fmt == F::kZ32Float;
        s.offset_float = zfloat;
        s.offset_db_bits = zfloat ? 23u : 24u;
        s.offset_factor = st.rs.offset_factor;
        s.offset_units = st.rs.offset_units * (zfloat ? 1.0f : 2.0f);
        s.offset_clamp = st.rs.offset_clamp;
    }
    s.point_size = st.rs.point_size;
    s.line_width = st.rs.line_width;
    s.vp_x = st.vp.x, s.vp_y = st.vp.y, s.vp_w = st.vp.w, s.vp_h = st.vp.h;
    s.vp_near = st.vp.znear, s.vp_far = st.vp.zfar;
    s.x0 = 0, s.y0 = 0, s.x1 = s.width, s.y1 = s.height;
    if (st.scissor_en) {
        const auto& r = st.scissor;
        if (r.x >= s.width || r.y >= s.height || !r.w || !r.h) {
            ++d.hw_noop;
            return true;
        }
        s.x0 = r.x, s.y0 = r.y;
        if (r.w < s.width - r.x) s.x1 = r.x + r.w;
        if (r.h < s.height - r.y) s.y1 = r.y + r.h;
    }
    uint32_t cmd[kDrawMaxDw];
    const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
    if (!n) {
        self->pipe_reason = "draw state";
        return false;
    }
    if (!gfx_ring_submit_async(d, d.gfx, cmd, n)) {
        d.graphics_info = "draw_failed";
        return false;
    }
    if (pl.depth && pl.samples == 1 && s.depth_write) d.z_dirty = true;
    ++d.hw_draws;
    return true;
}

// Colour by the compute fill, depth in the resident tiles when that is all.
bool ms_clear(Device& d, FbDev* self, P::State& st, const P::Clear& op, uint32_t samples) {
    const bool all = op.mask & abi::kPipeClearNoMasks;
    if (!d.gfx.ready || d.solid.vs.empty() || d.solid.ps.empty()) {
        self->pipe_reason = "multisampled clear";
        return false;
    }
    auto rect = [&](uint32_t w, uint32_t h, uint32_t& x0, uint32_t& y0, uint32_t& rw, uint32_t& rh) {
        x0 = 0, y0 = 0, rw = w, rh = h;
        if (!st.scissor_en) return;
        const auto& r = st.scissor;
        if (r.x >= w || r.y >= h || !r.w || !r.h) { rw = rh = 0; return; }
        x0 = r.x, y0 = r.y;
        rw = r.w < w - r.x ? r.w : w - r.x;
        rh = r.h < h - r.y ? r.h : h - r.y;
    };
    if (!upload(d, d.solid.vs, d.solid_vs_mc, d.solid_vs_gen) ||
        !upload(d, d.solid.ps, d.solid_ps_mc, d.solid_ps_gen) || d.solid_vs_gen != d.code_gen) {
        if (!upload(d, d.solid.vs, d.solid_vs_mc, d.solid_vs_gen) ||
            !upload(d, d.solid.ps, d.solid_ps_mc, d.solid_ps_gen)) return false;
    }
    auto submit_quad = [&](DrawState& s, uint32_t x0, uint32_t y0, uint32_t rw, uint32_t rh, float zv, const float rgba[4]) {
        Frame f{d, (depth_reserve(d) + 65535u) & ~65535u};
        uint64_t v_mc = 0;
        uint8_t* vp = f.alloc(6u * 32u, v_mc, 256);
        if (!vp || !vertex_descriptor(d.isa, v_mc, 6, s.vs_user)) return false;
        const float fx0 = static_cast<float>(x0), fy0 = static_cast<float>(y0);
        const float fx1 = static_cast<float>(x0 + rw), fy1 = static_cast<float>(y0 + rh);
        const float verts[6][8] = {
            {fx0, fy0, zv, 1, rgba[0], rgba[1], rgba[2], rgba[3]},
            {fx1, fy0, zv, 1, rgba[0], rgba[1], rgba[2], rgba[3]},
            {fx1, fy1, zv, 1, rgba[0], rgba[1], rgba[2], rgba[3]},
            {fx0, fy0, zv, 1, rgba[0], rgba[1], rgba[2], rgba[3]},
            {fx1, fy1, zv, 1, rgba[0], rgba[1], rgba[2], rgba[3]},
            {fx0, fy1, zv, 1, rgba[0], rgba[1], rgba[2], rgba[3]},
        };
        __builtin_memcpy(vp, verts, sizeof verts);
        s.isa = d.isa, s.attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0;
        s.vs = d.solid_vs_mc, s.ps = d.solid_ps_mc;
        s.prim = abi::PipePrim::kTriangles, s.vertices = 6;
        s.vs_user_count = 4, s.vs_vgprs = 16;
        s.x0 = x0, s.y0 = y0, s.x1 = x0 + rw, s.y1 = y0 + rh;
        s.samples = static_cast<uint8_t>(samples);
        s.msaa_en = true, s.sample_mask = ~0u;
        uint32_t cmd[kDrawMaxDw];
        const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
        return n && gfx_ring_submit_async(d, d.gfx, cmd, n);
    };
    if (op.mask & abi::kPipeClearColor) {
        for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
            const auto& c = st.color[i];
            if (!c.valid()) continue;
            const uint8_t mask = all ? 15u : (st.blend[i].color_mask & 15u);
            if (!mask) continue;
            uint32_t x0, y0, rw, rh;
            rect(c.width, c.height, x0, y0, rw, rh);
            if (!rw || !rh) continue;
            const FormatInfo* fi = nullptr;
            MsLayout ml;
            if (!target_format(c.fmt, fi) || !ms_surf_ok(d, c, samples, ml) || ml.depth) return false;
            DrawState s{};
            s.width = c.width, s.height = c.height, s.ntargets = 1, s.shader_mask = 15;
            s.targets[0] = {ml.align_mc(vram_mc(d, c.mem.vram)) + ml.slice_bytes * c.layer, 0, 0,
                            fi->cb, fi->number, fi->swap, P::fmt_info(c.fmt).bytes, mask, static_cast<uint8_t>(ml.sw_mode)};
            float rgba[4];
            if (P::fmt_is_integer(c.fmt)) {
                for (uint32_t k = 0; k < 4; ++k) rgba[k] = __builtin_bit_cast(float, op.color_bits[k]);
            } else {
                for (uint32_t k = 0; k < 4; ++k) rgba[k] = op.color[k];
            }
            if (!submit_quad(s, x0, y0, rw, rh, 0.0f, rgba)) return false;
        }
    }
    const auto& z = st.zs;
    const bool depth = (op.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write) && z.valid();
    const uint32_t stencil = op.mask & abi::kPipeClearStencil && z.valid() ? (all ? 255u : st.ds.front.writemask) : 0;
    if (depth || stencil) {
        uint32_t x0, y0, rw, rh;
        rect(z.width, z.height, x0, y0, rw, rh);
        if (rw && rh) {
            MsLayout ml;
            if (!ms_surf_ok(d, z, samples, ml)) return false;
            DrawState s{};
            s.width = z.width, s.height = z.height, s.ntargets = 1, s.shader_mask = 0;
            const uint64_t base = ml.align_mc(vram_mc(d, z.mem.vram));
            s.depth = ml.depth ? base + ml.slice_bytes * z.layer : 0;
            s.stencil = ml.stencil ? base + ml.s_off + ml.s_slice_bytes * z.layer : 0;
            s.z_format_db = ml.db_fmt;
            s.depth_test = depth && ml.depth, s.depth_write = depth && ml.depth;
            s.depth_func = abi::PipeCompare::kAlways;
            if (stencil && ml.stencil) {
                s.stencil_en = true;
                s.st_front = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep,
                              abi::PipeStencilOp::kReplace, static_cast<uint8_t>(op.stencil), 0xff,
                              static_cast<uint8_t>(stencil)};
                s.st_back = s.st_front;
            }
            const float rgba[4]{};
            if (!submit_quad(s, x0, y0, rw, rh, gpu::fmath::clamp(op.depth, 0.f, 1.f), rgba)) return false;
        }
    }
    d.invalidate();
    ++d.hw_clears;
    return true;
}

bool clear(FbDev* self, P::State& st, const P::Clear& op) {
    auto& d = *reinterpret_cast<Device*>(self);
    const bool all = op.mask & abi::kPipeClearNoMasks;
    const uint32_t samples = P::target_samples(st);
    if (samples > 1) return ms_clear(d, self, st, op, samples);
    if (!d.queue.ready || !self->hw_fill_area) return false;
    auto rect = [&](uint32_t w, uint32_t h, uint32_t& x0, uint32_t& y0, uint32_t& rw, uint32_t& rh) {
        x0 = 0, y0 = 0, rw = w, rh = h;
        if (!st.scissor_en) return;
        const auto& r = st.scissor;
        if (r.x >= w || r.y >= h || !r.w || !r.h) { rw = rh = 0; return; }
        x0 = r.x, y0 = r.y;
        rw = r.w < w - r.x ? r.w : w - r.x;
        rh = r.h < h - r.y ? r.h : h - r.y;
    };
    const auto& z = st.zs;
    const bool depth = (op.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write) && z.valid();
    const uint32_t stencil = op.mask & abi::kPipeClearStencil && z.valid() ? (all ? 255u : st.ds.front.writemask) : 0;
    const bool zok = z.fmt == F::kZ24UnormS8Uint || z.fmt == F::kZ32Float ||
                     (z.fmt == F::kZ32FloatS8X24Uint && !stencil);
    const bool zscissored = st.scissor_en && (st.scissor.x || st.scissor.y || st.scissor.w < z.width || st.scissor.h < z.height);
    if ((depth || stencil) && (zscissored || !zok ||
                               z.tiling || z.driver_zs || !z.pitch || z.layers != 1 || !in_vram(d, z.mem))) {
        self->pipe_reason = zscissored ? "scissored clear" : "depth clear";
        return false;
    }
    uint8_t pixel[16];
    if (op.mask & abi::kPipeClearColor) {
        for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
            const auto& c = st.color[i];
            if (!c.valid()) continue;
            uint32_t x0, y0, rw, rh;
            rect(c.width, c.height, x0, y0, rw, rh);
            if (!rw || !rh) continue;
            const uint32_t bytes = P::fmt_info(c.fmt).bytes;
            if ((bytes != 1 && bytes != 2 && bytes != 4) || ((uint64_t{x0} * bytes) & 3u) || ((uint64_t{rw} * bytes) & 3u) ||
                c.tiling || c.driver_zs || c.layers != 1 || !c.pitch || !in_vram(d, c.mem) ||
                (!all && (st.blend[i].color_mask & 15) != 15) || !gpu::sw::sw_pack_clear(c.fmt, op, pixel)) {
                self->pipe_reason = "colour clear";
                return false;
            }
        }
    }
    if (op.mask & abi::kPipeClearColor) {
        for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
            const auto& c = st.color[i];
            if (!c.valid()) continue;
            uint32_t x0, y0, rw, rh;
            rect(c.width, c.height, x0, y0, rw, rh);
            if (!rw || !rh) continue;
            overlap_resolve(d, c.mem.vram, c.mem.size);
            const uint32_t bytes = P::fmt_info(c.fmt).bytes;
            gpu::sw::sw_pack_clear(c.fmt, op, pixel);
            const uint32_t value = bytes == 1 ? pixel[0] : bytes == 2 ? abi::rd_le16(pixel) : abi::rd_le32(pixel);
            if (!self->hw_fill_area(self, Area{c.mem.vram, c.pitch, x0, y0}, rw, rh, bytes, value)) return false;
        }
    }
    if (depth || stencil) {
        const P::Surface zs = host_surface(d, z);
        const float v = gpu::fmath::clamp(op.depth, 0.f, 1.f);
        const bool packed = z.fmt == F::kZ24UnormS8Uint;
        const uint32_t mask = packed ? (depth ? 0xffffffu : 0) | (stencil << 24) : (depth ? ~0u : 0);
        const uint32_t bits = packed ? gpu::sw::unorm24(v) | (uint32_t{op.stencil} << 24) : gpu::fmath::bits(v);
        const float native = packed ? float(bits & 0xffffffu) / 16777215.f : v;
        if (mask && !(depth && !stencil && depth_clear_tiles(d, zs, gpu::fmath::bits(native)))) {
            if (!depth_resolve(d) || !depth_fill(d, zs, bits, mask)) return false;
        }
    }
    ++d.hw_clears;
    return true;
}

bool pipe_blit(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
               abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    auto& d = *reinterpret_cast<Device*>(self);
    if (!dr.w || !dr.h || !sr.w || !sr.h) return true;
    if (dst.samples != 1 || src.samples != 1 || dst.tiling || src.tiling || dst.driver_zs || src.driver_zs ||
        !dst.pitch || !src.pitch || dst.layers != 1 || src.layers != 1 ||
        !in_vram(d, dst.mem) || !in_vram(d, src.mem)) {
        self->pipe_reason = "blit layout";
        return false;
    }
    const uint64_t s0 = src.mem.vram, s1 = s0 + src.mem.size, d0 = dst.mem.vram, d1 = d0 + dst.mem.size;
    if (s0 < d1 && d0 < s1) {
        self->pipe_reason = "overlapping blit";
        return false;
    }
    overlap_resolve(d, src.mem.vram, src.mem.size);
    overlap_resolve(d, dst.mem.vram, dst.mem.size);
    const P::FmtInfo& df = P::fmt_info(dst.fmt);
    // Fast path: unscaled, unmirrored, same-format 1/2/4-byte copy via MEC compute.
    if (dst.fmt == src.fmt && dr.w == sr.w && dr.h == sr.h && !mirror_x && !mirror_y && self->hw_copy_area &&
        (df.bytes == 1 || df.bytes == 2 || df.bytes == 4) &&
        !((uint64_t{dr.x} * df.bytes) & 3u) && !((uint64_t{sr.x} * df.bytes) & 3u) &&
        !((uint64_t{dr.w} * df.bytes) & 3u)) {
        if (self->hw_copy_area(self, Area{dst.mem.vram, dst.pitch, dr.x, dr.y},
                               Area{src.mem.vram, src.pitch, sr.x, sr.y}, dr.w, dr.h, df.bytes)) {
            ++d.hw_blits;
            return true;
        }
    }
    // General 3D textured-quad blit for scaling, mirroring, filtering, and color format conversion.
    const FormatInfo* dfi = nullptr;
    if (!d.gfx.ready || d.texture.vs.empty() || d.texture.ps.empty() ||
        !target_format(dst.fmt, dfi) || P::fmt_is_integer(dst.fmt) || P::fmt_is_integer(src.fmt) ||
        df.kind == P::kDepth || P::fmt_info(src.fmt).kind == P::kDepth ||
        (dst.pitch & 255) || (vram_mc(d, dst.mem.vram) & 255) ||
        dst.width > 16384 || dst.height > 16384 ||
        uint64_t{dst.pitch} * (dst.height - 1) + uint64_t{dst.width} * df.bytes > dst.mem.size) {
        self->pipe_reason = "blit format";
        return false;
    }
    P::TexBinding tb{};
    tb.tex.mem = src.mem, tb.tex.fmt = src.fmt, tb.tex.target = abi::PipeTexTarget::k2D;
    tb.tex.width = src.width, tb.tex.height = src.height, tb.tex.depth = 1, tb.tex.levels = 1, tb.tex.samples = 1;
    tb.tex.pitch = src.pitch;
    for (uint8_t c = 0; c < 4; ++c) tb.tex.swizzle[c] = c;
    tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
    tb.samp.min = tb.samp.mag = filter, tb.samp.mip = abi::PipeMipFilter::kNone;
    ImageView iv;
    uint32_t samp[4];
    const char* why = nullptr;
    if (!image_descriptor(d.isa, tb.tex, vram_mc(d, src.mem.vram), iv, why) ||
        !sampler_descriptor(d.isa, tb, samp, why)) {
        self->pipe_reason = why ? why : "blit source";
        return false;
    }
    if (!upload(d, d.texture.vs, d.blit_vs_mc, d.blit_vs_gen) ||
        !upload(d, d.texture.ps, d.blit_ps_mc, d.blit_ps_gen) || d.blit_vs_gen != d.code_gen) {
        if (!upload(d, d.texture.vs, d.blit_vs_mc, d.blit_vs_gen) ||
            !upload(d, d.texture.ps, d.blit_ps_mc, d.blit_ps_gen)) {
            self->pipe_reason = "blit shader";
            return false;
        }
    }
    Frame f{d, (depth_reserve(d) + 65535u) & ~65535u};
    uint64_t v_mc = 0;
    uint8_t* vp = f.alloc(6u * 32u, v_mc, 256);
    if (!vp) {
        self->pipe_reason = "blit memory";
        return false;
    }
    const float x0 = static_cast<float>(dr.x), y0 = static_cast<float>(dr.y);
    const float x1 = static_cast<float>(dr.x + dr.w), y1 = static_cast<float>(dr.y + dr.h);
    const float iw = 1.0f / static_cast<float>(src.width), ih = 1.0f / static_cast<float>(src.height);
    float u0 = static_cast<float>(sr.x) * iw, u1 = static_cast<float>(sr.x + sr.w) * iw;
    float v0 = static_cast<float>(sr.y) * ih, v1 = static_cast<float>(sr.y + sr.h) * ih;
    if (mirror_x) { const float t = u0; u0 = u1; u1 = t; }
    if (mirror_y) { const float t = v0; v0 = v1; v1 = t; }
    const float verts[6][8] = {
        {x0, y0, 0, 1, u0, v0, 0, 0}, {x1, y0, 0, 1, u1, v0, 0, 0}, {x1, y1, 0, 1, u1, v1, 0, 0},
        {x0, y0, 0, 1, u0, v0, 0, 0}, {x1, y1, 0, 1, u1, v1, 0, 0}, {x0, y1, 0, 1, u0, v1, 0, 0},
    };
    __builtin_memcpy(vp, verts, sizeof verts);
    DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0};
    s.width = dst.width, s.height = dst.height;
    s.x0 = dr.x, s.y0 = dr.y, s.x1 = dr.x + dr.w, s.y1 = dr.y + dr.h;
    s.vs = d.blit_vs_mc, s.ps = d.blit_ps_mc;
    s.prim = abi::PipePrim::kTriangles, s.vertices = 6;
    if (!vertex_descriptor(d.isa, v_mc, 6, s.vs_user)) return false;
    s.vs_user_count = 4, s.vs_vgprs = 16;
    for (uint32_t i = 0; i < 8; ++i) s.ps_user[i] = iv.words[i];
    for (uint32_t i = 0; i < 4; ++i) s.ps_user[8 + i] = samp[i];
    s.ps_user_count = 12;
    s.ntargets = 1, s.shader_mask = 15;
    s.targets[0] = {vram_mc(d, dst.mem.vram), dst.pitch, 0, dfi->cb, dfi->number, dfi->swap, df.bytes, 15};
    uint32_t cmd[kDrawMaxDw];
    const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
    if (!n || !gfx_ring_submit_async(d, d.gfx, cmd, n)) {
        self->pipe_reason = "blit failed";
        return false;
    }
    ++d.hw_blits;
    return true;
}

// Lazily compiled pixel shaders for MSAA resolve and sample fetch:
// 0=resolve2, 1=resolve4, 2=resolve8, 3=fetch_color, 4=fetch_depth
struct MsResolveCache {
    Isa isa = Isa::kGfx103;
    bool built[5]{};
    PixelShader ps[5]{};
    uint64_t mc[5]{};
    uint32_t gen[5]{};
};
MsResolveCache g_ms_cache{};

const PixelShader* ms_resolve_ps(Device& d, uint32_t kind, uint64_t& mc_out) {
    if (g_ms_cache.isa != d.isa) g_ms_cache = {.isa = d.isa};
    if (!g_ms_cache.built[kind]) {
        S::Module ir;
        ir.stage = S::Stage::kFragment;
        ir.cbuf(0, 1);
        ir.sampler(0, S::TexTarget::k2DMS);
        const auto in = ir.input(S::Sem::kGeneric, 0, S::Interp::kNoPerspective);
        const auto coord = ir.temp();
        ir.emit(S::Op::kFloor, S::rdst(coord, 3), S::isrc(in));
        ir.emit(S::Op::kF2I, S::rdst(coord, 3), S::rsrc(coord));
        if (kind == 4) {
            const auto out = ir.output(S::Sem::kDepth, 0);
            const auto v = ir.temp();
            auto& tx = ir.emit(S::Op::kTxf, S::rdst(v, 1), S::rsrc(coord), S::csrc(0, 0));
            tx.unit = 0, tx.target = S::TexTarget::k2DMS;
            ir.emit(S::Op::kMov, S::odst(out, 1), S::rsrc(v));
        } else if (kind == 3) {
            const auto out = ir.output(S::Sem::kColor, 0);
            const auto v = ir.temp();
            auto& tx = ir.emit(S::Op::kTxf, S::rdst(v, 15), S::rsrc(coord), S::csrc(0, 0));
            tx.unit = 0, tx.target = S::TexTarget::k2DMS;
            ir.emit(S::Op::kMov, S::odst(out, 15), S::rsrc(v));
        } else {
            const uint32_t ns = 2u << kind;
            const auto out = ir.output(S::Sem::kColor, 0);
            const auto acc = ir.temp(), tmp = ir.temp();
            for (uint32_t s = 0; s < ns; ++s) {
                auto& tx = ir.emit(S::Op::kTxf, S::rdst(s == 0 ? acc : tmp, 15), S::rsrc(coord),
                                   S::msrc(ir.imm_u(s, 0, 0, 0)));
                tx.unit = 0, tx.target = S::TexTarget::k2DMS;
                if (s > 0) ir.emit(S::Op::kAdd, S::rdst(acc, 15), S::rsrc(acc), S::rsrc(tmp));
            }
            const float inv = 1.0f / static_cast<float>(ns);
            ir.emit(S::Op::kMul, S::odst(out, 15), S::rsrc(acc), S::msrc(ir.imm_f(inv, inv, inv, inv)));
        }
        if (ir.failed() || !compile_pixel(d.isa, ir, PixelKey{}, g_ms_cache.ps[kind])) return nullptr;
        g_ms_cache.built[kind] = true;
    }
    if (!upload(d, g_ms_cache.ps[kind].fs.code, g_ms_cache.mc[kind], g_ms_cache.gen[kind])) return nullptr;
    mc_out = g_ms_cache.mc[kind];
    return &g_ms_cache.ps[kind];
}

bool pipe_blit_region(FbDev* self, const P::Surface& ds, const P::Surface& ss, const P::Blit& b) {
    auto& d = *reinterpret_cast<Device*>(self);
    if (ds.samples == 1 && ss.samples == 1) return false; // let pipe_srv route to pipe_blit
    if (!d.gfx.ready || d.solid.vs.empty() || d.texture.vs.empty() || d.texture.ps.empty()) return false;
    const P::BlitSpan xs = P::blit_span(b, 0, ds.width, ss.width);
    const P::BlitSpan ys = P::blit_span(b, 1, ds.height, ss.height);
    if (xs.empty() || ys.empty()) return true;
    const bool is_depth = (b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil)) != 0;
    if (is_depth && (b.mask & abi::kPipeBlitStencil)) {
        self->pipe_reason = "multisampled stencil blit";
        return false;
    }
    const uint32_t drx = xs.p0, dry = ys.p0, drw = xs.p1 - xs.p0, drh = ys.p1 - ys.p0;
    // 1 -> N broadcast (color only)
    if (ss.samples == 1 && ds.samples > 1) {
        if (is_depth) return false;
        const FormatInfo* dfi = nullptr;
        MsLayout dml;
        if (!target_format(ds.fmt, dfi) || P::fmt_is_integer(ds.fmt) || P::fmt_is_integer(ss.fmt) ||
            !ms_surf_ok(d, ds, ds.samples, dml) || dml.depth || !in_vram(d, ss.mem) || !ss.pitch) return false;
        overlap_resolve(d, ss.mem.vram, ss.mem.size);
        P::TexBinding tb{};
        tb.tex.mem = ss.mem, tb.tex.fmt = ss.fmt, tb.tex.target = abi::PipeTexTarget::k2D;
        tb.tex.width = ss.width, tb.tex.height = ss.height, tb.tex.depth = 1, tb.tex.levels = 1, tb.tex.samples = 1;
        tb.tex.pitch = ss.pitch;
        for (uint8_t c = 0; c < 4; ++c) tb.tex.swizzle[c] = c;
        tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
        tb.samp.min = tb.samp.mag = abi::PipeFilter::kNearest, tb.samp.mip = abi::PipeMipFilter::kNone;
        ImageView iv;
        uint32_t samp[4];
        const char* why = nullptr;
        if (!image_descriptor(d.isa, tb.tex, vram_mc(d, ss.mem.vram), iv, why) ||
            !sampler_descriptor(d.isa, tb, samp, why)) return false;
        if (!upload(d, d.texture.vs, d.blit_vs_mc, d.blit_vs_gen) ||
            !upload(d, d.texture.ps, d.blit_ps_mc, d.blit_ps_gen) || d.blit_vs_gen != d.code_gen) {
            if (!upload(d, d.texture.vs, d.blit_vs_mc, d.blit_vs_gen) ||
                !upload(d, d.texture.ps, d.blit_ps_mc, d.blit_ps_gen)) return false;
        }
        Frame f{d, (depth_reserve(d) + 65535u) & ~65535u};
        uint64_t v_mc = 0;
        uint8_t* vp = f.alloc(6u * 32u, v_mc, 256);
        if (!vp) return false;
        const float x0 = static_cast<float>(drx), y0 = static_cast<float>(dry);
        const float x1 = static_cast<float>(drx + drw), y1 = static_cast<float>(dry + drh);
        const float iw = 1.0f / static_cast<float>(ss.width), ih = 1.0f / static_cast<float>(ss.height);
        const float u0 = xs.s0 * iw, u1 = xs.s1 * iw, v0 = ys.s0 * ih, v1 = ys.s1 * ih;
        const float verts[6][8] = {
            {x0, y0, 0, 1, u0, v0, 0, 0}, {x1, y0, 0, 1, u1, v0, 0, 0}, {x1, y1, 0, 1, u1, v1, 0, 0},
            {x0, y0, 0, 1, u0, v0, 0, 0}, {x1, y1, 0, 1, u1, v1, 0, 0}, {x0, y1, 0, 1, u0, v1, 0, 0},
        };
        __builtin_memcpy(vp, verts, sizeof verts);
        DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0};
        s.width = ds.width, s.height = ds.height;
        s.x0 = drx, s.y0 = dry, s.x1 = drx + drw, s.y1 = dry + drh;
        s.vs = d.blit_vs_mc, s.ps = d.blit_ps_mc, s.prim = abi::PipePrim::kTriangles, s.vertices = 6;
        if (!vertex_descriptor(d.isa, v_mc, 6, s.vs_user)) return false;
        s.vs_user_count = 4, s.vs_vgprs = 16;
        for (uint32_t i = 0; i < 8; ++i) s.ps_user[i] = iv.words[i];
        for (uint32_t i = 0; i < 4; ++i) s.ps_user[8 + i] = samp[i];
        s.ps_user_count = 12;
        s.samples = static_cast<uint8_t>(ds.samples), s.msaa_en = true, s.sample_mask = ~0u;
        s.ntargets = 1, s.shader_mask = 15;
        s.targets[0] = {dml.align_mc(vram_mc(d, ds.mem.vram)) + dml.slice_bytes * ds.layer, 0, 0,
                        dfi->cb, dfi->number, dfi->swap, P::fmt_info(ds.fmt).bytes, 15, static_cast<uint8_t>(dml.sw_mode)};
        uint32_t cmd[kDrawMaxDw];
        const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
        if (!n || !gfx_ring_submit_async(d, d.gfx, cmd, n)) return false;
        ++d.hw_blits;
        return true;
    }
    // N -> 1 resolve or N -> N copy
    MsLayout sml;
    if (!ms_surf_ok(d, ss, ss.samples, sml)) return false;
    const bool to_ms = ds.samples > 1;
    if (to_ms && ds.samples != ss.samples) return false;
    const bool integer = !is_depth && (P::fmt_is_integer(ss.fmt) || P::fmt_is_integer(ds.fmt));
    const uint32_t kind = is_depth ? 4u : (to_ms || integer) ? 3u : (ss.samples == 2 ? 0u : ss.samples == 4 ? 1u : 2u);
    uint64_t ps_mc = 0;
    const PixelShader* pso = ms_resolve_ps(d, kind, ps_mc);
    if (!pso) return false;
    if (!upload(d, d.solid.vs, d.solid_vs_mc, d.solid_vs_gen) || d.solid_vs_gen != d.code_gen) {
        if (!upload(d, d.solid.vs, d.solid_vs_mc, d.solid_vs_gen)) return false;
        pso = ms_resolve_ps(d, kind, ps_mc);
        if (!pso) return false;
    }
    // Source T# as k2DMS (raw for identical sRGB N->N copy)
    const bool raw_srgb = !is_depth && to_ms && ds.fmt == ss.fmt && P::fmt_info(ss.fmt).srgb;
    const F sfmt = !raw_srgb ? ss.fmt : ss.fmt == F::kB8G8R8A8Srgb ? F::kB8G8R8A8Unorm : F::kR8G8B8A8Unorm;
    P::Texture stex{};
    stex.mem = ss.mem, stex.fmt = sfmt, stex.target = abi::PipeTexTarget::k2DMS;
    stex.width = ss.tex_width, stex.height = ss.tex_height, stex.depth = ss.depth, stex.levels = 1;
    stex.samples = ss.samples, stex.driver_layout = true, stex.first_layer = ss.layer, stex.layers = 1;
    for (uint8_t c = 0; c < 4; ++c) stex.swizzle[c] = c;
    ImageView iv;
    const char* why = nullptr;
    if (!image_descriptor(d.isa, stex, vram_mc(d, ss.mem.vram), iv, why)) return false;
    const FormatInfo* dfi = nullptr;
    MsLayout dml;
    if (is_depth) {
        if (to_ms) {
            if (!ms_surf_ok(d, ds, ds.samples, dml) || !dml.depth) return false;
        } else {
            if ((ds.fmt != F::kZ24UnormS8Uint && ds.fmt != F::kZ32Float && ds.fmt != F::kZ32FloatS8X24Uint) ||
                ds.tiling || ds.driver_zs || !ds.pitch || ds.layers != 1 || !in_vram(d, ds.mem)) return false;
        }
    } else {
        const F dfmt = raw_srgb ? sfmt : ds.fmt;
        if (!target_format(dfmt, dfi)) return false;
        if (to_ms) {
            if (!ms_surf_ok(d, ds, ds.samples, dml) || dml.depth) return false;
        } else {
            if (ds.tiling || ds.driver_zs || !ds.pitch || (ds.pitch & 255) || ds.layers != 1 ||
                !in_vram(d, ds.mem) || (vram_mc(d, ds.mem.vram) & 255)) return false;
            overlap_resolve(d, ds.mem.vram, ds.mem.size);
        }
    }
    const uint32_t passes = to_ms ? ds.samples : 1u;
    for (uint32_t pass = 0; pass < passes; ++pass) {
        DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0};
        s.width = ds.width, s.height = ds.height;
        s.x0 = drx, s.y0 = dry, s.x1 = drx + drw, s.y1 = dry + drh;
        if (is_depth) {
            s.ntargets = 1, s.shader_mask = 0;
            if (to_ms) {
                s.depth = dml.align_mc(vram_mc(d, ds.mem.vram)) + dml.slice_bytes * ds.layer;
                s.z_format_db = dml.db_fmt;
            } else {
                DepthLayout dl;
                const P::Surface zs = host_surface(d, ds);
                if (!dl.init(d.isa, d.read(d.regs.gb_addr_config), zs.width, zs.height) ||
                    dl.bytes > d.render_bytes / 2 || !depth_acquire(d, zs, dl)) return false;
                s.depth = d.mc + d.render;
            }
            s.depth_test = true, s.depth_write = true, s.depth_func = abi::PipeCompare::kAlways;
        } else {
            s.ntargets = 1, s.shader_mask = 15;
            if (to_ms) {
                s.targets[0] = {dml.align_mc(vram_mc(d, ds.mem.vram)) + dml.slice_bytes * ds.layer, 0, 0,
                                dfi->cb, dfi->number, dfi->swap, P::fmt_info(ds.fmt).bytes, 15, static_cast<uint8_t>(dml.sw_mode)};
            } else {
                s.targets[0] = {vram_mc(d, ds.mem.vram), ds.pitch, 0,
                                dfi->cb, dfi->number, dfi->swap, P::fmt_info(ds.fmt).bytes, 15, 0};
            }
        }
        Frame f{d, (depth_reserve(d) + 65535u) & ~65535u};
        uint64_t v_mc = 0, img_mc = 0, cb_mc = 0, cbt_mc = 0;
        uint8_t* vp = f.alloc(6u * 32u, v_mc, 256);
        uint8_t* ip = f.alloc(kImageStride, img_mc, 256);
        uint8_t* cp = f.alloc(16, cb_mc, 16);
        uint8_t* cbt = f.alloc(16 * P::kMaxCbufs, cbt_mc, 256);
        if (!vp || !ip || !cp || !cbt || !vertex_descriptor(d.isa, v_mc, 6, s.vs_user)) return false;
        const float x0 = static_cast<float>(drx), y0 = static_cast<float>(dry);
        const float x1 = static_cast<float>(drx + drw), y1 = static_cast<float>(dry + drh);
        const float verts[6][8] = {
            {x0, y0, 0, 1, xs.s0, ys.s0, 0, 0}, {x1, y0, 0, 1, xs.s1, ys.s0, 0, 0}, {x1, y1, 0, 1, xs.s1, ys.s1, 0, 0},
            {x0, y0, 0, 1, xs.s0, ys.s0, 0, 0}, {x1, y1, 0, 1, xs.s1, ys.s1, 0, 0}, {x0, y1, 0, 1, xs.s0, ys.s1, 0, 0},
        };
        __builtin_memcpy(vp, verts, sizeof verts);
        __builtin_memset(ip, 0, kImageStride);
        for (uint32_t i = 0; i < 8; ++i) abi::wr_le32(ip + 4 * i, iv.words[i]);
        abi::wr_le32(cp, pass);
        abi::wr_le32(cp + 4, 0), abi::wr_le32(cp + 8, 0), abi::wr_le32(cp + 12, 0);
        __builtin_memset(cbt, 0, 16 * P::kMaxCbufs);
        raw_descriptor(d.isa, cbt, cb_mc, 16);
        s.vs = d.solid_vs_mc, s.ps = ps_mc, s.prim = abi::PipePrim::kTriangles, s.vertices = 6;
        s.vs_user_count = 4, s.vs_vgprs = 16;
        s.ps_user[0] = static_cast<uint32_t>(img_mc), s.ps_user[1] = static_cast<uint32_t>(img_mc >> 32);
        s.ps_user[2] = static_cast<uint32_t>(cbt_mc), s.ps_user[3] = static_cast<uint32_t>(cbt_mc >> 32);
        s.ps_user_count = kPixelUserSgprs;
        s.ps_general = true, s.ps_vgprs = pso->fs.num_vgprs, s.ps_input_ena = pso->input_ena;
        s.col_format = pso->col_format, s.z_format = pso->z_format, s.db_shader = pso->db_control;
        s.vs_params = 1, s.ps_params = 1, s.ps_input_cntl[0] = 0;
        s.samples = static_cast<uint8_t>(ds.samples);
        s.msaa_en = to_ms;
        s.sample_mask = to_ms ? (1u << pass) : ~0u;
        uint32_t cmd[kDrawMaxDw];
        const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
        if (!n || !gfx_ring_submit_async(d, d.gfx, cmd, n)) return false;
        if (is_depth && !to_ms) d.z_dirty = true;
    }
    ++d.hw_blits;
    return true;
}

uint64_t pipe_tex_size(FbDev*, const P::Texture& t) {
    if (t.samples <= 1) return 0;
    const bool ms_t = t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::k2DArray ||
                      t.target == abi::PipeTexTarget::k2DMS || t.target == abi::PipeTexTarget::k2DMSArray;
    MsLayout ml;
    return ms_t && t.levels == 1 && ms_layout(t.fmt, t.samples, t.width, t.height, t.depth, ml) ? ml.bytes : 0;
}

constexpr uint32_t kQSlotBytes = 256, kQSlots = 256, kQPoolBytes = kQSlotBytes * kQSlots, kQStatEnd = 128, kQRbs = 16;

struct QuerySlot {
    uint32_t off = 0, seq = 0;
};

struct RdnaQuery {
    bool fence = false, cs = false, active = false;
    int8_t stat = -1;
    QuerySlot open{};
    gpu::Vec<QuerySlot> pend;
    uint64_t total = 0, cs_begin = 0;
};

bool qslot_alloc(Device& d, QuerySlot& s) {
    if (!d.qpool || d.qfree.empty()) return false;
    s.off = d.qfree.back();
    d.qfree.pop();
    s.seq = 0;
    auto* p = reinterpret_cast<volatile uint32_t*>(d.vram + d.qpool + s.off);
    for (uint32_t i = 0; i < kQSlotBytes / 4; ++i) p[i] = 0;
    d.flush();
    return true;
}

bool emit_zpass(Device& d, uint32_t off) {
    const uint64_t mc = d.mc + d.qpool + off;
    const uint32_t pm4[4] = {pm4_type3(0x46, 3), 21u | (1u << 8), static_cast<uint32_t>(mc), static_cast<uint32_t>(mc >> 32)};
    return gfx_ring_submit_async(d, d.gfx, pm4, 4, false);
}

bool emit_pipestat(Device& d, uint32_t off) {
    const uint64_t mc = d.mc + d.qpool + off;
    const uint32_t pm4[6] = {pm4_type3(0x46, 1), 25u, pm4_type3(0x46, 3), 30u | (2u << 8),
                             static_cast<uint32_t>(mc), static_cast<uint32_t>(mc >> 32)};
    return gfx_ring_submit_async(d, d.gfx, pm4, 6, false);
}

P::Query* query_create(FbDev* self, abi::PipeQueryType type, uint32_t stream) {
    using T = abi::PipeQueryType;
    static constexpr int8_t kStatDw[abi::kPipeQueryStats] = {14, 12, 6, 8, 10, 4, 2, 0, 16, 18, 20};
    const uint32_t si = static_cast<uint32_t>(type) - abi::kPipeQueryStatFirst;
    const bool stat = si < abi::kPipeQueryStats;
    if ((type != T::kSamplesPassed && type != T::kFence && !stat) || stream != 0) {
        self->pipe_reason = "query type";
        return nullptr;
    }
    auto* q = gpu::make<RdnaQuery>();
    if (!q) return nullptr;
    q->fence = type == T::kFence;
    q->cs = stat && si == 10u; // compute dispatches run on MEC, not the GFX ring
    q->stat = stat && !q->cs ? kStatDw[si] : int8_t{-1};
    return reinterpret_cast<P::Query*>(q);
}

void query_destroy(FbDev* self, P::Query* hq) {
    auto& d = *reinterpret_cast<Device*>(self);
    auto* q = reinterpret_cast<RdnaQuery*>(hq);
    if (!q) return;
    if ((q->active || !q->pend.empty()) && d.gfx.ready) (void)gfx_ring_wait_idle(d, d.gfx);
    if (q->active && !q->fence && !q->cs) (void)d.qfree.push(q->open.off);
    for (const auto& s : q->pend)
        if (!q->fence && !q->cs) (void)d.qfree.push(s.off);
    gpu::destroy(q);
}

bool query_begin(FbDev* self, P::Query* hq) {
    auto& d = *reinterpret_cast<Device*>(self);
    auto* q = reinterpret_cast<RdnaQuery*>(hq);
    if (!d.gfx.ready || !q || q->active || !q->pend.reserve(q->pend.size() + 1u)) return false;
    if (q->fence) return q->active = true;
    if (q->cs) return q->cs_begin = d.cs_invocations, q->active = true;
    if (!qslot_alloc(d, q->open)) return false;
    const bool ok = q->stat >= 0 ? emit_pipestat(d, q->open.off) : emit_zpass(d, q->open.off);
    if (!ok) return (void)d.qfree.push(q->open.off), false;
    return q->active = true;
}

bool query_end(FbDev* self, P::Query* hq) {
    auto& d = *reinterpret_cast<Device*>(self);
    auto* q = reinterpret_cast<RdnaQuery*>(hq);
    if (!d.gfx.ready || !q || !q->active) return false;
    if (q->cs) {
        q->total += d.cs_invocations - q->cs_begin;
        q->active = false;
        return true;
    }
    if (q->fence) {
        q->open.seq = d.gfx.fence_seq;
        q->active = false;
        (void)q->pend.push(q->open);
        return true;
    }
    const bool ok = q->stat >= 0 ? emit_pipestat(d, q->open.off + kQStatEnd) : emit_zpass(d, q->open.off + 8u);
    if (!ok) return false;
    q->open.seq = d.gfx.fence_seq;
    q->active = false;
    (void)q->pend.push(q->open);
    return true;
}

QueryState query_result(FbDev* self, P::Query* hq, bool wait, uint64_t& value) {
    auto& d = *reinterpret_cast<Device*>(self);
    auto* q = reinterpret_cast<RdnaQuery*>(hq);
    auto collect = [&] {
        for (size_t i = 0; i < q->pend.size();) {
            const QuerySlot s = q->pend[i];
            if (!gfx_ring_fence_passed(d, d.gfx, s.seq)) {
                ++i;
                continue;
            }
            if (!q->fence) {
                const auto* p = reinterpret_cast<const volatile uint32_t*>(d.vram + d.qpool + s.off);
                auto u64 = [&](uint32_t w) { return abi::le32_to_cpu(p[w]) | (uint64_t{abi::le32_to_cpu(p[w + 1u])} << 32); };
                if (q->stat >= 0) {
                    q->total += u64(kQStatEnd / 4u + static_cast<uint32_t>(q->stat)) - u64(static_cast<uint32_t>(q->stat));
                } else {
                    for (uint32_t rb = 0; rb < kQRbs; ++rb) {
                        const uint64_t b = u64(rb * 4u), e = u64(rb * 4u + 2u);
                        if ((b >> 63) && (e >> 63)) q->total += e - b;
                    }
                }
                (void)d.qfree.push(s.off);
            }
            q->pend[i] = q->pend.back();
            q->pend.pop();
        }
        return q->pend.empty();
    };
    if (!collect()) {
        if (!wait && d.gfx.ready) return QueryState::kPending;
        if (!gfx_ring_wait_idle(d, d.gfx) || !collect()) return QueryState::kLost;
    }
    value = q->total;
    return QueryState::kReady;
}

uint64_t rdna_fence(FbDev* self) {
    auto& d = *reinterpret_cast<Device*>(self);
    return d.gfx.ready ? uint64_t{d.gfx.fence_seq} : 0;
}

bool rdna_fence_passed(FbDev* self, uint64_t token) {
    auto& d = *reinterpret_cast<Device*>(self);
    return !token || !d.gfx.ready || gfx_ring_fence_passed(d, d.gfx, static_cast<uint32_t>(token));
}

} // namespace

P::Shader* graphics_create(Device& d, const S::Module& ir) {
    if (!d.base.pipe_draw || (ir.stage != S::Stage::kVertex && ir.stage != S::Stage::kFragment)) {
        d.base.pipe_reason = "graphics stage";
        return nullptr;
    }
    auto* p = gpu::make<Program>();
    if (!p) return nullptr;
    p->ir = &ir;
    // Pixel shaders without storage images compile once for the common key to report refusals early.
    if (ir.stage == S::Stage::kFragment && ir.images.empty()) {
        const char* why = nullptr;
        if (!pixel_variant(d, *p, PixelKey{}, S::LinearImages{}, why)) {
            d.base.pipe_reason = why;
            gpu::destroy(p);
            return nullptr;
        }
    }
    return reinterpret_cast<P::Shader*>(p);
}

void graphics_destroy(P::Shader* sh) { gpu::destroy(prog(sh)); }

void attach_pipe3d(Device& d) {
    if (!d.code) {
        for (uint32_t size = 4u << 20; size >= (256u << 10); size >>= 1)
            if ((d.code = d.alloc(size, 65536))) {
                d.code_bytes = size;
                break;
            }
        if (!d.code) return;
    }
    if (!d.qpool && (d.qpool = d.alloc(kQPoolBytes, 4096))) {
        for (uint32_t i = 0; i < kQSlots; ++i) (void)d.qfree.push(i * kQSlotBytes);
    }
    auto& b = d.base;
    b.pipe_caps = [](FbDev*, abi::PipeCaps& c) {
        // Software runs what the driver declines while single-sample layouts are linear.
        gpu::sw::sw_pipe_caps(c);
        c.sample_counts &= 1u | 2u | 4u | 8u;
        c.features |= abi::kPipeFeatTexMs;
        c.samples_bits = 64;
        if (c.max_cs_threads > 1024) c.max_cs_threads = 1024;
        if (c.max_cs_size_x > 1024) c.max_cs_size_x = 1024;
        if (c.max_cs_size_y > 1024) c.max_cs_size_y = 1024;
        if (c.max_cs_size_z > 1024) c.max_cs_size_z = 1024;
        if (c.max_cs_shared > 65536) c.max_cs_shared = 65536;
    };
    b.pipe_fmt_caps = [](FbDev*, abi::PipeFmt f) {
        uint32_t caps = gpu::sw::sw_pipe_fmt_caps(f);
        MsLayout ml;
        if (ms_layout(f, 4, 64, 64, 1, ml)) caps |= abi::kFmtCapMultisample;
        else caps &= ~abi::kFmtCapMultisample;
        return caps;
    };
    b.pipe_draw_supported = supported;
    b.pipe_draw = draw;
    b.pipe_clear = clear;
    b.pipe_blit = pipe_blit;
    b.pipe_blit_region = pipe_blit_region;
    b.pipe_tex_size = pipe_tex_size;
    b.pipe_tex_views = true;
    b.pipe_2d_pitch = 256;
    b.pipe_tex_linear = true;
    b.pipe_cpu_upload = true;
    b.tex_pitch_align = 256;
    b.pipe_tex_row_align = 256; // the CB and texture unit take linear rows at 256 bytes
    b.hw_fence = rdna_fence;
    b.hw_fence_passed = rdna_fence_passed;
    if (d.qpool) {
        b.pipe_query_create = query_create;
        b.pipe_query_destroy = query_destroy;
        b.pipe_query_begin = query_begin;
        b.pipe_query_end = query_end;
        b.pipe_query_result = query_result;
    }
    d.wait_gfx = [](Device& dev) { return !dev.gfx.ready || gfx_ring_wait_idle(dev, dev.gfx); };
    // Every CPU or software access waits for the GPU first: write back the tiles.
    b.hw_wait_idle = [](FbDev* self) {
        auto& dev = *reinterpret_cast<Device*>(self);
        if (dev.gfx.ready) (void)gfx_ring_wait_idle(dev, dev.gfx);
        (void)depth_resolve(dev);
    };
    b.pipe_resolve_host = [](FbDev* self, uintptr_t ptr, uint64_t size) {
        auto& dev = *reinterpret_cast<Device*>(self);
        const uintptr_t addr = ptr < self->vram_bytes ? static_cast<uintptr_t>(host_address(dev, ptr)) : ptr;
        return depth_resolve_host(dev, addr, size);
    };
    b.pipe_cpu_wrote = [](FbDev* self, uint64_t off, uint64_t size) {
        auto& dev = *reinterpret_cast<Device*>(self);
        if (depth_overlaps(dev, static_cast<uintptr_t>(host_address(dev, off)), size)) depth_discard(dev);
    };
    b.hw_vram_free = [](FbDev* self, uint64_t off, uint64_t size) {
        auto& dev = *reinterpret_cast<Device*>(self);
        if (depth_overlaps(dev, reinterpret_cast<uintptr_t>(self->pixels) + off, size)) depth_discard(dev);
    };
    b.hw_3d_accel = true;
    b.hw_depth24 = true;
    d.graphics_info = "pipe_draw";
}

} // namespace fb::rdna
