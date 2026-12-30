// pipe_draw backend: shader/pipeline caches, clear, blit, queries, and device attachment
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-rdna/rdna_pipe3d_internal.h"
#include "drivers/amd-rdna/rdna_fp64.h"
#include "drivers/amd-rdna/rdna_vertex.h"
#include "drivers/common/pm4.h"
#include "core/mem.h"
#include "core/util/sw_pipe.h"
#include "core/util/sw_fmt.h"
#include "core/shader/fmath.h"

namespace fb::rdna {
namespace {

using namespace pipe3d;

constexpr uint32_t kMaxVariants = 32;

template <typename T>
void evict(gpu::Vec<T*>& list) {
    if (list.size() < kMaxVariants) return;
    gpu::destroy(list[0]);
    for (size_t i = 1; i < list.size(); ++i) list[i - 1] = list[i];
    list.pop();
}

} // namespace

namespace pipe3d {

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
    S::Module fp64;
    if (!lower_fp64(d.isa, ir, fp64)) {
        why = v->ps.fs.why = "pixel FP64 lowering";
        return nullptr;
    }
    if (!compile_pixel(d.isa, *ir, key, v->ps) || v->ps.fs.code.empty()) {
        why = v->ps.fs.why ? v->ps.fs.why : "pixel shader";
        v->ps.fs.code.clear();
        v->ps.fs.why = why;
        return nullptr;
    }
    return v;
}


} // namespace pipe3d

namespace {

// The VS depends on the linked FS inputs, which inputs are bound and their
// instance divisors, and the raster flags compile_vertex reads; formats and
// strides are in the descriptors.
bool vertex_key(const P::State& st, const PixelShader& ps, gpu::Vec<uint32_t>& key) {
    const auto& fs = *st.fs_ir;
    bool ok = key.push(static_cast<uint32_t>(ps.params.size())) && key.push(st.rs.flags & (abi::kPipeRsTwoSide | abi::kPipeRsProgPointSize)) &&
              key.push(st.rs.clip_mask);
    if (st.so.nbuf) {
        ok &= key.push(st.so.buf[0].stride) && key.push(st.so.ndecl);
        for (uint32_t i = 0; i < st.so.ndecl; ++i) {
            const auto& c = st.so.decl[i];
            ok &= key.push(static_cast<uint32_t>(c.sem)) && key.push(c.index) &&
                  key.push(c.offset | (uint32_t{c.first} << 16) | (uint32_t{c.count} << 24));
        }
    }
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

} // namespace

namespace pipe3d {

const VsVariant* vertex_variant(Device& d, Program& p, const P::State& st, const PixelShader& ps,
                                const S::LinearImages& imgs, const char*& why) {
    auto& key = p.scratch_key;
    key.clear();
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
    S::Module fp64;
    const auto* ir = stp->vs_ir;
    if (!lower_fp64(d.isa, ir, fp64)) {
        why = v->vs.why = "vertex FP64 lowering";
        return nullptr;
    }
    if (ir != stp->vs_ir) {
        if (stp == &st) st_low = st;
        st_low.vs_ir = ir;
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


} // namespace pipe3d

namespace {

constexpr uint32_t kMaxPassthroughParams = 32;
PassthroughVs g_pt_vs[kMaxPassthroughParams + 1]{};

} // namespace

namespace pipe3d {

PassthroughVs* passthrough_vs(Device& d, uint32_t nparams, const char*& why) {
    if (nparams > kMaxPassthroughParams) {
        why = "too many inputs";
        return nullptr;
    }
    auto& e = g_pt_vs[nparams];
    if (e.isa != d.isa) { e = {}; e.isa = d.isa; }
    if (e.built) return e.vs.code.empty() ? (why = e.vs.why ? e.vs.why : "passthrough vs", nullptr) : &e;
    S::Module vs_ir, fs_ir;
    vs_ir.stage = S::Stage::kVertex;
    fs_ir.stage = S::Stage::kFragment;
    const auto p_in = vs_ir.input(S::Sem::kGeneric, 0);
    const auto p_out = vs_ir.output(S::Sem::kPosition, 0);
    vs_ir.emit(S::Op::kMov, S::odst(p_out), S::isrc(p_in));
    uint8_t params[kMaxPassthroughParams]{};
    P::State st{};
    st.vs_ir = &vs_ir;
    st.fs_ir = &fs_ir;
    st.nattrib = nparams + 1u;
    st.attrib[0] = {0, 0, F::kR32G32B32A32Float, 0};
    for (uint32_t p = 0; p < nparams; ++p) {
        const auto in = vs_ir.input(S::Sem::kGeneric, static_cast<uint8_t>(p + 1u));
        const auto out = vs_ir.output(S::Sem::kGeneric, static_cast<uint8_t>(p));
        vs_ir.emit(S::Op::kMov, S::odst(out), S::isrc(in));
        fs_ir.input(S::Sem::kGeneric, static_cast<uint8_t>(p));
        params[p] = static_cast<uint8_t>(p);
        st.attrib[p + 1u] = {static_cast<uint8_t>(p + 1u), 0, F::kR32G32B32A32Float, static_cast<uint16_t>((p + 1u) * 16u)};
    }
    st.vb[0].stride = (nparams + 1u) * 16u;
    e.built = true;
    if (vs_ir.failed() || fs_ir.failed() || !compile_vertex(d.isa, st, params, nparams, e.vs) || e.vs.code.empty()) {
        why = e.vs.why ? e.vs.why : "passthrough vs";
        e.vs.code.clear();
        return nullptr;
    }
    return &e;
}


} // namespace pipe3d

namespace {

struct TessCache {
    Isa isa = Isa::kGfx103;
    TessEntry entries[8]{};
    uint32_t next = 0;
};
TessCache g_tess_cache{};

} // namespace

namespace pipe3d {

TessEntry* tess_variant(Device& d, const P::State& st, const PixelShader& ps, const char*& why) {
    if (d.isa != Isa::kGfx103 || !st.vs_ir || !st.tcs_ir || !st.tes_ir) return nullptr;
    if (g_tess_cache.isa != d.isa) {
        g_tess_cache.isa = d.isa;
        g_tess_cache.next = 0;
        for (auto& e : g_tess_cache.entries) e = {};
    }
    gpu::Vec<uint32_t> vk;
    if (!vertex_key(st, ps, vk)) return nullptr;
    auto key_eq = [](const gpu::Vec<uint32_t>& a, const gpu::Vec<uint32_t>& b) {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i)
            if (a[i] != b[i]) return false;
        return true;
    };
    for (auto& e : g_tess_cache.entries) {
        if (e.vs_ir == st.vs_ir && e.tcs_ir == st.tcs_ir && e.tes_ir == st.tes_ir &&
            e.patch_vertices == st.patch_vertices && key_eq(e.vs_key, vk) &&
            !e.lshs.code.empty() && !e.tes.code.empty())
            return &e;
    }
    TessLayout tl{};
    if (!plan_tess(*st.vs_ir, *st.tcs_ir, *st.tes_ir, st.patch_vertices, tl)) {
        why = "tessellation layout";
        return nullptr;
    }
    TessShader lshs{};
    VertexShader tes{};
    if (!compile_lshs(d.isa, st, *st.vs_ir, *st.tcs_ir, *st.tes_ir, tl, lshs)) {
        why = lshs.why ? lshs.why : "lshs compile";
        return nullptr;
    }
    if (!compile_tes(d.isa, st, *st.tes_ir, tl, ps.params.data(), static_cast<uint32_t>(ps.params.size()), tes)) {
        why = tes.why ? tes.why : "tes compile";
        return nullptr;
    }
    if (!d.tess_off) {
        constexpr uint32_t kOcBytes = 512u << 10, kTfBytes = 128u << 10;
        const uint32_t off = d.alloc(kOcBytes + kTfBytes, 4096u);
        if (!off) {
            why = "tessellation ring memory";
            return nullptr;
        }
        d.tess_off = off, d.tess_bytes = kOcBytes, d.tf_bytes = kTfBytes, d.tess_rings_dirty = true;
    }
    auto& dst = g_tess_cache.entries[g_tess_cache.next++ & 7u];
    dst = {};
    dst.vs_ir = st.vs_ir, dst.tcs_ir = st.tcs_ir, dst.tes_ir = st.tes_ir;
    dst.vs_key = static_cast<gpu::Vec<uint32_t>&&>(vk);
    dst.patch_vertices = st.patch_vertices, dst.tl = tl;
    dst.lshs = static_cast<TessShader&&>(lshs);
    dst.tes = static_cast<VertexShader&&>(tes);
    return &dst;
}

// Small cache of compiled GFX10.3 native HW geometry shader pipelines (merged ES-GS + Copy VS, optionally with LS-HS).

} // namespace pipe3d

namespace {

struct GsCache {
    Isa isa = Isa::kGfx103;
    GsEntry entries[8]{};
    uint32_t next = 0;
};
GsCache g_gs_cache{};

} // namespace

namespace pipe3d {

GsEntry* gs_variant(Device& d, const P::State& st, const PixelShader& ps, const char*& why) {
    if (d.isa != Isa::kGfx103 || !st.vs_ir || !st.gs_ir) return nullptr;
    const bool has_tess = st.tcs_ir != nullptr && st.tes_ir != nullptr;
    if (bool(st.tcs_ir) != bool(st.tes_ir)) return nullptr;
    if (g_gs_cache.isa != d.isa) {
        g_gs_cache.isa = d.isa;
        g_gs_cache.next = 0;
        for (auto& e : g_gs_cache.entries) e = {};
    }
    gpu::Vec<uint32_t> vk;
    if (!vertex_key(st, ps, vk)) return nullptr;
    auto key_eq = [](const gpu::Vec<uint32_t>& a, const gpu::Vec<uint32_t>& b) {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i)
            if (a[i] != b[i]) return false;
        return true;
    };
    for (auto& e : g_gs_cache.entries) {
        if (e.vs_ir == st.vs_ir && e.tcs_ir == st.tcs_ir && e.tes_ir == st.tes_ir && e.gs_ir == st.gs_ir &&
            e.patch_vertices == (has_tess ? st.patch_vertices : 0u) && key_eq(e.vs_key, vk) &&
            !e.esgs.code.empty() && !e.copy_vs.code.empty())
            return &e;
    }
    TessLayout tl{};
    TessShader lshs{};
    if (has_tess) {
        if (!plan_tess(*st.vs_ir, *st.tcs_ir, *st.tes_ir, st.patch_vertices, tl)) {
            why = "tessellation layout";
            return nullptr;
        }
        if (!compile_lshs(d.isa, st, *st.vs_ir, *st.tcs_ir, *st.tes_ir, tl, lshs)) {
            why = lshs.why ? lshs.why : "lshs compile";
            return nullptr;
        }
    }
    const S::Module& es_ir = has_tess ? *st.tes_ir : *st.vs_ir;
    GsLayout gl{};
    if (!plan_gs(st, es_ir, *st.gs_ir, ps.params.data(), static_cast<uint32_t>(ps.params.size()), gl)) {
        why = "gs layout";
        return nullptr;
    }
    GsShader esgs{};
    VertexShader copy_vs{};
    if (!compile_esgs(d.isa, st, es_ir, *st.gs_ir, gl, has_tess ? &tl : nullptr, esgs)) {
        why = esgs.why ? esgs.why : "esgs compile";
        return nullptr;
    }
    if (!compile_gs_copy(d.isa, gl, copy_vs)) {
        why = copy_vs.why ? copy_vs.why : "gs copy compile";
        return nullptr;
    }
    if (has_tess && !d.tess_off) {
        constexpr uint32_t kOcBytes = 512u << 10, kTfBytes = 128u << 10;
        const uint32_t off = d.alloc(kOcBytes + kTfBytes, 4096u);
        if (!off) {
            why = "tessellation ring memory";
            return nullptr;
        }
        d.tess_off = off, d.tess_bytes = kOcBytes, d.tf_bytes = kTfBytes, d.tess_rings_dirty = true;
    }
    if (!d.gsvs_off) {
        constexpr uint32_t kGsvsBytes = 4u << 20;
        const uint32_t off = d.alloc(kGsvsBytes, 256u);
        if (!off) {
            why = "gsvs ring memory";
            return nullptr;
        }
        d.gsvs_off = off, d.gsvs_bytes = kGsvsBytes, d.gs_rings_dirty = true;
    }
    auto& dst = g_gs_cache.entries[g_gs_cache.next++ & 7u];
    dst = {};
    dst.vs_ir = st.vs_ir, dst.tcs_ir = st.tcs_ir, dst.tes_ir = st.tes_ir, dst.gs_ir = st.gs_ir;
    dst.vs_key = static_cast<gpu::Vec<uint32_t>&&>(vk);
    dst.patch_vertices = has_tess ? st.patch_vertices : 0u;
    dst.has_tess = has_tess, dst.tl = tl, dst.lshs = static_cast<TessShader&&>(lshs);
    dst.gl = gl, dst.esgs = static_cast<GsShader&&>(esgs), dst.copy_vs = static_cast<VertexShader&&>(copy_vs);
    return &dst;
}


} // namespace pipe3d

namespace {

// The clear shader consumes window-space vertices. The scissor and the
// rectangle both use the clipped bounds so a partial depth clear touches
// only the selected pixels of the resident tiles.
bool clear_quad(Device& d, DrawState& s, uint32_t samples, uint32_t x0, uint32_t y0, uint32_t rw, uint32_t rh,
                float zv, const float rgba[4]) {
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
    s.msaa_en = samples > 1, s.sample_mask = ~0u;
    uint32_t cmd[kDrawMaxDw];
    const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
    // A depth-only draw uses only the private arena. Give it a batch
    // distinct from every colour draw so it stays ordered without making
    // subsequent uploads to unrelated BOs take the ring write path.
    const DrawBatch batch{0, s.depth, 0, s.width, s.height, 0};
    const bool private_z = d.isa == Isa::kGfx103 && samples == 1 && s.depth && !s.shader_mask;
    return n && gfx_ring_submit_async(d, d.gfx, cmd, n, true, private_z ? &batch : nullptr);
}

void clear_stencil_state(DrawState& s, uint8_t ref, uint8_t mask) {
    s.stencil_en = true;
    s.st_front = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep, abi::PipeStencilOp::kKeep,
                  abi::PipeStencilOp::kReplace, ref, 0xff, mask};
    s.st_back = s.st_front;
}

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
            DrawState s{.pc_lines = d.pc_lines};
            s.width = c.width, s.height = c.height, s.ntargets = 1, s.shader_mask = 15;
            s.targets[0] = {ml.align_mc(vram_mc(d, c.mem.vram)), 0, 0,
                            fi->cb, fi->number, fi->swap, P::fmt_info(c.fmt).bytes, mask, static_cast<uint8_t>(ml.sw_mode),
                            static_cast<uint16_t>(c.layer), static_cast<uint16_t>(c.layer)};
            float rgba[4];
            if (P::fmt_is_integer(c.fmt)) {
                for (uint32_t k = 0; k < 4; ++k) rgba[k] = __builtin_bit_cast(float, op.color_bits[k]);
            } else {
                for (uint32_t k = 0; k < 4; ++k) rgba[k] = op.color[k];
            }
            if (!clear_quad(d, s, samples, x0, y0, rw, rh, 0.0f, rgba)) return false;
        }
    }
    const auto& z = st.zs;
    const bool depth = (op.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write) && z.valid();
    const uint32_t stencil = op.mask & abi::kPipeClearStencil && z.valid() ? (all ? 255u : st.ds.front.writemask) : 0;
    if (depth || stencil) {
        uint32_t x0, y0, rw, rh;
        rect(z.width, z.height, x0, y0, rw, rh);
        if (rw && rh) {
            if (d.isa == Isa::kGfx103 && z.pitch && !z.tiling && !z.driver_zs && z.layers == 1 &&
                z.samples == samples && z.fmt == F::kZ24UnormS8Uint && !st.stencil.valid() &&
                z.sample_stride == uint64_t{z.pitch} * z.height && z.sample_stride <= z.mem.size / samples &&
                uint64_t{z.width} * 4 <= z.pitch && in_vram(d, z.mem)) {
                // Linear planes need no tile conversion. Preserve masked bits within the clipped rows.
                const uint32_t mask = (depth ? 0xffffffu : 0u) | (stencil << 24);
                const uint32_t bits = gpu::sw::unorm24(op.depth) | (uint32_t{op.stencil} << 24);
                const uint64_t start = uint64_t{y0} * z.pitch + uint64_t{x0} * 4;
                if (!depth_resolve(d)) return false;
                for (uint32_t i = 0; i < samples; ++i) {
                    auto plane = host_surface(d, P::sample_plane(z, i));
                    plane.mem.vram += start, plane.mem.size -= start;
                    plane.width = rw, plane.height = rh;
                    if (!depth_fill(d, plane, bits, mask)) return false;
                }
                d.invalidate();
                ++d.hw_clears;
                return true;
            }
            DrawState s{.pc_lines = d.pc_lines};
            s.width = z.width, s.height = z.height, s.ntargets = 1, s.shader_mask = 0;
            s.samples = static_cast<uint8_t>(samples);
            if (z.layers != 1 || !bind_ms_zs(d, st, s, 0, stencil != 0)) return false;
            s.depth_test = s.depth_write = depth && s.depth;
            s.depth_func = abi::PipeCompare::kAlways;
            if (stencil && s.stencil) clear_stencil_state(s, op.stencil, stencil);
            const float rgba[4]{};
            if (!clear_quad(d, s, samples, x0, y0, rw, rh, gpu::fmath::clamp(op.depth, 0.f, 1.f), rgba)) return false;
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
    const bool separate = stencil && st.stencil.valid();
    if (separate && (st.stencil.tiling || st.stencil.driver_zs || !st.stencil.pitch ||
                     st.stencil.layers != 1 || !in_vram(d, st.stencil.mem))) return false;
    const bool zscissored = st.scissor_en && (st.scissor.x || st.scissor.y || st.scissor.w < z.width || st.scissor.h < z.height);
    // Partial packed clears must preserve both aspects outside the rectangle.
    // Reuse the same tiled stencil import and writeback as stencil draws.
    const bool tiled_stencil = separate || (stencil && d.isa == Isa::kGfx103 &&
        ((zscissored && z.fmt == F::kZ24UnormS8Uint) || z.fmt == F::kZ32FloatS8X24Uint));
    const bool zok = z.fmt == F::kZ16Unorm || z.fmt == F::kZ24UnormS8Uint || z.fmt == F::kZ32Float ||
                     (z.fmt == F::kZ32FloatS8X24Uint && (!stencil || tiled_stencil));
    uint32_t zx, zy, zw, zh;
    rect(z.width, z.height, zx, zy, zw, zh);
    const bool partial_z = zscissored && depth && zw && zh;
    if ((depth || stencil) && zw && zh && ((zscissored && ((stencil && !tiled_stencil) || d.isa != Isa::kGfx103)) || !zok ||
                               z.tiling || z.driver_zs || !z.pitch || z.layers != 1 || !in_vram(d, z.mem) ||
                               (z.fmt == F::kZ16Unorm && (z.width & 1u)))) {
        self->pipe_reason = zscissored ? "scissored clear" : "depth clear";
        return false;
    }
    uint8_t pixel[16];
    bool quad_color[P::kMaxTargets]{};
    DepthLayout layout;
    if ((partial_z || tiled_stencil) &&
        (!d.gfx.ready || d.solid.vs.empty() || d.solid.ps.empty() ||
         !layout.init(d.isa, d.read(d.regs.gb_addr_config), z.width, z.height) ||
         layout.bytes + (tiled_stencil ? stencil_bytes_1x(z.width, z.height) : 0u) > d.render_bytes / 2)) {
        self->pipe_reason = partial_z ? "scissored depth layout" : "stencil depth layout";
        return false;
    }
    // A second frame can clear the same resident depth tiles behind the
    // first frame's draws. The compute fill would first drain the graphics
    // queue. Keep it for a new attachment, where it also reserves the tiles
    // before any new draw descriptors can be allocated over them.
    const bool resident_z = !zscissored && depth && !stencil && d.isa == Isa::kGfx103 && d.gfx.ready &&
                            !d.solid.vs.empty() && !d.solid.ps.empty() && depth_resident(d, host_surface(d, z)) &&
                            depth_reserve(d) <= d.render_bytes / 2;
    bool need_quad = partial_z || resident_z || tiled_stencil;
    if (op.mask & abi::kPipeClearColor) {
        for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
            const auto& c = st.color[i];
            if (!c.valid()) continue;
            uint32_t x0, y0, rw, rh;
            rect(c.width, c.height, x0, y0, rw, rh);
            if (!rw || !rh) continue;
            const uint32_t bytes = P::fmt_info(c.fmt).bytes;
            const uint8_t mask = all ? 15u : (st.blend[i].color_mask & 15u);
            if (!mask) continue;
            const bool fill_ok = (bytes == 1 || bytes == 2 || bytes == 4) && !((uint64_t{x0} * bytes) & 3u) &&
                                 !((uint64_t{rw} * bytes) & 3u) && mask == 15 &&
                                 !c.tiling && !c.driver_zs && c.layers == 1 && c.pitch && in_vram(d, c.mem) &&
                                 gpu::sw::sw_pack_clear(c.fmt, op, pixel);
            if (fill_ok) continue;
            const FormatInfo* fi = nullptr;
            if (d.gfx.ready && !d.solid.vs.empty() && !d.solid.ps.empty() && target_format(c.fmt, fi) &&
                !c.tiling && !c.driver_zs && c.layers == 1 && c.pitch && !(c.pitch & 255) &&
                in_vram(d, c.mem) && !(vram_mc(d, c.mem.vram) & 255) &&
                c.width <= 16384 && c.height <= 16384 &&
                uint64_t{c.pitch} * (c.height - 1) + uint64_t{c.width} * bytes <= c.mem.size) {
                quad_color[i] = need_quad = true;
                continue;
            }
            self->pipe_reason = "colour clear";
            return false;
        }
    }
    if (need_quad && (!upload(d, d.solid.vs, d.solid_vs_mc, d.solid_vs_gen) ||
                      !upload(d, d.solid.ps, d.solid_ps_mc, d.solid_ps_gen) || d.solid_vs_gen != d.code_gen)) {
        if (!upload(d, d.solid.vs, d.solid_vs_mc, d.solid_vs_gen) ||
            !upload(d, d.solid.ps, d.solid_ps_mc, d.solid_ps_gen)) return false;
    }
    if (op.mask & abi::kPipeClearColor) {
        for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
            const auto& c = st.color[i];
            if (!c.valid()) continue;
            uint32_t x0, y0, rw, rh;
            rect(c.width, c.height, x0, y0, rw, rh);
            if (!rw || !rh) continue;
            const uint8_t mask = all ? 15u : (st.blend[i].color_mask & 15u);
            if (!mask) continue;
            overlap_resolve(d, c.mem.vram, c.mem.size);
            if (quad_color[i]) {
                const FormatInfo* fi = nullptr;
                target_format(c.fmt, fi);
                DrawState s{.pc_lines = d.pc_lines};
                float rgba[4];
                if (P::fmt_is_integer(c.fmt)) {
                    for (uint32_t k = 0; k < 4; ++k) rgba[k] = __builtin_bit_cast(float, op.color_bits[k]);
                } else {
                    for (uint32_t k = 0; k < 4; ++k) rgba[k] = op.color[k];
                }
                s.width = c.width, s.height = c.height, s.ntargets = 1, s.shader_mask = 15;
                s.targets[0] = {vram_mc(d, c.mem.vram), c.pitch, 0, fi->cb, fi->number, fi->swap,
                                P::fmt_info(c.fmt).bytes, mask, 0};
                if (!clear_quad(d, s, 1, x0, y0, rw, rh, 0.0f, rgba)) return false;
                continue;
            }
            const uint32_t bytes = P::fmt_info(c.fmt).bytes;
            gpu::sw::sw_pack_clear(c.fmt, op, pixel);
            const uint32_t value = bytes == 1 ? pixel[0] : bytes == 2 ? abi::rd_le16(pixel) : abi::rd_le32(pixel);
            if (!self->hw_fill_area(self, Area{c.mem.vram, c.pitch, x0, y0}, rw, rh, bytes, value)) return false;
        }
    }
    if ((depth || stencil) && zw && zh) {
        const P::Surface zs = host_surface(d, z);
        const float v = gpu::fmath::clamp(op.depth, 0.f, 1.f);
        if (tiled_stencil || partial_z || (resident_z && depth_resident(d, zs))) {
            DrawState s{.pc_lines = d.pc_lines};
            if (tiled_stencil) {
                if (!acquire_linear_zs(d, st, 0, true, !zscissored && stencil == 0xff)) return false;
                s.stencil = d.mc + d.s_offset;
                clear_stencil_state(s, op.stencil, stencil);
            } else if (partial_z && !depth_acquire(d, zs, layout)) return false;
            s.depth = d.mc + d.render;
            float native = v;
            if (z.fmt == F::kZ16Unorm) native = float(static_cast<uint32_t>(v * 65535.0f + 0.5f)) / 65535.0f;
            if (z.fmt == F::kZ24UnormS8Uint) native = float(gpu::sw::unorm24(v)) / 16777215.f;
            s.width = z.width, s.height = z.height, s.ntargets = 1, s.shader_mask = 0;
            s.depth_test = s.depth_write = depth;
            s.depth_func = abi::PipeCompare::kAlways;
            const float rgba[4]{};
            if (!clear_quad(d, s, 1, zx, zy, zw, zh, native, rgba)) return false;
            if (resident_z) ++d.z_queued;
            if (depth) d.z_dirty = true;
            if (tiled_stencil) d.s_dirty = true;
        } else if (z.fmt == F::kZ16Unorm) {
            const uint32_t q16 = static_cast<uint32_t>(v * 65535.0f + 0.5f);
            const float native = float(q16) / 65535.0f;
            if (depth && !depth_clear_tiles(d, zs, gpu::fmath::bits(native))) {
                if (!depth_resolve(d) || !self->hw_fill_area(self, Area{z.mem.vram, z.pitch, 0, 0}, z.width, z.height, 2, q16))
                    return false;
            }
        } else {
            const bool packed = z.fmt == F::kZ24UnormS8Uint;
            const uint32_t mask = packed ? (depth ? 0xffffffu : 0) | (stencil << 24) : (depth ? ~0u : 0);
            const uint32_t bits = packed ? gpu::sw::unorm24(v) | (uint32_t{op.stencil} << 24) : gpu::fmath::bits(v);
            const float native = packed ? float(bits & 0xffffffu) / 16777215.f : v;
            if (mask && !(depth && !stencil && depth_clear_tiles(d, zs, gpu::fmath::bits(native)))) {
                if (!depth_resolve(d) || !depth_fill(d, zs, bits, mask)) return false;
            }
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
    // Fast path: unscaled, unmirrored, same-format 1/2/4/8/16-byte bitwise copy via MEC compute.
    if (dst.fmt == src.fmt && dr.w == sr.w && dr.h == sr.h && !mirror_x && !mirror_y && self->hw_copy_area &&
        (df.bytes == 1 || df.bytes == 2 || df.bytes == 4 || df.bytes == 8 || df.bytes == 16) &&
        !((uint64_t{dr.x} * df.bytes) & 3u) && !((uint64_t{sr.x} * df.bytes) & 3u) &&
        !((uint64_t{dr.w} * df.bytes) & 3u)) {
        const uint32_t mul = df.bytes > 4 ? df.bytes / 4u : 1u;
        const uint32_t bpp = df.bytes > 4 ? 4u : df.bytes;
        if (self->hw_copy_area(self, Area{dst.mem.vram, dst.pitch, dr.x * mul, dr.y},
                               Area{src.mem.vram, src.pitch, sr.x * mul, sr.y}, dr.w * mul, dr.h, bpp)) {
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
    DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0, .pc_lines = d.pc_lines};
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
// 0=resolve2, 1=resolve4, 2=resolve8, 3=fetch_color, 4=fetch_depth, 5=fetch_stencil
struct MsResolveCache {
    Isa isa = Isa::kGfx103;
    bool built[6]{};
    PixelShader ps[6]{};
    uint64_t mc[6]{};
    uint32_t gen[6]{};
};
MsResolveCache g_ms_cache{};

const PixelShader* ms_resolve_ps(Device& d, uint32_t kind, uint64_t& mc_out) {
    if (g_ms_cache.isa != d.isa) g_ms_cache = {.isa = d.isa};
    if (!g_ms_cache.built[kind]) {
        S::Module ir;
        ir.stage = S::Stage::kFragment;
        ir.cbuf(0, 1);
        ir.sampler(0, S::TexTarget::k2DMSArray);
        const auto in = ir.input(S::Sem::kGeneric, 0, S::Interp::kNoPerspective);
        const auto coord = ir.temp();
        ir.emit(S::Op::kFloor, S::rdst(coord, 3), S::isrc(in));
        ir.emit(S::Op::kF2I, S::rdst(coord, 3), S::rsrc(coord));
        ir.emit(S::Op::kMov, S::rdst(coord, 4), S::csrc(0, 0, S::swz_rep(1)));
        if (kind == 4) {
            const auto out = ir.output(S::Sem::kDepth, 0);
            const auto v = ir.temp();
            auto& tx = ir.emit(S::Op::kTxf, S::rdst(v, 1), S::rsrc(coord), S::csrc(0, 0));
            tx.unit = 0, tx.target = S::TexTarget::k2DMSArray;
            ir.emit(S::Op::kMov, S::odst(out, 1), S::rsrc(v));
        } else if (kind == 3 || kind == 5) {
            const auto out = ir.output(S::Sem::kColor, 0);
            const auto v = ir.temp();
            auto& tx = ir.emit(S::Op::kTxf, S::rdst(v, 15), S::rsrc(coord), S::csrc(0, 0));
            tx.unit = 0, tx.target = S::TexTarget::k2DMSArray;
            ir.emit(S::Op::kMov, S::odst(out, 15), S::rsrc(v));
        } else {
            const uint32_t ns = 2u << kind;
            const auto out = ir.output(S::Sem::kColor, 0);
            const auto acc = ir.temp(), tmp = ir.temp();
            for (uint32_t s = 0; s < ns; ++s) {
                auto& tx = ir.emit(S::Op::kTxf, S::rdst(s == 0 ? acc : tmp, 15), S::rsrc(coord),
                                   S::msrc(ir.imm_u(s, 0, 0, 0)));
                tx.unit = 0, tx.target = S::TexTarget::k2DMSArray;
                if (s > 0) ir.emit(S::Op::kAdd, S::rdst(acc, 15), S::rsrc(acc), S::rsrc(tmp));
            }
            const float inv = 1.0f / static_cast<float>(ns);
            ir.emit(S::Op::kMul, S::odst(out, 15), S::rsrc(acc), S::msrc(ir.imm_f(inv, inv, inv, inv)));
        }
        if (ir.failed() || !compile_pixel(d.isa, ir, PixelKey{.stencil_copy = kind == 5}, g_ms_cache.ps[kind])) return nullptr;
        g_ms_cache.built[kind] = true;
    }
    if (!upload(d, g_ms_cache.ps[kind].fs.code, g_ms_cache.mc[kind], g_ms_cache.gen[kind])) return nullptr;
    mc_out = g_ms_cache.mc[kind];
    return &g_ms_cache.ps[kind];
}

bool pipe_blit_region(FbDev* self, const P::Surface& ds, const P::Surface& ss, const P::Blit& b) {
    auto& d = *reinterpret_cast<Device*>(self);
    if (!d.gfx.ready || d.solid.vs.empty() || d.texture.vs.empty() || d.texture.ps.empty()) return false;
    const P::BlitSpan xs = P::blit_span(b, 0, ds.width, ss.width);
    const P::BlitSpan ys = P::blit_span(b, 1, ds.height, ss.height);
    if (xs.empty() || ys.empty()) return true;
    const bool is_depth = (b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil)) != 0;
    const auto packed = [](F f) { return f == F::kZ24UnormS8Uint || f == F::kZ32FloatS8X24Uint; };
    const bool expand = !is_depth && ds.samples == 1 && ss.samples == 1 && P::fmt_is_integer(ds.fmt) && ds.fmt != ss.fmt;
    if (ds.pitch && ss.pitch && (expand || (is_depth && packed(ds.fmt) && packed(ss.fmt)))) {
        auto planes = [&](const P::Surface& s) {
            return s.layers == 1 && !s.driver_zs && !s.tiling && s.samples && s.samples <= 8 &&
                   d.resident(host_address(d, s.mem.vram), s.mem.size) &&
                   (s.samples == 1 || (s.sample_stride == uint64_t{s.pitch} * s.height &&
                                      s.sample_stride <= s.mem.size / s.samples));
        };
        if (!planes(ds) || !planes(ss) || (ds.samples > 1 && ss.samples > 1 && ds.samples != ss.samples) ||
            (ds.mem.vram < ss.mem.vram + ss.mem.size && ss.mem.vram < ds.mem.vram + ds.mem.size)) return false;
        // Resolve depth/stencil from sample zero, or copy one plane per destination sample.
        for (uint32_t i = 0; i < ds.samples; ++i)
            if (!packed_blit(d, host_surface(d, P::sample_plane(ds, i)),
                             host_surface(d, P::sample_plane(ss, i)), b, xs, ys)) return false;
        ++d.hw_blits;
        return true;
    }
    if (ds.samples == 1 && ss.samples == 1) {
        if (is_depth) return false;
        // Let unscaled, unmirrored, same-format copies go through pipe_blit's bitwise-exact MEC path.
        const bool same_unscaled = ds.fmt == ss.fmt &&
            (b.dst[2] - b.dst[0]) == (b.src[2] - b.src[0]) && (b.dst[3] - b.dst[1]) == (b.src[3] - b.src[1]) &&
            b.dst[2] > b.dst[0] && b.dst[3] > b.dst[1];
        if (same_unscaled) return false;
        const P::FmtInfo& df = P::fmt_info(ds.fmt);
        const FormatInfo* dfi = nullptr;
        if (ds.tiling || ss.tiling || ds.driver_zs || ss.driver_zs || !ds.pitch || !ss.pitch ||
            ds.layers != 1 || ss.layers != 1 || !in_vram(d, ds.mem) || !in_vram(d, ss.mem) ||
            !target_format(ds.fmt, dfi) || P::fmt_is_integer(ds.fmt) || P::fmt_is_integer(ss.fmt) ||
            df.kind == P::kDepth || P::fmt_info(ss.fmt).kind == P::kDepth ||
            (ds.pitch & 255) || (vram_mc(d, ds.mem.vram) & 255) || ds.width > 16384 || ds.height > 16384 ||
            uint64_t{ds.pitch} * (ds.height - 1) + uint64_t{ds.width} * df.bytes > ds.mem.size)
            return false;
        const uint64_t s0 = ss.mem.vram, s1 = s0 + ss.mem.size, d0 = ds.mem.vram, d1 = d0 + ds.mem.size;
        if (s0 < d1 && d0 < s1) return false;
        // Keep unclipped destination quad coordinates so scissored/off-window blits match whole blits bit-for-bit.
        int32_t dx0 = b.dst[0], dx1 = b.dst[2], sx0 = b.src[0], sx1 = b.src[2];
        int32_t dy0 = b.dst[1], dy1 = b.dst[3], sy0 = b.src[1], sy1 = b.src[3];
        if (dx0 > dx1) { int32_t t = dx0; dx0 = dx1; dx1 = t; t = sx0; sx0 = sx1; sx1 = t; }
        if (dy0 > dy1) { int32_t t = dy0; dy0 = dy1; dy1 = t; t = sy0; sy0 = sy1; sy1 = t; }
        if (dx0 < -16384 || dx1 > 16384 || dy0 < -16384 || dy1 > 16384) return false;
        overlap_resolve(d, ss.mem.vram, ss.mem.size);
        overlap_resolve(d, ds.mem.vram, ds.mem.size);
        P::TexBinding tb{};
        tb.tex.mem = ss.mem, tb.tex.fmt = ss.fmt, tb.tex.target = abi::PipeTexTarget::k2D;
        tb.tex.width = ss.width, tb.tex.height = ss.height, tb.tex.depth = 1, tb.tex.levels = 1, tb.tex.samples = 1;
        tb.tex.pitch = ss.pitch;
        for (uint8_t c = 0; c < 4; ++c) tb.tex.swizzle[c] = c;
        tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
        tb.samp.min = tb.samp.mag = b.filter, tb.samp.mip = abi::PipeMipFilter::kNone;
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
        const float x0 = static_cast<float>(dx0), y0 = static_cast<float>(dy0);
        const float x1 = static_cast<float>(dx1), y1 = static_cast<float>(dy1);
        const float iw = 1.0f / static_cast<float>(ss.width), ih = 1.0f / static_cast<float>(ss.height);
        const float u0 = static_cast<float>(sx0) * iw, u1 = static_cast<float>(sx1) * iw;
        const float v0 = static_cast<float>(sy0) * ih, v1 = static_cast<float>(sy1) * ih;
        const float verts[6][8] = {
            {x0, y0, 0, 1, u0, v0, 0, 0}, {x1, y0, 0, 1, u1, v0, 0, 0}, {x1, y1, 0, 1, u1, v1, 0, 0},
            {x0, y0, 0, 1, u0, v0, 0, 0}, {x1, y1, 0, 1, u1, v1, 0, 0}, {x0, y1, 0, 1, u0, v1, 0, 0},
        };
        __builtin_memcpy(vp, verts, sizeof verts);
        DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0, .pc_lines = d.pc_lines};
        s.width = ds.width, s.height = ds.height;
        s.x0 = xs.p0, s.y0 = ys.p0, s.x1 = xs.p1, s.y1 = ys.p1;
        s.vs = d.blit_vs_mc, s.ps = d.blit_ps_mc, s.prim = abi::PipePrim::kTriangles, s.vertices = 6;
        if (!vertex_descriptor(d.isa, v_mc, 6, s.vs_user)) return false;
        s.vs_user_count = 4, s.vs_vgprs = 16;
        for (uint32_t i = 0; i < 8; ++i) s.ps_user[i] = iv.words[i];
        for (uint32_t i = 0; i < 4; ++i) s.ps_user[8 + i] = samp[i];
        s.ps_user_count = 12;
        s.ntargets = 1, s.shader_mask = 15;
        s.targets[0] = {vram_mc(d, ds.mem.vram), ds.pitch, 0, dfi->cb, dfi->number, dfi->swap, df.bytes, 15};
        uint32_t cmd[kDrawMaxDw];
        const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
        if (!n || !gfx_ring_submit_async(d, d.gfx, cmd, n)) return false;
        ++d.hw_blits;
        return true;
    }
    const bool stencil = is_depth && (b.mask & abi::kPipeBlitStencil);
    if (stencil && (d.isa != Isa::kGfx103 || ss.samples == 1 || ss.fmt != F::kZ24UnormS8Uint ||
                    ds.fmt != ss.fmt || (b.mask & abi::kPipeBlitDepth))) {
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
        DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0, .pc_lines = d.pc_lines};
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
        s.targets[0] = {dml.align_mc(vram_mc(d, ds.mem.vram)), 0, 0,
                        dfi->cb, dfi->number, dfi->swap, P::fmt_info(ds.fmt).bytes, 15, static_cast<uint8_t>(dml.sw_mode),
                        static_cast<uint16_t>(ds.layer), static_cast<uint16_t>(ds.layer)};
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
    const uint32_t kind = stencil ? 5u : is_depth ? 4u : (to_ms || integer) ? 3u : (ss.samples == 2 ? 0u : ss.samples == 4 ? 1u : 2u);
    uint64_t ps_mc = 0;
    const PixelShader* pso = ms_resolve_ps(d, kind, ps_mc);
    if (!pso) return false;
    if (!upload(d, d.solid.vs, d.solid_vs_mc, d.solid_vs_gen) || d.solid_vs_gen != d.code_gen) {
        if (!upload(d, d.solid.vs, d.solid_vs_mc, d.solid_vs_gen)) return false;
        pso = ms_resolve_ps(d, kind, ps_mc);
        if (!pso) return false;
    }
    // Source T# as k2DMSArray (raw for identical sRGB N->N copy)
    const bool raw_srgb = !is_depth && to_ms && ds.fmt == ss.fmt && P::fmt_info(ss.fmt).srgb;
    const F sfmt = !raw_srgb ? ss.fmt : ss.fmt == F::kB8G8R8A8Srgb ? F::kB8G8R8A8Unorm : F::kR8G8B8A8Unorm;
    P::Texture stex{};
    stex.mem = ss.mem, stex.fmt = sfmt, stex.target = abi::PipeTexTarget::k2DMSArray;
    stex.width = ss.tex_width, stex.height = ss.tex_height, stex.depth = ss.depth, stex.levels = 1;
    stex.stencil = stencil;
    stex.samples = ss.samples, stex.driver_layout = true, stex.layers = ss.depth;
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
        DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0, .pc_lines = d.pc_lines};
        s.width = ds.width, s.height = ds.height;
        s.x0 = drx, s.y0 = dry, s.x1 = drx + drw, s.y1 = dry + drh;
        if (is_depth) {
            s.ntargets = 1, s.shader_mask = 0;
            if (to_ms) {
                s.depth = dml.align_mc(vram_mc(d, ds.mem.vram));
                s.z_slice_start = s.z_slice_max = static_cast<uint16_t>(ds.layer);
                s.z_format_db = dml.db_fmt;
                if (stencil) s.stencil = s.depth + dml.s_off;
            } else if (stencil) {
                if (!acquire_planes(d, ds, ds, 0, true, !drx && !dry && drw == ds.width && drh == ds.height)) return false;
                s.depth = d.mc + d.render;
                s.stencil = d.mc + d.s_offset;
            } else {
                DepthLayout dl;
                const P::Surface zs = host_surface(d, ds);
                if (!dl.init(d.isa, d.read(d.regs.gb_addr_config), zs.width, zs.height) ||
                    dl.bytes > d.render_bytes / 2 || !depth_acquire(d, zs, dl)) return false;
                s.depth = d.mc + d.render;
            }
            if (stencil) {
                s.depth_test = s.depth_write = false;
                clear_stencil_state(s, 0, 255);
            } else s.depth_test = true, s.depth_write = true, s.depth_func = abi::PipeCompare::kAlways;
        } else {
            s.ntargets = 1, s.shader_mask = 15;
            if (to_ms) {
                s.targets[0] = {dml.align_mc(vram_mc(d, ds.mem.vram)), 0, 0,
                                dfi->cb, dfi->number, dfi->swap, P::fmt_info(ds.fmt).bytes, 15, static_cast<uint8_t>(dml.sw_mode),
                                static_cast<uint16_t>(ds.layer), static_cast<uint16_t>(ds.layer)};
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
        abi::wr_le32(cp + 4, ss.layer), abi::wr_le32(cp + 8, 0), abi::wr_le32(cp + 12, 0);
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
        if (is_depth && !to_ms) (stencil ? d.s_dirty : d.z_dirty) = true;
    }
    ++d.hw_blits;
    return true;
}

uint64_t pipe_tex_size(FbDev* self, const P::Texture& t) {
    if (t.samples <= 1) return 0;
    // Storage access requires linear samples from the outset.
    const auto& d = *reinterpret_cast<Device*>(self);
    if (d.isa == Isa::kGfx103 && (!d.native_msaa || (t.use & abi::kTexUseStorage))) return 0;
    // Large packed formats without native stencil copies can exceed the
    // IPC deadline if both images must be linearized in one submission.
    constexpr uint64_t maxPackedBytes = 4ull << 20;
    if (d.isa == Isa::kGfx103 && (t.use & abi::kTexUseSampled) &&
        t.fmt == F::kZ32FloatS8X24Uint &&
        uint64_t{t.width} * t.height * t.depth * t.samples * P::fmt_info(t.fmt).bytes > maxPackedBytes) return 0;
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
    bool fence = false, active = false;
    int8_t stat = -1;
    uint64_t* sw_counter = nullptr;
    int64_t* adj_counter = nullptr;
    QuerySlot open{};
    gpu::Vec<QuerySlot> pend;
    uint64_t total = 0, sw_begin = 0;
    int64_t adj_begin = 0;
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
    if (is_gfx11_plus(d.isa)) {
        const uint32_t pm4[8] = {
            pm4_type3(0x46, 3), 56u | (1u << 8), (2u << 9) | (0xffffu << 11), 0xffffu,
            pm4_type3(0x46, 3), 57u | (1u << 8), static_cast<uint32_t>(mc), static_cast<uint32_t>(mc >> 32),
        };
        return gfx_ring_submit_async(d, d.gfx, pm4, 8, false);
    }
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
    auto& d = *reinterpret_cast<Device*>(self);
    using T = abi::PipeQueryType;
    static constexpr int8_t kStatDw[abi::kPipeQueryStats] = {14, 12, 6, 8, 10, 4, 2, 0, 16, 18, 20};
    const uint32_t si = static_cast<uint32_t>(type) - abi::kPipeQueryStatFirst;
    const bool stat = si < abi::kPipeQueryStats;
    if ((type != T::kSamplesPassed && type != T::kFence && type != T::kPrimsGenerated && type != T::kPrimsWritten && !stat) ||
        stream >= S::kMaxVertexStreams || (stream && type != T::kPrimsGenerated && type != T::kPrimsWritten)) {
        self->pipe_reason = "query type";
        return nullptr;
    }
    auto* q = gpu::make<RdnaQuery>();
    if (!q) return nullptr;
    q->fence = type == T::kFence;
    if (type == T::kPrimsGenerated) q->sw_counter = &d.prims_generated[stream];
    else if (type == T::kPrimsWritten) q->sw_counter = &d.prims_written[stream];
    else if (stat) {
        if (si == 3u) q->sw_counter = &d.gs_invocations;
        else if (si == 4u) q->sw_counter = &d.gs_prims;
        else if (si == 8u) q->sw_counter = &d.tcs_patches;
        else if (si == 9u) q->sw_counter = &d.tes_invocations;
        else if (si == 10u) q->sw_counter = &d.cs_invocations;
        else {
            q->stat = kStatDw[si];
            if (si == 0u) q->adj_counter = &d.ia_verts_adj;
            else if (si == 1u) q->adj_counter = &d.ia_prims_adj;
            else if (si == 2u) q->adj_counter = &d.vs_inv_adj;
        }
    }
    return reinterpret_cast<P::Query*>(q);
}

void query_destroy(FbDev* self, P::Query* hq) {
    auto& d = *reinterpret_cast<Device*>(self);
    auto* q = reinterpret_cast<RdnaQuery*>(hq);
    if (!q) return;
    if ((q->active || !q->pend.empty()) && d.gfx.ready) (void)gfx_ring_wait_idle(d, d.gfx);
    if (q->active && !q->fence && !q->sw_counter) (void)d.qfree.push(q->open.off);
    for (const auto& s : q->pend)
        if (!q->fence && !q->sw_counter) (void)d.qfree.push(s.off);
    gpu::destroy(q);
}

bool query_begin(FbDev* self, P::Query* hq) {
    auto& d = *reinterpret_cast<Device*>(self);
    auto* q = reinterpret_cast<RdnaQuery*>(hq);
    if (!d.gfx.ready || !q || q->active || !q->pend.reserve(q->pend.size() + 1u)) return false;
    if (q->fence) return q->active = true;
    if (q->sw_counter) return q->sw_begin = *q->sw_counter, q->active = true;
    if (!qslot_alloc(d, q->open)) return false;
    if (q->adj_counter) q->adj_begin = *q->adj_counter;
    const bool ok = q->stat >= 0 ? emit_pipestat(d, q->open.off) : emit_zpass(d, q->open.off);
    if (!ok) return (void)d.qfree.push(q->open.off), false;
    return q->active = true;
}

bool query_end(FbDev* self, P::Query* hq) {
    auto& d = *reinterpret_cast<Device*>(self);
    auto* q = reinterpret_cast<RdnaQuery*>(hq);
    if (!d.gfx.ready || !q || !q->active) return false;
    if (q->sw_counter) {
        q->total += *q->sw_counter - q->sw_begin;
        q->active = false;
        return true;
    }
    if (q->fence) {
        if (q->adj_counter) q->total = static_cast<uint64_t>(static_cast<int64_t>(q->total) + (*q->adj_counter - q->adj_begin));
        gfx_ring_flush(d, d.gfx);
        q->open.seq = d.gfx.fence_seq;
        q->active = false;
        (void)q->pend.push(q->open);
        return true;
    }
    const bool ok = q->stat >= 0 ? emit_pipestat(d, q->open.off + kQStatEnd) : emit_zpass(d, q->open.off + 8u);
    if (!ok) return false;
    if (q->adj_counter) q->total = static_cast<uint64_t>(static_cast<int64_t>(q->total) + (*q->adj_counter - q->adj_begin));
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
                d.invalidate();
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

// Keep staging in the same fenced arena as draw descriptors. On wrap
// Frame waits for all prior readers before reusing the low BAR pages.
bool high_write(FbDev* self, uint64_t off, const void* src, uint32_t bytes) {
    auto& d = *reinterpret_cast<Device*>(self);
    if (!d.gfx.ready || !d.high_range(off, bytes)) return false;
    // Pack narrow mip rows into the same submission as subsequent writes
    // or a draw. Large uploads use the staging arena to limit ring pressure.
    if (src && bytes && bytes <= 4096 && !((off | bytes) & 3u))
        return gfx_ring_write(d, d.gfx, off, src, bytes);
    Frame frame{d, (depth_reserve(d) + 65535u) & ~65535u};
    auto* in = static_cast<const uint8_t*>(src);
    const uint32_t limit = src ? kGfxStageBytes : kGfxClearBytes;
    while (bytes) {
        const uint32_t n = bytes < limit ? bytes : limit;
        uint64_t mc = 0;
        if (in) {
            auto* stage = frame.alloc(n, mc, 16);
            if (!stage) return false;
            __builtin_memcpy(stage, in, n);
            in += n;
        }
        if (!gfx_ring_upload(d, d.gfx, off, mc, n, !src)) return false;
        off += n;
        bytes -= n;
    }
    return true;
}

bool high_read(FbDev* self, uint64_t off, void* dst, uint32_t bytes) {
    auto& d = *reinterpret_cast<Device*>(self);
    if (!dst || !d.gfx.ready || !d.high_range(off, bytes)) return false;
    if (!bytes) return true;
    Frame frame{d, (depth_reserve(d) + 65535u) & ~65535u};
    uint64_t mc;
    auto* stage = frame.alloc(bytes < kGfxStageBytes ? bytes : kGfxStageBytes, mc, 16);
    if (!stage) return false;
    auto* out = static_cast<uint8_t*>(dst);
    while (bytes) {
        const uint32_t n = bytes < kGfxStageBytes ? bytes : kGfxStageBytes;
        if (!gfx_ring_download(d, d.gfx, off, mc, n)) return false;
        d.invalidate();
        readback(d, out, stage, n);
        out += n;
        off += n;
        bytes -= n;
    }
    return true;
}

uint64_t rdna_fence(FbDev* self) {
    auto& d = *reinterpret_cast<Device*>(self);
    gfx_ring_flush(d, d.gfx);
    return d.gfx.ready ? d.gfx.wptr : 0;
}

bool rdna_fence_passed(FbDev* self, uint64_t token) {
    auto& d = *reinterpret_cast<Device*>(self);
    return token <= d.gfx.done_wptr || !d.gfx.ready || gfx_ring_fence_passed(d, d.gfx, static_cast<uint32_t>(token));
}

} // namespace

P::Shader* graphics_create(Device& d, const S::Module& ir) {
    const bool ok_stage = ir.stage == S::Stage::kVertex || ir.stage == S::Stage::kFragment ||
                          ir.stage == S::Stage::kGeometry || ir.stage == S::Stage::kTessCtrl ||
                          ir.stage == S::Stage::kTessEval;
    if (!d.base.pipe_draw || !ok_stage) {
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

void graphics_destroy(P::Shader* sh) {
    // Merged variants borrow the stage IR pointers as keys. Evict them
    // before any of those addresses can be reused for a different shader.
    const auto* ir = prog(sh)->ir;
    for (auto& e : g_tess_cache.entries)
        if (e.vs_ir == ir || e.tcs_ir == ir || e.tes_ir == ir) e = {};
    for (auto& e : g_gs_cache.entries)
        if (e.vs_ir == ir || e.tcs_ir == ir || e.tes_ir == ir || e.gs_ir == ir) e = {};
    gpu::destroy(prog(sh));
}

void attach_pipe3d(Device& d) {
    d.cache_addr_config();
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
    b.pipe_caps = [](FbDev* self, abi::PipeCaps& c) {
        // Software runs what the driver declines when surfaces are linear.
        gpu::sw::sw_pipe_caps(c);
        if (reinterpret_cast<Device*>(self)->isa == Isa::kGfx103) {
            c.features2 |= abi::kPipeFeat2StencilTarget;
            c.max_aniso = 16;
        }
        c.sample_counts &= 1u | 2u | 4u | 8u;
        c.samples_bits = 64;
        if (c.max_cs_threads > 1024) c.max_cs_threads = 1024;
        if (c.max_cs_size_x > 1024) c.max_cs_size_x = 1024;
        if (c.max_cs_size_y > 1024) c.max_cs_size_y = 1024;
        if (c.max_cs_size_z > 1024) c.max_cs_size_z = 1024;
        if (c.max_cs_shared > 65536) c.max_cs_shared = 65536;
    };
    b.pipe_fmt_caps = [](FbDev* self, abi::PipeFmt f) {
        uint32_t caps = gpu::sw::sw_pipe_fmt_caps(f);
        // Screen formats: no 3-byte or 3-3-2 IMG_FORMAT (ISA format tables); X8B8G8R8 samples as 8_8_8_8 with DST_SEL
        constexpr uint32_t kSampled = abi::kFmtCapVertex | abi::kFmtCapTexture | abi::kFmtCapFilter;
        if (f != abi::PipeFmt::kS8Uint && gpu::pipe::fmt_texture_by_caps(f)) caps &= format_info(f) ? kSampled : abi::kFmtCapVertex;
        if (!is_gfx11_plus(reinterpret_cast<Device*>(self)->isa)) return caps;
        MsLayout ml;
        if (ms_layout(f, 4, 64, 64, 1, ml)) caps |= abi::kFmtCapMultisample;
        else caps &= ~abi::kFmtCapMultisample;
        return caps;
    };
    b.pipe_draw_supported = supported;
    b.pipe_draw = draw;
    if (d.high_end > d.high_start) {
        b.high_start = d.high_start;
        b.high_end = d.high_end;
        b.high_write = high_write;
        b.high_read = high_read;
    }
    b.pipe_clear = clear;
    b.pipe_blit = pipe_blit;
    b.pipe_blit_region = pipe_blit_region;
    b.pipe_tex_size = pipe_tex_size;
    b.pipe_tex_views = true;
    b.pipe_2d_pitch = 256;
    b.pipe_tex_linear = true;
    b.pipe_ms_linear = d.isa == Isa::kGfx103;
    if (b.pipe_ms_linear) b.pipe_ms_linearize = linearize_ms;
    b.pipe_cpu_upload = true;
    b.tex_pitch_align = 256;
    b.pipe_tex_row_align = 256; // the CB and texture unit take linear rows at 256 bytes
    // A vertex or uniform upload needs ordered access to its own range.
    // Preserve resident depth tiles across unrelated writes.
    if (d.isa == Isa::kGfx103) {
        b.pipe_write = [](FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
            auto& dev = *reinterpret_cast<Device*>(self);
            if (dev.high_range(dst, bytes)) return high_write(self, dst, data, bytes);
            if (!dev.gpu_range(dst, bytes)) return false;
            if (!bytes) return true;
            if (!dev.gfx.ready) return false;
            ++dev.gfx.uploads;
            const uintptr_t addr = host_address(dev, dst);
            if (depth_overlaps(dev, addr, bytes) && !depth_resolve(dev)) return false;
            if (dev.gfx.overlaps(dst, bytes)) {
                if (bytes && !((dst | bytes) & 3))
                    return gfx_ring_write(dev, dev.gfx, dst, data, bytes);
                // DMA_DATA accepts byte lengths, including odd index tails.
                // Keep its source in the same fenced arena as draw descriptors.
                Frame frame{dev, (depth_reserve(dev) + 65535u) & ~65535u};
                uint64_t src;
                if (bytes && bytes <= kGfxStageBytes) {
                    if (auto* stage = frame.alloc(bytes, src, 16)) {
                        __builtin_memcpy(stage, data, bytes);
                        return gfx_ring_upload(dev, dev.gfx, dst, src, bytes);
                    }
                }
                ++dev.gfx.upload_waits;
                if (!gfx_ring_wait_idle(dev, dev.gfx)) return false;
            }
            __builtin_memcpy(reinterpret_cast<void*>(addr), data, bytes);
            return true;
        };
    }
    b.hw_flush = [](FbDev* self) {
        auto& dev = *reinterpret_cast<Device*>(self);
        gfx_ring_flush(dev, dev.gfx);
    };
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
        if (dev.gfx.ready && !gfx_ring_wait_idle(dev, dev.gfx)) return;
        if (dev.z_dirty) ++dev.z_idle;
        (void)depth_resolve(dev);
    };
    b.pipe_resolve_host = [](FbDev* self, uintptr_t ptr, uint64_t size) {
        auto& dev = *reinterpret_cast<Device*>(self);
        const uintptr_t addr = ptr < self->vram_bytes ? static_cast<uintptr_t>(host_address(dev, ptr)) : ptr;
        if (dev.z_dirty && depth_overlaps(dev, addr, size)) ++dev.z_host;
        return depth_resolve_host(dev, addr, size);
    };
    b.pipe_cpu_wrote = [](FbDev* self, uint64_t off, uint64_t size) {
        auto& dev = *reinterpret_cast<Device*>(self);
        depth_invalidate(dev, static_cast<uintptr_t>(host_address(dev, off)), size);
    };
    b.hw_vram_free = [](FbDev* self, uint64_t off, uint64_t size) {
        auto& dev = *reinterpret_cast<Device*>(self);
        depth_invalidate(dev, reinterpret_cast<uintptr_t>(self->pixels) + off, size);
    };
    b.hw_3d_accel = true;
    b.hw_depth24 = true;
    d.graphics_info = "pipe_draw";
}

} // namespace fb::rdna
