// NVIDIA Tesla programmable pipeline: gpu::pipe draws and clears on the 3D class with G80 programs from cg/
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Methods follow Mesa src/gallium/drivers/nouveau/nv50 (nv50_state.c, nv50_state_validate.c, nv50_shader_state.c,
// nv50_vbo.c, nv50_tex.c, nv50_transfer.c) as summarized in docs/nv-tesla-3d.md. Surfaces and textures keep the
// gpu-srv linear layouts: depth draws render into the block-linear colour and zeta copies of accel3d.cc and
// textures are single-level pitch TICs. Other state runs in software per draw (pipe_draw_supported).


#include "pipe_int.h"

namespace fb::nvt {
namespace pipe_int {

// ---- buffer ranges the GPU may still access ----

void texel_write(Device& d, uint64_t vram, uint64_t bytes) {
    PipeCtx& c = ctx(d);
    if (c.texel_any || !bytes) return;
    for (PipeCtx::Range& r : c.texel_writes)
        if (vram <= r.vram + r.bytes && r.vram <= vram + bytes) {
            const uint64_t end = vram + bytes > r.vram + r.bytes ? vram + bytes : r.vram + r.bytes;
            r.vram = vram < r.vram ? vram : r.vram, r.bytes = end - r.vram;
            return;
        }
    if (!c.texel_writes.push({vram, bytes})) c.texel_any = true;
}

// Ranges a draw samples: the texture cache is invalidated when one may hold texels written since the last time
bool texels_stale(Device& d, uint64_t vram, uint64_t bytes) {
    const PipeCtx& c = ctx(d);
    if (c.texel_any || c.texel_eng != d.trace.count) return true;
    for (const PipeCtx::Range& r : c.texel_writes)
        if (overlaps(r.vram, r.bytes, vram, bytes)) return true;
    return false;
}
void texels_fresh(Device& d) {
    PipeCtx& c = ctx(d);
    c.texel_writes.clear(), c.texel_eng = d.trace.count, c.texel_any = false;
}

// Entries done by the cached fence go; the counter is read once per fence written, or now when `fresh`
void busy_prune(Device& d, bool fresh) {
    PipeCtx& c = ctx(d);
    gpu::Vec<PipeCtx::Access>& b = c.busy;
    if (b.size() && (fresh || c.busy_read != d.chan.seq) && static_cast<int32_t>(d.chan.seq_done - d.chan.seq) < 0)
        (void)fence_done(d, d.chan.seq), c.busy_read = d.chan.seq;
    if (c.busy_pruned && c.busy_done == d.chan.seq_done) return;
    c.busy_pruned = true, c.busy_done = d.chan.seq_done;
    for (size_t i = 0; i < b.size();) {
        if (static_cast<int32_t>(d.chan.seq_done - b[i].seq) >= 0) {
            b[i] = b[b.size() - 1];
            b.pop();
        } else {
            ++i;
        }
    }
}

// Ranges that overlap or touch one of the same kind join it, so repeated and streaming draws keep the list short.
// A full list waits for the GPU instead of tracking more ranges.
void busy_add(Device& d, uint64_t vram, uint64_t bytes, bool write) {
    const uint32_t seq = next_seq(d);
    for (PipeCtx::Access& a : ctx(d).busy)
        if (a.write == write && vram <= a.vram + a.bytes && a.vram <= vram + bytes) {
            const uint64_t end = vram + bytes > a.vram + a.bytes ? vram + bytes : a.vram + a.bytes;
            a.vram = vram < a.vram ? vram : a.vram, a.bytes = end - a.vram, a.seq = seq;
            if (write) texel_write(d, vram, bytes);
            return;
        }
    if (write) texel_write(d, vram, bytes);
    if (!ctx(d).busy.push({vram, bytes, seq, write})) wait_seq(d, seq);
}

void texel_targets(Device& d, const P::State& st) {
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid()) texel_write(d, d.scanout_vram + st.color[i].mem.vram, st.color[i].mem.size);
    if (st.zs.valid()) texel_write(d, d.scanout_vram + st.zs.mem.vram, st.zs.mem.size);
}

bool busy_hit(Device& d, uint64_t vram, uint64_t bytes, bool writes_only) {
    for (const PipeCtx::Access& a : ctx(d).busy)
        if ((a.write || !writes_only) && overlaps(a.vram, a.bytes, vram, bytes)) return true;
    return false;
}

// Bytes of vertex buffer slot the draw fetches: the vertex range (instance range for per-instance data)
// times the stride plus the attribute extent; an indexed draw without an index range covers the binding.
void vb_fetch_range(const P::State& st, const Prog& vp, const P::Draw& dr, uint32_t slot, uint64_t& off, uint64_t& bytes) {
    const P::VertexBuffer& vb = st.vb[slot];
    uint32_t extent = 0;
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const P::Attrib& at = st.attrib[i];
        if (at.slot != slot || !attr_used(vp, at.location)) continue;
        const uint32_t end = at.offset + P::fmt_info(at.fmt).bytes;
        extent = end > extent ? end : extent;
    }
    off = 0, bytes = vb.mem.size;
    if (!extent) return;
    int64_t lo, hi;
    if (vb.divisor) {
        lo = dr.base_instance, hi = int64_t{dr.base_instance} + (dr.instances ? dr.instances - 1 : 0) / vb.divisor;
    } else if (!dr.indexed) {
        lo = dr.first, hi = int64_t{dr.first} + (dr.count ? dr.count - 1 : 0);
    } else if (dr.max_index != 0xffffffffu) {
        lo = int64_t{dr.min_index} + dr.base_vertex, hi = int64_t{dr.max_index} + dr.base_vertex;
    } else {
        return;
    }
    lo = lo < 0 ? 0 : lo;
    const uint64_t start = vb.stride ? uint64_t(lo) * vb.stride : 0;
    const uint64_t end = (vb.stride ? uint64_t(hi < lo ? lo : hi) * vb.stride : 0) + extent;
    off = start < vb.mem.size ? start : vb.mem.size;
    bytes = (end < vb.mem.size ? end : vb.mem.size) - off;
}

// PFIFO fetches buffer-resident index data on its own: SIFC writes into it must be complete (nv50_draw_elements).
void writes_wait(Device& d, uint64_t vram, uint64_t bytes) {
    busy_prune(d);
    for (const PipeCtx::Access& a : ctx(d).busy)
        if (a.write && overlaps(a.vram, a.bytes, vram, bytes)) wait_seq(d, a.seq);
}

// Index data straight from the buffer (nouveau_pushbuf_data): a long non-incrementing header, then IB entries.
bool draw_indexed(Device& d, const P::State& st, uint32_t prim, uint32_t first, uint32_t count) {
    const uint32_t ib = st.ib.index_bytes;
    const uint64_t at = d.scanout_vram + st.ib.mem.vram;
    const uint64_t base = at & ~uint64_t{3};
    const uint32_t start = first + static_cast<uint32_t>((at & 3) / ib);
    uint32_t off, words, setup = 0, mthd;
    if (ib == 4) {
        off = start * 4, words = count, mthd = mVbElementU32;
    } else if (ib == 2) {
        off = (start & ~1u) * 2, words = (((start + count + 1) & ~1u) * 2 - off) / 4;
        setup = (start & 1) << 31 | count, mthd = mVbElementU16; // OFFSET: bytes into the first word
    } else {
        off = start & ~3u, words = (((start + count + 3) & ~3u) - off) / 4;
        setup = (start & 3) << 30 | count, mthd = mVbElementU8;
    }
    const uint32_t setup_mthd = ib == 2 ? mVbElementU16Setup : mVbElementU8Setup;
    {
        Pb pb(d, 8);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mVertexBegin, prim);
        if (ib != 4) pb.mthd(k3d, setup_mthd, setup);
        pb.word(0x00030000u | k3d << 13 | mthd); // NV50_FIFO_PKHDR_L: the count follows
        pb.word(words);
    }
    // the long header's count spans IB entries (envytools dma-pusher: dma_state.mcnt carries over)
    for (uint32_t done = 0; done < words;) {
        const uint32_t n = words - done < kIbMaxWords - 1 ? words - done : kIbMaxWords - 1;
        if (!push_data(d, kVmBase + base + off + uint64_t{done} * 4, n)) return false;
        done += n;
    }
    Pb pb(d, 4);
    if (!pb.ok()) return false;
    if (ib != 4) pb.mthd(k3d, setup_mthd, 0);
    pb.mthd(k3d, mVertexEnd, 0);
    return true;
}

bool so_same(const PipeCtx& c, const P::StreamOut& so) {
    if (c.so_nbuf != so.nbuf || (so.nbuf && c.so_decl.size() != so.ndecl)) return false;
    return !so.nbuf || !__builtin_memcmp(c.so_decl.data(), so.decl, so.ndecl * sizeof(P::StreamDecl));
}

bool so_keep(PipeCtx& c, const P::StreamOut& so) {
    c.so_nbuf = so.nbuf;
    if (!c.so_decl.resize(so.nbuf ? so.ndecl : 0)) return false;
    if (so.nbuf && so.ndecl) __builtin_memcpy(c.so_decl.data(), so.decl, so.ndecl * sizeof(P::StreamDecl));
    return true;
}

// Pre-NVA0 stream output (Mesa nv50_stream_output_validate): move the buffer starts past the vertices
// already captured. PRIMITIVE_LIMIT stops the draw at the first primitive that does not fit in all of them.
void emit_so(Device& d, Pb& pb, PipeCtx& c, const P::State& st, const P::Draw& dr) {
    if (!st.so.nbuf) return so_off(pb, c);
    pb.mthd(k3d, mStrmoutEnable, 0);
    SoLayout l;
    (void)so_layout(st.so, l); // draw_ok
    pb.mthd(k3d, mSerialize, 0); // the previous draw's stream output completes
    pb.mthd(k3d, mStrmoutBuffersCtrl, l.ctrl);
    const uint32_t vpp = so_verts(st, dr.prim);
    uint32_t prims = ~0u;
    for (uint32_t b = 0; b < st.so.nbuf; ++b) {
        const P::StreamBuffer& sb = st.so.buf[b];
        const uint32_t stride = sb.stride;
        const uint64_t skip = st.so.append ? uint64_t{st.so.vertices[0]} * stride : 0;
        const uint64_t va = va_of(d, sb.mem.vram + (skip < sb.mem.size ? skip : 0));
        const uint64_t left = skip < sb.mem.size ? sb.mem.size - skip : 0;
        const uint32_t size = left < 0xffffffffu ? static_cast<uint32_t>(left) : 0xffffffffu;
        const uint32_t fit = stride ? size / (stride * vpp) : 0; // stride < 0x800
        if (fit < prims) prims = fit;
        pb.mthd(k3d, mStrmoutAddress + b * 0x10, hi(va), lo(va), l.num[b]);
    }
    pb.mthd(k3d, mStrmoutPrimLimit, prims);
    pb.mthd(k3d, mStrmoutParamsLatch, 1);
    pb.mthd(k3d, mStrmoutEnable, 1);
    c.so_on = c.so_written = true;
}
constexpr uint32_t kSoWords = 2 + 2 + 2 + 4 * abi::kPipeMaxStreamBuffers + 2 + 2 + 2;

// Per-vertex edge flags (nvc0_vbo_translate.c disp_vertices_*): runs of vertices with one flag, as vertex ranges or
// inline indices, with EDGEFLAG between them. The CPU reads flags and indices once GPU writes to them are done.
bool draw_edges(FbDev* self, const P::State& st, const P::Draw& dr, uint32_t prim) {
    Device& d = dev(self);
    const volatile uint8_t* vram = reinterpret_cast<const volatile uint8_t*>(self->pixels);
    const P::EdgeFlags& ef = st.edge;
    const uint32_t ib = dr.indexed ? st.ib.index_bytes : 0;
    writes_wait(d, d.scanout_vram + ef.mem.vram, ef.mem.size);
    if (ib) writes_wait(d, d.scanout_vram + st.ib.mem.vram, st.ib.mem.size);
    auto index = [&](uint32_t i) {
        const volatile uint8_t* p = vram + st.ib.mem.vram + uint64_t{dr.first + i} * ib;
        uint32_t v = 0;
        for (uint32_t k = ib; k--;) v = v << 8 | p[k];
        return v;
    };
    // flag of vertex i; a restart index keeps the current one
    auto flag = [&](uint32_t i, uint32_t cur) -> uint32_t {
        uint32_t id = dr.first + i;
        if (ib) {
            const uint32_t v = index(i);
            if (st.ib.restart && v == st.ib.restart_index) return cur;
            id = v + static_cast<uint32_t>(dr.base_vertex);
        }
        const uint64_t off = uint64_t{id} * ef.stride;
        return off < ef.mem.size ? vram[ef.mem.vram + off] != 0 : 1u;
    };
    uint32_t cur = flag(0, 1);
    {
        Pb pb(d, 4);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mVertexBegin, prim);
        pb.mthd(k3d, mEdgeFlag, cur);
    }
    constexpr uint32_t kChunk = 2047; // short header count
    for (uint32_t pos = 0; pos < dr.count;) {
        uint32_t nr = 1;
        while (pos + nr < dr.count && flag(pos + nr, cur) == cur) ++nr;
        if (!ib) {
            Pb pb(d, 3);
            if (!pb.ok()) return false;
            pb.mthd(k3d, mVbFirst, dr.first + pos, nr);
        }
        for (uint32_t done = 0; ib && done < nr;) {
            const uint32_t k = nr - done < kChunk ? nr - done : kChunk;
            Pb pb(d, k + 1);
            if (!pb.ok()) return false;
            pb.hdr(k3d, mVbElementU32, k, true);
            for (uint32_t j = 0; j < k; ++j) pb.word(index(pos + done + j));
            done += k;
        }
        pos += nr;
        if (pos < dr.count) {
            cur ^= 1;
            Pb pb(d, 2);
            if (!pb.ok()) return false;
            pb.mthd(k3d, mEdgeFlag, cur);
        }
    }
    Pb pb(d, 4);
    if (!pb.ok()) return false;
    pb.mthd(k3d, mVertexEnd, 0);
    pb.mthd(k3d, mEdgeFlag, 1); // the default for later draws
    return true;
}

// A triangle strip with adjacency ignores the last vertex of an odd count (GL 4.6 section 10.1.13); the G80
// takes it as the last adjacent vertex instead. With restarts, each strip's indices go inline without it.
bool draw_strip_adj(FbDev* self, const P::State& st, const P::Draw& dr, uint32_t prim) {
    Device& d = dev(self);
    const volatile uint8_t* vram = reinterpret_cast<const volatile uint8_t*>(self->pixels);
    const uint32_t ib = st.ib.index_bytes;
    writes_wait(d, d.scanout_vram + st.ib.mem.vram, st.ib.mem.size);
    gpu::Vec<uint32_t>& out = ctx(d).scratch;
    out.clear();
    uint32_t run = 0;
    for (uint32_t i = 0; i <= dr.count; ++i) {
        uint32_t v = st.ib.restart_index;
        if (i < dr.count) {
            const volatile uint8_t* q = vram + st.ib.mem.vram + uint64_t{dr.first + i} * ib;
            v = 0;
            for (uint32_t k = ib; k--;) v = v << 8 | q[k];
        }
        if (v != st.ib.restart_index) {
            if (!out.push(v)) return no(d, "out of memory");
            ++run;
            continue;
        }
        if (run & 1) out.pop();
        run = 0;
        if (i < dr.count && !out.push(v)) return no(d, "out of memory");
    }
    if (out.empty()) return true;
    {
        Pb pb(d, 2);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mVertexBegin, prim);
    }
    constexpr uint32_t kChunk = 2047; // short header count
    for (uint32_t done = 0; done < out.size();) {
        const uint32_t k = static_cast<uint32_t>(out.size() - done < kChunk ? out.size() - done : kChunk);
        Pb pb(d, k + 1);
        if (!pb.ok()) return false;
        pb.hdr(k3d, mVbElementU32, k, true);
        for (uint32_t j = 0; j < k; ++j) pb.word(out[done + j]);
        done += k;
    }
    Pb pb(d, 2);
    if (!pb.ok()) return false;
    pb.mthd(k3d, mVertexEnd, 0);
    return true;
}

bool prims_report(Device& d, PipeCtx& c, const P::State& st, QSlot (&pq)[kCounters][2], uint32_t e);


// Antialiased lines the GPU draws as quads (line_aa.h): independent segments, strips and loops without a geometry
// shader; stippled strips and loops carry the stipple counter across their segments, so the hardware draws those
// (with LINE_SMOOTH), as lines with a geometry shader, transform feedback or several viewports. Multisampling
// replaces line smoothing (GL 4.6 section 14.5.4).
bool aa_lines(Device& d, const P::State& st, const P::Draw& dr) {
    using PP = abi::PipePrim;
    const uint32_t f = st.rs.flags;
    if (!(f & abi::kPipeRsLineSmooth) || ctx(d).fp_aa || st.gs || !st.vs || !st.fs || !st.fs_ir) return false;
    if (dr.prim != PP::kLines && dr.prim != PP::kLineStrip && dr.prim != PP::kLineLoop) return false;
    if (((f & abi::kPipeRsLineStipple) && dr.prim != PP::kLines) || st.so.nbuf || (f & abi::kPipeRsDiscard) || st.views > 1)
        return false;
    bool ms = st.zs.valid() && st.zs.samples > 1;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) ms = ms || (st.color[i].valid() && st.color[i].samples > 1);
    return !(ms && (f & abi::kPipeRsMultisample));
}

// The vertex program's line geometry program for the flat inputs of the fragment program and the provoking vertex
Prog* line_gs(Device& d, const P::State& st) {
    Prog& vp = *prog(st.vs);
    const Prog& fs = *prog(st.fs);
    uint64_t flat = 0;
    for (uint32_t i = 0; i < vp.io.size() && i < 63; ++i) {
        const S::Io& o = vp.io[i];
        bool f = (o.sem == S::Sem::kColor || o.sem == S::Sem::kBackColor) && (st.rs.flags & abi::kPipeRsFlatShade);
        for (const S::Io& in : fs.io) f = f || (in.sem == o.sem && in.index == o.index && in.interp == S::Interp::kFlat);
        flat |= uint64_t{f} << i;
    }
    const bool first = st.rs.flags & abi::kPipeRsFlatFirst;
    const uint64_t key = flat | uint64_t{first} << 63;
    for (const Prog::LineGs& g : vp.line_gs)
        if (g.key == key) return g.gs;
    S::Module m;
    if (vp.io.size() > 63 || !line_aa_gs(vp.io, flat, first, m)) return no(d, "line geometry program"), nullptr;
    Prog* g = prog_create(d, m);
    if (!g) return nullptr;
    g->line_cb = 1;
    if (!vp.line_gs.push({key, g})) {
        code_free(d, *g);
        gpu::destroy(g);
        return nullptr;
    }
    return g;
}

// Draws through the line geometry program and the coverage fragment variant: -1 when they do not apply.
// The quads are neither culled, offset nor two-sided; flat values are the same at all their vertices.
int draw_aa_lines(FbDev* self, const P::State& st, const P::Draw& dr) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    Prog* gs = line_gs(d, st);
    if (!gs) return -1;
    P::State& as = c.aa_st;
    as = st;
    as.gs = reinterpret_cast<P::Shader*>(gs);
    as.rs.flags &= ~(abi::kPipeRsLineSmooth | abi::kPipeRsTwoSide | abi::kPipeRsFlatShade | abi::kPipeRsPolyStipple |
                     abi::kPipeRsOffsetFill | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint);
    as.rs.cull = abi::PipeCull::kNone, as.rs.poly_front = as.rs.poly_back = abi::PipePolyMode::kFill;
    c.fp_aa = true;
    const int r = !draw_ok(d, as, dr) ? -1 : draw_checked(self, as, dr) ? 1 : 0;
    c.fp_aa = false;
    return r;
}

bool pipe_draw_supported(FbDev* self, const P::State& st, const P::Draw& dr) { return draw_ok(dev(self), st, dr); }
// gpu-srv marks what pipe_draw_supported accepted just before; the driver's own draws are checked here
bool pipe_draw(FbDev* self, P::State& st, const P::Draw& dr) {
    return (dr.supported || draw_ok(dev(self), st, dr)) && draw_checked(self, st, dr);
}

// A draw draw_ok accepted
bool draw_checked(FbDev* self, P::State& st, const P::Draw& dr) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    PipeCtx& c = ctx(d);
    if (const uint32_t m = shadow_mask(st)) return draw_shadowed(self, st, dr, m);
    if (aa_lines(d, st, dr))
        if (const int r = draw_aa_lines(self, st, dr); r >= 0) return r;
    const Prog* progs[kDrvStages] = {prog(st.vs), fp_for(d, st), st.gs ? prog(st.gs) : nullptr};
    const Prog* last = progs[2] ? progs[2] : progs[0];
    if (!c.valid) {
        __builtin_memset(c.tsc_bound, 0, sizeof(c.tsc_bound)), __builtin_memset(c.tic_bound, 0, sizeof(c.tic_bound));
        c.vtx_known = 0;
    }
    if (!resident(d, progs[0]) || !resident(d, progs[1]) || (progs[2] && !resident(d, progs[2])))
        return no(d, "program larger than its code window");

    // Copies of sampled surfaces go back to their BOs; texture entries may wait on fences.
    // The loops over units and slots visit the set bits of their masks only
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = progs[s] ? progs[s]->p.tex_mask : 0u; m; m &= m - 1) {
            const P::Texture& t = st.tex[kPipeStage[s]][src_unit(*progs[s], static_cast<uint32_t>(__builtin_ctz(m)))].tex;
            resolve(d, d.scanout_vram + t.mem.vram, t.mem.size);
        }
    uint32_t tic[kDrvStages][kG80UnitBinds], tex_mask[kDrvStages]{};
    bool tex_written = false, tex_stale = false;
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = progs[s] ? progs[s]->p.tex_mask : 0u; m; m &= m - 1) {
            const auto u = static_cast<uint32_t>(__builtin_ctz(m));
            uint32_t level, levels;
            bool copy;
            P::TexBinding g;
            const P::TexBinding& tb = unit_binding(st, *progs[s], s, u, g);
            if (!tex_ok(d, tb, level, levels, copy, progs[s]->p.level_mask >> u & 1)) continue;
            if (!tex_entry(d, s, g80_unit_tic(u), tb, level, copy ? levels : 0, tex_written, tic[s][u])) return false;
            tex_mask[s] |= 1u << u;
            tex_stale = tex_stale || texels_stale(d, d.scanout_vram + tb.tex.mem.vram, tb.tex.mem.size);
        }
    uint32_t sbtic[kDrvStages][kG80GfxSbufs], sb_mask[kDrvStages]{};
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = progs[s] ? progs[s]->p.gmem_mask & ((1u << kG80GfxSbufs) - 1) : 0u; m; m &= m - 1) {
            const auto b = static_cast<uint32_t>(__builtin_ctz(m));
            P::TexBinding tb;
            if (!sbuf_tex(st, s, b, tb)) continue;
            if (!tex_entry(d, s, kG80SbufTic + b, tb, 0, 0, tex_written, sbtic[s][b])) return false;
            sb_mask[s] |= 1u << b;
            tex_stale = tex_stale || texels_stale(d, d.scanout_vram + tb.tex.mem.vram, tb.tex.mem.size);
        }
    if (dr.indexed) writes_wait(d, d.scanout_vram + st.ib.mem.vram, st.ib.mem.size);
    Targets t;
    if (!acquire(d, st, t, 0, false, st.count_samples)) return false;
    uint32_t xmask = 0;
    (void)common_blend(st, &xmask);
    for (uint32_t i = 0; i < t.n; ++i)
        if (xmask >> i & 1) t.rt[i].rt_fmt = x_fmt(t.rt[i].rt_fmt);

    {
        Pb pb(d, 8 + kOrderWords + target_words(t.n) + kViewportWords + kRasterWords + blend_words(st.ncolor) + kDsWords +
                     3 * kProgramWords + kLinkageWords + kSoWords + kMsWords);
        if (!pb.ok()) return false;
        order_after_2d(pb, c);
        if (c.cp_written) { // constant, vertex and texture fetches of storage buffers and images wait for compute
            pb.mthd(kCp, mSerialize, 0);
            pb.mthd(k3d, mSerialize, 0);
            c.cp_written = false, c.mem_dirty = true;
        }
        if (c.so_written) { // vertex, constant and texture fetches of stream output wait for it
            pb.mthd(k3d, mSerialize, 0);
            c.so_written = false, c.mem_dirty = true;
        }
        if (a.code_dirty) {
            pb.mthd(k3d, mCodeCbFlush, 0);
            a.code_dirty = false;
        }
        samplecnt(pb, c, st.count_samples);
        // an unchanged target binding is not emitted again (Mesa nv50 validates the framebuffer on change only)
        Words<target_words(P::kMaxTargets)> tw;
        emit_targets(tw, t);
        if (!c.valid || !(tw == c.targets)) pb.words(tw.w, tw.n), c.targets = tw;
        const PipeCtx::Last& l = c.last;
        bool views_same = l.views == st.views;
        for (uint32_t i = 1; i < st.views && views_same; ++i) {
            const P::View& a = l.more_views[i - 1];
            const P::View b = P::view(st, i);
            views_same = !__builtin_memcmp(&a.vp, &b.vp, sizeof(a.vp)) && a.scissor_en == b.scissor_en &&
                         !__builtin_memcmp(&a.scissor, &b.scissor, sizeof(a.scissor));
        }
        if (!c.valid || t.w != c.fb_w || t.h != c.fb_h || __builtin_memcmp(&l.vp, &st.vp, sizeof(st.vp)) ||
            l.scissor_en != st.scissor_en || !views_same ||
            __builtin_memcmp(&l.scissor, &st.scissor, sizeof(st.scissor)) ||
            ((l.rs.flags ^ st.rs.flags) & (abi::kPipeRsClipHalfZ | abi::kPipeRsDepthClamp)))
            emit_viewport(pb, st, t.w, t.h);
        bool ms_valid = c.valid;
        if (!c.valid || __builtin_memcmp(&l.rs, &st.rs, sizeof(st.rs)) || c.last_vp != progs[0] || c.last_gp != progs[2] ||
            ((st.rs.flags & abi::kPipeRsPolyStipple) && t.h != c.fb_h))
            emit_raster(pb, st.rs, last->p.clip_mask, last->p.cull_mask, t.h), ms_valid = false; // it clears MS_ENABLE
        if (!c.valid || l.ncolor != st.ncolor || l.blend_targets != blend_targets(st) ||
            __builtin_memcmp(l.blend, st.blend, st.ncolor ? st.ncolor * sizeof(P::Blend) : sizeof(P::Blend)) ||
            __builtin_memcmp(l.blend_color, st.blend_color, sizeof(st.blend_color)) ||
            (st.blend[0].dual_source() && c.last_fp != progs[1]))
            emit_blend(d, pb, st);
        if (!c.valid || __builtin_memcmp(&l.ds, &st.ds, sizeof(st.ds)) || l.zs_valid != st.zs.valid())
            emit_ds(pb, st);
        if (!c.valid || c.last_vp != progs[0] || c.last_fp != progs[1] || c.last_gp != progs[2] ||
            ((l.rs.flags ^ st.rs.flags) & kLinkageFlags) || l.rs.clip_mask != st.rs.clip_mask || !so_same(c, st.so)) {
            emit_program(pb, *progs[0]);
            emit_program(pb, *progs[1]);
            if (progs[2]) emit_program(pb, *progs[2]);
            emit_linkage(&pb, *progs[0], *progs[1], st.rs.flags & kLinkageFlags, st.rs.clip_mask, &st.so, progs[2]);
            if (!so_keep(c, st.so)) return false;
        }
        if (c.so_on || st.so.nbuf) emit_so(d, pb, c, st, dr);
        Words<kMsWords> mw;
        emit_ms(mw, st, t.ms_mode);
        if (!ms_valid || !(mw == c.ms)) pb.words(mw.w, mw.n), c.ms = mw;
    }
    if (!emit_cbufs(d, st, t, progs)) return false;
    {
        Pb pb(d, 8 + kDrvStages * (4 * kHwUnits + 2 * kG80FetchUnits + 2 * kG80GfxSbufs + 2) + kVertexWords + 12);
        if (!pb.ok()) return false;
        if (tex_mask[0] | tex_mask[1] | tex_mask[2] | sb_mask[0] | sb_mask[1] | sb_mask[2]) {
            if (tex_written) {
                pb.mthd(k3d, mTicFlush, 0);
                pb.mthd(k3d, mTscFlush, 0);
            }
            if (tex_stale) {
                // texels of earlier draws: their ROP writes land before the invalidate (Mesa nv50_texture_barrier)
                if (c.busy3d) pb.mthd(k3d, mSerialize, 0), c.busy3d = false;
                pb.mthd(k3d, mTexCacheCtl, 0x20), texels_fresh(d);
            }
        }
        for (uint32_t s = 0; s < kDrvStages; ++s)
            for (uint32_t m = tex_mask[s]; m; m &= m - 1) {
                const auto u = static_cast<uint32_t>(__builtin_ctz(m));
                if (u < kHwUnits) bind_tsc(pb, c, s, u, tic[s][u] << 12 | u << 4 | 1);
                bind_tic(pb, c, s, g80_unit_tic(u), tic[s][u] << 9 | g80_unit_tic(u) << 1 | 1);
            }
        for (uint32_t s = 0; s < kDrvStages; ++s) {
            const uint32_t fetch = tex_mask[s] >> kHwUnits;
            // fetch bindings and storage buffers name TSC 0: bound to one of their entries when unit 0 is unused
            if ((fetch || sb_mask[s]) && !(tex_mask[s] & 1))
                bind_tsc(pb, c, s, 0, (fetch ? tic[s][kHwUnits + __builtin_ctz(fetch)] : sbtic[s][__builtin_ctz(sb_mask[s])]) << 12 | 1);
            for (uint32_t m = sb_mask[s]; m; m &= m - 1) {
                const auto b = static_cast<uint32_t>(__builtin_ctz(m));
                bind_tic(pb, c, s, kG80SbufTic + b, sbtic[s][b] << 9 | (kG80SbufTic + b) << 1 | 1);
            }
        }
        if (!emit_vertex(d, pb, st, *progs[0])) return false;
        if (c.mem_dirty) pb.mthd(k3d, mVtxArrayFlush, 0);
        const uint32_t bias = dr.indexed ? static_cast<uint32_t>(dr.base_vertex) : 0;
        if (!c.valid || bias != c.index_bias) {
            pb.mthd(k3d, mVbElementBase, bias);
            pb.mthd(k3d, mVertexIdBase, bias); // NV84+, G86 is class 0x8297
            c.index_bias = bias;
        }
        if (!c.valid || dr.base_instance != c.instance_base) {
            pb.mthd(k3d, mVbInstanceBase, dr.base_instance);
            c.instance_base = dr.base_instance;
        }
        const uint32_t restart = dr.indexed && st.ib.restart_fits() ? 1u : 0u; // a wider restart index never matches
        if (!c.valid || restart != c.restart || (restart && st.ib.restart_index != c.restart_index)) {
            pb.mthd(k3d, mPrimRestart, restart, st.ib.restart_index);
            c.restart = restart, c.restart_index = st.ib.restart_index;
        }
    }
    c.mem_dirty = false;

    QSlot pq[kCounters][2]{};
    if (!prims_report(d, c, st, pq, 0)) return false;
    const uint32_t prim = static_cast<uint32_t>(dr.prim);
    const bool strip_adj = dr.prim == abi::PipePrim::kTriangleStripAdj;
    const uint32_t count = strip_adj ? dr.count & ~1u : dr.count;
    for (uint32_t i = 0; i < dr.instances; ++i) {
        const uint32_t p = prim | (i ? 0x10000000u : 0u); // VERTEX_BEGIN_GL_INSTANCE_NEXT
        if (edges(st, dr)) {
            if (!draw_edges(self, st, dr, p)) return false;
            continue;
        }
        if (strip_adj && dr.indexed && st.ib.restart_fits()) {
            if (!draw_strip_adj(self, st, dr, p)) return false;
            continue;
        }
        if (!count) continue;
        if (dr.indexed) {
            if (!draw_indexed(d, st, p, dr.first, count)) return false;
            continue;
        }
        Pb pb(d, 7);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mVertexBegin, p);
        pb.mthd(k3d, mVbFirst, dr.first, count);
        pb.mthd(k3d, mVertexEnd, 0);
    }

    if (!prims_report(d, c, st, pq, 1)) return false;
    const uint32_t seq = next_seq(d);
    for (const Prog* pr : progs)
        if (pr) const_cast<Prog*>(pr)->last_use = seq;
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = tex_mask[s]; m; m &= m - 1) c.tex_seq[tic[s][__builtin_ctz(m)] - kTexAccel] = seq;
    mark_used(d, t);
    busy_prune(d);
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = tex_mask[s]; m; m &= m - 1) {
            const P::Texture& t = st.tex[kPipeStage[s]][src_unit(*progs[s], static_cast<uint32_t>(__builtin_ctz(m)))].tex;
            busy_add(d, d.scanout_vram + t.mem.vram, t.mem.size, false);
        }
    // Only the fetched bytes stay busy, so later writes behind them in a streaming buffer take the BAR1 path.
    uint32_t slots = 0;
    for (uint32_t i = 0; i < st.nattrib; ++i)
        if (attr_used(*progs[0], st.attrib[i].location) && st.vb[st.attrib[i].slot].mem.size) slots |= 1u << st.attrib[i].slot;
    for (uint32_t slot = 0; slots >> slot; ++slot) {
        if (!(slots >> slot & 1)) continue;
        uint64_t off, bytes;
        vb_fetch_range(st, *progs[0], dr, slot, off, bytes);
        if (bytes) busy_add(d, d.scanout_vram + st.vb[slot].mem.vram + off, bytes, false);
    }
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = progs[s] ? progs[s]->p.cbuf_mask & ((1u << kCbSlots) - 2) : 0u; m; m &= m - 1) {
            const auto b = static_cast<uint32_t>(__builtin_ctz(m));
            const P::CBuf& cb = st.cb[kPipeStage[s]][b - 1];
            if (b != progs[s]->lodq_cb && b != progs[s]->line_cb && cb.mem.size) busy_add(d, d.scanout_vram + cb.mem.vram, cb.mem.size, false);
        }
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = progs[s] ? progs[s]->p.gmem_mask & ((1u << kG80GfxSbufs) - 1) : 0u; m; m &= m - 1) {
            const P::Mem& sb = st.gfx_sbuf[kPipeStage[s]][__builtin_ctz(m)];
            if (sb.size) busy_add(d, d.scanout_vram + sb.vram, sb.size, false);
        }
    for (uint32_t b = 0; b < st.so.nbuf; ++b) busy_add(d, d.scanout_vram + st.so.buf[b].mem.vram, st.so.buf[b].mem.size, true);
    if (dr.indexed) {
        const uint64_t ib = st.ib.index_bytes, start = uint64_t{dr.first} * ib, end = start + uint64_t{dr.count} * ib;
        const uint64_t size = st.ib.mem.size, s0 = start < size ? start : size, e0 = end < size ? end : size;
        if (e0 > s0) busy_add(d, d.scanout_vram + st.ib.mem.vram + s0, e0 - s0, false);
    }
    PipeCtx::Last& l = c.last;
    // memcpy keeps the padding the comparisons above see
    __builtin_memcpy(&l.vp, &st.vp, sizeof(l.vp));
    __builtin_memcpy(&l.scissor, &st.scissor, sizeof(l.scissor));
    if (st.views > 1) __builtin_memcpy(l.more_views, st.more_views, (st.views - 1) * sizeof(P::View));
    __builtin_memcpy(l.blend, st.blend, sizeof(l.blend));
    __builtin_memcpy(l.blend_color, st.blend_color, sizeof(l.blend_color));
    __builtin_memcpy(&l.ds, &st.ds, sizeof(l.ds));
    __builtin_memcpy(&l.rs, &st.rs, sizeof(l.rs));
    l.scissor_en = st.scissor_en, l.views = st.views, l.ncolor = st.ncolor, l.blend_targets = blend_targets(st);
    l.zs_valid = st.zs.valid();
    c.last_vp = progs[0], c.last_fp = progs[1], c.last_gp = progs[2];
    c.fb_w = t.w, c.fb_h = t.h;
    texel_targets(d, st);
    c.valid = c.busy3d = true;
    if (st.so.nbuf) {
        // A geometry shader may emit fewer vertices than its maximum, and the buffers can fill up.
        // Advance this client's cursor by what STRMOUT actually wrote, including all instances.
        if (!fence_wait(d, fence_emit(d))) return false;
        const uint64_t written = nv::q_report_count(d, pq[1][1]) - nv::q_report_count(d, pq[1][0]);
        const uint32_t start = st.so.append ? st.so.vertices[0] : 0;
        const uint32_t vpp = so_verts(st, dr.prim);
        if (!vpp || written > (~0u - start) / vpp) return no(d, "stream output position");
        st.so.vertices[0] = start + static_cast<uint32_t>(written) * vpp;
    }
    return true;
}

// CLEAR_BUFFERS over the viewport rectangle (CLEAR_FLAGS 0x10 at init), which serves as the clear rectangle.
// It ignores STENCIL_FRONT_MASK (G86), so a partial stencil write mask draws a scissored triangle covering the
// target with stencil ALWAYS / REPLACE instead (Mesa st_cb_clear clear_with_quad).
bool pipe_clear(FbDev* self, P::State& st, const P::Clear& cl) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    PipeCtx& c = ctx(d);
    if (!targets_ok(d, st)) return false;
    const bool masks = !(cl.mask & abi::kPipeClearNoMasks);
    const uint8_t wm = masks ? st.ds.front.writemask : 0xff;
    uint32_t zs_mode = 0;
    if (st.zs.valid()) {
        if ((cl.mask & abi::kPipeClearDepth) && (!masks || st.ds.depth_write)) zs_mode |= 1;
        if ((cl.mask & abi::kPipeClearStencil) && wm && P::fmt_has_stencil(st.zs.fmt)) zs_mode |= 2;
    }
    // Colour components per target (CLEAR_BUFFERS R..A); several targets clear one by one (nv50_clear)
    uint32_t cmask[P::kMaxTargets] = {}, cany = 0;
    for (uint32_t i = 0; i < st.ncolor && (cl.mask & abi::kPipeClearColor); ++i)
        if (st.color[i].valid()) cany |= cmask[i] = masks ? st.blend[i].color_mask & 0xfu : 0xfu;
    if (!zs_mode && !cany) return true;
    uint32_t x0 = 0, y0 = 0, x1 = 8192, y1 = 8192;
    if (st.scissor_en) {
        x0 = st.scissor.x, y0 = st.scissor.y;
        x1 = st.scissor.x + uint64_t{st.scissor.w} < 8192 ? st.scissor.x + st.scissor.w : 8192;
        y1 = st.scissor.y + uint64_t{st.scissor.h} < 8192 ? st.scissor.y + st.scissor.h : 8192;
    }
    Targets t;
    uint32_t fill_c = 0;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (!x0 && !y0 && x1 >= st.color[i].width && y1 >= st.color[i].height && cmask[i] == 0xf) fill_c |= 1u << i;
    const bool fill_z = st.zs.valid() && !x0 && !y0 && x1 >= st.zs.width && y1 >= st.zs.height &&
                        zs_mode == (P::fmt_has_stencil(st.zs.fmt) ? 3u : 1u) && wm == 0xff;
    if (!acquire(d, st, t, fill_c, fill_z)) return no(d, "render target copies");
    x1 = x1 < t.w ? x1 : t.w, y1 = y1 < t.h ? y1 : t.h;
    if (x1 <= x0 || y1 <= y0) return true;
    const bool quad = (zs_mode & 2) && wm != 0xff;
    const Prog* qvp = quad ? clear_vp(d) : nullptr;
    const Prog* qfp = quad ? null_fs(d) : nullptr;
    uint64_t vb = 0;
    if (quad) {
        if (!resident(d, qvp) || !resident(d, qfp) || !a.vtx.alloc(d, 6 * 4, 256, vb)) return no(d, "stencil clear quad");
        const float v[6] = {-1.0f, -1.0f, 3.0f, -1.0f, -1.0f, 3.0f};
        volatile uint32_t* out = d.cpu32(vb);
        for (uint32_t i = 0; i < 6; ++i) out[i] = abi::cpu_to_le32(fu(v[i]));
        zs_mode &= ~2u;
    }
    Pb pb(d, 42 + 2 + kSoOffWords + 7 * (st.ncolor ? st.ncolor - 1 : 0) + kOrderWords + target_words(t.n) + (quad ? 80 + 2 * kProgramWords + kLinkageWords + 2 * P::kMaxAttribs : 0));
    if (!pb.ok()) return no(d, "push buffer");
    order_after_2d(pb, c);
    samplecnt(pb, c, false);
    pb.mthd(k3d, mRasterizeEnable, 1); // discarding draws drop clears too
    so_off(pb, c);
    emit_targets(pb, t);
    c.valid = false; // viewport, colour mask and depth state change outside the draw diff
    pb.mthd(k3d, mVpHoriz, (x1 - x0) << 16 | x0, (y1 - y0) << 16 | y0);
    pb.mthd(k3d, mScissorEnable, 1, 8192u << 16, 8192u << 16);
    if (zs_mode & 1) {
        pb.mthd(k3d, mDepthWrite, 1); // required for depth clears (docs §3.5)
        pb.mthd(k3d, mClearDepth, fu(cl.depth < 0.0f ? 0.0f : cl.depth > 1.0f ? 1.0f : cl.depth));
    }
    if (zs_mode & 2) {
        pb.mthd(k3d, mStencilFrontRef + 4, 0xff);
        pb.mthd(k3d, mClearStencil, cl.stencil);
    }
    // CLEAR_COLOR holds the colour bits: integer targets take the integer values (Mesa nv50_clear, a union)
    int cint = -1;
    auto clear_color = [&](uint32_t i) {
        const int in = P::fmt_is_integer(rt_view(st.color[i].fmt));
        if (in == cint) return;
        cint = in;
        pb.mthd(k3d, mClearColor, in ? cl.color_bits[0] : fu(cl.color[0]), in ? cl.color_bits[1] : fu(cl.color[1]),
                in ? cl.color_bits[2] : fu(cl.color[2]), in ? cl.color_bits[3] : fu(cl.color[3]));
    };
    if (cany) {
        pb.mthd(k3d, mColorMaskCommon, 1);
        pb.mthd(k3d, mColorMask, 0x1111);
        if (cmask[0]) clear_color(0);
    }
    if (zs_mode || cmask[0]) pb.mthd(k3d, mClearBuffers, cmask[0] << 2 | zs_mode);
    for (uint32_t i = 1; i < st.ncolor; ++i)
        if (cmask[i]) clear_color(i), pb.mthd(k3d, mClearBuffers, i << 6 | cmask[i] << 2);
    if (quad) {
        if (a.code_dirty) {
            pb.mthd(k3d, mCodeCbFlush, 0);
            a.code_dirty = false;
        }
        pb.mthd(k3d, mVpHoriz, t.w << 16, t.h << 16);
        pb.mthd(k3d, mScissorEnable, 1, x1 << 16 | x0, y1 << 16 | y0);
        pb.mthd(k3d, mVpScale, fu(t.w * 0.5f), fu(t.h * 0.5f), fu(0.5f), fu(t.w * 0.5f), fu(t.h * 0.5f), fu(0.5f));
        pb.mthd(k3d, mCullEnable, 0);
        pb.mthd(k3d, mPolyModeFront, 0x1b02, 0x1b02, 0);
        pb.mthd(k3d, mPolyStipple, 0);
        pb.mthd(k3d, mPolyOffsetPoint, 0, 0, 0);
        pb.mthd(k3d, mMsEnable, 0);
        pb.mthd(k3d, mBlendEnable, 0);
        pb.mthd(k3d, mColorMaskCommon, 1);
        pb.mthd(k3d, mColorMask, 0);
        pb.mthd(k3d, mAlphaTest, 0);
        pb.mthd(k3d, mDepthTest, 0);
        pb.mthd(k3d, mDepthWrite, 0);
        pb.mthd(k3d, mDepthBounds, 0);
        const uint32_t rep = nv_stencil_op(static_cast<uint32_t>(abi::PipeStencilOp::kReplace));
        pb.mthd(k3d, mStencilEnable, 1, rep, rep, rep, nv_cmp(static_cast<uint32_t>(abi::PipeCompare::kAlways)));
        pb.mthd(k3d, mStencilFrontRef, cl.stencil & 0xffu, wm, 0xff);
        pb.mthd(k3d, mStencilTwoSide, 0);
        emit_program(pb, *qvp);
        emit_program(pb, *qfp);
        emit_linkage(&pb, *qvp, *qfp);
        for (uint32_t loc = 1; loc < P::kMaxAttribs; ++loc)
            if (c.fetch_mask >> loc & 1) pb.mthd(k3d, mVtxFetch + loc * 16, 0);
        if (c.inst_mask & 1) pb.mthd(k3d, mVtxPerInstance, 0);
        c.fetch_mask = 1, c.inst_mask &= ~1u;
        const uint64_t va = kVmBase + vb, end = va + 6 * 4 - 1;
        pb.mthd(k3d, mVtxAttrib, kAttrFloat2);
        pb.mthd(k3d, mVtxFetch, 0x20000000u | 8, hi(va), lo(va), 0);
        pb.mthd(k3d, mVtxLimit, hi(end), lo(end));
        pb.mthd(k3d, mVtxArrayFlush, 0);
        pb.mthd(k3d, mVertexBegin, 4); // TRIANGLES
        pb.mthd(k3d, mVbFirst, 0, 3);
        pb.mthd(k3d, mVertexEnd, 0);
        const uint32_t seq = next_seq(d);
        const_cast<Prog*>(qvp)->last_use = const_cast<Prog*>(qfp)->last_use = seq;
        a.vtx.used(d, vb, 6 * 4);
    }
    mark_used(d, t);
    texel_targets(d, st);
    c.busy3d = true;
    return true;
}



// G80 limits as Mesa's nv50_screen reports them. State beyond what draw_ok accepts runs in
// software per draw, so the software feature set stays available.
void pipe_caps(FbDev* self, abi::PipeCaps& c) {
    const Device& d = dev(self);
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.features = abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture | abi::kPipeFeatInteger |
                 abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatTexCompressed |
                 abi::kPipeFeatInstancing | abi::kPipeFeatIndepEnable | abi::kPipeFeatDepthClamp | abi::kPipeFeatShadow |
                 abi::kPipeFeatFmtWide | abi::kPipeFeatTexRgtc | abi::kPipeFeatDepthFloat | abi::kPipeFeatSrgb |
                 abi::kPipeFeatStreamOut | abi::kPipeFeatTexOffset | abi::kPipeFeatGeometry | abi::kPipeFeatTexMs |
                 abi::kPipeFeatCubeFaces | abi::kPipeFeatDualSrc;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    c.max_tex_size = c.max_cube_size = 8192, c.max_tex3d_size = 2048, c.max_layers = 512;
    c.max_fs_units = c.max_vs_units = kHwUnits, c.max_targets = P::kMaxTargets, c.max_attribs = P::kMaxAttribs;
    c.max_tex_bindings = kG80UnitBinds;
    // MULTISAMPLE_MODE from target_samples without surfaces (UNVERIFIED); 16 viewports selected by the GP;
    // cull distances through CLIP_DISTANCE_MODE (Mesa nv50 cull_distance)
    c.features2 |= abi::kPipeFeat2EmptySamples | abi::kPipeFeat2MultiViewport | abi::kPipeFeat2CullDistance;
    c.features2 |= abi::kPipeFeat2DepthBounds | abi::kPipeFeat2PipelineStats; // Mesa nv50: depth_bounds_test, PIPELINE_STATISTICS
    c.features2 |= abi::kPipeFeat2MirrorClamp | abi::kPipeFeat2SrgbRender; // TSC MIRROR_ONCE_CLAMP_TO_EDGE (make_tsc)
    c.features2 |= abi::kPipeFeat2FineDerivatives | abi::kPipeFeat2TargetReads;
    // r32f image exchange (images in compute only); no vote before G200 (envydis F_SM12) and no helper lane
    // source in G80 fragment programs (Mesa nv50 reads gl_HelperInvocation as false)
    c.features2 |= abi::kPipeFeat2FloatExchange;
    c.max_varyings = kVaryingSlots / 4, c.max_cbuf_vec4s = kCbUniformBytes / 16;
    c.sample_counts = 1 | 2 | 4;
    // Fixed G80 sample locations (Mesa nv50_context_get_sample_position); 4 samples match the standard ones
    static constexpr uint8_t kMs2[] = {0x44, 0xcc}, kMs4[] = {0x26, 0x6e, 0xa2, 0xea};
    __builtin_memcpy(c.sample_pos[0], kMs2, sizeof kMs2), __builtin_memcpy(c.sample_pos[1], kMs4, sizeof kMs4);
    // Mesa nv50: 1024 output vertices and components in all, 15 input and 16 output vec4s per vertex
    c.max_gs_vertices = S::kMaxGsVertices, c.max_gs_vec4s = kGpOutputComponents / 4;
    c.max_gs_inputs = 15, c.max_gs_outputs = 16;
    c.max_aniso = 16; // TSC MAX_ANISOTROPY up to 16 (make_tsc, Mesa nv50 PIPE_CAPF_MAX_TEXTURE_ANISOTROPY)
    c.max_xfb_components = 64; // STRMOUT_ADDRESS NUM_ATTRIBS (Mesa nv50 MAX_STREAM_OUTPUT_INTERLEAVED_COMPONENTS)
    c.max_vs_insts = c.max_fs_insts = c.max_temps = 0;     // registers spill to local memory
    c.max_point_size = fu(64.0f), c.max_line_width = fu(10.0f);
    c.point_size_gran = c.line_width_gran = fu(0.1f);
    c.samples_bits = 32; // per report; intervals sum in 64 bits
    c.max_texel_buffer = kTexelBufferMax;
    c.timer_bits = 64;
    // shared memory beyond s[] lives in VRAM (cg isel), so the conformant 16 KiB minimum holds
    if (d.accel->cp_ok) c.features |= abi::kPipeFeatCompute;
    c.max_cs_threads = 512, c.max_cs_size_x = 512, c.max_cs_size_y = 512, c.max_cs_size_z = 64;
    // storage buffers (dense from g[0]) and images share the kG80CsBufs g[] slots: any use within both limits fits
    c.max_cs_shared = 16384, c.max_cs_storage_bufs = 7, c.max_cs_images = kG80CsBufs - 7;
    static_assert(kG80CsBufs - 7 <= kG80MaxImages);
    // graphics stages read storage buffers through R32UI buffer TICs: their texel count limit, within g[] LIMIT too
    c.max_gfx_storage_bufs = kG80GfxSbufs;
    c.max_storage_range = kTexelBufferMax * 4;
}

// ---- occlusion and timer queries (Mesa nv50_query_hw.c) ----
// Occlusion interval: COUNTER_RESET at begin, a SAMPLECNT report (QUERY_GET 0x0100f002) at end, which the CPU
// sees complete once the slot's first word holds the sequence. gpu-srv keeps one interval open at a time.
// Timer interval: a long report {sequence, 0, 64-bit PTIMER nanoseconds} (QUERY_GET 0x00005002) at begin and at
// end, the result is their difference (PIPE_QUERY_TIME_ELAPSED). Timestamp: one such report at end, its time
// (PIPE_QUERY_TIMESTAMP); pipe_timestamp reads the same PTIMER clock (Mesa nouveau_screen get_timestamp).

// QUERY_GET of the counters by kCounterType: TYPE_COUNTER long reports (Mesa nv50_hw_query_begin, nv50_3d.xml.h)
constexpr uint32_t kQueryGetCounter[kCounters] = {
    0x06805002u, 0x05805002u, // GENERATED_PRIMITIVES, TRANSFORM_FEEDBACK (STRMOUT)
    0x00801002u, 0x01801002u, // VFETCH vertices, primitives
    0x02802002u,              // VP launches
    0x03806002u, 0x04806002u, // GP launches, primitives out
    0x07804002u, 0x08804002u, // RAST primitives before and after clipping
    0x0980a002u,              // FP pixels (Mesa's ps_invocations; whether it counts invocations exactly is unverified)
};

constexpr uint32_t kQueryGetSamples = 0x0100f002u; // WRITE_UNK2 | UNIT_CROP | SAMPLECNT
constexpr uint32_t kQueryGetTime    = 0x00005002u; // long report with the timestamp

bool query_get(Device& d, const QSlot& s, uint32_t get) {
    Pb pb(d, 5);
    if (!pb.ok()) return false;
    const uint64_t va = kVmBase + s.vram;
    pb.mthd(k3d, mQueryAddress, hi(va), lo(va), s.seq, get);
    return true;
}

// STRMOUT writes the time once the vertices before passed; SERIALIZE first waits for their pixels too
bool time_get(Device& d, const QSlot& s) {
    Pb pb(d, 9);
    if (!pb.ok()) return false;
    const uint64_t va = kVmBase + s.vram;
    pb.mthd(k2d, mSerialize, 0), pb.mthd(k3d, mSerialize, 0);
    pb.mthd(k3d, mQueryAddress, hi(va), lo(va), s.seq, kQueryGetTime);
    return true;
}

// Report e (0 before, 1 after the draw) of each open primitive interval; the pair joins it with the draw's fence
bool prims_report(Device& d, PipeCtx& c, const P::State& st, QSlot (&pq)[kCounters][2], uint32_t e) {
    if (!nv::q_prims_report(d, c, st, kQueryGetCounter, 2, pq, e, query_get, next_seq,
                            [](Device& dd, const char* msg) { return no(dd, msg); }, fence_done)) return false;
    // Reuse the client's written-primitive query when active, otherwise reserve a pair of driver reports.
    static_assert(kCounterType[1] == abi::PipeQueryType::kPrimsWritten);
    if (!st.so.nbuf || pq[1][e].vram) return true;
    QSlot& slot = c.so_count[e];
    if (!slot.vram && !nv::q_slot_alloc(d, c, slot, fence_done)) return no(d, "stream output report slot");
    pq[1][e] = slot;
    return query_get(d, slot, kQueryGetCounter[1]);
}

P::Query* query_create(FbDev*, abi::PipeQueryType type, uint32_t stream) {
    // a fence is a timestamp report after 2D and 3D serialize, its value unused
    return nv::q_create(type, stream, kCounterType, true, true, true);
}

void query_destroy(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    PipeCtx* c = d.accel ? d.accel->pipe : nullptr;
    nv::q_destroy(d, c, q, c ? &c->cs_query : nullptr);
}

bool query_begin(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    return nv::q_begin(
        d, c, q, c.cs_query, fence_done, [](Device&) {}, time_get,
        [](Device& dd) {
            Pb pb(dd, 2);
            if (!pb.ok()) return false;
            pb.mthd(k3d, mCounterReset, 1); // COUNTER_RESET_SAMPLECNT
            return true;
        },
        [](Device& dd, const char* msg) { return no(dd, msg); });
}

bool query_end(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    return nv::q_end(
        d, c, q, c.cs_query, fence_done, fence_emit, [](Device&) {}, time_get,
        [](Device& dd, PipeCtx& cc, const QSlot& open) {
            Pb pb(dd, 7);
            if (!pb.ok()) return false;
            const uint64_t va = kVmBase + open.vram;
            pb.mthd(k3d, mQueryAddress, hi(va), lo(va), open.seq, kQueryGetSamples);
            samplecnt(pb, cc, false);
            return true;
        });
}

QueryState query_result(FbDev* self, P::Query* q, bool wait, uint64_t& value) {
    Device& d = dev(self);
    return nv::q_result(
        d, ctx(d), q, wait, value, fence_done, fence_emit,
        [](Device& dd, uint32_t seq) { return fence_wait(dd, seq); }, push_kick);
}

void shader_destroy(FbDev* self, P::Shader* sh) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    Prog* p = prog(sh);
    if (!p) return;
    for (Prog* v : p->img_variants) {
        code_free(d, *v);
        gpu::destroy(v);
    }
    for (const Prog::LineGs& g : p->line_gs) {
        if (c.last_gp == g.gs) c.valid = false, c.last_vp = c.last_fp = c.last_gp = nullptr;
        code_free(d, *g.gs);
        gpu::destroy(g.gs);
    }
    for (Prog* v : p->variants) {
        if (c.last_fp == v) c.valid = false, c.last_vp = c.last_fp = c.last_gp = nullptr;
        code_free(d, *v);
        gpu::destroy(v);
    }
    for (Prog* v : p->bcast) {
        if (!v) continue;
        if (c.last_fp == v) c.valid = false, c.last_vp = c.last_fp = c.last_gp = nullptr;
        code_free(d, *v);
        gpu::destroy(v);
    }
    // A new program may reuse the code range, so a pointer match must not skip START_ID.
    if (c.last_vp == p || c.last_fp == p || c.last_gp == p) c.valid = false, c.last_vp = c.last_fp = c.last_gp = nullptr;
    code_free(d, *p);
    gpu::destroy(p);
}


// 16-bit normalized and 8-bit snorm colour targets are "C" formats that render but do not blend on G80 (Mesa
// nv50_formats.c): their blended draws go through draw_shadowed
bool hw_blend(PipeFmt f) {
    const P::FmtInfo& fi = P::fmt_info(f);
    const bool norm16 = fi.bytes / fi.comps == 2 && (fi.kind == P::kUnorm || fi.kind == P::kSnorm);
    const bool snorm8 = fi.bytes / fi.comps == 1 && fi.kind == P::kSnorm;
    return !norm16 && !snorm8;
}

// Formats as draws, textures and vertex fetch accept them (Mesa nv50_formats.c)
uint32_t pipe_fmt_caps(FbDev*, PipeFmt f) {
    uint32_t size, type, c = 0;
    bool bgra;
    if (f == PipeFmt::kS8Uint) return abi::kFmtCapTexture; // the stencil TIC (Mesa X24S8_UINT / X32_S8X24_UINT)
    if (nv::g80::vtx_code(f, size, type, bgra)) c |= abi::kFmtCapVertex;
    if (f == PipeFmt::kNone || f >= PipeFmt::kCount) return c;
    const P::FmtInfo& fi = P::fmt_info(f);
    const bool tex = nv::g80::tex_fmt(f).size != 0, integer = P::fmt_is_integer(f);
    if (tex && !integer) c |= abi::kFmtCapFilter | (P::fmt_texture_by_caps(f) ? abi::kFmtCapTexture : 0u);
    if (tex && !fi.compressed && fi.kind != P::kDepth) c |= abi::kFmtCapTexBuffer;
    const bool zs = zeta_fmt(f) != kZetaFmtNone, colour = !fi.compressed && fi.kind != P::kDepth && nv::g80::rt_fmt(f);
    if (!zs && !colour) return c;
    c |= abi::kFmtCapRender | (ms_kind(f, 2) ? abi::kFmtCapMultisample : 0u);
    if (colour && !integer) c |= abi::kFmtCapBlend;
    return c;
}


} // namespace pipe_int

using namespace pipe_int;


void pipe_cs_invocations(Device& d, uint64_t n) {
    if (d.accel && d.accel->pipe && ctx(d).cs_query) ctx(d).cs_query->total += n;
}

bool pipe_init(Device& d) {
    auto* c = gpu::make<PipeCtx>();
    if (!c) return d.fail("pipe: no memory");
    d.accel->pipe = c;
    return true;
}


// ---- compute.cc ----

// The compute program for the bound image formats, compiled on first use; nullptr: software dispatch
const Prog* pipe_cp_variant(Device& d, Prog& base, const P::State& st) {
    if (!base.img_shell) return &base;
    nv::ImgFmt key[32] = {};
    for (const S::Image& im : st.cs_ir->images)
        if (im.unit < 32 && im.unit < P::kMaxImages && st.img[im.unit].bound()) key[im.unit] = nv::img_fmt(st.img[im.unit].tex.fmt);
    for (Prog* v : base.img_variants) {
        bool same = true;
        for (uint32_t u = 0; u < 32 && same; ++u) same = v->img_key[u] == key[u];
        if (same) return v->img_failed ? nullptr : v;
    }
    Prog* v = prog_create(d, *st.cs_ir, 1, key);
    if (!v) { // remembered: the next dispatch with these formats goes to software without compiling again
        v = gpu::make<Prog>();
        if (!v) return nullptr;
        v->stage = S::Stage::kCompute, v->img_failed = true;
    }
    for (uint32_t u = 0; u < 32; ++u) v->img_key[u] = key[u];
    if (!base.img_variants.push(v)) {
        code_free(d, *v);
        gpu::destroy(v);
        return nullptr;
    }
    return v->img_failed ? nullptr : v;
}

bool pipe_resident(Device& d, const Prog* p) { return resident(d, p); }
void pipe_busy(Device& d, uint64_t vram, uint64_t bytes, bool write) { busy_add(d, vram, bytes, write); }
void pipe_texels(Device& d, uint64_t vram, uint64_t bytes) {
    if (!d.accel->pipe) return;
    if (bytes) texel_write(d, vram, bytes);
    else ctx(d).texel_any = true;
}
void pipe_writes_wait(Device& d, uint64_t vram, uint64_t bytes) { writes_wait(d, vram, bytes); }

// The compute engine runs after earlier 2D and 3D work
void pipe_order(Device& d, Pb& pb) {
    PipeCtx& c = ctx(d);
    if (!c.busy2d && !c.busy3d) return;
    if (c.busy2d) pb.mthd(k2d, mSerialize, 0);
    if (c.busy3d) pb.mthd(k3d, mSerialize, 0);
    pb.mthd(kCp, mSerialize, 0);
    c.busy2d = c.busy3d = false;
}

// Compute sampler units (pipe stage 2): sampled copies back to their BOs, then the TIC/TSC pairs. May wait.
bool pipe_cp_textures(Device& d, const P::State& st, const Prog& pr, uint32_t* tic, uint32_t& mask, bool& written) {
    constexpr uint32_t s = kDrvCp;
    mask = 0, written = false;
    for (uint32_t u = 0; u < kG80UnitBinds; ++u) {
        if (!(pr.p.tex_mask >> u & 1)) continue;
        const P::Texture& t = st.tex[kPipeStage[s]][src_unit(pr, u)].tex;
        resolve(d, d.scanout_vram + t.mem.vram, t.mem.size);
    }
    for (uint32_t u = 0; u < kG80UnitBinds; ++u) {
        if (!(pr.p.tex_mask >> u & 1)) continue;
        uint32_t level, levels;
        bool copy;
        P::TexBinding g;
        const P::TexBinding& tb = unit_binding(st, pr, s, u, g);
        if (!tb.bound()) return no(d, "unbound texture unit", u);
        if (!tex_ok(d, tb, level, levels, copy, pr.p.level_mask >> u & 1) ||
            !tex_entry(d, s, g80_unit_tic(u), tb, level, copy ? levels : 0, written, tic[u]))
            return false;
        mask |= 1u << u;
    }
    return true;
}

// Compute program constant buffer bindings alias the 3D ones and its program the FP state (Mesa
// nv50_compute_invalidate_constbufs, NV50_NEW_3D_FRAGPROG): bind and emit them again.
void pipe_after_cp(Device& d, Pb& pb) {
    PipeCtx& c = ctx(d);
    c.cp_written = true, c.texel_any = true; // dispatches may write any texels
    c.valid = false, c.last_vp = c.last_fp = c.last_gp = nullptr;
    for (auto& s : c.cb_bound)
        for (bool& b : s) b = false;
    pb.hdr(k3d, mSetProgramCb, 4, true);
    pb.word(cb_index(kStageVp, 0) << 12 | 0 << 8 | kProgVp | 1);
    pb.word(cb_index(kStageVp, 1) << 12 | 1 << 8 | kProgVp | 1);
    pb.word(cb_index(kStageFp, 0) << 12 | 0 << 8 | kProgFp | 1);
    pb.word(cb_index(kStageFp, 1) << 12 | 1 << 8 | kProgFp | 1);
}


void pipe_hook(Device& d) {
    if (!d.accel || !d.accel->pipe) return;
    FbDev& b = d.base;
    b.pipe_caps = pipe_caps;
    b.pipe_fmt_caps = pipe_fmt_caps;
    b.pipe_shader_create = [](FbDev* self, const S::Module& ir) { return handle(prog_create(dev(self), ir)); };
    b.pipe_shader_destroy = shader_destroy;
    b.pipe_draw = pipe_draw;
    b.pipe_draw_supported = pipe_draw_supported;
    b.pipe_dispatch = cp_dispatch;
    b.pipe_clear = pipe_clear;
    b.pipe_write = pipe_write;
    b.hw_vram_clear = hw_vram_clear;
    b.pipe_blit = pipe_blit;
    b.pipe_blit_region = pipe_blit_region;
    b.pipe_2d_pitch = 64, b.pipe_tex_linear = true;
    b.pipe_tex_size = pipe_tex_size, b.pipe_zs_size = pipe_zs_size;
    b.pipe_tex_write = pipe_tex_write;
    b.pipe_tex_read = pipe_tex_read, b.pipe_tex_copy = pipe_tex_copy;
    // "set tiling 0" keeps new textures other than 3D ones pitch, for comparisons
    b.hw_set = [](FbDev* self, const char* key, size_t len, uint32_t value) {
        if (len == 6 && !__builtin_memcmp(key, "tiling", 6)) return dev(self).tiling = value != 0, true;
        return false;
    };
    b.pipe_query_create = query_create;
    b.pipe_query_destroy = query_destroy;
    b.pipe_query_begin = query_begin;
    b.pipe_query_end = query_end;
    b.pipe_query_result = query_result;
    b.pipe_timestamp = [](FbDev* self) { return dev(self).mmio.ns(); };
    b.pipe_tex_views = true;
    b.color_layout = color_layout, b.color_show = color_show;
    b.color_cpu_begin = color_cpu_begin, b.color_cpu_end = color_cpu_end;
    if (d.chipset == 0xa8) {
        b.color_queue = color_queue;
        b.hw_scanout_pending = [](FbDev* self) { return nv::disp_pending(dev(self)); };
        b.scanout_mailbox = true;
    }
    b.tile_scanout = true; // flips to block-linear buffers, verified on the G86
}

} // namespace fb::nvt
