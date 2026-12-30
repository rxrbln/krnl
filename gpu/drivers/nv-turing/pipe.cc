// NVIDIA Turing / Ampere / Ada 3D pipeline (0xC597 / 0xC697 / 0xC797 / 0xC997): 64-bit shader VA, TIC v2, draws
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// 3D classes: TURING_A (0xC597), AMPERE_A (0xC697), AMPERE_B (0xC797), ADA_A (0xC997).
// Uses 64-bit SET_PIPELINE_PROGRAM_ADDRESS_A/B (0x2014 + j*0x40), SPH v4 (128 bytes), and TIC v2.

#include "pipe.h"
#include "core/mem.h"
#include "drivers/nv-common/g80_state.h"

namespace fb::tur {

using abi::PipeFmt;
using nv::ev;
using nv::no;
using nv::gf100::Fb;
using nv::gf100::gpu_va;
using nv::gf100::Layout;
using nv::gf100::Level;
using nv::gf100::overlaps;

namespace {

constexpr uint32_t kHwStage[P::kGfxStages] = {0, 4};
constexpr uint32_t kStagingShift = 18, kStagingSegs = 8;
constexpr uint32_t kLaunchShift = 16, kLaunchSegs = 8;
constexpr uint32_t kCeLine = 1u << 15;

// Turing+ 3D methods (clc597.h / clc697.h / clc797.h / clc997.h)
constexpr uint32_t k3dSetSpaVersion = 0x0310;
constexpr uint32_t k3dSetShaderCacheCtrl = 0x0d94;
constexpr uint32_t k3dVsShader = 0x2040, k3dVsGprs = 0x204c, k3dVsProgAddrA = 0x2054;
constexpr uint32_t k3dFsShader = 0x2140, k3dFsGprs = 0x214c, k3dFsProgAddrA = 0x2154;

void samplecnt(Pb& pb, PipeCtx& c, bool on) {
    if (c.samplecnt == on) return;
    pb.imm(k3d, 0x1514, on ? 1u : 0u);
    c.samplecnt = on;
}

bool report_done(GrRing& g, const QSlot& s, uint32_t& count) { return nv::q_report_done(g, s, count, fence_done); }
bool slot_alloc(GrRing& g, PipeCtx& c, QSlot& s) { return nv::q_slot_alloc(g, c, s, fence_done); }

void tur_tic(const Device& d, const P::Texture& t, uint32_t (&w)[8]) {
    Tic2Desc td;
    td.srgb = nv::g80::tic2_srgb(t.fmt) != 0;
    if (t.target == abi::PipeTexTarget::kBuffer) {
        td.is_buffer = true;
        td.normalized = false;
        td.fmt_word0 = nv::g80::tic_format(nv::gf100::buf_fmt(t.fmt), t.swizzle);
        td.va = gpu_va(d, kVmBase, t.mem);
        td.width = t.width;
        build_tic2(td, w);
        return;
    }
    td.fmt_word0 = nv::g80::tic_format(t);
    const Layout ly = nv::gf100::tex_layout(t);
    using T = abi::PipeTexTarget;
    td.va = gpu_va(d, nv::gf100::bl_base(t.fmt), t.mem) + (ly.l3d ? 0 : uint64_t{t.first_layer} * ly.layer_stride);
    uint32_t depth_field = P::view_layers(t);
    td.normalized = t.target != T::kRect;
    td.is_3d = ly.l3d;
    switch (t.target) {
    case T::k1D: td.tex_type = 0; break;
    case T::k2D: case T::kRect: case T::k2DMS: td.tex_type = 1; break;
    case T::k3D: td.tex_type = 2; break;
    case T::kCube: td.tex_type = 3, depth_field /= 6; break;
    case T::k1DArray: td.tex_type = 4; break;
    case T::k2DArray: case T::k2DMSArray: td.tex_type = 5; break;
    case T::kCubeArray: td.tex_type = 8, depth_field /= 6; break;
    case T::kBuffer: break;
    }
    td.gob_h = static_cast<uint8_t>((ly.tile0 >> 4) & 0xfu);
    td.gob_d = static_cast<uint8_t>((ly.tile0 >> 8) & 0xfu);
    td.width = t.width;
    td.height = t.height;
    td.depth = depth_field;
    td.levels = static_cast<uint8_t>(t.levels);
    td.base_level = static_cast<uint8_t>(t.base_level);
    td.max_level = static_cast<uint8_t>(t.max_level);
    td.ms_mode = static_cast<uint8_t>(nv::gf100::ms_shape(t.samples).mode);
    build_tic2(td, w);
}

void tur_tsc(const P::Sampler& s, const P::Texture& t, uint32_t* w) {
    nv::g80::make_tsc(s, t, w);
    w[0] &= ~(0x3fu << 14);
    w[1] |= (s.cube_faces ? 0u : 2u) << 8;
    if (s.unnormalized) w[1] |= 1u << 25;
}

void cpu_put(Device& d, uint64_t vram, const uint8_t* src, uint64_t n) {
    for (uint64_t i = 0; i < n; i += 4) {
        uint32_t v = 0;
        __builtin_memcpy(&v, src + i, i + 4 <= n ? 4 : n - i);
        *d.cpu32(vram + i) = v;
    }
}
void cpu_get(Device& d, uint64_t vram, uint8_t* dst, uint64_t n) {
    for (uint64_t i = 0; i < n; i += 4) {
        const uint32_t v = *d.cpu32(vram + i);
        __builtin_memcpy(dst + i, &v, i + 4 <= n ? 4 : n - i);
    }
}

bool ce_linear(Device& d, uint64_t dva, uint64_t sva, uint64_t bytes) {
    while (bytes) {
        const uint64_t rows = bytes / kCeLine < kCeLine ? bytes / kCeLine : kCeLine;
        const uint32_t w = rows ? kCeLine : static_cast<uint32_t>(bytes), h = rows ? static_cast<uint32_t>(rows) : 1;
        CeSurf dst, src;
        dst.va = dva, src.va = sva, dst.pitch = src.pitch = w;
        if (!ce_copy(d, dst, src, w, h)) return false;
        const uint64_t n = uint64_t{w} * h;
        dva += n, sva += n, bytes -= n;
    }
    return true;
}

CeSurf bl_surf(Device& d, const P::Texture& t, const Layout& ly, const Level& lv, uint32_t layer, uint32_t x, uint32_t y) {
    CeSurf s;
    s.va = gpu_va(d, nv::gf100::bl_base(t.fmt), t.mem) + lv.off + (ly.l3d ? 0 : uint64_t{layer} * ly.layer_stride);
    s.width = lv.nbx * ly.cpp, s.height = lv.nby, s.depth = ly.l3d ? lv.depth : 1;
    s.bh = static_cast<uint8_t>(lv.tile >> 4 & 0xf), s.bd = static_cast<uint8_t>(lv.tile >> 8 & 0xf);
    s.x = x, s.y = y, s.z = ly.l3d ? layer : 0;
    return s;
}

struct Region {
    Level lv;
    Layout ly;
    uint32_t bx, by, nbx, nby;
};
bool region(const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, Region& r) {
    r.ly = nv::gf100::tex_layout(t, level, &r.lv);
    if (level >= t.levels || r.ly.size > t.mem.size || !w || !h) return false;
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    r.bx = fi.compressed ? x / 4 : x, r.by = fi.compressed ? y / 4 : y;
    r.nbx = fi.compressed ? (w + 3) / 4 : w, r.nby = fi.compressed ? (h + 3) / 4 : h;
    const uint32_t slices = r.ly.l3d ? r.lv.depth : r.ly.layers;
    return layer < slices && uint64_t{r.bx} + r.nbx <= r.lv.nbx && uint64_t{r.by} + r.nby <= r.lv.nby;
}

void note_written(PipeCtx& c, const P::State& st) {
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid() && !c.rt_written.push(st.color[i].mem)) c.rt_written.clear();
    if (st.zs.valid() && !c.rt_written.push(st.zs.mem)) c.rt_written.clear();
}

bool same(const void* a, const void* b, size_t n) { return __builtin_memcmp(a, b, n) == 0; }

void cb_bind(Pb& pb, PipeCtx& c, uint32_t s, uint32_t slot, uint64_t va, uint32_t size) {
    PipeCtx::Slot& sl = c.slot[s][slot];
    if (c.valid && sl.va == va && sl.size == size) return;
    pb.sq(k3d, 0x2380, size, hi(va), lo(va));
    pb.imm(k3d, 0x2410 + kHwStage[s] * 0x20, slot << 4 | 1);
    sl = {va, size};
}

bool cb_source(Device& d, uint32_t s, uint32_t b, const P::CBuf& cb, uint64_t& va, uint32_t& size) {
    PipeCtx& c = ctx(d);
    if (cb.mem.size) return nv::gf100::cb_bo(d, cb, kCbMax, va, size);
    va = c.ucb.va() + (uint64_t{s} * P::kMaxCbufs + b) * kCbMax;
    gpu::Vec<uint32_t>& sh = c.cb_shadow[s][b];
    return nv::gf100::cb_shadow_update(d, cb, kCbMax, sh, !c.valid, size, [&](uint32_t first, uint32_t n) {
        nv::gf100::cb_data(c.gr, k3d, va, size, first * 4, sh.data() + first, n);
    });
}

bool emit_cbufs(Device& d, const P::State& st, const Fb& fb, const Program* const* progs,
                const uint32_t (*handles)[kTurMaxTex], const ImgSlot (*img)[nvf::kSm20MaxImages],
                const uint32_t* nimg) {
    PipeCtx& c = ctx(d);
    for (uint32_t s = 0; s < P::kGfxStages; ++s) {
        const Program* p = progs[s];
        uint32_t aux[kAuxBytes / 4] = {};
        nv::gf100::aux_words(st, fb, aux);
        __builtin_memcpy(aux + kTurTexHandles / 4, handles[s], kTurMaxTex * 4);
        uint32_t n = kTurBufInfo / 4;
        if (p->sbuf_mask || nimg[s]) {
            if (!storage_aux(d, *p, st.gfx_sbuf[s], P::kMaxGfxStorageBufs, img[s], nimg[s], aux)) return false;
            n = storage_aux_words(nimg[s]);
        }
        const uint64_t aux_va = c.aux.va() + s * kAuxBytes;
        if (!c.valid || n > c.aux_shadow_n[s] || __builtin_memcmp(aux, c.aux_shadow[s], n * 4) != 0) {
            nv::gf100::cb_data(c.gr, k3d, aux_va, kAuxBytes, 0, aux, n);
            __builtin_memcpy(c.aux_shadow[s], aux, n * 4);
            c.aux_shadow_n[s] = n;
        }
        {
            Pb pb(c.gr, 8);
            if (!pb.ok()) return no(d, "push buffer");
            cb_bind(pb, c, s, 0, aux_va, kAuxBytes);
        }
        for (uint32_t b = 0; b < P::kMaxCbufs; ++b) {
            if (!(p->cbuf_mask & (1u << b))) continue;
            if (b >= kCbUser) return no(d, "constant buffer slot", b + 1);
            uint64_t va;
            uint32_t size;
            if (!cb_source(d, s, b, st.cb[s][b], va, size)) return false;
            Pb pb(c.gr, 8);
            if (!pb.ok()) return no(d, "push buffer");
            cb_bind(pb, c, s, b + 1, va, size);
        }
    }
    return true;
}

using nv::gf100::kQueryGetSoOffset;
using nv::gf100::kSoWords;
using nv::gf100::SoSetup;

bool so_prepare(Device& d, PipeCtx& c, const P::State& st, const Program& vs, const P::Draw& dr, SoSetup& s) {
    const P::StreamOut& so = st.so;
    s.n = so.nbuf;
    if (!s.n) return true;
    if (dr.prim >= abi::PipePrim::kQuads) return no(d, "stream output primitive", ev(dr.prim));
    for (uint32_t b = 0; b < s.n; ++b) {
        SoSetup::Buf& sb = s.buf[b];
        if (!nv::gf100::so_buffer(d, so, vs.out_words, b, sb)) return false;
        if (!so.append) continue;
        PipeCtx::SoPos* at = nullptr;
        for (PipeCtx::SoPos& p : c.so_pos)
            if (p.va == sb.va) at = &p;
        if (!at) return no(d, "stream output appended to nothing");
        uint32_t off = 0;
        if (!report_done(c.gr, at->q, off) && (!fence_wait(c.gr, fence_emit(c.gr)) || !report_done(c.gr, at->q, off)))
            return no(d, "stream output position");
        sb.offset = off < sb.size ? off : sb.size;
    }
    return true;
}

bool so_finish(Device& d, PipeCtx& c, const SoSetup& s) {
    for (uint32_t b = 0; b < s.n; ++b) {
        const SoSetup::Buf& sb = s.buf[b];
        for (size_t k = c.so_pos.size(); k-- > 0;)
            if (c.so_pos[k].va < sb.va + sb.size && sb.va < c.so_pos[k].va + c.so_pos[k].size) {
                if (!c.qorphans.push(c.so_pos[k].q)) return no(d, "out of memory");
                c.so_pos[k] = c.so_pos.back(), c.so_pos.pop();
            }
        PipeCtx::SoPos p{sb.va, sb.size, {}};
        if (!c.so_pos.reserve(c.so_pos.size() + 1) || !slot_alloc(c.gr, c, p.q)) return no(d, "stream output position");
        (void)c.so_pos.push(p);
    }
    Pb pb(c.gr, 2 + 5 * abi::kPipeMaxStreamBuffers);
    if (!pb.ok()) return no(d, "push buffer");
    pb.imm(k3d, 0x0744, 0);
    for (uint32_t b = 0; b < s.n; ++b)
        for (const PipeCtx::SoPos& p : c.so_pos)
            if (p.va == s.buf[b].va)
                pb.sq(k3d, 0x1b00, hi(kVmBase + p.q.vram), lo(kVmBase + p.q.vram), p.q.seq, kQueryGetSoOffset | b << 5);
    return true;
}

using nv::gf100::kQueryGetCounter;
using nv::gf100::kQueryGetSamples;

bool query_get(GrRing& g, const QSlot& s, uint32_t get) {
    Pb pb(g, 5);
    if (!pb.ok()) return false;
    const uint64_t va = kVmBase + s.vram;
    pb.sq(k3d, 0x1b00, hi(va), lo(va), s.seq, get);
    return true;
}

bool prims_report(Device& d, PipeCtx& c, const P::State& st, QSlot (&pq)[kCounters][2], uint32_t e) {
    return nv::q_prims_report(
        c.gr, c, st, kQueryGetCounter, 1, pq, e, query_get, [](GrRing& g) { return next_seq(g); },
        [&](GrRing&, const char* msg) { return no(d, msg); }, fence_done);
}

P::Query* query_create(FbDev*, abi::PipeQueryType type, uint32_t stream) {
    return nv::q_create(type, stream, nv::gf100::kCounterType, false, false, false);
}

void query_destroy(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    if (!d.pipe) return gpu::destroy(nv::hwq(q));
    PipeCtx& c = ctx(d);
    nv::q_destroy(c.gr, &c, q, &c.cs_inv);
}

bool query_begin(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    return nv::q_begin(
        c.gr, c, q, c.cs_inv, fence_done, [](GrRing&) {}, [](GrRing&, const QSlot&) { return false; },
        [](GrRing& g) {
            Pb pb(g, 2);
            if (!pb.ok()) return false;
            pb.imm(k3d, 0x1530, 1);
            return true;
        },
        [&](GrRing&, const char* msg) { return no(d, msg); });
}

bool query_end(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    return nv::q_end(
        c.gr, c, q, c.cs_inv, fence_done, [](GrRing& g) { return fence_emit(g); }, [](GrRing&) {},
        [](GrRing&, const QSlot&) { return false; },
        [](GrRing& g, PipeCtx& cc, const QSlot& open) {
            Pb pb(g, 7);
            if (!pb.ok()) return false;
            const uint64_t va = kVmBase + open.vram;
            pb.sq(k3d, 0x1b00, hi(va), lo(va), open.seq, kQueryGetSamples);
            samplecnt(pb, cc, false);
            return true;
        });
}

QueryState query_result(FbDev* self, P::Query* q, bool wait, uint64_t& value) {
    PipeCtx& c = ctx(dev(self));
    return nv::q_result(
        c.gr, c, q, wait, value, fence_done, [](GrRing& g) { return fence_emit(g); },
        [](GrRing& g, uint32_t seq) { return fence_wait(g, seq); }, [](GrRing& g) { push_kick(g); });
}

bool pipe_draw(FbDev* self, P::State& st, const P::Draw& dr) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    if (!st.fs && !c.null_fs) {
        gpu::shader::Module m;
        m.stage = gpu::shader::Stage::kFragment;
        m.emit(gpu::shader::Op::kRet);
        if (m.failed() || !(c.null_fs = program_create(d, m))) return no(d, "null fragment program");
    }
    const Program* progs[P::kGfxStages] = {st.vs ? prog(st.vs) : nullptr, st.fs ? prog(st.fs) : c.null_fs};
    if (!progs[0] || !progs[1] || progs[0]->stage != 0 || progs[1]->stage != 1) return no(d, "program pair");
    const gpu::shader::Module* irs[P::kGfxStages] = {st.vs_ir, st.fs ? st.fs_ir : nullptr};
    ImgSlot img[P::kGfxStages][nvf::kSm20MaxImages];
    uint32_t nimg[P::kGfxStages]{};
    for (uint32_t s = 0; s < P::kGfxStages; ++s) {
        if (!progs[s]->img_shell) continue;
        if (!irs[s]) return no(d, "shader IR for images");
        if (!(progs[s] = image_program(d, progs[s], *irs[s], st.gfx_img[s], P::kMaxGfxImages, img[s], nimg[s])))
            return false;
    }
    if (!dr.count) return no(d, "empty draw");
    if (dr.indexed && (!st.ib.index_bytes || st.ib.index_bytes > 4 || st.ib.index_bytes == 3))
        return no(d, "index size", st.ib.index_bytes);

    uint32_t handles[P::kGfxStages][kTurMaxTex]{};
    bool tex_written = false, tex_barrier = c.tex_dirty;
    for (uint32_t s = 0; s < P::kGfxStages; ++s)
        for (uint32_t u = 0; u < kTurMaxTex; ++u) {
            if (!(progs[s]->tex_mask >> u & 1)) continue;
            const P::TexBinding& tb = st.tex[s][u];
            if (!tb.bound()) return no(d, "unbound texture unit", u);
            if (!tex_entry(d, s, u, tb, handles[s][u], tex_written)) return false;
            for (const P::Mem& m : c.rt_written)
                if (overlaps(m, tb.tex.mem)) tex_barrier = true;
        }
    for (uint32_t s = 0; s < P::kGfxStages && !tex_barrier; ++s) {
        for (uint32_t b = 0; b < P::kMaxGfxStorageBufs; ++b)
            if (progs[s]->sbuf_mask >> b & 1)
                for (const P::Mem& m : c.rt_written) tex_barrier |= overlaps(m, st.gfx_sbuf[s][b]);
        for (uint32_t u = 0; u < P::kMaxGfxImages; ++u)
            if ((progs[s]->img_units >> u & 1) && st.gfx_img[s][u].bound())
                for (const P::Mem& m : c.rt_written) tex_barrier |= overlaps(m, st.gfx_img[s][u].tex.mem);
    }

    SoSetup so;
    if (!so_prepare(d, c, st, *progs[0], dr, so)) return false;

    Fb fb;
    {
        Pb pb(c.gr, 8 + nv::gf100::kFbWords);
        if (!pb.ok()) return no(d, "push buffer");
        if (tex_barrier) {
            pb.imm(k3d, 0x0110, 0);
            pb.imm(k3d, 0x1338, 0);
            c.rt_written.clear();
            c.tex_dirty = false;
        }
        if (c.code_dirty || c.mem_dirty) pb.sq(k3d, 0x021c, 0x1011);
        c.code_dirty = false;
        if (!nv::gf100::emit_fb(d, pb, st, fb)) return false;
    }
    {
        Pb pb(c.gr, 210);
        if (!pb.ok()) return no(d, "push buffer");
        const P::State& l = c.last;
        if (!c.valid || !same(&l.vp, &st.vp, sizeof(st.vp)) || l.scissor_en != st.scissor_en ||
            !same(&l.scissor, &st.scissor, sizeof(st.scissor)) || (l.rs.flags ^ st.rs.flags) & abi::kPipeRsClipHalfZ)
            nv::gf100::emit_viewport(pb, st);
        if (!c.valid || !same(&l.rs, &st.rs, sizeof(st.rs))) nv::gf100::emit_raster(pb, st.rs);
        nv::gf100::emit_ms(pb, st, fb.samples);
        if (!c.valid || l.rs.clip_mask != st.rs.clip_mask || c.last_prog[0] != progs[0])
            pb.sq(k3d, 0x1510, st.rs.clip_mask & progs[0]->clip_mask);
        bool ints_same = true;
        for (uint32_t i = 0; i < P::kMaxTargets; ++i)
            ints_same &= nv::gf100::int_target(l.color[i]) == nv::gf100::int_target(st.color[i]);
        if (!c.valid || l.ncolor != st.ncolor || !same(l.blend, st.blend, sizeof(st.blend)) || !ints_same ||
            !same(l.blend_color, st.blend_color, sizeof(st.blend_color)) || (st.blend[0].dual_source() && l.fs != st.fs))
            nv::gf100::emit_blend(pb, st, st.fs && prog(st.fs)->dual_source);
        if (!c.valid || !same(&l.ds, &st.ds, sizeof(st.ds)) || l.zs.fmt != st.zs.fmt || l.zs.valid() != st.zs.valid())
            nv::gf100::emit_ds(pb, st);
        if (!c.valid || c.last_prog[0] != progs[0] || c.last_prog[1] != progs[1]) {
            const Program &vp = *progs[0], &fp = *progs[1];
            const uint64_t vp_va = c.code.va() + vp.off, fp_va = c.code.va() + fp.off;
            // Turing/Ampere/Ada bind shaders by 64-bit VA via SET_PIPELINE_PROGRAM_ADDRESS_A/B
            pb.sq(k3d, k3dVsShader, 0x11);
            pb.sq(k3d, k3dVsGprs, vp.gprs);
            pb.sq(k3d, k3dVsProgAddrA, hi(vp_va), lo(vp_va));
            pb.sq(k3d, k3dFsShader, 0x51);
            pb.sq(k3d, k3dFsGprs, fp.gprs);
            pb.sq(k3d, k3dFsProgAddrA, hi(fp_va), lo(fp_va));
            pb.sq(k3d, 0x0360, 0x20164010, 0x20);
            pb.sq(k3d, 0x196c, fp.writes_depth ? 0x11 : 0);
            pb.sq(k3d, 0x0210, fp.early_z ? 1 : 0);
        }
        if (tex_written) {
            pb.imm(k3d, 0x1334, 0);
            pb.imm(k3d, 0x1330, 0);
        }
    }
    if (!emit_cbufs(d, st, fb, progs, handles, img, nimg)) return false;
    {
        Pb pb(c.gr, nv::gf100::kVertexWords + 24);
        if (!pb.ok()) return no(d, "push buffer");
        if (!nv::gf100::emit_vertex(d, pb, st, progs[0]->input_mask)) return false;
        if (c.mem_dirty) pb.imm(k3d, 0x142c, 0);
        const uint32_t bias = dr.indexed ? static_cast<uint32_t>(dr.base_vertex) : 0;
        if (!c.valid || bias != c.index_bias) {
            pb.sq(k3d, 0x1434, bias);
            pb.sq(k3d, 0x1118, bias);
            c.index_bias = bias;
        }
        pb.sq(k3d, 0x1438, dr.base_instance);
        const uint32_t restart = dr.indexed && st.ib.restart_fits() ? 1u : 0u;
        if (!c.valid || restart != c.restart || (restart && st.ib.restart_index != c.restart_index)) {
            pb.sq(k3d, 0x1644, restart, st.ib.restart_index);
            c.restart = restart, c.restart_index = st.ib.restart_index;
        }
        if (dr.indexed) {
            const uint64_t va = gpu_va(d, kVmBase, st.ib.mem), end = va + st.ib.mem.size - 1;
            pb.sq(k3d, 0x17c8, hi(va), lo(va), hi(end), lo(end), st.ib.index_bytes >> 1);
        }
    }
    c.mem_dirty = false;
    {
        Pb pb(c.gr, 2 + (so.n ? kSoWords : 0));
        if (!pb.ok()) return no(d, "push buffer");
        samplecnt(pb, c, st.count_samples);
        if (so.n) nv::gf100::emit_so(pb, so);
    }
    QSlot pq[kCounters][2]{};
    if (!prims_report(d, c, st, pq, 0)) return false;
    const uint32_t prim = static_cast<uint32_t>(dr.prim);
    constexpr uint32_t kBatch = 4096;
    for (uint32_t done = 0; done < dr.instances;) {
        const uint32_t n = dr.instances - done < kBatch ? dr.instances - done : kBatch;
        Pb pb(c.gr, n * 7 + 4);
        if (!pb.ok()) return false;
        for (uint32_t i = 0; i < n; ++i, ++done) {
            pb.imm(k3d, 0x1618, prim | (done ? 0x04000000u : 0u));
            pb.sq(k3d, dr.indexed ? 0x17dc : 0x0d74, dr.first, dr.count);
            pb.imm(k3d, 0x1614, 0);
        }
    }
    if (!prims_report(d, c, st, pq, 1)) return false;
    if (so.n && !so_finish(d, c, so)) return false;
    note_written(c, st);
    if (progs[0]->stores || progs[1]->stores || so.n) c.mem_dirty = c.tex_dirty = true;
    __builtin_memcpy(&c.last, &st, sizeof(st));
    c.last_prog[0] = progs[0], c.last_prog[1] = progs[1];
    c.valid = c.gr_busy = true;
    return true;
}

bool pipe_clear(FbDev* self, P::State& st, const P::Clear& cl) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    Pb pb(c.gr, 2 + nv::gf100::kFbWords + nv::gf100::kClearWords);
    if (!pb.ok()) return no(d, "push buffer");
    samplecnt(pb, c, false);
    Fb fb;
    if (!nv::gf100::emit_fb(d, pb, st, fb)) return false;
    c.valid = false;
    nv::gf100::emit_clear(pb, st, cl, fb);
    note_written(c, st);
    c.gr_busy = true;
    return true;
}

bool pipe_write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    uint64_t va = kVmBase + d.scanout_vram + dst;
    const auto* src = static_cast<const uint8_t*>(data);
    if (bytes <= kI2mMax) {
        serialize_if_busy(d);
        if (!i2m_write(d, va, src, bytes)) return no(d, "push buffer");
    }
    for (uint32_t done = 0; bytes > kI2mMax && done < bytes;) {
        const uint32_t n = bytes - done < c.staging.seg_bytes() ? bytes - done : static_cast<uint32_t>(c.staging.seg_bytes());
        uint64_t stage;
        if (!c.staging.alloc(c.ce, n, 256, stage)) return no(d, "staging");
        cpu_put(d, stage, src + done, n);
        if (!ce_linear(d, va + done, kVmBase + stage, n)) return no(d, "copy engine");
        done += n;
    }
    c.mem_dirty = c.tex_dirty = true;
    return true;
}

bool pipe_copy(FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes) {
    Device& d = dev(self);
    const uint64_t base = kVmBase + d.scanout_vram;
    if (!ce_linear(d, base + dst, base + src, bytes)) return no(d, "copy engine");
    ctx(d).mem_dirty = ctx(d).tex_dirty = true;
    return true;
}

uint64_t pipe_tex_size(FbDev*, const P::Texture& t) { return nv::gf100::tex_size(t); }

template <class Each>
bool tex_rows(Device& d, const P::Texture& t, const Region& r, uint32_t layer, Each&& each) {
    PipeCtx& c = ctx(d);
    const uint32_t row = r.nbx * r.ly.cpp;
    const uint32_t rows_per = static_cast<uint32_t>(c.staging.seg_bytes()) / row;
    if (!rows_per) return no(d, "texture row larger than the staging segment");
    for (uint32_t done = 0; done < r.nby;) {
        const uint32_t n = r.nby - done < rows_per ? r.nby - done : rows_per;
        const uint32_t lines = n < kCeLine ? n : kCeLine;
        uint64_t stage;
        if (!c.staging.alloc(c.ce, uint64_t{row} * lines, 256, stage)) return no(d, "staging");
        CeSurf lin;
        lin.va = kVmBase + stage, lin.pitch = row;
        const CeSurf bl = bl_surf(d, t, r.ly, r.lv, layer, r.bx * r.ly.cpp, r.by + done);
        if (!each(stage, lin, bl, row, lines, done)) return false;
        done += lines;
    }
    return true;
}

bool ce_rect(Device& d, CeSurf dst, CeSurf src, uint32_t w_bytes, uint32_t h) {
    for (uint32_t x = 0; x < w_bytes; x += kCeLine) {
        const uint32_t n = w_bytes - x < kCeLine ? w_bytes - x : kCeLine;
        CeSurf a = dst, b = src;
        a.x += x, b.x += x;
        if (!ce_copy(d, a, b, n, h)) return false;
    }
    return true;
}

bool pipe_tex_write(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                    uint32_t h, const void* data) {
    Device& d = dev(self);
    Region r;
    if (!region(t, level, layer, x, y, w, h, r)) return false;
    const auto* src = static_cast<const uint8_t*>(data);
    const bool ok = tex_rows(d, t, r, layer, [&](uint64_t stage, const CeSurf& lin, const CeSurf& bl, uint32_t row, uint32_t lines, uint32_t done) {
        cpu_put(d, stage, src + uint64_t{row} * done, uint64_t{row} * lines);
        return ce_rect(d, bl, lin, row, lines) || no(d, "copy engine");
    });
    ctx(d).tex_dirty = true;
    return ok;
}

bool pipe_tex_read(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                   uint32_t h, void* data) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    Region r;
    if (!region(t, level, layer, x, y, w, h, r)) return false;
    auto* dst = static_cast<uint8_t*>(data);
    return tex_rows(d, t, r, layer, [&](uint64_t stage, const CeSurf& lin, const CeSurf& bl, uint32_t row, uint32_t lines, uint32_t done) {
        if (!ce_rect(d, lin, bl, row, lines) || !fence_wait(c.ce, fence_emit(c.ce))) return no(d, "copy engine");
        cpu_get(d, stage, dst + uint64_t{row} * done, uint64_t{row} * lines);
        return true;
    });
}

bool pipe_blit(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
               abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    uint32_t df, sf;
    if (!dr.w || !dr.h || !sr.w || !sr.h) return true;
    if (mirror_x || mirror_y) return no(d, "mirrored blit");
    if (!nv::gf100::blit_fmts(dst.fmt, src.fmt, df, sf)) return no(d, "blit formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    if (dr.w > 16384 || dr.h > 16384) return no(d, "blit size");
    serialize_if_busy(d);
    Pb pb(c.gr, nv::gf100::kBlitWords);
    if (!pb.ok()) return no(d, "push buffer");
    if (!nv::gf100::emit_blit(d, pb, dst, dr, src, sr, filter, df, sf)) return false;
    if (!c.rt_written.push(dst.mem)) c.rt_written.clear();
    c.tex_dirty = c.gr_busy = true;
    return true;
}

bool ms_blit_2d(Device& d, const P::Surface& dst, const P::Surface& src, const nv::gf100::MsBlit& m) {
    PipeCtx& c = ctx(d);
    serialize_if_busy(d);
    Pb pb(c.gr, nv::gf100::kBlitWords);
    if (!pb.ok()) return no(d, "push buffer");
    if (!nv::gf100::emit_ms_blit(d, pb, dst, src, m.df, m.sf, m.x0, m.y0, m.w, m.h, m.ox, m.oy)) return false;
    if (!c.rt_written.push(dst.mem)) c.rt_written.clear();
    c.tex_dirty = c.gr_busy = true;
    return true;
}

Program* blit_vs(Device& d) {
    PipeCtx& c = ctx(d);
    if (c.blit_vs) return c.blit_vs;
    gpu::shader::Module m;
    if (nv::gf100::blit_vs_ir(m)) c.blit_vs = program_create(d, m);
    return c.blit_vs;
}

Program* resolve_fs(Device& d, uint32_t n) {
    Program*& p = ctx(d).resolve_fs[__builtin_ctz(n) - 1];
    if (p) return p;
    gpu::shader::Module m;
    if (nv::gf100::resolve_fs_ir(m, n)) p = program_create(d, m);
    return p;
}

bool ms_resolve(Device& d, const P::Surface& dst, const P::Surface& src, const nv::gf100::MsBlit& mb) {
    Program *vs = blit_vs(d), *fs = resolve_fs(d, src.samples);
    if (!vs || !fs) return no(d, "resolve programs");
    P::State st;
    st.vs = handle(vs), st.fs = handle(fs);
    uint32_t cb[4];
    nv::gf100::resolve_state(dst, src, mb, st, cb);
    P::Draw dr;
    dr.count = 3;
    return pipe_draw(&d.base, st, dr);
}

bool pipe_blit_region(FbDev* self, const P::Surface& dst, const P::Surface& src, const P::Blit& b) {
    Device& d = dev(self);
    if (dst.samples <= 1 && src.samples <= 1) return false;
    nv::gf100::MsBlit m;
    if (!nv::gf100::ms_blit_plan(d, dst, src, b, m)) return false;
    if (m.kind == nv::gf100::MsBlit::kResolve) return ms_resolve(d, dst, src, m);
    return m.kind == nv::gf100::MsBlit::kNothing || ms_blit_2d(d, dst, src, m);
}

void pipe_caps(FbDev*, abi::PipeCaps& c) { nv::gf100::caps(c, kTurMaxTex); }
uint32_t pipe_fmt_caps(FbDev*, PipeFmt f) { return nv::gf100::fmt_caps(f); }

void pipe_hook(Device& d) {
    FbDev& b = d.base;
    b.pipe_caps = pipe_caps;
    b.pipe_fmt_caps = pipe_fmt_caps;
    b.pipe_shader_create = [](FbDev* self, const gpu::shader::Module& ir) { return handle(program_create(dev(self), ir)); };
    b.pipe_shader_destroy = [](FbDev* self, P::Shader* sh) { program_destroy(dev(self), prog(sh)); };
    b.pipe_draw = pipe_draw;
    b.pipe_clear = pipe_clear;
    b.pipe_write = pipe_write;
    b.pipe_copy = pipe_copy;
    b.pipe_blit = pipe_blit;
    b.pipe_blit_region = pipe_blit_region;
    b.pipe_tex_size = pipe_tex_size;
    b.pipe_tex_write = pipe_tex_write;
    b.pipe_tex_read = pipe_tex_read;
    b.pipe_2d_pitch = 128;
    b.pipe_tex_views = true;
    b.pipe_query_create = query_create;
    b.pipe_query_destroy = query_destroy;
    b.pipe_query_begin = query_begin;
    b.pipe_query_end = query_end;
    b.pipe_query_result = query_result;
    b.pipe_dispatch = pipe_dispatch;
}

} // namespace

bool tex_entry(Device& d, uint32_t stage, uint32_t unit, const P::TexBinding& tb, uint32_t& handle, bool& written) {
    PipeCtx& c = ctx(d);
    const P::Texture& t = tb.tex;
    if (t.target == abi::PipeTexTarget::kBuffer && !nv::gf100::buf_tex_ok(d, t))
        return no(d, "buffer texture size, format or alignment");
    uint32_t w[16];
    uint32_t tic[8];
    tur_tic(d, t, tic);
    for (uint32_t i = 0; i < 8; ++i) w[i] = tic[i];
    tur_tsc(tb.samp, t, w + 8);
    nv::TexCache& tc = c.tex[stage][unit];
    const uint16_t owner = static_cast<uint16_t>(stage * P::kMaxUnits + unit + 1);
    const uint32_t idx = nv::tex_cache_update(d, c.txc.vram, 0, kTexEntries, tc, c.tex_seq, c.tex_owner, c.tex_next, owner, w,
                                              written, [&](uint32_t seq) { wait_seq(c.gr, seq); });
    c.tex_seq[idx] = next_seq(c.gr);
    handle = idx | idx << 20;
    return true;
}

void serialize_if_busy(Device& d) {
    PipeCtx& c = ctx(d);
    if (!c.gr_busy) return;
    Pb pb(c.gr, 2);
    if (!pb.ok()) return;
    pb.imm(k3d, 0x0110, 0);
    c.gr_busy = false;
}

void pipe_cs_invocations(Device& d, uint64_t n) {
    if (ctx(d).cs_inv) ctx(d).cs_inv->total += n;
}

void pipe_forget(Device& d, const Program* p) {
    PipeCtx& c = ctx(d);
    if (c.last.vs == handle(const_cast<Program*>(p)) || c.last.fs == handle(const_cast<Program*>(p)) || c.last_prog[0] == p ||
        c.last_prog[1] == p)
        c.valid = false;
}

bool pipe_init(Device& d) {
    if (d.gr.chan < 0 || d.ce_chan < 0) return false;
    void* mem = usr::malloc(sizeof(PipeCtx));
    auto* c = mem ? new (mem) PipeCtx(d, d.chans[static_cast<size_t>(d.gr.chan)], d.chans[static_cast<size_t>(d.ce_chan)]) : nullptr;
    if (!c) return d.fail("pipe: no memory");
    d.pipe = c;
    c->code = d.alloc(d.gpu_heap, kCodeSize + kCodePad, 0x1000);
    c->txc = d.alloc(d.cpu_heap, 0x20000, 0x1000);
    c->runout = d.alloc(d.cpu_heap, 0x100, 0x100);
    c->tls = d.alloc(d.gpu_heap, nv::gf100::tls_bytes(c->tls_thread, 64, d.gr.topo.tpc_total), 0x20000);
    c->vab = d.alloc(d.gpu_heap, 1ull << 20, 0x20000);
    c->aux = d.alloc(d.gpu_heap, kAuxBytes * P::kGfxStages, 0x100);
    c->ucb = d.alloc(d.gpu_heap, uint64_t{kCbMax} * P::kGfxStages * P::kMaxCbufs, 0x100);
    if (!c->code_heap.init(0x100, kCodeSize - 0x100)) return d.fail("pipe: no memory");
    if (!c->code || !c->txc || !c->runout || !c->tls || !c->vab || !c->aux || !c->ucb ||
        !c->staging.init(d, d.cpu_heap, kStagingShift, kStagingSegs) || !c->launch.init(d, d.cpu_heap, kLaunchShift, kLaunchSegs))
        return d.fail("pipe: no vram");
    d.vfill(c->txc);
    d.vfill(c->runout);
    const uint64_t tic = c->txc.va();
    {
        Pb pb(c->gr, nv::gf100::kDefaultsWords + nv::gf100::kFixedDefaultsWords + 24);
        if (!pb.ok()) return d.fail("pipe: push buffer");
        nv::gf100::emit_2d_defaults(pb);
        nv::gf100::emit_3d_defaults(pb, {c->code.va(), c->runout.va(), c->tls.va(), c->tls.size, c->vab.va(), tic, tic + 0x10000, kTexEntries},
                                    true);
        pb.sq(k3d, k3dSetSpaVersion, spa_version(d.chip->sm));
        pb.sq(k3d, k3dSetShaderCacheCtrl, 1); // ICACHE_PREFETCH_ENABLE_TRUE
        nv::gf100::emit_fixed_defaults(pb);
    }
    {
        Pb pb(c->gr, kCpSetupWords);
        if (!pb.ok()) return d.fail("pipe: push buffer");
        emit_cp_setup(d, pb);
    }
    if (!fence_wait(c->gr, fence_emit(c->gr))) return d.fail("pipe: 3d init failed");
    pipe_hook(d);
    return true;
}

} // namespace fb::tur
