// Host test of the lines without a geometry stage (core/util/line_vs): random smooth and stippled lines drawn by the
// software pipe as lines, and as the instances of line_vs() / line_fs() it draws as triangles or its own lines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/interp.h"
#include "core/util/line_vs.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_pipe.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

namespace {

namespace S = gpu::shader;
namespace P = gpu::pipe;
namespace U = gpu::core::util;
namespace ip = gpu::shader::interp;
using F = abi::PipeFmt;

int g_fails = 0, g_checks = 0;
void check(bool ok, const char* what, uint32_t a = 0, uint32_t b = 0) {
    ++g_checks;
    if (!ok && g_fails++ < 20) std::printf("FAIL %s (%u, %u)\n", what, a, b);
}

constexpr uint32_t kW = 128, kH = 64;
constexpr uint64_t kVb = 0, kCorner = 0x4000, kIds = 0x4100, kInst = 0x4200, kIb = 0x4400, kColor = 0x10000, kDepth = 0x30000;
constexpr uint64_t kEdge = 0x4800, kVram = 0x50000;

struct Vtx {
    float pos[4], col[4];
};

struct Stats {
    uint32_t scenes = 0, smooth = 0, stipple = 0, both = 0, clipped = 0, pixels = 0, differ = 0, worst = 0, declined = 0, instanced = 0;
    uint32_t counted = 0; // stippled with kLineCountVarying
    uint32_t strips = 0, strips_smooth = 0, strip_loops = 0, strip_restarts = 0; // LineVs::strip_count
    uint32_t indexed = 0, restarts = 0;
    uint32_t gs = 0, gs_clipped = 0, gs_dropped = 0, gs_differ = 0;
    uint32_t gs_smooth = 0, gs_smooth_differ = 0, gs_smooth_worst = 0; // line_gs() quads
    uint32_t pass = 0, pass_smooth = 0, pass_differ = 0, pass_worst = 0; // line_pass_gs() without a geometry shader
    uint32_t adj = 0, adj_smooth = 0, adj_differ = 0, adj_worst = 0;     // the same of lines with adjacency
    uint32_t outline = 0, outline_kind[3] = {}, outline_far = 0, outline_differ = 0, outline_worst = 0; // outline_gs()
    uint32_t outline_polys = 0, outline_edges = 0, outline_stipple = 0, outline_offset = 0, outline_late = 0, outline_slope = 0, outline_gl_order = 0;
};

// VS: position from attribute 0, colour from attribute 1 scaled by a uniform and a branch; FS: the colour, a flat
// second varying added
// ids: the vertex id's low bits add to the colour, the instance id moves the line by 4 pixels and adds to blue
void build(S::Module& vs, S::Module& fs, bool flat, bool ret, bool ids = false) {
    vs.stage = S::Stage::kVertex, fs.stage = S::Stage::kFragment;
    vs.cbuf(0, 1);
    const uint32_t a0 = vs.input(S::Sem::kGeneric, 0), a1 = vs.input(S::Sem::kGeneric, 1);
    const uint32_t pos = vs.output(S::Sem::kPosition), col = vs.output(S::Sem::kGeneric, 0), f = vs.output(S::Sem::kGeneric, 1);
    const uint32_t t = vs.temp(), c = vs.temp();
    vs.emit(S::Op::kMov, S::odst(pos), S::isrc(a0));
    if (ids) {
        const uint32_t vid = vs.input(S::Sem::kVertexId), iid = vs.input(S::Sem::kInstanceId), k = vs.temp();
        vs.emit(S::Op::kAnd, S::rdst(k, 0x1), S::isrc(vid, S::swz_rep(0)), S::msrc(vs.imm_u(7, 7, 7, 7)));
        vs.emit(S::Op::kMov, S::rdst(k, 0x2), S::isrc(iid, S::swz_rep(0)));
        vs.emit(S::Op::kI2F, S::rdst(k, 0x3), S::rsrc(k));
        vs.emit(S::Op::kMul, S::rdst(k, 0x3), S::rsrc(k), S::msrc(vs.imm_f(1.0f / 16, 0.0625f, 0.0f, 0.0f)));
        vs.emit(S::Op::kMul, S::rdst(k, 0x4), S::rsrc(k, S::swz_rep(1)), S::isrc(a0, S::swz_rep(3)));
        vs.emit(S::Op::kAdd, S::odst(pos, 0x1), S::isrc(a0, S::swz_rep(0)), S::rsrc(k, S::swz_rep(2)));
        vs.emit(S::Op::kMov, S::rdst(c, 0x3), S::rsrc(k));
    }
    vs.emit(S::Op::kMul, S::rdst(t), S::isrc(a1), S::csrc(0, 0));
    if (ids) vs.emit(S::Op::kAdd, S::rdst(t, 0x5), S::rsrc(t), S::rsrc(c, S::swz(0, 0, 1, 1)));
    vs.emit(S::Op::kSlt, S::rdst(c, 0x1), S::isrc(a1, S::swz_rep(0)), S::msrc(vs.imm_f(0.5f, 0.5f, 0.5f, 0.5f)));
    // f from a temp array at the index c.x ? 1 : 0, written and read relatively: both runs need arrays and indices of
    // their own
    const uint32_t arr = vs.temp(2), ix = vs.temp();
    vs.array(arr, 2);
    vs.emit(S::Op::kMul, S::rdst(arr), S::isrc(a1, S::swz(2, 0, 1, 3)), S::msrc(vs.imm_f(0.5f, 0.5f, 0.5f, 0.5f)));
    vs.emit(S::Op::kMov, S::rdst(arr + 1), S::isrc(a1, S::swz(2, 0, 1, 3)));
    vs.emit(S::Op::kSel, S::rdst(ix, 0x1), S::rsrc(c, S::swz_rep(0)), S::msrc(vs.imm_f(1.0f, 1.0f, 1.0f, 1.0f)), S::msrc(vs.imm_f(0.0f, 0.0f, 0.0f, 0.0f)));
    vs.emit(S::Op::kF2I, S::rdst(ix, 0x1), S::rsrc(ix, S::swz_rep(0)));
    S::Dst ad = S::rdst(arr);
    S::Src as = S::rsrc(arr);
    ad.rel = as.rel = ix;
    vs.emit(S::Op::kAdd, ad, as, S::msrc(vs.imm_f(0.25f, 0.25f, 0.25f, 0.25f)));
    vs.emit(S::Op::kMov, S::odst(f), as);
    vs.emit(S::Op::kMov, S::odst(col), S::rsrc(t));
    vs.emit(S::Op::kIf, {}, S::rsrc(c, S::swz_rep(0)));
    vs.emit(S::Op::kMul, S::odst(col, 0x7), S::rsrc(t), S::msrc(vs.imm_f(0.5f, 0.5f, 0.5f, 1.0f)));
    if (ret) vs.emit(S::Op::kRet);
    vs.emit(S::Op::kEndIf);
    vs.emit(S::Op::kAdd, S::odst(col, 0x1), S::rsrc(t), S::msrc(vs.imm_f(0.125f, 0.0f, 0.0f, 0.0f)));
    vs.emit(S::Op::kRet);
    const uint32_t ic = fs.input(S::Sem::kGeneric, 0), ifl = fs.input(S::Sem::kGeneric, 1, flat ? S::Interp::kFlat : S::Interp::kSmooth);
    const uint32_t o = fs.output(S::Sem::kColor, 0), u = fs.temp();
    fs.emit(S::Op::kMul, S::rdst(u), S::isrc(ifl), S::msrc(fs.imm_f(0.25f, 0.25f, 0.25f, 0.0f)));
    fs.emit(S::Op::kMad, S::odst(o), S::isrc(ic), S::msrc(fs.imm_f(0.75f, 0.75f, 0.75f, 1.0f)), S::rsrc(u));
}

// A directed scene: the primitive, smooth and stipple, and the clip positions of its vertices
struct Directed {
    abi::PipePrim prim;
    bool smooth, stipple;
    std::vector<std::array<float, 4>> pos;
};

// strips: stippled strips and loops with LineVs::strip_count, all inputs from memory
void scene(std::mt19937& rng, Stats& stats, const Directed* dir = nullptr, bool strips = false) {
    auto rnd = [&](uint32_t n) { return static_cast<uint32_t>(rng() % n); };
    auto unit = [&]() { return static_cast<float>(rng() % 1024) / 1023.0f; };
    std::vector<uint8_t> ref(kVram, 0), got(kVram, 0);
    P::State st;
    st.color[0].mem = {kColor, uint64_t{kW} * kH * 4}, st.color[0].fmt = F::kB8G8R8A8Unorm;
    st.color[0].width = kW, st.color[0].height = kH, st.color[0].pitch = kW * 4, st.ncolor = 1;
    const bool depth = rnd(2);
    if (depth) {
        st.zs.mem = {kDepth, uint64_t{kW} * kH * 4}, st.zs.fmt = F::kZ24UnormS8Uint, st.zs.width = kW, st.zs.height = kH;
        st.zs.pitch = kW * 4;
        st.ds.depth_test = true, st.ds.depth_write = true, st.ds.depth_func = rnd(2) ? abi::PipeCompare::kLess : abi::PipeCompare::kAlways;
    }
    st.vp = {0, 0, static_cast<float>(kW), static_cast<float>(kH), 0.0f, 1.0f};
    // a smaller viewport, or one beyond the target's top left (window positions below 0)
    const uint32_t vk = rnd(6);
    if (vk == 1) st.vp = {static_cast<float>(rnd(16)), static_cast<float>(rnd(16)), static_cast<float>(kW - 32), static_cast<float>(kH - 16), 0.0f, 1.0f};
    if (vk == 2) st.vp.x = -static_cast<float>(1 + rnd(16)), st.vp.y = -static_cast<float>(1 + rnd(16));
    // the quads end at the viewport's edges, the software pipe's smooth lines go on by half the width: both
    // scissored to the viewport
    const uint32_t x0 = st.vp.x > 0.0f ? static_cast<uint32_t>(st.vp.x) : 0u, y0 = st.vp.y > 0.0f ? static_cast<uint32_t>(st.vp.y) : 0u;
    st.scissor_en = vk == 1 || vk == 2;
    st.scissor = {x0, y0, static_cast<uint32_t>(st.vp.x + st.vp.w) - x0, static_cast<uint32_t>(st.vp.y + st.vp.h) - y0};
    st.rs.subpixel_bits = 4;
    st.rs.flags = (rnd(4) == 0 ? abi::kPipeRsFlatFirst : 0u) | (rnd(4) == 0 ? abi::kPipeRsClipHalfZ : 0u) |
                  (rnd(5) == 0 ? abi::kPipeRsDepthClamp : 0u);
    const uint32_t pk = rnd(3);
    const abi::PipePrim prim = strips ? (pk == 2 ? abi::PipePrim::kLineLoop : abi::PipePrim::kLineStrip) : dir ? dir->prim : pk == 0 ? abi::PipePrim::kLines : pk == 1 ? abi::PipePrim::kLineStrip : abi::PipePrim::kLineLoop;
    // smooth (lines, strips, loops), stippled (lines), both (lines)
    const uint32_t kind = prim == abi::PipePrim::kLines ? rnd(3) : 0;
    const bool smooth = strips ? rnd(2) == 0 : dir ? dir->smooth : kind != 1, stipple = strips || (dir ? dir->stipple : kind != 0);
    // the quads' depth is off by up to 2^-7 where their corners snap: segments of a strip that fold back onto each
    // other would decide a depth test by it
    if (smooth && prim != abi::PipePrim::kLines) st.ds.depth_func = abi::PipeCompare::kAlways;
    st.rs.flags |= (smooth ? abi::kPipeRsLineSmooth : 0u) | (stipple ? abi::kPipeRsLineStipple : 0u);
    st.rs.line_width = smooth ? 0.25f + unit() * 6.75f : static_cast<float>(1 + rnd(5));
    st.rs.line_factor = static_cast<uint16_t>(1 + (rnd(2) ? rnd(3) : rnd(256))), st.rs.line_pattern = static_cast<uint16_t>(rng());
    if (rnd(3) == 0) st.rs.line_pattern = 0xf0f0;
    stats.smooth += smooth && !stipple, stats.stipple += stipple && !smooth, stats.both += smooth && stipple;
    P::Blend& b = st.blend[0];
    if (smooth && rnd(3)) {
        b.enable = true, b.src_rgb = b.src_a = abi::PipeBlendFactor::kSrcAlpha;
        b.dst_rgb = b.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    }
    const bool flat = rnd(3) == 0;
    // the ids in the VS, instances, the colour per instance
    const bool ids = !dir && rnd(3) == 0;
    const uint32_t ninst = ids ? rnd(4) : 1, binst = ids ? rnd(3) : 0, divisor = ids && rnd(2) ? 1 + rnd(2) : 0;
    stats.instanced += ninst > 1;
    S::Module vs, fs;
    build(vs, fs, flat, rnd(2), ids);
    const float k[4] = {0.5f + unit() * 0.5f, unit(), unit(), 1.0f};
    st.cb[0][0].cpu = reinterpret_cast<const uint8_t*>(k), st.cb[0][0].bytes = 16;
    st.vs_ir = &vs, st.fs_ir = &fs;

    // Vertices on the 1/16 grid of the viewport, some beyond it and beyond the depth range, w a power of two
    // a loop of two vertices draws the segment twice, depth fighting with itself
    const uint32_t nv = dir ? static_cast<uint32_t>(dir->pos.size()) : (prim == abi::PipePrim::kLineLoop ? 3 : 2) + rnd(12);
    const bool far = rnd(3) == 0;
    std::vector<Vtx> v(nv);
    // a loop of two draws its segment twice, back over itself in depth
    if (dir && nv == 2 && prim == abi::PipePrim::kLineLoop) st.ds.depth_func = abi::PipeCompare::kAlways;
    for (uint32_t i = 0; i < nv; ++i) {
        Vtx& x = v[i];
        const float w = static_cast<float>(1u << rnd(3));
        const float m = far ? 1.6f : 1.0f;
        const float nx = (static_cast<float>(rnd(1025)) / 512.0f - 1.0f) * m, ny = (static_cast<float>(rnd(1025)) / 512.0f - 1.0f) * m;
        const float z = (far ? unit() * 2.4f - 1.2f : unit() * 1.8f - 0.9f);
        x.pos[0] = nx * w, x.pos[1] = ny * w, x.pos[2] = z * w, x.pos[3] = w;
        if (dir) std::memcpy(x.pos, dir->pos[i].data(), sizeof(x.pos));
        for (float& c : x.col) c = unit();
    }
    stats.clipped += far;
    const uint32_t stride = sizeof(Vtx) + 4 * rnd(3);
    for (uint32_t i = 0; i < nv; ++i) std::memcpy(ref.data() + kVb + i * stride, &v[i], sizeof(Vtx));
    std::memcpy(got.data() + kVb, ref.data() + kVb, nv * stride);
    st.vb[0].mem = {kVb, uint64_t{nv} * stride}, st.vb[0].stride = stride;
    st.attrib[0] = {0, 0, F::kR32G32B32A32Float, 0}, st.attrib[1] = {1, 0, F::kR32G32B32A32Float, 16}, st.nattrib = 2;
    // the colour per instance from a buffer of its own
    if (divisor) {
        const uint32_t n = binst + ninst;
        for (uint32_t i = 0; i < n; ++i)
            for (uint32_t c = 0; c < 4; ++c) {
                const float x = unit();
                std::memcpy(ref.data() + kInst + 16 * i + 4 * c, &x, 4), std::memcpy(got.data() + kInst + 16 * i + 4 * c, &x, 4);
            }
        st.vb[1].mem = {kInst, uint64_t{n} * 16}, st.vb[1].stride = 16, st.vb[1].divisor = divisor;
        st.attrib[1] = {1, 1, F::kR32G32B32A32Float, 0};
    }
    // a vertex buffer of the floats 0, 1, 2, ... for the vertex ids
    for (uint32_t i = 0; i < 64; ++i) {
        const float x = static_cast<float>(i);
        std::memcpy(got.data() + kIds + 4 * i, &x, 4);
    }
    P::Draw dr;
    dr.prim = prim, dr.count = nv, dr.instances = ninst, dr.base_instance = binst;
    // some draws start further into the buffer
    if (ids && rnd(2)) dr.first = 1 + rnd(4), dr.count = nv > dr.first ? nv - dr.first : 0;
    // indexed draws: 8, 16 or 32-bit indices from a base vertex, restarted strips, the ends' values read from memory
    const bool indexed = !dir && rnd(3) == 0;
    const uint32_t nb = indexed ? 1u << rnd(3) : 0;
    if (indexed) {
        const uint32_t bv = rnd(std::min(nv, 3u)), ni = (prim == abi::PipePrim::kLineLoop ? 3 : 2) + rnd(14);
        dr.indexed = true, dr.base_vertex = static_cast<int32_t>(bv), dr.first = rnd(3), dr.count = ni;
        st.ib.mem = {kIb, uint64_t{dr.first + ni} * nb}, st.ib.index_bytes = nb;
        st.ib.restart = prim == abi::PipePrim::kLineStrip && rnd(2);
        st.ib.restart_index = nb == 4 && rnd(2) ? 0xffffffffu : nb == 4 ? rnd(nv - bv) : (1u << 8 * nb) - 1;
        for (uint32_t i = 0; i < dr.first + ni; ++i) {
            uint32_t x = rnd(nv - bv);
            if (st.ib.restart && rnd(5) == 0) x = st.ib.restart_index;
            std::memcpy(ref.data() + kIb + i * nb, &x, nb), std::memcpy(got.data() + kIb + i * nb, &x, nb);
        }
        ++stats.indexed, stats.restarts += st.ib.restart;
    }

    P::Clear cl;
    cl.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
    for (float& c : cl.color) c = static_cast<float>(rnd(256)) / 255.0f;
    cl.depth = rnd(2) ? 1.0f : unit();
    check(gpu::sw::sw_pipe_clear(ref.data(), ref.size(), st, cl), "reference clear");
    check(gpu::sw::sw_pipe_clear(got.data(), got.size(), st, cl), "clear");
    // a counter start of m pattern units (kLineCountVarying) is the pattern rotated by m in the reference
    const uint16_t pattern = st.rs.line_pattern;
    const uint32_t m = stipple && !strips && rnd(2) ? 1 + rnd(15) : 0;
    stats.counted += m != 0;
    st.rs.line_pattern = static_cast<uint16_t>((pattern >> m | pattern << (16 - m)) & 0xffff);
    check(gpu::sw::sw_pipe_draw(ref.data(), ref.size(), st, dr), "reference draw");
    st.rs.line_pattern = pattern;

    // The instances: one per segment, the corners from a buffer of 0, 1, 2, 3
    P::State xs = st;
    U::LineVs lo;
    lo.quad = smooth, lo.halfz = st.rs.flags & abi::kPipeRsClipHalfZ, lo.zclip = !(st.rs.flags & abi::kPipeRsDepthClamp);
    lo.subpixel_bits = 4, lo.first = st.rs.flags & abi::kPipeRsFlatFirst, lo.binding = 1;
    // line_vs clips the segments: the quads go without near and far clipping, keeping the coverage past such ends
    lo.zclamped = true;
    lo.flat = flat ? 1u << 2 : 0u; // the VS's third output, generic 1
    lo.same = divisor ? 1u << 1 : 0u; // the second input, generic 1
    const bool pulled = indexed || strips;
    lo.strip_count = strips;
    if (strips) {
        ++stats.strips, stats.strips_smooth += smooth, stats.strip_loops += prim == abi::PipePrim::kLineLoop;
        stats.strip_restarts += indexed && st.ib.restart;
    }
    if (pulled) {
        lo.pull.index_bytes = static_cast<uint8_t>(nb), lo.pull.index_unit = 0, lo.pull.restart = st.ib.restart;
        lo.pull.attribs = divisor ? 1u : 3u, lo.pull.unit[0] = lo.pull.unit[1] = 1;
        lo.pull.fmt[0] = lo.pull.fmt[1] = F::kR32G32B32A32Float;
        // the indices' buffer in whole dwords
        xs.gfx_sbuf[0][0] = {kIb, (st.ib.mem.size + 3) & ~uint64_t{3}}, xs.gfx_sbuf[0][1] = st.vb[0].mem;
    }
    S::Module xvs, xfs;
    uint16_t fb = 0;
    if (!U::line_vs(vs, lo, xvs) || !U::line_fs(fs, smooth, stipple, xfs, &fb, m != 0 || strips)) {
        check(false, "line modules");
        return;
    }
    if (m) { // the count as the vertex stage's first instruction
        const float c = static_cast<float>(m * st.rs.line_factor);
        xvs.emit(S::Op::kMov, S::odst(xvs.output(S::Sem::kGeneric, U::kLineCountVarying), 0x1), S::msrc(xvs.imm_f(c, c, c, c)));
        std::rotate(xvs.code.data(), xvs.code.data() + xvs.code.size() - 1, xvs.code.data() + xvs.code.size());
    }
    check(S::validate(xvs) && S::validate(xfs), "line modules validate");
    std::vector<uint32_t> vpv(U::line_vs_vec4s(lo) * 4);
    uint32_t* vp = vpv.data();
    uint32_t fp[20];
    U::line_vs_params(st.vp, st.rs.line_width, vp);
    if (pulled) {
        vp[8] = 0, vp[9] = static_cast<uint32_t>(dr.base_vertex), vp[10] = st.ib.restart_index, vp[11] = dr.first;
        for (uint32_t j = 0; j < (divisor ? 1u : 2u); ++j) vp[12 + 4 * j] = 16 * j, vp[13 + 4 * j] = stride, vp[14 + 4 * j] = nv - 1;
    }
    U::line_fs_params(st.rs.line_factor, st.rs.line_pattern, st.rs.line_width, fp);
    xs.vs_ir = &xvs, xs.fs_ir = &xfs;
    xs.cb[0][1].cpu = reinterpret_cast<const uint8_t*>(vp), xs.cb[0][1].bytes = vpv.size() * 4;
    xs.cb[P::kStageFs][fb].cpu = reinterpret_cast<const uint8_t*>(fp), xs.cb[P::kStageFs][fb].bytes = sizeof(fp);
    xs.rs.flags &= ~(abi::kPipeRsLineSmooth | abi::kPipeRsLineStipple);
    if (smooth) xs.rs.flags |= abi::kPipeRsDepthClamp;
    const float corners[4] = {0.0f, 1.0f, 2.0f, 3.0f};
    std::memcpy(got.data() + kCorner, corners, sizeof(corners));
    const uint32_t seg = prim == abi::PipePrim::kLines ? 2 : 1, cnt = dr.count;
    const uint32_t nseg = prim == abi::PipePrim::kLines ? cnt / 2 : cnt > 1 ? cnt - 1 : 0;
    // buffers 0 / 1: start / end vertices, 2: corners, 3 / 4: start / end vertex ids, 5: the instance's colour
    auto bind = [&](uint32_t a, uint32_t bv, uint32_t n, uint32_t inst) {
        xs.vb[0].mem = {kVb + uint64_t{a} * stride, uint64_t{nv - a} * stride}, xs.vb[0].stride = seg * stride, xs.vb[0].divisor = 1;
        xs.vb[1].mem = {kVb + uint64_t{bv} * stride, uint64_t{nv - bv} * stride}, xs.vb[1].stride = n > 1 ? seg * stride : 0;
        xs.vb[1].divisor = 1;
        xs.vb[2].mem = {kCorner, sizeof(corners)}, xs.vb[2].stride = 4, xs.vb[2].divisor = 0;
        for (uint32_t e = 0; e < 2; ++e) {
            const uint32_t v0 = e ? bv : a;
            xs.vb[3 + e].mem = {kIds + 4 * uint64_t{v0}, 256 - 4 * uint64_t{v0}}, xs.vb[3 + e].stride = n > 1 ? 4 * seg : 0;
            xs.vb[3 + e].divisor = 1;
        }
        const uint64_t ie = binst + inst / (divisor ? divisor : 1);
        xs.vb[5].mem = {kInst + 16 * ie, 16}, xs.vb[5].stride = 0, xs.vb[5].divisor = 1;
        U::line_vs_params(st.vp, st.rs.line_width, vp, inst);
    };
    xs.attrib[2] = {0 | U::kLineEndLoc, 1, F::kR32G32B32A32Float, 0}, xs.attrib[3] = {1 | U::kLineEndLoc, 1, F::kR32G32B32A32Float, 16};
    xs.attrib[4] = {U::kLineCornerLoc, 2, F::kR32Float, 0};
    xs.attrib[5] = {U::kLineVidLoc, 3, F::kR32Float, 0}, xs.attrib[6] = {U::kLineVidLoc | U::kLineEndLoc, 4, F::kR32Float, 0};
    xs.nattrib = 7;
    if (divisor) xs.attrib[1] = {1, 5, F::kR32G32B32A32Float, 0}, xs.attrib[3] = xs.attrib[6], --xs.nattrib;
    // pulled: the corner, the positions, the instance's colour
    if (pulled) {
        xs.attrib[0] = xs.attrib[4], xs.attrib[2] = xs.attrib[5], xs.attrib[3] = xs.attrib[6], xs.nattrib = 4;
        if (!divisor) xs.attrib[1] = xs.attrib[2], xs.attrib[2] = xs.attrib[3], xs.nattrib = 3;
    }
    xs.ib = {};
    P::Draw xd;
    xd.prim = smooth ? abi::PipePrim::kTriangleStrip : abi::PipePrim::kLines, xd.count = smooth ? 4 : 2;
    const uint32_t f0 = dr.first;
    for (uint32_t i = 0; i < ninst; ++i) {
        xd.instances = nseg;
        bind(f0, f0 + 1, nseg, i);
        if (nseg) check(gpu::sw::sw_pipe_draw(got.data(), got.size(), xs, xd), "instanced draw");
        if (prim == abi::PipePrim::kLineLoop && cnt >= 2) {
            xd.instances = 1;
            bind(f0 + cnt - 1, f0, 1, i);
            check(gpu::sw::sw_pipe_draw(got.data(), got.size(), xs, xd), "closing segment");
        }
    }

    // Colour within 2 (3 for the quads), depth within 2^-7 for them: their corners snap to the 1/16 grid where the reference's
    // stay at 1/256; a few pixels where a pixel's coverage is about 0 or segments of a strip meet in depth
    uint32_t bad = 0, first = ~0u;
    const int ctol = smooth ? 3 : 2;
    for (uint32_t i = 0; i < kW * kH; ++i) {
        bool ok = true;
        for (uint32_t c = 0; c < 4; ++c) {
            const int d = int{got[kColor + 4 * i + c]} - int{ref[kColor + 4 * i + c]};
            ok &= d >= -ctol && d <= ctol;
        }
        if (depth) {
            uint32_t a, e;
            std::memcpy(&a, &got[kDepth + 4 * i], 4), std::memcpy(&e, &ref[kDepth + 4 * i], 4);
            const int64_t dz = int64_t{a & 0xffffff} - int64_t{e & 0xffffff};
            const int64_t tol = smooth ? int64_t{1} << 17 : 64;
            ok &= dz >= -tol && dz <= tol;
        }
        if (!ok && first == ~0u) first = i;
        bad += !ok;
    }
    ++stats.scenes, stats.pixels += kW * kH, stats.differ += bad, stats.worst = std::max(stats.worst, bad);
    check(bad <= 4, "instances match the lines", bad, first);
    if (bad > 4 && g_fails <= 20)
        std::printf("  scene %u: prim %u smooth %u stipple %u indexed %u/%u width %g factor %u pattern 0x%x flat %u flags 0x%x, first (%u, %u)"
                    " got 0x%08x want 0x%08x\n",
                    stats.scenes, static_cast<uint32_t>(prim), smooth, stipple, nb, st.ib.restart, st.rs.line_width, st.rs.line_factor,
                    st.rs.line_pattern, flat, st.rs.flags, first % kW, first / kW,
                    *reinterpret_cast<const uint32_t*>(&got[kColor + 4 * first]),
                    *reinterpret_cast<const uint32_t*>(&ref[kColor + 4 * first]));
}

// What the transforms refuse
void declines() {
    S::Module vs, fs, out;
    vs.stage = S::Stage::kVertex;
    const uint32_t id = vs.input(S::Sem::kPrimitiveId);
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(id));
    U::LineVs o;
    check(!U::line_vs(vs, o, out), "other system values declined");
    // generic inputs at the locations of the ids and the corner
    for (const uint8_t loc : {U::kLineVidLoc, U::kLineCornerLoc}) {
        S::Module g;
        g.stage = S::Stage::kVertex;
        g.emit(S::Op::kMov, S::odst(g.output(S::Sem::kPosition)), S::isrc(g.input(S::Sem::kGeneric, loc)));
        check(!U::line_vs(g, o, out), "inputs at the vertex id and corner locations declined", loc);
    }
    S::Module v2;
    v2.stage = S::Stage::kVertex;
    v2.emit(S::Op::kMov, S::odst(v2.output(S::Sem::kGeneric, 0)), S::isrc(v2.input(S::Sem::kGeneric, 0)));
    check(!U::line_vs(v2, o, out), "no position declined");
    S::Module v3;
    v3.stage = S::Stage::kVertex;
    v3.cbuf(0, 1);
    v3.emit(S::Op::kMov, S::odst(v3.output(S::Sem::kPosition)), S::isrc(v3.input(S::Sem::kGeneric, 0)));
    check(!U::line_vs(v3, o, out), "binding taken declined");
    o.binding = 2;
    check(U::line_vs(v3, o, out) && S::validate(out), "free binding");
    // a return inside a loop of the user's code
    S::Module v4;
    v4.stage = S::Stage::kVertex;
    v4.emit(S::Op::kMov, S::odst(v4.output(S::Sem::kPosition)), S::isrc(v4.input(S::Sem::kGeneric, 0)));
    v4.emit(S::Op::kLoop), v4.emit(S::Op::kRet), v4.emit(S::Op::kEndLoop);
    check(!U::line_vs(v4, o, out), "return in a loop declined");
    fs.stage = S::Stage::kFragment;
    fs.emit(S::Op::kMov, S::odst(fs.output(S::Sem::kColor, 0)), S::isrc(fs.input(S::Sem::kGeneric, U::kLineSegVarying)));
    uint16_t b = 0;
    check(!U::line_fs(fs, true, false, out, &b), "segment varying read declined");
    S::Module fc;
    fc.stage = S::Stage::kFragment;
    fc.emit(S::Op::kMov, S::odst(fc.output(S::Sem::kColor, 0)), S::isrc(fc.input(S::Sem::kGeneric, U::kLineCountVarying)));
    check(!U::line_fs(fc, false, true, out, &b, true), "count varying read declined");
    // a vertex module of position and n inputs, changed by f
    auto vs_of = [](uint32_t n, auto f) {
        S::Module m;
        m.stage = S::Stage::kVertex;
        const uint32_t p = m.output(S::Sem::kPosition);
        for (uint32_t i = 0; i < n; ++i) m.emit(S::Op::kMov, S::odst(p), S::isrc(m.input(S::Sem::kGeneric, static_cast<uint8_t>(i))));
        f(m, p);
        return m;
    };
    U::LineVs lo;
    auto none = [](S::Module&, uint32_t) {};
    check(U::line_vs(vs_of(1, none), lo, out), "plain module");
    check(!U::line_vs(vs_of(1, [](S::Module& m, uint32_t) { m.emit(S::Op::kEmit); }), lo, out), "emit declined");
    check(!U::line_vs(vs_of(1, [](S::Module& m, uint32_t) { m.emit(S::Op::kLdG, S::rdst(m.temp()), S::rsrc(0)); }), lo, out), "memory declined");
    for (S::Sem sem : {S::Sem::kLayer, S::Sem::kViewport, S::Sem::kClipDist, S::Sem::kCullDist})
        check(!U::line_vs(vs_of(1, [sem](S::Module& m, uint32_t) { m.emit(S::Op::kMov, S::odst(m.output(sem), 0x1), S::rsrc(0)); }), lo, out),
              "layer, viewport, clip and cull distance declined", static_cast<uint32_t>(sem));
    check(!U::line_vs(vs_of(1, [](S::Module& m, uint32_t) { m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kGeneric, U::kLineSegVarying)), S::rsrc(0)); }), lo, out),
          "segment varying written declined");
    check(!U::line_vs(vs_of(1, [](S::Module& m, uint32_t) {
              S::Src x = S::isrc(0);
              x.rel = m.temp();
              m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kGeneric, 0)), x);
          }), lo, out), "relative input declined");
    check(!U::line_vs(vs_of(1, [](S::Module& m, uint32_t p) { m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kGeneric, 0)), S::vosrc(0, p)); }), lo, out),
          "output read declined");
    check(!U::line_vs(vs_of(1, [](S::Module& m, uint32_t p) {
              S::Dst d = S::odst(p);
              d.rel = m.temp();
              m.emit(S::Op::kMov, d, S::isrc(0));
          }), lo, out), "relative output declined");
    check(!U::line_vs(vs_of(1, [](S::Module& m, uint32_t) { m.input(S::Sem::kGeneric, U::kLineCornerLoc); }), lo, out), "corner location declined");
    check(!U::line_vs(vs_of(1, [](S::Module& m, uint32_t) { m.stage = S::Stage::kFragment; }), lo, out), "fragment stage declined");
    // both ends' inputs and the corner, the outputs and the segment varying within kMaxIo
    const uint32_t ni = (S::kMaxIo - 1) / 2;
    check(U::line_vs(vs_of(ni, none), lo, out) && !U::line_vs(vs_of(ni + 1, none), lo, out), "inputs up to the limit");
    auto outs = [](uint32_t n) {
        return [n](S::Module& m, uint32_t) {
            for (uint32_t i = 1; i < n; ++i) m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kGeneric, static_cast<uint8_t>(i))), S::rsrc(0));
        };
    };
    check(U::line_vs(vs_of(1, outs(S::kMaxIo - 1)), lo, out) && !U::line_vs(vs_of(1, outs(S::kMaxIo)), lo, out), "outputs up to the limit");
    // widths below 1 are 1
    uint32_t w[8];
    U::line_vs_params(P::Viewport{0, 0, 64, 32, 0, 1}, 0.5f, w);
    float hw;
    std::memcpy(&hw, &w[6], 4);
    check(hw == 0.5f, "line width at least 1");
    uint32_t fw[20];
    U::line_fs_params(0, 0x8001, 0.25f, fw);
    float f[20];
    std::memcpy(f, fw, sizeof(f));
    check(f[0] == 1.0f && f[1] == 0.0f && f[15] == 1.0f && f[16] == 1.0f && f[17] == 1.0f && f[18] == 0.5f, "stipple factor at least 1");
}

// Strips and loops of 0 to 2 vertices; segments passing outside a corner of the view volume, whose clip interval along
// one plane ends before it starts along the other (nothing drawn), and ones that just reach the view through the corner
void directed(std::mt19937& rng, Stats& stats) {
    using P4 = std::array<float, 4>;
    const std::vector<P4> few[] = {{}, {{0.2f, 0.3f, 0.1f, 1.0f}}, {{-0.5f, -0.25f, 0.0f, 1.0f}, {0.75f, 0.5f, 0.25f, 1.0f}}};
    // stippled strips and loops carry the counter on: only of one segment
    auto run = [&](abi::PipePrim prim, const std::vector<P4>& p) {
        const size_t segs = prim == abi::PipePrim::kLines ? 1 : prim == abi::PipePrim::kLineStrip ? p.size() - (p.size() > 0) : p.size() * (p.size() > 1);
        for (uint32_t k = 0; k < 3; ++k)
            if (k == 0 || segs <= 1) {
                const Directed d{prim, k != 1, k != 0, p};
                scene(rng, stats, &d);
            }
    };
    for (const abi::PipePrim prim : {abi::PipePrim::kLines, abi::PipePrim::kLineStrip, abi::PipePrim::kLineLoop})
        for (const std::vector<P4>& p : few) run(prim, p);
    // past the top left corner (x = -w, y = w), its far right one in w = 2, and the near and left planes
    const std::vector<P4> corner[] = {
        {{-1.5f, 0.8f, 0.0f, 1.0f}, {-0.8f, 1.5f, 0.0f, 1.0f}},
        {{-1.5f, 0.53125f, 0.0f, 1.0f}, {-0.53125f, 1.5f, 0.0f, 1.0f}},
        {{2.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 2.0f, 0.0f, 1.0f}, {-2.0f, 0.0625f, 0.0f, 1.0f}, {0.0f, -2.0f, 0.0f, 1.0f}},
        {{3.0f, -1.6f, 0.0f, 2.0f}, {1.6f, -3.0f, 0.0f, 2.0f}},
        {{-1.5f, 0.0f, 0.5f, 1.0f}, {-0.5f, 0.0f, -3.0f, 1.0f}},
        {{-1.5f, 0.4f, 0.0f, 1.0f}, {-0.5f, 1.4f, 0.0f, 1.0f}, {-1.5f, 0.75f, 0.0f, 1.0f}},
    };
    for (const std::vector<P4>& p : corner)
        for (const abi::PipePrim prim : {abi::PipePrim::kLines, abi::PipePrim::kLineStrip, abi::PipePrim::kLineLoop}) run(prim, p);
}

// Quads with near and far clipping: corners past an end on the far plane stay at it, inside the clip range, with the
// end's values; with depth clamp they go one pixel on, at the depth and values of their t (GL 4.6 equation 14.5)
void zcut_corners() {
    namespace I = gpu::shader::interp;
    S::Module vs;
    vs.stage = S::Stage::kVertex;
    const uint32_t a0 = vs.input(S::Sem::kGeneric, 0), a1 = vs.input(S::Sem::kGeneric, 1);
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(a0));
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kGeneric, 0)), S::isrc(a1));
    uint32_t w[8];
    U::line_vs_params(P::Viewport{0, 0, 128, 64, 0, 1}, 2.0f, w);
    // (0, 32) to (128, 32), z from 0 to 2 at w 1: the far plane cuts it at x = 64, colour 0.5 there
    const float pa[4] = {-1, 0, 0, 1}, pb[4] = {1, 0, 2, 1}, ca[4] = {0, 0, 0, 0}, cb[4] = {1, 1, 1, 1};
    for (int clamped = 0; clamped < 2; ++clamped) {
        U::LineVs o;
        o.quad = true, o.zclamped = clamped, o.binding = 1;
        S::Module m;
        I::Program* p = U::line_vs(vs, o, m) ? I::create(m) : nullptr;
        check(p, "line module for the corners");
        if (!p) continue;
        I::Machine mc;
        mc.bind(p);
        mc.set_cbuf(1, reinterpret_cast<const uint8_t*>(w), sizeof(w));
        for (uint32_t i = 0; i < m.inputs.size(); ++i)
            for (uint32_t l = 0; l < 4; ++l)
                for (uint32_t c = 0; c < 4; ++c) {
                    const uint8_t ix = m.inputs[i].index;
                    const float v = ix == U::kLineCornerLoc ? (c ? 0.0f : static_cast<float>(l))
                                    : ix == 0 ? pa[c] : ix == 1 ? ca[c] : ix == (0 | U::kLineEndLoc) ? pb[c] : cb[c];
                    std::memcpy(&mc.in(i)->v[c][l], &v, 4);
                }
        mc.run(0xf, false);
        const uint32_t po = I::find_output(p, S::Sem::kPosition, 0), co = I::find_output(p, S::Sem::kGeneric, 0);
        for (uint32_t l = 1; l < 4; l += 2) {
            float q[4], c;
            for (uint32_t k = 0; k < 4; ++k) std::memcpy(&q[k], &mc.out(po)->v[k][l], 4);
            std::memcpy(&c, &mc.out(co)->v[0][l], 4);
            const float x = (q[0] / q[3] + 1.0f) * 64.0f, z = q[2] / q[3];
            const bool ok = clamped ? x == 65.0f && z > 1.0f && c > 0.5f : x == 64.0f && z <= 1.0f && c == 0.5f;
            check(ok, clamped ? "corner past the far plane with depth clamp" : "corner at the far plane", l, static_cast<uint32_t>(x * 16));
        }
        I::destroy(p);
    }
}

// Memory of the pulls: storage buffer unit u at mem[u]
struct PullMem {
    std::vector<uint8_t> mem[8];
    uint32_t loads = 0;
};

void pull_load(void* user, const ip::MemReq& q) {
    PullMem& pm = *static_cast<PullMem*>(user);
    check(q.op == S::Op::kLdG && q.unit < 8, "only storage buffer loads");
    if (q.op != S::Op::kLdG || q.unit >= 8) return;
    const std::vector<uint8_t>& b = pm.mem[q.unit];
    for (uint32_t l = 0; l < ip::kLanes; ++l) {
        if (!(q.lanes >> l & 1)) continue;
        const uint32_t a = q.src[0]->v[0][l];
        check(a % 4 == 0, "aligned loads", a);
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(q.mask >> c & 1)) continue;
            uint32_t v = 0xdeadbeef;
            if (uint64_t{a} + 4 * c + 4 <= b.size()) std::memcpy(&v, &b[a + 4 * c], 4);
            else check(false, "load within the buffer", a + 4 * c);
            q.dst->v[c][l] = v;
            ++pm.loads;
        }
    }
}

// The pulled attribute of each vertex format against the software pipe's fetch, the index of each end read at
// its position (8, 16 and 32 bits, a base vertex), restart indices rejecting the segment; the PA's lines pass both
// ends' values through unchanged
void pulls(std::mt19937& rng) {
    auto rnd = [&](uint32_t n) { return static_cast<uint32_t>(rng() % n); };
    uint32_t formats = 0;
    for (uint32_t fi = 1; fi < static_cast<uint32_t>(F::kCount); ++fi) {
        const F f = static_cast<F>(fi);
        if (!U::line_pull_format(f)) continue;
        ++formats;
        const P::FmtInfo& inf = P::fmt_info(f);
        for (uint32_t rep = 0; rep < 8; ++rep) {
            S::Module vs, xvs;
            vs.stage = S::Stage::kVertex;
            const uint32_t a0 = vs.input(S::Sem::kGeneric, 0), a1 = vs.input(S::Sem::kGeneric, 1);
            const uint32_t po = vs.output(S::Sem::kPosition), co = vs.output(S::Sem::kGeneric, 0);
            vs.emit(S::Op::kMov, S::odst(po), S::isrc(a0));
            vs.emit(S::Op::kMov, S::odst(co), S::isrc(a1));
            U::LineVs lo;
            lo.binding = 1;
            const uint8_t ib[3] = {1, 2, 4};
            lo.pull.index_bytes = rep ? ib[rnd(3)] : 0;
            lo.pull.index_unit = 2, lo.pull.restart = lo.pull.index_bytes && rnd(2);
            lo.pull.attribs = 2, lo.pull.fmt[1] = f, lo.pull.unit[1] = 5;
            if (!U::line_vs(vs, lo, xvs)) {
                check(false, "pulled line module", fi);
                continue;
            }
            check(S::validate(xvs), "pulled module validates", fi);
            // 9 vertices of random bytes, infinities and NaNs of 16-bit floats among them
            const uint32_t stride = (inf.bytes + 3) / 4 * 4 + 4 * rnd(3), off = 4 * rnd(3), nv = 9;
            PullMem pm;
            pm.mem[5].resize(off + nv * stride + 4);
            for (uint8_t& x : pm.mem[5]) x = static_cast<uint8_t>(rng());
            // 16-bit floats: a quarter subnormal, an eighth infinite or NaN
            if (inf.kind == P::kFloat && inf.bytes / inf.comps == 2)
                for (uint32_t i = 0; i < nv * stride / 2; ++i) {
                    uint8_t& hi = pm.mem[5][off + 2 * i + 1];
                    const uint32_t k = rnd(8);
                    if (k < 2) hi &= 0x83;
                    else if (k == 2) hi |= 0x7c;
                }
            if (inf.kind == P::kFloat && inf.bytes / inf.comps == 4)
                for (uint32_t i = 0; i < nv * stride / 4; ++i) {
                    const float x = static_cast<float>(rnd(2001)) / 1000.0f - 1.0f;
                    std::memcpy(&pm.mem[5][off + 4 * i], &x, 4);
                }
            // indices: the two ends at positions k0 and k1 of a buffer starting `ioff` bytes into its dwords
            const uint32_t nb = lo.pull.index_bytes, k0 = rnd(7), k1 = rnd(7), ioff = nb ? nb * rnd(4 / nb + 1) : 0;
            const int32_t base = static_cast<int32_t>(rnd(3)) - 1;
            const uint32_t restart = nb == 1 ? 0xff : nb == 2 ? 0xffff : rnd(2) ? 0xffffffffu : 3;
            uint32_t idx[8];
            for (uint32_t& x : idx) x = 1 + rnd(8);
            if (lo.pull.restart && rnd(2)) idx[rnd(2) ? k0 : k1] = restart;
            pm.mem[2].assign(ioff + 8 * nb + 4, 0);
            for (uint32_t i = 0; nb && i < 8; ++i) std::memcpy(&pm.mem[2][ioff + i * nb], &idx[i], nb);
            uint32_t cb[(3 + 1) * 4] = {};
            P::Viewport vp{0, 0, 64, 64, 0, 1};
            U::line_vs_params(vp, 1.0f, cb);
            cb[8] = ioff, cb[9] = static_cast<uint32_t>(base), cb[10] = restart, cb[12] = off, cb[13] = stride, cb[14] = nv - 1;
            check(U::line_vs_vec4s(lo) == 4, "constants of a pull");
            ip::Program* pr = ip::create(xvs);
            ip::Machine mach;
            mach.bind(pr);
            mach.set_cbuf(1, reinterpret_cast<const uint8_t*>(cb), sizeof(cb));
            mach.set_mem(pull_load, &pm);
            // lanes 0 and 2 the start (corner 0), 1 and 3 the end; positions of the draw in the id inputs
            const float pos0[4] = {-0.5f, 0.25f, 0.0f, 1.0f}, pos1[4] = {0.5f, -0.25f, 0.0f, 1.0f};
            for (uint32_t i = 0; i < xvs.inputs.size(); ++i) {
                const S::Io& io = xvs.inputs[i];
                for (uint32_t l = 0; l < 4; ++l)
                    for (uint32_t c = 0; c < 4; ++c) {
                        float x = 0.0f;
                        if (io.index == U::kLineCornerLoc) x = static_cast<float>(l & 1);
                        else if (io.index == U::kLineVidLoc) x = static_cast<float>(k0);
                        else if (io.index == (U::kLineVidLoc | U::kLineEndLoc)) x = static_cast<float>(k1);
                        else if (io.index == 0) x = pos0[c];
                        else if (io.index == U::kLineEndLoc) x = pos1[c];
                        else check(false, "inputs of the pulled module", io.index);
                        std::memcpy(&mach.in(i)->v[c][l], &x, 4);
                    }
            }
            mach.run(0xf, false);
            uint32_t pout = ~0u, cout = ~0u;
            for (uint32_t o = 0; o < xvs.outputs.size(); ++o) {
                if (xvs.outputs[o].sem == S::Sem::kPosition) pout = o;
                if (xvs.outputs[o].sem == S::Sem::kGeneric && xvs.outputs[o].index == 0) cout = o;
            }
            const bool rej = lo.pull.restart && (idx[k0] == restart || idx[k1] == restart);
            for (uint32_t l = 0; l < 4; ++l) {
                const uint32_t k = l & 1 ? k1 : k0;
                const uint32_t vtx = std::min(nb ? static_cast<uint32_t>(static_cast<int32_t>(idx[k]) + base) : k, nv - 1);
                uint32_t want[4];
                gpu::sw::fetch_attr(f, &pm.mem[5][off + vtx * stride], want);
                for (uint32_t c = 0; c < 4; ++c) {
                    const uint32_t got = mach.out(cout)->v[c][l];
                    float g, w;
                    std::memcpy(&g, &got, 4), std::memcpy(&w, &want[c], 4);
                    // normalized formats within an ulp: a product with the reciprocal in place of the quotient
                    const bool norm = inf.kind == P::kUnorm || inf.kind == P::kSnorm;
                    check(norm ? std::fabs(g - w) <= 0x1p-22f * std::fabs(w) : got == want[c], "pulled attribute", fi, c);
                }
                float pw;
                std::memcpy(&pw, &mach.out(pout)->v[3][l], 4);
                check(rej ? pw < 0.0f : pw == 1.0f, "restart index rejects", rej);
            }
            ip::destroy(pr);
        }
    }
    check(formats >= 20, "pulled formats", formats);
    // what the pulls refuse: packed formats, 32-bit normalized, other index sizes, locations past the attributes
    S::Module vs, fs;
    build(vs, fs, false, false);
    S::Module out;
    U::LineVs lo;
    lo.binding = 1, lo.pull.attribs = 2;
    for (const F f : {F::kR10G10B10A2Unorm, F::kR11G11B10Float, F::kB5G6R5Unorm, F::kR32G32B32A32Uint})
        lo.pull.fmt[1] = f, check(U::line_vs(vs, lo, out) == (f == F::kR32G32B32A32Uint), "pulled formats declined", static_cast<uint32_t>(f));
    lo.pull.fmt[1] = F::kR8G8B8A8Unorm, lo.pull.index_bytes = 3;
    check(!U::line_vs(vs, lo, out), "3-byte indices declined");
    lo.pull.index_bytes = 2, lo.pull.attribs = 1u << P::kMaxAttribs;
    check(!U::line_vs(vs, lo, out), "pulls past the attributes declined");
}

} // namespace

// Geometry shader strips of line_gs() / line_fs(count) against the software pipe's stippled strips: strips of several
// segments with EndPrim between, vertices past max_vertices, some beyond the view; smooth: the quads of line_gs() and
// line_fs(quad), stippled or not, a flat output from the provoking vertex; pass: the vertex stage's lines, strips and
// loops through line_pass_gs() against the software pipe's lines without a geometry shader
void gs_scene(std::mt19937& rng, Stats& stats, bool smooth = false, bool pass = false, bool adj = false) {
    auto rnd = [&](uint32_t n) { return static_cast<uint32_t>(rng() % n); };
    auto unit = [&]() { return static_cast<float>(rng() % 1024) / 1023.0f; };
    std::vector<uint8_t> ref(kVram, 0), got(kVram, 0);
    P::State st;
    st.color[0].mem = {kColor, uint64_t{kW} * kH * 4}, st.color[0].fmt = F::kB8G8R8A8Unorm;
    st.color[0].width = kW, st.color[0].height = kH, st.color[0].pitch = kW * 4, st.ncolor = 1;
    st.vp = {0, 0, static_cast<float>(kW), static_cast<float>(kH), 0.0f, 1.0f};
    st.rs.subpixel_bits = 4;
    const abi::PipePrim prim = adj    ? (rnd(2) ? abi::PipePrim::kLinesAdj : abi::PipePrim::kLineStripAdj)
                               : pass ? (rnd(3) == 0 ? abi::PipePrim::kLines : rnd(2) ? abi::PipePrim::kLineStrip : abi::PipePrim::kLineLoop)
                                      : abi::PipePrim::kLines;
    const bool stipple = (!smooth || rnd(2)) && (prim == abi::PipePrim::kLines || prim == abi::PipePrim::kLinesAdj);
    st.rs.flags = (stipple ? abi::kPipeRsLineStipple : 0u) | (rnd(4) == 0 ? abi::kPipeRsClipHalfZ : 0u) |
                  (rnd(5) == 0 ? abi::kPipeRsDepthClamp : 0u) | (smooth ? abi::kPipeRsLineSmooth : 0u) |
                  (smooth && rnd(3) == 0 ? abi::kPipeRsFlatFirst : 0u);
    st.rs.line_width = smooth ? 0.25f + unit() * 6.75f : static_cast<float>(1 + rnd(3));
    if (smooth && rnd(3)) {
        P::Blend& b = st.blend[0];
        b.enable = true, b.src_rgb = b.src_a = abi::PipeBlendFactor::kSrcAlpha;
        b.dst_rgb = b.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    }
    st.rs.line_factor = static_cast<uint16_t>(1 + (rnd(2) ? rnd(3) : rnd(256))), st.rs.line_pattern = static_cast<uint16_t>(rng() | 1);
    S::Module vs, gs, fs;
    vs.stage = S::Stage::kVertex, fs.stage = S::Stage::kFragment, gs.stage = S::Stage::kGeometry;
    const uint32_t a0 = vs.input(S::Sem::kGeneric, 0), a1 = vs.input(S::Sem::kGeneric, 1);
    const uint32_t vpos = vs.output(S::Sem::kPosition), vcol = vs.output(S::Sem::kGeneric, 0);
    vs.emit(S::Op::kMov, S::odst(vpos), S::isrc(a0));
    vs.emit(S::Op::kMov, S::odst(vcol), S::isrc(a1));
    if (pass && smooth) vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kGeneric, 1, 0x1)), S::isrc(a1, S::swz_rep(3)));
    const uint32_t fc = fs.input(S::Sem::kGeneric, 0), fo = fs.output(S::Sem::kColor, 0);
    fs.emit(S::Op::kMov, S::odst(fo), S::isrc(fc));
    // smooth: a flat second varying added to red
    if (smooth) {
        const uint32_t ff = fs.input(S::Sem::kGeneric, 1, S::Interp::kFlat, 0x1);
        fs.emit(S::Op::kMad, S::odst(fo, 0x1), S::isrc(ff, S::swz_rep(0)), S::msrc(fs.imm_f(0.25f, 0.25f, 0.25f, 0.25f)), S::isrc(fc, S::swz_rep(0)));
    }
    const bool far = rnd(4) == 0;
    gs.gs_in = S::GsPrim::kLines, gs.gs_out = S::GsPrim::kLines, gs.gs_max_vertices = static_cast<uint16_t>(2 + rnd(7));
    const uint32_t ipos = gs.input(S::Sem::kPosition), icol = gs.input(S::Sem::kGeneric, 0);
    const uint32_t opos = gs.output(S::Sem::kPosition), ocol = gs.output(S::Sem::kGeneric, 0);
    const uint32_t ofl = smooth ? gs.output(S::Sem::kGeneric, 1, 0x1) : 0;
    const uint32_t ne = gs.gs_max_vertices + rnd(3);
    stats.gs_dropped += !pass && ne > gs.gs_max_vertices;
    for (uint32_t e = 0; e < ne; ++e) {
        const float m = far ? 1.0f : 0.25f;
        const float dx = (static_cast<float>(rnd(129)) / 64.0f - 1.0f) * m, dy = (static_cast<float>(rnd(129)) / 64.0f - 1.0f) * m;
        const uint32_t j = rnd(2);
        gs.emit(S::Op::kAdd, S::odst(opos), S::gsrc(j, ipos), S::msrc(gs.imm_f(dx, dy, 0.0f, 0.0f)));
        gs.emit(S::Op::kMul, S::odst(ocol), S::gsrc(j, icol), S::msrc(gs.imm_f(unit(), unit(), unit(), 1.0f)));
        if (smooth) gs.emit(S::Op::kMov, S::odst(ofl, 0x1), S::msrc(gs.imm_f(unit(), 0.0f, 0.0f, 0.0f), S::swz_rep(0)));
        gs.emit(S::Op::kEmit);
        if (rnd(4) == 0) gs.emit(S::Op::kEndPrim);
    }
    gs.emit(S::Op::kRet);
    const uint32_t nv = adj ? 4 * (1 + rnd(2)) : 2 * (1 + rnd(4));
    std::vector<Vtx> v(nv);
    for (Vtx& x : v) {
        const float m = far ? 1.4f : 0.7f;
        x.pos[0] = (static_cast<float>(rnd(1025)) / 512.0f - 1.0f) * m, x.pos[1] = (static_cast<float>(rnd(1025)) / 512.0f - 1.0f) * m;
        x.pos[2] = unit() * 1.6f - 0.8f, x.pos[3] = 1.0f;
        for (float& c : x.col) c = unit();
    }
    stats.gs_clipped += !pass && far;
    std::memcpy(ref.data() + kVb, v.data(), nv * sizeof(Vtx)), std::memcpy(got.data() + kVb, v.data(), nv * sizeof(Vtx));
    st.vb[0].mem = {kVb, uint64_t{nv} * sizeof(Vtx)}, st.vb[0].stride = sizeof(Vtx);
    st.attrib[0] = {0, 0, F::kR32G32B32A32Float, 0}, st.attrib[1] = {1, 0, F::kR32G32B32A32Float, 16}, st.nattrib = 2;
    st.vs_ir = &vs, st.gs_ir = pass ? nullptr : &gs, st.fs_ir = &fs;
    S::Module pgs;
    if (pass && !U::line_pass_gs(vs.outputs, false, pgs, adj)) return check(false, "pass-through module");
    P::Draw dr;
    dr.prim = prim, dr.count = adj ? (prim == abi::PipePrim::kLinesAdj ? 4 * (1 + rnd(nv / 4)) : 4 + rnd(nv - 3)) : pass ? 2 + rnd(nv - 1) : nv;
    P::Clear cl;
    cl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
    check(gpu::sw::sw_pipe_clear(ref.data(), ref.size(), st, cl) && gpu::sw::sw_pipe_clear(got.data(), got.size(), st, cl), "gs clear");
    check(gpu::sw::sw_pipe_draw(ref.data(), ref.size(), st, dr), "gs reference draw");
    U::LineGs lo;
    lo.halfz = st.rs.flags & abi::kPipeRsClipHalfZ, lo.zclip = !(st.rs.flags & abi::kPipeRsDepthClamp), lo.subpixel_bits = 4;
    lo.quad = smooth, lo.zclamped = smooth, lo.flat = smooth ? 1u << 2 : 0u, lo.first = st.rs.flags & abi::kPipeRsFlatFirst;
    S::Module xgs, xfs;
    uint16_t fb = 0;
    if (!U::line_gs(pass ? pgs : gs, lo, xgs) || !U::line_fs(fs, smooth, stipple, xfs, &fb, stipple)) return check(false, "gs line modules");
    check(S::validate(xgs) && S::validate(xfs), "gs line modules validate");
    uint32_t vp[4 * U::kLineVsVec4s], fp[4 * U::kLineFsVec4s];
    U::line_vs_params(st.vp, st.rs.line_width, vp);
    U::line_fs_params(st.rs.line_factor, st.rs.line_pattern, st.rs.line_width, fp);
    P::State xs = st;
    xs.gs_ir = &xgs, xs.fs_ir = &xfs, xs.rs.flags &= ~(abi::kPipeRsLineStipple | abi::kPipeRsLineSmooth);
    if (smooth) xs.rs.flags |= abi::kPipeRsDepthClamp;
    xs.cb[P::kStageGs][0].cpu = reinterpret_cast<const uint8_t*>(vp), xs.cb[P::kStageGs][0].bytes = sizeof(vp);
    xs.cb[P::kStageFs][fb].cpu = reinterpret_cast<const uint8_t*>(fp), xs.cb[P::kStageFs][fb].bytes = sizeof(fp);
    check(gpu::sw::sw_pipe_draw(got.data(), got.size(), xs, dr), "gs draw");
    // quads: colour within 3, a few pixels of coverage about 0 apart (as the line_vs scenes)
    uint32_t bad = 0, first = ~0u;
    for (uint32_t i = 0; i < kW * kH; ++i) {
        bool ok = true;
        for (uint32_t c = 0; c < 4; ++c) {
            const int d = int{got[kColor + 4 * i + c]} - int{ref[kColor + 4 * i + c]};
            ok &= smooth ? d >= -3 && d <= 3 : d == 0;
        }
        if (!ok) bad += 1, first = first == ~0u ? i : first;
    }
    if (adj) ++stats.adj, stats.adj_smooth += smooth, stats.adj_differ += bad, stats.adj_worst = std::max(stats.adj_worst, bad);
    else if (pass) ++stats.pass, stats.pass_smooth += smooth, stats.pass_differ += bad, stats.pass_worst = std::max(stats.pass_worst, bad);
    else if (smooth) ++stats.gs_smooth, stats.gs_smooth_differ += bad, stats.gs_smooth_worst = std::max(stats.gs_smooth_worst, bad);
    else ++stats.gs, stats.gs_differ += bad;
    check(bad <= (smooth ? 4u : 0u), "line_gs strips match", bad, first);
    if (bad > (smooth ? 4u : 0u) && g_fails <= 20)
        std::printf("  gs scene %u smooth %u: width %g factor %u pattern 0x%x flags 0x%x max %u emits %u far %u, first (%u, %u) got 0x%08x want 0x%08x\n",
                    stats.gs + stats.gs_smooth, smooth, st.rs.line_width, st.rs.line_factor, st.rs.line_pattern, st.rs.flags, gs.gs_max_vertices, ne, far,
                    first % kW, first / kW, *reinterpret_cast<const uint32_t*>(&got[kColor + 4 * first]),
                    *reinterpret_cast<const uint32_t*>(&ref[kColor + 4 * first]));
}

// tri_pass_gs() emitting each triangle as C A B: GL's geometry input order of fan and odd strip triangles, where the
// software pipe hands the first vertex convention's provoking vertex first; outline_gs() finds it by position
bool rotated_pass_gs(const gpu::Vec<S::Io>& vs_out, S::Module& m) {
    m = S::Module{};
    m.stage = S::Stage::kGeometry, m.gs_in = S::GsPrim::kTriangles, m.gs_out = S::GsPrim::kTriangles, m.gs_max_vertices = 3;
    std::vector<uint32_t> ins, outs;
    for (const S::Io& io : vs_out) ins.push_back(m.input(io.sem, io.index, io.interp, io.mask)), outs.push_back(m.output(io.sem, io.index, io.mask));
    for (const uint32_t v : {2u, 0u, 1u}) {
        for (uint32_t i = 0; i < ins.size(); ++i) m.emit(S::Op::kMov, S::odst(outs[i], vs_out[i].mask), S::gsrc(v, ins[i]));
        m.emit(S::Op::kEmit);
    }
    m.emit(S::Op::kEndPrim);
    m.emit(S::Op::kRet);
    return !m.failed();
}

// Polygon modes LINE (smooth: quads; aliased: line strips) and POINT through tri_pass_gs() and outline_gs() against the
// software pipe's own polygon modes: lists, strips and fans of triangles in and beyond the view, culling, both windings;
// quads, quad strips and polygons inside it (their clip edges split at the diagonal), edge flags, stipple, offsets;
// first vertex convention strips and fans also in GL's geometry input order (rotated_pass_gs())
void outline_scene(std::mt19937& rng, Stats& stats) {
    auto rnd = [&](uint32_t n) { return static_cast<uint32_t>(rng() % n); };
    auto unit = [&]() { return static_cast<float>(rng() % 1024) / 1023.0f; };
    std::vector<uint8_t> ref(kVram, 0), got(kVram, 0);
    P::State st;
    st.color[0].mem = {kColor, uint64_t{kW} * kH * 4}, st.color[0].fmt = F::kB8G8R8A8Unorm;
    st.color[0].width = kW, st.color[0].height = kH, st.color[0].pitch = kW * 4, st.ncolor = 1;
    st.vp = {0, 0, static_cast<float>(kW), static_cast<float>(kH), 0.0f, 1.0f};
    st.rs.subpixel_bits = 4;
    const uint32_t kind = rnd(3); // 0 smooth lines, 1 aliased lines, 2 points
    const abi::PipePrim prims[6] = {abi::PipePrim::kTriangles, abi::PipePrim::kTriangleStrip, abi::PipePrim::kTriangleFan,
                                    abi::PipePrim::kQuads, abi::PipePrim::kQuadStrip, abi::PipePrim::kPolygon};
    const bool far = rnd(3) == 0;
    const abi::PipePrim prim = prims[far || rnd(2) ? rnd(3) : 3 + rnd(3)];
    const bool polys = prim == abi::PipePrim::kQuads || prim == abi::PipePrim::kQuadStrip || prim == abi::PipePrim::kPolygon;
    const bool lists = prim == abi::PipePrim::kTriangles || prim == abi::PipePrim::kQuads || prim == abi::PipePrim::kPolygon;
    const bool edges = lists && rnd(3) == 0, stipple = kind != 2 && !polys && rnd(3) == 0, offset = rnd(3) == 0;
    const abi::PipePolyMode mode = kind == 2 ? abi::PipePolyMode::kPoint : abi::PipePolyMode::kLine;
    st.rs.poly_front = st.rs.poly_back = mode;
    const abi::PipeCull culls[4] = {abi::PipeCull::kNone, abi::PipeCull::kNone, abi::PipeCull::kFront, abi::PipeCull::kBack};
    st.rs.cull = culls[rnd(4)];
    st.rs.flags = (rnd(2) ? abi::kPipeRsFrontCcw : 0u) | (rnd(4) == 0 ? abi::kPipeRsClipHalfZ : 0u) | (rnd(5) == 0 ? abi::kPipeRsDepthClamp : 0u) |
                  (kind == 0 ? abi::kPipeRsLineSmooth : 0u) | (rnd(3) == 0 ? abi::kPipeRsFlatFirst : 0u) |
                  (stipple ? abi::kPipeRsLineStipple : 0u) | (offset ? abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint : 0u);
    st.rs.line_factor = static_cast<uint16_t>(1 + rnd(3)), st.rs.line_pattern = static_cast<uint16_t>(rng() | 1);
    st.rs.offset_factor = unit() * 4.0f - 2.0f, st.rs.offset_units = unit() * 8.0f - 4.0f;
    st.rs.offset_clamp = rnd(3) == 0 ? unit() * 0.02f - 0.01f : 0.0f;
    if (offset) {
        st.zs.mem = {kDepth, uint64_t{kW} * kH * 4}, st.zs.fmt = F::kZ24UnormS8Uint, st.zs.width = kW, st.zs.height = kH;
        st.zs.pitch = kW * 4;
        st.ds.depth_test = true, st.ds.depth_write = true, st.ds.depth_func = abi::PipeCompare::kAlways;
    }
    st.rs.line_width = kind == 0 ? 0.5f + unit() * 4.0f : static_cast<float>(1 + rnd(2));
    st.rs.point_size = static_cast<float>(1 + rnd(4));
    if (kind == 0 && rnd(2)) {
        P::Blend& b = st.blend[0];
        b.enable = true, b.src_rgb = b.src_a = abi::PipeBlendFactor::kSrcAlpha;
        b.dst_rgb = b.dst_a = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    }
    S::Module vs, fs;
    vs.stage = S::Stage::kVertex, fs.stage = S::Stage::kFragment;
    const uint32_t a0 = vs.input(S::Sem::kGeneric, 0), a1 = vs.input(S::Sem::kGeneric, 1);
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kPosition)), S::isrc(a0));
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kGeneric, 0)), S::isrc(a1));
    vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kGeneric, 1, 0x1)), S::isrc(a1, S::swz_rep(3)));
    const uint32_t fc = fs.input(S::Sem::kGeneric, 0), fo = fs.output(S::Sem::kColor, 0);
    const uint32_t ff = fs.input(S::Sem::kGeneric, 1, S::Interp::kFlat, 0x1);
    fs.emit(S::Op::kMov, S::odst(fo), S::isrc(fc));
    fs.emit(S::Op::kMad, S::odst(fo, 0x1), S::isrc(ff, S::swz_rep(0)), S::msrc(fs.imm_f(0.25f, 0.25f, 0.25f, 0.25f)), S::isrc(fc, S::swz_rep(0)));
    const uint32_t nv = prim == abi::PipePrim::kTriangles ? 3 * (1 + rnd(3)) : prim == abi::PipePrim::kQuads ? 4 * (1 + rnd(2))
                        : prim == abi::PipePrim::kQuadStrip ? 4 + 2 * rnd(3) : 3 + rnd(5);
    std::vector<Vtx> v(nv);
    for (Vtx& x : v) {
        // behind the eye a third of the time: triangles with two such vertices need the guard band
        const float m = far ? 1.6f : 0.8f, w = far && rnd(3) == 0 ? -0.5f + 1.5f * unit() : 1.0f;
        x.pos[0] = (static_cast<float>(rnd(1025)) / 512.0f - 1.0f) * m * w, x.pos[1] = (static_cast<float>(rnd(1025)) / 512.0f - 1.0f) * m * w;
        x.pos[2] = (unit() * (far ? 3.0f : 1.6f) - (far ? 1.5f : 0.8f)) * w, x.pos[3] = w;
        for (float& c : x.col) c = unit();
        if (edges) x.col[3] = rnd(3) ? 1.0f : 0.0f; // the edge flag
    }
    // quads and polygons convex and planar, as GL asks, inside the view (quads on ellipses, quad strips between two rails)
    if (polys) {
        // depth 0.12 to 0.88 keeps them inside the view volume in either depth convention
        const float gx = (unit() - 0.5f) * 0.2f, gy = (unit() - 0.5f) * 0.2f, z0 = 0.35f + unit() * 0.3f;
        const uint32_t per = prim == abi::PipePrim::kQuads ? 4 : nv;
        for (uint32_t b = 0; b < nv; b += per) {
            const float cx = unit() * 0.6f - 0.3f, cy = unit() * 0.6f - 0.3f, rx = 0.2f + unit() * 0.3f, ry = 0.4f + unit() * 0.2f;
            const float step = 6.2831853f / static_cast<float>(per), a0 = unit() * step;
            std::vector<float> ang(per);
            for (uint32_t k = 0; k < per; ++k) ang[k] = a0 + step * (static_cast<float>(k) + (unit() - 0.5f) * 0.5f);
            for (uint32_t k = 0; k < per; ++k) {
                Vtx& x = v[b + k];
                if (prim == abi::PipePrim::kQuadStrip) {
                    const float px = -0.8f + 1.6f * static_cast<float>(k / 2) / static_cast<float>(nv / 2 - 1) + (unit() - 0.5f) * 0.1f;
                    x.pos[0] = px, x.pos[1] = (k & 1 ? 0.5f : -0.5f) + (unit() - 0.5f) * 0.3f;
                } else {
                    x.pos[0] = cx + rx * std::cos(ang[k]), x.pos[1] = cy + ry * std::sin(ang[k]);
                }
                x.pos[2] = z0 + gx * x.pos[0] + gy * x.pos[1], x.pos[3] = 1.0f;
            }
        }
    }
    std::memcpy(ref.data() + kVb, v.data(), nv * sizeof(Vtx)), std::memcpy(got.data() + kVb, v.data(), nv * sizeof(Vtx));
    if (edges) {
        st.edge.on = true, st.edge.mem = {kEdge, nv}, st.edge.stride = 1;
        for (uint32_t i = 0; i < nv; ++i) ref[kEdge + i] = got[kEdge + i] = v[i].col[3] != 0.0f;
    }
    st.vb[0].mem = {kVb, uint64_t{nv} * sizeof(Vtx)}, st.vb[0].stride = sizeof(Vtx);
    st.attrib[0] = {0, 0, F::kR32G32B32A32Float, 0}, st.attrib[1] = {1, 0, F::kR32G32B32A32Float, 16}, st.nattrib = 2;
    st.vs_ir = &vs, st.fs_ir = &fs;
    P::Draw dr;
    dr.prim = prim, dr.count = nv;
    P::Clear cl;
    cl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks | (offset ? abi::kPipeClearDepth : 0u), cl.depth = 1.0f;
    check(gpu::sw::sw_pipe_clear(ref.data(), ref.size(), st, cl) && gpu::sw::sw_pipe_clear(got.data(), got.size(), st, cl), "outline clear");
    check(gpu::sw::sw_pipe_draw(ref.data(), ref.size(), st, dr), "outline reference draw");
    // the outline: flat output 2 (the generic 1 of the pass), first vertex convention of strips and fans by position
    S::Module pgs, ogs, xfs;
    if (!U::tri_pass_gs(vs.outputs, false, pgs)) return check(false, "outline pass module");
    const bool first = st.rs.flags & abi::kPipeRsFlatFirst;
    U::OutlineGs o;
    o.mode = kind == 0 ? U::OutlineMode::kQuads : kind == 1 ? U::OutlineMode::kLines : U::OutlineMode::kPoints;
    o.front = st.rs.cull == abi::PipeCull::kNone || st.rs.cull == abi::PipeCull::kBack;
    o.back = st.rs.cull == abi::PipeCull::kNone || st.rs.cull == abi::PipeCull::kFront;
    o.front_positive = !(st.rs.flags & abi::kPipeRsFrontCcw);
    o.halfz = st.rs.flags & abi::kPipeRsClipHalfZ, o.zclip = !(st.rs.flags & abi::kPipeRsDepthClamp);
    o.flat = 1u << 2, o.subpixel_bits = 4;
    o.provoke = !first ? U::OutlineProvoke::kLast : prim == abi::PipePrim::kTriangles ? U::OutlineProvoke::kFirst : U::OutlineProvoke::kFirstMin;
    o.prim = prim == abi::PipePrim::kQuads ? U::OutlinePrim::kQuads : prim == abi::PipePrim::kQuadStrip ? U::OutlinePrim::kQuadStrip
             : prim == abi::PipePrim::kPolygon ? U::OutlinePrim::kPolygon : U::OutlinePrim::kTriangles;
    o.offset = offset;
    if (edges) vs.emit(S::Op::kMov, S::odst(vs.output(S::Sem::kGeneric, U::kOutlineEdgeVarying, 0x1), 0x1), S::isrc(a1, S::swz_rep(3)));
    // polygons: the first vertex in either convention (GL 4.6 compatibility table 13.2); the software pipe's triangles of
    // strips, fans and quads lead with the provoking vertex in the first one, which positions find as well
    if (prim == abi::PipePrim::kPolygon) o.provoke = rnd(2) ? U::OutlineProvoke::kFirst : U::OutlineProvoke::kFirstMin;
    if (first && prim == abi::PipePrim::kQuads) o.provoke = U::OutlineProvoke::kFirstMin;
    if (polys || (first && prim != abi::PipePrim::kTriangles)) { // positions: inner edges, strips and fans first
        if (first && prim == abi::PipePrim::kTriangleFan) o.provoke = U::OutlineProvoke::kFirstMid;
        if (first && prim == abi::PipePrim::kQuadStrip) o.provoke = U::OutlineProvoke::kFirstMin;
        const uint32_t vid = vs.input(S::Sem::kVertexId, 0, S::Interp::kFlat, 0x1);
        vs.emit(S::Op::kI2F, S::odst(vs.output(S::Sem::kGeneric, U::kOutlinePosVarying, 0x1), 0x1), S::isrc(vid, S::swz_rep(0)));
    }
    const bool gl_order = first && (prim == abi::PipePrim::kTriangleStrip || prim == abi::PipePrim::kTriangleFan) && rnd(2);
    if (gl_order && !rotated_pass_gs(vs.outputs, pgs)) return check(false, "outline rotated pass module");
    if (!gl_order && (edges || polys || first) && !U::tri_pass_gs(vs.outputs, false, pgs)) return check(false, "outline pass module");
    uint16_t fb = 0;
    if (!U::outline_gs(pgs, o, ogs)) return check(false, "outline module");
    if (kind != 2 && !U::line_fs(fs, kind == 0, stipple, xfs, &fb, stipple)) return check(false, "outline fragment module");
    check(S::validate(ogs) && (kind == 2 || S::validate(xfs)), "outline modules validate");
    uint32_t op[4 * U::kOutlineVec4s], fp[4 * U::kLineFsVec4s];
    U::outline_params(st.vp, st.rs.line_width, st.rs, 2.0f / 16777216.0f, nv, op);
    U::line_fs_params(st.rs.line_factor, stipple ? st.rs.line_pattern : 0xffff, st.rs.line_width, fp);
    P::State xs = st;
    xs.gs_ir = &ogs, xs.fs_ir = kind == 2 ? &fs : &xfs, xs.edge.on = false;
    xs.rs.flags &= ~(abi::kPipeRsLineSmooth | abi::kPipeRsLineStipple | abi::kPipeRsOffsetFill | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint);
    xs.rs.poly_front = xs.rs.poly_back = abi::PipePolyMode::kFill, xs.rs.cull = abi::PipeCull::kNone;
    xs.rs.flags |= abi::kPipeRsDepthClamp;
    xs.cb[P::kStageGs][0].cpu = reinterpret_cast<const uint8_t*>(op), xs.cb[P::kStageGs][0].bytes = sizeof(op);
    xs.cb[P::kStageFs][fb].cpu = reinterpret_cast<const uint8_t*>(fp), xs.cb[P::kStageFs][fb].bytes = sizeof(fp);
    check(gpu::sw::sw_pipe_draw(got.data(), got.size(), xs, dr), "outline draw");
    auto win = [&](const Vtx& x) {
        const float z = x.pos[2] / x.pos[3];
        return std::array<double, 3>{(x.pos[0] / x.pos[3] + 1.0) * kW / 2, (x.pos[1] / x.pos[3] + 1.0) * kH / 2,
                                     st.rs.flags & abi::kPipeRsClipHalfZ ? z : z * 0.5 + 0.5};
    };
    // quads and polygons with offset: the software pipe takes the slope of the polygon's largest fan triangle,
    // outline_gs() each triangle's; snapping to the 1/16 grid moves a triangle's slope g by at most
    // 2 delta (|gx| + |gy|) (|d1|1 + |d2|1) / |d1 x d2| (delta 1/32): bounded over all triangles of the corners
    double mtol = 0.0;
    const uint32_t unit_n = prim == abi::PipePrim::kPolygon ? nv : 4, unit_step = prim == abi::PipePrim::kQuadStrip ? 2 : unit_n;
    for (uint32_t b = 0; offset && polys && b + unit_n <= nv; b += unit_step) {
        std::vector<std::array<double, 3>> p(unit_n);
        for (uint32_t k = 0; k < unit_n; ++k) p[k] = win(v[b + k]);
        double best = 0.0, gx = 0.0, gy = 0.0;
        for (uint32_t i = 0; i < unit_n; ++i)
            for (uint32_t j = i + 1; j < unit_n; ++j)
                for (uint32_t k = j + 1; k < unit_n; ++k) {
                    const double ax = p[j][0] - p[i][0], ay = p[j][1] - p[i][1], bx = p[k][0] - p[i][0], by = p[k][1] - p[i][1];
                    const double det = ax * by - bx * ay, z1 = p[j][2] - p[i][2], z2 = p[k][2] - p[i][2];
                    if (std::fabs(det) > std::fabs(best)) best = det, gx = (z1 * by - z2 * ay) / det, gy = (z2 * ax - z1 * bx) / det;
                }
        for (uint32_t i = 0; i < unit_n; ++i)
            for (uint32_t j = i + 1; j < unit_n; ++j)
                for (uint32_t k = j + 1; k < unit_n; ++k) {
                    const double ax = p[j][0] - p[i][0], ay = p[j][1] - p[i][1], bx = p[k][0] - p[i][0], by = p[k][1] - p[i][1];
                    const double det = std::fabs(ax * by - bx * ay);
                    if (det > 0.0)
                        mtol = std::max(mtol, 2.0 * 2.0 / 32.0 * (std::fabs(gx) + std::fabs(gy)) *
                                                  (std::fabs(ax) + std::fabs(ay) + std::fabs(bx) + std::fabs(by)) / det);
                }
    }
    // the last vertex convention splits quads (v0 v1 v3) (v1 v2 v3), which draws v3 v0 ahead of v1 v2: the pixels where
    // edges meet at v3 (quad strips: v2) take the other edge's value. GL leaves the order of a polygon's edges open
    std::vector<std::array<double, 3>> late;
    if (kind != 2 && !first && (prim == abi::PipePrim::kQuads || prim == abi::PipePrim::kQuadStrip))
        for (uint32_t k = prim == abi::PipePrim::kQuads ? 3 : 2; k < nv; k += prim == abi::PipePrim::kQuads ? 4 : 2)
            if (prim == abi::PipePrim::kQuads || k + 1 < nv) late.push_back(win(v[k]));
    const double late_r = 2.0 * st.rs.line_width + 2.0;
    uint32_t bad = 0, firstbad = ~0u;
    for (uint32_t i = 0; i < kW * kH; ++i) {
        bool near_late = false;
        for (const auto& l : late) near_late |= std::hypot(i % kW + 0.5 - l[0], i / kW + 0.5 - l[1]) <= late_r;
        if (near_late) {
            stats.outline_late += 1;
            continue;
        }
        bool ok = true;
        for (uint32_t c = 0; c < 4; ++c) {
            const int d = int{got[kColor + 4 * i + c]} - int{ref[kColor + 4 * i + c]};
            // clipped vertices: outline_gs() weighs the outputs by interpolated barycentrics, the software pipe
            // interpolates each output, which can round 1 apart
            const int tol = kind == 0 ? 3 : far ? 1 : 0;
            ok &= d >= -tol && d <= tol;
        }
        if (offset) {
            uint32_t za, ze;
            std::memcpy(&za, &got[kDepth + 4 * i], 4), std::memcpy(&ze, &ref[kDepth + 4 * i], 4);
            const int64_t dz = int64_t{za & 0xffffff} - int64_t{ze & 0xffffff};
            const int64_t slope = static_cast<int64_t>(std::fabs(st.rs.offset_factor) * mtol * 16777215.0);
            const int64_t tol = (kind == 0 ? int64_t{1} << 17 : 64) + slope;
            stats.outline_slope = std::max(stats.outline_slope, static_cast<uint32_t>(slope));
            ok &= dz >= -tol && dz <= tol;
        }
        if (!ok) bad += 1, firstbad = firstbad == ~0u ? i : firstbad;
    }
    ++stats.outline, stats.outline_kind[kind] += 1, stats.outline_far += far, stats.outline_differ += bad;
    stats.outline_polys += polys, stats.outline_edges += edges, stats.outline_stipple += stipple, stats.outline_offset += offset;
    stats.outline_gl_order += gl_order;
    stats.outline_worst = std::max(stats.outline_worst, bad);
    check(bad <= (kind == 0 ? 4u : 0u), "outline matches", bad, firstbad);
    if (bad > (kind == 0 ? 4u : 0u) && g_fails <= 20)
        std::printf("  outline scene %u kind %u prim %u cull %u flags 0x%x width %g far %u: first (%u, %u) got 0x%08x want 0x%08x depth 0x%06x 0x%06x\n",
                    stats.outline, kind, static_cast<uint32_t>(prim), static_cast<uint32_t>(st.rs.cull), st.rs.flags, st.rs.line_width, far,
                    firstbad % kW, firstbad / kW, *reinterpret_cast<const uint32_t*>(&got[kColor + 4 * firstbad]),
                    *reinterpret_cast<const uint32_t*>(&ref[kColor + 4 * firstbad]), *reinterpret_cast<const uint32_t*>(&got[kDepth + 4 * firstbad]) & 0xffffff,
                    *reinterpret_cast<const uint32_t*>(&ref[kDepth + 4 * firstbad]) & 0xffffff);
}

bool rnd_bit(std::mt19937& rng) { return rng() & 1; }

int main(int argc, char** argv) {
    const uint32_t n = argc > 1 ? static_cast<uint32_t>(std::atoi(argv[1])) : 400;
    std::mt19937 rng(argc > 2 ? static_cast<uint32_t>(std::atoi(argv[2])) : 5);
    Stats st;
    declines();
    zcut_corners();
    pulls(rng);
    for (uint32_t i = 0; i < n; ++i) scene(rng, st);
    directed(rng, st);
    for (uint32_t i = 0; i < n / 2; ++i) gs_scene(rng, st);
    for (uint32_t i = 0; i < n / 2; ++i) gs_scene(rng, st, true);
    Stats ss; // the strip counts apart
    for (uint32_t i = 0; i < n / 2; ++i) scene(rng, ss, nullptr, true);
    for (uint32_t i = 0; i < n / 2; ++i) gs_scene(rng, st, rnd_bit(rng), true);
    for (uint32_t i = 0; i < n / 4; ++i) gs_scene(rng, st, rnd_bit(rng), true, true);
    for (uint32_t i = 0; i < n / 2; ++i) outline_scene(rng, st);
    std::printf("scenes %u (smooth %u, stippled %u, both %u, counted %u, beyond the view %u, instanced %u, indexed %u, restarted %u): %u of %u "
                "pixels apart, at most %u\n",
                st.scenes, st.smooth, st.stipple, st.both, st.counted, st.clipped, st.instanced, st.indexed, st.restarts, st.differ,
                st.pixels, st.worst);
    std::printf("stippled strips %u (smooth %u, loops %u, restarted %u, beyond the view %u, instanced %u): %u pixels apart, at most %u\n",
                ss.strips, ss.strips_smooth, ss.strip_loops, ss.strip_restarts, ss.clipped, ss.instanced, ss.differ, ss.worst);
    std::printf("pass-through strips %u (smooth %u): %u pixels apart, at most %u\n", st.pass, st.pass_smooth, st.pass_differ, st.pass_worst);
    std::printf("pass-through lines with adjacency %u (smooth %u): %u pixels apart, at most %u\n", st.adj, st.adj_smooth, st.adj_differ,
                st.adj_worst);
    std::printf("polygon outlines %u (smooth %u, lines %u, points %u, beyond the view %u, quads and polygons %u, edge flags %u, "
                "stippled %u, offset %u, GL input order %u): %u pixels apart, at most %u; %u pixels at late quad corners skipped, offset slope tolerance "
                "at most %u\n", st.outline,
                st.outline_kind[0], st.outline_kind[1], st.outline_kind[2], st.outline_far, st.outline_polys, st.outline_edges,
                st.outline_stipple, st.outline_offset, st.outline_gl_order, st.outline_differ, st.outline_worst, st.outline_late, st.outline_slope);
    std::printf("geometry shader strips %u, smooth %u (beyond the view %u, vertices dropped %u): %u pixels apart, smooth %u, at most %u\n",
                st.gs, st.gs_smooth, st.gs_clipped, st.gs_dropped, st.gs_differ, st.gs_smooth_differ, st.gs_smooth_worst);
    std::printf("%s: %d checks, %d failed\n", g_fails ? "FAIL" : "PASS", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
