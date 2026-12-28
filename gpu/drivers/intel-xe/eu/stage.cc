// Intel shader compiler: thread payloads, interpolation, sampler / data port / URB / render target messages
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Gfx6 follows the elk compiler of current Mesa (elk_lower_logical_sends.cpp, elk_vec4_visitor.cpp, elk_eu_emit.c).
// Payload layouts, message descriptors and payload orders follow Mesa 21.3.9 for verx10 120 and 75: brw_fs.cpp
// (setup_vs_payload, setup_fs_payload_gfx6, assign_*_urb_setup, lower_fb_write_logical_send,
// lower_sampler_logical_send_gfx7, lower_varying_pull_constant_logical_send), brw_fs_visitor.cpp
// (emit_urb_writes, emit_interpolation_setup_gfx6), brw_vec4_visitor.cpp (emit_vertex), brw_fs_nir.cpp (interpolation,
// discard) and brw_eu.h.

#include "drivers/intel-xe/eu/isel.h"

namespace fb::xe::eu::cg {

namespace S = gpu::shader;

namespace {

constexpr uint32_t kMaxPayload = 15; // GRFs of any message

enum Bary : uint32_t { kPerspPixel, kPerspCentroid, kPerspSample, kNonPerspPixel, kNonPerspCentroid, kNonPerspSample };

struct TexShape {
    uint8_t coords, grads;
    bool shadow, array;
};

TexShape shape(S::TexTarget t) {
    switch (t) {
    case S::TexTarget::k1D: case S::TexTarget::kBuffer: return {1, 1, false, false};
    case S::TexTarget::k2D: case S::TexTarget::kRect: return {2, 2, false, false};
    case S::TexTarget::k3D: case S::TexTarget::kCube: return {3, 3, false, false};
    case S::TexTarget::k1DArray: return {2, 1, false, true};
    case S::TexTarget::k2DArray: return {3, 2, false, true};
    case S::TexTarget::kCubeArray: return {4, 3, false, true};
    case S::TexTarget::kShadow1D: return {1, 1, true, false};
    case S::TexTarget::kShadow2D: case S::TexTarget::kShadowRect: return {2, 2, true, false};
    case S::TexTarget::kShadowCube: return {3, 3, true, false};
    case S::TexTarget::kShadow2DArray: return {3, 2, true, true};
    case S::TexTarget::kShadow1DArray: return {2, 1, true, true};
    case S::TexTarget::kShadowCubeArray: return {4, 3, true, true};
    case S::TexTarget::k2DMS: return {2, 2, false, false};
    case S::TexTarget::k2DMSArray: return {3, 2, false, true};
    }
    return {2, 2, false, false};
}

} // namespace

// ------------------------------------------------------------------------------------------- messages

Opnd Isel::payload(uint32_t grfs, bool last) {
    if (grfs > kMaxPayload) fail("message payload too long");
    return vreg(new_v(grfs, last ? RegKind::kLastPayload : RegKind::kPayload), Type::kUD);
}

void Isel::msg_mov(Opnd msg, uint32_t k, Opnd v) {
    msg.r = offset(retype(msg.r, v.r.type), k * g.grf_bytes, g.grf_bytes);
    emit(Op::kMov, msg, v);
}

void Isel::msg_header(Opnd msg, Opnd v) { width(emit(Op::kMov, typed(msg, v.r.type), v), g.verx10 >= 200 ? 16 : 8).i.nomask = true; }

Opnd Isel::send(const Msg& d, Opnd msg, uint32_t mlen, uint32_t rlen, bool header) {
    VInst v;
    v.i.op = Op::kSend, v.i.exec = static_cast<uint8_t>(simd);
    if (!set_msg(v.i, d, mlen, 0, rlen, header, g)) fail(d.err ? d.err : "message length");
    Opnd r;
    if (rlen) r = vreg(new_v(rlen, RegKind::kResponse), Type::kUD);
    else r.r = null_reg();
    v.i.dst = r.r, v.vd = r.v;
    v.i.src[0] = msg.r, v.vs[0] = msg.v, v.i.src[1] = null_reg();
    push(v);
    return r;
}

void Isel::send_data(const Msg& d, Opnd msg, uint32_t mlen, Opnd data, uint32_t ex_mlen) {
    VInst v;
    v.i.op = Op::kSend, v.i.exec = static_cast<uint8_t>(simd);
    if (!set_msg(v.i, d, mlen, ex_mlen, 0, false, g)) fail(d.err ? d.err : "message length");
    v.i.dst = null_reg();
    v.i.src[0] = msg.r, v.vs[0] = msg.v, v.i.src[1] = data.r, v.vs[1] = data.v;
    push(v);
}

Opnd Isel::resp(Opnd r, uint32_t comp, Type t) const {
    r.r = offset(retype(r.r, t), comp * wr * g.grf_bytes, g.grf_bytes);
    return r;
}

// ------------------------------------------------------------------------------------------- constants

const char* Isel::plan_constants() {
    bool driver = false;
    for (const S::Io& io : m.inputs)
        driver |= (m.stage == S::Stage::kVertex && io.sem == S::Sem::kVertexId) ||
                  (m.stage == S::Stage::kFragment && (io.sem == S::Sem::kFragCoord || io.sem == S::Sem::kSamplePos)) || io.sem == S::Sem::kNumGroups;
    for (const S::Inst& in : m.code) driver |= in.op == S::Op::kInterpO;
    Vec<PushRef> cand;
    if (driver) cand.push({kDriverCb, 0});
    for (const S::Image& i : m.images) {
        cand.push({kDriverCb, 1u + i.unit});
        if (const ImageAccess a = image_access(i.unit); a.tiled && a.bytes) cand.push({kDriverCb, kImagePlace + i.unit});
    }
    uint32_t sizes = 0;
    for (const S::StorageBuf& b : m.sbufs) sizes |= g.verx10 < 70 ? 1u << b.binding / 4 : 0;
    for (uint32_t k = 0; k < kMaxBufs / 4; ++k)
        if (sizes >> k & 1) cand.push({kDriverCb, kCsSizes + k});
    uint32_t units = 0;
    for (const S::Inst& i : m.code) units |= buffer_size(i) ? 1u << i.unit / 4 : 0;
    for (uint32_t k = 0; k < kMaxTexUnits / 4; ++k)
        if (units >> k & 1) cand.push({kDriverCb, kTexSizes + k});
    for (const S::Inst& i : m.code)
        for (const S::Src& s : i.src) {
            bool add = s.file == S::File::kConst && s.buf == kDriverCb;
            for (size_t k = 0; add && k < cand.size(); ++k) add = cand[k].binding != s.buf || cand[k].vec4 != s.index;
            if (add) cand.push({s.buf, s.index});
        }
    const size_t fixed = cand.size(); // never pulled
    auto note_pull = [&](uint16_t b) {
        for (uint16_t x : p.pull)
            if (x == b) return;
        p.pull.push(b);
    };
    for (const S::Inst& in : m.code) {
        const uint32_t ns = S::op_info(in.op).srcs;
        for (uint32_t k = 0; k < ns; ++k) {
            const S::Src& s = in.src[k];
            if (s.file != S::File::kConst) continue;
            if (s.rel != S::kNoRel || (s.buf < 32 && o.pull_bufs >> s.buf & 1)) {
                note_pull(s.buf);
                continue;
            }
            bool seen = false;
            for (const PushRef& r : cand) seen |= r.binding == s.buf && r.vec4 == s.index;
            if (!seen) cand.push({s.buf, s.index});
        }
    }
    const size_t max = size_t{o.max_push_regs} * 2 > fixed ? size_t{o.max_push_regs} * 2 : fixed;
    for (size_t k = 0; k < cand.size(); ++k) {
        if (k < max) p.push.push(cand[k]);
        else note_pull(cand[k].binding);
    }
    if (p.push.size() & 1) p.push.push(p.push.back());
    p.push_regs = static_cast<uint32_t>(p.push.size() / 2);
    if (cand.failed() || p.push.failed() || p.pull.failed()) return "out of memory";
    if (p.pull.size() > kMaxPullBufs) return "too many pulled constant buffers";
    return nullptr;
}

// Each lane reads a constant buffer vec4, with 0 outside the declaration. Gfx6 and Haswell use a texel fetch.
// Haswell sets ConvertDC_UC, so untyped reads bypass the L3 cache even when every lane reads the same vec4.
Opnd Isel::pulled_comp(const S::Src& s, uint32_t comp) {
    for (const Pulled& e : pulled)
        if (e.buf == s.buf && e.index == s.index && e.rel == s.rel && e.rel_comp == s.rel_comp) return e.c[comp];
    Pulled e{s.buf, s.index, s.rel, s.rel_comp, {}};
    uint32_t k = 0;
    while (k < p.pull.size() && p.pull[k] != s.buf) ++k;
    uint32_t decl = 0;
    for (const S::ConstBuf& c : m.cbufs)
        if (c.binding == s.buf) decl = c.vec4s;
    if (k == p.pull.size()) {
        fail("constant buffer not planned for pulling");
        return imm(0, Type::kUD);
    }
    Opnd idx;
    if (s.rel == S::kNoRel) {
        idx = imm(s.index, Type::kUD);
    } else {
        idx = vtmp(Type::kUD);
        emit(Op::kAdd, typed(idx, Type::kD), vreg(temp_v(s.rel, s.rel_comp & 3), Type::kD),
             imm(s.index, Type::kD));
    }
    const bool texel = g.verx10 < 70 || g.verx10 == 75;
    const Opnd off = texel ? idx : vtmp(Type::kUD);
    if (!texel && idx.r.is_imm()) emit(Op::kMov, off, imm(idx.r.imm * 16, Type::kUD));
    else if (!texel) emit(Op::kShl, off, idx, imm(4, Type::kUD));
    const Opnd msg = payload(wr);
    msg_mov(msg, 0, off);
    SamplerMsg ld;
    ld.op = Sample::kLd, ld.bti = static_cast<uint8_t>(kBtCbuf + k), ld.simd = static_cast<uint8_t>(simd);
    Opnd r;
    if (g.verx10 >= 200) {
        LscMsg lm;
        lm.op = Lsc::kLoad, lm.sfid = kSfidUgm, lm.addr = LscAddr::kBti, lm.addr_bits = 32;
        lm.size = LscSize::kD32, lm.elems = 4, lm.cache = 0, lm.surface = ld.bti;
        r = send(lsc(lm, g), msg, wr, 4 * wr);
    } else {
        r = send(texel ? eu::sampler(ld, g) : hdc_untyped(false, ld.bti, 4, simd, g), msg, wr, 4 * wr);
    }
    for (uint32_t c = 0; c < 4; ++c) {
        e.c[c] = vtmp(Type::kUD);
        emit(Op::kMov, e.c[c], resp(r, c, Type::kUD));
    }
    if (!idx.r.is_imm()) {
        cmp(kCmGe, idx, imm(decl, Type::kUD));
        for (uint32_t c = 0; c < 4; ++c) pmov(e.c[c], imm(0, Type::kUD));
    } else if (s.index >= decl) {
        for (uint32_t c = 0; c < 4; ++c) emit(Op::kMov, e.c[c], imm(0, Type::kUD));
    }
    if (!pulled.push(e)) fail("out of memory");
    return e.c[comp];
}

// ------------------------------------------------------------------------------------------- inputs

Opnd Isel::input(uint32_t idx, uint32_t comp) { return in[idx * 4 + comp]; }

bool Isel::used_inputs(Vec<uint8_t>& used) const {
    const size_t ni = m.inputs.size();
    if (!used.resize(ni)) return false;
    for (uint8_t& u : used) u = 0;
    for (const S::Inst& x : m.code)
        for (uint32_t k = 0; k < S::op_info(x.op).srcs; ++k)
            if (x.src[k].file == S::File::kInput && x.src[k].index < ni)
                for (uint32_t c = 0; c < 4; ++c) used[x.src[k].index] |= 1u << S::swz_comp(swizzle_read(x, k), c);
    return true;
}

uint32_t Isel::bary_mode(const S::Io& io) const {
    // kPerspPixel, kPerspCentroid, kPerspSample: a sample is the only point its invocation covers
    const uint32_t at = at_sample(io.centroid) ? 2 : io.centroid;
    return (io.interp == S::Interp::kNoPerspective ? kNonPerspPixel : kPerspPixel) + at;
}

Opnd Isel::interpolated(uint32_t input, uint32_t comp, const Opnd* x, const Opnd* y) {
    if (g.verx10 >= 200) {
        // Xe2 setup data packs 5 scalar inputs per GRF, each as {a0, a1-a0, a2-a0}
        const uint32_t idx = 4 * attr_at[input] + comp, at = setup_base + idx / 5, b = idx % 5 * 12;
        auto coef = [&](uint32_t k) { return Opnd{scalar(grf(at, Type::kF, b + 4 * k)), kNoV}; };
        const Opnd t = vtmp(Type::kF), r = vtmp(Type::kF);
        emit(Op::kMad, t, coef(0), y[0], coef(2)); // a0 + y * (a2 - a0)
        emit(Op::kMad, r, t, x[0], coef(1));       // + x * (a1 - a0)
        return typed(r, Type::kUD);
    }
    const uint32_t at = setup_base + 2 * attr_at[input] + comp / 2, b = (comp % 2) * 16;
    auto coef = [&](uint32_t k) { return Opnd{scalar(grf(at, Type::kF, b + 4 * k)), kNoV}; };
    const Opnd t = vtmp(Type::kF), r = vtmp(Type::kF);
    for (uint32_t h = 0; h < wr; ++h) {
        width(emit(Op::kMad, part(t, h), coef(3), y[h], coef(1)), 8, 8 * h);
        width(emit(Op::kMad, part(r, h), part(t, h), x[h], coef(0)), 8, 8 * h);
    }
    return typed(r, Type::kUD);
}

// Words 0 to 15 for the channels of the thread
Opnd Isel::slot_numbers() {
    const Opnd t = vreg(new_v(1), Type::kUW);
    width(emit(Op::kMov, t, Opnd{imm_v(0x76543210), kNoV}), 8).i.nomask = true;
    if (chunks > 1) {
        VInst& v = width(emit(Op::kAdd, part(t, 1), t, imm(8, Type::kUW)), 8);
        v.i.nomask = v.partial = true;
    }
    return t;
}

// Four bits for each subspan from g1.0 on. Before Gfx8 subspans hold consecutive samples, from the pair in g0.0 on
Opnd Isel::sample_id() {
    if (g.verx10 < 80) {
        const Opnd id = vtmp(Type::kUD), first = vtmp(Type::kUD);
        emit(Op::kShr, id, slot_numbers(), imm(2, Type::kUW));
        if (wr > 1 && o.samples <= 4) return id; // a thread has them all
        emit(Op::kAnd, first, Opnd{scalar(grf(0, Type::kUD)), kNoV}, imm((g.verx10 < 70 ? 7u : 3u) << 6, Type::kUD));
        emit(Op::kShr, first, first, imm(5, Type::kUD));
        emit(Op::kOr, id, id, first);
        return id;
    }
    const Opnd w = vtmp(Type::kUW), id = vtmp(Type::kUD);
    width(emit(Op::kShr, w, Opnd{region(grf(1, Type::kUB), 1, 8, 0), kNoV}, Opnd{imm_v(0x44440000), kNoV}), simd).i.nomask = true;
    emit(Op::kAnd, id, w, imm(0xf, Type::kUD));
    return id;
}

// Bytes x, y per channel in sixteenths
void Isel::sample_offsets(Opnd xy[2]) {
    for (uint32_t k = 0; k < 2; ++k) {
        const Opnd i = vtmp(Type::kUD);
        xy[k] = vtmp(Type::kF);
        if (g.verx10 < 80) // a source of two register results spans two registers
            for (uint32_t h = 0; h < wr; ++h) width(emit(Op::kMov, part(i, h), Opnd{region(grf(pos_reg, Type::kUB, 16 * h + k), 16, 8, 2), kNoV}), 8, 8 * h);
        else emit(Op::kMov, i, Opnd{region(grf(pos_reg, Type::kUB, k), 16, 8, 2), kNoV});
        emit(Op::kMov, xy[k], i);
        emit(Op::kMul, xy[k], xy[k], Opnd{imm_f(1.0f / 16.0f), kNoV});
    }
}

// Barycentrics for interpolate() without a pixel interpolator, and of the centroid before Gfx8. i/w, j/w and 1/w are linear
// in the window.
void Isel::bary_at(const S::Inst& x, bool np, Opnd xy[2]) {
    const uint32_t mode = (np ? kNonPerspPixel : kPerspPixel) + (at_sample(x.op == S::Op::kInterpC) ? 2 : 0);
    const auto load = [&](uint32_t k, uint32_t from, Opnd to) {
        for (uint32_t h = 0; h < wr; ++h) width(emit(Op::kMov, part(to, h), phys(bary_reg[from] + 2 * h + k, Type::kF)), 8, 8 * h);
    };
    if (x.op == S::Op::kInterpC) {
        for (uint32_t k = 0; k < 2; ++k) {
            load(k, mode, xy[k] = vtmp(Type::kF));
            if (p.per_sample) continue; // a covered sample is in the primitive
            const size_t at = code.size();
            load(k, mode + 1, xy[k]);
            for (size_t i = at; i < code.size(); ++i) code[i].i.pred = kPredNormal, code[i].i.flag = live_flag, code[i].partial = true;
        }
        return;
    }
    // The values of the payload and their slopes, for all pixels of a quad whatever the flow
    const size_t quads = code.size();
    Opnd v[3], slope[3][2];
    const uint32_t n = np ? 2 : 3;
    if (!np) math(kMathInv, v[2] = vtmp(Type::kF), phys(src_w_reg, Type::kF));
    for (uint32_t k = 0; k < 2; ++k) {
        load(k, mode, v[k] = vtmp(Type::kF));
        if (!np) emit(Op::kMul, v[k], v[k], v[2]);
    }
    for (uint32_t k = 0; k < n; ++k)
        for (uint32_t a = 0; a < 2; ++a) quad_diff(slope[k][a] = vtmp(Type::kF), v[k], a ? 0x44 : 0xa0, a ? 0xee : 0xf5, false);
    for (size_t i = quads; i < code.size(); ++i) code[i].i.nomask = true;
    Opnd d[2], from[2]; // from the position of the barycentrics to the one asked for
    if (p.at_sample) sample_offsets(from);
    if (x.op == S::Op::kInterpS) {
        const Opnd sel = fetch(x.src[1], 0, Type::kUD, true);
        for (uint32_t k = 0; k < 2; ++k) {
            d[k] = vtmp(Type::kF);
            if (sel.r.is_imm()) {
                emit(Op::kMov, d[k], Opnd{imm_f(o.sample_pos[sel.r.imm & (o.samples - 1)][k]), kNoV});
                continue;
            }
            const Opnd num = vtmp(Type::kUD);
            emit(Op::kAnd, num, sel, imm(o.samples - 1, Type::kUD));
            emit(Op::kMov, d[k], Opnd{imm_f(o.sample_pos[0][k]), kNoV});
            for (uint32_t s = 1; s < o.samples; ++s) {
                cmp(kCmZ, num, imm(s, Type::kUD));
                pmov(d[k], Opnd{imm_f(o.sample_pos[s][k]), kNoV});
            }
        }
    } else {
        for (uint32_t k = 0; k < 2; ++k) {
            Opnd at = fetch(x.src[1], k, Type::kF, true);
            if (at.r.is_imm()) at = materialize(at);
            d[k] = vtmp(Type::kF);
            if (k) emit(Op::kMul, d[k], at, push_const(0, 0, Type::kF)); // turned around the pixel centre with the rows
            else emit(Op::kMov, d[k], at);
        }
    }
    const bool corner = x.op == S::Op::kInterpS; // sample positions count from the pixel's corner, offsets from its centre
    for (uint32_t k = 0; k < 2; ++k) {
        if (p.at_sample) {
            from[k].r.neg = !from[k].r.neg;
            emit(Op::kAdd, d[k], d[k], from[k]);
        }
        if (corner != p.at_sample) emit(Op::kAdd, d[k], d[k], Opnd{imm_f(corner ? -0.5f : 0.5f), kNoV});
    }
    for (uint32_t k = 0; k < n; ++k)
        for (uint32_t a = 0; a < 2; ++a) {
            const Opnd r = vtmp(Type::kF);
            emit(Op::kMad, r, v[k], slope[k][a], d[a]);
            v[k] = r;
        }
    if (!np) math(kMathInv, v[2], v[2]);
    for (uint32_t k = 0; k < 2; ++k) {
        xy[k] = np ? v[k] : vtmp(Type::kF);
        if (!np) emit(Op::kMul, xy[k], v[k], v[2]);
    }
}

// Attributes at the centroid, a sample or an offset, with barycentrics of the pixel interpolator
void Isel::interpolate(const S::Inst& x) {
    const S::Src& s = x.src[0];
    const S::Io& io = m.inputs[s.index];
    const bool flat = p.fs_inputs[attr_at[s.index]].flat, np = io.interp == S::Interp::kNoPerspective;
    const bool by_sample = x.op == S::Op::kInterpS;
    p.sample_table |= by_sample && !flat;
    const bool own = flat || (by_sample && o.samples <= 1); // the value of the input register
    Opnd bx[2], by[2];
    if (own) {
        // nothing to ask for
    } else if (g.verx10 < 70 || (g.verx10 < 80 && x.op == S::Op::kInterpC)) {
        Opnd xy[2];
        bary_at(x, np, xy);
        for (uint32_t h = 0; h < wr; ++h) bx[h] = part(xy[0], h), by[h] = part(xy[1], h);
    } else if (x.op == S::Op::kInterpC) {
        const uint32_t r = bary_reg[np ? kNonPerspCentroid : kPerspCentroid];
        for (uint32_t h = 0; h < wr; ++h) bx[h] = phys(r + 2 * h, Type::kF), by[h] = phys(r + 2 * h + 1, Type::kF);
    } else {
        p.pulls_bary = true;
        auto nibble = [&](uint32_t n, uint32_t k) { return static_cast<uint32_t>(static_cast<int32_t>(o.sample_pos[n][k] * 16.0f)) & 15; };
        const uint32_t last = o.samples - 1;
        Opnd r;
        const Opnd sel = by_sample ? fetch(x.src[1], 0, Type::kUD, true) : Opnd{};
        if (by_sample && sel.r.is_imm()) {
            const uint32_t n = sel.r.imm & last;
            const Opnd msg = payload(1);
            msg_header(msg, phys(0, Type::kUD));
            r = send(pixel_interp(Interp::kSharedOffset, (nibble(n, 0) ^ 8) | (nibble(n, 1) ^ 8) << 4, np, false, simd, 0, g), msg, 1, 2 * wr);
        } else {
            Opnd at[2];
            if (by_sample) { // sixteenths from the centre out of a table in immediates
                const Opnd sh = vtmp(Type::kUD);
                emit(Op::kAnd, sh, sel, imm(last & 7, Type::kUD));
                emit(Op::kShl, sh, sh, imm(2, Type::kUD));
                for (uint32_t k = 0; k < 2; ++k) {
                    uint32_t tab[2] = {};
                    for (uint32_t n = 0; n <= last; ++n) tab[n >> 3] |= nibble(n, k) << (n & 7) * 4;
                    const Opnd t = vtmp(Type::kUD);
                    emit(Op::kMov, t, imm(tab[0], Type::kUD));
                    if (last > 7) {
                        const Opnd high = vtmp(Type::kUD);
                        emit(Op::kAnd, high, sel, imm(8, Type::kUD));
                        cmp(kCmNz, high, imm(0, Type::kUD));
                        pmov(t, imm(tab[1], Type::kUD));
                    }
                    emit(Op::kShr, t, t, sh);
                    emit(Op::kAnd, t, t, imm(15, Type::kUD));
                    at[k] = vtmp(Type::kD);
                    emit(Op::kAdd, at[k], typed(t, Type::kD), imm(static_cast<uint32_t>(-8), Type::kD));
                }
            } else {
                for (uint32_t k = 0; k < 2; ++k) {
                    Opnd v = fetch(x.src[1], k, Type::kF, true);
                    const Opnd f = vtmp(Type::kF);
                    if (v.r.is_imm()) v = materialize(v);
                    emit(Op::kMul, f, v, Opnd{imm_f(16.0f), kNoV});
                    if (k) emit(Op::kMul, f, f, push_const(0, 0, Type::kF));
                    emit(Op::kSel, f, f, Opnd{imm_f(7.0f), kNoV}).i.cmod = kCmL;
                    emit(Op::kSel, f, f, Opnd{imm_f(-8.0f), kNoV}).i.cmod = kCmGe;
                    at[k] = vtmp(Type::kD);
                    emit(Op::kMov, at[k], f);
                }
            }
            const Opnd msg = payload(2 * wr);
            for (uint32_t k = 0; k < 2; ++k) msg_mov(msg, k * wr, at[k]);
            r = send(pixel_interp(Interp::kPerSlotOffset, 0, np, false, simd, 0, g), msg, 2 * wr, 2 * wr);
        }
        // x and y per 8 channels, as in the payload
        for (uint32_t h = 0; h < wr; ++h) bx[h] = part(typed(r, Type::kF), 2 * h), by[h] = part(typed(r, Type::kF), 2 * h + 1);
    }
    for (uint32_t c = 0; c < 4; ++c) {
        if (!(x.dst.mask >> c & 1)) continue;
        const uint32_t from = S::swz_comp(s.swizzle, c);
        Opnd v = own ? input(s.index, from) : interpolated(s.index, from, bx, by);
        if (x.dst.sat) {
            const Opnd t = vtmp(Type::kF);
            emit(Op::kMov, t, typed(v, Type::kF)).i.sat = true;
            v = t;
        }
        store(x.dst, c, v);
    }
}

const char* Isel::prologue() {
    const uint32_t ni = static_cast<uint32_t>(m.inputs.size());
    if (!in.resize(size_t{ni} * 4)) return "out of memory";
    for (Opnd& x : in) x = imm(0, Type::kUD);

    if (m.stage == S::Stage::kVertex && g.vec4_dispatch) return vs_vec4_prologue();
    if (m.stage == S::Stage::kVertex) {
        // g0 header, g1 URB handles, push constants, then 4 GRFs per vertex element (SoA)
        p.grf_start = 2, push_base = 2;
        uint32_t slots = 0, sgvs = 0;
        bool vid = false, iid = false;
        for (const S::Io& io : m.inputs) {
            if (io.sem == S::Sem::kGeneric) {
                p.vs_attrs.push({io.sem, io.index});
                ++slots;
            } else if (io.sem == S::Sem::kVertexId) {
                vid = true;
            } else if (io.sem == S::Sem::kInstanceId) {
                iid = true;
            } else {
                return "unsupported vertex input";
            }
        }
        sgvs = slots;
        if (vid || iid) ++slots;
        if (slots > 30) return "vertex inputs exceed the URB read length";
        p.vertex_id = vid, p.instance_id = iid;
        p.urb_read_regs = (slots + 1) / 2;
        const uint32_t base = push_base + push_grfs();
        uint32_t at = 0;
        for (uint32_t i = 0; i < ni; ++i) {
            const S::Io& io = m.inputs[i];
            if (io.sem == S::Sem::kGeneric) {
                for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = phys(base + 4 * at + c, Type::kUD);
                ++at;
            } else if (io.sem == S::Sem::kVertexId) {
                // hardware VertexID is relative to the first vertex / base vertex (Mesa vertex_id_zero_based)
                const Opnd v = vtmp(Type::kD);
                emit(Op::kAdd, v, phys(base + 4 * sgvs + 2, Type::kD), push_const(0, 0, Type::kD));
                for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = typed(v, Type::kUD);
            } else {
                for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = phys(base + 4 * sgvs + 3, Type::kUD);
            }
        }
        payload_end = base + 4 * slots;
        return p.vs_attrs.failed() ? "out of memory" : nullptr;
    }

    if (m.stage == S::Stage::kGeometry) return gs_prologue();
    if (m.stage == S::Stage::kTessCtrl) return hs_prologue();
    if (m.stage == S::Stage::kTessEval) return ds_prologue();
    if (m.stage == S::Stage::kCompute) return cs_prologue();

    // FS: g0, g1, barycentrics (x, y GRFs per 8 pixels, in mode order), source depth / W, sample positions, coverage masks,
    // push constants, setup data
    const bool xe2 = g.verx10 >= 200;
    bool fragcoord = false, unlit = false;
    p.per_sample = p.at_sample = o.samples > 1 && (o.per_sample || S::per_sample(m));
    if (xe2) {
        if (o.samples > 1 || o.per_sample || S::per_sample(m)) return "sample shading on Xe2";
        for (const S::Inst& x : m.code)
            if (x.op == S::Op::kInterpS || x.op == S::Op::kInterpO) return "explicit interpolation on Xe2";
    }
    if (g.verx10 < 70) // the payload has the coverage of a pixel only as its samples, one by one
        for (const S::Io& io : m.inputs)
            if (io.sem == S::Sem::kSampleMask) p.sample_table = true, p.per_sample = o.samples > 1;
    Vec<uint32_t> mode;
    if (!mode.resize(ni) || !attr_at.resize(ni)) return "out of memory";
    for (uint32_t i = 0; i < ni; ++i) {
        attr_at[i] = kNoV;
        const S::Io& io = m.inputs[i];
        mode[i] = ~0u;
        if (io.sem == S::Sem::kFragCoord) {
            fragcoord = true;
            continue;
        }
        if (io.sem == S::Sem::kFrontFace || io.sem == S::Sem::kLayer || io.sem == S::Sem::kViewport || io.sem == S::Sem::kHelper) continue;
        if (io.sem == S::Sem::kSampleId || io.sem == S::Sem::kSamplePos || io.sem == S::Sem::kSampleMask) {
            p.pos_offset |= io.sem == S::Sem::kSamplePos, p.sample_mask_in |= io.sem == S::Sem::kSampleMask;
            continue;
        }
        const bool flat = io.interp == S::Interp::kFlat || io.sem == S::Sem::kPrimitiveId || (o.flatshade && io.sem == S::Sem::kColor);
        attr_at[i] = static_cast<uint32_t>(p.fs_inputs.size());
        p.fs_inputs.push({io.sem, io.index, flat});
        p.prim_id |= io.sem == S::Sem::kPrimitiveId;
        if (!flat) mode[i] = bary_mode(io), p.bary_mask |= 1u << mode[i];
        // no centroid values for unlit pixels, which the derivatives of the others need (PRM, Barycentric Interpolation Mode)
        if (!flat && io.centroid && !p.per_sample && g.verx10 < 80) p.bary_mask |= 1u << (mode[i] - 1), unlit = true;
    }
    for (const S::Inst& x : m.code) {
        if (!S::is_interp(x.op) || mode[x.src[0].index] == ~0u) continue;
        const bool np = m.inputs[x.src[0].index].interp == S::Interp::kNoPerspective;
        if (g.verx10 < 70 || (g.verx10 < 80 && x.op == S::Op::kInterpC)) {
            const uint32_t base = np ? kNonPerspPixel : kPerspPixel;
            p.bary_mask |= 1u << (base + (at_sample(x.op == S::Op::kInterpC) ? 2 : 0));
            if (x.op != S::Op::kInterpC) p.src_w |= !np, p.pos_offset = true;
            else if (!p.per_sample) p.bary_mask |= 1u << (base + 1), unlit = true;
        } else if (x.op == S::Op::kInterpC) {
            p.bary_mask |= 1u << (np ? kNonPerspCentroid : kPerspCentroid);
        }
    }
    p.pos_offset = p.at_sample && (p.pos_offset || fragcoord);
    if (p.fs_inputs.failed()) return "out of memory";
    if (p.fs_inputs.size() > kSwizAttrs)
        if (const char* err = place_attrs()) return err;
    // Xe2: GRF 0 is the 16 dword header, each barycentric mode takes two GRFs (x, y)
    uint32_t next = xe2 ? 1 : 2;
    for (uint32_t b = 0; b < 6; ++b)
        if (p.bary_mask >> b & 1) bary_reg[b] = next, next += xe2 ? 2 : 2 * wr;
    p.src_depth |= fragcoord, p.src_w |= fragcoord;
    if (p.src_depth) src_depth_reg = next, next += wr;
    if (p.src_w) src_w_reg = next, next += wr;
    if (p.pos_offset) pos_reg = next++;
    if (p.sample_mask_in && g.verx10 >= 70) mask_reg = next, next += wr;
    p.grf_start = next, push_base = next;
    setup_base = push_base + push_grfs();
    payload_end = setup_base + (xe2 ? (4 * static_cast<uint32_t>(p.fs_inputs.size()) + 4) / 5
                                    : 2 * static_cast<uint32_t>(p.fs_inputs.size()));

    bool loops = false, leaves = false;
    for (const S::Inst& x : m.code) leaves |= x.op == S::Op::kKill, demotes |= x.op == S::Op::kDemote, loops |= x.op == S::Op::kLoop;
    p.kills = leaves || demotes;
    halts = leaves && loops; // discarded pixels leave loops; elsewhere they go on for the derivatives of the others
    for (const S::StorageBuf& b : m.sbufs) live |= b.writes;
    for (const S::Image& i : m.images) live |= i.writes;
    if (g.verx10 < 70 && !(m.sbufs.empty() && m.images.empty())) port_header();
    p.stores = live;
    bool late = live || p.kills; // what makes a difference between early tests and others
    for (const S::Io& o : m.outputs) late |= o.sem == S::Sem::kDepth || o.sem == S::Sem::kSampleMask;
    p.early_tests = late && m.early_depth;
    if (p.kills || unlit || live) {
        // a flag tracks the live pixels, starting from the dispatch mask in g1.7 (R0.15 on Xe2)
        Opnd f;
        f.r = flag(live_flag);
        once(emit(Op::kMov, f, Opnd{scalar(grf(xe2 ? 0 : 1, Type::kUW, xe2 ? 60 : 28)), kNoV}));
    }

    Vec<uint8_t> used;
    if (!used_inputs(used)) return "out of memory";

    const Reg facing = g.verx10 >= 120 ? grf(1, Type::kUD, 4) : grf(0, Type::kUD);
    for (uint32_t i = 0; i < ni; ++i) {
        const S::Io& io = m.inputs[i];
        if (io.sem == S::Sem::kFragCoord) {
            if (!used[i]) continue;
            const Opnd x = vtmp(Type::kF), y = vtmp(Type::kF), yc = vtmp(Type::kF), z = vtmp(Type::kF),
                       w = vtmp(Type::kF);
            if (xe2) {
                // R0.10..13 hold the subspan origins as X/Y 16-bit pairs, four pixels each
                const Opnd sub = vtmp(Type::kUD);
                emit(Op::kMov, sub, Opnd{region(grf(0, Type::kUD, 40), 1, 4, 0), kNoV}).i.nomask = true;
                const Opnd lane = vtmp(Type::kUD);
                emit(Op::kMov, lane, slot_numbers());
                const Opnd xi = vtmp(Type::kUD), yi = vtmp(Type::kUD), xo = vtmp(Type::kUD), yo = vtmp(Type::kUD);
                emit(Op::kAnd, xi, sub, imm(0xffff, Type::kUD));
                emit(Op::kShr, yi, sub, imm(16, Type::kUD));
                emit(Op::kAnd, xo, lane, imm(1, Type::kUD));
                emit(Op::kShr, yo, lane, imm(1, Type::kUD));
                emit(Op::kAnd, yo, yo, imm(1, Type::kUD));
                emit(Op::kAdd, xi, xi, xo);
                emit(Op::kAdd, yi, yi, yo);
                emit(Op::kMov, x, xi);
                emit(Op::kMov, y, yi);
            } else {
                // pixel corners from the subspan origins from g1.2 on (emit_interpolation_setup_gfx6)
                const bool apart = g.verx10 < 80 && simd == 16; // sources of a two register result have to span two registers
                const Opnd xy = apart ? vreg(new_v(1), Type::kUW) : vtmp(Type::kUW), yy = apart ? vreg(new_v(1), Type::kUW) : xy;
                for (uint32_t k = 0; apart && k < 2; ++k) {
                    const Opnd at{region(grf(1, Type::kUW, 8 + 2 * k), 2, 4, 0), kNoV};
                    emit(Op::kAdd, k ? yy : xy, at, Opnd{imm_v(k ? 0x11001100 : 0x10101010), kNoV}).i.nomask = true;
                }
                for (uint32_t h = 0; !apart && h < wr; ++h) {
                    Opnd d = xy;
                    d.r = offset(xy.r, h * g.grf_bytes, g.grf_bytes);
                    const Opnd at{region(grf(1, Type::kUW, 8 + 8 * h), 1, 4, 0), kNoV};
                    width(emit(Op::kAdd, d, at, Opnd{imm_v(0x11001010), kNoV}), 16).i.nomask = true;
                }
                Opnd px = xy, py = xy;
                if (apart) py = yy;
                else px.r = region(xy.r, 8, 4, 1), py.r = region(offset(xy.r, 8, g.grf_bytes), 8, 4, 1);
                emit(Op::kMov, x, px);
                emit(Op::kMov, y, py);
            }
            Opnd at[2] = {Opnd{imm_f(0.5f), kNoV}, Opnd{imm_f(0.5f), kNoV}};
            if (p.at_sample) sample_offsets(at);
            emit(Op::kAdd, x, x, at[0]);
            emit(Op::kAdd, y, y, at[1]);
            emit(Op::kMad, yc, push_const(0, 1, Type::kF), y, push_const(0, 0, Type::kF)); // y * scale + offset
            emit(Op::kMov, z, phys(src_depth_reg, Type::kF));
            math(kMathInv, w, phys(src_w_reg, Type::kF));
            in[i * 4 + 0] = typed(x, Type::kUD), in[i * 4 + 1] = typed(yc, Type::kUD);
            in[i * 4 + 2] = typed(z, Type::kUD), in[i * 4 + 3] = typed(w, Type::kUD);
            continue;
        }
        if (io.sem == S::Sem::kFrontFace) {
            if (!used[i]) continue;
            const Opnd f = vtmp(Type::kUD);
            if (xe2) {
                // R0.9 low/high 16-bit halves: layer[10:0], facing bit 11, viewport[15:12] per 8-lane group
                const Opnd p = vtmp(Type::kUD), t = vtmp(Type::kD), u = vtmp(Type::kUD);
                emit(Op::kMov, p, Opnd{region(grf(0, Type::kUW, 36), 1, 8, 0), kNoV});
                emit(Op::kShl, u, typed(p, Type::kUD), imm(20, Type::kUD));
                emit(Op::kAsr, t, typed(u, Type::kD), imm(31, Type::kD));
                emit(Op::kNot, f, typed(t, Type::kUD));
            } else {
                // bit 15 of the facing dword set = back facing; ASR spreads it, NOT gives ~0 for front facing
                const Opnd t = vtmp(Type::kD);
                emit(Op::kAsr, t, Opnd{scalar(retype(facing, Type::kW)), kNoV}, imm(15, Type::kD));
                emit(Op::kNot, f, typed(t, Type::kUD));
            }
            for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = f;
            continue;
        }
        if (io.sem == S::Sem::kLayer || io.sem == S::Sem::kViewport) { // array index in bits 26:16, viewport index in 30:27
            if (!used[i]) continue;
            const bool layer = io.sem == S::Sem::kLayer;
            const Opnd l = vtmp(Type::kUD);
            if (xe2) {
                const Opnd p = vtmp(Type::kUD);
                emit(Op::kMov, p, Opnd{region(grf(0, Type::kUW, 36), 1, 8, 0), kNoV});
                if (layer) emit(Op::kShr, l, p, imm(0, Type::kUD)), emit(Op::kAnd, l, l, imm(0x7ff, Type::kUD));
                else emit(Op::kShr, l, p, imm(12, Type::kUD)), emit(Op::kAnd, l, l, imm(0xf, Type::kUD));
            } else {
                emit(Op::kShr, l, Opnd{scalar(facing), kNoV}, imm(layer ? 16 : 27, Type::kUD));
                emit(Op::kAnd, l, l, imm(layer ? 0x7ff : 0xf, Type::kUD));
            }
            for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = l;
            continue;
        }
        if (io.sem == S::Sem::kHelper) { // not in the mask of lit pixels or samples in g1.7 (low word)
            if (!used[i]) continue;
            const Opnd r = vtmp(Type::kUD);
            once(emit(Op::kMov, Opnd{flag(0), kNoV}, Opnd{scalar(grf(xe2 ? 0 : 1, Type::kUW, xe2 ? 60 : 28)), kNoV}));
            emit(Op::kMov, r, imm(~0u, Type::kUD));
            VInst& lit = emit(Op::kMov, r, imm(0, Type::kUD));
            lit.i.pred = kPredNormal, lit.partial = true;
            for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = r;
            continue;
        }
        if (io.sem == S::Sem::kSampleId) {
            if (!used[i] || !p.per_sample) continue; // 0
            const Opnd id = sample_id();
            for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = id;
            continue;
        }
        if (io.sem == S::Sem::kSamplePos) {
            Opnd at[2] = {imm(0x3f000000, Type::kF), imm(0x3f000000, Type::kF)};
            if (used[i] && p.per_sample) {
                sample_offsets(at);
                const Opnd y = vtmp(Type::kF); // turned around the pixel centre with the rows
                emit(Op::kAdd, y, at[1], Opnd{imm_f(-0.5f), kNoV});
                emit(Op::kMul, y, y, push_const(0, 0, Type::kF));
                emit(Op::kAdd, y, y, Opnd{imm_f(0.5f), kNoV});
                at[1] = y;
            }
            for (uint32_t c = 0; c < 2; ++c) in[i * 4 + c] = typed(at[c], Type::kUD);
            continue;
        }
        if (io.sem == S::Sem::kSampleMask) {
            if (!used[i]) continue;
            Opnd v;
            if (g.verx10 < 70) { // a bit for each slot in g1.7
                const Opnd lit = vreg(new_v(1), Type::kUW);
                v = vtmp(Type::kUD);
                emit(Op::kShr, lit, Opnd{scalar(grf(1, Type::kUW, 28)), kNoV}, slot_numbers());
                emit(Op::kAnd, v, lit, imm(1, Type::kUW));
                if (p.per_sample) emit(Op::kShl, v, v, sample_id());
            } else {
                v = phys(mask_reg, Type::kUD);
            }
            if (p.per_sample && g.verx10 >= 70) { // the mask is that of the pixel
                const Opnd bit = vtmp(Type::kUD);
                emit(Op::kShl, bit, materialize(imm(1, Type::kUD)), sample_id());
                emit(Op::kAnd, bit, bit, v);
                v = bit;
            }
            for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = v;
            continue;
        }
        const bool flat = p.fs_inputs[attr_at[i]].flat;
        Opnd x[2], y[2];
        for (uint32_t h = 0; !flat && h < wr; ++h) x[h] = phys(bary_reg[mode[i]] + 2 * h, Type::kF), y[h] = phys(bary_reg[mode[i]] + 2 * h + 1, Type::kF);
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(used[i] >> c & 1)) continue;
            // component c: dwords 4 * (c % 2) .. +3 of GRF setup + c / 2 hold (dx, dy, -, a0)
            uint32_t at, b;
            if (xe2) {
                const uint32_t idx = 4 * attr_at[i] + c;
                at = setup_base + idx / 5, b = idx % 5 * 12;
            } else {
                at = setup_base + 2 * attr_at[i] + c / 2, b = (c % 2) * 16;
            }
            if (flat) {
                const Opnd a0{scalar(grf(at, Type::kUD, b + (xe2 ? 0 : 12))), kNoV}, r = vtmp(Type::kUD);
                const uint32_t shift = io.sem == S::Sem::kPrimitiveId ? o.prim_id_shift : 0;
                if (shift) emit(Op::kShr, r, a0, imm(shift, Type::kUD));
                else emit(Op::kMov, r, a0);
                in[i * 4 + c] = r;
            } else if (g.has(Op::kPln)) {
                const Opnd plane{scalar(grf(at, Type::kF, b)), kNoV}, r = vtmp(Type::kF);
                emit(Op::kPln, r, plane, phys(bary_reg[mode[i]], Type::kF));
                if (unlit && io.centroid && !p.per_sample) {
                    VInst& v = emit(Op::kPln, r, plane, phys(bary_reg[mode[i] - 1], Type::kF));
                    v.i.pred = kPredNormal, v.i.pred_inv = true, v.i.flag = live_flag, v.partial = true;
                }
                in[i * 4 + c] = typed(r, Type::kUD);
            } else {
                in[i * 4 + c] = interpolated(i, c, x, y);
            }
        }
    }
    return nullptr;
}

// SIMD4x2: channels 0-3 belong to the first vertex and 4-7 to the second one, and every value is the same in all four. g0
// header with the URB handles, push constants, a GRF per vertex element with its vec4 of both vertices.
const char* Isel::vs_vec4_prologue() {
    p.grf_start = 1, push_base = 1;
    const uint32_t ni = static_cast<uint32_t>(m.inputs.size()), base = push_base + push_grfs();
    auto attr = [&](uint32_t slot, uint32_t c, Type t) { return Opnd{region(grf(base + slot, t, c * 4), 4, 4, 0), kNoV}; };
    uint32_t slots = 0;
    for (uint32_t i = 0; i < ni; ++i) {
        const S::Io& io = m.inputs[i];
        if (io.sem != S::Sem::kGeneric) continue;
        p.vs_attrs.push({io.sem, io.index});
        for (uint32_t c = 0; c < 4; ++c) emit(Op::kMov, in[i * 4 + c] = vtmp(Type::kUD), attr(slots, c, Type::kUD));
        ++slots;
    }
    const uint32_t ids = slots;
    for (uint32_t i = 0; i < ni; ++i) {
        const S::Io& io = m.inputs[i];
        if (io.sem == S::Sem::kGeneric) continue;
        if (io.sem != S::Sem::kVertexId && io.sem != S::Sem::kInstanceId) return "unsupported vertex input";
        const bool vid = io.sem == S::Sem::kVertexId;
        (vid ? p.vertex_id : p.instance_id) = true, slots = ids + 1;
        const Opnd v = vtmp(Type::kD);
        if (vid) emit(Op::kAdd, v, attr(ids, 2, Type::kD), push_const(0, 0, Type::kD)); // relative to the first vertex
        else emit(Op::kMov, v, attr(ids, 3, Type::kD));
        for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = typed(v, Type::kUD);
    }
    if (slots > 30) return "vertex inputs exceed the URB read length";
    if (!slots) slots = 1; // a read length of 0 locks up the hardware
    p.urb_read_regs = (slots + 1) / 2;
    payload_end = base + slots < kFirstGrf ? kFirstGrf : base + slots;
    live_vec4(false);
    return p.vs_attrs.failed() ? "out of memory" : nullptr;
}

// ------------------------------------------------------------------------------------------- texturing

void Isel::kill(const S::Inst& x) {
    if (m.stage != S::Stage::kFragment) return fail("KILL outside a fragment shader");
    Opnd n;
    n.r = null_reg(Type::kUD);
    const bool all = x.src[0].file == S::File::kNone;
    Opnd v = all ? phys(0, Type::kUD) : fetch(x.src[0], 0, Type::kUD, false);
    if (v.r.is_imm()) v = materialize(v);
    const Opnd zero = all ? v : imm(0, Type::kUD);
    // predicated on and updating the flag: discarded pixels stay off
    VInst& c = emit(Op::kCmp, n, v, zero);
    c.i.cmod = all ? kCmNz : kCmZ, c.i.pred = kPredNormal, c.i.flag = live_flag;
    if (!halts || x.op == S::Op::kDemote) return;
    if (demotes) { // these have to go on
        cmp(all ? kCmZ : kCmNz, v, zero);
        emit(Op::kHalt, Opnd{null_reg(Type::kD), kNoV}).i.pred = kPredNormal;
        return;
    }
    VInst& h = emit(Op::kHalt, Opnd{null_reg(Type::kD), kNoV});
    h.i.pred = kPredNormal, h.i.pred_inv = true, h.i.flag = live_flag;
}

// One sampler message for all channels, or one per 8 channels where SIMD16 has none (gradients) or it is too long.
// dw2: header dword 2 (sampler_header); gather4 always has a header (brw shader_opcode_needs_header)
void Isel::sample(const SamplerMsg& s, const Vec<Opnd>& arg, Opnd res[4], uint32_t mask, bool sat, uint32_t dw2) {
    SamplerMsg d = s;
    const bool fetch_op = s.op == Sample::kLd || s.op == Sample::kLd2dmsW || s.op == Sample::kLd2dms;
    if (fetch_op || s.op == Sample::kResinfo) d.sampler = 0; // without sampler state
    // the descriptor has 4 bits for the sampler: a header moves the state pointer of g0.3 for higher ones
    const bool g4 = s.op == Sample::kGather4 || s.op == Sample::kGather4C;
    const uint32_t n = static_cast<uint32_t>(arg.size()), bank = d.sampler / 16u;
    const uint32_t hdr = bank || (g4 && g.verx10 >= 70) || dw2 ? 1 : 0;
    if (bank && g.verx10 < 70) return fail("more than 16 samplers");
    d.sampler &= 15;
    const bool split = g.verx10 < 200 && simd == 16 && (s.op == Sample::kDerivs || s.op == Sample::kDerivCompare || hdr + n * wr > kMaxMlen);
    const uint32_t parts = split ? 2 : 1, pw = wr / parts;
    if (arg.failed() || hdr + n * pw > kMaxMlen) return fail("sampler message too long");
    Opnd head;
    if (hdr) {
        head = vreg(new_v(1), Type::kUD);
        const bool copy = g.verx10 < 70; // all of g0
        width(emit(Op::kMov, head, copy ? phys(0, Type::kUD) : imm(0, Type::kUD)), g.verx10 >= 200 ? 16 : 8).i.nomask = true;
        Opnd ptr = head;
        ptr.r = grf(0, Type::kUD, 12);
        const Opnd g0{scalar(ptr.r), kNoV};
        if (!copy) once(emit(Op::kAnd, ptr, g0, imm(0xffffffe0u, Type::kUD))).partial = true;
        Opnd from = ptr;
        from.r = scalar(ptr.r);
        if (bank) once(emit(Op::kAdd, ptr, from, imm(bank * 16 * kSamplerStateBytes, Type::kUD))).partial = true;
        if (dw2) {
            Opnd d2 = head;
            d2.r = grf(0, Type::kUD, 8);
            once(emit(Op::kMov, d2, imm(dw2, Type::kUD))).partial = true;
        }
    }
    for (uint32_t c = 0; c < 4; ++c)
        if (mask >> c & 1) res[c] = vtmp(Type::kUD);
    for (uint32_t h = 0; h < parts; ++h) {
        auto narrow = [&](VInst& v) -> VInst& { return split ? width(v, 8, 8 * h) : v; };
        const Opnd msg = payload(hdr + n * pw);
        if (hdr) msg_header(msg, head);
        for (uint32_t k = 0; k < n; ++k) msg_mov(msg, hdr + k * pw, split ? part(arg[k], h) : arg[k]), narrow(code.back());
        d.simd = static_cast<uint8_t>(split ? 8 : simd);
        const Opnd r = send(eu::sampler(d, g), msg, hdr + n * pw, 4 * pw, hdr);
        narrow(code.back());
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(mask >> c & 1)) continue;
            Opnd from = r, to = split ? part(res[c], h) : res[c];
            from.r = offset(r.r, c * pw * g.grf_bytes, g.grf_bytes);
            if (sat) from = typed(from, Type::kF), to = typed(to, Type::kF);
            narrow(emit(Op::kMov, to, from)).i.sat = sat;
        }
        if (err) return;
    }
}

// Level of detail of explicit cube gradients: with m the major axis and s, t the others, a face coordinate s / m has the
// derivative (ds - s / m * dm) / m, and a face is size texels wide over [-1, 1].
Opnd Isel::cube_lod(const Opnd p[3], const Opnd g[2][3], Opnd size) {
    auto f = [&](Op op, Opnd a, Opnd b = {}, Opnd c = {}) {
        const Opnd r = vtmp(Type::kF);
        emit(op, r, a, b, c);
        return r;
    };
    auto max = [&](Opnd a, Opnd b) {
        const Opnd r = f(Op::kSel, a, b);
        code.back().i.cmod = kCmGe;
        return r;
    };
    Opnd v[3][3], a[3]; // coordinates and both gradients in registers
    for (uint32_t k = 0; k < 3; ++k)
        for (uint32_t c = 0; c < 3; ++c) v[k][c] = f(Op::kMov, k ? g[k - 1][c] : p[c]);
    for (uint32_t c = 0; c < 3; ++c) a[c] = v[0][c], a[c].r.abs = true;
    auto choose = [&](Opnd t, Opnd e) {
        const Opnd r = f(Op::kSel, t, e);
        code.back().i.pred = kPredNormal;
        return r;
    };
    // (s, t, m) is (x, y, z) for the z axis, (x, z, y) for y and (y, z, x) for x
    const Opnd nz = max(a[0], a[1]), ny = max(a[0], a[2]);
    Opnd q[3][3];
    cmp(kCmGe, a[1], ny);
    for (uint32_t k = 0; k < 3; ++k) q[k][0] = choose(v[k][0], v[k][1]), q[k][2] = choose(v[k][1], v[k][0]);
    cmp(kCmGe, a[2], nz);
    for (uint32_t k = 0; k < 3; ++k) {
        q[k][0] = choose(v[k][0], q[k][0]), q[k][1] = choose(v[k][1], v[k][2]), q[k][2] = choose(v[k][2], q[k][2]);
    }
    const Opnd rm = vtmp(Type::kF);
    math(kMathInv, rm, q[0][2]);
    Opnd s[2] = {f(Op::kMul, q[0][0], rm), f(Op::kMul, q[0][1], rm)}, len[2];
    for (uint32_t k = 0; k < 2; ++k) {
        Opnd d[2];
        for (uint32_t c = 0; c < 2; ++c) {
            Opnd n = s[c];
            n.r.neg = true;
            d[c] = f(Op::kMul, f(Op::kMad, q[k + 1][c], n, q[k + 1][2]), rm);
        }
        len[k] = f(Op::kMad, f(Op::kMul, d[0], d[0]), d[1], d[1]);
    }
    const Opnd w = f(Op::kMov, typed(size, Type::kD)), l = vtmp(Type::kF);
    math(kMathLog, l, f(Op::kMul, f(Op::kMul, w, w), max(len[0], len[1])));
    return f(Op::kAdd, f(Op::kMul, l, imm(0x3f000000u, Type::kF)), imm(0xbf800000u, Type::kF));
}

// Level of detail of explicit gradients: log2 of the longer one in texels
Opnd Isel::grad_lod(const Opnd gr[2][3], const Opnd* size, uint32_t n) {
    Opnd len[2];
    for (uint32_t k = 0; k < 2; ++k)
        for (uint32_t c = 0; c < n; ++c) {
            Opnd d = gr[k][c];
            if (size) emit(Op::kMul, d = vtmp(Type::kF), gr[k][c], size[c]);
            else if (d.r.is_imm()) d = materialize(d);
            const Opnd t = vtmp(Type::kF);
            if (c) emit(Op::kMad, t, len[k], d, d);
            else emit(Op::kMul, t, d, d);
            len[k] = t;
        }
    const Opnd m = vtmp(Type::kF), l = vtmp(Type::kF), r = vtmp(Type::kF);
    emit(Op::kSel, m, len[0], len[1]).i.cmod = kCmGe;
    math(kMathLog, l, m);
    emit(Op::kMul, r, l, imm(0x3f000000u, Type::kF));
    return r;
}

bool Isel::int_texture(uint32_t unit) const {
    for (const S::Sampler& s : m.samplers)
        if (s.unit == unit) return s.ret != S::TexRet::kFloat;
    return false;
}

// Channel selects of the surface, for generations where the sampler has none
void Isel::tex_swizzle(const S::Inst& x, uint32_t swz, Opnd res[4]) {
    Opnd raw[4];
    for (uint32_t c = 0; c < 4; ++c) raw[c] = res[c];
    for (uint32_t c = 0; c < 4; ++c) {
        const uint32_t from = swz >> (3 * c) & 7;
        if (!(x.dst.mask >> c & 1)) continue;
        res[c] = from >= 4 ? raw[from - 4] : imm(!from ? 0 : int_texture(x.unit) ? 1u : 0x3f800000u, Type::kUD);
    }
}

// Scales a direction so that its largest component is 1 or -1 (nir_normalize_cubemap_coords.c), which the sampler's
// level of detail needs where a quad reaches beyond the edge of its face.
void Isel::cube_coord(Opnd c[3]) {
    Opnd major;
    for (uint32_t k = 0; k < 3; ++k) {
        if (c[k].r.is_imm()) c[k] = materialize(c[k]);
        Opnd a = c[k];
        a.r.abs = true, a.r.neg = false;
        const Opnd t = vtmp(Type::kF);
        if (k) emit(Op::kSel, t, major, a).i.cmod = kCmGe;
        else emit(Op::kMov, t, a);
        major = t;
    }
    const Opnd r = vtmp(Type::kF);
    math(kMathInv, r, major);
    for (uint32_t k = 0; k < 3; ++k) {
        const Opnd t = vtmp(Type::kF);
        emit(Op::kMul, t, c[k], r);
        c[k] = t;
    }
}

void Isel::tex(const S::Inst& x) {
    const bool fs = m.stage == S::Stage::kFragment;
    if (x.unit >= kMaxTexUnits) return fail("texture unit beyond 31");
    const TexShape sh = shape(x.target);
    const S::Op op = x.op;
    p.tex_mask |= 1u << x.unit;
    if (buffer_size(x)) {
        const uint32_t slot = static_cast<uint32_t>(push_slot(kDriverCb, kTexSizes + x.unit / 4u));
        for (uint32_t c = 0; c < 4; ++c)
            if (x.dst.mask >> c & 1) store(x.dst, c, c ? imm(0, Type::kUD) : push_const(slot, x.unit % 4u, Type::kUD));
        return;
    }
    const bool txf = op == S::Op::kTxf, txs = op == S::Op::kTxs, tg4 = op == S::Op::kTg4;
    constexpr uint32_t kIdentity = 4 | 5 << 3 | 6 << 6 | 7 << 9, kOnes = 1 | 1 << 3 | 1 << 6 | 1 << 9;
    uint32_t swz = g.verx10 < 75 && !txs && op != S::Op::kLodq ? o.tex_swizzle[x.unit] & (0xfffu | CgOptions::kTexSwizzle) : 0, gather = 0;
    swz = swz ? swz & 0xfff : kIdentity;
    if (tg4) { // one channel of four texels
        if (!sh.shadow) gather = m.imm[x.src[1].index * 4 + S::swz_comp(x.src[1].swizzle, 0)] & 3;
        const uint32_t from = swz >> (3 * gather) & 7;
        swz = from >= 4 ? kIdentity : from ? kOnes : 0, gather = from & 3;
        if (from >= 4 && g.verx10 < 70 && (gather || int_texture(x.unit))) return fail("gather of other than the first channel of float textures");
        if (from >= 4 && g.verx10 == 70 && (o.tex_swizzle[x.unit] & CgOptions::kGatherBlue)) { // R32G32 has no blue
            if (gather == 2) swz = 0;
            if (gather == 1) gather = 2;
        }
    }
    SamplerMsg sm;
    const bool gather_bt = tg4 && g.verx10 >= 70 && g.verx10 < 80;
    if (gather_bt) p.gather_mask |= 1u << x.unit;
    if (gather_bt && g.verx10 == 75 && !sh.shadow && (o.tex_swizzle[x.unit] >> (12 + gather) & 1)) swz = kOnes;
    sm.bti = static_cast<uint8_t>((gather_bt ? kBtGather : kBtTex) + x.unit), sm.sampler = x.unit;
    const bool cube = x.target == S::TexTarget::kCube || x.target == S::TexTarget::kCubeArray ||
                      x.target == S::TexTarget::kShadowCube || x.target == S::TexTarget::kShadowCubeArray;
    const bool rect = (x.target == S::TexTarget::kRect || x.target == S::TexTarget::kShadowRect) && !txf && !txs;

    Opnd coord[4], ref;
    const Type ct = txf ? Type::kD : Type::kF;
    for (uint32_t c = 0; c < sh.coords && !txs; ++c) coord[c] = fetch(x.src[0], c, ct, !txf);
    if (sh.shadow && op != S::Op::kLodq && !txs)
        ref = x.target == S::TexTarget::kShadowCubeArray ? fetch(x.src[1], 1, Type::kF, true) : fetch(x.src[0], sh.coords, Type::kF, true);
    if (op == S::Op::kTxp) {
        const Opnd r = vtmp(Type::kF);
        Opnd w = fetch(x.src[0], 3, Type::kF, true);
        if (w.r.is_imm()) w = materialize(w);
        math(kMathInv, r, w);
        for (uint32_t c = 0; c < sh.coords; ++c) {
            const Opnd t = vtmp(Type::kF);
            emit(Op::kMul, t, coord[c], r);
            coord[c] = t;
        }
        if (sh.shadow) {
            const Opnd t = vtmp(Type::kF);
            emit(Op::kMul, t, ref, r);
            ref = t;
        }
    }
    if (rect) p.rect_mask |= 1u << x.unit;
    uint32_t dw2 = 0;
    if (S::has_tex_offset(x)) {
        if (txf || rect) { // not applied by the sampler (brw_nir.c lower_txf_offset, lower_rect_offset)
            for (uint32_t c = 0; c < sh.coords && c < 3; ++c) {
                if (!x.offset[c]) continue;
                if (coord[c].r.is_imm()) coord[c] = materialize(coord[c]);
                const Opnd t = vtmp(ct);
                const uint32_t v = txf ? static_cast<uint32_t>(int32_t{x.offset[c]}) : __builtin_bit_cast(uint32_t, static_cast<float>(x.offset[c]));
                emit(Op::kAdd, t, coord[c], imm(v, ct));
                coord[c] = t;
            }
        } else {
            dw2 = sampler_header(x.offset[0], x.offset[1], x.offset[2], 0, 0);
        }
    }
    // gradients the sampler does not take: for cubes (brw_nir.c lower_txd_cb) and before Gfx7.5 for comparisons
    const bool old = g.verx10 < 70, by_lod = op == S::Op::kTxd && (cube || (sh.shadow && g.verx10 < 75));
    Opnd size[4]; // of level 0
    if (by_lod && !rect) {
        Vec<Opnd> lod;
        lod.push(imm(0, Type::kUD));
        sm.op = Sample::kResinfo;
        sample(sm, lod, size, cube ? 1 : (1u << sh.grads) - 1, false);
    }
    if (cube && !txs && op != S::Op::kTxd) cube_coord(coord); // gradients belong to the given coordinate

    // all operands first: fetching one may need a message of its own
    Vec<Opnd> arg;
    auto put = [&](Opnd v) {
        if (!old) arg.push(v);
    };
    Opnd level, grad[2][3], index; // lod or bias, gradients and sample for the order before Gfx7
    if (op == S::Op::kTg4) { // reference first for gather4_c, like sample_c
        sm.op = sh.shadow ? Sample::kGather4C : Sample::kGather4;
        const int8_t none[3] = {0, 0, 0}, *off = rect ? none : x.offset; // rectangles have it in their coordinates
        if (!sh.shadow) dw2 = sampler_header(off[0], off[1], 0, old ? 0 : gather, 0);
        if (sh.shadow) put(ref);
        for (uint32_t c = 0; c < sh.coords; ++c) put(coord[c]);
    } else if (op == S::Op::kLodq) {
        sm.op = Sample::kQueryLod; // (clamped LOD, unclamped LOD), as Mesa uses it for nir_texop_lod
        for (uint32_t c = 0; c < sh.coords; ++c) put(coord[c]);
    } else if (txs) {
        // cube surfaces have Depth = cubes - 1 (render_state.cc, as isl), so resinfo .z is the cube count (brw: no divide)
        sm.op = Sample::kResinfo;
        put(level = fetch(x.src[0], 0, Type::kUD, false));
    } else if (txf) { // the level or sample; no MCS surface: the fetch takes zero for its value
        const bool ms = S::is_ms(x.target);
        sm.op = !ms || old ? Sample::kLd : g.verx10 >= 90 ? Sample::kLd2dmsW : Sample::kLd2dms;
        const Opnd at = fetch(x.src[1], 0, ms ? Type::kUD : Type::kD, false);
        Vec<Param> order;
        if (!sampler_params(sm.op, sh.coords, false, false, order, g)) return fail("texel fetch parameters");
        level = ms ? imm(0, Type::kUD) : at;
        if (ms) index = at;
        for (const Param k : order) {
            if (k <= Param::kAi) put(coord[static_cast<uint32_t>(k)]);
            else if (k == Param::kSi || k == Param::kLod) put(at);
            else put(imm(0, ms ? Type::kUD : Type::kD));
        }
    } else if (by_lod) {
        sm.op = sh.shadow ? Sample::kLodCompare : Sample::kLod;
        for (uint32_t k = 0; k < 2; ++k)
            for (uint32_t c = 0; c < sh.grads; ++c) grad[k][c] = fetch(x.src[1 + k], c, Type::kF, true);
        if (sh.shadow) put(ref);
        if (!cube) {
            Opnd texels[3];
            for (uint32_t c = 0; c < sh.grads && !rect; ++c) emit(Op::kMov, texels[c] = vtmp(Type::kF), typed(size[c], Type::kD));
            level = grad_lod(grad, rect ? nullptr : texels, sh.grads);
        } else {
            level = cube_lod(coord, grad, size[0]);
        }
        put(level);
        if (cube) cube_coord(coord);
        for (uint32_t c = 0; c < sh.coords; ++c) put(coord[c]);
    } else if (op == S::Op::kTxd) {
        sm.op = sh.shadow ? Sample::kDerivCompare : Sample::kDerivs;
        if (sh.shadow) put(ref);
        for (uint32_t c = 0; c < sh.coords; ++c) {
            put(coord[c]);
            for (uint32_t k = 1; k <= 2 && c < sh.grads; ++k)
                put(grad[k - 1][c] = fetch(x.src[k], c, Type::kF, true));
        }
    } else {
        Opnd& lod = level;
        bool has_lod = true;
        if (op == S::Op::kTxl || (!fs && op == S::Op::kTxb)) {
            sm.op = sh.shadow ? Sample::kLodCompare : Sample::kLod;
            lod = fetch(x.src[1], 0, Type::kF, true);
        } else if (op == S::Op::kTxb) {
            sm.op = sh.shadow ? Sample::kBiasCompare : Sample::kBias;
            lod = fetch(x.src[1], 0, Type::kF, true);
        } else if (!fs) {
            sm.op = sh.shadow ? Sample::kLodCompare : Sample::kLod; // no derivatives outside the FS: level 0
            lod = imm(0, Type::kF);
        } else {
            sm.op = sh.shadow ? Sample::kCompare : Sample::kSample;
            has_lod = false;
        }
        if (sh.shadow) put(ref);
        if (has_lod) put(lod);
        for (uint32_t c = 0; c < sh.coords; ++c) put(coord[c]);
    }
    if (old && txs) arg.push(level);
    if (old && !txs) {
        Vec<Param> order;
        if (!sampler_params(sm.op, sh.coords, sh.array, false, order, g)) return fail("texture operation beyond this generation");
        for (const Param k : order) {
            const uint32_t d = static_cast<uint32_t>(k) - static_cast<uint32_t>(Param::kDudx);
            arg.push(k <= Param::kAi ? coord[static_cast<uint32_t>(k)] : k == Param::kRef ? ref : k == Param::kPad ? imm(0, ct)
                     : k >= Param::kDudx && k <= Param::kDrdy ? grad[d & 1][d / 2] : level);
        }
        if (S::is_ms(x.target)) arg.push(index);
    }
    Opnd res[4];
    uint32_t want = x.dst.mask & S::kMaskAll;
    if (swz != kIdentity) {
        want = 0;
        for (uint32_t c = 0; c < 4; ++c)
            if ((x.dst.mask >> c & 1) && (swz >> (3 * c) & 4)) want |= 1u << (swz >> (3 * c) & 3);
    }
    if (want) sample(sm, arg, res, want, x.dst.sat && !txs, dw2);
    if (err) return;
    if (swz != kIdentity) tex_swizzle(x, swz, res);
    if (old && txs && res[2].v != kNoV) { // one layer reads 0
        const Opnd t = vtmp(Type::kD);
        emit(Op::kSel, t, typed(res[2], Type::kD), imm(1, Type::kD)).i.cmod = kCmGe;
        res[2] = typed(t, Type::kUD);
    }
    for (uint32_t c = 0; c < 4; ++c)
        if (x.dst.mask >> c & 1) store(x.dst, c, res[c]);
}

// ------------------------------------------------------------------------------------------- outputs

// VUE: header, position, clip distances in slots 2 / 3 when written, varyings
// Attributes without a swizzle follow the slots of the stage before; inputs from elsewhere fill the holes
const char* Isel::place_attrs() {
    if (!o.prev_vue) return "more than 16 varyings without a vertex layout";
    const Vec<VueSlot>& vue = *o.prev_vue;
    Vec<FsInput> list;
    Vec<uint32_t> slot;
    uint32_t first = ~0u, n = 0;
    for (const FsInput& in : p.fs_inputs) {
        uint32_t s = 0;
        for (uint32_t k = 0; k < vue.size() && !s; ++k)
            if (vue[k].sem == in.sem && vue[k].index == in.index) s = k + 2;
        if (!slot.push(s)) return "out of memory";
        if (s && s < first) first = s;
    }
    p.fs_first_slot = first == ~0u ? 2 : first & ~1u;
    for (uint32_t k = 0; k < kMaxAttrs; ++k)
        if (!list.push({S::Sem::kGeneric, 0, false, true})) return "out of memory";
    for (uint32_t pass = 0; pass < 2; ++pass)
        for (uint32_t k = 0; k < slot.size(); ++k) {
            if (!slot[k] != (pass == 1)) continue;
            uint32_t at = slot[k] - p.fs_first_slot;
            if (pass)
                for (at = 0; at < kMaxAttrs && !list[at].hole;) ++at;
            if (at >= kMaxAttrs) return "more varyings than attributes";
            list[at] = p.fs_inputs[k], n = n > at + 1 ? n : at + 1;
            for (uint32_t& a : attr_at)
                if (a == k) a = S::kMaxIo + at; // marked as final
        }
    for (uint32_t& a : attr_at)
        if (a != kNoV) a -= S::kMaxIo;
    p.fs_inputs.clear();
    for (uint32_t k = 0; k < n; ++k)
        if (!p.fs_inputs.push(list[k])) return "out of memory";
    return nullptr;
}

// Clip and cull distances: the hardware tests eight in slots 2 and 3. A vec4 of cull distances that shares a slot also gets
// one of its own for the stages that read it.
void Isel::plan_distances() {
    VueSlot name[2] = {{S::Sem::kClipDist, 0}, {S::Sem::kClipDist, 1}};
    Vec<uint32_t> cull, apart;
    auto place = [&](uint32_t out, uint32_t c, uint32_t at, uint8_t& mask) {
        dist_out[at] = 4 * out + c, mask |= static_cast<uint8_t>(1u << at);
    };
    for (uint32_t i = 0; i < m.outputs.size(); ++i) {
        const S::Io& io = m.outputs[i];
        if (io.sem != S::Sem::kClipDist && io.sem != S::Sem::kCullDist) continue;
        if (io.index >= 2) return fail("clip or cull distance index beyond 7");
        if (io.sem == S::Sem::kCullDist) cull.push(i);
        for (uint32_t c = 0; io.sem == S::Sem::kClipDist && c < 4; ++c)
            if (io.mask >> c & 1) place(i, c, 4 * io.index + c, p.clip_mask);
    }
    for (uint32_t i : cull) {
        const uint32_t used = p.clip_mask | p.cull_mask, s = !(used & 0xf) ? 0 : 1;
        if (used >> 4 && s) {
            apart.push(i);
            continue;
        }
        name[s] = {S::Sem::kCullDist, m.outputs[i].index};
        for (uint32_t c = 0; c < 4; ++c)
            if (m.outputs[i].mask >> c & 1) place(i, c, 4 * s + c, p.cull_mask);
    }
    for (uint32_t i : apart)
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(m.outputs[i].mask >> c & 1)) continue;
            const uint32_t free = ~static_cast<uint32_t>(p.clip_mask | p.cull_mask) & 0xff;
            if (!free) return fail("more than 8 clip and cull distances");
            place(i, c, static_cast<uint32_t>(__builtin_ctz(free)), p.cull_mask);
        }
    if (cull.failed() || apart.failed()) return fail("out of memory");
    if (!(p.clip_mask | p.cull_mask)) return;
    for (const VueSlot& s : name) vue_out.push(kNoV), p.vue.push(s);
    for (uint32_t i : apart) vue_out.push(i), p.vue.push({S::Sem::kCullDist, m.outputs[i].index});
}

void Isel::plan_vue() {
    const uint32_t no = static_cast<uint32_t>(m.outputs.size());
    Vec<uint32_t>& slot = vue_out;
    uint32_t pos = kNoV;
    for (uint32_t i = 0; i < no; ++i) {
        const S::Io& io = m.outputs[i];
        if (io.sem == S::Sem::kPosition) pos = i;
        else if (io.sem == S::Sem::kPointSize) point_out = i;
        else if (io.sem == S::Sem::kLayer) layer_out = i;
        else if (io.sem == S::Sem::kViewport) view_out = i;
    }
    slot.push(kNoV), slot.push(pos);
    plan_distances();
    auto find = [&](S::Sem sem, uint8_t index) {
        for (uint32_t i = 0; i < no; ++i)
            if (m.outputs[i].sem == sem && m.outputs[i].index == index) return i;
        return kNoV;
    };
    // Colours first: the facing selects between them only in the first attributes of a fragment shader
    Vec<uint32_t> order;
    for (uint32_t pass = 0; pass < 2; ++pass)
        for (uint32_t i = 0; i < no; ++i)
            if ((m.outputs[i].sem == S::Sem::kColor || m.outputs[i].sem == S::Sem::kBackColor) == !pass) order.push(i);
    if (order.failed()) return fail("out of memory");
    for (uint32_t i : order) {
        const S::Io& io = m.outputs[i];
        if (io.sem == S::Sem::kPosition || io.sem == S::Sem::kPointSize || io.sem == S::Sem::kClipDist || io.sem == S::Sem::kCullDist ||
            io.sem == S::Sem::kLayer || io.sem == S::Sem::kViewport)
            continue;
        if (io.sem == S::Sem::kBackColor && find(S::Sem::kColor, io.index) != kNoV) continue;
        slot.push(i);
        p.vue.push({io.sem, io.index});
        // INPUTATTR_FACING reads the back colour from the slot after the front colour
        const uint32_t back = io.sem == S::Sem::kColor ? find(S::Sem::kBackColor, io.index) : kNoV;
        if (back != kNoV) slot.push(back), p.vue.push({S::Sem::kBackColor, io.index});
    }
    p.point_size = point_out != kNoV, p.layer = layer_out != kNoV, p.viewport = view_out != kNoV;
    p.vue_slots = static_cast<uint32_t>(slot.size());
    if (slot.failed() || p.vue.failed()) fail("out of memory");
}

Opnd Isel::vue_comp(uint32_t slot, uint32_t comp) {
    if ((p.clip_mask | p.cull_mask) && (slot == 2 || slot == 3)) {
        const uint32_t d = dist_out[4 * (slot - 2) + comp];
        return d == kNoV ? imm(0, Type::kUD) : vreg(out_v(d / 4, d % 4), Type::kUD);
    }
    const uint32_t from = slot ? vue_out[slot] : comp == 3 ? point_out : comp == 2 ? view_out : comp == 1 ? layer_out : kNoV;
    return from == kNoV ? imm(0, Type::kUD) : vreg(out_v(from, slot ? comp : 0), Type::kUD);
}

// Writes the outputs as a VUE at OWORD at of the URB entry, plus off per channel.
void Isel::vue_write(Opnd handle, uint32_t at, const Opnd* off, bool eot) {
    if (g.verx10 >= 200) {
        // Xe2: LSC URB store, the handle addresses per channel and the payload follows as a second payload
        for (uint32_t s = 0; s < vue_out.size(); s += 2) {
            const uint32_t ns = vue_out.size() - s >= 2 ? 2 : 1;
            const bool last = eot && s + ns >= vue_out.size();
            const Opnd addr = payload(1, last), data = payload(4 * ns, last);
            if (off) {
                const Opnd h = vtmp(Type::kUD);
                emit(Op::kAdd, h, handle, *off);
                msg_mov(addr, 0, h);
            } else {
                msg_mov(addr, 0, handle);
            }
            for (uint32_t j = 0; j < ns; ++j)
                for (uint32_t c = 0; c < 4; ++c) msg_mov(data, 4 * j + c, vue_comp(s + j, c));
            LscMsg lm;
            lm.op = Lsc::kStore, lm.sfid = kSfidUrb, lm.addr = LscAddr::kFlat;
            lm.addr_bits = 32, lm.size = LscSize::kD32, lm.elems = 4 * ns, lm.cache = 2;
            lm.offset = static_cast<int32_t>(16 * (at + s));
            send_data(lsc(lm, g), addr, 1, data, 4 * ns);
            code.back().i.eot = last;
        }
        return;
    }
    const uint32_t hdr = off ? 2 : 1;
    for (uint32_t s = 0; s < vue_out.size(); s += 2) {
        const uint32_t ns = vue_out.size() - s >= 2 ? 2 : 1;
        const bool last = eot && s + ns >= vue_out.size();
        const Opnd msg = payload(hdr + 4 * ns, last);
        msg_header(msg, handle);
        if (off) msg_mov(msg, 1, *off);
        for (uint32_t j = 0; j < ns; ++j)
            for (uint32_t c = 0; c < 4; ++c) msg_mov(msg, hdr + 4 * j + c, vue_comp(s + j, c));
        send(urb(Urb::kWrite, at + s, off, false, g), msg, hdr + 4 * ns, 0, true);
        code.back().i.eot = last;
    }
}

// Message of rows GRFs after a header with the URB handles; off: offset per vertex
Opnd Isel::urb_header_vec4(uint32_t rows, const Opnd* off, const Opnd* channels, bool last) {
    const Opnd msg = payload(1 + rows, last);
    msg_header(msg, phys(0, Type::kUD));
    if (g.verx10 < 70) return msg; // without channel masks
    auto dword = [&](uint32_t n) { return Opnd{grf(0, Type::kUD, n * 4), msg.v}; };
    if (off) { // dwords 3 and 4
        VInst& v = width(emit(Op::kMov, dword(3), Opnd{region(off->r, 4, 1, 0), off->v}), 2);
        v.i.nomask = v.partial = true;
    }
    if (m.stage == S::Stage::kGeometry) once(emit(Op::kMov, dword(2), imm(0, Type::kUD))).partial = true; // primitive type in g0
    const Opnd g05{scalar(grf(0, Type::kUD, 20)), kNoV};
    if (!channels) {
        once(emit(Op::kOr, dword(5), g05, imm(kUrbAllChannels, Type::kUD))).partial = true;
        return msg;
    }
    auto lane = [&](Opnd v, uint32_t l) { return v.r = scalar(offset(v.r, l * 4, g.grf_bytes)), v; };
    const Opnd all = vtmp(Type::kUD), keep = vtmp(Type::kUD);
    once(emit(Op::kShl, all, lane(*channels, 4), imm(4, Type::kUD)));
    once(emit(Op::kOr, all, lane(all, 0), lane(*channels, 0)));
    once(emit(Op::kAnd, keep, g05, imm(~kUrbAllChannels, Type::kUD)));
    once(emit(Op::kOr, dword(5), lane(keep, 0), lane(all, 0))).partial = true;
    return msg;
}

// A vec4 of both vertices
void Isel::urb_row_vec4(Opnd msg, uint32_t row, Opnd v[4]) {
    uint32_t in_regs = 0;
    for (uint32_t c = 0; c < 4; ++c) in_regs += !v[c].r.is_imm();
    const bool same = v[0].r.is_imm() && v[1].r.imm == v[0].r.imm && v[2].r.imm == v[0].r.imm && v[3].r.imm == v[0].r.imm && !in_regs;
    if (in_regs < 4) msg_header(Opnd{offset(msg.r, row * g.grf_bytes, g.grf_bytes), msg.v}, same ? v[0] : imm(0, Type::kUD));
    for (uint32_t c = 0; c < 4; ++c) {
        if (v[c].r.is_imm() && (same || !v[c].r.imm)) continue;
        Opnd d{grf(row, Type::kUD, c * 4), msg.v};
        d.r.hstride = 4;
        if (!v[c].r.is_imm()) v[c].r = region(v[c].r, 4, 1, 0);
        VInst& w = width(emit(Op::kMov, d, v[c]), 2);
        w.i.nomask = true, w.partial = in_regs < 4 || c;
    }
}

void Isel::vue_write_vec4(uint32_t at, const Opnd* off, bool eot) {
    const uint32_t n = static_cast<uint32_t>(vue_out.size()), max = (kMaxPayload - 1) & ~1u;
    for (uint32_t s = 0; s < n; s += max) {
        const uint32_t ns = n - s < max ? n - s : max, rows = (ns + 1) & ~1u;
        const bool last = eot && s + ns >= n;
        const Opnd msg = urb_header_vec4(rows, off, nullptr, last);
        for (uint32_t j = 0; j < rows; ++j) {
            Opnd v[4];
            for (uint32_t c = 0; c < 4; ++c) v[c] = j < ns ? vue_comp(s + j, c) : imm(0, Type::kUD);
            urb_row_vec4(msg, 1 + j, v);
        }
        UrbVec4Msg u;
        u.offset = at + s / 2, u.per_slot = off, u.complete = last && m.stage != S::Stage::kGeometry;
        send(urb_vec4(u, g), msg, 1 + rows, 0, true);
        code.back().i.eot = last;
    }
}

// The hardware has no alpha to coverage for shaders that write a sample mask (PRM volume 9, Alpha Coverage). Sample i is covered
// from alpha 16 * i' + 8 of 256 on, i' its number with the four bits reversed: even steps for every power of two of samples
Opnd Isel::alpha_mask(Opnd alpha, Opnd mask) {
    const Opnd a = vtmp(Type::kF), n = vtmp(Type::kUD), x = vtmp(Type::kUD), t = vtmp(Type::kUD);
    emit(Op::kMov, a, alpha).i.sat = true;
    emit(Op::kMul, a, a, Opnd{imm_f(16.0f), kNoV});
    emit(Op::kAdd, a, a, Opnd{imm_f(0.5f), kNoV});
    emit(Op::kMov, n, a);
    emit(Op::kShl, x, materialize(imm(1, Type::kUD)), n);
    emit(Op::kAdd, x, x, imm(~0u, Type::kUD));
    const struct { uint32_t by, bits; } swap[] = {{7, 0x00aa}, {2, 0x0c0c}}; // the outer and the inner two bits of the number
    for (const auto& s : swap) {
        emit(Op::kShr, t, x, imm(s.by, Type::kUD));
        emit(Op::kXor, t, t, x);
        emit(Op::kAnd, t, t, imm(s.bits, Type::kUD));
        emit(Op::kXor, x, x, t);
        emit(Op::kShl, t, t, imm(s.by, Type::kUD));
        emit(Op::kXor, x, x, t);
    }
    emit(Op::kAnd, x, x, mask);
    return x;
}

void Isel::rt_writes() {
    if (halts) emit(Op::kHalt, Opnd{null_reg(Type::kD), kNoV}); // halted channels resume here
    const uint32_t no = static_cast<uint32_t>(m.outputs.size());
    constexpr uint32_t kNone = ~0u;
    uint32_t color[8] = {kNone, kNone, kNone, kNone, kNone, kNone, kNone, kNone}, depth_out = kNone, src1 = kNone, omask = kNone;
    for (uint32_t i = 0; i < no; ++i) {
        const S::Io& io = m.outputs[i];
        if (io.sem == S::Sem::kColor && io.index < 8) color[io.index] = i;
        else if (io.sem == S::Sem::kDepth) depth_out = m.early_depth ? kNone : i; // without effect after the test
        else if (io.sem == S::Sem::kColor1) src1 = i;
        else if (io.sem == S::Sem::kSampleMask) omask = i;
        else return fail("unsupported fragment output");
    }
    if (m.color0_all && color[0] != kNone)
        for (uint32_t r = 1; r < o.rt_count && r < 8; ++r) color[r] = color[0];
    p.writes_depth = depth_out != kNone, p.sample_mask = omask != kNone;
    uint32_t last = kNone;
    for (uint32_t r = 0; r < 8; ++r)
        if (color[r] != kNone) p.color_mask |= static_cast<uint8_t>(1u << r), last = r;
    if (last == kNone && src1 != kNone) p.color_mask = 1, last = 0; // blends with the second colour alone, the first is undefined
    p.dual_source = src1 != kNone && !last; // the second colour is dropped beside further targets
    const Opnd mask_out = omask == kNone ? Opnd{} : o.alpha_to_coverage && color[0] != kNone ? alpha_mask(vreg(out_v(color[0], 3), Type::kF), vreg(out_v(omask, 0), Type::kUD)) : vreg(out_v(omask, 0), Type::kUD);
    // g0 and g1, which carry the live pixels and the dispatched ones of dual source messages
    const bool masks = g.verx10 < 70 && (p.kills || p.dual_source);
    const uint32_t hdr = (g.verx10 < 110 && p.color_mask > 1) || masks ? 2 : 0;
    for (uint32_t r = 0; r < 8; ++r) {
        const bool null_rt = last == kNone;
        if (!null_rt && color[r] == kNone && r != last) continue;
        const bool is_last = null_rt || r == last;
        const bool a0 = o.alpha_to_coverage && !p.sample_mask && !null_rt && r && color[0] != kNone && color[r] != color[0];
        const uint32_t mat = hdr + (a0 ? wr : 0), at = mat + p.sample_mask; // alpha, sample masks, colours, depth
        const uint32_t zat = at + (p.dual_source ? 8 : 4) * wr;
        const uint32_t mlen = zat + (depth_out != kNone ? wr : 0);
        const Opnd msg = payload(mlen, is_last);
        if (hdr) {
            auto field = [&](uint32_t dw, Type t) { return Opnd{offset(grf(0, t), dw * 4, g.grf_bytes), msg.v}; };
            for (uint32_t k = 0; k < 2; ++k) msg_header(Opnd{offset(msg.r, k * g.grf_bytes, g.grf_bytes), msg.v}, phys(k, Type::kUD));
            const Opnd g00{scalar(grf(0, Type::kUD)), kNoV};
            if (a0) once(emit(Op::kOr, field(0, Type::kUD), g00, imm(kRtSrc0Alpha, Type::kUD))).partial = true;
            once(emit(Op::kMov, field(2, Type::kUD), imm(r, Type::kUD))).partial = true;
            if (p.kills) once(emit(Op::kMov, field(15, Type::kUW), Opnd{flag(live_flag), kNoV})).partial = true;
        }
        if (a0) msg_mov(msg, hdr, vreg(out_v(color[0], 3), Type::kUD));
        if (p.sample_mask) { // a word for each channel
            Opnd bits = typed(mask_out, Type::kUW);
            bits.r = region(bits.r, 16, 8, 2);
            emit(Op::kMov, Opnd{offset(retype(msg.r, Type::kUW), mat * g.grf_bytes, g.grf_bytes), msg.v}, bits).i.nomask = true;
        }
        for (uint32_t c = 0; c < 4; ++c)
            msg_mov(msg, at + c * wr, color[r] == kNone ? imm(0, Type::kUD) : vreg(out_v(color[r], c), Type::kUD));
        for (uint32_t c = 0; p.dual_source && c < 4; ++c) msg_mov(msg, at + (4 + c) * wr, vreg(out_v(src1, c), Type::kUD));
        if (depth_out != kNone) msg_mov(msg, zat, vreg(out_v(depth_out, 0), Type::kUD));
        RtMsg rt;
        rt.bti = rt.index = static_cast<uint8_t>(r), rt.simd = static_cast<uint8_t>(simd);
        rt.last = is_last, rt.null_rt = null_rt && g.verx10 >= 110 && !p.writes_depth, rt.src0_alpha = a0, rt.header = hdr;
        rt.dual_source = p.dual_source, rt.depth = p.writes_depth, rt.omask = p.sample_mask;
        send(rt_write(rt, g), msg, mlen, 0, hdr);
        code.back().i.op = Op::kSendc, code.back().i.eot = is_last;
        if (p.kills && g.verx10 >= 70) code.back().i.pred = kPredNormal, code.back().i.flag = live_flag;
        if (null_rt) break;
    }
}

const char* Isel::epilogue() {
    if (m.stage == S::Stage::kVertex || m.stage == S::Stage::kTessEval) {
        plan_vue();
        if (err) return err;
        if (g.vec4_dispatch) vue_write_vec4(0, nullptr, true);
        else vue_write(phys(m.stage == S::Stage::kVertex ? 1 : 4, Type::kUD), 0, nullptr, true);
    } else if (m.stage == S::Stage::kTessCtrl) {
        hs_end();
    } else if (m.stage == S::Stage::kGeometry) {
        gs_end();
    } else if (m.stage == S::Stage::kCompute) {
        cs_end();
    } else {
        rt_writes();
    }
    return err;
}

} // namespace fb::xe::eu::cg
