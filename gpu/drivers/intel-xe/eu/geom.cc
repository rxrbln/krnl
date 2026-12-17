// Intel shader compiler: geometry shaders (SIMD8, one primitive per channel; SIMD4x2 before Gfx8)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Payload, control data and URB entry layout as Mesa 27.0 has them for verx10 120: brw_compile_gs.cpp, brw_from_nir.cpp
// (emit_gs_vertex, emit_gs_control_data_bits) and brw_lower_logical_sends.cpp.
//
// One URB entry holds the output of a primitive: the vertex count in 32 bytes of its own unless it is known at compile
// time, then a bit per vertex that ends the strip after it, or two with the stream of a point, then the vertices, each a
// VUE of an even number of slots.
// Gfx7.5 (elk_vec4_gs_visitor.cpp) has the vertex count in the header of the last message instead.
//
// With more than one invocation the channels are invocations of the same primitive, each with an URB entry of its own.

#include "drivers/intel-xe/eu/isel.h"

namespace fb::xe::eu::cg {

namespace S = gpu::shader;

namespace {

constexpr uint32_t kEntryOwords = 2048; // of 16 bytes, the largest URB entry
constexpr uint32_t kMinValues = 24;     // registers left beside the payload
constexpr uint32_t kPreload = 12;       // input vec4s read at the start of the program, more are read where they are used

uint32_t align(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }

} // namespace

// g0 header, g1 URB handles and invocation ids, the primitive id, a GRF of URB handles per input vertex, push constants
const char* Isel::gs_prologue() {
    if (!o.prev_vue) return "geometry shader without a vertex layout";
    if (g.verx10 < 70) return gs6_prologue();
    if (g.verx10 < 80 && S::vertex_streams(m) > 1) return "geometry shader with vertex streams";
    if (g.vec4_dispatch) return gs_vec4_prologue();
    const uint32_t nv = S::gs_prim_vertices(m.gs_in);
    uint32_t next = 2;
    for (size_t i = 0; i < m.inputs.size(); ++i) {
        if (m.inputs[i].sem == S::Sem::kInvocationId) {
            const Opnd id = vreg(new_v(1), Type::kUD);
            emit(Op::kShr, id, phys(1, Type::kUD), imm(27, Type::kUD));
            for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = id;
        }
        if (m.inputs[i].sem != S::Sem::kPrimitiveId) continue;
        if (!p.gs_prim_id) p.gs_prim_id = true, ++next;
        for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = phys(2, Type::kUD);
    }
    gs.vertices = next, next += nv;
    p.grf_start = push_base = next;
    payload_end = next + p.push_regs;
    gs.handle = vreg(new_v(1), Type::kUD);
    width(emit(Op::kAnd, gs.handle, phys(1, Type::kUD), imm(0xffff, Type::kUD)), 8).i.nomask = true;

    Vec<GsVertexIn> need;
    if (!fixed_inputs(need)) return "out of memory";
    if (need.size() <= kPreload)
        for (GsVertexIn& e : need) {
            gs_read(gs_handle(e.vertex), e);
            gs.in.push(e);
        }
    return gs.in.failed() ? "out of memory" : gs_plan();
}

bool Isel::fixed_inputs(Vec<GsVertexIn>& need) const {
    for (const S::Inst& x : m.code) {
        const uint32_t ns = S::op_info(x.op).srcs;
        for (uint32_t k = 0; k < ns; ++k) {
            const S::Src& s = x.src[k];
            if (s.file != S::File::kInput || s.rel != S::kNoRel || (S::prim_input(m.inputs[s.index].sem) && !S::patch_io(m.inputs[s.index].sem))) continue;
            bool seen = false;
            for (const GsVertexIn& e : need) seen |= e.input == s.index && e.vertex == s.buf;
            if (!seen) need.push({s.index, s.buf, S::kNoRel, 0, {}});
        }
    }
    return !need.failed();
}

// URB handle of an input vertex. Invocations of one primitive share a dword per vertex instead of a GRF.
Opnd Isel::gs_handle(uint32_t v) {
    if (m.gs_invocations == 1) return phys(gs.vertices + v, Type::kUD);
    return {scalar(grf(gs.vertices + v / 8, Type::kUD, v % 8 * 4)), kNoV};
}

uint32_t Isel::gs_slot(const S::Io& io) const {
    if (io.sem == S::Sem::kPointSize) return 0;
    if (io.sem == S::Sem::kPosition) return 1;
    const Vec<VueSlot>& vue = *o.prev_vue;
    for (uint32_t s = 0; s < vue.size(); ++s)
        if (vue[s].sem == io.sem && vue[s].index == io.index) return s + 2;
    return kNoV;
}

// g0 header with the URB handles, the primitive id, push constants, then the slots of every input vertex: a GRF each with
// the vec4 of two primitives, or two to a GRF for a single one, which two invocations share
const char* Isel::gs_vec4_prologue() {
    uint32_t next = 1, last = 0;
    for (size_t i = 0; i < m.inputs.size(); ++i) {
        if (m.inputs[i].sem == S::Sem::kInvocationId) { // bits 31:27 of the two URB handles
            const Opnd id = vtmp(Type::kUD);
            emit(Op::kShr, id, Opnd{region(grf(0, Type::kUD), 1, 4, 0), kNoV}, imm(27, Type::kUD));
            for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = id;
            continue;
        }
        if (m.inputs[i].sem != S::Sem::kPrimitiveId) {
            const uint32_t s = gs_slot(m.inputs[i]);
            if (s != kNoV && s > last) last = s;
            continue;
        }
        if (!p.gs_prim_id) p.gs_prim_id = true, ++next;
        const Opnd id = vtmp(Type::kUD);
        emit(Op::kMov, id, Opnd{m.gs_invocations > 1 ? scalar(grf(1, Type::kUD)) : region(grf(1, Type::kUD), 4, 4, 0), kNoV});
        for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = id;
    }
    p.gs_dual = !o.gs_single && m.gs_invocations == 1;
    p.urb_read_regs = last / 2 + 1;
    p.grf_start = push_base = next;
    gs.vertices = next + p.push_regs;
    payload_end = gs.vertices + S::gs_prim_vertices(m.gs_in) * p.urb_read_regs * (p.gs_dual ? 2 : 1);
    if (payload_end > kGrfs - kMinValues) return kNoRoom;
    if (payload_end < kFirstGrf) payload_end = kFirstGrf;
    live_vec4(!p.gs_dual && m.gs_invocations == 1);
    return gs_plan();
}

Opnd Isel::gs_attr(uint32_t vertex, uint32_t slot, uint32_t comp) const {
    const uint32_t at = vertex * p.urb_read_regs * 2 + slot;
    if (p.gs_dual) return {region(grf(gs.vertices + at, Type::kUD, comp * 4), 4, 4, 0), kNoV};
    return {scalar(grf(gs.vertices + at / 2, Type::kUD, at % 2 * 16 + comp * 4)), kNoV};
}

void Isel::gs_read_vec4(GsVertexIn& e) {
    const uint32_t slot = gs_slot(m.inputs[e.input]), nc = slot ? 4 : 1;
    for (Opnd& c : e.c) c = imm(0, Type::kUD);
    if (slot == kNoV) return;
    const bool rel = e.rel != S::kNoRel;
    for (uint32_t c = 0; c < nc; ++c) // an index out of range reads vertex 0
        emit(Op::kMov, e.c[c] = vtmp(Type::kUD), gs_attr(rel ? 0 : e.vertex, slot, slot ? c : 3));
    for (uint32_t k = 1; rel && k < S::gs_prim_vertices(m.gs_in); ++k) {
        cmp(kCmZ, vreg(temp_v(e.rel, e.rel_comp & 3), Type::kD), imm(k - e.vertex, Type::kD));
        for (uint32_t c = 0; c < nc; ++c) pmov(e.c[c], gs_attr(k, slot, slot ? c : 3));
    }
    if (gs.even.v == kNoV) return;
    // Odd triangles come as 1 2 3 instead of 2 1 3, or 1 3 2 with the first vertex provoking; with adjacency as for the latter
    const uint32_t nv = S::gs_prim_vertices(m.gs_in), keep = o.pv_first ? 0 : 2;
    const Opnd at = rel ? vtmp(Type::kUD) : gs.even; // an index of no vertex in even triangles
    if (rel) emit(Op::kXor, at, vreg(temp_v(e.rel, e.rel_comp & 3), Type::kUD), gs.even);
    for (uint32_t k = rel ? 0 : e.vertex; k < (rel ? nv : e.vertex + 1); ++k) {
        const uint32_t from = nv == 6 ? (k + 4) % 6 : k == keep ? k : 3 - keep - k;
        if (from == k) continue;
        cmp(kCmZ, typed(at, Type::kD), imm(rel ? k - e.vertex : 0, Type::kD));
        for (uint32_t c = 0; c < nc; ++c) pmov(e.c[c], gs_attr(from, slot, slot ? c : 3));
    }
}

void Isel::gs_read(Opnd handle, GsVertexIn& e) {
    const S::Io& io = m.inputs[e.input];
    for (Opnd& c : e.c) c = imm(0, Type::kUD);
    const uint32_t slot = gs_slot(io);
    if (slot == kNoV) return;
    const Opnd msg = payload(1);
    if (handle.v == kNoV) msg_header(msg, handle);
    else msg_mov(msg, 0, handle);
    const Opnd r = send(urb(Urb::kRead, slot, false, false, g), msg, 1, 4, true);
    for (uint32_t c = 0; c < (slot ? 4 : 1); ++c) {
        e.c[c] = vtmp(Type::kUD);
        emit(Op::kMov, e.c[c], resp(r, slot ? c : 3, Type::kUD)); // the point size is in dword 3 of the header
    }
}

Opnd Isel::gs_input(const S::Src& s, uint32_t comp) {
    const S::Sem sem = m.inputs[s.index].sem;
    if (S::prim_input(sem) && !S::patch_io(sem)) return input(s.index, comp);
    auto same = [&](const GsVertexIn& e) {
        return e.input == s.index && e.vertex == s.buf && e.rel == s.rel && e.rel_comp == s.rel_comp;
    };
    for (const GsVertexIn& e : gs.in)
        if (same(e)) return e.c[comp];
    for (const GsVertexIn& e : gs.used)
        if (same(e)) return e.c[comp];
    GsVertexIn e{s.index, s.buf, s.rel, s.rel_comp, {}};
    if (g.vec4_dispatch) {
        gs_read_vec4(e);
        if (!gs.used.push(e)) fail("out of memory");
        return e.c[comp];
    }
    if (m.stage != S::Stage::kGeometry) {
        tess_read(s, e);
        if (!gs.used.push(e)) fail("out of memory");
        return e.c[comp];
    }
    Opnd h = gs_handle(s.buf);
    if (s.rel != S::kNoRel) {
        const Opnd idx = vreg(temp_v(s.rel, s.rel_comp & 3), Type::kD), sel = vtmp(Type::kUD);
        emit(Op::kMov, sel, gs_handle(0)); // an index out of range reads vertex 0
        for (uint32_t k = 1; k < S::gs_prim_vertices(m.gs_in); ++k) {
            cmp(kCmZ, idx, imm(k - s.buf, Type::kD));
            pmov(sel, gs_handle(k));
        }
        h = sel;
    }
    gs_read(h, e);
    if (!gs.used.push(e)) fail("out of memory");
    return e.c[comp];
}

// The vertex count is known when every vertex is output outside of control flow.
const char* Isel::gs_plan() {
    plan_vue();
    if (err) return err;
    uint32_t depth = 0, loops = 0, emits = 0, ends = 0;
    bool in_loop = false;
    gs.fixed = true;
    Vec<bool> kind; // of the open blocks: loop
    for (const S::Inst& x : m.code) {
        if (x.op == S::Op::kRet && !depth) break;
        if (x.op == S::Op::kIf || x.op == S::Op::kLoop) {
            ++depth, loops += x.op == S::Op::kLoop;
            kind.push(x.op == S::Op::kLoop);
        } else if ((x.op == S::Op::kEndIf || x.op == S::Op::kEndLoop) && depth) {
            --depth, loops -= kind.back();
            kind.pop();
        } else if (x.op == S::Op::kEmit) {
            ++emits, gs.fixed &= !depth, in_loop |= loops != 0;
            gs.cuts |= ends != 0;
        } else if (x.op == S::Op::kEndPrim) {
            ++ends, gs.cuts |= loops != 0, gs.fixed &= !depth;
        } else if (x.op == S::Op::kRet) {
            gs.fixed = false;
        }
    }
    if (kind.failed()) return "out of memory";
    const uint32_t max = gs.max = m.gs_max_vertices;
    gs.cuts &= m.gs_out != S::GsPrim::kPoints && emits;
    p.gs_streams = S::vertex_streams(m);
    gs.sid = p.gs_streams > 1 && emits && max;
    gs.ctl_bits = gs.sid ? 2 * max : gs.cuts ? max : 0;
    gs.total = emits < max ? emits : max;
    gs.guard = in_loop || emits > max;
    gs.stride = align(p.vue_slots, 2);
    const uint32_t ctl = align(gs.ctl_bits, 256) / 128;
    gs.base = (gs.fixed || g.vec4_dispatch ? 0 : 2) + ctl;
    const uint32_t owords = gs.base + max * gs.stride;
    if (owords > kEntryOwords) return "geometry shader output exceeds a URB entry";
    if (p.vue_slots > 62) return "geometry shader vertex too large";
    p.gs_entry_rows = owords ? align(owords, 4) / 4 : 1;
    p.gs_invocations = m.gs_invocations, p.gs_ctl_hwords = ctl / 2, p.gs_fixed = gs.fixed, p.gs_vertices = gs.guard && !gs.fixed ? max : gs.total;
    if (gs.fixed) {
        if (ctl && !gs.words.resize(ctl * 4)) return "out of memory";
        for (uint32_t& w : gs.words) w = 0;
        return nullptr;
    }
    auto zero = [&](Opnd& r) {
        r = vtmp(Type::kUD);
        emit(Op::kMov, r, imm(0, Type::kUD));
    };
    zero(gs.count), zero(gs.off);
    if (ctl) zero(gs.bits);
    return nullptr;
}

// Channels without a primitive hold zero, for the parts of a message header that are combined from both halves
Opnd Isel::live_or_zero(Opnd v) {
    const Opnd r = vtmp(Type::kUD);
    emit(Op::kMov, r, imm(0, Type::kUD)).i.nomask = true;
    emit(Op::kMov, r, v).partial = true;
    return r;
}

// Stores the dword of control data of the vertices before the current one.
void Isel::gs_write_ctl() {
    if (g.vec4_dispatch) {
        UrbVec4Msg u;
        u.oword = true, u.per_slot = gs.ctl_bits > 128;
        Opnd ow, ch;
        if (gs.ctl_bits > 32) {
            const Opnd last = vtmp(Type::kUD), dw = vtmp(Type::kUD), c = vtmp(Type::kUD), bit = vtmp(Type::kUD);
            emit(Op::kAdd, typed(last, Type::kD), typed(gs.count, Type::kD), imm(~0u, Type::kD));
            emit(Op::kShr, dw, last, imm(5, Type::kUD));
            emit(Op::kAnd, c, dw, imm(3, Type::kUD));
            emit(Op::kShl, bit, imm(0x100, Type::kUD), c); // the dword of the OWORD
            ch = live_or_zero(bit);
            if (u.per_slot) emit(Op::kShr, ow = vtmp(Type::kUD), dw, imm(2, Type::kUD));
        }
        const Opnd msg = urb_header_vec4(1, u.per_slot ? &ow : nullptr, gs.ctl_bits > 32 ? &ch : nullptr, false);
        msg_mov(msg, 1, gs.bits);
        if (gs.ctl_bits > 32) cmp(kCmNz, gs.count, imm(0, Type::kUD));
        send(urb_vec4(u, g), msg, 2, 0, true);
        if (gs.ctl_bits > 32) code.back().i.pred = kPredNormal;
        return;
    }
    const uint32_t at = 2; // after the vertex count
    if (gs.ctl_bits <= 32) {
        const Opnd msg = payload(2);
        msg_header(msg, gs.handle), msg_mov(msg, 1, gs.bits);
        send(urb(Urb::kWrite, at, false, false, g), msg, 2, 0, true);
        return;
    }
    const Opnd last = vtmp(Type::kUD), dw = vtmp(Type::kUD), c = vtmp(Type::kUD), mask = vtmp(Type::kUD);
    emit(Op::kAdd, typed(last, Type::kD), typed(gs.count, Type::kD), imm(~0u, Type::kD));
    emit(Op::kShr, dw, last, imm(gs.sid ? 4 : 5, Type::kUD));
    emit(Op::kAnd, c, dw, imm(3, Type::kUD));
    emit(Op::kShl, mask, imm(0x10000, Type::kUD), c); // the dword of the OWORD, in bits 19:16
    const bool slot = gs.ctl_bits > 128;
    const uint32_t hdr = slot ? 3 : 2;
    const Opnd msg = payload(hdr + 4);
    msg_header(msg, gs.handle);
    if (slot) {
        const Opnd ow = vtmp(Type::kUD);
        emit(Op::kShr, ow, dw, imm(2, Type::kUD));
        msg_mov(msg, 1, ow);
    }
    msg_mov(msg, hdr - 1, mask);
    for (uint32_t k = 0; k < 4; ++k) msg_mov(msg, hdr + k, gs.bits);
    cmp(kCmNz, gs.count, imm(0, Type::kUD));
    send(urb(Urb::kWrite, at, slot, true, g), msg, hdr + 4, 0, true);
    code.back().i.pred = kPredNormal;
}

void Isel::gs_vertex(uint32_t at, const Opnd* off, bool eot) {
    if (g.vec4_dispatch) vue_write_vec4(at / 2, off, false);
    else vue_write(gs.handle, at, off, eot);
}

void Isel::gs_emit(uint32_t stream) {
    if (gs.fixed) {
        if (gs.n >= gs.total) return;
        if (gs.sid) gs.words[gs.n / 16] |= stream << gs.n % 16 * 2;
        const bool last = ++gs.n == gs.total, ctl = gs.ctl_bits != 0;
        gs_vertex(gs.base + (gs.n - 1) * gs.stride, nullptr, last && !ctl);
        if (!last) return;
        if (ctl || g.vec4_dispatch) gs_end();
        gs.ended = returned = true; // nothing after the last vertex has an effect
        return;
    }
    if (!gs.max) return;
    const Opnd none{null_reg(Type::kD), kNoV};
    if (gs.guard) {
        cmp(kCmL, gs.count, imm(gs.max, Type::kUD));
        emit(Op::kIf, none).i.pred = kPredNormal;
    }
    if (gs.ctl_bits > 32) {
        const Opnd low = vtmp(Type::kUD);
        emit(Op::kAnd, low, gs.count, imm(gs.sid ? 15 : 31, Type::kUD));
        cmp(kCmZ, low, imm(0, Type::kUD));
        emit(Op::kIf, none).i.pred = kPredNormal;
        gs_write_ctl();
        emit(Op::kMov, gs.bits, imm(0, Type::kUD));
        emit(Op::kEndif, none);
    }
    if (gs.sid && stream) { // shifts take the low five bits of the count
        const Opnd at = vtmp(Type::kUD), bit = vtmp(Type::kUD);
        emit(Op::kShl, at, gs.count, imm(1, Type::kUD));
        emit(Op::kShl, bit, imm(stream, Type::kUD), at);
        emit(Op::kOr, gs.bits, gs.bits, bit);
    }
    gs_vertex(gs.base, &gs.off, false);
    emit(Op::kAdd, gs.off, gs.off, imm(g.vec4_dispatch ? gs.stride / 2 : gs.stride, Type::kUD));
    emit(Op::kAdd, gs.count, gs.count, imm(1, Type::kUD));
    if (gs.guard) emit(Op::kEndif, none);
}

void Isel::gs_end_prim() {
    if (!gs.cuts) return;
    if (gs.fixed) {
        if (gs.n) gs.words[(gs.n - 1) / 32] |= 1u << (gs.n - 1) % 32;
        return;
    }
    // without a vertex so far this sets bit 31: cleared before vertex 0, and beyond the last strip when there is no flush
    const Opnd last = vtmp(Type::kUD), bit = vtmp(Type::kUD);
    emit(Op::kAdd, typed(last, Type::kD), typed(gs.count, Type::kD), imm(~0u, Type::kD));
    emit(Op::kShl, bit, imm(1, Type::kUD), last);
    emit(Op::kOr, gs.bits, gs.bits, bit);
}

// The writes that end the thread
void Isel::gs_end() {
    if (gs.ended) return;
    if (g.vec4_dispatch) {
        const uint32_t rows = static_cast<uint32_t>(gs.words.size()) / 4;
        if (rows) {
            const Opnd msg = urb_header_vec4(rows, nullptr, nullptr, false);
            for (uint32_t k = 0; k < rows; ++k) {
                Opnd v[4];
                for (uint32_t c = 0; c < 4; ++c) v[c] = imm(gs.words[k * 4 + c], Type::kUD);
                urb_row_vec4(msg, 1 + k, v);
            }
            send(urb_vec4({}, g), msg, 1 + rows, 0, true);
        }
        if (!gs.fixed && gs.ctl_bits) gs_write_ctl();
        const Opnd n = live_or_zero(gs.fixed ? imm(gs.total, Type::kUD) : gs.count);
        const Opnd msg = urb_header_vec4(0, nullptr, nullptr, true); // the vertex counts are words 4 and 5
        VInst& v = width(emit(Op::kMov, Opnd{grf(0, Type::kUW, 8), msg.v}, Opnd{region(retype(n.r, Type::kUW), 8, 1, 0), n.v}), 2);
        v.i.nomask = v.partial = true;
        send(urb_vec4({}, g), msg, 1, 0, true);
        code.back().i.eot = true;
        return;
    }
    if (gs.words.size()) {
        for (uint32_t k = 0; k < gs.words.size(); k += 8) {
            const bool last = k + 8 >= gs.words.size();
            const Opnd msg = payload(9, last);
            msg_header(msg, gs.handle);
            for (uint32_t c = 0; c < 8; ++c) msg_mov(msg, 1 + c, imm(gs.words[k + c], Type::kUD));
            send(urb(Urb::kWrite, k / 4, false, false, g), msg, 9, 0, true);
            code.back().i.eot = last;
        }
        return;
    }
    if (gs.fixed) { // no vertices: a write without channels
        const Opnd msg = payload(3, true);
        msg_header(msg, gs.handle), msg_mov(msg, 1, imm(0, Type::kUD)), msg_mov(msg, 2, imm(0, Type::kUD));
        send(urb(Urb::kWrite, 0, false, true, g), msg, 3, 0, true);
    } else {
        if (gs.ctl_bits) gs_write_ctl();
        const Opnd msg = payload(2, true);
        msg_header(msg, gs.handle), msg_mov(msg, 1, gs.count);
        send(urb(Urb::kWrite, 0, false, false, g), msg, 2, 0, true);
    }
    code.back().i.eot = true;
}

} // namespace fb::xe::eu::cg
