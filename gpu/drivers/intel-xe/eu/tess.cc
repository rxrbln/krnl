// Intel shader compiler: control and evaluation shaders (Gfx12 hull and domain shaders, SIMD8)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Payloads, patch header and messages as Mesa 27.0 has them for verx10 120: brw_compile_tcs.cpp (multi patch dispatch),
// brw_compile_tes.cpp and brw_nir.c (reversed patch header).
//
// A hull thread runs one invocation for a patch per channel. Outputs are memory in the URB entry of the patch, which other
// invocations may read, so every store goes there: two OWORDs of levels, the values of the patch, then those of every vertex.

#include "drivers/intel-xe/eu/isel.h"

namespace fb::xe::eu::cg {

namespace S = gpu::shader;

namespace {

constexpr uint32_t kMaxPatchOwords = 2048; // of the largest URB entry
constexpr uint32_t kPreload = 12; // input vec4s read at the start of an evaluation shader, more are read where they are used

} // namespace

// Place of an output in the entry, of vertex 0 if it has one per vertex; kNoV when the control shader has none
uint32_t Isel::patch_slot(const S::Io& io) const {
    const PatchLayout& l = *tess.layout;
    if (io.sem == S::Sem::kTessOuter) return 0;
    if (io.sem == S::Sem::kTessInner) return 1;
    const bool whole = S::patch_io(io.sem);
    const Vec<VueSlot>& slots = whole ? l.patch : l.vertex;
    for (uint32_t s = 0; s < slots.size(); ++s)
        if (slots[s].sem == io.sem && slots[s].index == io.index) return PatchLayout::kLevels + (whole ? 0 : static_cast<uint32_t>(l.patch.size())) + s;
    return kNoV;
}

// g0 header, g1 URB handles of the patches, the primitive ids, a GRF of URB handles per input vertex, push constants
const char* Isel::hs_prologue() {
    if (g.verx10 != 120) return "tessellation on this hardware generation";
    if (!o.prev_vue || !o.patch_vertices || o.patch_vertices > S::kMaxPatchVertices) return "control shader without a vertex layout";
    p.patch.vertices = m.patch_vertices, p.gs_invocations = m.patch_vertices;
    for (const S::Io& io : m.outputs)
        if (io.sem != S::Sem::kTessOuter && io.sem != S::Sem::kTessInner) (S::patch_io(io.sem) ? p.patch.patch : p.patch.vertex).push({io.sem, io.index});
    if (p.patch.patch.failed() || p.patch.vertex.failed()) return "out of memory";
    if (p.patch.owords() > kMaxPatchOwords) return "control shader output exceeds a URB entry";
    p.gs_entry_rows = (p.patch.owords() + 3) / 4;
    tess.layout = &p.patch, tess.flip = o.isolines, tess.patch = phys(1, Type::kUD);

    const Opnd id = vreg(new_v(1), Type::kUD);
    width(emit(Op::kShr, id, Opnd{scalar(grf(0, Type::kUD, 8)), kNoV}, imm(16, Type::kUD)), 8).i.nomask = true;
    width(emit(Op::kAnd, id, id, imm(0x7f, Type::kUD)), 8).i.nomask = true;
    uint32_t next = 2;
    for (size_t i = 0; i < m.inputs.size(); ++i) {
        const S::Sem s = m.inputs[i].sem;
        Opnd v;
        if (s == S::Sem::kInvocationId) v = id;
        else if (s == S::Sem::kPatchVertices) v = imm(o.patch_vertices, Type::kUD);
        else if (s == S::Sem::kPrimitiveId) v = phys(2, Type::kUD), next += !p.gs_prim_id, p.gs_prim_id = true;
        else continue;
        for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = v;
    }
    gs.vertices = next, next += o.patch_vertices;
    p.grf_start = push_base = next;
    payload_end = next + p.push_regs;
    if (m.patch_vertices > 1 && !p.patch.vertex.empty())
        imul(tess.own = vtmp(Type::kUD), id, imm(static_cast<uint32_t>(p.patch.vertex.size()), Type::kUD));

    // Temps that only ever hold the invocation id, the usual index of input vertices
    Vec<uint8_t> writes;
    if (!writes.resize(size_t{m.temps} * 4) || !tess.is_id.resize(size_t{m.temps} * 4)) return "out of memory";
    for (const S::Inst& x : m.code) {
        if (x.dst.file != S::File::kTemp) continue;
        const S::Src& s = x.src[0];
        const bool from_id = x.op == S::Op::kMov && s.file == S::File::kInput && m.inputs[s.index].sem == S::Sem::kInvocationId && !s.neg &&
                             !s.abs && !x.dst.sat && x.dst.rel == S::kNoRel;
        const S::TempArray* a = x.dst.rel == S::kNoRel ? nullptr : array_of(x.dst.index);
        for (uint32_t t = a ? a->first : x.dst.index, end = a ? a->first + a->len : t + 1; t < end; ++t)
            for (uint32_t c = 0; c < 4; ++c)
                if (x.dst.mask >> c & 1) tess.is_id[t * 4 + c] = from_id && !writes[t * 4 + c], writes[t * 4 + c] = 1;
    }
    for (const S::Inst& x : m.code)
        for (uint32_t k = 0; k < S::op_info(x.op).srcs; ++k)
            if (x.src[k].file == S::File::kInput && by_id(x.src[k]) && tess.own_in.v == kNoV) tess.own_in = hs_handle(id, 0);
    return err;
}

bool Isel::by_id(const S::Src& s) const {
    return m.stage == S::Stage::kTessCtrl && s.rel != S::kNoRel && !s.buf && tess.is_id[s.rel * 4 + (s.rel_comp & 3)];
}

// URB handles of the input vertices first + idx; an index out of range reads vertex 0
Opnd Isel::hs_handle(Opnd idx, uint32_t first) {
    const Opnd sel = vtmp(Type::kUD);
    emit(Op::kMov, sel, phys(gs.vertices, Type::kUD));
    for (uint32_t k = 1; k < o.patch_vertices; ++k) {
        cmp(kCmZ, typed(idx, Type::kD), imm(k - first, Type::kD));
        pmov(sel, phys(gs.vertices + k, Type::kUD));
    }
    return sel;
}

// OWORDs from vertex 0 to vertex s.buf + s.rel of the patch; an index out of range takes the last one
Opnd Isel::vertex_offset(const S::Src& s) {
    if (by_id(s) && tess.own.v != kNoV) return tess.own;
    const Opnd v = vtmp(Type::kUD), off = vtmp(Type::kUD);
    emit(Op::kAdd, typed(v, Type::kD), vreg(temp_v(s.rel, s.rel_comp & 3), Type::kD), imm(s.buf, Type::kD));
    emit(Op::kSel, v, v, imm(tess.layout->vertices - 1, Type::kUD)).i.cmod = kCmL;
    imul(off, v, imm(static_cast<uint32_t>(tess.layout->vertex.size()), Type::kUD));
    return off;
}

// An output of the control shader, in either stage
void Isel::patch_read(const S::Io& io, const S::Src& s, Opnd c[4]) {
    for (uint32_t k = 0; k < 4; ++k) c[k] = imm(0, Type::kUD);
    uint32_t at = patch_slot(io);
    const bool whole = S::patch_io(io.sem), rel = !whole && s.rel != S::kNoRel;
    if (at == kNoV || (!whole && s.buf >= tess.layout->vertices)) return;
    if (!whole && !rel) at += s.buf * static_cast<uint32_t>(tess.layout->vertex.size());
    Opnd off;
    if (rel) off = vertex_offset(s);
    const Opnd msg = payload(1 + rel);
    msg_header(msg, tess.patch);
    if (rel) msg_mov(msg, 1, off);
    const Opnd r = send(urb(Urb::kRead, at, rel, false, g), msg, 1 + rel, 4, true);
    if (m.stage == S::Stage::kTessCtrl) code.back().order = kOrderRead;
    const bool flip = tess.flip && io.sem == S::Sem::kTessOuter;
    for (uint32_t k = 0; k < 4; ++k) emit(Op::kMov, c[k] = vtmp(Type::kUD), resp(r, flip && k < 2 ? k ^ 1 : k, Type::kUD));
}

// Inputs of vertices and patches, for gs_input()
void Isel::tess_read(const S::Src& s, GsVertexIn& e) {
    if (m.stage == S::Stage::kTessEval) return patch_read(m.inputs[e.input], s, e.c);
    if (s.rel == S::kNoRel && s.buf >= o.patch_vertices) {
        for (Opnd& c : e.c) c = imm(0, Type::kUD);
        return;
    }
    gs_read(s.rel == S::kNoRel ? phys(gs.vertices + s.buf, Type::kUD)
            : by_id(s)         ? tess.own_in
                               : hs_handle(vreg(temp_v(s.rel, s.rel_comp & 3), Type::kUD), s.buf), e);
}

Opnd Isel::hs_output(const S::Src& s, uint32_t comp) {
    for (const GsVertexIn& e : tess.used)
        if (e.input == s.index && e.vertex == s.buf && e.rel == s.rel && e.rel_comp == s.rel_comp) return e.c[comp];
    GsVertexIn e{s.index, s.buf, s.rel, s.rel_comp, {}};
    patch_read(m.outputs[s.index], s, e.c);
    if (!tess.used.push(e)) fail("out of memory");
    return e.c[comp];
}

// Writes the components an instruction left in the registers of an output
void Isel::hs_store(const S::Dst& d) {
    const S::Io& io = m.outputs[d.index];
    const bool flip = tess.flip && io.sem == S::Sem::kTessOuter, off = !S::patch_io(io.sem) && tess.own.v != kNoV;
    uint32_t mask = d.mask & S::kMaskAll;
    if (flip) mask = (mask & 0xc) | (mask & 1) << 1 | (mask >> 1 & 1);
    if (!mask) return;
    const uint32_t n = 32 - static_cast<uint32_t>(__builtin_clz(mask)), part = mask != S::kMaskAll, data = 1u + off + part;
    const Opnd msg = payload(data + n);
    msg_header(msg, tess.patch);
    if (off) msg_mov(msg, 1, tess.own);
    if (part) msg_mov(msg, data - 1, imm(mask << 16, Type::kUD));
    for (uint32_t c = 0; c < n; ++c) {
        const uint32_t from = flip && c < 2 ? c ^ 1 : c;
        msg_mov(msg, data + c, mask >> c & 1 ? vreg(out_v(d.index, from), Type::kUD) : imm(0, Type::kUD));
    }
    send(urb(Urb::kWrite, patch_slot(io), off, part, g), msg, data + n, 0, true);
}

// The thread ends with a write, here to a dword after the levels that nobody reads
void Isel::hs_end() {
    const Opnd msg = payload(5, true);
    msg_header(msg, tess.patch), msg_mov(msg, 1, imm(4u << 16, Type::kUD));
    for (uint32_t c = 0; c < 3; ++c) msg_mov(msg, 2 + c, imm(0, Type::kUD));
    send(urb(Urb::kWrite, 1, false, true, g), msg, 5, 0, true);
    code.back().i.eot = true;
}

// g0 header with the URB handle of the patch and the primitive id, the coordinate, g4 URB handles, push constants
const char* Isel::ds_prologue() {
    if (g.verx10 != 120) return "tessellation on this hardware generation";
    if (!o.prev_patch) return "evaluation shader without a patch layout";
    tess.layout = o.prev_patch, tess.flip = m.domain == S::Domain::kIsolines, tess.patch = Opnd{scalar(grf(0, Type::kUD)), kNoV};
    p.grf_start = push_base = 5;
    payload_end = push_base + p.push_regs;
    for (size_t i = 0; i < m.inputs.size(); ++i) {
        const S::Sem s = m.inputs[i].sem;
        for (uint32_t c = 0; c < 4; ++c) {
            Opnd& v = in[i * 4 + c];
            if (s == S::Sem::kTessCoord && c < (m.domain == S::Domain::kTriangles ? 3 : 2)) v = phys(1 + c, Type::kUD);
            else if (s == S::Sem::kPatchVertices) v = imm(o.prev_patch->vertices, Type::kUD);
            else if (s == S::Sem::kPrimitiveId) v = Opnd{scalar(grf(0, Type::kUD, 4)), kNoV}, p.gs_prim_id = true;
        }
    }
    Vec<GsVertexIn> need;
    if (!fixed_inputs(need)) return "out of memory";
    if (need.size() > kPreload) return nullptr;
    for (GsVertexIn& e : need) {
        S::Src s;
        s.buf = static_cast<uint16_t>(e.vertex);
        patch_read(m.inputs[e.input], s, e.c);
        if (!gs.in.push(e)) return "out of memory";
    }
    return err;
}

} // namespace fb::xe::eu::cg
