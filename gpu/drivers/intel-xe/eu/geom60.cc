// Intel shader compiler: geometry programs of Gfx6, which also stream out (one primitive per thread)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Payload, thread protocol and stream output as the elk compiler of current Mesa has them (elk_gfx6_gs_visitor.cpp,
// elk_compile_ff_gs.c). There is no stream output stage: the threads write the buffers.
//
// Every vertex is a URB entry of its own. FF_SYNC returns the first one and needs the number of primitives; a write that
// completes a vertex returns the next, and the thread ends by releasing the one left over. lower_gs6() turns EMIT and
// ENDPRIM into these steps (Gs6): right there when the number of vertices is known at compile time, or from temp arrays that
// collect the vertices, at the end. All lanes hold the same values, whatever the dispatch mask is.
//
// Invocations run in a loop of one thread. kMaxGsVertices limits them together: FF_SYNC counts up to 1024 primitives, or a
// strip of 1024 vertices, per thread (Sandy Bridge PRM, volume 4 part 2, 2.4.4.1).

#include "drivers/intel-xe/eu/isel.h"

namespace fb::xe::eu::cg {

namespace S = gpu::shader;

namespace {

constexpr uint32_t kMinValues = 24;                       // registers left beside the payload
constexpr uint32_t kMaxRows = 14;                         // of a URB write
constexpr uint32_t kFirstEdge = 1u << 8, kLastEdge = 1u << 9; // g0.2: first and last triangle of a polygon
constexpr uint32_t kPrimType = 0x1f, kStrip = 5, kStripReverse = 13; // g0.2: topology, even and odd triangles of a strip

uint32_t align(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }

struct Lower {
    const S::Module& in;
    const CgOptions& o;
    S::Module& out;
    uint32_t n = 3; // vertices of an output primitive
    // Scalars in temps: x svb, the first stream index; y its maximum; z written primitives; w odd triangle of a strip
    uint32_t so = 0;
    uint32_t edge = 0; // x: first, y: last triangle of a polygon
    uint32_t t = 0;    // scratch: x first index of the primitive, y its end, z condition, w index

    S::Src k(uint32_t v) { return S::msrc(out.imm_u(v, v, v, v)); }
    static S::Src c(uint32_t temp, uint8_t comp) { return S::rsrc(temp, S::swz_rep(comp)); }
    static S::Dst d(uint32_t temp, uint8_t comp) { return S::rdst(temp, static_cast<uint8_t>(1u << comp)); }
    S::Inst& op(Gs6 u, const S::Dst& dst, const S::Src& a = {}, const S::Src& b = {}) {
        S::Inst& i = out.emit(S::Op::kEmit, dst, a, b);
        i.unit = static_cast<uint8_t>(u);
        return i;
    }
    bool streams() const { return o.streams && !o.streams->empty(); }

    // Vertex v of a primitive goes to index t.x + v, an odd triangle of a strip is turned to keep the provoking vertex
    uint32_t turned(uint32_t v) const { return n < 3 ? v : o.pv_first ? (v ? 3 - v : 0) : v < 2 ? 1 - v : 2; }

    // Opens a block that runs when the primitive prim, or prim.x of a temp, fits
    void open(const S::Src& prim, bool known) {
        if (known) {
            out.emit(S::Op::kIAdd, d(t, 0), c(so, 0), prim);
        } else {
            out.emit(S::Op::kIMul, d(t, 1), prim, k(n));
            out.emit(S::Op::kIAdd, d(t, 0), c(so, 0), c(t, 1));
        }
        out.emit(S::Op::kIAdd, d(t, 1), c(t, 0), k(n));
        out.emit(S::Op::kIGe, d(t, 2), c(so, 1), c(t, 1));
        out.emit(S::Op::kIf, {}, c(t, 2));
    }
    // Vertex v of the primitive: output oi is at, relative to rel.comp when that is a temp
    template <class At> void vertex(uint32_t v, const S::Src& index, At&& at) {
        const uint32_t nd = static_cast<uint32_t>(o.streams->size());
        for (uint32_t j = 0; j < nd; ++j) {
            const StreamOut& e = (*o.streams)[j];
            uint32_t oi = 0;
            while (oi < out.outputs.size() && (out.outputs[oi].sem != e.sem || out.outputs[oi].index != e.index)) ++oi;
            S::Src s = oi < out.outputs.size() ? at(oi) : k(0);
            auto comp = [&](uint32_t x) { return static_cast<uint8_t>(e.first + x < 3 ? e.first + x : 3); };
            s.swizzle = S::swz(comp(0), comp(1), comp(2), comp(3));
            S::Inst& i = op(Gs6::kStream, {}, s, index);
            i.dst.index = j, i.dst.sat = v + 1 == n && j + 1 == nd; // the last write of a primitive is waited for
        }
        if (v + 1 == n) out.emit(S::Op::kIAdd, d(so, 2), c(so, 2), k(1));
    }
    void start() {
        so = out.temp(3), edge = so + 1, t = so + 2;
        if (!streams() && !o.gs_polygon) return;
        op(Gs6::kInfo, S::rdst(t, 3));
        out.emit(S::Op::kMov, S::rdst(so), k(0));
        out.emit(S::Op::kMov, d(so, 1), c(t, 0));
        out.emit(S::Op::kAnd, d(t, 2), c(t, 1), k(kPrimType));
        out.emit(S::Op::kIEq, d(so, 3), c(t, 2), k(kStripReverse));
        out.emit(S::Op::kAnd, d(edge, 0), c(t, 1), k(kFirstEdge));
        out.emit(S::Op::kAnd, d(edge, 1), c(t, 1), k(kLastEdge));
    }
    void sync(const S::Src& sizes, const S::Src& prims) { op(Gs6::kSync, streams() ? d(so, 0) : S::Dst{}, sizes, prims); }

    // ------------------------------------------------------------------------- vertices known at compile time

    struct Strip {
        uint32_t len, prims; // and the primitives before
    };
    // false when the vertices depend on control flow; strip: of every vertex
    bool plan(gpu::Vec<Strip>& strips, uint32_t& total) const {
        uint32_t depth = 0;
        Strip s{0, 0};
        auto close = [&] {
            if (!s.len) return;
            strips.push(s);
            s.prims += s.len >= n ? s.len - n + 1 : 0, s.len = 0;
        };
        for (const S::Inst& x : in.code) {
            if (x.op == S::Op::kIf || x.op == S::Op::kLoop) ++depth;
            else if (x.op == S::Op::kEndIf || x.op == S::Op::kEndLoop) --depth;
            else if (depth && (x.op == S::Op::kEmit || x.op == S::Op::kEndPrim || x.op == S::Op::kRet)) return false;
            else if (x.op == S::Op::kRet) break;
            else if (x.op == S::Op::kEndPrim) close();
            else if (x.op == S::Op::kEmit && total < in.gs_max_vertices) {
                ++s.len, ++total;
                if (n == 1) close();
            }
        }
        close();
        return true;
    }
    void fixed(const gpu::Vec<Strip>& strips, uint32_t total) {
        uint32_t prims = 0, at = 0, pos = 0, done = 0;
        for (const Strip& s : strips) prims = s.prims + (s.len >= n ? s.len - n + 1 : 0);
        auto first = [&] { sync(k(prims * n << 16 | prims), k(prims)); };
        if (!total) first();
        for (const S::Inst& x : in.code) {
            if (done == total) break;
            if (x.op == S::Op::kEndPrim) continue;
            if (x.op != S::Op::kEmit) {
                out.code.push(x);
                continue;
            }
            if (!done++) first();
            const Strip& s = strips[at];
            for (uint32_t p = pos >= n ? pos - n + 1 : 0; streams() && p <= pos && p + n <= s.len; ++p) {
                const uint32_t v = pos - p;
                open(k((s.prims + p) * n), true);
                S::Src index = c(t, 3);
                if (o.gs_pass && turned(v) != v) {
                    out.emit(S::Op::kSel, d(t, 3), c(so, 3), k(turned(v)), k(v));
                    out.emit(S::Op::kIAdd, d(t, 3), c(t, 0), c(t, 3));
                } else {
                    out.emit(S::Op::kIAdd, d(t, 3), c(t, 0), k(p & 1 ? turned(v) : v));
                }
                vertex(v, index, [](uint32_t oi) { return S::Src{S::File::kOutput, S::kSwzId, false, false, 0, 0, oi, S::kNoRel}; });
                out.emit(S::Op::kEndIf);
            }
            const bool last = pos + 1 == s.len;
            if (o.gs_polygon && last) { // open until its last triangle
                out.emit(S::Op::kSel, d(t, 2), c(edge, 1), k(kUrbPrimEnd), k(0));
                op(Gs6::kWrite, {}, c(t, 2));
            } else {
                if (o.gs_polygon) out.emit(S::Op::kIf, {}, c(edge, 0)); // the others have these already
                op(Gs6::kWrite, {}, k((pos ? 0 : kUrbPrimStart) | (last ? kUrbPrimEnd : 0)));
                if (o.gs_polygon) out.emit(S::Op::kEndIf);
            }
            if (last) ++at, pos = 0;
            else ++pos;
        }
        op(Gs6::kEnd, {}, streams() ? c(so, 2) : k(0));
    }

    // ------------------------------------------------------------------------- any number of vertices

    uint32_t no = 0, verts = 0, flags = 0; // outputs per vertex, the arrays
    uint32_t now = 0;                      // x vertices, y of them in this strip, z primitives, w data index

    void end_prim() { // marks the last vertex
        if (n == 1) return;
        out.emit(S::Op::kIf, {}, c(now, 1));
        out.emit(S::Op::kIAdd, d(t, 0), c(now, 0), k(~0u));
        S::Dst f = d(flags, 1);
        f.rel = t, f.rel_comp = 0;
        out.emit(S::Op::kMov, f, k(kUrbPrimEnd));
        out.emit(S::Op::kMov, d(now, 1), k(0));
        out.emit(S::Op::kEndIf);
    }
    void emit_vertex() {
        out.emit(S::Op::kULt, d(t, 0), c(now, 0), k(in.gs_max_vertices));
        out.emit(S::Op::kIf, {}, c(t, 0));
        for (uint32_t i = 0; i < no; ++i) {
            S::Dst v = S::rdst(verts + i);
            v.rel = now, v.rel_comp = 3;
            out.emit(S::Op::kMov, v, S::Src{S::File::kOutput, S::kSwzId, false, false, 0, 0, i, S::kNoRel});
        }
        if (n > 1) { // position in the strip, not the last one so far
            S::Dst f = S::rdst(flags, 3);
            f.rel = now, f.rel_comp = 0;
            out.emit(S::Op::kMov, d(t, 0), c(now, 1));
            out.emit(S::Op::kMov, d(t, 1), k(0));
            out.emit(S::Op::kMov, f, S::rsrc(t));
        }
        out.emit(S::Op::kUGe, d(t, 2), c(now, 1), k(n - 1));
        out.emit(S::Op::kISub, d(now, 2), c(now, 2), c(t, 2));
        out.emit(S::Op::kIAdd, S::rdst(now, 0xb), S::rsrc(now), S::msrc(out.imm_u(1, 1, 0, no)));
        out.emit(S::Op::kEndIf);
    }
    const char* collected() {
        no = static_cast<uint32_t>(out.outputs.size());
        const uint32_t max = in.gs_max_vertices;
        verts = out.temp(max * no), flags = out.temp(max), now = out.temp(3);
        const uint32_t replay = now + 1, seek = now + 2;
        if (max && no) out.array(verts, max * no);
        if (max && n > 1) out.array(flags, max);
        out.emit(S::Op::kMov, S::rdst(now), k(0));
        for (const S::Inst& x : in.code) {
            if (x.op == S::Op::kEmit && max) emit_vertex();
            else if (x.op == S::Op::kEndPrim && max) end_prim();
            else if (x.op != S::Op::kEmit && x.op != S::Op::kEndPrim) out.code.push(x);
        }
        op(Gs6::kTail, {});
        if (max) end_prim();
        out.emit(S::Op::kIMul, d(t, 0), c(now, 2), k(n << 16));
        out.emit(S::Op::kOr, d(t, 0), c(t, 0), c(now, 2));
        sync(c(t, 0), c(now, 2));
        if (max) {
            // replay: x vertex, y data index, z primitive, w position in the strip
            out.emit(S::Op::kMov, S::rdst(replay), k(0));
            out.emit(S::Op::kLoop);
            out.emit(S::Op::kUGe, d(t, 0), c(replay, 0), c(now, 0));
            out.emit(S::Op::kIf, {}, c(t, 0));
            out.emit(S::Op::kBreak);
            out.emit(S::Op::kEndIf);
            auto data = [&](uint32_t oi, uint32_t rel, uint8_t comp) {
                S::Src s = S::rsrc(verts + oi);
                s.rel = rel, s.rel_comp = comp;
                return s;
            };
            for (uint32_t i = 0; i < no; ++i) out.emit(S::Op::kMov, S::odst(i), data(i, replay, 1));
            if (n > 1) {
                S::Src f = S::rsrc(flags);
                f.rel = replay, f.rel_comp = 0;
                out.emit(S::Op::kMov, S::rdst(seek, 3), f);
                out.emit(S::Op::kMov, d(replay, 3), c(seek, 0));
                out.emit(S::Op::kSel, d(t, 0), c(seek, 0), k(0), k(kUrbPrimStart));
                out.emit(S::Op::kOr, d(t, 0), c(t, 0), c(seek, 1));
            } else {
                out.emit(S::Op::kMov, d(t, 0), k(kUrbPrimStart | kUrbPrimEnd));
            }
            op(Gs6::kWrite, {}, c(t, 0));
            if (streams()) { // the primitive this vertex completes
                out.emit(S::Op::kUGe, d(seek, 0), c(replay, 3), k(n - 1));
                out.emit(S::Op::kIf, {}, c(seek, 0));
                open(c(replay, 2), false);
                out.emit(S::Op::kIAdd, d(seek, 0), c(replay, 3), k(n - 1)); // parity of the first vertex's position
                out.emit(S::Op::kAnd, d(seek, 0), c(seek, 0), k(1));
                for (uint32_t v = 0; v < n; ++v) {
                    out.emit(S::Op::kIAdd, d(seek, 1), c(replay, 1), k(0u - (n - 1 - v) * no));
                    if (turned(v) != v) out.emit(S::Op::kSel, d(t, 3), c(seek, 0), k(turned(v)), k(v));
                    else out.emit(S::Op::kMov, d(t, 3), k(v));
                    out.emit(S::Op::kIAdd, d(t, 3), c(t, 0), c(t, 3));
                    vertex(v, c(t, 3), [&](uint32_t oi) { return data(oi, seek, 1); });
                }
                out.emit(S::Op::kEndIf);
                out.emit(S::Op::kIAdd, d(replay, 2), c(replay, 2), k(1));
                out.emit(S::Op::kEndIf);
            }
            out.emit(S::Op::kIAdd, S::rdst(replay, 3), S::rsrc(replay), S::msrc(out.imm_u(1, no, 0, 0)));
            out.emit(S::Op::kEndLoop);
        }
        op(Gs6::kEnd, {}, streams() ? c(so, 2) : k(0));
        return nullptr;
    }

    const char* run() {
        if (!out.copy_header(in)) return "out of memory";
        if (o.streams && o.streams->size() > kMaxStreams) return "too many stream output declarations";
        n = in.gs_out == S::GsPrim::kPoints ? 1 : in.gs_out == S::GsPrim::kLines ? 2 : 3;
        out.code.clear();
        start();
        gpu::Vec<Strip> strips;
        uint32_t total = 0;
        if (plan(strips, total)) {
            if (strips.failed()) return "out of memory";
            fixed(strips, total);
        } else {
            if (o.gs_pass || o.gs_polygon) return "pass-through program with control flow";
            if (const char* e = collected()) return e;
        }
        return out.failed() ? "out of memory" : nullptr;
    }
};

} // namespace

const char* lower_gs6(const S::Module& in, const CgOptions& o, S::Module& out) {
    return S::vertex_streams(in) > 1 ? "geometry shader with vertex streams" : Lower{in, o, out}.run();
}

// g0 header with the primitive id and topology, g1 stream output indices and their maxima, push constants, then the slots of
// every input vertex, two to a register
const char* Isel::gs6_prologue() {
    uint32_t last = 0;
    for (size_t i = 0; i < m.inputs.size(); ++i) {
        if (m.inputs[i].sem != S::Sem::kPrimitiveId) {
            const uint32_t s = gs_slot(m.inputs[i]);
            if (s != kNoV && s > last) last = s;
            continue;
        }
        p.gs_prim_id = true;
        for (uint32_t c = 0; c < 4; ++c) in[i * 4 + c] = Opnd{scalar(grf(0, Type::kUD, 4)), kNoV};
    }
    p.urb_read_regs = last / 2 + 1;
    p.grf_start = push_base = 2;
    gs.vertices = push_base + p.push_regs;
    payload_end = gs.vertices + S::gs_prim_vertices(m.gs_in) * p.urb_read_regs;
    if (payload_end > kGrfs - kMinValues) return kNoRoom;
    plan_vue();
    if (p.vue_slots > 62) return "geometry shader vertex too large";
    p.gs_entry_rows = align(p.vue_slots, 4) / 4, p.gs_vertices = m.gs_max_vertices;
    gs.handle = vreg(new_v(1), Type::kUD);
    const bool adjacency = m.gs_in == S::GsPrim::kTrianglesAdj;
    if (o.gs_strip && (adjacency ? !o.pv_first : m.gs_in == S::GsPrim::kTriangles)) {
        // the topology tells odd triangles, with adjacency only their number does
        const uint32_t bit = adjacency ? 1 : kStripReverse & ~kStrip;
        gs.even = vtmp(Type::kUD);
        emit(Op::kAnd, gs.even, Opnd{scalar(grf(0, Type::kUD, adjacency ? 4 : 8)), kNoV}, imm(bit, Type::kUD));
        emit(Op::kXor, gs.even, gs.even, imm(bit, Type::kUD));
        emit(Op::kShl, gs.even, gs.even, imm(static_cast<uint32_t>(__builtin_clz(bit)) - 1, Type::kUD));
    }
    return err;
}

void Isel::gs6(const S::Inst& x) {
    const Opnd g0 = phys(0, Type::kUD);
    auto dword = [](Opnd msg, uint32_t dw) { return Opnd{grf(dw / 8, Type::kUD, dw % 8 * 4), msg.v}; };
    auto one = [](Opnd v) { return v.r.is_imm() ? v : Opnd{scalar(v.r), v.v}; };
    // dwords of a payload; the first write to a register without a header defines it
    auto put = [&](Opnd msg, uint32_t dw, Opnd v, bool first = false) { once(emit(Op::kMov, dword(msg, dw), one(v))).partial = !first; };
    auto arg = [&](uint32_t k, uint32_t c) { return fetch(x.src[k], c, Type::kUD, false); };
    auto write = [&](const Msg& d, Opnd msg, uint32_t mlen, uint32_t rlen) { // stays in order although it may have a response
        const Opnd r = send(d, msg, mlen, rlen, true);
        code.back().order = kOrderWrite;
        return r;
    };
    auto next_handle = [&](Opnd r) { width(emit(Op::kMov, gs.handle, one(r)), 8).i.nomask = true; };
    switch (static_cast<Gs6>(x.unit)) {
    case Gs6::kEmit: return fail("vertex output that was not lowered");
    case Gs6::kInfo:
        emit(Op::kMov, dst_comp(x.dst, 0), Opnd{scalar(grf(1, Type::kUD, 16)), kNoV});
        emit(Op::kMov, dst_comp(x.dst, 1), Opnd{scalar(grf(0, Type::kUD, 8)), kNoV});
        return;
    case Gs6::kTail:
        if (!flow.empty()) return fail("unbalanced control flow");
        close_guards();
        return;
    case Gs6::kSync: {
        const Opnd sizes = arg(0, 0), prims = arg(1, 0), msg = payload(1);
        msg_header(msg, g0), put(msg, 0, sizes), put(msg, 1, prims);
        const Opnd r = write(ff_sync(g), msg, 1, 1);
        next_handle(r);
        if (x.dst.file != S::File::kNone) emit(Op::kMov, dst_comp(x.dst, 0), Opnd{scalar(grf(0, Type::kUD, 4)), r.v});
        return;
    }
    case Gs6::kWrite: {
        const uint32_t n = static_cast<uint32_t>(vue_out.size()), rows = (n + 1) / 2;
        Opnd flags = arg(0, 0);
        if (o.gs_pass) {
            const Opnd type = vtmp(Type::kUD), all = vtmp(Type::kUD);
            emit(Op::kAnd, type, Opnd{scalar(grf(0, Type::kUD, 8)), kNoV}, imm(kPrimType, Type::kUD));
            emit(Op::kShl, type, type, imm(kUrbPrimTypeShift, Type::kUD));
            emit(Op::kOr, all, type, flags);
            flags = all;
        } else {
            constexpr uint8_t kTopology[] = {1, 3, 3, 5, 5}; // point list, line and triangle strip by GsPrim
            const uint32_t type = uint32_t{kTopology[static_cast<uint8_t>(m.gs_out)]} << kUrbPrimTypeShift;
            const Opnd all = flags.r.is_imm() ? imm(flags.r.imm | type, Type::kUD) : vtmp(Type::kUD);
            if (!flags.r.is_imm()) emit(Op::kOr, all, flags, imm(type, Type::kUD));
            flags = all;
        }
        for (uint32_t at = 0; at < rows; at += kMaxRows) {
            const uint32_t nr = rows - at < kMaxRows ? rows - at : kMaxRows;
            const bool last = at + nr == rows;
            const Opnd msg = payload(1 + nr);
            msg_header(msg, g0), put(msg, 0, gs.handle), put(msg, 2, flags);
            for (uint32_t k = 0; k < nr * 2; ++k)
                for (uint32_t c = 0; c < 4; ++c) {
                    const uint32_t slot = at * 2 + k;
                    put(msg, 8 + k * 4 + c, slot < n ? vue_comp(slot, c) : imm(0, Type::kUD), !(k & 1) && !c);
                }
            const Opnd r = write(urb_vertex(at, last, g), msg, 1 + nr, last ? 1 : 0);
            if (last) next_handle(r);
        }
        return;
    }
    case Gs6::kStream: {
        Opnd v[4];
        for (uint32_t c = 0; c < 4; ++c) v[c] = arg(0, c);
        const Opnd index = arg(1, 0), msg = payload(1);
        for (uint32_t c = 0; c < 4; ++c) put(msg, c, v[c], !c);
        put(msg, 5, index);
        const Opnd r = write(svb_write(static_cast<uint8_t>(kBtStream + x.dst.index), x.dst.sat, g), msg, 1, x.dst.sat);
        if (x.dst.sat) once(emit(Op::kMov, Opnd{null_reg(Type::kUD), kNoV}, one(r))); // waits for the write
        return;
    }
    case Gs6::kEnd: {
        const Opnd n = arg(0, 0), count = n.r.is_imm() ? imm(n.r.imm << 16, Type::kUD) : vtmp(Type::kUD);
        if (!n.r.is_imm()) emit(Op::kShl, count, n, imm(16, Type::kUD));
        const Opnd msg = payload(1, true);
        msg_header(msg, g0), put(msg, 0, gs.handle), put(msg, 2, count);
        send(urb_release(g), msg, 1, 0, true);
        code.back().i.eot = true;
        gs.ended = returned = true;
        return;
    }
    }
}

} // namespace fb::xe::eu::cg

namespace fb::xe::eu {

bool stream_pass(const gpu::shader::Module& vs, gpu::shader::GsPrim prim, bool prim_id, gpu::shader::Module& out) {
    namespace S = gpu::shader;
    out.stage = S::Stage::kGeometry, out.gs_in = out.gs_out = prim;
    const uint32_t n = S::gs_prim_vertices(prim);
    out.gs_max_vertices = static_cast<uint16_t>(n);
    for (const S::Io& io : vs.outputs) out.input(io.sem, io.index), out.output(io.sem, io.index, io.mask);
    if (prim_id) out.input(S::Sem::kPrimitiveId), out.output(S::Sem::kPrimitiveId, 0, 1);
    for (uint32_t v = 0; v < n; ++v) {
        for (uint32_t i = 0; i < out.outputs.size(); ++i) out.emit(S::Op::kMov, S::odst(i, out.outputs[i].mask), S::gsrc(prim_input(out.inputs[i].sem) ? 0 : v, i));
        out.emit(S::Op::kEmit);
    }
    return !out.failed();
}

} // namespace fb::xe::eu
