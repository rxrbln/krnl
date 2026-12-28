// Intel shader compiler: IR to SIMD8 or SIMD16 EU instructions (a dword per channel and IR register component)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-xe/eu/isel.h"

namespace fb::xe::eu::cg {

namespace S = gpu::shader;

uint32_t Isel::new_v(uint32_t grfs, RegKind kind) {
    regs.push({static_cast<uint8_t>(grfs), kind});
    return static_cast<uint32_t>(regs.size()) - 1;
}

Opnd Isel::vtmp(Type t) {
    Opnd o;
    o.r = grf(0, t), o.v = new_v(wr);
    return o;
}

Opnd Isel::phys(uint32_t nr, Type t) {
    Opnd o;
    o.r = grf(nr, t);
    return o;
}

Opnd Isel::imm(uint32_t bits, Type t) {
    Opnd o;
    o.r = imm_ud(bits), o.r.type = t;
    return o;
}

Opnd Isel::typed(Opnd o, Type t) {
    o.r = retype(o.r, t);
    return o;
}

Opnd Isel::materialize(Opnd a) {
    Opnd t = vtmp(a.r.type == Type::kF ? Type::kF : Type::kUD);
    Opnd s = a;
    if (s.r.type != Type::kF) s.r.type = Type::kUD;
    emit(Op::kMov, t, s);
    return typed(t, a.r.type);
}

Opnd Isel::whole(Opnd a) {
    return a.r.is_imm() || a.r.neg || a.r.abs || a.r.hstride != 1 ? materialize(a) : a;
}

Opnd Isel::part(Opnd o, uint32_t half) {
    if (o.r.is_grf() && o.r.hstride)
        o.r = offset(o.r, 8 * half * type_size(o.r.type) * o.r.hstride, g.grf_bytes);
    return o;
}

VInst& Isel::width(VInst& v, uint32_t exec, uint32_t group) {
    v.i.exec = static_cast<uint8_t>(exec), v.i.group = static_cast<uint8_t>(group);
    return v;
}

VInst& Isel::once(VInst& v) {
    v.i.exec = 1, v.i.nomask = true;
    return v;
}

bool Isel::commutative(const Inst& i) {
    switch (i.op) {
    case Op::kAdd: case Op::kMul: case Op::kAnd: case Op::kOr: case Op::kXor: return true;
    case Op::kSel: return !i.pred;
    default: return false;
    }
}

VInst& Isel::emit(Op op, Opnd d, Opnd a, Opnd b, Opnd c) {
    VInst v;
    v.i.op = op, v.i.exec = static_cast<uint8_t>(simd), v.i.dst = d.r, v.vd = d.v;
    const Opnd s[3] = {a, b, c};
    for (uint32_t k = 0; k < 3; ++k) v.i.src[k] = s[k].r, v.vs[k] = s[k].v;
    return push(v);
}

// Only src1 of a two-source instruction may be immediate; lower_constants() serves MAD, MATH and the bit ops.
VInst& Isel::push(VInst v) {
    Inst& i = v.i;
    const bool two = !is_3src(i.op) && i.op != Op::kMath && i.op != Op::kMov && i.op != Op::kNot && i.op != Op::kFrc && i.op != Op::kRndd &&
                     i.op != Op::kRnde && i.op != Op::kRndz && i.op != Op::kRndu && !is_send(i.op) &&
                     !is_flow(i.op) && i.op != Op::kSync && i.op != Op::kNop && i.op != Op::kLzd &&
                     i.op != Op::kFbh && i.op != Op::kFbl && i.op != Op::kCbit && i.op != Op::kBfrev;
    auto take = [&](uint32_t k) {
        Opnd o;
        o.r = i.src[k], o.v = v.vs[k];
        return o;
    };
    auto put = [&](uint32_t k, Opnd o) { i.src[k] = o.r, v.vs[k] = o.v; };
    if (two && i.src[0].is_imm() && i.src[0].type != Type::kDF) { // lower_constants() takes those, too
        if (!i.src[1].is_imm() && commutative(i)) {
            const Opnd x = take(0), y = take(1);
            put(0, y), put(1, x);
        } else {
            put(0, materialize(take(0)));
        }
    }
    if (!code.push(v)) {
        err = "out of memory";
        return sink;
    }
    return code.back();
}

void Isel::fail(const char* e) {
    if (!err) err = e;
}

// ------------------------------------------------------------------------------------------- operands

uint32_t& Isel::temp_v(uint32_t t, uint32_t c) {
    uint32_t& v = tv[t * 4 + c];
    if (v == kNoV) v = new_v(wr);
    return v;
}

uint32_t& Isel::out_v(uint32_t o, uint32_t c) {
    uint32_t& v = ov[o * 4 + c];
    if (v == kNoV) v = new_v(wr);
    return v;
}

Opnd Isel::vreg(uint32_t v, Type t) {
    Opnd o;
    o.r = grf(0, t), o.v = v;
    return o;
}

const S::TempArray* Isel::array_of(uint32_t idx) const {
    for (const S::TempArray& a : m.arrays)
        if (idx >= a.first && idx - a.first < a.len) return &a;
    return nullptr;
}

// Header of data port messages from g0: Gfx6 takes all of it without the offset (elk_oword_block_write_scratch), later
// generations scratch space size and base of the thread (brw generate_scratch_header).
void Isel::port_header() {
    if (scratch_hdr.v != kNoV) return;
    const bool old = g.verx10 < 70;
    scratch_hdr = vreg(new_v(1), Type::kUD);
    width(emit(Op::kMov, scratch_hdr, old ? phys(0, Type::kUD) : imm(0, Type::kUD)), 8).i.nomask = true;
    auto at = [&](uint32_t dw) { return Opnd{grf(0, Type::kUD, dw * 4), scratch_hdr.v}; };
    if (old) return void(once(emit(Op::kMov, at(2), imm(0, Type::kUD))).partial = true);
    for (uint32_t dw = 3; dw <= 5; dw += 2)
        once(emit(Op::kAnd, at(dw), Opnd{scalar(grf(0, Type::kUD, dw * 4)), kNoV}, imm(dw == 3 ? 0xfu : 0xfffffc00u, Type::kUD))).partial = true;
}

// Moves the largest temp arrays to scratch memory until the others fit the register budget.
void Isel::plan_scratch() {
    Vec<ScratchArray> all;
    uint32_t used = 0;
    for (const S::TempArray& a : m.arrays) {
        ScratchArray x{a.first, a.len, 0, 0, 0};
        for (const S::Inst& in : m.code)
            if (in.dst.file == S::File::kTemp && array_of(in.dst.index) == &a) x.mask |= written(in);
        const uint32_t n = static_cast<uint32_t>(__builtin_popcount(x.mask));
        x.comps = static_cast<uint8_t>(n == 3 ? 4 : n); // power of two strides
        used += x.len * x.comps;
        if (n) all.push(x);
    }
    while (used * wr > o.max_array_regs && !all.empty()) {
        size_t big = 0;
        for (size_t k = 1; k < all.size(); ++k)
            if (all[k].len * all[k].comps > all[big].len * all[big].comps) big = k;
        ScratchArray x = all[big];
        all[big] = all.back(), all.pop();
        used -= x.len * x.comps;
        x.base = p.scratch;
        if (x.len > (kMaxScratch - x.base) / (x.comps * simd * 4)) return fail("temp arrays exceed the scratch space");
        p.scratch += x.len * x.comps * simd * 4;
        mem.push(x);
    }
    if (all.failed() || mem.failed()) return fail("out of memory");
    if (mem.empty()) return;
    if (!g.scratch_surface && !g.scratch_lsc) port_header();
    if (g.scratch_lsc) {
        const Opnd ss = vreg(new_v(1), Type::kUD);
        once(emit(Op::kAnd, ss, Opnd{scalar(grf(0, Type::kUD, 20)), kNoV}, imm(0xfffffc00u, Type::kUD)));
        for (uint32_t n = 0; n < kScratchA0Lens; ++n) {
            const Opnd a0{scalar(arf(kArfAddr, Type::kUD, scratch_a0(n))), kNoV};
            once(emit(Op::kOr, a0, Opnd{scalar(ss.r), ss.v}, imm(kSfidUgm | msg_ex_desc(n), Type::kUD))).order = kOrderWrite;
        }
    }
    lane_off = vtmp(Type::kUD);
    const Opnd lane = vreg(new_v(1), Type::kUW);
    width(emit(Op::kMov, lane, imm(0x76543210u, g.verx10 < 70 ? Type::kV : Type::kUV)), 8).i.nomask = true;
    if (simd == 16) {
        VInst& v = width(emit(Op::kAdd, part(lane, 1), lane, Opnd{imm_uw(8), kNoV}), 8);
        v.i.nomask = v.partial = true;
    }
    if (g.verx10 < 70) emit(Op::kMov, lane_off, lane).i.nomask = true;
    else emit(Op::kShl, lane_off, lane, imm(2, Type::kUD)).i.nomask = true;
    if (!g.scratch_surface) return;
    const Opnd at = vreg(new_v(1), Type::kUD); // the part of the thread
    once(emit(Op::kAnd, at, Opnd{scalar(grf(0, Type::kUD, 20)), kNoV}, imm(0xfffffc00u, Type::kUD)));
    emit(Op::kAdd, lane_off, lane_off, Opnd{scalar(at.r), at.v}).i.nomask = true;
}

const Isel::ScratchArray* Isel::scratch_array(uint32_t idx) const {
    for (const ScratchArray& a : mem)
        if (idx >= a.first && idx - a.first < a.len) return &a;
    return nullptr;
}

bool Isel::in_memory(const S::Dst& d) const {
    return d.file == S::File::kTemp && (d.rel != S::kNoRel || scratch_array(d.index));
}

// Per-lane offsets of an element component, in dwords on Gfx6 and bytes later; true when f0.0 selects the lanes whose index
// is in range.
bool Isel::scratch_addr(const ScratchArray& a, uint32_t idx, uint32_t rel, uint32_t rel_comp, uint32_t comp, Opnd& off) {
    const uint32_t rank = static_cast<uint32_t>(__builtin_popcount(a.mask & ((1u << comp) - 1)));
    const uint32_t dword = g.verx10 < 70 ? 1 : 4, stride = a.comps * simd * dword, base = a.base / 4 * dword + rank * simd * dword;
    off = vtmp(Type::kUD);
    if (rel == S::kNoRel) {
        emit(Op::kAdd, off, lane_off, imm(base + (idx - a.first) * stride, Type::kUD));
        return false;
    }
    const Opnd e = vtmp(Type::kD), t = vtmp(Type::kUD), u = vtmp(Type::kUD);
    emit(Op::kAdd, e, vreg(temp_v(rel, rel_comp & 3), Type::kD), imm(idx - a.first, Type::kD));
    cmp(kCmL, typed(e, Type::kUD), imm(a.len, Type::kUD));
    emit(Op::kShl, t, typed(e, Type::kUD), imm(static_cast<uint32_t>(__builtin_ctz(stride)), Type::kUD));
    emit(Op::kAdd, u, t, lane_off);
    emit(Op::kAdd, off, u, imm(base, Type::kUD));
    return true;
}

// Scratch accesses are scattered messages, which need a header on the stateless surface; elements out of range read 0.
static Msg scratch_msg(bool write, uint32_t simd, const Gen& g) {
    if (g.scratch_lsc) return scratch_lsc(write, g);
    return g.verx10 < 70 ? hdc_dword_scattered(write, g.scratch_bti, simd, g) : hdc_byte_scattered(write, g.scratch_bti, 32, simd, g);
}

Opnd Isel::scratch_read(const ScratchArray& a, const S::Src& s, uint32_t comp) {
    if (!(a.mask >> comp & 1)) return imm(0, Type::kUD); // never written
    Opnd off;
    const bool ranged = scratch_addr(a, s.index, s.rel, s.rel_comp, comp, off);
    const Opnd r = vtmp(Type::kUD);
    if (ranged) emit(Op::kMov, r, imm(0, Type::kUD));
    const uint32_t hdr = !g.scratch_surface && !g.scratch_lsc;
    const Opnd msg = payload(hdr + wr);
    if (hdr) msg_header(msg, scratch_hdr);
    msg_mov(msg, hdr, off);
    const Opnd v = resp(send(scratch_msg(false, simd, g), msg, hdr + wr, wr, hdr), 0, Type::kUD);
    if (g.scratch_lsc) use_scratch_a0(code.back().i, 0), code.back().order = kOrderRead;
    if (ranged) code.back().i.pred = kPredNormal, pmov(r, v);
    else emit(Op::kMov, r, v);
    return r;
}

void Isel::scratch_write(const ScratchArray& a, const S::Dst& d, uint32_t comp, Opnd val) {
    Opnd off;
    const bool ranged = scratch_addr(a, d.index, d.rel, d.rel_comp, comp, off);
    if (g.scratch_lsc) { // addresses and data in two payloads
        const Opnd msg = payload(wr), data = payload(wr);
        msg_mov(msg, 0, off), msg_mov(data, 0, typed(val, Type::kUD));
        send_data(scratch_msg(true, simd, g), msg, wr, data, wr);
        use_scratch_a0(code.back().i, wr);
        if (ranged) code.back().i.pred = kPredNormal;
        return;
    }
    const uint32_t hdr = !g.scratch_surface;
    const Opnd msg = payload(hdr + 2 * wr);
    if (hdr) msg_header(msg, scratch_hdr);
    msg_mov(msg, hdr, off), msg_mov(msg, hdr + wr, typed(val, Type::kUD));
    send(scratch_msg(true, simd, g), msg, hdr + 2 * wr, 0, hdr);
    if (ranged) code.back().i.pred = kPredNormal;
}

// Lane-varying array element read as a compare / select chain over the declared array.
Opnd Isel::array_read(const S::Src& s, uint32_t comp) {
    const S::TempArray* a = array_of(s.index);
    Opnd r = vtmp(Type::kUD);
    emit(Op::kMov, r, imm(0, Type::kUD));
    if (!a) return fail("relative access outside an array"), r;
    const Opnd idx = vreg(temp_v(s.rel, s.rel_comp & 3), Type::kD);
    for (uint32_t k = 0; k < a->len; ++k) {
        cmp(kCmZ, idx, imm(static_cast<uint32_t>(static_cast<int32_t>(a->first + k - s.index)), Type::kD));
        VInst& mv = emit(Op::kMov, r, vreg(temp_v(a->first + k, comp), Type::kUD));
        mv.i.pred = kPredNormal;
    }
    return r;
}

void Isel::cmp(uint8_t cm, Opnd a, Opnd b) {
    Opnd n;
    n.r = null_reg(a.r.type);
    VInst& c = emit(Op::kCmp, n, a, b);
    c.i.cmod = cm;
}

Opnd Isel::push_const(uint32_t slot, uint32_t comp, Type t) {
    Opnd o;
    const uint32_t per = g.grf_bytes / 16; // vec4s per GRF: 2 before Gfx12.5, 4 on Xe2
    o.r = scalar(grf(push_base + slot / per, t, (slot % per) * 16 + comp * 4));
    return o;
}

Opnd Isel::fetch_raw(const S::Src& s, uint32_t comp) {
    const uint32_t c = S::swz_comp(s.swizzle, comp);
    switch (s.file) {
    case S::File::kTemp:
        if (const ScratchArray* a = scratch_array(s.index)) return scratch_read(*a, s, c);
        if (s.rel != S::kNoRel) return array_read(s, c);
        if (dbl_lives(s.index, c / 2)) return dbl_dword(dbl_home(s.index * 2 + c / 2), c % 2, vtmp(Type::kUD));
        return vreg(temp_v(s.index, c), Type::kUD);
    case S::File::kOutput: return m.stage == S::Stage::kTessCtrl ? hs_output(s, c) : vreg(out_v(s.index, c), Type::kUD);
    case S::File::kInput: return S::vertex_arrays(m.stage) ? gs_input(s, c) : input(s.index, c);
    case S::File::kImm: return imm(m.imm[s.index * 4 + c], Type::kUD);
    case S::File::kConst: {
        const int32_t slot = s.rel == S::kNoRel ? push_slot(s.buf, s.index) : -1;
        if (slot >= 0) return push_const(static_cast<uint32_t>(slot), c, Type::kUD);
        return pulled_comp(s, c);
    }
    default: fail("bad source operand"); return imm(0, Type::kUD);
    }
}

// Operand as type t. Float modifiers become source modifiers on F operands and exact sign-bit
// operations otherwise (the IR defines them on the bit pattern).
Opnd Isel::fetch(const S::Src& s, uint32_t comp, Type t, bool mods) {
    Opnd o = typed(fetch_raw(s, comp), t);
    if (!mods || (!s.neg && !s.abs)) return o;
    if (o.r.is_imm()) {
        uint32_t x = o.r.imm;
        if (s.abs) x &= 0x7fffffffu;
        if (s.neg) x ^= 0x80000000u;
        return imm(x, t);
    }
    if (t == Type::kF) {
        o.r.abs = s.abs, o.r.neg = s.neg;
        return o;
    }
    Opnd r = typed(o, Type::kUD);
    if (s.abs) {
        const Opnd x = vtmp(Type::kUD);
        emit(Op::kAnd, x, r, imm(0x7fffffffu, Type::kUD));
        r = x;
    }
    if (s.neg) {
        const Opnd x = vtmp(Type::kUD);
        emit(Op::kXor, x, r, imm(0x80000000u, Type::kUD));
        r = x;
    }
    return typed(r, t);
}

int32_t Isel::push_slot(uint16_t buf, uint32_t vec4) const {
    for (size_t k = 0; k < p.push.size(); ++k)
        if (p.push[k].binding == buf && p.push[k].vec4 == vec4) return static_cast<int32_t>(k);
    return -1;
}

// ------------------------------------------------------------------------------------------- results

bool Isel::overlaps(const S::Inst& in) const {
    const S::Dst& d = in.dst;
    const uint32_t ns = S::op_info(in.op).srcs;
    if (d.rel != S::kNoRel) return true;
    for (uint32_t k = 0; k < ns; ++k) {
        const S::Src& s = in.src[k];
        if (s.rel != S::kNoRel) return true; // the index register may be a destination component
        if (s.file == d.file && s.index == d.index && (s.file == S::File::kTemp || s.file == S::File::kOutput))
            return true;
    }
    return false;
}

Opnd Isel::dst_comp(const S::Dst& d, uint32_t c) {
    if (d.file == S::File::kOutput) return vreg(out_v(d.index, c), Type::kUD);
    return vreg(temp_v(d.index, c), Type::kUD);
}

void Isel::store(const S::Dst& d, uint32_t c, Opnd v) {
    if (in_memory(d)) array_write(d, c, v);
    else if (d.file == S::File::kTemp && dbl_lives(d.index, c / 2)) dbl_put(dbl_home(d.index * 2 + c / 2), c % 2, v, false);
    else emit(Op::kMov, dst_comp(d, c), typed(v, Type::kUD));
}

void Isel::array_write(const S::Dst& d, uint32_t comp, Opnd val) {
    if (const ScratchArray* a = scratch_array(d.index)) return scratch_write(*a, d, comp, val);
    const S::TempArray* a = array_of(d.index);
    if (!a) return fail("relative access outside an array");
    const Opnd idx = vreg(temp_v(d.rel, d.rel_comp & 3), Type::kD);
    for (uint32_t k = 0; k < a->len; ++k) {
        cmp(kCmZ, idx, imm(static_cast<uint32_t>(static_cast<int32_t>(a->first + k - d.index)), Type::kD));
        VInst& mv = emit(Op::kMov, vreg(temp_v(a->first + k, comp), Type::kUD), typed(val, Type::kUD));
        mv.i.pred = kPredNormal;
    }
}

// ------------------------------------------------------------------------------------------- ALU

Op Isel::math_op(S::Op op, uint8_t& fn) {
    switch (op) {
    case S::Op::kRcp: fn = kMathInv; break;
    case S::Op::kRsq: fn = kMathRsq; break;
    case S::Op::kSqrt: fn = kMathSqrt; break;
    case S::Op::kExp2: fn = kMathExp; break;
    case S::Op::kLog2: fn = kMathLog; break;
    case S::Op::kSin: fn = kMathSin; break;
    case S::Op::kCos: fn = kMathCos; break;
    default: return Op::kIllegal;
    }
    return Op::kMath;
}

// SIMD8 at most on Gfx6
void Isel::math(uint8_t fn, Opnd d, Opnd a, bool sat) {
    const bool old = g.verx10 < 70;
    if (old) a = whole(a);
    for (uint32_t h = 0; h < (old ? wr : 1); ++h) {
        VInst& v = emit(Op::kMath, part(d, h), part(a, h), Opnd{null_reg(a.r.type), kNoV});
        v.i.cmod = fn, v.i.sat = sat;
        if (old) width(v, 8, 8 * h);
    }
}

// The LOG of Gfx6 is up to 2.9 ulp off, which log() doubles below a power of two: exponent + log2 of a mantissa in [sqrt(0.5), sqrt(2)),
// with s = (m - 1) / (m + 1) and a least squares fit of atanh(s) / s. Zero, denormals, negative values, infinity and NaN keep LOG.
void Isel::log2_60(Opnd d, Opnd x, bool sat) {
    constexpr uint32_t kOne = 0x3f800000, kRoot = 0x3f3504f3, kMinNormal = 0x00800000, kNormals = 0x7f000000;
    constexpr float kFit[] = {2.88539004f, 0.961798847f, 0.576714516f, 0.431733012f};
    const auto f = [&](Op op, Opnd a, Opnd b) {
        const Opnd r = vtmp(Type::kF);
        emit(op, r, a, b);
        return r;
    };
    const auto u = [&](Op op, Opnd a, uint32_t b) {
        const Opnd r = vtmp(Type::kUD);
        emit(op, r, a, imm(b, Type::kUD));
        return r;
    };
    const auto k = [&](float v) { return imm(__builtin_bit_cast(uint32_t, v), Type::kF); };
    x = whole(x);
    const Opnd bits = typed(x, Type::kUD), moved = u(Op::kAdd, bits, kOne - kRoot), log = vtmp(Type::kF), inv = vtmp(Type::kF), e = vtmp(Type::kF);
    emit(Op::kMov, e, u(Op::kShr, moved, 23));
    const Opnd m = typed(u(Op::kAdd, u(Op::kAnd, moved, 0x7fffff), kRoot), Type::kF);
    math(kMathInv, inv, f(Op::kAdd, m, k(1)));
    const Opnd s = f(Op::kMul, f(Op::kAdd, m, k(-1)), inv), z = f(Op::kMul, s, s);
    Opnd sum = k(kFit[3]);
    for (int i = 2; i >= 0; --i) sum = f(Op::kAdd, f(Op::kMul, z, sum), k(kFit[i]));
    const Opnd r = vtmp(Type::kF);
    emit(Op::kMad, r, f(Op::kAdd, e, k(-127)), s, sum);
    math(kMathLog, log, x);
    cmp(kCmL, u(Op::kAdd, bits, 0u - kMinNormal), imm(kNormals, Type::kUD));
    VInst& v = emit(Op::kSel, d, r, log);
    v.i.pred = kPredNormal, v.i.sat = sat;
}

void Isel::pmov(Opnd d, Opnd s) {
    VInst& v = emit(Op::kMov, d, s);
    v.i.pred = kPredNormal, v.partial = true;
}

// Dword times the low word of w, which Gfx6 takes as the first operand and not as an immediate
void Isel::mul_word(Opnd d, Opnd a, Opnd w) {
    if (g.verx10 >= 70) return (void)emit(Op::kMul, d, a, w);
    if (w.r.is_imm()) {
        w = materialize(imm(static_cast<uint32_t>(w.r.imm), Type::kUD));
        w.r = region(retype(w.r, Type::kUW), 16, 8, 2);
    }
    emit(Op::kMul, d, w, a);
}

// Results of a mask or a shift show it, which is enough for the digits of lower_doubles()
void Isel::note_words(const S::Inst& in) {
    const S::OpClass cls = S::op_info(in.op).cls;
    if (cls == S::OpClass::kCtl) ++block;
    if (in.dst.file != S::File::kTemp || in.dst.rel != S::kNoRel || array_of(in.dst.index)) return;
    const auto bounded = [&](const S::Src& s, uint32_t c, uint32_t least, uint32_t most) {
        const uint32_t v = s.file == S::File::kImm ? m.imm[s.index * 4 + S::swz_comp(s.swizzle, c)] : 0u;
        return s.file == S::File::kImm && v >= least && v <= most;
    };
    uint32_t found = 0; // before the write: sources may be the old value
    for (uint32_t c = 0; c < 4; ++c) {
        const bool word = in.op == S::Op::kAnd    ? bounded(in.src[0], c, 0, 0xffff) || bounded(in.src[1], c, 0, 0xffff) || is_word(in.src[0], c) || is_word(in.src[1], c)
                          : in.op == S::Op::kUShr ? bounded(in.src[1], c, 16, 31) || is_word(in.src[0], c)
                                                  : in.op == S::Op::kMov && is_word(in.src[0], c);
        found |= uint32_t{word} << c;
    }
    const uint8_t mask = S::double_result(in.op) ? S::double_words(in.dst.mask) : in.dst.mask;
    for (uint32_t c = 0; c < 4; ++c)
        if (mask >> c & 1) words[in.dst.index * 4 + c] = found >> c & 1 ? block : 0;
}

bool Isel::is_word(const S::Src& s, uint32_t comp) const {
    return s.file == S::File::kTemp && s.rel == S::kNoRel && !s.neg && !s.abs && words[s.index * 4 + S::swz_comp(s.swizzle, comp)] == block;
}

// D x D -> low 32 bits on Gen12 without a dword multiplier (fs_visitor::lower_mul_dword_inst).
void Isel::imul(Opnd d, Opnd a, Opnd b, bool word_a, bool word_b) {
    const Opnd lo = vtmp(Type::kUD), hi = vtmp(Type::kUD);
    a = typed(a, Type::kUD);
    if (a.r.is_imm() && b.r.is_imm()) {
        emit(Op::kMov, typed(d, Type::kUD), imm(static_cast<uint32_t>(a.r.imm * b.r.imm), Type::kUD));
        return;
    }
    if (a.r.is_imm() && !b.r.is_imm()) { // the halves are taken from b, which alone may be immediate
        const Opnd t = a;
        a = typed(b, Type::kUD), b = t;
    } else if (word_a && !word_b && !b.r.is_imm()) {
        const Opnd t = a;
        a = typed(b, Type::kUD), b = t, word_b = true;
    }
    if (a.r.is_imm() || a.r.neg || a.r.abs) a = materialize(a); // Wa_1604601757: no modifiers with a word source
    if (b.r.is_imm()) {
        const uint32_t k = static_cast<uint32_t>(b.r.imm);
        if (!(k & (k - 1))) { // 0 or a power of two
            if (k) emit(Op::kShl, typed(d, Type::kUD), a, imm(static_cast<uint32_t>(__builtin_ctz(k)), Type::kUD));
            else emit(Op::kMov, typed(d, Type::kUD), imm(0, Type::kUD));
            return;
        }
        if (k <= 0xffff) {
            mul_word(typed(d, Type::kUD), a, imm(k, Type::kUW));
            return;
        }
        mul_word(lo, a, imm(b.r.imm & 0xffff, Type::kUW));
        mul_word(hi, a, imm(b.r.imm >> 16, Type::kUW));
    } else {
        if (b.r.neg || b.r.abs) b = materialize(b);
        Opnd b0 = b, b1 = b;
        const bool one = b.r.width == 1 && !b.r.vstride && !b.r.hstride; // uniform: one value for all channels
        auto words = [&](Reg r) { return one ? scalar(r) : region(r, 16, 8, 2); };
        b0.r = words(retype(b.r, Type::kUW));
        if (word_b) return mul_word(typed(d, Type::kUD), a, b0);
        b1.r = words(offset(retype(b.r, Type::kUW), 2, g.grf_bytes));
        mul_word(lo, a, b0);
        mul_word(hi, a, b1);
    }
    Opnd lw = lo, hw = hi;
    lw.r = region(offset(retype(lo.r, Type::kUW), 2, g.grf_bytes), 16, 8, 2);
    hw.r = region(retype(hi.r, Type::kUW), 16, 8, 2);
    Opnd ld = lo;
    ld.r = offset(retype(lo.r, Type::kUW), 2, g.grf_bytes), ld.r.hstride = 2;
    VInst& add = emit(Op::kAdd, ld, lw, hw);
    add.partial = true;
    emit(Op::kMov, typed(d, Type::kUD), lo);
}

// Integer division, SIMD8 at most, through the math unit (Gen12.0 keeps INT DIV; Mesa lowers it in NIR only from 12.5).
// The IR defines x / 0 = 0, x % 0 = 0, INT_MIN / -1 = INT_MIN, x % -1 = 0 independent of the hardware.
void Isel::idiv(Opnd d, Opnd a, Opnd b, bool sign, bool rem) {
    const Type t = sign ? Type::kD : Type::kUD;
    a = typed(a, t), b = typed(b, t);
    if (a.r.is_imm() || a.r.neg || a.r.abs) a = materialize(a);
    if (b.r.is_imm() || b.r.neg || b.r.abs) b = materialize(b);
    if (g.verx10 < 70) a = whole(a);
    // Gfx12.5 removed the MATH integer divide functions: exact 32-bit restoring division.
    if (g.verx10 >= 125) {
        const Opnd oa = a, ob = b;
        const auto mag = [&](Opnd x) {
            Opnd s = typed(x, Type::kUD), nx = vtmp(Type::kUD), m = vtmp(Type::kUD);
            s.r.neg = !s.r.neg;
            emit(Op::kMov, nx, s);
            emit(Op::kMov, m, typed(x, Type::kUD));
            cmp(kCmL, x, imm(0, Type::kD));
            pmov(m, nx);
            return m;
        };
        const Opnd ua = sign ? mag(oa) : typed(oa, Type::kUD);
        const Opnd ub = sign ? mag(ob) : typed(ob, Type::kUD);
        const Opnd den = vtmp(Type::kUD);
        emit(Op::kMov, den, ub);
        cmp(kCmZ, ub, imm(0, Type::kUD));
        pmov(den, imm(1, Type::kUD));
        Opnd q = vtmp(Type::kUD), r = vtmp(Type::kUD);
        emit(Op::kMov, q, imm(0, Type::kUD));
        emit(Op::kMov, r, imm(0, Type::kUD));
        for (int bit = 31; bit >= 0; --bit) {
            emit(Op::kShl, r, r, imm(1, Type::kUD));
            const Opnd t1 = vtmp(Type::kUD), rr = vtmp(Type::kUD), qb = vtmp(Type::kUD);
            if (bit) emit(Op::kShr, t1, ua, imm(static_cast<uint32_t>(bit), Type::kUD));
            else emit(Op::kMov, t1, ua);
            emit(Op::kAnd, t1, t1, imm(1, Type::kUD));
            emit(Op::kOr, r, r, t1);
            Opnd neg = den;
            neg.r.neg = true;
            emit(Op::kAdd, rr, r, neg);
            emit(Op::kAdd, qb, q, imm(1u << bit, Type::kUD));
            cmp(kCmGe, r, den);
            pmov(r, rr);
            pmov(q, qb);
        }
        Opnd res = rem ? r : q;
        if (sign) {
            Opnd sres = res;
            sres.r.neg = true;
            const Opnd neg = vtmp(Type::kUD);
            emit(Op::kMov, neg, sres);
            if (rem) {
                cmp(kCmL, oa, imm(0, Type::kD));
            } else {
                const Opnd sg = vtmp(Type::kUD);
                emit(Op::kXor, sg, typed(oa, Type::kUD), typed(ob, Type::kUD));
                cmp(kCmL, typed(sg, Type::kD), imm(0, Type::kD));
            }
            pmov(res, neg);
            cmp(kCmZ, ob, imm(0, Type::kD));
        } else {
            cmp(kCmZ, ob, imm(0, Type::kUD));
        }
        pmov(res, imm(0, Type::kUD));
        emit(Op::kMov, typed(d, t), typed(res, t));
        return;
    }
    // safe divisor: 1 where b == 0 (and b == -1 when signed)
    const Opnd sb = vtmp(t), q = vtmp(t);
    emit(Op::kMov, sb, b);
    cmp(kCmZ, b, imm(0, t));
    pmov(sb, imm(1, t));
    if (sign) {
        cmp(kCmZ, b, imm(0xffffffffu, t));
        pmov(sb, imm(1, t));
    }
    for (uint32_t h = 0; h < chunks; ++h) width(emit(Op::kMath, part(q, h), part(a, h), part(sb, h)), 8, 8 * h).i.cmod = rem ? kMathIdivR : kMathIdivQ;
    cmp(kCmZ, b, imm(0, t));
    pmov(q, imm(0, t));
    if (sign) {
        cmp(kCmZ, b, imm(0xffffffffu, t));
        Opnd na = a;
        na.r.neg = true;
        pmov(q, rem ? imm(0, t) : na);
    }
    emit(Op::kMov, typed(d, t), q);
}

// Difference of two pixels of each quad, selected by align16 swizzles; SIMD8 on Gfx6
void Isel::quad_diff(Opnd d, Opnd s, uint32_t from, uint32_t to, bool sat) {
    Opnd a = s, b = s;
    a.r.neg = !a.r.neg, a.r.swizzle = static_cast<uint8_t>(from), b.r.swizzle = static_cast<uint8_t>(to);
    const bool old = g.verx10 < 70;
    for (uint32_t h = 0; h < (old ? wr : 1); ++h) {
        VInst& v = emit(Op::kAdd, part(d, h), part(a, h), part(b, h));
        v.i.align16 = true, v.i.sat = sat;
        if (old) width(v, 8, 8 * h);
    }
}

void Isel::alu(const S::Inst& in, uint32_t c, Opnd d) {
    const bool sat = in.dst.sat;
    // source modifiers apply to float class ops only (IR Src)
    const S::OpClass cls = S::op_info(in.op).cls;
    const bool fm = cls == S::OpClass::kF || cls == S::OpClass::kAny;
    auto F = [&](uint32_t k) { return fetch(in.src[k], c, Type::kF, fm); };
    auto D = [&](uint32_t k) { return fetch(in.src[k], c, Type::kD, false); };
    auto U = [&](uint32_t k) { return fetch(in.src[k], c, Type::kUD, false); };
    const Opnd df = typed(d, Type::kF), dd = typed(d, Type::kD), du = typed(d, Type::kUD);
    auto fin = [&](VInst& v) { v.i.sat = sat && v.i.dst.type == Type::kF; };
    auto bin = [&](Op op, Opnd dst, Opnd a, Opnd b) { fin(emit(op, dst, a, b)); };
    auto cmpd = [&](uint8_t cm, Opnd a, Opnd b) {
        // the mask is converted from the source type: a D result of F sources reads NaN -> 0
        VInst& v = emit(Op::kCmp, typed(d, a.r.type), a, b);
        v.i.cmod = cm;
    };
    auto selc = [&](uint8_t cm, Opnd dst, Opnd a, Opnd b) {
        VInst& v = emit(Op::kSel, dst, a, b);
        v.i.cmod = cm, fin(v);
    };
    switch (in.op) {
    case S::Op::kMov: {
        const Opnd s = fetch(in.src[0], c, sat ? Type::kF : Type::kUD, true);
        fin(emit(Op::kMov, sat ? df : du, s));
        break;
    }
    case S::Op::kSel: {
        const Opnd cnd = fetch(in.src[0], c, Type::kUD, true);
        const Opnd x = fetch(in.src[1], c, Type::kUD, true), y = fetch(in.src[2], c, Type::kUD, true);
        cmp(kCmNz, cnd.r.is_imm() ? materialize(cnd) : cnd, imm(0, Type::kUD));
        Opnd a = x, b = y;
        if (a.r.is_imm()) a = materialize(a);
        VInst& v = emit(Op::kSel, sat ? df : du, sat ? typed(a, Type::kF) : a, sat ? typed(b, Type::kF) : b);
        v.i.pred = kPredNormal, fin(v);
        break;
    }
    case S::Op::kAdd: bin(Op::kAdd, df, F(0), F(1)); break;
    case S::Op::kMul: bin(Op::kMul, df, F(0), F(1)); break;
    case S::Op::kMad: fin(emit(Op::kMad, df, F(2), F(0), F(1))); break; // Gen MAD: src0 + src1 * src2
    case S::Op::kDiv: {
        const Opnd r = vtmp(Type::kF);
        math(kMathInv, r, F(1));
        bin(Op::kMul, df, F(0), r);
        break;
    }
    case S::Op::kMin: selc(kCmL, df, F(0), F(1)); break;
    case S::Op::kMax: selc(kCmGe, df, F(0), F(1)); break;
    case S::Op::kRcp: case S::Op::kRsq: case S::Op::kSqrt: case S::Op::kExp2: case S::Op::kLog2:
    case S::Op::kSin: case S::Op::kCos: {
        uint8_t fn = 0;
        math_op(in.op, fn);
        if (fn == kMathLog && g.verx10 < 70) {
            log2_60(df, F(0), sat);
            break;
        }
        math(fn, df, F(0), sat);
        break;
    }
    case S::Op::kPow: {
        // exp2(log2(a) * b): Mesa lowers fpow on Gfx12 (brw_compiler.c lower_fpow)
        const Opnd l = vtmp(Type::kF), t = vtmp(Type::kF);
        math(kMathLog, l, F(0));
        emit(Op::kMul, t, l, F(1));
        math(kMathExp, df, t, sat);
        break;
    }
    case S::Op::kFloor: fin(emit(Op::kRndd, df, F(0))); break;
    case S::Op::kCeil: {
        const Opnd t = vtmp(Type::kF);
        Opnd a = F(0);
        a.r.neg = !a.r.neg;
        emit(Op::kRndd, t, a);
        Opnd nt = t;
        nt.r.neg = true;
        fin(emit(Op::kMov, df, nt));
        break;
    }
    case S::Op::kFract: fin(emit(Op::kFrc, df, F(0))); break;
    case S::Op::kTrunc: fin(emit(Op::kRndz, df, F(0))); break;
    case S::Op::kRound: fin(emit(Op::kRnde, df, F(0))); break;
    case S::Op::kSign: {
        // +-1.0 with the sign of x; 0.0 for +-0 and NaN, decided on the bit pattern
        Opnd x = F(0);
        if (x.r.neg || x.r.abs || x.r.is_imm()) x = materialize(x);
        const Opnd xu = typed(x, Type::kUD), mag = vtmp(Type::kUD), r = vtmp(Type::kUD);
        emit(Op::kAnd, mag, xu, imm(0x7fffffffu, Type::kUD));
        emit(Op::kAnd, r, xu, imm(0x80000000u, Type::kUD));
        emit(Op::kOr, r, r, imm(0x3f800000u, Type::kUD));
        cmp(kCmZ, mag, imm(0, Type::kUD));
        pmov(r, imm(0, Type::kUD));
        cmp(kCmG, mag, imm(0x7f800000u, Type::kUD));
        pmov(r, imm(0, Type::kUD));
        fin(emit(Op::kMov, df, typed(r, Type::kF)));
        break;
    }
    case S::Op::kDdx: case S::Op::kDdy: {
        const Opnd a = F(0);
        if (m.stage != S::Stage::kFragment) {
            emit(Op::kMov, df, imm(0, Type::kF));
            break;
        }
        const Opnd s = a.r.vstride ? a : materialize(a);
        if (g.verx10 < 80) { // the regions below fail in compressed instructions (elk generate_ddx)
            const bool x = in.op == S::Op::kDdx;
            quad_diff(df, s, x ? 0xa0 : 0x44, x ? 0xf5 : 0xee, sat); // xxzz, yyww and xyxy, zwzw
        } else if (in.op == S::Op::kDdx) {
            // fine: pixels 0/1 get p1 - p0, pixels 2/3 get p3 - p2 (generate_ddx, <2;2,0>)
            Opnd s0 = s, s1 = s;
            s0.r = region(offset(s.r, 4, g.grf_bytes), 2, 2, 0), s1.r = region(s.r, 2, 2, 0);
            s1.r.neg = !s1.r.neg;
            fin(emit(Op::kAdd, df, s0, s1));
        } else {
            // fine on Gfx11+: two SIMD4 adds over <0;2,1> (generate_ddy)
            const Opnd t = vtmp(Type::kF);
            for (uint32_t q = 0; q < simd; q += 4) {
                Opnd dg = t, a0 = s, a2 = s;
                dg.r = offset(t.r, q * 4, g.grf_bytes);
                a0.r = region(offset(s.r, q * 4, g.grf_bytes), 0, 2, 1), a2.r = region(offset(s.r, (q + 2) * 4, g.grf_bytes), 0, 2, 1);
                a0.r.neg = !a0.r.neg;
                width(emit(Op::kAdd, dg, a0, a2), 4, q).partial = q % 8 != 0;
            }
            fin(emit(Op::kMov, df, t));
        }
        break;
    }
    case S::Op::kSlt: cmpd(kCmL, F(0), F(1)); break;
    case S::Op::kSle: cmpd(kCmLe, F(0), F(1)); break;
    case S::Op::kSeq: cmpd(kCmZ, F(0), F(1)); break;
    case S::Op::kSne: cmpd(kCmNz, F(0), F(1)); break;
    case S::Op::kSge: cmpd(kCmGe, F(0), F(1)); break;
    case S::Op::kSgt: cmpd(kCmG, F(0), F(1)); break;
    case S::Op::kIAdd: emit(Op::kAdd, dd, D(0), D(1)); break;
    case S::Op::kISub: {
        Opnd b = D(1);
        if (b.r.is_imm()) {
            b = imm(0u - b.r.imm, Type::kD);
        } else {
            b.r.neg = true;
        }
        emit(Op::kAdd, dd, D(0), b);
        break;
    }
    case S::Op::kIMul: imul(dd, D(0), D(1), is_word(in.src[0], c), is_word(in.src[1], c)); break;
    case S::Op::kINeg: {
        Opnd a = D(0);
        if (a.r.is_imm()) a = materialize(a);
        a.r.neg = true;
        emit(Op::kMov, dd, a);
        break;
    }
    case S::Op::kIAbs: {
        Opnd a = D(0);
        if (a.r.is_imm()) a = materialize(a);
        a.r.abs = true;
        emit(Op::kMov, dd, a);
        break;
    }
    case S::Op::kIMin: selc(kCmL, dd, D(0), D(1)); break;
    case S::Op::kIMax: selc(kCmGe, dd, D(0), D(1)); break;
    case S::Op::kUMin: selc(kCmL, du, U(0), U(1)); break;
    case S::Op::kUMax: selc(kCmGe, du, U(0), U(1)); break;
    case S::Op::kIDiv: idiv(d, D(0), D(1), true, false); break;
    case S::Op::kUDiv: idiv(d, U(0), U(1), false, false); break;
    case S::Op::kIMod: idiv(d, D(0), D(1), true, true); break;
    case S::Op::kUMod: idiv(d, U(0), U(1), false, true); break;
    case S::Op::kShl: emit(Op::kShl, du, U(0), U(1)); break;
    case S::Op::kIShr: emit(Op::kAsr, dd, D(0), U(1)); break;
    case S::Op::kUShr: emit(Op::kShr, du, U(0), U(1)); break;
    case S::Op::kAnd: emit(Op::kAnd, du, U(0), U(1)); break;
    case S::Op::kOr: emit(Op::kOr, du, U(0), U(1)); break;
    case S::Op::kXor: emit(Op::kXor, du, U(0), U(1)); break;
    case S::Op::kNot: emit(Op::kNot, du, U(0)); break;
    case S::Op::kILt: cmpd(kCmL, D(0), D(1)); break;
    case S::Op::kIGe: cmpd(kCmGe, D(0), D(1)); break;
    case S::Op::kIEq: cmpd(kCmZ, U(0), U(1)); break;
    case S::Op::kINe: cmpd(kCmNz, U(0), U(1)); break;
    case S::Op::kULt: cmpd(kCmL, U(0), U(1)); break;
    case S::Op::kUGe: cmpd(kCmGe, U(0), U(1)); break;
    case S::Op::kI2F: emit(Op::kMov, df, D(0)); break;
    case S::Op::kU2F: emit(Op::kMov, df, U(0)); break;
    // the hardware saturates and makes 0 of NaN (PRM, Float to Integer)
    case S::Op::kF2I: emit(Op::kMov, dd, F(0)); break;
    case S::Op::kF2U: emit(Op::kMov, du, F(0)); break;
    default: fail("unsupported ALU op"); break;
    }
}

// ------------------------------------------------------------------------------------------- flow

bool Isel::in_loop() const {
    for (const Flow& f : flow)
        if (f.loop) return true;
    return false;
}

// Code after a RET runs only for lanes that did not return
void Isel::open_guard() {
    cmp(kCmZ, vreg(ret_v, Type::kUD), imm(0, Type::kUD));
    emit(Op::kIf, Opnd{null_reg(Type::kD), kNoV}).i.pred = kPredNormal;
    ++(flow.empty() ? top_guards : flow.back().guards);
}

void Isel::close_guards() {
    uint32_t& g = flow.empty() ? top_guards : flow.back().guards;
    for (; g; --g) emit(Op::kEndif, Opnd{null_reg(Type::kD), kNoV});
}

void Isel::flow_end(bool loop) {
    if (flow.empty() || flow.back().loop != loop) return fail("unbalanced control flow");
    close_guards();
    emit(loop ? Op::kWhile : Op::kEndif, Opnd{null_reg(Type::kD), kNoV});
    const bool ret = flow.back().ret;
    flow.pop();
    if (!ret) return;
    // lanes that returned inside were re-enabled by ENDIF / WHILE
    if (in_loop()) {
        cmp(kCmNz, vreg(ret_v, Type::kUD), imm(0, Type::kUD));
        emit(Op::kBreak, Opnd{null_reg(Type::kD), kNoV}).i.pred = kPredNormal;
    } else {
        open_guard();
    }
}

// ------------------------------------------------------------------------------------------- driver

void Isel::inst(const S::Inst& in) {
    const S::OpInfo& oi = S::op_info(in.op);
    pulled.clear(), gs.used.clear(), tess.used.clear();
    switch (in.op) {
    case S::Op::kNop: return;
    case S::Op::kIf: {
        Opnd c = fetch(in.src[0], 0, Type::kUD, false);
        if (c.r.is_imm()) c = materialize(c);
        cmp(kCmNz, c, imm(0, Type::kUD));
        VInst& v = emit(Op::kIf, Opnd{null_reg(Type::kD), kNoV});
        v.i.pred = kPredNormal;
        flow.push({false, false, 0});
        return;
    }
    case S::Op::kElse:
        if (flow.empty() || flow.back().loop) return fail("ELSE outside IF");
        close_guards();
        emit(Op::kElse, Opnd{null_reg(Type::kD), kNoV});
        return;
    case S::Op::kEndIf: return flow_end(false);
    case S::Op::kLoop:
        emit(Op::kDo, Opnd{null_reg(Type::kD), kNoV});
        flow.push({true, false, 0});
        return;
    case S::Op::kEndLoop: return flow_end(true);
    case S::Op::kBreak: emit(Op::kBreak, Opnd{null_reg(Type::kD), kNoV}); return;
    case S::Op::kCont: emit(Op::kCont, Opnd{null_reg(Type::kD), kNoV}); return;
    case S::Op::kKill: case S::Op::kDemote: kill(in); return;
    case S::Op::kEmit: g.verx10 < 70 ? gs6(in) : gs_emit(in.unit); return;
    case S::Op::kEndPrim: gs_end_prim(); return;
    case S::Op::kLdG: case S::Op::kStG: case S::Op::kLdS: case S::Op::kStS: mem_access(in); return;
    case S::Op::kAtomG: case S::Op::kAtomS: mem_atomic(in); return;
    case S::Op::kLdImg: case S::Op::kStImg: case S::Op::kAtomImg: image(in); return;
    case S::Op::kBarrier: barrier(); return;
    case S::Op::kMemBar: fence(); return;
    case S::Op::kOrder:
        if (g.verx10 >= 70) return fail("ordered access");
        ordered = true;
        return;
    case S::Op::kRet:
        if (flow.empty()) {
            returned = true;
            return;
        }
        emit(Op::kMov, vreg(ret_v, Type::kUD), imm(~0u, Type::kUD));
        for (Flow& f : flow) f.ret = true;
        if (in_loop()) emit(Op::kBreak, Opnd{null_reg(Type::kD), kNoV});
        else open_guard();
        return;
    default: break;
    }
    if (oi.cls == S::OpClass::kTex) return tex(in);
    if (S::is_interp(in.op)) return interpolate(in);
    if (fp.on && S::is_double(in.op)) return dbl_op(in);

    if (in.op == S::Op::kVoteAny) {
        const Opnd r = vote(in);
        for (uint32_t c = 0; c < 4; ++c)
            if (in.dst.mask >> c & 1) store(in.dst, c, r);
        return;
    }

    uint8_t mask = in.dst.mask & S::kMaskAll;
    const bool dp = in.op == S::Op::kDp2 || in.op == S::Op::kDp3 || in.op == S::Op::kDp4;
    const bool packed = in.dst.file == S::File::kTemp && (dbl_lives(in.dst.index, 0) || dbl_lives(in.dst.index, 1));
    const bool via_tmp = in_memory(in.dst) || packed || overlaps(in);
    Opnd res[4];
    if (dp) {
        const uint32_t nc = in.op == S::Op::kDp2 ? 2 : in.op == S::Op::kDp3 ? 3 : 4;
        Opnd acc = vtmp(Type::kF);
        emit(Op::kMul, acc, fetch(in.src[0], 0, Type::kF, true), fetch(in.src[1], 0, Type::kF, true));
        for (uint32_t k = 1; k < nc; ++k) {
            const Opnd nx = vtmp(Type::kF);
            emit(Op::kMad, nx, acc, fetch(in.src[0], k, Type::kF, true), fetch(in.src[1], k, Type::kF, true));
            acc = nx;
        }
        for (uint32_t c = 0; c < 4; ++c)
            if (mask >> c & 1) res[c] = acc;
    } else {
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(mask >> c & 1)) continue;
            res[c] = via_tmp ? vtmp(Type::kUD) : dst_comp(in.dst, c);
            alu(in, c, res[c]);
        }
        if (!via_tmp) return;
    }
    for (uint32_t c = 0; c < 4; ++c) {
        if (!(mask >> c & 1)) continue;
        Opnd v = res[c];
        if (dp && in.dst.sat) {
            const Opnd s = vtmp(Type::kF);
            emit(Op::kMov, s, typed(v, Type::kF)).i.sat = true;
            v = s;
        }
        store(in.dst, c, v);
    }
}

// f0.0 gets the running channels with s0.x != 0, all others stay off in it
Opnd Isel::vote(const S::Inst& x) {
    Opnd v = fetch(x.src[0], 0, Type::kUD, false);
    if (v.r.is_imm()) v = materialize(v);
    once(emit(Op::kMov, Opnd{flag(0), kNoV}, imm(0, Type::kUW)));
    cmp(kCmNz, v, imm(0, Type::kUD));
    const Opnd mask = vtmp(Type::kUD);
    once(emit(Op::kMov, mask, Opnd{flag(0), kNoV}));
    Opnd all = mask;
    all.r = scalar(mask.r);
    if (p.kills) { // without the pixels discarded before
        const Opnd on = vtmp(Type::kUD);
        once(emit(Op::kMov, on, Opnd{flag(live_flag), kNoV}));
        Opnd a = on;
        a.r = scalar(on.r);
        const Opnd both = vtmp(Type::kUD);
        once(emit(Op::kAnd, both, all, a));
        all = both, all.r = scalar(both.r);
    }
    const Opnd r = vtmp(Type::kD);
    emit(Op::kCmp, r, typed(all, Type::kD), imm(0, Type::kD)).i.cmod = kCmNz;
    return r;
}

const char* Isel::run() {
    const uint32_t nt = m.temps, no = static_cast<uint32_t>(m.outputs.size());
    if (!tv.resize(size_t{nt} * 4) || !words.resize(size_t{nt} * 4) || !ov.resize(size_t{no} * 4)) return "out of memory";
    for (uint32_t& v : tv) v = kNoV;
    for (uint32_t& v : ov) v = kNoV;
    if (m.stage == S::Stage::kCompute) {
        const uint64_t n = uint64_t{m.local_size[0]} * m.local_size[1] * m.local_size[2];
        p.simd = simd, p.sets = cs_sets(m, o, simd), p.many_threads = n > simd * p.sets;
        if (n > uint64_t{simd} * p.sets * max_cs_threads(o)) return "workgroup needs too many threads";
    }
    for (const S::StorageBuf& b : m.sbufs) p.sbuf_mask |= 1u << b.binding;
    if (const char* e = plan_constants()) return e;
    if (const char* e = prologue()) return e;
    plan_scratch();
    fp.on = S::double_ops(m) && g.has(Type::kDF);
    if (fp.on && (!fp.held.resize((size_t{nt} + m.inputs.size()) * 2) || !dbl_plan())) return "out of memory";
    if (err) return err;
    // outputs start at 0 like the IR defines
    const bool control = m.stage == S::Stage::kTessCtrl; // whose outputs are in the URB
    for (uint32_t o = 0; o < no && !control; ++o)
        for (uint32_t c = 0; c < 4; ++c) emit(Op::kMov, vreg(out_v(o, c), Type::kUD), imm(0, Type::kUD));
    {
        uint32_t d = 0;
        for (const S::Inst& in : m.code) {
            d += in.op == S::Op::kIf || in.op == S::Op::kLoop;
            d -= d && (in.op == S::Op::kEndIf || in.op == S::Op::kEndLoop);
            if (in.op == S::Op::kRet && d && ret_v == kNoV) {
                ret_v = new_v(wr);
                emit(Op::kMov, vreg(ret_v, Type::kUD), imm(0, Type::kUD));
            }
        }
    }
    for (const S::Inst& in : m.code) {
        if (err) break;
        if (g.verx10 < 70 && in.op == S::Op::kEmit && in.unit == static_cast<uint8_t>(Gs6::kTail)) returned = false;
        if (returned) continue;
        if (fp.on) dbl_flow(in);
        fp.on && !S::is_double(in.op) ? dbl_other(in) : inst(in);
        note_words(in);
        S::Dst d = in.dst;
        d.mask = written(in);
        if (control && d.file == S::File::kOutput && !err) hs_store(d);
    }
    if (err) return err;
    if (!flow.empty()) return "unbalanced control flow";
    close_guards();
    return epilogue();
}

} // namespace fb::xe::eu::cg
