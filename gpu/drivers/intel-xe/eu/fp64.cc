// Intel shader compiler: operations on doubles, in registers of 8 packed doubles
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// IR registers keep doubles as two dwords per channel, while the execution units take them side by side. Temps and inputs
// are therefore remembered in packed form, too, from where they are computed or first read up to their next write. The
// dwords are always written, and dead code elimination removes those that nobody reads. Values that control flow brings
// together would be packed again, so temps where this costs more than access to single dwords live in packed form only.
//
// Haswell PRM, 3D-Media-GPGPU Engine: an instruction writes at most two registers, where it also reads two of each source
// that is no scalar. Conversions from 32 bits thus take two halves, those to 32 bits write every other dword.

#include "drivers/intel-xe/eu/isel.h"

namespace fb::xe::eu::cg {

namespace S = gpu::shader;

namespace {

Reg packed(Type t) { return region(grf(0, t), 4, 4, 1); }

// Channels c to c + 3 of an operand
Opnd quad(Opnd o, uint32_t c, const Gen& g) {
    Reg& r = o.r;
    if (!r.is_grf() || (!r.vstride && !r.hstride)) return o;
    const uint32_t w = r.width, v = r.vstride;
    r = offset(r, (c / w * v + c % w * r.hstride) * type_size(r.type), g.grf_bytes);
    if (w > 4) r = region(r, 4u * r.hstride, 4, r.hstride);
    return o;
}

bool uniform(const Reg& r) { return r.is_grf() && !r.vstride && r.width == 1 && !r.hstride; }

bool same(const Opnd& a, const Opnd& b) {
    return a.v == b.v && a.r.file == b.r.file && a.r.nr == b.r.nr && a.r.subnr == b.r.subnr && a.r.imm == b.r.imm;
}

} // namespace

uint32_t native_doubles(const Gen& g) {
    static constexpr S::Op kOps[] = {S::Op::kDAdd, S::Op::kDMul, S::Op::kDMad, S::Op::kDMin, S::Op::kDMax,
                                     S::Op::kF2D,  S::Op::kI2D,  S::Op::kU2D,  S::Op::kDLt,  S::Op::kDGe,
                                     S::Op::kDEq,  S::Op::kDNe,  S::Op::kD2F,  S::Op::kD2I,  S::Op::kD2U};
    uint32_t set = 0;
    for (const S::Op op : kOps) set |= S::double_bit(op);
    if (g.verx10 == 75) set |= S::double_bit(S::Op::kDFma); // MAD rounds once, measured as well
    // Ivy Bridge DF operands count in dwords with doubled regions (IVB vol. 4 part 3 p.13): not emitted yet
    return g.has(Type::kDF) && g.verx10 != 70 ? set : 0;
}
// Below 2^-23 on Haswell for all mantissas, the PRM states none (docs/intel-gen6.md)
float start_error(const Gen& g) { return g.verx10 == 75 ? 0x1p-22f : 0x1p-14f; }

Inst keep_denormals(uint32_t bits) {
    Inst i;
    i.op = Op::kOr, i.exec = 1, i.nomask = true, i.thread_ctrl = kThreadSwitch;
    i.dst = arf(kArfControl, Type::kUD), i.src[0] = scalar(i.dst), i.src[1] = imm_ud(bits);
    return i;
}

Isel::Dbl Isel::dbl_new(Type t) {
    Dbl d;
    for (uint32_t h = 0; h < wr; ++h) d.h[h] = {packed(t), new_v(2)};
    return d;
}

bool Isel::dbl_lives(uint32_t t, uint32_t k) const { return fp.on && fp.home[t * 2 + k] != kNoV; }

Isel::Dbl Isel::dbl_home(uint32_t slot) const {
    Dbl d;
    for (uint32_t h = 0; h < wr; ++h) d.h[h] = {packed(Type::kDF), fp.home[slot] + h};
    d.set = true;
    return d;
}

Isel::Dbl Isel::dbl_copy(const Dbl& s) {
    const Dbl d = dbl_new(Type::kDF);
    dbl_mov(d, s);
    return d;
}

void Isel::dbl_mov(const Dbl& d, const Dbl& s) {
    for (uint32_t h = 0; h < wr; ++h) width(emit(Op::kMov, d.h[h], s.h[h]), 8, 8 * h);
}

// Dword w of the double in d, which keeps the other one
void Isel::dbl_put(const Dbl& d, uint32_t w, Opnd v, bool fresh) {
    for (uint32_t c = 0; c < simd; c += 4) {
        const Opnd to{region(grf(c / 4 % 2, Type::kUD, 4 * w), 8, 4, 2), d.h[c / 8].v};
        width(emit(Op::kMov, to, quad(typed(v, Type::kUD), c, g)), 4, c).partial = !fresh;
    }
}

// Place of double k of an operand among those remembered, kNoV for the others
uint32_t Isel::dbl_slot(S::File f, uint32_t index, uint32_t rel, uint32_t k) const {
    if (rel != S::kNoRel) return kNoV;
    if (f == S::File::kTemp) return array_of(index) ? kNoV : index * 2 + k;
    return f == S::File::kInput && !S::vertex_arrays(m.stage) ? (m.temps + index) * 2 + k : kNoV;
}

Isel::Dbl Isel::dbl_pack(Opnd lo, Opnd hi) {
    Dbl d;
    if (lo.r.is_imm() && hi.r.is_imm()) {
        d.h[0].r = imm_df(__builtin_bit_cast(double, lo.r.imm | hi.r.imm << 32)), d.h[1] = d.h[0];
    } else if (uniform(lo.r) && uniform(hi.r) && lo.v == hi.v && lo.r.nr == hi.r.nr && hi.r.subnr == lo.r.subnr + 4 &&
               !(lo.r.subnr % 8)) {
        d.h[0] = typed(lo, Type::kDF), d.h[1] = d.h[0];
    } else {
        d = dbl_new(Type::kDF);
        dbl_put(d, 0, lo, true), dbl_put(d, 1, hi, false);
    }
    return d;
}

// Double k of an operand
Isel::Dbl Isel::dbl_src(const S::Src& s, uint32_t k) {
    const uint32_t from = S::swz_comp(s.swizzle, k) & 1, slot = dbl_slot(s.file, s.index, s.rel, from);
    Dbl d;
    if (slot != kNoV && s.file == S::File::kTemp && fp.home[slot] != kNoV) {
        d = dbl_home(slot);
    } else if (slot != kNoV && fp.held[slot].set) {
        d = fp.held[slot];
    } else {
        S::Src w = s;
        w.swizzle = S::kSwzId, w.neg = w.abs = false;
        const Opnd lo = fetch_raw(w, 2 * from);
        d = dbl_pack(lo, fetch_raw(w, 2 * from + 1));
        if (slot != kNoV) fp.held[slot] = d, fp.held[slot].set = true;
    }
    for (Opnd& o : d.h) {
        if (o.r.is_imm()) {
            if (s.abs) o.r.imm &= ~0ull >> 1;
            if (s.neg) o.r.imm ^= 1ull << 63;
        } else {
            o.r.abs = s.abs, o.r.neg = s.neg;
        }
    }
    return d;
}

// Dword w of the packed doubles of half h
Opnd Isel::dbl_word(const Dbl& d, uint32_t h, uint32_t w) {
    Opnd o = d.h[h];
    if (o.r.is_imm()) return imm(static_cast<uint32_t>(o.r.imm >> 32 * w), Type::kUD);
    const bool one = uniform(o.r);
    o.r = offset(retype(o.r, Type::kUD), 4 * w, g.grf_bytes);
    o.r = one ? scalar(o.r) : region(o.r, 8, 4, 2);
    return o;
}

Opnd Isel::dbl_dword(const Dbl& d, uint32_t w, Opnd to) {
    for (uint32_t h = 0; h < wr; ++h) width(emit(Op::kMov, part(to, h), dbl_word(d, h, w)), 8, 8 * h);
    return to;
}

// Dword w of d as component c
void Isel::dbl_store(const S::Dst& to, uint32_t c, const Dbl& d, uint32_t w) {
    const bool packed = to.file == S::File::kTemp && dbl_lives(to.index, c / 2);
    if (in_memory(to) || packed) store(to, c, dbl_dword(d, w, vtmp(Type::kUD)));
    else dbl_dword(d, w, dst_comp(to, c));
}

// The result of an operation as double k of dst
void Isel::dbl_result(const S::Dst& to, uint32_t k, const Dbl& d) {
    const uint32_t slot = dbl_slot(to.file, to.index, to.rel, k);
    if (slot != kNoV && fp.home[slot] != kNoV) {
        const Dbl home = dbl_home(slot);
        if (d.h[0].v != home.h[0].v) dbl_mov(home, d);
        return;
    }
    for (uint32_t w = 0; w < 2; ++w) dbl_store(to, 2 * k + w, d, w);
    if (slot != kNoV) fp.held[slot] = d, fp.held[slot].set = true;
}

void Isel::dbl_op(const S::Inst& in) {
    const uint32_t ns = S::op_info(in.op).srcs;
    Op op = Op::kMov;
    uint8_t cm = 0;
    Type from = Type::kDF, to = Type::kDF;
    switch (in.op) {
    case S::Op::kDAdd: op = Op::kAdd; break;
    case S::Op::kDMul: op = Op::kMul; break;
    case S::Op::kDMad: case S::Op::kDFma: op = Op::kMad; break;
    case S::Op::kDMin: op = Op::kSel, cm = kCmL; break;
    case S::Op::kDMax: op = Op::kSel, cm = kCmGe; break;
    case S::Op::kDLt: op = Op::kCmp, cm = kCmL; break;
    case S::Op::kDGe: op = Op::kCmp, cm = kCmGe; break;
    case S::Op::kDEq: op = Op::kCmp, cm = kCmZ; break;
    case S::Op::kDNe: op = Op::kCmp, cm = kCmNz; break;
    case S::Op::kF2D: from = Type::kF; break;
    case S::Op::kI2D: from = Type::kD; break;
    case S::Op::kU2D: from = Type::kUD; break;
    case S::Op::kD2F: to = Type::kF; break;
    case S::Op::kD2I: to = Type::kD; break;
    case S::Op::kD2U: to = Type::kUD; break;
    default: return fail("operation on doubles not lowered");
    }
    Dbl res[2];
    for (uint32_t k = 0; k < 2; ++k) { // all before the first store, which may change an operand
        if (!(in.dst.mask >> k & 1)) continue;
        const uint32_t slot = S::double_result(in.op) ? dbl_slot(in.dst.file, in.dst.index, in.dst.rel, k) : kNoV;
        bool direct = slot != kNoV && fp.home[slot] != kNoV;
        for (uint32_t i = 0; i < ns && !k && in.dst.mask >> 1 & 1; ++i) { // read for the second double
            const uint32_t c = S::swz_comp(in.src[i].swizzle, 1);
            const bool other = from == Type::kDF ? c & 1 : c / 2;
            direct &= in.src[i].file != S::File::kTemp || in.src[i].index != in.dst.index || other;
        }
        Dbl& r = res[k] = direct ? dbl_home(slot) : dbl_new(to);
        if (to != Type::kDF)
            for (Opnd& o : r.h) o.r.hstride = 2;
        auto fin = [&](VInst& v) { v.i.cmod = cm, v.i.sat = in.dst.sat && S::double_result(in.op); };
        if (from != Type::kDF) {
            const Opnd s = typed(fetch_raw(in.src[0], k), from);
            const uint32_t n = s.r.is_imm() || uniform(s.r) ? 8 : 4;
            for (uint32_t c = 0; c < simd; c += n) {
                Opnd d = r.h[c / 8];
                d.r.nr = static_cast<uint8_t>(c / 4 % 2);
                fin(width(emit(op, d, quad(s, c, g)), n, c));
            }
            continue;
        }
        Dbl s[3];
        for (uint32_t i = 0; i < ns; ++i) {
            s[i] = dbl_src(in.src[i], k);
            if (op != Op::kMad || !(s[i].h[0].r.is_imm() || uniform(s[i].h[0].r))) continue;
            s[i] = dbl_copy(s[i]); // align16 has no region for one double in all channels
        }
        for (uint32_t h = 0; h < wr; ++h) {
            const Opnd a = s[0].h[h], b = s[1].h[h];
            VInst& v = op == Op::kMad ? emit(op, r.h[h], s[2].h[h], a, b) // src0 + src1 * src2
                       : in.op == S::Op::kDMin ? emit(op, r.h[h], b, a) : emit(op, r.h[h], a, b); // the first of equal ones
            fin(width(v, 8, 8 * h));
        }
    }
    dbl_forget(in.dst, written(in));
    for (uint32_t k = 0; k < 2; ++k)
        if (in.dst.mask >> k & 1) S::double_result(in.op) ? dbl_result(in.dst, k, res[k]) : dbl_store(in.dst, k, res[k], 0);
}

void Isel::dbl_forget(const S::Dst& d, uint32_t mask) {
    if (d.file != S::File::kTemp || d.rel != S::kNoRel) return; // arrays are not remembered
    for (uint32_t k = 0; k < 2; ++k)
        if (mask >> 2 * k & 3) fp.held[d.index * 2 + k].set = false;
}

// Both dwords of double k of the result are those of a double: its place in the source, kNoV when it is none
static bool whole_double(const S::Inst& in, uint32_t k, uint32_t& from) {
    const S::Src& s = in.src[0];
    const uint32_t c = S::swz_comp(s.swizzle, 2 * k);
    from = c / 2;
    return in.op == S::Op::kMov && !in.dst.sat && !s.neg && !s.abs && (in.dst.mask >> 2 * k & 3) == 3 && !(c & 1) &&
           S::swz_comp(s.swizzle, 2 * k + 1) == c + 1;
}

// Copies of doubles stay packed. All others write dwords, after which the packed form is out of date.
void Isel::dbl_other(const S::Inst& in) {
    if (in.dst.file != S::File::kTemp || in.dst.rel != S::kNoRel) return inst(in);
    Dbl same[2];
    const S::Src& s = in.src[0];
    uint32_t packs = 0;
    for (uint32_t k = 0; k < 2; ++k) {
        uint32_t from;
        if (!whole_double(in, k, from)) continue;
        const uint32_t slot = dbl_slot(s.file, s.index, s.rel, from);
        const bool far = slot != kNoV && s.file == S::File::kTemp && fp.home[slot] != kNoV, to = dbl_lives(in.dst.index, k);
        const bool pushed = s.file == S::File::kConst && s.rel == S::kNoRel && push_slot(s.buf, s.index) >= 0;
        const bool fixed = s.file == S::File::kImm || pushed;
        if (slot != kNoV && !far && fp.held[slot].set) same[k] = fp.held[slot];
        else if (far && to && s.index != in.dst.index) same[k] = dbl_home(slot);
        else if (far) same[k] = dbl_copy(dbl_home(slot));
        else if (fixed || to) same[k] = dbl_pack(fetch_raw(s, 2 * k), fetch_raw(s, 2 * k + 1));
        else continue;
        same[k].set = true, packs += to;
    }
    S::Inst rest = in;
    for (uint32_t k = 0; k < 2; ++k) // not through the dwords, which the copies above already read
        if (packs && same[k].set) rest.dst.mask &= static_cast<uint8_t>(~(3u << 2 * k));
    if (rest.dst.mask & S::kMaskAll || !packs) inst(rest);
    dbl_forget(in.dst, in.dst.mask);
    for (uint32_t k = 0; k < 2; ++k) {
        if (!same[k].set || dbl_slot(in.dst.file, in.dst.index, in.dst.rel, k) == kNoV) continue;
        if (packs) dbl_result(in.dst, k, same[k]);
        else fp.held[in.dst.index * 2 + k] = same[k];
    }
}

// Channels that skipped a block have nothing in the registers packed there. What holds at its start holds in all of them.
void Isel::dbl_flow(const S::Inst& in) {
    const size_t n = fp.held.size();
    auto top = [&] { return fp.saved.data() + fp.saved.size() - n; };
    auto keep = [&] { return fp.saved.append(fp.held.data(), n); };
    switch (in.op) {
    case S::Op::kIf:
        if (!keep()) fail("out of memory");
        return;
    case S::Op::kElse: // begins like the first branch, whose end waits for that of the second
        for (size_t i = 0; i < n && fp.saved.size() >= n; ++i) {
            const Dbl start = top()[i];
            top()[i] = fp.held[i], fp.held[i] = start;
        }
        return;
    case S::Op::kLoop: {
        uint32_t depth = 0;
        for (const S::Inst* x = &in; x < m.code.data() + m.code.size(); ++x) {
            depth += x->op == S::Op::kLoop, depth -= x->op == S::Op::kEndLoop;
            if (!depth) break;
            dbl_forget(x->dst, written(*x));
        }
        if (!keep()) fail("out of memory");
        return;
    }
    case S::Op::kEndIf: case S::Op::kEndLoop: {
        if (fp.saved.size() < n) return;
        for (size_t i = 0; i < n; ++i) {
            const Dbl &a = top()[i], &b = fp.held[i];
            if (in.op == S::Op::kEndLoop) fp.held[i] = a;
            else if (!a.set || !same(a.h[0], b.h[0])) fp.held[i].set = false;
        }
        fp.saved.resize(fp.saved.size() - n);
        return;
    }
    default: return;
    }
}

// Chooses the temps that live in packed form, by the instructions either form takes in all its accesses
bool Isel::dbl_plan() {
    const size_t n = size_t{m.temps} * 2;
    Vec<uint32_t> packs, writes, whole; // instructions that pack and unpack doubles, and that access dwords of packed ones
    Vec<uint8_t> index;                 // of arrays and buffers, read as they are
    uint32_t weight = 1, name = 0;
    if (!packs.resize(n) || !writes.resize(n) || !whole.resize(n) || !index.resize(m.temps) || !fp.home.resize(n)) return false;
    for (uint32_t& h : fp.home) h = kNoV;
    auto add = [&](Vec<uint32_t>& cost, uint32_t slot, uint32_t x) { cost[slot] += x * weight; };
    auto packed_at = [&](uint32_t slot) { fp.held[slot].h[0].v = name++, fp.held[slot].set = true; };
    for (const S::Inst& in : m.code) {
        dbl_flow(in);
        if (in.op == S::Op::kLoop && weight < 1u << 12) weight <<= 3;
        if (in.op == S::Op::kEndLoop && weight > 1) weight >>= 3;
        const uint32_t ns = S::op_info(in.op).srcs, mask = in.dst.mask & S::kMaskAll;
        const S::OpClass cls = S::op_info(in.op).cls;
        const bool dbl = S::double_sources(in.op), each = cls == S::OpClass::kAny || cls == S::OpClass::kI || cls == S::OpClass::kD;
        Dbl same[2];
        uint32_t from;
        for (uint32_t i = 0; i < ns; ++i) {
            const S::Src& s = in.src[i];
            if (s.rel != S::kNoRel) index[s.rel] = 1;
            if (s.file != S::File::kTemp || array_of(s.index)) continue;
            for (uint32_t c = 0; c < (dbl ? 2 : 4); ++c) {
                if (cls == S::OpClass::kCtl ? c != 0 : each && !(mask >> c & 1)) continue;
                const uint32_t at = S::swz_comp(s.swizzle, c), slot = s.index * 2 + (dbl ? at & 1 : at / 2);
                if (dbl) {
                    if (!fp.held[slot].set) add(packs, slot, 4), packed_at(slot);
                } else if (whole_double(in, c / 2, from)) {
                    same[c / 2] = fp.held[slot];
                } else {
                    add(whole, slot, 1);
                }
            }
        }
        if (in.dst.rel != S::kNoRel) index[in.dst.rel] = 1;
        if (in.dst.file != S::File::kTemp || array_of(in.dst.index)) continue;
        dbl_forget(in.dst, written(in));
        for (uint32_t k = 0; k < 2; ++k) {
            const uint32_t slot = in.dst.index * 2 + k, words = written(in) >> 2 * k & 3;
            if (!words) continue;
            if (S::double_result(in.op)) add(writes, slot, 2), packed_at(slot);
            else if (same[k].set) add(writes, slot, 2), add(whole, slot, 1), fp.held[slot] = same[k];
            else add(whole, slot, 2 * static_cast<uint32_t>(__builtin_popcount(words)));
        }
    }
    for (Dbl& d : fp.held) d = Dbl{};
    fp.saved.clear();
    for (uint32_t s = 0; s < n; ++s) {
        if (!packs[s] || packs[s] + writes[s] <= whole[s] || index[s / 2]) continue;
        fp.home[s] = new_v(2);
        if (wr > 1) new_v(2);
    }
    return !regs.failed();
}

} // namespace fb::xe::eu::cg
