// VideoCore IV shader compiler: instruction selection from the krnl shader IR, and the compile entry points
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/cg.h"

namespace fb::vc4 {
namespace cg {
namespace {

namespace sh = gpu::shader;
namespace rd = qpu::rd;
namespace wr = qpu::wr;
using gpu::Vec;
using qpu::BrCond;
using qpu::Sig;

constexpr uint32_t f2u(float f) { return __builtin_bit_cast(uint32_t, f); }
constexpr uint8_t kVarTag = 0x40; // vreg of an IR temp or output component
constexpr uint32_t kSignBit = 0x80000000u, kTrue = ~0u;

// VPM setups (reference guide pages 57, 59): horizontal vectors of 32 bit, row by row
constexpr uint32_t kVpmSetup32 = 1u << 12 | 1u << 11 | 2u << 8; // stride 1, horizontal, 32 bit
static_assert(kVpmSetup32 == 0x1a00); // Mesa vc4_qpu_emit.c
constexpr uint32_t kVpmReadBatch = 16;
// Vertex shaders run without a dispatch mask (Mesa vc4_program.c vc4_shader_state_create): vectors that no vertex uses may
// hold anything, and end their loops by this count
constexpr uint32_t kVertexLoopLimit = 1u << 18;
constexpr uint32_t kTmuBatch = 2; // lookups between two switches: half of the result FIFO's four (page 40)

struct FOpd {
    Opd o;
    bool neg = false;
};

struct Cf {
    bool loop;
    uint32_t id_a, id_b;   // if: else, endif ids; loop: continue, break ids
    uint32_t lbl_a, lbl_b; // if: else, endif labels; loop: top label
    bool has_else;
};

bool same(const Uniform& a, const Uniform& b) { return a.kind == b.kind && a.a == b.a && a.b == b.b && a.value == b.value; }

struct TexLayout {
    uint8_t dims;
    int8_t ref; // component of the shadow reference
    bool cube, rect, ok;
};
TexLayout tex_layout(sh::TexTarget t) {
    using T = sh::TexTarget;
    switch (t) {
    case T::k1D: return {1, -1, false, false, true};
    case T::k2D: return {2, -1, false, false, true};
    case T::kCube: return {3, -1, true, false, true};
    case T::kRect: return {2, -1, false, true, true};
    case T::kShadow1D: return {1, 2, false, false, true};
    case T::kShadow2D: return {2, 2, false, false, true};
    case T::kShadowCube: return {3, 3, true, false, true};
    case T::kShadowRect: return {2, 2, false, true, true};
    default: return {0, -1, false, false, false};
    }
}

struct Sel {
    const sh::Module& m;
    Func& f;
    Program& out;
    const bool fs, coord;
    const FsKey* const fk;
    const VsKey* const vk;
    const uint8_t skip_attribs; // locations nothing depends on
    const char* why = nullptr;
    bool oom = false;
    Inst dummy;

    Vec<uint32_t> lbl; // label -> block
    Vec<uint32_t> temps, outs, ins;
    Vec<Cf> cf;
    Vec<Uniform> utab; // uniforms operands refer to
    uint32_t exec = kNone, depth = 0, lbl_end = kNone, stream = kNone, kill = kNone, guard = kNone;
    bool ret_in_cf = false, flags_exec = false, dead = false, has_cf = false;
    uint32_t ir_start = 0, ir_vstart = 0;
    uint32_t moved_from = kNone, moved_to = kNone;
    uint32_t last_switch = kNone;
    uint32_t pay_w = kNone, pay_z = kNone;
    struct RelWord { uint16_t buf; uint32_t index, rel; uint8_t rel_comp, comp; uint32_t v; };
    Vec<RelWord> rel_words;    // relative constants the current IR instruction has read
    const sh::Inst* cur = nullptr;

    Sel(const sh::Module& mod, Func& fn, Program& o, bool is_fs, bool is_coord, const FsKey* fkey, const VsKey* vkey, uint8_t skip)
        : m(mod), f(fn), out(o), fs(is_fs), coord(is_coord), fk(fkey), vk(vkey), skip_attribs(skip) {}

    bool fail(const char* w) {
        if (!why) why = w;
        return false;
    }

    uint32_t nv(uint8_t flags = 0) {
        VregInfo vi;
        vi.flags = flags;
        if (!f.vregs.push(vi)) oom = true;
        return static_cast<uint32_t>(f.vregs.size() - 1);
    }

    // Uniforms are operands; each use takes a word of the stream
    Opd unif(const Uniform& u) {
        uint32_t i = 0;
        while (i < utab.size() && !same(utab[i], u)) ++i;
        if (i == utab.size() && !utab.push(u)) oom = true;
        return {Opd::K::kUnif, i, Unpack::kNone, false};
    }
    Opd konst(uint32_t value) {
        Uniform u;
        u.value = value;
        return unif(u);
    }
    Opd k(uint32_t value) {
        uint8_t idx;
        return qpu::small_imm(value, idx) ? simm(idx) : konst(value);
    }
    Opd kf(float v) { return k(f2u(v)); }
    Opd ukind(UniformKind kind, uint32_t a = 0, uint32_t b = 0) {
        Uniform u;
        u.kind = kind, u.a = a, u.b = b;
        return unif(u);
    }

    Inst& emit(Inst i) {
        const int n = num_src(i);
        // one uniform and one immediate fit an instruction, and the setup of a TMU write is a uniform
        for (int s = 0; s < n; ++s) {
            Opd& a = i.src[s];
            const bool clash = s && a.k == i.src[0].k && a.v != i.src[0].v;
            if ((a.k == Opd::K::kUnif && (clash || i.has_unif)) || (a.k == Opd::K::kImm && clash)) a = vreg(mov(a));
        }
        for (int s = 0; s < n; ++s)
            if (i.src[s].k == Opd::K::kUnif && i.src[s].v < utab.size()) i.has_unif = true, i.u = utab[i.src[s].v];
        if (i.sf) flags_exec = false;
        if (!f.code.push(i)) {
            oom = true;
            return dummy = i;
        }
        return f.code.back();
    }
    static Inst add_inst(AddOp op, Dst d, Opd a, Opd b) {
        Inst i;
        i.unit = Unit::kAdd, i.aop = op, i.dst = d, i.src[0] = a, i.src[1] = b;
        return i;
    }
    static Inst mul_inst(MulOp op, Dst d, Opd a, Opd b) {
        Inst i;
        i.unit = Unit::kMul, i.mop = op, i.dst = d, i.src[0] = a, i.src[1] = b;
        return i;
    }
    static Inst mov_inst(Dst d, Opd a) {
        Inst i;
        i.unit = Unit::kMov, i.dst = d, i.src[0] = a;
        return i;
    }
    Inst& A(AddOp op, Dst d, Opd a, Opd b = {}) { return emit(add_inst(op, d, a, b)); }
    Inst& M(MulOp op, Dst d, Opd a, Opd b) { return emit(mul_inst(op, d, a, b)); }
    Inst& MOV(Dst d, Opd a) { return emit(mov_inst(d, a)); }
    void MOVIF(Cond c, Dst d, Opd a) {
        Inst i = mov_inst(d, a);
        i.cond = c;
        emit(i);
    }
    void AIF(Cond c, AddOp op, Dst d, Opd a, Opd b) {
        Inst i = add_inst(op, d, a, b);
        i.cond = c;
        emit(i);
    }
    // Flags of a result nobody needs: Z zero, N negative
    void ASF(AddOp op, Opd a, Opd b = {}) {
        Inst i = add_inst(op, Dst{}, a, b);
        i.sf = true;
        emit(i);
    }
    void SF(Opd a) {
        Inst i = mov_inst(Dst{}, a);
        i.sf = true;
        emit(i);
    }
    void SIG(Sig s) {
        Inst i;
        i.kind = Inst::Kind::kSig, i.sig = s;
        emit(i);
    }

    uint32_t aop(AddOp op, Opd a, Opd b = {}) {
        const uint32_t d = nv();
        A(op, dvreg(d), a, b);
        return d;
    }
    uint32_t mop(MulOp op, Opd a, Opd b) {
        const uint32_t d = nv();
        M(op, dvreg(d), a, b);
        return d;
    }
    uint32_t mov(Opd a, uint8_t flags = 0) {
        const uint32_t d = nv(flags);
        MOV(dvreg(d), a);
        return d;
    }
    Opd va(AddOp op, Opd a, Opd b = {}) { return vreg(aop(op, a, b)); }
    Opd vm(MulOp op, Opd a, Opd b) { return vreg(mop(op, a, b)); }
    Opd fmulv(Opd a, Opd b) { return vm(MulOp::kFmul, a, b); }
    uint32_t sat8(AddOp op, Opd a, Opd b) {
        Inst i = add_inst(op, dvreg(nv()), a, b);
        i.unit = Unit::kSat8;
        emit(i);
        return i.dst.v;
    }
    Opd sfu(uint8_t w, Opd a) {
        MOV(dperi(w), a);
        return vreg(mov(r4()));
    }
    // The tables give about ten bits, a Newton step the rest (as Mesa ntq_rcp and ntq_rsq)
    Opd rcp(Opd x, int steps = 1) {
        if (x.k != Opd::K::kV) x = vreg(mov(x));
        Opd r = sfu(wr::kRecip, x);
        for (int i = 0; i < steps; ++i) r = fmulv(r, va(AddOp::kFsub, kf(2.0f), fmulv(x, r)));
        return r;
    }
    Opd rsq(Opd x) {
        if (x.k != Opd::K::kV) x = vreg(mov(x));
        const Opd r = sfu(wr::kRsqrt, x);
        return fmulv(r, va(AddOp::kFsub, kf(1.5f), fmulv(fmulv(x, kf(0.5f)), fmulv(r, r))));
    }

    bool diverged() const { return exec != kNone && (depth > 0 || ret_in_cf); }
    void exec_flags() {
        if (flags_exec) return;
        SF(vreg(exec));
        flags_exec = true;
    }

    uint32_t label() {
        if (!lbl.push(kNone)) oom = true;
        return static_cast<uint32_t>(lbl.size() - 1);
    }
    void new_block() {
        if (!f.block_start.push(static_cast<uint32_t>(f.code.size()))) oom = true;
        if (f.blocks() < 2) return;
        Inst i;
        i.kind = Inst::Kind::kReset, i.src[0] = vreg(stream);
        emit(i);
    }
    void start(uint32_t l) {
        new_block();
        lbl[l] = f.blocks() - 1;
        flags_exec = false;
    }
    void branch(BrCond c, uint32_t l) {
        Inst i;
        i.kind = Inst::Kind::kBranch, i.bcond = c, i.target = l;
        emit(i);
        const bool keep = flags_exec;
        new_block();
        flags_exec = keep;
    }

    uint32_t var(Vec<uint32_t>& v, uint32_t i) {
        if (i >= v.size()) return kNone;
        if (v[i] == kNone) v[i] = nv(kVarTag);
        return v[i];
    }
    bool is_var(const Opd& o) const { return o.k == Opd::K::kV && (f.vregs[o.v].flags & kVarTag); }

    static bool reads(const Inst& i, uint32_t v) {
        for (int s = 0; s < num_src(i); ++s)
            if (i.src[s].k == Opd::K::kV && i.src[s].v == v) return true;
        return keeps_old(i) && i.dst.v == v;
    }
    static bool writes(const Inst& i, uint32_t v) { return i.kind == Inst::Kind::kAlu && i.dst.k == Dst::K::kV && i.dst.v == v; }

    // Moves the single definition of fresh temp t of this IR instruction onto variable v
    bool retarget(uint32_t t, uint32_t v) {
        if (t < ir_vstart || f.vregs[t].flags || f.vregs[t].fixed >= 0 || ir_start < f.block_start.back()) return false;
        uint32_t def = kNone;
        for (uint32_t i = ir_start; i < f.code.size(); ++i) {
            if (!writes(f.code[i], t)) continue;
            if (def != kNone || keeps_old(f.code[i])) return false;
            def = i;
        }
        if (def == kNone) return false;
        for (uint32_t i = def + 1; i < f.code.size(); ++i)
            if (reads(f.code[i], v) || writes(f.code[i], v)) return false;
        f.code[def].dst = dvreg(v);
        for (uint32_t i = def + 1; i < f.code.size(); ++i)
            for (Opd& o : f.code[i].src)
                if (o.k == Opd::K::kV && o.v == t) o.v = v;
        moved_from = t, moved_to = v;
        return true;
    }
    void set_var(uint32_t v, Opd val) {
        if (diverged()) {
            if (val.k == Opd::K::kV && val.v == v) return;
            exec_flags();
            MOVIF(Cond::kZs, dvreg(v), val);
            return;
        }
        if (val.k == Opd::K::kV && (val.v == v || retarget(val.v, v))) return;
        MOV(dvreg(v), val);
    }

    // Values of operands
    Opd fabs(Opd o) { return va(AddOp::kFmaxabs, o, o); }
    Opd fneg(Opd o) { return va(AddOp::kFsub, simm(0), o); }
    Opd plain(FOpd s) { return s.neg ? fneg(s.o) : s.o; }

    const sh::ConstBuf* find_cbuf(uint16_t binding) const {
        for (const sh::ConstBuf& c : m.cbufs)
            if (c.binding == binding) return &c;
        return nullptr;
    }
    const sh::TempArray* find_array(uint32_t index) const {
        for (const sh::TempArray& a : m.arrays)
            if (index >= a.first && index < a.first + a.len) return &a;
        return nullptr;
    }

    // Texture results come after a switch to the other thread, which takes the accumulators and flags
    void fetch() {
        if (!fs || has_cf) return;
        last_switch = static_cast<uint32_t>(f.code.size());
        SIG(Sig::kThrsw);
        flags_exec = false;
    }
    // Components of source s the current instruction reads
    uint32_t src_comps(const sh::Src& s) const {
        const sh::OpClass cls = sh::op_info(cur->op).cls;
        uint32_t want = cur->dst.mask, r = 0;
        if (cur->op == sh::Op::kDp2) want = 3;
        else if (cur->op == sh::Op::kDp3) want = 7;
        else if (cur->op == sh::Op::kDp4) want = 15;
        else if (cls == sh::OpClass::kTex || cls == sh::OpClass::kCtl) want = 0;
        for (uint8_t c = 0; c < 4; ++c)
            if (want >> c & 1) r |= 1u << sh::swz_comp(s.swizzle, c);
        return r;
    }
    // Constant with a dynamic index: a memory lookup of the TMU, 0 out of range
    Opd rel_const(const sh::Src& s, uint32_t comp) {
        auto find = [&](uint32_t c) {
            for (const RelWord& w : rel_words)
                if (w.buf == s.buf && w.index == s.index && w.rel == s.rel && w.rel_comp == s.rel_comp && w.comp == c) return w.v;
            return kNone;
        };
        if (const uint32_t v = find(comp); v != kNone) return vreg(v);
        const sh::ConstBuf* cb = find_cbuf(s.buf);
        const uint32_t relv = var(temps, s.rel * 4 + s.rel_comp);
        if (!cb || !cb->vec4s || relv == kNone) return fail("bad relative constant read"), simm(0);
        const Opd idx = s.index ? va(AddOp::kAdd, vreg(relv), k(s.index)) : vreg(mov(vreg(relv)));
        const Opd in = va(AddOp::kMin, va(AddOp::kMax, idx, simm(0)), k(cb->vec4s - 1));
        const Opd off = va(AddOp::kShl, in, simm(4));
        const Opd outside = va(AddOp::kXor, in, idx);
        uint32_t list[4], n = 0;
        const uint32_t need = src_comps(s) | 1u << comp;
        for (uint32_t c = 0; c < 4; ++c)
            if (need >> c & 1) list[n++] = c;
        for (uint32_t i = 0; i < n; i += kTmuBatch) {
            const uint32_t e = i + kTmuBatch < n ? i + kTmuBatch : n;
            for (uint32_t j = i; j < e; ++j) A(AddOp::kAdd, dperi(wr::kTmu0S), off, ukind(UniformKind::kCbufAddr, s.buf, list[j] * 4));
            fetch();
            for (uint32_t j = i; j < e; ++j) {
                SIG(Sig::kLdtmu0);
                const uint32_t v = mov(r4());
                if (!rel_words.push(RelWord{static_cast<uint16_t>(s.buf), s.index, s.rel, s.rel_comp, static_cast<uint8_t>(list[j]), v})) oom = true;
            }
        }
        SF(outside);
        for (uint32_t i = 0; i < n; ++i)
            if (const uint32_t v = find(list[i]); v != kNone) MOVIF(Cond::kZc, dvreg(v), simm(0));
        const uint32_t v = find(comp);
        return v == kNone ? simm(0) : vreg(v);
    }

    // Dynamically indexed temp: a chain of compares, 0 out of range
    Opd array_read(const sh::Src& s, uint32_t comp) {
        const sh::TempArray* a = find_array(s.index);
        const uint32_t relv = var(temps, s.rel * 4 + s.rel_comp);
        if (!a || relv == kNone) return fail("relative temp outside a declared array"), simm(0);
        const Opd idx = va(AddOp::kAdd, vreg(relv), k(s.index - a->first));
        const uint32_t r = mov(simm(0));
        for (uint32_t e = 0; e < a->len; ++e) {
            ASF(AddOp::kXor, idx, k(e));
            MOVIF(Cond::kZs, dvreg(r), vreg(var(temps, (a->first + e) * 4 + comp)));
        }
        return vreg(r);
    }
    void array_write(const sh::Dst& d, uint32_t comp, Opd val) {
        const sh::TempArray* a = find_array(d.index);
        const uint32_t relv = var(temps, d.rel * 4 + d.rel_comp);
        if (!a || relv == kNone) {
            fail("relative temp outside a declared array");
            return;
        }
        const uint32_t idx = aop(AddOp::kAdd, vreg(relv), k(d.index - a->first)), v = mov(val);
        if (diverged()) { // no element for the others
            exec_flags();
            MOVIF(Cond::kZc, dvreg(idx), simm(static_cast<uint8_t>(31))); // -1
        }
        for (uint32_t e = 0; e < a->len; ++e) {
            ASF(AddOp::kXor, vreg(idx), k(e));
            MOVIF(Cond::kZs, dvreg(var(temps, (a->first + e) * 4 + comp)), vreg(v));
        }
    }

    // 32-bit value of component c of a source
    Opd raw(const sh::Src& s, uint32_t c) {
        const uint32_t comp = sh::swz_comp(s.swizzle, static_cast<uint8_t>(c));
        switch (s.file) {
        case sh::File::kTemp: {
            if (s.rel != sh::kNoRel) return array_read(s, comp);
            const uint32_t v = var(temps, s.index * 4 + comp);
            return v == kNone ? (fail("temp index out of range"), simm(0)) : vreg(v);
        }
        case sh::File::kInput: {
            if (s.rel != sh::kNoRel || s.index >= m.inputs.size()) return fail("bad input read"), simm(0);
            const uint32_t v = ins[s.index * 4 + comp];
            return v == kNone ? simm(0) : vreg(v);
        }
        case sh::File::kOutput: {
            const uint32_t v = var(outs, s.index * 4 + comp);
            return v == kNone || s.rel != sh::kNoRel ? (fail("bad output read"), simm(0)) : vreg(v);
        }
        case sh::File::kConst:
            if (s.rel != sh::kNoRel) return rel_const(s, comp);
            if (!find_cbuf(s.buf)) return fail("constant buffer not declared"), simm(0);
            return ukind(UniformKind::kCbufWord, s.buf, (s.index * 4 + comp) * 4);
        case sh::File::kImm: {
            const size_t i = static_cast<size_t>(s.index) * 4 + comp;
            return i >= m.imm.size() ? (fail("immediate out of range"), simm(0)) : k(m.imm[i]);
        }
        default: return fail("bad source file"), simm(0);
        }
    }
    FOpd fsrc(const sh::Src& s, uint32_t c) {
        FOpd r;
        r.o = raw(s, c);
        if (s.abs) r.o = fabs(r.o);
        r.neg = s.neg;
        return r;
    }
    Opd asrc(const sh::Src& s, uint32_t c) { return plain(fsrc(s, c)); }

    // Destination writes: all results first, since a destination may be a source of the same instruction
    void write(const sh::Dst& d, uint32_t c, Opd val) {
        if (d.sat) val = va(AddOp::kFmin, va(AddOp::kFmax, val, simm(0)), kf(1.0f));
        if (d.file == sh::File::kTemp && d.rel != sh::kNoRel) return array_write(d, c, val);
        if (d.rel != sh::kNoRel) {
            fail("relative destination unsupported");
            return;
        }
        uint32_t v = kNone;
        if (d.file == sh::File::kTemp) v = var(temps, d.index * 4 + c);
        else if (d.file == sh::File::kOutput) v = var(outs, d.index * 4 + c);
        else if (d.file == sh::File::kNone) return;
        if (v == kNone) {
            fail("bad destination");
            return;
        }
        set_var(v, val);
    }
    void write_all(const sh::Dst& d, Opd* r) {
        uint32_t dv[4] = {kNone, kNone, kNone, kNone};
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(d.mask >> c & 1) || d.rel != sh::kNoRel) continue;
            if (d.file == sh::File::kTemp) dv[c] = var(temps, d.index * 4 + c);
            else if (d.file == sh::File::kOutput) dv[c] = var(outs, d.index * 4 + c);
        }
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(d.mask >> c & 1) || !is_var(r[c])) continue;
            bool clash = d.rel != sh::kNoRel;
            for (uint32_t o = 0; o < 4; ++o) clash |= o != c && dv[o] == r[c].v;
            if (clash) r[c] = vreg(mov(r[c]));
        }
        // a temp moved onto one component's variable is read from there by the others
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(d.mask >> c & 1)) continue;
            moved_from = kNone;
            write(d, c, r[c]);
            for (uint32_t o = c + 1; o < 4 && moved_from != kNone; ++o)
                if (r[o].k == Opd::K::kV && r[o].v == moved_from) r[o].v = moved_to;
        }
    }

    Opd select(Cond cond, Opd yes, Opd no) {
        const uint32_t t = mov(no);
        MOVIF(cond, dvreg(t), yes);
        return vreg(t);
    }
    Opd bool_of(Cond cond) { return select(cond, k(kTrue), simm(0)); }

    // Flags of a < b (N) and its negation, of a == b (Z)
    Cond compare_f(sh::Op op, Opd a, Opd b) {
        using O = sh::Op;
        const bool swap = op == O::kSle || op == O::kSgt;
        ASF(AddOp::kFsub, swap ? b : a, swap ? a : b);
        switch (op) {
        case O::kSlt: case O::kSgt: return Cond::kNs;
        case O::kSge: case O::kSle: return Cond::kNc;
        case O::kSeq: return Cond::kZs;
        default: return Cond::kZc;
        }
    }
    // Z set: a >= b
    void compare_i(Opd a, Opd b, bool is_signed) {
        if (!is_signed) a = va(AddOp::kXor, a, k(kSignBit)), b = va(AddOp::kXor, b, k(kSignBit));
        ASF(AddOp::kXor, va(AddOp::kMax, a, b), a);
    }

    Opd fadd(FOpd a, FOpd b) {
        if (a.neg && b.neg) return va(AddOp::kFsub, plain(a), b.o);
        if (b.neg) return va(AddOp::kFsub, a.o, b.o);
        if (a.neg) return va(AddOp::kFsub, b.o, a.o);
        return va(AddOp::kFadd, a.o, b.o);
    }
    FOpd fmul(FOpd a, FOpd b) { return FOpd{fmulv(a.o, b.o), a.neg != b.neg}; }

    // Low word of a product, of 24-bit parts
    Opd imul(Opd a, Opd b) {
        const Opd lo = vm(MulOp::kMul24, a, b);
        auto below = [&](const Opd& o) { return o.k == Opd::K::kImm && qpu::small_imm_value(static_cast<uint8_t>(o.v)) < 1u << 24; };
        Opd hi;
        if (!below(a)) hi = vm(MulOp::kMul24, va(AddOp::kShr, a, k(24)), b);
        if (!below(b)) {
            const Opd h = vm(MulOp::kMul24, a, va(AddOp::kShr, b, k(24)));
            hi = hi.k == Opd::K::kNone ? h : va(AddOp::kAdd, hi, h);
        }
        return hi.k == Opd::K::kNone ? lo : va(AddOp::kAdd, lo, va(AddOp::kShl, hi, k(24)));
    }
    Opd itof(Opd a) { return va(AddOp::kItof, a); }
    Opd ftoi(Opd a) { return va(AddOp::kFtoi, a); }
    Opd utof(Opd a) {
        const uint32_t r = aop(AddOp::kItof, a);
        SF(a);
        AIF(Cond::kNs, AddOp::kFadd, dvreg(r), vreg(r), konst(f2u(4294967296.0f)));
        return vreg(r);
    }
    // Unsigned integer of 0 <= a < 2^32
    Opd ftou(Opd a) {
        const uint32_t r = aop(AddOp::kFtoi, a);
        const Opd up = va(AddOp::kXor, ftoi(va(AddOp::kFsub, a, konst(f2u(2147483648.0f)))), k(kSignBit));
        ASF(AddOp::kFsub, a, konst(f2u(2147483648.0f)));
        MOVIF(Cond::kNc, dvreg(r), up);
        return vreg(r);
    }
    // Two float estimates of the quotient from below, then corrections by the remainder; x / 0 = x % 0 = 0
    void udivmod(Opd n, Opd d, Opd& q, Opd& rem) {
        n = vreg(mov(n)), d = vreg(mov(d));
        const Opd rb = fmulv(rcp(utof(d), 2), kf(1.0f - 1.0f / 262144.0f));
        const uint32_t qv = mov(ftou(fmulv(utof(n), rb))), rv = nv();
        A(AddOp::kSub, dvreg(rv), n, imul(vreg(qv), d));
        const Opd q1 = ftou(fmulv(utof(vreg(rv)), rb));
        A(AddOp::kAdd, dvreg(qv), vreg(qv), q1);
        A(AddOp::kSub, dvreg(rv), vreg(rv), imul(q1, d));
        for (int i = 0; i < 2; ++i) {
            compare_i(vreg(rv), d, false);
            AIF(Cond::kZs, AddOp::kAdd, dvreg(qv), vreg(qv), simm(1));
            AIF(Cond::kZs, AddOp::kSub, dvreg(rv), vreg(rv), d);
        }
        SF(d);
        MOVIF(Cond::kZs, dvreg(qv), simm(0));
        MOVIF(Cond::kZs, dvreg(rv), simm(0));
        q = vreg(qv), rem = vreg(rv);
    }

    // cos of t periods: r = fraction of |t|, cos(2 pi r) = sin(2 pi z) with z = | r - 1/2 | - 1/4 in [-1/4, 1/4]
    Opd cos_periods(Opd t) {
        const Opd r = va(AddOp::kFsub, t, itof(ftoi(t)));
        const Opd h = va(AddOp::kFsub, fabs(r), kf(0.5f));
        const Opd z = va(AddOp::kFsub, fabs(h), kf(0.25f)), z2 = fmulv(z, z);
        // Taylor series, the first missing term is below 4e-6
        constexpr float kC[] = {42.0586939f, -76.7058597f, 81.6052492f, -41.3417022f, 6.28318531f};
        Opd s = fmulv(z2, kf(kC[0]));
        for (int i = 1; i < 5; ++i) {
            s = va(AddOp::kFadd, s, kf(kC[i]));
            s = fmulv(s, i < 4 ? z2 : z);
        }
        return s;
    }
    // x moves to the integer below (floor) or above
    Opd round_to(Opd x, bool up) {
        const uint32_t t = mov(itof(ftoi(x)));
        ASF(AddOp::kFsub, up ? vreg(t) : x, up ? x : vreg(t));
        AIF(Cond::kNs, up ? AddOp::kFadd : AddOp::kFsub, dvreg(t), vreg(t), kf(1.0f));
        return vreg(t);
    }
    // Difference to the neighbour in the quad: element bit `step` tells its side
    Opd derivative(Opd x, uint8_t step) {
        const uint32_t a = mov(x, kAccOnly);
        auto rot = [&](uint8_t n) {
            Inst i = mul_inst(MulOp::kV8min, dvreg(nv()), vreg(a), {});
            i.rot = n;
            emit(i);
            return vreg(i.dst.v);
        };
        const Opd before = rot(step), after = rot(static_cast<uint8_t>(16 - step));
        const Opd lo = va(AddOp::kFsub, after, vreg(a)), hi = va(AddOp::kFsub, vreg(a), before);
        ASF(AddOp::kAnd, peri(rd::kElemQpu, false), simm(step));
        return select(Cond::kZs, lo, hi);
    }

    // Byte or half word of a raw attribute word
    Opd field(uint32_t word, Unpack u, bool as_float) {
        return as_float ? va(AddOp::kFmax, vreg(word, u), vreg(word, u)) : vreg(mov(vreg(word, u)));
    }

    bool alu(const sh::Inst& in);
    Opd srgb_decode(Opd x);
    Opd shader_lod(const sh::Inst& in, const Opd* coord, bool cube, Opd extra);
    bool tex(const sh::Inst& in);
    bool control(const sh::Inst& in);
    void discard(const sh::Src* cond);
    bool run();
    bool fs_prologue();
    bool fs_epilogue();
    bool vs_prologue();
    bool vs_epilogue();
    Opd attr_comp(abi::PipeFmt fmt, const uint32_t* words, uint32_t c);
    Opd varying(sh::Sem sem, uint8_t index, uint8_t comp, bool flat, bool counted);
    Opd interpolate(bool flat);
    Opd blend_eq(abi::PipeBlendEq eq, abi::PipeBlendFactor sf, abi::PipeBlendFactor df, bool alpha, Opd s, Opd sa, Opd d, Opd da);
    Opd logic(abi::PipeLogicOp op, Opd s, Opd d);
};

bool Sel::alu(const sh::Inst& in) {
    using O = sh::Op;
    Opd r[4];
    const sh::Src* s = in.src;
    auto F = [&](int i, uint32_t c) { return fsrc(s[i], c); };
    if (in.op == O::kDp2 || in.op == O::kDp3 || in.op == O::kDp4) {
        if (!in.dst.mask) return true;
        const uint32_t n = in.op == O::kDp2 ? 2 : in.op == O::kDp3 ? 3 : 4;
        FOpd acc = fmul(F(0, 0), F(1, 0));
        for (uint32_t c = 1; c < n; ++c) acc = FOpd{fadd(acc, fmul(F(0, c), F(1, c)))};
        const Opd v = plain(acc);
        for (Opd& o : r) o = v;
        write_all(in.dst, r);
        return true;
    }
    for (uint32_t c = 0; c < 4; ++c) {
        if (!(in.dst.mask >> c & 1)) continue;
        switch (in.op) {
        case O::kMov: r[c] = asrc(s[0], c); break;
        case O::kSel: {
            const Opd cond = asrc(s[0], c), a = asrc(s[1], c), b = asrc(s[2], c);
            const uint32_t t = mov(b);
            SF(cond);
            MOVIF(Cond::kZc, dvreg(t), a);
            r[c] = vreg(t);
            break;
        }
        case O::kAdd: r[c] = fadd(F(0, c), F(1, c)); break;
        case O::kMul: r[c] = plain(fmul(F(0, c), F(1, c))); break;
        case O::kMad: r[c] = fadd(fmul(F(0, c), F(1, c)), F(2, c)); break;
        case O::kDiv: {
            const FOpd a = F(0, c), b = F(1, c);
            r[c] = plain(fmul(a, FOpd{rcp(b.o), b.neg}));
            break;
        }
        case O::kMin: r[c] = va(AddOp::kFmin, asrc(s[0], c), asrc(s[1], c)); break;
        case O::kMax: r[c] = va(AddOp::kFmax, asrc(s[0], c), asrc(s[1], c)); break;
        case O::kRcp: r[c] = rcp(asrc(s[0], c)); break;
        case O::kRsq: r[c] = rsq(asrc(s[0], c)); break;
        case O::kSqrt: {
            const Opd x = vreg(mov(asrc(s[0], c)));
            const uint32_t t = mop(MulOp::kFmul, x, rsq(x));
            SF(x);
            MOVIF(Cond::kZs, dvreg(t), simm(0));
            r[c] = vreg(t);
            break;
        }
        case O::kExp2: r[c] = sfu(wr::kExp, asrc(s[0], c)); break;
        case O::kLog2: r[c] = sfu(wr::kLog, asrc(s[0], c)); break;
        case O::kPow: r[c] = sfu(wr::kExp, plain(fmul(FOpd{sfu(wr::kLog, asrc(s[0], c))}, F(1, c)))); break;
        case O::kSin: r[c] = cos_periods(va(AddOp::kFsub, fmulv(asrc(s[0], c), kf(0.159154943f)), kf(0.25f))); break;
        case O::kCos: r[c] = cos_periods(fmulv(F(0, c).o, kf(0.159154943f))); break;
        case O::kFloor: r[c] = round_to(asrc(s[0], c), false); break;
        case O::kCeil: r[c] = round_to(asrc(s[0], c), true); break;
        case O::kTrunc: r[c] = itof(ftoi(asrc(s[0], c))); break;
        case O::kFract: {
            const Opd x = asrc(s[0], c);
            const uint32_t t = aop(AddOp::kFsub, x, itof(ftoi(x)));
            SF(vreg(t));
            AIF(Cond::kNs, AddOp::kFadd, dvreg(t), vreg(t), kf(1.0f));
            r[c] = vreg(t);
            break;
        }
        case O::kRound: {
            const Opd x = asrc(s[0], c), up = round_to(va(AddOp::kFadd, x, kf(0.5f)), false);
            // half way up to an odd number: the even one is below
            const uint32_t odd = aop(AddOp::kAnd, ftoi(up), simm(1));
            ASF(AddOp::kFsub, va(AddOp::kFsub, up, x), kf(0.5f));
            MOVIF(Cond::kZc, dvreg(odd), simm(0));
            r[c] = va(AddOp::kFsub, up, itof(vreg(odd)));
            break;
        }
        case O::kSign: {
            const Opd x = asrc(s[0], c);
            const uint32_t t = mov(simm(0));
            ASF(AddOp::kFsub, x, simm(0));
            MOVIF(Cond::kZc, dvreg(t), kf(1.0f));
            MOVIF(Cond::kNs, dvreg(t), konst(f2u(-1.0f)));
            r[c] = vreg(t);
            break;
        }
        case O::kDdx: r[c] = fs ? derivative(asrc(s[0], c), 1) : simm(0); break;
        case O::kDdy: r[c] = fs ? fmulv(derivative(asrc(s[0], c), 2), ukind(UniformKind::kFragCoordYScale)) : simm(0); break;
        case O::kSlt: case O::kSle: case O::kSeq: case O::kSne: case O::kSge: case O::kSgt: {
            const Opd a = asrc(s[0], c), b = asrc(s[1], c);
            r[c] = bool_of(compare_f(in.op, a, b));
            break;
        }
        case O::kIEq: case O::kINe:
            ASF(AddOp::kXor, raw(s[0], c), raw(s[1], c));
            r[c] = bool_of(in.op == O::kIEq ? Cond::kZs : Cond::kZc);
            break;
        case O::kILt: case O::kIGe: case O::kULt: case O::kUGe:
            compare_i(raw(s[0], c), raw(s[1], c), in.op == O::kILt || in.op == O::kIGe);
            r[c] = bool_of(in.op == O::kIGe || in.op == O::kUGe ? Cond::kZs : Cond::kZc);
            break;
        case O::kIAdd: r[c] = va(AddOp::kAdd, raw(s[0], c), raw(s[1], c)); break;
        case O::kISub: r[c] = va(AddOp::kSub, raw(s[0], c), raw(s[1], c)); break;
        case O::kIMul: r[c] = imul(raw(s[0], c), raw(s[1], c)); break;
        case O::kINeg: r[c] = va(AddOp::kSub, simm(0), raw(s[0], c)); break;
        case O::kIAbs: {
            const Opd x = raw(s[0], c);
            r[c] = va(AddOp::kMax, x, va(AddOp::kSub, simm(0), x));
            break;
        }
        case O::kIMin: r[c] = va(AddOp::kMin, raw(s[0], c), raw(s[1], c)); break;
        case O::kIMax: r[c] = va(AddOp::kMax, raw(s[0], c), raw(s[1], c)); break;
        case O::kUMin: case O::kUMax: {
            const Opd a = va(AddOp::kXor, raw(s[0], c), k(kSignBit)), b = va(AddOp::kXor, raw(s[1], c), k(kSignBit));
            r[c] = va(AddOp::kXor, va(in.op == O::kUMin ? AddOp::kMin : AddOp::kMax, a, b), k(kSignBit));
            break;
        }
        case O::kShl: r[c] = va(AddOp::kShl, raw(s[0], c), raw(s[1], c)); break;
        case O::kIShr: r[c] = va(AddOp::kAsr, raw(s[0], c), raw(s[1], c)); break;
        case O::kUShr: r[c] = va(AddOp::kShr, raw(s[0], c), raw(s[1], c)); break;
        case O::kAnd: r[c] = va(AddOp::kAnd, raw(s[0], c), raw(s[1], c)); break;
        case O::kOr: r[c] = va(AddOp::kOr, raw(s[0], c), raw(s[1], c)); break;
        case O::kXor: r[c] = va(AddOp::kXor, raw(s[0], c), raw(s[1], c)); break;
        case O::kNot: r[c] = va(AddOp::kNot, raw(s[0], c)); break;
        case O::kI2F: r[c] = itof(raw(s[0], c)); break;
        case O::kU2F: r[c] = utof(raw(s[0], c)); break;
        case O::kF2I: {
            const Opd x = asrc(s[0], c);
            const uint32_t t = aop(AddOp::kFtoi, x);
            ASF(AddOp::kFsub, x, konst(f2u(2147483648.0f)));
            MOVIF(Cond::kNc, dvreg(t), konst(0x7fffffffu));
            ASF(AddOp::kFsub, konst(f2u(-2147483648.0f)), x);
            MOVIF(Cond::kNc, dvreg(t), konst(kSignBit));
            r[c] = vreg(t);
            break;
        }
        case O::kF2U: {
            const Opd x = va(AddOp::kFmax, asrc(s[0], c), simm(0));
            const uint32_t t = mov(ftou(x));
            ASF(AddOp::kFsub, x, konst(f2u(4294967296.0f)));
            MOVIF(Cond::kNc, dvreg(t), k(kTrue));
            r[c] = vreg(t);
            break;
        }
        case O::kUDiv: case O::kUMod: {
            Opd q, rem;
            udivmod(raw(s[0], c), raw(s[1], c), q, rem);
            r[c] = in.op == O::kUDiv ? q : rem;
            break;
        }
        case O::kIDiv: case O::kIMod: {
            // magnitudes divided, the sign applied as (x ^ s) - s
            const Opd a = raw(s[0], c), b = raw(s[1], c);
            auto mag = [&](Opd x) { return va(AddOp::kMax, x, va(AddOp::kSub, simm(0), x)); };
            Opd q, rem;
            udivmod(mag(a), mag(b), q, rem);
            const Opd sg = va(AddOp::kAsr, in.op == O::kIDiv ? va(AddOp::kXor, a, b) : a, k(kTrue));
            r[c] = va(AddOp::kSub, va(AddOp::kXor, in.op == O::kIDiv ? q : rem, sg), sg);
            break;
        }
        default: return fail("IR op unsupported by the VideoCore IV backend");
        }
    }
    write_all(in.dst, r);
    return true;
}

// To linear light (GL 2.1 section 3.8.14), after the filter as the hardware leaves no other place
Opd Sel::srgb_decode(Opd x) {
    const uint32_t c = x.k == Opd::K::kV ? x.v : mov(x);
    const Opd base = fmulv(va(AddOp::kFadd, vreg(c), konst(f2u(0.055f))), konst(f2u(1.0f / 1.055f)));
    const uint32_t curve = mov(sfu(wr::kExp, fmulv(sfu(wr::kLog, base), konst(f2u(2.4f)))));
    ASF(AddOp::kFsub, konst(f2u(0.04045f)), vreg(c));
    const Opd linear = fmulv(vreg(c), konst(f2u(1.0f / 12.92f)));
    return select(Cond::kNc, linear, vreg(curve));
}

// Level of a lookup in levels of the whole texture (GL 2.1 section 3.8.8), extra: the shader's level or the bias
Opd Sel::shader_lod(const sh::Inst& in, const Opd* coord, bool cube, Opd extra) {
    Opd lod;
    if (in.op == sh::Op::kTxl) {
        lod = va(AddOp::kFadd, extra, ukind(UniformKind::kTexLevel, in.unit));
    } else {
        Opd rho[2];
        for (uint32_t c = 0; c < (cube ? 3u : 2u); ++c) {
            const Opd x = vreg(mov(fmulv(coord[c], ukind(c == 1 ? UniformKind::kTexSizeY : UniformKind::kTexSizeX, in.unit))));
            for (uint8_t axis = 0; axis < 2; ++axis) {
                const Opd d = derivative(x, static_cast<uint8_t>(1 + axis));
                const Opd sq = fmulv(d, d);
                rho[axis] = c ? va(AddOp::kFadd, rho[axis], sq) : sq;
            }
        }
        // cube coordinates span twice the size
        lod = fmulv(sfu(wr::kLog, va(AddOp::kFmax, rho[0], rho[1])), kf(0.5f));
        if (cube) lod = va(AddOp::kFsub, lod, kf(1.0f));
        if (extra.k != Opd::K::kNone) lod = va(AddOp::kFadd, lod, extra);
    }
    return va(AddOp::kFmin, va(AddOp::kFmax, lod, ukind(UniformKind::kTexLodLow, in.unit)), ukind(UniformKind::kTexLodHigh, in.unit));
}

bool Sel::tex(const sh::Inst& in) {
    using O = sh::Op;
    if (!fs) return fail("textures in the vertex shader unsupported");
    if (in.op != O::kTex && in.op != O::kTxb && in.op != O::kTxl && in.op != O::kTxp) return fail("texture op unsupported");
    const TexLayout L = tex_layout(in.target);
    if (!L.ok || in.unit >= kMaxUnits) return fail("texture target unsupported");
    if (sh::has_tex_offset(in)) return fail("texel offsets unsupported");
    if (!in.dst.mask) return true;
    const TexKey& key = fk->tex[in.unit];
    Opd coord[3], ref, lod, q;
    if (in.op == O::kTxp) q = rcp(asrc(in.src[0], 3));
    for (uint32_t c = 0; c < L.dims; ++c) {
        coord[c] = asrc(in.src[0], c);
        if (in.op == O::kTxp) coord[c] = fmulv(coord[c], q);
        if (L.rect) coord[c] = fmulv(coord[c], ukind(c ? UniformKind::kTexScaleY : UniformKind::kTexScaleX, in.unit));
    }
    if (L.dims == 1) coord[1] = kf(0.5f);
    if (L.ref >= 0) {
        ref = asrc(in.src[0], static_cast<uint32_t>(L.ref));
        if (in.op == O::kTxp && L.ref != 3) ref = fmulv(ref, q);
    }
    const bool level = in.op == O::kTxl || key.lod != TexKey::kHardware;
    if (key.lod == TexKey::kFixed) lod = ukind(UniformKind::kTexLevel, in.unit);
    else if (in.op == O::kTxl || in.op == O::kTxb) lod = asrc(in.src[1], 0);
    if (key.lod_bias && key.lod != TexKey::kFixed) {
        const Opd b = ukind(UniformKind::kTexLodBias, in.unit);
        lod = lod.k == Opd::K::kNone ? b : va(AddOp::kFadd, lod, b);
    }
    auto sat = [&](Opd x) { return va(AddOp::kFmin, va(AddOp::kFmax, x, simm(0)), kf(1.0f)); };
    if (key.mirror_s && !L.cube) coord[0] = va(AddOp::kFmaxabs, coord[0], coord[0]);
    if (key.mirror_t && !L.cube) coord[1] = va(AddOp::kFmaxabs, coord[1], coord[1]);
    if (key.clamp_s && !L.cube) coord[0] = sat(coord[0]);
    if (key.clamp_t && !L.cube) coord[1] = sat(coord[1]);
    if (L.cube) {
        const Opd major = va(AddOp::kFmaxabs, va(AddOp::kFmaxabs, coord[0], coord[1]), coord[2]);
        const Opd inv = rcp(major);
        for (Opd& c : coord) c = fmulv(c, inv);
    }
    if (key.lod == TexKey::kShader) lod = shader_lod(in, coord, L.cube, lod);
    // each write takes the next configuration word, S starts the lookup (page 40)
    const bool p2 = L.cube || level;
    uint32_t n = 0;
    auto put = [&](uint8_t w, Opd v) {
        Inst i = mov_inst(dperi(w), v);
        i.has_unif = true, i.u.a = in.unit;
        if (n == 0) i.u.kind = UniformKind::kTexP0;
        else if (n == 1) i.u.kind = UniformKind::kTexP1;
        else if (n == 2 && p2) i.u.kind = UniformKind::kTexP2, i.u.value = level;
        else i.u.a = 0;
        ++n;
        emit(i);
    };
    if (key.rows) {
        const Opd x = ftoi(fmulv(coord[0], ukind(UniformKind::kTexSizeX, in.unit))), y = ftoi(fmulv(coord[1], ukind(UniformKind::kTexSizeY, in.unit)));
        const Opd row = vm(MulOp::kMul24, y, ukind(UniformKind::kTexP1, in.unit));
        A(AddOp::kAdd, dperi(wr::kTmu0S), va(AddOp::kAdd, row, va(AddOp::kShl, x, simm(2))), ukind(UniformKind::kTexP0, in.unit));
    } else {
        if (L.cube) put(wr::kTmu0R, coord[2]);
        else if (key.border) put(wr::kTmu0R, vreg(mov(ukind(UniformKind::kTexBorder, in.unit))));
        put(wr::kTmu0T, coord[1]);
        if (lod.k != Opd::K::kNone) put(wr::kTmu0B, lod);
        put(wr::kTmu0S, coord[0]);
    }
    fetch();
    SIG(Sig::kLdtmu0);

    Opd v[6] = {simm(0), simm(0), simm(0), simm(0), simm(0), kf(1.0f)};
    if (key.depth) {
        Opd d = fmulv(itof(va(AddOp::kShr, r4(), simm(8))), konst(f2u(1.0f / 16777215.0f)));
        if (L.ref >= 0 && key.compare != 0xff) {
            using C = abi::PipeCompare;
            const C func = static_cast<C>(key.compare);
            if (func == C::kNever || func == C::kAlways) {
                d = kf(func == C::kAlways ? 1.0f : 0.0f);
            } else {
                constexpr sh::Op kOps[] = {O::kNop, O::kSlt, O::kSeq, O::kSle, O::kSgt, O::kSne, O::kSge};
                const Opd rs = sat(ref);
                d = select(compare_f(kOps[static_cast<uint32_t>(func)], rs, d), kf(1.0f), simm(0));
            }
        }
        v[0] = d, v[3] = kf(1.0f);
    } else {
        uint8_t used = 0;
        for (uint32_t c = 0; c < 4; ++c)
            if (in.dst.mask >> c & 1) used |= static_cast<uint8_t>(1u << key.swizzle[c]);
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(used >> c & 1)) continue;
            const Opd b = r4(static_cast<Unpack>(static_cast<uint32_t>(Unpack::k8a) + c));
            v[c] = va(AddOp::kFmax, b, b);
        }
        for (uint32_t c = 0; key.srgb && c < 3; ++c) // the fourth byte is alpha, which is linear
            if (used >> c & 1) v[c] = srgb_decode(v[c]);
    }
    Opd r[4];
    for (uint32_t c = 0; c < 4; ++c)
        if (in.dst.mask >> c & 1) r[c] = v[key.swizzle[c] < 6 ? key.swizzle[c] : 4];
    write_all(in.dst, r);
    return true;
}

void Sel::discard(const sh::Src* cond) {
    out.discards = true;
    if (!diverged()) {
        if (!cond) {
            MOV(dvreg(kill), k(kTrue));
            return;
        }
        SF(asrc(*cond, 0));
    } else if (!cond) {
        exec_flags();
        MOVIF(Cond::kZs, dvreg(kill), k(kTrue));
        return;
    } else {
        const Opd c = asrc(*cond, 0);
        const uint32_t t = mov(simm(0));
        exec_flags();
        MOVIF(Cond::kZs, dvreg(t), c);
        SF(vreg(t));
    }
    MOVIF(Cond::kZc, dvreg(kill), k(kTrue));
}

// exec is 0 in the lanes that run, else the id of the place where they go on
bool Sel::control(const sh::Inst& in) {
    using O = sh::Op;
    auto resume = [&](uint32_t id) {
        ASF(AddOp::kXor, vreg(exec), k(id));
        MOVIF(Cond::kZs, dvreg(exec), simm(0));
    };
    auto leave = [&](uint32_t id) {
        exec_flags();
        MOVIF(Cond::kZs, dvreg(exec), k(id));
        flags_exec = false;
    };
    switch (in.op) {
    case O::kIf: {
        const Opd c = asrc(in.src[0], 0);
        const Cf e{false, 2 * depth + 1, 2 * depth + 2, label(), label(), false};
        if (diverged()) {
            const uint32_t t = mov(simm(1));
            exec_flags();
            MOVIF(Cond::kZs, dvreg(t), c);
            SF(vreg(t));
        } else {
            SF(c);
        }
        MOVIF(Cond::kZs, dvreg(exec), k(e.id_a));
        flags_exec = false;
        if (!cf.push(e)) oom = true;
        ++depth;
        exec_flags();
        branch(BrCond::kAllZc, e.lbl_a);
        return true;
    }
    case O::kElse: {
        if (cf.empty() || cf.back().loop || cf.back().has_else) return fail("unbalanced Else");
        cf.back().has_else = true;
        const Cf e = cf.back();
        leave(e.id_b);
        start(e.lbl_a);
        resume(e.id_a);
        exec_flags();
        branch(BrCond::kAllZc, e.lbl_b);
        return true;
    }
    case O::kEndIf: {
        if (cf.empty() || cf.back().loop) return fail("unbalanced EndIf");
        const Cf e = cf.back();
        cf.pop();
        --depth;
        start(e.has_else ? e.lbl_b : e.lbl_a);
        resume(e.has_else ? e.id_b : e.id_a);
        return true;
    }
    case O::kLoop: {
        const Cf e{true, 2 * depth + 1, 2 * depth + 2, label(), kNone, false};
        start(e.lbl_a);
        if (!cf.push(e)) oom = true;
        ++depth;
        return true;
    }
    case O::kBreak: case O::kCont: {
        uint32_t i = static_cast<uint32_t>(cf.size());
        while (i > 0 && !cf[i - 1].loop) --i;
        if (!i) return fail("Break or Cont outside a loop");
        leave(in.op == O::kBreak ? cf[i - 1].id_b : cf[i - 1].id_a);
        return true;
    }
    case O::kEndLoop: {
        if (cf.empty() || !cf.back().loop) return fail("unbalanced EndLoop");
        const Cf e = cf.back();
        resume(e.id_a);
        // lanes that show nothing do not keep a loop going: uncovered, discarded, or without a vertex
        const uint32_t t = kill != kNone ? aop(AddOp::kOr, vreg(exec), vreg(kill)) : mov(vreg(exec));
        if (!fs) A(AddOp::kSub, dvreg(guard), vreg(guard), simm(1));
        SF(fs ? peri(rd::kMsRev, false) : vreg(guard));
        MOVIF(fs ? Cond::kZs : Cond::kNs, dvreg(t), simm(1));
        SF(vreg(t));
        branch(BrCond::kAnyZs, e.lbl_a);
        cf.pop();
        --depth;
        if (diverged() || ret_in_cf) resume(e.id_b);
        else MOV(dvreg(exec), simm(0));
        flags_exec = false;
        return true;
    }
    case O::kRet:
        if (depth == 0) {
            branch(BrCond::kAlways, lbl_end);
            dead = true;
        } else {
            leave(kTrue);
            ret_in_cf = true;
        }
        return true;
    case O::kKill: case O::kDemote:
        if (!fs) return fail("Kill outside a fragment shader");
        discard(in.src[0].file == sh::File::kNone ? nullptr : &in.src[0]);
        return true;
    case O::kNop: return true;
    default: return fail("IR control op unsupported by the VideoCore IV backend");
    }
}

// partial * W + C (page 51); a flat value is C alone
Opd Sel::interpolate(bool flat) {
    const Opd t = fmulv(fifo(rd::kVary), vreg(pay_w));
    return flat ? vreg(mov(r5())) : va(AddOp::kFadd, t, r5());
}

Opd Sel::varying(sh::Sem sem, uint8_t index, uint8_t comp, bool flat, bool counted) {
    if (counted) {
        VaryingSlot v;
        v.sem = sem, v.index = index, v.comp = comp, v.flat = flat;
        if (out.fs_inputs.size() >= kMaxVaryings) return fail("too many varyings"), simm(0);
        if (!out.fs_inputs.push(v)) oom = true;
    }
    return interpolate(flat);
}

bool Sel::fs_prologue() {
    pay_w = nv(), pay_z = nv(); // page 51, table 29
    f.vregs[pay_w].fixed = 15, f.vregs[pay_z].fixed = Loc::kB + 15;
    auto keep = [&](Opd o) { return o.k == Opd::K::kV ? o.v : mov(o); };
    // points and lines come with coordinates of their own, which have to be read (Mesa vc4_program.c)
    uint32_t px = kNone, py = kNone;
    if (fk->is_points) px = keep(interpolate(false)), py = keep(interpolate(false));
    else if (fk->is_lines) interpolate(false);
    for (uint32_t i = 0; i < m.inputs.size(); ++i) {
        const sh::Io& io = m.inputs[i];
        uint32_t* d = &ins[i * 4];
        const uint8_t mask = io.mask & 0xf;
        if (io.sample) return fail("per-sample inputs unsupported");
        switch (io.sem) {
        case sh::Sem::kFragCoord:
            if (mask & 1) d[0] = keep(va(AddOp::kFadd, itof(peri(rd::kXy, false)), kf(0.5f)));
            if (mask & 2) {
                const Opd y = va(AddOp::kFadd, itof(peri(rd::kXy, true)), kf(0.5f));
                d[1] = keep(va(AddOp::kFadd, fmulv(y, ukind(UniformKind::kFragCoordYScale)), ukind(UniformKind::kFragCoordYOffset)));
            }
            if (mask & 4) d[2] = keep(fmulv(itof(vreg(pay_z)), konst(f2u(1.0f / 16777215.0f))));
            if (mask & 8) d[3] = keep(rcp(vreg(pay_w)));
            break;
        case sh::Sem::kFrontFace: d[0] = keep(va(AddOp::kAdd, peri(rd::kMsRev, true), k(kTrue))); break;
        case sh::Sem::kPointCoord:
            if (px == kNone) d[0] = mov(simm(0)), d[1] = mov(simm(0));
            else d[0] = px, d[1] = fk->point_coord_upper_left ? keep(va(AddOp::kFsub, kf(1.0f), vreg(py))) : py;
            if (mask & 8) d[3] = mov(kf(1.0f));
            break;
        case sh::Sem::kGeneric: case sh::Sem::kColor: case sh::Sem::kTexCoord: case sh::Sem::kFog: case sh::Sem::kClipDist: {
            const bool flat = io.interp == sh::Interp::kFlat || (io.sem == sh::Sem::kColor && fk->flat_colors);
            if (io.interp == sh::Interp::kNoPerspective) return fail("linear interpolation unsupported");
            for (uint8_t c = 0; c < 4; ++c)
                if (mask >> c & 1) d[c] = keep(varying(io.sem, io.index, c, flat, true));
            if (io.sem != sh::Sem::kColor || !fk->two_side) break;
            uint32_t back[4] = {};
            for (uint8_t c = 0; c < 4; ++c)
                if (mask >> c & 1) back[c] = keep(varying(sh::Sem::kBackColor, io.index, c, flat, true));
            SF(peri(rd::kMsRev, true));
            for (uint8_t c = 0; c < 4; ++c)
                if (mask >> c & 1) d[c] = keep(select(Cond::kZc, vreg(back[c]), vreg(d[c])));
            break;
        }
        default: return fail("fragment input semantic unsupported");
        }
    }
    for (const sh::Inst& in : m.code)
        if ((in.op == sh::Op::kKill || in.op == sh::Op::kDemote) && kill == kNone) kill = mov(simm(0));
    if ((fk->clip_mask || fk->poly_stipple) && kill == kNone) kill = mov(simm(0));
    for (uint8_t p = 0; p < 8; ++p) {
        if (!(fk->clip_mask >> p & 1)) continue;
        ASF(AddOp::kFadd, varying(sh::Sem::kClipDist, p / 4, p % 4, false, true), simm(0)); // turns -0 to 0
        MOVIF(Cond::kNs, dvreg(kill), k(kTrue));
        out.discards = true;
    }
    if (fk->poly_stipple) { // row window y % 32, the leftmost pixel in the top bit (GL 2.1 section 3.5.2)
        const Opd row = va(AddOp::kFadd, itof(peri(rd::kXy, true)), kf(0.5f));
        const Opd y = ftoi(va(AddOp::kFadd, fmulv(row, ukind(UniformKind::kFragCoordYScale)), ukind(UniformKind::kFragCoordYOffset)));
        const Opd off = va(AddOp::kShl, va(AddOp::kAnd, y, k(31)), simm(2));
        A(AddOp::kAdd, dperi(wr::kTmu0S), off, ukind(UniformKind::kStippleAddr));
        fetch();
        SIG(Sig::kLdtmu0);
        const uint32_t word = mov(r4());
        const Opd x = va(AddOp::kAnd, peri(rd::kXy, false), k(31));
        ASF(AddOp::kShl, vreg(word), x);
        MOVIF(Cond::kNc, dvreg(kill), k(kTrue));
        out.discards = true;
    }
    return true;
}

Opd Sel::blend_eq(abi::PipeBlendEq eq, abi::PipeBlendFactor sf, abi::PipeBlendFactor df, bool alpha, Opd s, Opd sa, Opd d, Opd da) {
    using E = abi::PipeBlendEq;
    using B = abi::PipeBlendFactor;
    if (eq == E::kMin || eq == E::kMax) return vm(eq == E::kMin ? MulOp::kV8min : MulOp::kV8max, s, d);
    auto term = [&](B x, Opd w) -> Opd {
        auto inv = [&](Opd o) { return va(AddOp::kNot, o); };
        Opd by;
        switch (x) {
        case B::kZero: return simm(0);
        case B::kOne: return w;
        case B::kSrcColor: by = s; break;
        case B::kOneMinusSrcColor: by = inv(s); break;
        case B::kDstColor: by = d; break;
        case B::kOneMinusDstColor: by = inv(d); break;
        case B::kSrcAlpha: by = sa; break;
        case B::kOneMinusSrcAlpha: by = inv(sa); break;
        case B::kDstAlpha: by = da; break;
        case B::kOneMinusDstAlpha: by = inv(da); break;
        case B::kConstColor: by = ukind(UniformKind::kBlendColor); break;
        case B::kOneMinusConstColor: by = inv(ukind(UniformKind::kBlendColor)); break;
        case B::kConstAlpha: by = ukind(UniformKind::kBlendAlpha); break;
        case B::kOneMinusConstAlpha: by = inv(ukind(UniformKind::kBlendAlpha)); break;
        case B::kSrcAlphaSaturate:
            if (alpha) return w;
            by = vm(MulOp::kV8min, sa, inv(da));
            break;
        default: return fail("dual source blending unsupported"), simm(0);
        }
        return vm(MulOp::kV8muld, w, by);
    };
    const Opd ts = term(sf, s), td = term(df, d);
    if (eq == E::kReverseSubtract) return vreg(sat8(AddOp::kV8subs, td, ts));
    return vreg(sat8(eq == E::kAdd ? AddOp::kV8adds : AddOp::kV8subs, ts, td));
}

Opd Sel::logic(abi::PipeLogicOp op, Opd s, Opd d) {
    using L = abi::PipeLogicOp;
    auto inv = [&](Opd o) { return va(AddOp::kNot, o); };
    switch (op) {
    case L::kClear: return vreg(mov(simm(0)));
    case L::kAnd: return va(AddOp::kAnd, s, d);
    case L::kAndReverse: return va(AddOp::kAnd, s, inv(d));
    case L::kCopy: return s;
    case L::kAndInverted: return va(AddOp::kAnd, inv(s), d);
    case L::kNoop: return d;
    case L::kXor: return va(AddOp::kXor, s, d);
    case L::kOr: return va(AddOp::kOr, s, d);
    case L::kNor: return inv(va(AddOp::kOr, s, d));
    case L::kEquiv: return inv(va(AddOp::kXor, s, d));
    case L::kInvert: return inv(d);
    case L::kOrReverse: return va(AddOp::kOr, s, inv(d));
    case L::kCopyInverted: return inv(s);
    case L::kOrInverted: return va(AddOp::kOr, inv(s), d);
    case L::kNand: return inv(va(AddOp::kAnd, s, d));
    default: return vreg(mov(k(kTrue)));
    }
}

bool Sel::fs_epilogue() {
    using B = abi::PipeBlendFactor;
    using E = abi::PipeBlendEq;
    int depth_out = -1, color_out = -1;
    for (uint32_t i = 0; i < m.outputs.size(); ++i) {
        const sh::Io& io = m.outputs[i];
        if (io.sem == sh::Sem::kDepth) depth_out = static_cast<int>(i);
        else if (io.sem != sh::Sem::kColor) return fail("fragment output semantic unsupported");
        else if (io.index == 0) color_out = static_cast<int>(i);
    }
    const gpu::pipe::Blend& bl = fk->blend;
    const bool blends = fk->color && bl.enable && !bl.logic;
    uint8_t mask = fk->color ? static_cast<uint8_t>(bl.color_mask & 0xf) : 0;
    if (!fk->dst_alpha && mask) mask |= 8;
    if (fk->red_byte == 2) mask = static_cast<uint8_t>((mask & 10) | (mask & 1) << 2 | (mask & 4) >> 2);

    // the source colour as the word of the tile buffer
    Opd word = simm(0), alpha = simm(0);
    if (fk->color && color_out >= 0 && (mask & (fk->dst_alpha ? 15 : 7))) {
        uint32_t c[4];
        for (uint32_t i = 0; i < 4; ++i) c[i] = var(outs, static_cast<uint32_t>(color_out) * 4 + (i == 3 || i == 1 ? i : i ^ fk->red_byte));
        const uint32_t w = nv();
        for (uint32_t i = 0; i < 4; ++i) { // the conversion saturates to [0, 1] (page 32)
            Inst p = mul_inst(MulOp::kFmul, dvreg(w), vreg(c[i]), kf(1.0f));
            p.pack = i ? static_cast<Pack>(static_cast<uint32_t>(Pack::k8a) + i) : Pack::k8888;
            emit(p);
        }
        word = vreg(w);
        auto uses = [&](B a, B b) {
            const B all[] = {bl.src_rgb, bl.dst_rgb, bl.src_a, bl.dst_a};
            for (B x : all)
                if (x == a || x == b || x == B::kSrcAlphaSaturate) return true;
            return false;
        };
        if (blends && uses(B::kSrcAlpha, B::kOneMinusSrcAlpha)) {
            Inst p = mul_inst(MulOp::kFmul, dvreg(nv()), vreg(c[3]), kf(1.0f));
            p.pack = Pack::k8888;
            emit(p);
            alpha = vreg(p.dst.v);
        }
    }

    Opd z;
    if (fk->zs) {
        z = vreg(pay_z);
        if (depth_out >= 0) {
            const Opd d = va(AddOp::kFmin, va(AddOp::kFmax, vreg(var(outs, static_cast<uint32_t>(depth_out) * 4)), simm(0)), kf(1.0f));
            z = ftoi(fmulv(d, konst(f2u(16777215.0f))));
            out.writes_z = true;
        }
    }

    // the tile buffer from here on
    for (uint32_t i = 0; i < fk->stencil; ++i) MOV(dperi(wr::kStencil), ukind(UniformKind::kStencil, i));
    if (fk->stencil && fk->stencil_masks) MOV(dperi(wr::kStencil), ukind(UniformKind::kStencil, 2));
    auto out_cond = [&] { return out.discards ? Cond::kZs : Cond::kAlways; };
    if (fk->zs) {
        if (out.discards) SF(vreg(kill));
        MOVIF(out_cond(), dperi(wr::kTlbZ), z);
    }
    if (fk->color) {
        using L = abi::PipeLogicOp;
        const bool logic_dst = bl.logic && bl.logic_op != L::kClear && bl.logic_op != L::kCopy && bl.logic_op != L::kCopyInverted && bl.logic_op != L::kSet;
        const bool plain_blend = blends && bl.src_rgb == B::kOne && bl.src_a == B::kOne && bl.dst_rgb == B::kZero && bl.dst_a == B::kZero &&
                                 bl.eq_rgb == E::kAdd && bl.eq_a == E::kAdd;
        Opd dst, dst_alpha;
        if (mask != 0xf || logic_dst || (blends && !plain_blend)) {
            SIG(Sig::kColorLoad);
            dst = vreg(mov(r4()));
            if (!fk->dst_alpha) dst = va(AddOp::kOr, dst, konst(0xff000000u)), dst_alpha = k(kTrue);
            else if (blends) dst_alpha = vreg(mov(r4(Unpack::k8dRep)));
        }
        if (mask == 0) {
            word = dst;
        } else {
            if (bl.logic) {
                word = logic(bl.logic_op, word, dst);
            } else if (blends && !plain_blend) {
                const Opd rgb = blend_eq(bl.eq_rgb, bl.src_rgb, bl.dst_rgb, false, word, alpha, dst, dst_alpha);
                auto alpha_like = [](B x) { // what a colour factor is in the alpha channel
                    switch (x) {
                    case B::kSrcColor: return B::kSrcAlpha;
                    case B::kOneMinusSrcColor: return B::kOneMinusSrcAlpha;
                    case B::kDstColor: return B::kDstAlpha;
                    case B::kOneMinusDstColor: return B::kOneMinusDstAlpha;
                    case B::kConstColor: return B::kConstAlpha;
                    case B::kOneMinusConstColor: return B::kOneMinusConstAlpha;
                    case B::kSrcAlphaSaturate: return B::kOne;
                    default: return x;
                    }
                };
                const bool one = !fk->dst_alpha || (bl.eq_rgb == bl.eq_a && ((bl.eq_rgb == E::kMin || bl.eq_rgb == E::kMax) ||
                                 (alpha_like(bl.src_rgb) == alpha_like(bl.src_a) && alpha_like(bl.dst_rgb) == alpha_like(bl.dst_a) &&
                                  bl.src_rgb != B::kSrcAlphaSaturate && bl.dst_rgb != B::kSrcAlphaSaturate)));
                if (one) {
                    word = rgb;
                } else {
                    const Opd a = blend_eq(bl.eq_a, bl.src_a, bl.dst_a, true, word, alpha, dst, dst_alpha);
                    word = va(AddOp::kOr, va(AddOp::kAnd, rgb, konst(0x00ffffffu)), va(AddOp::kAnd, a, konst(0xff000000u)));
                }
            }
            if (mask != 0xf) {
                uint32_t bits = 0;
                for (uint32_t c = 0; c < 4; ++c)
                    if (mask >> c & 1) bits |= 0xffu << (8 * c);
                word = va(AddOp::kOr, va(AddOp::kAnd, word, k(bits)), va(AddOp::kAnd, dst, k(~bits)));
            }
        }
        if (out.discards && !fk->zs) SF(vreg(kill));
        MOVIF(out_cond(), dperi(wr::kTlbColor), word);
    } else {
        MOV(dperi(wr::kTlbColor), simm(0)); // the scoreboard is taken and released by every shader
    }
    if (last_switch != kNone) f.code[last_switch].sig = Sig::kLastThrsw;
    f.threadable = last_switch != kNone;
    SIG(Sig::kEnd);
    return true;
}

// Component c of an attribute from its words of memory
Opd Sel::attr_comp(abi::PipeFmt fmt, const uint32_t* w, uint32_t c) {
    using F = abi::PipeFmt;
    enum class T : uint8_t { kRaw, kHalf, kU8, kS8, kU16, kS16, k1010102 } t = T::kRaw;
    uint32_t n = 4;
    bool norm = false, to_float = true, integer = false;
    switch (fmt) {
    case F::kNone: case F::kR32G32B32A32Float: break;
    case F::kR32G32B32Float: n = 3; break;
    case F::kR32G32Float: n = 2; break;
    case F::kR32Float: n = 1; break;
    case F::kR32G32B32A32Uint: case F::kR32G32B32A32Sint: integer = true; break;
    case F::kR32G32B32Uint: case F::kR32G32B32Sint: n = 3, integer = true; break;
    case F::kR32G32Uint: case F::kR32G32Sint: n = 2, integer = true; break;
    case F::kR32Uint: case F::kR32Sint: n = 1, integer = true; break;
    case F::kR16G16B16A16Float: t = T::kHalf; break;
    case F::kR16G16Float: t = T::kHalf, n = 2; break;
    case F::kR8G8B8A8Unorm: t = T::kU8, norm = true; break;
    case F::kB8G8R8A8Unorm: t = T::kU8, norm = true, c = c == 0 || c == 2 ? 2 - c : c; break;
    case F::kR8G8B8A8Snorm: t = T::kS8, norm = true; break;
    case F::kR8G8B8A8Uscaled: t = T::kU8; break;
    case F::kR8G8B8A8Uint: t = T::kU8, to_float = false, integer = true; break;
    case F::kR8G8B8A8Sint: t = T::kS8, to_float = false, integer = true; break;
    case F::kR16G16Unorm: t = T::kU16, norm = true, n = 2; break;
    case F::kR16G16B16A16Unorm: t = T::kU16, norm = true; break;
    case F::kR16G16Snorm: t = T::kS16, norm = true, n = 2; break;
    case F::kR16G16B16A16Snorm: t = T::kS16, norm = true; break;
    case F::kR16G16Sscaled: t = T::kS16, n = 2; break;
    case F::kR16G16B16A16Sscaled: t = T::kS16; break;
    case F::kR16G16Sint: t = T::kS16, to_float = false, integer = true, n = 2; break;
    case F::kR16G16B16A16Sint: t = T::kS16, to_float = false, integer = true; break;
    case F::kR10G10B10A2Unorm: t = T::k1010102, norm = true; break;
    default: return fail("vertex format unsupported"), simm(0);
    }
    if (c >= n) return c == 3 ? (integer ? simm(1) : kf(1.0f)) : simm(0);
    const Unpack half = c & 1 ? Unpack::k16b : Unpack::k16a, byte = static_cast<Unpack>(static_cast<uint32_t>(Unpack::k8a) + c);
    switch (t) {
    case T::kRaw: return vreg(w[c]);
    case T::kHalf: return field(w[c / 2], half, true);
    case T::kU8: {
        if (norm) return field(w[0], byte, true);
        const Opd v = field(w[0], byte, false);
        return to_float ? itof(v) : v;
    }
    case T::kS8: case T::kS16: {
        Opd v;
        if (t == T::kS16) v = field(w[c / 2], half, false);
        else v = va(AddOp::kAsr, c < 3 ? va(AddOp::kShl, vreg(w[0]), k(24 - 8 * c)) : vreg(w[0]), k(24));
        if (!to_float) return v;
        v = itof(v);
        return norm ? va(AddOp::kFmax, fmulv(v, konst(f2u(t == T::kS16 ? 1.0f / 32767.0f : 1.0f / 127.0f))), konst(f2u(-1.0f))) : v;
    }
    case T::kU16: return fmulv(itof(c & 1 ? va(AddOp::kShr, vreg(w[c / 2]), k(16)) : va(AddOp::kAnd, vreg(w[c / 2]), konst(0xffff))), konst(f2u(1.0f / 65535.0f)));
    case T::k1010102: {
        const Opd v = c ? va(AddOp::kShr, vreg(w[0]), k(10 * c)) : vreg(w[0]);
        if (c == 3) return fmulv(itof(v), konst(f2u(1.0f / 3.0f)));
        return fmulv(itof(va(AddOp::kAnd, v, konst(0x3ff))), konst(f2u(1.0f / 1023.0f)));
    }
    }
    return simm(0);
}

bool Sel::vs_prologue() {
    uint8_t want[kMaxAttribs] = {};
    for (const sh::Io& io : m.inputs) {
        if (io.sem != sh::Sem::kGeneric || io.index >= kMaxAttribs) return fail("vertex input semantic unsupported");
        if (!(skip_attribs >> io.index & 1)) want[io.index] |= io.mask & 0xf;
    }
    uint32_t total = 0;
    for (uint32_t a = 0; a < kMaxAttribs; ++a) {
        uint32_t n = want[a] ? attr_words(vk->attr[a]) : 0;
        if (want[a] && !n) return fail("vertex format unsupported");
        using F = abi::PipeFmt;
        const F fmt = vk->attr[a];
        const bool wide = fmt == F::kNone || fmt == F::kR32G32B32A32Float || fmt == F::kR32G32B32Float || fmt == F::kR32G32Float;
        while (wide && n > 1 && !(want[a] >> (n - 1))) --n;
        out.attr_words[a] = static_cast<uint8_t>(n);
        total += n;
    }
    // the hardware wants an attribute, and all of what it loaded to be read (Mesa vc4_program.c emit_stub_vpm_read)
    if (!total) out.attr_words[0] = 1, total = 1;
    Vec<uint32_t> words;
    if (!words.resize(total)) return oom = true, false;
    for (uint32_t i = 0; i < total; ++i) {
        if (i % kVpmReadBatch == 0) {
            const uint32_t n = total - i < kVpmReadBatch ? total - i : kVpmReadBatch;
            MOV(dperi(wr::kVpmSetup, 1), konst(kVpmSetup32 | i | (n & 15) << 20));
        }
        words[i] = mov(fifo(rd::kVpm));
    }
    uint32_t at[kMaxAttribs] = {};
    for (uint32_t a = 1; a < kMaxAttribs; ++a) at[a] = at[a - 1] + out.attr_words[a - 1];
    for (uint32_t i = 0; i < m.inputs.size(); ++i) {
        const sh::Io& io = m.inputs[i];
        if (!want[io.index]) continue;
        uint32_t* w = &words[at[io.index]];
        using F = abi::PipeFmt;
        const F fmt = vk->attr[io.index];
        const bool parts = fmt == F::kR16G16B16A16Float || fmt == F::kR16G16Float || fmt == F::kR8G8B8A8Unorm || fmt == F::kB8G8R8A8Unorm ||
                           fmt == F::kR8G8B8A8Uscaled || fmt == F::kR8G8B8A8Uint || fmt == F::kR16G16Snorm || fmt == F::kR16G16B16A16Snorm ||
                           fmt == F::kR16G16Sscaled || fmt == F::kR16G16B16A16Sscaled || fmt == F::kR16G16Sint || fmt == F::kR16G16B16A16Sint;
        for (uint32_t k = 0; parts && k < out.attr_words[io.index]; ++k) f.vregs[w[k]].flags |= kFileA;
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(io.mask >> c & 1)) continue;
            const Opd o = attr_comp(fmt, w, c);
            ins[i * 4 + c] = o.k == Opd::K::kV ? o.v : mov(o);
        }
    }
    return true;
}

bool Sel::vs_epilogue() {
    int pos = -1, psiz = -1;
    for (uint32_t i = 0; i < m.outputs.size(); ++i) {
        const sh::Io& io = m.outputs[i];
        if (io.sem == sh::Sem::kPosition) pos = static_cast<int>(i);
        else if (io.sem == sh::Sem::kPointSize) psiz = static_cast<int>(i);
        else if (io.sem == sh::Sem::kLayer || io.sem == sh::Sem::kViewport) return fail("layer and viewport outputs unsupported");
    }
    if (pos < 0) return fail("vertex shader without position");
    Opd p[4];
    for (uint32_t c = 0; c < 4; ++c) p[c] = vreg(var(outs, static_cast<uint32_t>(pos) * 4 + c));
    const Opd inv_w = rcp(p[3]);
    MOV(dperi(wr::kVpmSetup, 2), konst(kVpmSetup32));
    auto st = [&](Opd v) {
        MOV(dperi(wr::kVpm), v);
        ++out.vpm_out;
    };
    for (uint32_t c = 0; coord && c < 4; ++c) st(c == 2 && vk->clip_half_z ? va(AddOp::kFsub, va(AddOp::kFadd, p[2], p[2]), p[3]) : p[c]);
    // 1/16 pixels from the centre of the viewport: the bias rounds to the nearest where the conversion truncates
    const uint32_t xy = nv(kFileA);
    for (uint32_t c = 0; c < 2; ++c) {
        const Opd t = fmulv(fmulv(p[c], ukind(c ? UniformKind::kViewportYScale : UniformKind::kViewportXScale)), inv_w);
        const Opd i = ftoi(va(AddOp::kFadd, t, konst(f2u(32768.5f))));
        Inst x = mov_inst(dvreg(xy), i);
        x.pack = c ? Pack::k16b : Pack::k16a;
        if (!c) MOV(dvreg(xy), simm(0));
        emit(x);
    }
    st(va(AddOp::kXor, vreg(xy), konst(0x80008000u)));
    st(va(AddOp::kFadd, fmulv(fmulv(p[2], ukind(UniformKind::kViewportZScale)), inv_w), ukind(UniformKind::kViewportZOffset)));
    st(inv_w);
    if (vk->point_size) {
        Opd size = psiz < 0 ? kf(1.0f) : vreg(var(outs, static_cast<uint32_t>(psiz) * 4));
        if (coord) size = va(AddOp::kFmax, size, kf(0.125f)); // HW-2726
        st(size);
        out.point_size = true;
    }
    for (uint32_t i = 0; !coord && i < vk->num_varyings; ++i) {
        const VaryingSlot& v = vk->varyings[i];
        Opd val = simm(0);
        for (uint32_t o = 0; o < m.outputs.size(); ++o)
            if (m.outputs[o].sem == v.sem && m.outputs[o].index == v.index && v.comp < 4) val = vreg(var(outs, o * 4 + v.comp));
        st(val);
    }
    SIG(Sig::kEnd);
    return true;
}

bool Sel::run() {
    for (const sh::Inst& in : m.code) has_cf |= in.op == sh::Op::kIf || in.op == sh::Op::kLoop || in.op == sh::Op::kRet;
    new_block();
    lbl_end = label();
    if (!temps.resize(static_cast<size_t>(m.temps) * 4) || !outs.resize(m.outputs.size() * 4) || !ins.resize(m.inputs.size() * 4)) return oom = true, false;
    for (uint32_t& v : temps) v = kNone;
    for (uint32_t& v : outs) v = kNone;
    for (uint32_t& v : ins) v = kNone;
    if (has_cf) {
        stream = mov(ukind(UniformKind::kStreamAddr));
        exec = mov(simm(0));
        if (!fs) guard = mov(konst(kVertexLoopLimit));
    }
    if (fs ? !fs_prologue() : !vs_prologue()) return false;
    for (const sh::Inst& in : m.code) {
        ir_start = static_cast<uint32_t>(f.code.size()), ir_vstart = static_cast<uint32_t>(f.vregs.size());
        cur = &in;
        rel_words.clear();
        const sh::OpClass cls = sh::op_info(in.op).cls;
        bool ok;
        if (cls == sh::OpClass::kCtl) ok = control(in);
        else if (cls == sh::OpClass::kTex) ok = tex(in);
        else if (cls == sh::OpClass::kD || cls == sh::OpClass::kMem) ok = fail("doubles and memory ops unsupported");
        else ok = alu(in);
        if (!ok || why || oom) return false;
    }
    if (!cf.empty()) return fail("unbalanced control flow");
    if (has_cf) start(lbl_end);
    if (fs ? !fs_epilogue() : !vs_epilogue()) return false;
    for (Inst& i : f.code) {
        if (i.kind != Inst::Kind::kBranch) continue;
        if (i.target >= lbl.size() || lbl[i.target] == kNone) return fail("branch to an unplaced label");
        i.target = lbl[i.target];
    }
    for (VregInfo& v : f.vregs) v.flags &= static_cast<uint8_t>(~kVarTag);
    return !why && !oom;
}

void reset(Program& p) {
    p.code.clear(), p.uniforms.clear(), p.fs_inputs.clear();
    p.threaded = p.point_size = p.discards = p.writes_z = false;
    for (uint8_t& w : p.attr_words) w = 0;
    p.vpm_out = 0;
}

bool compile(const sh::Module& ir, bool fs, const FsKey* fk, const VsKey* vk, bool coord, Program& out, const char** why) {
    const char* unused;
    if (!why) why = &unused;
    *why = nullptr;
    if (!sh::validate(ir, why)) return *why = *why ? *why : "invalid shader IR", false;
    if (ir.stage != (fs ? sh::Stage::kFragment : sh::Stage::kVertex)) return *why = "stage does not match the compile call", false;
    Func f;
    Vec<uint8_t> read;
    for (uint8_t skip = 0;;) {
        reset(out);
        f = Func{};
        f.fs = fs;
        Sel s(ir, f, out, fs, coord, fk, vk, skip);
        if (!s.run()) return *why = s.why ? s.why : "out of memory", false;
        // the words of the attributes are the first values the VPM gives, in this order
        Vec<uint32_t> word;
        for (const Inst& i : f.code)
            if (!fs && i.kind == Inst::Kind::kAlu && i.src[0].k == Opd::K::kFifo && !word.push(i.dst.v)) return *why = "out of memory", false;
        if (!prepare(f, read, why)) return false;
        if (fs) break;
        uint8_t idle = 0;
        uint32_t at = 0;
        for (uint32_t a = 0; a < kMaxAttribs; ++a) {
            bool used = false;
            for (uint32_t w = 0; w < out.attr_words[a]; ++w) used |= read[word[at + w]];
            if (out.attr_words[a] && !used) idle |= static_cast<uint8_t>(1u << a);
            at += out.attr_words[a];
        }
        if (!idle || at == 1) break; // the only word may be the one that has to be there
        skip |= idle;
    }
    for (int threaded = f.threadable; threaded >= 0; --threaded) {
        Vec<Loc> loc;
        if (!allocate(f, threaded, loc, why)) continue;
        if (!schedule(f, loc, threaded, out, why)) return false;
        out.threaded = threaded;
        uint32_t at = 0;
        return qpu::validate(out.code.data(), static_cast<uint32_t>(out.code.size()), fs, threaded, why, &at);
    }
    return false;
}

} // namespace
} // namespace cg

uint32_t attr_words(abi::PipeFmt fmt) {
    using F = abi::PipeFmt;
    switch (fmt) {
    case F::kNone: case F::kR32G32B32A32Float: case F::kR32G32B32A32Uint: case F::kR32G32B32A32Sint: return 4;
    case F::kR32G32B32Float: case F::kR32G32B32Uint: case F::kR32G32B32Sint: return 3;
    case F::kR32G32Float: case F::kR32G32Uint: case F::kR32G32Sint: case F::kR16G16B16A16Float: case F::kR16G16B16A16Unorm:
    case F::kR16G16B16A16Snorm: case F::kR16G16B16A16Sscaled: case F::kR16G16B16A16Sint: return 2;
    case F::kR32Float: case F::kR32Uint: case F::kR32Sint: case F::kR16G16Float: case F::kR16G16Unorm: case F::kR16G16Snorm:
    case F::kR16G16Sscaled: case F::kR16G16Sint: case F::kR8G8B8A8Unorm: case F::kB8G8R8A8Unorm: case F::kR8G8B8A8Snorm:
    case F::kR8G8B8A8Uscaled: case F::kR8G8B8A8Uint: case F::kR8G8B8A8Sint: case F::kR10G10B10A2Unorm: return 1;
    default: return 0;
    }
}

bool compile_fs(const gpu::shader::Module& ir, const FsKey& key, Program& out, const char** why) {
    return cg::compile(ir, true, &key, nullptr, false, out, why);
}
bool compile_vs(const gpu::shader::Module& ir, const VsKey& key, bool coord, Program& out, const char** why) {
    return cg::compile(ir, false, nullptr, &key, coord, out, why);
}

} // namespace fb::vc4
