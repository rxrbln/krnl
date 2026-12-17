// GLSL lowering to shader IR: expressions, inlined calls, structured control flow, built-in functions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/glsl/internal.h"

namespace gpu::shader::glsl {
namespace {

constexpr float kPi = 3.14159265358979323846f;


// Greatest common divisor, 0 for no value yet
uint32_t divisor(uint32_t a, uint32_t b) {
    while (b) {
        const uint32_t r = a % b;
        a = b, b = r;
    }
    return a;
}

// A value or location: registers (file/index/rel/swizzle), a constant (cv into Shader::consts or an
// immediate index), sampler index, or a dynamically selected vector component.
struct Val {
    Type t;
    File file = File::kNone;
    uint16_t buf = 0;
    uint8_t rel_comp = 0, swz = kSwzId;
    uint32_t index = 0, rel = kNoRel;
    bool neg = false, abs = false, fresh = false;
    uint32_t cv = kNone;
    uint32_t samp = kNone;
    uint32_t dyn = kNone; // register holding a dynamic vector component index (.x)
    uint8_t dyn_n = 0;
    uint32_t samp_dyn = kNone; // register (.samp_dyn_comp) holding the unit offset from samp, below samp_n
    uint32_t samp_step = 0;   // that the offset is a multiple of
    uint8_t samp_dyn_comp = 0;
    uint32_t samp_n = 0;
    // Location in a uniform block without a slot per vector: static byte offset, rel counts vec4s
    bool blk = false, rowm = false;
    uint32_t boff = 0;
    uint32_t vtx = 0; // input or output of all vertices: slots per vertex
    // Location in a storage buffer (unit) or in shared memory: byte offset boff plus register moff.x, components step
    // bytes apart, rowm as above
    enum Mem : uint8_t { kNoMem, kBufMem, kSharedMem, kIoMem } mem = kNoMem;
    bool tight = false; // std430 layout
    uint8_t step = 4;
    uint32_t unit = 0, moff = kNone;
    // Element register bdyn.x of an array of bn uniform or storage blocks, buf or unit is that of the first
    uint32_t bdyn = kNone, bn = 0;
    // kIoMem: index counts in Lower::iomap. Dynamic indices other than that of the vertex stay pending: register moff.x
    // is a multiple of dstep to add, within dlen slots from dfirst on
    uint32_t dfirst = 0, dlen = 0, dstep = 0;
    bool reg_mem() const { return mem != kNoMem && mem != kIoMem; }
};

// Register and components of one slot of a tessellation shader input or output; without register it reads as zero
struct IoSlot {
    uint32_t reg = kNone;
    uint8_t comp = 0, n = 4;
};

struct FnCtx {
    Val ret;
    bool has_ret = false, wrapper = false;
    uint32_t flag = kNone;
    int depth = 0;
    uint32_t loop_returns = 0;
};

// Enclosing statement break and continue refer to
struct Ctl {
    enum Kind : uint8_t { kLoop, kChain, kSwitchLoop } kind; // kChain: switch lowered to an if chain
    uint32_t cont = kNone; // kSwitchLoop: flag register requesting a continue of the enclosing loop
};

struct Shadow {
    Val tmp;
    uint32_t out;
    uint32_t slots;
};

struct Lower {
    const Shader& sh;
    Module& m;
    const SymLink* links = nullptr;
    Vec<char>* log = nullptr;
    bool ok = true;
    Vec<Val> vars;
    Vec<uint8_t> bound;
    Vec<uint32_t> alloc_first, alloc_len, declared;
    Vec<FnCtx> fns;
    Vec<Ctl> ctl;
    Vec<Shadow> shadows;
    Vec<IoSlot> iomap;
    Vec<Use> uses;
    int loop_depth = 0;
    uint32_t cbuf_vec4s = 0;
    // Constant arrays indexed dynamically: read-only data in constant buffer 0 after the uniforms
    struct ConstArr {
        uint32_t cv, slots, slot;
    };
    Vec<ConstArr> const_arrs;
    Vec<uint32_t>* const_data = nullptr;
    uint32_t max_vec4s = 0;

    Lower(const Shader& s, Module& mod) : sh(s), m(mod) {}

    void fail(const char* msg) {
        if (log && ok) {
            log_str(*log, "error: ");
            log_str(*log, msg);
            log_str(*log, "\n");
        }
        ok = false;
    }

    // ---- operand helpers ----
    Val tmp(const Type& t) {
        Val v;
        v.t = t, v.file = File::kTemp, v.fresh = true;
        const uint32_t n = slots(sh, t) ? slots(sh, t) : 1;
        v.index = m.temp(n);
        if (t.arr() || t.matrix() || t.base == Base::kStruct) alloc_first.push(v.index), alloc_len.push(n);
        return v;
    }
    Val fimm(float x) { return uimm(f2u(x), mk(Base::kFloat)); }
    Val iimm(int32_t x) { return uimm(static_cast<uint32_t>(x), mk(Base::kInt)); }
    Val uimm(uint32_t x, const Type& t) {
        Val v;
        v.t = t, v.file = File::kImm, v.index = m.imm_u(x, x, x, x);
        return v;
    }
    Val vimm(const uint32_t* x, uint8_t n, Base b) {
        Val v;
        v.t = mk(b, n), v.file = File::kImm;
        uint32_t l[4] = {0, 0, 0, 0};
        for (uint8_t i = 0; i < 4; ++i) l[i] = x[i < n ? i : n - 1];
        v.index = m.imm_u(l[0], l[1], l[2], l[3]);
        return v;
    }
    static Val comp(Val v, uint8_t c) {
        v.swz = swz_rep(swz_comp(v.swz, c));
        v.t = mk(v.t.base);
        return v;
    }
    static Val bcast(Val v, uint8_t n) {
        if (n > 1 && v.t.rows == 1 && v.t.cols == 1 && !v.t.arr()) v.swz = swz_rep(swz_comp(v.swz, 0));
        return v;
    }
    static Val with_type(Val v, const Type& t) {
        v.t = t;
        return v;
    }
    static bool basic(const Type& t) { return t.basic() && !t.arr() && t.cols == 1; }

    // Source operand for slot k of v
    Src src(const Val& v, uint32_t k = 0) {
        Src s;
        if (v.file == File::kImm) {
            s.file = File::kImm, s.swizzle = v.swz;
            if (v.cv == kNone) {
                s.index = v.index;
            } else {
                uint32_t off = 0, n = v.t.rows;
                if (!basic(v.t)) {
                    Vec<SlotDesc> sl;
                    slot_list(sh, v.t, sl);
                    if (k < sl.size()) off = sl[k].comp, n = sl[k].n;
                    s.swizzle = kSwzId;
                } else {
                    off = k * v.t.rows;
                }
                // Swizzle refers to the underlying constant vector, resolve it into the lanes
                uint32_t l[4];
                for (uint32_t i = 0; i < 4; ++i) l[i] = sh.consts[v.cv + off + swz_comp(s.swizzle, i < n ? i : n - 1)];
                s.swizzle = kSwzId;
                s.index = m.imm_u(l[0], l[1], l[2], l[3]);
            }
        } else {
            s.file = v.file, s.swizzle = v.swz, s.buf = v.buf, s.index = v.index + k, s.rel = v.rel,
            s.rel_comp = v.rel_comp;
            if (v.vtx) s.buf = static_cast<uint16_t>(k / v.vtx), s.index = v.index + k % v.vtx;
        }
        s.neg = v.neg, s.abs = v.abs;
        return s;
    }
    static Dst dst(const Val& v, uint32_t k, uint8_t mask) {
        Dst d;
        d.file = v.file, d.mask = mask, d.index = v.index + k, d.rel = v.rel, d.rel_comp = v.rel_comp;
        return d;
    }
    Inst& emit(Op op, const Dst& d, const Src& a = {}, const Src& b = {}, const Src& c = {}) {
        return m.emit(op, d, a, b, c);
    }
    // Move that honours float source modifiers
    void mov(const Dst& d, const Val& v) {
        if (v.neg || v.abs) emit(Op::kMul, d, src(v), src(fimm(1.0f)));
        else emit(Op::kMov, d, src(v));
    }

    // Removes neg/abs modifiers so the value can feed non-float ops
    Val plain(const Val& v) {
        if (!v.neg && !v.abs) return v;
        Val r = tmp(v.t);
        const uint32_t n = basic(v.t) ? 1 : v.t.cols;
        for (uint32_t k = 0; k < n; ++k) emit(Op::kMul, dst(r, k, mask_n(v.t.rows)), src(v, k), src(fimm(1.0f)));
        return r;
    }
    // Scalar register usable as a relative index
    Val reg(const Val& v) {
        if (v.file == File::kTemp && !v.neg && !v.abs && v.rel == kNoRel) return v;
        Val r = tmp(mk(v.t.base));
        emit(Op::kMov, dst(r, 0, 1), src(plain(v)));
        return r;
    }

    // Component-wise op over scalars / vectors / matrix columns with scalar broadcast
    Val alu(Op op, const Type& rt, Val a, Val b = {}, Val c = {}) {
        const bool fl = op_info(op).cls == OpClass::kF;
        Val* ops[3] = {&a, &b, &c};
        for (Val* o : ops)
            if (o->file != File::kNone && !fl) *o = plain(*o);
        Val r = tmp(rt);
        for (uint32_t k = 0; k < rt.cols; ++k) {
            Src s[3];
            for (int i = 0; i < 3; ++i) {
                if (ops[i]->file == File::kNone) continue;
                const Val o = bcast(*ops[i], rt.rows);
                s[i] = src(o, o.t.cols > 1 ? k : 0);
            }
            emit(op, dst(r, k, mask_n(rt.rows)), s[0], s[1], s[2]);
        }
        return r;
    }
    Val f1(Op op, const Val& a) { return alu(op, a.t, a); }
    Val f2(Op op, const Val& a, const Val& b) { return alu(op, a.t.rows >= b.t.rows ? a.t : b.t, a, b); }
    Val f3(Op op, const Val& a, const Val& b, const Val& c) {
        Type t = a.t;
        if (b.t.rows > t.rows) t = b.t;
        if (c.t.rows > t.rows) t = c.t;
        return alu(op, t, a, b, c);
    }
    static Val neg(Val v) {
        v.neg = !v.neg;
        return v;
    }
    Val boolv(Op op, const Val& a, const Val& b) {
        const uint8_t n = a.t.rows > b.t.rows ? a.t.rows : b.t.rows;
        return alu(op, mk(Base::kBool, n), a, b);
    }
    Val sel(const Val& c, const Val& a, const Val& b) {
        Val r = tmp(a.t);
        Vec<SlotDesc> sl;
        slot_list(sh, a.t, sl);
        const Val pa = plain(a), pb = plain(b), pc = plain(c);
        for (uint32_t k = 0; k < sl.size(); ++k)
            emit(Op::kSel, dst(r, k, mask_n(sl[k].n)), src(bcast(pc, 4), 0), src(pa, k), src(pb, k));
        return r;
    }
    Val dot(const Val& a, const Val& b) {
        const uint8_t n = a.t.rows;
        if (n == 1) return f2(Op::kMul, a, b);
        const Op op = n == 2 ? Op::kDp2 : n == 3 ? Op::kDp3 : Op::kDp4;
        Val r = tmp(mk(Base::kFloat));
        emit(op, dst(r, 0, 1), src(a), src(b));
        return r;
    }
    // AND / OR of all components of a bool slot into .x
    Val reduce(Val v, Op op) {
        const uint8_t n = v.t.rows;
        if (n == 1) return v;
        Val r = tmp(mk(Base::kBool));
        v = plain(v);
        emit(op, dst(r, 0, 1), src(comp(v, 0)), src(comp(v, 1)));
        for (uint8_t c = 2; c < n; ++c) emit(op, dst(r, 0, 1), src(r), src(comp(v, c)));
        return r;
    }

    Val convert(const Val& v, Base to) {
        const Base from = v.t.base;
        if (from == to) return v;
        const Type rt = v.t.with(to);
        if (to == Base::kFloat) {
            if (from != Base::kBool) return alu(from == Base::kInt ? Op::kI2F : Op::kU2F, rt, v);
            return alu(Op::kAnd, rt, v, uimm(f2u(1.0f), mk(Base::kInt)));
        }
        if (to != Base::kBool) {
            if (from == Base::kFloat) return alu(to == Base::kInt ? Op::kF2I : Op::kF2U, rt, v);
            if (from != Base::kBool) return with_type(v, rt); // int <-> uint keeps the bit pattern
            return alu(Op::kAnd, rt, v, iimm(1));
        }
        if (from == Base::kFloat) return alu(Op::kSne, rt, v, fimm(0.0f));
        return alu(Op::kINe, rt, v, iimm(0));
    }

    // Bool data read from the constant buffer is normalized to 0 / ~0
    Val norm(const Val& v) {
        if (v.file != File::kConst || v.t.base != Base::kBool || !basic(v.t)) return v;
        return alu(Op::kINe, v.t, v, iimm(0));
    }

    void declare_array(uint32_t idx) {
        size_t lo = 0, hi = alloc_first.size();
        while (lo < hi) {
            const size_t mid = (lo + hi) / 2;
            if (alloc_first[mid] <= idx) lo = mid + 1;
            else hi = mid;
        }
        if (!lo) return;
        const uint32_t f = alloc_first[lo - 1];
        if (idx >= f + alloc_len[lo - 1]) return;
        for (uint32_t d : declared)
            if (d == f) return;
        declared.push(f);
        m.array(f, alloc_len[lo - 1]);
    }

    // ---- storage buffers and shared memory ----
    // Byte address off bytes after location v
    Val mem_addr(const Val& v, uint32_t off) {
        const Type U = mk(Base::kUint);
        if (v.moff == kNone) return uimm(v.boff + off, U);
        const Val r{.t = U, .file = File::kTemp, .swz = swz_rep(0), .index = v.moff};
        return v.boff + off ? alu(Op::kIAdd, U, r, uimm(v.boff + off, U)) : r;
    }
    Inst& mem_op(Op buffer, Op shared, const Val& v, const Dst& d, const Src& a, const Src& b = {}, const Src& c = {}) {
        if (v.mem == Val::kBufMem) m.sbuf(static_cast<uint8_t>(v.unit), buffer != Op::kLdG);
        Inst& i = emit(v.mem == Val::kBufMem ? buffer : shared, d, a, b, c);
        i.unit = static_cast<uint8_t>(v.mem == Val::kBufMem ? v.unit : 0);
        return i;
    }
    void mem_dyn(Val& v, const Val& i, uint32_t stride) {
        const Type U = mk(Base::kUint);
        Val r = alu(Op::kIMul, U, i, uimm(stride, U));
        if (v.moff != kNone) r = alu(Op::kIAdd, U, r, Val{.t = U, .file = File::kTemp, .swz = swz_rep(0), .index = v.moff});
        v.moff = r.index;
    }
    void mem_static_index(Val& v, uint32_t k) {
        const Type t = v.t;
        if (t.arr() && t.base == Base::kStruct && is_block(t)) v.unit += k * t.elem().count();
        else if (t.arr()) v.boff += k * std140_stride(sh, t, v.rowm, v.tight);
        else if (t.matrix() && !v.rowm) v.boff += k * std140_matrix(t, false, v.tight);
        else if (t.matrix()) v.boff += k * 4, v.step = static_cast<uint8_t>(std140_matrix(t, true, v.tight)), v.rowm = false;
        else return void(v = comp(v, static_cast<uint8_t>(k)));
        v.t = t.arr() ? t.elem() : t.col();
    }
    void mem_dyn_index(Val& v, const Val& i) {
        const Type t = v.t;
        if (t.arr()) {
            mem_dyn(v, i, std140_stride(sh, t, v.rowm, v.tight)), v.t = t.elem();
        } else if (t.matrix()) {
            mem_dyn(v, i, v.rowm ? 4 : std140_matrix(t, false, v.tight));
            if (v.rowm) v.step = static_cast<uint8_t>(std140_matrix(t, true, v.tight)), v.rowm = false;
            v.t = t.col();
        } else { // the component the swizzle puts there
            Val c = i;
            if (v.swz != kSwzId) {
                c = iimm(swz_comp(v.swz, 0));
                for (uint8_t k = 1; k < t.rows; ++k) c = sel(alu(Op::kIEq, mk(Base::kBool), i, iimm(k)), iimm(swz_comp(v.swz, k)), c);
            }
            mem_dyn(v, c, v.step);
            v.swz = swz_rep(0), v.t = mk(t.base);
        }
    }
    Val mem_load(const Val& v) {
        uint8_t need = 0;
        for (uint8_t k = 0; k < v.t.rows; ++k) need |= static_cast<uint8_t>(1u << swz_comp(v.swz, k));
        Val r = tmp(mk(v.t.base, 4));
        if (v.step == 4) {
            const Src a = src(mem_addr(v, 0));
            mem_op(Op::kLdG, Op::kLdS, v, dst(r, 0, need), a);
        } else {
            for (uint8_t c = 0; c < 4; ++c) { // the IR adds 4 * c
                if (!(need >> c & 1)) continue;
                const Src a = src(mem_addr(v, c * (v.step - 4u)));
                mem_op(Op::kLdG, Op::kLdS, v, dst(r, 0, static_cast<uint8_t>(1u << c)), a);
            }
        }
        r.swz = v.swz, r.t = v.t, r.fresh = false;
        return v.t.base == Base::kBool ? alu(Op::kINe, v.t, r, iimm(0)) : r;
    }
    void mem_store(const Val& d, Val s) {
        s = bcast(plain(norm(s)), d.t.rows);
        if (d.t.base == Base::kBool) s = alu(Op::kAnd, d.t, s, iimm(1));
        uint8_t mask = 0, sw[4] = {0, 0, 0, 0};
        for (uint8_t j = 0; j < d.t.rows; ++j) {
            const uint8_t ph = swz_comp(d.swz, j);
            mask |= static_cast<uint8_t>(1u << ph), sw[ph] = swz_comp(s.swz, j);
        }
        s.swz = swz(sw[0], sw[1], sw[2], sw[3]);
        if (s.file == File::kImm) s.t = mk(s.t.base, 4);
        const Src data = src(s);
        for (uint8_t c = 0; c < 4; ++c) {
            Dst to;
            to.mask = d.step == 4 ? mask : static_cast<uint8_t>(mask & 1u << c);
            if (!to.mask) continue;
            const Src a = src(mem_addr(d, d.step == 4 ? 0 : c * (d.step - 4u)));
            mem_op(Op::kStG, Op::kStS, d, to, a, data);
            if (d.step == 4) break;
        }
    }
    // Copies aggregates of which at least one is in memory
    void mem_copy(const Val& d, const Val& s) {
        const Type& t = d.t;
        if (basic(t)) return store(d, load(s));
        const uint32_t n = t.arr() ? static_cast<uint32_t>(t.length()) : t.matrix() ? t.cols : sh.structs[t.strct].count;
        for (uint32_t k = 0; k < n; ++k) {
            Val a = d, b = s;
            if (t.arr() || t.matrix()) static_index(a, k), static_index(b, k);
            else field_off(a, k), field_off(b, k);
            mem_copy(a, b);
        }
    }
    // Elements of a runtime-sized array, from the bytes bound
    Val buffer_length(const Val& v) {
        const Type U = mk(Base::kUint);
        if (v.mem != Val::kBufMem) return iimm(v.t.length());
        if (v.bdyn != kNone) {
            const Val r = tmp(mk(Base::kInt));
            emit(Op::kMov, dst(r, 0, 1), src(iimm(0)));
            each_block(v, [&](const Val& e) { emit(Op::kMov, dst(r, 0, 1), src(buffer_length(e))); });
            return r;
        }
        const Val size{.t = U, .file = File::kConst, .swz = swz_rep(static_cast<uint8_t>(v.unit & 3)), .index = sbuf_size + v.unit / 4};
        const Val n = alu(Op::kUDiv, U, alu(Op::kISub, U, size, uimm(v.boff, U)), uimm(std140_stride(sh, v.t, v.rowm, v.tight), U));
        return with_type(sel(alu(Op::kUGe, mk(Base::kBool), size, uimm(v.boff, U)), n, uimm(0, U)), mk(Base::kInt));
    }
    // Operation op of the order of In::kAtomicAdd to kAtomicCompSwap; the comparand comes before the new value
    static AtomOp atom_op(uint32_t op, Base b) {
        constexpr AtomOp kOps[] = {AtomOp::kAdd, AtomOp::kIMin, AtomOp::kIMax, AtomOp::kAnd, AtomOp::kOr, AtomOp::kXor, AtomOp::kXchg, AtomOp::kCmpXchg};
        if (b == Base::kUint && op == 1) return AtomOp::kUMin;
        if (b == Base::kUint && op == 2) return AtomOp::kUMax;
        return kOps[op];
    }
    Val mem_atomic(uint32_t op, const Val& v, const Val& x, const Val& y) {
        if (v.bdyn != kNone) {
            const Val r = tmp(mk(x.t.base));
            emit(Op::kMov, dst(r, 0, 1), src(iimm(0)));
            each_block(v, [&](const Val& e) { emit(Op::kMov, dst(r, 0, 1), src(mem_atomic(op, e, x, y))); });
            return r;
        }
        const AtomOp ao = atom_op(op, x.t.base);
        const bool cas = ao == AtomOp::kCmpXchg;
        const Val r = tmp(mk(x.t.base));
        const uint8_t c = swz_comp(v.swz, 0);
        const Src a = src(mem_addr(v, c * v.step)), d = src(bcast(plain(cas ? y : x), 4)), cmp = cas ? src(bcast(plain(x), 4)) : d;
        mem_op(Op::kAtomG, Op::kAtomS, v, dst(r, 0, 1), a, d, cmp).atom = ao;
        return r;
    }
    Val counter(In in, const Val* a) {
        const Type U = mk(Base::kUint);
        if (a[0].mem == Val::kNoMem) return fail("atomic counter not bound"), uimm(0, U);
        if (in == In::kCounterRead) return mem_load(with_type(a[0], U));
        if (in == In::kCounterInc) return mem_atomic(0, a[0], uimm(1, U), {});
        if (in == In::kCounterDec) return alu(Op::kISub, U, mem_atomic(0, a[0], uimm(~0u, U), {}), uimm(1, U));
        if (in == In::kCounterSub) return mem_atomic(0, a[0], alu(Op::kINeg, U, a[1]), {});
        return mem_atomic(static_cast<uint32_t>(in) - static_cast<uint32_t>(In::kCounterAdd), a[0], a[1], a[2]);
    }

    // ---- inputs and outputs of tessellation shaders ----
    void io_dyn_index(Val& v, const Val& i, uint32_t stride, uint32_t len) {
        const Type I = mk(Base::kInt);
        Val r = alu(Op::kIMul, I, i, iimm(static_cast<int32_t>(stride)));
        if (v.moff == kNone) {
            v.dfirst = v.index, v.dlen = len * stride, v.dstep = stride;
        } else {
            r = alu(Op::kIAdd, I, r, Val{.t = I, .file = File::kTemp, .swz = swz_rep(0), .index = v.moff});
            for (uint32_t a = stride; a;) { // the greatest common divisor
                const uint32_t b = v.dstep % a;
                v.dstep = a, a = b;
            }
        }
        v.moff = r.index;
    }
    // Slot k of v without pending index
    Val io_slot(const Val& v, uint32_t k) {
        const IoSlot& s = iomap[v.index + (v.vtx ? k % v.vtx : k)];
        if (s.reg == kNone) return fimm(0.0f);
        auto at = [&](uint32_t c) { return static_cast<uint8_t>(s.comp + (swz_comp(v.swz, static_cast<uint8_t>(c)) < s.n ? swz_comp(v.swz, static_cast<uint8_t>(c)) : s.n - 1)); };
        Val r{.t = mk(v.t.base, 4), .file = v.file, .swz = swz(at(0), at(1), at(2), at(3)), .index = s.reg};
        if (v.vtx) r.buf = static_cast<uint16_t>(k / v.vtx);
        else r.buf = v.buf, r.rel = v.rel, r.rel_comp = v.rel_comp;
        return r;
    }
    Val io_load(const Val& v) {
        if (v.moff == kNone && v.dyn == kNone && basic(v.t) && v.file == File::kInput) return with_type(io_slot(v, 0), v.t);
        Val from = v, r = v;
        from.moff = from.dyn = kNone;
        r.mem = Val::kNoMem, r.file = File::kTemp, r.buf = 0, r.rel = kNoRel, r.vtx = 0, r.moff = kNone;
        if (v.moff != kNone) { // all elements the index may select
            from.index = v.dfirst, from.swz = kSwzId;
            const uint32_t a = m.temp(v.dlen);
            for (uint32_t k = 0; k < v.dlen; ++k) emit(Op::kMov, rdst(a + k), src(io_slot(from, k)));
            m.array(a, v.dlen);
            r.index = a + (v.index - v.dfirst), r.rel = v.moff, r.rel_comp = 0;
            return load(r);
        }
        if (basic(v.t)) {
            from.swz = kSwzId, r.index = m.temp(1);
            emit(Op::kMov, rdst(r.index), src(io_slot(from, 0)));
            return load(r);
        }
        r = tmp(v.t);
        Vec<SlotDesc> sl;
        slot_list(sh, v.t, sl);
        for (uint32_t k = 0; k < sl.size(); ++k) emit(Op::kMov, dst(r, k, mask_n(sl[k].n)), src(io_slot(from, k)));
        return r;
    }
    // Other invocations see every store, so components of no concern are not written
    void io_store(const Val& d, Val s) {
        if (!basic(d.t)) {
            s = load(s);
            if (s.file != File::kTemp || s.neg || s.abs) s = materialize(s);
            Vec<SlotDesc> sl;
            slot_list(sh, d.t, sl);
            for (uint32_t k = 0; k < sl.size(); ++k) {
                Val a = d, b = s;
                a.index += k, b.index += k, a.t = b.t = mk(sl[k].base, sl[k].n);
                io_store(a, b);
            }
            return;
        }
        s = bcast(plain(load(s)), 4);
        auto put = [&](uint32_t at, uint8_t swizzle, uint8_t n) {
            const IoSlot& o = iomap[at];
            if (o.reg == kNone) return;
            uint8_t mask = 0, sw[4] = {0, 0, 0, 0};
            for (uint8_t j = 0; j < n; ++j) {
                const uint8_t c = static_cast<uint8_t>(o.comp + swz_comp(swizzle, j));
                mask |= static_cast<uint8_t>(1u << c), sw[c] = swz_comp(s.swz, j);
            }
            Val x = s;
            x.swz = swz(sw[0], sw[1], sw[2], sw[3]);
            if (x.file == File::kImm) x.t = mk(x.t.base, 4);
            emit(Op::kMov, odst(o.reg, mask), src(x));
        };
        auto when = [&](uint32_t r, uint32_t is) {
            const Val c = alu(Op::kIEq, mk(Base::kBool), Val{.t = mk(Base::kInt), .file = File::kTemp, .swz = swz_rep(0), .index = r}, iimm(static_cast<int32_t>(is)));
            emit(Op::kIf, {}, src(bcast(c, 4)));
        };
        auto vec = [&](uint32_t at) {
            if (d.dyn == kNone) return put(at, d.swz, d.t.rows);
            for (uint8_t c = 0; c < d.dyn_n; ++c) when(d.dyn, c), put(at, swz_rep(swz_comp(d.swz, c)), 1), emit(Op::kEndIf, {});
        };
        if (d.moff == kNone) return vec(d.index);
        for (uint32_t k = 0; d.index + k < d.dfirst + d.dlen; k += d.dstep) when(d.moff, k), vec(d.index + k), emit(Op::kEndIf, {});
    }

    // ---- images ----
    // Multisampled images are never bound: their units have no samples (GL_MAX_IMAGE_SAMPLES 0)
    static bool ms_image(const Val& v) { return v.t.samp == Samp::k2DMS || v.t.samp == Samp::k2DMSArray; }
    Val image_unit(In in, const Type& rt, const Val* a, uint32_t unit) {
        const Val& iv = a[0];
        const TexTarget tt = image_target(iv.t.samp);
        const bool ms = ms_image(iv);
        if (in == In::kImageSize) return Val{.t = rt, .file = File::kConst, .index = image_size + unit};
        if (in == In::kImageSamples) return Val{.t = rt, .file = File::kConst, .swz = swz_rep(3), .index = image_size + unit};
        m.image(static_cast<uint8_t>(unit), tt, samp_ret(iv.t.ret), in != In::kImageLoad);
        const Src at = src(plain(a[1]));
        Inst* i;
        Val r;
        if (in == In::kImageLoad) {
            r = tmp(rt);
            i = &emit(Op::kLdImg, dst(r, 0, kMaskAll), at);
        } else if (in == In::kImageStore) {
            const Src data = src(plain(a[ms ? 3 : 2]));
            Dst all;
            all.mask = kMaskAll;
            i = &emit(Op::kStImg, all, at, data);
        } else {
            const Val &x = a[ms ? 3 : 2], &y = a[ms ? 4 : 3];
            const AtomOp ao = atom_op(static_cast<uint32_t>(in) - static_cast<uint32_t>(In::kImageAdd), rt.base);
            const bool cas = ao == AtomOp::kCmpXchg;
            r = tmp(rt);
            const Src d = src(bcast(plain(cas ? y : x), 4)), cmp = cas ? src(bcast(plain(x), 4)) : d;
            i = &emit(Op::kAtomImg, dst(r, 0, 1), at, d, cmp);
            i->atom = ao;
        }
        i->unit = static_cast<uint8_t>(unit), i->target = tt;
        return r;
    }
    Val image(In in, const Type& rt, const Val* a) {
        if (a[0].samp == kNone) return fail("image not bound"), a[0];
        if (a[0].samp_dyn == kNone) return image_unit(in, rt, a, a[0].samp);
        // Dynamically indexed array: only the unit the index names is accessed
        const Val idx{.t = mk(Base::kInt), .file = File::kTemp, .swz = swz_rep(a[0].samp_dyn_comp), .index = a[0].samp_dyn};
        const bool value = in != In::kImageStore;
        const Val r = value ? tmp(rt) : Val{};
        if (value) emit(Op::kMov, dst(r, 0, mask_n(rt.rows)), src(iimm(0)));
        for (uint32_t k = 0; k < a[0].samp_n; k += a[0].samp_step) {
            emit(Op::kIf, {}, src(bcast(alu(Op::kIEq, mk(Base::kBool), idx, iimm(static_cast<int32_t>(k))), 4)));
            const Val x = image_unit(in, rt, a, a[0].samp + k);
            if (value) emit(Op::kMov, dst(r, 0, mask_n(rt.rows)), src(x));
            emit(Op::kEndIf, {});
        }
        return r;
    }

    // Calls fn with the location in the block element the dynamic index of v names, the others are not accessed
    template <class F>
    void each_block(const Val& v, const F& fn) {
        const Val idx{.t = mk(Base::kInt), .file = File::kTemp, .swz = swz_rep(0), .index = v.bdyn};
        for (uint32_t k = 0; k < v.bn; ++k) {
            Val e = v;
            e.bdyn = kNone;
            if (v.mem) e.unit += k;
            else e.buf = static_cast<uint16_t>(e.buf + k);
            emit(Op::kIf, {}, src(bcast(alu(Op::kIEq, mk(Base::kBool), idx, iimm(static_cast<int32_t>(k))), 4)));
            fn(e);
            emit(Op::kEndIf, {});
        }
    }
    void block_index(Val& v, const Val& i) {
        const Type e = v.t.elem(), I = mk(Base::kInt);
        Val r = e.arr() ? alu(Op::kIMul, I, i, iimm(static_cast<int32_t>(e.count()))) : i;
        if (v.bdyn == kNone) v.bn = v.t.count();
        else r = alu(Op::kIAdd, I, r, Val{.t = I, .file = File::kTemp, .swz = swz_rep(0), .index = v.bdyn});
        const Val o = tmp(I);
        emit(Op::kMov, dst(o, 0, 1), src(r));
        v.bdyn = o.index, v.t = e;
    }

    // Copies all slots of src into the location dst (same type)
    void copy(const Val& d, const Val& s) {
        if (s.bdyn != kNone) return copy(d, load(s));
        if (d.bdyn != kNone) return each_block(d, [&](const Val& e) { copy(e, s); });
        if (d.mem == Val::kIoMem) return io_store(d, s);
        if (s.mem == Val::kIoMem) return copy(d, io_load(s));
        if (d.mem || s.mem) return mem_copy(d, s);
        if (basic(d.t)) {
            store(d, s);
            return;
        }
        Vec<SlotDesc> sl;
        slot_list(sh, d.t, sl);
        for (uint32_t k = 0; k < sl.size(); ++k) {
            const uint8_t mk_ = mask_n(sl[k].n);
            if (s.file == File::kConst && sl[k].base == Base::kBool) emit(Op::kINe, dst(d, k, mk_), src(s, k), src(iimm(0)));
            else if (s.neg || s.abs) emit(Op::kMul, dst(d, k, mk_), src(s, k), src(fimm(1.0f)));
            else emit(Op::kMov, dst(d, k, mk_), src(s, k));
        }
    }

    // Stores a scalar / vector / aggregate value through a location
    void store(const Val& d, Val s) {
        if (d.bdyn != kNone) {
            s = load(s);
            return each_block(d, [&](const Val& e) { store(e, s); });
        }
        if (!basic(d.t)) {
            copy(d, s);
            return;
        }
        if (d.mem == Val::kIoMem) return io_store(d, s);
        if (d.mem) return mem_store(d, s);
        s = norm(s);
        if (d.dyn != kNone) {
            const Val ps = plain(s);
            for (uint8_t c = 0; c < d.dyn_n; ++c) {
                const uint8_t ph = swz_comp(d.swz, c);
                Val e = tmp(mk(Base::kBool));
                emit(Op::kIEq, dst(e, 0, 1), src(Val{.t = mk(Base::kInt), .file = File::kTemp, .swz = swz_rep(0), .index = d.dyn}),
                     src(iimm(c)));
                Val cur = d;
                cur.dyn = kNone, cur.swz = swz_rep(ph);
                emit(Op::kSel, dst(d, 0, static_cast<uint8_t>(1u << ph)), src(bcast(e, 4)), src(bcast(comp(ps, 0), 4)), src(cur));
            }
            return;
        }
        const uint8_t n = d.t.rows;
        s = bcast(s, n);
        uint8_t mask = 0, sw[4] = {0, 0, 0, 0};
        for (uint8_t j = 0; j < n; ++j) {
            const uint8_t ph = swz_comp(d.swz, j);
            mask |= static_cast<uint8_t>(1u << ph);
            sw[ph] = swz_comp(s.swz, j);
        }
        Val ss = s;
        ss.swz = swz(sw[0], sw[1], sw[2], sw[3]);
        // The swizzle now addresses destination lanes beyond the value's own width
        if (ss.file == File::kImm) ss.t = mk(ss.t.base, 4);
        if (s.neg || s.abs) emit(Op::kMul, dst(d, 0, mask), src(ss), src(fimm(1.0f)));
        else emit(Op::kMov, dst(d, 0, mask), src(ss));
    }

    // Reads a location as a value
    Val load(Val v) {
        if (v.bdyn != kNone) {
            const Val r = tmp(v.t);
            Vec<SlotDesc> sl;
            slot_list(sh, v.t, sl);
            for (uint32_t k = 0; k < sl.size(); ++k) emit(Op::kMov, dst(r, k, mask_n(sl[k].n)), src(iimm(0)));
            each_block(v, [&](const Val& e) { copy(r, load(e)); });
            return r;
        }
        if (v.mem == Val::kIoMem) return io_load(v);
        if (v.mem) {
            if (basic(v.t)) return mem_load(v);
            const Val r = tmp(v.t);
            mem_copy(r, v);
            return r;
        }
        if (v.blk) {
            Val r = tmp(v.t);
            block_copy(r, v);
            return r;
        }
        if (v.dyn != kNone) {
            Val r = tmp(mk(v.t.base));
            Val base = v;
            base.dyn = kNone;
            const Val di{.t = mk(Base::kInt), .file = File::kTemp, .swz = swz_rep(0), .index = v.dyn};
            Val c0 = base;
            c0.swz = swz_rep(swz_comp(v.swz, 0));
            emit(Op::kMov, dst(r, 0, 1), src(c0));
            for (uint8_t c = 1; c < v.dyn_n; ++c) {
                Val e = tmp(mk(Base::kBool));
                emit(Op::kIEq, dst(e, 0, 1), src(di), src(iimm(c)));
                Val cc = base;
                cc.swz = swz_rep(swz_comp(v.swz, c));
                emit(Op::kSel, dst(r, 0, 1), src(e), src(cc), src(r));
            }
            return norm(with_type(r, v.t));
        }
        return norm(v);
    }

    // A constant array as constant buffer data, laid out like a uniform with that initializer; unchanged when the
    // buffer is full
    Val const_array(const Val& v) {
        const uint32_t n = slots(sh, v.t);
        for (const ConstArr& c : const_arrs)
            if (c.cv == v.cv && c.slots == n) return Val{.t = v.t, .file = File::kConst, .index = c.slot};
        if (!const_data) return v;
        const uint32_t at = cbuf_vec4s + static_cast<uint32_t>(const_data->size() / 4);
        if (at + n > max_vec4s) return v;
        Vec<SlotDesc> sl;
        slot_list(sh, v.t, sl);
        const size_t base = const_data->size();
        if (!const_data->resize(base + size_t{n} * 4) || !const_arrs.push(ConstArr{v.cv, n, at})) {
            fail("out of memory");
            return v;
        }
        for (uint32_t k = 0; k < n; ++k)
            for (uint8_t c = 0; c < 4; ++c) (*const_data)[base + k * 4 + c] = k < sl.size() && c < sl[k].n ? sh.consts[v.cv + sl[k].comp + c] : 0;
        return Val{.t = v.t, .file = File::kConst, .index = at};
    }
    Val materialize(const Val& v) {
        Val r = tmp(v.t);
        copy(r, v);
        return r;
    }

    // ---- variables ----
    Type eff_type(uint32_t sym) const {
        Type t = sh.syms[sym].type;
        // Linker-computed active size (trimmed uniforms, gl_TexCoord/gl_FragData, implicit sizes)
        const uint32_t sd = sized_dim(sh, sh.syms[sym]);
        if (t.dims() > sd && links && links[sym].size) t = t.with_dim(sd, static_cast<int32_t>(links[sym].size));
        else if (t.dim(sd) < 0) t = t.with_dim(sd, sh.syms[sym].max_index >= 0 ? sh.syms[sym].max_index + 1 : 1);
        return t;
    }
    void bind(uint32_t sym, const Val& v) {
        vars[sym] = v;
        bound[sym] = 1;
    }
    Val var(uint32_t sym) {
        if (!bound[sym]) {
            const Symbol& s = sh.syms[sym];
            Val v;
            v.t = eff_type(sym);
            if (s.qual == Qual::kShared) { // behind each other in declaration order of use
                const Std140 l = std140(sh, v.t, false, true);
                v.mem = Val::kSharedMem, v.tight = true, v.boff = (m.shared_bytes + l.align - 1) & ~(l.align - 1);
                m.shared_bytes = v.boff + ((l.size + 3) & ~3u);
            } else if (s.qual == Qual::kBuffer || v.t.base == Base::kAtomic) {
                if (!links || links[sym].sbuf == kNone) {
                    fail("storage buffer not allocated");
                    return v;
                }
                v.mem = Val::kBufMem, v.unit = links[sym].sbuf, v.tight = true, v.boff = s.offset;
                if (s.block != kNone) {
                    const Block& b = sh.blocks[s.block];
                    const Struct& st = sh.structs[b.strct];
                    v.tight = b.tight();
                    if (s.memb != kNone) v.rowm = sh.members[st.first + s.memb].row_major, v.boff = std140_offset(sh, st, s.memb, false, v.tight);
                }
            } else if (s.block != kNone) {
                if (!links || !links[sym].cbuf) {
                    fail("uniform block not allocated");
                    return v;
                }
                const Struct& st = sh.structs[sh.blocks[s.block].strct];
                const uint32_t n = sh.blocks[s.block].arr.count();
                for (uint32_t k = 0; k < n; ++k)
                    m.cbuf(static_cast<uint16_t>(links[sym].cbuf + k), std140_offset(sh, st, st.count, false) / 16);
                v.file = File::kConst, v.buf = links[sym].cbuf, v.blk = true;
                if (s.memb != kNone) v.rowm = sh.members[st.first + s.memb].row_major, v.boff = std140_offset(sh, st, s.memb, false);
                v = block_slots(v);
            } else if (s.qual == Qual::kUniform) {
                if (!links || (links[sym].slot == kNone && links[sym].samp == kNone)) {
                    fail("uniform not allocated");
                    return v;
                }
                v.file = links[sym].slot == kNone ? File::kNone : File::kConst;
                v.index = links[sym].slot == kNone ? 0 : links[sym].slot;
                v.samp = links[sym].samp;
                if (const uint8_t c = links[sym].comp) { // packed: components c .. c + rows - 1
                    const uint8_t l = static_cast<uint8_t>(c + v.t.rows - 1);
                    auto at = [&](uint8_t k) { return static_cast<uint8_t>(c + k < l ? c + k : l); };
                    v.swz = swz(at(0), at(1), at(2), at(3));
                }
            } else {
                v = tmp(v.t);
            }
            bind(sym, v);
        }
        Val v = vars[sym];
        v.fresh = false;
        return v;
    }

    // ---- uniform blocks ----
    // Vectors, matrices stored by columns and arrays of these have one vector per vec4: plain constant operands
    Val block_slots(Val v) {
        if (!v.blk || v.t.base == Base::kStruct || (v.rowm && v.t.cols > 1)) return v;
        v.blk = v.rowm = false, v.index = v.boff / 16;
        if (const uint8_t c = v.boff / 4 % 4) {
            const uint8_t l = static_cast<uint8_t>(c + v.t.rows - 1);
            auto at = [&](uint32_t k) { return static_cast<uint8_t>(c + k < l ? c + k : l); };
            v.swz = swz(at(0), at(1), at(2), at(3));
        }
        return v;
    }
    // Row r of a matrix stored by rows, as a vector of its columns
    static Val block_row(Val v, uint8_t r) {
        v.t = mk(v.t.base, v.t.cols), v.blk = v.rowm = false, v.index = v.boff / 16 + r;
        return v;
    }
    void block_copy(const Val& d, const Val& s) {
        if (!s.blk) {
            copy(d, s);
        } else if (s.t.arr() || s.t.base == Base::kStruct) {
            const uint32_t n = s.t.arr() ? static_cast<uint32_t>(s.t.length()) : sh.structs[s.t.strct].count;
            for (uint32_t k = 0; k < n; ++k) {
                Val a = d, b = s;
                if (s.t.arr()) static_index(a, k), static_index(b, k);
                else field_off(a, k), field_off(b, k);
                block_copy(a, b);
            }
        } else {
            for (uint8_t r = 0; r < s.t.rows; ++r)
                for (uint8_t c = 0; c < s.t.cols; ++c)
                    emit(Op::kMov, dst(d, c, static_cast<uint8_t>(1u << r)), src(comp(block_row(s, r), c)));
        }
    }

    // ---- references ----
    // GL_ARB_shading_language_packing: n components of `bits` bits, component 0 in the low bits
    Val pack_norm(const Val& in, uint8_t n, uint32_t bits, bool snorm) {
        const Type F = mk(Base::kFloat), U = mk(Base::kUint);
        const Val v = plain(in);
        const float scale = static_cast<float>((1u << (snorm ? bits - 1u : bits)) - 1u);
        Val r{};
        for (uint8_t k = 0; k < n; ++k) {
            Val c = alu(Op::kMin, F, alu(Op::kMax, F, comp(v, k), fimm(snorm ? -1.0f : 0.0f)), fimm(1.0f));
            c = alu(Op::kRound, F, alu(Op::kMul, F, c, fimm(scale)));
            Val u = snorm ? with_type(alu(Op::kF2I, mk(Base::kInt), c), U) : alu(Op::kF2U, U, c);
            if (snorm) u = alu(Op::kAnd, U, u, uimm((1u << bits) - 1u, U));
            if (k) u = alu(Op::kShl, U, u, uimm(k * bits, U));
            r = k ? alu(Op::kOr, U, r, u) : u;
        }
        return r;
    }
    Val unpack_norm(const Val& in, uint8_t n, uint32_t bits, bool snorm) {
        const Type F = mk(Base::kFloat), U = mk(Base::kUint), I = mk(Base::kInt);
        const Val p = plain(in);
        const float scale = static_cast<float>((1u << (snorm ? bits - 1u : bits)) - 1u);
        Val r = tmp(mk(Base::kFloat, n));
        for (uint8_t k = 0; k < n; ++k) {
            Val f;
            if (snorm) { // sign extension: the field to the top, then an arithmetic shift down
                Val s = alu(Op::kShl, U, p, uimm(32u - (k + 1u) * bits, U));
                f = alu(Op::kI2F, F, alu(Op::kIShr, I, with_type(s, I), uimm(32u - bits, U)));
            } else {
                f = alu(Op::kU2F, F, alu(Op::kAnd, U, alu(Op::kUShr, U, p, uimm(k * bits, U)), uimm((1u << bits) - 1u, U)));
            }
            f = alu(Op::kDiv, F, f, fimm(scale));
            if (snorm) f = alu(Op::kMax, F, f, fimm(-1.0f)); // -2^(bits-1) maps below -1
            emit(Op::kMov, dst(r, 0, static_cast<uint8_t>(1u << k)), src(bcast(f, 4)));
        }
        return r;
    }
    // Half-float bits of f, rounded to nearest even; NaN stays NaN, overflow becomes infinity
    Val half_bits(const Val& f) {
        const Type F = mk(Base::kFloat), U = mk(Base::kUint), B = mk(Base::kBool);
        auto u = [&](uint32_t x) { return uimm(x, U); };
        const Val bits = with_type(f.neg || f.abs ? alu(Op::kMov, F, f) : f, U);
        const Val sign = alu(Op::kAnd, U, alu(Op::kUShr, U, bits, u(16)), u(0x8000));
        const Val ab = alu(Op::kAnd, U, bits, u(0x7fffffff));
        const Val odd = alu(Op::kAnd, U, alu(Op::kUShr, U, ab, u(13)), u(1));
        const Val norm = alu(Op::kUShr, U, alu(Op::kIAdd, U, alu(Op::kIAdd, U, ab, u(0xc8000fffu)), odd), u(13)); // - (112 << 23) + 0xfff
        // below 2^-14: adding 0.5 leaves the rounded subnormal half in the low mantissa bits
        const Val sub = alu(Op::kISub, U, with_type(alu(Op::kAdd, F, with_type(ab, F), fimm(0.5f)), U), u(0x3f000000));
        Val h = sel(alu(Op::kULt, B, ab, u(0x38800000)), sub, norm);
        h = sel(alu(Op::kUGe, B, ab, u(0x477ff000)), u(0x7c00), h); // 65520 and up round to infinity
        h = sel(alu(Op::kUGe, B, ab, u(0x7f800001)), u(0x7e00), h);
        return alu(Op::kOr, U, h, sign);
    }
    // Float of the half in bits [shift, shift + 16) of p
    Val half_float(const Val& p, uint32_t shift) {
        const Type F = mk(Base::kFloat), U = mk(Base::kUint), B = mk(Base::kBool);
        auto u = [&](uint32_t x) { return uimm(x, U); };
        const Val h = shift ? alu(Op::kUShr, U, p, u(shift)) : p;
        const Val mag = alu(Op::kShl, U, alu(Op::kAnd, U, h, u(0x7fff)), u(13));
        const Val e = alu(Op::kAnd, U, mag, u(0x0f800000));
        const Val norm = alu(Op::kIAdd, U, mag, u(0x38000000)); // exponent bias 15 to 127
        const Val inf = alu(Op::kIAdd, U, norm, u(0x38000000));
        // subnormal: 2^-14 * (1 + m) - 2^-14
        const Val den = with_type(alu(Op::kAdd, F, with_type(alu(Op::kIAdd, U, norm, u(0x00800000)), F), fimm(-0x1p-14f)), U);
        Val o = sel(alu(Op::kIEq, B, e, u(0)), den, norm);
        o = sel(alu(Op::kIEq, B, e, u(0x0f800000)), inf, o);
        o = alu(Op::kOr, U, o, alu(Op::kShl, U, alu(Op::kAnd, U, h, u(0x8000)), u(16)));
        return with_type(o, F);
    }

    // Determinant of the square sub-matrix of m over the columns and rows in the masks, expanded along its
    // first column
    Val minor_det(const Val& m, uint8_t cols, uint8_t rows) {
        const uint8_t c0 = static_cast<uint8_t>(__builtin_ctz(cols)), rest = static_cast<uint8_t>(cols & (cols - 1u));
        Val col = m;
        static_index(col, c0);
        if (!rest) return comp(col, static_cast<uint8_t>(__builtin_ctz(rows)));
        Val acc{};
        bool first = true, odd = false;
        for (uint8_t r = 0; r < 4; ++r) {
            if (!(rows >> r & 1u)) continue;
            const Val sub = minor_det(m, rest, static_cast<uint8_t>(rows & ~(1u << r)));
            const Val e = odd ? neg(comp(col, r)) : comp(col, r);
            acc = first ? alu(Op::kMul, mk(Base::kFloat), e, sub) : alu(Op::kMad, mk(Base::kFloat), e, sub, acc);
            first = false, odd = !odd;
        }
        return acc;
    }

    void static_index(Val& v, uint32_t k) {
        if (v.bdyn != kNone && v.t.arr() && v.t.base == Base::kStruct && is_block(v.t)) return block_index(v, iimm(static_cast<int32_t>(k)));
        if (v.bdyn != kNone && v.blk && v.t.matrix()) v = load(v);
        const Type t = v.t;
        if (v.reg_mem()) return mem_static_index(v, k);
        if (v.vtx) {
            v.buf = static_cast<uint16_t>(k), v.vtx = 0, v.t = t.elem();
            return;
        }
        if (v.blk) {
            if (t.arr() && t.base == Base::kStruct && is_block(t)) v.buf = static_cast<uint16_t>(v.buf + k * t.elem().count());
            else if (t.arr()) v.boff += k * std140_stride(sh, t, v.rowm);
            v.t = t.elem();
            if (!t.arr()) { // column of a matrix stored by rows
                Val r = tmp(t.col());
                for (uint8_t i = 0; i < t.rows; ++i)
                    emit(Op::kMov, dst(r, 0, static_cast<uint8_t>(1u << i)), src(comp(block_row(v, i), static_cast<uint8_t>(k))));
                v = r;
            }
            v = block_slots(v);
            return;
        }
        if (t.arr()) {
            const Type e = t.elem();
            v.index += k * slots(sh, e);
            if (v.samp != kNone) v.samp += k * samplers(sh, e);
            if (v.cv != kNone) v.cv += k * comps(sh, e);
            v.t = e;
        } else if (t.matrix()) {
            v.index += k;
            if (v.cv != kNone) v.cv += k * t.rows;
            v.t = t.col();
        } else {
            v = comp(v, static_cast<uint8_t>(k));
        }
    }
    void dyn_index(Val& v, Val i) {
        if ((v.blk || v.reg_mem()) && v.t.arr() && v.t.base == Base::kStruct && is_block(v.t)) return block_index(v, i);
        if (v.bdyn != kNone && v.blk && v.t.matrix()) v = load(v);
        const Type t = v.t;
        if (v.reg_mem()) return mem_dyn_index(v, i);
        i = reg(i);
        if (v.vtx) {
            v.rel = i.index, v.rel_comp = swz_comp(i.swz, 0), v.vtx = 0, v.t = t.elem();
            return;
        }
        if (!t.arr() && !t.matrix()) {
            if (swz_comp(i.swz, 0)) {
                Val r = tmp(mk(Base::kInt));
                emit(Op::kMov, dst(r, 0, 1), src(i));
                i = r;
            }
            if (v.neg || v.abs) v = materialize(v);
            v.dyn = i.index;
            v.dyn_n = t.rows;
            v.t = mk(t.base);
            return;
        }
        if (v.blk) {
            block_dyn_index(v, i);
            return;
        }
        const Type e = t.arr() ? t.elem() : t.col();
        if (v.mem) {
            io_dyn_index(v, i, t.arr() ? slots(sh, e) : 1, t.arr() ? static_cast<uint32_t>(t.length()) : t.cols);
            v.t = e;
            return;
        }
        if (t.arr() && v.samp != kNone && t.length() > 0 && samplers(sh, e)) {
            // The texture call selects among the array's units by the unit offset from samp
            const uint32_t step = samplers(sh, e);
            samp_offset(v, step == 1 ? i : alu(Op::kIMul, mk(Base::kInt), i, iimm(static_cast<int32_t>(step))));
            v.samp_n = (v.samp_n ? v.samp_n : 1) + static_cast<uint32_t>(t.length() - 1) * step;
            v.samp_step = divisor(v.samp_step, step);
            if (t.base != Base::kStruct || !slots(sh, e)) return void(v.t = e);
        }
        if (v.file == File::kImm && v.cv != kNone && t.arr() && !v.neg && !v.abs) v = const_array(v);
        if (v.file == File::kImm || v.file == File::kInput || v.file == File::kOutput || v.neg || v.abs)
            v = materialize(v);
        if (v.file == File::kTemp) declare_array(v.index);
        add_rel(v, i, t.arr() ? slots(sh, e) : 1);
        v.t = e;
    }
    void samp_offset(Val& v, const Val& off) {
        Val r = off;
        if (v.samp_dyn != kNone) r = alu(Op::kIAdd, mk(Base::kInt), r, Val{.t = mk(Base::kInt), .file = File::kTemp, .swz = swz_rep(v.samp_dyn_comp), .index = v.samp_dyn});
        r = reg(r);
        v.samp_dyn = r.index, v.samp_dyn_comp = swz_comp(r.swz, 0);
    }
    // Adds i * stride vec4s to the relative index
    void add_rel(Val& v, const Val& i, uint32_t stride) {
        Val r = i;
        if (stride != 1) r = alu(Op::kIMul, mk(Base::kInt), i, iimm(static_cast<int32_t>(stride)));
        if (v.rel != kNoRel) {
            Val prev{.t = mk(Base::kInt), .file = File::kTemp, .swz = swz_rep(v.rel_comp), .index = v.rel};
            r = alu(Op::kIAdd, mk(Base::kInt), r, prev);
        }
        v.rel = r.index, v.rel_comp = swz_comp(r.swz, 0);
    }
    void block_dyn_index(Val& v, const Val& i) {
        const Type t = v.t;
        if (t.arr()) {
            add_rel(v, i, std140_stride(sh, t, v.rowm) / 16);
            v.t = t.elem();
            v = block_slots(v);
            return;
        }
        Val r = tmp(t.col());
        for (uint8_t k = 0; k < t.rows; ++k) {
            Val row = block_row(v, k);
            dyn_index(row, i);
            emit(Op::kMov, dst(r, 0, static_cast<uint8_t>(1u << k)), src(comp(load(row), 0)));
        }
        v = r;
    }
    bool is_block(const Type& t) const {
        for (const Block& b : sh.blocks)
            if (b.strct == t.strct) return true;
        return false;
    }
    void field_off(Val& v, uint32_t mi) {
        const Struct& st = sh.structs[v.t.strct];
        if (v.reg_mem()) {
            v.boff += std140_offset(sh, st, mi, v.rowm, v.tight);
            v.t = sh.members[st.first + mi].type, v.rowm |= sh.members[st.first + mi].row_major;
            return;
        }
        if (v.blk) {
            v.boff += std140_offset(sh, st, mi, v.rowm);
            v.t = sh.members[st.first + mi].type, v.rowm |= sh.members[st.first + mi].row_major;
            v = block_slots(v);
            return;
        }
        for (uint32_t i = 0; i < mi; ++i) {
            const Type& mt = sh.members[st.first + i].type;
            v.index += slots(sh, mt);
            if (v.samp != kNone) v.samp += samplers(sh, mt);
            if (v.cv != kNone) v.cv += comps(sh, mt);
        }
        v.t = sh.members[st.first + mi].type;
    }
    // Out and inout arguments are lvalues evaluated once, before the call (GLSL 1.20 section 6.1.1):
    // dynamic indices are copied so the callee changing the index variable does not move the copy-out.
    Val pinned(Val v) {
        auto copy_index = [&](uint32_t reg, uint8_t c) {
            const Val r = tmp(mk(Base::kInt));
            emit(Op::kMov, dst(r, 0, 1), src(Val{.t = mk(Base::kInt), .file = File::kTemp, .swz = swz_rep(c), .index = reg}));
            return r.index;
        };
        if (v.rel != kNoRel) v.rel = copy_index(v.rel, v.rel_comp), v.rel_comp = 0;
        if (v.dyn != kNone) v.dyn = copy_index(v.dyn, 0);
        return v;
    }
    Val ref(uint32_t id) {
        const Node n = sh.nodes[id];
        switch (n.kind) {
        case NK::kVar: return var(n.a);
        case NK::kIndex: {
            Val b = ref(n.a);
            const Node& in = sh.nodes[n.b];
            if (in.kind == NK::kConst) static_index(b, sh.consts[in.a]);
            else dyn_index(b, expr(n.b));
            b.fresh = false;
            return b;
        }
        case NK::kField: {
            Val b = ref(n.a);
            field_off(b, n.b);
            b.fresh = false;
            return b;
        }
        case NK::kSwizzle: {
            Val b = ref(n.a);
            uint8_t c[4];
            for (uint8_t i = 0; i < 4; ++i) c[i] = swz_comp(b.swz, swz_comp(static_cast<uint8_t>(n.b), i));
            b.swz = swz(c[0], c[1], c[2], c[3]);
            b.t = n.type;
            return b;
        }
        default: return expr(id);
        }
    }

    // ---- expressions ----
    Val constant(const Node& n) {
        Val v;
        v.t = n.type, v.file = File::kImm, v.cv = n.a;
        return v;
    }
    bool pure(uint32_t id) const;
    bool reads_writable_global(uint32_t id) const;
    Val expr(uint32_t id);
    void expr_void(uint32_t id);
    Val binary(uint8_t op, const Val& a, const Val& b, const Type& rt);
    Val compare(const Val& a, const Val& b, bool eq);
    Val assign(const Node& n, bool want);
    Val incdec(const Node& n, bool want);
    Val ctor(const Node& n);
    Val call(const Node& n);
    Val intrin(const Node& n);
    Val sample(In in, const Type& rt, const Val* a);
    Val sample_unit(In in, const Type& rt, const Val* a);
    Val gather(In in, const Val* a);
    Val interp_at(In in, uint32_t arg, const Type& rt, const Val& at);
    Val msb(const Val& v, const Type& rt);
    Val split(In in, const Val* a, const Val* d);
    Val bit_op(In in, const Type& rt, const Val* a);
    bool native_offset(const Val& off, TexTarget tt, int8_t out[3]) const;
    Val offset_coord(const Val& sv, Val coord, uint8_t mode, const Val* extra, const Val& off);
    Val txs(const Val& sv, const Val& lod);
    Val atan01(const Val& t);
    Val acos_(const Val& x);
    Val sym_by_name(const char* name);

    // ---- statements ----
    void stmt(uint32_t id, bool tail);
    void loop(const Node& n);
    void do_loop(const Node& n);
    void switch_stmt(const Node& n, bool tail);
    void cont();
    void check_return(uint32_t returns);
    void ret(const Node& n, bool tail);
    void inline_body(uint32_t body, const Val* retv);

    bool run(LowerIn& in);
    void prologue();
    void epilogue();
    void dist_in(uint32_t sym, const Type& t);
    void geom_in(uint32_t sym);
    void tess_io(uint32_t sym);
    void packed_io(uint32_t sym, const Val& v, bool out);
    const Vec<Io>* need = nullptr;
    bool clip_out = true; // clip distances of this stage reach the clipper
    uint32_t scalar_shadow = 0, sampler_lod = kNone, sbuf_size = kNone, image_size = kNone, tex_samples = kNone;
};

uint32_t list_at(const Shader& sh, const Node& n, uint32_t i) { return sh.lists[n.b + i]; }

bool Lower::pure(uint32_t id) const { return pure_expr(sh, id); }


bool Lower::reads_writable_global(uint32_t id) const {
    if (id == kNone) return false;
    const Node& n = sh.nodes[id];
    switch (n.kind) {
    case NK::kConst: return false;
    case NK::kVar: {
        const Symbol& s = sh.syms[n.a];
        return (s.flags & kSymGlobal) && s.qual != Qual::kUniform && s.qual != Qual::kAttribute &&
               !(s.flags & kSymReadOnly) && s.qual != Qual::kVertIn && s.qual != Qual::kPatchIn && !(s.qual == Qual::kVarying && sh.stage == Stage::kFragment);
    }
    case NK::kField: case NK::kSwizzle: return reads_writable_global(n.a);
    case NK::kCall: case NK::kIntrin: case NK::kCtor:
        for (uint32_t i = 0; i < n.c; ++i)
            if (reads_writable_global(list_at(sh, n, i))) return true;
        return false;
    default: return reads_writable_global(n.a) || reads_writable_global(n.b) || reads_writable_global(n.c);
    }
}

Val Lower::compare(const Val& a0, const Val& b0, bool eq) {
    Vec<SlotDesc> sl;
    slot_list(sh, a0.t, sl);
    Val acc;
    for (uint32_t k = 0; k < sl.size(); ++k) {
        Val a = a0, b = b0;
        const uint8_t n = sl[k].n;
        const Op op = sl[k].base == Base::kFloat ? Op::kSeq : Op::kIEq;
        Val e = tmp(mk(Base::kBool, n));
        if (op == Op::kIEq) a = plain(a), b = plain(b);
        Src sa = src(a, k), sb = src(b, k);
        Val na, nb;
        if (sl[k].base == Base::kBool && a.file == File::kConst) {
            na = tmp(mk(Base::kBool, n));
            emit(Op::kINe, dst(na, 0, mask_n(n)), sa, src(iimm(0)));
            sa = src(na);
        }
        if (sl[k].base == Base::kBool && b.file == File::kConst) {
            nb = tmp(mk(Base::kBool, n));
            emit(Op::kINe, dst(nb, 0, mask_n(n)), sb, src(iimm(0)));
            sb = src(nb);
        }
        emit(op, dst(e, 0, mask_n(n)), sa, sb);
        Val r = reduce(e, Op::kAnd);
        if (!k) acc = r;
        else acc = alu(Op::kAnd, mk(Base::kBool), acc, r);
    }
    if (!eq) acc = alu(Op::kNot, mk(Base::kBool), acc);
    return acc;
}

Val Lower::binary(uint8_t op, const Val& a, const Val& b, const Type& rt) {
    const bool fl = a.t.base == Base::kFloat, un = a.t.base == Base::kUint;
    switch (op) {
    case kAdd: return alu(fl ? Op::kAdd : Op::kIAdd, rt, a, b);
    case kSub: return fl ? alu(Op::kAdd, rt, a, neg(b)) : alu(Op::kISub, rt, a, b);
    case kDiv: return alu(fl ? Op::kDiv : un ? Op::kUDiv : Op::kIDiv, rt, a, b);
    case kMul:
        if (!fl) return alu(Op::kIMul, rt, a, b);
        if (a.t.matrix() && b.t.matrix()) {
            Val r = tmp(rt);
            for (uint8_t j = 0; j < b.t.cols; ++j) {
                Val bj = b;
                static_index(bj, j);
                for (uint8_t k = 0; k < a.t.cols; ++k) {
                    Val ak = a;
                    static_index(ak, k);
                    if (!k) emit(Op::kMul, dst(r, j, mask_n(rt.rows)), src(ak), src(bcast(comp(bj, 0), 4)));
                    else emit(Op::kMad, dst(r, j, mask_n(rt.rows)), src(ak), src(bcast(comp(bj, k), 4)), src(with_type(r, rt), j));
                }
            }
            return r;
        }
        if (a.t.matrix() && b.t.vector()) {
            Val r = tmp(rt);
            for (uint8_t k = 0; k < a.t.cols; ++k) {
                Val ak = a;
                static_index(ak, k);
                if (!k) emit(Op::kMul, dst(r, 0, mask_n(rt.rows)), src(ak), src(comp(b, 0)));
                else emit(Op::kMad, dst(r, 0, mask_n(rt.rows)), src(ak), src(comp(b, k)), src(r));
            }
            return r;
        }
        if (a.t.vector() && b.t.matrix()) {
            Val r = tmp(rt);
            const Op dp = a.t.rows == 2 ? Op::kDp2 : a.t.rows == 3 ? Op::kDp3 : Op::kDp4;
            for (uint8_t j = 0; j < b.t.cols; ++j) {
                Val bj = b;
                static_index(bj, j);
                emit(dp, dst(r, 0, static_cast<uint8_t>(1u << j)), src(a), src(bj));
            }
            return r;
        }
        return alu(Op::kMul, rt, a, b);
    case kLt: return alu(fl ? Op::kSlt : un ? Op::kULt : Op::kILt, rt, a, b);
    case kGt: return fl ? alu(Op::kSgt, rt, a, b) : alu(un ? Op::kULt : Op::kILt, rt, b, a);
    case kLe: return fl ? alu(Op::kSle, rt, a, b) : alu(un ? Op::kUGe : Op::kIGe, rt, b, a);
    case kGe: return alu(fl ? Op::kSge : un ? Op::kUGe : Op::kIGe, rt, a, b);
    case kEq: return compare(a, b, true);
    case kNe: return compare(a, b, false);
    case kXor: case kBitXor: return alu(Op::kXor, rt, a, b);
    case kMod: return alu(un ? Op::kUMod : Op::kIMod, rt, a, b);
    case kShl: return alu(Op::kShl, rt, a, b);
    case kShr: return alu(un ? Op::kUShr : Op::kIShr, rt, a, b);
    case kBitAnd: return alu(Op::kAnd, rt, a, b);
    case kBitOr: return alu(Op::kOr, rt, a, b);
    default: fail("internal error: bad binary operator"); return a;
    }
}

Val Lower::assign(const Node& n, bool want) {
    const Val d = ref(n.a);
    Val v = expr(n.b);
    if (n.op != kAssignOp) v = binary(n.op, load(d), v, n.type);
    store(d, v);
    (void)want;
    return v;
}

Val Lower::incdec(const Node& n, bool want) {
    const Val d = ref(n.a);
    Val cur = load(d);
    const bool post = (n.op == kPostInc || n.op == kPostDec) && want;
    if (post) cur = materialize(cur);
    const bool inc = n.op == kPreInc || n.op == kPostInc;
    const Val one = n.type.base == Base::kFloat ? fimm(inc ? 1.0f : -1.0f) : iimm(inc ? 1 : -1);
    const Val v = alu(n.type.base == Base::kFloat ? Op::kAdd : Op::kIAdd, n.type, cur, one);
    store(d, v);
    return post ? cur : v;
}

Val Lower::ctor(const Node& n) {
    const Type t = n.type;
    if (!basic(t) && !t.matrix()) {
        Val r = tmp(t);
        uint32_t off = 0;
        for (uint32_t i = 0; i < n.c; ++i) {
            const Val a = expr(list_at(sh, n, i));
            Val d = r;
            d.index += off, d.t = a.t, d.fresh = false;
            copy(d, a);
            off += slots(sh, a.t);
        }
        return r;
    }
    // Convert each argument to the target base type, then gather components
    Vec<Val> args;
    for (uint32_t i = 0; i < n.c; ++i) args.push(convert(load(expr(list_at(sh, n, i))), t.base));
    const Val a0 = args[0];
    if (t.scalar()) return with_type(comp(a0, 0), t);
    if (args.size() == 1 && a0.t.scalar()) {
        if (!t.matrix()) return with_type(bcast(a0, t.rows), t);
        Val r = tmp(t);
        for (uint8_t j = 0; j < t.cols; ++j) {
            uint32_t e[4] = {0, 0, 0, 0};
            e[j < 4 ? j : 0] = j < t.rows ? f2u(1.0f) : 0;
            emit(Op::kMul, dst(r, j, mask_n(t.rows)), src(bcast(a0, 4)), src(vimm(e, 4, Base::kFloat)));
        }
        return r;
    }
    if (args.size() == 1 && a0.t.matrix() && t.matrix()) {
        Val r = tmp(t);
        for (uint8_t j = 0; j < t.cols; ++j) {
            uint32_t e[4] = {0, 0, 0, 0};
            if (j < 4) e[j] = f2u(1.0f);
            const uint8_t rows = a0.t.rows < t.rows ? a0.t.rows : t.rows;
            if (j >= a0.t.cols || rows < t.rows) emit(Op::kMov, dst(r, j, mask_n(t.rows)), src(vimm(e, 4, Base::kFloat)));
            if (j < a0.t.cols) {
                Val c = a0;
                static_index(c, j);
                mov(dst(r, j, mask_n(rows)), c);
            }
        }
        return r;
    }
    // General gather: (argument, slot, component) for every scalar in order
    struct Piece {
        uint32_t arg, slot;
        uint8_t comp;
    };
    Vec<Piece> pieces;
    for (uint32_t i = 0; i < args.size(); ++i) {
        const Type& at = args[i].t;
        for (uint8_t c = 0; c < at.cols; ++c)
            for (uint8_t r = 0; r < at.rows; ++r) pieces.push({i, c, r});
    }
    const uint32_t need = t.rows * t.cols;
    // Single destination slot fed from one source slot: just a swizzle
    if (t.cols == 1) {
        bool one = true;
        for (uint32_t p = 1; p < need; ++p)
            one = one && pieces[p].arg == pieces[0].arg && pieces[p].slot == pieces[0].slot;
        if (one) {
            Val v = args[pieces[0].arg];
            if (v.t.matrix()) static_index(v, pieces[0].slot);
            uint8_t c[4];
            for (uint8_t i = 0; i < 4; ++i) c[i] = swz_comp(v.swz, pieces[i < need ? i : need - 1].comp);
            v.swz = swz(c[0], c[1], c[2], c[3]);
            v.t = t;
            return v;
        }
    }
    Val r = tmp(t);
    for (uint32_t p = 0; p < need;) {
        const uint32_t col = p / t.rows;
        uint32_t q = p;
        uint8_t mask = 0, sw[4] = {0, 0, 0, 0};
        Val sv = args[pieces[p].arg];
        if (sv.t.matrix()) static_index(sv, pieces[p].slot);
        while (q < need && q / t.rows == col && pieces[q].arg == pieces[p].arg && pieces[q].slot == pieces[p].slot) {
            const uint8_t dc = static_cast<uint8_t>(q % t.rows);
            mask |= static_cast<uint8_t>(1u << dc);
            sw[dc] = swz_comp(sv.swz, pieces[q].comp);
            ++q;
        }
        sv.swz = swz(sw[0], sw[1], sw[2], sw[3]);
        // Lanes follow the destination mask, so a constant must resolve all four of them
        if (sv.file == File::kImm) sv.t = mk(sv.t.base, 4);
        mov(dst(r, col, mask), sv);
        p = q;
    }
    return r;
}

Val Lower::sym_by_name(const char* name) {
    for (uint32_t i = 0; i < sh.prelude_syms; ++i)
        if (str_eq(sh.names.str(sh.syms[i].name), name)) return load(var(i));
    fail("internal error: missing built-in");
    return {};
}

// atan(t) for t in [0, 1]: reduction around tan(pi/6), odd series to t^11
Val Lower::atan01(const Val& t) {
    const Type ft = t.t;
    const Val big = alu(Op::kSgt, ft.with(Base::kBool), t, fimm(0.26794919f));
    const Val num = f2(Op::kAdd, t, fimm(-0.57735027f));
    const Val den = alu(Op::kMad, ft, t, fimm(0.57735027f), fimm(1.0f));
    const Val red = f2(Op::kDiv, num, den);
    const Val x = sel(big, red, t);
    const Val z = f2(Op::kMul, x, x);
    constexpr float kC[] = {-1.0f / 11, 1.0f / 9, -1.0f / 7, 1.0f / 5, -1.0f / 3, 1.0f};
    Val p = alu(Op::kMad, ft, z, fimm(kC[0]), fimm(kC[1]));
    for (int i = 2; i < 6; ++i) p = alu(Op::kMad, ft, p, z, fimm(kC[i]));
    p = f2(Op::kMul, p, x);
    const Val off = sel(big, with_type(bcast(fimm(kPi / 6), ft.rows), ft), with_type(bcast(fimm(0.0f), ft.rows), ft));
    return f2(Op::kAdd, p, off);
}

// acos via Abramowitz-Stegun 4.4.46 (|err| < 2e-8)
Val Lower::acos_(const Val& x) {
    const Type ft = x.t;
    Val a = x;
    a.abs = true, a.neg = false;
    constexpr float kC[] = {-0.0012624911f, 0.0066700901f, -0.0170881256f, 0.0308918810f,
                            -0.0501743046f, 0.0889789874f, -0.2145988016f, 1.5707963050f};
    Val p = alu(Op::kMad, ft, a, fimm(kC[0]), fimm(kC[1]));
    for (int i = 2; i < 8; ++i) p = alu(Op::kMad, ft, p, a, fimm(kC[i]));
    const Val s = f1(Op::kSqrt, f2(Op::kAdd, neg(a), fimm(1.0f)));
    const Val r = f2(Op::kMul, s, p);
    const Val ltz = alu(Op::kSlt, ft.with(Base::kBool), x, fimm(0.0f));
    return sel(ltz, f2(Op::kAdd, neg(r), fimm(kPi)), r);
}

// Results in two parts: the first or both are stored through d, the other is returned
Val Lower::split(In in, const Val* a, const Val* d) {
    const Type t = a[0].t, B = t.with(Base::kBool), U = t.with(Base::kUint);
    auto u = [&](uint32_t x) { return uimm(x, mk(Base::kUint)); };
    if (in == In::kModf) {
        const Val w = f1(Op::kTrunc, a[0]), r = f2(Op::kAdd, a[0], neg(w));
        store(d[0], w);
        return r;
    }
    if (in == In::kFrexp) { // zeros, infinities and NaN stay themselves
        auto expo = [&](const Val& v) { return alu(Op::kAnd, U, alu(Op::kUShr, U, with_type(v, U), u(23)), u(0xff)); };
        const Val den = alu(Op::kIEq, B, expo(a[0]), u(0)), x = sel(den, f2(Op::kMul, a[0], fimm(0x1p25f)), a[0]), e = expo(x);
        const Val special = alu(Op::kOr, B, alu(Op::kIEq, B, e, u(0)), alu(Op::kIEq, B, e, u(0xff)));
        const Val m = alu(Op::kOr, U, alu(Op::kAnd, U, with_type(x, U), u(0x807fffff)), u(0x3f000000));
        const Val zero = with_type(u(0), U), bias = sel(den, with_type(u(126 + 25), U), with_type(u(126), U));
        store(d[0], with_type(sel(special, zero, alu(Op::kISub, U, e, bias)), t.with(Base::kInt)));
        return sel(special, a[0], with_type(m, t));
    }
    if (in == In::kUaddCarry || in == In::kUsubBorrow) {
        const bool add = in == In::kUaddCarry;
        const Val r = alu(add ? Op::kIAdd : Op::kISub, t, a[0], a[1]);
        store(d[0], with_type(alu(Op::kAnd, t, add ? alu(Op::kULt, B, r, a[0]) : alu(Op::kULt, B, a[0], a[1]), u(1)), t));
        return r;
    }
    // High word of the product from 16-bit halves
    auto lo = [&](const Val& v) { return alu(Op::kAnd, U, v, u(0xffff)); };
    auto hi = [&](const Val& v) { return alu(Op::kUShr, U, v, u(16)); };
    auto add = [&](const Val& x, const Val& y) { return alu(Op::kIAdd, U, x, y); };
    auto mul = [&](const Val& x, const Val& y) { return alu(Op::kIMul, U, x, y); };
    const Val al = lo(a[0]), ah = hi(a[0]), bl = lo(a[1]), bh = hi(a[1]), lh = mul(al, bh), hl = mul(ah, bl);
    const Val mid = add(hi(mul(al, bl)), add(lo(lh), lo(hl)));
    Val h = add(add(mul(ah, bh), hi(lh)), add(hi(hl), hi(mid)));
    if (in == In::kImulExtended) {
        const Val zero = with_type(iimm(0), t);
        for (int k = 0; k < 2; ++k) h = alu(Op::kISub, U, h, sel(alu(Op::kILt, B, a[k], iimm(0)), a[1 - k], zero));
    }
    const Val low = alu(Op::kIMul, t, a[0], a[1]);
    store(d[0], with_type(h, t));
    store(d[1], low);
    return {};
}

// Number of the highest set bit, -1 without one: the exponent of it as a float
Val Lower::msb(const Val& v, const Type& rt) {
    auto u = [&](uint32_t x) { return uimm(x, mk(Base::kUint)); };
    const Type U = rt.with(Base::kUint);
    Val x = v;
    for (uint32_t s = 1; s <= 16; s *= 2) x = alu(Op::kOr, U, x, alu(Op::kUShr, U, x, u(s)));
    const Val top = alu(Op::kXor, U, x, alu(Op::kUShr, U, x, u(1)));
    const Val e = alu(Op::kISub, rt, alu(Op::kUShr, U, with_type(alu(Op::kU2F, rt.with(Base::kFloat), top), U), u(23)), iimm(127));
    return sel(alu(Op::kIEq, rt.with(Base::kBool), v, iimm(0)), with_type(iimm(-1), rt), e);
}

Val Lower::bit_op(In in, const Type& rt, const Val* a) {
    const Type S = mk(Base::kUint), B = mk(Base::kBool);
    auto u = [&](uint32_t x) { return uimm(x, S); };
    const Val v = plain(a[0]);
    switch (in) {
    case In::kBitCount: {
        Val x = alu(Op::kISub, rt, v, alu(Op::kAnd, rt, alu(Op::kUShr, rt, v, u(1)), u(0x55555555)));
        x = alu(Op::kIAdd, rt, alu(Op::kAnd, rt, x, u(0x33333333)), alu(Op::kAnd, rt, alu(Op::kUShr, rt, x, u(2)), u(0x33333333)));
        x = alu(Op::kAnd, rt, alu(Op::kIAdd, rt, x, alu(Op::kUShr, rt, x, u(4))), u(0x0f0f0f0f));
        return alu(Op::kUShr, rt, alu(Op::kIMul, rt, x, u(0x01010101)), u(24));
    }
    case In::kBitfieldReverse: {
        constexpr uint32_t kMask[5] = {0x55555555u, 0x33333333u, 0x0f0f0f0fu, 0x00ff00ffu, 0x0000ffffu};
        Val x = v;
        for (uint32_t i = 0; i < 5; ++i)
            x = alu(Op::kOr, rt, alu(Op::kAnd, rt, alu(Op::kUShr, rt, x, u(1u << i)), u(kMask[i])), alu(Op::kShl, rt, alu(Op::kAnd, rt, x, u(kMask[i])), u(1u << i)));
        return x;
    }
    case In::kFindLsb: return msb(alu(Op::kAnd, rt, v, alu(Op::kINeg, rt, v)), rt);
    case In::kFindMsb: return msb(v.t.base == Base::kInt ? alu(Op::kXor, rt, v, alu(Op::kIShr, rt, v, u(31))) : v, rt);
    case In::kBitfieldInsert: {
        const Val ones = alu(Op::kISub, S, alu(Op::kShl, S, u(1), a[3]), u(1)), all = sel(alu(Op::kIGe, B, a[3], iimm(32)), u(~0u), ones);
        const Val mask = alu(Op::kShl, S, all, a[2]);
        return alu(Op::kOr, rt, alu(Op::kAnd, rt, v, alu(Op::kNot, S, mask)), alu(Op::kAnd, rt, alu(Op::kShl, rt, a[1], a[2]), mask));
    }
    default: { // kBitfieldExtract: the field to the top, then down with sign or zeros
        const Val up = alu(Op::kISub, S, alu(Op::kISub, S, u(32), a[1]), a[2]), down = alu(Op::kISub, S, u(32), a[2]);
        const Val x = alu(rt.base == Base::kInt ? Op::kIShr : Op::kUShr, rt, alu(Op::kShl, rt, v, up), down);
        return sel(alu(Op::kIEq, B, a[2], iimm(0)), with_type(iimm(0), rt), x);
    }
    }
}

// Input arg at another place of the pixel: the centroid, sample at.x or at.xy from the centre. Its components may be
// spread over registers shared with other inputs
Val Lower::interp_at(In in, uint32_t arg, const Type& rt, const Val& at) {
    const Type I = mk(Base::kInt);
    uint32_t slot = 0, step = 0, id = arg;
    Val dyn;
    auto scan = [&](auto& self, uint32_t n) -> Type {
        const Node& x = sh.nodes[n];
        if (x.kind == NK::kVar) return id = x.a, eff_type(x.a);
        const Type t = self(self, x.a);
        if (x.kind == NK::kField) {
            for (uint32_t k = 0; k < x.b; ++k) slot += slots(sh, sh.members[sh.structs[t.strct].first + k].type);
            return sh.members[sh.structs[t.strct].first + x.b].type;
        }
        const Type e = t.arr() ? t.elem() : t.col();
        const uint32_t n1 = t.arr() ? slots(sh, e) : 1;
        if (sh.nodes[x.b].kind == NK::kConst) return slot += sh.consts[sh.nodes[x.b].a] * n1, e;
        const Val o = alu(Op::kIMul, I, load(expr(x.b)), iimm(static_cast<int32_t>(n1)));
        dyn = step ? alu(Op::kIAdd, I, dyn, o) : o;
        step = divisor(step, n1);
        return e;
    };
    scan(scan, arg);
    if (!ok) return {};
    const Symbol& s = sh.syms[id];
    const SymLink& l = links[id];
    Vec<SlotDesc> sl;
    slot_list(sh, eff_type(id), sl);
    uint8_t sidx = 0;
    const bool user = s.bi == Bi::kNone, dist = is_distance(s.bi);
    const Sem sem = user || dist ? Sem::kGeneric : out_sem(s.bi, sidx);
    const Interp ip = s.flags & kSymFlat ? Interp::kFlat : s.flags & kSymNoPersp ? Interp::kNoPerspective : Interp::kSmooth;
    const Op op = in == In::kInterpCentroid ? Op::kInterpC : in == In::kInterpSample ? Op::kInterpS : Op::kInterpO;
    Val where = at;
    if (in == In::kInterpOffset && (sh.flags & kShUpperLeft)) { // the axes of kFragCoord, while y of the offset points up
        const Val up = materialize(at);
        emit(Op::kMov, dst(up, 0, 2), src(neg(at)));
        where = up;
    }
    const Src place = where.file == File::kNone ? Src{} : src(where);
    auto value = [&](uint32_t k) {
        const Val r = tmp(rt);
        if ((user || dist) && l.slot == kNone) return emit(Op::kMov, dst(r, 0, mask_n(rt.rows)), src(fimm(0.0f))), r;
        for (uint8_t c = 0; c < rt.rows;) {
            auto find = [&](uint8_t j) { // register * 4 + component
                if (dist) return l.slot * 4 + k;
                if (user && l.packed && !l.aligned) return l.slot + sl[k].comp + j;
                return ((user ? l.slot : sidx) + k) * 4 + (user && l.aligned ? l.comp : 0u) + j;
            };
            const uint32_t from = find(c), reg = from / 4;
            uint8_t m1 = 0, sw[4] = {};
            for (; c < rt.rows && find(c) / 4 == reg; ++c) m1 |= static_cast<uint8_t>(1u << c), sw[c] = static_cast<uint8_t>(find(c) & 3);
            uint8_t lanes = 0;
            for (uint8_t j = 0; j < 4; ++j) lanes |= m1 >> j & 1 ? static_cast<uint8_t>(1u << sw[j]) : uint8_t{0};
            const uint32_t i = m.input(sem, static_cast<uint8_t>(reg), ip, lanes);
            m.inputs[i].mask |= lanes;
            emit(op, dst(r, 0, m1), isrc(i, swz(sw[0], sw[1], sw[2], sw[3])), place);
        }
        return r;
    };
    if (!step) return value(slot);
    const Val idx = reg(dyn);
    Val r = value(slot % step);
    for (uint32_t k = slot % step + step; k < sl.size(); k += step)
        r = sel(alu(Op::kIEq, mk(Base::kBool), idx, iimm(static_cast<int32_t>(k) - static_cast<int32_t>(slot))), value(k), r);
    return r;
}

// a: sampler, coordinates, then bias, lod or gradients, then the texel offset
Val Lower::sample(In in, const Type& rt, const Val* a) {
    if (a[0].samp == kNone) {
        fail("sampler not bound");
        return a[0];
    }
    if (a[0].samp_dyn == kNone) return sample_unit(in, rt, a);
    // Dynamically indexed sampler array: fetch from every unit, keep the one the index names
    const Val idx{.t = mk(Base::kInt), .file = File::kTemp, .swz = swz_rep(a[0].samp_dyn_comp), .index = a[0].samp_dyn};
    Val one[5] = {a[0], a[1], a[2], a[3], a[4]};
    one[0].samp_dyn = kNone;
    Val r = sample_unit(in, rt, one);
    for (uint32_t k = a[0].samp_step; k < a[0].samp_n; k += a[0].samp_step) {
        one[0].samp = a[0].samp + k;
        r = sel(alu(Op::kIEq, mk(Base::kBool), idx, iimm(static_cast<int32_t>(k))), sample_unit(in, rt, one), r);
    }
    return r;
}

// Size query: width, height, depth or layers, levels; 1D arrays have the layers in .y
Val Lower::txs(const Val& sv, const Val& lod) {
    Val r = tmp(mk(Base::kInt, 4));
    Inst& i = emit(Op::kTxs, dst(r, 0, kMaskAll), src(bcast(plain(lod), 4)));
    i.unit = static_cast<uint8_t>(sv.samp), i.target = samp_target(sv.t.samp);
    return r;
}

// The IR has no texel offsets: they become a coordinate offset in texels of the level that is sampled. Between two
// levels this uses the nearer one, where hardware offsets each level by its own texels.
Val Lower::offset_coord(const Val& sv, Val coord, uint8_t mode, const Val* extra, const Val& off) {
    const SampShape ss = samp_shape(sv.t.samp);
    const Type ft = mk(Base::kFloat, ss.dims);
    Val size = txs(sv, iimm(0));
    const bool vs = sh.stage != Stage::kFragment;
    if (mode != kTexImplicit || !vs) {
        Val lod;
        if (mode == kTexLod) {
            lod = extra[0];
        } else {
            // Level of detail from the longer screen space derivative in texels of the base level
            Val c = coord, sz = size;
            c.t = ft, sz.t = mk(Base::kInt, ss.dims);
            const Val fs = convert(sz, Base::kFloat);
            const Val dx = f2(Op::kMul, mode == kTexGrad ? extra[0] : f1(Op::kDdx, c), fs);
            const Val dy = f2(Op::kMul, mode == kTexGrad ? extra[1] : f1(Op::kDdy, c), fs);
            const Val rho2 = f2(Op::kMax, f2(Op::kMax, dot(dx, dx), dot(dy, dy)), fimm(1e-20f));
            lod = f2(Op::kMul, f1(Op::kLog2, rho2), fimm(0.5f));
            if (mode == kTexBias) lod = f2(Op::kAdd, lod, extra[0]);
        }
        // The sampler's LOD bias and range (GL 2.1 equations 3.17 and 3.18)
        const Val st{.t = mk(Base::kFloat, 4), .file = File::kConst, .index = sampler_lod + sv.samp};
        lod = f2(Op::kMin, f2(Op::kMax, f2(Op::kAdd, lod, comp(st, 0)), comp(st, 1)), comp(st, 2));
        Val level = alu(Op::kF2I, mk(Base::kInt), f1(Op::kRound, lod));
        const Val last = alu(Op::kIAdd, mk(Base::kInt), comp(size, 3), iimm(-1));
        level = alu(Op::kIMax, level.t, alu(Op::kIMin, level.t, level, last), iimm(0));
        size = txs(sv, level);
    }
    size.t = mk(Base::kInt, ss.dims);
    const Val d = alu(Op::kDiv, ft, convert(off, Base::kFloat), convert(size, Base::kFloat));
    Val r = materialize(coord);
    Val rc = r;
    rc.t = ft;
    emit(Op::kAdd, dst(r, 0, mask_n(ss.dims)), src(rc), src(bcast(d, ss.dims)));
    return r;
}

// Constant offsets within the IR range go into the instruction when the driver takes them
bool Lower::native_offset(const Val& off, TexTarget tt, int8_t out[3]) const {
    if (!sh.opt.tex_offsets || off.file != File::kImm || off.cv == kNone || off.t.rows > offset_axes(tt)) return false;
    for (uint8_t c = 0; c < off.t.rows; ++c) {
        const int32_t v = static_cast<int32_t>(sh.consts[off.cv + swz_comp(off.swz, c)]);
        if (v < kMinTexelOffset || v > kMaxTexelOffset) return false;
        out[c] = static_cast<int8_t>(v);
    }
    return true;
}

// a: sampler, coordinates, shadow reference, offsets, component of a sampler without reference
Val Lower::gather(In in, const Val* a) {
    const Val& sv = a[0];
    const Samp sk = sv.t.samp;
    const SampShape ss = samp_shape(sk);
    const TexTarget tt = samp_target(sk);
    const uint8_t unit = static_cast<uint8_t>(sv.samp);
    const Val c = plain(a[1]), ref = ss.shadow ? plain(a[2]) : Val{}, &off = a[2 + ss.shadow], &cv = a[(in == In::kTexGather ? 2 : 3) + ss.shadow];
    if (ss.shadow) scalar_shadow |= 1u << unit; // the results of the comparison themselves
    Val coord = c, s1 = iimm(cv.file == File::kNone || ss.shadow ? 0 : static_cast<int32_t>(sh.consts[cv.cv + swz_comp(cv.swz, 0)]));
    if (sk == Samp::kCubeArrayShadow) {
        s1 = tmp(mk(Base::kFloat, 2));
        emit(Op::kMov, dst(s1, 0, 1), src(fimm(0.0f)));
        emit(Op::kMov, dst(s1, 0, 2), src(bcast(ref, 4)));
    } else if (ss.shadow) {
        coord = tmp(mk(Base::kFloat, 4));
        emit(Op::kMov, dst(coord, 0, mask_n(c.t.rows)), src(c));
        emit(Op::kMov, dst(coord, 0, static_cast<uint8_t>(1u << c.t.rows)), src(bcast(ref, 4)));
    }
    const Val r = tmp(mk(sv.t.ret, 4));
    const bool constant = off.file == File::kImm && off.cv != kNone;
    if (in == In::kTexGatherOffset && !constant) { // in texels of the base level
        Val o = convert(off, Base::kFloat);
        if (!((1u << static_cast<uint32_t>(tt)) & (1u << static_cast<uint32_t>(TexTarget::kRect) | 1u << static_cast<uint32_t>(TexTarget::kShadowRect)))) {
            Val size = txs(sv, iimm(0));
            size.t = mk(Base::kInt, 2);
            o = alu(Op::kDiv, o.t, o, convert(size, Base::kFloat));
        }
        const Val n = materialize(coord);
        emit(Op::kAdd, dst(n, 0, 3), src(coord), src(o));
        coord = n;
    }
    const uint32_t runs = in == In::kTexGatherOffsets ? 4 : 1;
    for (uint32_t k = 0; k < runs; ++k) {
        const Val t = runs > 1 ? tmp(r.t) : r;
        Inst& i = emit(Op::kTg4, dst(t, 0, kMaskAll), src(coord), src(s1));
        i.unit = unit, i.target = tt;
        // Results of offsets beyond the limits are undefined
        for (uint8_t d = 0; in != In::kTexGather && constant && d < 2; ++d) {
            const int32_t v = static_cast<int32_t>(sh.consts[off.cv + (runs > 1 ? k * 2u + d : swz_comp(off.swz, d))]);
            i.offset[d] = static_cast<int8_t>(v < kMinTexelOffset ? kMinTexelOffset : v > kMaxTexelOffset ? kMaxTexelOffset : v);
        }
        if (runs > 1) emit(Op::kMov, dst(r, 0, static_cast<uint8_t>(1u << k)), src(bcast(comp(t, 3), 4))); // texel i0, j0
    }
    return r;
}

Val Lower::sample_unit(In in, const Type& rt, const Val* a) {
    const Val& sv = a[0];
    const Samp sk = sv.t.samp;
    const SampShape ss = samp_shape(sk);
    const TexTarget tt = samp_target(sk);
    const uint8_t unit = static_cast<uint8_t>(sv.samp);
    m.sampler(unit, tt, samp_ret(sv.t.ret));
    if (ss.shadow && rt.rows == 1) scalar_shadow |= 1u << unit;
    const bool one = sk == Samp::k2DRect || sk == Samp::k2DRectShadow || sk == Samp::kBuffer; // a single level
    if (in == In::kTexSize) return with_type(txs(sv, is_ms(tt) || one ? iimm(0) : a[1]), rt);
    if (in == In::kTexSamples) return Val{.t = rt, .file = File::kConst, .swz = swz_rep(unit & 3), .index = tex_samples + unit / 4u};
    if (in == In::kTexLevels) return with_type(comp(txs(sv, iimm(0)), 3), rt);
    if (in == In::kTexLodq) {
        const Val q = tmp(mk(Base::kFloat, 4));
        Inst& i = emit(Op::kLodq, dst(q, 0, kMaskAll), src(plain(a[1])));
        i.unit = unit, i.target = tt;
        return with_type(q, rt);
    }
    if (is_gather(in)) return with_type(gather(in, a), rt);
    Val r = tmp(mk(sv.t.ret, 4));
    if (in == In::kTexelFetch || in == In::kTexelFetchOffset) {
        Val c = a[1];
        int8_t fo[3] = {0, 0, 0};
        if (in == In::kTexelFetchOffset && !native_offset(a[one ? 2 : 3], tt, fo)) {
            c = materialize(c);
            Val t = c;
            t.t = mk(Base::kInt, ss.dims);
            emit(Op::kIAdd, dst(c, 0, mask_n(ss.dims)), src(t), src(a[one ? 2 : 3]));
        }
        Inst& i = emit(Op::kTxf, dst(r, 0, kMaskAll), src(c), src(bcast(one ? iimm(0) : a[2], 4)));
        i.unit = unit, i.target = tt;
        for (int k = 0; k < 3; ++k) i.offset[k] = fo[k];
        return with_type(r, rt);
    }
    const uint32_t form = static_cast<uint32_t>(in) - static_cast<uint32_t>(In::kTex);
    const bool proj = form & kTexProj, vs = sh.stage != Stage::kFragment;
    const uint8_t mode = form & 3;
    Val extra[2];
    for (int i = 0; i < (mode == kTexGrad ? 2 : mode != kTexImplicit ? 1 : 0); ++i) extra[i] = plain(a[2 + i]);
    const uint32_t oi = tex_offset_arg(in, a[0].t.samp);
    Val off;
    if (oi) {
        off = a[mode == kTexBias ? 2 : oi];
        if (mode == kTexBias) extra[0] = plain(a[3]);
        bool zero = off.file == File::kImm && off.cv != kNone;
        for (uint8_t c = 0; c < off.t.rows && zero; ++c) zero = !sh.consts[off.cv + swz_comp(off.swz, c)];
        if (zero) off.file = File::kNone;
    }
    int8_t no[3] = {0, 0, 0};
    const bool native = off.file != File::kNone && native_offset(off, tt, no);
    const Val c = plain(a[1]);
    const uint8_t n = c.t.rows;
    Op op = Op::kTex;
    Val coord = c;
    if (proj && mode == kTexImplicit && !vs && off.file == File::kNone) {
        op = Op::kTxp;
        uint8_t s[4] = {0, 1, 2, 3};
        if (n == 2) s[1] = s[2] = s[3] = 1;  // 1D: (s, q)
        else if (n == 3) s[3] = 2;           // 2D / rect: (s, t, q)
        if (sk == Samp::k1DShadow) s[1] = 2; // (s, _, r, q)
        coord.swz = swz(swz_comp(c.swz, s[0]), swz_comp(c.swz, s[1]), swz_comp(c.swz, s[2]), swz_comp(c.swz, s[3]));
    } else {
        if (proj) coord = alu(Op::kMul, c.t, c, f1(Op::kRcp, comp(c, static_cast<uint8_t>(n - 1))));
        // The shadow reference follows the coordinates in the IR; 1D shadow coordinates skip .y in GLSL
        if (sk == Samp::k1DShadow)
            coord.swz = swz(swz_comp(coord.swz, 0), swz_comp(coord.swz, 2), swz_comp(coord.swz, 2), swz_comp(coord.swz, 3));
        if (off.file != File::kNone && !native) {
            if (one) {
                coord = materialize(coord);
                Val t = coord;
                t.t = mk(Base::kFloat, 2);
                emit(Op::kAdd, dst(coord, 0, 3), src(t), src(convert(off, Base::kFloat)));
            } else {
                coord = offset_coord(sv, coord, mode, extra, off);
            }
        }
    }
    Src s1, s2;
    if (mode == kTexBias) op = Op::kTxb, s1 = src(bcast(extra[0], 4));
    else if (mode == kTexLod) op = Op::kTxl, s1 = src(bcast(extra[0], 4));
    else if (mode == kTexGrad) op = Op::kTxd, s1 = src(bcast(extra[0], 4)), s2 = src(bcast(extra[1], 4));
    else if (vs) op = Op::kTxl, s1 = src(fimm(0.0f));
    if (sk == Samp::kCubeArrayShadow) { // TXB or TXL of level 0, the reference in .y
        const Val lr = tmp(mk(Base::kFloat, 2));
        emit(Op::kMov, dst(lr, 0, 1), src(fimm(0.0f)));
        emit(Op::kMov, dst(lr, 0, 2), src(bcast(plain(a[2]), 4)));
        op = vs ? Op::kTxl : Op::kTxb, s1 = src(lr);
    }
    Inst& ins = emit(op, dst(r, 0, kMaskAll), src(coord), s1, s2);
    ins.unit = unit, ins.target = tt;
    for (int k = 0; k < 3; ++k) ins.offset[k] = no[k];
    return rt.rows == 1 ? comp(r, 0) : r;
}

Val Lower::intrin(const Node& n) {
    const In in = static_cast<In>(n.op);
    Val a[5];
    const bool tex = is_texture(in), opaque = tex || is_counter(in) || is_image(in);
    const Type rt = n.type;
    if (in == In::kBufLen) return buffer_length(ref(list_at(sh, n, 0)));
    if (in == In::kMemoryBarrier || in == In::kBarrier) {
        emit(in == In::kBarrier ? Op::kBarrier : Op::kMemBar, {});
        return {};
    }
    if (is_mem_atomic(in)) {
        const Val d = ref(list_at(sh, n, 0)), x = load(expr(list_at(sh, n, 1))), y = n.c > 2 ? load(expr(list_at(sh, n, 2))) : Val{};
        return mem_atomic(static_cast<uint32_t>(in) - static_cast<uint32_t>(In::kAtomicAdd), d, x, y);
    }
    if (is_emit(in)) {
        const bool vertex = in == In::kEmitVertex || in == In::kEmitStreamVertex;
        const uint32_t stream = n.c ? sh.consts[sh.nodes[list_at(sh, n, 0)].a] : 0;
        if (vertex) epilogue();
        emit(vertex ? Op::kEmit : Op::kEndPrim, {}).unit = static_cast<uint8_t>(stream);
        return {};
    }
    if (is_interpolate(in)) return interp_at(in, list_at(sh, n, 0), rt, n.c > 1 ? plain(load(expr(list_at(sh, n, 1)))) : Val{});
    if (const uint32_t first = out_args(in); first != kNone) {
        Val d[2];
        for (uint32_t i = 0; i < n.c; ++i) (i < first ? a[i] : d[i - first]) = i < first ? plain(load(expr(list_at(sh, n, i)))) : ref(list_at(sh, n, i));
        return split(in, a, d);
    }
    for (uint32_t i = 0; i < n.c && i < 5; ++i) a[i] = opaque && i == 0 ? ref(list_at(sh, n, i)) : load(expr(list_at(sh, n, i)));
    if (is_counter(in)) return counter(in, a);
    if (is_image(in)) return image(in, rt, a);
    if (tex) return sample(in, rt, a);
    // Float, signed or unsigned variant of an operation by the result type
    auto pick = [&](Op f, Op i, Op u) { return rt.base == Base::kFloat ? f : rt.base == Base::kInt ? i : u; };
    auto ln = [&](const Val& x) { return f2(Op::kMul, f1(Op::kLog2, x), fimm(0.69314718f)); };
    auto exp = [&](const Val& x) { return f1(Op::kExp2, f2(Op::kMul, x, fimm(1.44269504f))); };
    const Type bt = rt.with(Base::kBool);
    // Derivatives of a constant are zero, which also makes them constant expressions
    if ((in == In::kDFdx || in == In::kDFdy || in == In::kFwidth) && a[0].file == File::kImm) return with_type(fimm(0.0f), rt);
    switch (in) {
    case In::kRadians: return f2(Op::kMul, a[0], fimm(kPi / 180.0f));
    case In::kDegrees: return f2(Op::kMul, a[0], fimm(180.0f / kPi));
    case In::kSin: return f1(Op::kSin, a[0]);
    case In::kCos: return f1(Op::kCos, a[0]);
    case In::kTan: return f2(Op::kDiv, f1(Op::kSin, a[0]), f1(Op::kCos, a[0]));
    case In::kAcos: return acos_(a[0]);
    case In::kAsin: {
        // Odd symmetry keeps asin(0) exactly 0
        Val ax = a[0];
        ax.abs = true, ax.neg = false;
        return f2(Op::kMul, f2(Op::kAdd, neg(acos_(ax)), fimm(kPi / 2)), f1(Op::kSign, a[0]));
    }
    case In::kAtan: {
        Val ax = a[0];
        ax.abs = true, ax.neg = false;
        const Val t = f2(Op::kDiv, f2(Op::kMin, ax, fimm(1.0f)), f2(Op::kMax, ax, fimm(1.0f)));
        Val p = atan01(t);
        const Val gt = alu(Op::kSgt, bt, ax, fimm(1.0f));
        p = sel(gt, f2(Op::kAdd, neg(p), fimm(kPi / 2)), p);
        return f2(Op::kMul, p, f1(Op::kSign, a[0]));
    }
    case In::kAtan2: {
        Val ay = a[0], ax = a[1];
        ay.abs = ax.abs = true, ay.neg = ax.neg = false;
        const Val t = f2(Op::kDiv, f2(Op::kMin, ax, ay), f2(Op::kMax, ax, ay));
        Val p = atan01(t);
        p = sel(alu(Op::kSgt, bt, ay, ax), f2(Op::kAdd, neg(p), fimm(kPi / 2)), p);
        p = sel(alu(Op::kSlt, bt, a[1], fimm(0.0f)), f2(Op::kAdd, neg(p), fimm(kPi)), p);
        return sel(alu(Op::kSlt, bt, a[0], fimm(0.0f)), f2(Op::kMul, p, fimm(-1.0f)), p);
    }
    case In::kPow: return f2(Op::kPow, a[0], a[1]);
    case In::kExp: return exp(a[0]);
    case In::kLog: return ln(a[0]);
    case In::kExp2: return f1(Op::kExp2, a[0]);
    case In::kLog2: return f1(Op::kLog2, a[0]);
    case In::kSqrt: return f1(Op::kSqrt, a[0]);
    case In::kInvSqrt: return f1(Op::kRsq, a[0]);
    case In::kAbs: {
        if (rt.base == Base::kInt) return alu(Op::kIAbs, rt, a[0]);
        Val v = a[0];
        v.abs = true, v.neg = false, v.fresh = false;
        return v;
    }
    case In::kSign:
        if (rt.base == Base::kInt) return alu(Op::kIMax, rt, alu(Op::kIMin, rt, a[0], iimm(1)), iimm(-1));
        return f1(Op::kSign, a[0]);
    case In::kFloor: return f1(Op::kFloor, a[0]);
    case In::kCeil: return f1(Op::kCeil, a[0]);
    case In::kFract: return f1(Op::kFract, a[0]);
    case In::kMod: {
        const Val f = f1(Op::kFloor, f2(Op::kDiv, a[0], a[1]));
        return alu(Op::kMad, rt, neg(a[1]), f, a[0]);
    }
    case In::kMin: return alu(pick(Op::kMin, Op::kIMin, Op::kUMin), rt, a[0], a[1]);
    case In::kMax: return alu(pick(Op::kMax, Op::kIMax, Op::kUMax), rt, a[0], a[1]);
    case In::kClamp:
        return alu(pick(Op::kMin, Op::kIMin, Op::kUMin), rt, alu(pick(Op::kMax, Op::kIMax, Op::kUMax), rt, a[0], a[1]), a[2]);
    case In::kMixSel: return sel(a[2], a[1], a[0]);
    case In::kBitcast: return with_type(a[0].neg || a[0].abs ? alu(Op::kMov, a[0].t, a[0]) : a[0], rt);
    case In::kTrunc: return f1(Op::kTrunc, a[0]);
    case In::kRound: return f1(Op::kRound, a[0]);
    case In::kIsnan: return alu(Op::kSne, rt, a[0], a[0]);
    case In::kIsinf: {
        Val x = a[0];
        x.abs = true, x.neg = false;
        return alu(Op::kSeq, rt, x, uimm(0x7f800000u, mk(Base::kFloat)));
    }
    case In::kSinh: case In::kCosh: {
        // Half the exponential of each sign; splitting off the factor keeps large arguments finite
        const Val p = exp(f2(Op::kAdd, a[0], fimm(-0.69314718f))), q = exp(f2(Op::kAdd, neg(a[0]), fimm(-0.69314718f)));
        return f2(Op::kAdd, p, in == In::kSinh ? neg(q) : q);
    }
    case In::kTanh: {
        // 1 - 2 / (e^2x + 1) is exact to single precision beyond |x| = 10
        const Val x = f2(Op::kMin, f2(Op::kMax, a[0], fimm(-10.0f)), fimm(10.0f));
        const Val e = exp(f2(Op::kAdd, x, x));
        return f2(Op::kDiv, f2(Op::kAdd, e, fimm(-1.0f)), f2(Op::kAdd, e, fimm(1.0f)));
    }
    case In::kAsinh: {
        Val x = a[0];
        x.abs = true, x.neg = false;
        const Val r = alu(Op::kMad, rt, a[0], a[0], fimm(1.0f));
        return f2(Op::kMul, ln(f2(Op::kAdd, x, f1(Op::kSqrt, r))), f1(Op::kSign, a[0]));
    }
    case In::kAcosh: return ln(f2(Op::kAdd, a[0], f1(Op::kSqrt, alu(Op::kMad, rt, a[0], a[0], fimm(-1.0f)))));
    case In::kAtanh: {
        const Val q = f2(Op::kDiv, f2(Op::kAdd, a[0], fimm(1.0f)), f2(Op::kAdd, neg(a[0]), fimm(1.0f)));
        return f2(Op::kMul, ln(q), fimm(0.5f));
    }
    case In::kMix: return alu(Op::kMad, rt, alu(Op::kAdd, rt, a[1], neg(a[0])), a[2], a[0]);
    case In::kStep: return alu(Op::kAnd, rt, alu(Op::kSge, bt, a[1], a[0]), uimm(f2u(1.0f), mk(Base::kInt)));
    case In::kSmoothstep: {
        const Val num = alu(Op::kAdd, rt, a[2], neg(a[0]));
        const Val den = alu(Op::kAdd, rt, a[1], neg(a[0]));
        Val t = tmp(rt);
        emit(Op::kDiv, dst(t, 0, mask_n(rt.rows)), src(num), src(bcast(den, rt.rows))).dst.sat = true;
        const Val u = alu(Op::kMad, rt, t, fimm(-2.0f), fimm(3.0f));
        return alu(Op::kMul, rt, alu(Op::kMul, rt, t, t), u);
    }
    case In::kLength:
        if (a[0].t.rows == 1) {
            Val v = a[0];
            v.abs = true, v.neg = false;
            return v;
        }
        return f1(Op::kSqrt, dot(a[0], a[0]));
    case In::kDistance: {
        const Val d = f2(Op::kAdd, a[0], neg(a[1]));
        if (d.t.rows == 1) {
            Val v = d;
            v.abs = true;
            return v;
        }
        return f1(Op::kSqrt, dot(d, d));
    }
    case In::kDot: return dot(a[0], a[1]);
    case In::kCross: {
        Val ax = a[0], bx = a[1];
        auto sw = [](Val v, uint8_t x, uint8_t y, uint8_t z) {
            v.swz = swz(swz_comp(v.swz, x), swz_comp(v.swz, y), swz_comp(v.swz, z), swz_comp(v.swz, z));
            return v;
        };
        const Val t = alu(Op::kMul, rt, sw(ax, 2, 0, 1), sw(bx, 1, 2, 0));
        return alu(Op::kMad, rt, sw(ax, 1, 2, 0), sw(bx, 2, 0, 1), neg(t));
    }
    case In::kNormalize:
        if (a[0].t.rows == 1) return f1(Op::kSign, a[0]);
        return f2(Op::kMul, a[0], f1(Op::kRsq, dot(a[0], a[0])));
    case In::kFtransform:
        return binary(kMul, sym_by_name("gl_ModelViewProjectionMatrix"), sym_by_name("gl_Vertex"), rt);
    case In::kFaceforward: {
        const Val d = dot(a[2], a[1]);
        const Val s = sel(alu(Op::kSlt, mk(Base::kBool), d, fimm(0.0f)), fimm(1.0f), fimm(-1.0f));
        return alu(Op::kMul, rt, a[0], s);
    }
    case In::kReflect: {
        const Val d = dot(a[1], a[0]);
        const Val d2 = f2(Op::kAdd, d, d);
        return alu(Op::kMad, rt, neg(d2), a[1], a[0]);
    }
    case In::kRefract: {
        const Val d = dot(a[1], a[0]);
        const Val t1 = alu(Op::kMad, mk(Base::kFloat), neg(d), d, fimm(1.0f));
        const Val k = f2(Op::kAdd, neg(f2(Op::kMul, f2(Op::kMul, a[2], a[2]), t1)), fimm(1.0f));
        const Val f = alu(Op::kMad, mk(Base::kFloat), a[2], d, f1(Op::kSqrt, k));
        Val r = alu(Op::kMul, rt, a[0], a[2]);
        r = alu(Op::kMad, rt, neg(f), a[1], r);
        return sel(alu(Op::kSlt, mk(Base::kBool), k, fimm(0.0f)), with_type(bcast(fimm(0.0f), rt.rows), rt), r);
    }
    case In::kMatrixCompMult: return alu(Op::kMul, rt, a[0], a[1]);
    case In::kOuterProduct: {
        Val r = tmp(rt);
        for (uint8_t j = 0; j < rt.cols; ++j) emit(Op::kMul, dst(r, j, mask_n(rt.rows)), src(a[0]), src(comp(a[1], j)));
        return r;
    }
    case In::kTranspose: {
        Val r = tmp(rt);
        const Val mt = plain(a[0]);
        for (uint8_t i = 0; i < rt.cols; ++i)
            for (uint8_t j = 0; j < rt.rows; ++j) {
                Val c = mt;
                static_index(c, j);
                emit(Op::kMov, dst(r, i, static_cast<uint8_t>(1u << j)), src(bcast(comp(c, i), 4)));
            }
        return r;
    }
    case In::kDeterminant: {
        const uint8_t all = static_cast<uint8_t>((1u << a[0].t.cols) - 1u);
        return minor_det(plain(a[0]), all, all);
    }
    case In::kInverse: {
        // adj(M) / det(M): element (column c, row r) is the cofactor of row c, column r
        const Val m = plain(a[0]);
        const uint8_t all = static_cast<uint8_t>((1u << rt.cols) - 1u);
        const Val rd = f1(Op::kRcp, minor_det(m, all, all));
        Val r = tmp(rt);
        for (uint8_t c = 0; c < rt.cols; ++c)
            for (uint8_t w = 0; w < rt.rows; ++w) {
                const Val cof = minor_det(m, static_cast<uint8_t>(all & ~(1u << w)), static_cast<uint8_t>(all & ~(1u << c)));
                emit(Op::kMul, dst(r, c, static_cast<uint8_t>(1u << w)), src(bcast((c + w) & 1 ? neg(cof) : cof, 4)), src(bcast(rd, 4)));
            }
        return r;
    }
    case In::kFma: return alu(Op::kMad, rt, a[0], a[1], a[2]);
    case In::kLdexp: { // on the exponent; denormal results and operands are zero, as where the hardware flushes them
        const Type ti = rt.with(Base::kInt), tb = rt.with(Base::kBool), tu = rt.with(Base::kUint);
        auto u = [&](uint32_t x) { return uimm(x, mk(Base::kUint)); };
        const Val bits = with_type(a[0], tu), sign = alu(Op::kAnd, tu, bits, u(0x80000000u));
        const Val from = with_type(alu(Op::kAnd, tu, alu(Op::kUShr, tu, bits, u(23)), u(0xff)), ti);
        const Val e = alu(Op::kIAdd, ti, from, alu(Op::kIMin, ti, alu(Op::kIMax, ti, a[1], iimm(-512)), iimm(512)));
        Val r = alu(Op::kOr, tu, alu(Op::kAnd, tu, bits, u(0x807fffffu)), alu(Op::kShl, tu, e, u(23)));
        r = sel(alu(Op::kIGe, tb, e, iimm(255)), alu(Op::kOr, tu, sign, u(0x7f800000u)), r);
        r = sel(alu(Op::kOr, tb, alu(Op::kILt, tb, e, iimm(1)), alu(Op::kIEq, tb, from, iimm(0))), sign, r);
        return with_type(sel(alu(Op::kIEq, tb, from, iimm(255)), bits, r), rt); // infinities and NaN
    }
    case In::kBitfieldExtract: case In::kBitfieldInsert: case In::kBitfieldReverse: case In::kBitCount: case In::kFindLsb: case In::kFindMsb:
        return bit_op(in, rt, a);
    case In::kPackUnorm2x16: return pack_norm(a[0], 2, 16, false);
    case In::kPackSnorm2x16: return pack_norm(a[0], 2, 16, true);
    case In::kPackUnorm4x8: return pack_norm(a[0], 4, 8, false);
    case In::kPackSnorm4x8: return pack_norm(a[0], 4, 8, true);
    case In::kUnpackUnorm2x16: return unpack_norm(a[0], 2, 16, false);
    case In::kUnpackSnorm2x16: return unpack_norm(a[0], 2, 16, true);
    case In::kUnpackUnorm4x8: return unpack_norm(a[0], 4, 8, false);
    case In::kUnpackSnorm4x8: return unpack_norm(a[0], 4, 8, true);
    case In::kPackHalf2x16: {
        const Val v = plain(a[0]);
        const Val lo = half_bits(comp(v, 0)), hi = half_bits(comp(v, 1));
        return alu(Op::kOr, rt, lo, alu(Op::kShl, rt, hi, uimm(16, rt)));
    }
    case In::kUnpackHalf2x16: {
        Val r = tmp(rt);
        const Val p = plain(a[0]);
        for (uint8_t k = 0; k < 2; ++k)
            emit(Op::kMov, dst(r, 0, static_cast<uint8_t>(1u << k)), src(bcast(half_float(p, k * 16u), 4)));
        return r;
    }
    case In::kLessThan: return binary(kLt, a[0], a[1], rt);
    case In::kLessThanEqual: return binary(kLe, a[0], a[1], rt);
    case In::kGreaterThan: return binary(kGt, a[0], a[1], rt);
    case In::kGreaterThanEqual: return binary(kGe, a[0], a[1], rt);
    case In::kEqual:
    case In::kNotEqual: {
        const bool eq = in == In::kEqual;
        if (a[0].t.base == Base::kFloat) return alu(eq ? Op::kSeq : Op::kSne, rt, a[0], a[1]);
        return alu(eq ? Op::kIEq : Op::kINe, rt, a[0], a[1]);
    }
    case In::kAny: return reduce(a[0], Op::kOr);
    case In::kAll: return reduce(a[0], Op::kAnd);
    case In::kNot: return alu(Op::kNot, rt, a[0]);
    case In::kVoteAny: case In::kVoteAll: case In::kVoteEqual: {
        if (!sh.opt.group_vote) return in == In::kVoteEqual ? with_type(iimm(-1), rt) : a[0];
        const Val v = plain(a[0]);
        if (in == In::kVoteAny) return alu(Op::kVoteAny, rt, v);
        const Val all = alu(Op::kNot, rt, alu(Op::kVoteAny, rt, alu(Op::kNot, rt, v)));
        return in == In::kVoteAll ? all : alu(Op::kOr, rt, all, alu(Op::kNot, rt, alu(Op::kVoteAny, rt, v)));
    }
    case In::kDFdx: return f1(Op::kDdx, a[0]);
    case In::kDFdy: {
        Val y = f1(Op::kDdy, a[0]);
        y.neg = !y.neg;
        return y;
    }
    case In::kFwidth: {
        Val x = f1(Op::kDdx, a[0]), y = f1(Op::kDdy, a[0]);
        x.abs = y.abs = true;
        return f2(Op::kAdd, x, y);
    }
    case In::kNoise1: case In::kNoise2: case In::kNoise3: case In::kNoise4:
        return with_type(bcast(fimm(0.0f), rt.rows), rt);
    default: fail("internal error: unexpected built-in function"); return {};
    }
}

Val Lower::call(const Node& n) {
    const Function& fn = sh.fns[n.a];
    if (fn.body == kNone) {
        Str s;
        s << "function '" << sh.names.str(fn.name) << "' is declared but not defined";
        fail(s.c_str());
        return {};
    }
    Vec<Val> av;
    Vec<Val> outs;
    for (uint32_t i = 0; i < n.c; ++i) {
        const uint32_t ps = sh.lists[fn.params + i];
        const Qual q = sh.syms[ps].qual;
        const uint32_t an = list_at(sh, n, i);
        av.push(q == Qual::kOut || q == Qual::kInout ? pinned(ref(an)) : has_sampler(sh, sh.syms[ps].type) ? ref(an) : expr(an));
    }
    for (uint32_t i = 0; i < n.c; ++i) {
        const uint32_t ps = sh.lists[fn.params + i];
        const Symbol& p = sh.syms[ps];
        const Val v = av[i];
        if (p.qual == Qual::kOut || p.qual == Qual::kInout) {
            Val t = tmp(p.type);
            if (p.qual == Qual::kInout) copy(t, load(v));
            bind(ps, t);
            continue;
        }
        const bool direct = !(p.flags & kSymWritten) && v.dyn == kNone &&
                            !((fn.flags & kFnWritesGlobals) && reads_writable_global(list_at(sh, n, i)));
        if (direct || has_sampler(sh, p.type)) {
            bind(ps, v);
        } else {
            Val t = tmp(p.type);
            copy(t, load(v));
            bind(ps, t);
        }
    }
    Val r;
    const bool has = fn.ret.base != Base::kVoid;
    if (has) r = tmp(fn.ret);
    inline_body(fn.body, has ? &r : nullptr);
    for (uint32_t i = 0; i < n.c; ++i) {
        const uint32_t ps = sh.lists[fn.params + i];
        const Symbol& p = sh.syms[ps];
        if (p.qual != Qual::kOut && p.qual != Qual::kInout) continue;
        Val v = vars[ps];
        v.fresh = false;
        if (v.t.base != av[i].t.base && basic(v.t)) v = convert(v, av[i].t.base);
        store(av[i], v);
    }
    r.fresh = true;
    return r;
}

Val Lower::expr(uint32_t id) {
    const Node n = sh.nodes[id];
    switch (n.kind) {
    case NK::kConst: return constant(n);
    case NK::kVar: case NK::kIndex: case NK::kField: case NK::kSwizzle: return load(ref(id));
    case NK::kUnary:
        if (n.op == kNeg) {
            Val v = load(expr(n.a));
            if (n.type.base == Base::kFloat) {
                v.neg = !v.neg;
                v.fresh = false;
                return v;
            }
            return alu(Op::kINeg, n.type, v);
        }
        if (n.op == kNot || n.op == kBitNot) return alu(Op::kNot, n.type, load(expr(n.a)));
        return incdec(n, true);
    case NK::kBinary: return binary(n.op, load(expr(n.a)), load(expr(n.b)), n.type);
    case NK::kAssign: return assign(n, true);
    case NK::kComma: expr_void(n.a); return expr(n.b);
    case NK::kAnd:
    case NK::kOr: {
        const bool is_and = n.kind == NK::kAnd;
        const Val a = load(expr(n.a));
        if (pure(n.b)) return alu(is_and ? Op::kAnd : Op::kOr, n.type, a, load(expr(n.b)));
        Val r = tmp(mk(Base::kBool));
        emit(Op::kMov, dst(r, 0, 1), src(plain(a)));
        emit(Op::kIf, {}, src(bcast(r, 4)));
        if (!is_and) emit(Op::kElse, {});
        const Val b = load(expr(n.b));
        emit(Op::kMov, dst(r, 0, 1), src(plain(b)));
        emit(Op::kEndIf, {});
        return r;
    }
    case NK::kCond: {
        const Val c = load(expr(n.a));
        if (c.file == File::kImm) {
            const uint32_t cv = c.cv != kNone ? sh.consts[c.cv] : m.imm[c.index * 4];
            return expr(cv ? n.b : n.c);
        }
        if (n.type.base == Base::kVoid) {
            emit(Op::kIf, {}, src(bcast(plain(c), 4)));
            expr_void(n.b);
            emit(Op::kElse, {});
            expr_void(n.c);
            emit(Op::kEndIf, {});
            return {};
        }
        if (pure(n.b) && pure(n.c)) return sel(c, load(expr(n.b)), load(expr(n.c)));
        Val r = tmp(n.type);
        emit(Op::kIf, {}, src(bcast(plain(c), 4)));
        copy(r, load(expr(n.b)));
        emit(Op::kElse, {});
        copy(r, load(expr(n.c)));
        emit(Op::kEndIf, {});
        return r;
    }
    case NK::kCall: return call(n);
    case NK::kIntrin: return intrin(n);
    case NK::kCtor: return ctor(n);
    default: fail("internal error: unexpected node in expression"); return {};
    }
}

void Lower::expr_void(uint32_t id) {
    const Node n = sh.nodes[id];
    if (n.kind == NK::kUnary && is_incdec(n.op)) incdec(n, false);
    else if (n.kind == NK::kAssign) assign(n, false);
    else if (n.kind == NK::kComma) expr_void(n.a), expr_void(n.b);
    else if (!pure(id)) expr(id);
}

// Statement whose end is never reached
bool terminates(const Shader& sh, uint32_t id) {
    if (id == kNone) return false;
    const Node& n = sh.nodes[id];
    switch (n.kind) {
    case NK::kBreak: case NK::kCont: case NK::kReturn: case NK::kDiscard: return true;
    case NK::kBlock: return n.c && terminates(sh, list_at(sh, n, n.c - 1));
    case NK::kIf: return terminates(sh, n.b) && terminates(sh, n.c);
    default: return false;
    }
}

// A break of the enclosing switch that has statements after it
bool early_break(const Shader& sh, uint32_t id, bool tail) {
    if (id == kNone) return false;
    const Node& n = sh.nodes[id];
    switch (n.kind) {
    case NK::kBreak: return !tail;
    case NK::kBlock:
        for (uint32_t i = 0; i < n.c; ++i)
            if (early_break(sh, list_at(sh, n, i), tail && i + 1 == n.c)) return true;
        return false;
    case NK::kIf: return early_break(sh, n.b, tail) || early_break(sh, n.c, tail);
    default: return false;
    }
}

// End of the labels and of the statements of the switch section starting at item i
void section(const Shader& sh, const Node& n, uint32_t i, uint32_t& body, uint32_t& end) {
    auto label = [&](uint32_t k) { return sh.nodes[list_at(sh, n, k)].kind == NK::kCase; };
    for (body = i; body < n.c && label(body);) ++body;
    for (end = body; end < n.c && !label(end);) ++end;
}

// No section falls through into the next and all breaks end their section: the switch is a chain of ifs
bool is_chain(const Shader& sh, const Node& n) {
    for (uint32_t i = 0, body, end; i < n.c; i = end) {
        section(sh, n, i, body, end);
        for (uint32_t k = body; k < end; ++k)
            if (early_break(sh, list_at(sh, n, k), k + 1 == end)) return false;
        if (end < n.c && !terminates(sh, list_at(sh, n, end - 1))) return false;
    }
    return true;
}

// Returns outside tail position need a wrapper loop to jump out of an inlined body
void scan_returns(const Shader& sh, uint32_t id, bool tail, bool& nontail) {
    if (id == kNone) return;
    const Node& n = sh.nodes[id];
    switch (n.kind) {
    case NK::kReturn:
        if (!tail) nontail = true;
        break;
    case NK::kBlock:
        for (uint32_t i = 0; i < n.c; ++i) scan_returns(sh, list_at(sh, n, i), tail && i + 1 == n.c, nontail);
        break;
    case NK::kIf:
        scan_returns(sh, n.b, tail, nontail);
        scan_returns(sh, n.c, tail, nontail);
        break;
    case NK::kFor: scan_returns(sh, n.d, false, nontail); break;
    case NK::kDo: scan_returns(sh, n.a, false, nontail); break;
    case NK::kSwitch: {
        const bool chain = tail && is_chain(sh, n);
        for (uint32_t i = 0, body, end; i < n.c; i = end) {
            section(sh, n, i, body, end);
            for (uint32_t k = body; k < end; ++k) scan_returns(sh, list_at(sh, n, k), chain && k + 1 == end, nontail);
        }
        break;
    }
    default: break;
    }
}

bool has_continue(const Shader& sh, uint32_t id) {
    if (id == kNone) return false;
    const Node& n = sh.nodes[id];
    switch (n.kind) {
    case NK::kCont: return true;
    case NK::kBlock: case NK::kSwitch:
        for (uint32_t i = 0; i < n.c; ++i)
            if (has_continue(sh, list_at(sh, n, i))) return true;
        return false;
    case NK::kIf: return has_continue(sh, n.b) || has_continue(sh, n.c);
    default: return false;
    }
}

void Lower::inline_body(uint32_t body, const Val* retv) {
    if (m.code.size() > kMaxCode) return fail("shader exceeds the instruction limit after inlining its functions");
    FnCtx c;
    if (retv) c.ret = *retv, c.has_ret = true;
    bool nontail = false;
    scan_returns(sh, body, true, nontail);
    c.wrapper = nontail;
    c.depth = loop_depth;
    if (c.wrapper) {
        Val f = tmp(mk(Base::kBool));
        emit(Op::kMov, dst(f, 0, 1), src(iimm(0)));
        c.flag = f.index;
        emit(Op::kLoop, {});
    }
    fns.push(c);
    stmt(body, true);
    fns.pop();
    if (c.wrapper) {
        emit(Op::kBreak, {});
        emit(Op::kEndLoop, {});
    }
}

void Lower::ret(const Node& n, bool tail) {
    // Calls in the expression may grow fns
    if (n.a != kNone && fns.back().has_ret) {
        const Val v = load(expr(n.a));
        store(fns.back().ret, v);
    }
    if (tail) return;
    FnCtx& c = fns.back();
    if (loop_depth > c.depth) {
        emit(Op::kMov, dst(Val{.t = mk(Base::kBool), .file = File::kTemp, .index = c.flag}, 0, 1), src(iimm(-1)));
        ++c.loop_returns;
    }
    emit(Op::kBreak, {});
}

// After a loop: leave the inlined function if a return inside requested it
void Lower::check_return(uint32_t returns) {
    if (fns.empty() || fns.back().loop_returns == returns || loop_depth < fns.back().depth) return;
    emit(Op::kIf, {}, src(Val{.t = mk(Base::kBool), .file = File::kTemp, .swz = swz_rep(0), .index = fns.back().flag}));
    emit(Op::kBreak, {});
    emit(Op::kEndIf, {});
}

// continue, leaving the switch statements between it and its loop
void Lower::cont() {
    size_t k = ctl.size();
    while (k && ctl[k - 1].kind == Ctl::kChain) --k;
    if (!k || ctl[k - 1].kind == Ctl::kLoop) {
        emit(Op::kCont, {});
        return;
    }
    emit(Op::kMov, dst(Val{.t = mk(Base::kBool), .file = File::kTemp, .index = ctl[k - 1].cont}, 0, 1), src(iimm(-1)));
    emit(Op::kBreak, {});
}

void Lower::switch_stmt(const Node& n, bool tail) {
    const Val s = materialize(load(expr(n.a)));
    auto match = [&](uint32_t label) { return alu(Op::kIEq, mk(Base::kBool), s, constant(sh.nodes[sh.nodes[label].a])); };
    // True if no label of the switch equals the selector; kNone without a default label
    Val dflt;
    for (uint32_t i = 0; i < n.c; ++i) {
        const Node& l = sh.nodes[list_at(sh, n, i)];
        if (l.kind == NK::kCase && l.a == kNone) dflt.file = File::kTemp;
    }
    if (dflt.file != File::kNone) {
        Val any;
        for (uint32_t i = 0; i < n.c; ++i) {
            const uint32_t l = list_at(sh, n, i);
            if (sh.nodes[l].kind != NK::kCase || sh.nodes[l].a == kNone) continue;
            any = any.file == File::kNone ? match(l) : alu(Op::kOr, any.t, any, match(l));
        }
        dflt = any.file == File::kNone ? materialize(uimm(0xffffffffu, mk(Base::kBool))) : alu(Op::kNot, any.t, any);
    }
    auto cond = [&](uint32_t i, uint32_t body) {
        Val c;
        for (; i < body; ++i) {
            const uint32_t l = list_at(sh, n, i);
            const Val e = sh.nodes[l].a == kNone ? dflt : match(l);
            c = c.file == File::kNone ? e : alu(Op::kOr, e.t, c, e);
        }
        return c;
    };
    if (is_chain(sh, n)) {
        ctl.push({Ctl::kChain, kNone});
        for (uint32_t i = 0, body, end; i < n.c && ok; i = end) {
            section(sh, n, i, body, end);
            emit(Op::kIf, {}, src(bcast(cond(i, body), 4)));
            for (uint32_t k = body; k < end; ++k) stmt(list_at(sh, n, k), tail && k + 1 == end);
            emit(Op::kEndIf, {});
        }
        ctl.pop();
        return;
    }
    // LOOP { fall |= match; if (fall) { section } ... BREAK }
    Val fall = tmp(mk(Base::kBool)), again;
    emit(Op::kMov, dst(fall, 0, 1), src(iimm(0)));
    Ctl c{Ctl::kSwitchLoop, kNone};
    bool has = false;
    for (uint32_t i = 0; i < n.c; ++i) has |= has_continue(sh, list_at(sh, n, i));
    if (has) {
        again = tmp(mk(Base::kBool)), c.cont = again.index;
        emit(Op::kMov, dst(again, 0, 1), src(iimm(0)));
    }
    const uint32_t returns = fns.empty() ? 0 : fns.back().loop_returns;
    emit(Op::kLoop, {});
    ++loop_depth;
    ctl.push(c);
    for (uint32_t i = 0, body, end; i < n.c && ok; i = end) {
        section(sh, n, i, body, end);
        emit(Op::kOr, dst(fall, 0, 1), src(fall), src(cond(i, body)));
        emit(Op::kIf, {}, src(bcast(fall, 4)));
        for (uint32_t k = body; k < end; ++k) stmt(list_at(sh, n, k), false);
        emit(Op::kEndIf, {});
    }
    ctl.pop();
    --loop_depth;
    emit(Op::kBreak, {});
    emit(Op::kEndLoop, {});
    check_return(returns);
    if (has) {
        emit(Op::kIf, {}, src(bcast(again, 4)));
        cont();
        emit(Op::kEndIf, {});
    }
}

// for / while: init; LOOP { [step unless first]; if (!cond) break; body; [step] } with continue-safe stepping
void Lower::loop(const Node& n) {
    if (n.a != kNone) stmt(n.a, false);
    const bool cont = has_continue(sh, n.d);
    const bool step_first = cont && n.c != kNone;
    Val first;
    if (step_first) {
        first = tmp(mk(Base::kBool));
        emit(Op::kMov, dst(first, 0, 1), src(iimm(-1)));
    }
    const uint32_t returns = fns.empty() ? 0 : fns.back().loop_returns;
    emit(Op::kLoop, {});
    ++loop_depth;
    if (step_first) {
        emit(Op::kIf, {}, src(bcast(first, 4)));
        emit(Op::kElse, {});
        expr_void(n.c);
        emit(Op::kEndIf, {});
        emit(Op::kMov, dst(first, 0, 1), src(iimm(0)));
    }
    if (n.b != kNone) {
        Val c;
        if (sh.nodes[n.b].kind == NK::kDecl) {
            stmt(n.b, false);
            c = load(var(sh.nodes[n.b].a));
        } else {
            c = load(expr(n.b));
        }
        if (!(c.file == File::kImm && (c.cv != kNone ? sh.consts[c.cv] : m.imm[c.index * 4]))) {
            emit(Op::kIf, {}, src(bcast(plain(c), 4)));
            emit(Op::kElse, {});
            emit(Op::kBreak, {});
            emit(Op::kEndIf, {});
        }
    }
    ctl.push({Ctl::kLoop, kNone});
    stmt(n.d, false);
    ctl.pop();
    if (!step_first && n.c != kNone) expr_void(n.c);
    --loop_depth;
    emit(Op::kEndLoop, {});
    check_return(returns);
}

void Lower::do_loop(const Node& n) {
    const bool cont = has_continue(sh, n.a);
    Val first;
    if (cont) {
        first = tmp(mk(Base::kBool));
        emit(Op::kMov, dst(first, 0, 1), src(iimm(-1)));
    }
    const uint32_t returns = fns.empty() ? 0 : fns.back().loop_returns;
    emit(Op::kLoop, {});
    ++loop_depth;
    auto test = [&]() {
        const Val c = load(expr(n.b));
        emit(Op::kIf, {}, src(bcast(plain(c), 4)));
        emit(Op::kElse, {});
        emit(Op::kBreak, {});
        emit(Op::kEndIf, {});
    };
    if (cont) {
        emit(Op::kIf, {}, src(bcast(first, 4)));
        emit(Op::kElse, {});
        test();
        emit(Op::kEndIf, {});
        emit(Op::kMov, dst(first, 0, 1), src(iimm(0)));
    }
    ctl.push({Ctl::kLoop, kNone});
    stmt(n.a, false);
    ctl.pop();
    if (!cont) test();
    --loop_depth;
    emit(Op::kEndLoop, {});
    check_return(returns);
}

void Lower::stmt(uint32_t id, bool tail) {
    if (id == kNone || !ok) return;
    const Node n = sh.nodes[id];
    switch (n.kind) {
    case NK::kBlock:
        for (uint32_t i = 0; i < n.c; ++i) stmt(list_at(sh, n, i), tail && i + 1 == n.c);
        break;
    case NK::kDecl: {
        const Type t = eff_type(n.a);
        if (n.b == kNone) {
            bind(n.a, tmp(t));
            break;
        }
        Val v = load(expr(n.b));
        // An array only its constant initializer writes is that constant (GLSL: a read-only value)
        if (v.file == File::kImm && v.cv != kNone && t.arr() && v.t == t && !v.neg && !v.abs && !(uses[n.a].flags & kSymWritten)) {
            bind(n.a, v);
            break;
        }
        bool ident = true;
        if (basic(t))
            for (uint8_t c = 0; c < t.rows; ++c) ident = ident && swz_comp(v.swz, c) == c;
        if (v.fresh && v.file == File::kTemp && !v.neg && !v.abs && v.rel == kNoRel && v.dyn == kNone && ident &&
            v.t == t) {
            bind(n.a, v);
        } else {
            Val d = tmp(t);
            copy(d, v);
            bind(n.a, d);
        }
        break;
    }
    case NK::kExpr: expr_void(n.a); break;
    case NK::kIf: {
        const Val c = load(expr(n.a));
        if (c.file == File::kImm) {
            const uint32_t cv = c.cv != kNone ? sh.consts[c.cv] : m.imm[c.index * 4];
            stmt(cv ? n.b : n.c, tail);
            break;
        }
        emit(Op::kIf, {}, src(bcast(plain(c), 4)));
        stmt(n.b, tail);
        if (n.c != kNone) {
            emit(Op::kElse, {});
            stmt(n.c, tail);
        }
        emit(Op::kEndIf, {});
        break;
    }
    case NK::kFor: loop(n); break;
    case NK::kDo: do_loop(n); break;
    case NK::kSwitch: switch_stmt(n, tail); break;
    case NK::kBreak:
        // Breaks of an if chain end their section, nothing follows
        if (ctl.empty() || ctl.back().kind != Ctl::kChain) emit(Op::kBreak, {});
        break;
    case NK::kCont: cont(); break;
    case NK::kReturn: ret(n, tail); break;
    case NK::kDiscard: emit(Op::kKill, {}); break;
    default: fail("internal error: unexpected statement"); break;
    }
}

// ---- I/O allocation for linked shaders ----

void Lower::prologue() {
    const bool vs = sh.stage != Stage::kFragment && sh.stage != Stage::kCompute; // writes varyings
    const uint32_t ns = static_cast<uint32_t>(sh.syms.size());
    // Attribute inputs in ascending location order: aliased attributes share them and matrices stay contiguous
    if (sh.stage == Stage::kVertex) {
        Vec<uint32_t> locs; // location << 8 | component mask
        for (uint32_t i = 0; i < ns; ++i) {
            const Symbol& s = sh.syms[i];
            if (!(uses[i].flags & kSymUsed) || !(s.qual == Qual::kAttribute || s.bi == Bi::kAttrib)) continue;
            const Type t = eff_type(i);
            for (uint32_t k = 0, n = slots(sh, t); k < n; ++k) locs.push((links[i].slot + k) << 8 | mask_n(t.rows) << links[i].comp);
        }
        for (uint32_t a = 1; a < locs.size(); ++a)
            for (uint32_t b = a; b > 0 && locs[b - 1] > locs[b]; --b) {
                const uint32_t x = locs[b];
                locs[b] = locs[b - 1], locs[b - 1] = x;
            }
        for (uint32_t l : locs) m.input(Sem::kGeneric, static_cast<uint8_t>(l >> 8), Interp::kSmooth, static_cast<uint8_t>(l & 0xff));
    }
    for (uint32_t i = 0; i < ns && ok; ++i) {
        const Symbol& s = sh.syms[i];
        const bool user_var = s.qual == Qual::kVarying && s.bi == Bi::kNone;
        // Outputs written only in unreachable functions still feed the fragment shader's input
        const bool unwritten = vs && user_var && links[i].slot != kNone && !(uses[i].flags & kSymWritten);
        if (!(uses[i].flags & kSymUsed || unwritten) || !(s.flags & kSymGlobal || s.flags & kSymBuiltin)) continue;
        if (vertex_qual(s.qual) || patch_qual(s.qual)) {
            if (sh.stage == Stage::kGeometry) geom_in(i);
            else tess_io(i);
            continue;
        }
        const Type t = eff_type(i);
        const uint32_t nslots = slots(sh, t);
        Vec<SlotDesc> sl;
        slot_list(sh, t, sl);
        auto lanes = [&](uint32_t k) { return k < sl.size() ? mask_n(sl[k].n) : kMaskAll; };
        const uint8_t rmask = mask_n(t.rows);
        const bool dyn = uses[i].flags & kSymDynIndex;
        Val v;
        v.t = t;
        if (vs && links[i].aligned && s.qual == Qual::kAttribute) {
            v = tmp(t);
            if (dyn) declare_array(v.index);
            bind(i, v);
            packed_io(i, v, false);
            continue;
        }
        if (vs && (s.qual == Qual::kAttribute || s.bi == Bi::kAttrib)) {
            const uint32_t loc = links[i].slot;
            v.file = File::kInput;
            for (uint32_t k = 0; k < nslots; ++k) {
                const uint32_t idx = m.input(Sem::kGeneric, static_cast<uint8_t>(loc + k), Interp::kSmooth, rmask);
                if (!k) v.index = idx;
                else if (idx != v.index + k) fail("internal error: attribute inputs not contiguous");
            }
            bind(i, v);
            continue;
        }
        if (is_distance(s.bi)) {
            dist_in(i, t);
            continue;
        }
        const bool frag_out = s.qual == Qual::kFragOut && s.bi == Bi::kNone;
        const bool special = s.bi != Bi::kNone && s.bi != Bi::kState && s.bi != Bi::kDrawParam && s.bi != Bi::kAttrib && s.bi != Bi::kClipVertex;
        if (!user_var && !frag_out && !special) continue;
        if (user_var && links[i].slot == kNone) {
            if (!vs) {
                // No producer (fixed-function vertex stage): the value is undefined, read zero
                Val z = tmp(t);
                if (dyn) declare_array(z.index);
                for (uint32_t k = 0; k < nslots; ++k) emit(Op::kMov, dst(z, k, lanes(k)), src(fimm(0.0f)));
                bind(i, z);
            }
            continue;
        }
        if ((user_var || frag_out) && links[i].packed) {
            v = tmp(t);
            if (dyn) declare_array(v.index);
            bind(i, v);
            if (frag_out) continue;
            if (!vs) packed_io(i, v, false);
            else if (unwritten)
                for (uint32_t k = 0; k < nslots; ++k) emit(Op::kMov, dst(v, k, lanes(k)), src(fimm(0.0f)));
            continue;
        }
        uint8_t sidx = 0;
        const Sem sem = user_var ? Sem::kGeneric : frag_out ? (links[i].index ? Sem::kColor1 : Sem::kColor) : out_sem(s.bi, sidx);
        const uint32_t base = user_var || frag_out ? links[i].slot : sidx;
        const Interp ip = s.flags & kSymFlat || s.bi == Bi::kPrimitiveId || s.bi == Bi::kLayer || s.bi == Bi::kViewport || s.bi == Bi::kSampleId || s.bi == Bi::kSamplePos || sh.stage == Stage::kCompute ? Interp::kFlat : s.flags & kSymNoPersp ? Interp::kNoPerspective : Interp::kSmooth;
        const bool output = (vs && s.bi != Bi::kInstanceId && s.bi != Bi::kVertexId && s.bi != Bi::kPrimitiveIdIn && s.bi != Bi::kInvocationId && s.bi != Bi::kPatchVertices && s.bi != Bi::kTessCoord) || frag_out || s.bi == Bi::kFragColor || s.bi == Bi::kFragData || s.bi == Bi::kFragDepth ||
                            s.bi == Bi::kSampleMask;
        uint32_t first = 0;
        for (uint32_t k = 0; k < nslots; ++k) {
            uint32_t idx;
            if (output) {
                idx = m.output(sem, static_cast<uint8_t>(base + k), lanes(k));
            } else {
                idx = m.input(sem, static_cast<uint8_t>(base + k), ip, lanes(k));
                if (s.flags & kSymCentroid) m.inputs[idx].centroid = true;
                if (s.flags & kSymSample) m.inputs[idx].sample = true;
            }
            if (!k) first = idx;
            else if (idx != first + k) fail("internal error: varying slots not contiguous");
        }
        v.file = output ? File::kOutput : File::kInput, v.index = first;
        if (s.bi == Bi::kFragCoord && (sh.flags & kShPixelInteger)) {
            const Val c = tmp(t);
            emit(Op::kAdd, dst(c, 0, 0xf), src(v), msrc(m.imm_f(-0.5f, -0.5f, 0.0f, 0.0f)));
            bind(i, c);
            continue;
        }
        if (unwritten)
            for (uint32_t k = 0; k < nslots; ++k) emit(Op::kMov, odst(first + k, lanes(k)), src(fimm(0.0f)));
        if (dyn) {
            Val t2 = tmp(t);
            declare_array(t2.index);
            if (output) shadows.push({t2, first, nslots});
            else copy(t2, v);
            v = t2;
        }
        bind(i, v);
    }
}

// Moves a varying between its temporaries and the components it shares slots with
void Lower::packed_io(uint32_t sym, const Val& v, bool out) {
    const uint16_t f = sh.syms[sym].flags;
    const Interp ip = f & kSymFlat ? Interp::kFlat : f & kSymNoPersp ? Interp::kNoPerspective : Interp::kSmooth;
    const SymLink& l = links[sym];
    const Sem sem = sh.syms[sym].qual != Qual::kFragOut ? Sem::kGeneric : l.index ? Sem::kColor1 : Sem::kColor;
    Vec<SlotDesc> sl;
    slot_list(sh, v.t, sl);
    for (uint32_t k = 0, at = l.slot; k < sl.size(); ++k)
        for (uint8_t c = 0; c < sl[k].n; ++c, ++at) {
            if (l.aligned) at = (l.slot + k) * 4 + l.comp + c;
            const uint8_t slot = static_cast<uint8_t>(at / 4), bit = static_cast<uint8_t>(1u << (at & 3));
            const uint32_t idx = out ? m.output(sem, slot, bit) : m.input(sem, slot, ip, bit);
            Io& io = out ? m.outputs[idx] : m.inputs[idx];
            io.mask |= bit, io.centroid = !out && (f & kSymCentroid), io.sample = !out && sh.stage == Stage::kFragment && (f & kSymSample);
            Src s = out ? src(v, k) : Src{};
            if (out) s.swizzle = swz_rep(swz_comp(s.swizzle, c));
            else s.file = File::kInput, s.index = idx, s.swizzle = swz_rep(static_cast<uint8_t>(at & 3));
            emit(Op::kMov, out ? odst(idx, bit) : dst(v, k, static_cast<uint8_t>(1u << c)), s);
        }
}

// Geometry shader input: every vertex has the same inputs, whose number and component layout the linker chose
void Lower::geom_in(uint32_t i) {
    const Symbol& s = sh.syms[i];
    const Type t = eff_type(i), e = t.elem();
    Vec<SlotDesc> sl;
    slot_list(sh, e, sl);
    const uint32_t nv = static_cast<uint32_t>(t.length() > 0 ? t.length() : 1), n = static_cast<uint32_t>(sl.size());
    const bool clip = is_distance(s.bi), user = s.bi == Bi::kNone || s.bi == Bi::kClipVertex;
    if ((user || clip) && (links[i].slot == kNone || links[i].packed || clip)) {
        // One element after the other from the components it shares slots with, zero without a producer
        const Val a = tmp(t);
        declare_array(a.index);
        uint32_t at = links[i].slot;
        for (uint32_t k = 0; k < n; ++k)
            for (uint8_t c = 0; c < sl[k].n; ++c) {
                const uint32_t comp = clip ? at * 4 + k : links[i].aligned ? (links[i].slot + k) * 4 + links[i].comp + c : at;
                if (!clip && at != kNone) ++at;
                const uint8_t bit = static_cast<uint8_t>(1u << (comp & 3));
                const uint32_t idx = links[i].slot == kNone ? 0 : m.input(Sem::kGeneric, static_cast<uint8_t>(comp / 4), Interp::kSmooth, bit);
                if (links[i].slot != kNone) m.inputs[idx].mask |= bit;
                for (uint32_t v = 0; v < nv; ++v)
                    emit(Op::kMov, dst(a, v * n + k, static_cast<uint8_t>(1u << c)),
                         links[i].slot == kNone ? src(fimm(0.0f)) : gsrc(v, idx, swz_rep(static_cast<uint8_t>(comp & 3))));
            }
        bind(i, a);
        return;
    }
    uint8_t sidx = 0;
    const Sem sem = user ? Sem::kGeneric : out_sem(s.bi, sidx);
    Val v;
    v.t = t, v.file = File::kInput, v.vtx = n ? n : 1;
    for (uint32_t k = 0; k < n; ++k) {
        const uint32_t idx = m.input(sem, static_cast<uint8_t>((user ? links[i].slot : sidx) + k), Interp::kSmooth, mask_n(sl[k].n));
        if (!k) v.index = idx;
        else if (idx != v.index + k) fail("internal error: geometry shader inputs not contiguous");
    }
    bind(i, v);
}

// Tessellation shader variable of the vertices or the patch: a map from its slots to registers
void Lower::tess_io(uint32_t i) {
    const Symbol& s = sh.syms[i];
    const SymLink& l = links[i];
    const bool vertex = vertex_qual(s.qual), patch = patch_qual(s.qual), out = s.qual == Qual::kVertOut || s.qual == Qual::kPatchOut;
    const bool dist = is_distance(s.bi), user = s.bi == Bi::kNone || s.bi == Bi::kClipVertex, level = patch && !user;
    const Type t = eff_type(i);
    Vec<SlotDesc> sl;
    slot_list(sh, vertex ? t.elem() : t, sl);
    uint8_t sidx = 0;
    const Sem sem = dist || user ? (patch ? Sem::kPatch : Sem::kGeneric) : out_sem(s.bi, sidx);
    Val v;
    v.t = t, v.mem = Val::kIoMem, v.file = out ? File::kOutput : File::kInput, v.index = static_cast<uint32_t>(iomap.size());
    if (vertex) v.vtx = sl.empty() ? 1 : static_cast<uint32_t>(sl.size());
    for (uint32_t k = 0; k < sl.size(); ++k) {
        IoSlot x;
        x.n = sl[k].n, x.comp = dist || level ? static_cast<uint8_t>(k & 3) : user ? l.comp : uint8_t{0};
        const uint32_t at = (user || dist ? l.slot : sidx) + (dist || level ? k / 4 : k);
        if (!(user || dist) || l.slot != kNone) {
            const uint8_t mask = static_cast<uint8_t>(mask_n(x.n) << x.comp);
            x.reg = out ? m.output(sem, static_cast<uint8_t>(at), mask) : m.input(sem, static_cast<uint8_t>(at), Interp::kSmooth, mask);
            (out ? m.outputs[x.reg] : m.inputs[x.reg]).mask |= mask;
        }
        iomap.push(x);
    }
    bind(i, v);
}

// gl_ClipDistance and gl_CullDistance live in temp arrays; the fragment shader fills them from the packed varyings
void Lower::dist_in(uint32_t sym, const Type& t) {
    Val a = tmp(t);
    declare_array(a.index);
    bind(sym, a);
    if (sh.stage != Stage::kFragment) return;
    const uint32_t n = static_cast<uint32_t>(t.array);
    for (uint32_t k = 0; k < n; ++k) {
        Val in = fimm(0.0f);
        if (links[sym].slot != kNone) {
            const uint32_t left = n - (k & ~3u);
            const uint32_t idx = m.input(Sem::kGeneric, static_cast<uint8_t>(links[sym].slot + k / 4), Interp::kSmooth,
                                         mask_n(static_cast<uint8_t>(left > 4 ? 4 : left)));
            in = Val{.t = mk(Base::kFloat), .file = File::kInput, .swz = swz_rep(static_cast<uint8_t>(k & 3)), .index = idx};
        }
        emit(Op::kMov, dst(a, k, 1), src(in));
    }
}

void Lower::epilogue() {
    for (const Shadow& s : shadows)
        for (uint32_t k = 0; k < s.slots; ++k) emit(Op::kMov, odst(s.out + k, m.outputs[s.out + k].mask), src(s.tmp, k));
    for (uint32_t i = sh.prelude_syms; links && i < sh.syms.size(); ++i)
        if (links[i].packed && sh.syms[i].qual == Qual::kFragOut) packed_io(i, var(i), true);
    if (sh.stage == Stage::kFragment || sh.stage == Stage::kCompute || sh.stage == Stage::kTessCtrl) return;
    // Two-sided colour selection needs both faces; the one the shader leaves out is undefined
    for (uint32_t i = 0, n = static_cast<uint32_t>(m.outputs.size()); i < n; ++i) {
        if (m.outputs[i].sem != Sem::kBackColor) continue;
        const uint32_t f = m.output(Sem::kColor, m.outputs[i].index);
        if (f >= n) emit(Op::kMov, odst(f), src(fimm(0.0f)));
    }
    for (uint32_t i = sh.prelude_syms; links && i < sh.syms.size(); ++i)
        if (links[i].packed && sh.syms[i].qual == Qual::kVarying) packed_io(i, var(i), true);
    for (uint32_t i = 0; i < sh.prelude_syms; ++i) {
        if (is_distance(sh.syms[i].bi) && (uses[i].flags & kSymWritten)) {
            const Sem sem = sh.syms[i].bi == Bi::kClipDistance ? Sem::kClipDist : Sem::kCullDist;
            const Val a = var(i);
            const uint32_t n = static_cast<uint32_t>(a.t.array);
            for (uint32_t k = 0; k < n; ++k) {
                Val e = a;
                static_index(e, k);
                const uint32_t left = n - (k & ~3u);
                const uint8_t lanes = mask_n(static_cast<uint8_t>(left > 4 ? 4 : left)), bit = static_cast<uint8_t>(1u << (k & 3));
                if (clip_out) emit(Op::kMov, odst(m.output(sem, static_cast<uint8_t>(k / 4), lanes), bit), src(bcast(e, 4)));
                if (links[i].slot == kNone) continue;
                const uint8_t slot = static_cast<uint8_t>(links[i].slot + k / 4);
                emit(Op::kMov, odst(m.output(Sem::kGeneric, slot, lanes), bit), src(bcast(e, 4)));
            }
        }
        if (sh.syms[i].bi != Bi::kClipVertex || !(uses[i].flags & kSymWritten)) continue;
        const Val cv = var(i);
        if (links && links[i].slot != kNone) // captured by transform feedback
            emit(Op::kMov, odst(m.output(Sem::kGeneric, static_cast<uint8_t>(links[i].slot))), src(cv));
        if (!clip_out) continue;
        Val planes = sym_by_name("gl_ClipPlane");
        const uint32_t np = planes.t.array > 8 ? 8 : static_cast<uint32_t>(planes.t.array);
        const uint32_t o0 = m.output(Sem::kClipDist, 0), o1 = np > 4 ? m.output(Sem::kClipDist, 1) : 0;
        for (uint32_t p = 0; p < np; ++p) {
            Val pl = planes;
            static_index(pl, p);
            emit(Op::kDp4, odst(p < 4 ? o0 : o1, static_cast<uint8_t>(1u << (p & 3))), src(cv), src(pl));
        }
    }
}

bool Lower::run(LowerIn& in) {
    links = in.links;
    log = in.log;
    cbuf_vec4s = in.cbuf_vec4s;
    const_data = &in.const_data, max_vec4s = sh.opt.max_uniform_vec4s;
    sampler_lod = in.sampler_lod, sbuf_size = in.sbuf_size, image_size = in.image_size, tex_samples = in.tex_samples;
    for (uint32_t k = 0; k < 3 && sh.stage == Stage::kCompute; ++k) m.local_size[k] = sh.local_size[k];
    need = in.need, clip_out = !in.need;
    m.gs_in = sh.gs_in, m.gs_out = sh.gs_out, m.gs_max_vertices = static_cast<uint16_t>(sh.gs_max_vertices == kNoSlot ? 0 : sh.gs_max_vertices);
    m.gs_invocations = static_cast<uint8_t>(sh.gs_invocations == kNoSlot ? 1 : sh.gs_invocations);
    m.patch_vertices = static_cast<uint8_t>(sh.patch_vertices == kNoSlot ? 0 : sh.patch_vertices);
    m.domain = sh.domain, m.spacing = sh.spacing, m.ccw = sh.ccw, m.point_mode = sh.point_mode;
    m.stage = sh.stage;
    vars.resize(sh.syms.size());
    bound.resize(sh.syms.size());
    Vec<uint8_t> fu;
    collect_uses(sh, uses, fu);
    if (cbuf_vec4s) m.cbuf(0, cbuf_vec4s);
    prologue();
    for (uint32_t d : sh.inits) stmt(d, false);
    if (sh.main == kNone || sh.fns[sh.main].body == kNone) {
        fail("missing main() function");
        return false;
    }
    inline_body(sh.fns[sh.main].body, nullptr);
    if (m.stage != Stage::kGeometry) epilogue(); // EmitVertex() did
    if (!const_data->empty()) {
        const uint32_t n = cbuf_vec4s + static_cast<uint32_t>(const_data->size() / 4);
        bool had = false;
        for (ConstBuf& c : m.cbufs)
            if (c.binding == 0) c.vec4s = n, had = true;
        if (!had) m.cbuf(0, n);
    }
    for (size_t k = 0; need && k < need->size(); ++k) {
        const Io& io = (*need)[k];
        const uint32_t had = static_cast<uint32_t>(m.outputs.size());
        if (prim_input(io.sem) ? io.sem != Sem::kPatch || m.stage != Stage::kTessCtrl : io.sem == Sem::kLayer || io.sem == Sem::kViewport) continue; // 0 when not written
        if (m.output(io.sem, io.index, io.mask) == had) emit(Op::kMov, odst(had, io.mask), src(fimm(0.0f)));
    }
    if (m.stage == Stage::kFragment) {
        bool late = false;
        for (const Inst& i : m.code) late |= i.op == Op::kKill;
        for (const Io& o : m.outputs) late |= o.sem == Sem::kDepth || o.sem == Sem::kSampleMask;
        for (const StorageBuf& b : m.sbufs) late |= b.writes;
        for (const Image& i : m.images) late |= i.writes;
        m.early_depth = !late || (sh.flags & kShEarlyTests);
        m.color0_all = (sh.flags & kShFragColor) != 0;
    }
    if (m.failed()) fail("out of memory");
    return ok;
}

// ---- static use analysis ----

struct UseWalk {
    const Shader& sh;
    Vec<Use>& u;
    Vec<uint8_t>& fv;

    void mark_name(const char* nm, uint16_t f) {
        for (uint32_t i = 0; i < sh.prelude_syms; ++i)
            if (str_eq(sh.names.str(sh.syms[i].name), nm)) u[i].flags |= f;
    }
    void expr(uint32_t id, bool write) {
        if (id == kNone) return;
        const Node& n = sh.nodes[id];
        switch (n.kind) {
        case NK::kConst: case NK::kIoBlock: return;
        case NK::kVar: u[n.a].flags |= static_cast<uint16_t>(kSymUsed | (write ? kSymWritten : 0)); return;
        case NK::kIndex: {
            uint32_t r = n.a;
            while (sh.nodes[r].kind == NK::kIndex || sh.nodes[r].kind == NK::kField || sh.nodes[r].kind == NK::kSwizzle)
                r = sh.nodes[r].a;
            if (sh.nodes[r].kind == NK::kVar) {
                Use& x = u[sh.nodes[r].a];
                const Symbol& sy = sh.syms[sh.nodes[r].a];
                const Node& in = sh.nodes[n.b];
                const bool vertex = r == n.a && vertex_qual(sy.qual);
                const bool dim = index_depth(sh, n.a) == sized_dim(sh, sy);
                if (vertex) {
                } else if (in.kind != NK::kConst) x.flags |= kSymDynIndex;
                else if (dim && static_cast<int32_t>(sh.consts[in.a]) > x.max_index)
                    x.max_index = static_cast<int32_t>(sh.consts[in.a]);
            }
            expr(n.a, write);
            expr(n.b, false);
            return;
        }
        case NK::kField: case NK::kSwizzle: expr(n.a, write); return;
        case NK::kUnary: expr(n.a, is_incdec(n.op)); return;
        case NK::kAssign: expr(n.a, true), expr(n.b, false); return;
        case NK::kCall: {
            const Function& fn = sh.fns[n.a];
            for (uint32_t i = 0; i < n.c; ++i) {
                const Qual q = sh.syms[sh.lists[fn.params + i]].qual;
                expr(list_at(sh, n, i), q == Qual::kOut || q == Qual::kInout);
            }
            if (!fv[n.a]) {
                fv[n.a] = 1;
                stmt(fn.body);
            }
            return;
        }
        case NK::kIntrin:
            if (static_cast<In>(n.op) == In::kFtransform) {
                mark_name("gl_ModelViewProjectionMatrix", kSymUsed);
                mark_name("gl_Vertex", kSymUsed);
            }
            [[fallthrough]];
        case NK::kCtor:
            for (uint32_t i = 0; i < n.c; ++i)
                expr(list_at(sh, n, i), n.kind == NK::kIntrin && (i >= out_args(static_cast<In>(n.op)) || (!i && is_mem_atomic(static_cast<In>(n.op)))));
            return;
        default: expr(n.a, false), expr(n.b, false), expr(n.c, false); return;
        }
    }
    void stmt(uint32_t id) {
        if (id == kNone) return;
        const Node& n = sh.nodes[id];
        switch (n.kind) {
        case NK::kBlock:
            for (uint32_t i = 0; i < n.c; ++i) stmt(list_at(sh, n, i));
            return;
        case NK::kDecl: expr(n.b, false); return;
        case NK::kExpr: case NK::kReturn: expr(n.a, false); return;
        case NK::kIf: expr(n.a, false), stmt(n.b), stmt(n.c); return;
        case NK::kFor:
            stmt(n.a);
            if (n.b != kNone && sh.nodes[n.b].kind == NK::kDecl) stmt(n.b);
            else expr(n.b, false);
            expr(n.c, false), stmt(n.d);
            return;
        case NK::kDo: stmt(n.a), expr(n.b, false); return;
        case NK::kSwitch:
            expr(n.a, false);
            for (uint32_t i = 0; i < n.c; ++i) stmt(list_at(sh, n, i));
            return;
        default: return;
        }
    }
};

} // namespace

Sem out_sem(Bi bi, uint8_t& idx) {
    idx = 0;
    switch (bi) {
    case Bi::kPosition: return Sem::kPosition;
    case Bi::kPointSize: return Sem::kPointSize;
    case Bi::kFrontColor: return Sem::kColor;
    case Bi::kFrontSecondaryColor: idx = 1; return Sem::kColor;
    case Bi::kBackColor: return Sem::kBackColor;
    case Bi::kBackSecondaryColor: idx = 1; return Sem::kBackColor;
    case Bi::kTexCoord: return Sem::kTexCoord;
    case Bi::kFogFragCoord: return Sem::kFog;
    case Bi::kFragCoord: return Sem::kFragCoord;
    case Bi::kFrontFacing: return Sem::kFrontFace;
    case Bi::kHelper: return Sem::kHelper;
    case Bi::kInstanceId: return Sem::kInstanceId;
    case Bi::kVertexId: return Sem::kVertexId;
    case Bi::kPointCoord: return Sem::kPointCoord;
    case Bi::kFragColor: case Bi::kFragData: return Sem::kColor;
    case Bi::kFragDepth: return Sem::kDepth;
    case Bi::kSampleId: return Sem::kSampleId;
    case Bi::kSamplePos: return Sem::kSamplePos;
    case Bi::kSampleMask: case Bi::kSampleMaskIn: return Sem::kSampleMask;
    case Bi::kNumGroups: return Sem::kNumGroups;
    case Bi::kGroupId: return Sem::kGroupId;
    case Bi::kLocalId: return Sem::kLocalId;
    case Bi::kGlobalId: return Sem::kGlobalId;
    case Bi::kLocalIndex: return Sem::kLocalIndex;
    case Bi::kPrimitiveIdIn: case Bi::kPrimitiveId: return Sem::kPrimitiveId;
    case Bi::kInvocationId: return Sem::kInvocationId;
    case Bi::kPatchVertices: return Sem::kPatchVertices;
    case Bi::kTessCoord: return Sem::kTessCoord;
    case Bi::kTessOuter: return Sem::kTessOuter;
    case Bi::kTessInner: return Sem::kTessInner;
    case Bi::kLayer: return Sem::kLayer;
    case Bi::kViewport: return Sem::kViewport;
    case Bi::kColor: return Sem::kColor;
    case Bi::kSecondaryColor: idx = 1; return Sem::kColor;
    default: return Sem::kGeneric;
    }
}

void collect_uses(const Shader& sh, Vec<Use>& uses, Vec<uint8_t>& fn_used) {
    uses.clear();
    uses.resize(sh.syms.size());
    fn_used.clear();
    fn_used.resize(sh.fns.size());
    UseWalk w{sh, uses, fn_used};
    for (uint32_t d : sh.inits) w.stmt(d);
    if (sh.main != kNone) {
        fn_used[sh.main] = 1;
        w.stmt(sh.fns[sh.main].body);
    }
}

bool lower_shader(LowerIn& in, Module& m) {
    Lower l(*in.sh, m);
    const bool ok = l.run(in);
    in.scalar_shadow = l.scalar_shadow;
    return ok;
}

bool pure_expr(const Shader& sh, uint32_t id) {
    if (id == kNone) return true;
    const Node& n = sh.nodes[id];
    auto pure = [&](uint32_t c) { return pure_expr(sh, c); };
    switch (n.kind) {
    case NK::kConst: case NK::kVar: return true;
    case NK::kIoBlock: return true;
    case NK::kAssign: case NK::kCall: return false;
    case NK::kUnary: return !is_incdec(n.op) && pure(n.a);
    case NK::kIndex: return pure(n.a) && pure(n.b);
    case NK::kField: case NK::kSwizzle: return pure(n.a);
    case NK::kIntrin: case NK::kCtor:
        if (n.kind == NK::kIntrin && (out_args(static_cast<In>(n.op)) != kNone || is_emit(static_cast<In>(n.op)) || has_effects(static_cast<In>(n.op)) || is_vote(static_cast<In>(n.op))))
            return false;
        for (uint32_t i = 0; i < n.c; ++i)
            if (!pure(list_at(sh, n, i))) return false;
        return true;
    default: return pure(n.a) && pure(n.b) && pure(n.c);
    }
}

bool fold_node(Shader& sh, uint32_t id) {
    const Node n = sh.nodes[id];
    auto is_c = [&](uint32_t c) { return c != kNone && sh.nodes[c].kind == NK::kConst && !sh.nodes[c].type.err(); };
    switch (n.kind) {
    case NK::kUnary:
        if (is_incdec(n.op) || !is_c(n.a)) return false;
        break;
    case NK::kBinary: if (!is_c(n.a) || !is_c(n.b)) return false; break;
    case NK::kIndex: if (!is_c(n.a) || !is_c(n.b)) return false; break;
    case NK::kField: case NK::kSwizzle: if (!is_c(n.a)) return false; break;
    case NK::kCtor: case NK::kIntrin:
        if (n.kind == NK::kIntrin && !intrin_const_foldable(static_cast<In>(n.op))) return false;
        for (uint32_t i = 0; i < n.c; ++i)
            if (!is_c(sh.lists[n.b + i])) return false;
        break;
    default: return false;
    }
    if (has_sampler(sh, n.type)) return false;
    Module m;
    Lower l(sh, m);
    l.vars.resize(sh.syms.size());
    l.bound.resize(sh.syms.size());
    const Val v = l.expr(id);
    if (!l.ok || m.failed()) return false;
    Vec<uint32_t> regs;
    if (!regs.resize(static_cast<size_t>(m.temps) * 4)) return false;
    auto fetch = [&](const Src& s, uint32_t out[4]) {
        const uint32_t* base = s.file == File::kTemp ? &regs[s.index * 4] : &m.imm[s.index * 4];
        for (uint8_t c = 0; c < 4; ++c) {
            uint32_t x = base[swz_comp(s.swizzle, c)];
            if (s.abs) x &= 0x7fffffffu;
            if (s.neg) x ^= 0x80000000u;
            out[c] = x;
        }
    };
    for (const Inst& in : m.code) {
        const OpInfo& oi = op_info(in.op);
        if (in.dst.file != File::kTemp || in.dst.rel != kNoRel) return false;
        uint32_t s[3][4] = {}, r[4];
        for (uint8_t i = 0; i < oi.srcs; ++i) {
            if ((in.src[i].file != File::kTemp && in.src[i].file != File::kImm) || in.src[i].rel != kNoRel) return false;
            Src sm = in.src[i];
            if (oi.cls != OpClass::kF) sm.neg = sm.abs = false;
            fetch(sm, s[i]);
        }
        if (!eval_alu(in, s, r)) return false;
        for (uint8_t c = 0; c < 4; ++c)
            if (in.dst.mask & (1u << c)) regs[in.dst.index * 4 + c] = r[c];
    }
    Vec<SlotDesc> sl;
    slot_list(sh, n.type, sl);
    Vec<uint32_t> outv;
    for (uint32_t k = 0; k < sl.size(); ++k) {
        Src s = l.src(v, k);
        if (s.file != File::kTemp && s.file != File::kImm) return false;
        if (n.type.base != Base::kFloat && sl[k].base != Base::kFloat) s.neg = s.abs = false;
        uint32_t x[4];
        fetch(s, x);
        for (uint8_t c = 0; c < sl[k].n; ++c) outv.push(x[c]);
    }
    const uint32_t off = static_cast<uint32_t>(sh.consts.size());
    sh.consts.append(outv.data(), outv.size());
    Node& d = sh.nodes[id];
    d.kind = NK::kConst, d.a = off, d.b = d.c = d.d = kNone, d.op = 0;
    return !sh.consts.failed();
}

} // namespace gpu::shader::glsl
