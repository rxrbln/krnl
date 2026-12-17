// G80 instruction selection: shader IR to pre-encoded Tesla long instructions on virtual registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-tesla/cg/lir.h"

namespace fb::nvt::cg {
namespace {

using gpu::shader::File;
using gpu::shader::Inst;
using gpu::shader::Interp;
using gpu::shader::Io;
using gpu::shader::kNoRel;
using gpu::shader::Module;
using gpu::shader::Op;
using gpu::shader::op_info;
using gpu::shader::AtomOp;
using gpu::shader::OpClass;
using gpu::shader::Sem;
using gpu::shader::Stage;
using gpu::shader::swz_comp;
using gpu::shader::TempArray;
using gpu::shader::TexTarget;
using namespace g80;

enum VKind : uint8_t { kVReg, kZero, kImm, kCb };

// Operand: virtual register (tuple component), zero, 32-bit immediate or c[bank][byte offset]
struct Val {
    uint8_t k = kZero;
    uint8_t sub = 0;
    uint8_t bank = 0;
    bool neg = false, abs = false; // pending float modifiers
    uint32_t v = 0;
};

Val vr(uint32_t v, uint8_t sub = 0) {
    Val x;
    x.k = kVReg, x.v = v, x.sub = sub;
    return x;
}
Val imm(uint32_t bits) {
    Val x;
    x.k = bits ? kImm : kZero, x.v = bits;
    return x;
}
Val cbv(uint8_t bank, uint32_t off) {
    Val x;
    x.k = kCb, x.bank = bank, x.v = off;
    return x;
}
constexpr Val kZ{};

constexpr uint32_t f2u(float f) { return __builtin_bit_cast(uint32_t, f); }
constexpr uint32_t kMaxCbWord = 0x1fc; // c[] byte offsets usable directly as an ALU operand (7-bit word field)

struct TexInfo {
    uint8_t nc;
    bool array, cube, shadow;
};

TexInfo tex_info(TexTarget t) {
    switch (t) {
    case TexTarget::k1D: case TexTarget::kBuffer: return {1, false, false, false};
    case TexTarget::k2D: case TexTarget::k2DMS:
    case TexTarget::kRect: return {2, false, false, false};
    case TexTarget::k3D: return {3, false, false, false};
    case TexTarget::kCube: return {3, false, true, false};
    case TexTarget::k1DArray: return {1, true, false, false};
    case TexTarget::k2DArray: case TexTarget::k2DMSArray: return {2, true, false, false};
    case TexTarget::kCubeArray: return {3, true, true, false};
    case TexTarget::kShadow1D: return {1, false, false, true};
    case TexTarget::kShadow2D: return {2, false, false, true};
    case TexTarget::kShadowCube: return {3, false, true, true};
    case TexTarget::kShadow2DArray: return {2, true, false, true};
    case TexTarget::kShadow1DArray: return {1, true, false, true};
    case TexTarget::kShadowRect: return {2, false, false, true};
    case TexTarget::kShadowCubeArray: return {3, true, true, true};
    }
    return {2, false, false, false};
}

// Components of source s read by an instruction, before swizzling
uint8_t logical_read(const Inst& in, int s) {
    const uint8_t n = op_info(in.op).srcs;
    if (s >= n || in.src[s].file == File::kNone) return 0;
    switch (in.op) {
    case Op::kIf:
    case Op::kKill: return 1;
    case Op::kDp2: return 0x3;
    case Op::kDp3: return 0x7;
    case Op::kDp4: return 0xf;
    default: break;
    }
    if (op_info(in.op).cls == OpClass::kMem) { // as mem() / image(): address or coordinates, store data, atomic operands
        const bool img = in.op == Op::kLdImg || in.op == Op::kStImg || in.op == Op::kAtomImg;
        const bool st = in.op == Op::kStImg || in.op == Op::kStG || in.op == Op::kStS;
        if (s == 0 && img)
            switch (in.target) {
            case TexTarget::k1D: case TexTarget::kBuffer: return 1;
            case TexTarget::k1DArray: case TexTarget::k2D: case TexTarget::kRect: return 3;
            default: return 7;
            }
        return s == 1 && st ? (in.op == Op::kStImg ? 0xf : in.dst.mask) : 1;
    }
    if (op_info(in.op).cls != OpClass::kTex) return in.dst.mask;
    const TexInfo t = tex_info(in.target);
    const unsigned crd = t.nc + t.array;
    switch (in.op) {
    case Op::kTxs: return 1;
    case Op::kTxf: return s == 0 ? static_cast<uint8_t>((1u << crd) - 1) : 1;
    case Op::kTxd: return static_cast<uint8_t>((1u << (s == 0 ? crd + t.shadow : t.nc)) - 1);
    case Op::kTxb:
    case Op::kTxl:
        if (s == 1) return 1;
        [[fallthrough]];
    default: return static_cast<uint8_t>(((1u << (crd + t.shadow)) - 1) | (in.op == Op::kTxp ? 8 : 0));
    }
}

uint8_t phys_read(const Inst& in, int s) {
    const uint8_t l = logical_read(in, s);
    uint8_t m = 0;
    for (uint8_t c = 0; c < 4; ++c)
        if (l & (1u << c)) m |= static_cast<uint8_t>(1u << swz_comp(in.src[s].swizzle, c));
    return m;
}

uint8_t popcount4(uint8_t m) { return static_cast<uint8_t>((m & 1) + ((m >> 1) & 1) + ((m >> 2) & 1) + ((m >> 3) & 1)); }

Cc swap_cc(Cc c) {
    switch (c) {
    case kLt: return kGt;
    case kGt: return kLt;
    case kLe: return kGe;
    case kGe: return kLe;
    case kLtu: return kGtu;
    case kGtu: return kLtu;
    case kLeu: return kGeu;
    case kGeu: return kLeu;
    default: return c;
    }
}

constexpr uint8_t kA1 = 1;   // $a1: GP vertex addresses and s[] accesses (rel_index() picks among $a1..$a4)
constexpr Pred kSetTrue(uint8_t c) { return Pred{kNe, c}; }  // set result != 0
constexpr Pred kSetFalse(uint8_t c) { return Pred{kEq, c}; } // set result == 0

class Isel {
public:
    Isel(const Module& m, const G80Options& o, Lir& L, G80Program& p) : m_(m), o_(o), L_(L), p_(p) {}
    const char* run();

private:
    const Module& m_;
    const G80Options& o_;
    Lir& L_;
    G80Program& p_;
    const char* err_ = nullptr;
    bool fp_ = false, gp_ = false, cs_ = false;
    uint32_t sh_base_ = kNoV; // CS: byte offset of the group's shared memory in g[kG80SharedSlot]

    Vec<uint32_t> tv_;       // IR temp component -> vreg holding its current value
    Vec<uint32_t> tcanon_;   // IR temp component -> vreg it is in at control flow (tv_ renamed in between)
    Vec<uint32_t> renamed_;  // temp components with tv_ != tcanon_
    Vec<uint32_t> tlast_;    // IR temp -> last instruction reading it (past the end of the outermost loop around a read)
    struct MadFuse {
        uint32_t mul = kNoV; // IR multiply whose product this add lane takes, kNoV: none
        uint8_t lane = 0, slot = 0;
    };
    Vec<MadFuse> mad_;       // per IR instruction lane: add fused with a multiply into one MAD
    Vec<uint8_t> mad_skip_;  // per IR instruction: multiply lanes computed by the MAD of a later add
    size_t cur_ = 0;         // IR instruction being selected
    Vec<int32_t> tarr_;      // IR temp -> local array index or -1
    Vec<uint32_t> abase_;    // local array byte base (per Module::arrays entry, ~0 if in registers)
    Vec<uint8_t> acomp_, ashift_; // per array: components used, log2 of the element stride in l[]
    Vec<uint32_t> inv_, outv_;
    // VP attributes and FP varyings load where used, once per block (Mesa nv50 interpolates at the use as well)
    struct InLoad {
        Insn bits = 0;     // ld a[] or interp
        bool persp = false; // interp times w_
        uint8_t flip = 0;   // y origin transform with c0[flip] / c0[flip + 4]
    };
    Vec<InLoad> inld_;
    Vec<uint32_t> incache_list_; // input components with a vreg in inv_ for the current block
    Vec<uint8_t> in_nested_;      // per input: read inside control flow, loaded at the entry (quad lanes outside a
                                  // branch still need texture coordinates there)
    // Inputs read inside control flow load once at the entry for the whole program
    void pin_inputs() {
        for (uint32_t k = 0; k < inld_.size(); ++k)
            if (inld_[k].bits && in_nested_[k / 4]) input_vreg(k), inld_[k].bits = 0;
        incache_list_.clear();
    }
    Vec<uint8_t> in_read_, out_wr_, out_init_;
    Vec<uint8_t> out_direct_; // VP outputs never read back: stored to o[] where written
    Vec<uint8_t> join_;      // per IF instruction: reconvergence with joinat / join
    Vec<uint32_t> out_slot_; // VP: first result slot per output; FP: colour register base or depth register
    Vec<uint8_t> out_mask_;  // VP: components with result slots
    Vec<uint32_t> in_slot_;  // GP: first input slot per per-vertex input
    struct RelIdx {
        Val rv;
        uint32_t delta = 0, len = 0;
        uint8_t shift = 0, c = 0;
        bool inb = false;       // known in bounds: no check
        size_t at = ~size_t{0}; // LIR size right after the setup
        Val idx;                // index register the check compares
        size_t used = 0;        // LIR size at the last access through it
    };
    static constexpr uint8_t kAregs = 4; // $a1..$a4 (Mesa nv50 TargetNV50 FILE_ADDRESS)
    RelIdx rel_[kAregs];      // per address register: the index it holds
    uint8_t rel_a_ = kA1;     // address register of the last rel_index()
    // Signed value range of ALU results, for bounds checks known to pass: valid in the block of the definition
    // until the vreg is written again
    struct Range {
        int64_t lo = INT32_MIN, hi = INT32_MAX;
        size_t at = ~size_t{0}; // LIR size right after the definition
    };
    Vec<Range> range_;
    Range range_of(const Val& v) const {
        if (v.k == kImm || v.k == kZero) return {static_cast<int32_t>(v.v), static_cast<int32_t>(v.v)};
        if (v.k != kVReg || v.neg || v.abs || v.v >= range_.size() || range_[v.v].at > L_.code.size()) return {};
        for (size_t i = range_[v.v].at; i < L_.code.size(); ++i) {
            bool def = false;
            for_defs(L_.code[i], [&](uint32_t d) { def |= d == v.v; });
            if (def || ends_block(L_.code[i])) return {};
        }
        return range_[v.v];
    }
    struct ImmReg {
        uint32_t bits, v;
        uint8_t k, bank; // kImm or kCb (c[bank][bits])
        bool top;        // made outside control flow: every lane holds it
        bool named;      // a temp took this register: no reuse in other blocks, where the temp may change
        uint32_t blk, loops; // block and number of open loops where it was made
    };
    Vec<ImmReg> imm_cache_; // immediates and c[] words in registers that dominate the code being selected
    Vec<uint32_t> imm_marks_; // imm_cache_ size at the start of each open IF arm and loop
    size_t imm_scan_ = 0, in_scan_ = 0;
    uint32_t imm_blk_ = 0;
    bool quad_on_ = false; // in a quadon region: lanes that skipped the branch run too
    uint32_t a1_vtx_ = kNoV; // GP: vertex whose address $a1 holds from LIR index a1_at_ on
    size_t a1_at_ = 0;
    uint32_t w_ = kNoV;      // FP perspective multiplier w = 1 / interpolated (1 / w)
    uint8_t cnext_ = 0;
    size_t skip_ = 0;        // IR instructions flow() handled beyond its own

    struct Cf {
        Op op;
        bool join, has_else;
        uint32_t l_else, l_end, l_head;
    };
    Vec<Cf> cf_;
    // Values that quadon regions inside an IF read from every quad lane: live until the end of the outermost IF, as
    // the lanes on its other side may run first and must not reuse their registers
    Vec<uint32_t> quad_keep_;
    void quadpop() {
        size_t on = L_.code.size();
        while (on-- > 0 && L_.code[on].bits != g80::flow(kQuadOn, false)) {}
        L_.put(g80::flow(kQuadPop, false));
        quad_on_ = false;
        bool in_if = false;
        for (const Cf& c : cf_) in_if |= c.op == Op::kIf;
        if (!in_if) return;
        for (size_t i = on + 1; i + 1 < L_.code.size(); ++i)
            for_uses(L_, L_.code[i], [&](uint32_t v) {
                bool local = false;
                for (size_t j = on + 1; j < i && !local; ++j) for_defs(L_.code[j], [&](uint32_t d) { local |= d == v; });
                if (!local) quad_keep_.push(v);
            });
    }

    bool fail(const char* e) {
        if (!err_) err_ = e;
        return false;
    }
    // $c registers rotate: every use follows its set within a few instructions
    uint8_t cnew() {
        const uint8_t c = cnext_;
        cnext_ = static_cast<uint8_t>((cnext_ + 1) & 3);
        return c;
    }

    // --- LIR emission ---
    static Ref ref(const Val& x) { return x.k == kVReg ? Ref{x.v, x.sub} : Ref{}; }
    static uint8_t rf(const Val& x) { return x.k == kVReg ? 0 : kRZ; }
    static Opnd ob(const Val& x) {
        if (x.k == kCb) return C(x.bank, static_cast<uint8_t>(x.v >> 2));
        return R(rf(x));
    }
    LInst& emit(Insn bits, const Val& d, const Val& a = kZ, const Val& b = kZ, const Val& c = kZ, uint8_t defs = 1) {
        LInst& i = L_.put(bits);
        const Val* v[kSlots] = {&d, &a, &b, &c};
        for (unsigned s = 0; s < kSlots; ++s) i.slot[s] = ref(*v[s]);
        i.defs = d.k == kVReg ? defs : 0;
        return i;
    }
    LInst& emitp(Insn bits, Pred p, const Val& d, const Val& a = kZ, const Val& b = kZ, const Val& c = kZ) {
        if ((hi(bits) & 3) == 3) fail("internal: long immediate forms cannot be predicated");
        return emit(with_pred(bits, p), d, a, b, c);
    }
    uint32_t vnew() { return L_.vreg(); }
    uint8_t hw_unit(uint8_t u) const { return o_.unit_map && u < 32 ? o_.unit_map[u] : u; }

    // --- operands ---
    uint32_t temp_vreg(uint32_t t, uint8_t c) {
        uint32_t& v = tv_[t * 4 + c];
        if (v == kNoV) v = tcanon_[t * 4 + c] = vnew();
        return v;
    }
    // Control flow joins expect every temp in its canonical vreg; temps nobody reads from idx on stay where they are,
    // the copy would keep the canonical vreg's live hull open over the whole block
    void unrename(size_t idx) {
        for (const uint32_t i : renamed_) {
            if (tlast_[i / 4] >= idx) emit(mov(0, 0), vr(tcanon_[i]), vr(tv_[i]));
            tv_[i] = tcanon_[i];
        }
        renamed_.clear();
    }
    // Plain move of any operand kind into d (no float modifiers)
    void mov_to(const Val& d, const Val& s, uint8_t lanes = 0xf) {
        switch (s.k) {
        case kImm:
            if (lanes == 0xf) {
                emit(mov_imm(0, s.v), d);
                return;
            }
            break;
        case kCb:
            if (lanes == 0xf) {
                emit(ld_c(0, s.bank, s.v >> 2), d);
                return;
            }
            break;
        default: emit(mov(0, rf(s), lanes), d, s); return;
        }
        const uint32_t t = vnew();
        mov_to(vr(t), s);
        emit(mov(0, 0, lanes), d, vr(t));
    }
    static bool ends_block(const LInst& in) {
        const uint32_t l = lo(in.bits), h = hi(in.bits);
        return in.kind != Kind::kNormal || (l & 3) == 3 || ((l & 3) == 1 && (h & 3) == 2);
    }
    // Input loads are per block. Labels, branches, joins and quadon / quadpop end it: lanes reaching code from
    // elsewhere did not run the load
    void block_scan() {
        for (; in_scan_ < L_.code.size(); ++in_scan_)
            if (ends_block(L_.code[in_scan_])) {
                for (const uint32_t k : incache_list_) inv_[k] = kNoV;
                incache_list_.clear();
            }
    }
    // Immediates and c[] words of outer IF arms and loops dominate the code inside (flow() keeps the scopes); other
    // labels and branches (lane loops, kill, quadon) drop the copies of the current scope only
    void imm_scan() {
        for (; imm_scan_ < L_.code.size(); ++imm_scan_)
            if (ends_block(L_.code[imm_scan_])) imm_cache_.resize(imm_marks_.empty() ? 0 : imm_marks_.back()), ++imm_blk_;
    }
    // After the branches and labels of structured flow (flow() scanned the code before them)
    void imm_flow(Op op) {
        imm_scan_ = L_.code.size(), ++imm_blk_;
        if (op == Op::kIf || op == Op::kLoop) imm_marks_.push(static_cast<uint32_t>(imm_cache_.size()));
        else if (!imm_marks_.empty()) imm_cache_.resize(imm_marks_.back());
        if ((op == Op::kEndIf || op == Op::kEndLoop) && !imm_marks_.empty()) imm_marks_.pop();
    }
    // Input component k (input * 4 + c): its load of this block
    uint32_t input_vreg(uint32_t k) {
        block_scan();
        if (inv_[k] != kNoV) return inv_[k];
        const InLoad& d = inld_[k];
        uint32_t v = vnew();
        emit(d.bits, vr(v), d.persp ? vr(w_) : kZ);
        if (d.flip) {
            const uint32_t kk = vnew(), y = vnew();
            emit(ld_c(0, 0, (d.flip + 4u) >> 2), vr(kk));
            emit(fmad(0, 0, C(0, static_cast<uint8_t>(d.flip >> 2)), R(0), false, false), vr(y), vr(v), kZ, vr(kk));
            v = y;
        }
        inv_[k] = v;
        incache_list_.push(k);
        in_scan_ = L_.code.size();
        return v;
    }
    Val imm_reg(uint32_t bits, bool name = false) { return const_reg(imm(bits), name); }
    // Immediate or c[] word in a register: an earlier copy if any (CSE), of another block only from outside a loop
    // around and not taken by a temp. name: a temp takes the register, only a copy of this block qualifies
    Val const_reg(const Val& x, bool name = false) {
        imm_scan();
        uint32_t loops = 0;
        for (const Cf& c : cf_) loops += c.op == Op::kLoop;
        for (ImmReg& e : imm_cache_)
            if (e.k == x.k && e.bits == x.v && (x.k != kCb || e.bank == x.bank) && (e.top || !quad_on_) &&
                (e.blk == imm_blk_ || (!name && !e.named && e.loops < loops))) {
                e.named |= name;
                return vr(e.v);
            }
        const uint32_t t = vnew();
        mov_to(vr(t), x);
        imm_cache_.push(ImmReg{x.v, t, x.k, x.bank, cf_.empty(), name, imm_blk_, loops});
        imm_scan_ = L_.code.size();
        return vr(t);
    }
    // Register (vreg) or zero, float modifiers applied when flt
    Val reg(Val x, bool flt) {
        if (flt) x = fmods(x);
        x.neg = x.abs = false;
        if (x.k == kVReg || x.k == kZero) return x;
        return const_reg(x);
    }
    // Value without float modifiers; folds immediates, sign bit logic on registers (bit exact)
    Val fmods(Val x) {
        if (!x.neg && !x.abs) return x;
        if (x.k == kZero || x.k == kImm) {
            uint32_t b = x.v;
            if (x.abs) b &= 0x7fffffffu;
            if (x.neg) b ^= 0x80000000u;
            return imm(b);
        }
        const bool n = x.neg, a = x.abs;
        x.neg = x.abs = false;
        if (x.k == kCb) x = reg(x, false);
        const uint32_t t = vnew();
        const Logic op = a && n ? kOr : a ? kAnd : kXor;
        emit(logic_imm(0, op, 0, a && !n ? 0x7fffffffu : 0x80000000u), vr(t), x);
        return vr(t);
    }
    // Memory store / atomic data: $r63 there is not zero (G86 stored junk), so zero takes a register
    Val data_reg(Val x) {
        x = reg(x, false);
        return x.k != kZero ? x : imm_reg(0);
    }
    // B / C field operand: register, zero or a directly addressable c[] word
    Val opnd(Val x, bool flt) {
        if (flt) x = fmods(x);
        x.neg = x.abs = false;
        if (x.k == kCb && x.v <= kMaxCbWord) return x;
        return reg(x, false);
    }

    bool in_local(uint32_t t) const { return tarr_[t] >= 0; }
    // Loads an address register (rel_a_) with (rel + index - first) << shift and sets $c to the bounds check against
    // len. Accesses reuse a register holding the same index while nothing in between writes it, the index or a
    // label or branch; the check is repeated when its $c changed. True: the index is known in bounds, no check
    bool rel_index(const Val& rv, uint32_t delta, uint32_t len, uint8_t shift, uint8_t& c) {
        // address registers written since `at`, and whether $c `cc` or the index vreg were
        auto scan = [&](size_t at, uint8_t cc, uint32_t v, bool& c_ok, bool& v_ok) {
            uint8_t aw = 0;
            c_ok = v_ok = true;
            for (size_t i = at; i < L_.code.size(); ++i) {
                const LInst& in = L_.code[i];
                const uint32_t l = lo(in.bits), h = hi(in.bits);
                // a conditional branch's fall through and joinat keep the registers; labels and joins do not
                if (in.kind == Kind::kJoinAt || (in.kind == Kind::kBra && in.predicated())) continue;
                if (in.kind != Kind::kNormal || ((l & 3) == 1 && (h & 3) == 2)) return uint8_t{0xff};
                if ((l & 0xf0000003u) == 1 && (h >> 29) == 6) aw |= static_cast<uint8_t>(1u << ((l >> 2) & 7));
                if ((l & 3) == 1 && (h & 3) != 3 && (h & 0x40) && ((h >> 4) & 3) == cc) c_ok = false;
                for (unsigned sl = 0; sl < kSlots; ++sl)
                    if (((in.defs >> sl) & 1) && in.slot[sl].v == v) v_ok = false;
            }
            return aw;
        };
        if (rv.k == kVReg)
            for (uint8_t a = 1; a <= kAregs; ++a) {
                RelIdx& k = rel_[a - 1];
                if (k.at > L_.code.size() || k.rv.k != rv.k || k.rv.v != rv.v || k.rv.sub != rv.sub || k.delta != delta ||
                    k.len != len || k.shift != shift)
                    continue;
                bool c_ok, v_ok;
                const uint8_t aw = scan(k.at, k.c, rv.v, c_ok, v_ok);
                if ((aw >> a) & 1 || !v_ok) continue;
                rel_a_ = a, k.used = L_.code.size();
                if (!k.inb && !c_ok) { // the index is unchanged, only its check went
                    k.c = cnew();
                    emit(discard_dst(cwrite(iset(0, kLt, rf(k.idx), R(0), false), k.c)), kZ, k.idx, imm_reg(len), kZ, 0);
                    k.at = L_.code.size();
                }
                c = k.c;
                return k.inb;
            }
        Val idx = rv;
        if (delta) {
            idx = vr(vnew());
            emit(iadd_imm(0, 0, delta), idx, reg(rv, false));
        }
        idx = reg(idx, false);
        const Range r = range_of(rv);
        const bool inb = r.lo + delta >= 0 && r.hi + delta < static_cast<int64_t>(len);
        if (!inb) {
            c = cnew();
            emit(discard_dst(cwrite(iset(0, kLt, rf(idx), R(0), false), c)), kZ, idx, imm_reg(len), kZ, 0);
        }
        // a free or the longest unused address register
        uint8_t a = 1;
        auto age = [&](uint8_t k) { return rel_[k - 1].at > L_.code.size() ? size_t{0} : rel_[k - 1].used + 1; };
        for (uint8_t k = 2; k <= kAregs; ++k)
            if (age(k) < age(a)) a = k;
        emit(shl_a(a, 0, shift), kZ, idx, kZ, kZ, 0);
        rel_[a - 1] = RelIdx{rv, delta, len, shift, c, inb, L_.code.size(), idx, L_.code.size()};
        rel_a_ = a;
        return inb;
    }
    Val read_temp(uint32_t t, uint8_t c) {
        if (in_local(t)) {
            const uint32_t d = vnew();
            emit(ld_l(0, local_off(t, c, false)), vr(d));
            return vr(d);
        }
        return vr(temp_vreg(t, c));
    }
    // Component c of a per-vertex geometry input: the vertex address from a[vertex] into $a1, then the input
    // slot at it; a relative vertex outside the primitive reads 0 (Mesa NV50LoweringPreSSA::handlePFETCH)
    Val gp_input(const gpu::shader::Src& x, uint8_t c) {
        const uint32_t slot = in_slot_[x.index] + popcount4(static_cast<uint8_t>(in_read_[x.index] & ((1u << c) - 1)));
        const uint32_t d = vnew();
        if (x.rel == kNoRel) {
            if (!a1_holds(x.buf)) emit(pfetch_a(kA1, x.buf), kZ);
            emit(ld_a_vtx(0, slot, kA1), vr(d));
            a1_vtx_ = x.buf, a1_at_ = L_.code.size();
            return vr(d);
        }
        uint8_t cc = 0;
        const bool inb = rel_index(read_temp(x.rel, x.rel_comp), x.buf, gpu::shader::gs_prim_vertices(m_.gs_in), 2, cc);
        const uint32_t t = vnew();
        if (inb) {
            emit(ld_a_rel(0, 0, rel_a_), vr(t));
            emit(shl_a(kA1, 0, 0), kZ, vr(t), kZ, kZ, 0);
            emit(ld_a_vtx(0, slot, kA1), vr(d));
            return vr(d);
        }
        emit(mov(0, kRZ), vr(t));
        emitp(ld_a_rel(0, 0, rel_a_), kSetTrue(cc), vr(t));
        emit(shl_a(kA1, 0, 0), kZ, vr(t), kZ, kZ, 0);
        emit(mov(0, kRZ), vr(d));
        emitp(ld_a_vtx(0, slot, kA1), kSetTrue(cc), vr(d));
        return vr(d);
    }
    // $a1 still holds vertex v's address: no label, branch or address register write since
    bool a1_holds(uint32_t v) const {
        if (a1_vtx_ != v || a1_at_ > L_.code.size()) return false;
        for (size_t i = a1_at_; i < L_.code.size(); ++i) {
            const LInst& in = L_.code[i];
            if (in.kind != Kind::kNormal || ((lo(in.bits) & 3) == 1 && (hi(in.bits) & 3) == 2)) return false; // join
            if ((lo(in.bits) & 0xf0000003u) == 1 && (hi(in.bits) >> 29) == 6) return false;
        }
        return true;
    }
    uint32_t local_off(uint32_t index, uint8_t c, bool rel) const {
        const int32_t ai = tarr_[index];
        const TempArray& a = m_.arrays[static_cast<uint32_t>(ai)];
        return abase_[static_cast<uint32_t>(ai)] + (rel ? 0 : (index - a.first) << ashift_[static_cast<uint32_t>(ai)]) + c * 4u;
    }
    bool rel_local(uint32_t index, uint32_t rel, uint8_t rel_comp, uint8_t& c) {
        const TempArray& a = m_.arrays[static_cast<uint32_t>(tarr_[index])];
        return rel_index(read_temp(rel, rel_comp), index - a.first, a.len, ashift_[static_cast<uint32_t>(tarr_[index])], c);
    }
    uint32_t cbuf_vec4s(uint16_t binding) const {
        for (const auto& cb : m_.cbufs)
            if (cb.binding == binding) return cb.vec4s;
        return 0;
    }

    Val src(const Inst& in, int s, uint8_t lc) {
        const auto& x = in.src[s];
        const uint8_t c = swz_comp(x.swizzle, lc);
        Val v;
        switch (x.file) {
        case File::kTemp:
            if (in_local(x.index)) {
                const uint32_t d = vnew();
                if (x.rel != kNoRel) {
                    uint8_t cc = 0;
                    if (rel_local(x.index, x.rel, x.rel_comp, cc)) {
                        emit(ld_l(0, local_off(x.index, c, true), rel_a_), vr(d));
                    } else {
                        emit(mov(0, kRZ), vr(d));
                        emitp(ld_l(0, local_off(x.index, c, true), rel_a_), kSetTrue(cc), vr(d));
                    }
                } else {
                    emit(ld_l(0, local_off(x.index, c, false)), vr(d));
                }
                v = vr(d);
            } else {
                v = vr(temp_vreg(x.index, c));
            }
            break;
        case File::kInput:
            if (gp_ && m_.inputs[x.index].sem != Sem::kPrimitiveId) v = gp_input(x, c);
            else if (inld_[x.index * 4 + c].bits) v = vr(input_vreg(x.index * 4 + c));
            else if (inv_[x.index * 4 + c] != kNoV) v = vr(inv_[x.index * 4 + c]);
            break;
        case File::kOutput: v = vr(outv_[x.index * 4 + c]); break;
        case File::kImm: v = imm(m_.imm[x.index * 4 + c]); break;
        case File::kConst: {
            const uint8_t bank = static_cast<uint8_t>(x.buf + 1);
            p_.cbuf_mask |= 1u << bank;
            if (x.rel == kNoRel) {
                v = cbv(bank, x.index * 16 + c * 4u);
            } else {
                uint8_t cc = 0;
                const uint32_t d = vnew();
                if (rel_index(read_temp(x.rel, x.rel_comp), x.index, cbuf_vec4s(x.buf), 4, cc)) {
                    emit(ld_c(0, bank, c, rel_a_), vr(d));
                } else {
                    emit(mov(0, kRZ), vr(d));
                    emitp(ld_c(0, bank, c, rel_a_), kSetTrue(cc), vr(d));
                }
                v = vr(d);
            }
            break;
        }
        default: break;
        }
        v.neg = x.neg, v.abs = x.abs;
        return v;
    }

    // --- destinations ---
    bool aliases(const Inst& in) const {
        const auto& d = in.dst;
        if (d.file != File::kTemp && d.file != File::kOutput) return false;
        for (const auto& s : in.src) {
            if (d.file == File::kTemp && s.rel != kNoRel &&
                (s.rel == d.index || (in_local(s.rel) && in_local(d.index) && tarr_[s.rel] == tarr_[d.index])))
                return true;
            if (s.file != d.file) continue;
            if (d.file == File::kOutput) {
                if (s.index == d.index) return true;
            } else if (s.index == d.index || (in_local(s.index) && in_local(d.index) && tarr_[s.index] == tarr_[d.index])) {
                return true;
            }
        }
        return false;
    }
    uint32_t res_vreg(const Inst& in, uint8_t c, bool alias) {
        const auto& d = in.dst;
        if (!alias && d.rel == kNoRel) {
            if (d.file == File::kTemp && !in_local(d.index)) { // a renamed component may share its vreg
                const uint32_t v = temp_vreg(d.index, c);
                return v == tcanon_[d.index * 4 + c] ? v : vnew();
            }
            if (d.file == File::kOutput) return out_direct_[d.index] ? vnew() : outv_[d.index * 4 + c];
        }
        return vnew();
    }
    uint32_t out_comp_slot(uint32_t o, uint8_t c) const {
        uint32_t s = out_slot_[o];
        for (uint8_t j = 0; j < c; ++j) s += (out_mask_[o] >> j) & 1;
        return s;
    }
    void commit(const Inst& in, uint8_t c, uint32_t r) {
        const auto& d = in.dst;
        if (d.file == File::kOutput) {
            if (out_direct_[d.index]) {
                if (out_mask_[d.index] & (1u << c)) emit(st_o(out_comp_slot(d.index, c), 0), kZ, kZ, kZ, vr(r), 0);
            } else if (outv_[d.index * 4 + c] != r) {
                emit(mov(0, 0), vr(outv_[d.index * 4 + c]), vr(r));
            }
            return;
        }
        if (!in_local(d.index)) {
            // an aliasing result renames the temp instead of a copy (SSA renaming within the block)
            const uint32_t i = d.index * 4 + c;
            if (temp_vreg(d.index, c) == r) return;
            if (tv_[i] == tcanon_[i] && !renamed_.push(i)) {
                fail("out of memory");
                return;
            }
            tv_[i] = r;
            return;
        }
        if (d.rel != kNoRel) {
            uint8_t cc = 0;
            const bool inb = rel_local(d.index, d.rel, d.rel_comp, cc);
            const Insn st = st_l(local_off(d.index, c, true), 0, rel_a_);
            emit(inb ? st : with_pred(st, kSetTrue(cc)), vr(r), kZ, kZ, kZ, 0);
        } else {
            emit(st_l(local_off(d.index, c, false), 0), vr(r), kZ, kZ, kZ, 0);
        }
    }
    // Clamp to [0, 1] with NaN -> 0: cvt.sat keeps NaN (envydis g80.c notes), max with 0 drops it
    void sat_to(uint32_t d, const Val& t) {
        const Val x = reg(t, true);
        const uint32_t s = vnew();
        emit(cvt(0, rf(x), kF32F32, kRn, false, false, true), vr(s), x);
        emit(fminmax(0, 0, R(kRZ), true, FMods{}), vr(d), vr(s));
    }

    // --- operation lowering, each computes one component into register d ---
    void op_mov(uint32_t d, Val a, bool sat) {
        a = fmods(a);
        if (sat) {
            sat_to(d, a);
            return;
        }
        mov_to(vr(d), a);
    }
    void op_fadd(uint32_t d, Val a, Val b, bool sat) {
        if (a.k != kVReg && b.k == kVReg) {
            const Val t = a;
            a = b, b = t;
        }
        if (a.abs) a = fmods(a);
        if (a.k != kVReg && a.k != kZero) a = reg(a, true);
        if (b.abs || b.k == kImm) b = fmods(b);
        const uint32_t t = sat ? vnew() : d;
        if (b.k == kImm) emit(fadd_imm(0, rf(a), b.v, a.neg, false), vr(t), a);
        else {
            const bool nb = b.neg;
            b = opnd(b, false);
            emit(fadd(0, rf(a), ob(b), a.neg, nb), vr(t), a, kZ, b);
        }
        if (sat) sat_to(d, vr(t));
    }
    // Commutative multiply operands: registers and zero ($r63) take the A slot, c[] the B slot, immediates go to a
    // register in A (Mesa nv50 lowering puts c[] in src1 the same way)
    static void mul_order(Val& a, Val& b) {
        auto rank = [](const Val& v) { return v.k == kVReg || v.k == kZero ? 0 : v.k == kImm ? 1 : 2; };
        if (rank(b) < rank(a)) {
            const Val t = a;
            a = b, b = t;
        }
    }
    void op_fmul(uint32_t d, Val a, Val b, bool sat) {
        if ((a.k != kVReg && b.k == kVReg) || (a.k == kCb && b.k == kZero)) {
            const Val t = a;
            a = b, b = t;
        }
        if (b.k == kImm && !b.abs && ((b.v ^ (b.neg ? 0x80000000u : 0)) & 0x7fffffffu) == 0x3f800000u) {
            a.neg = a.neg != (((b.v >> 31) != 0) != b.neg); // x * +-1 is exact (Mesa ConstantFolding: OP_MUL by 1)
            op_mov(d, a, sat);
            return;
        }
        if (a.abs) a = fmods(a);
        if (a.k != kVReg && a.k != kZero) a = reg(a, true);
        if (b.abs || b.k == kImm) b = fmods(b);
        const uint32_t t = sat ? vnew() : d; // no fmul saturation before G200 (s36satg200, F_SM12)
        if (b.k == kImm) emit(fmul_imm(0, rf(a), b.v, a.neg), vr(t), a);
        else {
            const bool neg = a.neg != b.neg;
            b = opnd(b, false);
            emit(fmul(0, rf(a), ob(b), neg), vr(t), a, b);
        }
        if (sat) sat_to(d, vr(t));
    }
    void op_fmad(uint32_t d, Val a, Val b, Val c, bool sat) {
        mul_order(a, b);
        if (a.abs) a = fmods(a);
        if (a.k != kVReg && a.k != kZero) a = reg(a, true);
        if (b.abs) b = fmods(b);
        if (c.abs) c = fmods(c);
        const bool nmul = a.neg != b.neg, nadd = c.neg;
        b.neg = c.neg = false;
        b = opnd(b, false);
        if (c.k == kCb && b.k == kCb) c = reg(c, false);
        c = opnd(c, false);
        const uint32_t t = sat ? vnew() : d;
        emit(fmad(0, rf(a), ob(b), ob(c), nmul, nadd), vr(t), a, b, c);
        if (sat) sat_to(d, vr(t));
    }
    void op_fminmax(uint32_t d, Val a, Val b, bool max, bool sat) {
        if (a.k != kVReg && b.k == kVReg) {
            const Val t = a;
            a = b, b = t;
        }
        if (a.k != kVReg && a.k != kZero) a = reg(a, true);
        if (b.k == kImm) b = fmods(b);
        const FMods m{a.neg, a.abs, b.neg, b.abs};
        b.neg = b.abs = false;
        b = opnd(b, false);
        const uint32_t t = sat ? vnew() : d;
        emit(fminmax(0, rf(a), ob(b), max, m), vr(t), a, b);
        if (sat) sat_to(d, vr(t));
    }
    void op_sfu(uint32_t d, Sfu f, Val a, bool sat) {
        bool n = a.neg, ab = a.abs;
        if (a.k != kVReg) a = reg(fmods(a), false), n = ab = false;
        a.neg = a.abs = false;
        const uint32_t t = sat ? vnew() : d;
        emit(sfu(0, rf(a), f, n, ab), vr(t), a);
        if (sat) sat_to(d, vr(t));
    }
    // Pre-op (presin / preex2) takes the modifiers, then the SFU op
    void op_pre_sfu(uint32_t d, Sfu f, Val a, bool sat) {
        a = reg(fmods(a), false);
        const uint32_t p = vnew();
        emit(preop(0, rf(a), f == kEx2), vr(p), a);
        op_sfu(d, f, vr(p), sat);
    }
    // Float compare to a 0 / ~0 register
    void op_fset(uint32_t d, Cc cc, Val a, Val b) {
        if (a.k != kVReg && b.k == kVReg) {
            const Val t = a;
            a = b, b = t;
            cc = swap_cc(cc);
        }
        if (a.k != kVReg && a.k != kZero) a = reg(a, true);
        if (b.k == kImm) b = fmods(b);
        const FMods m{a.neg, a.abs, b.neg, b.abs};
        b.neg = b.abs = false;
        b = opnd(b, false);
        emit(fset(0, cc, rf(a), ob(b), m), vr(d), a, b);
    }
    void op_iset(const Val& dst, Cc cc, Val a, Val b, bool sgn, int cw = -1) {
        a.neg = a.abs = b.neg = b.abs = false;
        if (a.k != kVReg && b.k == kVReg) {
            const Val t = a;
            a = b, b = t;
            cc = swap_cc(cc);
        }
        if (a.k != kVReg && a.k != kZero) a = reg(a, false);
        b = opnd(b, false);
        Insn i = iset(0, cc, rf(a), ob(b), sgn);
        if (cw >= 0) i = cwrite(i, static_cast<uint8_t>(cw));
        if (dst.k != kVReg) i = discard_dst(i);
        emit(i, dst, a, b);
    }
    // $c = (x != 0) as an integer test
    uint8_t cond_ne0(Val x) {
        x.neg = x.abs = false;
        const uint8_t c = cnew();
        op_iset(kZ, kNe, x, kZ, false, c);
        return c;
    }
    void op_iadd(uint32_t d, Val a, Val b, bool sub) {
        a.neg = a.abs = b.neg = b.abs = false;
        if (!sub && a.k != kVReg && b.k == kVReg) {
            const Val t = a;
            a = b, b = t;
        }
        if (b.k == kImm && sub) b = imm(0u - b.v), sub = false;
        if (a.k == kImm && !sub && b.k == kZero) {
            emit(mov_imm(0, a.v), vr(d));
            return;
        }
        if (a.k != kVReg && a.k != kZero) a = reg(a, false);
        if (b.k == kImm) emit(iadd_imm(0, rf(a), b.v), vr(d), a);
        else {
            b = opnd(b, false);
            emit(iadd(0, rf(a), ob(b), false, sub), vr(d), a, kZ, b);
        }
    }
    template <class E> void op_bin(uint32_t d, Val a, Val b, bool commutative, E enc) {
        a.neg = a.abs = b.neg = b.abs = false;
        if (commutative && a.k != kVReg && b.k == kVReg) {
            const Val t = a;
            a = b, b = t;
        }
        if (a.k != kVReg && a.k != kZero) a = reg(a, false);
        b = opnd(b, false);
        emit(enc(rf(a), ob(b)), vr(d), a, b);
    }
    void op_logic(uint32_t d, Logic op, Val a, Val b) {
        a.neg = a.abs = b.neg = b.abs = false;
        if (a.k != kVReg && b.k == kVReg) {
            const Val t = a;
            a = b, b = t;
        }
        if (a.k != kVReg && a.k != kZero) a = reg(a, false);
        if (b.k == kImm) {
            emit(logic_imm(0, op, rf(a), b.v), vr(d), a);
            return;
        }
        op_bin(d, a, b, false, [op](uint8_t x, Opnd y) { return logic(0, op, x, y); });
    }
    void op_imul(uint32_t d, Val a, Val b);
    void op_idiv(uint32_t d, Val a, Val b, bool sgn, bool mod);
    bool op_idiv_const(uint32_t d, Val a, uint32_t dbits, bool sgn, bool mod);
    Val mulhi_const(const Val& n, uint32_t m);
    void op_f2i(uint32_t d, Val a, bool sgn);

    void alu(const Inst& in);
    void note_range(Op op, uint32_t d, const Val& s0, const Val& s1);
    void tex(const Inst& in);
    void mem(const Inst& in);
    void ldg_tic(const Inst& in);
    void image(const Inst& in);
    Val img_unpack(const G80ImgFmt& f, const Val* raw, uint8_t m);
    Val img_pack(const G80ImgFmt& f, Val v, uint8_t m);
    Val srgb_conv(Val v, bool encode);
    void gflush();
    void entry();
    void cs_entry();
    void exit_seq();
    void store_outputs();
    bool prepass();
    bool mad_scan();
    bool assign_fp_outputs();
    void flow(const Inst& in, size_t idx);
};

bool Isel::prepass() {
    if (!tv_.resize(m_.temps * 4ull) || !tcanon_.resize(m_.temps * 4ull) || !tarr_.resize(m_.temps) ||
        !abase_.resize(m_.arrays.size()) || !acomp_.resize(m_.arrays.size()) || !ashift_.resize(m_.arrays.size()) ||
        !inv_.resize(m_.inputs.size() * 4) || !inld_.resize(m_.inputs.size() * 4) || !in_nested_.resize(m_.inputs.size()) || !outv_.resize(m_.outputs.size() * 4) ||
        !in_read_.resize(m_.inputs.size()) || !out_wr_.resize(m_.outputs.size()) || !out_init_.resize(m_.outputs.size()) ||
        !join_.resize(m_.code.size()) || !out_slot_.resize(m_.outputs.size()) || !out_mask_.resize(m_.outputs.size()) ||
        !in_slot_.resize(m_.inputs.size()))
        return fail("out of memory");
    for (uint32_t& v : tv_) v = kNoV;
    for (uint32_t& v : tcanon_) v = kNoV;
    {
        for (uint8_t& x : in_nested_) x = 0;
        int depth = 0;
        for (const Inst& in : m_.code) {
            if (in.op == Op::kEndIf || in.op == Op::kEndLoop) --depth;
            const uint32_t ns = op_info(in.op).srcs;
            for (uint32_t k = 0; k < ns && k < 3 && depth > 0; ++k)
                if (in.src[k].file == File::kInput) in_nested_[in.src[k].index] = 1;
            if (in.op == Op::kIf || in.op == Op::kLoop) ++depth;
        }
    }
    for (int32_t& a : tarr_) a = -1;
    for (uint32_t& v : inv_) v = kNoV;
    for (uint32_t& v : outv_) v = vnew();
    for (uint32_t& b : abase_) b = kNoV;
    for (uint8_t& c : acomp_) c = 0;

    // Arrays accessed with a relative index live in l[]
    // Elements take the components the program uses: 4, 8 or 16 bytes, as Mesa packs arrays
    auto touch = [&](uint32_t index, uint8_t comps) {
        for (uint32_t a = 0; a < m_.arrays.size(); ++a)
            if (index >= m_.arrays[a].first && index - m_.arrays[a].first < m_.arrays[a].len) acomp_[a] |= comps;
    };
    for (const Inst& in : m_.code) {
        if (in.dst.file == File::kTemp) touch(in.dst.index, in.dst.mask);
        for (int s = 0; s < 3; ++s)
            if (in.src[s].file == File::kTemp) touch(in.src[s].index, phys_read(in, s));
    }
    auto mark = [&](uint32_t index) {
        for (uint32_t a = 0; a < m_.arrays.size(); ++a)
            if (index >= m_.arrays[a].first && index - m_.arrays[a].first < m_.arrays[a].len && abase_[a] == kNoV) {
                ashift_[a] = static_cast<uint8_t>(acomp_[a] < 2 ? 2 : acomp_[a] < 4 ? 3 : 4);
                abase_[a] = L_.local_bytes;
                L_.local_bytes += m_.arrays[a].len << ashift_[a];
            }
    };
    for (const Inst& in : m_.code) {
        if (in.dst.file == File::kTemp && in.dst.rel != kNoRel) mark(in.dst.index);
        for (const auto& s : in.src)
            if (s.file == File::kTemp && s.rel != kNoRel) mark(s.index);
    }
    if (L_.local_bytes > 0x10000) return fail("temp arrays exceed the 64 KiB l[] window");
    for (uint32_t a = 0; a < m_.arrays.size(); ++a)
        if (abase_[a] != kNoV)
            for (uint32_t t = m_.arrays[a].first; t < m_.arrays[a].first + m_.arrays[a].len; ++t)
                tarr_[t] = static_cast<int32_t>(a);

    // Usage masks, operand ranges and refused features
    for (const Inst& in : m_.code) {
        for (int s = 0; s < 3; ++s) {
            const auto& x = in.src[s];
            if (x.file == File::kInput) in_read_[x.index] |= phys_read(in, s);
            if (x.file == File::kConst && (x.buf >= 15 || x.index >= 0x1000))
                return fail("constant buffer binding >= 15 or offset >= 64 KiB (G80 has c[0..15], c[0] is the driver's)");
        }
        if (in.dst.file == File::kOutput) out_wr_[in.dst.index] |= in.dst.mask;
        if (in.op == Op::kKill) p_.kills = true;
        if (in.op == Op::kLdImg || in.op == Op::kStImg || in.op == Op::kAtomImg) {
            if (!cs_) return fail("images outside compute shaders are not implemented");
            if (in.unit >= 32 || !o_.image_fmt || !o_.image_fmt[in.unit].bits[0]) return fail("image format not supported");
            if (is_ms(in.target)) return fail("multisampled images are not implemented");
            const G80ImgFmt& f = o_.image_fmt[in.unit];
            // exchange moves the 32 bits unchanged, so r32f takes it too
            const bool xchg_f = in.atom == AtomOp::kXchg && f.kind == kImgFloat;
            if (in.op == Op::kAtomImg && (f.bits[0] != 32 || f.bits[1] || (f.kind != kImgUint && f.kind != kImgSint && !xchg_f)))
                return fail("image atomics need an r32ui / r32i format (r32f: exchange only)");
            p_.img_units |= 1u << in.unit;
        }
        if (in.op == Op::kLdG || in.op == Op::kStG || in.op == Op::kAtomG) {
            if (!cs_ && in.op != Op::kLdG) return fail("storage buffer stores outside compute shaders");
            if (!cs_ && in.unit >= kG80GfxSbufs) return fail("storage buffer binding >= 16 (buffer TIC slots 16..31)");
            if (cs_ && in.unit >= kG80CsBufs) return fail("storage buffer binding >= 14 (G80 has g[0..15], two are the driver's)");
            p_.gmem_mask |= 1u << in.unit;
        }
        if (in.op == Op::kAtomS) p_.vram_shared = m_.shared_bytes;
        if (op_info(in.op).cls == OpClass::kTex) {
            const TexInfo t = tex_info(in.target);
            if (is_ms(in.target) && in.op != Op::kTxf && in.op != Op::kTxs) return fail("multisampled texture lookup other than TXF / TXS");
            if (hw_unit(in.unit) >= 16 + kG80FetchUnits) return fail("unit binding >= 32");
            if (hw_unit(in.unit) >= 16 && in.op != Op::kTxf && in.op != Op::kTxs) return fail("sampling through a binding without a sampler");
            if (in.target == TexTarget::kCubeArray || in.target == TexTarget::kShadowCubeArray) return fail("cube map arrays need texprep (GT215+), not on G80");
            if (in.op == Op::kTxf && t.cube) return fail("texel fetch from cube maps is not supported on G80");
            if ((in.op == Op::kTxb || in.op == Op::kTxl || (cs_ && in.op == Op::kTex)) && t.nc + t.array + t.shadow + 1 > 4)
                return fail("texture lookup needs more than 4 arguments (shadow cube / shadow 2D array with lod or bias)");
            if (!fp_ && in.op == Op::kTxb) return fail("texture bias outside the fragment stage is not supported on G80");
            if (!fp_ && in.op == Op::kTxd && t.nc + t.array + t.shadow + 1 > 4)
                return fail("gradient lookup outside the fragment stage needs more than 4 arguments (shadow 2D array)");
            p_.tex_mask |= 1u << hw_unit(in.unit);
            if (in.op == Op::kTxf || in.op == Op::kTxs) p_.level_mask |= 1u << hw_unit(in.unit);
            if (is_ms(in.target)) p_.ms_units |= 1u << hw_unit(in.unit), p_.cbuf_mask |= 1;
        }
    }

    // Images take the g[] slots storage buffers leave free
    if (__builtin_popcount(p_.img_units) > static_cast<int>(kG80MaxImages)) return fail("more than 8 images");
    for (uint32_t u = 0, k = 0, slot = 0; u < 32; ++u) {
        if (!(p_.img_units >> u & 1)) continue;
        while (slot < kG80CsBufs && (p_.gmem_mask >> slot & 1)) ++slot;
        if (slot == kG80CsBufs) return fail("storage buffers and images need more than 14 g[] slots");
        p_.img_slot[k++] = static_cast<uint8_t>(slot++);
    }

    // Outputs needing a zero start value: components observed (read, emitted, stored at an exit) before a definite
    // write, one outside any IF / LOOP without relative addressing
    {
        Vec<uint8_t> seen;
        if (!seen.resize(m_.outputs.size())) return fail("out of memory");
        auto observe = [&]() {
            for (uint32_t o = 0; o < m_.outputs.size(); ++o) out_init_[o] |= static_cast<uint8_t>(0xf & ~seen[o]);
        };
        int depth = 0;
        for (const Inst& in : m_.code) {
            for (const auto& s : in.src)
                if (s.file == File::kOutput) out_init_[s.index] |= static_cast<uint8_t>(0xf & ~seen[s.index]);
            if (in.op == Op::kEmit || in.op == Op::kRet) observe();
            if (in.op == Op::kIf || in.op == Op::kLoop) ++depth;
            if (in.op == Op::kEndIf || in.op == Op::kEndLoop) --depth;
            if (in.dst.file == File::kOutput && depth == 0 && in.dst.rel == kNoRel) seen[in.dst.index] |= in.dst.mask;
        }
        observe();
    }
    // Vertex results go to o[] as they are computed unless the program reads them back (Mesa nv50 writes o[] directly)
    if (!out_direct_.resize(m_.outputs.size())) return fail("out of memory");
    for (uint8_t& x : out_direct_) x = m_.stage == Stage::kVertex;
    for (const Inst& in : m_.code) {
        const uint32_t ns = op_info(in.op).srcs;
        for (uint32_t k = 0; k < ns && k < 3; ++k)
            if (in.src[k].file == File::kOutput) out_direct_[in.src[k].index] = 0;
        if (in.dst.file == File::kOutput && in.dst.rel != kNoRel) out_direct_[in.dst.index] = 0;
    }

    // Control flow: joinat / join only where both arms reach the merge point (nv50_ir_from_nir visit(nir_if)),
    // if depth <= 6
    struct Open {
        size_t at, els;
        uint32_t depth;
    };
    Vec<Open> st;
    auto terminated = [&](size_t from, size_t to) { // (from, to) exclusive
        for (size_t i = to; i-- > from + 1;) {
            if (m_.code[i].op == Op::kNop) continue;
            const Op o = m_.code[i].op;
            return o == Op::kBreak || o == Op::kCont || o == Op::kRet;
        }
        return false;
    };
    uint32_t if_depth = 0;
    for (size_t i = 0; i < m_.code.size(); ++i) {
        switch (m_.code[i].op) {
        case Op::kIf: st.push({i, 0, ++if_depth}); break;
        case Op::kLoop: st.push({i, 0, 0}); break;
        case Op::kElse: st.back().els = i; break;
        case Op::kEndIf: {
            const Open o = st.back();
            st.pop(), --if_depth;
            const size_t then_end = o.els ? o.els : i;
            join_[o.at] = !terminated(o.at, then_end) && !(o.els && terminated(o.els, i)) && o.depth <= 6;
            break;
        }
        case Op::kEndLoop: st.pop(); break;
        default: break;
        }
    }
    if (st.failed()) return fail("out of memory");

    // Last reads of the temps; a read inside a loop counts up to the end of the outermost loop (back edges)
    if (!tlast_.resize(m_.temps)) return fail("out of memory");
    for (uint32_t& t : tlast_) t = 0;
    size_t outer_end = 0;
    uint32_t depth = 0;
    for (size_t i = 0; i < m_.code.size(); ++i) {
        const Inst& in = m_.code[i];
        if (in.op == Op::kLoop && depth++ == 0) {
            outer_end = i;
            for (uint32_t d = 0; outer_end + 1 < m_.code.size(); ) {
                const Op o = m_.code[++outer_end].op;
                if (o == Op::kLoop) ++d;
                else if (o == Op::kEndLoop && d-- == 0) break;
            }
        } else if (in.op == Op::kEndLoop) {
            --depth;
        }
        const uint32_t at = static_cast<uint32_t>(depth ? outer_end + 1 : i);
        auto read = [&](uint32_t t) {
            if (t < tlast_.size() && tlast_[t] < at) tlast_[t] = at;
        };
        for (uint8_t k = 0; k < op_info(in.op).srcs && k < 3; ++k) {
            if (in.src[k].file == File::kTemp) read(in.src[k].index);
            if (in.src[k].rel != kNoRel) read(in.src[k].rel);
        }
        if (in.dst.rel != kNoRel) read(in.dst.rel);
    }
    if (cs_) {
        // shared memory beyond s[], or with atomics (s[] has no atomics before GT200), lives in VRAM
        if (m_.shared_bytes > kG80SharedMax - kG80SharedBase) p_.vram_shared = m_.shared_bytes;
        p_.shared_bytes = (kG80SharedBase + (p_.vram_shared ? 0 : m_.shared_bytes) + 0x3f) & ~0x3fu;
        p_.cbuf_mask |= 1;
    }
    if (!mad_scan()) return false;
    return fp_ ? assign_fp_outputs() : true;
}

// Mul + Add -> MAD (GLSL allows contraction unless exact): a multiply lane whose temp result is read once, by an
// add later in the same block, and is dead after it; neither the result nor the multiply's sources change between
bool Isel::mad_scan() {
    const size_t n = m_.code.size();
    if (!mad_.resize(n * 4) || !mad_skip_.resize(n)) return fail("out of memory");
    for (uint8_t& k : mad_skip_) k = 0;
    auto reads_of = [](const Inst& in, int s) -> uint8_t {
        const OpClass c = op_info(in.op).cls;
        if (c != OpClass::kMem && c != OpClass::kCtl) return phys_read(in, s);
        uint8_t m = 0;
        for (uint8_t k = 0; k < 4; ++k) m |= static_cast<uint8_t>(1u << swz_comp(in.src[s].swizzle, k));
        return m;
    };
    auto in_array = [&](uint32_t t, uint32_t at) { // temp t in the array of temp at (relative access base)
        for (const TempArray& a : m_.arrays)
            if (at >= a.first && at - a.first < a.len) return t >= a.first && t - a.first < a.len;
        return t == at;
    };
    // reads of temp component (t, c) by an instruction
    auto reads = [&](const Inst& in, uint32_t t, uint8_t c) {
        unsigned r = 0;
        for (int s = 0; s < op_info(in.op).srcs && s < 3; ++s) {
            const auto& x = in.src[s];
            if (x.file == File::kTemp && (x.rel != kNoRel ? in_array(t, x.index) : x.index == t && (reads_of(in, s) & (1u << c))))
                ++r;
            if (x.rel == t && x.rel_comp == c) ++r;
        }
        return r + (in.dst.rel == t && in.dst.rel_comp == c);
    };
    // structured flow targets: IF -> ELSE or ENDIF, ELSE -> ENDIF, ENDLOOP -> LOOP, BREAK / CONT -> ENDLOOP
    Vec<uint32_t> tgt, st, loops;
    if (!tgt.resize(n)) return fail("out of memory");
    for (size_t k = 0; k < n; ++k) {
        tgt[k] = kNoV;
        switch (m_.code[k].op) {
        case Op::kIf: st.push(static_cast<uint32_t>(k)); break;
        case Op::kElse: tgt[st.back()] = static_cast<uint32_t>(k), st.back() = static_cast<uint32_t>(k); break;
        case Op::kEndIf: tgt[st.back()] = static_cast<uint32_t>(k), st.pop(); break;
        case Op::kLoop: st.push(static_cast<uint32_t>(k)), loops.push(static_cast<uint32_t>(k)); break;
        case Op::kEndLoop: tgt[k] = st.back(), tgt[st.back()] = static_cast<uint32_t>(k), st.pop(), loops.pop(); break;
        case Op::kBreak: case Op::kCont: tgt[k] = loops.back(); break;
        default: break;
        }
    }
    if (st.failed() || loops.failed()) return fail("out of memory");
    for (size_t k = 0; k < n; ++k) // BREAK / CONT: the ENDLOOP of their loop
        if (m_.code[k].op == Op::kBreak || m_.code[k].op == Op::kCont) tgt[k] = tgt[tgt[k]];
    // (t, c) is read on some path from instruction `from` before a write of it
    Vec<uint32_t> seen, work;
    if (!seen.resize(n)) return fail("out of memory");
    for (uint32_t& v : seen) v = kNoV;
    uint32_t query = 0;
    auto live = [&](size_t from, uint32_t t, uint8_t c) {
        ++query, work.clear();
        auto go = [&](size_t k) {
            if (k < n && seen[k] != query) seen[k] = query, work.push(static_cast<uint32_t>(k));
        };
        go(from);
        while (!work.empty()) {
            const uint32_t k = work.back();
            work.pop();
            const Inst& in = m_.code[k];
            if (reads(in, t, c)) return true;
            const auto& d = in.dst;
            if (d.file == File::kTemp && d.rel == kNoRel && d.index == t && (d.mask & (1u << c)) && op_info(in.op).cls != OpClass::kCtl)
                continue;
            switch (in.op) {
            case Op::kIf: go(k + 1), go(m_.code[tgt[k]].op == Op::kElse ? tgt[k] + 1 : tgt[k]); break;
            case Op::kElse: go(tgt[k]); break;
            case Op::kEndLoop: go(tgt[k]); break;
            case Op::kBreak: go(tgt[k] + 1); break;
            case Op::kCont: go(tgt[k]); break;
            case Op::kRet: break;
            default: go(k + 1); break;
            }
        }
        return work.failed();
    };
    auto same = [](File f, uint32_t i, const gpu::shader::Src& x) { return x.file == f && x.index == i; };
    for (size_t i = 0; i < n; ++i) {
        const Inst& mu = m_.code[i];
        const auto& md = mu.dst;
        if (mu.op != Op::kMul || mu.exact || md.sat || md.file != File::kTemp || md.rel != kNoRel || in_local(md.index) ||
            aliases(mu) || mu.src[0].rel != kNoRel || mu.src[1].rel != kNoRel)
            continue;
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(md.mask & (1u << c))) continue;
            for (size_t j = i + 1; j < n; ++j) {
                const Inst& y = m_.code[j];
                if (op_info(y.op).cls == OpClass::kCtl) break;
                if (reads(y, md.index, c)) { // the first read of the product, the only one in y
                    int hit = -1;
                    unsigned lanes = 0;
                    uint8_t lane = 0;
                    for (int s = 0; s < 2 && s < op_info(y.op).srcs; ++s)
                        if (same(File::kTemp, md.index, y.src[s]) && y.src[s].rel == kNoRel)
                            for (uint8_t k = 0; k < 4; ++k)
                                if ((y.dst.mask & (1u << k)) && swz_comp(y.src[s].swizzle, k) == c) hit = s, lane = k, ++lanes;
                    if (y.op == Op::kAdd && !y.exact && lanes == 1 && reads(y, md.index, c) == 1 && !y.src[hit].abs &&
                        mad_[j * 4 + lane].mul == kNoV && !live(j + 1, md.index, c)) {
                        mad_[j * 4 + lane] = MadFuse{static_cast<uint32_t>(i), c, static_cast<uint8_t>(hit)};
                        mad_skip_[i] |= static_cast<uint8_t>(1u << c);
                    }
                    break;
                }
                // the product or a multiply source changes before the read
                const auto& yd = y.dst;
                if (yd.file == File::kTemp && (yd.rel != kNoRel || in_local(yd.index))) break;
                if (yd.file == File::kTemp && yd.index == md.index && (yd.mask & (1u << c))) break;
                if (yd.file != File::kNone && (same(yd.file, yd.index, mu.src[0]) || same(yd.file, yd.index, mu.src[1]))) break;
            }
        }
    }
    return !work.failed();
}

// FP results: colour n in $r(4n + c), depth after the last colour block (nv50_fragprog_assign_slots)
bool Isel::assign_fp_outputs() {
    uint32_t count = 0, ncol = 0;
    for (uint32_t o = 0; o < m_.outputs.size(); ++o) {
        const Io& io = m_.outputs[o];
        if (io.sem == Sem::kColor) {
            if (io.index >= 8) return fail("colour output index >= 8");
            out_slot_[o] = 4u * io.index;
            if (4u * io.index + 4 > count) count = 4u * io.index + 4;
            if (out_wr_[o]) p_.color_mask |= static_cast<uint8_t>(1u << io.index), ++ncol;
        } else if (io.sem == Sem::kColor1) {
            out_slot_[o] = 4u;
            if (count < 8) count = 8;
            if (out_wr_[o]) p_.dual_source = true, ++ncol;
        } else if (io.sem != Sem::kDepth) {
            return fail("unsupported fragment output semantic");
        }
    }
    if (o_.color0_broadcast && o_.targets > 1) {
        if (o_.targets > 8) return fail("color0_broadcast targets > 8");
        if (4 * o_.targets > count) count = 4 * o_.targets;
        for (uint32_t o = 0; o < m_.outputs.size(); ++o)
            if (m_.outputs[o].sem == Sem::kColor && m_.outputs[o].index == 0 && out_wr_[o])
                p_.color_mask |= static_cast<uint8_t>((1u << o_.targets) - 1), ncol = o_.targets;
    }
    for (uint32_t o = 0; o < m_.outputs.size(); ++o)
        if (m_.outputs[o].sem == Sem::kDepth) {
            out_slot_[o] = count++;
            p_.writes_depth = (out_wr_[o] & 1) != 0;
        }
    if (!count) count = 4;
    p_.result_count = count;
    if (ncol > 1) p_.fp_control |= 0x1; // MULTIPLE_RESULTS
    if (p_.writes_depth) p_.fp_control |= 0x100, p_.fp_ctrl_196c = 0x11;
    if (p_.kills) p_.fp_control |= 0x100000; // USES_KIL
    return true;
}

void Isel::entry() {
    if (gp_) { // per-vertex input components read, consecutive in module order (nv50_vertprog_assign_slots)
        uint32_t slot = 0;
        for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
            if (m_.inputs[i].sem == Sem::kPrimitiveId) {
                if (in_read_[i] & 1) emit(ld_a(0, kGpPrimIdWord), vr(inv_[i * 4] = vnew())), p_.builtin_en |= 0x100;
                continue;
            }
            if (!in_read_[i]) continue;
            G80Io g;
            g.slot = static_cast<uint8_t>(slot), g.mask = in_read_[i], g.ir_index = i;
            p_.inputs.push(g);
            in_slot_[i] = slot;
            slot += popcount4(in_read_[i]);
        }
        if (slot > 0x80) fail("geometry inputs exceed the a[] space");
        return;
    }
    if (cs_) return cs_entry();
    if (!fp_) {
        // Attribute components numbered consecutively in location order, then vertex id, instance id
        uint8_t loc_mask[16] = {}; // VP_ATTR_EN(0..1): 16 locations
        uint32_t loc_input[16] = {}, seen = 0;
        for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
            const Io& io = m_.inputs[i];
            if (io.sem == Sem::kGeneric) {
                if (io.index >= 16) {
                    fail("vertex attribute location >= 16");
                    return;
                }
                if (seen & (1u << io.index)) {
                    fail("vertex attribute location declared twice");
                    return;
                }
                seen |= 1u << io.index;
                loc_mask[io.index] = in_read_[i];
                loc_input[io.index] = i;
                if (in_read_[i]) p_.attr_en[io.index / 8] |= uint32_t{in_read_[i]} << (4 * (io.index % 8));
            } else if (io.sem != Sem::kVertexId && io.sem != Sem::kInstanceId) {
                fail("unsupported vertex input semantic");
                return;
            }
        }
        uint32_t slot = 0;
        for (uint32_t l = 0; l < 16; ++l) {
            if (!loc_mask[l]) continue;
            const uint32_t i = loc_input[l];
            for (uint8_t c = 0; c < 4; ++c)
                if (loc_mask[l] & (1u << c)) inld_[i * 4 + c].bits = ld_a(0, slot++);
        }
        const Sem sys[2] = {Sem::kVertexId, Sem::kInstanceId};
        for (const Sem sem : sys)
            for (uint32_t i = 0; i < m_.inputs.size(); ++i)
                if (m_.inputs[i].sem == sem && (in_read_[i] & 1)) {
                    const uint32_t v = inv_[i * 4] = vnew();
                    emit(ld_a(0, slot++), vr(v));
                    if (sem == Sem::kVertexId) p_.vertex_id = true, p_.builtin_en |= 0x1 | 0x1000; // VERTEX_ID | DRAW_ARRAYS_ADD_START
                    else p_.instance_id = true, p_.builtin_en |= 0x10;
                    break;
                }
        pin_inputs();
        if (!p_.attr_en[0] && !p_.attr_en[1] && !p_.builtin_en) p_.attr_en[0] = 0xf; // hw needs one enabled input
        if (slot > 0x80) fail("vertex inputs exceed the a[] space");
        return;
    }

    // FP: position components first (w always), then non-flat and flat varyings in module order
    uint8_t pos_mask = 0x8;
    for (uint32_t i = 0; i < m_.inputs.size(); ++i)
        if (m_.inputs[i].sem == Sem::kFragCoord) pos_mask |= in_read_[i];
    uint32_t nslot = 0, pos_slot[4] = {};
    for (uint8_t c = 0; c < 4; ++c)
        if (pos_mask & (1u << c)) pos_slot[c] = nslot++;
    const uint32_t npos = nslot;
    auto is_flat = [&](const Io& io) {
        return io.interp == Interp::kFlat || (o_.flatshade && io.sem == Sem::kColor) || io.sem == Sem::kPrimitiveId ||
               io.sem == Sem::kLayer || io.sem == Sem::kViewport;
    };
    auto varying = [&](const Io& io) {
        switch (io.sem) {
        case Sem::kGeneric:
        case Sem::kColor:
        case Sem::kTexCoord:
        case Sem::kFog:
        case Sem::kPointCoord:
        case Sem::kPrimitiveId:
        case Sem::kLayer:
        case Sem::kViewport:
        case Sem::kCullDist: return true;
        default: return false;
        }
    };
    Vec<uint32_t> slot_of;
    if (!slot_of.resize(m_.inputs.size())) {
        fail("out of memory");
        return;
    }
    uint32_t nflat = 0;
    for (int pass = 0; pass < 2; ++pass)
        for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
            const Io& io = m_.inputs[i];
            if (io.sem == Sem::kFragCoord || io.sem == Sem::kFrontFace) continue;
            if (!varying(io)) {
                fail("unsupported fragment input semantic");
                return;
            }
            uint8_t rd = in_read_[i];
            if (io.sem == Sem::kFog || io.sem == Sem::kPrimitiveId || io.sem == Sem::kLayer || io.sem == Sem::kViewport) rd &= 1;
            if (io.sem == Sem::kPointCoord) rd &= 3;
            if (io.sem == Sem::kPrimitiveId && rd) p_.builtin_en |= 0x100; // VP_GP_BUILTIN_ATTR_EN_PRIMITIVE_ID
            if (!rd || is_flat(io) != (pass == 1)) continue;
            G80Io g;
            g.slot = static_cast<uint8_t>(nslot), g.mask = rd, g.flat = is_flat(io);
            g.linear = io.interp == Interp::kNoPerspective || io.sem == Sem::kPointCoord;
            g.ir_index = i;
            p_.inputs.push(g);
            slot_of[i] = nslot;
            nslot += popcount4(rd);
            if (pass == 1) nflat += popcount4(rd);
        }
    if (nslot > 0x7f) {
        fail("fragment inputs exceed the interpolant space");
        return;
    }
    const uint32_t nintp = nslot - npos;
    p_.interp_ctrl = uint32_t{pos_mask} << 24 | (nintp - nflat) << 16 | nintp;

    bool persp = false;
    for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
        const Io& io = m_.inputs[i];
        persp |= in_read_[i] && varying(io) && !is_flat(io) && io.interp != Interp::kNoPerspective && io.sem != Sem::kPointCoord;
    }
    if (persp) {
        w_ = vnew();
        emit(interp(0, pos_slot[3] * 4, kLinear, false), vr(w_));
        emit(sfu(0, 0, kRcp), vr(w_), vr(w_));
    }
    for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
        const Io& io = m_.inputs[i];
        const uint8_t rd = in_read_[i];
        if (!rd) continue;
        if (io.sem == Sem::kFrontFace) { // ~0 front facing, 0 back (as Mesa's SV_FACE)
            if (rd & 1) emit(interp(0, 0x3fc, kFlat, false), vr(inv_[i * 4] = vnew()));
            continue;
        }
        const bool pos = io.sem == Sem::kFragCoord;
        uint8_t gm = pos ? rd : 0;
        for (const G80Io& g : p_.inputs)
            if (g.ir_index == i) gm = g.mask;
        uint32_t k = 0;
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(gm & (1u << c))) continue;
            const uint32_t s = pos ? pos_slot[c] : slot_of[i] + k++;
            g80::Interp mode = kPerspective;
            if (pos || io.interp == Interp::kNoPerspective || io.sem == Sem::kPointCoord) mode = kLinear;
            if (!pos && is_flat(io)) mode = kFlat;
            InLoad& d = inld_[i * 4 + c];
            d.bits = interp(0, s * 4, mode, io.centroid), d.persp = mode == kPerspective;
            // y origin transform from the driver constants c0[0x10] / c0[0x18]
            if (c == 1 && (pos || io.sem == Sem::kPointCoord)) d.flip = pos ? 0x10 : 0x18, p_.cbuf_mask |= 1;
        }
    }
    pin_inputs();
}

// VP / GP results to o[]
void Isel::store_outputs() {
    for (uint32_t o = 0; o < m_.outputs.size(); ++o) {
        const uint32_t base = out_slot_[o];
        for (uint8_t c = 0; c < 4; ++c)
            if (out_mask_[o] & (1u << c)) {
                uint32_t s = base;
                for (uint8_t j = 0; j < c; ++j) s += (out_mask_[o] >> j) & 1;
                if (!(out_wr_[o] & (1u << c))) emit(st_o(s, kRZ), kZ);
                else if (!out_direct_[o]) emit(st_o(s, 0), kZ, kZ, kZ, vr(outv_[o * 4 + c]), 0);
            }
    }
}

void Isel::exit_seq() {
    if (!fp_) {
        if (!gp_) store_outputs(); // geometry results leave with each emit
        L_.put(set_exit(nop()), Kind::kExit);
        return;
    }
    // FP: results in their registers, kept alive by the exit
    const uint32_t off = static_cast<uint32_t>(L_.imp.size());
    auto out_reg = [&](uint32_t phys, const Val& v) {
        const uint32_t f = L_.fixed(static_cast<uint8_t>(phys));
        emit(mov(0, rf(v)), vr(f), v);
        L_.imp.push(f);
    };
    for (uint32_t o = 0; o < m_.outputs.size(); ++o) {
        const Io& io = m_.outputs[o];
        if (io.sem == Sem::kDepth) {
            if (out_wr_[o] & 1) out_reg(out_slot_[o], vr(outv_[o * 4]));
            continue;
        }
        const bool bcast = o_.color0_broadcast && io.sem == Sem::kColor && io.index == 0;
        const uint32_t ntarg = bcast && o_.targets > 1 ? o_.targets : 1;
        for (uint32_t t = 0; t < ntarg; ++t)
            for (uint8_t c = 0; c < 4; ++c)
                if (out_wr_[o] & (1u << c)) {
                    if (t && m_.outputs.size() > 1) { // an explicit output of that render target wins
                        bool own = false;
                        for (const Io& x : m_.outputs) own |= x.sem == Sem::kColor && x.index == t;
                        if (own) continue;
                    }
                    Val v = vr(outv_[o * 4 + c]);
                    const uint32_t rt = io.sem == Sem::kColor ? io.index + t : 8;
                    if (rt < 8 && ((o_.clamp_unorm | o_.clamp_snorm) >> rt & 1)) {
                        const uint32_t lo = vnew(), hi = vnew();
                        op_fminmax(lo, v, imm(o_.clamp_snorm >> rt & 1 ? 0xbf800000u : 0u), true, false);
                        op_fminmax(hi, vr(lo), imm(0x3f800000u), false, false);
                        v = vr(hi);
                    }
                    out_reg(out_slot_[o] + 4 * t + c, v);
                }
    }
    LInst& x = L_.put(set_exit(nop()), Kind::kExit);
    x.imp_off = off, x.imp_n = static_cast<uint32_t>(L_.imp.size()) - off;
}

// lo32(a * b) from 24-bit products: a0 b0 + ((a1 b0 + a0 b1) << 24), a1 / b1 the top bytes
void Isel::op_imul(uint32_t d, Val a, Val b) {
    a = reg(a, false), b = reg(b, false);
    const Val a1 = vr(vnew()), b1 = vr(vnew()), t = vr(vnew());
    emit(shift_imm(0, rf(a), 24, true, false), a1, a);
    emit(shift_imm(0, rf(b), 24, true, false), b1, b);
    emit(imad24(0, rf(a), R(rf(b1)), R(kRZ)), t, a, b1);
    emit(imad24(0, rf(a1), R(rf(b)), R(0)), t, a1, b, t);
    emit(shift_imm(0, 0, 24, false, false), t, t);
    emit(imad24(0, rf(a), R(rf(b)), R(0)), vr(d), a, b, t);
}

// Unsigned division from an f32 reciprocal underestimate plus remainder refinement (as Mesa
// NV50LegalizeSSA::handleDIV), two final corrections; signed via magnitudes, x / 0 = x % 0 = 0
void Isel::op_idiv(uint32_t d, Val a, Val b, bool sgn, bool mod) {
    a = reg(a, false), b = reg(b, false);
    Val n = a, dv = b;
    if (sgn) { // |x| = max(x, -x): exact for INT_MIN as an unsigned magnitude
        n = vr(vnew()), dv = vr(vnew());
        const Val na = vr(vnew()), nb = vr(vnew());
        emit(iadd(0, kRZ, R(rf(a)), false, true), na, kZ, kZ, a);
        emit(iminmax(0, rf(a), R(0), true, true), n, a, na);
        emit(iadd(0, kRZ, R(rf(b)), false, true), nb, kZ, kZ, b);
        emit(iminmax(0, rf(b), R(0), true, true), dv, b, nb);
    }
    const Val af = vr(vnew()), bf = vr(vnew()), q = vr(vnew()), t = vr(vnew()), r = vr(vnew()), rf_ = vr(vnew());
    emit(cvt(0, rf(n), kF32U32, kRn), af, n);
    emit(cvt(0, rf(dv), kF32U32, kRn), bf, dv);
    emit(sfu(0, 0, kRcp), bf, bf);
    emit(iadd_imm(0, 0, 0u - 2u), bf, bf); // two ulp below: an underestimate
    emit(fmul(0, 0, R(0), false, true), t, af, bf);
    emit(cvt(0, 0, kU32F32, kRz), q, t);
    op_imul(t.v, q, dv);
    emit(iadd(0, rf(n), R(0), false, true), r, n, kZ, t);
    emit(cvt(0, 0, kF32U32, kRn), rf_, r);
    emit(fmul(0, 0, R(0), false, true), rf_, rf_, bf);
    emit(cvt(0, 0, kU32F32, kRz), rf_, rf_);
    emit(iadd(0, 0, R(0)), q, q, kZ, rf_);
    op_imul(t.v, q, dv);
    emit(iadd(0, rf(n), R(0), false, true), r, n, kZ, t);
    const Val one = vr(vnew());
    if (!mod) emit(mov_imm(0, 1), one);
    for (int k = 0; k < 2; ++k) {
        const uint8_t c = cnew();
        emit(discard_dst(cwrite(iset(0, kGe, 0, R(0), false), c)), kZ, r, dv, kZ, 0);
        if (!mod) emitp(iadd(0, 0, R(0)), kSetTrue(c), q, q, kZ, one);
        emitp(iadd(0, 0, R(0), false, true), kSetTrue(c), r, r, kZ, dv);
    }
    const Val res = mod ? r : q;
    if (sgn) { // quotient sign: a ^ b, remainder sign: a
        Val sv = a;
        if (!mod) {
            sv = vr(vnew());
            emit(logic(0, kXor, 0, R(0)), sv, a, b);
        }
        const uint8_t c = cnew();
        emit(discard_dst(cwrite(iset(0, kLt, 0, R(kRZ), true), c)), kZ, sv, kZ, kZ, 0);
        mov_to(vr(d), res);
        emitp(iadd(0, kRZ, R(0), false, true), kSetTrue(c), vr(d), kZ, kZ, vr(d));
    } else {
        mov_to(vr(d), res);
    }
    const uint8_t z = cnew();
    emit(discard_dst(cwrite(iset(0, kEq, 0, R(kRZ), false), z)), kZ, dv, kZ, kZ, 0);
    emitp(mov(0, kRZ), kSetTrue(z), vr(d));
}

// High word of the 64-bit product n * m from 16-bit halves through imad24 (every partial sum fits 32 bits)
Val Isel::mulhi_const(const Val& n, uint32_t m) {
    const Val ml = imm_reg(m & 0xffffu), mh = imm_reg(m >> 16);
    const Val nl = vr(vnew()), nh = vr(vnew()), p0 = vr(vnew()), t = vr(vnew()), m1 = vr(vnew()), u = vr(vnew());
    const Val m2 = vr(vnew()), a = vr(vnew()), b = vr(vnew()), h = vr(vnew()), r = vr(vnew());
    emit(logic_imm(0, kAnd, 0, 0xffffu), nl, n);
    emit(shift_imm(0, 0, 16, true, false), nh, n);
    emit(imad24(0, 0, R(rf(ml)), R(kRZ)), p0, nl, ml);
    emit(shift_imm(0, 0, 16, true, false), t, p0);
    emit(imad24(0, 0, R(rf(mh)), R(0)), m1, nl, mh, t);
    emit(logic_imm(0, kAnd, 0, 0xffffu), u, m1);
    emit(imad24(0, 0, R(rf(ml)), R(0)), m2, nh, ml, u);
    emit(shift_imm(0, 0, 16, true, false), a, m1);
    emit(shift_imm(0, 0, 16, true, false), b, m2);
    emit(imad24(0, 0, R(rf(mh)), R(0)), h, nh, mh, a);
    emit(iadd(0, 0, R(0)), r, h, kZ, b);
    return r;
}

// Division and remainder by a constant (not 0): the magnitude quotient as a multiply-high by a magic number
// (Granlund, Montgomery: Division by Invariant Integers using Multiplication, 1994), signs as op_idiv
bool Isel::op_idiv_const(uint32_t d, Val a, uint32_t dbits, bool sgn, bool mod) {
    const bool dneg = sgn && static_cast<int32_t>(dbits) < 0;
    const uint32_t D = dneg ? 0u - dbits : dbits;
    if (!D) return false;
    a = reg(a, false);
    Val n = a;
    if (sgn) {
        const Val na = vr(vnew());
        n = vr(vnew());
        emit(iadd(0, kRZ, R(rf(a)), false, true), na, kZ, kZ, a);
        emit(iminmax(0, rf(a), R(0), true, true), n, a, na);
    }
    Val q = n;
    if (!(D & (D - 1))) {
        if (D > 1) emit(shift_imm(0, 0, static_cast<uint32_t>(__builtin_ctz(D)), true, false), q = vr(vnew()), n);
    } else {
        const uint32_t l = 32u - static_cast<uint32_t>(__builtin_clz(D - 1)), p = l - 1; // l = ceil(log2 D)
        const uint64_t m = ((uint64_t{1} << (32 + p)) + D - 1) / D;
        if (m >> 32 == 0 && m * D - (uint64_t{1} << (32 + p)) <= (uint64_t{1} << p)) { // q = mulhi(n, m) >> p
            const Val t = mulhi_const(n, static_cast<uint32_t>(m));
            q = vr(vnew());
            emit(shift_imm(0, 0, p, true, false), q, t);
        } else { // 33-bit magic: q = (t + ((n - t) >> 1)) >> (l - 1)
            const uint32_t m2 = static_cast<uint32_t>(((uint64_t{1} << 32) * ((uint64_t{1} << l) - D)) / D + 1);
            const Val t = mulhi_const(n, m2), u = vr(vnew()), v = vr(vnew()), w = vr(vnew());
            emit(iadd(0, 0, R(0), false, true), u, n, kZ, t);
            emit(shift_imm(0, 0, 1, true, false), v, u);
            emit(iadd(0, 0, R(0)), w, v, kZ, t);
            q = vr(vnew());
            emit(shift_imm(0, 0, l - 1, true, false), q, w);
        }
    }
    Val res = q;
    if (mod) {
        const Val pr = vr(vnew()), dv = imm_reg(D);
        res = vr(vnew());
        if (D > 0xffu && D < 0x1000000u) emit(imad24(0, 0, R(rf(dv)), R(kRZ)), pr, q, dv); // q < 2^24
        else op_imul(pr.v, q, dv);
        emit(iadd(0, 0, R(0), false, true), res, n, kZ, pr);
    }
    if (!sgn) {
        mov_to(vr(d), res);
        return true;
    }
    // quotient sign: a ^ D, remainder sign: a
    Val s = res;
    if (!mod && dneg) emit(iadd(0, kRZ, R(0), false, true), s = vr(vnew()), kZ, kZ, res);
    const uint8_t c = cnew();
    emit(discard_dst(cwrite(iset(0, kLt, 0, R(kRZ), true), c)), kZ, a, kZ, kZ, 0);
    mov_to(vr(d), s);
    emitp(iadd(0, kRZ, R(0), false, true), kSetTrue(c), vr(d), kZ, kZ, vr(d));
    return true;
}

// Truncating saturating conversion; NaN gives the hardware's one value (the IR leaves it unspecified)
void Isel::op_f2i(uint32_t d, Val a, bool sgn) {
    a.neg = a.abs = false;
    a = reg(a, false);
    emit(cvt(0, rf(a), sgn ? kS32F32 : kU32F32, kRz), vr(d), a);
}

void Isel::alu(const Inst& in) {
    bool alias = aliases(in);
    if (in.op == Op::kAdd) // a fused multiply's sources are read by the add too
        for (uint8_t c = 0; c < 4; ++c)
            if (const uint32_t f = mad_[cur_ * 4 + c].mul; f != kNoV) {
                Inst t = m_.code[f];
                t.dst = in.dst;
                alias |= aliases(t);
            }
    // neg / abs and saturation apply to float class ops only (Mov / Sel included, compares excluded)
    const OpClass cls = op_info(in.op).cls;
    const bool int_op = cls == OpClass::kI;
    const bool sat = in.dst.sat && !int_op && !(in.op >= Op::kSlt && in.op <= Op::kSgt);
    uint32_t res[4] = {kNoV, kNoV, kNoV, kNoV};
    const uint8_t mask = in.dst.mask;

    if (in.op == Op::kDp2 || in.op == Op::kDp3 || in.op == Op::kDp4) {
        const uint8_t n = in.op == Op::kDp2 ? 2 : in.op == Op::kDp3 ? 3 : 4;
        uint8_t first = 0;
        while (!(mask & (1u << first))) ++first;
        const uint32_t t = popcount4(mask) == 1 ? res_vreg(in, first, alias) : vnew();
        const uint32_t acc = sat ? vnew() : t;
        op_fmul(acc, src(in, 0, 0), src(in, 1, 0), false);
        for (uint8_t k = 1; k < n; ++k) op_fmad(acc, src(in, 0, k), src(in, 1, k), vr(acc), false);
        if (sat) sat_to(t, vr(acc));
        for (uint8_t c = 0; c < 4; ++c)
            if (mask & (1u << c)) res[c] = t;
        for (uint8_t c = 0; c < 4; ++c)
            if (res[c] != kNoV) commit(in, c, res[c]);
        return;
    }

    for (uint8_t c = 0; c < 4; ++c) {
        if (!(mask & (1u << c)) || (mad_skip_[cur_] & (1u << c))) continue;
        cnext_ = 0;
        const uint32_t d = res[c] = res_vreg(in, c, alias);
        const uint8_t ns = op_info(in.op).srcs;
        Val s0 = ns > 0 ? src(in, 0, c) : kZ;
        Val s1 = ns > 1 ? src(in, 1, c) : kZ;
        Val s2 = ns > 2 ? src(in, 2, c) : kZ;
        if (int_op) s0.neg = s0.abs = s1.neg = s1.abs = s2.neg = s2.abs = false;
        // constants only stored (l[] arrays, direct o[] results) come from the block's immediate registers
        const bool stored = (in.dst.file == File::kTemp && in_local(in.dst.index)) ||
                            (in.dst.file == File::kOutput && out_direct_[in.dst.index]);
        // and moves of constants into register temps name the block's register of that constant
        const bool reg_temp = in.dst.file == File::kTemp && !in_local(in.dst.index) && in.dst.rel == kNoRel;
        // (fmods emits code for anything but immediates: only those and plain c[] words are looked at)
        const bool cst = s0.k == kImm || s0.k == kZero || (s0.k == kCb && !s0.neg && !s0.abs);
        if (in.op == Op::kMov && !sat && (stored || reg_temp) && cst) {
            const Val k = fmods(s0);
            if (k.k == kImm || k.k == kZero || (k.k == kCb && reg_temp)) {
                res[c] = (k.k == kCb ? const_reg(k, reg_temp) : imm_reg(k.v, reg_temp)).v;
                continue;
            }
        }
        switch (in.op) {
        case Op::kMov: op_mov(d, s0, sat); break;
        case Op::kSel: {
            s0.neg = s0.abs = false;
            if (s0.k == kImm || s0.k == kZero) {
                op_mov(d, s0.k == kImm ? s1 : s2, sat);
                break;
            }
            s1 = fmods(s1), s2 = fmods(s2);
            const uint8_t cc = cond_ne0(s0);
            const uint32_t t = sat ? vnew() : d;
            mov_to(vr(t), s2);
            const Val v1 = reg(s1, false);
            emitp(mov(0, rf(v1)), kSetTrue(cc), vr(t), v1);
            if (sat) sat_to(d, vr(t));
            break;
        }
        case Op::kAdd: {
            const MadFuse& f = mad_[cur_ * 4 + c];
            if (f.mul == kNoV) {
                op_fadd(d, s0, s1, sat);
                break;
            }
            const Inst& mu = m_.code[f.mul];
            Val a = src(mu, 0, f.lane);
            a.neg = a.neg != (f.slot ? s1 : s0).neg;
            op_fmad(d, a, src(mu, 1, f.lane), f.slot ? s0 : s1, sat);
            break;
        }
        case Op::kMul: op_fmul(d, s0, s1, sat); break;
        case Op::kMad: op_fmad(d, s0, s1, s2, sat); break;
        case Op::kDiv: { // a * rcp(b) (NV50LoweringPreSSA::handleDIV)
            // The reciprocal of a constant folded exactly, as with NIR's lower_fdiv: 255.0 / 255.0 is 1.0. Denormals
            // stay with RCP, which flushes them.
            if (s1.k == kImm && (s1.v & 0x7f800000u)) {
                float c = __builtin_bit_cast(float, s1.v);
                if (s1.abs) c = __builtin_fabsf(c);
                if (s1.neg) c = -c;
                op_fmul(d, s0, imm(f2u(1.0f / c)), sat);
                break;
            }
            const uint32_t r = vnew();
            op_sfu(r, kRcp, s1, false);
            op_fmul(d, vr(r), s0, sat);
            break;
        }
        case Op::kMin: op_fminmax(d, s0, s1, false, sat); break;
        case Op::kMax: op_fminmax(d, s0, s1, true, sat); break;
        case Op::kRcp: op_sfu(d, kRcp, s0, sat); break;
        case Op::kRsq: op_sfu(d, kRsq, s0, sat); break;
        case Op::kSqrt: { // rcp(rsq(x)): exact for 0, inf (handleSQRT)
            const uint32_t r = vnew();
            op_sfu(r, kRsq, s0, false);
            op_sfu(d, kRcp, vr(r), sat);
            break;
        }
        case Op::kExp2: op_pre_sfu(d, kEx2, s0, sat); break;
        case Op::kLog2: op_sfu(d, kLg2, s0, sat); break;
        case Op::kPow: { // ex2(lg2(x) * y): pow(x > 0, 0) = 1 and pow(0, y > 0) = 0 follow (IR: undefined otherwise)
            const uint32_t l = vnew(), mm = vnew();
            op_sfu(l, kLg2, s0, false);
            op_fmul(mm, vr(l), s1, false);
            op_pre_sfu(d, kEx2, vr(mm), sat);
            break;
        }
        case Op::kSin: op_pre_sfu(d, kSin, s0, sat); break;
        case Op::kCos: op_pre_sfu(d, kCos, s0, sat); break;
        case Op::kFloor:
        case Op::kCeil:
        case Op::kTrunc:
        case Op::kRound: {
            const Rnd r = in.op == Op::kFloor ? kRmi : in.op == Op::kCeil ? kRpi : in.op == Op::kTrunc ? kRzi : kRni;
            bool n = s0.neg, ab = s0.abs; // cvt applies abs, then neg (envydis g80.c notes)
            if (s0.k != kVReg) s0 = reg(fmods(s0), false), n = ab = false;
            s0.neg = s0.abs = false;
            const uint32_t t = sat ? vnew() : d;
            emit(cvt(0, rf(s0), kF32F32, r, n, ab), vr(t), s0);
            if (sat) sat_to(d, vr(t));
            break;
        }
        case Op::kFract: { // x - floor(x) (the IR does not clamp below 1)
            const Val x = reg(fmods(s0), false);
            const uint32_t fl = vnew(), t = sat ? vnew() : d;
            emit(cvt(0, rf(x), kF32F32, kRmi), vr(fl), x);
            emit(fadd(0, rf(x), R(0), false, true), vr(t), x, kZ, vr(fl));
            if (sat) sat_to(d, vr(t));
            break;
        }
        case Op::kSign: { // (x < 0) - (x > 0) as integers, then to float; NaN -> 0
            const Val x = reg(fmods(s0), false);
            const uint32_t gt = vnew(), lt = vnew(), di = vnew();
            emit(fset(0, kGt, rf(x), R(kRZ), FMods{}), vr(gt), x);
            emit(fset(0, kLt, rf(x), R(kRZ), FMods{}), vr(lt), x);
            emit(iadd(0, 0, R(0), false, true), vr(di), vr(lt), kZ, vr(gt));
            const uint32_t t = sat ? vnew() : d;
            emit(cvt(0, 0, kF32S32, kRn), vr(t), vr(di));
            if (sat) sat_to(d, vr(t));
            break;
        }
        case Op::kDdx:
        case Op::kDdy: {
            const Val a = reg(fmods(s0), false);
            const uint32_t t = sat ? vnew() : d;
            const bool x = in.op == Op::kDdx;
            emit(quadop(0, rf(a), rf(a), x ? 0x99 : 0xa5, x ? 4 : 5), vr(t), a, kZ, a);
            if (sat) sat_to(d, vr(t));
            break;
        }
        case Op::kSlt: op_fset(d, kLt, s0, s1); break;
        case Op::kSle: op_fset(d, kLe, s0, s1); break;
        case Op::kSeq: op_fset(d, kEq, s0, s1); break;
        case Op::kSne: op_fset(d, kNeu, s0, s1); break; // unordered: NaN != x
        case Op::kSge: op_fset(d, kGe, s0, s1); break;
        case Op::kSgt: op_fset(d, kGt, s0, s1); break;
        case Op::kILt: op_iset(vr(d), kLt, s0, s1, true); break;
        case Op::kIGe: op_iset(vr(d), kGe, s0, s1, true); break;
        case Op::kIEq: op_iset(vr(d), kEq, s0, s1, false); break;
        case Op::kINe: op_iset(vr(d), kNe, s0, s1, false); break;
        case Op::kULt: op_iset(vr(d), kLt, s0, s1, false); break;
        case Op::kUGe: op_iset(vr(d), kGe, s0, s1, false); break;
        case Op::kIAdd: op_iadd(d, s0, s1, false); break;
        case Op::kISub: op_iadd(d, s0, s1, true); break;
        case Op::kINeg: op_iadd(d, kZ, s0, true); break;
        case Op::kIMul: op_imul(d, s0, s1); break;
        case Op::kIAbs: {
            const Val a = reg(s0, false), na = vr(vnew());
            emit(iadd(0, kRZ, R(rf(a)), false, true), na, kZ, kZ, a);
            emit(iminmax(0, rf(a), R(0), true, true), vr(d), a, na);
            break;
        }
        case Op::kIMin: op_bin(d, s0, s1, true, [](uint8_t a, Opnd b) { return iminmax(0, a, b, false, true); }); break;
        case Op::kIMax: op_bin(d, s0, s1, true, [](uint8_t a, Opnd b) { return iminmax(0, a, b, true, true); }); break;
        case Op::kUMin: op_bin(d, s0, s1, true, [](uint8_t a, Opnd b) { return iminmax(0, a, b, false, false); }); break;
        case Op::kUMax: op_bin(d, s0, s1, true, [](uint8_t a, Opnd b) { return iminmax(0, a, b, true, false); }); break;
        case Op::kIDiv:
        case Op::kUDiv:
        case Op::kIMod:
        case Op::kUMod: {
            const bool sg = in.op == Op::kIDiv || in.op == Op::kIMod, md = in.op == Op::kIMod || in.op == Op::kUMod;
            if (s1.k != kImm || !op_idiv_const(d, s0, s1.v, sg, md)) op_idiv(d, s0, s1, sg, md);
            break;
        }
        case Op::kShl:
        case Op::kIShr:
        case Op::kUShr: { // count & 31 made explicit
            const bool right = in.op != Op::kShl, sgn = in.op == Op::kIShr;
            const Val a = reg(s0, false);
            if (s1.k == kImm || s1.k == kZero) {
                emit(shift_imm(0, rf(a), s1.v & 31, right, sgn), vr(d), a);
                break;
            }
            const Val n = reg(s1, false), m = vr(vnew());
            emit(logic_imm(0, kAnd, rf(n), 31), m, n);
            emit(shift(0, rf(a), 0, right, sgn), vr(d), a, m);
            break;
        }
        case Op::kAnd: op_logic(d, kAnd, s0, s1); break;
        case Op::kOr: op_logic(d, kOr, s0, s1); break;
        case Op::kXor: op_logic(d, kXor, s0, s1); break;
        case Op::kNot: {
            const Val a = reg(s0, false);
            emit(inot(0, rf(a)), vr(d), a, a);
            break;
        }
        case Op::kI2F:
        case Op::kU2F: {
            const Val a = reg(s0, false);
            const uint32_t t = sat ? vnew() : d;
            emit(cvt(0, rf(a), in.op == Op::kI2F ? kF32S32 : kF32U32, kRn), vr(t), a);
            if (sat) sat_to(d, vr(t));
            break;
        }
        case Op::kF2I: op_f2i(d, s0, true); break;
        case Op::kF2U: op_f2i(d, s0, false); break;
        default: fail("internal: unhandled ALU op"); break;
        }
        if (res[c] == d) note_range(in.op, d, s0, s1);
    }
    for (uint8_t c = 0; c < 4; ++c)
        if (res[c] != kNoV) commit(in, c, res[c]);
}

// Range of an integer result from those of its operands (int64 bounds: no overflow in between)
void Isel::note_range(Op op, uint32_t d, const Val& s0, const Val& s1) {
    const Range a = range_of(s0), b = range_of(s1);
    Range r;
    switch (op) {
    case Op::kIMax: r = {a.lo > b.lo ? a.lo : b.lo, a.hi > b.hi ? a.hi : b.hi}; break;
    case Op::kIMin: r = {a.lo < b.lo ? a.lo : b.lo, a.hi < b.hi ? a.hi : b.hi}; break;
    case Op::kUMin: // unsigned: at most a non-negative bound
        if (b.lo == b.hi && b.lo >= 0) r = {0, b.hi};
        else if (a.lo == a.hi && a.lo >= 0) r = {0, a.hi};
        break;
    case Op::kAnd:
        if (b.lo == b.hi && b.lo >= 0) r = {0, b.hi};
        else if (a.lo == a.hi && a.lo >= 0) r = {0, a.hi};
        break;
    case Op::kIAdd: r = {a.lo + b.lo, a.hi + b.hi}; break;
    default: return;
    }
    if (r.lo < INT32_MIN || r.hi > INT32_MAX) return;
    if (d >= range_.size() && !range_.resize(d + 1)) return;
    r.at = L_.code.size();
    range_[d] = r;
}

// Texture lookups: arguments x, y, z, layer, reference, bias / lod (texture.rst) in one register tuple that
// also receives the results; the TIC / TSC entry selects the dimensionality and the depth compare
void Isel::tex(const Inst& in) {
    if (in.op == Op::kTg4 || in.op == Op::kLodq) {
        fail("texture gather and lod query not implemented");
        return;
    }
    cnext_ = 0;
    const TexInfo t = tex_info(in.target);
    const uint8_t unit = hw_unit(in.unit);
    const uint8_t tsc = unit < 16 ? unit : 0; // bindings 16 up: fetch TIC, TSC 0
    const bool sat = in.dst.sat && in.op != Op::kTxs; // as the IR interpreter: float_result()
    const uint8_t mask = in.dst.mask;
    const bool alias = aliases(in);
    uint32_t res[4] = {kNoV, kNoV, kNoV, kNoV};

    // Results packed in mask order; the TIC swizzle also applies to depth compare results (Mesa nv50_tex.c)
    auto finish = [&](auto comp, uint8_t hwmask) {
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(mask & (1u << c))) continue;
            uint8_t k = 0;
            for (uint8_t j = 0; j < c; ++j) k += (hwmask >> j) & 1;
            const Val v = comp(k);
            const uint32_t d = res[c] = res_vreg(in, c, alias);
            if (sat && v.k == kVReg) sat_to(d, v);
            else mov_to(vr(d), v);
        }
        for (uint8_t c = 0; c < 4; ++c)
            if (res[c] != kNoV) commit(in, c, res[c]);
    };
    // Argument tuple sized for arguments and results
    auto tuple = [&](const Val* v, unsigned n, unsigned nres) -> uint32_t {
        const unsigned sz = n > nres ? n : nres;
        const uint32_t tv = L_.vreg(static_cast<uint8_t>(sz ? sz : 1));
        for (unsigned k = 0; k < n; ++k) {
            mov_to(vr(tv, static_cast<uint8_t>(k)), v[k]);
            if (k) L_.code.back().partial = true;
        }
        return tv;
    };
    auto texinst = [&](Insn bits, uint32_t tv, Pred p = Pred{}, bool offs = true) -> LInst& {
        if (unit >= 16) bits = g80::with_tic(bits, static_cast<uint8_t>(kG80FetchTic + unit - 16));
        LInst& i = emit(with_pred(offs ? g80::tex_offsets(bits, in.offset) : bits, p), vr(tv), kZ, kZ, kZ, 1);
        i.partial = true; // arguments in, results out of the same tuple
        return i;
    };

    // Multisampled units: the shape words of the unit in c[0] (g80_cg.h)
    auto ms_word = [&](uint32_t k) { return reg(cbv(0, 0x20 + 16u * unit + 4 * k), false); };
    auto shift_reg = [&](const Val& a, const Val& n, bool right) {
        const Val ra = reg(a, false), d = vr(vnew());
        emit(shift(0, rf(ra), 0, right, false), d, ra, n);
        return d;
    };

    if (in.op == Op::kTxs) {
        Val lod = src(in, 0, 0);
        lod.neg = lod.abs = false;
        const uint8_t n = popcount4(mask);
        const uint32_t tv = tuple(&lod, 1, n);
        texinst(g80::tex(0, kTexSize, tsc, 1, mask, false), tv);
        if (!is_ms(in.target)) {
            finish([&](uint8_t k) { return vr(tv, k); }, mask);
            return;
        }
        // the TIC holds the sample image: width >> sx, height >> sy (Mesa NV50LoweringPreSSA::handleTXQ)
        Val r[4];
        for (uint8_t c = 0, k = 0; c < 4; ++c) {
            if (!(mask >> c & 1)) continue;
            r[k] = vr(tv, k);
            if (c < 2) r[k] = shift_reg(r[k], ms_word(c), true);
            ++k;
        }
        finish([&](uint8_t k) { return r[k]; }, mask);
        return;
    }

    Val crd[3] = {}, layer = kZ, dc = kZ;
    for (uint8_t k = 0; k < t.nc; ++k) crd[k] = src(in, 0, k);
    if (t.array) layer = src(in, 0, t.nc);
    if (t.shadow && in.op != Op::kTxf) dc = src(in, 0, static_cast<uint8_t>(t.nc + t.array));
    const uint8_t hwmask = mask;
    const uint8_t nres = popcount4(hwmask);

    if (in.op == Op::kTxf) { // integer x, y, z, layer, lod
        Val a[5];
        unsigned n = 0;
        for (uint8_t k = 0; k < t.nc; ++k) a[n] = crd[k], a[n].neg = a[n].abs = false, ++n;
        if (is_ms(in.target)) {
            // sample s of texel (x, y) is texel ((x << sx) + dx, (y << sy) + dy) with Mesa nv50's sample table
            // (nv50_tex.c msaa_sample_xy_offsets): dx = (s & 1 | (s >> 1) & 2) & ((1 << sx) - 1),
            // dy = (s >> 1) & ((1 << sy) - 1); the lod is 0
            Val sm = src(in, 1, 0);
            sm.neg = sm.abs = false;
            const Val s = reg(sm, false), s1 = vr(vnew()), lo = vr(vnew()), hi = vr(vnew()), dxr = vr(vnew());
            const uint32_t dx = vnew(), dy = vnew(), x = vnew(), y = vnew();
            emit(shift_imm(0, rf(s), 1, true, false), s1, s);
            op_logic(lo.v, kAnd, s, imm(1));
            op_logic(hi.v, kAnd, s1, imm(2));
            op_logic(dxr.v, kOr, lo, hi);
            op_logic(dx, kAnd, dxr, ms_word(2));
            op_logic(dy, kAnd, s1, ms_word(3));
            op_iadd(x, shift_reg(a[0], ms_word(0), false), vr(dx), false);
            op_iadd(y, shift_reg(a[1], ms_word(1), false), vr(dy), false);
            a[0] = vr(x), a[1] = vr(y);
        }
        if (t.array) a[n] = layer, a[n].neg = a[n].abs = false, ++n;
        a[n] = is_ms(in.target) ? kZ : src(in, 1, 0), a[n].neg = a[n].abs = false, ++n;
        const uint32_t tv = tuple(a, n, nres);
        texinst(g80::tex(0, kTexFetch, tsc, n, hwmask, false), tv);
        finish([&](uint8_t k) { return vr(tv, k); }, hwmask);
        return;
    }

    // Implicit derivatives in divergent flow: the coordinates are set up with every quad lane running, so lanes
    // that skip the branch still hold the values computed before it
    const bool quad = fp_ && !cf_.empty() &&
                      (in.op == Op::kTex || in.op == Op::kTxp || (in.op == Op::kTxb && src(in, 1, 0).k != kVReg));
    if (quad) L_.put(g80::flow(kQuadOn, false)), quad_on_ = true;
    // Projection divides the coordinates and the reference by s0.w
    if (in.op == Op::kTxp) {
        const uint32_t rq = vnew();
        op_sfu(rq, kRcp, src(in, 0, 3), false);
        for (uint8_t k = 0; k < t.nc; ++k) {
            const uint32_t v = vnew();
            op_fmul(v, crd[k], vr(rq), false);
            crd[k] = vr(v);
        }
        if (t.shadow && t.nc + t.array != 3) { // a reference in .w is not projected
            const uint32_t v = vnew();
            op_fmul(v, dc, vr(rq), false);
            dc = vr(v);
        }
    }
    // Array layer: u32 rounded to nearest, at most 511 (NV50LoweringPreSSA::handleTEX)
    auto to_layer = [&](const Val& f) -> Val {
        const Val lf = reg(fmods(f), false), li = vr(vnew()), lim = vr(vnew()), l = vr(vnew());
        emit(cvt(0, rf(lf), kU32F32, kRn), li, lf);
        emit(mov_imm(0, 511), lim);
        emit(iminmax(0, 0, R(0), false, false), l, li, lim);
        return l;
    };
    if (t.array && (in.op != Op::kTxd || !fp_)) layer = to_layer(layer);
    auto normalize = [&](Val* c3) { // cube coordinates divided by the major axis magnitude
        Val ab[3];
        for (uint8_t k = 0; k < 3; ++k) {
            c3[k] = reg(fmods(c3[k]), false);
            ab[k] = c3[k], ab[k].abs = true;
        }
        const uint32_t mx = vnew(), mx2 = vnew(), rc = vnew();
        op_fminmax(mx, ab[0], ab[1], true, false);
        op_fminmax(mx2, ab[2], vr(mx), true, false);
        op_sfu(rc, kRcp, vr(mx2), false);
        for (uint8_t k = 0; k < 3; ++k) {
            const uint32_t v = vnew();
            op_fmul(v, c3[k], vr(rc), false);
            c3[k] = vr(v);
        }
    };

    // Vertex stage gradients: no quads, so an explicit lod from the gradients in texels of level 0 (GL 4.6 equations
    // 8.4 to 8.6 with the scale factor from the longer gradient); cube maps scale by the face coordinate derivative
    Val vs_lod = kZ;
    if (in.op == Op::kTxd && !fp_) {
        Val sz[3];
        if (in.target == TexTarget::kRect || in.target == TexTarget::kShadowRect) {
            for (uint8_t k = 0; k < t.nc; ++k) sz[k] = imm(f2u(1.0f));
        } else {
            const uint8_t dims = t.cube ? 2 : t.nc, m = static_cast<uint8_t>((1u << dims) - 1);
            const Val z = kZ;
            const uint32_t tv = tuple(&z, 1, dims);
            texinst(g80::tex(0, kTexSize, tsc, 1, m, false), tv, Pred{}, false);
            for (uint8_t k = 0; k < t.nc; ++k) {
                const uint32_t f = vnew();
                emit(cvt(0, 0, kF32S32, kRn), vr(f), vr(tv, k < dims ? k : 0));
                sz[k] = vr(f);
            }
        }
        if (t.cube) { // 0.5 * size / |major axis|
            Val ab[3];
            for (uint8_t k = 0; k < 3; ++k) ab[k] = reg(fmods(crd[k]), false), ab[k].abs = true;
            const uint32_t mx = vnew(), mx2 = vnew(), rc = vnew(), hs = vnew();
            op_fminmax(mx, ab[0], ab[1], true, false);
            op_fminmax(mx2, ab[2], vr(mx), true, false);
            op_sfu(rc, kRcp, vr(mx2), false);
            op_fmul(hs, vr(rc), imm(f2u(0.5f)), false);
            const uint32_t v = vnew();
            op_fmul(v, sz[0], vr(hs), false);
            for (uint8_t k = 0; k < 3; ++k) sz[k] = vr(v);
        }
        uint32_t rho[2];
        for (uint8_t g = 0; g < 2; ++g) {
            rho[g] = vnew();
            for (uint8_t k = 0; k < t.nc; ++k) {
                const uint32_t d = vnew();
                op_fmul(d, src(in, static_cast<uint8_t>(1 + g), k), sz[k], false);
                if (k) op_fmad(rho[g], vr(d), vr(d), vr(rho[g]), false);
                else op_fmul(rho[g], vr(d), vr(d), false);
            }
        }
        const uint32_t r2 = vnew(), r2f = vnew(), lg = vnew(), lod = vnew();
        op_fminmax(r2, vr(rho[0]), vr(rho[1]), true, false);
        op_fminmax(r2f, vr(r2), imm(f2u(0x1p-60f)), true, false);
        op_sfu(lg, kLg2, vr(r2f), false);
        op_fmul(lod, vr(lg), imm(f2u(0.5f)), false);
        vs_lod = vr(lod);
    }

    if (in.op == Op::kTxd && fp_) { // per lane sampling of an explicit derivative quad (NV50LoweringPreSSA::handleTXD)
        static constexpr uint8_t kQ[4][2] = {
            {quadop_ops(kQopMov2, kQopAdd, kQopMov2, kQopAdd), quadop_ops(kQopMov2, kQopMov2, kQopAdd, kQopAdd)},
            {quadop_ops(kQopSubr, kQopMov2, kQopSubr, kQopMov2), quadop_ops(kQopMov2, kQopMov2, kQopAdd, kQopAdd)},
            {quadop_ops(kQopMov2, kQopAdd, kQopMov2, kQopAdd), quadop_ops(kQopSubr, kQopSubr, kQopMov2, kQopMov2)},
            {quadop_ops(kQopSubr, kQopMov2, kQopSubr, kQopMov2), quadop_ops(kQopSubr, kQopSubr, kQopMov2, kQopMov2)},
        };
        Val c0[3], ddx[3], ddy[3];
        for (uint8_t k = 0; k < t.nc; ++k)
            c0[k] = reg(fmods(crd[k]), false), ddx[k] = reg(fmods(src(in, 1, k)), false), ddy[k] = reg(fmods(src(in, 2, k)), false);
        if (t.shadow) dc = reg(fmods(dc), false);
        layer = reg(fmods(layer), false);
        uint32_t out[4];
        for (uint8_t k = 0; k < nres; ++k) out[k] = vnew();
        for (uint8_t l = 0; l < 4; ++l) {
            L_.put(g80::flow(kQuadOn, false)), quad_on_ = true;
            Val cl[3];
            for (uint8_t k = 0; k < t.nc; ++k) {
                cl[k] = vr(vnew());
                emit(quadop(0, rf(c0[k]), kRZ, 0x00, l), cl[k], c0[k]);
            }
            for (uint8_t k = 0; k < t.nc; ++k) emit(quadop(0, rf(ddx[k]), 0, kQ[l][0], l), cl[k], ddx[k], kZ, cl[k]);
            for (uint8_t k = 0; k < t.nc; ++k) emit(quadop(0, rf(ddy[k]), 0, kQ[l][1], l), cl[k], ddy[k], kZ, cl[k]);
            if (t.cube) normalize(cl);
            Val a[5];
            unsigned n = 0;
            for (uint8_t k = 0; k < t.nc; ++k) a[n++] = cl[k];
            if (t.array) { // float layer broadcast, converted per lane
                const Val lv = vr(vnew());
                emit(quadop(0, rf(layer), kRZ, 0x00, l), lv, layer);
                a[n++] = to_layer(lv);
            }
            if (t.shadow) {
                const Val rv = vr(vnew());
                emit(quadop(0, rf(dc), kRZ, 0x00, l), rv, dc);
                a[n++] = rv;
            }
            const uint32_t tv = tuple(a, n, nres);
            texinst(g80::tex(0, kTexAuto, tsc, n, hwmask, t.cube, true), tv);
            quadpop();
            for (uint8_t k = 0; k < nres; ++k) {
                LInst& mv = emit(mov(0, 0, static_cast<uint8_t>(1u << l)), vr(out[k]), vr(tv, k));
                mv.partial = l != 0;
            }
        }
        finish([&](uint8_t k) { return vr(out[k]); }, hwmask);
        return;
    }

    if (t.cube) normalize(crd);
    Val a[5];
    unsigned n = 0;
    for (uint8_t k = 0; k < t.nc; ++k) a[n++] = fmods(crd[k]);
    if (t.array) a[n++] = layer;
    if (t.shadow) a[n++] = fmods(dc);
    TexKind kind = kTexAuto;
    Val lb = kZ;
    const bool cs_lod0 = cs_ && in.op == Op::kTex; // no implicit derivatives in compute (nir lower_invalid_implicit_lod)
    if (in.op == Op::kTxb || in.op == Op::kTxl || vs_lod.k == kVReg || cs_lod0) {
        kind = in.op == Op::kTxb ? kTexBias : kTexLod;
        lb = vs_lod.k == kVReg ? vs_lod : cs_lod0 ? imm(0) : fmods(src(in, 1, 0));
        a[n++] = lb;
    }
    const Insn ti = g80::tex(0, kind, tsc, n, hwmask, t.cube);
    if (kind == kTexAuto || lb.k != kVReg) { // uniform bias / lod
        const uint32_t tv = tuple(a, n, nres);
        texinst(ti, tv);
        if (quad) quadpop();
        finish([&](uint8_t k) { return vr(tv, k); }, hwmask);
        return;
    }
    if (kind == kTexLod) { // diverge on quad lanes with equal lod (NV50LoweringPreSSA::handleTXL)
        const uint32_t tv = tuple(a, n, nres);
        const uint32_t l_tex = L_.label(), l_join = L_.label();
        L_.put(g80::flow(kJoinAt, false), Kind::kJoinAt, l_join);
        for (uint8_t l = 0; l < 4; ++l) {
            const uint8_t c = cnew();
            emit(discard_dst(cwrite(quadop(0, 0, 0, quadop_ops(kQopSubr, kQopSubr, kQopSubr, kQopSubr), l), c)), kZ, lb, kZ, lb);
            L_.put(with_pred(g80::flow(kBra, true), Pred{kEq, c}), Kind::kBra, l_tex);
        }
        L_.place(l_tex);
        texinst(ti, tv);
        L_.place(l_join);
        L_.put(set_join(nop()));
        finish([&](uint8_t k) { return vr(tv, k); }, hwmask);
        return;
    }
    // Bias: group lanes by the highest quad lane with an equal bias, one predicated lookup per group with all
    // coordinates present for the derivatives (NV50LoweringPreSSA::handleTXB)
    const Val g = vr(vnew());
    Val lane[4] = {kZ, kZ, kZ, kZ};
    for (uint8_t l = 1; l < 4; ++l) {
        lane[l] = vr(vnew());
        emit(mov_imm(0, l), lane[l]);
    }
    emit(mov(0, kRZ), g);
    for (uint8_t l = 1; l < 4; ++l) {
        const uint8_t c = cnew();
        emit(discard_dst(cwrite(quadop(0, 0, 0, quadop_ops(kQopSubr, kQopSubr, kQopSubr, kQopSubr), l), c)), kZ, lb, kZ, lb);
        emitp(mov(0, 0), Pred{kEq, c}, g, lane[l]).partial = true;
    }
    uint32_t out[4];
    for (uint8_t k = 0; k < nres; ++k) {
        out[k] = vnew();
        emit(mov(0, kRZ), vr(out[k]));
    }
    for (uint8_t l = 0; l < 4; ++l) {
        const uint32_t tv = tuple(a, n, nres);
        const uint8_t c = cnew();
        emit(discard_dst(cwrite(iset(0, kEq, 0, R(rf(lane[l])), false), c)), kZ, g, lane[l]);
        texinst(ti, tv, kSetTrue(c));
        for (uint8_t k = 0; k < nres; ++k) emitp(mov(0, 0), kSetTrue(c), vr(out[k]), vr(tv, k));
    }
    finish([&](uint8_t k) { return vr(out[k]); }, hwmask);
}

// $r0 = x | y << 16 | z << 26; s[] u16: 0x8 nctaid.x, 0xc ctaid.x, 0xe ctaid.y (Mesa nv50_ir_lowering_nv50 handleRDSV)
void Isel::cs_entry() {
    const uint32_t tid = vnew();
    emit(mov(0, 0), vr(tid), vr(L_.fixed(0))); // first instruction: nothing else may take $r0 before
    const uint32_t* size = m_.local_size;
    uint32_t lid[3] = {kNoV, kNoV, kNoV}, grp[3] = {kNoV, kNoV, kNoV};
    auto local = [&](uint8_t c) {
        if (lid[c] != kNoV) return vr(lid[c]);
        const Val t = vr(lid[c] = vnew());
        if (size[c] == 1) {
            emit(mov_imm(0, 0), t);
        } else if (c == 0) {
            emit(logic_imm(0, kAnd, 0, 0xffff), t, vr(tid));
        } else if (c == 1) {
            const Val h = vr(vnew());
            emit(shift_imm(0, 0, 16, true, false), h, vr(tid));
            emit(logic_imm(0, kAnd, 0, 0x3ff), t, h);
        } else {
            emit(shift_imm(0, 0, 26, true, false), t, vr(tid));
        }
        return t;
    };
    auto group = [&](uint8_t c) {
        if (grp[c] != kNoV) return vr(grp[c]);
        const Val t = vr(grp[c] = vnew());
        if (c == 2) {
            emit(ld_s(0, 0x18, 0), t);
        } else {
            const Val id = vr(vnew()), base = vr(vnew());
            emit(ld_s_u16(0, 0xc + 2u * c), id);
            emit(ld_s(0, 0x10 + 4u * c, 0), base);
            emit(iadd(0, 0, R(0)), t, id, kZ, base);
        }
        return t;
    };
    for (uint32_t i = 0; i < m_.inputs.size() && !err_; ++i) {
        const Sem sem = m_.inputs[i].sem;
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(in_read_[i] & (1u << c))) continue;
            if (c == 3 || (sem == Sem::kLocalIndex && c)) {
                fail("compute input component out of range");
                return;
            }
            const uint32_t v = inv_[i * 4 + c] = vnew();
            switch (sem) {
            case Sem::kLocalId: emit(mov(0, 0), vr(v), local(c)); break;
            case Sem::kGroupId: emit(mov(0, 0), vr(v), group(c)); break;
            case Sem::kNumGroups: emit(ld_c(0, 0, 4u + c), vr(v)); break;
            case Sem::kGlobalId:
                if (size[c] == 1) {
                    emit(mov(0, 0), vr(v), group(c));
                } else {
                    const uint32_t t = vnew();
                    op_imul(t, group(c), imm(size[c]));
                    emit(iadd(0, 0, R(0)), vr(v), vr(t), kZ, local(c));
                }
                break;
            case Sem::kLocalIndex: { // x + (y + z * size.y) * size.x
                const Val yz = vr(vnew()), sx = vr(vnew()), sy = vr(vnew());
                emit(mov_imm(0, size[1]), sy);
                emit(imad24(0, 0, R(0), R(0)), yz, local(2), sy, local(1));
                emit(mov_imm(0, size[0]), sx);
                emit(imad24(0, 0, R(0), R(0)), vr(v), yz, sx, local(0));
                break;
            }
            default: fail("unsupported compute input semantic"); return;
            }
        }
    }
    if (p_.vram_shared) { // (ctaid.y * nctaid.x + ctaid.x) * vram_shared
        const Val nx = vr(vnew()), cx = vr(vnew()), cy = vr(vnew()), lin = vr(vnew());
        emit(ld_s_u16(0, 0x8), nx);
        emit(ld_s_u16(0, 0xc), cx);
        emit(ld_s_u16(0, 0xe), cy);
        emit(imad24(0, 0, R(0), R(0)), lin, cy, nx, cx);
        op_imul(sh_base_ = vnew(), lin, imm(p_.vram_shared));
    }
}

// Graphics storage buffer loads: dword s0.x / 4 + c is texel s0.x / 4 + c of the R32UI buffer TIC at slot
// kG80SbufTic + unit; fetches past the texel count read 0 (verified on the G86)
void Isel::ldg_tic(const Inst& in) {
    const bool alias = aliases(in);
    const Val a = reg(src(in, 0, 0), false), q = vr(vnew());
    emit(shift_imm(0, rf(a), 2, true, false), q, a);
    uint32_t res[4] = {kNoV, kNoV, kNoV, kNoV};
    for (uint8_t c = 0; c < 4 && !err_; ++c) {
        if (!(in.dst.mask & (1u << c))) continue;
        Val qc = q;
        if (c) {
            qc = vr(vnew());
            emit(iadd_imm(0, 0, c), qc, q);
        }
        const uint32_t tv = L_.vreg(2); // x, lod 0; the texel returns in .x
        mov_to(vr(tv, 0), qc);
        mov_to(vr(tv, 1), kZ);
        L_.code.back().partial = true;
        const Insn bits = g80::with_tic(g80::tex(0, kTexFetch, 0, 2, 1, false), static_cast<uint8_t>(kG80SbufTic + in.unit));
        emit(bits, vr(tv), kZ, kZ, kZ, 1).partial = true;
        res[c] = res_vreg(in, c, alias);
        mov_to(vr(res[c]), vr(tv, 0));
    }
    for (uint8_t c = 0; c < 4; ++c)
        if (res[c] != kNoV) commit(in, c, res[c]);
}

// Pending global stores are flushed by loads from other addresses (Mesa nv50 handleMEMBAR)
void Isel::gflush() {
    p_.flush_slot = true;
    for (uint32_t i = 0; i < kG80FlushBytes / 0x100; ++i) {
        const Val a = vr(vnew()), d = vr(vnew());
        emit(mov_imm(0, i * 0x100), a);
        emit(ld_g(0, kG80FlushSlot, 0), d, a);
    }
}

// Storage buffer and shared memory dwords: s0.x byte address, component c at dword s0.x / 4 + c, accesses
// outside the bound range read 0 and are dropped (the dword index avoids address wrap around)
void Isel::mem(const Inst& in) {
    if (in.op == Op::kLdImg || in.op == Op::kStImg || in.op == Op::kAtomImg) return image(in);
    if (!cs_) return ldg_tic(in);
    const bool g = in.op == Op::kLdG || in.op == Op::kStG || in.op == Op::kAtomG;
    const bool st = in.op == Op::kStG || in.op == Op::kStS, atom = in.op == Op::kAtomG || in.op == Op::kAtomS;
    const bool vram = !g && p_.vram_shared;
    const uint8_t slot = static_cast<uint8_t>(g ? in.unit : kG80SharedSlot);
    const bool alias = aliases(in);
    Val lim;
    if (g) {
        lim = cbv(0, 0x20 + 4u * in.unit);
    } else {
        lim = vr(vnew());
        emit(mov_imm(0, m_.shared_bytes / 4), lim);
    }
    // sources first: relative temp array reads take $a1
    Val v[4] = {kZ, kZ, kZ, kZ};
    for (uint8_t c = 0; c < 4; ++c) {
        if (!(st || (atom && !c)) || !(in.dst.mask & (1u << c))) continue;
        v[c] = data_reg(src(in, 1, c));
    }
    const Val cmp = atom && in.atom == AtomOp::kCmpXchg ? data_reg(src(in, 2, 0)) : kZ;
    const Val a = reg(src(in, 0, 0), false), q = vr(vnew());
    emit(shift_imm(0, rf(a), 2, true, false), q, a);
    if (!g && !vram) emit(shl_a(kA1, rf(a), 0), kZ, a, kZ, kZ, 0);
    uint32_t res[4] = {kNoV, kNoV, kNoV, kNoV};
    for (uint8_t c = 0; c < 4 && !err_; ++c) {
        if (atom && c) { // the old value goes to .x only
            if (in.dst.mask & (1u << c)) emit(mov_imm(0, 0), vr(res[c] = res_vreg(in, c, alias)));
            continue;
        }
        if (!(in.dst.mask & (1u << c)) && !atom) continue;
        Val qc = q;
        if (c) {
            qc = vr(vnew());
            emit(iadd_imm(0, 0, c), qc, q);
        }
        Val addr;
        if (g || vram) {
            addr = vr(vnew());
            emit(shift_imm(0, 0, 2, false, false), addr, qc);
            if (vram) emit(iadd(0, 0, R(0)), addr, addr, kZ, vr(sh_base_));
        }
        const uint8_t cc = cnew();
        emit(discard_dst(cwrite(iset(0, kLt, 0, ob(lim), false), cc)), kZ, qc, lim, kZ, 0);
        const Pred p = kSetTrue(cc);
        if (st) {
            if (g || vram) emit(with_pred(st_g(slot, 0, rf(v[c])), p), v[c], addr, kZ, kZ, 0);
            else emit(with_pred(st_s(kG80SharedBase + 4u * c, rf(v[c]), kA1), p), kZ, kZ, kZ, v[c], 0);
            continue;
        }
        const Val d = vr(in.dst.mask & 1 || !atom ? res[c] = res_vreg(in, c, alias) : vnew()); // atomics run without .x too
        emit(mov(0, kRZ), d);
        if (!atom) {
            if (g || vram) emitp(ld_g(0, slot, 0), p, d, addr);
            else emitp(ld_s(0, kG80SharedBase + 4u * c, kA1), p, d);
            continue;
        }
        AtomSub op = kAtomAdd;
        bool sgn = false;
        switch (in.atom) {
        case AtomOp::kAdd: op = kAtomAdd; break;
        case AtomOp::kIMin: op = kAtomMin, sgn = true; break;
        case AtomOp::kIMax: op = kAtomMax, sgn = true; break;
        case AtomOp::kUMin: op = kAtomMin; break;
        case AtomOp::kUMax: op = kAtomMax; break;
        case AtomOp::kAnd: op = kAtomAnd; break;
        case AtomOp::kOr: op = kAtomOr; break;
        case AtomOp::kXor: op = kAtomXor; break;
        case AtomOp::kXchg: op = kAtomExch; break;
        case AtomOp::kCmpXchg: op = kAtomCas; break;
        }
        // cas: B compared, C stored (Mesa NV50LoweringPreSSA::handleSharedATOM)
        if (op == kAtomCas) emitp(atom_g(0, slot, 0, rf(cmp), op, sgn, rf(v[0])), p, d, addr, cmp, v[0]);
        else emitp(atom_g(0, slot, 0, rf(v[0]), op, sgn), p, d, addr, v[0]);
    }
    for (uint8_t c = 0; c < 4; ++c)
        if (res[c] != kNoV) commit(in, c, res[c]);
}

// Memory component m of a texel in raw words as a float / integer result (Mesa NV50LoweringPreSSA::handleSULDP)
Val Isel::img_unpack(const G80ImgFmt& f, const Val* raw, uint8_t m) {
    uint32_t o = 0;
    for (uint8_t i = 0; i < m; ++i) o += f.bits[i];
    const uint32_t b = f.bits[m], sh = o % 32;
    const Val w = raw[o / 32];
    if (b == 32) return w;
    const Val e = vr(vnew());
    if (f.kind == kImgFloat && b == 16) {
        emit(cvt(0, 0, kF32F16, kRn), e, w).slot[1].half = sh ? 2 : 1;
        return e;
    }
    if (f.kind == kImgSint || f.kind == kImgSnorm) { // sign extended field
        const Val t = vr(vnew());
        emit(shift_imm(0, 0, 32 - sh - b, false, false), t, w);
        emit(shift_imm(0, 0, 32 - b, true, true), e, t);
    } else {
        const Val t = sh ? vr(vnew()) : w;
        if (sh) emit(shift_imm(0, 0, sh, true, false), t, w);
        if (sh + b < 32) emit(logic_imm(0, kAnd, 0, (1u << b) - 1), e, t);
        else emit(mov(0, 0), e, t);
    }
    const Val r = vr(vnew());
    switch (f.kind) {
    case kImgUnorm: {
        const Val t = vr(vnew());
        emit(cvt(0, 0, kF32U32, kRn), t, e);
        op_fmul(r.v, t, imm(f2u(1.0f / static_cast<float>((1u << b) - 1))), false);
        return r;
    }
    case kImgSnorm: {
        const Val t = vr(vnew()), s = vr(vnew());
        emit(cvt(0, 0, kF32S32, kRn), t, e);
        op_fmul(s.v, t, imm(f2u(1.0f / static_cast<float>((1u << (b - 1)) - 1))), false);
        op_fminmax(r.v, s, imm(f2u(-1.0f)), true, false);
        return r;
    }
    case kImgFloat: { // unsigned 11 / 10-bit floats: exponent and mantissa moved to the f16 position
        emit(shift_imm(0, 0, 15 - b, false, false), r, e);
        const Val x = vr(vnew());
        emit(cvt(0, 0, kF32F16, kRn), x, r).slot[1].half = 1;
        return x;
    }
    default: return e;
    }
}

// sRGB transfer function (decode: encoded unorm to linear, encode: linear clamped to [0, 1] to encoded), pow via lg2 / ex2
Val Isel::srgb_conv(Val v, bool encode) {
    const Val x = vr(vnew()), lo = vr(vnew()), l = vr(vnew()), mm = vr(vnew()), e = vr(vnew()), gt = vr(vnew()), r = vr(vnew());
    if (encode) sat_to(x.v, reg(v, false));
    else mov_to(x, reg(v, false));
    op_fmul(lo.v, x, imm(f2u(encode ? 12.92f : 1.0f / 12.92f)), false);
    if (encode) {
        op_sfu(l.v, kLg2, x, false);
        op_fmul(mm.v, l, imm(f2u(1.0f / 2.4f)), false);
    } else {
        const Val t = vr(vnew());
        op_fmad(t.v, x, imm(f2u(1.0f / 1.055f)), imm(f2u(0.055f / 1.055f)), false);
        op_sfu(l.v, kLg2, t, false);
        op_fmul(mm.v, l, imm(f2u(2.4f)), false);
    }
    op_pre_sfu(e.v, kEx2, mm, false);
    Val hi = e;
    if (encode) {
        hi = vr(vnew());
        op_fmad(hi.v, e, imm(f2u(1.055f)), imm(f2u(-0.055f)), false);
    }
    op_fset(gt.v, kGt, x, imm(f2u(encode ? 0.0031308f : 0.04045f)));
    mov_to(r, lo);
    const uint8_t cc = cond_ne0(gt);
    emitp(mov(0, 0), kSetTrue(cc), r, hi);
    return r;
}

// Value v converted to memory component m of a texel, in the low bits of a register
Val Isel::img_pack(const G80ImgFmt& f, Val v, uint8_t m) {
    const uint32_t b = f.bits[m], mask = b < 32 ? (1u << b) - 1 : ~0u;
    v = reg(v, false);
    if (b == 32) return v;
    const Val r = vr(vnew());
    switch (f.kind) {
    case kImgUnorm: {
        const uint32_t s = vnew(), t = vnew();
        sat_to(s, v);
        op_fmul(t, vr(s), imm(f2u(static_cast<float>(mask))), false);
        emit(cvt(0, 0, kU32F32, kRn), r, vr(t));
        return r;
    }
    case kImgSnorm: {
        const uint32_t lo = vnew(), c = vnew(), t = vnew();
        const Val q = vr(vnew());
        op_fminmax(lo, v, imm(f2u(-1.0f)), true, false);
        op_fminmax(c, vr(lo), imm(f2u(1.0f)), false, false);
        op_fmul(t, vr(c), imm(f2u(static_cast<float>(mask >> 1))), false);
        emit(cvt(0, 0, kS32F32, kRn), q, vr(t));
        emit(logic_imm(0, kAnd, 0, mask), r, q);
        return r;
    }
    case kImgFloat: {
        const Val h = vr(vnew());
        emit(cvt(0, 0, kF16F32, kRn), h, v).slot[0].half = 1;
        if (b == 16) {
            emit(logic_imm(0, kAnd, 0, 0xffff), r, h);
            return r;
        }
        // no sign bit: negative values store 0, NaN stays NaN (fmax with 0 would drop it)
        const Val mag = vr(vnew()), sgn = vr(vnew()), sh = vr(vnew()), nan = vr(vnew()), inf = vr(vnew()), keep = vr(vnew()), t = vr(vnew());
        emit(logic_imm(0, kAnd, 0, 0x7fff), mag, h);
        emit(shift_imm(0, 0, 16, false, false), sh, h);
        emit(shift_imm(0, 0, 31, true, true), sgn, sh);
        emit(mov_imm(0, 0x7c00), inf);
        emit(iset(0, kGt, 0, R(0), false), nan, mag, inf);
        emit(logic(0, kOr, 0, R(0), true), keep, sgn, nan);
        emit(logic(0, kAnd, 0, R(0)), t, mag, keep);
        emit(shift_imm(0, 0, 15 - b, true, false), r, t);
        return r;
    }
    default: emit(logic_imm(0, kAnd, 0, mask), r, v); return r;
    }
}

// Image k is g[img_slot[k]], pitch-linear with its layout in c[0] (g80_cg.h); conversions per the bound format
void Isel::image(const Inst& in) {
    const G80ImgFmt& f = o_.image_fmt[in.unit];
    const uint8_t k = static_cast<uint8_t>(__builtin_popcount(p_.img_units & ((1u << in.unit) - 1)));
    const uint8_t slot = p_.img_slot[k];
    const uint32_t ib = kG80ImgInfo + kG80ImgInfoStride * k;
    const bool st = in.op == Op::kStImg, atom = in.op == Op::kAtomImg, alias = aliases(in);
    uint32_t bits = 0;
    uint8_t nc = 0;
    while (nc < 4 && f.bits[nc]) bits += f.bits[nc++];
    const uint32_t bpp = bits / 8, words = bpp < 4 ? 1 : bpp / 4;
    const GSize sz = bpp == 1 ? kGU8 : bpp == 2 ? kGU16 : kGB32;
    auto mem_comp = [&](uint8_t c) -> uint8_t { return f.bgra && c != 3 ? static_cast<uint8_t>(2 - c) : c; };
    // sources first: relative temp array reads take $a1
    Val v[4] = {kZ, kZ, kZ, kZ};
    Val cmp = kZ;
    if (st)
        for (uint8_t c = 0; c < 4; ++c) v[c] = reg(src(in, 1, c), false);
    if (atom) {
        v[0] = data_reg(src(in, 1, 0));
        if (in.atom == AtomOp::kCmpXchg) cmp = data_reg(src(in, 2, 0));
    }
    const Val x = reg(src(in, 0, 0), false);
    Val y = kZ, z = kZ;
    switch (in.target) { // as sw_compute texel()
    case TexTarget::k1D: case TexTarget::kBuffer: break;
    case TexTarget::k1DArray: z = reg(src(in, 0, 1), false); break;
    case TexTarget::k2D: case TexTarget::kRect: y = reg(src(in, 0, 1), false); break;
    default: y = reg(src(in, 0, 1), false), z = reg(src(in, 0, 2), false); break;
    }
    // out of bounds: x >= width | y >= height | z >= layers (unsigned)
    const Val oob = vr(vnew());
    emit(iset(0, kGe, 0, ob(cbv(0, ib + 0xc)), false), oob, x, cbv(0, ib + 0xc));
    const Val* cz[2] = {&y, &z};
    for (uint32_t i = 0; i < 2; ++i) {
        if (cz[i]->k != kVReg) continue;
        const Val t = vr(vnew());
        emit(iset(0, kGe, 0, ob(cbv(0, ib + 0x10 + 4 * i)), false), t, *cz[i], cbv(0, ib + 0x10 + 4 * i));
        emit(logic(0, kOr, 0, R(0)), oob, oob, t);
    }
    // byte address: offset + z * slice + y * pitch + x * bpp (pitch < 2^24)
    const Val a = vr(vnew());
    emit(shift_imm(0, 0, static_cast<uint32_t>(__builtin_ctz(bpp)), false, false), a, x);
    emit(iadd(0, 0, ob(cbv(0, ib))), a, a, kZ, cbv(0, ib));
    if (y.k == kVReg) emit(imad24(0, 0, ob(cbv(0, ib + 4)), R(0)), a, y, cbv(0, ib + 4), a);
    if (z.k == kVReg) {
        const uint32_t t = vnew();
        op_imul(t, z, cbv(0, ib + 8));
        emit(iadd(0, 0, R(0)), a, a, kZ, vr(t));
    }
    Val aw[4] = {a, kZ, kZ, kZ};
    for (uint32_t w = 1; w < words; ++w) {
        aw[w] = vr(vnew());
        emit(iadd_imm(0, 0, 4 * w), aw[w], a);
    }
    if (st) { // pack into words, then the predicated stores
        Val pw[4] = {kZ, kZ, kZ, kZ};
        for (uint8_t m = 0, o = 0; m < nc; o += f.bits[m++]) {
            const uint8_t c = mem_comp(m);
            const Val fld = img_pack(f, f.srgb && c != 3 ? srgb_conv(v[c], true) : v[c], m);
            Val& w = pw[o / 32];
            Val t = fld;
            if (o % 32) {
                t = vr(vnew());
                emit(shift_imm(0, 0, o % 32, false, false), t, fld);
            }
            if (w.k != kVReg) {
                w = t;
            } else {
                const Val u = vr(vnew());
                emit(logic(0, kOr, 0, R(0)), u, w, t);
                w = u;
            }
        }
        for (uint32_t w = 0; w < words; ++w) pw[w] = data_reg(pw[w]);
        const uint8_t cc = cnew();
        emit(discard_dst(cwrite(iset(0, kEq, 0, R(kRZ), false), cc)), kZ, oob);
        for (uint32_t w = 0; w < words; ++w) emit(with_pred(st_g(slot, 0, rf(pw[w]), sz), kSetTrue(cc)), pw[w], aw[w]);
        return;
    }
    const uint8_t cc = cnew();
    emit(discard_dst(cwrite(iset(0, kEq, 0, R(kRZ), false), cc)), kZ, oob);
    const Pred p = kSetTrue(cc);
    if (atom) {
        uint32_t res[4] = {kNoV, kNoV, kNoV, kNoV};
        for (uint8_t c = 0; c < 4; ++c) {
            if (c) {
                if (in.dst.mask & (1u << c)) emit(mov_imm(0, 0), vr(res[c] = res_vreg(in, c, alias)));
                continue;
            }
            const Val d = vr(in.dst.mask & 1 ? res[c] = res_vreg(in, c, alias) : vnew()); // runs without .x too
            emit(mov(0, kRZ), d);
            AtomSub op = kAtomAdd;
            bool sgn = false;
            switch (in.atom) {
            case AtomOp::kAdd: op = kAtomAdd; break;
            case AtomOp::kIMin: op = kAtomMin, sgn = true; break;
            case AtomOp::kIMax: op = kAtomMax, sgn = true; break;
            case AtomOp::kUMin: op = kAtomMin; break;
            case AtomOp::kUMax: op = kAtomMax; break;
            case AtomOp::kAnd: op = kAtomAnd; break;
            case AtomOp::kOr: op = kAtomOr; break;
            case AtomOp::kXor: op = kAtomXor; break;
            case AtomOp::kXchg: op = kAtomExch; break;
            case AtomOp::kCmpXchg: op = kAtomCas; break;
            }
            if (op == kAtomCas) emitp(atom_g(0, slot, 0, rf(cmp), op, sgn, rf(v[0])), p, d, a, cmp, v[0]);
            else emitp(atom_g(0, slot, 0, rf(v[0]), op, sgn), p, d, a, v[0]);
        }
        for (uint8_t c = 0; c < 4; ++c)
            if (res[c] != kNoV) commit(in, c, res[c]);
        return;
    }
    Val raw[4] = {kZ, kZ, kZ, kZ};
    for (uint32_t w = 0; w < words; ++w) {
        raw[w] = vr(vnew());
        emit(mov(0, kRZ), raw[w]);
        emitp(ld_g(0, slot, 0, sz), p, raw[w], aw[w]);
    }
    // missing components 0, alpha 1 (0 out of bounds, as sw_compute)
    const bool flt = f.kind == kImgUnorm || f.kind == kImgSnorm || f.kind == kImgFloat;
    uint32_t res[4] = {kNoV, kNoV, kNoV, kNoV};
    for (uint8_t c = 0; c < 4; ++c) {
        if (!(in.dst.mask & (1u << c))) continue;
        const uint8_t m = mem_comp(c);
        const Val d = vr(res[c] = res_vreg(in, c, alias));
        if (m < nc) {
            const Val u = img_unpack(f, raw, m);
            emit(mov(0, 0), d, f.srgb && c != 3 ? srgb_conv(u, false) : u);
        } else if (c != 3) {
            emit(mov_imm(0, 0), d);
        } else {
            const Val inb = vr(vnew());
            emit(iset(0, kEq, 0, R(kRZ), false), inb, oob);
            emit(logic_imm(0, kAnd, 0, flt ? f2u(1.0f) : 1u), d, inb);
        }
    }
    for (uint8_t c = 0; c < 4; ++c)
        if (res[c] != kNoV) commit(in, c, res[c]);
}

void Isel::flow(const Inst& in, size_t idx) {
    cnext_ = 0;
    if (in.op != Op::kKill && in.op != Op::kRet) unrename(idx);
    imm_scan();
    switch (in.op) {
    case Op::kIf: { // [joinat end]; bra (x == 0) else
        // "if (x) break / continue" and its else form: one predicated brk / bra (Mesa nv50: (lg $c0) break)
        const auto op_at = [&](size_t k) { return idx + k < m_.code.size() ? m_.code[idx + k].op : Op::kNop; };
        const bool inv = op_at(1) == Op::kElse;
        const Op jump = op_at(inv ? 2 : 1);
        if ((jump == Op::kBreak || jump == Op::kCont) && op_at(inv ? 3 : 2) == Op::kEndIf) {
            for (size_t k = cf_.size(); k-- > 0;)
                if (cf_[k].op == Op::kLoop) {
                    const uint8_t cc = cond_ne0(src(in, 0, 0));
                    const Pred p = inv ? kSetFalse(cc) : kSetTrue(cc);
                    if (jump == Op::kBreak) L_.put(with_pred(g80::flow(kBrk, true), p), Kind::kBrk, cf_[k].l_end);
                    else L_.put(with_pred(g80::flow(kBra, true), p), Kind::kBra, cf_[k].l_head);
                    skip_ = inv ? 3 : 2;
                    return;
                }
        }
        Cf c{Op::kIf, join_[idx] != 0, false, L_.label(), L_.label(), 0};
        const uint8_t cc = cond_ne0(src(in, 0, 0));
        if (c.join) L_.put(g80::flow(kJoinAt, false), Kind::kJoinAt, c.l_end);
        L_.put(with_pred(g80::flow(kBra, true), kSetFalse(cc)), Kind::kBra, c.l_else);
        cf_.push(c);
        imm_flow(in.op);
        break;
    }
    case Op::kElse: {
        Cf& c = cf_.back();
        c.has_else = true;
        L_.put(g80::flow(kBra, true), Kind::kBra, c.l_end);
        L_.place(c.l_else);
        imm_flow(in.op);
        break;
    }
    case Op::kEndIf: {
        const Cf c = cf_.back();
        cf_.pop();
        if (!c.has_else) L_.place(c.l_else);
        L_.place(c.l_end);
        bool outer = true;
        for (const Cf& o : cf_) outer &= o.op != Op::kIf;
        if (outer && !quad_keep_.empty()) {
            LInst& x = L_.code.back();
            x.imp_off = static_cast<uint32_t>(L_.imp.size()), x.imp_n = static_cast<uint32_t>(quad_keep_.size());
            for (const uint32_t v : quad_keep_) L_.imp.push(v);
            quad_keep_.clear();
        }
        if (c.join) L_.put(set_join(nop()));
        imm_flow(in.op);
        break;
    }
    case Op::kLoop: { // prebreak end; head: (nv50_ir_from_nir visit(nir_loop)), continue is a branch to head
        Cf c{Op::kLoop, false, false, 0, L_.label(), L_.label()};
        L_.put(g80::flow(kPreBrk, false), Kind::kPreBrk, c.l_end);
        L_.place(c.l_head);
        cf_.push(c);
        imm_flow(in.op);
        break;
    }
    case Op::kEndLoop: {
        const Cf c = cf_.back();
        cf_.pop();
        L_.put(g80::flow(kBra, true), Kind::kBra, c.l_head);
        L_.place(c.l_end);
        imm_flow(in.op);
        break;
    }
    case Op::kBreak:
    case Op::kCont:
        for (size_t k = cf_.size(); k-- > 0;)
            if (cf_[k].op == Op::kLoop) {
                if (in.op == Op::kBreak) L_.put(g80::flow(kBrk, true), Kind::kBrk, cf_[k].l_end);
                else L_.put(g80::flow(kBra, true), Kind::kBra, cf_[k].l_head);
                break;
            }
        break;
    case Op::kKill: {
        // discard ends the invocation (fs-discard-exit-2 loops forever in a discarded lane otherwise); exit takes
        // every active lane whatever its predicate, so a conditional one branches around it
        const bool cond = in.src[0].file != File::kNone;
        uint32_t l_skip = 0;
        if (cond) {
            const uint8_t cc = cond_ne0(src(in, 0, 0));
            l_skip = L_.label();
            L_.put(with_pred(g80::flow(kBra, true), kSetFalse(cc)), Kind::kBra, l_skip);
        }
        L_.put(g80::flow(kDiscard, true));
        L_.put(set_exit(nop()), Kind::kExit);
        if (cond) L_.place(l_skip);
        break;
    }
    case Op::kRet: exit_seq(); break;
    case Op::kEmit: // GP_VERTEX_OUTPUT_COUNT 1 at the least: max_vertices 0 drops every vertex here
        if (!m_.gs_max_vertices) break;
        store_outputs();
        L_.put(gp_emit());
        break;
    case Op::kEndPrim: L_.put(gp_restart()); break;
    case Op::kBarrier:
        if (p_.gmem_mask || p_.img_units || p_.vram_shared) gflush();
        L_.put(bar_sync());
        break;
    case Op::kMemBar:
        if (p_.gmem_mask || p_.img_units || p_.vram_shared) gflush();
        break;
    default: break;
    }
}

const char* Isel::run() {
    fp_ = m_.stage == Stage::kFragment, gp_ = m_.stage == Stage::kGeometry;
    cs_ = m_.stage == Stage::kCompute;
    if (!prepass()) return err_;
    if (!fp_ && !cs_) { // result slots: position 0..3, then the written components of the other outputs
        uint32_t slot = 0;
        for (uint32_t pass = 0; pass < 2; ++pass)
            for (uint32_t o = 0; o < m_.outputs.size(); ++o) {
                const Io& io = m_.outputs[o];
                if ((io.sem == Sem::kPosition) != (pass == 0)) continue;
                if (io.sem == Sem::kPosition && (io.index || slot)) return fail("more than one position output"), err_;
                uint8_t wr = out_wr_[o];
                if (io.sem == Sem::kPointSize || io.sem == Sem::kFog || io.sem == Sem::kPrimitiveId || io.sem == Sem::kLayer ||
                    io.sem == Sem::kViewport)
                    wr &= 1;
                switch (io.sem) {
                case Sem::kPosition: wr = 0xf; break;
                case Sem::kPointSize: p_.point_size = wr != 0; break;
                case Sem::kClipDist:
                    if (io.index >= 2) return fail("clip distance index >= 2"), err_;
                    p_.clip_mask |= static_cast<uint8_t>((wr & 0xf) << (4 * io.index));
                    break;
                case Sem::kCullDist:
                    if (io.index >= 2) return fail("cull distance index >= 2"), err_;
                    p_.cull_mask |= static_cast<uint8_t>((wr & 0xf) << (4 * io.index));
                    break;
                case Sem::kGeneric:
                case Sem::kColor:
                case Sem::kBackColor:
                case Sem::kTexCoord:
                case Sem::kFog:
                case Sem::kPrimitiveId:
                case Sem::kLayer:
                case Sem::kViewport: break;
                default: return fail("unsupported vertex output semantic"), err_;
                }
                out_wr_[o] &= wr;
                out_slot_[o] = slot, out_mask_[o] = wr;
                slot += popcount4(wr);
            }
        if (slot > 0x80) return fail("vertex outputs exceed the o[] space"), err_;
        for (uint32_t o = 0; o < m_.outputs.size(); ++o) {
            G80Io g;
            g.slot = static_cast<uint8_t>(out_slot_[o]), g.mask = out_mask_[o], g.ir_index = o;
            p_.outputs.push(g);
        }
        p_.result_count = slot ? slot : 1;
        if (gp_) {
            p_.gp_prim = m_.gs_out == gpu::shader::GsPrim::kPoints ? 1 : m_.gs_out == gpu::shader::GsPrim::kLines ? 2 : 3;
            p_.gp_vertices = m_.gs_max_vertices ? m_.gs_max_vertices : 1;
        }
    }
    entry();
    for (uint32_t o = 0; o < m_.outputs.size() && !err_; ++o) // zero start for outputs not written up front
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(out_init_[o] & out_wr_[o] & (1u << c))) continue;
            if (!out_direct_[o]) emit(mov(0, kRZ), vr(outv_[o * 4 + c]));
            else if (out_mask_[o] & (1u << c)) emit(st_o(out_comp_slot(o, c), kRZ), kZ);
        }
    for (size_t i = 0; i < m_.code.size() && !err_; ++i) {
        const Inst& in = m_.code[i];
        const OpClass cls = op_info(in.op).cls;
        cur_ = i;
        if (cls == OpClass::kCtl) flow(in, i), i += skip_, skip_ = 0;
        else if (cls == OpClass::kTex) tex(in);
        else if (cls == OpClass::kMem) mem(in);
        else alu(in);
    }
    if (!err_) exit_seq();
    p_.early_depth = fp_ && m_.early_depth && !p_.kills && !p_.writes_depth;
    if (!err_ && (L_.failed() || cf_.failed() || quad_keep_.failed() || p_.inputs.failed() || p_.outputs.failed())) err_ = "out of memory";
    return err_;
}

} // namespace

const char* select(const Module& m, const G80Options& o, Lir& L, G80Program& p) {
    Isel s(m, o, L, p);
    return s.run();
}

} // namespace fb::nvt::cg
