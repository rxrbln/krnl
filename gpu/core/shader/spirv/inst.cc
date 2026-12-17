// SPIR-V frontend: IR emission helpers, arithmetic, composites and memory access
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/spirv/front.h"

namespace gpu::shader::spv {
namespace {

uint32_t hash4(const uint32_t* l, uint32_t n) {
    uint32_t h = 0x9e3779b9u;
    for (uint32_t i = 0; i < n; ++i) h = (h ^ l[i]) * 0x85ebca6bu, h ^= h >> 13;
    return h;
}

bool same_reg(const Src& a, const Src& b) {
    return a.file == b.file && a.index == b.index && a.buf == b.buf && a.rel == b.rel &&
           (a.rel == kNoRel || a.rel_comp == b.rel_comp) && !a.neg && !a.abs && !b.neg && !b.abs;
}

bool is_pow2(uint32_t v) { return v && !(v & (v - 1)); }

// v must be a power of two; bit tests instead of a loop (clang turns that into a ctlz libcall on some targets)
uint32_t log2u(uint32_t v) {
    return uint32_t{(v & 0xaaaaaaaau) != 0} | uint32_t{(v & 0xccccccccu) != 0} << 1 | uint32_t{(v & 0xf0f0f0f0u) != 0} << 2 |
           uint32_t{(v & 0xff00ff00u) != 0} << 3 | uint32_t{(v & 0xffff0000u) != 0} << 4;
}

} // namespace

bool has_result(uint16_t op) {
    switch (op) {
    case OpUndef: case OpExtInst: case OpFunctionCall: case OpVariable: case OpLoad: case OpAccessChain:
    case OpInBoundsAccessChain: case OpVectorExtractDynamic: case OpVectorInsertDynamic: case OpVectorShuffle:
    case OpCompositeConstruct: case OpCompositeExtract: case OpCompositeInsert: case OpCopyObject: case OpTranspose:
    case OpSampledImage: case OpImageFetch: case OpImage: case OpImageQuerySizeLod: case OpImageQuerySize:
    case OpImageQueryLevels: case OpImageQuerySamples: case OpImageGather: case OpImageDrefGather: case OpImageQueryLod: case OpBitcast: case OpCopyLogical: case OpSelect: case OpIAddCarry: case OpISubBorrow:
    case OpUMulExtended: case OpSMulExtended: case OpArrayLength: case OpImageRead: case OpImageTexelPointer:
        return true;
    default: break;
    }
    return (op >= OpImageSampleImplicitLod && op <= OpImageSampleProjDrefExplicitLod) ||
           (op >= OpAtomicLoad && op <= OpAtomicXor && op != OpAtomicStore) ||
           (op >= OpConvertFToU && op <= OpQuantizeToF16) || (op >= OpSNegate && op <= OpDot) ||
           (op >= OpAny && op <= OpIsInf) || (op >= OpLogicalEqual && op <= OpFUnordGreaterThanEqual && op != OpSelect) ||
           (op >= OpShiftRightLogical && op <= OpBitCount) || (op >= OpDPdx && op <= OpFwidthCoarse);
}

uint32_t Front::temp(uint32_t n, uint8_t var_class) {
    const uint32_t t = m_.temps;
    if (!n || n > kMaxTempsPre || t > kMaxTempsPre - n) {
        fail("too many temporaries");
        return 0;
    }
    m_.temps += n;
    if (!tcls_.resize(m_.temps)) {
        fail("out of memory");
        return 0;
    }
    for (uint32_t i = 0; i < n; ++i) tcls_[t + i] = var_class;
    return t;
}

Inst& Front::emit(Op op, const Dst& d, const Src& a, const Src& b, const Src& c) {
    Inst in;
    in.op = op, in.dst = d, in.src[0] = a, in.src[1] = b, in.src[2] = c;
    if (out_->size() >= kMaxCodePre || !out_->push(in)) {
        fail("shader too large");
        return sink_ = in;
    }
    return out_->back();
}

Src Front::op1(Op op, uint8_t n, const Src& a) {
    const uint32_t t = temp();
    emit(op, rdst(t, mask_n(n)), a);
    return rsrc(t);
}

Src Front::op2(Op op, uint8_t n, const Src& a, const Src& b) {
    const uint32_t t = temp();
    emit(op, rdst(t, mask_n(n)), a, b);
    return rsrc(t);
}

Src Front::op3(Op op, uint8_t n, const Src& a, const Src& b, const Src& c) {
    const uint32_t t = temp();
    emit(op, rdst(t, mask_n(n)), a, b, c);
    return rsrc(t);
}

uint32_t Front::imm_lookup(const uint32_t* l, bool scalar) {
    Vec<uint32_t>& tab = scalar ? shash_ : ihash_;
    uint32_t& cnt = scalar ? shash_n_ : ihash_n_;
    const uint32_t nl = scalar ? 1 : 4;
    auto match = [&](uint32_t e) {
        if (scalar) return m_.imm[(e >> 2) * 4 + (e & 3)] == l[0];
        for (uint32_t i = 0; i < 4; ++i)
            if (m_.imm[e * 4 + i] != l[i]) return false;
        return true;
    };
    if ((cnt + 1) * 2 > tab.size()) {
        Vec<uint32_t> old;
        old = static_cast<Vec<uint32_t>&&>(tab);
        if (!tab.resize(old.size() ? old.size() * 2 : 64)) {
            fail("out of memory");
            return 0;
        }
        for (uint32_t& e : tab) e = 0;
        for (uint32_t e : old) {
            if (!e) continue;
            const uint32_t key = scalar ? m_.imm[((e - 1) >> 2) * 4 + ((e - 1) & 3)] : 0;
            uint32_t h = scalar ? hash4(&key, 1) : hash4(&m_.imm[(e - 1) * 4], 4);
            while (tab[h & (tab.size() - 1)]) ++h;
            tab[h & (tab.size() - 1)] = e;
        }
    }
    uint32_t h = hash4(l, nl);
    for (;; ++h) {
        uint32_t& e = tab[h & (tab.size() - 1)];
        if (!e) break;
        if (match(e - 1)) return e - 1;
    }
    // Insert a new entry.
    uint32_t entry;
    if (scalar) {
        if (pack_imm_ == kNo || pack_lanes_ == 4) {
            const uint32_t v[4] = {l[0], l[0], l[0], l[0]};
            if (!m_.imm.append(v, 4)) {
                fail("out of memory");
                return 0;
            }
            pack_imm_ = static_cast<uint32_t>(m_.imm.size() / 4 - 1), pack_lanes_ = 0;
        }
        m_.imm[pack_imm_ * 4 + pack_lanes_] = l[0];
        entry = pack_imm_ << 2 | pack_lanes_++;
    } else {
        if (!m_.imm.append(l, 4)) {
            fail("out of memory");
            return 0;
        }
        entry = static_cast<uint32_t>(m_.imm.size() / 4 - 1);
    }
    if (m_.imm.size() > kMaxPool * 4) fail("too many immediates");
    tab[h & (tab.size() - 1)] = entry + 1;
    ++cnt;
    return entry;
}

Src Front::imm_s(uint32_t bits) {
    const uint32_t e = imm_lookup(&bits, true);
    return msrc(e >> 2, swz_rep(static_cast<uint8_t>(e & 3)));
}

Src Front::imm_f(float f) { return imm_s(f2u(f)); }

Src Front::imm4(uint32_t x, uint32_t y, uint32_t z, uint32_t w) {
    if (x == y && y == z && z == w) return imm_s(x);
    const uint32_t l[4] = {x, y, z, w};
    return msrc(imm_lookup(l, false));
}

Src Front::imm4f(float x, float y, float z, float w) { return imm4(f2u(x), f2u(y), f2u(z), f2u(w)); }

uint32_t Front::srcs_alloc(uint32_t n) {
    const size_t base = srcs_.size();
    if (n == kNo || base + n > kMaxPool * 4 || !srcs_.resize(base + n)) {
        fail("value pool limit");
        return 0;
    }
    return static_cast<uint32_t>(base);
}

void Front::set_val(uint32_t rid, uint32_t type, uint32_t base) {
    Id& x = id(rid);
    if (!ok()) return;
    x.kind = kIdVal, x.type = type, x.a = base;
}

void Front::set_src(uint32_t rid, uint32_t type, const Src& s) {
    const uint32_t b = srcs_alloc(1);
    if (!ok()) return;
    srcs_[b] = s;
    set_val(rid, type, b);
}

uint32_t Front::val_temps(uint32_t rid, uint32_t type, uint32_t n, uint8_t var_class) {
    const uint32_t t = temp(n, var_class), b = srcs_alloc(n);
    if (!ok()) return 0;
    for (uint32_t i = 0; i < n; ++i) srcs_[b + i] = rsrc(t + i);
    set_val(rid, type, b);
    return t;
}

Src Front::vsrc(uint32_t vid, uint32_t slot) {
    const Id& x = id(vid);
    if (!ok()) return {};
    if (x.kind == kIdVal) {
        if (size_t{x.a} + slot >= srcs_.size()) {
            fail("internal: value slot");
            return {};
        }
        return srcs_[x.a + slot];
    }
    if (x.kind == kIdConst) {
        const uint32_t* l = cslot(vid, slot);
        const uint32_t v[4] = {l[0], l[1], l[2], l[3]};
        if (slot_comps(x.type, slot) == 1) return imm_s(v[0]);
        return imm4(v[0], v[1], v[2], v[3]);
    }
    fail(x.local && x.kind == kIdNone ? "use of undefined value" : "operand is not a value", vid);
    return {};
}

Src Front::gather(const Src* s, const uint8_t* c, uint8_t n) {
    bool same = true;
    for (uint8_t i = 1; i < n; ++i) same &= same_reg(s[0], s[i]);
    uint8_t lane[4];
    for (uint8_t i = 0; i < 4; ++i) {
        const uint8_t k = i < n ? i : static_cast<uint8_t>(n - 1);
        lane[i] = swz_comp(s[k].swizzle, c[k]);
    }
    if (same && !s[0].neg && !s[0].abs) {
        Src r = s[0];
        r.swizzle = swz(lane[0], lane[1], lane[2], lane[3]);
        return r;
    }
    const uint32_t t = temp();
    uint8_t done = 0;
    for (uint8_t i = 0; i < n; ++i) {
        if (done & (1u << i)) continue;
        uint8_t m = 0, sw[4] = {0, 0, 0, 0};
        for (uint8_t k = i; k < n; ++k)
            if (!(done & (1u << k)) && same_reg(s[i], s[k])) m |= static_cast<uint8_t>(1u << k), sw[k] = lane[k];
        done |= m;
        Src src = s[i];
        src.swizzle = swz(sw[0], sw[1], sw[2], sw[3]);
        emit(Op::kMov, rdst(t, m), src);
    }
    return rsrc(t);
}

Src Front::to_temp(const Src& s, uint8_t n) {
    if (s.file == File::kTemp && s.rel == kNoRel && !s.neg && !s.abs) return s;
    return op1(Op::kMov, n, s);
}

void Front::copy_slots(uint32_t dst_temp, uint32_t vid, uint32_t type, uint32_t nslots, uint32_t first) {
    for (uint32_t s = 0; s < nslots && ok(); ++s) emit(Op::kMov, rdst(dst_temp + s, slot_mask(type, first + s)), vsrc(vid, first + s));
}

Src Front::sel_comp(const Src& v, const Src& idx, uint8_t n) {
    // Pick v[idx] (scalar) with a select chain; out of range picks .x.
    const Src eq = op2(Op::kIEq, 4, comp(idx, 0), imm4(0, 1, 2, 3));
    Src r = comp(v, 0);
    for (uint8_t c = 1; c < n; ++c) r = op3(Op::kSel, 1, comp(eq, c), comp(v, c), r);
    return n == 1 ? to_temp(r, 1) : r;
}

Src Front::bool_or(const Src& a, const Src& b) { return op2(Op::kOr, 1, a, b); }

bool Front::emit_block(const Block& b) {
    const uint32_t end = b.merge ? b.merge : b.term;
    for (uint32_t off = b.body; off < end;) {
        const In in = fetch(off);
        cur_ = off;
        if (!in.wc) return fail("bad instruction length");
        work_ += in.wc;
        if (work_ > work_max_) return fail("shader too complex (inlining budget)");
        if (in.op != OpLine && in.op != OpNoLine && in.op != OpNop && !emit_inst(in)) return false;
        off += in.wc;
    }
    return ok();
}

bool Front::emit_inst(const In& in) {
    const uint16_t op = in.op;
    if (has_result(op)) {
        if (in.wc < 3) return fail("short instruction", op);
        const Id& x = id(in[2]);
        if (!ok() || !x.local || x.kind != kIdNone) return fail("bad result id", in[2]);
        if (op != OpVariable && op != OpUndef && !ty(in[1])) return false;
    }
    // graphics stages with image slots address storage images as compute does
    const bool img_path = m_.stage == Stage::kCompute || opt_.gfx_images;
    auto storage = [&](uint32_t x) { // input attachments stay on the texture path
        if (m_.stage == Stage::kCompute) return true;
        const Id& ii = id(x);
        const Type* it = ok() && ii.kind == kIdRes ? ty(res_[ii.a].itype) : nullptr;
        return it && it->kind == kTImage && it->sampled == 2 && it->dim != DimSubpassData;
    };
    if (img_path && (op == OpImageRead || op == OpImageWrite) && in.wc >= 4 && storage(op == OpImageWrite ? in[1] : in[3]))
        return image_cs(in);
    if (img_path && op == OpImageQuerySize && in.wc >= 4) {
        const Id& ii = id(in[3]);
        const Type* it = ok() && ii.kind == kIdRes ? ty(res_[ii.a].itype) : nullptr;
        if (it && it->kind == kTImage && it->sampled == 2) return image_size_cs(in);
    }
    switch (op) {
    case OpUndef: return define_const(in);
    case OpVariable: return define_var(in, true);
    case OpLoad:
        if (in.wc < 4) return fail("short instruction", op);
        return load(in[2], in[1], in[3]);
    case OpStore:
        if (in.wc < 3) return fail("short instruction", op);
        return store(in[1], in[2]);
    case OpCopyMemory: {
        if (in.wc < 3) return fail("short instruction", op);
        const Id& t = id(in[1]);
        const Id& s = id(in[2]);
        if (!ok() || t.kind != kIdPtr || s.kind != kIdPtr) return fail("bad OpCopyMemory");
        const uint32_t ty_id = ptrs_[s.a].type;
        ids_[0] = Id{};
        ids_[0].local = 1;
        if (!load(0, ty_id, in[2]) || !store(in[1], 0)) return false;
        ids_[0] = Id{};
        return true;
    }
    case OpAccessChain:
    case OpInBoundsAccessChain:
        return access_chain(in);
    case OpCopyObject:
    case OpCopyLogical: {
        if (in.wc < 4) return fail("short instruction", op);
        const Id src = id(in[3]);
        if (!ok() || src.kind == kIdNone || src.kind == kIdType || src.kind == kIdLabel || src.kind == kIdFunc) return fail("bad copy operand");
        Id& x = ids_[in[2]];
        x.kind = src.kind, x.a = src.a, x.type = in[1];
        return true;
    }
    case OpVectorExtractDynamic: case OpVectorInsertDynamic: case OpVectorShuffle: case OpCompositeConstruct:
    case OpCompositeExtract: case OpCompositeInsert:
        return composite(in);
    case OpTranspose: case OpMatrixTimesScalar: case OpVectorTimesMatrix: case OpMatrixTimesVector:
    case OpMatrixTimesMatrix: case OpOuterProduct:
        return matrix_op(in);
    case OpConvertFToU: case OpConvertFToS: case OpConvertSToF: case OpConvertUToF: case OpUConvert: case OpSConvert:
    case OpFConvert: case OpQuantizeToF16: case OpBitcast:
        return convert(in);
    case OpBitFieldInsert: case OpBitFieldSExtract: case OpBitFieldUExtract: case OpBitReverse: case OpBitCount:
        return bitfield(in);
    case OpIAddCarry: case OpISubBorrow: case OpUMulExtended: case OpSMulExtended: return wide_op(in);
    case OpExtInst: return ext_inst(in);
    case OpFunctionCall: return call(in);
    case OpSampledImage: case OpImage: case OpImageFetch: case OpImageQuerySizeLod: case OpImageQuerySize:
    case OpImageQueryLevels: case OpImageQuerySamples: case OpImageRead: case OpImageGather: case OpImageDrefGather: case OpImageQueryLod:
        return image_inst(in);
    case OpArrayLength: return array_length(in);
    case OpImageWrite: return fail("image stores unsupported in vertex and fragment shaders", op);
    case OpImageTexelPointer: return texel_ptr(in);
    case OpAtomicFlagTestAndSet: case OpAtomicFlagClear: return fail("atomics unsupported", op);
    case OpMemoryBarrier: case OpControlBarrier: return barrier(in);
    case OpEmitVertex: case OpEndPrimitive:
        if (m_.stage != Stage::kGeometry) return fail("geometry shader instruction in another stage", in.op);
        if (in.op == OpEmitVertex) emit(Op::kNop).unit = 1; // output copies
        emit(in.op == OpEmitVertex ? Op::kEmit : Op::kEndPrim);
        return ok();
    default: break;
    }
    if (op >= OpAtomicLoad && op <= OpAtomicXor) return atomic(in);
    if (op >= OpImageSampleImplicitLod && op <= OpImageSampleProjDrefExplicitLod) return image_inst(in);
    if ((op >= OpIEqual && op <= OpFUnordGreaterThanEqual) || op == OpIsNan || op == OpIsInf) return compare(in);
    if ((op >= OpSNegate && op <= OpVectorTimesScalar) || op == OpDot || op == OpAny || op == OpAll ||
        (op >= OpLogicalEqual && op <= OpSelect) || (op >= OpShiftRightLogical && op <= OpNot) ||
        (op >= OpDPdx && op <= OpFwidthCoarse))
        return arith(in);
    return fail("unsupported instruction", op);
}

bool Front::arith(const In& in) {
    const uint16_t op = in.op;
    const uint32_t rtype = in[1], rid = in[2];
    const Type* t = ty(rtype);
    if (!t) return false;
    if (op == OpSelect) {
        if (in.wc < 6) return fail("short instruction", op);
        const Type* ct = val_type(in[3]);
        const Type* at = val_type(in[4]);
        const Type* bt = val_type(in[5]);
        if (!ct || !at || !bt || ct->scalar != kTBool || t->slots == kNo || !t->slots) return fail("bad OpSelect");
        const uint32_t ns = t->slots;
        const bool scalar_c = ct->kind == kTBool;
        if (ns == 1) {
            Src c = vsrc(in[3]);
            if (scalar_c) c = comp(c, 0);
            set_src(rid, rtype, op3(Op::kSel, t->comps, c, vsrc(in[4]), vsrc(in[5])));
            return ok();
        }
        if (!scalar_c) return fail("bad OpSelect condition");
        const Src c = comp(vsrc(in[3]), 0);
        const uint32_t r = val_temps(rid, rtype, ns);
        for (uint32_t s = 0; s < ns && ok(); ++s) emit(Op::kSel, rdst(r + s, slot_mask(rtype, s)), c, vsrc(in[4], s), vsrc(in[5], s));
        return ok();
    }
    if (t->slots != 1) return fail("arithmetic on composite type", op);
    const uint8_t n = t->comps;
    if (in.wc < 4) return fail("short instruction", op);
    const Type* at = val_type(in[3]);
    if (!at) return false;
    const Src a = vsrc(in[3]);
    const bool binary = in.wc >= 5;
    const Src b = binary ? vsrc(in[4]) : Src{};
    if (!ok()) return false;
    Src r;
    switch (op) {
    case OpSNegate: r = op1(Op::kINeg, n, a); break;
    case OpFNegate: r = op2(Op::kMul, n, a, imm_f(-1.0f)); break;
    case OpNot: r = op1(Op::kNot, n, a); break;
    case OpLogicalNot: r = op1(Op::kNot, n, a); break;
    case OpAny:
    case OpAll: {
        const uint8_t k = at->comps;
        r = comp(a, 0);
        for (uint8_t c = 1; c < k; ++c) r = op2(op == OpAny ? Op::kOr : Op::kAnd, 1, r, comp(a, c));
        if (k == 1) r = to_temp(r, 1);
        break;
    }
    case OpDPdx: case OpDPdxFine: case OpDPdxCoarse: case OpDPdy: case OpDPdyFine: case OpDPdyCoarse:
    case OpFwidth: case OpFwidthFine: case OpFwidthCoarse:
        if (m_.stage != Stage::kFragment) return fail("derivative outside fragment shader");
        if (op == OpFwidth || op == OpFwidthFine || op == OpFwidthCoarse) {
            const Src dx = op1(Op::kDdx, n, a), dy = op1(Op::kDdy, n, a);
            r = op2(Op::kAdd, n, abs(dx), abs(dy));
        } else {
            r = op1(op == OpDPdx || op == OpDPdxFine || op == OpDPdxCoarse ? Op::kDdx : Op::kDdy, n, a);
        }
        break;
    default:
        if (!binary) return fail("short instruction", op);
        switch (op) {
        case OpIAdd: r = op2(Op::kIAdd, n, a, b); break;
        case OpFAdd: r = op2(Op::kAdd, n, a, b); break;
        case OpISub: r = op2(Op::kISub, n, a, b); break;
        case OpFSub: r = op2(Op::kAdd, n, a, neg(b)); break;
        case OpIMul: r = op2(Op::kIMul, n, a, b); break;
        case OpFMul: r = op2(Op::kMul, n, a, b); break;
        case OpUDiv: r = op2(Op::kUDiv, n, a, b); break;
        case OpSDiv: r = op2(Op::kIDiv, n, a, b); break;
        case OpFDiv: r = op2(Op::kDiv, n, a, b); break;
        case OpUMod: r = op2(Op::kUMod, n, a, b); break;
        case OpSRem: r = op2(Op::kIMod, n, a, b); break;
        case OpSMod: {
            const Src m = op2(Op::kIMod, n, a, b);
            const Src x = op2(Op::kXor, n, m, b);
            const Src sn = op2(Op::kILt, n, x, imm_s(0));
            const Src nz = op2(Op::kINe, n, m, imm_s(0));
            const Src c = op2(Op::kAnd, n, sn, nz);
            const Src s = op2(Op::kIAdd, n, m, b);
            r = op3(Op::kSel, n, c, s, m);
            break;
        }
        case OpFRem:
        case OpFMod: {
            const Src q = op2(Op::kDiv, n, a, b);
            const Src f = op1(op == OpFMod ? Op::kFloor : Op::kTrunc, n, q);
            r = op3(Op::kMad, n, neg(f), b, a);
            break;
        }
        case OpVectorTimesScalar: r = op2(Op::kMul, n, a, comp(b, 0)); break;
        case OpDot: {
            const uint8_t k = at->comps;
            r = op2(k == 2 ? Op::kDp2 : k == 3 ? Op::kDp3 : k == 4 ? Op::kDp4 : Op::kMul, 1, a, b);
            break;
        }
        case OpLogicalEqual: r = op1(Op::kNot, n, op2(Op::kXor, n, a, b)); break;
        case OpLogicalNotEqual: r = op2(Op::kXor, n, a, b); break;
        case OpLogicalOr: case OpBitwiseOr: r = op2(Op::kOr, n, a, b); break;
        case OpLogicalAnd: case OpBitwiseAnd: r = op2(Op::kAnd, n, a, b); break;
        case OpBitwiseXor: r = op2(Op::kXor, n, a, b); break;
        case OpShiftLeftLogical: r = op2(Op::kShl, n, a, b); break;
        case OpShiftRightLogical: r = op2(Op::kUShr, n, a, b); break;
        case OpShiftRightArithmetic: r = op2(Op::kIShr, n, a, b); break;
        default: return fail("unsupported arithmetic", op);
        }
    }
    set_src(rid, rtype, r);
    return ok();
}

// Two-member struct results: (sum, carry), (difference, borrow), (low, high) products.
bool Front::wide_op(const In& in) {
    const Type* t = ty(in[1]);
    const Type* at = in.wc >= 5 ? val_type(in[3]) : nullptr;
    if (!t || !at || t->kind != kTStruct || t->count != 2 || at->slots != 1) return fail("bad wide integer op", in.op);
    const uint8_t n = at->comps;
    const Src a = vsrc(in[3]), b = vsrc(in[4]);
    if (!ok()) return false;
    Src lo, hi;
    if (in.op == OpIAddCarry) {
        lo = op2(Op::kIAdd, n, a, b);
        hi = op2(Op::kAnd, n, op2(Op::kULt, n, lo, a), imm_s(1));
    } else if (in.op == OpISubBorrow) {
        lo = op2(Op::kISub, n, a, b);
        hi = op2(Op::kAnd, n, op2(Op::kULt, n, a, b), imm_s(1));
    } else {
        // 16-bit partial products
        const Src m16 = imm_s(0xffff), s16 = imm_s(16);
        const Src al = op2(Op::kAnd, n, a, m16), ah = op2(Op::kUShr, n, a, s16);
        const Src bl = op2(Op::kAnd, n, b, m16), bh = op2(Op::kUShr, n, b, s16);
        const Src ll = op2(Op::kIMul, n, al, bl), lh = op2(Op::kIMul, n, al, bh), hl = op2(Op::kIMul, n, ah, bl);
        const Src hh = op2(Op::kIMul, n, ah, bh);
        const Src mid = op2(Op::kIAdd, n, op2(Op::kUShr, n, ll, s16), op2(Op::kIAdd, n, op2(Op::kAnd, n, lh, m16), op2(Op::kAnd, n, hl, m16)));
        hi = op2(Op::kIAdd, n, op2(Op::kIAdd, n, hh, op2(Op::kUShr, n, lh, s16)), op2(Op::kIAdd, n, op2(Op::kUShr, n, hl, s16), op2(Op::kUShr, n, mid, s16)));
        if (in.op == OpSMulExtended) {
            const Src ca = op3(Op::kSel, n, op2(Op::kILt, n, a, imm_s(0)), b, imm_s(0));
            const Src cb = op3(Op::kSel, n, op2(Op::kILt, n, b, imm_s(0)), a, imm_s(0));
            hi = op2(Op::kISub, n, op2(Op::kISub, n, hi, ca), cb);
        }
        lo = op2(Op::kIMul, n, a, b);
    }
    const uint32_t base = srcs_alloc(2);
    if (!ok()) return false;
    srcs_[base] = lo, srcs_[base + 1] = hi;
    set_val(in[2], in[1], base);
    return ok();
}

bool Front::compare(const In& in) {
    const uint16_t op = in.op;
    const Type* t = ty(in[1]);
    if (!t || t->slots != 1 || t->scalar != kTBool || in.wc < 4) return fail("bad comparison", op);
    const uint8_t n = t->comps;
    const Src a = vsrc(in[3]);
    if (op == OpIsNan || op == OpIsInf) {
        set_src(in[2], in[1], op == OpIsNan ? op2(Op::kSne, n, a, a) : op2(Op::kSeq, n, abs(a), imm_s(0x7f800000u)));
        return ok();
    }
    if (in.wc < 5) return fail("short instruction", op);
    const Src b = vsrc(in[4]);
    if (!ok()) return false;
    Src r;
    auto ordered = [&]() { return op2(Op::kAnd, n, op2(Op::kSeq, n, a, a), op2(Op::kSeq, n, b, b)); };
    switch (op) {
    case OpIEqual: r = op2(Op::kIEq, n, a, b); break;
    case OpINotEqual: r = op2(Op::kINe, n, a, b); break;
    case OpSLessThan: r = op2(Op::kILt, n, a, b); break;
    case OpSGreaterThan: r = op2(Op::kILt, n, b, a); break;
    case OpSLessThanEqual: r = op2(Op::kIGe, n, b, a); break;
    case OpSGreaterThanEqual: r = op2(Op::kIGe, n, a, b); break;
    case OpULessThan: r = op2(Op::kULt, n, a, b); break;
    case OpUGreaterThan: r = op2(Op::kULt, n, b, a); break;
    case OpULessThanEqual: r = op2(Op::kUGe, n, b, a); break;
    case OpUGreaterThanEqual: r = op2(Op::kUGe, n, a, b); break;
    case OpFOrdEqual: r = op2(Op::kSeq, n, a, b); break;
    case OpFUnordNotEqual: r = op2(Op::kSne, n, a, b); break;
    case OpFOrdNotEqual: r = op2(Op::kAnd, n, op2(Op::kSne, n, a, b), ordered()); break;
    case OpFUnordEqual: r = op1(Op::kNot, n, op2(Op::kAnd, n, op2(Op::kSne, n, a, b), ordered())); break;
    case OpFOrdLessThan: r = op2(Op::kSlt, n, a, b); break;
    case OpFOrdGreaterThan: r = op2(Op::kSgt, n, a, b); break;
    case OpFOrdLessThanEqual: r = op2(Op::kSle, n, a, b); break;
    case OpFOrdGreaterThanEqual: r = op2(Op::kSge, n, a, b); break;
    case OpFUnordLessThan: r = op1(Op::kNot, n, op2(Op::kSge, n, a, b)); break;
    case OpFUnordGreaterThan: r = op1(Op::kNot, n, op2(Op::kSle, n, a, b)); break;
    case OpFUnordLessThanEqual: r = op1(Op::kNot, n, op2(Op::kSgt, n, a, b)); break;
    case OpFUnordGreaterThanEqual: r = op1(Op::kNot, n, op2(Op::kSlt, n, a, b)); break;
    default: return fail("unsupported comparison", op);
    }
    set_src(in[2], in[1], r);
    return ok();
}

bool Front::convert(const In& in) {
    const uint16_t op = in.op;
    const Type* t = ty(in[1]);
    const Type* at = in.wc >= 4 ? val_type(in[3]) : nullptr;
    if (!t || !at || t->slots != 1 || at->slots != 1 || t->comps != at->comps) return fail("bad conversion", op);
    const uint8_t n = t->comps;
    const Src a = vsrc(in[3]);
    Src r;
    switch (op) {
    case OpConvertFToU: r = op1(Op::kF2U, n, a); break;
    case OpConvertFToS: r = op1(Op::kF2I, n, a); break;
    case OpConvertSToF: r = op1(Op::kI2F, n, a); break;
    case OpConvertUToF: r = op1(Op::kU2F, n, a); break;
    case OpQuantizeToF16: r = h2f(f2h(a)); break;
    default: r = a; break; // same-width conversions and bitcasts keep the bits
    }
    set_src(in[2], in[1], r);
    return ok();
}

bool Front::bitfield(const In& in) {
    const uint16_t op = in.op;
    const Type* t = ty(in[1]);
    if (!t || t->slots != 1 || t->scalar != kTInt || in.wc < 4) return fail("bad bit operation", op);
    const uint8_t n = t->comps;
    const Src v = vsrc(in[3]);
    Src r;
    switch (op) {
    case OpBitCount: {
        Src x = op2(Op::kISub, n, v, op2(Op::kAnd, n, op2(Op::kUShr, n, v, imm_s(1)), imm_s(0x55555555u)));
        x = op2(Op::kIAdd, n, op2(Op::kAnd, n, x, imm_s(0x33333333u)), op2(Op::kAnd, n, op2(Op::kUShr, n, x, imm_s(2)), imm_s(0x33333333u)));
        x = op2(Op::kAnd, n, op2(Op::kIAdd, n, x, op2(Op::kUShr, n, x, imm_s(4))), imm_s(0x0f0f0f0fu));
        r = op2(Op::kUShr, n, op2(Op::kIMul, n, x, imm_s(0x01010101u)), imm_s(24));
        break;
    }
    case OpBitReverse: {
        static constexpr uint32_t kMask[5] = {0x55555555u, 0x33333333u, 0x0f0f0f0fu, 0x00ff00ffu, 0x0000ffffu};
        Src x = v;
        for (uint32_t i = 0; i < 5; ++i) {
            const Src sh = imm_s(1u << i), m = imm_s(kMask[i]);
            x = op2(Op::kOr, n, op2(Op::kAnd, n, op2(Op::kUShr, n, x, sh), m), op2(Op::kShl, n, op2(Op::kAnd, n, x, m), sh));
        }
        r = x;
        break;
    }
    case OpBitFieldInsert: {
        if (in.wc < 7) return fail("short instruction", op);
        const Src ins = vsrc(in[4]), off = comp(vsrc(in[5]), 0), cnt = comp(vsrc(in[6]), 0);
        const Src ones = op2(Op::kISub, 1, op2(Op::kShl, 1, imm_s(1), cnt), imm_s(1));
        const Src full = op3(Op::kSel, 1, op2(Op::kUGe, 1, cnt, imm_s(32)), imm_s(~0u), ones);
        const Src mask = op2(Op::kShl, 1, full, off);
        const Src lo = op2(Op::kAnd, n, v, op1(Op::kNot, 1, comp(mask, 0)));
        const Src hi = op2(Op::kAnd, n, op2(Op::kShl, n, ins, comp(off, 0)), comp(mask, 0));
        r = op2(Op::kOr, n, lo, hi);
        break;
    }
    case OpBitFieldSExtract:
    case OpBitFieldUExtract: {
        if (in.wc < 6) return fail("short instruction", op);
        const Src off = comp(vsrc(in[4]), 0), cnt = comp(vsrc(in[5]), 0);
        const Src l = op2(Op::kISub, 1, op2(Op::kISub, 1, imm_s(32), off), cnt);
        const Src rs = op2(Op::kISub, 1, imm_s(32), cnt);
        const Src x = op2(Op::kShl, n, v, comp(l, 0));
        const Src y = op2(op == OpBitFieldSExtract ? Op::kIShr : Op::kUShr, n, x, comp(rs, 0));
        r = op3(Op::kSel, n, op2(Op::kIEq, 1, cnt, imm_s(0)), imm_s(0), y);
        break;
    }
    default: return fail("unsupported bit operation", op);
    }
    set_src(in[2], in[1], r);
    return ok();
}

bool Front::matrix_op(const In& in) {
    const uint16_t op = in.op;
    const uint32_t rtype = in[1], rid = in[2];
    const Type* t = ty(rtype);
    if (!t || in.wc < 4) return fail("bad matrix operation", op);
    const Type* at = val_type(in[3]);
    const Type* bt = in.wc >= 5 ? val_type(in[4]) : nullptr;
    if (!at) return false;
    const uint32_t a = in[3], b = in[4];
    switch (op) {
    case OpTranspose: {
        if (at->kind != kTMat || t->kind != kTMat || t->count != at->comps || t->comps != at->count) return fail("bad transpose");
        const uint32_t cols = t->count, rows = t->comps, base = srcs_alloc(cols);
        for (uint32_t c = 0; c < cols && ok(); ++c) {
            Src s[4];
            uint8_t k[4];
            for (uint32_t r = 0; r < rows; ++r) s[r] = vsrc(a, r), k[r] = static_cast<uint8_t>(c);
            srcs_[base + c] = gather(s, k, static_cast<uint8_t>(rows));
        }
        set_val(rid, rtype, base);
        return ok();
    }
    case OpMatrixTimesScalar: {
        if (!bt || at->kind != kTMat || t->kind != kTMat) return fail("bad matrix times scalar");
        const uint32_t cols = t->count, rows = t->comps;
        const Src s = comp(vsrc(b), 0);
        const uint32_t r = val_temps(rid, rtype, cols);
        for (uint32_t c = 0; c < cols && ok(); ++c) emit(Op::kMul, rdst(r + c, mask_n(rows)), vsrc(a, c), s);
        return ok();
    }
    case OpMatrixTimesVector: {
        if (!bt || at->kind != kTMat || t->slots != 1 || bt->comps != at->count) return fail("bad matrix times vector");
        const uint32_t cols = at->count, rows = at->comps, r = temp();
        const Src v = vsrc(b);
        emit(Op::kMul, rdst(r, mask_n(rows)), vsrc(a, 0), comp(v, 0));
        for (uint32_t c = 1; c < cols && ok(); ++c) emit(Op::kMad, rdst(r, mask_n(rows)), vsrc(a, c), comp(v, static_cast<uint8_t>(c)), rsrc(r));
        set_src(rid, rtype, rsrc(r));
        return ok();
    }
    case OpVectorTimesMatrix: {
        if (!bt || bt->kind != kTMat || at->slots != 1 || at->comps != bt->comps) return fail("bad vector times matrix");
        const uint32_t cols = bt->count, rows = bt->comps, r = temp();
        const Op dp = rows == 2 ? Op::kDp2 : rows == 3 ? Op::kDp3 : Op::kDp4;
        const Src v = vsrc(a);
        for (uint32_t c = 0; c < cols && ok(); ++c) emit(dp, rdst(r, static_cast<uint8_t>(1u << c)), v, vsrc(b, c));
        set_src(rid, rtype, rsrc(r));
        return ok();
    }
    case OpMatrixTimesMatrix: {
        if (!bt || at->kind != kTMat || bt->kind != kTMat || t->kind != kTMat || at->count != bt->comps) return fail("bad matrix times matrix");
        const uint32_t cols = bt->count, inner = at->count, rows = at->comps;
        const uint32_t r = val_temps(rid, rtype, cols);
        for (uint32_t k = 0; k < cols && ok(); ++k) {
            const Src bc = vsrc(b, k);
            emit(Op::kMul, rdst(r + k, mask_n(rows)), vsrc(a, 0), comp(bc, 0));
            for (uint32_t c = 1; c < inner; ++c) emit(Op::kMad, rdst(r + k, mask_n(rows)), vsrc(a, c), comp(bc, static_cast<uint8_t>(c)), rsrc(r + k));
        }
        return ok();
    }
    case OpOuterProduct: {
        if (!bt || t->kind != kTMat || at->comps != t->comps || bt->comps != t->count) return fail("bad outer product");
        const uint32_t cols = t->count, rows = t->comps, r = val_temps(rid, rtype, cols);
        const Src x = vsrc(a), y = vsrc(b);
        for (uint32_t c = 0; c < cols && ok(); ++c) emit(Op::kMul, rdst(r + c, mask_n(rows)), x, comp(y, static_cast<uint8_t>(c)));
        return ok();
    }
    default: return fail("unsupported matrix operation", op);
    }
}

namespace {

// Resolves a literal index path; comp = 0xff when no vector component is selected.
bool walk_path(Front& f, uint32_t tid, const In& in, uint32_t first, uint32_t& slot, uint8_t& comp_sel, uint32_t& rtype) {
    slot = 0, comp_sel = 0xff;
    for (uint32_t i = first; i < in.wc; ++i) {
        const Type* t = f.ty(tid);
        if (!t || comp_sel != 0xff) return f.fail("bad composite index");
        const uint32_t k = in[i];
        switch (t->kind) {
        case kTVec:
            if (k >= t->comps) return f.fail("composite index out of range");
            comp_sel = static_cast<uint8_t>(k), tid = t->elem;
            break;
        case kTMat:
        case kTArr: {
            if (k >= t->count) return f.fail("composite index out of range");
            const Type* e = f.ty(t->elem);
            if (!e || e->slots == kNo) return false;
            slot += k * e->slots, tid = t->elem;
            break;
        }
        case kTStruct:
            if (k >= t->count) return f.fail("composite index out of range");
            slot += f.members_[t->first + k].slot, tid = f.members_[t->first + k].type;
            break;
        default: return f.fail("bad composite index");
        }
    }
    rtype = tid;
    return true;
}

} // namespace

bool Front::composite(const In& in) {
    const uint16_t op = in.op;
    const uint32_t rtype = in[1], rid = in[2];
    const Type* t = ty(rtype);
    if (!t || t->slots == kNo || !t->slots || in.wc < 4) return fail("bad composite operation", op);
    switch (op) {
    case OpCompositeConstruct: {
        if (t->kind == kTVec) {
            Src s[4];
            uint8_t c[4];
            uint8_t n = 0;
            for (uint32_t i = 3; i < in.wc; ++i) {
                const Type* ct = val_type(in[i]);
                if (!ct || ct->slots != 1) return fail("bad vector constituent");
                const Src v = vsrc(in[i]);
                for (uint8_t k = 0; k < ct->comps; ++k) {
                    if (n >= 4) return fail("too many vector constituents");
                    s[n] = v, c[n++] = k;
                }
            }
            if (n != t->comps) return fail("vector constituent count mismatch");
            set_src(rid, rtype, gather(s, c, n));
            return ok();
        }
        const uint32_t ns = t->slots, base = srcs_alloc(ns);
        uint32_t slot = 0;
        for (uint32_t i = 3; i < in.wc; ++i) {
            const Type* ct = val_type(in[i]);
            if (!ct || ct->slots == kNo || slot + ct->slots > ns) return fail("bad composite constituent");
            const uint32_t cs = ct->slots;
            for (uint32_t s = 0; s < cs && ok(); ++s) {
                const Src v = vsrc(in[i], s);
                srcs_[base + slot + s] = v;
            }
            slot += cs;
        }
        if (slot != ns) return fail("composite constituent count mismatch");
        set_val(rid, rtype, base);
        return ok();
    }
    case OpCompositeExtract: {
        const Id src = id(in[3]);
        uint32_t slot, et;
        uint8_t c;
        if (!is_value(in[3]) || !walk_path(*this, src.type, in, 4, slot, c, et)) return fail("bad OpCompositeExtract");
        if (et != rtype && !(ty(et) && ty(et)->kind == t->kind && ty(et)->slots == t->slots)) return fail("extract type mismatch");
        if (c != 0xff) {
            set_src(rid, rtype, comp(vsrc(in[3], slot), c));
        } else if (src.kind == kIdVal) {
            set_val(rid, rtype, src.a + slot);
        } else {
            Id& x = ids_[rid];
            x.kind = kIdConst, x.type = rtype, x.a = src.a + slot;
        }
        return ok();
    }
    case OpCompositeInsert: {
        if (in.wc < 5) return fail("short instruction", op);
        const Id src = id(in[4]);
        const Type* ot = val_type(in[3]);
        uint32_t slot, et;
        uint8_t c;
        if (!ot || !is_value(in[4]) || src.type != rtype || !walk_path(*this, src.type, in, 5, slot, c, et)) return fail("bad OpCompositeInsert");
        const uint32_t ns = t->slots, base = srcs_alloc(ns);
        for (uint32_t s = 0; s < ns && ok(); ++s) {
            const Src v = vsrc(in[4], s);
            srcs_[base + s] = v;
        }
        if (c != 0xff) {
            Src s[4];
            uint8_t k[4];
            const uint8_t n = slot_comps(rtype, slot);
            for (uint8_t i = 0; i < n; ++i) s[i] = srcs_[base + slot], k[i] = i;
            if (c >= n) return fail("bad insert component");
            s[c] = vsrc(in[3]), k[c] = 0;
            const Src g = gather(s, k, n);
            srcs_[base + slot] = g;
        } else {
            if (slot + ot->slots > ns) return fail("bad insert");
            for (uint32_t s = 0; s < ot->slots && ok(); ++s) {
                const Src v = vsrc(in[3], s);
                srcs_[base + slot + s] = v;
            }
        }
        set_val(rid, rtype, base);
        return ok();
    }
    case OpVectorShuffle: {
        if (in.wc < 5 || t->kind != kTVec || in.wc - 5u != t->comps) return fail("bad OpVectorShuffle");
        const Type* at = val_type(in[3]);
        const Type* bt = val_type(in[4]);
        if (!at || !bt || at->slots != 1 || bt->slots != 1) return fail("bad OpVectorShuffle");
        const uint8_t na = at->comps, nb = bt->comps;
        const Src a = vsrc(in[3]), b = vsrc(in[4]);
        Src s[4];
        uint8_t c[4];
        for (uint8_t i = 0; i < t->comps; ++i) {
            const uint32_t k = in[5 + i];
            if (k == kNo || k < na) s[i] = a, c[i] = static_cast<uint8_t>(k == kNo ? 0 : k);
            else if (k - na < nb) s[i] = b, c[i] = static_cast<uint8_t>(k - na);
            else return fail("shuffle index out of range");
        }
        set_src(rid, rtype, gather(s, c, t->comps));
        return ok();
    }
    case OpVectorExtractDynamic: {
        const Type* vt = in.wc >= 5 ? val_type(in[3]) : nullptr;
        if (!vt || vt->kind != kTVec || !val_type(in[4])) return fail("bad OpVectorExtractDynamic");
        set_src(rid, rtype, sel_comp(vsrc(in[3]), vsrc(in[4]), vt->comps));
        return ok();
    }
    case OpVectorInsertDynamic: {
        if (in.wc < 6 || t->kind != kTVec || !val_type(in[3]) || !val_type(in[4]) || !val_type(in[5])) return fail("bad OpVectorInsertDynamic");
        const Src eq = op2(Op::kIEq, 4, comp(vsrc(in[5]), 0), imm4(0, 1, 2, 3));
        set_src(rid, rtype, op3(Op::kSel, t->comps, eq, comp(vsrc(in[4]), 0), vsrc(in[3])));
        return ok();
    }
    default: return fail("unsupported composite operation", op);
    }
}

// ---- memory ----

uint8_t Front::res_kind(uint32_t var) {
    uint32_t tid = vars_[var].type;
    for (uint32_t i = 0; i <= kMaxTypeDepth; ++i) {
        const Type* t = ty(tid);
        if (!t) return kTVoid;
        if (t->kind != kTArr) return t->kind;
        tid = t->elem;
    }
    return kTVoid;
}

bool Front::storage_var(uint32_t var) {
    if (vars_[var].sc == ScStorageBuffer) return true;
    uint32_t tid = vars_[var].type;
    for (uint32_t i = 0; i <= kMaxTypeDepth; ++i) {
        const Type* t = ty(tid);
        if (!t) return false;
        if (t->kind != kTArr) return t->kind == kTStruct && t->block == 2;
        tid = t->elem;
    }
    return false;
}

uint32_t Front::cbuf_key(uint32_t var, uint32_t elem) {
    for (uint32_t i = 0; i < cbufs_.size(); ++i)
        if (cbufs_[i].var == var && cbufs_[i].elem == elem) return i;
    if (cbufs_.size() >= 15) {
        fail("too many uniform and storage buffers");
        return kNo;
    }
    cbufs_.push({var, elem, 0, kNo});
    if (cbufs_.failed()) {
        fail("out of memory");
        return kNo;
    }
    return static_cast<uint32_t>(cbufs_.size() - 1);
}

// Elements = (bound range size - member offset) / stride, with the size from the hidden sizes cbuf.
bool Front::array_length(const In& in) {
    if (in.wc < 5) return fail("short instruction", in.op);
    const Id& pi = id(in[3]);
    if (!ok() || pi.kind != kIdPtr) return fail("OpArrayLength of non-pointer", in[3]);
    const Ptr p = ptrs_[pi.a];
    const Var& v = vars_[p.var];
    const Type* st = ty(p.type);
    const Type* rt = ty(in[1]);
    const Type* vt = ty(v.type);
    if (!st || !rt || !vt || (v.backing != kBUbo && v.backing != kBSsbo) || !storage_var(p.var) ||
        (vt->kind == kTArr ? vt->elem : v.type) != p.type || st->kind != kTStruct || !st->count ||
        in[4] != st->count - 1 || rt->kind != kTInt || rt->sign)
        return fail("bad OpArrayLength");
    const Member mb = members_[st->first + in[4]];
    const Type* at = ty(mb.type);
    if (!at || at->kind != kTRtArr || !at->stride || mb.d.offset == kNo) return fail("bad OpArrayLength");
    const bool ss = v.backing == kBSsbo;
    const uint32_t stride = at->stride, off = mb.d.offset, r = temp();
    if (p.edyn != kNo) emit(Op::kMov, rdst(r, 1), imm_s(0));
    const bool done = each_elem(p, [&](const Ptr& q) {
        const uint32_t key = ss ? sbuf_key(q.var, q.elem, false) : cbuf_key(q.var, q.elem);
        if (key == kNo) return false;
        uint32_t& size_off = ss ? sbufs_[key].size_off : cbufs_[key].size_off;
        if (size_off == kNo) size_off = nsizes_++ * 4;
        const uint32_t so = size_off;
        const Src size = csrc(kSizesBuf, so / 16, swz_rep(static_cast<uint8_t>((so / 4) & 3)));
        Src n = op2(Op::kISub, 1, op2(Op::kUMax, 1, size, imm_s(off)), imm_s(off));
        n = is_pow2(stride) ? op2(Op::kUShr, 1, n, imm_s(log2u(stride))) : op2(Op::kUDiv, 1, n, imm_s(stride));
        emit(Op::kMov, rdst(r, 1), n);
        return ok();
    });
    if (!done) return false;
    set_src(in[2], in[1], rsrc(r, swz_rep(0)));
    return ok();
}

bool Front::declare_array(Var& v) {
    if (v.arr) return true;
    const Type* t = ty(v.type);
    if (!t) return false;
    m_.array(v.base, t->slots);
    v.arr = 1;
    return !m_.failed() || fail("out of memory");
}

bool Front::materialize_input(Var& v) {
    if (!map_input(v)) return false;
    const Type* t = ty(v.type);
    if (!t) return false;
    const uint32_t n = t->slots, tb = temp(n);
    Vec<Inst>* saved = out_;
    out_ = &pro_;
    for (uint32_t s = 0; s < n && ok(); ++s) emit(Op::kMov, rdst(tb + s, slot_mask(v.type, s)), srcs_[v.base + s]);
    out_ = saved;
    v.backing = kBReg, v.base = tb;
    return declare_array(v);
}

bool Front::dyn_index(Ptr& p, uint32_t idx_id, uint32_t scale, bool bytes) {
    (void)bytes;
    const Type* it = val_type(idx_id);
    if (!it || it->kind != kTInt) return fail("bad dynamic index");
    Src i = comp(vsrc(idx_id), 0);
    if (scale != 1) i = is_pow2(scale) ? op2(Op::kShl, 1, i, imm_s(log2u(scale))) : op2(Op::kIMul, 1, i, imm_s(scale));
    if (p.dyn != kNo) i = op2(Op::kIAdd, 1, rsrc(p.dyn, swz_rep(p.dyn_c)), i);
    i = to_temp(i, 1);
    p.dyn = i.index, p.dyn_c = swz_comp(i.swizzle, 0);
    return ok();
}

Src Front::dyn_rel(const Ptr& p, Src s) {
    if (p.dyn != kNo) s.rel = p.dyn, s.rel_comp = p.dyn_c;
    return s;
}

bool Front::access_chain(const In& in) {
    if (in.wc < 4) return fail("short instruction", in.op);
    const Id base = id(in[3]);
    if (!ok() || base.kind != kIdPtr) return fail("access chain base is not a pointer", in[3]);
    Ptr p = ptrs_[base.a];
    for (uint32_t i = 4; i < in.wc; ++i) {
        Var& v = vars_[p.var];
        const Type* t = ty(p.type);
        if (!t) return false;
        const uint32_t xi = in[i];
        uint32_t k = 0;
        const bool cst = const_u32(xi, k);
        if (!cst && !is_value(xi)) return fail("bad access chain index", xi);
        const bool sh = v.backing == kBShared;
        const bool buf = v.backing == kBUbo || v.backing == kBPush || v.backing == kBSsbo || sh;
        const bool reg = v.backing == kBReg || v.backing == kBOut, tio = tess_io(v);
        auto dyn_slots = [&](uint32_t n, uint32_t step) {
            if (!dyn_index(p, xi, step, false)) return false;
            if (!p.dlen) p.dfirst = p.off, p.dlen = n * step, p.dstep = step;
            for (uint32_t a = step; a;) { // greatest common divisor
                const uint32_t r = p.dstep % a;
                p.dstep = a, a = r;
            }
            return true;
        };
        switch (t->kind) {
        case kTStruct: {
            if (!cst || k >= t->count) return fail("bad struct index");
            const Member mb = members_[t->first + k];
            if (sh) {
                // packed workgroup layout: members follow each other
                uint32_t moff = 0;
                for (uint32_t j = 0; j < k; ++j) {
                    const uint32_t e = mem_size(members_[t->first + j].type);
                    if (e == kNo) return fail("bad workgroup variable type");
                    moff += e;
                }
                p.off += moff;
            } else if (buf) {
                if (mb.d.offset == kNo) return fail("block member without Offset");
                if (p.dyn == kNo && uint64_t{p.off} + mb.d.offset > (1u << 28)) return fail("offset too large");
                p.off += mb.d.offset, p.mstride = mb.d.matrix_stride, p.row_major = (mb.d.flags & kDRowMajor) != 0;
            } else if (v.backing != kBRes) {
                p.off += mb.slot;
            } else {
                return fail("bad resource access chain");
            }
            p.type = mb.type;
            break;
        }
        case kTArr:
        case kTRtArr: {
            const Type* e = ty(t->elem);
            if (!e) return false;
            const uint32_t eslots = e->slots, eelems = e->elems, stride = sh ? mem_size(t->elem) : t->stride, len = t->count, et = t->elem;
            if (v.backing == kBRes && !cst) {
                if (p.dyn != kNo || !dyn_index(p, xi, eelems, false)) return fail("unsupported dynamic descriptor indexing");
            } else if ((v.backing == kBUbo || v.backing == kBSsbo) && p.type == v.type && !cst) {
                const Type* xt = val_type(xi);
                if (t->kind != kTArr || p.edyn != kNo || !xt || xt->kind != kTInt) return fail("bad dynamic block array index");
                const Src s = to_temp(comp(vsrc(xi), 0), 1);
                p.edyn = s.index, p.edyn_c = swz_comp(s.swizzle, 0), p.ecount = len;
            } else if (v.backing == kBRes || ((v.backing == kBUbo || v.backing == kBSsbo) && p.type == v.type)) {
                if (t->kind == kTArr && k >= len) return fail("descriptor index out of range");
                p.elem += k * (v.backing == kBRes ? eelems : 1);
            } else if (buf) {
                if (!stride || stride == kNo) return fail("array without ArrayStride");
                if (cst) {
                    if (p.dyn == kNo && uint64_t{p.off} + uint64_t{k} * stride > (1u << 28)) return fail("offset too large");
                    p.off += k * stride;
                } else {
                    if (!dyn_index(p, xi, stride, true)) return false;
                    p.dyn16 &= stride % 16 == 0;
                }
            } else {
                if (t->kind != kTArr || eslots == kNo) return fail("bad array access");
                if (!cst && v.vslots && p.type == v.type) {
                    const Type* xt = val_type(xi);
                    if (!xt || xt->kind != kTInt) return fail("bad dynamic index");
                    const Src s = to_temp(comp(vsrc(xi), 0), 1);
                    p.vdyn = s.index, p.vdyn_c = swz_comp(s.swizzle, 0);
                } else if (cst) {
                    if (k >= len) return fail("constant index out of range");
                    p.off += k * eslots;
                } else if (tio) {
                    if (!dyn_slots(len, eslots)) return false;
                } else {
                    if (v.backing == kBIn && !materialize_input(v)) return false;
                    if (!declare_array(vars_[p.var]) || !dyn_index(p, xi, eslots, false)) return false;
                }
            }
            p.type = et;
            break;
        }
        case kTMat: {
            const uint32_t ms = sh ? t->comps * 4u : p.mstride, cols = t->count, et = t->elem;
            if (buf) {
                if (!ms) return fail("matrix without MatrixStride");
                const uint32_t step = p.row_major ? 4 : ms;
                if (cst) {
                    if (k >= cols) return fail("column index out of range");
                    p.off += k * step;
                } else {
                    if (!dyn_index(p, xi, step, true)) return false;
                    p.dyn16 &= step % 16 == 0;
                }
                if (p.row_major) p.cstride = ms;
            } else if (cst) {
                if (k >= cols) return fail("column index out of range");
                p.off += k;
            } else if (tio) {
                if (!dyn_slots(cols, 1)) return false;
            } else {
                if (v.backing == kBIn && !materialize_input(v)) return false;
                if (!declare_array(vars_[p.var]) || !dyn_index(p, xi, 1, false)) return false;
            }
            p.type = et;
            break;
        }
        case kTVec: {
            const uint32_t et = t->elem;
            p.vcomps = t->comps;
            if (buf) {
                if (cst) {
                    if (k >= t->comps) return fail("component index out of range");
                    p.off += k * p.cstride;
                } else {
                    if (!dyn_index(p, xi, p.cstride, true)) return false;
                    p.dyn16 = 0;
                }
            } else if (cst) {
                if (k >= t->comps) return fail("component index out of range");
                p.comp = static_cast<uint8_t>(k);
            } else {
                const Src s = to_temp(comp(vsrc(xi), 0), 1);
                p.dcomp = s.index, p.dcomp_c = swz_comp(s.swizzle, 0);
            }
            (void)reg;
            p.type = et;
            break;
        }
        default: return fail("bad access chain type");
        }
        if (!ok()) return false;
    }
    const Type* rt = ty(in[1]);
    if (!rt || rt->kind != kTPtr || rt->elem != p.type) return fail("access chain result type mismatch");
    const Var& v = vars_[p.var];
    if (v.backing == kBReg || v.backing == kBOut || v.backing == kBIn || v.backing == kBControl) {
        const Type* vt = ty(v.type);
        const Type* pt = ty(p.type);
        if (!vt || !pt || pt->slots == kNo || uint64_t{p.off} + (p.comp != 0xff || p.dcomp != kNo ? 1 : pt->slots) > vt->slots)
            return fail("access out of bounds");
    }
    ptrs_.push(p);
    if (ptrs_.failed()) return fail("out of memory");
    Id& x = ids_[in[2]];
    x.kind = kIdPtr, x.type = in[1], x.a = static_cast<uint32_t>(ptrs_.size() - 1);
    return true;
}

bool Front::load(uint32_t rid, uint32_t type, uint32_t pid) {
    const Id& pi = id(pid);
    if (!ok() || pi.kind != kIdPtr) return fail("load from non-pointer", pid);
    const Ptr p = ptrs_[pi.a];
    if (p.type != type) {
        const Type* a = ty(p.type);
        const Type* b = ty(type);
        if (!a || !b || a->kind != b->kind || a->slots != b->slots) return fail("load type mismatch");
    }
    return load_ptr(p, rid, type);
}

// interpolateAt*() of a vector in an input: with a dynamic index every slot goes to a temp array first
bool Front::interpolate(uint32_t rid, uint32_t type, uint32_t pid, Op op, const Src& at) {
    const Id& pi = id(pid);
    if (!ok() || pi.kind != kIdPtr) return fail("interpolation of a non-pointer", pid);
    Ptr p = ptrs_[pi.a];
    Var& v = vars_[p.var];
    const Type *t = ty(type), *vt = ty(v.type);
    if (v.sc != ScInput || m_.stage != Stage::kFragment || !t || t->slots != 1 || !vt) return fail("bad interpolation operand");
    if (!map_input(v)) return false;
    const uint32_t n = vt->slots;
    auto one = [&](uint32_t dst, uint32_t s) {
        const Src x = srcs_[v.ibase + s];
        const bool vary = x.file == File::kInput && m_.inputs[x.index].interp != Interp::kFlat;
        emit(vary ? op : Op::kMov, rdst(dst, slot_mask(v.type, s)), x, vary ? at : Src{});
    };
    Src r;
    if (p.dyn == kNo) {
        if (p.off >= n) return fail("bad interpolation operand");
        r = rsrc(temp());
        one(r.index, p.off);
    } else {
        const uint32_t tb = temp(n);
        for (uint32_t s = 0; s < n && ok(); ++s) one(tb + s, s);
        m_.array(tb, n);
        r = op1(Op::kMov, 4, dyn_rel(p, rsrc(tb + p.off)));
    }
    if (p.comp != 0xff) r = comp(r, p.comp);
    else if (p.dcomp != kNo) r = sel_comp(r, rsrc(p.dcomp, swz_rep(p.dcomp_c)), p.vcomps);
    set_src(rid, type, r);
    return ok();
}

bool Front::load_ptr(const Ptr& p0, uint32_t rid, uint32_t type) {
    Ptr p = p0;
    Var& v = vars_[p.var];
    if (p.vdyn != kNo && v.backing == kBReg) { // the input became a temp array: the vertex is an offset like the others
        Src i = op2(Op::kIMul, 1, rsrc(p.vdyn, swz_rep(p.vdyn_c)), imm_s(v.vslots));
        if (p.dyn != kNo) i = op2(Op::kIAdd, 1, rsrc(p.dyn, swz_rep(p.dyn_c)), i);
        p.dyn = i.index, p.dyn_c = swz_comp(i.swizzle, 0), p.vdyn = kNo;
    }
    const Type* t = ty(type);
    if (!t) return false;
    switch (v.backing) {
    case kBRes: return load_res(p, rid, type);
    case kBSsbo:
    case kBShared:
        if (!t->slots || t->slots == kNo || p.texel != kNo) return fail("bad memory load type");
        if (p.edyn != kNo) return dyn_block_load(p, rid, type);
        {
            const uint32_t base = srcs_alloc(t->slots);
            if (!ok() || !mem_access(p, type, base, 0, false)) return false;
            set_val(rid, type, base);
        }
        return ok();
    case kBUbo:
    case kBPush:
        if (!t->slots || t->slots == kNo) return fail("bad buffer load type");
        if (p.edyn != kNo) return dyn_block_load(p, rid, type);
        {
            const uint32_t base = srcs_alloc(t->slots);
            if (!ok() || !buf_load(p, type, base, 0)) return false;
            set_val(rid, type, base);
        }
        return ok();
    case kBControl: return tess_load(p, rid, type);
    case kBIn:
        if (tess_io(v) && (p.vdyn != kNo || p.dyn != kNo)) return tess_load(p, rid, type);
        if (!map_input(v)) return false;
        if (p.vdyn != kNo) {
            const uint32_t n = t->slots, r = val_temps(rid, type, n);
            for (uint32_t s = 0; s < n && ok(); ++s) {
                Src src = srcs_[v.base + p.off + s];
                if (src.file == File::kInput) src.rel = p.vdyn, src.rel_comp = p.vdyn_c;
                if (p.comp != 0xff) src = comp(src, p.comp);
                else if (p.dcomp != kNo) src = sel_comp(to_temp(src, p.vcomps), rsrc(p.dcomp, swz_rep(p.dcomp_c)), p.vcomps);
                emit(Op::kMov, rdst(r + s, slot_mask(type, s)), src);
            }
        } else if (p.comp != 0xff) {
            set_src(rid, type, comp(srcs_[v.base + p.off], p.comp));
        } else if (p.dcomp != kNo) {
            set_src(rid, type, sel_comp(srcs_[v.base + p.off], rsrc(p.dcomp, swz_rep(p.dcomp_c)), p.vcomps));
        } else {
            set_val(rid, type, v.base + p.off);
        }
        return ok();
    default: break;
    }
    if (!t->slots || t->slots == kNo) return fail("bad load type");
    const Src at = dyn_rel(p, rsrc(v.base + p.off));
    if (p.comp != 0xff) {
        set_src(rid, type, op1(Op::kMov, 1, comp(at, p.comp)));
    } else if (p.dcomp != kNo) {
        set_src(rid, type, sel_comp(at, rsrc(p.dcomp, swz_rep(p.dcomp_c)), p.vcomps));
    } else {
        const uint32_t n = t->slots, r = val_temps(rid, type, n);
        for (uint32_t s = 0; s < n && ok(); ++s) {
            Src src = at;
            src.index += s;
            emit(Op::kMov, rdst(r + s, slot_mask(type, s)), src);
        }
    }
    return ok();
}

bool Front::store(uint32_t pid, uint32_t vid) {
    const Id& pi = id(pid);
    if (!ok() || pi.kind != kIdPtr) return fail("store to non-pointer", pid);
    const Ptr p = ptrs_[pi.a];
    const Type* vt = val_type(vid);
    const Type* pt = ty(p.type);
    if (!vt || !pt || vt->kind != pt->kind || vt->slots != pt->slots || vt->comps != pt->comps) return fail("store type mismatch");
    return store_ptr(p, vid, 0);
}

void Front::mark_written(const Ptr& p, uint32_t type) {
    const Var& v = vars_[p.var];
    const Type* vt = ty(v.type);
    const Type* t = ty(type);
    if (!vt || !t) return;
    uint32_t first = p.off, n = p.comp != 0xff || p.dcomp != kNo ? 1 : t->slots;
    if (p.dyn != kNo) first = 0, n = vt->slots;
    for (uint32_t s = 0; s < n && first + s < vt->slots; ++s) written_[v.wbase + first + s] = 1;
}

// Load through a dynamically indexed array of blocks: the selected element's value, 0 for an index out of range
bool Front::dyn_block_load(const Ptr& p, uint32_t rid, uint32_t type) {
    const uint32_t n = ty(type)->slots, tb = temp(n);
    for (uint32_t s = 0; s < n; ++s) emit(Op::kMov, rdst(tb + s, slot_mask(type, s)), imm_s(0));
    const bool ss = vars_[p.var].backing == kBSsbo;
    const bool done = each_elem(p, [&](const Ptr& q) {
        const uint32_t base = srcs_alloc(n);
        if (!ok() || !(ss ? mem_access(q, type, base, 0, false) : buf_load(q, type, base, 0))) return false;
        for (uint32_t s = 0; s < n; ++s) emit(Op::kMov, rdst(tb + s, slot_mask(type, s)), srcs_[base + s]);
        return ok();
    });
    if (!done) return false;
    const uint32_t base = srcs_alloc(n);
    if (!ok()) return false;
    for (uint32_t s = 0; s < n; ++s) srcs_[base + s] = rsrc(tb + s);
    set_val(rid, type, base);
    return ok();
}

bool Front::store_ptr(const Ptr& p, uint32_t vid, uint32_t slot0) {
    if (p.edyn != kNo) return each_elem(p, [&](const Ptr& q) { return store_ptr(q, vid, slot0); });
    Var& v = vars_[p.var];
    if (v.backing == kBSsbo && m_.stage != Stage::kCompute && !opt_.gfx_stores)
        return fail("storage buffer stores unsupported in graphics shaders");
    if ((v.backing == kBSsbo || v.backing == kBShared) && p.texel == kNo) return mem_access(p, id(vid).type, slot0, vid, true);
    if (v.backing == kBUbo && storage_var(p.var))
        return fail("storage buffer stores unsupported in vertex and fragment shaders");
    if (v.backing == kBControl) return control_store(p, id(vid).type, vid, slot0);
    if (v.backing != kBReg && v.backing != kBOut) return fail("store to read-only storage", v.sc);
    const uint32_t type = id(vid).type;
    const Type* t = ty(type);
    if (!t || !t->slots || t->slots == kNo) return fail("bad store type");
    Dst d{File::kTemp, kMaskAll, false, 0, v.base + p.off, kNoRel};
    if (p.dyn != kNo) d.rel = p.dyn, d.rel_comp = p.dyn_c;
    if (p.comp != 0xff) {
        d.mask = static_cast<uint8_t>(1u << p.comp);
        emit(Op::kMov, d, comp(vsrc(vid, slot0), 0));
    } else if (p.dcomp != kNo) {
        const Src eq = op2(Op::kIEq, 4, rsrc(p.dcomp, swz_rep(p.dcomp_c)), imm4(0, 1, 2, 3));
        d.mask = mask_n(p.vcomps);
        emit(Op::kSel, d, eq, comp(vsrc(vid, slot0), 0), dyn_rel(p, rsrc(v.base + p.off)));
    } else {
        for (uint32_t s = 0; s < t->slots && ok(); ++s) {
            Dst ds = d;
            ds.index += s, ds.mask = slot_mask(type, s);
            emit(Op::kMov, ds, vsrc(vid, slot0 + s));
        }
    }
    if (v.backing == kBOut) mark_written(p, type);
    return ok();
}

bool Front::buf_load(const Ptr& p0, uint32_t type, uint32_t out_base, uint32_t depth) {
    // Walk the type with byte offsets; every leaf vector becomes one value slot.
    Var& v = vars_[p0.var];
    uint16_t buf = 0;
    if (v.backing == kBUbo) {
        const uint32_t key = cbuf_key(p0.var, p0.elem);
        if (key == kNo) return false;
        buf = static_cast<uint16_t>(key + 1);
    } else if (!push_vec4s_) {
        const uint32_t size = push_block_size(v.type);
        push_size_ = size, push_vec4s_ = size ? (size + 15) / 16 : 1;
    }
    uint32_t shr = kNo;
    uint8_t shr_c = 0;
    if (p0.dyn != kNo && p0.dyn16) {
        const Src s = op2(Op::kUShr, 1, rsrc(p0.dyn, swz_rep(p0.dyn_c)), imm_s(4));
        shr = s.index, shr_c = 0;
    }
    uint32_t max_slot = 0;
    // Explicit stack instead of recursion over (possibly deep) block types.
    using Item = BufItem;
    Vec<Item>& st = item_stack_;
    const size_t st_base = st.size();
    st.push({type, p0.off, p0.cstride, p0.mstride, 0, p0.row_major});
    (void)depth;
    while (st.size() > st_base && ok()) {
        const Item it = st.back();
        st.pop();
        const Type* t = ty(it.tid);
        if (!t) return false;
        switch (t->kind) {
        case kTStruct:
            for (uint32_t i = t->count; i-- > 0;) {
                const Member mb = members_[t->first + i];
                if (mb.d.offset == kNo) return fail("block member without Offset");
                const uint64_t off = uint64_t{it.off} + mb.d.offset;
                if (off > (1u << 28)) return fail("offset too large");
                st.push({mb.type, static_cast<uint32_t>(off), 4, mb.d.matrix_stride, it.slot + mb.slot, static_cast<uint8_t>((mb.d.flags & kDRowMajor) != 0)});
            }
            continue;
        case kTArr: {
            const Type* e = ty(t->elem);
            if (!e || !t->stride) return fail("array without ArrayStride");
            const uint32_t es = e->slots, cnt = t->count, stride = t->stride, et = t->elem;
            if (uint64_t{it.off} + uint64_t{stride} * cnt > (1u << 28)) return fail("offset too large");
            for (uint32_t i = cnt; i-- > 0;) st.push({et, it.off + i * stride, 4, it.mstride, it.slot + i * es, it.row_major});
            continue;
        }
        case kTMat: {
            if (!it.mstride) return fail("matrix without MatrixStride");
            const uint32_t cols = t->count, et = t->elem;
            if (uint64_t{it.off} + uint64_t{it.mstride} * 4 > (1u << 28)) return fail("offset too large");
            for (uint32_t c = cols; c-- > 0;)
                st.push({et, it.off + (it.row_major ? c * 4 : c * it.mstride), it.row_major ? it.mstride : 4, it.mstride, it.slot + c, 0});
            continue;
        }
        case kTBool: case kTInt: case kTFloat: case kTVec: break;
        default: return fail("bad buffer member type");
        }
        const uint8_t n = t->comps;
        uint32_t boff[4];
        for (uint8_t k = 0; k < n; ++k) {
            boff[k] = it.off + k * it.cstride;
            if (boff[k] & 3) return fail("misaligned buffer member");
        }
        // Slots past the largest constant buffer (runtime arrays) read 0.
        constexpr uint32_t lim = kMaxStorageBufferBytes / 16;
        bool big = false;
        for (uint8_t k = 0; k < n; ++k) big |= (boff[k] >> 4) >= lim;
        Src out;
        if (p0.dyn == kNo || (shr != kNo && !big)) {
            bool one = !big;
            for (uint8_t k = 1; k < n; ++k) one &= (boff[k] >> 4) == (boff[0] >> 4);
            for (uint8_t k = 0; k < n; ++k)
                if ((boff[k] >> 4) < lim && (boff[k] >> 4) > max_slot) max_slot = boff[k] >> 4;
            auto csrc_at = [&](uint32_t slot, uint8_t sw) {
                Src s = csrc(buf, slot, sw);
                if (shr != kNo) s.rel = shr, s.rel_comp = shr_c;
                return s;
            };
            uint8_t lane[4] = {0, 0, 0, 0};
            for (uint8_t k = 0; k < n; ++k) lane[k] = static_cast<uint8_t>((boff[k] >> 2) & 3);
            for (uint8_t k = n; k < 4; ++k) lane[k] = lane[n - 1];
            if (one && shr == kNo) {
                out = csrc_at(boff[0] >> 4, swz(lane[0], lane[1], lane[2], lane[3]));
            } else {
                const uint32_t tt = temp();
                uint8_t done = 0;
                for (uint8_t k = 0; k < n; ++k) {
                    if (done & (1u << k)) continue;
                    uint8_t m = 0, sw[4] = {0, 0, 0, 0};
                    for (uint8_t j = k; j < n; ++j)
                        if ((boff[j] >> 4) == (boff[k] >> 4)) m |= static_cast<uint8_t>(1u << j), sw[j] = lane[j];
                    done |= m;
                    if ((boff[k] >> 4) >= lim) emit(Op::kMov, rdst(tt, m), imm_s(0));
                    else emit(Op::kMov, rdst(tt, m), csrc_at(boff[k] >> 4, swz(sw[0], sw[1], sw[2], sw[3])));
                }
                out = rsrc(tt);
            }
        } else {
            // Dynamic offset not known to be vec4 aligned: select each component.
            const uint32_t tt = temp();
            for (uint8_t k = 0; k < n; ++k) {
                const Src byte = op2(Op::kIAdd, 1, rsrc(p0.dyn, swz_rep(p0.dyn_c)), imm_s(boff[k]));
                const Src slot = op2(Op::kUShr, 1, byte, imm_s(4));
                const Src lane = op2(Op::kAnd, 1, op2(Op::kUShr, 1, byte, imm_s(2)), imm_s(3));
                Src c = csrc(buf, 0);
                c.rel = slot.index, c.rel_comp = 0;
                const Src v4 = op1(Op::kMov, 4, c);
                const Src x = sel_comp(v4, lane, 4);
                emit(Op::kMov, rdst(tt, static_cast<uint8_t>(1u << k)), comp(x, 0));
            }
            max_slot = 0;
            out = rsrc(tt);
        }
        srcs_[out_base + it.slot] = out;
    }
    st.resize(st_base);
    if (st.failed()) return fail("out of memory");
    if (max_slot >= (1u << 16)) return fail("buffer offset too large");
    if (buf) {
        if (max_slot + 1 > cbufs_[buf - 1].vec4s) cbufs_[buf - 1].vec4s = max_slot + 1;
    } else if (max_slot + 1 > push_vec4s_) {
        push_vec4s_ = max_slot + 1;
    }
    return ok();
}

} // namespace gpu::shader::spv
