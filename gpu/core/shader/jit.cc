// ISA-agnostic native JIT compiler for GPU shader IR using librivr
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Lowers gpu::shader::Module (all stages, ops, loops, barriers, doubles,
// memory/atomics, relative indexing, and tessellation patches) into rivr SSA IR:
//  - On targets with 16-byte SIMD (FT_VEC, width(IT_VF32) == 16), emits 4-lane
//    IT_VF32/IT_V32 vector IR matching gpu::shader::kLanes == 4.
//  - On all other targets (e.g. scalar RISC-V, i386, SPARC, ARMv7), emits
//    4-lane scalar IT_F32/IT_W IR so rivr's backend performs all per-ISA
//    instruction selection, register allocation, and optimization.

#include "core/shader/jit.h"
#include "core/mem.h"
#include "core/shader/fmath.h"
#include "core/vec.h"

#include "codegen/jit.h"
#include "codegen/target.h"
#include "comp/compile.h"
#include "comp/ir.h"
#include "core/util/jit_target.h"
#include "core/util/jit_vlen.h"

#include <atomic>
#include <memory>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace gpu::shader::jit {
namespace {

using EntryFn = void (*)(RunCtx* ctx);

// Host helper callbacks bound via JitSym (works with -DRIVR_NO_DLOPEN on all targets).
extern "C" {

static void gpu_jit_exp2_4(float* dst, const float* src) {
    for (int i = 0; i < 4; ++i) dst[i] = fmath::exp2(src[i]);
}
static void gpu_jit_log2_4(float* dst, const float* src) {
    for (int i = 0; i < 4; ++i) dst[i] = fmath::log2(src[i]);
}
static void gpu_jit_sin4(float* dst, const float* src) {
    for (int i = 0; i < 4; ++i) dst[i] = fmath::sin(src[i]);
}
static void gpu_jit_cos4(float* dst, const float* src) {
    for (int i = 0; i < 4; ++i) dst[i] = fmath::cos(src[i]);
}
static void gpu_jit_floor4(float* dst, const float* src) {
    for (int i = 0; i < 4; ++i) dst[i] = fmath::floor(src[i]);
}
static void gpu_jit_ceil4(float* dst, const float* src) {
    for (int i = 0; i < 4; ++i) dst[i] = fmath::ceil(src[i]);
}
static void gpu_jit_fract4(float* dst, const float* src) {
    for (int i = 0; i < 4; ++i) dst[i] = fmath::fract(src[i]);
}
static void gpu_jit_trunc4(float* dst, const float* src) {
    for (int i = 0; i < 4; ++i) dst[i] = fmath::trunc(src[i]);
}
static void gpu_jit_round4(float* dst, const float* src) {
    for (int i = 0; i < 4; ++i) dst[i] = fmath::round_even(src[i]);
}
static void gpu_jit_pow4(float* dst, const float* a, const float* b) {
    for (int i = 0; i < 4; ++i) dst[i] = fmath::pow(a[i], b[i]);
}
static void gpu_jit_u2f4(float* dst, const uint32_t* src) {
    for (int i = 0; i < 4; ++i) dst[i] = static_cast<float>(src[i]);
}
static void gpu_jit_f2i4(int32_t* dst, const float* src) {
    for (int i = 0; i < 4; ++i) {
        const float f = src[i];
        if (fmath::isnan(f)) dst[i] = 0;
        else if (f >= 2147483648.0f) dst[i] = 0x7fffffff;
        else if (f <= -2147483648.0f) dst[i] = static_cast<int32_t>(0x80000000u);
        else dst[i] = static_cast<int32_t>(f);
    }
}
static void gpu_jit_f2u4(uint32_t* dst, const float* src) {
    for (int i = 0; i < 4; ++i) {
        const float f = src[i];
        if (!(f > 0.0f)) dst[i] = 0;
        else if (f >= 4294967296.0f) dst[i] = 0xffffffffu;
        else dst[i] = static_cast<uint32_t>(f);
    }
}
static void gpu_jit_idiv4(int32_t* dst, const int32_t* a, const int32_t* b) {
    for (int i = 0; i < 4; ++i) {
        const int32_t y = b[i];
        dst[i] = !y ? 0 : (y == -1 ? static_cast<int32_t>(0u - static_cast<uint32_t>(a[i])) : a[i] / y);
    }
}
static void gpu_jit_udiv4(uint32_t* dst, const uint32_t* a, const uint32_t* b) {
    for (int i = 0; i < 4; ++i) dst[i] = b[i] ? a[i] / b[i] : 0u;
}
static void gpu_jit_imod4(int32_t* dst, const int32_t* a, const int32_t* b) {
    for (int i = 0; i < 4; ++i) {
        const int32_t y = b[i];
        dst[i] = (!y || y == -1) ? 0 : a[i] % y;
    }
}
static void gpu_jit_umod4(uint32_t* dst, const uint32_t* a, const uint32_t* b) {
    for (int i = 0; i < 4; ++i) dst[i] = b[i] ? a[i] % b[i] : 0u;
}
static void gpu_jit_shl4(uint32_t* dst, const uint32_t* a, const uint32_t* b) {
    for (int i = 0; i < 4; ++i) dst[i] = a[i] << (b[i] & 31u);
}
static void gpu_jit_ishr4(int32_t* dst, const int32_t* a, const int32_t* b) {
    for (int i = 0; i < 4; ++i) dst[i] = a[i] >> (b[i] & 31u);
}
static void gpu_jit_ushr4(uint32_t* dst, const uint32_t* a, const uint32_t* b) {
    for (int i = 0; i < 4; ++i) dst[i] = a[i] >> (b[i] & 31u);
}
static void gpu_jit_ddx4(float* dst, const float* src, uint32_t quad) {
    const float d0 = quad ? src[1] - src[0] : 0.0f;
    const float d1 = quad ? src[3] - src[2] : 0.0f;
    dst[0] = d0;
    dst[1] = d0;
    dst[2] = d1;
    dst[3] = d1;
}
static void gpu_jit_ddy4(float* dst, const float* src, uint32_t quad) {
    const float d0 = quad ? src[2] - src[0] : 0.0f;
    const float d1 = quad ? src[3] - src[1] : 0.0f;
    dst[0] = d0;
    dst[1] = d1;
    dst[2] = d0;
    dst[3] = d1;
}
static void gpu_jit_tex(RunCtx* ctx, uint32_t packed_lo, uint32_t packed_hi, uint32_t g, uint32_t exec4,
                        const interp::Reg* a, const interp::Reg* b, const interp::Reg* c, interp::Reg* out) {
    const uint64_t packed = uint64_t{packed_hi} << 32 | packed_lo;
    if (!ctx->tex_fn || !exec4) {
        *out = interp::Reg{};
        return;
    }
    if (ctx->group_ptr) *ctx->group_ptr = g;
    const auto op = static_cast<gpu::shader::Op>(packed & 0xffu);
    const uint8_t unit = static_cast<uint8_t>((packed >> 8) & 0xffu);
    const auto target = static_cast<TexTarget>((packed >> 16) & 0xffu);
    const auto ret = static_cast<TexRet>((packed >> 24) & 0xffu);
    const int8_t off[3] = {
        static_cast<int8_t>((packed >> 32) & 0xffu),
        static_cast<int8_t>((packed >> 40) & 0xffu),
        static_cast<int8_t>((packed >> 48) & 0xffu),
    };
    const interp::TexReq q{op, unit, target, ret, exec4 & 0xfu, ctx->quad != 0, {a, b, c}, out, off};
    ctx->tex_fn(ctx->tex_user, q);
}
static void gpu_jit_mem(RunCtx* ctx, uint32_t packed_lo, uint32_t packed_hi, uint32_t g, uint32_t exec4,
                        const interp::Reg* a, const interp::Reg* b, const interp::Reg* c, interp::Reg* out) {
    const uint64_t packed = uint64_t{packed_hi} << 32 | packed_lo;
    *out = interp::Reg{};
    if (!ctx->mem_fn || !exec4) return;
    if (ctx->group_ptr) *ctx->group_ptr = g;
    const auto op = static_cast<gpu::shader::Op>(packed & 0xffu);
    const uint8_t unit = static_cast<uint8_t>((packed >> 8) & 0xffu);
    const auto target = static_cast<TexTarget>((packed >> 16) & 0xffu);
    const auto ret = static_cast<TexRet>((packed >> 24) & 0xffu);
    const auto atom = static_cast<AtomOp>((packed >> 32) & 0xffu);
    const uint8_t mask = static_cast<uint8_t>((packed >> 40) & 0xfu);
    const interp::MemReq q{op, unit, target, ret, atom, mask, exec4 & 0xfu, {a, b, c}, out};
    ctx->mem_fn(ctx->mem_user, q);
}
static void gpu_jit_emit(RunCtx* ctx, uint32_t exec4, uint32_t end_prim, uint32_t stream, uint32_t g) {
    if (!ctx->emit_fn) return;
    if (ctx->group_ptr) *ctx->group_ptr = g;
    ctx->emit_fn(ctx->emit_user, exec4 << (4 * g), end_prim != 0, static_cast<uint8_t>(stream));
}
static void gpu_jit_interp(RunCtx* ctx, uint32_t op_u, uint32_t input_idx, uint32_t g, const interp::Reg* at,
                           interp::Reg* out) {
    const auto op = static_cast<gpu::shader::Op>(op_u);
    *out = ctx->regs[(ctx->in_base + input_idx) * interp::kGroups + g];
    if (ctx->interp_fn) {
        if (ctx->group_ptr) *ctx->group_ptr = g;
        ctx->interp_fn(ctx->interp_user, op, input_idx, op == gpu::shader::Op::kInterpC ? nullptr : at, out);
    }
}

// Double-precision 4-lane helper: matches interp::doubles() bit-for-bit on all ISAs.
static double load_d(const interp::Reg* r, uint32_t k, uint32_t l, uint8_t dmod) {
    const uint32_t lo = r->v[2 * k][l];
    uint32_t hi = r->v[2 * k + 1][l];
    if (dmod & 1) hi &= 0x7fffffffu;
    if (dmod & 2) hi ^= 0x80000000u;
    const uint64_t u = uint64_t{lo} | (uint64_t{hi} << 32);
    double d = 0.0;
    memcpy(&d, &u, 8);
    return d;
}
static void store_d(interp::Reg* r, uint32_t k, uint32_t l, double v, bool sat) {
    if (sat) v = v > 0.0 ? (v < 1.0 ? v : 1.0) : 0.0;
    uint64_t u = 0;
    memcpy(&u, &v, 8);
    r->v[2 * k][l] = static_cast<uint32_t>(u);
    r->v[2 * k + 1][l] = static_cast<uint32_t>(u >> 32);
}
static void gpu_jit_double4(uint32_t packed_lo, uint32_t packed_hi, const interp::Reg* a, const interp::Reg* b,
                            const interp::Reg* c, interp::Reg* out) {
    const uint64_t packed = uint64_t{packed_hi} << 32 | packed_lo;
    const auto op = static_cast<gpu::shader::Op>(packed & 0xffu);
    const uint8_t dbl = static_cast<uint8_t>((packed >> 8) & 0xffu);
    const uint8_t m0 = static_cast<uint8_t>((packed >> 16) & 3u);
    const uint8_t m1 = static_cast<uint8_t>((packed >> 18) & 3u);
    const uint8_t m2 = static_cast<uint8_t>((packed >> 20) & 3u);
    const bool sat = (dbl & 4u) != 0;
    *out = interp::Reg{};
    for (uint32_t k = 0; k < 2; ++k) {
        if (!(dbl >> k & 1)) continue;
        for (uint32_t l = 0; l < 4; ++l) {
            const double x = double_sources(op) ? load_d(a, k, l, m0) : 0.0;
            const double y = double_sources(op) ? load_d(b, k, l, m1) : 0.0;
            const double z = double_sources(op) ? load_d(c, k, l, m2) : 0.0;
            switch (op) {
            case gpu::shader::Op::kDAdd: store_d(out, k, l, x + y, sat); break;
            case gpu::shader::Op::kDMul: store_d(out, k, l, x * y, sat); break;
            case gpu::shader::Op::kDMad: store_d(out, k, l, x * y + z, sat); break;
            case gpu::shader::Op::kDFma: store_d(out, k, l, fmath::fma(x, y, z), sat); break;
            case gpu::shader::Op::kDDiv: store_d(out, k, l, x / y, sat); break;
            case gpu::shader::Op::kDRcp: store_d(out, k, l, 1.0 / x, sat); break;
            case gpu::shader::Op::kDSqrt: store_d(out, k, l, fmath::sqrt(x), sat); break;
            case gpu::shader::Op::kDRsq: store_d(out, k, l, 1.0 / fmath::sqrt(x), sat); break;
            case gpu::shader::Op::kDMin: store_d(out, k, l, (y < x || x != x) ? y : x, sat); break;
            case gpu::shader::Op::kDMax: store_d(out, k, l, (y > x || x != x) ? y : x, sat); break;
            case gpu::shader::Op::kDFloor: store_d(out, k, l, fmath::floor_d(x), sat); break;
            case gpu::shader::Op::kDCeil: store_d(out, k, l, fmath::ceil_d(x), sat); break;
            case gpu::shader::Op::kDTrunc: store_d(out, k, l, fmath::trunc_d(x), sat); break;
            case gpu::shader::Op::kDRound: store_d(out, k, l, fmath::round_even_d(x), sat); break;
            case gpu::shader::Op::kDFract: store_d(out, k, l, fmath::fract_d(x), sat); break;
            case gpu::shader::Op::kDSign: store_d(out, k, l, x > 0.0 ? 1.0 : x < 0.0 ? -1.0 : 0.0, sat); break;
            case gpu::shader::Op::kF2D: {
                float fv = 0.0f;
                memcpy(&fv, &a->v[k][l], 4);
                store_d(out, k, l, static_cast<double>(fv), sat);
                break;
            }
            case gpu::shader::Op::kI2D: store_d(out, k, l, static_cast<double>(static_cast<int32_t>(a->v[k][l])), sat); break;
            case gpu::shader::Op::kU2D: store_d(out, k, l, static_cast<double>(a->v[k][l]), sat); break;
            case gpu::shader::Op::kDLt: out->v[k][l] = x < y ? ~0u : 0u; break;
            case gpu::shader::Op::kDGe: out->v[k][l] = x >= y ? ~0u : 0u; break;
            case gpu::shader::Op::kDEq: out->v[k][l] = x == y ? ~0u : 0u; break;
            case gpu::shader::Op::kDNe: out->v[k][l] = x != y ? ~0u : 0u; break;
            case gpu::shader::Op::kD2F: {
                float fv = static_cast<float>(x);
                memcpy(&out->v[k][l], &fv, 4);
                break;
            }
            case gpu::shader::Op::kD2I: out->v[k][l] = static_cast<uint32_t>(fmath::d2i(x)); break;
            case gpu::shader::Op::kD2U: out->v[k][l] = fmath::d2u(x); break;
            default: break;
            }
        }
    }
}

// Relative-indexed and tessellation-patch fetch/store helpers.
// kind: 0 = reg rel, 1 = uni rel, 2 = patch read
static void gpu_jit_fetch_rel(RunCtx* ctx, uint32_t g, uint32_t p0_lo, uint32_t p0_hi, uint32_t p1_lo, uint32_t p1_hi,
                              uint32_t* out4) {
    const uint64_t p0 = uint64_t{p0_hi} << 32 | p0_lo;
    const uint64_t p1 = uint64_t{p1_hi} << 32 | p1_lo;
    const uint32_t kind = static_cast<uint32_t>(p0 & 3u);
    const uint32_t sw = static_cast<uint32_t>((p0 >> 2) & 3u);
    const uint32_t rel_comp = static_cast<uint32_t>((p0 >> 4) & 3u);
    const uint32_t stride = static_cast<uint32_t>((p0 >> 8) & 0xffu);
    const uint32_t idx = static_cast<uint32_t>((p0 >> 16) & 0xffffu);
    const uint32_t rel = static_cast<uint32_t>((p0 >> 32) & 0xffffffffu);
    const uint32_t lo = static_cast<uint32_t>(p1 & 0xffffffffu);
    const uint32_t hi = static_cast<uint32_t>((p1 >> 32) & 0xffffffffu);
    for (uint32_t l = 0; l < 4; ++l) {
        if (kind == 2) {
            const uint32_t v = lo + (rel == kNoRel ? 0u : ctx->regs[rel * interp::kGroups + g].v[rel_comp][l]);
            out4[l] = (v < hi && ctx->patch_words) ? ctx->patch_words[(v * ctx->patch_outputs + idx) * 4 + sw] : 0u;
        } else {
            const uint32_t i = idx + ctx->regs[rel * interp::kGroups + g].v[rel_comp][l] * stride;
            const bool ok = i - lo < hi - lo;
            if (!ok) out4[l] = 0u;
            else if (kind == 0) out4[l] = ctx->regs[i * interp::kGroups + g].v[sw][l];
            else out4[l] = ctx->uni[i * 4 + sw];
        }
    }
}

// kind: 0 = reg rel write, 1 = patch write
static void gpu_jit_store_rel(RunCtx* ctx, uint32_t g, uint32_t exec4, uint32_t p0_lo, uint32_t p0_hi, uint32_t p1_lo,
                              uint32_t p1_hi, const uint32_t* val4) {
    const uint64_t p0 = uint64_t{p0_hi} << 32 | p0_lo;
    const uint64_t p1 = uint64_t{p1_hi} << 32 | p1_lo;
    const uint32_t kind = static_cast<uint32_t>(p0 & 3u);
    const uint32_t comp = static_cast<uint32_t>((p0 >> 2) & 3u);
    const uint32_t rel_comp = static_cast<uint32_t>((p0 >> 4) & 3u);
    const uint32_t idx = static_cast<uint32_t>((p0 >> 16) & 0xffffu);
    const uint32_t rel = static_cast<uint32_t>((p0 >> 32) & 0xffffffffu);
    const uint32_t lo = static_cast<uint32_t>(p1 & 0xffffffffu);
    const uint32_t hi = static_cast<uint32_t>((p1 >> 32) & 0xffffffffu);
    for (uint32_t l = 0; l < 4; ++l) {
        if (!(exec4 >> l & 1)) continue;
        if (kind == 1) {
            if (!ctx->patch_words) continue;
            const uint32_t v = hi == 1 ? 0u : ctx->patch_vtx[g * 4 + l];
            if (v < hi) ctx->patch_words[(v * ctx->patch_outputs + idx) * 4 + comp] = val4[l];
        } else {
            const uint32_t i = idx + ctx->regs[rel * interp::kGroups + g].v[rel_comp][l];
            if (i - lo < hi - lo) ctx->regs[i * interp::kGroups + g].v[comp][l] = val4[l];
        }
    }
}

} // extern "C"

struct HelperIds {
    u32 exp2_4 = 0, log2_4 = 0, sin4 = 0, cos4 = 0;
    u32 floor4 = 0, ceil4 = 0, fract4 = 0, trunc4 = 0, round4 = 0;
    u32 pow4 = 0, u2f4 = 0, f2i4 = 0, f2u4 = 0;
    u32 idiv4 = 0, udiv4 = 0, imod4 = 0, umod4 = 0, shl4 = 0, ishr4 = 0, ushr4 = 0;
    u32 ddx4 = 0, ddy4 = 0, tex = 0, mem = 0, emit = 0, interp = 0;
    u32 double4 = 0, fetch_rel = 0, store_rel = 0;
};

static IRFunc* declExt(IRModule& M, const char* name, u8 retTy, std::initializer_list<u8> params) {
    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern(name);
    f->index = M.funcs.n;
    f->retTy = retTy;
    f->retVal = retTy != IT_VOID;
    f->exported = false;
    for (u8 t : params) f->paramTy.push(t);
    f->nparams = f->paramTy.n;
    M.funcs.push(f);
    return f;
}

static bool float_mods(gpu::shader::Op op) {
    const OpClass c = op_info(op).cls;
    if (c == OpClass::kMem) return false;
    if (c == OpClass::kTex) return op != gpu::shader::Op::kTxf && op != gpu::shader::Op::kTxs;
    return c == OpClass::kF || c == OpClass::kAny;
}

static bool float_result(gpu::shader::Op op) {
    if (op >= gpu::shader::Op::kSlt && op <= gpu::shader::Op::kSgt) return false;
    const OpClass c = op_info(op).cls;
    if (c == OpClass::kMem) return false;
    return c == OpClass::kF || c == OpClass::kAny || (c == OpClass::kTex && op != gpu::shader::Op::kTxs);
}

static bool find_cb(const uint32_t* cb_bases, const uint16_t* cb_bindings, const uint32_t* cb_vec4s, uint32_t cb_count,
                    uint16_t binding, uint32_t& base, uint32_t& vec4s) {
    for (uint32_t i = 0; i < cb_count; ++i)
        if (cb_bindings[i] == binding) {
            base = cb_bases[i];
            vec4s = cb_vec4s[i];
            return true;
        }
    return false;
}

static bool array_of(const Module& m, uint32_t idx, uint32_t& lo, uint32_t& hi) {
    for (const TempArray& a : m.arrays)
        if (idx >= a.first && idx - a.first < a.len) {
            lo = a.first;
            hi = a.first + a.len;
            return true;
        }
    return false;
}

// 4-lane value: 1 vector Inst* when use_vec==true, or 4 scalar Inst* when use_vec==false.
struct Lane4 {
    ::Inst* v[4] = {};
    bool valid() const { return v[0] != nullptr; }
};

struct Builder {
    IRFunc* f;
    Block* bb;
    bool use_vec, partial;
    ::Inst* vl = nullptr;
    ::Inst* scratch = nullptr;

    uint32_t nslots() const { return use_vec ? 1u : 4u; }
    u8 fty() const { return use_vec ? IT_VF32 : IT_F32; }
    u8 ity() const { return use_vec ? IT_V32 : IT_W; }

    ::Inst* add(::Inst* i) {
        bb->insts.push(i);
        return i;
    }
    ::Inst* c64(i64 v) { return add(f->newConst(v, IT_W, bb)); }
    // Halves of a 64-bit helper argument: the helpers take two 32-bit words on every ISA
    ::Inst* lo32(uint64_t v) { return c64(static_cast<i64>(v & 0xffffffffu)); }
    ::Inst* hi32(uint64_t v) { return c64(static_cast<i64>(v >> 32)); }
    ::Inst* cf32(float v) {
        uint32_t bits = 0;
        memcpy(&bits, &v, 4);
        return add(f->newConst(static_cast<i64>(bits), IT_F32, bb));
    }
    ::Inst* op1(::Op op, u8 ty, ::Inst* a) { return add(f->newInst(op, ty, bb, IRFunc::zeroLoc, a)); }
    ::Inst* op2(::Op op, u8 ty, ::Inst* a, ::Inst* b) { return add(f->newInst(op, ty, bb, IRFunc::zeroLoc, a, b)); }
    ::Inst* fMinMaxNum(::Op op, u8 ty, ::Inst* a, ::Inst* b) {
        ::Inst* i = f->newInst(op, ty, bb, IRFunc::zeroLoc, a, b);
        i->imm = FMM_NUM;
        return add(i);
    }
    ::Inst* load(u8 ty, u8 size, bool sign, ::Inst* addr) {
        ::Inst* i = f->newInst(::Op::Load, ty, bb, IRFunc::zeroLoc, addr);
        i->size = size;
        i->sign = sign;
        return add(i);
    }
    void store(u8 size, ::Inst* addr, ::Inst* val) {
        ::Inst* i = f->newInst(::Op::Store, IT_VOID, bb, IRFunc::zeroLoc, addr, val);
        i->size = size;
        add(i);
    }
    ::Inst* ptrAdd(::Inst* base, i64 off) { return off == 0 ? base : op2(::Op::Add, IT_W, base, c64(off)); }
    ::Inst* slot(u32 size, u32 align) {
        u32 idx = f->slots.n;
        f->slots.push(Slot{size, align});
        ::Inst* i = f->newInst(::Op::Slot, IT_W, bb);
        i->imm = idx;
        return add(i);
    }
    ::Inst* vlen4() { return jit_vlen4(*this, partial); }
    Lane4 splatF(::Inst* sc) {
        Lane4 r;
        if (use_vec) r.v[0] = op1(::Op::VSplat, IT_VF32, sc);
        else
            for (int i = 0; i < 4; ++i) r.v[i] = sc;
        return r;
    }
    Lane4 splatI(::Inst* sc) {
        Lane4 r;
        if (use_vec) r.v[0] = op1(::Op::VSplat, IT_V32, sc);
        else
            for (int i = 0; i < 4; ++i) r.v[i] = sc;
        return r;
    }
    Lane4 loadF(::Inst* addr) {
        Lane4 r;
        if (use_vec) {
            ::Inst* i = f->newInst(::Op::VLoad, IT_VF32, bb, IRFunc::zeroLoc, addr, vl);
            i->size = 4;
            r.v[0] = add(i);
        } else {
            for (int l = 0; l < 4; ++l) r.v[l] = load(IT_F32, 4, false, ptrAdd(addr, l * 4));
        }
        return r;
    }
    Lane4 loadI(::Inst* addr) {
        Lane4 r;
        if (use_vec) {
            ::Inst* i = f->newInst(::Op::VLoad, IT_V32, bb, IRFunc::zeroLoc, addr, vl);
            i->size = 4;
            r.v[0] = add(i);
        } else {
            for (int l = 0; l < 4; ++l) r.v[l] = load(IT_W, 4, false, ptrAdd(addr, l * 4));
        }
        return r;
    }
    void storeF(::Inst* addr, const Lane4& val) {
        if (use_vec) {
            ::Inst* i = f->newInst(::Op::VStore, IT_VOID, bb, IRFunc::zeroLoc, addr, val.v[0], vl);
            i->size = 4;
            add(i);
        } else {
            for (int l = 0; l < 4; ++l) store(4, ptrAdd(addr, l * 4), val.v[l]);
        }
    }
    void storeI(::Inst* addr, const Lane4& val) {
        if (use_vec) {
            ::Inst* i = f->newInst(::Op::VStore, IT_VOID, bb, IRFunc::zeroLoc, addr, val.v[0], vl);
            i->size = 4;
            add(i);
        } else {
            for (int l = 0; l < 4; ++l) store(4, ptrAdd(addr, l * 4), val.v[l]);
        }
    }
    Lane4 f2iBits(const Lane4& x) {
        if (use_vec) {
            Lane4 r;
            r.v[0] = op1(::Op::Bitcast, IT_V32, x.v[0]);
            return r;
        }
        Lane4 r;
        for (int l = 0; l < 4; ++l) r.v[l] = op1(::Op::Bitcast, IT_W, x.v[l]);
        return r;
    }
    Lane4 i2fBits(const Lane4& x) {
        if (use_vec) {
            Lane4 r;
            r.v[0] = op1(::Op::Bitcast, IT_VF32, x.v[0]);
            return r;
        }
        Lane4 r;
        for (int l = 0; l < 4; ++l) r.v[l] = op1(::Op::Bitcast, IT_F32, x.v[l]);
        return r;
    }
    Lane4 fOp1(::Op op, const Lane4& a) {
        Lane4 r;
        for (uint32_t l = 0; l < nslots(); ++l) r.v[l] = op1(op, fty(), a.v[l]);
        return r;
    }
    // Product rounded before the sum on every ISA (GLSL 4.60 section 4.7.1 allows a fused one)
    Lane4 fMad(const Lane4& a, const Lane4& b, const Lane4& c) { return fOp2(::Op::FAdd, fOp2(::Op::FMul, a, b), c); }
    Lane4 fOp2(::Op op, const Lane4& a, const Lane4& b) {
        Lane4 r;
        for (uint32_t l = 0; l < nslots(); ++l)
            r.v[l] = op2(op, fty(), a.v[l], b.v[l]);
        return r;
    }
    Lane4 fCmp(::Op op, const Lane4& a, const Lane4& b) {
        if (use_vec) {
            Lane4 c;
            c.v[0] = op2(op, IT_VF32, a.v[0], b.v[0]);
            return f2iBits(c);
        }
        Lane4 r;
        for (int l = 0; l < 4; ++l) {
            ::Inst* bit = op2(op, IT_W, a.v[l], b.v[l]);
            r.v[l] = op2(::Op::And, IT_W, op2(::Op::Sub, IT_W, c64(0), bit), c64(static_cast<i64>(0xffffffffu)));
        }
        return r;
    }
    Lane4 iOp1(::Op op, const Lane4& a) {
        Lane4 r;
        for (uint32_t l = 0; l < nslots(); ++l) r.v[l] = op1(op, ity(), a.v[l]);
        return r;
    }
    Lane4 iOp2(::Op op, const Lane4& a, const Lane4& b) {
        Lane4 r;
        for (uint32_t l = 0; l < nslots(); ++l) r.v[l] = op2(op, ity(), a.v[l], b.v[l]);
        return r;
    }
    Lane4 iCmp(::Op op, bool isSigned, const Lane4& a, const Lane4& b) {
        if (use_vec) {
            Lane4 r;
            if (op == ::Op::LtU) {
                ::Inst* signBit = op1(::Op::VSplat, IT_V32, c64(static_cast<i64>(0x80000000u)));
                r.v[0] = op2(::Op::LtS, IT_V32, op2(::Op::Xor, IT_V32, a.v[0], signBit),
                             op2(::Op::Xor, IT_V32, b.v[0], signBit));
            } else {
                r.v[0] = op2(op, IT_V32, a.v[0], b.v[0]);
            }
            return r;
        }
        Lane4 r;
        for (int l = 0; l < 4; ++l) {
            ::Inst* la = a.v[l];
            ::Inst* lb = b.v[l];
            if (isSigned) {
                ::Inst* sa = f->newInst(::Op::SExt, IT_W, bb, IRFunc::zeroLoc, la);
                sa->imm = 32;
                la = add(sa);
                ::Inst* sb = f->newInst(::Op::SExt, IT_W, bb, IRFunc::zeroLoc, lb);
                sb->imm = 32;
                lb = add(sb);
            } else {
                la = op2(::Op::And, IT_W, la, c64(static_cast<i64>(0xffffffffu)));
                lb = op2(::Op::And, IT_W, lb, c64(static_cast<i64>(0xffffffffu)));
            }
            ::Inst* bit = op2(op, IT_W, la, lb);
            r.v[l] = op2(::Op::And, IT_W, op2(::Op::Sub, IT_W, c64(0), bit), c64(static_cast<i64>(0xffffffffu)));
        }
        return r;
    }
    Lane4 selectI(const Lane4& mask, const Lane4& tv, const Lane4& fv) {
        if (use_vec) {
            Lane4 r;
            ::Inst* i = f->newInst(::Op::Select, IT_V32, bb, IRFunc::zeroLoc, mask.v[0], tv.v[0], fv.v[0]);
            r.v[0] = add(i);
            return r;
        }
        Lane4 r;
        for (uint32_t l = 0; l < nslots(); ++l) {
            ::Inst* a = op2(::Op::And, ity(), mask.v[l], tv.v[l]);
            ::Inst* b = op2(::Op::And, ity(), op1(::Op::Not, ity(), mask.v[l]), fv.v[l]);
            r.v[l] = op2(::Op::Or, ity(), a, b);
        }
        return r;
    }
    Lane4 selectF(const Lane4& mask, const Lane4& tv, const Lane4& fv) {
        return i2fBits(selectI(mask, f2iBits(tv), f2iBits(fv)));
    }
    Lane4 f2iSigned(const Lane4& a) {
        Lane4 r;
        for (uint32_t l = 0; l < nslots(); ++l) {
            ::Inst* cv = f->newInst(::Op::FToI, ity(), bb, IRFunc::zeroLoc, a.v[l]);
            cv->sign = true;
            r.v[l] = add(cv);
        }
        return r;
    }
    Lane4 i2f(const Lane4& a) {
        Lane4 r;
        for (uint32_t l = 0; l < nslots(); ++l) {
            ::Inst* x = a.v[l];
            if (!use_vec) {
                ::Inst* sx = f->newInst(::Op::SExt, IT_W, bb, IRFunc::zeroLoc, x);
                sx->imm = 32;
                x = add(sx);
            }
            ::Inst* cv = f->newInst(::Op::IToF, fty(), bb, IRFunc::zeroLoc, x);
            cv->sign = true;
            r.v[l] = add(cv);
        }
        return r;
    }
    void callN(u32 fnIdx, std::initializer_list<::Inst*> args) {
        ::Inst* i = f->newInst(::Op::Call, IT_VOID, bb);
        i->imm = fnIdx;
        for (::Inst* a : args) {
            i->args.push(a);
            a->users.push(i);
        }
        add(i);
    }
    void br(Block* target) {
        ::Inst* i = f->newInst(::Op::Br, IT_VOID, bb);
        i->tgt[0] = target;
        add(i);
        bb->succs.push(target);
        target->preds.push(bb);
    }
    void condBr(::Inst* cond, Block* t, Block* e) {
        ::Inst* i = f->newInst(::Op::CondBr, IT_VOID, bb, IRFunc::zeroLoc, cond);
        i->tgt[0] = t;
        i->tgt[1] = e;
        add(i);
        bb->succs.push(t);
        bb->succs.push(e);
        t->preds.push(bb);
        e->preds.push(bb);
    }
};

// Control flow shape; with barriers or votes the per-group masks live in 16-byte slots of state_regs() registers after the outputs
struct CfShape {
    uint32_t barriers = 0, votes = 0, loop_depth = 0, if_depth = 0;
    bool cf = false, demotes = false;
    uint32_t syncs() const { return barriers + votes; }
    uint32_t slots() const { return 4 + 3 * loop_depth + 2 * if_depth; } // exec, done, kill, iteration and resume words
};

static CfShape cf_shape(const Module& m) {
    CfShape s;
    uint32_t loops = 0, ifs = 0;
    for (const gpu::shader::Inst& in : m.code) {
        switch (in.op) {
        case gpu::shader::Op::kIf:
            s.cf = true;
            if (++ifs > s.if_depth) s.if_depth = ifs;
            break;
        case gpu::shader::Op::kEndIf:
            if (ifs) --ifs;
            break;
        case gpu::shader::Op::kLoop:
            s.cf = true;
            if (++loops > s.loop_depth) s.loop_depth = loops;
            break;
        case gpu::shader::Op::kEndLoop:
            if (loops) --loops;
            break;
        case gpu::shader::Op::kDemote: s.demotes = true; [[fallthrough]];
        case gpu::shader::Op::kKill:
        case gpu::shader::Op::kRet: s.cf = true; break;
        case gpu::shader::Op::kBarrier: ++s.barriers; break;
        case gpu::shader::Op::kVoteAny: ++s.votes; break;
        default: break;
        }
    }
    s.cf |= s.syncs() != 0;
    return s;
}

static bool emit_shader(IRModule& M, bool use_vec, bool partial, u8 fround_mask, bool has_ftoi_cvt, bool has_fmm_num, bool has_vshuffle, bool is64, const Module& m,
                        const uint32_t* cb_bases, const uint16_t* cb_bindings, const uint32_t* cb_vec4s,
                        uint32_t cb_count, uint32_t vertices, const HelperIds& H) {
    if (m.code.size() > kMaxCode) return false;

    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern("gpu_shader_entry");
    f->index = M.funcs.n;
    f->retTy = IT_VOID;
    f->retVal = false;
    f->exported = true;
    f->paramTy.push(IT_W);
    f->nparams = 1;
    M.funcs.push(f);

    const uint32_t nin = static_cast<uint32_t>(m.inputs.size());
    const uint32_t in_base = m.temps;
    const uint32_t out_base = in_base + nin * vertices;
    const uint32_t total_regs = out_base + static_cast<uint32_t>(m.outputs.size());
    if (m.temps > 0xFFFFu || nin > 255u || total_regs > 0xFFFFu || total_regs < out_base || out_base < in_base) return false;
    for (const gpu::shader::Inst& in : m.code) {
        for (const Src& s : in.src) {
            if (s.rel != kNoRel && s.rel >= total_regs) return false;
            if (s.file == File::kTemp && s.index > 0xFFFFu) return false;
            if (s.file == File::kOutput && s.index > 0xFFFFu) return false;
            if (s.file == File::kConst && s.rel != kNoRel) {
                uint32_t cb_b = 0, cb_v = 0;
                if (find_cb(cb_bases, cb_bindings, cb_vec4s, cb_count, s.buf, cb_b, cb_v) &&
                    (cb_b > 0xFFFFu || s.index > 0xFFFFu - cb_b)) return false;
            }
        }
        if (in.dst.rel != kNoRel && (in.dst.rel >= total_regs || in.dst.index > 0xFFFFu)) return false;
    }
    const bool is_tcs = m.stage == Stage::kTessCtrl;
    const bool has_vtx_arr = vertex_arrays(m.stage);

    const CfShape shape = cf_shape(m);
    const bool has_cf = shape.cf;
    const uint32_t num_barriers = shape.barriers, num_sync = shape.syncs();

    // Create entry, group loop, and exit blocks.
    Block* bEntry = f->newBlock(nullptr);
    Block* bLoop = f->newBlock(nullptr);
    Block* bBody = f->newBlock(nullptr);
    Block* bNextG = f->newBlock(nullptr);
    Block* bExit = f->newBlock(nullptr);

    // Resume blocks of barriers and votes in program order, which bBody dispatches to by the group's resume word
    ::Vec<Block*> syncResume;
    ::Vec<uint8_t> syncVote;
    if (num_sync) {
        syncResume.resize(num_sync), syncVote.resize(num_sync);
        uint32_t i = 0;
        for (const gpu::shader::Inst& in : m.code)
            if (in.op == gpu::shader::Op::kBarrier || in.op == gpu::shader::Op::kVoteAny)
                syncResume[i] = f->newBlock(nullptr), syncVote[i++] = in.op == gpu::shader::Op::kVoteAny;
    }

    Builder B{f, bEntry, use_vec, partial};
    ::Inst* ctxPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    ctxPtr->imm = 0;

    ::Inst* regsBase = B.load(IT_W, sizeof(void*), false, B.ptrAdd(ctxPtr, offsetof(RunCtx, regs)));
    ::Inst* uniBase = B.load(IT_W, sizeof(void*), false, B.ptrAdd(ctxPtr, offsetof(RunCtx, uni)));
    ::Inst* lanesWord = B.load(IT_W, 4, false, B.ptrAdd(ctxPtr, offsetof(RunCtx, lanes)));
    ::Inst* ngWord = B.load(IT_W, 4, false, B.ptrAdd(ctxPtr, offsetof(RunCtx, ng)));
    ::Inst* quadWord = B.load(IT_W, 4, false, B.ptrAdd(ctxPtr, offsetof(RunCtx, quad)));
    ::Inst* barriersFlag = num_barriers ? B.load(IT_W, 4, false, B.ptrAdd(ctxPtr, offsetof(RunCtx, barriers))) : nullptr;
    ::Inst* barrierIdIn = num_sync ? B.load(IT_W, 4, false, B.ptrAdd(ctxPtr, offsetof(RunCtx, barrier_id))) : nullptr;

    // Clear waiting flag on entry.
    B.store(4, B.ptrAdd(ctxPtr, offsetof(RunCtx, waiting)), B.c64(0));

    ::Inst* scratchA = B.slot(64, 16);
    ::Inst* scratchB = B.slot(64, 16);
    ::Inst* scratchC = B.slot(64, 16);
    ::Inst* scratchR = B.slot(64, 16);
    B.scratch = scratchR;

    // Memory-backed CF state (valid across loop back-edges and blocks): stack slots, or with barriers or votes registers
    // of the group after the outputs, so a resume continues with the masks the group had at its barrier or vote.
    struct CfSlot {
        ::Inst* stack = nullptr;
        i64 off = 0;
    };
    uint32_t nextCf = 0;
    auto cfSlot = [&]() -> CfSlot {
        const uint32_t s = nextCf++;
        if (!num_sync) return {B.slot(16, 16), 0};
        return {nullptr, static_cast<i64>(total_regs + s / 4) * static_cast<i64>(interp::kGroups * sizeof(interp::Reg)) +
                             static_cast<i64>(s % 4 * 16)};
    };
    ::Inst* regsG = nullptr;
    auto at = [&](const CfSlot& s) -> ::Inst* { return s.stack ? s.stack : B.ptrAdd(regsG, s.off); };

    CfSlot execSlot, doneSlot, killSlot, wordSlot;
    if (has_cf) execSlot = cfSlot(), doneSlot = cfSlot(), killSlot = cfSlot(), wordSlot = cfSlot();
    // instructions of repeated loop bodies at +0, resume word at +4: 0 fresh, 1..N waiting at barrier or vote N,
    // N + 1 finished; the channels a waiting vote counts at +8
    auto iterAddr = [&]() { return at(wordSlot); };
    auto resumeAddr = [&]() { return B.ptrAdd(at(wordSlot), 4); };
    auto voteAddr = [&]() { return B.ptrAdd(at(wordSlot), 8); };
    ::Vec<CfSlot> loopSavedSlot, loopBreakSlot, loopContSlot, ifSavedSlot, ifAltSlot;
    loopSavedSlot.resize(shape.loop_depth), loopBreakSlot.resize(shape.loop_depth), loopContSlot.resize(shape.loop_depth);
    ifSavedSlot.resize(shape.if_depth), ifAltSlot.resize(shape.if_depth);
    for (uint32_t d = 0; d < shape.loop_depth; ++d)
        loopSavedSlot[d] = cfSlot(), loopBreakSlot[d] = cfSlot(), loopContSlot[d] = cfSlot();
    for (uint32_t d = 0; d < shape.if_depth; ++d) ifSavedSlot[d] = cfSlot(), ifAltSlot[d] = cfSlot();
    if (has_cf && nextCf != shape.slots()) return false;

    ::Inst* killedAccSlot = has_cf ? B.slot(4, 4) : nullptr;
    if (has_cf) B.store(4, killedAccSlot, B.c64(0));
    ::Inst* loopInstsSlot = has_cf ? B.slot(4, 4) : nullptr;
    if (has_cf) B.store(4, loopInstsSlot, B.c64(0));
    ::Inst* waitSlot = num_barriers ? B.slot(4, 4) : nullptr;
    if (num_barriers) B.store(4, waitSlot, B.c64(0));
    // The vote all groups waiting at it continue from in this pass (0: none), and its result over their channels
    ::Inst* relSlot = shape.votes ? B.slot(4, 4) : nullptr;
    ::Inst* voteSlot = shape.votes ? B.slot(4, 4) : nullptr;
    if (shape.votes) B.store(4, relSlot, B.c64(0)), B.store(4, voteSlot, B.c64(0));

    ::Inst* gSlot = B.slot(4, 4);
    B.store(4, gSlot, B.c64(0));
    B.br(bLoop);

    B.bb = bLoop;
    ::Inst* gVal = B.load(IT_W, 4, false, gSlot);
    ::Inst* condLoop = B.op2(::Op::LtU, IT_W, gVal, ngWord);
    B.condBr(condLoop, bBody, bExit);

    B.bb = bBody;
    if (use_vec) B.vl = B.vlen4();
    ::Inst* gOff = B.op2(::Op::Shl, IT_W, gVal, B.c64(6));
    regsG = B.op2(::Op::Add, IT_W, regsBase, gOff);

    // Helper lambdas that materialize constants in the CURRENT block (safe across CFG blocks!).
    auto getVfZero = [&]() { return B.splatF(B.cf32(0.0f)); };
    auto getVfOne = [&]() { return B.splatF(B.cf32(1.0f)); };
    auto getViZero = [&]() { return B.splatI(B.c64(0)); };
    auto getViAll = [&]() { return B.splatI(B.c64(static_cast<i64>(0xffffffffu))); };
    auto getViAbsMask = [&]() { return B.splatI(B.c64(0x7fffffff)); };
    auto getViSignBit = [&]() { return B.splatI(B.c64(static_cast<i64>(0x80000000u))); };

    auto loadExec = [&]() -> Lane4 { return has_cf ? B.loadI(at(execSlot)) : getViAll(); };
    auto loadDone = [&]() -> Lane4 { return has_cf ? B.loadI(at(doneSlot)) : getViZero(); };
    auto loadKill = [&]() -> Lane4 { return has_cf ? B.loadI(at(killSlot)) : getViZero(); };
    auto storeExec = [&](const Lane4& v) {
        if (has_cf) B.storeI(at(execSlot), v);
    };
    auto storeDone = [&](const Lane4& v) {
        if (has_cf) B.storeI(at(doneSlot), v);
    };
    auto storeKill = [&](const Lane4& v) {
        if (has_cf) B.storeI(at(killSlot), v);
    };

    // A resumed group continues at its own barrier with its saved state, or at the vote released in this pass; a
    // finished or still waiting one only counts its kills.
    if (num_sync) {
        Block* bFresh = f->newBlock(nullptr);
        Block* bResume = f->newBlock(nullptr);
        ::Inst* rel = shape.votes ? B.load(IT_W, 4, false, relSlot) : B.c64(0);
        ::Inst* fresh = B.op2(::Op::Eq, IT_W, B.op2(::Op::Or, IT_W, barrierIdIn, rel), B.c64(0));
        B.condBr(fresh, bFresh, bResume);
        B.bb = bResume;
        ::Inst* rid = B.load(IT_W, 4, false, resumeAddr());
        for (uint32_t si = 0; si < num_sync; ++si) {
            Block* bNext = (si + 1 < num_sync) ? f->newBlock(nullptr) : bNextG;
            ::Inst* go = B.op2(::Op::And, IT_W, B.op2(::Op::Eq, IT_W, rid, B.c64(si + 1)),
                               B.op2(::Op::Eq, IT_W, rel, B.c64(syncVote[si] ? si + 1 : 0)));
            B.condBr(go, syncResume[si], bNext);
            B.bb = bNext;
        }
        B.bb = bFresh;
        if (use_vec) B.vl = B.vlen4();
    }

    if (has_cf) {
        ::Inst* shift = B.op2(::Op::Shl, IT_W, gVal, B.c64(2));
        ::Inst* e4 = B.op2(::Op::ShrL, IT_W, lanesWord, shift);
        for (int l = 0; l < 4; ++l) {
            ::Inst* bit = B.op2(::Op::And, IT_W, B.op2(::Op::ShrL, IT_W, e4, B.c64(l)), B.c64(1));
            ::Inst* mv = B.op2(::Op::And, IT_W, B.op2(::Op::Sub, IT_W, B.c64(0), bit), B.c64(static_cast<i64>(0xffffffffu)));
            B.store(4, B.ptrAdd(at(execSlot), l * 4), mv);
            B.store(4, B.ptrAdd(at(killSlot), l * 4), B.c64(0));
        }
        storeDone(B.iOp1(::Op::Not, loadExec()));
        B.store(4, iterAddr(), B.c64(0));
    }

    // Per-register-component SSA cache within a basic block (flushed/invalidated at loops & barriers).
    struct CacheSlot {
        Lane4 vf;
        Lane4 vi;
        bool dirty = false;
    };
    Vec<CacheSlot> cache;
    if (!cache.resize(size_t{total_regs} * 4)) return false;

    auto regAddr = [&](uint32_t regIdx, uint32_t comp) -> ::Inst* {
        const i64 off = static_cast<i64>(regIdx) * static_cast<i64>(interp::kGroups * sizeof(interp::Reg)) +
                        static_cast<i64>(comp * 16);
        return B.ptrAdd(regsG, off);
    };

    auto loadRegF = [&](uint32_t regIdx, uint32_t comp) -> Lane4 {
        CacheSlot& cs = cache[regIdx * 4 + comp];
        if (cs.vf.valid()) return cs.vf;
        if (cs.vi.valid()) {
            cs.vf = B.i2fBits(cs.vi);
            return cs.vf;
        }
        cs.vf = B.loadF(regAddr(regIdx, comp));
        return cs.vf;
    };
    auto loadRegI = [&](uint32_t regIdx, uint32_t comp) -> Lane4 {
        CacheSlot& cs = cache[regIdx * 4 + comp];
        if (cs.vi.valid()) return cs.vi;
        if (cs.vf.valid()) {
            cs.vi = B.f2iBits(cs.vf);
            return cs.vi;
        }
        cs.vi = B.loadI(regAddr(regIdx, comp));
        return cs.vi;
    };
    auto flushRange = [&](uint32_t firstReg, uint32_t endReg, bool invalidate) {
        for (uint32_t r = firstReg; r < endReg; ++r) {
            for (uint32_t c = 0; c < 4; ++c) {
                CacheSlot& cs = cache[r * 4 + c];
                if (cs.dirty) {
                    if (cs.vf.valid()) B.storeF(regAddr(r, c), cs.vf);
                    else if (cs.vi.valid()) B.storeI(regAddr(r, c), cs.vi);
                    cs.dirty = false;
                }
                if (invalidate) {
                    cs.vf = Lane4{};
                    cs.vi = Lane4{};
                }
            }
        }
    };

    auto regIndexOf = [&](File file, uint32_t idx, uint16_t buf = 0) -> uint32_t {
        if (file == File::kTemp) return idx;
        if (file == File::kInput) return in_base + (has_vtx_arr ? buf * nin : 0u) + idx;
        return out_base + idx;
    };

    auto computeExec4 = [&]() -> ::Inst* {
        if (has_cf) {
            ::Inst* exec4 = B.c64(0);
            for (int l = 0; l < 4; ++l) {
                ::Inst* w = B.load(IT_W, 4, false, B.ptrAdd(at(execSlot), l * 4));
                ::Inst* bit = B.op2(::Op::Shl, IT_W, B.op2(::Op::And, IT_W, w, B.c64(1)), B.c64(l));
                exec4 = B.op2(::Op::Or, IT_W, exec4, bit);
            }
            return exec4;
        }
        ::Inst* shift = B.op2(::Op::Shl, IT_W, gVal, B.c64(2));
        return B.op2(::Op::And, IT_W, B.op2(::Op::ShrL, IT_W, lanesWord, shift), B.c64(0xf));
    };
    // Lanes whose stores and atomics count: demoted helpers only read
    auto storeExec4 = [&]() -> ::Inst* {
        ::Inst* e4 = computeExec4();
        if (!shape.demotes) return e4;
        for (int l = 0; l < 4; ++l) {
            ::Inst* w = B.load(IT_W, 4, false, B.ptrAdd(at(killSlot), l * 4));
            e4 = B.op2(::Op::And, IT_W, e4, B.op1(::Op::Not, IT_W, B.op2(::Op::Shl, IT_W, B.op2(::Op::And, IT_W, w, B.c64(1)), B.c64(l))));
        }
        return e4;
    };

    auto fetchRawI = [&](const Src& s, uint32_t sw) -> Lane4 {
        switch (s.file) {
        case File::kNone: return getViZero();
        case File::kTemp:
            if (s.rel == kNoRel) return loadRegI(s.index, sw);
            {
                uint32_t lo = 0, hi = 0;
                if (!array_of(m, s.index, lo, hi)) return getViZero();
                flushRange(0, total_regs, false);
                const uint64_t p0 = 0ull | (uint64_t{sw} << 2) | (uint64_t{s.rel_comp & 3u} << 4) | (1ull << 8) |
                                    (uint64_t{s.index} << 16) | (uint64_t{s.rel} << 32);
                const uint64_t p1 = uint64_t{lo} | (uint64_t{hi} << 32);
                B.callN(H.fetch_rel, {ctxPtr, gVal, B.lo32(p0), B.hi32(p0), B.lo32(p1), B.hi32(p1), scratchR});
                return B.loadI(scratchR);
            }
        case File::kInput:
            if (s.rel == kNoRel) return loadRegI(regIndexOf(File::kInput, s.index, s.buf), sw);
            {
                flushRange(0, total_regs, false);
                const uint32_t baseIdx = in_base + s.buf * nin + s.index;
                const uint64_t p0 = 0ull | (uint64_t{sw} << 2) | (uint64_t{s.rel_comp & 3u} << 4) |
                                    (uint64_t{nin} << 8) | (uint64_t{baseIdx} << 16) | (uint64_t{s.rel} << 32);
                const uint64_t p1 = uint64_t{in_base} | (uint64_t{out_base} << 32);
                B.callN(H.fetch_rel, {ctxPtr, gVal, B.lo32(p0), B.hi32(p0), B.lo32(p1), B.hi32(p1), scratchR});
                return B.loadI(scratchR);
            }
        case File::kOutput:
            if (is_tcs) {
                flushRange(0, total_regs, false);
                const uint32_t hi = patch_io(m.outputs[s.index].sem) ? 1u : m.patch_vertices;
                const uint64_t p0 = 2ull | (uint64_t{sw} << 2) | (uint64_t{s.rel_comp & 3u} << 4) |
                                    (uint64_t{s.index} << 16) | (uint64_t{s.rel} << 32);
                const uint64_t p1 = uint64_t{s.buf} | (uint64_t{hi} << 32);
                B.callN(H.fetch_rel, {ctxPtr, gVal, B.lo32(p0), B.hi32(p0), B.lo32(p1), B.hi32(p1), scratchR});
                return B.loadI(scratchR);
            }
            return loadRegI(out_base + s.index, sw);
        case File::kImm: {
            const uint32_t idx = s.index * 4 + sw;
            const uint32_t bits = idx < m.imm.size() ? m.imm[idx] : 0u;
            return B.splatI(B.c64(static_cast<i64>(bits)));
        }
        case File::kConst: {
            uint32_t base = 0, vec4s = 0;
            if (!find_cb(cb_bases, cb_bindings, cb_vec4s, cb_count, s.buf, base, vec4s)) return getViZero();
            if (s.rel == kNoRel) {
                const i64 off = static_cast<i64>((base + s.index) * 4 + sw) * 4;
                return B.splatI(B.load(IT_W, 4, false, B.ptrAdd(uniBase, off)));
            }
            flushRange(0, total_regs, false);
            const uint64_t p0 = 1ull | (uint64_t{sw} << 2) | (uint64_t{s.rel_comp & 3u} << 4) | (1ull << 8) |
                                (uint64_t{base + s.index} << 16) | (uint64_t{s.rel} << 32);
            const uint64_t p1 = uint64_t{base} | (uint64_t{base + vec4s} << 32);
            B.callN(H.fetch_rel, {ctxPtr, gVal, B.lo32(p0), B.hi32(p0), B.lo32(p1), B.hi32(p1), scratchR});
            return B.loadI(scratchR);
        }
        }
        return getViZero();
    };

    auto fetchF = [&](const Src& s, uint32_t comp, bool mods) -> Lane4 {
        const uint32_t sw = swz_comp(s.swizzle, static_cast<uint8_t>(comp));
        Lane4 v;
        if (s.file == File::kNone) {
            v = getVfZero();
        } else if ((s.file == File::kTemp || s.file == File::kInput || (s.file == File::kOutput && !is_tcs)) &&
                   s.rel == kNoRel) {
            v = loadRegF(regIndexOf(s.file, s.index, s.buf), sw);
        } else if (s.file == File::kImm) {
            const uint32_t idx = s.index * 4 + sw;
            const uint32_t bits = idx < m.imm.size() ? m.imm[idx] : 0u;
            float fv = 0.0f;
            memcpy(&fv, &bits, 4);
            v = B.splatF(B.cf32(fv));
        } else if (s.file == File::kConst && s.rel == kNoRel) {
            uint32_t base = 0, vec4s = 0;
            if (!find_cb(cb_bases, cb_bindings, cb_vec4s, cb_count, s.buf, base, vec4s)) v = getVfZero();
            else {
                const i64 off = static_cast<i64>((base + s.index) * 4 + sw) * 4;
                v = B.splatF(B.load(IT_F32, 4, false, B.ptrAdd(uniBase, off)));
            }
        } else {
            v = B.i2fBits(fetchRawI(s, sw));
        }
        if (mods && (s.abs || s.neg)) {
            if (s.abs) v = B.fOp1(::Op::FAbs, v);
            if (s.neg) v = B.fOp1(::Op::FNeg, v);
        }
        return v;
    };

    auto fetchI = [&](const Src& s, uint32_t comp, bool mods) -> Lane4 {
        const uint32_t sw = swz_comp(s.swizzle, static_cast<uint8_t>(comp));
        Lane4 v = fetchRawI(s, sw);
        if (mods && (s.abs || s.neg)) {
            if (s.abs) v = B.iOp2(::Op::And, v, getViAbsMask());
            if (s.neg) v = B.iOp2(::Op::Xor, v, getViSignBit());
        }
        return v;
    };

    auto storeDstI = [&](const Dst& d, uint32_t comp, const Lane4& val) {
        if (d.file == File::kNone) return;
        if (d.file == File::kOutput && is_tcs) {
            const uint32_t hi = patch_io(m.outputs[d.index].sem) ? 1u : m.patch_vertices;
            B.storeI(scratchR, val);
            const uint64_t p0 = 1ull | (uint64_t{comp} << 2) | (uint64_t{d.index} << 16);
            const uint64_t p1 = uint64_t{hi} << 32;
            B.callN(H.store_rel, {ctxPtr, gVal, computeExec4(), B.lo32(p0), B.hi32(p0), B.lo32(p1), B.hi32(p1), scratchR});
            return;
        }
        if (d.file == File::kTemp && d.rel != kNoRel) {
            uint32_t lo = 0, hi = 0;
            if (!array_of(m, d.index, lo, hi)) return;
            flushRange(lo, hi, true);
            flushRange(d.rel, d.rel + 1, false);
            B.storeI(scratchR, val);
            const uint64_t p0 = 0ull | (uint64_t{comp} << 2) | (uint64_t{d.rel_comp & 3u} << 4) |
                                (uint64_t{d.index} << 16) | (uint64_t{d.rel} << 32);
            const uint64_t p1 = uint64_t{lo} | (uint64_t{hi} << 32);
            B.callN(H.store_rel, {ctxPtr, gVal, computeExec4(), B.lo32(p0), B.hi32(p0), B.lo32(p1), B.hi32(p1), scratchR});
            return;
        }
        const uint32_t ri = regIndexOf(d.file, d.index);
        CacheSlot& cs = cache[ri * 4 + comp];
        if (has_cf) {
            cs.vi = B.selectI(loadExec(), val, loadRegI(ri, comp));
            cs.vf = Lane4{};
            cs.dirty = true;
        } else {
            cs.vi = val;
            cs.vf = Lane4{};
            cs.dirty = true;
        }
    };

    // As on the GPUs: min and max of a NaN give the other operand (IEEE minNum/maxNum), sat of a NaN 0.
    auto fMinMax = [&](bool max, const Lane4& a, const Lane4& b) {
        if (!use_vec && has_fmm_num) {
            Lane4 r;
            for (int l = 0; l < 4; ++l) r.v[l] = B.fMinMaxNum(max ? ::Op::FMax : ::Op::FMin, IT_F32, a.v[l], b.v[l]);
            return r;
        }
        const Lane4 take = B.iOp2(::Op::Or, max ? B.fCmp(::Op::FLt, a, b) : B.fCmp(::Op::FLt, b, a), B.fCmp(::Op::FNe, a, a));
        return B.i2fBits(B.selectI(take, B.f2iBits(b), B.f2iBits(a)));
    };
    auto storeDstF = [&](const Dst& d, uint32_t comp, Lane4 val, bool sat) {
        if (d.file == File::kNone) return;
        if (sat) val = B.i2fBits(B.selectI(B.fCmp(::Op::FLt, getVfZero(), val), B.f2iBits(B.fOp2(::Op::FMin, val, getVfOne())), getViZero()));
        if ((d.file == File::kOutput && is_tcs) || (d.file == File::kTemp && d.rel != kNoRel)) {
            storeDstI(d, comp, B.f2iBits(val));
            return;
        }
        const uint32_t ri = regIndexOf(d.file, d.index);
        CacheSlot& cs = cache[ri * 4 + comp];
        if (has_cf) {
            cs.vi = B.selectI(loadExec(), B.f2iBits(val), loadRegI(ri, comp));
            cs.vf = Lane4{};
            cs.dirty = true;
        } else {
            cs.vf = val;
            cs.vi = Lane4{};
            cs.dirty = true;
        }
    };

    auto callUnaryF = [&](u32 fnIdx, const Lane4& x) -> Lane4 {
        B.storeF(scratchA, x);
        B.callN(fnIdx, {scratchR, scratchA});
        return B.loadF(scratchR);
    };
    auto callBinaryF = [&](u32 fnIdx, const Lane4& x, const Lane4& y) -> Lane4 {
        B.storeF(scratchA, x);
        B.storeF(scratchB, y);
        B.callN(fnIdx, {scratchR, scratchA, scratchB});
        return B.loadF(scratchR);
    };
    auto callBinaryI = [&](u32 fnIdx, const Lane4& x, const Lane4& y) -> Lane4 {
        B.storeI(scratchA, x);
        B.storeI(scratchB, y);
        B.callN(fnIdx, {scratchR, scratchA, scratchB});
        return B.loadI(scratchR);
    };

    struct IfFrame {
        uint32_t depth;
        Block* elseOrEnd;
        Block* endBlock;
        bool hasElse;
    };
    ::Vec<IfFrame> ifStack;
    struct LoopFrame {
        Block* head;
        uint32_t depth, start;
    };
    ::Vec<LoopFrame> loopStack;
    uint32_t nextSync = 0;

    for (const gpu::shader::Inst& in : m.code) {
        const OpInfo& oi = op_info(in.op);
        const uint8_t dm = double_result(in.op) ? double_words(in.dst.mask & kMaskAll) : (in.dst.mask & kMaskAll);
        const bool mods = float_mods(in.op);
        const bool sat = in.dst.sat && float_result(in.op);

        Lane4 resF[4];
        Lane4 resI[4];
        bool writeF = false, writeI = false;

        if (oi.cls == OpClass::kD) {
            const uint8_t dbl = static_cast<uint8_t>(((in.dst.mask & 3u)) | (in.dst.sat ? 4u : 0u));
            const uint8_t m0 = static_cast<uint8_t>((in.src[0].abs ? 1 : 0) | (in.src[0].neg ? 2 : 0));
            const uint8_t m1 = static_cast<uint8_t>((in.src[1].abs ? 1 : 0) | (in.src[1].neg ? 2 : 0));
            const uint8_t m2 = static_cast<uint8_t>((in.src[2].abs ? 1 : 0) | (in.src[2].neg ? 2 : 0));
            const bool inlineD =
                is64 && (in.op == gpu::shader::Op::kDAdd || in.op == gpu::shader::Op::kDMul ||
                         in.op == gpu::shader::Op::kDMad || in.op == gpu::shader::Op::kDDiv ||
                         in.op == gpu::shader::Op::kDRcp || in.op == gpu::shader::Op::kDSqrt ||
                         in.op == gpu::shader::Op::kDRsq || in.op == gpu::shader::Op::kDMin ||
                         in.op == gpu::shader::Op::kDMax || in.op == gpu::shader::Op::kDLt ||
                         in.op == gpu::shader::Op::kDGe || in.op == gpu::shader::Op::kDEq ||
                         in.op == gpu::shader::Op::kDNe || in.op == gpu::shader::Op::kF2D ||
                         in.op == gpu::shader::Op::kI2D || in.op == gpu::shader::Op::kD2F);
            for (uint32_t sIdx = 0; sIdx < oi.srcs; ++sIdx) {
                const uint8_t sw = double_sources(in.op) ? double_swizzle(in.src[sIdx].swizzle) : in.src[sIdx].swizzle;
                ::Inst* dstScratch = sIdx == 0 ? scratchA : sIdx == 1 ? scratchB : scratchC;
                for (uint32_t c = 0; c < 4; ++c) {
                    const uint32_t sc = swz_comp(sw, static_cast<uint8_t>(c));
                    B.storeI(B.ptrAdd(dstScratch, c * 16), fetchRawI(in.src[sIdx], sc));
                }
            }
            if (inlineD) {
                auto cf64 = [&](double v) -> ::Inst* {
                    uint64_t u = 0;
                    memcpy(&u, &v, 8);
                    return B.add(f->newConst(static_cast<i64>(u), IT_F64, B.bb));
                };
                auto loadD = [&](::Inst* base, uint32_t k, uint32_t l, uint8_t dmod) -> ::Inst* {
                    ::Inst* lo = B.load(IT_W, 4, false, B.ptrAdd(base, (2 * k) * 16 + l * 4));
                    ::Inst* hi = B.load(IT_W, 4, false, B.ptrAdd(base, (2 * k + 1) * 16 + l * 4));
                    if (dmod & 1) hi = B.op2(::Op::And, IT_W, hi, B.c64(0x7fffffff));
                    if (dmod & 2) hi = B.op2(::Op::Xor, IT_W, hi, B.c64(static_cast<i64>(0x80000000u)));
                    ::Inst* u64 = B.op2(::Op::Or, IT_W, lo, B.op2(::Op::Shl, IT_W, hi, B.c64(32)));
                    return B.op1(::Op::Bitcast, IT_F64, u64);
                };
                auto storeD = [&](uint32_t k, uint32_t l, ::Inst* dv) {
                    // FMax and FMin take their second operand for a NaN: sat of a NaN is 0
                    if (dbl & 4u) dv = B.op2(::Op::FMin, IT_F64, B.op2(::Op::FMax, IT_F64, dv, cf64(0.0)), cf64(1.0));
                    ::Inst* u64 = B.op1(::Op::Bitcast, IT_W, dv);
                    B.store(4, B.ptrAdd(scratchR, (2 * k) * 16 + l * 4), u64);
                    B.store(4, B.ptrAdd(scratchR, (2 * k + 1) * 16 + l * 4), B.op2(::Op::ShrL, IT_W, u64, B.c64(32)));
                };
                // DMin and DMax as fMinMax: y where it is less (greater) or x is a NaN
                auto minMaxD = [&](bool max, ::Inst* x, ::Inst* y) -> ::Inst* {
                    if (has_fmm_num) return B.fMinMaxNum(max ? ::Op::FMax : ::Op::FMin, IT_F64, x, y);
                    ::Inst* take = B.op2(::Op::Or, IT_W, B.op2(::Op::FLt, IT_W, max ? x : y, max ? y : x), B.op2(::Op::FNe, IT_W, x, x));
                    ::Inst* m = B.op2(::Op::Sub, IT_W, B.c64(0), take);
                    ::Inst* r = B.op2(::Op::Or, IT_W, B.op2(::Op::And, IT_W, m, B.op1(::Op::Bitcast, IT_W, y)),
                                      B.op2(::Op::And, IT_W, B.op1(::Op::Not, IT_W, m), B.op1(::Op::Bitcast, IT_W, x)));
                    return B.op1(::Op::Bitcast, IT_F64, r);
                };
                for (uint32_t k = 0; k < 2; ++k) {
                    if (!(dbl >> k & 1)) continue;
                    for (uint32_t l = 0; l < 4; ++l) {
                        ::Inst* x = double_sources(in.op) ? loadD(scratchA, k, l, m0) : nullptr;
                        ::Inst* y = (double_sources(in.op) && oi.srcs >= 2) ? loadD(scratchB, k, l, m1) : nullptr;
                        ::Inst* z = (double_sources(in.op) && oi.srcs >= 3) ? loadD(scratchC, k, l, m2) : nullptr;
                        switch (in.op) {
                        case gpu::shader::Op::kDAdd: storeD(k, l, B.op2(::Op::FAdd, IT_F64, x, y)); break;
                        case gpu::shader::Op::kDMul: storeD(k, l, B.op2(::Op::FMul, IT_F64, x, y)); break;
                        case gpu::shader::Op::kDMad: storeD(k, l, B.op2(::Op::FAdd, IT_F64, B.op2(::Op::FMul, IT_F64, x, y), z)); break;
                        case gpu::shader::Op::kDDiv: storeD(k, l, B.op2(::Op::FDiv, IT_F64, x, y)); break;
                        case gpu::shader::Op::kDRcp: storeD(k, l, B.op2(::Op::FDiv, IT_F64, cf64(1.0), x)); break;
                        case gpu::shader::Op::kDSqrt: storeD(k, l, B.op1(::Op::FSqrt, IT_F64, x)); break;
                        case gpu::shader::Op::kDRsq: storeD(k, l, B.op2(::Op::FDiv, IT_F64, cf64(1.0), B.op1(::Op::FSqrt, IT_F64, x))); break;
                        case gpu::shader::Op::kDMin: storeD(k, l, minMaxD(false, x, y)); break;
                        case gpu::shader::Op::kDMax: storeD(k, l, minMaxD(true, x, y)); break;
                        case gpu::shader::Op::kF2D: {
                            ::Inst* fv = B.load(IT_F32, 4, false, B.ptrAdd(scratchA, k * 16 + l * 4));
                            storeD(k, l, B.op1(::Op::FConv, IT_F64, fv));
                            break;
                        }
                        case gpu::shader::Op::kI2D: {
                            ::Inst* iv = B.load(IT_W, 4, true, B.ptrAdd(scratchA, k * 16 + l * 4));
                            ::Inst* cv = f->newInst(::Op::IToF, IT_F64, B.bb, IRFunc::zeroLoc, iv);
                            cv->sign = true;
                            storeD(k, l, B.add(cv));
                            break;
                        }
                        case gpu::shader::Op::kDLt:
                        case gpu::shader::Op::kDGe:
                        case gpu::shader::Op::kDEq:
                        case gpu::shader::Op::kDNe: {
                            ::Inst* b = in.op == gpu::shader::Op::kDLt ? B.op2(::Op::FLt, IT_W, x, y)
                                      : in.op == gpu::shader::Op::kDGe ? B.op2(::Op::FLe, IT_W, y, x)
                                      : in.op == gpu::shader::Op::kDEq ? B.op2(::Op::FEq, IT_W, x, y)
                                                                       : B.op2(::Op::FNe, IT_W, x, y);
                            B.store(4, B.ptrAdd(scratchR, k * 16 + l * 4), B.op2(::Op::Sub, IT_W, B.c64(0), b));
                            break;
                        }
                        case gpu::shader::Op::kD2F: {
                            ::Inst* fv = B.op1(::Op::FConv, IT_F32, x);
                            B.store(4, B.ptrAdd(scratchR, k * 16 + l * 4), fv);
                            break;
                        }
                        default: break;
                        }
                    }
                }
            } else {
                const uint64_t packed = static_cast<uint64_t>(in.op) | (uint64_t{dbl} << 8) | (uint64_t{m0} << 16) |
                                        (uint64_t{m1} << 18) | (uint64_t{m2} << 20);
                B.callN(H.double4, {B.lo32(packed), B.hi32(packed), scratchA, scratchB, scratchC, scratchR});
            }
            writeI = true;
            for (uint32_t c = 0; c < 4; ++c)
                if (dm >> c & 1) resI[c] = B.loadI(B.ptrAdd(scratchR, c * 16));
        } else {
            switch (in.op) {
            case gpu::shader::Op::kNop:
            case gpu::shader::Op::kMemBar:
            case gpu::shader::Op::kOrder: break;

            case gpu::shader::Op::kMov:
                writeI = !sat;
                writeF = sat;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        if (sat) resF[c] = fetchF(in.src[0], c, mods);
                        else resI[c] = fetchI(in.src[0], c, mods);
                    }
                break;

            case gpu::shader::Op::kSel:
                writeI = !sat;
                writeF = sat;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const Lane4 cond = B.iCmp(::Op::Ne, false, fetchI(in.src[0], c, mods), getViZero());
                        const Lane4 sel = B.selectI(cond, fetchI(in.src[1], c, mods), fetchI(in.src[2], c, mods));
                        if (sat) resF[c] = B.i2fBits(sel);
                        else resI[c] = sel;
                    }
                break;

            case gpu::shader::Op::kAdd:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = B.fOp2(::Op::FAdd, fetchF(in.src[0], c, mods), fetchF(in.src[1], c, mods));
                break;

            case gpu::shader::Op::kMul:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = B.fOp2(::Op::FMul, fetchF(in.src[0], c, mods), fetchF(in.src[1], c, mods));
                break;

            case gpu::shader::Op::kMad:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1)
                        resF[c] = B.fMad(fetchF(in.src[0], c, mods), fetchF(in.src[1], c, mods), fetchF(in.src[2], c, mods));
                break;

            case gpu::shader::Op::kDiv:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = B.fOp2(::Op::FDiv, fetchF(in.src[0], c, mods), fetchF(in.src[1], c, mods));
                break;

            case gpu::shader::Op::kDp2:
            case gpu::shader::Op::kDp3:
            case gpu::shader::Op::kDp4: {
                writeF = true;
                const uint32_t nc = in.op == gpu::shader::Op::kDp2 ? 2 : in.op == gpu::shader::Op::kDp3 ? 3 : 4;
                Lane4 acc = B.fOp2(::Op::FMul, fetchF(in.src[0], 0, mods), fetchF(in.src[1], 0, mods));
                for (uint32_t k = 1; k < nc; ++k)
                    acc = B.fMad(fetchF(in.src[0], k, mods), fetchF(in.src[1], k, mods), acc);
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = acc;
                break;
            }

            case gpu::shader::Op::kMin:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = fMinMax(false, fetchF(in.src[0], c, mods), fetchF(in.src[1], c, mods));
                break;

            case gpu::shader::Op::kMax:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = fMinMax(true, fetchF(in.src[0], c, mods), fetchF(in.src[1], c, mods));
                break;

            case gpu::shader::Op::kRcp:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        resF[c] = B.fOp2(::Op::FDiv, getVfOne(), fetchF(in.src[0], c, mods));
                        if (use_vec) resF[c].v[0]->aux = 1;
                    }
                break;

            case gpu::shader::Op::kSqrt:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = B.fOp1(::Op::FSqrt, fetchF(in.src[0], c, mods));
                break;

            case gpu::shader::Op::kRsq:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        resF[c] = B.fOp2(::Op::FDiv, getVfOne(), B.fOp1(::Op::FSqrt, fetchF(in.src[0], c, mods)));
#if !defined(__aarch64__)
                        // The NEON estimate with one refinement exceeds GLSL's
                        // two-ulp limit. Keep the exact FSqrt and FDiv on AArch64.
                        if (use_vec) resF[c].v[0]->aux = 1;
#endif
                    }
                break;
            case gpu::shader::Op::kExp2:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = callUnaryF(H.exp2_4, fetchF(in.src[0], c, mods));
                break;
            case gpu::shader::Op::kLog2:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = callUnaryF(H.log2_4, fetchF(in.src[0], c, mods));
                break;
            case gpu::shader::Op::kPow:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = callBinaryF(H.pow4, fetchF(in.src[0], c, mods), fetchF(in.src[1], c, mods));
                break;
            case gpu::shader::Op::kSin:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = callUnaryF(H.sin4, fetchF(in.src[0], c, mods));
                break;
            case gpu::shader::Op::kCos:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = callUnaryF(H.cos4, fetchF(in.src[0], c, mods));
                break;
            case gpu::shader::Op::kFloor:
            case gpu::shader::Op::kCeil:
            case gpu::shader::Op::kTrunc:
            case gpu::shader::Op::kRound:
            case gpu::shader::Op::kFract: {
                auto emit_round = [&](const Lane4& x, FRoundMode rm) -> Lane4 {
                    if ((fround_mask >> rm) & 1u) {
                        Lane4 r;
                        for (uint32_t l = 0; l < B.nslots(); ++l) {
                            ::Inst* ri = f->newInst(::Op::FRound, B.fty(), B.bb, IRFunc::zeroLoc, x.v[l]);
                            ri->imm = rm;
                            r.v[l] = B.add(ri);
                        }
                        return r;
                    }
                    if (has_ftoi_cvt && rm != FR_EVEN) {
                        const Lane4 lim = B.splatF(B.cf32(8388608.0f));
                        const Lane4 zero = B.splatF(B.cf32(0.0f));
                        const Lane4 one = B.splatF(B.cf32(1.0f));
                        const Lane4 small = B.fCmp(::Op::FLt, B.fOp1(::Op::FAbs, x), lim);
                        const Lane4 safe = B.selectF(small, x, zero);
                        Lane4 t = B.i2f(B.f2iSigned(safe));
                        if (rm == FR_FLOOR) {
                            t = B.fOp2(::Op::FSub, t, B.selectF(B.fCmp(::Op::FLt, safe, t), one, zero));
                        } else if (rm == FR_CEIL) {
                            t = B.fOp2(::Op::FAdd, t, B.selectF(B.fCmp(::Op::FLt, t, safe), one, zero));
                        } else {
                            // FR_TRUNC: preserve -0.0 sign bit for values in (-1.0, 0.0]
                            const Lane4 signMask = B.splatI(B.c64(static_cast<i64>(0x80000000u)));
                            t = B.i2fBits(B.iOp2(::Op::Or, B.f2iBits(t), B.iOp2(::Op::And, B.f2iBits(safe), signMask)));
                        }
                        return B.selectF(small, t, x);
                    }
                    const u32 fn = rm == FR_FLOOR ? H.floor4
                                 : rm == FR_CEIL  ? H.ceil4
                                 : rm == FR_TRUNC ? H.trunc4
                                                  : H.round4;
                    return callUnaryF(fn, x);
                };
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c) {
                    if (!(dm >> c & 1)) continue;
                    const Lane4 x = fetchF(in.src[0], c, mods);
                    if (in.op == gpu::shader::Op::kFract) {
                        if (((fround_mask >> FR_FLOOR) & 1u) || has_ftoi_cvt) {
                            const Lane4 fl = emit_round(x, FR_FLOOR);
                            const Lane4 d = B.fOp2(::Op::FSub, x, fl);
                            const Lane4 one = B.splatF(B.cf32(1.0f));
                            float below1_f = 0.0f;
                            const uint32_t below1_u = 0x3f7fffffu;
                            memcpy(&below1_f, &below1_u, 4);
                            const Lane4 below1 = B.splatF(B.cf32(below1_f));
                            // Match fmath::fract: clamp tiny-negative 1.0f to 0x3f7fffff while preserving NaN.
                            const Lane4 clamped = B.selectF(B.fCmp(::Op::FEq, d, d), below1, d);
                            resF[c] = B.selectF(B.fCmp(::Op::FLt, d, one), d, clamped);
                        } else {
                            resF[c] = callUnaryF(H.fract4, x);
                        }
                    } else {
                        const FRoundMode rm = in.op == gpu::shader::Op::kFloor ? FR_FLOOR
                                            : in.op == gpu::shader::Op::kCeil  ? FR_CEIL
                                            : in.op == gpu::shader::Op::kTrunc ? FR_TRUNC
                                                                               : FR_EVEN;
                        resF[c] = emit_round(x, rm);
                    }
                }
                break;
            }
            case gpu::shader::Op::kSign:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const Lane4 x = fetchF(in.src[0], c, mods);
                        const Lane4 z = getVfZero();
                        const Lane4 posM = B.fCmp(::Op::FLt, z, x);
                        const Lane4 negM = B.fCmp(::Op::FLt, x, z);
                        const Lane4 oneI = B.splatI(B.c64(0x3f800000));
                        const Lane4 negOneI = B.splatI(B.c64(static_cast<i64>(0xbf800000u)));
                        resF[c] = B.i2fBits(B.selectI(posM, oneI, B.selectI(negM, negOneI, getViZero())));
                    }
                break;

            case gpu::shader::Op::kDdx:
            case gpu::shader::Op::kDdy: {
                writeF = true;
                const bool is_x = in.op == gpu::shader::Op::kDdx;
                if (has_vshuffle) {
                    auto vshuf = [&](::Inst* v, i64 imm8) -> ::Inst* {
                        ::Inst* sh = f->newInst(::Op::VShuffle, IT_V32, B.bb, IRFunc::zeroLoc, v);
                        sh->imm = imm8;
                        return B.add(sh);
                    };
                    ::Inst* qmS = B.op2(::Op::Sub, IT_W, B.c64(0), B.op2(::Op::Ne, IT_W, quadWord, B.c64(0)));
                    const Lane4 qMask = B.splatI(qmS);
                    const i64 hiImm = is_x ? 0xF5 : 0xEE;
                    const i64 loImm = is_x ? 0xA0 : 0x44;
                    for (uint32_t c = 0; c < 4; ++c)
                        if (dm >> c & 1) {
                            ::Inst* vI = B.f2iBits(fetchF(in.src[0], c, mods)).v[0];
                            ::Inst* hi = B.op1(::Op::Bitcast, IT_VF32, vshuf(vI, hiImm));
                            ::Inst* lo = B.op1(::Op::Bitcast, IT_VF32, vshuf(vI, loImm));
                            Lane4 d;
                            d.v[0] = B.op2(::Op::FSub, IT_VF32, hi, lo);
                            resF[c] = B.i2fBits(B.selectI(qMask, B.f2iBits(d), getViZero()));
                        }
                } else if (!use_vec) {
                    ::Inst* qmS = B.op2(::Op::And, IT_W, B.op2(::Op::Sub, IT_W, B.c64(0), B.op2(::Op::Ne, IT_W, quadWord, B.c64(0))),
                                        B.c64(static_cast<i64>(0xffffffffu)));
                    const Lane4 qMask = B.splatI(qmS);
                    for (uint32_t c = 0; c < 4; ++c)
                        if (dm >> c & 1) {
                            const Lane4 x = fetchF(in.src[0], c, mods);
                            Lane4 d;
                            if (is_x) {
                                ::Inst* d0 = B.op2(::Op::FSub, IT_F32, x.v[1], x.v[0]);
                                ::Inst* d1 = B.op2(::Op::FSub, IT_F32, x.v[3], x.v[2]);
                                d.v[0] = d0, d.v[1] = d0, d.v[2] = d1, d.v[3] = d1;
                            } else {
                                ::Inst* d0 = B.op2(::Op::FSub, IT_F32, x.v[2], x.v[0]);
                                ::Inst* d1 = B.op2(::Op::FSub, IT_F32, x.v[3], x.v[1]);
                                d.v[0] = d0, d.v[1] = d1, d.v[2] = d0, d.v[3] = d1;
                            }
                            resF[c] = B.i2fBits(B.selectI(qMask, B.f2iBits(d), getViZero()));
                        }
                } else {
                    const u32 fn = is_x ? H.ddx4 : H.ddy4;
                    for (uint32_t c = 0; c < 4; ++c)
                        if (dm >> c & 1) {
                            B.storeF(scratchA, fetchF(in.src[0], c, mods));
                            B.callN(fn, {scratchR, scratchA, quadWord});
                            resF[c] = B.loadF(scratchR);
                        }
                }
                break;
            }

            case gpu::shader::Op::kSlt:
            case gpu::shader::Op::kSle:
            case gpu::shader::Op::kSeq:
            case gpu::shader::Op::kSne:
            case gpu::shader::Op::kSge:
            case gpu::shader::Op::kSgt:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const Lane4 a = fetchF(in.src[0], c, mods);
                        const Lane4 b = fetchF(in.src[1], c, mods);
                        if (in.op == gpu::shader::Op::kSlt) resI[c] = B.fCmp(::Op::FLt, a, b);
                        else if (in.op == gpu::shader::Op::kSle) resI[c] = B.fCmp(::Op::FLe, a, b);
                        else if (in.op == gpu::shader::Op::kSeq) resI[c] = B.fCmp(::Op::FEq, a, b);
                        else if (in.op == gpu::shader::Op::kSne) resI[c] = B.fCmp(::Op::FNe, a, b);
                        else if (in.op == gpu::shader::Op::kSge) resI[c] = B.fCmp(::Op::FLe, b, a);
                        else resI[c] = B.fCmp(::Op::FLt, b, a);
                    }
                break;

            case gpu::shader::Op::kIAdd:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iOp2(::Op::Add, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kISub:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iOp2(::Op::Sub, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kIMul:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iOp2(::Op::Mul, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kINeg:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iOp2(::Op::Sub, getViZero(), fetchI(in.src[0], c, false));
                break;
            case gpu::shader::Op::kIAbs:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const Lane4 x = fetchI(in.src[0], c, false);
                        resI[c] = B.selectI(B.iCmp(::Op::LtS, true, x, getViZero()), B.iOp2(::Op::Sub, getViZero(), x), x);
                    }
                break;
            case gpu::shader::Op::kIMin:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const Lane4 a = fetchI(in.src[0], c, false), b = fetchI(in.src[1], c, false);
                        resI[c] = B.selectI(B.iCmp(::Op::LtS, true, a, b), a, b);
                    }
                break;
            case gpu::shader::Op::kIMax:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const Lane4 a = fetchI(in.src[0], c, false), b = fetchI(in.src[1], c, false);
                        resI[c] = B.selectI(B.iCmp(::Op::LtS, true, b, a), a, b);
                    }
                break;
            case gpu::shader::Op::kUMin:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const Lane4 a = fetchI(in.src[0], c, false), b = fetchI(in.src[1], c, false);
                        resI[c] = B.selectI(B.iCmp(::Op::LtU, false, a, b), a, b);
                    }
                break;
            case gpu::shader::Op::kUMax:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const Lane4 a = fetchI(in.src[0], c, false), b = fetchI(in.src[1], c, false);
                        resI[c] = B.selectI(B.iCmp(::Op::LtU, false, b, a), a, b);
                    }
                break;
            case gpu::shader::Op::kIDiv:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = callBinaryI(H.idiv4, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kUDiv:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = callBinaryI(H.udiv4, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kIMod:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = callBinaryI(H.imod4, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kUMod:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = callBinaryI(H.umod4, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kShl:
            case gpu::shader::Op::kIShr:
            case gpu::shader::Op::kUShr:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const Lane4 a = fetchI(in.src[0], c, false), b = fetchI(in.src[1], c, false);
                        if (!use_vec) {
                            Lane4 r;
                            for (int l = 0; l < 4; ++l) {
                                ::Inst* sh = B.op2(::Op::And, IT_W, b.v[l], B.c64(31));
                                if (in.op == gpu::shader::Op::kShl) {
                                    r.v[l] = B.op2(::Op::And, IT_W, B.op2(::Op::Shl, IT_W, a.v[l], sh), B.c64(static_cast<i64>(0xffffffffu)));
                                } else if (in.op == gpu::shader::Op::kIShr) {
                                    ::Inst* sx = f->newInst(::Op::SExt, IT_W, B.bb, IRFunc::zeroLoc, a.v[l]);
                                    sx->imm = 32;
                                    r.v[l] = B.op2(::Op::And, IT_W, B.op2(::Op::ShrA, IT_W, B.add(sx), sh), B.c64(static_cast<i64>(0xffffffffu)));
                                } else {
                                    ::Inst* za = B.op2(::Op::And, IT_W, a.v[l], B.c64(static_cast<i64>(0xffffffffu)));
                                    r.v[l] = B.op2(::Op::ShrL, IT_W, za, sh);
                                }
                            }
                            resI[c] = r;
                        } else {
                            const u32 fn = in.op == gpu::shader::Op::kShl ? H.shl4 : in.op == gpu::shader::Op::kIShr ? H.ishr4 : H.ushr4;
                            resI[c] = callBinaryI(fn, a, b);
                        }
                    }
                break;
            case gpu::shader::Op::kAnd:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iOp2(::Op::And, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kOr:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iOp2(::Op::Or, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kXor:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iOp2(::Op::Xor, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kNot:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iOp1(::Op::Not, fetchI(in.src[0], c, false));
                break;

            case gpu::shader::Op::kILt:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iCmp(::Op::LtS, true, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kIGe:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1)
                        resI[c] = B.iOp1(::Op::Not, B.iCmp(::Op::LtS, true, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false)));
                break;
            case gpu::shader::Op::kIEq:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iCmp(::Op::Eq, false, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kINe:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iCmp(::Op::Ne, false, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kULt:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = B.iCmp(::Op::LtU, false, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false));
                break;
            case gpu::shader::Op::kUGe:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1)
                        resI[c] = B.iOp1(::Op::Not, B.iCmp(::Op::LtU, false, fetchI(in.src[0], c, false), fetchI(in.src[1], c, false)));
                break;

            case gpu::shader::Op::kI2F:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resF[c] = B.i2f(fetchI(in.src[0], c, false));
                break;

            case gpu::shader::Op::kU2F:
                writeF = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        B.storeI(scratchA, fetchI(in.src[0], c, false));
                        B.callN(H.u2f4, {scratchR, scratchA});
                        resF[c] = B.loadF(scratchR);
                    }
                break;

            case gpu::shader::Op::kF2I:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const Lane4 x = fetchF(in.src[0], c, false);
                        if (use_vec) {
                            const Lane4 loF = B.splatF(B.cf32(-2147483648.0f));
                            const Lane4 hiF = B.splatF(B.cf32(2147483648.0f));
                            const Lane4 maxSafeF = B.splatF(B.cf32(2147483520.0f));
                            const Lane4 isGeMax = B.fCmp(::Op::FLe, hiF, x);
                            const Lane4 isLeMin = B.fCmp(::Op::FLe, x, loF);
                            const Lane4 isNan = B.fCmp(::Op::FNe, x, x);
                            const Lane4 clamped = B.fOp2(::Op::FMin, B.fOp2(::Op::FMax, x, loF), maxSafeF);
                            ::Inst* cv = f->newInst(::Op::FToI, IT_V32, B.bb, IRFunc::zeroLoc, clamped.v[0]);
                            cv->sign = true;
                            Lane4 iv;
                            iv.v[0] = B.add(cv);
                            iv = B.selectI(isGeMax, B.splatI(B.c64(0x7fffffff)), iv);
                            iv = B.selectI(isLeMin, B.splatI(B.c64(static_cast<i64>(0x80000000u))), iv);
                            resI[c] = B.selectI(isNan, getViZero(), iv);
                        } else {
                            B.storeF(scratchA, x);
                            B.callN(H.f2i4, {scratchR, scratchA});
                            resI[c] = B.loadI(scratchR);
                        }
                    }
                break;

            case gpu::shader::Op::kF2U:
                writeI = true;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        B.storeF(scratchA, fetchF(in.src[0], c, false));
                        B.callN(H.f2u4, {scratchR, scratchA});
                        resI[c] = B.loadI(scratchR);
                    }
                break;

            // The vote counts the active channels of all groups of the run: each group waits at it with its own
            // channels, the pass after the last one continues every group waiting at the earliest vote with them all.
            case gpu::shader::Op::kVoteAny: {
                writeI = true;
                const Lane4 activeCond = B.iOp2(::Op::And, B.iCmp(::Op::Ne, false, fetchI(in.src[0], 0, false), getViZero()), loadExec());
                B.storeI(scratchR, activeCond);
                ::Inst* any = B.c64(0);
                for (int l = 0; l < 4; ++l) any = B.op2(::Op::Or, IT_W, any, B.load(IT_W, 4, false, B.ptrAdd(scratchR, l * 4)));
                flushRange(0, total_regs, true);
                const uint32_t sid = ++nextSync;
                B.store(4, voteAddr(), any);
                Block* bYield = f->newBlock(nullptr);
                Block* bCont = syncResume[sid - 1];
                // A group without active channels takes no part and writes nothing
                B.condBr(B.op2(::Op::Ne, IT_W, computeExec4(), B.c64(0)), bYield, bCont);
                B.bb = bYield;
                B.store(4, resumeAddr(), B.c64(sid));
                B.br(bNextG);
                B.bb = bCont;
                if (use_vec) B.vl = B.vlen4();
                ::Inst* bit = B.op2(::Op::Ne, IT_W, B.load(IT_W, 4, false, voteSlot), B.c64(0));
                ::Inst* maskW = B.op2(::Op::And, IT_W, B.op2(::Op::Sub, IT_W, B.c64(0), bit), B.c64(static_cast<i64>(0xffffffffu)));
                const Lane4 v = B.splatI(maskW);
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) resI[c] = v;
                break;
            }

            case gpu::shader::Op::kTex:
            case gpu::shader::Op::kTxb:
            case gpu::shader::Op::kTxl:
            case gpu::shader::Op::kTxp:
            case gpu::shader::Op::kTxd:
            case gpu::shader::Op::kTxf:
            case gpu::shader::Op::kTxs:
            case gpu::shader::Op::kTg4:
            case gpu::shader::Op::kLodq: {
                for (uint32_t c = 0; c < 4; ++c) {
                    B.storeI(B.ptrAdd(scratchA, c * 16), fetchI(in.src[0], c, mods));
                    B.storeI(B.ptrAdd(scratchB, c * 16), fetchI(in.src[1], c, mods));
                    B.storeI(B.ptrAdd(scratchC, c * 16), fetchI(in.src[2], c, mods));
                }
                TexRet ret = TexRet::kFloat;
                for (const Sampler& s : m.samplers)
                    if (s.unit == in.unit) ret = s.ret;
                const uint64_t packed = static_cast<uint64_t>(in.op) | (static_cast<uint64_t>(in.unit) << 8) |
                                        (static_cast<uint64_t>(in.target) << 16) | (static_cast<uint64_t>(ret) << 24) |
                                        (static_cast<uint64_t>(static_cast<uint8_t>(in.offset[0])) << 32) |
                                        (static_cast<uint64_t>(static_cast<uint8_t>(in.offset[1])) << 40) |
                                        (static_cast<uint64_t>(static_cast<uint8_t>(in.offset[2])) << 48);
                B.callN(H.tex, {ctxPtr, B.lo32(packed), B.hi32(packed), gVal, computeExec4(), scratchA, scratchB, scratchC, scratchR});
                writeI = !sat;
                writeF = sat;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        if (sat) resF[c] = B.loadF(B.ptrAdd(scratchR, c * 16));
                        else resI[c] = B.loadI(B.ptrAdd(scratchR, c * 16));
                    }
                break;
            }

            case gpu::shader::Op::kLdG:
            case gpu::shader::Op::kLdS:
            case gpu::shader::Op::kLdImg:
            case gpu::shader::Op::kAtomG:
            case gpu::shader::Op::kAtomS:
            case gpu::shader::Op::kAtomImg:
            case gpu::shader::Op::kStG:
            case gpu::shader::Op::kStS:
            case gpu::shader::Op::kStImg: {
                for (uint32_t c = 0; c < 4; ++c) {
                    B.storeI(B.ptrAdd(scratchA, c * 16), fetchI(in.src[0], c, false));
                    B.storeI(B.ptrAdd(scratchB, c * 16), fetchI(in.src[1], c, false));
                    B.storeI(B.ptrAdd(scratchC, c * 16), fetchI(in.src[2], c, false));
                }
                TexRet ret = TexRet::kFloat;
                for (const Image& im : m.images)
                    if (im.unit == in.unit) ret = im.ret;
                const uint64_t packed = static_cast<uint64_t>(in.op) | (static_cast<uint64_t>(in.unit) << 8) |
                                        (static_cast<uint64_t>(in.target) << 16) | (static_cast<uint64_t>(ret) << 24) |
                                        (static_cast<uint64_t>(in.atom) << 32) | (static_cast<uint64_t>(dm) << 40);
                const bool reads = in.op == gpu::shader::Op::kLdG || in.op == gpu::shader::Op::kLdS || in.op == gpu::shader::Op::kLdImg;
                B.callN(H.mem, {ctxPtr, B.lo32(packed), B.hi32(packed), gVal, reads ? computeExec4() : storeExec4(), scratchA, scratchB,
                                scratchC, scratchR});
                if (in.dst.file != File::kNone) {
                    writeI = true;
                    for (uint32_t c = 0; c < 4; ++c)
                        if (dm >> c & 1) resI[c] = B.loadI(B.ptrAdd(scratchR, c * 16));
                }
                break;
            }

            case gpu::shader::Op::kEmit:
            case gpu::shader::Op::kEndPrim:
                flushRange(out_base, total_regs, false);
                B.callN(H.emit, {ctxPtr, computeExec4(), B.c64(in.op == gpu::shader::Op::kEndPrim ? 1 : 0), B.c64(in.unit), gVal});
                break;

            case gpu::shader::Op::kInterpC:
            case gpu::shader::Op::kInterpS:
            case gpu::shader::Op::kInterpO: {
                for (uint32_t c = 0; c < 4; ++c) B.storeI(B.ptrAdd(scratchB, c * 16), fetchI(in.src[1], c, mods));
                B.callN(H.interp, {ctxPtr, B.c64(static_cast<i64>(in.op)), B.c64(in.src[0].index), gVal, scratchB, scratchR});
                writeI = !sat;
                writeF = sat;
                for (uint32_t c = 0; c < 4; ++c)
                    if (dm >> c & 1) {
                        const uint32_t sw = swz_comp(in.src[0].swizzle, static_cast<uint8_t>(c));
                        if (sat) resF[c] = B.loadF(B.ptrAdd(scratchR, sw * 16));
                        else resI[c] = B.loadI(B.ptrAdd(scratchR, sw * 16));
                    }
                break;
            }

            case gpu::shader::Op::kIf: {
                const Lane4 curExec = loadExec();
                const Lane4 cond = B.iCmp(::Op::Ne, false, fetchI(in.src[0], 0, false), getViZero());
                const Lane4 alt = B.iOp2(::Op::And, curExec, B.iOp1(::Op::Not, cond));
                const Lane4 thenExec = B.iOp2(::Op::And, curExec, cond);
                flushRange(0, total_regs, true);
                const uint32_t d = static_cast<uint32_t>(ifStack.n);
                if (d >= shape.if_depth) return false;
                B.storeI(at(ifSavedSlot[d]), curExec);
                B.storeI(at(ifAltSlot[d]), alt);
                storeExec(thenExec);
                Block* bThen = f->newBlock(nullptr);
                Block* bSkip = f->newBlock(nullptr);
                Block* bEnd = f->newBlock(nullptr);
                B.condBr(B.op2(::Op::Ne, IT_W, computeExec4(), B.c64(0)), bThen, bSkip);
                B.bb = bThen;
                if (use_vec) B.vl = B.vlen4();
                ifStack.push(IfFrame{d, bSkip, bEnd, false});
                break;
            }
            case gpu::shader::Op::kElse: {
                if (!ifStack.n) return false;
                IfFrame& fr = ifStack[ifStack.n - 1];
                flushRange(0, total_regs, true);
                B.br(fr.elseOrEnd);
                B.bb = fr.elseOrEnd;
                if (use_vec) B.vl = B.vlen4();
                storeExec(B.loadI(at(ifAltSlot[fr.depth])));
                Block* bElse = f->newBlock(nullptr);
                B.condBr(B.op2(::Op::Ne, IT_W, computeExec4(), B.c64(0)), bElse, fr.endBlock);
                B.bb = bElse;
                if (use_vec) B.vl = B.vlen4();
                fr.hasElse = true;
                break;
            }
            case gpu::shader::Op::kEndIf: {
                if (!ifStack.n) return false;
                const IfFrame fr = ifStack[ifStack.n - 1];
                ifStack.n--;
                flushRange(0, total_regs, true);
                B.br(fr.endBlock);
                if (!fr.hasElse) {
                    B.bb = fr.elseOrEnd;
                    B.br(fr.endBlock);
                }
                B.bb = fr.endBlock;
                if (use_vec) B.vl = B.vlen4();
                Lane4 e = B.iOp2(::Op::And, B.loadI(at(ifSavedSlot[fr.depth])), B.iOp1(::Op::Not, loadDone()));
                if (loopStack.n) {
                    const uint32_t d = loopStack[loopStack.n - 1].depth;
                    const Lane4 stopped = B.iOp2(::Op::Or, B.loadI(at(loopBreakSlot[d])), B.loadI(at(loopContSlot[d])));
                    e = B.iOp2(::Op::And, e, B.iOp1(::Op::Not, stopped));
                }
                storeExec(e);
                break;
            }
            case gpu::shader::Op::kLoop: {
                const uint32_t d = loopStack.n;
                flushRange(0, total_regs, true);
                B.storeI(at(loopSavedSlot[d]), loadExec());
                B.storeI(at(loopBreakSlot[d]), getViZero());
                B.storeI(at(loopContSlot[d]), getViZero());
                Block* bHead = f->newBlock(nullptr);
                B.br(bHead);
                B.bb = bHead;
                if (use_vec) B.vl = B.vlen4();
                loopStack.push(LoopFrame{bHead, d, static_cast<uint32_t>(&in - m.code.data())});
                break;
            }
            case gpu::shader::Op::kBreak: {
                if (!loopStack.n) return false;
                const uint32_t d = loopStack[loopStack.n - 1].depth;
                B.storeI(at(loopBreakSlot[d]), B.iOp2(::Op::Or, B.loadI(at(loopBreakSlot[d])), loadExec()));
                storeExec(getViZero());
                break;
            }
            case gpu::shader::Op::kCont: {
                if (!loopStack.n) return false;
                const uint32_t d = loopStack[loopStack.n - 1].depth;
                B.storeI(at(loopContSlot[d]), B.iOp2(::Op::Or, B.loadI(at(loopContSlot[d])), loadExec()));
                storeExec(getViZero());
                break;
            }
            case gpu::shader::Op::kEndLoop: {
                if (!loopStack.n) return false;
                const LoopFrame lf = loopStack[loopStack.n - 1];
                loopStack.n--;
                flushRange(0, total_regs, true);
                const Lane4 nextExec = B.iOp2(::Op::And, B.iOp2(::Op::Or, loadExec(), B.loadI(at(loopContSlot[lf.depth]))),
                                              B.iOp1(::Op::Not, loadDone()));
                storeExec(nextExec);
                B.storeI(at(loopContSlot[lf.depth]), getViZero());
                // Another iteration runs at most the body again; it is counted only if it is taken and fits kBudget
                const uint32_t body = static_cast<uint32_t>(&in - m.code.data()) - lf.start;
                ::Inst* count = B.load(IT_W, 4, false, iterAddr());
                ::Inst* it = B.op2(::Op::Add, IT_W, count, B.c64(body));
                ::Inst* anyExec = B.op2(::Op::Ne, IT_W, computeExec4(), B.c64(0));
                ::Inst* underBudget = B.op2(::Op::LeU, IT_W, it, B.c64(interp::kBudget));
                ::Inst* keepGoing = B.op2(::Op::And, IT_W, anyExec, underBudget);
                B.store(4, iterAddr(), B.op2(::Op::Add, IT_W, count, B.op2(::Op::Mul, IT_W, keepGoing, B.c64(body))));
                Block* bAfter = f->newBlock(nullptr);
                B.condBr(keepGoing, lf.head, bAfter);
                B.bb = bAfter;
                if (use_vec) B.vl = B.vlen4();
                // Any lanes still active when exiting are over-budget and killed.
                const Lane4 remExec = loadExec();
                storeKill(B.iOp2(::Op::Or, loadKill(), remExec));
                storeDone(B.iOp2(::Op::Or, loadDone(), remExec));
                storeExec(B.iOp2(::Op::And, B.loadI(at(loopSavedSlot[lf.depth])), B.iOp1(::Op::Not, loadDone())));
                break;
            }
            case gpu::shader::Op::kKill: {
                Lane4 t = loadExec();
                if (in.src[0].file != File::kNone) {
                    const Lane4 cond = B.iCmp(::Op::Ne, false, fetchI(in.src[0], 0, false), getViZero());
                    t = B.iOp2(::Op::And, t, cond);
                }
                storeKill(B.iOp2(::Op::Or, loadKill(), t));
                storeDone(B.iOp2(::Op::Or, loadDone(), t));
                storeExec(B.iOp2(::Op::And, loadExec(), B.iOp1(::Op::Not, t)));
                break;
            }
            case gpu::shader::Op::kDemote: {
                const Lane4 cond = B.iCmp(::Op::Ne, false, fetchI(in.src[0], 0, false), getViZero());
                storeKill(B.iOp2(::Op::Or, loadKill(), B.iOp2(::Op::And, loadExec(), cond)));
                break;
            }
            case gpu::shader::Op::kRet:
                storeDone(B.iOp2(::Op::Or, loadDone(), loadExec()));
                storeExec(getViZero());
                break;

            case gpu::shader::Op::kBarrier: {
                flushRange(0, total_regs, true);
                const uint32_t bid = ++nextSync;
                Block* bActive = f->newBlock(nullptr);
                Block* bYield = f->newBlock(nullptr);
                Block* bCont = syncResume[bid - 1];
                B.condBr(barriersFlag, bActive, bCont);
                // A group without active lanes does not take part: the whole workgroup skips a uniformly skipped barrier
                B.bb = bActive;
                B.condBr(B.op2(::Op::Ne, IT_W, computeExec4(), B.c64(0)), bYield, bCont);

                // The other groups of the run continue up to this barrier too before the run returns
                B.bb = bYield;
                B.store(4, resumeAddr(), B.c64(bid));
                B.store(4, waitSlot, B.c64(1));
                B.store(4, B.ptrAdd(ctxPtr, offsetof(RunCtx, barrier_id)), B.c64(bid));
                B.br(bNextG);

                B.bb = bCont;
                if (use_vec) B.vl = B.vlen4();
                break;
            }

            default: return false;
            }
        }

        if (writeF) {
            for (uint32_t c = 0; c < 4; ++c)
                if (dm >> c & 1) storeDstF(in.dst, c, resF[c], sat);
        } else if (writeI) {
            for (uint32_t c = 0; c < 4; ++c)
                if (dm >> c & 1) storeDstI(in.dst, c, resI[c]);
        }
    }

    if (ifStack.n || loopStack.n) return false;

    // Flush dirty outputs back to ctx->regs.
    flushRange(out_base, total_regs, false);
    if (num_sync) B.store(4, resumeAddr(), B.c64(num_sync + 1));
    B.br(bNextG);

    B.bb = bNextG;
    if (has_cf) {
        ::Inst* k4 = B.c64(0);
        for (int l = 0; l < 4; ++l) {
            ::Inst* w = B.load(IT_W, 4, false, B.ptrAdd(at(killSlot), l * 4));
            ::Inst* bit = B.op2(::Op::Shl, IT_W, B.op2(::Op::And, IT_W, w, B.c64(1)), B.c64(l));
            k4 = B.op2(::Op::Or, IT_W, k4, bit);
        }
        ::Inst* shift = B.op2(::Op::Shl, IT_W, gVal, B.c64(2));
        ::Inst* prevK = B.load(IT_W, 4, false, killedAccSlot);
        B.store(4, killedAccSlot, B.op2(::Op::Or, IT_W, prevK, B.op2(::Op::Shl, IT_W, k4, shift)));
        ::Inst* n = B.load(IT_W, 4, false, iterAddr()), *most = B.load(IT_W, 4, false, loopInstsSlot);
        ::Inst* more = B.op2(::Op::Sub, IT_W, B.c64(0), B.op2(::Op::LtU, IT_W, most, n));
        B.store(4, loopInstsSlot, B.op2(::Op::Xor, IT_W, most, B.op2(::Op::And, IT_W, B.op2(::Op::Xor, IT_W, most, n), more)));
    }
    B.store(4, gSlot, B.op2(::Op::Add, IT_W, gVal, B.c64(1)));
    B.br(bLoop);

    B.bb = bExit;
    // Groups waiting at votes: the earliest wait in program order goes first, a barrier before them returns
    if (shape.votes) {
        ::Inst* first = B.c64(num_sync + 1);
        ::Vec<::Inst*> rids, votes;
        for (uint32_t g = 0; g < interp::kGroups; ++g) {
            ::Inst* word = B.ptrAdd(regsBase, static_cast<i64>(g) * 64 + wordSlot.off + 4);
            ::Inst* r = B.op2(::Op::Mul, IT_W, B.load(IT_W, 4, false, word), B.op2(::Op::LtU, IT_W, B.c64(g), ngWord));
            ::Inst* earlier = B.op2(::Op::And, IT_W, B.op2(::Op::Ne, IT_W, r, B.c64(0)), B.op2(::Op::LtU, IT_W, r, first));
            first = B.op2(::Op::Xor, IT_W, first, B.op2(::Op::And, IT_W, B.op2(::Op::Xor, IT_W, first, r), B.op2(::Op::Sub, IT_W, B.c64(0), earlier)));
            rids.push(r), votes.push(B.load(IT_W, 4, false, B.ptrAdd(word, 4)));
        }
        ::Inst* isVote = B.c64(0);
        for (uint32_t si = 0; si < num_sync; ++si)
            if (syncVote[si]) isVote = B.op2(::Op::Or, IT_W, isVote, B.op2(::Op::Eq, IT_W, first, B.c64(si + 1)));
        Block* bRelease = f->newBlock(nullptr);
        Block* bReturn = f->newBlock(nullptr);
        B.condBr(isVote, bRelease, bReturn);
        B.bb = bRelease;
        ::Inst* any = B.c64(0);
        for (uint32_t g = 0; g < interp::kGroups; ++g)
            any = B.op2(::Op::Or, IT_W, any, B.op2(::Op::Mul, IT_W, votes[g], B.op2(::Op::Eq, IT_W, rids[g], first)));
        B.store(4, voteSlot, any);
        B.store(4, relSlot, first);
        B.store(4, gSlot, B.c64(0));
        B.br(bLoop);
        B.bb = bReturn;
        if (!num_barriers) B.store(4, B.ptrAdd(ctxPtr, offsetof(RunCtx, barrier_id)), B.c64(num_sync + 1));
    }
    if (num_barriers) {
        Block* bWait = f->newBlock(nullptr);
        Block* bDone = f->newBlock(nullptr);
        Block* bOut = f->newBlock(nullptr);
        B.condBr(B.load(IT_W, 4, false, waitSlot), bWait, bDone);
        B.bb = bWait;
        B.store(4, B.ptrAdd(ctxPtr, offsetof(RunCtx, waiting)), B.c64(1));
        B.br(bOut);
        // Finished: another resume runs nothing
        B.bb = bDone;
        B.store(4, B.ptrAdd(ctxPtr, offsetof(RunCtx, barrier_id)), B.c64(num_sync + 1));
        B.br(bOut);
        B.bb = bOut;
    }
    if (has_cf) {
        ::Inst* finalK = B.load(IT_W, 4, false, killedAccSlot);
        B.store(4, B.ptrAdd(ctxPtr, offsetof(RunCtx, killed)), finalK);
        B.store(4, B.ptrAdd(ctxPtr, offsetof(RunCtx, loop_insts)), B.load(IT_W, 4, false, loopInstsSlot));
    } else {
        B.store(4, B.ptrAdd(ctxPtr, offsetof(RunCtx, killed)), B.c64(0));
        B.store(4, B.ptrAdd(ctxPtr, offsetof(RunCtx, loop_insts)), B.c64(0));
    }
    B.add(f->newInst(::Op::Ret, IT_VOID, bExit));
    return true;
}

} // namespace

struct Compiled {
    uint64_t hash = 0;
    JitImage img;
    Obj obj;
    EntryFn entry = nullptr;
    bool cached = false;
};

namespace {

static uint64_t fnv1a_bytes(uint64_t h, const void* data, size_t n) {
    const auto* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < n; ++i) h = (h ^ p[i]) * 1099511628211ull;
    return h;
}

static uint64_t hash_module(const Module& m, const uint32_t* cb_bases, const uint16_t* cb_bindings,
                            const uint32_t* cb_vec4s, uint32_t cb_count, uint32_t vertices) {
    uint64_t h = 14695981039346656037ull;
    const uint32_t hdr[6] = {static_cast<uint32_t>(m.stage), m.temps, static_cast<uint32_t>(m.inputs.size()),
                             static_cast<uint32_t>(m.outputs.size()), vertices, m.patch_vertices};
    h = fnv1a_bytes(h, hdr, sizeof(hdr));
    if (cb_count) {
        h = fnv1a_bytes(h, cb_bases, cb_count * sizeof(uint32_t));
        h = fnv1a_bytes(h, cb_bindings, cb_count * sizeof(uint16_t));
        h = fnv1a_bytes(h, cb_vec4s, cb_count * sizeof(uint32_t));
    }
    if (!m.inputs.empty()) {
        for (const Io& io : m.inputs) {
            const uint8_t b[6] = {static_cast<uint8_t>(io.sem), io.index, static_cast<uint8_t>(io.interp),
                                  static_cast<uint8_t>(io.centroid), io.mask, static_cast<uint8_t>(io.sample)};
            h = fnv1a_bytes(h, b, sizeof(b));
        }
    }
    if (!m.outputs.empty()) {
        for (const Io& io : m.outputs) {
            const uint8_t b[6] = {static_cast<uint8_t>(io.sem), io.index, static_cast<uint8_t>(io.interp),
                                  static_cast<uint8_t>(io.centroid), io.mask, static_cast<uint8_t>(io.sample)};
            h = fnv1a_bytes(h, b, sizeof(b));
        }
    }
    if (!m.imm.empty()) h = fnv1a_bytes(h, m.imm.data(), m.imm.size() * sizeof(uint32_t));
    if (!m.code.empty()) h = fnv1a_bytes(h, m.code.data(), m.code.size() * sizeof(gpu::shader::Inst));
    if (!m.arrays.empty()) h = fnv1a_bytes(h, m.arrays.data(), m.arrays.size() * sizeof(TempArray));
    if (!m.samplers.empty()) h = fnv1a_bytes(h, m.samplers.data(), m.samplers.size() * sizeof(Sampler));
    if (!m.images.empty()) h = fnv1a_bytes(h, m.images.data(), m.images.size() * sizeof(Image));
    return h ? h : 1ull;
}

constexpr uint32_t kShaderCacheCap = 128;
static std::atomic_flag gShaderCacheLock = ATOMIC_FLAG_INIT;
static std::atomic<Compiled*> gShaderCache[kShaderCacheCap] = {};

} // namespace

Compiled* compile(const Module& m, const uint32_t* cb_bases, const uint16_t* cb_bindings, const uint32_t* cb_vec4s,
                  uint32_t cb_count, uint32_t vertices) {
    if (m.code.empty()) return nullptr;

    const uint64_t h = hash_module(m, cb_bases, cb_bindings, cb_vec4s, cb_count, vertices);
    for (uint32_t i = 0; i < kShaderCacheCap; ++i) {
        Compiled* hit = gShaderCache[i].load(std::memory_order_acquire);
        if (hit && hit->hash == h) return hit;
    }

    const std::unique_ptr<Target> owned = gpu::jit_host_target();
    Target* const T = owned.get();
    if (!T) return nullptr;

    const bool use_vec = (T->features & FT_VEC) && T->vec.width(IT_VF32) == 16;
    const u8 fround_mask = use_vec ? T->vec.fround[0] : ((T->features & FT_FROUND) ? T->froundModes : 0u);
    const bool has_ftoi_cvt = !use_vec || ((T->vec.caps[4] & (VC_FTOI | VC_CVT)) == (VC_FTOI | VC_CVT));
    const bool has_fmm_num = (T->features & FT_FMINMAX) != 0 && (T->fminmaxModes & (1u << FMM_NUM)) != 0;

    IRModule M;
    M.wordBits = T->wordBits();
    M.cc = T->cc;

    HelperIds H{};
    H.exp2_4 = declExt(M, "gpu_jit_exp2_4", IT_VOID, {IT_W, IT_W})->index;
    H.log2_4 = declExt(M, "gpu_jit_log2_4", IT_VOID, {IT_W, IT_W})->index;
    H.sin4 = declExt(M, "gpu_jit_sin4", IT_VOID, {IT_W, IT_W})->index;
    H.cos4 = declExt(M, "gpu_jit_cos4", IT_VOID, {IT_W, IT_W})->index;
    H.floor4 = declExt(M, "gpu_jit_floor4", IT_VOID, {IT_W, IT_W})->index;
    H.ceil4 = declExt(M, "gpu_jit_ceil4", IT_VOID, {IT_W, IT_W})->index;
    H.fract4 = declExt(M, "gpu_jit_fract4", IT_VOID, {IT_W, IT_W})->index;
    H.trunc4 = declExt(M, "gpu_jit_trunc4", IT_VOID, {IT_W, IT_W})->index;
    H.round4 = declExt(M, "gpu_jit_round4", IT_VOID, {IT_W, IT_W})->index;
    H.pow4 = declExt(M, "gpu_jit_pow4", IT_VOID, {IT_W, IT_W, IT_W})->index;
    H.u2f4 = declExt(M, "gpu_jit_u2f4", IT_VOID, {IT_W, IT_W})->index;
    H.f2i4 = declExt(M, "gpu_jit_f2i4", IT_VOID, {IT_W, IT_W})->index;
    H.f2u4 = declExt(M, "gpu_jit_f2u4", IT_VOID, {IT_W, IT_W})->index;
    H.idiv4 = declExt(M, "gpu_jit_idiv4", IT_VOID, {IT_W, IT_W, IT_W})->index;
    H.udiv4 = declExt(M, "gpu_jit_udiv4", IT_VOID, {IT_W, IT_W, IT_W})->index;
    H.imod4 = declExt(M, "gpu_jit_imod4", IT_VOID, {IT_W, IT_W, IT_W})->index;
    H.umod4 = declExt(M, "gpu_jit_umod4", IT_VOID, {IT_W, IT_W, IT_W})->index;
    H.shl4 = declExt(M, "gpu_jit_shl4", IT_VOID, {IT_W, IT_W, IT_W})->index;
    H.ishr4 = declExt(M, "gpu_jit_ishr4", IT_VOID, {IT_W, IT_W, IT_W})->index;
    H.ushr4 = declExt(M, "gpu_jit_ushr4", IT_VOID, {IT_W, IT_W, IT_W})->index;
    H.ddx4 = declExt(M, "gpu_jit_ddx4", IT_VOID, {IT_W, IT_W, IT_W})->index;
    H.ddy4 = declExt(M, "gpu_jit_ddy4", IT_VOID, {IT_W, IT_W, IT_W})->index;
    H.tex = declExt(M, "gpu_jit_tex", IT_VOID, {IT_W, IT_W, IT_W, IT_W, IT_W, IT_W, IT_W, IT_W, IT_W})->index;
    H.mem = declExt(M, "gpu_jit_mem", IT_VOID, {IT_W, IT_W, IT_W, IT_W, IT_W, IT_W, IT_W, IT_W, IT_W})->index;
    H.emit = declExt(M, "gpu_jit_emit", IT_VOID, {IT_W, IT_W, IT_W, IT_W, IT_W})->index;
    H.interp = declExt(M, "gpu_jit_interp", IT_VOID, {IT_W, IT_W, IT_W, IT_W, IT_W, IT_W})->index;
    H.double4 = declExt(M, "gpu_jit_double4", IT_VOID, {IT_W, IT_W, IT_W, IT_W, IT_W, IT_W})->index;
    H.fetch_rel = declExt(M, "gpu_jit_fetch_rel", IT_VOID, {IT_W, IT_W, IT_W, IT_W, IT_W, IT_W, IT_W})->index;
    H.store_rel = declExt(M, "gpu_jit_store_rel", IT_VOID, {IT_W, IT_W, IT_W, IT_W, IT_W, IT_W, IT_W, IT_W})->index;

    const bool is64 = T->wordBits() == 64;
#if defined(__x86_64__) || defined(__i386__)
    const bool has_vshuffle = use_vec;
#else
    const bool has_vshuffle = false;
#endif
    if (!emit_shader(M, use_vec, T->vec.partial, fround_mask, has_ftoi_cvt, has_fmm_num, has_vshuffle, is64, m, cb_bases, cb_bindings, cb_vec4s, cb_count, vertices, H)) return nullptr;

    ::Vec<JitSym> hostSyms;
    auto regSym = [&](const char* name, void* addr) { hostSyms.push(JitSym{name, addr}); };
    regSym("gpu_jit_exp2_4", reinterpret_cast<void*>(&gpu_jit_exp2_4));
    regSym("gpu_jit_log2_4", reinterpret_cast<void*>(&gpu_jit_log2_4));
    regSym("gpu_jit_sin4", reinterpret_cast<void*>(&gpu_jit_sin4));
    regSym("gpu_jit_cos4", reinterpret_cast<void*>(&gpu_jit_cos4));
    regSym("gpu_jit_floor4", reinterpret_cast<void*>(&gpu_jit_floor4));
    regSym("gpu_jit_ceil4", reinterpret_cast<void*>(&gpu_jit_ceil4));
    regSym("gpu_jit_fract4", reinterpret_cast<void*>(&gpu_jit_fract4));
    regSym("gpu_jit_trunc4", reinterpret_cast<void*>(&gpu_jit_trunc4));
    regSym("gpu_jit_round4", reinterpret_cast<void*>(&gpu_jit_round4));
    regSym("gpu_jit_pow4", reinterpret_cast<void*>(&gpu_jit_pow4));
    regSym("gpu_jit_u2f4", reinterpret_cast<void*>(&gpu_jit_u2f4));
    regSym("gpu_jit_f2i4", reinterpret_cast<void*>(&gpu_jit_f2i4));
    regSym("gpu_jit_f2u4", reinterpret_cast<void*>(&gpu_jit_f2u4));
    regSym("gpu_jit_idiv4", reinterpret_cast<void*>(&gpu_jit_idiv4));
    regSym("gpu_jit_udiv4", reinterpret_cast<void*>(&gpu_jit_udiv4));
    regSym("gpu_jit_imod4", reinterpret_cast<void*>(&gpu_jit_imod4));
    regSym("gpu_jit_umod4", reinterpret_cast<void*>(&gpu_jit_umod4));
    regSym("gpu_jit_shl4", reinterpret_cast<void*>(&gpu_jit_shl4));
    regSym("gpu_jit_ishr4", reinterpret_cast<void*>(&gpu_jit_ishr4));
    regSym("gpu_jit_ushr4", reinterpret_cast<void*>(&gpu_jit_ushr4));
    regSym("gpu_jit_ddx4", reinterpret_cast<void*>(&gpu_jit_ddx4));
    regSym("gpu_jit_ddy4", reinterpret_cast<void*>(&gpu_jit_ddy4));
    regSym("gpu_jit_tex", reinterpret_cast<void*>(&gpu_jit_tex));
    regSym("gpu_jit_mem", reinterpret_cast<void*>(&gpu_jit_mem));
    regSym("gpu_jit_emit", reinterpret_cast<void*>(&gpu_jit_emit));
    regSym("gpu_jit_interp", reinterpret_cast<void*>(&gpu_jit_interp));
    regSym("gpu_jit_double4", reinterpret_cast<void*>(&gpu_jit_double4));
    regSym("gpu_jit_fetch_rel", reinterpret_cast<void*>(&gpu_jit_fetch_rel));
    regSym("gpu_jit_store_rel", reinterpret_cast<void*>(&gpu_jit_store_rel));

    Compiled* c = gpu::make<Compiled>();
    if (!c) return nullptr;

    CompileOptions opt;
    // Bound compile latency for large shaders on the synchronous GPU service.
    opt.optLevel = m.code.size() > 4096 ? 0 : 2;
    opt.contract = false; // the same results on every ISA
    StrBuf err;
    if (!jitCompileIR(M, *T, opt, c->img, c->obj, &err, &hostSyms)) {
        gpu::destroy(c);
        return nullptr;
    }
    c->entry = reinterpret_cast<EntryFn>(c->img.lookup(c->obj, "gpu_shader_entry"));
    if (!c->entry) {
        gpu::destroy(c);
        return nullptr;
    }
    c->hash = h;
    while (gShaderCacheLock.test_and_set(std::memory_order_acquire))
        ;
    for (uint32_t i = 0; i < kShaderCacheCap; ++i) {
        if (!gShaderCache[i].load(std::memory_order_relaxed)) {
            c->cached = true;
            gShaderCache[i].store(c, std::memory_order_release);
            break;
        }
    }
    gShaderCacheLock.clear(std::memory_order_release);
    return c;
}

void destroy(Compiled* c) {
    if (c && !c->cached) gpu::destroy(c);
}

uint32_t state_regs(const Module& m) {
    const CfShape s = cf_shape(m);
    return s.syncs() ? (s.slots() + 3) / 4 : 0;
}

#if defined(__i386__)
// krnl's i686-none-elf C++ ABI only guarantees word alignment. rivr's
// i386 backend expects a 16-byte aligned stack at the call instruction
// and can fold vector spills into alignment-sensitive SSE operands.
__attribute__((naked, noinline, cdecl)) static void run_aligned(EntryFn, RunCtx*) {
    __asm__ volatile(
        "pushl %ebp\n\t"
        "movl %esp, %ebp\n\t"
        "andl $-16, %esp\n\t"
        "subl $12, %esp\n\t"
        "pushl 12(%ebp)\n\t"
        "call *8(%ebp)\n\t"
        "leave\n\t"
        "ret");
}
#endif

void run(const Compiled* c, RunCtx* ctx) {
    if (!c || !c->entry) return;
#if defined(__i386__)
    run_aligned(c->entry, ctx);
#else
    c->entry(ctx);
#endif
}

} // namespace gpu::shader::jit
