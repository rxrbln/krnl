// ISA-agnostic native JIT compiler for 3D software ROP (depth test + color blend/pack)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_pipe_rast_jit.h"
#include "codegen/jit.h"
#include "codegen/target.h"
#include "comp/compile.h"
#include "comp/ir.h"
#include "core/util/jit_cache.h"
#include "core/util/jit_vlen.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace gpu::sw::detail::jit_rop {
namespace {

// 1/255 as hi + lo, hi of 16 significant bits: i * hi is exact for 8-bit i, so i * hi + i * lo rounds as i / 255
constexpr float kInv255Hi = 0x1.01p-8f, kInv255Lo = 0x1.010102p-24f;

struct Builder {
    IRFunc* f;
    Block* bb;
    bool big_endian;

    ::Inst* add(::Inst* i) {
        bb->insts.push(i);
        return i;
    }
    ::Inst* c64(i64 v) { return add(f->newConst(v, IT_W, bb)); }
    ::Inst* cf32(float v) {
        uint32_t b = 0;
        memcpy(&b, &v, 4);
        return add(f->newConst(static_cast<i64>(b), IT_F32, bb));
    }
    ::Inst* op1(::Op op, u8 ty, ::Inst* a) { return add(f->newInst(op, ty, bb, IRFunc::zeroLoc, a)); }
    ::Inst* op2(::Op op, u8 ty, ::Inst* a, ::Inst* b) { return add(f->newInst(op, ty, bb, IRFunc::zeroLoc, a, b)); }
    // a < b ? a : b and b < a ? a : b (FMM_ORD; rivr lowers on every target and promotes safe clamps to FMM_NUM)
    ::Inst* fmin(::Inst* a, ::Inst* b) { return op2(::Op::FMin, IT_F32, a, b); }
    ::Inst* fmax(::Inst* a, ::Inst* b) { return op2(::Op::FMax, IT_F32, a, b); }
    ::Inst* ptrAdd(::Inst* base, i64 off) { return off == 0 ? base : op2(::Op::Add, IT_W, base, c64(off)); }
    ::Inst* loadRaw(u8 ty, u8 size, ::Inst* addr, bool sign = false) {
        ::Inst* i = f->newInst(::Op::Load, ty, bb, IRFunc::zeroLoc, addr);
        i->size = size;
        i->sign = sign;
        return add(i);
    }
    ::Inst* loadLE32(::Inst* addr) {
        ::Inst* v = loadRaw(IT_W, 4, addr);
        if (big_endian) {
            ::Inst* bs = f->newInst(::Op::Bswap, IT_W, bb, IRFunc::zeroLoc, v);
            bs->imm = 32;
            v = add(bs);
        }
        return v;
    }
    void storeRaw(u8 size, ::Inst* addr, ::Inst* val) {
        ::Inst* i = f->newInst(::Op::Store, IT_VOID, bb, IRFunc::zeroLoc, addr, val);
        i->size = size;
        add(i);
    }
    void storeLE32(::Inst* addr, ::Inst* val) {
        if (big_endian) {
            ::Inst* bs = f->newInst(::Op::Bswap, IT_W, bb, IRFunc::zeroLoc, val);
            bs->imm = 32;
            val = add(bs);
        }
        storeRaw(4, addr, val);
    }
    ::Inst* slot(u32 size, u32 align) {
        u32 idx = f->slots.n;
        f->slots.push(Slot{size, align});
        ::Inst* i = f->newInst(::Op::Slot, IT_W, bb);
        i->imm = idx;
        return add(i);
    }
    ::Inst* select(::Inst* cond, ::Inst* tv, ::Inst* fv) {
        return add(f->newInst(::Op::Select, IT_W, bb, IRFunc::zeroLoc, cond, tv, fv));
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
    ::Inst* f2i(::Inst* fv) {
        ::Inst* i = f->newInst(::Op::FToI, IT_W, bb, IRFunc::zeroLoc, fv);
        i->sign = true;
        return add(i);
    }
    ::Inst* i2f(::Inst* iv) {
        ::Inst* i = f->newInst(::Op::IToF, IT_F32, bb, IRFunc::zeroLoc, iv);
        i->sign = true;
        return add(i);
    }
    // NaN gives 0, as fmath::clamp
    ::Inst* clamp01(::Inst* fv) {
        return fmin(fmax(fv, cf32(0.0f)), cf32(1.0f));
    }
    // round(c * (2^bits - 1)) of c in [0, 1] as unorm(): c * 2^bits - c with c * 2^bits = xi + xf exact,
    // so the result is xi, one more when xf - c >= 1/2, one less when xf - c < -1/2 (both compares exact)
    ::Inst* packUnorm(::Inst* c, int bits) {
        ::Inst* x = op2(::Op::FMul, IT_F32, c, cf32(static_cast<float>(1u << bits)));
        ::Inst* xi = f2i(x);
        ::Inst* xf = op2(::Op::FSub, IT_F32, x, i2f(xi));
        ::Inst* up = op2(::Op::FLe, IT_W, c, op2(::Op::FSub, IT_F32, xf, cf32(0.5f)));
        ::Inst* down = op2(::Op::FLt, IT_W, op2(::Op::FAdd, IT_F32, xf, cf32(0.5f)), c);
        return op2(::Op::Sub, IT_W, op2(::Op::Add, IT_W, xi, up), down);
    }
    ::Inst* packUnorm8(::Inst* fv) { return packUnorm(clamp01(fv), 8); }
    // i / 255 correctly rounded as un8()
    ::Inst* unpackUnorm8(::Inst* word, int shift) {
        ::Inst* ch = shift ? op2(::Op::ShrL, IT_W, word, c64(shift)) : word;
        ::Inst* fv = i2f(op2(::Op::And, IT_W, ch, c64(0xff)));
        return op2(::Op::FAdd, IT_F32, op2(::Op::FMul, IT_F32, fv, cf32(kInv255Hi)), op2(::Op::FMul, IT_F32, fv, cf32(kInv255Lo)));
    }
    // Vector forms of the above on four IT_VF32 lanes, with splats made once (compare masks are all ones)
    struct VConv {
        ::Inst *zero, *one, *half, *hi, *lo, *scale;
    };
    VConv vconv(int bits) {
        auto sp = [&](float v) { return op1(::Op::VSplat, IT_VF32, cf32(v)); };
        return VConv{sp(0.0f), sp(1.0f), sp(0.5f), sp(kInv255Hi), sp(kInv255Lo), sp(static_cast<float>(1u << bits))};
    }
    ::Inst* vclamp01(::Inst* v, const VConv& k) { return op2(::Op::FMin, IT_VF32, op2(::Op::FMax, IT_VF32, v, k.zero), k.one); }
    ::Inst* vpackUnorm(::Inst* c, const VConv& k) {
        ::Inst* x = op2(::Op::FMul, IT_VF32, c, k.scale);
        ::Inst* xi = add(f->newInst(::Op::FToI, IT_V32, bb, IRFunc::zeroLoc, x));
        xi->sign = true;
        ::Inst* xif = add(f->newInst(::Op::IToF, IT_VF32, bb, IRFunc::zeroLoc, xi));
        xif->sign = true;
        ::Inst* xf = op2(::Op::FSub, IT_VF32, x, xif);
        ::Inst* up = op2(::Op::FLe, IT_V32, c, op2(::Op::FSub, IT_VF32, xf, k.half));
        ::Inst* down = op2(::Op::FLt, IT_V32, op2(::Op::FAdd, IT_VF32, xf, k.half), c);
        return op2(::Op::Add, IT_V32, op2(::Op::Sub, IT_V32, xi, up), down);
    }
    ::Inst* vunpackUnorm8(::Inst* ch, const VConv& k) {
        ::Inst* fv = add(f->newInst(::Op::IToF, IT_VF32, bb, IRFunc::zeroLoc, ch));
        fv->sign = true;
        return op2(::Op::FAdd, IT_VF32, op2(::Op::FMul, IT_VF32, fv, k.hi), op2(::Op::FMul, IT_VF32, fv, k.lo));
    }
};

static bool supported_rt_fmt(PipeFmt fmt, int& rShift, int& bShift, bool& hasAlpha) {
    switch (fmt) {
    case PipeFmt::kB8G8R8A8Unorm: rShift = 16; bShift = 0; hasAlpha = true; return true;
    case PipeFmt::kR8G8B8A8Unorm: rShift = 0; bShift = 16; hasAlpha = true; return true;
    default: return false;
    }
}

static ::Inst* emit_blend_factor(Builder& B, PipeBlendFactor bf, int c, ::Inst* const s[4], ::Inst* const s1[4],
                                 ::Inst* const d[4], ::Inst* const bc[4]) {
    ::Inst* one = B.cf32(1.0f);
    switch (bf) {
    case PipeBlendFactor::kZero: return B.cf32(0.0f);
    case PipeBlendFactor::kOne: return one;
    case PipeBlendFactor::kSrcColor: return s[c];
    case PipeBlendFactor::kOneMinusSrcColor: return B.op2(::Op::FSub, IT_F32, one, s[c]);
    case PipeBlendFactor::kDstColor: return d[c];
    case PipeBlendFactor::kOneMinusDstColor: return B.op2(::Op::FSub, IT_F32, one, d[c]);
    case PipeBlendFactor::kSrcAlpha: return s[3];
    case PipeBlendFactor::kOneMinusSrcAlpha: return B.op2(::Op::FSub, IT_F32, one, s[3]);
    case PipeBlendFactor::kDstAlpha: return d[3];
    case PipeBlendFactor::kOneMinusDstAlpha: return B.op2(::Op::FSub, IT_F32, one, d[3]);
    case PipeBlendFactor::kConstColor: return bc[c];
    case PipeBlendFactor::kOneMinusConstColor: return B.op2(::Op::FSub, IT_F32, one, bc[c]);
    case PipeBlendFactor::kConstAlpha: return bc[3];
    case PipeBlendFactor::kOneMinusConstAlpha: return B.op2(::Op::FSub, IT_F32, one, bc[3]);
    case PipeBlendFactor::kSrcAlphaSaturate:
        return c == 3 ? one : B.fmin(s[3], B.op2(::Op::FSub, IT_F32, one, d[3]));
    case PipeBlendFactor::kSrc1Color: return s1[c];
    case PipeBlendFactor::kOneMinusSrc1Color: return B.op2(::Op::FSub, IT_F32, one, s1[c]);
    case PipeBlendFactor::kSrc1Alpha: return s1[3];
    case PipeBlendFactor::kOneMinusSrc1Alpha: return B.op2(::Op::FSub, IT_F32, one, s1[3]);
    }
    return B.cf32(0.0f);
}

static ::Inst* emit_blend_eq(Builder& B, PipeBlendEq eq, ::Inst* s, ::Inst* sf, ::Inst* d, ::Inst* df) {
    switch (eq) {
    case PipeBlendEq::kSubtract:
        return B.op2(::Op::FSub, IT_F32, B.op2(::Op::FMul, IT_F32, s, sf), B.op2(::Op::FMul, IT_F32, d, df));
    case PipeBlendEq::kReverseSubtract:
        return B.op2(::Op::FSub, IT_F32, B.op2(::Op::FMul, IT_F32, d, df), B.op2(::Op::FMul, IT_F32, s, sf));
    case PipeBlendEq::kMin: return B.fmin(s, d);
    case PipeBlendEq::kMax: return B.fmax(s, d);
    default:
        return B.op2(::Op::FAdd, IT_F32, B.op2(::Op::FMul, IT_F32, s, sf), B.op2(::Op::FMul, IT_F32, d, df));
    }
}

static bool uses_src1(PipeBlendFactor bf) {
    return bf == PipeBlendFactor::kSrc1Color || bf == PipeBlendFactor::kOneMinusSrc1Color ||
           bf == PipeBlendFactor::kSrc1Alpha || bf == PipeBlendFactor::kOneMinusSrc1Alpha;
}

static bool emit_rt_ir(IRModule& M, const Target& T, PipeFmt fmt, const pipe::Blend& b, bool full) {
    // Fast opaque 16-bit RGB565 and 128-bit RGBA32F render target paths.
    if ((fmt == PipeFmt::kB5G6R5Unorm || fmt == PipeFmt::kR32G32B32A32Float) && !b.enable && full && !T.bigEndian) {
        IRFunc* f = M.A.make<IRFunc>();
        f->name = strtab.intern("sw_rt_quad");
        f->index = M.funcs.n;
        f->retTy = IT_VOID;
        f->retVal = false;
        f->exported = true;
        for (int i = 0; i < 6; ++i) f->paramTy.push(IT_W);
        f->nparams = 6;
        M.funcs.push(f);
        Block* bEntry = f->newBlock(nullptr);
        Builder B{f, bEntry, false};
        ::Inst* pxBase = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
        pxBase->imm = 1;
        ::Inst* pitchArg = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
        pitchArg->imm = 2;
        ::Inst* colPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
        colPtr->imm = 3;
        ::Inst* maskArg = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
        maskArg->imm = 5;
        ::Inst* pitch = B.op2(::Op::And, IT_W, pitchArg, B.c64(0xffffffffll));
        const int bpp = fmt == PipeFmt::kB5G6R5Unorm ? 2 : 16;
        for (int l = 0; l < 4; ++l) {
            Block* bLane = f->newBlock(nullptr);
            Block* bNext = f->newBlock(nullptr);
            B.condBr(B.op2(::Op::Ne, IT_W, B.op2(::Op::And, IT_W, maskArg, B.c64(1ll << l)), B.c64(0)), bLane, bNext);
            B.bb = bLane;
            ::Inst* addr = pxBase;
            if (l >> 1) addr = B.op2(::Op::Add, IT_W, addr, pitch);
            if (l & 1) addr = B.ptrAdd(addr, bpp);
            if (fmt == PipeFmt::kB5G6R5Unorm) {
                ::Inst* r5 = B.packUnorm(B.clamp01(B.loadRaw(IT_F32, 4, B.ptrAdd(colPtr, l * 4))), 5);
                ::Inst* g6 = B.packUnorm(B.clamp01(B.loadRaw(IT_F32, 4, B.ptrAdd(colPtr, 16 + l * 4))), 6);
                ::Inst* b5 = B.packUnorm(B.clamp01(B.loadRaw(IT_F32, 4, B.ptrAdd(colPtr, 32 + l * 4))), 5);
                ::Inst* p16 = B.op2(::Op::Or, IT_W, B.op2(::Op::Shl, IT_W, r5, B.c64(11)),
                                    B.op2(::Op::Or, IT_W, B.op2(::Op::Shl, IT_W, g6, B.c64(5)), b5));
                B.storeRaw(2, addr, p16);
            } else {
                for (int c = 0; c < 4; ++c)
                    B.storeRaw(4, B.ptrAdd(addr, c * 4), B.loadRaw(IT_W, 4, B.ptrAdd(colPtr, c * 16 + l * 4)));
            }
            B.br(bNext);
            B.bb = bNext;
        }
        B.add(f->newInst(::Op::Ret, IT_VOID, B.bb));
        return true;
    }

    int rShift = 0, bShift = 0;
    bool hasAlpha = true;
    if (!supported_rt_fmt(fmt, rShift, bShift, hasAlpha)) return false;

    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern("sw_rt_quad");
    f->index = M.funcs.n;
    f->retTy = IT_VOID;
    f->retVal = false;
    f->exported = true;
    // (const Rt& rt, uint8_t* px, uint32_t pitch, const ip::Reg& col, const ip::Reg& src1, uint32_t mask)
    for (int i = 0; i < 6; ++i) f->paramTy.push(IT_W);
    f->nparams = 6;
    M.funcs.push(f);

    const bool blendEn = b.enable;
    const bool needSrc1 = blendEn && (uses_src1(b.src_rgb) || uses_src1(b.dst_rgb) || uses_src1(b.src_a) || uses_src1(b.dst_a));
    const bool useVec = (T.features & FT_VEC) && T.vec.width(IT_VF32) == 16 && full && !T.bigEndian;

    Block* bEntry = f->newBlock(nullptr);
    Builder B{f, bEntry, T.bigEndian};

    ::Inst* rtPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    rtPtr->imm = 0;
    ::Inst* pxBase = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    pxBase->imm = 1;
    ::Inst* pitchArg = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    pitchArg->imm = 2;
    ::Inst* colPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    colPtr->imm = 3;
    ::Inst* src1Ptr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    src1Ptr->imm = 4;
    ::Inst* maskArg = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    maskArg->imm = 5;

    ::Inst* pitch = B.op2(::Op::And, IT_W, pitchArg, B.c64(0xffffffffll));
    ::Inst* wmask = full ? nullptr : B.loadLE32(B.ptrAdd(rtPtr, offsetof(Rt, wmask)));
    ::Inst* bc[4] = {};
    if (blendEn) {
        for (int c = 0; c < 4; ++c) bc[c] = B.loadRaw(IT_F32, 4, B.ptrAdd(rtPtr, offsetof(Rt, bc) + c * 4));
    }

    // 4-lane IT_VF32 SIMD fast path for full-quad coverage (mask == 0xf) when FT_VEC is available.
    if (useVec) {
        Block* bSimd = f->newBlock(nullptr);
        Block* bScalar = f->newBlock(nullptr);
        B.condBr(B.op2(::Op::Eq, IT_W, maskArg, B.c64(0xf)), bSimd, bScalar);

        B.bb = bSimd;
        ::Inst* vl = jit_vlen4(B, T.vec.partial);
        auto vloadF = [&](::Inst* addr) {
            ::Inst* i = f->newInst(::Op::VLoad, IT_VF32, bSimd, IRFunc::zeroLoc, addr, vl);
            i->size = 4;
            return B.add(i);
        };
        auto vsplatF = [&](::Inst* sc) { return B.op1(::Op::VSplat, IT_VF32, sc); };
        auto vsplatI = [&](int64_t val) { return B.op1(::Op::VSplat, IT_V32, B.c64(val)); };
        const Builder::VConv vk = B.vconv(8);
        ::Inst* vf0 = vk.zero;
        ::Inst* vf1 = vk.one;
        ::Inst* viFF = vsplatI(0xff);
        auto vclamp01 = [&](::Inst* v) { return B.vclamp01(v, vk); };

        ::Inst* vs[4];
        for (int c = 0; c < 4; ++c) vs[c] = vclamp01(vloadF(B.ptrAdd(colPtr, c * 16)));

        if (blendEn) {
            // Load 2x2 destination quad directly into a SIMD register via 2x64-bit strided VLoad (aux=5, zero stack).
            ::Inst* qLd = f->newInst(::Op::VLoad, IT_V32, bSimd, IRFunc::zeroLoc, pxBase, pitch);
            qLd->size = 4;
            qLd->aux = 5;
            ::Inst* vDst = B.add(qLd);
            ::Inst* vd[4];
            const int shifts[4] = {rShift, 8, bShift, 24};
            for (int c = 0; c < 4; ++c) {
                if (c == 3 && !hasAlpha) {
                    vd[c] = vf1;
                    continue;
                }
                ::Inst* ch = shifts[c] ? B.op2(::Op::ShrL, IT_V32, vDst, B.c64(shifts[c])) : vDst;
                vd[c] = B.vunpackUnorm8(B.op2(::Op::And, IT_V32, ch, viFF), vk);
            }
            ::Inst* vs1[4] = {};
            if (needSrc1)
                for (int c = 0; c < 4; ++c) vs1[c] = vclamp01(vloadF(B.ptrAdd(src1Ptr, c * 16)));
            ::Inst* vbc[4];
            for (int c = 0; c < 4; ++c) vbc[c] = vsplatF(bc[c]);

            const bool needOneMinusSrcA = b.src_rgb == PipeBlendFactor::kOneMinusSrcAlpha ||
                                          b.dst_rgb == PipeBlendFactor::kOneMinusSrcAlpha ||
                                          b.src_a == PipeBlendFactor::kOneMinusSrcAlpha ||
                                          b.dst_a == PipeBlendFactor::kOneMinusSrcAlpha;
            ::Inst* vOneMinusSrcA = needOneMinusSrcA ? B.op2(::Op::FSub, IT_VF32, vf1, vs[3]) : nullptr;

            auto vbf = [&](PipeBlendFactor bf, int c) -> ::Inst* {
                switch (bf) {
                case PipeBlendFactor::kZero: return vf0;
                case PipeBlendFactor::kOne: return vf1;
                case PipeBlendFactor::kSrcColor: return vs[c];
                case PipeBlendFactor::kOneMinusSrcColor: return B.op2(::Op::FSub, IT_VF32, vf1, vs[c]);
                case PipeBlendFactor::kDstColor: return vd[c];
                case PipeBlendFactor::kOneMinusDstColor: return B.op2(::Op::FSub, IT_VF32, vf1, vd[c]);
                case PipeBlendFactor::kSrcAlpha: return vs[3];
                case PipeBlendFactor::kOneMinusSrcAlpha: return vOneMinusSrcA;
                case PipeBlendFactor::kDstAlpha: return vd[3];
                case PipeBlendFactor::kOneMinusDstAlpha: return B.op2(::Op::FSub, IT_VF32, vf1, vd[3]);
                case PipeBlendFactor::kConstColor: return vbc[c];
                case PipeBlendFactor::kOneMinusConstColor: return B.op2(::Op::FSub, IT_VF32, vf1, vbc[c]);
                case PipeBlendFactor::kConstAlpha: return vbc[3];
                case PipeBlendFactor::kOneMinusConstAlpha: return B.op2(::Op::FSub, IT_VF32, vf1, vbc[3]);
                case PipeBlendFactor::kSrcAlphaSaturate:
                    return c == 3 ? vf1 : B.op2(::Op::FMin, IT_VF32, vs[3], B.op2(::Op::FSub, IT_VF32, vf1, vd[3]));
                case PipeBlendFactor::kSrc1Color: return vs1[c];
                case PipeBlendFactor::kOneMinusSrc1Color: return B.op2(::Op::FSub, IT_VF32, vf1, vs1[c]);
                case PipeBlendFactor::kSrc1Alpha: return vs1[3];
                case PipeBlendFactor::kOneMinusSrc1Alpha: return B.op2(::Op::FSub, IT_VF32, vf1, vs1[3]);
                }
                return vf0;
            };
            ::Inst* vout[4];
            for (int c = 0; c < 4; ++c) {
                const bool isA = c == 3;
                const PipeBlendFactor sfK = isA ? b.src_a : b.src_rgb;
                const PipeBlendFactor dfK = isA ? b.dst_a : b.dst_rgb;
                const PipeBlendEq eq = isA ? b.eq_a : b.eq_rgb;
                if (eq == PipeBlendEq::kMin) {
                    vout[c] = B.op2(::Op::FMin, IT_VF32, vs[c], vd[c]);
                } else if (eq == PipeBlendEq::kMax) {
                    vout[c] = B.op2(::Op::FMax, IT_VF32, vs[c], vd[c]);
                } else {
                    ::Inst* sTerm = sfK == PipeBlendFactor::kZero ? nullptr
                                  : sfK == PipeBlendFactor::kOne  ? vs[c]
                                                                  : B.op2(::Op::FMul, IT_VF32, vs[c], vbf(sfK, c));
                    ::Inst* dTerm = dfK == PipeBlendFactor::kZero ? nullptr
                                  : dfK == PipeBlendFactor::kOne  ? vd[c]
                                                                  : B.op2(::Op::FMul, IT_VF32, vd[c], vbf(dfK, c));
                    if (eq == PipeBlendEq::kSubtract)
                        vout[c] = B.op2(::Op::FSub, IT_VF32, sTerm ? sTerm : vf0, dTerm ? dTerm : vf0);
                    else if (eq == PipeBlendEq::kReverseSubtract)
                        vout[c] = B.op2(::Op::FSub, IT_VF32, dTerm ? dTerm : vf0, sTerm ? sTerm : vf0);
                    else if (!sTerm) vout[c] = dTerm ? dTerm : vf0;
                    else if (!dTerm) vout[c] = sTerm;
                    else vout[c] = B.op2(::Op::FAdd, IT_VF32, sTerm, dTerm);
                }
            }
            for (int c = 0; c < 4; ++c) vs[c] = vclamp01(vout[c]);
        }

        // Scale to [0..255] and pack all 4 pixels completely in SIMD registers (FToI + Shl + Or).
        ::Inst* vPack = nullptr;
        const int pShifts[4] = {rShift, 8, bShift, 24};
        for (int c = 0; c < 4; ++c) {
            ::Inst* chI = nullptr;
            if (c == 3 && !hasAlpha) {
                chI = viFF;
            } else {
                chI = B.vpackUnorm(vs[c], vk);
            }
            ::Inst* sCh = pShifts[c] ? B.op2(::Op::Shl, IT_V32, chI, B.c64(pShifts[c])) : chI;
            vPack = c == 0 ? sCh : B.op2(::Op::Or, IT_V32, vPack, sCh);
        }
        // Store 2x2 packed quad directly from SIMD register via 2x64-bit strided VStore (aux=5, zero stack).
        ::Inst* qSt = f->newInst(::Op::VStore, IT_VOID, bSimd, IRFunc::zeroLoc, pxBase, vPack, pitch);
        qSt->size = 4;
        qSt->aux = 5;
        B.add(qSt);
        B.add(f->newInst(::Op::Ret, IT_VOID, bSimd));

        B.bb = bScalar;
    }

    // Unrolled 4-pixel quad loop (l = 0..3) with per-lane mask check.
    for (int l = 0; l < 4; ++l) {
        Block* bLane = f->newBlock(nullptr);
        Block* bNext = f->newBlock(nullptr);
        ::Inst* active = B.op2(::Op::And, IT_W, maskArg, B.c64(1ll << l));
        B.condBr(B.op2(::Op::Ne, IT_W, active, B.c64(0)), bLane, bNext);

        B.bb = bLane;
        ::Inst* addr = pxBase;
        if (l >> 1) addr = B.op2(::Op::Add, IT_W, addr, pitch);
        if (l & 1) addr = B.ptrAdd(addr, 4);

        ::Inst* s[4];
        for (int c = 0; c < 4; ++c) s[c] = B.clamp01(B.loadRaw(IT_F32, 4, B.ptrAdd(colPtr, c * 16 + l * 4)));

        ::Inst* dWord = (blendEn || !full) ? B.loadLE32(addr) : nullptr;
        if (blendEn) {
            ::Inst* s1[4] = {};
            if (needSrc1)
                for (int c = 0; c < 4; ++c) s1[c] = B.clamp01(B.loadRaw(IT_F32, 4, B.ptrAdd(src1Ptr, c * 16 + l * 4)));
            ::Inst* d[4] = {
                B.unpackUnorm8(dWord, rShift),
                B.unpackUnorm8(dWord, 8),
                B.unpackUnorm8(dWord, bShift),
                hasAlpha ? B.unpackUnorm8(dWord, 24) : B.cf32(1.0f),
            };
            ::Inst* out[4];
            for (int c = 0; c < 4; ++c) {
                const bool isA = c == 3;
                ::Inst* sf = emit_blend_factor(B, isA ? b.src_a : b.src_rgb, c, s, s1, d, bc);
                ::Inst* df = emit_blend_factor(B, isA ? b.dst_a : b.dst_rgb, c, s, s1, d, bc);
                out[c] = emit_blend_eq(B, isA ? b.eq_a : b.eq_rgb, s[c], sf, d[c], df);
            }
            for (int c = 0; c < 4; ++c) s[c] = out[c];
        }

        ::Inst* r8 = B.packUnorm8(s[0]);
        ::Inst* g8 = B.packUnorm8(s[1]);
        ::Inst* b8 = B.packUnorm8(s[2]);
        ::Inst* a8 = hasAlpha ? B.packUnorm8(s[3]) : B.c64(0xff);
        ::Inst* packed = B.op2(::Op::Or, IT_W, rShift ? B.op2(::Op::Shl, IT_W, r8, B.c64(rShift)) : r8,
                               B.op2(::Op::Shl, IT_W, g8, B.c64(8)));
        packed = B.op2(::Op::Or, IT_W, packed, bShift ? B.op2(::Op::Shl, IT_W, b8, B.c64(bShift)) : b8);
        packed = B.op2(::Op::Or, IT_W, packed, B.op2(::Op::Shl, IT_W, a8, B.c64(24)));

        if (!full) {
            ::Inst* kept = B.op2(::Op::And, IT_W, dWord, B.op1(::Op::Not, IT_W, wmask));
            packed = B.op2(::Op::Or, IT_W, kept, B.op2(::Op::And, IT_W, packed, wmask));
        }
        B.storeLE32(addr, packed);
        B.br(bNext);
        B.bb = bNext;
    }

    B.add(f->newInst(::Op::Ret, IT_VOID, B.bb));
    return true;
}

static bool emit_ds_ir(IRModule& M, const Target& T, PipeFmt fmt, PipeCompare zfunc, bool write) {
    if (fmt != PipeFmt::kZ32Float && fmt != PipeFmt::kZ24UnormS8Uint && fmt != PipeFmt::kZ16Unorm) return false;
    const bool isZ24 = fmt == PipeFmt::kZ24UnormS8Uint;
    const bool isZ16 = fmt == PipeFmt::kZ16Unorm;

    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern("sw_ds_quad");
    f->index = M.funcs.n;
    f->retTy = IT_W;
    f->retVal = true;
    f->exported = true;
    // (const Ds& ds, int32_t qx, int32_t qy, const float z[4], uint32_t mask, bool front)
    for (int i = 0; i < 6; ++i) f->paramTy.push(IT_W);
    f->nparams = 6;
    M.funcs.push(f);

    Block* bEntry = f->newBlock(nullptr);
    Builder B{f, bEntry, T.bigEndian};

    ::Inst* dsPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    dsPtr->imm = 0;
    ::Inst* qxArg = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    qxArg->imm = 1;
    ::Inst* qyArg = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    qyArg->imm = 2;
    ::Inst* zPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    zPtr->imm = 3;
    ::Inst* maskArg = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    maskArg->imm = 4;

    if (zfunc == PipeCompare::kNever) {
        B.add(f->newInst(::Op::Ret, IT_VOID, bEntry, IRFunc::zeroLoc, B.c64(0)));
        return true;
    }

    ::Inst* zBase = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(dsPtr, offsetof(Ds, z) + offsetof(DsPlane, base)));
    ::Inst* pitch = B.loadRaw(IT_W, 4, B.ptrAdd(dsPtr, offsetof(Ds, z) + offsetof(DsPlane, pitch)));
    ::Inst* qx = B.op2(::Op::And, IT_W, qxArg, B.c64(0xffffffffll));
    ::Inst* qy = B.op2(::Op::And, IT_W, qyArg, B.c64(0xffffffffll));
    ::Inst* pxBase = B.op2(::Op::Add, IT_W, zBase,
                           B.op2(::Op::Add, IT_W, B.op2(::Op::Mul, IT_W, qy, pitch), B.op2(::Op::Shl, IT_W, qx, B.c64(isZ16 ? 1 : 2))));

    ::Inst* passSlot = B.slot(4, 4);
    const bool useVec = !isZ16 && (T.features & FT_VEC) && T.vec.width(IT_VF32) == 16 && !T.bigEndian;
    if (useVec) {
        Block* bSimd = f->newBlock(nullptr);
        Block* bScalar = f->newBlock(nullptr);
        B.condBr(B.op2(::Op::Eq, IT_W, maskArg, B.c64(0xf)), bSimd, bScalar);

        B.bb = bSimd;
        ::Inst* vl = jit_vlen4(B, T.vec.partial);
        auto vload = [&](IType ty, ::Inst* addr) {
            ::Inst* i = f->newInst(::Op::VLoad, ty, bSimd, IRFunc::zeroLoc, addr, vl);
            i->size = 4;
            return B.add(i);
        };
        auto vloadQuad = [&](IType ty) {
            ::Inst* i = f->newInst(::Op::VLoad, ty, bSimd, IRFunc::zeroLoc, pxBase, pitch);
            i->size = 4;
            i->aux = 5;
            return B.add(i);
        };
        ::Inst* zf = vload(IT_VF32, zPtr);
        ::Inst* cmpV = nullptr;
        ::Inst* newV = nullptr;
        ::Inst* oldV = nullptr;

        if (isZ24) {
            const Builder::VConv vk = B.vconv(24);
            ::Inst* mask24 = B.op1(::Op::VSplat, IT_V32, B.c64(0xffffff));
            ::Inst* maskSt = B.op1(::Op::VSplat, IT_V32, B.c64(static_cast<i64>(0xff000000u)));
            ::Inst* zi = B.vpackUnorm(B.vclamp01(zf, vk), vk);
            oldV = vloadQuad(IT_V32);
            ::Inst* zs = B.op2(::Op::And, IT_V32, oldV, mask24);
            newV = B.op2(::Op::Or, IT_V32, zi, B.op2(::Op::And, IT_V32, oldV, maskSt));
            // 24-bit unsigned fits in signed 31-bit so signed vector compares are exact.
            switch (zfunc) {
            case PipeCompare::kLess: cmpV = B.op2(::Op::LtS, IT_V32, zi, zs); break;
            case PipeCompare::kEqual: cmpV = B.op2(::Op::Eq, IT_V32, zi, zs); break;
            case PipeCompare::kLessEqual: cmpV = B.op1(::Op::Not, IT_V32, B.op2(::Op::LtS, IT_V32, zs, zi)); break;
            case PipeCompare::kGreater: cmpV = B.op2(::Op::LtS, IT_V32, zs, zi); break;
            case PipeCompare::kNotEqual: cmpV = B.op2(::Op::Ne, IT_V32, zi, zs); break;
            case PipeCompare::kGreaterEqual: cmpV = B.op1(::Op::Not, IT_V32, B.op2(::Op::LtS, IT_V32, zi, zs)); break;
            default: cmpV = B.op1(::Op::VSplat, IT_V32, B.c64(-1)); break;
            }
        } else {
            ::Inst* zsf = vloadQuad(IT_VF32);
            oldV = B.op1(::Op::Bitcast, IT_V32, zsf);
            newV = B.op1(::Op::Bitcast, IT_V32, zf);
            switch (zfunc) {
            case PipeCompare::kLess: cmpV = B.op2(::Op::FLt, IT_V32, zf, zsf); break;
            case PipeCompare::kEqual: cmpV = B.op2(::Op::FEq, IT_V32, zf, zsf); break;
            case PipeCompare::kLessEqual: cmpV = B.op2(::Op::FLe, IT_V32, zf, zsf); break;
            case PipeCompare::kGreater: cmpV = B.op2(::Op::FLt, IT_V32, zsf, zf); break;
            case PipeCompare::kNotEqual: cmpV = B.op2(::Op::FNe, IT_V32, zf, zsf); break;
            case PipeCompare::kGreaterEqual: cmpV = B.op2(::Op::FLe, IT_V32, zsf, zf); break;
            default: cmpV = B.op1(::Op::VSplat, IT_V32, B.c64(-1)); break;
            }
        }
        // Single-instruction lane sign-bit mask extraction via Op::VMask (movmskps on x86).
        ::Inst* pass = B.op1(::Op::VMask, IT_W, cmpV);

        if (write) {
            Block* bWrite = f->newBlock(nullptr);
            Block* bRet = f->newBlock(nullptr);
            B.condBr(B.op2(::Op::Ne, IT_W, pass, B.c64(0)), bWrite, bRet);
            B.bb = bWrite;
            ::Inst* merged = B.add(f->newInst(::Op::Select, IT_V32, bWrite, IRFunc::zeroLoc, cmpV, newV, oldV));
            ::Inst* qSt = f->newInst(::Op::VStore, IT_VOID, bWrite, IRFunc::zeroLoc, pxBase, merged, pitch);
            qSt->size = 4;
            qSt->aux = 5;
            B.add(qSt);
            B.br(bRet);
            B.bb = bRet;
        }
        B.add(f->newInst(::Op::Ret, IT_VOID, B.bb, IRFunc::zeroLoc, pass));
        B.bb = bScalar;
    }
    B.storeRaw(4, passSlot, B.c64(0));

    for (int l = 0; l < 4; ++l) {
        Block* bLane = f->newBlock(nullptr);
        Block* bNext = f->newBlock(nullptr);
        ::Inst* active = B.op2(::Op::And, IT_W, maskArg, B.c64(1ll << l));
        B.condBr(B.op2(::Op::Ne, IT_W, active, B.c64(0)), bLane, bNext);

        B.bb = bLane;
        ::Inst* addr = pxBase;
        if (l >> 1) addr = B.op2(::Op::Add, IT_W, addr, pitch);
        if (l & 1) addr = B.ptrAdd(addr, isZ16 ? 2 : 4);

        ::Inst* zf = B.loadRaw(IT_F32, 4, B.ptrAdd(zPtr, l * 4));
        ::Inst* ok = nullptr;
        ::Inst* newWord = nullptr;

        if (isZ16) {
            ::Inst* zi = B.packUnorm(B.clamp01(zf), 16);
            ::Inst* zs = B.loadRaw(IT_W, 2, addr);
            newWord = zi;
            switch (zfunc) {
            case PipeCompare::kLess: ok = B.op2(::Op::LtU, IT_W, zi, zs); break;
            case PipeCompare::kEqual: ok = B.op2(::Op::Eq, IT_W, zi, zs); break;
            case PipeCompare::kLessEqual: ok = B.op2(::Op::LeU, IT_W, zi, zs); break;
            case PipeCompare::kGreater: ok = B.op2(::Op::LtU, IT_W, zs, zi); break;
            case PipeCompare::kNotEqual: ok = B.op2(::Op::Ne, IT_W, zi, zs); break;
            case PipeCompare::kGreaterEqual: ok = B.op2(::Op::LeU, IT_W, zs, zi); break;
            default: ok = B.c64(1); break;
            }
        } else if (isZ24) {
            ::Inst* zi = B.packUnorm(B.clamp01(zf), 24);
            ::Inst* oldW = B.loadLE32(addr);
            ::Inst* zs = B.op2(::Op::And, IT_W, oldW, B.c64(0xffffff));
            newWord = B.op2(::Op::Or, IT_W, zi, B.op2(::Op::And, IT_W, oldW, B.c64(0xff000000ll)));
            switch (zfunc) {
            case PipeCompare::kLess: ok = B.op2(::Op::LtU, IT_W, zi, zs); break;
            case PipeCompare::kEqual: ok = B.op2(::Op::Eq, IT_W, zi, zs); break;
            case PipeCompare::kLessEqual: ok = B.op2(::Op::LeU, IT_W, zi, zs); break;
            case PipeCompare::kGreater: ok = B.op2(::Op::LtU, IT_W, zs, zi); break;
            case PipeCompare::kNotEqual: ok = B.op2(::Op::Ne, IT_W, zi, zs); break;
            case PipeCompare::kGreaterEqual: ok = B.op2(::Op::LeU, IT_W, zs, zi); break;
            default: ok = B.c64(1); break;
            }
        } else {
            ::Inst* oldW = B.loadLE32(addr);
            ::Inst* zsf = B.op1(::Op::Bitcast, IT_F32, oldW);
            newWord = B.op1(::Op::Bitcast, IT_W, zf);
            switch (zfunc) {
            case PipeCompare::kLess: ok = B.op2(::Op::FLt, IT_W, zf, zsf); break;
            case PipeCompare::kEqual: ok = B.op2(::Op::FEq, IT_W, zf, zsf); break;
            case PipeCompare::kLessEqual: ok = B.op2(::Op::FLe, IT_W, zf, zsf); break;
            case PipeCompare::kGreater: ok = B.op2(::Op::FLt, IT_W, zsf, zf); break;
            case PipeCompare::kNotEqual: ok = B.op2(::Op::FNe, IT_W, zf, zsf); break;
            case PipeCompare::kGreaterEqual: ok = B.op2(::Op::FLe, IT_W, zsf, zf); break;
            default: ok = B.c64(1); break;
            }
        }

        Block* bPass = f->newBlock(nullptr);
        B.condBr(ok, bPass, bNext);
        B.bb = bPass;
        if (write) {
            if (isZ16) B.storeRaw(2, addr, newWord);
            else B.storeLE32(addr, newWord);
        }
        ::Inst* prev = B.loadRaw(IT_W, 4, passSlot);
        B.storeRaw(4, passSlot, B.op2(::Op::Or, IT_W, prev, B.c64(1ll << l)));
        B.br(bNext);
        B.bb = bNext;
    }

    ::Inst* retVal = B.loadRaw(IT_W, 4, passSlot);
    B.add(f->newInst(::Op::Ret, IT_VOID, B.bb, IRFunc::zeroLoc, retVal));
    return true;
}

static JitCache gRtCache, gRtGroupCache, gDsCache, gInterpCache, gVFetchCache;
static JitCache gTex2dCache{true}; // bilinear taps with fused multiply-adds: docs/sw-pipe.md "Conformance"

static bool emit_vfetch_ir(IRModule& M, const Target& T, PipeFmt fmt) {
    uint32_t bytes = 0, comps = 0;
    bool isUnorm8 = false;
    int rShift = 0, bShift = 0;
    switch (fmt) {
    case PipeFmt::kR32G32B32A32Float: bytes = 16; comps = 4; break;
    case PipeFmt::kR32G32B32Float: bytes = 12; comps = 3; break;
    case PipeFmt::kR32G32Float: bytes = 8; comps = 2; break;
    case PipeFmt::kR32Float: bytes = 4; comps = 1; break;
    case PipeFmt::kR8G8B8A8Unorm: bytes = 4; comps = 4; isUnorm8 = true; rShift = 0; bShift = 16; break;
    case PipeFmt::kB8G8R8A8Unorm: bytes = 4; comps = 4; isUnorm8 = true; rShift = 16; bShift = 0; break;
    default: return false;
    }

    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern("sw_vfetch_batch");
    f->index = M.funcs.n;
    f->retTy = IT_VOID;
    f->retVal = false;
    f->exported = true;
    f->paramTy.push(IT_W);
    f->nparams = 1;
    M.funcs.push(f);

    Block* bEntry = f->newBlock(nullptr);
    Block* bLoop = f->newBlock(nullptr);
    Block* bBody = f->newBlock(nullptr);
    Block* bIn = f->newBlock(nullptr);
    Block* bOob = f->newBlock(nullptr);
    Block* bNext = f->newBlock(nullptr);
    Block* bExit = f->newBlock(nullptr);

    Builder B{f, bEntry, T.bigEndian};
    ::Inst* argsPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    argsPtr->imm = 0;

    ::Inst* base = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(VFetchArgs, base)));
    ::Inst* size = B.loadRaw(IT_W, sizeof(uint64_t), B.ptrAdd(argsPtr, offsetof(VFetchArgs, size)));
    ::Inst* vids = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(VFetchArgs, vids)));
    ::Inst* offset = B.loadRaw(IT_W, 4, B.ptrAdd(argsPtr, offsetof(VFetchArgs, offset)));
    ::Inst* stride = B.loadRaw(IT_W, 4, B.ptrAdd(argsPtr, offsetof(VFetchArgs, stride)));
    ::Inst* nWord = B.loadRaw(IT_W, 4, B.ptrAdd(argsPtr, offsetof(VFetchArgs, n)));
    ::Inst* dstRegs = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(VFetchArgs, dst)));

    ::Inst* iSlot = B.slot(4, 4);
    B.storeRaw(4, iSlot, B.c64(0));
    B.br(bLoop);

    B.bb = bLoop;
    ::Inst* iVal = B.loadRaw(IT_W, 4, iSlot);
    B.condBr(B.op2(::Op::LtU, IT_W, iVal, nWord), bBody, bExit);

    B.bb = bBody;
    ::Inst* vid = B.loadRaw(IT_W, 4, B.op2(::Op::Add, IT_W, vids, B.op2(::Op::Shl, IT_W, iVal, B.c64(2))));
    ::Inst* off = B.op2(::Op::Add, IT_W, offset, B.op2(::Op::Mul, IT_W, vid, stride));
    // dstReg = dstRegs + (i/4)*64 + (i%4)*4
    ::Inst* gOff = B.op2(::Op::Shl, IT_W, B.op2(::Op::ShrL, IT_W, iVal, B.c64(2)), B.c64(6));
    ::Inst* lOff = B.op2(::Op::Shl, IT_W, B.op2(::Op::And, IT_W, iVal, B.c64(3)), B.c64(2));
    ::Inst* dstLane = B.op2(::Op::Add, IT_W, dstRegs, B.op2(::Op::Add, IT_W, gOff, lOff));
    ::Inst* endOff = B.op2(::Op::Add, IT_W, off, B.c64(bytes));
    ::Inst* inBounds = B.op2(::Op::LeU, IT_W, endOff, size);
    B.condBr(inBounds, bIn, bOob);

    B.bb = bIn;
    ::Inst* srcAddr = B.op2(::Op::Add, IT_W, base, off);
    if (!isUnorm8) {
        for (uint32_t c = 0; c < 4; ++c) {
            ::Inst* val = c < comps ? B.loadLE32(B.ptrAdd(srcAddr, c * 4)) : B.c64(c == 3 ? 0x3f800000 : 0);
            B.storeRaw(4, B.ptrAdd(dstLane, c * 16), val);
        }
    } else {
        ::Inst* w = B.loadLE32(srcAddr);
        const int shifts[4] = {rShift, 8, bShift, 24};
        for (uint32_t c = 0; c < 4; ++c) {
            ::Inst* fv = B.unpackUnorm8(w, shifts[c]);
            B.storeRaw(4, B.ptrAdd(dstLane, c * 16), fv);
        }
    }
    B.br(bNext);

    B.bb = bOob;
    for (uint32_t c = 0; c < 4; ++c) B.storeRaw(4, B.ptrAdd(dstLane, c * 16), B.c64(c == 3 ? 0x3f800000 : 0));
    B.br(bNext);

    B.bb = bNext;
    B.storeRaw(4, iSlot, B.op2(::Op::Add, IT_W, iVal, B.c64(1)));
    B.br(bLoop);

    B.bb = bExit;
    B.add(f->newInst(::Op::Ret, IT_VOID, bExit));
    return true;
}

static bool emit_interp_ir(IRModule& M, const Target& T, uint32_t n_varyings, uint32_t np_mask, bool affine) {
    const bool use_vec = (T.features & FT_VEC) && T.vec.width(IT_VF32) == 16;

    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern("sw_interp_batch");
    f->index = M.funcs.n;
    f->retTy = IT_VOID;
    f->retVal = false;
    f->exported = true;
    f->paramTy.push(IT_W);
    f->nparams = 1;
    M.funcs.push(f);

    Block* bEntry = f->newBlock(nullptr);
    Block* bLoop = f->newBlock(nullptr);
    Block* bBody = f->newBlock(nullptr);
    Block* bExit = f->newBlock(nullptr);

    Builder B{f, bEntry, T.bigEndian};
    ::Inst* argsPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    argsPtr->imm = 0;

    ::Inst* b1Base = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(InterpArgs, b1)));
    ::Inst* b2Base = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(InterpArgs, b2)));
    ::Inst* wiBase = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(InterpArgs, wi)));
    ::Inst* plBase = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(InterpArgs, planes)));
    ::Inst* dstArr = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(InterpArgs, dst_regs)));
    ::Inst* q0S = B.loadRaw(IT_F32, 4, B.ptrAdd(argsPtr, offsetof(InterpArgs, q0)));
    ::Inst* q1S = affine ? nullptr : B.loadRaw(IT_F32, 4, B.ptrAdd(argsPtr, offsetof(InterpArgs, q1)));
    ::Inst* q2S = affine ? nullptr : B.loadRaw(IT_F32, 4, B.ptrAdd(argsPtr, offsetof(InterpArgs, q2)));
    ::Inst* nWord = B.loadRaw(IT_W, 4, B.ptrAdd(argsPtr, offsetof(InterpArgs, n)));

    const uint32_t all_np = n_varyings == 32 ? 0xffffffffu : (1u << n_varyings) - 1u;
    const bool need_persp = !affine && ((np_mask & all_np) != all_np);

    ::Inst* gSlot = B.slot(4, 4);
    B.storeRaw(4, gSlot, B.c64(0));
    B.br(bLoop);

    B.bb = bLoop;
    ::Inst* gVal = B.loadRaw(IT_W, 4, gSlot);
    B.condBr(B.op2(::Op::LtU, IT_W, gVal, nWord), bBody, bExit);

    B.bb = bBody;
    ::Inst* gOff16 = B.op2(::Op::Shl, IT_W, gVal, B.c64(4));
    ::Inst* gOff64 = B.op2(::Op::Shl, IT_W, gVal, B.c64(6));

    if (use_vec) {
        ::Inst* vl = jit_vlen4(B, T.vec.partial);
        auto vload = [&](::Inst* addr) {
            ::Inst* i = f->newInst(::Op::VLoad, IT_VF32, B.bb, IRFunc::zeroLoc, addr, vl);
            i->size = 4;
            return B.add(i);
        };
        auto vstore = [&](::Inst* addr, ::Inst* val) {
            ::Inst* i = f->newInst(::Op::VStore, IT_VOID, B.bb, IRFunc::zeroLoc, addr, val, vl);
            i->size = 4;
            B.add(i);
        };
        auto vsplat = [&](::Inst* sc) { return B.op1(::Op::VSplat, IT_VF32, sc); };

        ::Inst* b1 = vload(B.op2(::Op::Add, IT_W, b1Base, gOff16));
        ::Inst* b2 = vload(B.op2(::Op::Add, IT_W, b2Base, gOff16));
        ::Inst* p1 = b1;
        ::Inst* p2 = b2;
        if (affine) {
            vstore(B.op2(::Op::Add, IT_W, wiBase, gOff16), vsplat(q0S));
        } else {
            ::Inst* vOne = vsplat(B.cf32(1.0f));
            ::Inst* l1 = B.op2(::Op::FMul, IT_VF32, b1, vsplat(q1S));
            ::Inst* l2 = B.op2(::Op::FMul, IT_VF32, b2, vsplat(q2S));
            ::Inst* b0 = B.op2(::Op::FSub, IT_VF32, B.op2(::Op::FSub, IT_VF32, vOne, b1), b2);
            ::Inst* sum = B.op2(::Op::FAdd, IT_VF32, B.op2(::Op::FAdd, IT_VF32, B.op2(::Op::FMul, IT_VF32, b0, vsplat(q0S)), l1), l2);
            vstore(B.op2(::Op::Add, IT_W, wiBase, gOff16), sum);
            if (need_persp) {
                ::Inst* is = B.op2(::Op::FDiv, IT_VF32, vOne, sum);
                p1 = B.op2(::Op::FMul, IT_VF32, l1, is);
                p2 = B.op2(::Op::FMul, IT_VF32, l2, is);
            }
        }

        for (uint32_t v = 0; v < n_varyings; ++v) {
            const bool np = affine || ((np_mask >> v & 1u) != 0);
            ::Inst* w1 = np ? b1 : p1;
            ::Inst* w2 = np ? b2 : p2;
            ::Inst* regBase = B.op2(::Op::Add, IT_W, B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(dstArr, v * sizeof(void*))), gOff64);
            for (uint32_t c = 0; c < 4; ++c) {
                const i64 po = static_cast<i64>((v * 4 + c) * 3) * 4;
                ::Inst* c0 = vsplat(B.loadRaw(IT_F32, 4, B.ptrAdd(plBase, po)));
                ::Inst* c1 = vsplat(B.loadRaw(IT_F32, 4, B.ptrAdd(plBase, po + 4)));
                ::Inst* c2 = vsplat(B.loadRaw(IT_F32, 4, B.ptrAdd(plBase, po + 8)));
                ::Inst* val = B.op2(::Op::FAdd, IT_VF32, B.op2(::Op::FAdd, IT_VF32, c0, B.op2(::Op::FMul, IT_VF32, w1, c1)),
                                    B.op2(::Op::FMul, IT_VF32, w2, c2));
                vstore(B.ptrAdd(regBase, c * 16), val);
            }
        }
    } else {
        ::Inst* fOne = affine ? nullptr : B.cf32(1.0f);
        for (int l = 0; l < 4; ++l) {
            ::Inst* b1 = B.loadRaw(IT_F32, 4, B.ptrAdd(B.op2(::Op::Add, IT_W, b1Base, gOff16), l * 4));
            ::Inst* b2 = B.loadRaw(IT_F32, 4, B.ptrAdd(B.op2(::Op::Add, IT_W, b2Base, gOff16), l * 4));
            ::Inst* p1 = b1;
            ::Inst* p2 = b2;
            if (affine) {
                B.storeRaw(4, B.ptrAdd(B.op2(::Op::Add, IT_W, wiBase, gOff16), l * 4), q0S);
            } else {
                ::Inst* l1 = B.op2(::Op::FMul, IT_F32, b1, q1S);
                ::Inst* l2 = B.op2(::Op::FMul, IT_F32, b2, q2S);
                ::Inst* b0 = B.op2(::Op::FSub, IT_F32, B.op2(::Op::FSub, IT_F32, fOne, b1), b2);
                ::Inst* sum = B.op2(::Op::FAdd, IT_F32, B.op2(::Op::FAdd, IT_F32, B.op2(::Op::FMul, IT_F32, b0, q0S), l1), l2);
                B.storeRaw(4, B.ptrAdd(B.op2(::Op::Add, IT_W, wiBase, gOff16), l * 4), sum);
                if (need_persp) {
                    ::Inst* is = B.op2(::Op::FDiv, IT_F32, fOne, sum);
                    p1 = B.op2(::Op::FMul, IT_F32, l1, is);
                    p2 = B.op2(::Op::FMul, IT_F32, l2, is);
                }
            }
            for (uint32_t v = 0; v < n_varyings; ++v) {
                const bool np = affine || ((np_mask >> v & 1u) != 0);
                ::Inst* w1 = np ? b1 : p1;
                ::Inst* w2 = np ? b2 : p2;
                ::Inst* regBase = B.op2(::Op::Add, IT_W, B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(dstArr, v * sizeof(void*))), gOff64);
                for (uint32_t c = 0; c < 4; ++c) {
                    const i64 po = static_cast<i64>((v * 4 + c) * 3) * 4;
                    ::Inst* c0 = B.loadRaw(IT_F32, 4, B.ptrAdd(plBase, po));
                    ::Inst* c1 = B.loadRaw(IT_F32, 4, B.ptrAdd(plBase, po + 4));
                    ::Inst* c2 = B.loadRaw(IT_F32, 4, B.ptrAdd(plBase, po + 8));
                    ::Inst* val = B.op2(::Op::FAdd, IT_F32, B.op2(::Op::FAdd, IT_F32, c0, B.op2(::Op::FMul, IT_F32, w1, c1)),
                                        B.op2(::Op::FMul, IT_F32, w2, c2));
                    B.storeRaw(4, B.ptrAdd(regBase, c * 16 + l * 4), val);
                }
            }
        }
    }

    B.storeRaw(4, gSlot, B.op2(::Op::Add, IT_W, gVal, B.c64(1)));
    B.br(bLoop);

    B.bb = bExit;
    B.add(f->newInst(::Op::Ret, IT_VOID, bExit));
    return true;
}

static bool supported_tex2d_fmt(PipeFmt fmt, int& rShift, int& bShift, bool& hasAlpha, int& bpp) {
    switch (fmt) {
    case PipeFmt::kB8G8R8A8Unorm: rShift = 16; bShift = 0; hasAlpha = true; bpp = 4; return true;
    case PipeFmt::kR8G8B8A8Unorm: rShift = 0; bShift = 16; hasAlpha = true; bpp = 4; return true;
    case PipeFmt::kB5G6R5Unorm:   rShift = 11; bShift = 0; hasAlpha = false; bpp = 2; return true;
    case PipeFmt::kB5G5R5A1Unorm: rShift = 10; bShift = 0; hasAlpha = true; bpp = 2; return true;
    case PipeFmt::kR8Unorm:       rShift = 0; bShift = 0; hasAlpha = false; bpp = 1; return true;
    default: return false;
    }
}

static bool emit_tex2d_ir(IRModule& M, const Target& T, PipeFmt fmt, bool linear, abi::PipeWrap ws, abi::PipeWrap wt,
                          bool rect) {
    const bool isR8 = fmt == PipeFmt::kR8Unorm;
    int rShift = 0, bShift = 0, bpp = 4;
    bool hasAlpha = true;
    if (!supported_tex2d_fmt(fmt, rShift, bShift, hasAlpha, bpp)) return false;
    if ((ws != abi::PipeWrap::kRepeat && ws != abi::PipeWrap::kClampToEdge) ||
        (wt != abi::PipeWrap::kRepeat && wt != abi::PipeWrap::kClampToEdge))
        return false;

    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern("sw_tex2d_quad");
    f->index = M.funcs.n;
    f->retTy = IT_VOID;
    f->retVal = false;
    f->exported = true;
    f->paramTy.push(IT_W);
    f->nparams = 1;
    M.funcs.push(f);

    Block* bEntry = f->newBlock(nullptr);
    Builder B{f, bEntry, T.bigEndian};
    ::Inst* argsPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    argsPtr->imm = 0;

    ::Inst* base = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(Tex2dArgs, base)));
    ::Inst* wI = B.loadRaw(IT_W, 4, B.ptrAdd(argsPtr, offsetof(Tex2dArgs, w)));
    ::Inst* hI = B.loadRaw(IT_W, 4, B.ptrAdd(argsPtr, offsetof(Tex2dArgs, h)));
    ::Inst* pitch = B.loadRaw(IT_W, 4, B.ptrAdd(argsPtr, offsetof(Tex2dArgs, pitch)));
    ::Inst* u4Ptr = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(Tex2dArgs, u4)));
    ::Inst* v4Ptr = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(Tex2dArgs, v4)));
    ::Inst* outPtr = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(argsPtr, offsetof(Tex2dArgs, out4)));

    ::Inst* wF = B.i2f(wI);
    ::Inst* hF = B.i2f(hI);
    ::Inst* wM1 = B.op2(::Op::Sub, IT_W, wI, B.c64(1));
    ::Inst* hM1 = B.op2(::Op::Sub, IT_W, hI, B.c64(1));
    ::Inst* fZero = isR8 ? B.cf32(0.0f) : nullptr;
    ::Inst* fOne = isR8 ? B.cf32(1.0f) : nullptr;

    auto wrapCoord = [&](::Inst* i, ::Inst* n, ::Inst* nM1, abi::PipeWrap mode) -> ::Inst* {
        if (mode == abi::PipeWrap::kClampToEdge) {
            ::Inst* c0 = B.select(B.op2(::Op::LtS, IT_W, i, B.c64(0)), B.c64(0), i);
            return B.select(B.op2(::Op::LtS, IT_W, nM1, c0), nM1, c0);
        }
        // kRepeat: r = i % n; if (r < 0) r += n;
        ::Inst* r = B.op2(::Op::RemS, IT_W, i, n);
        return B.select(B.op2(::Op::LtS, IT_W, r, B.c64(0)), B.op2(::Op::Add, IT_W, r, n), r);
    };

    const bool useVec = (T.features & FT_VEC) && T.vec.width(IT_VF32) == 16 && !T.bigEndian &&
                        (T.vec.caps[4] & (VC_FTOI | VC_CVT)) == (VC_FTOI | VC_CVT);
    const int pxShift = (bpp == 4) ? 2 : (bpp == 2) ? 1 : 0;

    if (useVec) {
        ::Inst* vl = jit_vlen4(B, T.vec.partial);
        auto vloadF = [&](::Inst* addr) {
            ::Inst* i = f->newInst(::Op::VLoad, IT_VF32, B.bb, IRFunc::zeroLoc, addr, vl);
            i->size = 4;
            return B.add(i);
        };
        auto vloadI = [&](::Inst* addr) {
            ::Inst* i = f->newInst(::Op::VLoad, IT_V32, B.bb, IRFunc::zeroLoc, addr, vl);
            i->size = 4;
            return B.add(i);
        };
        auto vstoreF = [&](::Inst* addr, ::Inst* val) {
            ::Inst* i = f->newInst(::Op::VStore, IT_VOID, B.bb, IRFunc::zeroLoc, addr, val, vl);
            i->size = 4;
            B.add(i);
        };
        auto vstoreI = [&](::Inst* addr, ::Inst* val) {
            ::Inst* i = f->newInst(::Op::VStore, IT_VOID, B.bb, IRFunc::zeroLoc, addr, val, vl);
            i->size = 4;
            B.add(i);
        };
        auto vsplatF = [&](float v) { return B.op1(::Op::VSplat, IT_VF32, B.cf32(v)); };
        auto vsplatI = [&](::Inst* sc) { return B.op1(::Op::VSplat, IT_V32, sc); };
        auto vselectI = [&](::Inst* mask, ::Inst* tv, ::Inst* fv) {
            return B.add(f->newInst(::Op::Select, IT_V32, B.bb, IRFunc::zeroLoc, mask, tv, fv));
        };
        auto vselectF = [&](::Inst* mask, ::Inst* tv, ::Inst* fv) {
            ::Inst* ti = B.op1(::Op::Bitcast, IT_V32, tv);
            ::Inst* fi = B.op1(::Op::Bitcast, IT_V32, fv);
            return B.op1(::Op::Bitcast, IT_VF32, vselectI(mask, ti, fi));
        };
        ::Inst* vf0 = vsplatF(0.0f);
        ::Inst* vf1 = vsplatF(1.0f);
        ::Inst* vfLim = vsplatF(8388608.0f);
        ::Inst* vi0 = vsplatI(B.c64(0));
        ::Inst* vi1 = vsplatI(B.c64(1));
        ::Inst* vwM1 = vsplatI(wM1);
        ::Inst* vhM1 = vsplatI(hM1);
        const Builder::VConv vk = B.vconv(8);
        ::Inst* viFF = vsplatI(B.c64(0xff));
        ::Inst* vi31 = vsplatI(B.c64(0x1f));
        ::Inst* vi63 = vsplatI(B.c64(0x3f));
        ::Inst* viBit1 = vsplatI(B.c64(1));
        ::Inst* vfInv31 = vsplatF(1.0f / 31.0f);
        ::Inst* vfInv63 = vsplatF(1.0f / 63.0f);

        auto vfloor = [&](::Inst* x, ::Inst*& outI, ::Inst*& outF) {
            ::Inst* small = B.op1(::Op::Bitcast, IT_V32, B.op2(::Op::FLt, IT_VF32, B.op1(::Op::FAbs, IT_VF32, x), vfLim));
            ::Inst* safe = vselectF(small, x, vf0);
            ::Inst* ti = f->newInst(::Op::FToI, IT_V32, B.bb, IRFunc::zeroLoc, safe);
            ti->sign = true;
            B.add(ti);
            ::Inst* tf = f->newInst(::Op::IToF, IT_VF32, B.bb, IRFunc::zeroLoc, ti);
            tf->sign = true;
            B.add(tf);
            ::Inst* lt = B.op1(::Op::Bitcast, IT_V32, B.op2(::Op::FLt, IT_VF32, safe, tf));
            outI = vselectI(lt, B.op2(::Op::Sub, IT_V32, ti, vi1), ti);
            outF = vselectF(lt, B.op2(::Op::FSub, IT_VF32, tf, vf1), tf);
        };
        auto vclampCoord = [&](::Inst* v, ::Inst* nM1) {
            ::Inst* c0 = vselectI(B.op2(::Op::LtS, IT_V32, v, vi0), vi0, v);
            return vselectI(B.op2(::Op::LtS, IT_V32, nM1, c0), nM1, c0);
        };

        // Gather 4 texels from (xSlot, ySlot) into pxSlot, VLoad as IT_V32, and unpack all 4 channels in SIMD.
        ::Inst* pxSlot = B.slot(16, 16);
        auto vgatherUnpack = [&](::Inst* xSlot, ::Inst* ySlot, ::Inst* rgba[4]) {
            for (int l = 0; l < 4; ++l) {
                ::Inst* tx = B.loadRaw(IT_W, 4, B.ptrAdd(xSlot, l * 4), true);
                ::Inst* ty = B.loadRaw(IT_W, 4, B.ptrAdd(ySlot, l * 4), true);
                if (ws == abi::PipeWrap::kRepeat) tx = wrapCoord(tx, wI, wM1, ws);
                if (wt == abi::PipeWrap::kRepeat) ty = wrapCoord(ty, hI, hM1, wt);
                ::Inst* xOff = pxShift ? B.op2(::Op::Shl, IT_W, tx, B.c64(pxShift)) : tx;
                ::Inst* addr = B.op2(::Op::Add, IT_W, base,
                                     B.op2(::Op::Add, IT_W, B.op2(::Op::Mul, IT_W, ty, pitch), xOff));
                ::Inst* w = B.loadRaw(IT_W, static_cast<u8>(bpp), addr);
                B.storeRaw(4, B.ptrAdd(pxSlot, l * 4), w);
            }
            ::Inst* vPx = vloadI(pxSlot);
            if (isR8) {
                rgba[0] = B.vunpackUnorm8(B.op2(::Op::And, IT_V32, vPx, viFF), vk);
                rgba[1] = vf0;
                rgba[2] = vf0;
                rgba[3] = vf1;
            } else if (bpp == 4) {
                const int shifts[4] = {rShift, 8, bShift, 24};
                for (int c = 0; c < 4; ++c) {
                    ::Inst* ch = shifts[c] ? B.op2(::Op::ShrL, IT_V32, vPx, B.c64(shifts[c])) : vPx;
                    rgba[c] = B.vunpackUnorm8(B.op2(::Op::And, IT_V32, ch, viFF), vk);
                }
            } else if (fmt == PipeFmt::kB5G6R5Unorm) {
                auto i2fv = [&](::Inst* v) {
                    ::Inst* cv = f->newInst(::Op::IToF, IT_VF32, B.bb, IRFunc::zeroLoc, v);
                    cv->sign = true;
                    return B.add(cv);
                };
                rgba[0] = B.op2(::Op::FMul, IT_VF32, i2fv(B.op2(::Op::And, IT_V32, B.op2(::Op::ShrL, IT_V32, vPx, B.c64(11)), vi31)), vfInv31);
                rgba[1] = B.op2(::Op::FMul, IT_VF32, i2fv(B.op2(::Op::And, IT_V32, B.op2(::Op::ShrL, IT_V32, vPx, B.c64(5)), vi63)), vfInv63);
                rgba[2] = B.op2(::Op::FMul, IT_VF32, i2fv(B.op2(::Op::And, IT_V32, vPx, vi31)), vfInv31);
                rgba[3] = vf1;
            } else {
                auto i2fv = [&](::Inst* v) {
                    ::Inst* cv = f->newInst(::Op::IToF, IT_VF32, B.bb, IRFunc::zeroLoc, v);
                    cv->sign = true;
                    return B.add(cv);
                };
                rgba[0] = B.op2(::Op::FMul, IT_VF32, i2fv(B.op2(::Op::And, IT_V32, B.op2(::Op::ShrL, IT_V32, vPx, B.c64(10)), vi31)), vfInv31);
                rgba[1] = B.op2(::Op::FMul, IT_VF32, i2fv(B.op2(::Op::And, IT_V32, B.op2(::Op::ShrL, IT_V32, vPx, B.c64(5)), vi31)), vfInv31);
                rgba[2] = B.op2(::Op::FMul, IT_VF32, i2fv(B.op2(::Op::And, IT_V32, vPx, vi31)), vfInv31);
                rgba[3] = i2fv(B.op2(::Op::And, IT_V32, B.op2(::Op::ShrL, IT_V32, vPx, B.c64(15)), viBit1));
            }
        };

        ::Inst* vu = vloadF(u4Ptr);
        ::Inst* vv = vloadF(v4Ptr);
        if (!rect) {
            vu = B.op2(::Op::FMul, IT_VF32, vu, B.op1(::Op::VSplat, IT_VF32, wF));
            vv = B.op2(::Op::FMul, IT_VF32, vv, B.op1(::Op::VSplat, IT_VF32, hF));
        }

        ::Inst* vOut[4];
        if (!linear) {
            ::Inst *viX, *vfX, *viY, *vfY;
            vfloor(vu, viX, vfX);
            vfloor(vv, viY, vfY);
            if (ws == abi::PipeWrap::kClampToEdge) viX = vclampCoord(viX, vwM1);
            if (wt == abi::PipeWrap::kClampToEdge) viY = vclampCoord(viY, vhM1);
            ::Inst* x0Slot = B.slot(16, 16);
            ::Inst* y0Slot = B.slot(16, 16);
            vstoreI(x0Slot, viX);
            vstoreI(y0Slot, viY);
            vgatherUnpack(x0Slot, y0Slot, vOut);
        } else {
            ::Inst* vHalf = vsplatF(0.5f);
            ::Inst* vus = B.op2(::Op::FSub, IT_VF32, vu, vHalf);
            ::Inst* vvs = B.op2(::Op::FSub, IT_VF32, vv, vHalf);
            ::Inst *vi0v, *vf0v, *vj0v, *vf1v;
            vfloor(vus, vi0v, vf0v);
            vfloor(vvs, vj0v, vf1v);
            ::Inst* va = B.op2(::Op::FSub, IT_VF32, vus, vf0v);
            ::Inst* vb = B.op2(::Op::FSub, IT_VF32, vvs, vf1v);
            ::Inst* via = B.op2(::Op::FSub, IT_VF32, vf1, va);
            ::Inst* vib = B.op2(::Op::FSub, IT_VF32, vf1, vb);
            ::Inst* vi1v = B.op2(::Op::Add, IT_V32, vi0v, vi1);
            ::Inst* vj1v = B.op2(::Op::Add, IT_V32, vj0v, vi1);
            if (ws == abi::PipeWrap::kClampToEdge) {
                vi0v = vclampCoord(vi0v, vwM1);
                vi1v = vclampCoord(vi1v, vwM1);
            }
            if (wt == abi::PipeWrap::kClampToEdge) {
                vj0v = vclampCoord(vj0v, vhM1);
                vj1v = vclampCoord(vj1v, vhM1);
            }
            ::Inst* x0Slot = B.slot(16, 16);
            ::Inst* x1Slot = B.slot(16, 16);
            ::Inst* y0Slot = B.slot(16, 16);
            ::Inst* y1Slot = B.slot(16, 16);
            vstoreI(x0Slot, vi0v);
            vstoreI(x1Slot, vi1v);
            vstoreI(y0Slot, vj0v);
            vstoreI(y1Slot, vj1v);
            ::Inst *p00[4], *p10[4], *p01[4], *p11[4];
            vgatherUnpack(x0Slot, y0Slot, p00);
            vgatherUnpack(x1Slot, y0Slot, p10);
            vgatherUnpack(x0Slot, y1Slot, p01);
            vgatherUnpack(x1Slot, y1Slot, p11);
            ::Inst* w00 = B.op2(::Op::FMul, IT_VF32, via, vib);
            ::Inst* w10 = B.op2(::Op::FMul, IT_VF32, va, vib);
            ::Inst* w01 = B.op2(::Op::FMul, IT_VF32, via, vb);
            ::Inst* w11 = B.op2(::Op::FMul, IT_VF32, va, vb);
            for (int c = 0; c < (isR8 ? 1 : 4); ++c) {
                ::Inst* s0 = B.op2(::Op::FAdd, IT_VF32, B.op2(::Op::FMul, IT_VF32, p00[c], w00), B.op2(::Op::FMul, IT_VF32, p10[c], w10));
                ::Inst* s1 = B.op2(::Op::FAdd, IT_VF32, B.op2(::Op::FMul, IT_VF32, p01[c], w01), B.op2(::Op::FMul, IT_VF32, p11[c], w11));
                vOut[c] = B.op2(::Op::FAdd, IT_VF32, s0, s1);
            }
            if (isR8) {
                vOut[1] = vf0;
                vOut[2] = vf0;
                vOut[3] = vf1;
            }
        }
        for (int c = 0; c < 4; ++c) vstoreF(B.ptrAdd(outPtr, c * 16), vOut[c]);
        B.add(f->newInst(::Op::Ret, IT_VOID, B.bb));
        return true;
    }

    auto floorInt = [&](::Inst* x) -> ::Inst* {
        ::Inst* i = B.f2i(x);
        ::Inst* fi = B.i2f(i);
        return B.select(B.op2(::Op::FLt, IT_W, x, fi), B.op2(::Op::Sub, IT_W, i, B.c64(1)), i);
    };

    auto loadTexelR8 = [&](::Inst* tx, ::Inst* ty) -> ::Inst* {
        ::Inst* addr = B.op2(::Op::Add, IT_W, base, B.op2(::Op::Add, IT_W, B.op2(::Op::Mul, IT_W, ty, pitch), tx));
        return B.unpackUnorm8(B.loadRaw(IT_W, 1, addr), 0);
    };

    auto loadTexel = [&](::Inst* tx, ::Inst* ty, ::Inst* rgba[4]) {
        ::Inst* addr = B.op2(::Op::Add, IT_W, base, B.op2(::Op::Add, IT_W, B.op2(::Op::Mul, IT_W, ty, pitch), B.op2(::Op::Shl, IT_W, tx, B.c64(pxShift))));
        if (bpp == 4) {
            ::Inst* w = B.loadLE32(addr);
            rgba[0] = B.unpackUnorm8(w, rShift);
            rgba[1] = B.unpackUnorm8(w, 8);
            rgba[2] = B.unpackUnorm8(w, bShift);
            rgba[3] = B.unpackUnorm8(w, 24);
        } else {
            ::Inst* w = B.loadRaw(IT_W, 2, addr);
            if (B.big_endian) {
                ::Inst* bs = f->newInst(::Op::Bswap, IT_W, B.bb, IRFunc::zeroLoc, w);
                bs->imm = 16;
                w = B.add(bs);
            }
            if (fmt == PipeFmt::kB5G6R5Unorm) {
                rgba[0] = B.op2(::Op::FMul, IT_F32, B.i2f(B.op2(::Op::And, IT_W, B.op2(::Op::ShrL, IT_W, w, B.c64(11)), B.c64(31))), B.cf32(1.0f / 31.0f));
                rgba[1] = B.op2(::Op::FMul, IT_F32, B.i2f(B.op2(::Op::And, IT_W, B.op2(::Op::ShrL, IT_W, w, B.c64(5)), B.c64(63))), B.cf32(1.0f / 63.0f));
                rgba[2] = B.op2(::Op::FMul, IT_F32, B.i2f(B.op2(::Op::And, IT_W, w, B.c64(31))), B.cf32(1.0f / 31.0f));
                rgba[3] = B.cf32(1.0f);
            } else {
                rgba[0] = B.op2(::Op::FMul, IT_F32, B.i2f(B.op2(::Op::And, IT_W, B.op2(::Op::ShrL, IT_W, w, B.c64(10)), B.c64(31))), B.cf32(1.0f / 31.0f));
                rgba[1] = B.op2(::Op::FMul, IT_F32, B.i2f(B.op2(::Op::And, IT_W, B.op2(::Op::ShrL, IT_W, w, B.c64(5)), B.c64(31))), B.cf32(1.0f / 31.0f));
                rgba[2] = B.op2(::Op::FMul, IT_F32, B.i2f(B.op2(::Op::And, IT_W, w, B.c64(31))), B.cf32(1.0f / 31.0f));
                rgba[3] = B.i2f(B.op2(::Op::And, IT_W, B.op2(::Op::ShrL, IT_W, w, B.c64(15)), B.c64(1)));
            }
        }
    };

    for (int l = 0; l < 4; ++l) {
        ::Inst* u = B.loadRaw(IT_F32, 4, B.ptrAdd(u4Ptr, l * 4));
        ::Inst* v = B.loadRaw(IT_F32, 4, B.ptrAdd(v4Ptr, l * 4));
        if (!rect) {
            u = B.op2(::Op::FMul, IT_F32, u, wF);
            v = B.op2(::Op::FMul, IT_F32, v, hF);
        }
        ::Inst* out[4];
        if (!linear) {
            ::Inst* tx = wrapCoord(floorInt(u), wI, wM1, ws);
            ::Inst* ty = wrapCoord(floorInt(v), hI, hM1, wt);
            if (isR8) {
                out[0] = loadTexelR8(tx, ty);
                out[1] = fZero, out[2] = fZero, out[3] = fOne;
            } else {
                loadTexel(tx, ty, out);
            }
        } else {
            ::Inst* us = B.op2(::Op::FSub, IT_F32, u, B.cf32(0.5f));
            ::Inst* vs = B.op2(::Op::FSub, IT_F32, v, B.cf32(0.5f));
            ::Inst* i0 = floorInt(us);
            ::Inst* j0 = floorInt(vs);
            ::Inst* a = B.op2(::Op::FSub, IT_F32, us, B.i2f(i0));
            ::Inst* b = B.op2(::Op::FSub, IT_F32, vs, B.i2f(j0));
            ::Inst* ia = B.op2(::Op::FSub, IT_F32, B.cf32(1.0f), a);
            ::Inst* ib = B.op2(::Op::FSub, IT_F32, B.cf32(1.0f), b);
            ::Inst* x0 = wrapCoord(i0, wI, wM1, ws);
            ::Inst* x1 = wrapCoord(B.op2(::Op::Add, IT_W, i0, B.c64(1)), wI, wM1, ws);
            ::Inst* y0 = wrapCoord(j0, hI, hM1, wt);
            ::Inst* y1 = wrapCoord(B.op2(::Op::Add, IT_W, j0, B.c64(1)), hI, hM1, wt);
            ::Inst* w00 = B.op2(::Op::FMul, IT_F32, ia, ib);
            ::Inst* w10 = B.op2(::Op::FMul, IT_F32, a, ib);
            ::Inst* w01 = B.op2(::Op::FMul, IT_F32, ia, b);
            ::Inst* w11 = B.op2(::Op::FMul, IT_F32, a, b);
            if (isR8) {
                ::Inst* r00 = loadTexelR8(x0, y0);
                ::Inst* r10 = loadTexelR8(x1, y0);
                ::Inst* r01 = loadTexelR8(x0, y1);
                ::Inst* r11 = loadTexelR8(x1, y1);
                ::Inst* s0 = B.op2(::Op::FAdd, IT_F32, B.op2(::Op::FMul, IT_F32, r00, w00), B.op2(::Op::FMul, IT_F32, r10, w10));
                ::Inst* s1 = B.op2(::Op::FAdd, IT_F32, B.op2(::Op::FMul, IT_F32, r01, w01), B.op2(::Op::FMul, IT_F32, r11, w11));
                out[0] = B.op2(::Op::FAdd, IT_F32, s0, s1);
                out[1] = fZero, out[2] = fZero, out[3] = fOne;
            } else {
                ::Inst *p00[4], *p10[4], *p01[4], *p11[4];
                loadTexel(x0, y0, p00);
                loadTexel(x1, y0, p10);
                loadTexel(x0, y1, p01);
                loadTexel(x1, y1, p11);
                for (int c = 0; c < 4; ++c) {
                    ::Inst* s0 = B.op2(::Op::FAdd, IT_F32, B.op2(::Op::FMul, IT_F32, p00[c], w00), B.op2(::Op::FMul, IT_F32, p10[c], w10));
                    ::Inst* s1 = B.op2(::Op::FAdd, IT_F32, B.op2(::Op::FMul, IT_F32, p01[c], w01), B.op2(::Op::FMul, IT_F32, p11[c], w11));
                    out[c] = B.op2(::Op::FAdd, IT_F32, s0, s1);
                }
            }
        }
        for (int c = 0; c < 4; ++c) B.storeRaw(4, B.ptrAdd(outPtr, c * 16 + l * 4), out[c]);
    }
    B.add(f->newInst(::Op::Ret, IT_VOID, B.bb));
    return true;
}

} // namespace

static bool emit_rt_group_ir(IRModule& M, const Target& T, PipeFmt fmt, const pipe::Blend& b, bool full) {
    int rShift = 0, bShift = 0;
    bool hasAlpha = true;
    if (!supported_rt_fmt(fmt, rShift, bShift, hasAlpha)) return false;
    if (!(T.features & FT_VEC) || T.vec.width(IT_VF32) != 16 || !full || T.bigEndian) return false;

    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern("sw_rt_group");
    f->index = M.funcs.n;
    f->retTy = IT_VOID;
    f->retVal = false;
    f->exported = true;
    // (const Rt& rt, const int32_t* xs, const int32_t* ys, const ip::Reg* cols, const ip::Reg* src1s, uint32_t live, uint32_t n)
    for (int i = 0; i < 7; ++i) f->paramTy.push(IT_W);
    f->nparams = 7;
    M.funcs.push(f);

    const bool blendEn = b.enable;
    const bool needSrc1 = blendEn && (uses_src1(b.src_rgb) || uses_src1(b.dst_rgb) || uses_src1(b.src_a) || uses_src1(b.dst_a));

    Block* bEntry = f->newBlock(nullptr);
    Builder B{f, bEntry, false};
    ::Inst* rtPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry)); rtPtr->imm = 0;
    ::Inst* xsPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry)); xsPtr->imm = 1;
    ::Inst* ysPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry)); ysPtr->imm = 2;
    ::Inst* colsPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry)); colsPtr->imm = 3;
    ::Inst* src1sPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry)); src1sPtr->imm = 4;
    ::Inst* liveArg = B.add(f->newInst(::Op::Arg, IT_W, bEntry)); liveArg->imm = 5;
    ::Inst* nArg = B.add(f->newInst(::Op::Arg, IT_W, bEntry)); nArg->imm = 6;

    // Hoist RT state & SIMD constants once for all 1..4 quads.
    ::Inst* rtBase = B.loadRaw(IT_W, sizeof(void*), B.ptrAdd(rtPtr, offsetof(Rt, base)));
    ::Inst* pitch = B.loadRaw(IT_W, 4, B.ptrAdd(rtPtr, offsetof(Rt, pitch)));
    ::Inst* bc[4] = {};
    ::Inst* vbc[4] = {};
    ::Inst* vl = jit_vlen4(B, T.vec.partial);
    auto vsplatF = [&](::Inst* sc) { return B.op1(::Op::VSplat, IT_VF32, sc); };
    auto vsplatI = [&](int64_t val) { return B.op1(::Op::VSplat, IT_V32, B.c64(val)); };
    const Builder::VConv vk = B.vconv(8);
    ::Inst* vf0 = vk.zero;
    ::Inst* vf1 = vk.one;
    ::Inst* viFF = vsplatI(0xff);
    if (blendEn) {
        for (int c = 0; c < 4; ++c) {
            bc[c] = B.loadRaw(IT_F32, 4, B.ptrAdd(rtPtr, offsetof(Rt, bc) + c * 4));
            vbc[c] = vsplatF(bc[c]);
        }
    }

    ::Inst* gSlot = B.slot(4, 4);
    B.storeRaw(4, gSlot, B.c64(0));
    Block* bLoop = f->newBlock(nullptr);
    Block* bCheck = f->newBlock(nullptr);
    Block* bSimd = f->newBlock(nullptr);
    Block* bScalar = f->newBlock(nullptr);
    Block* bStep = f->newBlock(nullptr);
    Block* bExit = f->newBlock(nullptr);
    B.br(bLoop);

    B.bb = bLoop;
    ::Inst* g = B.loadRaw(IT_W, 4, gSlot);
    B.condBr(B.op2(::Op::LtU, IT_W, g, B.op2(::Op::And, IT_W, nArg, B.c64(0xffffffffll))), bCheck, bExit);

    B.bb = bCheck;
    ::Inst* shift = B.op2(::Op::Shl, IT_W, g, B.c64(2));
    ::Inst* mask = B.op2(::Op::And, IT_W, B.op2(::Op::ShrL, IT_W, liveArg, shift), B.c64(0xf));
    Block* bNonZero = f->newBlock(nullptr);
    B.condBr(B.op2(::Op::Ne, IT_W, mask, B.c64(0)), bNonZero, bStep);

    B.bb = bNonZero;
    ::Inst* qx = B.loadRaw(IT_W, 4, B.op2(::Op::Add, IT_W, xsPtr, shift));
    ::Inst* qy = B.loadRaw(IT_W, 4, B.op2(::Op::Add, IT_W, ysPtr, shift));
    ::Inst* pxBase = B.op2(::Op::Add, IT_W, rtBase,
                           B.op2(::Op::Add, IT_W, B.op2(::Op::Mul, IT_W, qy, pitch), B.op2(::Op::Shl, IT_W, qx, B.c64(2))));
    ::Inst* regOff = B.op2(::Op::Shl, IT_W, g, B.c64(6)); // sizeof(ip::Reg) == 64
    ::Inst* colPtr = B.op2(::Op::Add, IT_W, colsPtr, regOff);
    ::Inst* src1Ptr = needSrc1 ? B.op2(::Op::Add, IT_W, src1sPtr, regOff) : colPtr;
    B.condBr(B.op2(::Op::Eq, IT_W, mask, B.c64(0xf)), bSimd, bScalar);

    // Full-quad SIMD fast path (zero stack traffic via aux=5 quad load/store).
    B.bb = bSimd;
    auto vloadF = [&](::Inst* addr) {
        ::Inst* i = f->newInst(::Op::VLoad, IT_VF32, bSimd, IRFunc::zeroLoc, addr, vl);
        i->size = 4;
        return B.add(i);
    };
    auto vclamp01 = [&](::Inst* v) { return B.vclamp01(v, vk); };
    ::Inst* vs[4];
    for (int c = 0; c < 4; ++c) vs[c] = vclamp01(vloadF(B.ptrAdd(colPtr, c * 16)));
    if (blendEn) {
        ::Inst* qLd = f->newInst(::Op::VLoad, IT_V32, bSimd, IRFunc::zeroLoc, pxBase, pitch);
        qLd->size = 4;
        qLd->aux = 5;
        ::Inst* vDst = B.add(qLd);
        ::Inst* vd[4];
        const int shifts[4] = {rShift, 8, bShift, 24};
        for (int c = 0; c < 4; ++c) {
            if (c == 3 && !hasAlpha) { vd[c] = vf1; continue; }
            ::Inst* ch = shifts[c] ? B.op2(::Op::ShrL, IT_V32, vDst, B.c64(shifts[c])) : vDst;
            vd[c] = B.vunpackUnorm8(B.op2(::Op::And, IT_V32, ch, viFF), vk);
        }
        ::Inst* vs1[4] = {};
        if (needSrc1)
            for (int c = 0; c < 4; ++c) vs1[c] = vclamp01(vloadF(B.ptrAdd(src1Ptr, c * 16)));
        const bool needOneMinusSrcA = b.src_rgb == PipeBlendFactor::kOneMinusSrcAlpha ||
                                      b.dst_rgb == PipeBlendFactor::kOneMinusSrcAlpha ||
                                      b.src_a == PipeBlendFactor::kOneMinusSrcAlpha ||
                                      b.dst_a == PipeBlendFactor::kOneMinusSrcAlpha;
        ::Inst* vOneMinusSrcA = needOneMinusSrcA ? B.op2(::Op::FSub, IT_VF32, vf1, vs[3]) : nullptr;
        auto vbf = [&](PipeBlendFactor bf, int c) -> ::Inst* {
            switch (bf) {
            case PipeBlendFactor::kZero: return vf0;
            case PipeBlendFactor::kOne: return vf1;
            case PipeBlendFactor::kSrcColor: return vs[c];
            case PipeBlendFactor::kOneMinusSrcColor: return B.op2(::Op::FSub, IT_VF32, vf1, vs[c]);
            case PipeBlendFactor::kDstColor: return vd[c];
            case PipeBlendFactor::kOneMinusDstColor: return B.op2(::Op::FSub, IT_VF32, vf1, vd[c]);
            case PipeBlendFactor::kSrcAlpha: return vs[3];
            case PipeBlendFactor::kOneMinusSrcAlpha: return vOneMinusSrcA;
            case PipeBlendFactor::kDstAlpha: return vd[3];
            case PipeBlendFactor::kOneMinusDstAlpha: return B.op2(::Op::FSub, IT_VF32, vf1, vd[3]);
            case PipeBlendFactor::kConstColor: return vbc[c];
            case PipeBlendFactor::kOneMinusConstColor: return B.op2(::Op::FSub, IT_VF32, vf1, vbc[c]);
            case PipeBlendFactor::kConstAlpha: return vbc[3];
            case PipeBlendFactor::kOneMinusConstAlpha: return B.op2(::Op::FSub, IT_VF32, vf1, vbc[3]);
            case PipeBlendFactor::kSrcAlphaSaturate:
                return c == 3 ? vf1 : B.op2(::Op::FMin, IT_VF32, vs[3], B.op2(::Op::FSub, IT_VF32, vf1, vd[3]));
            case PipeBlendFactor::kSrc1Color: return vs1[c];
            case PipeBlendFactor::kOneMinusSrc1Color: return B.op2(::Op::FSub, IT_VF32, vf1, vs1[c]);
            case PipeBlendFactor::kSrc1Alpha: return vs1[3];
            case PipeBlendFactor::kOneMinusSrc1Alpha: return B.op2(::Op::FSub, IT_VF32, vf1, vs1[3]);
            }
            return vf0;
        };
        ::Inst* vout[4];
        for (int c = 0; c < 4; ++c) {
            const bool isA = c == 3;
            const PipeBlendFactor sfK = isA ? b.src_a : b.src_rgb;
            const PipeBlendFactor dfK = isA ? b.dst_a : b.dst_rgb;
            const PipeBlendEq eq = isA ? b.eq_a : b.eq_rgb;
            if (eq == PipeBlendEq::kMin) {
                vout[c] = B.op2(::Op::FMin, IT_VF32, vs[c], vd[c]);
            } else if (eq == PipeBlendEq::kMax) {
                vout[c] = B.op2(::Op::FMax, IT_VF32, vs[c], vd[c]);
            } else {
                ::Inst* sTerm = sfK == PipeBlendFactor::kZero ? nullptr
                              : sfK == PipeBlendFactor::kOne  ? vs[c]
                                                              : B.op2(::Op::FMul, IT_VF32, vs[c], vbf(sfK, c));
                ::Inst* dTerm = dfK == PipeBlendFactor::kZero ? nullptr
                              : dfK == PipeBlendFactor::kOne  ? vd[c]
                                                              : B.op2(::Op::FMul, IT_VF32, vd[c], vbf(dfK, c));
                if (eq == PipeBlendEq::kSubtract)
                    vout[c] = B.op2(::Op::FSub, IT_VF32, sTerm ? sTerm : vf0, dTerm ? dTerm : vf0);
                else if (eq == PipeBlendEq::kReverseSubtract)
                    vout[c] = B.op2(::Op::FSub, IT_VF32, dTerm ? dTerm : vf0, sTerm ? sTerm : vf0);
                else if (!sTerm) vout[c] = dTerm ? dTerm : vf0;
                else if (!dTerm) vout[c] = sTerm;
                else vout[c] = B.op2(::Op::FAdd, IT_VF32, sTerm, dTerm);
            }
        }
        for (int c = 0; c < 4; ++c) vs[c] = vclamp01(vout[c]);
    }
    ::Inst* vPack = nullptr;
    const int pShifts[4] = {rShift, 8, bShift, 24};
    for (int c = 0; c < 4; ++c) {
        ::Inst* chI = nullptr;
        if (c == 3 && !hasAlpha) chI = viFF;
        else chI = B.vpackUnorm(vs[c], vk);
        ::Inst* sCh = pShifts[c] ? B.op2(::Op::Shl, IT_V32, chI, B.c64(pShifts[c])) : chI;
        vPack = c == 0 ? sCh : B.op2(::Op::Or, IT_V32, vPack, sCh);
    }
    ::Inst* qSt = f->newInst(::Op::VStore, IT_VOID, bSimd, IRFunc::zeroLoc, pxBase, vPack, pitch);
    qSt->size = 4;
    qSt->aux = 5;
    B.add(qSt);
    B.br(bStep);

    // Partial-quad scalar path.
    B.bb = bScalar;
    for (int l = 0; l < 4; ++l) {
        Block* bLane = f->newBlock(nullptr);
        Block* bNext = f->newBlock(nullptr);
        B.condBr(B.op2(::Op::Ne, IT_W, B.op2(::Op::And, IT_W, mask, B.c64(1ll << l)), B.c64(0)), bLane, bNext);
        B.bb = bLane;
        ::Inst* addr = pxBase;
        if (l >> 1) addr = B.op2(::Op::Add, IT_W, addr, pitch);
        if (l & 1) addr = B.ptrAdd(addr, 4);
        ::Inst* s[4];
        for (int c = 0; c < 4; ++c) s[c] = B.clamp01(B.loadRaw(IT_F32, 4, B.ptrAdd(colPtr, c * 16 + l * 4)));
        if (blendEn) {
            ::Inst* dWord = B.loadLE32(addr);
            ::Inst* s1[4] = {};
            if (needSrc1)
                for (int c = 0; c < 4; ++c) s1[c] = B.clamp01(B.loadRaw(IT_F32, 4, B.ptrAdd(src1Ptr, c * 16 + l * 4)));
            ::Inst* d[4] = {B.unpackUnorm8(dWord, rShift), B.unpackUnorm8(dWord, 8), B.unpackUnorm8(dWord, bShift),
                            hasAlpha ? B.unpackUnorm8(dWord, 24) : B.cf32(1.0f)};
            ::Inst* out[4];
            for (int c = 0; c < 4; ++c) {
                const bool isA = c == 3;
                out[c] = emit_blend_eq(B, isA ? b.eq_a : b.eq_rgb, s[c], emit_blend_factor(B, isA ? b.src_a : b.src_rgb, c, s, s1, d, bc),
                                       d[c], emit_blend_factor(B, isA ? b.dst_a : b.dst_rgb, c, s, s1, d, bc));
            }
            for (int c = 0; c < 4; ++c) s[c] = out[c];
        }
        ::Inst* packed = B.op2(::Op::Or, IT_W, rShift ? B.op2(::Op::Shl, IT_W, B.packUnorm8(s[0]), B.c64(rShift)) : B.packUnorm8(s[0]),
                               B.op2(::Op::Shl, IT_W, B.packUnorm8(s[1]), B.c64(8)));
        packed = B.op2(::Op::Or, IT_W, packed, bShift ? B.op2(::Op::Shl, IT_W, B.packUnorm8(s[2]), B.c64(bShift)) : B.packUnorm8(s[2]));
        packed = B.op2(::Op::Or, IT_W, packed, B.op2(::Op::Shl, IT_W, hasAlpha ? B.packUnorm8(s[3]) : B.c64(0xff), B.c64(24)));
        B.storeLE32(addr, packed);
        B.br(bNext);
        B.bb = bNext;
    }
    B.br(bStep);

    B.bb = bStep;
    B.storeRaw(4, gSlot, B.op2(::Op::Add, IT_W, g, B.c64(1)));
    B.br(bLoop);

    B.bb = bExit;
    B.add(f->newInst(::Op::Ret, IT_VOID, bExit));
    return true;
}

static uint64_t rt_key(PipeFmt fmt, const pipe::Blend& b, bool full) {
    uint64_t key = (static_cast<uint64_t>(fmt) << 0) | (uint64_t{b.enable ? 1u : 0u} << 8) |
                   (uint64_t{full ? 1u : 0u} << 9) | (1ull << 63);
    if (b.enable) {
        key |= (static_cast<uint64_t>(b.src_rgb) << 16) | (static_cast<uint64_t>(b.dst_rgb) << 24) |
               (static_cast<uint64_t>(b.eq_rgb) << 32) | (static_cast<uint64_t>(b.src_a) << 40) |
               (static_cast<uint64_t>(b.dst_a) << 48) | (static_cast<uint64_t>(b.eq_a) << 56);
    }
    return key;
}

template <typename Fn, typename Emit> static Fn cached_jit(JitCache& cache, uint64_t key, const char* sym, Emit&& emit) {
    return reinterpret_cast<Fn>(cache.get(key, sym, emit));
}

RtGroupFn lookup_rt_group(PipeFmt fmt, const pipe::Blend& b, bool full) {
    int rShift = 0, bShift = 0;
    bool hasAlpha = true;
    if (!supported_rt_fmt(fmt, rShift, bShift, hasAlpha) || !full) return nullptr;
    return cached_jit<RtGroupFn>(gRtGroupCache, rt_key(fmt, b, full), "sw_rt_group",
                                 [&](IRModule& M, const Target& T) { return emit_rt_group_ir(M, T, fmt, b, full); });
}

RtFn lookup_rt(PipeFmt fmt, const pipe::Blend& b, bool full) {
    int rShift = 0, bShift = 0;
    bool hasAlpha = true;
    const bool extraFmt = (fmt == PipeFmt::kB5G6R5Unorm || fmt == PipeFmt::kR32G32B32A32Float) && !b.enable && full;
    if (!extraFmt && !supported_rt_fmt(fmt, rShift, bShift, hasAlpha)) return nullptr;
    return cached_jit<RtFn>(gRtCache, rt_key(fmt, b, full), "sw_rt_quad",
                            [&](IRModule& M, const Target& T) { return emit_rt_ir(M, T, fmt, b, full); });
}

DsFn lookup_ds(PipeFmt fmt, PipeCompare zfunc, bool write) {
#if defined(__aarch64__)
    // The NEON quad store for an unconditional D32 write faults on A64.
    // Keep the typed C++ depth routine for this state.
    if (fmt == PipeFmt::kZ32Float && write && zfunc == PipeCompare::kAlways) return nullptr;
#endif
    if (fmt != PipeFmt::kZ32Float && fmt != PipeFmt::kZ24UnormS8Uint && fmt != PipeFmt::kZ16Unorm) return nullptr;
    const uint64_t key = (static_cast<uint64_t>(fmt) << 0) | (static_cast<uint64_t>(zfunc) << 8) |
                         (uint64_t{write ? 1u : 0u} << 16) | (1ull << 63);
    return cached_jit<DsFn>(gDsCache, key, "sw_ds_quad",
                            [&](IRModule& M, const Target& T) { return emit_ds_ir(M, T, fmt, zfunc, write); });
}

InterpFn lookup_interp(uint32_t n_varyings, uint32_t np_mask, bool affine) {
    if (!n_varyings || n_varyings > 32) return nullptr;
    const uint64_t key = (uint64_t{n_varyings} << 32) | uint64_t{np_mask} | (uint64_t{affine ? 1u : 0u} << 62) | (1ull << 63);
    return cached_jit<InterpFn>(gInterpCache, key, "sw_interp_batch",
                                [&](IRModule& M, const Target& T) { return emit_interp_ir(M, T, n_varyings, np_mask, affine); });
}

Tex2dFn lookup_tex2d(PipeFmt fmt, bool linear, abi::PipeWrap ws, abi::PipeWrap wt, bool rect) {
    int rShift = 0, bShift = 0, bpp = 4;
    bool hasAlpha = true;
    if (!supported_tex2d_fmt(fmt, rShift, bShift, hasAlpha, bpp)) return nullptr;
    if ((ws != abi::PipeWrap::kRepeat && ws != abi::PipeWrap::kClampToEdge) ||
        (wt != abi::PipeWrap::kRepeat && wt != abi::PipeWrap::kClampToEdge))
        return nullptr;
    const uint64_t key = (static_cast<uint64_t>(fmt) << 0) | (uint64_t{linear ? 1u : 0u} << 8) |
                         (static_cast<uint64_t>(ws) << 16) | (static_cast<uint64_t>(wt) << 24) |
                         (uint64_t{rect ? 1u : 0u} << 32) | (1ull << 63);
    return cached_jit<Tex2dFn>(gTex2dCache, key, "sw_tex2d_quad",
                               [&](IRModule& M, const Target& T) { return emit_tex2d_ir(M, T, fmt, linear, ws, wt, rect); });
}

VFetchFn lookup_vfetch(PipeFmt fmt) {
    switch (fmt) {
    case PipeFmt::kR32G32B32A32Float:
    case PipeFmt::kR32G32B32Float:
    case PipeFmt::kR32G32Float:
    case PipeFmt::kR32Float:
    case PipeFmt::kR8G8B8A8Unorm:
    case PipeFmt::kB8G8R8A8Unorm: break;
    default: return nullptr;
    }
    const uint64_t key = static_cast<uint64_t>(fmt) | (1ull << 63);
    return cached_jit<VFetchFn>(gVFetchCache, key, "sw_vfetch_batch",
                                [&](IRModule& M, const Target& T) { return emit_vfetch_ir(M, T, fmt); });
}

} // namespace gpu::sw::detail::jit_rop
