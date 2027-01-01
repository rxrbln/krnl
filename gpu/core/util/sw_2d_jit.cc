// ISA-agnostic native JIT span compiler for 2D software rendering using librivr
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Specializes every (CompOp, dst_fmt, src_fmt, mask_fmt, flags) combination into
// tight native scanline loops via rivr SSA IR:
//  - SWAR 2-channel-at-a-time (0x00ff00ff) + alpha 0/255 VRAM fast-paths for 8888 Over
//  - In-JIT 16.16 fixed-point stepping for scaled nearest and bilinear (zero Tap buffer)
//  - Full coverage of all 15 Fmt2d formats (1bpp..32bpp, 10-bit) and text with background

#include "core/util/sw_2d_jit.h"
#include "codegen/jit.h"
#include "codegen/target.h"
#include "comp/compile.h"
#include "comp/ir.h"
#include "core/util/jit_cache.h"
#include "core/util/jit_vlen.h"

#include <stddef.h>
#include <stdint.h>

namespace gpu::sw2d::jit {
namespace {

using abi::CompOp;
using abi::Fmt2d;

enum class Factor : uint8_t { kZero, kOne, kAlpha, kInvAlpha };
struct OpFactors {
    Factor s, d;
};
constexpr OpFactors kOps[] = {
    {Factor::kZero, Factor::kZero},     {Factor::kOne, Factor::kZero},      {Factor::kZero, Factor::kOne},
    {Factor::kOne, Factor::kInvAlpha},  {Factor::kInvAlpha, Factor::kOne},  {Factor::kAlpha, Factor::kZero},
    {Factor::kZero, Factor::kAlpha},    {Factor::kInvAlpha, Factor::kZero}, {Factor::kZero, Factor::kInvAlpha},
    {Factor::kAlpha, Factor::kInvAlpha}, {Factor::kInvAlpha, Factor::kAlpha}, {Factor::kInvAlpha, Factor::kInvAlpha},
    {Factor::kOne, Factor::kOne},
};
static_assert(sizeof(kOps) / sizeof(kOps[0]) == static_cast<uint32_t>(CompOp::kCount));

struct Builder {
    IRFunc* f;
    Block* bb;
    bool big_endian;
    // Fifteen bits preserve 10-bit colour through blending. Even the
    // sum of two full products plus rounding fits a 32-bit word.
    int unit = 255;

    ::Inst* add(::Inst* i) {
        bb->insts.push(i);
        return i;
    }
    ::Inst* c(i64 v) { return add(f->newConst(v, IT_W, bb)); }
    ::Inst* op1(::Op op, ::Inst* a) { return add(f->newInst(op, IT_W, bb, IRFunc::zeroLoc, a)); }
    ::Inst* op2(::Op op, ::Inst* a, ::Inst* b) { return add(f->newInst(op, IT_W, bb, IRFunc::zeroLoc, a, b)); }
    ::Inst* ptrAdd(::Inst* base, i64 off) { return off == 0 ? base : op2(::Op::Add, base, c(off)); }
    ::Inst* loadRaw(u8 size, ::Inst* addr, bool sign = false) {
        ::Inst* i = f->newInst(::Op::Load, IT_W, bb, IRFunc::zeroLoc, addr);
        i->size = size;
        i->sign = sign;
        return add(i);
    }
    ::Inst* loadLE(u8 size, ::Inst* addr) {
        ::Inst* v = loadRaw(size, addr);
        if (big_endian && size > 1) {
            ::Inst* bs = f->newInst(::Op::Bswap, IT_W, bb, IRFunc::zeroLoc, v);
            bs->imm = static_cast<i64>(size) * 8;
            v = add(bs);
        }
        return v;
    }
    void storeRaw(u8 size, ::Inst* addr, ::Inst* val) {
        ::Inst* i = f->newInst(::Op::Store, IT_VOID, bb, IRFunc::zeroLoc, addr, val);
        i->size = size;
        add(i);
    }
    void storeLE(u8 size, ::Inst* addr, ::Inst* val) {
        if (big_endian && size > 1) {
            ::Inst* bs = f->newInst(::Op::Bswap, IT_W, bb, IRFunc::zeroLoc, val);
            bs->imm = static_cast<i64>(size) * 8;
            val = add(bs);
        }
        storeRaw(size, addr, val);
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

    // Round a product back to the working channel range.
    ::Inst* normalize(::Inst* x) {
        if (unit != 255) return op2(::Op::DivU, op2(::Op::Add, x, c(unit / 2)), c(unit));
        ::Inst* t = op2(::Op::Add, x, c(128));
        ::Inst* s = op2(::Op::Add, t, op2(::Op::ShrL, t, c(8)));
        return op2(::Op::ShrL, s, c(8));
    }
    ::Inst* modulate(::Inst* a, ::Inst* b) { return normalize(op2(::Op::Mul, a, b)); }

    ::Inst* loadPixel(::Inst* row, ::Inst* x, const Fmt2dInfo& f) {
        if (f.bpp == 1) {
            ::Inst* byteIdx = op2(::Op::ShrL, x, c(3));
            ::Inst* bitIdx = op2(::Op::Sub, c(7), op2(::Op::And, x, c(7)));
            ::Inst* b = loadRaw(1, op2(::Op::Add, row, byteIdx));
            return op2(::Op::And, op2(::Op::ShrL, b, bitIdx), c(1));
        }
        const u8 bytes = static_cast<u8>(f.bytes());
        ::Inst* off = bytes == 4 ? op2(::Op::Shl, x, c(2))
                    : bytes == 2 ? op2(::Op::Shl, x, c(1))
                    : bytes == 3 ? op2(::Op::Add, op2(::Op::Shl, x, c(1)), x)
                                 : x;
        ::Inst* addr = op2(::Op::Add, row, off);
        if (bytes == 3) {
            ::Inst* b0 = loadRaw(1, addr);
            ::Inst* b1 = loadRaw(1, ptrAdd(addr, 1));
            ::Inst* b2 = loadRaw(1, ptrAdd(addr, 2));
            return op2(::Op::Or, b0, op2(::Op::Or, op2(::Op::Shl, b1, c(8)), op2(::Op::Shl, b2, c(16))));
        }
        return loadLE(bytes, addr);
    }

    void storePixel(::Inst* row, ::Inst* x, ::Inst* val, const Fmt2dInfo& f) {
        const u8 bytes = static_cast<u8>(f.bytes());
        ::Inst* off = bytes == 4 ? op2(::Op::Shl, x, c(2))
                    : bytes == 2 ? op2(::Op::Shl, x, c(1))
                    : bytes == 3 ? op2(::Op::Add, op2(::Op::Shl, x, c(1)), x)
                                 : x;
        ::Inst* addr = op2(::Op::Add, row, off);
        if (bytes == 3) {
            storeRaw(1, addr, op2(::Op::And, val, c(0xff)));
            storeRaw(1, ptrAdd(addr, 1), op2(::Op::And, op2(::Op::ShrL, val, c(8)), c(0xff)));
            storeRaw(1, ptrAdd(addr, 2), op2(::Op::And, op2(::Op::ShrL, val, c(16)), c(0xff)));
            return;
        }
        storeLE(bytes, addr, val);
    }

    ::Inst* extractChan(::Inst* px, Chan2d ch, i64 absent) {
        if (ch.bits == 0) return c(absent);
        ::Inst* v = ch.shift ? op2(::Op::ShrL, px, c(ch.shift)) : px;
        v = op2(::Op::And, v, c((1ll << ch.bits) - 1));
        if (unit != 255) {
            const int max = (1 << ch.bits) - 1;
            return op2(::Op::DivU, op2(::Op::Add, op2(::Op::Mul, v, c(unit)), c(max / 2)), c(max));
        }
        switch (ch.bits) {
        case 8: return v;
        case 5: return op2(::Op::Or, op2(::Op::Shl, v, c(3)), op2(::Op::ShrL, v, c(2)));
        case 6: return op2(::Op::Or, op2(::Op::Shl, v, c(2)), op2(::Op::ShrL, v, c(4)));
        case 4: return op2(::Op::Mul, v, c(17));
        case 3: return op2(::Op::Or, op2(::Op::Or, op2(::Op::Shl, v, c(5)), op2(::Op::Shl, v, c(2))), op2(::Op::ShrL, v, c(1)));
        case 2: return op2(::Op::Mul, v, c(85));
        case 1: return op2(::Op::Mul, v, c(255));
        case 10: {
            ::Inst* t = op2(::Op::Add, op2(::Op::Mul, v, c(255)), c(512));
            return op2(::Op::ShrL, op2(::Op::Add, t, op2(::Op::ShrL, t, c(10))), c(10));
        }
        default: return v;
        }
    }

    ::Inst* packChan(::Inst* v, Chan2d ch) {
        if (ch.bits == 0) return c(0);
        if (unit != 255) {
            ::Inst* out = normalize(op2(::Op::Mul, v, c((1 << ch.bits) - 1)));
            return ch.shift ? op2(::Op::Shl, out, c(ch.shift)) : out;
        }
        ::Inst* out = v;
        switch (ch.bits) {
        case 8: break;
        case 5: out = normalize(op2(::Op::Mul, v, c(31))); break;
        case 6: out = normalize(op2(::Op::Mul, v, c(63))); break;
        case 4: out = normalize(op2(::Op::Mul, v, c(15))); break;
        case 3: out = normalize(op2(::Op::Mul, v, c(7))); break;
        case 2: out = normalize(op2(::Op::Mul, v, c(3))); break;
        case 1: out = op2(::Op::ShrL, op2(::Op::Add, v, c(128)), c(8)); break;
        case 10: out = normalize(op2(::Op::Mul, v, c(1023))); break;
        default: break;
        }
        return ch.shift ? op2(::Op::Shl, out, c(ch.shift)) : out;
    }

    // Clamp signed coordinate u_fp (16.16) to [lo_fp, hi_fp] (unless in_bounds) and return (i0, i1, xf).
    void fixedTap(::Inst* uFp, ::Inst* loFp, ::Inst* hiFp, ::Inst* hiMax, bool linear, bool inBounds, ::Inst*& i0,
                  ::Inst*& i1, ::Inst*& xf) {
        ::Inst* u = uFp;
        if (!inBounds) {
            u = select(op2(::Op::LtS, u, loFp), loFp, u);
            u = select(op2(::Op::LtS, hiFp, u), hiFp, u);
        }
        if (linear) {
            ::Inst* q = op2(::Op::ShrA, op2(::Op::Add, u, c(0x80)), c(8));
            i0 = op2(::Op::ShrA, q, c(8));
            xf = op2(::Op::And, q, c(0xff));
            ::Inst* next = op2(::Op::Add, i0, c(1));
            i1 = inBounds ? next : select(op2(::Op::LtS, next, hiMax), next, i0);
        } else {
            i0 = op2(::Op::ShrA, u, c(16));
            i1 = i0;
            xf = c(0);
        }
    }
};

struct RGBA {
    ::Inst* r = nullptr;
    ::Inst* g = nullptr;
    ::Inst* b = nullptr;
    ::Inst* a = nullptr;
};

static RGBA unpack_px(Builder& B, ::Inst* px, const Fmt2dInfo& f) {
    return {B.extractChan(px, f.r, 0), B.extractChan(px, f.g, 0), B.extractChan(px, f.b, 0),
            B.extractChan(px, f.a, B.unit)};
}

static ::Inst* pack_px(Builder& B, const RGBA& p, const Fmt2dInfo& f) {
    ::Inst* v = B.packChan(p.r, f.r);
    v = B.op2(::Op::Or, v, B.packChan(p.g, f.g));
    v = B.op2(::Op::Or, v, B.packChan(p.b, f.b));
    if (f.a.bits) v = B.op2(::Op::Or, v, B.packChan(p.a, f.a));
    return v;
}

static RGBA unpack_argb8888(Builder& B, ::Inst* colArg) {
    return {
        B.op2(::Op::And, B.op2(::Op::ShrL, colArg, B.c(16)), B.c(0xff)),
        B.op2(::Op::And, B.op2(::Op::ShrL, colArg, B.c(8)), B.c(0xff)),
        B.op2(::Op::And, colArg, B.c(0xff)),
        B.op2(::Op::And, B.op2(::Op::ShrL, colArg, B.c(24)), B.c(0xff)),
    };
}

static RGBA read_bilinear_fp(Builder& B, ::Inst* row0, ::Inst* row1, ::Inst* i0, ::Inst* i1, ::Inst* xf, ::Inst* yf,
                             const Fmt2dInfo& f) {
    ::Inst* ixf = B.op2(::Op::Sub, B.c(256), xf);
    ::Inst* iyf = B.op2(::Op::Sub, B.c(256), yf);

    ::Inst* w0 = B.op2(::Op::Mul, ixf, iyf);
    ::Inst* w1 = B.op2(::Op::Mul, xf, iyf);
    ::Inst* w2 = B.op2(::Op::Mul, ixf, yf);
    ::Inst* w3 = B.op2(::Op::Mul, xf, yf);

    const RGBA p0 = unpack_px(B, B.loadPixel(row0, i0, f), f);
    const RGBA p1 = unpack_px(B, B.loadPixel(row0, i1, f), f);
    const RGBA p2 = unpack_px(B, B.loadPixel(row1, i0, f), f);
    const RGBA p3 = unpack_px(B, B.loadPixel(row1, i1, f), f);

    auto mix = [&](::Inst* c0, ::Inst* c1, ::Inst* c2, ::Inst* c3) -> ::Inst* {
        ::Inst* s = B.c(0x8000);
        s = B.op2(::Op::Add, s, B.op2(::Op::Mul, c0, w0));
        s = B.op2(::Op::Add, s, B.op2(::Op::Mul, c1, w1));
        s = B.op2(::Op::Add, s, B.op2(::Op::Mul, c2, w2));
        s = B.op2(::Op::Add, s, B.op2(::Op::Mul, c3, w3));
        return B.op2(::Op::ShrL, s, B.c(16));
    };
    return {mix(p0.r, p1.r, p2.r, p3.r), mix(p0.g, p1.g, p2.g, p3.g), mix(p0.b, p1.b, p2.b, p3.b),
            mix(p0.a, p1.a, p2.a, p3.a)};
}

static ::Inst* factor_val(Builder& B, Factor f, ::Inst* alpha) {
    switch (f) {
    case Factor::kZero: return B.c(0);
    case Factor::kOne: return B.c(B.unit);
    case Factor::kAlpha: return alpha;
    case Factor::kInvAlpha: return B.op2(::Op::Sub, B.c(B.unit), alpha);
    }
    return B.c(0);
}

static ::Inst* blend_chan(Builder& B, ::Inst* s, Factor fs_kind, ::Inst* fs, ::Inst* d, Factor fd_kind, ::Inst* fd) {
    if (fs_kind == Factor::kZero && fd_kind == Factor::kZero) return B.c(0);
    if (fs_kind == Factor::kOne && fd_kind == Factor::kZero) return s;
    if (fs_kind == Factor::kZero && fd_kind == Factor::kOne) return d;

    ::Inst* termS = nullptr;
    if (fs_kind == Factor::kOne) termS = B.op2(::Op::Mul, s, B.c(B.unit));
    else if (fs_kind != Factor::kZero) termS = B.op2(::Op::Mul, s, fs);

    ::Inst* termD = nullptr;
    if (fd_kind == Factor::kOne) termD = B.op2(::Op::Mul, d, B.c(B.unit));
    else if (fd_kind != Factor::kZero) termD = B.op2(::Op::Mul, d, fd);

    ::Inst* sum = (termS && termD) ? B.op2(::Op::Add, termS, termD) : (termS ? termS : termD);
    ::Inst* res = B.normalize(sum);
    ::Inst* over = B.op2(::Op::LtU, B.c(B.unit), res);
    return B.select(over, B.c(B.unit), res);
}

static ::Inst* swar_over_scalar(Builder& B, ::Inst* spx, ::Inst* dpx, bool dstHasA, ::Inst* cFF, ::Inst* c80, ::Inst* c01) {
    ::Inst* sa = B.op2(::Op::ShrL, spx, B.c(24));
    ::Inst* invA = B.op2(::Op::Sub, B.c(255), sa);
    auto blendPair = [&](::Inst* sPair, ::Inst* dPair) -> ::Inst* {
        ::Inst* t = B.op2(::Op::Add, B.op2(::Op::Mul, dPair, invA), c80);
        ::Inst* scaled = B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, t, B.op2(::Op::And, B.op2(::Op::ShrL, t, B.c(8)), cFF)), B.c(8)), cFF);
        ::Inst* sum = B.op2(::Op::Add, sPair, scaled);
        ::Inst* ov = B.op2(::Op::And, sum, c01);
        ::Inst* sat = B.op2(::Op::Sub, ov, B.op2(::Op::ShrL, ov, B.c(8)));
        return B.op2(::Op::And, B.op2(::Op::Or, sum, sat), cFF);
    };
    ::Inst* outRB = blendPair(B.op2(::Op::And, spx, cFF), B.op2(::Op::And, dpx, cFF));
    ::Inst* outAG = blendPair(B.op2(::Op::And, B.op2(::Op::ShrL, spx, B.c(8)), cFF),
                              B.op2(::Op::And, B.op2(::Op::ShrL, dpx, B.c(8)), cFF));
    if (!dstHasA) outAG = B.op2(::Op::And, outAG, B.c(0xff));
    return B.op2(::Op::Or, outRB, B.op2(::Op::Shl, outAG, B.c(8)));
}

// 64-bit 4-channel-in-1-GPR SWAR layout: 0x00AA00GG00RR00BB (16 bits per channel, zero cross-lane carry).
static ::Inst* swar64_unpack(Builder& B, ::Inst* px, ::Inst* cLoM, ::Inst* cHiM) {
    return B.op2(::Op::Or, B.op2(::Op::And, px, cLoM), B.op2(::Op::Shl, B.op2(::Op::And, px, cHiM), B.c(24)));
}

static ::Inst* swar64_pack(Builder& B, ::Inst* g, bool keepA, ::Inst* cLoM, ::Inst* cHiM) {
    ::Inst* hi = B.op2(::Op::ShrL, g, B.c(24));
    return B.op2(::Op::Or, B.op2(::Op::And, g, cLoM), B.op2(::Op::And, hi, keepA ? cHiM : B.c(0x0000ff00)));
}

static ::Inst* swar64_over_unpacked(Builder& B, ::Inst* s64, ::Inst* sa, ::Inst* dpx, bool dstHasA, ::Inst* cM64,
                                    ::Inst* c80_64, ::Inst* c01_64, ::Inst* cLoM, ::Inst* cHiM) {
    ::Inst* invA = B.op2(::Op::Sub, B.c(255), sa);
    ::Inst* d64 = swar64_unpack(B, dpx, cLoM, cHiM);
    ::Inst* t = B.op2(::Op::Add, B.op2(::Op::Mul, d64, invA), c80_64);
    ::Inst* scaled = B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, t, B.op2(::Op::And, B.op2(::Op::ShrL, t, B.c(8)), cM64)), B.c(8)), cM64);
    ::Inst* sum = B.op2(::Op::Add, s64, scaled);
    ::Inst* ov = B.op2(::Op::And, sum, c01_64);
    ::Inst* sat = B.op2(::Op::Sub, ov, B.op2(::Op::ShrL, ov, B.c(8)));
    ::Inst* out64 = B.op2(::Op::And, B.op2(::Op::Or, sum, sat), cM64);
    return swar64_pack(B, out64, dstHasA, cLoM, cHiM);
}

static ::Inst* swar64_over(Builder& B, ::Inst* spx, ::Inst* dpx, bool dstHasA, ::Inst* cM64, ::Inst* c80_64,
                           ::Inst* c01_64, ::Inst* cLoM, ::Inst* cHiM) {
    return swar64_over_unpacked(B, swar64_unpack(B, spx, cLoM, cHiM), B.op2(::Op::ShrL, spx, B.c(24)), dpx, dstHasA,
                                cM64, c80_64, c01_64, cLoM, cHiM);
}

static ::Inst* swar64_bilin_unpacked(Builder& B, ::Inst* p0, ::Inst* p1, ::Inst* p2, ::Inst* p3, ::Inst* xf, ::Inst* yf,
                                     ::Inst* iyf, ::Inst* cM64, ::Inst* c80_64, ::Inst* cLoM, ::Inst* cHiM) {
    ::Inst* ixf = B.op2(::Op::Sub, B.c(256), xf);
    auto mixH = [&](::Inst* a, ::Inst* b) {
        ::Inst* s = B.op2(::Op::Add, B.op2(::Op::Mul, swar64_unpack(B, a, cLoM, cHiM), ixf),
                          B.op2(::Op::Mul, swar64_unpack(B, b, cLoM, cHiM), xf));
        return B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, s, c80_64), B.c(8)), cM64);
    };
    ::Inst* h0 = mixH(p0, p1);
    ::Inst* h1 = mixH(p2, p3);
    ::Inst* v = B.op2(::Op::Add, B.op2(::Op::Mul, h0, iyf), B.op2(::Op::Mul, h1, yf));
    return B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, v, c80_64), B.c(8)), cM64);
}

// Fast 12-op 4-pixel SIMD Over using IT_V16 PMULLW + IT_V8 PADDUSB (x86/i386 SSE2+ and ARM64 NEON).
static ::Inst* swar_over_vec4_v16(Builder& B, ::Inst* vs, ::Inst* vd, bool dstHasA, ::Inst* vFF, ::Inst* v00FF,
                                  ::Inst* v16_128, ::Inst* v00FFFFFF) {
    auto vop2 = [&](u8 ty, ::Op o, ::Inst* a, ::Inst* b) {
        return B.add(B.f->newInst(o, ty, B.bb, IRFunc::zeroLoc, a, b));
    };
    auto bcast = [&](u8 ty, ::Inst* a) {
        return B.add(B.f->newInst(::Op::Bitcast, ty, B.bb, IRFunc::zeroLoc, a));
    };
    ::Inst* sa32 = vop2(IT_V32, ::Op::ShrL, vs, B.c(24));
    ::Inst* inv32 = vop2(IT_V32, ::Op::Sub, vFF, sa32);
    ::Inst* inv16 = bcast(IT_V16, vop2(IT_V32, ::Op::Or, inv32, vop2(IT_V32, ::Op::Shl, inv32, B.c(16))));
    auto scale16 = [&](::Inst* dPair32) -> ::Inst* {
        ::Inst* d16 = bcast(IT_V16, dPair32);
        ::Inst* t = vop2(IT_V16, ::Op::Add, vop2(IT_V16, ::Op::Mul, d16, inv16), v16_128);
        ::Inst* s = vop2(IT_V16, ::Op::ShrL, vop2(IT_V16, ::Op::Add, t, vop2(IT_V16, ::Op::ShrL, t, B.c(8))), B.c(8));
        return bcast(IT_V32, s);
    };
    ::Inst* scRB = scale16(vop2(IT_V32, ::Op::And, vd, v00FF));
    ::Inst* scAG = scale16(vop2(IT_V32, ::Op::And, vop2(IT_V32, ::Op::ShrL, vd, B.c(8)), v00FF));
    ::Inst* dstScaled = vop2(IT_V32, ::Op::Or, scRB, vop2(IT_V32, ::Op::Shl, scAG, B.c(8)));
    ::Inst* out32 = bcast(IT_V32, vop2(IT_V8, ::Op::UAddSat, bcast(IT_V8, vs), bcast(IT_V8, dstScaled)));
    if (!dstHasA) out32 = vop2(IT_V32, ::Op::And, out32, v00FFFFFF);
    return out32;
}

static ::Inst* swar_over_vec4_v32(Builder& B, ::Inst* vs, ::Inst* vd, bool dstHasA, ::Inst* vFF, ::Inst* v00FF,
                                  ::Inst* v0080, ::Inst* v0100, ::Inst* v0000FF) {
    auto vop2 = [&](::Op o, ::Inst* a, ::Inst* b) { return B.add(B.f->newInst(o, IT_V32, B.bb, IRFunc::zeroLoc, a, b)); };
    ::Inst* sa = vop2(::Op::ShrL, vs, B.c(24));
    ::Inst* invA = vop2(::Op::Sub, vFF, sa);
    auto blendPair = [&](::Inst* sPair, ::Inst* dPair) -> ::Inst* {
        ::Inst* t = vop2(::Op::Add, vop2(::Op::Mul, dPair, invA), v0080);
        ::Inst* scaled = vop2(::Op::And, vop2(::Op::ShrL, vop2(::Op::Add, t, vop2(::Op::And, vop2(::Op::ShrL, t, B.c(8)), v00FF)), B.c(8)), v00FF);
        ::Inst* sum = vop2(::Op::Add, sPair, scaled);
        ::Inst* ov = vop2(::Op::And, sum, v0100);
        ::Inst* sat = vop2(::Op::Sub, ov, vop2(::Op::ShrL, ov, B.c(8)));
        return vop2(::Op::And, vop2(::Op::Or, sum, sat), v00FF);
    };
    ::Inst* outRB = blendPair(vop2(::Op::And, vs, v00FF), vop2(::Op::And, vd, v00FF));
    ::Inst* outAG = blendPair(vop2(::Op::And, vop2(::Op::ShrL, vs, B.c(8)), v00FF),
                              vop2(::Op::And, vop2(::Op::ShrL, vd, B.c(8)), v00FF));
    if (!dstHasA) outAG = vop2(::Op::And, outAG, v0000FF);
    return vop2(::Op::Or, outRB, vop2(::Op::Shl, outAG, B.c(8)));
}

static ::Inst* swar_bilin_scalar(Builder& B, ::Inst* p0, ::Inst* p1, ::Inst* p2, ::Inst* p3, ::Inst* xf, ::Inst* yf, ::Inst* iyf,
                                 bool srcHasA, bool dstHasA, bool clearPad, ::Inst* cFF, ::Inst* c80) {
    ::Inst* ixf = B.op2(::Op::Sub, B.c(256), xf);
    auto mixH = [&](::Inst* a, ::Inst* b) {
        ::Inst* sum = B.op2(::Op::Add, B.op2(::Op::Mul, a, ixf), B.op2(::Op::Mul, b, xf));
        return B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, sum, c80), B.c(8)), cFF);
    };
    auto mixV = [&](::Inst* a, ::Inst* b) {
        ::Inst* sum = B.op2(::Op::Add, B.op2(::Op::Mul, a, iyf), B.op2(::Op::Mul, b, yf));
        return B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, sum, c80), B.c(8)), cFF);
    };
    auto rb = [&](::Inst* p) { return B.op2(::Op::And, p, cFF); };
    auto ag = [&](::Inst* p) { return B.op2(::Op::And, B.op2(::Op::ShrL, p, B.c(8)), cFF); };
    ::Inst* rRB = mixV(mixH(rb(p0), rb(p1)), mixH(rb(p2), rb(p3)));
    ::Inst* rAG = mixV(mixH(ag(p0), ag(p1)), mixH(ag(p2), ag(p3)));
    if (clearPad && !dstHasA) rAG = B.op2(::Op::And, rAG, B.c(0xff));
    ::Inst* res = B.op2(::Op::Or, rRB, B.op2(::Op::Shl, rAG, B.c(8)));
    if (!srcHasA && dstHasA) res = B.op2(::Op::Or, res, B.c(static_cast<i64>(0xff000000u)));
    return res;
}

static bool emit_span_ir(IRModule& M, const Target& T, CompOp op, Fmt2d dst_fmt, Fmt2d src_fmt, Fmt2d mask_fmt,
                         uint16_t flags) {
    const Fmt2dInfo& df = fmt2d(dst_fmt);
    const Fmt2dInfo& sf = fmt2d(src_fmt);
    const Fmt2dInfo& mf = fmt2d(mask_fmt);
    const bool hasSrc = (flags & kFlagHasSrc) != 0;
    const bool hasMask = (flags & kFlagHasMask) != 0;
    const bool modColor = (flags & kFlagModColor) != 0;
    const bool straightSrc = (flags & kFlagStraightSrc) != 0 && sf.a.bits != 0;
    const bool srcSampled = (flags & kFlagSrcSampled) != 0;
    const bool srcLinear = (flags & kFlagSrcLinear) != 0;
    const bool mskSampled = (flags & kFlagMskSampled) != 0;
    const bool mskLinear = (flags & kFlagMskLinear) != 0;
    const bool textBg = (flags & kFlagTextBg) != 0;
    const bool srcInBounds = (flags & kFlagSrcInBounds) != 0;
    const bool mskInBounds = (flags & kFlagMskInBounds) != 0;
    const bool is64 = T.wordBits() >= 64;
    const u8 fpBytes = is64 ? 8 : 4;
    const i64 fpOff = (!is64 && T.bigEndian) ? 4 : 0;

    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern("sw2d_span");
    f->index = M.funcs.n;
    f->retTy = IT_VOID;
    f->retVal = false;
    f->exported = true;
    f->paramTy.push(IT_W);
    f->nparams = 1;
    M.funcs.push(f);

    const OpFactors of = kOps[static_cast<uint32_t>(op)];
    const bool needsDst = of.d != Factor::kZero || of.s == Factor::kAlpha || of.s == Factor::kInvAlpha;

    Block* bEntry = f->newBlock(nullptr);
    Block* bLoop = f->newBlock(nullptr);
    Block* bBody = f->newBlock(nullptr);
    Block* bExit = f->newBlock(nullptr);

    Builder B{f, bEntry, T.bigEndian, df.r.bits > 8 ? 32767 : 255};
    ::Inst* argsPtr = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    argsPtr->imm = 0;

    ::Inst* dstRow = B.loadRaw(sizeof(void*), B.ptrAdd(argsPtr, offsetof(SpanArgs, dst)));
    ::Inst* src0Row = hasSrc ? B.loadRaw(sizeof(void*), B.ptrAdd(argsPtr, offsetof(SpanArgs, src0))) : nullptr;
    ::Inst* src1Row = (hasSrc && srcLinear) ? B.loadRaw(sizeof(void*), B.ptrAdd(argsPtr, offsetof(SpanArgs, src1))) : nullptr;
    ::Inst* msk0Row = hasMask ? B.loadRaw(sizeof(void*), B.ptrAdd(argsPtr, offsetof(SpanArgs, msk0))) : nullptr;
    ::Inst* msk1Row = (hasMask && mskLinear) ? B.loadRaw(sizeof(void*), B.ptrAdd(argsPtr, offsetof(SpanArgs, msk1))) : nullptr;
    ::Inst* syF = (hasSrc && srcLinear) ? B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, sy_f))) : nullptr;
    ::Inst* myF = (hasMask && mskLinear) ? B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, my_f))) : nullptr;
    ::Inst* colWord = B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, color)));
    ::Inst* bgWord = textBg ? B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, bg_color))) : nullptr;
    ::Inst* nWord = B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, n)));
    ::Inst* srcX0 = (hasSrc && sf.bpp == 1 && !srcSampled && !srcLinear) ? B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, src_x0))) : nullptr;
    ::Inst* mskX0 = (hasMask && mf.bpp == 1 && !mskSampled && !mskLinear) ? B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, msk_x0))) : nullptr;

    // 16.16 fixed-point horizontal stepping (loop-carried accumulator avoids per-pixel multiplies!).
    const bool useSrcFp = hasSrc && (srcSampled || srcLinear);
    const bool useMskFp = hasMask && (mskSampled || mskLinear);
    ::Inst *sU0 = nullptr, *sDu = nullptr, *sLoFp = nullptr, *sHiFp = nullptr, *sHiMax = nullptr;
    if (useSrcFp) {
        sU0 = B.loadRaw(fpBytes, B.ptrAdd(argsPtr, offsetof(SpanArgs, s_u0) + fpOff), true);
        sDu = B.loadRaw(fpBytes, B.ptrAdd(argsPtr, offsetof(SpanArgs, s_du) + fpOff), true);
        ::Inst* sLo = B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, s_lo)), true);
        sHiMax = B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, s_hi)), true);
        sLoFp = B.op2(::Op::Shl, sLo, B.c(16));
        sHiFp = B.op2(::Op::Shl, B.op2(::Op::Sub, sHiMax, B.c(1)), B.c(16));
    }
    ::Inst *mU0 = nullptr, *mDu = nullptr, *mLoFp = nullptr, *mHiFp = nullptr, *mHiMax = nullptr;
    if (useMskFp) {
        mU0 = B.loadRaw(fpBytes, B.ptrAdd(argsPtr, offsetof(SpanArgs, m_u0) + fpOff), true);
        mDu = B.loadRaw(fpBytes, B.ptrAdd(argsPtr, offsetof(SpanArgs, m_du) + fpOff), true);
        ::Inst* mLo = B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, m_lo)), true);
        mHiMax = B.loadRaw(4, B.ptrAdd(argsPtr, offsetof(SpanArgs, m_hi)), true);
        mLoFp = B.op2(::Op::Shl, mLo, B.c(16));
        mHiFp = B.op2(::Op::Shl, B.op2(::Op::Sub, mHiMax, B.c(1)), B.c(16));
    }

    auto paint = [&](::Inst* word, size_t offset) -> RGBA {
        if (B.unit == 255) return unpack_argb8888(B, word);
        auto channel = [&](int i) {
            return B.op2(::Op::ShrL, B.loadRaw(2, B.ptrAdd(argsPtr, offset + i * 2)), B.c(1));
        };
        return {channel(0), channel(1), channel(2), channel(3)};
    };
    const RGBA col = paint(colWord, offsetof(SpanArgs, color16));
    const RGBA bg = textBg ? paint(bgWord, offsetof(SpanArgs, bg16)) : RGBA{};

    ::Inst* solidPacked = nullptr;
    if (!hasSrc && !hasMask && !textBg && !needsDst) {
        solidPacked = (op == CompOp::kClear) ? B.c(0) : pack_px(B, col, df);
    }

    ::Inst* iSlot = B.slot(sizeof(size_t), sizeof(size_t));
    B.storeRaw(sizeof(size_t), iSlot, B.c(0));
    ::Inst* sUSlot = useSrcFp ? B.slot(sizeof(size_t), sizeof(size_t)) : nullptr;
    if (sUSlot) B.storeRaw(sizeof(size_t), sUSlot, sU0);
    ::Inst* mUSlot = useMskFp ? B.slot(sizeof(size_t), sizeof(size_t)) : nullptr;
    if (mUSlot) B.storeRaw(sizeof(size_t), mUSlot, mU0);

    const bool hasVec16 = (T.features & FT_VEC) && T.vec.width(IT_V32) == 16 && !T.bigEndian;
    // Vector-to-vector Bitcast (IT_V32 <-> IT_V16 <-> IT_V8) is supported on i386 (3), x86-64 (62), and AArch64 (183).
    const bool useVecV16 = hasVec16 && (T.elfMachine == 3 || T.elfMachine == 62 || T.elfMachine == 183) &&
                           T.vec.width(IT_V16) == 16 && T.vec.width(IT_V8) == 16 &&
                           (T.vec.caps[1] & VC_MUL) && (T.vec.caps[0] & VC_USAT);
    const bool isDst8888 = dst_fmt == Fmt2d::kArgb8888 || dst_fmt == Fmt2d::kXrgb8888;
    const bool isSrc8888 = src_fmt == Fmt2d::kArgb8888 || src_fmt == Fmt2d::kXrgb8888;
    const bool dstHasA = dst_fmt == Fmt2d::kArgb8888;
    const bool srcHasA = src_fmt == Fmt2d::kArgb8888;

    // Fast path 1: Raw-pixel nearest scaling (kSrc, same layout, zero unpack/pack, 2x doubling + 4x unrolled).
    const bool fastNearest = op == CompOp::kSrc && hasSrc && srcSampled && !srcLinear && !hasMask && !modColor &&
                             !straightSrc && !textBg && fmt2d_same_layout(dst_fmt, src_fmt) && (!df.a.bits || sf.a.bits);
    // Fast path 2: 4-pixel SIMD Over (1:1 only; scaled Over runs in zero-STLF-stall GPR SWAR!).
    const bool swarOver = !T.bigEndian && op == CompOp::kOver && hasSrc && !hasMask && !modColor && !straightSrc &&
                          !srcLinear && !textBg && isDst8888 && srcHasA;
    const bool simdOver4 = hasVec16 && swarOver && !srcSampled;
    // Fast path 3: 4-pixel SIMD Text/Mask Over (A8 -> 8888).
    const bool simdText4 = hasVec16 && op == CompOp::kOver && !hasSrc && hasMask && !mskSampled && !mskLinear &&
                           !textBg && mask_fmt == Fmt2d::kA8 && isDst8888;
    // Fast path 4: Zero-STLF-stall GPR SWAR Bilinear (64-bit 4-ch-in-1-GPR / 32-bit 2-ch) for BOTH kSrc and kOver.
    const bool swarBilin = !T.bigEndian && (op == CompOp::kSrc || (op == CompOp::kOver && srcHasA)) && hasSrc &&
                           srcLinear && !hasMask && !modColor && !straightSrc && !textBg && isDst8888 && isSrc8888;

    ::Inst* c00FF = (swarOver || swarBilin || simdText4) ? B.c(0x00ff00ff) : nullptr;
    ::Inst* c0080 = (swarOver || swarBilin || simdText4) ? B.c(0x00800080) : nullptr;
    ::Inst* c0100 = (swarOver || swarBilin || simdText4) ? B.c(0x01000100) : nullptr;
    ::Inst* c00FFFFFF = (swarOver || swarBilin || simdText4) ? B.c(0x00ffffff) : nullptr;
    ::Inst* cFF000000 = (swarOver || simdOver4) ? B.c(static_cast<i64>(0xff000000u)) : nullptr;
    ::Inst* cM64 = (is64 && (swarOver || swarBilin || simdText4)) ? B.c(static_cast<i64>(0x00ff00ff00ff00ffull)) : nullptr;
    ::Inst* c80_64 = (is64 && (swarOver || swarBilin || simdText4)) ? B.c(static_cast<i64>(0x0080008000800080ull)) : nullptr;
    ::Inst* c01_64 = (is64 && (swarOver || swarBilin || simdText4)) ? B.c(static_cast<i64>(0x0100010001000100ull)) : nullptr;
    ::Inst* cHiM = (is64 && (swarOver || swarBilin || simdText4)) ? B.c(static_cast<i64>(0xff00ff00u)) : nullptr;
    ::Inst* iyF = swarBilin ? B.op2(::Op::Sub, B.c(256), syF) : nullptr;

    if (fastNearest) {
        if (srcInBounds && df.bytes() == 4) {
            // Check for exact 2x horizontal integer upscale: sDu == 0x8000 && (sU0 & 0xffff) < 0x8000.
            Block* bCheck2x = f->newBlock(nullptr);
            Block* b2xLoop = f->newBlock(nullptr);
            Block* b2xBody = f->newBlock(nullptr);
            Block* b4Loop = f->newBlock(nullptr);
            Block* b4Body = f->newBlock(nullptr);
            ::Inst* is2x = B.op2(::Op::And, B.op2(::Op::Eq, sDu, B.c(0x8000)),
                                 B.op2(::Op::LtU, B.op2(::Op::And, sU0, B.c(0xffff)), B.c(0x8000)));
            B.condBr(is2x, bCheck2x, b4Loop);

            B.bb = bCheck2x;
            ::Inst* sxSlot = B.slot(sizeof(size_t), sizeof(size_t));
            B.storeRaw(sizeof(size_t), sxSlot, B.op2(::Op::ShrA, sU0, B.c(16)));
            B.br(b2xLoop);

            B.bb = b2xLoop;
            ::Inst* vi2 = B.loadRaw(sizeof(size_t), iSlot);
            B.condBr(B.op2(::Op::LeU, B.op2(::Op::Add, vi2, B.c(8)), nWord), b2xBody, bLoop);

            B.bb = b2xBody;
            ::Inst* sx = B.loadRaw(sizeof(size_t), sxSlot);
            ::Inst* sBase = B.op2(::Op::Add, src0Row, B.op2(::Op::Shl, sx, B.c(2)));
            ::Inst* dBase = B.op2(::Op::Add, dstRow, B.op2(::Op::Shl, vi2, B.c(2)));
            for (int k = 0; k < 4; ++k) {
                ::Inst* px = B.loadRaw(4, B.ptrAdd(sBase, k * 4));
                if (is64) {
                    ::Inst* pair = B.op2(::Op::Or, px, B.op2(::Op::Shl, px, B.c(32)));
                    B.storeRaw(8, B.ptrAdd(dBase, k * 8), pair);
                } else {
                    B.storeRaw(4, B.ptrAdd(dBase, k * 8), px);
                    B.storeRaw(4, B.ptrAdd(dBase, k * 8 + 4), px);
                }
            }
            B.storeRaw(sizeof(size_t), sxSlot, B.op2(::Op::Add, sx, B.c(4)));
            B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, vi2, B.c(8)));
            B.storeRaw(sizeof(size_t), sUSlot, B.op2(::Op::Add, B.loadRaw(sizeof(size_t), sUSlot), B.c(0x40000)));
            B.br(b2xLoop);

            // General 4x-unrolled in-bounds 32bpp nearest scaling (3x, arbitrary ratios, zero mul!).
            B.bb = b4Loop;
            ::Inst* vi4 = B.loadRaw(sizeof(size_t), iSlot);
            B.condBr(B.op2(::Op::LeU, B.op2(::Op::Add, vi4, B.c(4)), nWord), b4Body, bLoop);

            B.bb = b4Body;
            ::Inst* u = B.loadRaw(sizeof(size_t), sUSlot);
            ::Inst* dBase4 = B.op2(::Op::Add, dstRow, B.op2(::Op::Shl, vi4, B.c(2)));
            for (int k = 0; k < 4; ++k) {
                ::Inst* ik = B.op2(::Op::ShrA, u, B.c(16));
                ::Inst* px = B.loadRaw(4, B.op2(::Op::Add, src0Row, B.op2(::Op::Shl, ik, B.c(2))));
                B.storeRaw(4, B.ptrAdd(dBase4, k * 4), px);
                u = B.op2(::Op::Add, u, sDu);
            }
            B.storeRaw(sizeof(size_t), sUSlot, u);
            B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, vi4, B.c(4)));
            B.br(b4Loop);
        } else {
            B.br(bLoop);
        }
    } else if (simdOver4) {
        Block* bVLoop = f->newBlock(nullptr);
        Block* bVCheck = f->newBlock(nullptr);
        Block* bVNonZero = f->newBlock(nullptr);
        Block* bVOpaque = f->newBlock(nullptr);
        Block* bVBlend = f->newBlock(nullptr);
        Block* bVNext = f->newBlock(nullptr);
        ::Inst* vl = jit_vlen4(B, T.vec.partial);
        auto vsplat32 = [&](int64_t val) { return B.add(f->newInst(::Op::VSplat, IT_V32, bEntry, IRFunc::zeroLoc, B.c(val))); };
        auto vsplat16 = [&](int64_t val) { return B.add(f->newInst(::Op::VSplat, IT_V16, bEntry, IRFunc::zeroLoc, B.c(val))); };
        ::Inst* vFF = vsplat32(0xff);
        ::Inst* v00FF = vsplat32(0x00ff00ff);
        ::Inst* v16_128 = useVecV16 ? vsplat16(128) : nullptr;
        ::Inst* v0080 = useVecV16 ? nullptr : vsplat32(0x00800080);
        ::Inst* v0100 = useVecV16 ? nullptr : vsplat32(0x01000100);
        ::Inst* v0000FF = (!useVecV16 && !dstHasA) ? vsplat32(0xff) : nullptr;
        ::Inst* v00FFFFFF = dstHasA ? nullptr : vsplat32(0x00ffffff);
        ::Inst* cA64 = is64 ? B.c(static_cast<i64>(0xff000000ff000000ull)) : nullptr;
        B.br(bVLoop);

        B.bb = bVLoop;
        ::Inst* vi = B.loadRaw(sizeof(size_t), iSlot);
        B.condBr(B.op2(::Op::LeU, B.op2(::Op::Add, vi, B.c(4)), nWord), bVCheck, bLoop);

        B.bb = bVCheck;
        ::Inst* off = B.op2(::Op::Shl, vi, B.c(2));
        ::Inst* dAddr = B.op2(::Op::Add, dstRow, off);
        ::Inst* sAddr = B.op2(::Op::Add, src0Row, off);
        ::Inst *aOr = nullptr, *aAnd = nullptr;
        if (is64) {
            ::Inst* w0 = B.loadRaw(8, sAddr);
            ::Inst* w1 = B.loadRaw(8, B.ptrAdd(sAddr, 8));
            aOr = B.op2(::Op::Or, w0, w1);
            aAnd = B.op2(::Op::And, B.op2(::Op::And, w0, w1), cA64);
        } else {
            ::Inst* w0 = B.loadRaw(4, sAddr);
            ::Inst* w1 = B.loadRaw(4, B.ptrAdd(sAddr, 4));
            ::Inst* w2 = B.loadRaw(4, B.ptrAdd(sAddr, 8));
            ::Inst* w3 = B.loadRaw(4, B.ptrAdd(sAddr, 12));
            aOr = B.op2(::Op::Or, B.op2(::Op::Or, w0, w1), B.op2(::Op::Or, w2, w3));
            aAnd = B.op2(::Op::And, B.op2(::Op::And, B.op2(::Op::And, w0, w1), B.op2(::Op::And, w2, w3)), cFF000000);
        }
        // All 4 pixels completely zero (transparent) -> skip slow VRAM read & write!
        B.condBr(B.op2(::Op::Eq, aOr, B.c(0)), bVNext, bVNonZero);

        B.bb = bVNonZero;
        ::Inst* allOpaque = B.op2(::Op::Eq, aAnd, is64 ? cA64 : cFF000000);
        // All 4 pixels opaque -> store directly without reading VRAM!
        B.condBr(allOpaque, bVOpaque, bVBlend);

        B.bb = bVOpaque;
        ::Inst* vsOp = f->newInst(::Op::VLoad, IT_V32, bVOpaque, IRFunc::zeroLoc, sAddr, vl);
        vsOp->size = 4;
        B.add(vsOp);
        ::Inst* vOpOut = dstHasA ? vsOp : B.add(f->newInst(::Op::And, IT_V32, bVOpaque, IRFunc::zeroLoc, vsOp, v00FFFFFF));
        ::Inst* vstOp = f->newInst(::Op::VStore, IT_VOID, bVOpaque, IRFunc::zeroLoc, dAddr, vOpOut, vl);
        vstOp->size = 4;
        B.add(vstOp);
        B.br(bVNext);

        B.bb = bVBlend;
        ::Inst* vs = f->newInst(::Op::VLoad, IT_V32, bVBlend, IRFunc::zeroLoc, sAddr, vl);
        vs->size = 4;
        B.add(vs);
        ::Inst* vd = f->newInst(::Op::VLoad, IT_V32, bVBlend, IRFunc::zeroLoc, dAddr, vl);
        vd->size = 4;
        B.add(vd);
        ::Inst* vOut = useVecV16 ? swar_over_vec4_v16(B, vs, vd, dstHasA, vFF, v00FF, v16_128, v00FFFFFF)
                                 : swar_over_vec4_v32(B, vs, vd, dstHasA, vFF, v00FF, v0080, v0100, v0000FF);
        ::Inst* vst = f->newInst(::Op::VStore, IT_VOID, bVBlend, IRFunc::zeroLoc, dAddr, vOut, vl);
        vst->size = 4;
        B.add(vst);
        B.br(bVNext);

        B.bb = bVNext;
        B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, vi, B.c(4)));
        B.br(bVLoop);
    } else if (simdText4) {
        Block* bTLoop = f->newBlock(nullptr);
        Block* bTCheck = f->newBlock(nullptr);
        Block* bTSparse = f->newBlock(nullptr);
        Block* bTBlend = f->newBlock(nullptr);
        Block* bTNext = f->newBlock(nullptr);
        ::Inst* vl = jit_vlen4(B, T.vec.partial);
        auto vsplat = [&](::Inst* sc) { return B.add(f->newInst(::Op::VSplat, IT_V32, bEntry, IRFunc::zeroLoc, sc)); };
        auto vsplat16 = [&](int64_t val) { return B.add(f->newInst(::Op::VSplat, IT_V16, bEntry, IRFunc::zeroLoc, B.c(val))); };
        ::Inst* vFF = vsplat(B.c(0xff));
        ::Inst* v00FF = vsplat(B.c(0x00ff00ff));
        ::Inst* v16_128 = useVecV16 ? vsplat16(128) : nullptr;
        ::Inst* v0080 = vsplat(B.c(0x00800080));
        ::Inst* v0100 = useVecV16 ? nullptr : vsplat(B.c(0x01000100));
        ::Inst* v0000FF = (!useVecV16 && !dstHasA) ? vsplat(B.c(0xff)) : nullptr;
        ::Inst* v00FFFFFF = (useVecV16 && !dstHasA) ? vsplat(B.c(0x00ffffff)) : nullptr;
        ::Inst* vColRB = vsplat(B.op2(::Op::And, colWord, c00FF));
        ::Inst* vColAG = vsplat(B.op2(::Op::And, B.op2(::Op::ShrL, colWord, B.c(8)), c00FF));
        ::Inst* colRB = B.op2(::Op::And, colWord, c00FF);
        ::Inst* colAG = B.op2(::Op::And, B.op2(::Op::ShrL, colWord, B.c(8)), c00FF);
        ::Inst* mScratch = B.slot(16, 16);
        B.br(bTLoop);

        B.bb = bTLoop;
        ::Inst* vi = B.loadRaw(sizeof(size_t), iSlot);
        B.condBr(B.op2(::Op::LeU, B.op2(::Op::Add, vi, B.c(4)), nWord), bTCheck, bLoop);

        B.bb = bTCheck;
        ::Inst* m4 = B.loadRaw(4, B.op2(::Op::Add, msk0Row, vi));
        Block* bTNonZero = f->newBlock(nullptr);
        B.condBr(B.op2(::Op::Ne, m4, B.c(0)), bTNonZero, bTNext);

        // SWAR zero-byte test: ((m4 - 0x01010101) & ~m4 & 0x80808080) == 0 -> all 4 bytes non-zero (dense glyph interior)
        B.bb = bTNonZero;
        ::Inst* hasZero = B.op2(::Op::And,
                                B.op2(::Op::And, B.op2(::Op::Sub, m4, B.c(0x01010101)), B.op1(::Op::Not, m4)),
                                B.c(static_cast<i64>(0x80808080u)));
        B.condBr(B.op2(::Op::Eq, hasZero, B.c(0)), bTBlend, bTSparse);

        // Sparse edge: only blend the non-zero bytes of the 4-byte chunk via SWAR.
        B.bb = bTSparse;
        for (int k = 0; k < 4; ++k) {
            Block* bDo = f->newBlock(nullptr);
            Block* bSk = f->newBlock(nullptr);
            ::Inst* ma = k ? B.op2(::Op::And, B.op2(::Op::ShrL, m4, B.c(k * 8)), B.c(0xff))
                           : B.op2(::Op::And, m4, B.c(0xff));
            B.condBr(B.op2(::Op::Ne, ma, B.c(0)), bDo, bSk);
            B.bb = bDo;
            ::Inst* idxK = k ? B.op2(::Op::Add, vi, B.c(k)) : vi;
            ::Inst* tRB = B.op2(::Op::Add, B.op2(::Op::Mul, colRB, ma), c0080);
            ::Inst* sRB = B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, tRB, B.op2(::Op::And, B.op2(::Op::ShrL, tRB, B.c(8)), c00FF)), B.c(8)), c00FF);
            ::Inst* tAG = B.op2(::Op::Add, B.op2(::Op::Mul, colAG, ma), c0080);
            ::Inst* sAG = B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, tAG, B.op2(::Op::And, B.op2(::Op::ShrL, tAG, B.c(8)), c00FF)), B.c(8)), c00FF);
            ::Inst* spx = B.op2(::Op::Or, sRB, B.op2(::Op::Shl, sAG, B.c(8)));
            ::Inst* dAddrK = B.op2(::Op::Add, dstRow, B.op2(::Op::Shl, idxK, B.c(2)));
            ::Inst* dpx = B.loadRaw(4, dAddrK);
            ::Inst* outPx = is64 ? swar64_over(B, spx, dpx, dstHasA, cM64, c80_64, c01_64, c00FF, cHiM)
                                 : swar_over_scalar(B, spx, dpx, dstHasA, c00FF, c0080, c0100);
            B.storeRaw(4, dAddrK, outPx);
            B.br(bSk);
            B.bb = bSk;
        }
        B.br(bTNext);

        B.bb = bTBlend;
        B.storeRaw(4, mScratch, B.op2(::Op::And, m4, B.c(0xff)));
        B.storeRaw(4, B.ptrAdd(mScratch, 4), B.op2(::Op::And, B.op2(::Op::ShrL, m4, B.c(8)), B.c(0xff)));
        B.storeRaw(4, B.ptrAdd(mScratch, 8), B.op2(::Op::And, B.op2(::Op::ShrL, m4, B.c(16)), B.c(0xff)));
        B.storeRaw(4, B.ptrAdd(mScratch, 12), B.op2(::Op::ShrL, m4, B.c(24)));
        ::Inst* vMa = f->newInst(::Op::VLoad, IT_V32, bTBlend, IRFunc::zeroLoc, mScratch, vl);
        vMa->size = 4;
        B.add(vMa);
        ::Inst* dAddr = B.op2(::Op::Add, dstRow, B.op2(::Op::Shl, vi, B.c(2)));
        ::Inst* vd = f->newInst(::Op::VLoad, IT_V32, bTBlend, IRFunc::zeroLoc, dAddr, vl);
        vd->size = 4;
        B.add(vd);
        auto vop2 = [&](::Op o, ::Inst* a, ::Inst* b) { return B.add(f->newInst(o, IT_V32, bTBlend, IRFunc::zeroLoc, a, b)); };
        auto vmulPair = [&](::Inst* pair, ::Inst* w) {
            ::Inst* t = vop2(::Op::Add, vop2(::Op::Mul, pair, w), v0080);
            return vop2(::Op::And, vop2(::Op::ShrL, vop2(::Op::Add, t, vop2(::Op::And, vop2(::Op::ShrL, t, B.c(8)), v00FF)), B.c(8)), v00FF);
        };
        ::Inst* vs = vop2(::Op::Or, vmulPair(vColRB, vMa), vop2(::Op::Shl, vmulPair(vColAG, vMa), B.c(8)));
        ::Inst* vOut = useVecV16 ? swar_over_vec4_v16(B, vs, vd, dstHasA, vFF, v00FF, v16_128, v00FFFFFF)
                                 : swar_over_vec4_v32(B, vs, vd, dstHasA, vFF, v00FF, v0080, v0100, v0000FF);
        ::Inst* vst = f->newInst(::Op::VStore, IT_VOID, bTBlend, IRFunc::zeroLoc, dAddr, vOut, vl);
        vst->size = 4;
        B.add(vst);
        B.br(bTNext);

        B.bb = bTNext;
        B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, vi, B.c(4)));
        B.br(bTLoop);
    } else {
        B.br(bLoop);
    }

    B.bb = bLoop;
    ::Inst* idx = B.loadRaw(sizeof(size_t), iSlot);
    B.condBr(B.op2(::Op::LtU, idx, nWord), bBody, bExit);

    B.bb = bBody;
    if (solidPacked) {
        B.storePixel(dstRow, idx, solidPacked, df);
    } else if (fastNearest) {
        ::Inst* uFp = B.loadRaw(sizeof(size_t), sUSlot);
        ::Inst *i0 = nullptr, *i1 = nullptr, *xf = nullptr;
        B.fixedTap(uFp, sLoFp, sHiFp, sHiMax, false, srcInBounds, i0, i1, xf);
        B.storeRaw(sizeof(size_t), sUSlot, B.op2(::Op::Add, uFp, sDu));
        B.storePixel(dstRow, idx, B.loadPixel(src0Row, i0, sf), df);
    } else if (swarOver) {
        ::Inst* spx = nullptr;
        if (srcSampled) {
            ::Inst* uFp = B.loadRaw(sizeof(size_t), sUSlot);
            ::Inst *i0 = nullptr, *i1 = nullptr, *xf = nullptr;
            B.fixedTap(uFp, sLoFp, sHiFp, sHiMax, false, srcInBounds, i0, i1, xf);
            B.storeRaw(sizeof(size_t), sUSlot, B.op2(::Op::Add, uFp, sDu));
            spx = B.loadRaw(4, B.op2(::Op::Add, src0Row, B.op2(::Op::Shl, i0, B.c(2))));
        } else {
            spx = B.loadRaw(4, B.op2(::Op::Add, src0Row, B.op2(::Op::Shl, idx, B.c(2))));
        }
        Block* bNonZero = f->newBlock(nullptr);
        Block* bOpaque = f->newBlock(nullptr);
        Block* bBlend = f->newBlock(nullptr);
        Block* bNext = f->newBlock(nullptr);
        B.condBr(B.op2(::Op::Eq, spx, B.c(0)), bNext, bNonZero);

        B.bb = bNonZero;
        ::Inst* sa = B.op2(::Op::ShrL, spx, B.c(24));
        B.condBr(B.op2(::Op::Eq, sa, B.c(255)), bOpaque, bBlend);

        B.bb = bOpaque;
        ::Inst* dAddrO = B.op2(::Op::Add, dstRow, B.op2(::Op::Shl, idx, B.c(2)));
        B.storeRaw(4, dAddrO, dstHasA ? spx : B.op2(::Op::And, spx, c00FFFFFF));
        B.br(bNext);

        B.bb = bBlend;
        ::Inst* dAddrB = B.op2(::Op::Add, dstRow, B.op2(::Op::Shl, idx, B.c(2)));
        ::Inst* dpx = B.loadRaw(4, dAddrB);
        ::Inst* outPx = is64 ? swar64_over(B, spx, dpx, dstHasA, cM64, c80_64, c01_64, c00FF, cHiM)
                             : swar_over_scalar(B, spx, dpx, dstHasA, c00FF, c0080, c0100);
        B.storeRaw(4, dAddrB, outPx);
        B.br(bNext);

        B.bb = bNext;
    } else if (swarBilin) {
        ::Inst* uFp = B.loadRaw(sizeof(size_t), sUSlot);
        ::Inst *i0 = nullptr, *i1 = nullptr, *xf = nullptr;
        B.fixedTap(uFp, sLoFp, sHiFp, sHiMax, true, srcInBounds, i0, i1, xf);
        B.storeRaw(sizeof(size_t), sUSlot, B.op2(::Op::Add, uFp, sDu));
        ::Inst* off0 = B.op2(::Op::Shl, i0, B.c(2));
        ::Inst *p0 = nullptr, *p1 = nullptr, *p2 = nullptr, *p3 = nullptr;
        if (is64 && srcInBounds) {
            ::Inst* pair0 = B.loadRaw(8, B.op2(::Op::Add, src0Row, off0));
            ::Inst* pair1 = B.loadRaw(8, B.op2(::Op::Add, src1Row, off0));
            p0 = pair0;
            p1 = B.op2(::Op::ShrL, pair0, B.c(32));
            p2 = pair1;
            p3 = B.op2(::Op::ShrL, pair1, B.c(32));
        } else {
            ::Inst* off1 = B.op2(::Op::Shl, i1, B.c(2));
            p0 = B.loadRaw(4, B.op2(::Op::Add, src0Row, off0));
            p1 = B.loadRaw(4, B.op2(::Op::Add, src0Row, off1));
            p2 = B.loadRaw(4, B.op2(::Op::Add, src1Row, off0));
            p3 = B.loadRaw(4, B.op2(::Op::Add, src1Row, off1));
        }
        ::Inst* dAddr = B.op2(::Op::Add, dstRow, B.op2(::Op::Shl, idx, B.c(2)));
        if (is64) {
            ::Inst* s64 = swar64_bilin_unpacked(B, p0, p1, p2, p3, xf, syF, iyF, cM64, c80_64, c00FF, cHiM);
            if (op == CompOp::kOver) {
                ::Inst* dpx = B.loadRaw(4, dAddr);
                ::Inst* sa = B.op2(::Op::ShrL, s64, B.c(48));
                B.storeRaw(4, dAddr, swar64_over_unpacked(B, s64, sa, dpx, dstHasA, cM64, c80_64, c01_64, c00FF, cHiM));
            } else {
                ::Inst* spx = swar64_pack(B, s64, dstHasA, c00FF, cHiM);
                if (!srcHasA && dstHasA) spx = B.op2(::Op::Or, spx, B.c(static_cast<i64>(0xff000000u)));
                B.storeRaw(4, dAddr, spx);
            }
        } else {
            ::Inst* spx = swar_bilin_scalar(B, p0, p1, p2, p3, xf, syF, iyF, srcHasA, dstHasA, op == CompOp::kSrc, c00FF, c0080);
            if (op == CompOp::kOver) {
                ::Inst* dpx = B.loadRaw(4, dAddr);
                B.storeRaw(4, dAddr, swar_over_scalar(B, spx, dpx, dstHasA, c00FF, c0080, c0100));
            } else {
                B.storeRaw(4, dAddr, spx);
            }
        }
    } else {
        RGBA s = col;
        if (hasSrc) {
            if (useSrcFp) {
                ::Inst* uFp = B.loadRaw(sizeof(size_t), sUSlot);
                ::Inst *i0 = nullptr, *i1 = nullptr, *xf = nullptr;
                B.fixedTap(uFp, sLoFp, sHiFp, sHiMax, srcLinear, srcInBounds, i0, i1, xf);
                B.storeRaw(sizeof(size_t), sUSlot, B.op2(::Op::Add, uFp, sDu));
                if (srcLinear) s = read_bilinear_fp(B, src0Row, src1Row, i0, i1, xf, syF, sf);
                else s = unpack_px(B, B.loadPixel(src0Row, i0, sf), sf);
            } else {
                ::Inst* xi = srcX0 ? B.op2(::Op::Add, srcX0, idx) : idx;
                s = unpack_px(B, B.loadPixel(src0Row, xi, sf), sf);
            }
            if (straightSrc) {
                s.r = B.modulate(s.r, s.a);
                s.g = B.modulate(s.g, s.a);
                s.b = B.modulate(s.b, s.a);
            }
            if (modColor) {
                s.r = B.modulate(s.r, col.r);
                s.g = B.modulate(s.g, col.g);
                s.b = B.modulate(s.b, col.b);
                s.a = B.modulate(s.a, col.a);
            }
        }
        Block* bNext = nullptr;
        if (hasMask) {
            ::Inst* ma = nullptr;
            if (useMskFp) {
                ::Inst* uFp = B.loadRaw(sizeof(size_t), mUSlot);
                ::Inst *i0 = nullptr, *i1 = nullptr, *xf = nullptr;
                B.fixedTap(uFp, mLoFp, mHiFp, mHiMax, mskLinear, mskInBounds, i0, i1, xf);
                B.storeRaw(sizeof(size_t), mUSlot, B.op2(::Op::Add, uFp, mDu));
                if (mskLinear) ma = read_bilinear_fp(B, msk0Row, msk1Row, i0, i1, xf, myF, mf).a;
                else ma = unpack_px(B, B.loadPixel(msk0Row, i0, mf), mf).a;
            } else {
                ::Inst* xi = mskX0 ? B.op2(::Op::Add, mskX0, idx) : idx;
                ma = unpack_px(B, B.loadPixel(msk0Row, xi, mf), mf).a;
            }
            // Sparse glyph/mask VRAM fast-path: skip dst read+write when ma == 0 on Over without bg!
            if (!hasSrc && !textBg && op == CompOp::kOver) {
                Block* bDoBlend = f->newBlock(nullptr);
                bNext = f->newBlock(nullptr);
                B.condBr(B.op2(::Op::Eq, ma, B.c(0)), bNext, bDoBlend);
                B.bb = bDoBlend;
            }
            s.r = B.modulate(s.r, ma);
            s.g = B.modulate(s.g, ma);
            s.b = B.modulate(s.b, ma);
            s.a = B.modulate(s.a, ma);
        }
        if (textBg) {
            ::Inst* ia = B.op2(::Op::Sub, B.c(B.unit), s.a);
            s.r = blend_chan(B, s.r, Factor::kOne, B.c(B.unit), bg.r, Factor::kInvAlpha, ia);
            s.g = blend_chan(B, s.g, Factor::kOne, B.c(B.unit), bg.g, Factor::kInvAlpha, ia);
            s.b = blend_chan(B, s.b, Factor::kOne, B.c(B.unit), bg.b, Factor::kInvAlpha, ia);
            s.a = blend_chan(B, s.a, Factor::kOne, B.c(B.unit), bg.a, Factor::kInvAlpha, ia);
        }

        RGBA out = s;
        if (needsDst) {
            ::Inst* dpx = B.loadPixel(dstRow, idx, df);
            const RGBA d = unpack_px(B, dpx, df);
            ::Inst* fs = factor_val(B, of.s, d.a);
            ::Inst* fd = factor_val(B, of.d, s.a);
            out.r = blend_chan(B, s.r, of.s, fs, d.r, of.d, fd);
            out.g = blend_chan(B, s.g, of.s, fs, d.g, of.d, fd);
            out.b = blend_chan(B, s.b, of.s, fs, d.b, of.d, fd);
            out.a = blend_chan(B, s.a, of.s, fs, d.a, of.d, fd);
        } else if (op == CompOp::kClear) {
            out = {B.c(0), B.c(0), B.c(0), B.c(0)};
        }

        B.storePixel(dstRow, idx, pack_px(B, out, df), df);
        if (bNext) {
            B.br(bNext);
            B.bb = bNext;
        }
    }

    B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, idx, B.c(1)));
    B.br(bLoop);

    B.bb = bExit;
    B.add(f->newInst(::Op::Ret, IT_VOID, bExit));
    return true;
}

sw::JitCache gCache;

static uint64_t make_key(CompOp op, Fmt2d dst_fmt, Fmt2d src_fmt, Fmt2d mask_fmt, uint16_t flags) {
    return (static_cast<uint64_t>(op) << 0) | (static_cast<uint64_t>(dst_fmt) << 8) |
           (static_cast<uint64_t>(src_fmt) << 16) | (static_cast<uint64_t>(mask_fmt) << 24) |
           (static_cast<uint64_t>(flags) << 32) | (1ull << 48);
}

} // namespace

SpanFn lookup_or_compile(CompOp op, Fmt2d dst_fmt, Fmt2d src_fmt, Fmt2d mask_fmt, uint16_t flags) {
    if (op >= CompOp::kCount || op == CompOp::kDst) return nullptr;
    if (!fmt2d_valid(dst_fmt) || fmt2d(dst_fmt).bpp < 8) return nullptr;
    if ((flags & kFlagHasSrc) && !fmt2d_valid(src_fmt)) return nullptr;
    if ((flags & kFlagHasMask) && !fmt2d_valid(mask_fmt)) return nullptr;

    const Fmt2d normSrc = (flags & kFlagHasSrc) ? src_fmt : Fmt2d::kNative;
    const Fmt2d normMsk = (flags & kFlagHasMask) ? mask_fmt : Fmt2d::kNative;
    return reinterpret_cast<SpanFn>(gCache.get(make_key(op, dst_fmt, normSrc, normMsk, flags), "sw2d_span", [&](IRModule& M, const Target& T) {
        return emit_span_ir(M, T, op, dst_fmt, normSrc, normMsk, flags);
    }));
}


// rivr expands MemCopy and MemSet with VLen even on fixed-width SIMD.
// Share the explicit full-vector loop and scalar tail for those byte rows.
static void emit_row(Builder& B, const Target& T, uint8_t bytes, ::Inst* dstArg, ::Inst* src,
                     ::Inst* pxArg, ::Inst* cntArg) {
    auto* f = B.f;
    const bool useVec = (T.features & FT_VEC) && T.vec.width(IT_V32) == 16;
    if (bytes == 1 && (!useVec || T.vec.partial || !(T.features & FT_MISALIGNED) || T.bigEndian)) {
        B.add(f->newInst(src ? ::Op::MemCopy : ::Op::MemSet, IT_VOID, B.bb, IRFunc::zeroLoc,
                         dstArg, src ? src : pxArg, cntArg));
        B.add(f->newInst(::Op::Ret, IT_VOID, B.bb));
        return;
    }
    const unsigned shift = bytes == 4 ? 2 : bytes == 2 ? 1 : 0;
    auto offset = [&](::Inst* idx) { return shift ? B.op2(::Op::Shl, idx, B.c(shift)) : idx; };
    ::Inst* n = src ? cntArg : B.op2(::Op::And, cntArg, B.c(0xffffffffll));
    ::Inst* iSlot = B.slot(sizeof(size_t), sizeof(size_t));
    B.storeRaw(sizeof(size_t), iSlot, B.c(0));

    Block* bVecLoop = nullptr;
    Block* bScalarLoop = f->newBlock(nullptr);
    Block* bScalarBody = f->newBlock(nullptr);
    Block* bExit = f->newBlock(nullptr);

    if (useVec) {
        ::Inst* px32 = pxArg;
        if (!src && bytes < 4) {
            const auto mask = bytes == 1 ? 0xff : 0xffff;
            const auto repeat = bytes == 1 ? 0x01010101 : 0x00010001;
            px32 = B.op2(::Op::Mul, B.op2(::Op::And, pxArg, B.c(mask)), B.c(repeat));
        }
        const uint32_t perVec = 16 / bytes;
        const uint32_t perLine = perVec * 4; // 64 bytes = 1 cache line / WC burst
        ::Inst* vl = jit_vlen4(B, T.vec.partial);
        ::Inst* vFill = src ? nullptr : B.add(f->newInst(::Op::VSplat, IT_V32, B.bb, IRFunc::zeroLoc, px32));

        Block* bLineLoop = f->newBlock(nullptr);
        Block* bLineBody = f->newBlock(nullptr);
        bVecLoop = f->newBlock(nullptr);
        Block* bVecBody = f->newBlock(nullptr);
        B.br(bLineLoop);

        // 4x-unrolled 64-byte SIMD burst loop (ideal for WC VRAM writes and L1 row copies).
        B.bb = bLineLoop;
        ::Inst* idx4 = B.loadRaw(sizeof(size_t), iSlot);
        ::Inst* rem4 = B.op2(::Op::Sub, n, idx4);
        B.condBr(B.op2(::Op::LeU, B.c(perLine), rem4), bLineBody, bVecLoop);

        B.bb = bLineBody;
        ::Inst* off4 = offset(idx4);
        ::Inst* dPtr4 = B.op2(::Op::Add, dstArg, off4);
        ::Inst* sPtr4 = src ? B.op2(::Op::Add, src, off4) : nullptr;
        for (int k = 0; k < 4; ++k) {
            ::Inst* vpx = vFill;
            if (src) {
                vpx = f->newInst(::Op::VLoad, IT_V32, bLineBody, IRFunc::zeroLoc, B.ptrAdd(sPtr4, k * 16), vl);
                vpx->size = 4;
                B.add(vpx);
            }
            ::Inst* vst = f->newInst(::Op::VStore, IT_VOID, bLineBody, IRFunc::zeroLoc, B.ptrAdd(dPtr4, k * 16), vpx, vl);
            vst->size = 4;
            B.add(vst);
        }
        B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, idx4, B.c(perLine)));
        B.br(bLineLoop);

        B.bb = bVecLoop;
        ::Inst* idx = B.loadRaw(sizeof(size_t), iSlot);
        ::Inst* rem = B.op2(::Op::Sub, n, idx);
        B.condBr(B.op2(::Op::LeU, B.c(perVec), rem), bVecBody, bScalarLoop);

        B.bb = bVecBody;
        ::Inst* off = offset(idx);
        ::Inst* vpx = vFill;
        if (src) {
            vpx = f->newInst(::Op::VLoad, IT_V32, bVecBody, IRFunc::zeroLoc, B.op2(::Op::Add, src, off), vl);
            vpx->size = 4;
            B.add(vpx);
        }
        ::Inst* vst = f->newInst(::Op::VStore, IT_VOID, bVecBody, IRFunc::zeroLoc, B.op2(::Op::Add, dstArg, off), vpx, vl);
        vst->size = 4;
        B.add(vst);
        B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, idx, B.c(perVec)));
        B.br(bVecLoop);
    } else {
        B.br(bScalarLoop);
    }

    B.bb = bScalarLoop;
    ::Inst* idxS = B.loadRaw(sizeof(size_t), iSlot);
    B.condBr(B.op2(::Op::LtU, idxS, n), bScalarBody, bExit);

    B.bb = bScalarBody;
    ::Inst* offS = offset(idxS);
    ::Inst* px = src ? B.loadRaw(1, B.op2(::Op::Add, src, offS)) : pxArg;
    B.storeRaw(bytes, B.op2(::Op::Add, dstArg, offS), px);
    B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, idxS, B.c(1)));
    B.br(bScalarLoop);

    B.bb = bExit;
    B.add(f->newInst(::Op::Ret, IT_VOID, bExit));
}

namespace {
// A row function (dst, pixel or src, count) of name around emit_row
bool emit_row_fn(IRModule& M, const Target& T, const char* name, uint8_t bytes, bool copy) {
    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern(name);
    f->index = M.funcs.n;
    f->retTy = IT_VOID;
    f->retVal = false;
    f->exported = true;
    for (int i = 0; i < 3; ++i) f->paramTy.push(IT_W);
    f->nparams = 3;
    M.funcs.push(f);

    Block* bEntry = f->newBlock(nullptr);
    Builder B{f, bEntry, false};
    ::Inst* arg[3];
    for (int i = 0; i < 3; ++i) arg[i] = B.add(f->newInst(::Op::Arg, IT_W, bEntry)), arg[i]->imm = i;
    emit_row(B, T, bytes, arg[0], copy ? arg[1] : nullptr, copy ? nullptr : arg[1], arg[2]);
    return true;
}
sw::JitCache gRowCache; // fills by pixel bytes, copies at kCopyKey
constexpr uint64_t kCopyKey = 0x100;
} // namespace

FillRowFn lookup_fill(uint8_t bytes) {
    if (bytes != 1 && bytes != 2 && bytes != 4) return nullptr;
    return reinterpret_cast<FillRowFn>(gRowCache.get(bytes, "sw2d_fill_row", [&](IRModule& M, const Target& T) {
        return !T.bigEndian && emit_row_fn(M, T, "sw2d_fill_row", bytes, false);
    }));
}

CopyRowFn lookup_copy() {
    return reinterpret_cast<CopyRowFn>(gRowCache.get(kCopyKey, "sw2d_copy_row", [](IRModule& M, const Target& T) {
        return emit_row_fn(M, T, "sw2d_copy_row", 1, true);
    }));
}

namespace {

bool emit_hlerp_ir(IRModule& M, const Target& T, bool srcHasA, bool inBounds) {
    if (T.bigEndian) return false;
    const bool is64 = T.wordBits() >= 64;
    const u8 fpBytes = is64 ? 8 : 4;

    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern("sw2d_hlerp");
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

    Builder B{f, bEntry, false};
    ::Inst* args = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    args->imm = 0;
    ::Inst* dst = B.loadRaw(sizeof(void*), B.ptrAdd(args, offsetof(HLerpArgs, dst)));
    ::Inst* src = B.loadRaw(sizeof(void*), B.ptrAdd(args, offsetof(HLerpArgs, src)));
    ::Inst* u0 = B.loadRaw(fpBytes, B.ptrAdd(args, offsetof(HLerpArgs, u0)), true);
    ::Inst* du = B.loadRaw(fpBytes, B.ptrAdd(args, offsetof(HLerpArgs, du)), true);
    ::Inst* loFp = inBounds ? nullptr : B.op2(::Op::Shl, B.loadRaw(4, B.ptrAdd(args, offsetof(HLerpArgs, lo)), true), B.c(16));
    ::Inst* hiMax = inBounds ? nullptr : B.loadRaw(4, B.ptrAdd(args, offsetof(HLerpArgs, hi)), true);
    ::Inst* hiFp = inBounds ? nullptr : B.op2(::Op::Shl, B.op2(::Op::Sub, hiMax, B.c(1)), B.c(16));
    ::Inst* n = B.loadRaw(4, B.ptrAdd(args, offsetof(HLerpArgs, n)));

    ::Inst* c00FF = B.c(0x00ff00ff);
    ::Inst* c0080 = B.c(0x00800080);
    ::Inst* cM64 = is64 ? B.c(static_cast<i64>(0x00ff00ff00ff00ffull)) : nullptr;
    ::Inst* c80_64 = is64 ? B.c(static_cast<i64>(0x0080008000800080ull)) : nullptr;
    ::Inst* cHiM = is64 ? B.c(static_cast<i64>(0xff00ff00u)) : nullptr;
    ::Inst* cOpaqueA = !srcHasA ? B.c(static_cast<i64>(0xff000000u)) : nullptr;

    ::Inst* iSlot = B.slot(sizeof(size_t), sizeof(size_t));
    ::Inst* uSlot = B.slot(sizeof(size_t), sizeof(size_t));
    B.storeRaw(sizeof(size_t), iSlot, B.c(0));
    B.storeRaw(sizeof(size_t), uSlot, u0);

    auto emit_one = [&](::Inst* u, ::Inst*& outU) -> ::Inst* {
        ::Inst *i0 = nullptr, *i1 = nullptr, *xf = nullptr;
        B.fixedTap(u, loFp, hiFp, hiMax, true, inBounds, i0, i1, xf);
        outU = B.op2(::Op::Add, u, du);
        ::Inst* off0 = B.op2(::Op::Shl, i0, B.c(2));
        ::Inst *p0 = nullptr, *p1 = nullptr;
        if (is64 && inBounds) {
            ::Inst* pair = B.loadRaw(8, B.op2(::Op::Add, src, off0));
            p0 = pair;
            p1 = B.op2(::Op::ShrL, pair, B.c(32));
        } else {
            p0 = B.loadRaw(4, B.op2(::Op::Add, src, off0));
            p1 = B.loadRaw(4, B.op2(::Op::Add, src, B.op2(::Op::Shl, i1, B.c(2))));
        }
        ::Inst* ixf = B.op2(::Op::Sub, B.c(256), xf);
        ::Inst* outPx = nullptr;
        if (is64) {
            ::Inst* s = B.op2(::Op::Add, B.op2(::Op::Mul, swar64_unpack(B, p0, c00FF, cHiM), ixf),
                              B.op2(::Op::Mul, swar64_unpack(B, p1, c00FF, cHiM), xf));
            ::Inst* r = B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, s, c80_64), B.c(8)), cM64);
            outPx = swar64_pack(B, r, srcHasA, c00FF, cHiM);
        } else {
            auto mix = [&](::Inst* a, ::Inst* b) {
                ::Inst* s = B.op2(::Op::Add, B.op2(::Op::Mul, a, ixf), B.op2(::Op::Mul, b, xf));
                return B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, s, c0080), B.c(8)), c00FF);
            };
            ::Inst* rb = mix(B.op2(::Op::And, p0, c00FF), B.op2(::Op::And, p1, c00FF));
            ::Inst* ag = mix(B.op2(::Op::And, B.op2(::Op::ShrL, p0, B.c(8)), c00FF),
                             B.op2(::Op::And, B.op2(::Op::ShrL, p1, B.c(8)), c00FF));
            if (!srcHasA) ag = B.op2(::Op::And, ag, B.c(0xff));
            outPx = B.op2(::Op::Or, rb, B.op2(::Op::Shl, ag, B.c(8)));
        }
        if (cOpaqueA) outPx = B.op2(::Op::Or, outPx, cOpaqueA);
        return outPx;
    };

    if (inBounds) {
        Block* bU4Loop = f->newBlock(nullptr);
        Block* bU4Body = f->newBlock(nullptr);
        B.br(bU4Loop);

        B.bb = bU4Loop;
        ::Inst* vi = B.loadRaw(sizeof(size_t), iSlot);
        B.condBr(B.op2(::Op::LeU, B.op2(::Op::Add, vi, B.c(4)), n), bU4Body, bLoop);

        B.bb = bU4Body;
        ::Inst* u = B.loadRaw(sizeof(size_t), uSlot);
        ::Inst* dBase = B.op2(::Op::Add, dst, B.op2(::Op::Shl, vi, B.c(2)));
        for (int k = 0; k < 4; ++k) {
            ::Inst* px = emit_one(u, u);
            B.storeRaw(4, B.ptrAdd(dBase, k * 4), px);
        }
        B.storeRaw(sizeof(size_t), uSlot, u);
        B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, vi, B.c(4)));
        B.br(bU4Loop);
    } else {
        B.br(bLoop);
    }

    B.bb = bLoop;
    ::Inst* idx = B.loadRaw(sizeof(size_t), iSlot);
    B.condBr(B.op2(::Op::LtU, idx, n), bBody, bExit);

    B.bb = bBody;
    ::Inst* u = B.loadRaw(sizeof(size_t), uSlot);
    ::Inst* outPx = emit_one(u, u);
    B.storeRaw(sizeof(size_t), uSlot, u);
    B.storeRaw(4, B.op2(::Op::Add, dst, B.op2(::Op::Shl, idx, B.c(2))), outPx);
    B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, idx, B.c(1)));
    B.br(bLoop);

    B.bb = bExit;
    B.add(f->newInst(::Op::Ret, IT_VOID, bExit));
    return true;
}

bool emit_vblend_ir(IRModule& M, const Target& T, CompOp op, bool dstHasA) {
    if (T.bigEndian) return false;
    const bool is64 = T.wordBits() >= 64;
    const bool isOver = op == CompOp::kOver;
    const bool hasVec16 = (T.features & FT_VEC) && T.vec.width(IT_V32) == 16;
    const bool useVecV16 = hasVec16 && (T.elfMachine == 3 || T.elfMachine == 62 || T.elfMachine == 183) &&
                           T.vec.width(IT_V16) == 16 && T.vec.width(IT_V8) == 16 &&
                           (T.vec.caps[1] & VC_MUL) && (T.vec.caps[0] & VC_USAT);

    IRFunc* f = M.A.make<IRFunc>();
    f->name = strtab.intern("sw2d_vblend");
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

    Builder B{f, bEntry, false};
    ::Inst* args = B.add(f->newInst(::Op::Arg, IT_W, bEntry));
    args->imm = 0;
    ::Inst* dst = B.loadRaw(sizeof(void*), B.ptrAdd(args, offsetof(VBlendArgs, dst)));
    ::Inst* row0 = B.loadRaw(sizeof(void*), B.ptrAdd(args, offsetof(VBlendArgs, row0)));
    ::Inst* row1 = B.loadRaw(sizeof(void*), B.ptrAdd(args, offsetof(VBlendArgs, row1)));
    ::Inst* yf = B.loadRaw(4, B.ptrAdd(args, offsetof(VBlendArgs, yf)));
    ::Inst* iyf = B.op2(::Op::Sub, B.c(256), yf);
    ::Inst* n = B.loadRaw(4, B.ptrAdd(args, offsetof(VBlendArgs, n)));

    ::Inst* c00FF = B.c(0x00ff00ff);
    ::Inst* c0080 = B.c(0x00800080);
    ::Inst* c0100 = B.c(0x01000100);
    ::Inst* cM64 = is64 ? B.c(static_cast<i64>(0x00ff00ff00ff00ffull)) : nullptr;
    ::Inst* c80_64 = is64 ? B.c(static_cast<i64>(0x0080008000800080ull)) : nullptr;
    ::Inst* c01_64 = is64 ? B.c(static_cast<i64>(0x0100010001000100ull)) : nullptr;
    ::Inst* cHiM = is64 ? B.c(static_cast<i64>(0xff00ff00u)) : nullptr;

    ::Inst* iSlot = B.slot(sizeof(size_t), sizeof(size_t));
    B.storeRaw(sizeof(size_t), iSlot, B.c(0));

    if (useVecV16) {
        Block* bVLoop = f->newBlock(nullptr);
        Block* bVBody = f->newBlock(nullptr);
        ::Inst* vl = jit_vlen4(B, T.vec.partial);
        auto vsplat32 = [&](::Inst* sc) { return B.add(f->newInst(::Op::VSplat, IT_V32, bEntry, IRFunc::zeroLoc, sc)); };
        auto vsplat16 = [&](::Inst* sc) { return B.add(f->newInst(::Op::VSplat, IT_V16, bEntry, IRFunc::zeroLoc, sc)); };
        ::Inst* vFF = isOver ? vsplat32(B.c(0xff)) : nullptr;
        ::Inst* v00FF = vsplat32(B.c(0x00ff00ff));
        ::Inst* v16_128 = vsplat16(B.c(128));
        ::Inst* v16_yf = vsplat16(yf);
        ::Inst* v16_iyf = vsplat16(iyf);
        ::Inst* v00FFFFFF = dstHasA ? nullptr : vsplat32(B.c(0x00ffffff));
        B.br(bVLoop);

        B.bb = bVLoop;
        ::Inst* vi = B.loadRaw(sizeof(size_t), iSlot);
        B.condBr(B.op2(::Op::LeU, B.op2(::Op::Add, vi, B.c(4)), n), bVBody, bLoop);

        B.bb = bVBody;
        auto vop2 = [&](u8 ty, ::Op o, ::Inst* a, ::Inst* b) {
            return B.add(f->newInst(o, ty, bVBody, IRFunc::zeroLoc, a, b));
        };
        auto bcast = [&](u8 ty, ::Inst* a) {
            return B.add(f->newInst(::Op::Bitcast, ty, bVBody, IRFunc::zeroLoc, a));
        };
        auto vld = [&](::Inst* addr) {
            ::Inst* ld = f->newInst(::Op::VLoad, IT_V32, bVBody, IRFunc::zeroLoc, addr, vl);
            ld->size = 4;
            return B.add(ld);
        };
        ::Inst* off = B.op2(::Op::Shl, vi, B.c(2));
        ::Inst* vr0 = vld(B.op2(::Op::Add, row0, off));
        ::Inst* vr1 = vld(B.op2(::Op::Add, row1, off));
        auto lerp16 = [&](::Inst* a32, ::Inst* b32) {
            ::Inst* s = vop2(IT_V16, ::Op::Add, vop2(IT_V16, ::Op::Mul, bcast(IT_V16, a32), v16_iyf),
                             vop2(IT_V16, ::Op::Mul, bcast(IT_V16, b32), v16_yf));
            return bcast(IT_V32, vop2(IT_V16, ::Op::ShrL, vop2(IT_V16, ::Op::Add, s, v16_128), B.c(8)));
        };
        ::Inst* rRB = lerp16(vop2(IT_V32, ::Op::And, vr0, v00FF), vop2(IT_V32, ::Op::And, vr1, v00FF));
        ::Inst* rAG = lerp16(vop2(IT_V32, ::Op::And, vop2(IT_V32, ::Op::ShrL, vr0, B.c(8)), v00FF),
                             vop2(IT_V32, ::Op::And, vop2(IT_V32, ::Op::ShrL, vr1, B.c(8)), v00FF));
        ::Inst* vs = vop2(IT_V32, ::Op::Or, rRB, vop2(IT_V32, ::Op::Shl, rAG, B.c(8)));
        ::Inst* dAddr = B.op2(::Op::Add, dst, off);
        ::Inst* vOut = vs;
        if (isOver) {
            ::Inst* vd = vld(dAddr);
            vOut = swar_over_vec4_v16(B, vs, vd, dstHasA, vFF, v00FF, v16_128, v00FFFFFF);
        } else if (!dstHasA) {
            vOut = vop2(IT_V32, ::Op::And, vs, v00FFFFFF);
        }
        ::Inst* vst = f->newInst(::Op::VStore, IT_VOID, bVBody, IRFunc::zeroLoc, dAddr, vOut, vl);
        vst->size = 4;
        B.add(vst);
        B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, vi, B.c(4)));
        B.br(bVLoop);
    } else {
        B.br(bLoop);
    }

    B.bb = bLoop;
    ::Inst* idx = B.loadRaw(sizeof(size_t), iSlot);
    B.condBr(B.op2(::Op::LtU, idx, n), bBody, bExit);

    B.bb = bBody;
    ::Inst* off = B.op2(::Op::Shl, idx, B.c(2));
    ::Inst* p0 = B.loadRaw(4, B.op2(::Op::Add, row0, off));
    ::Inst* p1 = B.loadRaw(4, B.op2(::Op::Add, row1, off));
    ::Inst* dAddr = B.op2(::Op::Add, dst, off);
    if (is64) {
        ::Inst* s = B.op2(::Op::Add, B.op2(::Op::Mul, swar64_unpack(B, p0, c00FF, cHiM), iyf),
                          B.op2(::Op::Mul, swar64_unpack(B, p1, c00FF, cHiM), yf));
        ::Inst* r64 = B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, s, c80_64), B.c(8)), cM64);
        if (isOver) {
            ::Inst* dpx = B.loadRaw(4, dAddr);
            ::Inst* sa = B.op2(::Op::ShrL, r64, B.c(48));
            B.storeRaw(4, dAddr, swar64_over_unpacked(B, r64, sa, dpx, dstHasA, cM64, c80_64, c01_64, c00FF, cHiM));
        } else {
            B.storeRaw(4, dAddr, swar64_pack(B, r64, dstHasA, c00FF, cHiM));
        }
    } else {
        auto mix = [&](::Inst* a, ::Inst* b) {
            ::Inst* s = B.op2(::Op::Add, B.op2(::Op::Mul, a, iyf), B.op2(::Op::Mul, b, yf));
            return B.op2(::Op::And, B.op2(::Op::ShrL, B.op2(::Op::Add, s, c0080), B.c(8)), c00FF);
        };
        ::Inst* rb = mix(B.op2(::Op::And, p0, c00FF), B.op2(::Op::And, p1, c00FF));
        ::Inst* ag = mix(B.op2(::Op::And, B.op2(::Op::ShrL, p0, B.c(8)), c00FF),
                         B.op2(::Op::And, B.op2(::Op::ShrL, p1, B.c(8)), c00FF));
        if (!isOver && !dstHasA) ag = B.op2(::Op::And, ag, B.c(0xff));
        ::Inst* spx = B.op2(::Op::Or, rb, B.op2(::Op::Shl, ag, B.c(8)));
        if (isOver) {
            ::Inst* dpx = B.loadRaw(4, dAddr);
            B.storeRaw(4, dAddr, swar_over_scalar(B, spx, dpx, dstHasA, c00FF, c0080, c0100));
        } else {
            B.storeRaw(4, dAddr, spx);
        }
    }
    B.storeRaw(sizeof(size_t), iSlot, B.op2(::Op::Add, idx, B.c(1)));
    B.br(bLoop);

    B.bb = bExit;
    B.add(f->newInst(::Op::Ret, IT_VOID, bExit));
    return true;
}

} // namespace

HLerpFn lookup_hlerp(bool srcHasA, bool inBounds) {
    const uint64_t key = (4ull << 48) | (uint64_t{srcHasA} << 1) | uint64_t{inBounds};
    return reinterpret_cast<HLerpFn>(gCache.get(key, "sw2d_hlerp", [=](IRModule& M, const Target& T) {
        return emit_hlerp_ir(M, T, srcHasA, inBounds);
    }));
}

VBlendFn lookup_vblend(CompOp op, bool dstHasA) {
    const uint64_t key = (5ull << 48) | (static_cast<uint64_t>(op) << 1) | uint64_t{dstHasA};
    return reinterpret_cast<VBlendFn>(gCache.get(key, "sw2d_vblend", [=](IRModule& M, const Target& T) {
        return emit_vblend_ir(M, T, op, dstHasA);
    }));
}

} // namespace gpu::sw2d::jit
