// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#if defined(__x86_64__) && defined(__SSE2__) && defined(GPU_HAVE_RIVR_JIT) && GPU_HAVE_RIVR_JIT
#define TNL_RIVR_MVP 1
#include "codegen/jit.h"
#include "codegen/target.h"
#include "comp/compile.h"
#include "comp/ir.h"

namespace fb::tnl::mvp_jit {

// Process four consecutive xyz vertices per call. Only stride is specialized;
// projection and modelview matrices can change without recompilation.
using Kernel = void (*)(const float*, const void*, float*);
struct Program {
    JitImage image;
    Obj object;
    Kernel kernel = nullptr;
    unsigned stride = 0;
};

inline Kernel compile(Program& p) {
    const char* name = hostTarget();
    auto* target = name ? targetByName(name) : nullptr;
    if (!target || !(target->features & FT_VEC) || target->vec.partial || target->vec.width(IT_VF32) != 16)
        return nullptr;
    IRModule m;
    m.wordBits = target->wordBits();
    m.cc = target->cc;
    IRFunc* f = m.A.make<IRFunc>();
    f->name = strtab.intern("tnl_mvp4");
    f->index = m.funcs.n;
    f->retTy = IT_VOID;
    f->retVal = false;
    f->exported = true;
    for (unsigned i = 0; i < 3; ++i) f->paramTy.push(IT_W);
    f->nparams = 3;
    m.funcs.push(f);
    Block* bb = f->newBlock();
    auto add = [&](::Inst* i) { bb->insts.push(i); return i; };
    auto op = [&](::Op code, u8 ty, ::Inst* a, ::Inst* b = nullptr, ::Inst* c = nullptr) {
        return add(f->newInst(code, ty, bb, IRFunc::zeroLoc, a, b, c));
    };
    auto at = [&](::Inst* addr, unsigned off) {
        return off ? op(::Op::Add, IT_W, addr, add(f->newConst(off, IT_W, bb))) : addr;
    };
    ::Inst* args[3];
    for (unsigned i = 0; i < 3; ++i) {
        args[i] = add(f->newInst(::Op::Arg, IT_W, bb));
        args[i]->imm = i;
    }
    auto* lanes = add(f->newConst(4, IT_W, bb));
    ::Inst* cols[4];
    for (unsigned i = 0; i < 4; ++i) {
        cols[i] = op(::Op::VLoad, IT_VF32, at(args[0], 16 * i), lanes);
        cols[i]->size = 4;
    }
    for (unsigned i = 0; i < 4; ++i) {
        ::Inst* acc = nullptr;
        for (unsigned j = 0; j < 3; ++j) {
            auto* input = op(::Op::Load, IT_F32, at(args[1], i * p.stride + 4 * j));
            input->size = 4;
            auto* mul = op(::Op::FMul, IT_VF32, cols[j], op(::Op::VSplat, IT_VF32, input));
            acc = acc ? op(::Op::FAdd, IT_VF32, acc, mul) : mul;
        }
        auto* result = op(::Op::FAdd, IT_VF32, acc, cols[3]);
        op(::Op::VStore, IT_VOID, at(args[2], 16 * i), result, lanes)->size = 4;
    }
    add(f->newInst(::Op::Ret, IT_VOID, bb));
    CompileOptions opt;
    opt.optLevel = 2;
    StrBuf err;
    if (!jitCompileIR(m, *target, opt, p.image, p.object, &err)) return nullptr;
    return reinterpret_cast<Kernel>(p.image.lookup(p.object, "tnl_mvp4"));
}

// Accessed only by the service thread that owns the fixed-function Engine.
// Bound both successful and failed compilations across arbitrary clients.
inline Kernel lookup(unsigned stride) {
    static Program cache[8];
    if (stride < 12 || stride > 256) return nullptr;
    for (auto& p : cache) {
        if (!p.stride) {
            p.stride = stride;
            p.kernel = compile(p);
        }
        if (p.stride == stride) return p.kernel;
    }
    return nullptr;
}

} // namespace fb::tnl::mvp_jit
#endif
