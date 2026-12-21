// Full four-lane vector memory operations in the software GPU.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "comp/ir.h"

namespace gpu {

// VLen sets up a predicate on partial-vector targets. Fixed-width targets
// expect a constant lane count; VLen would request masked loads and stores.
template<class Builder>
inline ::Inst* jit_vlen4(Builder& b, bool partial) {
    auto* lanes = b.add(b.f->newConst(4, IT_W, b.bb));
    if (!partial) return lanes;
    auto* vl = b.f->newInst(::Op::VLen, IT_W, b.bb, IRFunc::zeroLoc, lanes);
    vl->imm = 4;
    return b.add(vl);
}

} // namespace gpu
