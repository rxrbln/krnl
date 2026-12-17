// Intel compute on the media pipeline, the parts Gen7.5 and Gen12 have in common: surfaces, thread payload and indirect counts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "render_state.h"

namespace fb::INTEL_NS {

inline constexpr uint32_t kCurbeAlign = 64; // bytes, of MEDIA_CURBE_LOAD data
inline constexpr uint32_t kMiPredicateSrc0 = 0x2400, kMiPredicateSrc1 = 0x2408, kCsGpr = 0x2600;
inline constexpr uint32_t kGpgpuDispatchDimX = 0x2500; // and Y, Z

struct ComputeThreads {
    uint32_t items = 0, n = 0; // invocations and threads of a workgroup
    uint32_t ids = 0;          // GRFs of local ids per thread
    uint32_t regs = 0;         // and of the whole payload
    bool init(const ComputeSetup& s) {
        const eu::Program& p = s.cs->prog;
        items = s.local_size[0] * s.local_size[1] * s.local_size[2], n = (items + p.simd - 1) / p.simd;
        ids = static_cast<uint32_t>(__builtin_popcount(p.local_ids)), regs = p.push_regs + ids * n;
        return items && n <= eu::kMaxCsThreads;
    }
    uint32_t last_mask(uint32_t simd) const { return (1u << (items % simd ? items % simd : simd)) - 1; } // of the last thread
};

// Binding table with all surfaces and samplers. The first state of the batch: the table has to lie in the first 64 KB.
// scratch: 16 bytes post-sync operations may write to. entries: least number of them in the table
template <class Hw> bool compute_surfaces(Batch& b, const ComputeSetup& s, StageState& st, uint32_t& scratch, uint32_t entries = 0) {
    const eu::Program& p = s.cs->prog;
    st.nbt = bt_entries(p, false, 0, s.stage.image_end);
    if (entries > st.nbt) st.nbt = entries;
    uint32_t* q = nullptr;
    st.bt = b.alloc((st.nbt ? st.nbt : 1) * 4, 32, &q);
    scratch = b.alloc(16, 16, &q);
    const uint32_t null_ss = b.alloc(Hw::kSurf, Hw::kSurf, &q);
    if (!q) return false;
    HwSurf none;
    none.type = kSurftypeNull;
    Hw::surf(q, none, false);
    return stage_surfaces<Hw>(b, nullptr, 0, s.stage, p, null_ss, st);
}

// Push constants of all threads, then the local invocation ids of each
template <class Copy>
bool compute_payload(Batch& b, const ComputeSetup& s, const ComputeThreads& t, uint32_t& out, bool& copied, Copy&& copy) {
    const eu::Program& p = s.cs->prog;
    uint32_t* q = nullptr;
    if (t.regs) out = b.alloc((t.regs * 32 + kCurbeAlign - 1) & ~(kCurbeAlign - 1), kCurbeAlign, &q);
    if (b.oom) return false;
    push_data(b, p, s.stage.cb, {reinterpret_cast<const uint8_t*>(s.stage.driver), 0, sizeof(s.stage.driver)}, out, copied, copy);
    if (s.indirect)
        for (uint32_t k = 0; k < p.push.size(); ++k)
            for (uint32_t c = 0; c < 3 && p.push[k].binding == eu::kDriverCb && !p.push[k].vec4; ++c)
                copy(b, out + 16 * k + 4 * c, s.indirect + 4 * c), copied = true;
    const uint32_t* size = s.local_size;
    uint32_t at = out / 4 + p.push_regs * 8;
    for (uint32_t i = 0; t.ids && i < t.n * p.simd; i += p.simd)
        for (uint32_t k = 0; k < 3; ++k) {
            if (!(p.local_ids >> k & 1)) continue;
            for (uint32_t l = 0; l < p.simd; ++l) {
                const uint32_t n = i + l, id = k == 0 ? n % size[0] : k == 1 ? n / size[0] % size[1] : n / (size[0] * size[1]);
                b.state[at + l / 2] |= (id & 0xffff) << 16 * (l & 1);
            }
            at += 8;
        }
    return !b.oom;
}

// Workgroup counts the GPU reads; the predicate is true when all of them are in range (pipe::kMaxGroups).
// load(b, reg, addr) and set(b, reg, value) write a register.
template <class MATH, class ALU, class REG, class PREDICATE, class Load, class Set>
void indirect_counts(Batch& b, uint64_t addr, Load&& load, Set&& set) {
    static_assert(P::kMaxGroups == 0xffff);
    for (uint32_t k = 0; k < 3; ++k) load(b, kGpgpuDispatchDimX + 4 * k, addr + 4 * k), load(b, kCsGpr + 8 * k, addr + 4 * k);
    for (uint32_t k = 0; k < 4; ++k) set(b, kCsGpr + 8 * k + 4, 0);
    set(b, kCsGpr + 8 * 3, ~P::kMaxGroups);
    struct {
        uint32_t op, a, b;
    } const steps[] = {
        {ALU::MI_ALU_LOAD, ALU::MI_ALU_SRCA, ALU::MI_ALU_REG0}, {ALU::MI_ALU_LOAD, ALU::MI_ALU_SRCB, ALU::MI_ALU_REG1},
        {ALU::MI_ALU_OR, 0, 0},                                 {ALU::MI_ALU_STORE, ALU::MI_ALU_REG0, ALU::MI_ALU_ACCU},
        {ALU::MI_ALU_LOAD, ALU::MI_ALU_SRCA, ALU::MI_ALU_REG0}, {ALU::MI_ALU_LOAD, ALU::MI_ALU_SRCB, ALU::MI_ALU_REG2},
        {ALU::MI_ALU_OR, 0, 0},                                 {ALU::MI_ALU_STORE, ALU::MI_ALU_REG0, ALU::MI_ALU_ACCU},
        {ALU::MI_ALU_LOAD, ALU::MI_ALU_SRCA, ALU::MI_ALU_REG0}, {ALU::MI_ALU_LOAD, ALU::MI_ALU_SRCB, ALU::MI_ALU_REG3},
        {ALU::MI_ALU_AND, 0, 0},                                {ALU::MI_ALU_STORE, ALU::MI_ALU_REG0, ALU::MI_ALU_ACCU},
    };
    constexpr uint32_t kMath = sizeof(steps) / sizeof(steps[0]);
    MATH m;
    m.DWordLength = 1 + kMath - MATH::kBias;
    put_cmd(b, m);
    uint32_t* p = b.dw(kMath);
    for (uint32_t k = 0; p && k < kMath; ++k) {
        ALU i;
        i.ALUOpcode = steps[k].op, i.Operand1 = steps[k].a, i.Operand2 = steps[k].b;
        i.pack(p + k);
    }
    for (uint32_t k = 0; k < 8; k += 4) {
        REG r;
        r.SourceRegisterAddress = kCsGpr + k, r.DestinationRegisterAddress = kMiPredicateSrc0 + k;
        put_cmd(b, r);
        set(b, kMiPredicateSrc1 + k, 0);
    }
    PREDICATE c;
    c.LoadOperation = PREDICATE::LOAD_LOAD, c.CombineOperation = PREDICATE::COMBINE_SET;
    c.CompareOperation = PREDICATE::COMPARE_SRCS_EQUAL;
    put_cmd(b, c);
}

// Dimensions, last execution mask and channels
template <class WALKER> WALKER compute_walker(const ComputeSetup& s, const ComputeThreads& t) {
    const eu::Program& p = s.cs->prog;
    WALKER w;
    if (s.indirect) w.IndirectParameterEnable = w.PredicateEnable = true;
    else w.ThreadGroupIDXDimension = s.groups[0], w.ThreadGroupIDYDimension = s.groups[1], w.ThreadGroupIDZDimension = s.groups[2];
    w.SIMDSize = p.simd == 16 ? WALKER::SIMD16 : WALKER::SIMD8;
    w.ThreadWidthCounterMaximum = t.n - 1;
    w.RightExecutionMask = t.last_mask(p.simd), w.BottomExecutionMask = ~0u;
    return w;
}

} // namespace fb::INTEL_NS
