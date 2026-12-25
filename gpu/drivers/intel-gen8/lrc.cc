// Intel Gen8 to Gen11 logical ring context from the PRM tables of each engine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "lrc.h"
#include "regs.h"

namespace fb::gen8 {

namespace {

// EXECLIST CONTEXT (Ring): context control, ring head, tail, start, control, batch and second level batch state
constexpr uint16_t kRing[] = {0x244, 0x034, 0x030, 0x038, 0x03c, 0x168, 0x140, 0x110, 0x11c, 0x114, 0x118};
// BB_PER_CTX_PTR, INDIRECT_CTX, INDIRECT_CTX_OFFSET: RCS from Gen8 on, BCS and VCS from Gen9 on; then CCID on the ICL RCS
constexpr uint16_t kIndirect[] = {0x1c0, 0x1c4, 0x1c8, 0x180};
// EXECLIST CONTEXT (PPGTT Base): CTX_TIMESTAMP, PDP3_UDW .. PDP0_LDW
constexpr uint16_t kPpgtt[] = {0x3a8, 0x28c, 0x288, 0x284, 0x280, 0x27c, 0x278, 0x274, 0x270};
constexpr uint32_t kRpwrClkState = 0x0c8;

constexpr uint32_t masked_en(uint32_t b) { return b << 16 | b; }

uint32_t lri(uint32_t n, uint32_t flags = reg::kMiLriForcePosted) { return reg::kMiLri | flags | (2 * n - 1); }

// One LRI at dword `at` with the registers of both lists
uint32_t put_lri(uint32_t* regs, uint32_t at, uint32_t base, const uint16_t* a, uint32_t na, const uint16_t* b, uint32_t nb) {
    regs[at++] = lri(na + nb);
    for (uint32_t i = 0; i < na + nb; ++i, at += 2) regs[at] = base + (i < na ? a[i] : b[i - na]), regs[at + 1] = 0;
    return at;
}

} // namespace

void ring_context(uint32_t* regs, const RingCtx& c) {
    for (uint32_t i = 0; i < kRingCtxDwords; ++i) regs[i] = reg::kMiNoop;
    const uint32_t extra = c.render ? (c.icl ? 4 : 3) : c.gen9 ? 3 : 0;
    put_lri(regs, 1, c.base, kRing, 11, kIndirect, extra);
    put_lri(regs, 0x21, c.base, kPpgtt, 9, nullptr, 0);
    if (c.render) { // the last cache line differs by engine
        regs[0x41] = lri(1, 0); // the tables give no Force Posted bit here
        regs[0x42] = c.base + kRpwrClkState;
    }
    regs[kCtxControl] = masked_en(1u << 0); // Render Context Restore Inhibit (vol 6 Execlist Structure)
    regs[kCtxStart] = static_cast<uint32_t>(c.ring);
    regs[kCtxCtl] = (c.ring_bytes - 4096) | 1; // buffer length in pages - 1, ring valid
    regs[kCtxPdp0Udw] = static_cast<uint32_t>(c.pml4 >> 32);
    regs[kCtxPdp0Ldw] = static_cast<uint32_t>(c.pml4);
}

} // namespace fb::gen8
