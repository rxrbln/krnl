// ARM Mali Midgard (JM v4/v5: T6xx / T7xx / T8xx) registers, GPU ID table, and LPAE MMU helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "drivers/mali-common/mmu.h"
#include "drivers/mali-common/regs.h"

namespace fb::midgard {

using namespace mali_common;

// Midgard Job Manager GPU_COMMAND & feature registers (Linux panfrost_regs.h)
constexpr uint32_t kJsPresent            = 0x001Cu;
constexpr uint32_t kThreadMaxThreads     = 0x00A0u;
constexpr uint32_t kThreadMaxWgSize      = 0x00A4u;
constexpr uint32_t kThreadMaxBarrier     = 0x00A8u;
constexpr uint32_t kThreadFeatures       = 0x00ACu;
constexpr uint32_t kTextureFeatures0     = 0x00B0u;
constexpr uint32_t kJsFeatures0          = 0x00C0u;
constexpr uint32_t kThreadTlsAlloc       = 0x0310u;

constexpr uint32_t kGpuCmdSoftReset      = 0x01u;
constexpr uint32_t kGpuCmdHardReset      = 0x02u;
constexpr uint32_t kGpuCmdCleanCaches    = 0x07u;
constexpr uint32_t kGpuCmdCleanInvCaches = 0x08u;

// Job slots (0x1800): JS0 = Fragment, JS1 = Vertex / Tiler, JS2 = Compute
constexpr uint32_t kJsBase               = 0x1800u;
constexpr uint32_t kJsStride             = 0x0080u;
constexpr uint32_t kJsHeadLo             = 0x0000u;
constexpr uint32_t kJsHeadHi             = 0x0004u;
constexpr uint32_t kJsTailLo             = 0x0008u;
constexpr uint32_t kJsTailHi             = 0x000Cu;
constexpr uint32_t kJsAffinityLo         = 0x0010u;
constexpr uint32_t kJsAffinityHi         = 0x0014u;
constexpr uint32_t kJsConfig             = 0x0018u;
constexpr uint32_t kJsCommand            = 0x0020u;
constexpr uint32_t kJsStatus             = 0x0024u;
constexpr uint32_t kJsHeadNextLo         = 0x0040u;
constexpr uint32_t kJsHeadNextHi         = 0x0044u;
constexpr uint32_t kJsAffinityNextLo     = 0x0050u;
constexpr uint32_t kJsAffinityNextHi     = 0x0054u;
constexpr uint32_t kJsConfigNext         = 0x0058u;
constexpr uint32_t kJsCommandNext        = 0x0060u;

constexpr uint32_t kJsSlotFragment       = 0u;
constexpr uint32_t kJsSlotVertexTiler    = 1u;
constexpr uint32_t kJsSlotCompute        = 2u;

constexpr uint32_t kJsCmdNop             = 0x00u;
constexpr uint32_t kJsCmdStart           = 0x01u;
constexpr uint32_t kJsCmdSoftStop        = 0x02u;
constexpr uint32_t kJsCmdHardStop        = 0x03u;

constexpr uint32_t kJsCfgAsMask             = 0xFu;
constexpr uint32_t kJsCfgStartFlushClean    = 1u << 8;
constexpr uint32_t kJsCfgStartFlushCleanInv = 3u << 8;
constexpr uint32_t kJsCfgEndFlushClean      = 1u << 12;
constexpr uint32_t kJsCfgEndFlushCleanInv   = 3u << 12;
constexpr uint32_t kJsCfgThreadPri(uint32_t p) { return (p & 0xFu) << 16; }

// Midgard LPAE MMU (ARM_MALI_LPAE, Linux io-pgtable-arm.c & panfrost_mmu.c)
// Level 0..2 descriptors are table pointers (bits[1:0] = 3), level 3 leaves are block/ATE (bits[1:0] = 1).
constexpr uint64_t kAsTranstabLpaeModeIdentity = 0x2ull;
constexpr uint64_t kAsTranstabLpaeModeTable    = 0x3ull;
constexpr uint64_t kAsTranstabLpaeReadInner    = 1ull << 2;
constexpr uint64_t kAsTranstabLpaeShareOuter   = 1ull << 4;

// Midgard LPAE AS_MEMATTR slots (8 bits per MAIR index):
//   Index 0 (NC/imp-def):  0x88 (implementation-defined caching policy)
//   Index 1 (cacheable):   0x8D (inner/outer write-back write-allocate)
//   Index 2 (device):      0x88
constexpr uint64_t kAsMemattrLpaeImpDef     = 0x88ull;
constexpr uint64_t kAsMemattrLpaeWriteAlloc = 0x8Dull;

constexpr uint64_t make_midgard_transtab(uint64_t root_bus, bool coherent_walk = false) {
    return (root_bus & kPteAddrMask) | kAsTranstabLpaeReadInner | kAsTranstabLpaeModeTable |
           (coherent_walk ? kAsTranstabLpaeShareOuter : 0ull);
}

constexpr uint64_t make_midgard_memattr() {
    return (kAsMemattrLpaeImpDef << 0) | (kAsMemattrLpaeWriteAlloc << 8) | (kAsMemattrLpaeImpDef << 16);
}

// Midgard LPAE leaf PTE attributes (combined with kPteBlock by PageTable in ARM_MALI_LPAE mode)
constexpr uint64_t kMidgardPteRw   = kPteHapRw | kPteShOuter | pte_attr_index(1) | kPteNoExec;
constexpr uint64_t kMidgardPteRo   = kPteHapRead | kPteShOuter | pte_attr_index(1) | kPteNoExec;
constexpr uint64_t kMidgardPteExec = kPteHapRead | kPteShOuter | pte_attr_index(1);
constexpr uint64_t kMidgardPteNc   = kPteHapRw | kPteShOuter | pte_attr_index(0) | kPteNoExec;

// Optional AArch64 Stage-1 MMU helpers (for GPUs/models advertising AArch64 MMU)
constexpr uint64_t make_aarch64_memattr() {
    return uint64_t(kMemattrWriteBack | memattr_alloc(true, true) | kMemattrShMidgardInner) |
           (uint64_t(kMemattrNonCached | memattr_alloc(false, false) | kMemattrShMidgardInner) << 8);
}

constexpr uint64_t make_aarch64_transcfg(uint32_t va_bits) {
    const uint32_t bits = (va_bits >= 32u && va_bits <= 48u) ? va_bits : 48u;
    return kTranscfgAarch64_4k | kTranscfgPtwMemattrWb | kTranscfgPtwReadAlloc |
           transcfg_ina_bits(55u - bits);
}

// Midgard GPU_ID product identifiers (GPU_ID[31:16], Mesa panfrost/model/pan_model.c)
constexpr uint16_t kProdMaliT600Alt = 0x6956u; // Early Mali-T60x
constexpr uint16_t kProdMaliT600    = 0x0600u;
constexpr uint16_t kProdMaliT620    = 0x0620u; // Mali-T620 / T628 (Exynos 5420/5422)
constexpr uint16_t kProdMaliT720    = 0x0720u; // Mali-T720 (no hierarchical tiler, v4 SFBD)
constexpr uint16_t kProdMaliT760    = 0x0750u; // Mali-T760 (RK3288, Exynos 5433/7420, v5 MFBD)
constexpr uint16_t kProdMaliT820    = 0x0820u; // Mali-T820 (Amlogic S912, v5 MFBD, no hier tiler)
constexpr uint16_t kProdMaliT830    = 0x0830u; // Mali-T830 (Exynos 7870, v5 MFBD, no hier tiler)
constexpr uint16_t kProdMaliT860    = 0x0860u; // Mali-T860 (RK3399, v5 MFBD)
constexpr uint16_t kProdMaliT880    = 0x0880u; // Mali-T880 (Exynos 8890, Kirin 950, v5 MFBD)

struct MidgardModelInfo {
    uint16_t prod_id = 0;
    uint8_t  arch = 0; // 4 = Midgard v4 (SFBD), 5 = Midgard v5 (MFBD)
    bool     has_mfbd = false;
    bool     has_hierarchical_tiling = true;
    uint32_t color_tib_bytes = 4096u;
    uint32_t z_tib_bytes = 4096u;
    const char* name = "unknown";
};

inline bool classify_midgard_gpu(uint32_t gpu_id, MidgardModelInfo& out) {
    out = MidgardModelInfo{};
    if (gpu_id == 0u || gpu_id == 0xFFFFFFFFu) return false;
    const uint16_t prod = static_cast<uint16_t>(gpu_id >> 16);
    out.prod_id = prod;
    switch (prod) {
    case kProdMaliT600Alt:
    case kProdMaliT600:
        out = {prod, 4u, false, true, 4096u, 4096u, "mali-t600"};
        return true;
    case kProdMaliT620:
        out = {prod, 4u, false, true, 4096u, 4096u, "mali-t628"};
        return true;
    case kProdMaliT720:
        out = {prod, 4u, false, false, 4096u, 4096u, "mali-t720"};
        return true;
    case kProdMaliT760:
        out = {prod, 5u, true, true, 8192u, 8192u, "mali-t760"};
        return true;
    case kProdMaliT820:
        out = {prod, 5u, true, false, 8192u, 8192u, "mali-t820"};
        return true;
    case kProdMaliT830:
        out = {prod, 5u, true, false, 8192u, 8192u, "mali-t830"};
        return true;
    case kProdMaliT860:
        out = {prod, 5u, true, true, 8192u, 8192u, "mali-t860"};
        return true;
    case kProdMaliT880:
        out = {prod, 5u, true, true, 8192u, 8192u, "mali-t880"};
        return true;
    default:
        return false;
    }
}

} // namespace fb::midgard
