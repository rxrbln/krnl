// ARM Mali-G31 (Bifrost JM v7) internal device state and DMA layout
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/mali-bifrost/bifrost_regs.h"
#include "drivers/mali-bifrost/bifrost_isa.h"
#include "drivers/mali-common/mmu.h"
#include "drivers/mali-common/power.h"
#include "abi/drm.h"
#include "abi/endian.h"
#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/common/raster.h"
#include "drivers/fb_drv.h"

namespace fb::bifrost {

inline void dma_barrier() {
#if defined(__aarch64__)
    asm volatile("dsb osh" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

// Leaf attributes of GPU mappings (AS0): normal WB memory in MEMATTR slot 0, inner shareable, read-write.
constexpr uint64_t kPteRw = kPteAccess | kPteShInner | kPteUnpriv | pte_attr_index(0);

// Primary DMA pool (256 KiB, contiguous):
//   0x00000..0x06FFF: initial page table pages
//   0x07000..0x07EFF: job & state descriptors (WriteValue, Tiler, Fragment, MFBD, ZS, RTD, TilerCtx, RSD, Blend, ...)
//   0x07F00..0x07FFF: scratch (verify_jm) + 64B MSAA sample positions table
//   0x08000..0x0FFFF: fragment shader binary + push uniforms
//   0x10000..0x1FFFF: polygon list buffer (64 KiB)
//   0x20000..0x3FFFF: tiler heap (128 KiB)
constexpr uint32_t kDmaPoolBytes   = 256u * 1024u;
constexpr uint32_t kOffJobs        = 0x07000u;
constexpr uint32_t kOffFragJob     = 0x07000u;
constexpr uint32_t kOffVertJob     = 0x07040u; // 192B VertexJob (0x7040..0x70FF)
constexpr uint32_t kOffMfbd        = 0x07100u; // 128B MFBD (0x7100..0x717F)
constexpr uint32_t kOffZsOrRt0     = 0x07180u; // 64B ZS CRC ext (if depth) or RT0
constexpr uint32_t kOffRt0WithZs   = 0x071C0u; // 64B RT0 (when ZS CRC ext is present)
constexpr uint32_t kOffTilerJob    = 0x07200u; // 256B TilerJob (0x7200..0x72FF)
constexpr uint32_t kOffTilerHeap   = 0x07300u; // 64B TilerHeapDesc
constexpr uint32_t kOffCompJob     = 0x07340u; // 192B ComputeJob (0x7340..0x73FF)
constexpr uint32_t kOffTilerCtx    = 0x07400u; // 192B TilerContextDesc (0x7400..0x74BF)
constexpr uint32_t kOffVertRsd     = 0x074C0u; // 64B Vertex / Compute RSD (0x74C0..0x74FF)
constexpr uint32_t kOffRsd         = 0x07500u; // 64B Fragment RSD + 16B BlendDesc immediately after (0x7540)
constexpr uint32_t kOffBlend       = 0x07540u;
constexpr uint32_t kOffViewport    = 0x07580u; // 32B ViewportDesc
constexpr uint32_t kOffVarBufs     = 0x07600u; // up to 8 * 16B AttributeBufferDesc (128B)
constexpr uint32_t kOffVars        = 0x07680u; // up to 8 * 8B AttributeDesc (64B)
constexpr uint32_t kOffTextures    = 0x07700u; // up to 8 * 32B TextureDesc (256B)
constexpr uint32_t kOffSamplers    = 0x07800u; // up to 8 * 32B SamplerDesc (256B)
constexpr uint32_t kOffSurfaces    = 0x07900u; // up to 8 * 16B SurfaceWithStrideDesc (128B)
constexpr uint32_t kOffAttrBufs    = 0x07A00u; // up to 16 * 16B Vertex AttributeBufferDesc (256B)
constexpr uint32_t kOffAttrs       = 0x07B00u; // up to 16 * 8B Vertex AttributeDesc (128B)
constexpr uint32_t kOffScratch     = 0x07F00u; // 64B scratch for verify_jm
constexpr uint32_t kOffSampleLocs  = 0x07F40u; // 64B sample locations
constexpr uint32_t kOffShaderBin     = 0x08000u; // 16 KiB FS / CS shader binary
constexpr uint32_t kOffVertShaderBin = 0x0C000u; // 12 KiB VS shader binary
constexpr uint32_t kOffPushUniform     = 0x0F000u; // 2 KiB FS / CS push uniforms
constexpr uint32_t kOffVertPushUniform = 0x0F800u; // 2 KiB VS push uniforms
constexpr uint32_t kOffPolyList    = 0x10000u; // 64 KiB polygon list
constexpr uint32_t kPolyListBytes  = 0x10000u;
constexpr uint32_t kOffTilerHeapBuf = 0x20000u; // 128 KiB tiler heap
constexpr uint32_t kTilerHeapBytes  = 0x20000u;

// Secondary 3D render staging pool (1 MiB, allocated on first 3D draw and mapped into AS0):
//   0x00000..0x3FFFF: 256 KiB linear color tile window (up to 256x256x4)
//   0x40000..0x7FFFF: 256 KiB linear depth tile window (up to 256x256x4)
//   0x80000..0xBFFFF: 256 KiB vertex position + varying buffers (up to 3060 vertices * 5 vec4s)
//   0xC0000..0xFFFFF: 256 KiB texture staging buffer
constexpr uint32_t kStagingPoolBytes = 1024u * 1024u;
constexpr uint32_t kStageColorOff    = 0x00000u;
constexpr uint32_t kStageDepthOff    = 0x40000u;
constexpr uint32_t kStageVertOff     = 0x80000u;
constexpr uint32_t kStageTexOff      = 0xC0000u;
constexpr uint32_t kStageTexBytes    = 0x40000u;
constexpr uint32_t kRenderWindow     = 256u;
constexpr uint32_t kMaxBatchVerts    = 3060u;

inline bool dma_alloc_pool(abi::IoRing& ring, uint32_t bytes, uint64_t& pa, uint8_t*& va) {
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, bytes, 0, 151);
    uint64_t v = 0;
    pa = 0;
    sqe.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    sqe.aux[1] = reinterpret_cast<uintptr_t>(&v);
    if (usr::ring_call(ring, sqe) != 0 || !pa || !v) return false;
    va = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(v));
    return true;
}

struct MaliBifrost {
    abi::IoRing* ring = nullptr;
    Mmio mmio{};
    uint8_t* dma_va = nullptr;
    uint64_t dma_pa = 0;
    uint8_t* stage_va = nullptr;
    uint64_t stage_pa = 0;
    uint32_t gpu_id = 0;
    uint32_t mmu_features = 0;
    uint32_t va_bits = 48;
    uint32_t shader_mask = 0;
    uint32_t shader_cores = 0;
    uint32_t l2_bytes = 0;
    uint64_t jobs_submitted = 0;
    uint64_t clears_done = 0;
    uint64_t draws_done = 0;
    uint64_t pipe_draws_done = 0;
    uint64_t dispatches_done = 0;
    uint32_t fb_mapped_pages = 0;
    uint64_t fb_pa = 0;
    uint64_t fb_bytes = 0;
    uint8_t* fb_cpu = nullptr;
    uint32_t table_next = 0;
    bool ready = false;

    struct SysMap {
        uint64_t off = 0;
        uint64_t pa = 0;
        uint64_t size = 0;
        uint8_t* cpu = nullptr;
        bool in_use = false;
    };
    static constexpr uint32_t kMaxSysMaps = 64u;
    SysMap sys_maps[kMaxSysMaps]{};
    uint64_t sys_next_off = 0;

    bool resolve_gpu_va(uint64_t off, uint64_t bytes, uint64_t& va_out) const {
        if (fb_pa && fb_bytes && off <= fb_bytes && bytes <= fb_bytes - off) {
            va_out = fb_pa + off;
            return true;
        }
        for (uint32_t i = 0; i < kMaxSysMaps; ++i) {
            const SysMap& m = sys_maps[i];
            if (m.in_use && off >= m.off && off - m.off <= m.size && bytes <= m.size - (off - m.off)) {
                va_out = m.pa + (off - m.off);
                return true;
            }
        }
        return false;
    }

    uint8_t* resolve_cpu(uint64_t off, uint64_t bytes) const {
        if (fb_cpu && fb_bytes && off <= fb_bytes && bytes <= fb_bytes - off) {
            return fb_cpu + off;
        }
        for (uint32_t i = 0; i < kMaxSysMaps; ++i) {
            const SysMap& m = sys_maps[i];
            if (m.in_use && off >= m.off && off - m.off <= m.size && bytes <= m.size - (off - m.off)) {
                return m.cpu + (off - m.off);
            }
        }
        return nullptr;
    }

    bool sys_take(PageTable& pt, uint64_t bytes, uint64_t& off, uint8_t*& cpu, uint64_t& alloc_sz) {
        if (!ready || !ring || !bytes) return false;
        const uint64_t sz = (bytes + 4095u) & ~4095ULL;
        if (sz > uint64_t(abi::kDmaAllocMaxPages) * 4096u) return false;
        uint32_t slot = kMaxSysMaps;
        for (uint32_t i = 0; i < kMaxSysMaps; ++i) {
            if (!sys_maps[i].in_use) { slot = i; break; }
        }
        if (slot == kMaxSysMaps) return false;
        uint64_t pa = 0;
        uint8_t* va = nullptr;
        if (!dma_alloc_pool(*ring, static_cast<uint32_t>(sz), pa, va)) return false;
        if (!pt.map(pa, pa, sz, kPteRw)) return false;
        dma_barrier();
        mmio.wr64(as_reg(0, kAsLockaddrLo), lock_region(pa, sz));
        as_command(mmio, 0, kAsCmdLock, 10000u);
        as_command(mmio, 0, kAsCmdFlushMem, 10000u);
        if (!sys_next_off) sys_next_off = ((fb_bytes + 4095u) & ~4095ULL) + 4096u;
        const uint64_t o = sys_next_off;
        sys_next_off += sz + 4096u;
        sys_maps[slot] = {o, pa, sz, va, true};
        off = o;
        cpu = va;
        alloc_sz = sz;
        return true;
    }

    uint64_t sys_give(uint64_t off) {
        for (uint32_t i = 0; i < kMaxSysMaps; ++i) {
            if (sys_maps[i].in_use && sys_maps[i].off == off) {
                const uint64_t sz = sys_maps[i].size;
                sys_maps[i] = {};
                return sz;
            }
        }
        return 0;
    }

    uint32_t rd32(uint32_t off) const { return mmio.rd(off); }
    void wr32(uint32_t off, uint32_t val) const { mmio.wr(off, val); }

    void yield_brief() const {
        if (ring) (void)usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 150));
    }

    bool soft_reset() const {
        wr32(kGpuIrqClear, 0xFFFFFFFFu);
        wr32(kGpuIrqMask, 0u);
        wr32(kJobIrqClear, 0xFFFFFFFFu);
        wr32(kJobIrqMask, 0u);
        wr32(kMmuIrqClear, 0xFFFFFFFFu);
        wr32(kMmuIrqMask, 0u);

        wr32(kGpuCommand, kGpuCmdSoftReset);
        return wait_gpu_irq(mmio, kGpuIrqResetCompleted, 20000u, [this] { yield_brief(); });
    }

    bool power_on_cores() {
        const auto yield = [this] { yield_brief(); };
        if (!power_on(mmio, kL2Domain, 20000u, yield)) return false;
        if (!power_on(mmio, kTilerDomain, 20000u, yield)) return false;
        if (!power_on(mmio, kShaderDomain, 20000u, yield)) return false;
        wr32(kGpuIrqClear, kGpuIrqPowerChanged);
        shader_mask = rd32(kShaderPresentLo);
        shader_cores = 0;
        for (uint32_t m = shader_mask; m; m >>= 1) shader_cores += (m & 1u);
        const uint32_t l2_feat = rd32(kL2Features);
        const uint32_t log2_size = (l2_feat >> 16) & 0xFFu;
        l2_bytes = (log2_size >= 10u && log2_size <= 24u) ? (1u << log2_size) : 0u;
        mmu_features = rd32(kMmuFeatures);
        const uint32_t raw_va = mmu_va_bits(mmu_features);
        va_bits = (raw_va >= 32u && raw_va <= 48u) ? raw_va : 48u;
        return shader_mask != 0;
    }

    // Table pages come from the start of the pool, then from DMA pages of their own.
    static bool table_page(void* ctx, TablePage& out) {
        auto& g = *static_cast<MaliBifrost*>(ctx);
        uint8_t* va = nullptr;
        uint64_t pa = 0;
        if (g.table_next + 4096u <= kOffJobs) {
            va = g.dma_va + g.table_next;
            pa = g.dma_pa + g.table_next;
            g.table_next += 4096u;
        } else if (!dma_alloc_pool(*g.ring, 4096u, pa, va)) {
            return false;
        }
        for (uint32_t i = 0; i < 4096u; ++i) va[i] = 0;
        out = {reinterpret_cast<uint64_t*>(va), pa};
        return true;
    }

    // Map the DMA pool and display at GPU VA = PA in AS0 using valid AArch64 MAIR & TRANSCFG.
    bool init_mmu_as0(PageTable& pt, uint64_t display_fb_pa, size_t display_fb_bytes) {
        if (!dma_va || !dma_pa) return false;
        for (uint32_t i = 0; i < kOffJobs; ++i) dma_va[i] = 0;
        table_next = 0;
        if (!pt.init(table_page, nullptr, this)) return false;
        if (!pt.map(dma_pa, dma_pa, kDmaPoolBytes, kPteRw)) return false;
        if (display_fb_pa && display_fb_bytes) {
            const uint32_t fb_pages = static_cast<uint32_t>((display_fb_bytes + 4095u) / 4096u);
            fb_pa = display_fb_pa;
            fb_mapped_pages = fb_pages;
            const uint64_t base = display_fb_pa & ~0xFFFULL;
            if (!pt.map(base, base, uint64_t(fb_pages) * 4096u, kPteRw)) return false;
        }

        // Initialize 1x MSAA sample positions buffer (0x88 = pixel center (0.5, 0.5))
        for (uint32_t i = 0; i < 64u; ++i) dma_va[kOffSampleLocs + i] = 0x88u;

        dma_barrier();

        // Fixed AArch64 MAIR (slot 0 = WB RW-alloc inner-shareable 0x8F, slot 1 = NC 0x4C)
        // and TRANSCFG (AArch64 4K | PTW WB | PTW RA | INA_BITS(55 - va_bits)).
        as_setup(mmio, 0, pt.root_bus(), make_as_memattr(), make_as_transcfg(va_bits));
        as_command(mmio, 0, kAsCmdUpdate, 10000u);
        as_command(mmio, 0, kAsCmdFlushMem, 10000u);
        return rd32(kAsBase + kAsFaultStatus) == 0u;
    }

    bool ensure_staging_pool(PageTable& pt) {
        if (stage_va && stage_pa) return true;
        if (!ring || !dma_alloc_pool(*ring, kStagingPoolBytes, stage_pa, stage_va)) return false;
        if (!pt.map(stage_pa, stage_pa, kStagingPoolBytes, kPteRw)) return false;
        dma_barrier();
        mmio.wr64(as_reg(0, kAsLockaddrLo), lock_region(stage_pa, kStagingPoolBytes));
        as_command(mmio, 0, kAsCmdLock, 10000u);
        as_command(mmio, 0, kAsCmdFlushMem, 10000u);
        return rd32(kAsBase + kAsFaultStatus) == 0u;
    }

    bool submit_job_sync(uint32_t slot, uint64_t job_va) {
        if (slot > 2u || !job_va) return false;
        const uint32_t js = kJsBase + slot * kJsStride;
        const uint32_t done_bit = 1u << slot;
        const uint32_t fail_bit = 1u << (slot + 16u);

        wr32(kJobIrqClear, done_bit | fail_bit);
        dma_barrier();

        wr32(js + kJsHeadNextLo, static_cast<uint32_t>(job_va & 0xFFFFFFFFULL));
        wr32(js + kJsHeadNextHi, static_cast<uint32_t>(job_va >> 32));
        wr32(js + kJsAffinityNextLo, shader_mask ? shader_mask : 1u);
        wr32(js + kJsAffinityNextHi, 0u);
        wr32(js + kJsConfigNext, kJsCfgStartFlushCleanInv | kJsCfgEndFlushCleanInv | kJsCfgThreadPri(8u));
        wr32(js + kJsCommandNext, kJsCmdStart);

        for (uint32_t i = 0; i < 40000u; ++i) {
            const uint32_t irq = rd32(kJobIrqRawstat);
            if ((irq & fail_bit) != 0) {
                wr32(kJobIrqClear, fail_bit);
                return false;
            }
            if ((irq & done_bit) != 0) {
                wr32(kJobIrqClear, done_bit);
                ++jobs_submitted;
                return true;
            }
            if ((i & 255u) == 255u) yield_brief();
        }
        return false;
    }

    // Verify live Bifrost JM + MMU execution using a WRITE_VALUE(ZERO) job on JS1.
    bool verify_jm() {
        auto* scratch = reinterpret_cast<volatile uint64_t*>(dma_va + kOffScratch);
        *scratch = 0xDEADBEEFCAFEBABEULL;

        auto* job = reinterpret_cast<WriteValueJob*>(dma_va + kOffJobs);
        pack_write_value_job(*job, 1u, dma_pa + kOffScratch, kWriteValueZero);

        if (!submit_job_sync(1u, dma_pa + kOffJobs)) return false;
        dma_barrier();
        return *scratch == 0ULL;
    }

    void flush_caches() const {
        wr32(kGpuIrqClear, kGpuIrqCleanCachesDone);
        wr32(kGpuCommand, kGpuCmdCleanInvCaches);
        (void)wait_gpu_irq(mmio, kGpuIrqCleanCachesDone, 10000u, [] {});
    }
};

extern MaliBifrost g_gpu;
extern PageTable g_tables;

void attach_render_hooks(FbDev& display);

} // namespace fb::bifrost
