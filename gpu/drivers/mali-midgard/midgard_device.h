// ARM Mali Midgard (JM v4/v5) core device, AS0 LPAE MMU, BO allocator, and JM submission
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/drm.h"
#include "abi/endian.h"
#include "abi/platform.h"
#include "common/klog.h"
#include "common/ring_client.h"
#include "core/util/range_heap.h"
#include "drivers/fb_drv.h"
#include "drivers/mali-common/mmu.h"
#include "drivers/mali-common/power.h"
#include "drivers/mali-midgard/midgard_desc.h"
#include "drivers/mali-midgard/midgard_regs.h"

namespace fb::midgard {

inline void dma_barrier() {
#if defined(__aarch64__)
    asm volatile("dsb osh" ::: "memory");
#elif defined(__arm__)
    uint32_t zero = 0;
    asm volatile("mcr p15, 0, %0, c7, c10, 4" :: "r"(zero) : "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

constexpr uint32_t kPageSize         = 4096u;
constexpr uint32_t kMaxDmaChunkBytes = abi::kDmaAllocMaxPages * kPageSize;
constexpr uint64_t kGpuVaPoolBase    = 0x10000000ull; // Driver BOs: 256 MiB .. 4 GiB
constexpr uint64_t kGpuVaPoolSize    = 0xF0000000ull;
constexpr uint64_t kPipeVaBase       = 1ull << 32;    // gpu-srv VRAM + sys offsets at 4 GiB
constexpr uint64_t kPipeSysReach     = 256ull << 20;

// Map flags for MidgardBo allocation
constexpr uint32_t kBoMapRw       = 0u;
constexpr uint32_t kBoMapRo       = 1u << 0;
constexpr uint32_t kBoMapExec     = 1u << 1;
constexpr uint32_t kBoMapUncached = 1u << 2;

struct MidgardBo {
    uint64_t va = 0;
    uint64_t pa = 0;
    uint8_t* cpu = nullptr;
    uint64_t bytes = 0;
    bool     va_owned = false;

    bool valid() const { return va != 0 && cpu != nullptr && bytes != 0; }
    uint8_t* at(uint64_t off, uint64_t len) const {
        if (!cpu || off > bytes || len > bytes - off) return nullptr;
        return cpu + off;
    }
};

struct MidgardDevice {
    abi::IoRing* ring = nullptr;
    Mmio mmio{};
    MidgardModelInfo model{};
    PageTable pt;
    gpu::RangeHeap va_heap;

    uint32_t gpu_id = 0;
    uint32_t l2_features = 0;
    uint32_t tiler_features = 0;
    uint32_t mem_features = 0;
    uint32_t mmu_features = 0;
    uint32_t js_present = 0;
    uint32_t max_threads = 256u;
    uint32_t max_wg_size = 256u;
    uint32_t va_bits = 48u;
    uint32_t pa_bits = 40u;
    uint32_t shader_mask = 0;
    uint32_t shader_cores = 0;
    uint32_t l2_bytes = 0;
    uint64_t jobs_submitted = 0;
    uint32_t last_fault_status = 0;
    uint64_t last_fault_addr = 0;
    const char* error = nullptr;
    bool ready = false;

    uint32_t rd32(uint32_t off) const { return mmio.rd(off); }
    void wr32(uint32_t off, uint32_t val) const { mmio.wr(off, val); }

    void yield_brief() const {
        if (ring) (void)usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 160));
    }

    bool dma_alloc(uint32_t bytes, uint32_t flags, uint64_t& pa, uint8_t*& cpu) const {
        if (!ring || !bytes || bytes > kMaxDmaChunkBytes) return false;
        abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, bytes, flags, 161);
        uint64_t va = 0;
        pa = 0;
        sqe.aux[0] = reinterpret_cast<uintptr_t>(&pa);
        sqe.aux[1] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(*ring, sqe) != 0 || !pa || !va) return false;
        cpu = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
        return true;
    }

    void dma_free(uint8_t* cpu, uint64_t bytes) const {
        if (!ring || !cpu || !bytes) return;
        (void)usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(cpu),
                                                  static_cast<uint32_t>(bytes), 0, 162));
    }

    static bool alloc_table_page(void* ctx, TablePage& out) {
        auto& d = *static_cast<MidgardDevice*>(ctx);
        uint64_t pa = 0;
        uint8_t* cpu = nullptr;
        if (!d.dma_alloc(kPageSize, abi::kDmaUncached, pa, cpu)) return false;
        __builtin_memset(cpu, 0, kPageSize);
        out = {reinterpret_cast<uint64_t*>(cpu), pa};
        return true;
    }

    static void release_table_page(void* ctx, const TablePage& page) {
        auto& d = *static_cast<MidgardDevice*>(ctx);
        d.dma_free(reinterpret_cast<uint8_t*>(page.cpu), kPageSize);
    }

    bool probe() {
        gpu_id = rd32(kGpuId);
        if (!classify_midgard_gpu(gpu_id, model)) {
            error = "unsupported or non-Midgard GPU_ID";
            return false;
        }
        l2_features = rd32(kL2Features);
        tiler_features = rd32(kTilerFeatures);
        mem_features = rd32(kMemFeatures);
        mmu_features = rd32(kMmuFeatures);
        js_present = rd32(kJsPresent);
        const uint32_t mt = rd32(kThreadMaxThreads);
        const uint32_t mw = rd32(kThreadMaxWgSize);
        max_threads = mt ? mt : 256u;
        max_wg_size = mw ? mw : 256u;
        const uint32_t raw_va = mmu_va_bits(mmu_features);
        const uint32_t raw_pa = mmu_pa_bits(mmu_features);
        va_bits = (raw_va >= 32u && raw_va <= 48u) ? raw_va : 48u;
        pa_bits = (raw_pa >= 32u && raw_pa <= 40u) ? raw_pa : 40u;
        const uint32_t log2_l2 = (l2_features >> 16) & 0xFFu;
        l2_bytes = (log2_l2 >= 10u && log2_l2 <= 24u) ? (1u << log2_l2) : 0u;
        return true;
    }

    bool soft_reset() {
        wr32(kGpuIrqClear, 0xFFFFFFFFu);
        wr32(kGpuIrqMask, 0u);
        wr32(kJobIrqClear, 0xFFFFFFFFu);
        wr32(kJobIrqMask, 0u);
        wr32(kMmuIrqClear, 0xFFFFFFFFu);
        wr32(kMmuIrqMask, 0u);

        wr32(kGpuCommand, kGpuCmdSoftReset);
        if (!wait_gpu_irq(mmio, kGpuIrqResetCompleted, 20000u, [this] { yield_brief(); })) {
            error = "soft reset timeout";
            return false;
        }
        return true;
    }

    bool power_on_cores() {
        const auto yield = [this] { yield_brief(); };
        if (!power_on(mmio, kL2Domain, 20000u, yield)) { error = "L2 power-on timeout"; return false; }
        if (!power_on(mmio, kTilerDomain, 20000u, yield)) { error = "tiler power-on timeout"; return false; }
        if (!power_on(mmio, kShaderDomain, 20000u, yield)) { error = "shader power-on timeout"; return false; }
        wr32(kGpuIrqClear, kGpuIrqPowerChanged);
        shader_mask = rd32(kShaderPresentLo);
        shader_cores = 0u;
        for (uint32_t m = shader_mask; m; m >>= 1) shader_cores += (m & 1u);
        if (!shader_mask) {
            error = "no shader cores present";
            return false;
        }
        return true;
    }

    bool init_mmu_as0() {
        // Midgard uses ARM_MALI_LPAE: 4-level 48-bit table with level-3 leaf type = kPteBlock (1)
        if (!pt.init(alloc_table_page, release_table_page, this, kPteBlock)) {
            error = "init Midgard LPAE page table failed";
            return false;
        }
        if (!va_heap.init(kGpuVaPoolBase, kGpuVaPoolSize)) {
            pt.destroy();
            error = "init GPU VA heap failed";
            return false;
        }
        dma_barrier();
        // AS0: AS_TRANSTAB = pgd | READ_INNER | ADRMODE_TABLE, AS_MEMATTR = Midgard LPAE slots, AS_TRANSCFG = 0 (legacy)
        as_setup(mmio, 0u, make_midgard_transtab(pt.root_bus(), false), make_midgard_memattr(), 0ull);
        if (!as_command(mmio, 0u, kAsCmdUpdate, 10000u)) {
            error = "AS0 UPDATE timeout";
            return false;
        }
        if (!as_command(mmio, 0u, kAsCmdFlushMem, 10000u)) {
            error = "AS0 FLUSH_MEM timeout";
            return false;
        }
        return rd32(as_reg(0u, kAsFaultStatus)) == 0u;
    }

    void mmu_flush_range(uint64_t va, uint64_t bytes) {
        if (!bytes) return;
        dma_barrier();
        mmio.wr64(as_reg(0u, kAsLockaddrLo), lock_region(va, bytes));
        (void)as_command(mmio, 0u, kAsCmdLock, 10000u);
        (void)as_command(mmio, 0u, kAsCmdFlushMem, 10000u);
    }

    static uint64_t pte_attrs_for(uint32_t map_flags) {
        if (map_flags & kBoMapExec) return kMidgardPteExec;
        if (map_flags & kBoMapUncached) return kMidgardPteNc;
        if (map_flags & kBoMapRo) return kMidgardPteRo;
        return kMidgardPteRw;
    }

    bool map_pages(uint64_t va, const uint64_t* pa, size_t count, uint32_t map_flags = kBoMapRw) {
        if (!pt.map_pages(va, pa, count, pte_attrs_for(map_flags))) return false;
        mmu_flush_range(va, uint64_t(count) * kPageSize);
        return true;
    }

    bool map_contig(uint64_t va, uint64_t pa, uint64_t bytes, uint32_t map_flags = kBoMapRw) {
        if (!pt.map(va, pa, bytes, pte_attrs_for(map_flags))) return false;
        mmu_flush_range(va, bytes);
        return true;
    }

    void unmap(uint64_t va, uint64_t bytes) {
        if (!bytes) return;
        pt.unmap(va, bytes);
        mmu_flush_range(va, bytes);
    }

    bool alloc_bo_at(uint64_t va, uint64_t req_bytes, uint32_t map_flags, MidgardBo& out) {
        out = MidgardBo{};
        const uint64_t sz = (req_bytes + kPageSize - 1u) & ~uint64_t(kPageSize - 1u);
        if (!sz || sz > kMaxDmaChunkBytes) return false;
        const uint32_t dma_flags = (map_flags & kBoMapUncached) ? abi::kDmaUncached : 0u;
        uint64_t pa = 0;
        uint8_t* cpu = nullptr;
        if (!dma_alloc(static_cast<uint32_t>(sz), dma_flags, pa, cpu)) return false;
        __builtin_memset(cpu, 0, static_cast<size_t>(sz));
        if (!map_contig(va, pa, sz, map_flags)) {
            dma_free(cpu, sz);
            return false;
        }
        out = {va, pa, cpu, sz, false};
        return true;
    }

    bool alloc_bo(uint64_t req_bytes, uint32_t map_flags, MidgardBo& out) {
        out = MidgardBo{};
        const uint64_t sz = (req_bytes + kPageSize - 1u) & ~uint64_t(kPageSize - 1u);
        if (!sz || sz > kMaxDmaChunkBytes) return false;
        const uint64_t va = va_heap.alloc(sz, kPageSize);
        if (!va) return false;
        if (!alloc_bo_at(va, sz, map_flags, out)) {
            va_heap.release(va, sz);
            return false;
        }
        out.va_owned = true;
        return true;
    }

    void free_bo(MidgardBo& bo) {
        if (!bo.valid()) return;
        unmap(bo.va, bo.bytes);
        dma_free(bo.cpu, bo.bytes);
        if (bo.va_owned) va_heap.release(bo.va, bo.bytes);
        bo = MidgardBo{};
    }

    // Submit a job chain synchronously on Job Slot 0 (Fragment), 1 (Vertex/Tiler), or 2 (Compute)
    bool submit_job_sync(uint32_t slot, uint64_t job_va) {
        if (slot > 2u || !job_va) return false;
        const uint32_t js = kJsBase + slot * kJsStride;
        const uint32_t done_bit = 1u << slot;
        const uint32_t fail_bit = 1u << (slot + 16u);

        wr32(kJobIrqClear, done_bit | fail_bit);
        dma_barrier();

        wr32(js + kJsHeadNextLo, static_cast<uint32_t>(job_va));
        wr32(js + kJsHeadNextHi, static_cast<uint32_t>(job_va >> 32));
        wr32(js + kJsAffinityNextLo, shader_mask ? shader_mask : 1u);
        wr32(js + kJsAffinityNextHi, 0u);
        // AS0 (bits 3:0 = 0), clean+inv caches on start/end, thread priority 8
        wr32(js + kJsConfigNext, kJsCfgStartFlushCleanInv | kJsCfgEndFlushCleanInv | kJsCfgThreadPri(8u));
        wr32(js + kJsCommandNext, kJsCmdStart);

        for (uint32_t i = 0; i < 40000u; ++i) {
            const uint32_t irq = rd32(kJobIrqRawstat);
            if ((irq & fail_bit) != 0u) {
                wr32(kJobIrqClear, fail_bit);
                last_fault_status = rd32(as_reg(0u, kAsFaultStatus));
                last_fault_addr = mmio.rd64(as_reg(0u, kAsFaultAddrLo));
                error = "JM job failed";
                return false;
            }
            if ((irq & done_bit) != 0u) {
                wr32(kJobIrqClear, done_bit);
                ++jobs_submitted;
                return true;
            }
            if ((i & 255u) == 255u) yield_brief();
        }
        error = "JM job timeout";
        return false;
    }

    // Verify live Midgard JM + LPAE MMU execution with a WRITE_VALUE(ZERO) job on JS1
    bool verify_jm() {
        MidgardBo bo;
        if (!alloc_bo(kPageSize, kBoMapUncached, bo)) {
            error = "verify_jm BO alloc failed";
            return false;
        }
        auto* scratch = reinterpret_cast<volatile uint64_t*>(bo.at(256u, 8u));
        *scratch = 0xDEADBEEFCAFEBABEull;

        auto* job = reinterpret_cast<desc::WriteValueJob*>(bo.at(0u, sizeof(desc::WriteValueJob)));
        desc::pack_write_value_job(*job, 1u, bo.va + 256u, desc::WriteValueType::kZero);

        const bool ok = submit_job_sync(kJsSlotVertexTiler, bo.va) &&
                        (dma_barrier(), *scratch == 0ull);
        free_bo(bo);
        if (!ok && !error) error = "verify_jm scratch not cleared";
        return ok;
    }

    void flush_caches() const {
        wr32(kGpuIrqClear, kGpuIrqCleanCachesDone);
        wr32(kGpuCommand, kGpuCmdCleanInvCaches);
        (void)wait_gpu_irq(mmio, kGpuIrqCleanCachesDone, 10000u, [] {});
    }

    void shutdown() {
        va_heap.reset();
        pt.destroy();
        ready = false;
    }
};

} // namespace fb::midgard
