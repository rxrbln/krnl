// Linear Utgard attachments backed by the existing retained DMA slots.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

// A whole tile list and the attachment page tables fit in one DMA window.
// Keep the tables outside the pages visible to either shader core.
struct FrameMap {
    static constexpr unsigned kColorVa = 64u << 20, kDepthVa = 76u << 20;
    static constexpr unsigned kDisplayVa = 88u << 20, kStreamVa = 8u << 20;
    static constexpr unsigned kWords = 4 * (128 * 80 / 2 + 2);
    struct Memory {
        alignas(kPageBytes) uint32_t table[8 * kPageBytes / 4];
        alignas(kPageBytes) uint32_t streams[kPageBytes / 4];
        alignas(kPageBytes) uint32_t tiles[2 * kWords];
    };
    static_assert(sizeof(Memory) <= kDmaSize);
    Memory* mem = nullptr;

    bool ensure(Mali400& gpu) {
        if (mem) return true;
        uint64_t pa = 0, cpu = 0;
        if (gpu.cores != 2 || !Mali400::allocate_window(*gpu.io, pa, cpu)) return false;
        mem = reinterpret_cast<Memory*>(uintptr_t(cpu));
        for (unsigned i = 0; i < 8; ++i)
            gpu.job->directory[(kColorVa >> 22) + i] = cpu_to_le32(uint32_t(pa + i * kPageBytes) | 1u);
        gpu.job->directory[kStreamVa >> 22] = cpu_to_le32(uint32_t(pa + offsetof(Memory, streams)) | 1u);
        for (unsigned off = 0; off < sizeof(mem->tiles); off += kPageBytes)
            mem->streams[off / kPageBytes] = cpu_to_le32(uint32_t(pa + offsetof(Memory, tiles) + off) | 3u);
        return true;
    }

    void unmap(unsigned va, unsigned bytes) {
        if (!mem || device.halted) return;
        auto* table = mem->table + (va - kColorVa) / kPageBytes;
        __builtin_memset(table, 0, sizeof(uint32_t) * ((bytes + kPageBytes - 1) / kPageBytes));
    }

    void map(unsigned va, uint32_t phys, unsigned bytes, unsigned flags = 7) {
        auto* table = mem->table + (va - kColorVa) / kPageBytes;
        for (unsigned off = 0; off < bytes; off += kPageBytes)
            table[off / kPageBytes] = cpu_to_le32((phys + off) | flags);
    }

    Coverage mask[DepthCache::kSlots]{};
    unsigned last_width = 0, last_height = 0;
    void begin(Commands& cmd, const P::Rect& area, const gpu::sw::RasterBatch* batch = nullptr) {
        if (batch) {
            unsigned index = 0;
            bool any = false;
            for (unsigned y = 0; y < area.h; y += kWindow)
                for (unsigned x = 0; x < area.w; x += kWindow) {
                    auto& m = mask[index++];
                    m = {};
                    any |= m.mark(*batch, area.x + x, area.y + y,
                        area.w - x < kWindow ? area.w - x : kWindow,
                        area.h - y < kWindow ? area.h - y : kWindow);
                }
            if (any) cmd.frame_coverage = mask;
        }
        cmd.retained_stream = !cmd.frame_coverage && last_width == area.w && last_height == area.h;
        last_width = cmd.frame_coverage ? 0 : area.w;
        last_height = area.h;
        cmd.tile_data = mem->tiles;
        cmd.stream_va = kStreamVa;
        cmd.stream_stride = kWords * sizeof(uint32_t);
        cmd.begin(area.w, area.h);
    }

    // Strips end on both page and tile boundaries. Even narrow or
    // non-power-of-two buffers can be presented with a single pitch.
    static unsigned rows(unsigned w) {
        return (kDmaSize / (4 * w)) & ~15u;
    }

    template <typename Slots>
    bool bind(Slots& slots, unsigned count, unsigned va, const P::Rect& area) {
        const unsigned pitch = area.w * 4;
        for (unsigned i = 0, y = 0; i < count; ++i) {
            auto& s = slots[i];
            if (!s.cpu) {
                uint64_t pa = 0, cpu = 0;
                if (!Mali400::allocate_window(*device.io, pa, cpu)) return false;
                s.cpu = reinterpret_cast<uint8_t*>(uintptr_t(cpu));
                s.physical = uint32_t(pa);
            }
            const unsigned h = area.h - y < rows(area.w) ? area.h - y : rows(area.w);
            s.box = {area.x, area.y + y, area.w, h};
            map(va + y * pitch, s.physical, h * pitch);
            y += h;
        }
        return true;
    }
};
FrameMap frame_map;

// Same-position copies differ only in their source mappings and writeback
// address. Keep the copy rectangle, heap and bins separate from the scene
// so the GP can prepare them while the PP is still writing the source.
struct CopyPlan {
    static constexpr unsigned kBase = 12u << 20;
    static constexpr unsigned kSize = 3 * kDmaSize;
    static_assert(2 * FrameMap::kWords * sizeof(uint32_t) <= kDmaSize);
    Job* job = nullptr;
    unsigned width = 0, height = 0, grid = 0, bytes = 0;
    uint64_t hits = 0, queued = 0;

    bool matches(const P::Rect& area) const {
        return width == area.w && height == area.h && job;
    }

    void prepare(Mali400& gpu, const P::Rect& area) {
        bytes = 0;
        if (matches(area)) return;
        if (!job) {
            uint64_t pa = 0, va = 0;
            if (!Mali400::allocate_window(*gpu.io, pa, va, kSize)) return;
            job = reinterpret_cast<Job*>(uintptr_t(va));
            init_job(*job);
            for (unsigned i = 0; i < kBlocks; ++i)
                job->plb_addresses[i] = cpu_to_le32(kBase + offsetof(Job, plb) + 512 * i);
            for (unsigned off = offsetof(Job, plbu); off < kSize; off += kPageBytes)
                job->table[off / kPageBytes] = cpu_to_le32(uint32_t(pa + off) | 7u);
            gpu.job->directory[kBase >> 22] = cpu_to_le32(uint32_t(pa + offsetof(Job, table)) | 1u);
        }
        width = height = 0;
        Commands cmd{gpu, *job, kBase};
        cmd.tile_data = reinterpret_cast<uint32_t*>(uintptr_t(job) + 2 * kDmaSize);
        cmd.stream_stride = FrameMap::kWords * sizeof(uint32_t);
        cmd.begin(area.w, area.h);
        cmd.reload(area.w, area.h, false, false, FrameMap::kColorVa);
        cmd.emit(0, 0x50000000);
        bytes = cmd.next * sizeof(PlbuCommand);
        grid = cmd.grid;
    }

    bool finish(Mali400::Batch& batch, const P::Rect& area) {
        if (bytes) {
            auto& gpu = batch.gpu;
            if (!gpu.reset_engines(*gpu.io, true, 0)) return false;
            gpu.start_bins(kBase, bytes);
            batch.pending_bins = true;
            ++queued;
        }
        if (!batch.finish()) return false;
        if (bytes) {
            width = area.w;
            height = area.h;
        }
        return true;
    }

    void reuse(Commands& cmd) {
        cmd.reuse_bins = true;
        cmd.stream_va = kBase + 2 * kDmaSize;
        cmd.stream_stride = FrameMap::kWords * sizeof(uint32_t);
        cmd.active = cmd.gpu.cores;
        cmd.grid = grid;
        ++hits;
    }
};
CopyPlan copy_plan;
