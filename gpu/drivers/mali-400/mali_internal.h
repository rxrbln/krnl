// Mali-400 shared pipe rasterization and tile writeback
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/klog.h"
#include "core/shader/simple_fragment.h"
#include "core/util/geometry.h"
#include "core/util/sw_fmt.h"
#include "drivers/common/raster.h"
#include "drivers/fb_drv.h"
#include "drivers/mali-400/clear_program.h"
#include "drivers/mali-400/gp_codegen.h"
#include "drivers/mali-400/gp_lower.h"
#include "drivers/mali-400/pp_state.h"
#include "drivers/mali-400/tile_order.h"


#pragma once

namespace fb::mali {


constexpr uint32_t kGeometry = 0x0000;
constexpr uint32_t kL2 = 0x1000;
constexpr uint32_t kPower = 0x2000;
constexpr uint32_t kGeometryMmu = 0x3000;
constexpr uint32_t kPixelMmu = 0x4000;
constexpr uint32_t kPixel0 = 0x8000;
constexpr uint32_t kGeometryVersion = kGeometry + 0x006c;
constexpr uint32_t kPixelStride = 0x2000, kMmuStride = 0x1000;
constexpr uint32_t kPixelVersion = kPixel0 + 0x1000;

constexpr uint32_t kGpCommand = kGeometry + 0x20;
constexpr uint32_t kGpInterrupt = kGeometry + 0x24;
constexpr uint32_t kGpInterruptClear = kGeometry + 0x28;
constexpr uint32_t kGpInterruptMask = kGeometry + 0x2c;
constexpr uint32_t kPpStatus = kPixel0 + 0x1008;
constexpr uint32_t kPpControl = kPixel0 + 0x100c;
constexpr uint32_t kPpInterrupt = kPixel0 + 0x1020;
constexpr uint32_t kPpInterruptClear = kPixel0 + 0x1024;
constexpr uint32_t kPpInterruptMask = kPixel0 + 0x1028;

constexpr uint32_t kPageBytes = 4096;
constexpr uint32_t kTileSize = 16;
constexpr uint32_t kGpuVa = 1u << 22;

struct PlbuCommand {
    uint32_t value, opcode;
};

namespace P = gpu::pipe;
namespace S = gpu::shader;
using Result = FbDev::RasterResult;
using Vertex = gpu::sw::RasterVertex;
using abi::cpu_to_le32;

// A linear attachment window fits one contiguous DMA allocation. Positions
// remain in pixel units, so adjacent windows share exactly the same edges.
constexpr uint32_t kWindow = 256, kBlocks = (kWindow / kTileSize) * (kWindow / kTileSize);
constexpr uint32_t kDmaSize = 64u * kPageBytes;
constexpr uint32_t kHeap = kGpuVa + kDmaSize, kColor = kHeap + kDmaSize, kDepth = kColor + kDmaSize;
static_assert(kWindow * kWindow * 4 <= kDmaSize && kDmaSize <= abi::kDmaAllocMaxPages * kPageBytes && 4 * kDmaSize <= 1u << 22);
constexpr unsigned kMaxVertices = 2940;
static_assert(kMaxVertices % 3 == 0 && 2 * kWindow / kTileSize <= 32);

struct Reload {
    alignas(64) uint32_t state[16];
    alignas(64) uint32_t texture[16];
    alignas(64) uint32_t samplers[16];
};

constexpr unsigned kMaxPpDraws = 240;
struct Job {
    alignas(kPageBytes) uint32_t directory[kPageBytes / 4];
    alignas(kPageBytes) uint32_t table[kPageBytes / 4];
    // A simple pass emits one draw, with at most two reloads. Place
    // its XYZW data after the short command list. Programmable passes
    // have separate positions in PpAux and can use the entire list.
    static constexpr unsigned kPositionWord = 64 * 2;
    alignas(kPageBytes) uint32_t plbu[kPositionWord + 4 * kMaxVertices];
    static_assert(sizeof(plbu) >= (48 + 7 * kMaxPpDraws) * sizeof(PlbuCommand));
    alignas(64) uint32_t plb_addresses[kBlocks];
    alignas(32) uint32_t tiles[4 * (2 * kBlocks + 4)];
    alignas(64) uint32_t render_state[16];
    alignas(32) uint32_t clear_shader[8], reload_shader[8], fragment[8];
    Reload reload[2];
    alignas(64) uint32_t rect[2][4][4];
    alignas(64) uint32_t uv[4][2];
    alignas(64) uint8_t rect_indices[3];
    alignas(64) uint32_t state[16];
    alignas(64) uint32_t colors[kMaxVertices][4];
    alignas(64) uint16_t indices[kMaxVertices];
    alignas(kPageBytes) uint8_t stack[2][kPageBytes];
    alignas(kPageBytes) uint8_t plb[kBlocks * 512];
};
static_assert(sizeof(Job) <= kDmaSize);

constexpr uint32_t address(size_t offset) { return kGpuVa + offset; }
constexpr uint32_t bits(float f) { return __builtin_bit_cast(uint32_t, f); }

void dma_barrier();

struct Mali400 {
    uint64_t bin_us = 0, pixel_us = 0, present_us = 0, pixel_jobs = 0, mirrored = 0;
    static constexpr uint32_t kMaxSysMaps = 128u;
    static constexpr uint64_t kSysBase    = 0x0000000100000000ULL;
    static constexpr uint64_t kSysSpan    = 0x40000000ULL;

    struct SysMap {
        uint64_t off = 0;
        uint64_t size = 0;
        uint8_t* raw = nullptr;
        uint8_t* cpu = nullptr;
        bool in_use = false;
    };

    volatile uint32_t* mmio;
    abi::IoRing* io;
    Job* job;
    uint8_t* color;
    uint8_t* depth;
    uint32_t directory;
    unsigned cores = 1;
    bool ready;
    bool halted = false;
    uint64_t sys_next = kSysBase;
    SysMap sys_maps[kMaxSysMaps]{};

    bool sys_take(uint64_t bytes, uint64_t& off, uint8_t*& cpu, uint64_t& actual) {
        if (!bytes) return false;
        const uint64_t sz = (bytes + kPageBytes - 1u) & ~uint64_t(kPageBytes - 1u);
        if (sz > kSysSpan || sys_next - kSysBase > kSysSpan - sz) return false;
        uint32_t slot = kMaxSysMaps;
        for (uint32_t i = 0u; i < kMaxSysMaps; ++i) {
            if (!sys_maps[i].in_use) { slot = i; break; }
        }
        if (slot == kMaxSysMaps) return false;
        auto* raw = static_cast<uint8_t*>(usr::malloc(size_t(sz + kPageBytes)));
        if (!raw) return false;
        const uintptr_t aligned = (reinterpret_cast<uintptr_t>(raw) + kPageBytes - 1u) & ~uintptr_t(kPageBytes - 1u);
        auto* p = reinterpret_cast<uint8_t*>(aligned);
        __builtin_memset(p, 0, size_t(sz));
        const uint64_t o = sys_next;
        sys_next += sz;
        sys_maps[slot] = {o, sz, raw, p, true};
        off = o;
        cpu = p;
        actual = sz;
        return true;
    }

    uint64_t sys_give(uint64_t off) {
        for (uint32_t i = 0u; i < kMaxSysMaps; ++i) {
            if (sys_maps[i].in_use && sys_maps[i].off == off) {
                const uint64_t sz = sys_maps[i].size;
                usr::free(sys_maps[i].raw);
                sys_maps[i] = {};
                return sz;
            }
        }
        return 0;
    }

    uint8_t* resolve_cpu(const FbDev* display, uint64_t addr, uint64_t bytes) const {
        if (addr >= kSysBase && addr < kSysBase + kSysSpan) {
            for (uint32_t i = 0u; i < kMaxSysMaps; ++i) {
                const auto& m = sys_maps[i];
                if (m.in_use && addr >= m.off && addr - m.off <= m.size && bytes <= m.size - (addr - m.off)) {
                    return m.cpu + (addr - m.off);
                }
            }
            return nullptr;
        }
        if (display && display->pixels && display->vram_bytes && addr <= display->vram_bytes &&
            bytes <= display->vram_bytes - addr) {
            return reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(display->pixels)) + addr;
        }
        if (!display || !display->vram_bytes || addr >= kSysBase + kSysSpan) {
            return reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(addr));
        }
        return nullptr;
    }

    static bool allocate_window(abi::IoRing& ring, uint64_t& pa, uint64_t& va, uint32_t bytes = kDmaSize) {
        abi::Sqe alloc = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, bytes, 0, 112);
        alloc.aux[0] = reinterpret_cast<uintptr_t>(&pa);
        alloc.aux[1] = reinterpret_cast<uintptr_t>(&va);
        alloc.aux[2] = uint64_t{1} << 32;
        return usr::ring_call(ring, alloc) == 0;
    }

    bool allocate(abi::IoRing& ring) {
        uint64_t va[4]{}, pa[4]{};
        for (unsigned i = 0; i < 4; ++i) {
            if (!allocate_window(ring, pa[i], va[i])) {
                for (unsigned n = 0; n < i; ++n)
                    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, va[n], kDmaSize, 0, 113));
                return false;
            }
        }
        job = reinterpret_cast<Job*>(static_cast<uintptr_t>(va[0]));
        color = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va[2]));
        depth = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va[3]));
        directory = static_cast<uint32_t>(pa[0]);
        // The page tables themselves and all client pages remain inaccessible to the GPU.
        job->directory[kGpuVa >> 22] = cpu_to_le32((directory + offsetof(Job, table)) | 1u);
        for (unsigned i = 0; i < 4; ++i) {
            for (unsigned off = i ? 0 : offsetof(Job, plbu); off < kDmaSize; off += kPageBytes)
                job->table[(i * kDmaSize + off) / kPageBytes] = cpu_to_le32((uint32_t(pa[i]) + off) | 7u);
        }
        return true;
    }

    uint32_t read(uint32_t reg) const { return abi::le32_to_cpu(mmio[reg / 4]); }
    void write(uint32_t reg, uint32_t value) { mmio[reg / 4] = abi::cpu_to_le32(value); }

    template <size_t N>
    void write_words(uint32_t reg, const uint32_t (&values)[N]) {
        for (uint32_t value : values) {
            write(reg, value);
            reg += sizeof(value);
        }
    }

    // Brief register transitions normally finish before a scheduler tick.
    mutable unsigned delays = 0;
    static constexpr unsigned kPoll = 1024, kJobPoll = 524288, kTimeoutMs = 100;

    bool wait(abi::IoRing& ring, uint32_t reg, uint32_t mask, uint32_t expected) const {
        for (unsigned elapsed = 0; elapsed < kPoll + kTimeoutMs; ++elapsed) {
            if ((read(reg) & mask) == expected) return true;
            if (elapsed >= kPoll) { ++delays; usr::sleep_ms(ring, 1); }
        }
        return false;
    }

    bool power_on(abi::IoRing& ring) {
        constexpr uint32_t kPowerUp = kPower + 0x00, kPowerStatus = kPower + 0x08;
        constexpr uint32_t kInterruptMask = kPower + 0x0c, kInterruptRaw = kPower + 0x10;
        constexpr uint32_t kInterruptClear = kPower + 0x18, kSwitchDelay = kPower + 0x1c;
        constexpr uint32_t kCommandComplete = 1u;
        write(kInterruptMask, 0);
        write(kSwitchDelay, 0xffffu);
        const uint32_t off = read(kPowerStatus);
        if (!off) return true;
        // Mali-400 has separate GP, L2 and up to four PP power switches.
        if (off & ~0x3fu) return false;
        write(kInterruptClear, kCommandComplete);
        write(kPowerUp, off);
        if (!wait(ring, kInterruptRaw, kCommandComplete, kCommandComplete)) return false;
        write(kInterruptClear, kCommandComplete);
        return (read(kPowerStatus) & off) == 0;
    }

    bool reset_engines(abi::IoRing& ring, bool gp, unsigned pp) {
        constexpr uint32_t kGpResetDone = 1u << 19, kPpResetDone = 1u << 12;
        if (gp) {
            write(kGpInterruptMask, 0);
            write(kGpInterruptClear, ~0u);
            write(kGpCommand, 1u << 10);
        }
        for (unsigned i = 0; i < pp; ++i) {
            const uint32_t off = i * kPixelStride;
            write(off + kPpInterruptMask, 0);
            write(off + kPpInterrupt, 0x1fffu);
            write(off + kPpControl, 1u << 7);
        }
        bool ok = !gp || wait(ring, kGpInterrupt, kGpResetDone, kGpResetDone);
        if (gp) write(kGpInterruptClear, ~0u);
        for (unsigned i = 0; i < pp; ++i) {
            const uint32_t off = i * kPixelStride;
            ok &= wait(ring, off + kPpStatus, 1u, 0) &&
                  wait(ring, off + kPpInterrupt, 0x1fffu, kPpResetDone);
            write(off + kPpInterruptClear, 0x1fffu);
        }
        return ok;
    }

    bool reset_engines(abi::IoRing& ring) { return reset_engines(ring, true, cores); }

    bool address_space(abi::IoRing& ring, uint32_t physical) {
        bool ok = set_page_table(ring, kGeometryMmu, physical);
        for (unsigned i = 0; i < cores; ++i) ok &= set_page_table(ring, kPixelMmu + i * kMmuStride, physical);
        return ok;
    }

    bool set_page_table(abi::IoRing& ring, uint32_t mmu, uint32_t physical) {
        constexpr uint32_t kDirectory = 0x00, kStatus = 0x04, kCommand = 0x08, kInterruptMask = 0x1c;
        write(mmu + kInterruptMask, 0);
        write(mmu + kCommand, 6); // Hard reset the address space and its TLB.
        if (!wait(ring, mmu + kStatus, 1u, 0) ||
            !wait(ring, mmu + kDirectory, ~0u, 0)) return false;
        if (!physical) return true;
        write(mmu + kDirectory, physical);
        write(mmu + kCommand, 0); // Enable paging.
        return wait(ring, mmu + kStatus, 1u, 1u);
    }

    bool flush_l2(abi::IoRing& ring) {
        constexpr uint32_t kL2Status = kL2 + 0x08, kL2Command = kL2 + 0x10;
        if (!wait(ring, kL2Status, 1u, 0)) return false;
        write(kL2Command, 1u); // Invalidate all cache lines.
        return wait(ring, kL2Status, 3u, 0);
    }

    // A batch owns the private mapping until both engines have retired.
    // Only independent command buffers can be queued concurrently.
    // A completed soft reset makes the corresponding engine idle before
    // any command storage or aperture PTEs can be reused.
    struct Batch {
        Mali400& gpu;
        bool mapped = false;
        unsigned pending_pp = 0;
        bool pending_vs = false, pending_bins = false;

        bool retire() {
            if (!pending_pp && !pending_vs && !pending_bins) return true;
            auto& ring = *gpu.io;
            bool ok = true;
            if (pending_vs || pending_bins)
                ok = gpu.complete_job(ring, kGpInterrupt, kGeometryMmu, pending_vs ? 1 : 2, kGpErrors);
            if (ok && pending_pp) ok = gpu.wait_pixels(ring, pending_pp);
            else if (ok) ok = gpu.flush_l2(ring);
            const bool stopped = gpu.reset_engines(ring, true, ok ? pending_pp : gpu.cores);
            pending_pp = 0;
            pending_vs = pending_bins = false;
            if (!stopped) {
                mapped = false;
                gpu.halt();
            }
            dma_barrier();
            return ok && stopped;
        }

        bool finish() {
            bool ok = retire();
            if (!mapped) return ok;
            mapped = false;
            ok &= gpu.address_space(*gpu.io, 0);
            dma_barrier();
            return ok;
        }

        ~Batch() { finish(); }
    };

    // A timed-out soft reset leaves the state of outstanding bus
    // requests unknown. Keep translation enabled in that case. No job
    // may replace the private directory after a failed reset.
    void halt() {
        halted = true;
        write(kGpCommand, 1u << 9); // Stop bus.
        for (unsigned i = 0; i < cores; ++i) write(kPpControl + i * kPixelStride, 1u);
    }

    template <typename Submit>
    bool run_job(Batch* batch, bool gp, unsigned pp, Submit submit) {
        if (halted || (batch && !batch->retire())) return false;
        auto& ring = *io;
        dma_barrier();
        bool ok;
        if (batch && batch->mapped) {
            // The directory hasn't changed, but the window aliases may
            // have moved. Invalidate the L2 and each MMU's translations.
            ok = flush_l2(ring);
            constexpr uint32_t kCommand = 0x08, kZapCache = 4;
            write(kGeometryMmu + kCommand, kZapCache);
            for (unsigned i = 0; i < cores; ++i) write(kPixelMmu + i * kMmuStride + kCommand, kZapCache);
        } else {
            ok = reset_engines(ring) && flush_l2(ring) && address_space(ring, directory);
        }
        ok = ok && submit();
        if (ok && batch && (batch->pending_pp || batch->pending_vs)) {
            batch->mapped = true;
            return true;
        }
        const bool stopped = reset_engines(ring, !ok || gp, ok ? pp : cores);
        if (batch) batch->mapped = ok && stopped;
        if (!stopped) halt();
        else if (!batch || !ok) ok &= address_space(ring, 0);
        dma_barrier();
        return ok && stopped;
    }

    bool complete_job(abi::IoRing& ring, uint32_t interrupt, uint32_t mmu,
                      uint32_t done, uint32_t errors) const {
        for (unsigned elapsed = 0; elapsed < kJobPoll + kTimeoutMs; ++elapsed) {
            const uint32_t status = read(interrupt);
            if ((status & errors) || (read(mmu + 0x14) & 3u)) break;
            if (status & done) return true;
            if (elapsed >= kJobPoll) { ++delays; usr::sleep_ms(ring, 1); }
        }
        usr::KlogLine(ring).s("[mali400] job did not complete, status=").x(read(interrupt), 8)
            .s(" mmu=").x(read(mmu + 0x14), 8).s(" address=").x(read(mmu + 0x0c), 8);
        return false;
    }

    static constexpr uint32_t kGpErrors = (1u << 2) | (1u << 5) | (1u << 6) | (0x7u << 9) |
                                         (3u << 13) | (0x7u << 20);
    void start_bins(uint32_t base, uint32_t plbu_bytes) {
        const uint32_t plbu = base + offsetof(Job, plbu);
        const uint32_t gp_frame[] = {0, 0, plbu, plbu + plbu_bytes, base + kDmaSize, base + 2 * kDmaSize};
        write_words(kGeometry, gp_frame);
        write(kGpCommand, 1u << 4);
        write(kGpCommand, 1u << 1);
    }

    bool submit(abi::IoRing& ring, uint32_t plbu_bytes, uint32_t width, uint32_t height,
                uint32_t clear, bool write_depth, bool rgba, uint32_t clear_zs, uint32_t depth_va, unsigned active,
                uint32_t color_va, uint32_t color_pitch, uint32_t depth_pitch, uint32_t grid, uint32_t stream, uint32_t stride,
                Batch* queue, uint32_t mirror, uint32_t mirror_pitch) {
        if (plbu_bytes) {
            const auto t0 = usr::clock_us(ring);
            start_bins(kGpuVa, plbu_bytes);
            if (!complete_job(ring, kGpInterrupt, kGeometryMmu, 1u << 1, kGpErrors))
                return false;
            if (!flush_l2(ring)) return false;
            bin_us += usr::clock_us(ring) - t0;
        }

        ++pixel_jobs;
        uint32_t pp_frame[] = {
            address(offsetof(Job, tiles)), address(offsetof(Job, render_state)),
            0, 2, clear_zs & 0xffffffu, clear_zs >> 24, clear, clear, clear, clear,
            width - 1, height - 1, address(offsetof(Job, stack)),
            0, 0, 0, 1, 2 * height - 1, 0x77, 1, grid, 0xe0c, 0x8888,
        };
        const uint32_t wb_color[] = {
            2, color_va, 3, 0, 0, color_pitch ? color_pitch / 8 : width / 2, rgba ? 4u : 0u, 0, 0, 0, 0, 0,
        };
        const uint32_t wb_depth[] = {
            1, depth_va, 0x0f, 0, 0, depth_pitch ? depth_pitch / 8 : width / 2, 0, 0, 0, 0, 0, 0,
        }; // Linear Z24S8, depth/stencil source.
        for (unsigned i = 0; i < active; ++i) {
            const uint32_t base = kPixel0 + i * kPixelStride;
            pp_frame[0] = stream + i * stride;
            pp_frame[12] = address(offsetof(Job, stack) + i * kPageBytes);
            write_words(base, pp_frame);
            write_words(base + 0x100, wb_color);
            if (write_depth) write_words(base + 0x200, wb_depth);
            else write(base + 0x200, 0);
            if (mirror) {
                const uint32_t wb_display[] = {2, mirror, 3, 0, 0, mirror_pitch / 8, rgba ? 4u : 0u, 0, 0, 0, 0, 0};
                write_words(base + 0x300, wb_display);
            } else write(base + 0x300, 0);
            write(kPpControl + i * kPixelStride, 1u << 6);
        }
        if (queue) {
            queue->pending_pp = active;
            return true;
        }
        return wait_pixels(ring, active);
    }

    bool wait_pixels(abi::IoRing& ring, unsigned active) {
        const auto t0 = usr::clock_us(ring);
        constexpr uint32_t kPpErrors = (0x7u << 2) | (0xfu << 8);
        for (unsigned i = 0; i < active; ++i)
            if (!complete_job(ring, kPpInterrupt + i * kPixelStride, kPixelMmu + i * kMmuStride, 1u, kPpErrors))
                return false;
        pixel_us += usr::clock_us(ring) - t0;
        return flush_l2(ring);
    }
};


constexpr uint32_t kAlways = 7, kAdd = 2, kOne = 11, kZero = 3;
constexpr uint32_t kReplaceColor = (kZero << 20) | (kOne << 16) | (kZero << 11) |
                                   (kOne << 6) | (kAdd << 3) | kAdd;

// The PLBU still bins against the full grid. Submit only tiles that
// intersect at least one primitive, in the same order for both attachments.
struct Coverage {
    uint32_t rows[kWindow / kTileSize]{};

    bool mark(const gpu::sw::RasterBatch& batch, unsigned x, unsigned y, unsigned w, unsigned h) {
        namespace fm = gpu::fmath;
        bool any = false;
        for (unsigned i = 0; i < batch.vertices.size(); i += 3) {
            const Vertex* v = batch.vertices.data() + i;
            const float left = fm::min(v[0].x, fm::min(v[1].x, v[2].x)) - x;
            const float top = fm::min(v[0].y, fm::min(v[1].y, v[2].y)) - y;
            const float right = fm::max(v[0].x, fm::max(v[1].x, v[2].x)) - x;
            const float bottom = fm::max(v[0].y, fm::max(v[1].y, v[2].y)) - y;
            if (right < 0 || bottom < 0 || left >= w || top >= h) continue;
            const unsigned x0 = unsigned(fm::max(0, left)) / kTileSize;
            const unsigned x1 = unsigned(fm::min(w - 1, right)) / kTileSize;
            const unsigned y0 = unsigned(fm::max(0, top)) / kTileSize;
            const unsigned y1 = unsigned(fm::min(h - 1, bottom)) / kTileSize;
            const uint32_t mask = (2u << x1) - (1u << x0);
            for (unsigned row = y0; row <= y1; ++row) rows[row] |= mask;
            any = true;
        }
        return any;
    }
};

#include "drivers/mali-400/vertex_job.h"

// Auxiliary DMA storage for programmable PP shaders, FP16 uniforms, textures, and multi-varying vertices.
// Mapped in GPU VA directory slot 7 (kBase = 28 MiB..32 MiB), completely disjoint from Job and VertexJob.
struct PpAux {
    static constexpr uint32_t kBase       = kGpuVa + (24u << 20);
    static constexpr uint32_t kStateBytes = 4 * kDmaSize;
    static constexpr uint32_t kVaryingVa  = kBase + kStateBytes;
    static constexpr unsigned kVertices = 16380; // Whole triangles within the GP position buffer.
    static constexpr uint32_t kVaryingBytes = 4 * kDmaSize;
    static constexpr uint32_t kTexDataVa  = kVaryingVa + kVaryingBytes;
    static constexpr uint32_t kTexMaxBytes = 1u << 20;
    static_assert(kStateBytes <= abi::kDmaAllocMaxPages * kPageBytes && kVaryingBytes <= abi::kDmaAllocMaxPages * kPageBytes);
    static_assert(kTexMaxBytes <= abi::kDmaAllocMaxPages * kPageBytes);
    static_assert(kTexDataVa + kTexMaxBytes <= kBase + (1u << 22));

    // Large immutable textures use a common aperture outside both sets of
    // upload banks. Its tables live with the permanent primary allocation.
    static constexpr uint32_t kLargeVa = 48u << 20;
    static constexpr unsigned kLargeTables = 3;
    // Allocate texture windows lazily beyond the framebuffer mappings.
    static constexpr unsigned kResidentVa = 96u << 20, kResidentTables = 3;
    // Compact programs share the same pass storage as long shaders.
    // Keep space for at least 150 full-size programs in each DMA set.
    static constexpr unsigned kShaderWords = 150 * pp::Program::kMaxWords;
    struct State {
        alignas(64) uint16_t uniforms[pp::kMaxUniformVec4s * 4];
        alignas(64) uint32_t uniform_ptrs[16];
        alignas(64) uint32_t tex_descs[pp::kMaxTextures][16];
        alignas(64) uint32_t tex_ptrs[pp::kMaxTextures];
        alignas(64) uint32_t custom_state[16];
    };
    struct Memory {
        alignas(kPageBytes) uint32_t table[kPageBytes / 4];
        State states[kMaxPpDraws];
        alignas(64) uint32_t shaders[kShaderWords];
        alignas(64) uint32_t positions[kVertices][4];
        alignas(64) uint16_t indices[kVertices];
        alignas(kPageBytes) uint32_t extra[2][kPageBytes / 4];
        alignas(kPageBytes) uint32_t large[kLargeTables][kPageBytes / 4];
        alignas(kPageBytes) uint32_t gp_directory[kPageBytes / 4];
        alignas(kPageBytes) uint32_t resident[kResidentTables * kPageBytes / 4];
    };
    static_assert(sizeof(Memory) <= kStateBytes);
    static_assert(kVertices * pp::kMaxVaryings * 16u <= kVaryingBytes);

    uint32_t table_pa = 0;
    bool secondary = false;
    bool resident_stale = true;
    Memory*  mem = nullptr;
    uint8_t* varyings = nullptr;
    uint8_t* tex_data = nullptr;
    static constexpr unsigned kExtraVa = 40u << 20;
    uint8_t* extra[8]{};

    bool extend(Mali400& gpu, unsigned bank) {
        if (bank >= 8) return false;
        if (extra[bank]) return true;
        uint64_t phys = 0, cpu = 0;
        if (!Mali400::allocate_window(*gpu.io, phys, cpu, kTexMaxBytes)) return false;
        extra[bank] = reinterpret_cast<uint8_t*>(uintptr_t(cpu));
        for (unsigned off = 0; off < kTexMaxBytes; off += kPageBytes)
            mem->extra[bank / 4][((bank % 4) * kTexMaxBytes + off) / kPageBytes] =
                cpu_to_le32(uint32_t(phys + off) | 7u);
        return true;
    }

    uint32_t va(const void* field) const {
        return kBase + uint32_t(reinterpret_cast<uintptr_t>(field) - reinterpret_cast<uintptr_t>(mem));
    }

    void bind(Mali400& gpu) const {
        gpu.job->directory[kBase >> 22] = cpu_to_le32(table_pa | 1u);
        for (unsigned i = 0; i < kResidentTables; ++i)
            gpu.job->directory[(kResidentVa >> 22) + i] = cpu_to_le32(
                (table_pa + offsetof(Memory, resident) + i * kPageBytes) | 1u);
        for (unsigned i = 0; i < 2; ++i)
            gpu.job->directory[(kExtraVa >> 22) + i] = cpu_to_le32(
                (table_pa + offsetof(Memory, extra) + i * kPageBytes) | 1u);
    }

    // Called only after unbinding the idle directory. If a release
    // fails, retain ownership and retry before allocating new pages.
    bool release_idle(Mali400& gpu) {
        bool freed = false;
        auto drop = [&](auto& p, unsigned size) {
            if (!p || usr::ring_call(*gpu.io, usr::make_sqe(abi::OpCode::kUnmap, 0,
                    reinterpret_cast<uintptr_t>(p), size, 0, 113))) return;
            p = nullptr;
            freed = true;
        };
        for (auto& bank : extra) drop(bank, kTexMaxBytes);
        drop(tex_data, kTexMaxBytes);
        drop(varyings, kVaryingBytes);
        drop(mem, kStateBytes);
        table_pa = 0;
        return freed;
    }

    bool ensure(Mali400& gpu, bool active = true) {
        if (table_pa) return true;
        if (secondary) {
            release_idle(gpu);
            if (mem || varyings || tex_data) return false;
            for (auto* bank : extra) if (bank) return false;
        }
        uint64_t pa[3]{}, v[3]{};
        constexpr uint32_t sizes[] = {kStateBytes, kVaryingBytes, kTexMaxBytes};
        for (unsigned i = 0; i < 3u; ++i) {
            if (!Mali400::allocate_window(*gpu.io, pa[i], v[i], sizes[i])) {
                for (unsigned k = 0; k < i; ++k)
                    (void)usr::ring_call(*gpu.io, usr::make_sqe(abi::OpCode::kUnmap, 0, v[k], sizes[k], 0, 113));
                return false;
            }
        }
        mem = reinterpret_cast<Memory*>(static_cast<uintptr_t>(v[0]));
        varyings = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(v[1]));
        tex_data = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(v[2]));
        for (unsigned i = 0; i < kPageBytes / 4; ++i) mem->table[i] = 0u;
        __builtin_memset(mem->gp_directory, 0, sizeof(mem->gp_directory));
        table_pa = uint32_t(pa[0]);
        secondary = !active;
        resident_stale = !active;
        if (active) {
            bind(gpu);
            __builtin_memset(mem->large, 0, sizeof(mem->large));
            for (unsigned i = 0; i < kLargeTables; ++i)
                gpu.job->directory[(kLargeVa >> 22) + i] = cpu_to_le32(
                    (table_pa + offsetof(Memory, large) + i * kPageBytes) | 1u);
        }
        for (unsigned off = offsetof(Memory, states); off < offsetof(Memory, extra); off += kPageBytes)
            mem->table[off / kPageBytes] = cpu_to_le32((uint32_t(pa[0]) + off) | 7u);
        __builtin_memset(mem->extra, 0, sizeof(mem->extra));
        __builtin_memset(mem->resident, 0, sizeof(mem->resident));
        for (unsigned i = 0; i < kVertices; ++i) mem->indices[i] = abi::cpu_to_le16(i);
        for (unsigned off = 0; off < kVaryingBytes; off += kPageBytes)
            mem->table[(kVaryingVa - kBase + off) / kPageBytes] = cpu_to_le32((uint32_t(pa[1]) + off) | 7u);
        for (unsigned off = 0; off < kTexMaxBytes; off += kPageBytes)
            mem->table[(kTexDataVa - kBase + off) / kPageBytes] = cpu_to_le32((uint32_t(pa[2]) + off) | 7u);
        return true;
    }
};
extern PpAux pp_aux;

struct Commands {
    Mali400& gpu;
    Job& j = *gpu.job;
    uint32_t base_va = kGpuVa;
    uint32_t address(size_t off) const { return base_va + off; }
    bool post = false;
    uint32_t next = 0;
    unsigned active = 1;
    P::Rect reload_grid{};
    unsigned reload_mask = 0;
    uint32_t clear_zs = 0xffffffu, depth_va = kDepth;
    uint32_t color_va = kColor, color_pitch = 0, depth_pitch = 0, grid = 0;
    uint32_t mirror = 0, mirror_pitch = 0;
    bool reuse_bins = false;
    const Coverage* frame_coverage = nullptr;
    bool retained_stream = false;
    uint32_t* tile_data = j.tiles;
    uint32_t stream_va = address(offsetof(Job, tiles)), stream_stride = sizeof(Job::tiles) / 2;

    void emit(uint32_t value, uint32_t opcode) {
        j.plbu[2 * next] = cpu_to_le32(value);
        j.plbu[2 * next + 1] = cpu_to_le32(opcode);
        ++next;
    }

    // A single global binning pass can feed multiple PP writeback
    // windows. Each block then describes a power-of-two group of tiles.
    void begin(uint32_t w, uint32_t h, const Coverage* coverage = nullptr,
               unsigned x0 = 0, unsigned y0 = 0, unsigned ww = 0, unsigned wh = 0) {
        const uint32_t nx = (w + 15) / kTileSize, ny = (h + 15) / kTileSize;
        unsigned bx = nx, by = ny, sx = 0, sy = 0;
        while (bx * by > kBlocks) {
            if (bx >= by) { bx = (bx + 1) / 2; ++sx; }
            else { by = (by + 1) / 2; ++sy; }
        }
        const unsigned small = sx < sy ? sx : sy;
        grid = ((small > 2 ? 2 : small) << 28) | (sy << 16) | sx;
        emit(0x200, 0x1000010b);
        emit(grid, 0x1000010c);
        emit(((nx - 1) << 24) | ((ny - 1) << 8), 0x10000109);
        emit(bx, 0x30000000);
        emit(address(offsetof(Job, plb_addresses)), 0x28000001 | (bx * by - 1));
        const unsigned cols = ww ? ww / kTileSize : nx, rows = wh ? wh / kTileSize : ny;
        if (retained_stream) active = gpu.cores;
        else {
            // The two independent PP streams share a read-only set of bins.
            // Give each tile to exactly one core, alternating even for sparse rows.
            uint32_t* stream[] = {tile_data, tile_data + stream_stride / sizeof(uint32_t)};
            const unsigned n = hilbert_tiles(cols, rows, gpu.cores,
                [&](unsigned x, unsigned y) {
                    if (!frame_coverage) return !coverage || (coverage->rows[y] & (1u << x));
                    const auto& block = frame_coverage[(y / 16) * ((cols + 15) / 16) + x / 16];
                    return (block.rows[y % 16] & (1u << (x % 16))) != 0;
                 },
                [&](unsigned tx, unsigned y, unsigned pp) {
                    const unsigned x = x0 / kTileSize + tx, ty = y0 / kTileSize + y;
                    const uint32_t block = address(offsetof(Job, plb)) + 512 * ((ty >> sy) * bx + (x >> sx));
                    auto& end = stream[pp];
                    end[1] = cpu_to_le32(0xb8000000u | x | (ty << 8));
                    end[2] = cpu_to_le32(0xe0000002u | (block >> 3));
                    end[3] = cpu_to_le32(0xb0000000u);
                    end += 4;
                });
            active = n < gpu.cores ? n : gpu.cores;
            for (unsigned i = 0; i < active; ++i) {
                auto* end = stream[i];
                end[1] = cpu_to_le32(0xbc000000u);
                end[2] = end[3] = 0;
            }
        }
        emit(0, 0x10000107);
        emit(bits(w), 0x10000108);
        emit(0, 0x10000105);
        emit(bits(h), 0x10000106);
        if (ww && coverage) reload_grid = {x0, y0, w, h};
        const P::Rect sc = ww && !coverage ? vertex.clip : P::Rect{0, 0, w, h};
        scissor(sc);
        emit(0, 0x1000010e);
        emit(bits(1), 0x1000010f);
    }

    P::Rect current_scissor{};
    void scissor(const P::Rect& sc) {
        if (current_scissor.x == sc.x && current_scissor.y == sc.y &&
            current_scissor.w == sc.w && current_scissor.h == sc.h) return;
        current_scissor = sc;
        emit((sc.x << 30) | ((sc.y + sc.h - 1) << 15) | sc.y,
             0x70000000u | ((sc.x + sc.w - 1) << 13) | (sc.x >> 2));
    }

    // The PP tile buffer starts empty for every job. Reload the old contents
    // with nearest, unnormalized fetches before testing or replacing fragments.
    void reload(uint32_t w, uint32_t h, bool z, bool rgba, uint32_t color_src = kColor, uint32_t x = 0, uint32_t y = 0) {
        // Present uses two equal-width color rectangles instead of color
        // and depth. Both sample the same unnormalized texture coordinates.
        const unsigned slot = z ? 1u : ((color_src != kColor && x) ? 1u : 0u);
        auto& r = j.reload[slot];
        auto& rect = j.rect[slot];
        const uint32_t base = address(offsetof(Job, reload) + slot * sizeof(Reload));
        const uint32_t pos = address(offsetof(Job, rect) + slot * sizeof(rect)), src = z && color_src == kColor ? kDepth : color_src;
        // Bin one screen-sized reload rectangle. The PP reads the UVs
        // after binning, so slide the texture origin to the active window.
        reload_mask |= 1u << slot;
        const unsigned rw = reload_grid.w ? reload_grid.w : w, rh = reload_grid.h ? reload_grid.h : h;
        rect[0][0] = cpu_to_le32(bits(x + rw));
        rect[1][0] = rect[2][0] = cpu_to_le32(bits(x));
        rect[0][1] = rect[1][1] = cpu_to_le32(bits(y));
        rect[2][1] = cpu_to_le32(bits(y + rh));
        j.uv[0][0] = cpu_to_le32(bits(rw - reload_grid.x));
        j.uv[1][0] = j.uv[2][0] = cpu_to_le32(bits(-float(reload_grid.x)));
        j.uv[0][1] = j.uv[1][1] = cpu_to_le32(bits(-float(reload_grid.y)));
        j.uv[2][1] = cpu_to_le32(bits(rh - reload_grid.y));
        constexpr uint32_t kZ24S8Reload = 0x32, kRgba8888 = 0x16, kSwapRB = 1u << 7;
        const uint32_t fmt = z ? kZ24S8Reload : kRgba8888 | (rgba ? kSwapRB : 0u);
        r.texture[0] = cpu_to_le32(fmt | (w * 4 << 16));
        r.texture[1] = cpu_to_le32((1u << 7) | (1u << 10)); // Unnormalized 2D.
        r.texture[2] = cpu_to_le32((1u << 8) | (3u << 11) | (1u << 13) | (1u << 16) | (1u << 19) | (w << 22));
        r.texture[3] = cpu_to_le32((w >> 10) | (h << 3) | (1u << 16));
        r.texture[7] = cpu_to_le32(src >> 8); // 256-byte aligned level 0.
        r.samplers[0] = cpu_to_le32(base + offsetof(Reload, texture));
        r.state[2] = cpu_to_le32((z ? 0u : 0xf0000000u) | kReplaceColor);
        // Z24S8 reload exports both aspects. Replace stencil on the reload
        // rectangle, then keep it through the application's depth-only draw.
        constexpr uint32_t kWriteZS = 1u | (7u << 10), kReplaceStencil = (1u << 3) | (1u << 6) | (1u << 9);
        r.state[3] = cpu_to_le32((kAlways << 1) | (z ? kWriteZS : 0u));
        r.state[4] = cpu_to_le32(0xffff0000u);
        r.state[5] = r.state[6] = cpu_to_le32(kAlways | (z ? kReplaceStencil : 0u));
        r.state[7] = cpu_to_le32(z ? 0xffffu : 0u);
        r.state[8] = cpu_to_le32(0xf000u | kAlways);
        r.state[9] = cpu_to_le32(address(offsetof(Job, reload_shader)) | (kReloadProgram[0] & 31u));
        r.state[10] = cpu_to_le32(1); // vec2 FP32.
        r.state[12] = cpu_to_le32(base + offsetof(Reload, samplers));
        r.state[13] = cpu_to_le32(1u | (1u << 5) | (1u << 14));
        r.state[15] = cpu_to_le32(address(offsetof(Job, uv)));
        emit(base, 0x80000000u | (pos >> 4));
        emit(0x200, 0x1000010b);
        emit(0, 0x1000010a);
        emit(address(offsetof(Job, rect_indices)), 0x10000101);
        emit(pos, 0x10000100);
        emit(3u << 24, 0x002f0000); // Rectangle primitive.
    }

    void triangles(const Vertex* v, unsigned count, uint32_t x, uint32_t y, abi::PipeCompare func, bool write_z) {
        for (unsigned i = 0; i < count; ++i) {
            const float p[] = {v[i].x - x, v[i].y - y, v[i].z, v[i].inv_w};
            for (unsigned k = 0; k < 4; ++k) {
                j.plbu[Job::kPositionWord + 4 * i + k] = cpu_to_le32(bits(p[k]));
                j.colors[i][k] = cpu_to_le32(bits(v[i].value[k]));
            }
        }
        draw(count, func, write_z, 0);
    }

    // Draw triangles with a custom PP Render State in the auxiliary DMA buffer (programmable FS, textures, blending).
    void triangles_pp(const Vertex* v, unsigned count, uint32_t x, uint32_t y, uint32_t state_va, unsigned first = 0) {
        for (unsigned i = 0; i < count; ++i) {
            const float p[] = {v[i].x - x, v[i].y - y, v[i].z, v[i].inv_w};
            for (unsigned k = 0; k < 4; ++k) pp_aux.mem->positions[first + i][k] = cpu_to_le32(bits(p[k]));
        }
        const uint32_t pos = pp_aux.va(pp_aux.mem->positions) + first * 16u;
        emit(0x2200 | (2u << 9), 0x1000010b); // 16-bit indices
        emit(state_va, 0x80000000u | (pos >> 4));
        emit(0, 0x1000010a);
        emit(pp_aux.va(pp_aux.mem->indices), 0x10000101);
        emit(pos, 0x10000100);
        emit(count << 24, 0x00240000 | (count >> 8));
    }

    // Draw GP-transformed vertices with a custom PP Render State in the auxiliary DMA buffer.
    void draw_pp(unsigned count, uint32_t cull, uint32_t state_va,
                 uint32_t pos, uint32_t index_va) {
        emit(0x2200 | (2u << 9) | cull, 0x1000010b); // 16-bit indices
        emit(state_va, 0x80000000u | (pos >> 4));
        emit(0, 0x1000010a);
        emit(index_va, 0x10000101);
        emit(pos, 0x10000100);
        emit(count << 24, 0x00240000 | (count >> 8));
    }

    void draw(unsigned count, abi::PipeCompare func, bool write_z, uint32_t cull, bool native = false) {
        // PipeCompare has the Utgard ordering, NEVER through ALWAYS.
        j.state[3] = cpu_to_le32(uint32_t(write_z) | (uint32_t(func) << 1) | (3u << 4));
        const uint32_t pos = native ? VertexJob::kPosition : address(offsetof(Job, plbu) + Job::kPositionWord * 4);
        j.state[15] = cpu_to_le32(native ? VertexJob::kColorOut : address(offsetof(Job, colors)));
        emit(0x2200 | (2u << 9) | cull, 0x1000010b); // 16-bit indices.
        emit(address(offsetof(Job, state)), 0x80000000u | (pos >> 4));
        emit(0, 0x1000010a);
        emit(native ? vertex.va(vertex.mem->elements) : address(offsetof(Job, indices)), 0x10000101);
        emit(pos, 0x10000100);
        emit(count << 24, 0x00240000 | (count >> 8));
    }

    bool run(uint32_t w, uint32_t h, bool write_z, bool rgba, uint32_t clear = 0, Mali400::Batch* batch = nullptr) {
        emit(0, 0x50000000);
        return gpu.run_job(batch, !reuse_bins, active, [&] {
            return gpu.submit(*gpu.io, reuse_bins ? 0 : next * sizeof(PlbuCommand), w, h, clear, write_z, rgba,
                              clear_zs, depth_va, active, color_va, color_pitch, depth_pitch ? depth_pitch : color_pitch, grid,
                              stream_va, stream_stride, post ? batch : nullptr, mirror, mirror_pitch);
        });
    }
};

// Each batch owns the post-transform vertices. Only linear render
// attachments remain live, until the next conflicting access or slice end.
struct RenderPass {
    P::Surface color, zs;
    P::Rect box;
    abi::PipeCompare compare;
    bool write_z;
    bool custom_pp = false;
    unsigned draws = 0, texture_bytes = 0, bank = 0, shader_words = 0;
    P::Rect bounds[kMaxPpDraws]{}, clips[kMaxPpDraws]{};
    unsigned starts[kMaxPpDraws + 1]{}, positions[kMaxPpDraws]{}, next_position = 0;
    pp::CompiledFragment fs{};
    uint8_t alpha_ref = 0;
    P::Blend blend{};
    float blend_color[4]{};
    uint16_t fp16_uniforms[pp::kMaxUniformVec4s * 4]{};
    uint32_t tex_count = 0;
    P::Texture tex[pp::kMaxTextures]{};
    P::Sampler samp[pp::kMaxTextures]{};
    gpu::sw::RasterBatch batch;

    static bool same(const P::Surface& a, const P::Surface& b) {
        return a.mem.vram == b.mem.vram && a.pitch == b.pitch && a.fmt == b.fmt &&
               a.width == b.width && a.height == b.height;
    }

    bool compatible(const P::Surface& c, const P::Surface& depth, abi::PipeCompare func, bool write,
                    const gpu::sw::RasterBatch& next) const {
        if (custom_pp) return false;
        const auto& a = batch.clip;
        const auto& b = next.clip;
        return same(color, c) && same(zs, depth) && compare == func && write_z == write &&
               a.x == b.x && a.y == b.y && a.w == b.w && a.h == b.h &&
               batch.vertices.size() + next.vertices.size() <= kMaxVertices;
    }
};

// Keep the last clear and its depth writes in GPU memory. A later clear
// often replaces them before the CPU or a shader needs linear pixels.
// Rebind a single aperture while the engines are idle between jobs. Slots
// are allocated on demand. Allow a 2048 by 1280 grid, then spill to linear memory.
extern Mali400 device;
void transfer(const P::Surface& s, uint8_t* dma, const P::Rect& box, uint32_t pitch,
              const Coverage& coverage, bool store);

bool contains(const P::Rect& outer, const P::Rect& inner);

struct DepthCache {
    static constexpr unsigned kSlots = (2048 / kWindow) * (1280 / kWindow);
    static constexpr uint32_t kAperture = kDepth + kDmaSize;
    static_assert(kAperture + kDmaSize <= kGpuVa + (1u << 22));
    struct Slot {
        uint8_t* cpu;
        uint32_t physical;
        P::Rect box;
        // Linear passes use one allocation per slot. Tiled passes
        // pack partial windows in the same allocation, in draw order.
        uint32_t pitch, offset, bytes;
        Coverage coverage;
    } slots[kSlots]{};
    P::Surface surface;
    P::Rect region, grid;
    uint32_t value;
    unsigned count = 0;
    uint64_t readbacks = 0;
    bool linear = false;

    void discard() {
        surface = {};
        count = 0;
    }

    // A linear grid already holds every pixel, including the uniform
    // stencil byte. Update only the affected spans after the PP retires.
    bool clear_rect(const P::Rect& r, uint32_t depth) {
        if (!linear || !count || !contains(grid, r) || !contains(region, r)) return false;
        const auto z = (value & 0xff000000u) | depth;
        for (unsigned i = 0; i < count; ++i) {
            const auto& s = slots[i];
            const auto& b = s.box;
            const unsigned y0 = r.y > b.y ? r.y : b.y;
            const unsigned y1 = r.y + r.h < b.y + b.h ? r.y + r.h : b.y + b.h;
            for (unsigned y = y0; y < y1; ++y) {
                auto* row = s.cpu + (y - b.y) * s.pitch + (r.x - b.x) * 4;
                for (unsigned x = 0; x < r.w; ++x) abi::wr_le32(row + x * 4, z);
            }
        }
        return true;
    }

    void store() {
        if (!surface.valid()) return;
        const auto pixel = gpu::splat(cpu_to_le32(value));
        for (unsigned y = 0; y < region.h; ++y) {
            auto* row = raster32::at(surface, region.x, region.y + y);
            unsigned x = 0;
            for (; x + 4 <= region.w; x += 4) __builtin_memcpy(row + 4 * x, &pixel, 16);
            for (; x < region.w; ++x) abi::wr_le32(row + 4 * x, value);
        }
        for (unsigned i = 0; i < count; ++i) {
            auto& s = slots[i];
            if (linear) {
                for (unsigned y = 0; y < s.box.h; ++y)
                    __builtin_memcpy(raster32::at(surface, s.box.x, s.box.y + y), s.cpu + y * s.pitch, s.pitch);
            } else {
                auto* data = slots[s.offset / kDmaSize].cpu + s.offset % kDmaSize;
                transfer(surface, data, s.box, s.pitch, s.coverage, true);
            }
            ++readbacks;
        }
        discard();
    }

    void bind(Commands& cmd, const Slot& slot) const {
        const auto base = slots[slot.offset / kDmaSize].physical + slot.offset % kDmaSize;
        for (unsigned off = 0; off < slot.bytes; off += kPageBytes)
            cmd.j.table[(kAperture - kGpuVa + off) / kPageBytes] = cpu_to_le32((base + off) | 7u);
        cmd.depth_va = kAperture;
    }

    bool rebind(Commands& cmd, const P::Rect& box) const {
        for (unsigned i = 0; i < count; ++i) {
            const auto& slot = slots[i];
            if (slot.box.x != box.x || slot.box.y != box.y) continue;
            if (slot.box.w != box.w || slot.box.h != box.h) return false;
            bind(cmd, slot);
            return true;
        }
        return false;
    }

    bool reserve(Commands& cmd, const P::Rect& box, unsigned pitch, const Coverage& coverage) {
        if (count == kSlots || !box.h || box.h > kWindow || !pitch || pitch > kWindow * 4) return false;
        // Writeback covers whole tiles. Start on a page boundary and
        // never let a logical window straddle two physical allocations.
        const unsigned rows = (box.h + kTileSize - 1) & ~(kTileSize - 1);
        const unsigned bytes = (rows * pitch + kPageBytes - 1) & ~(kPageBytes - 1);
        unsigned offset = count ? slots[count - 1].offset + slots[count - 1].bytes : 0;
        if (offset % kDmaSize + bytes > kDmaSize) offset += kDmaSize - offset % kDmaSize;
        auto& bank = slots[offset / kDmaSize];
        if (!bank.cpu) {
            uint64_t pa = 0, va = 0;
            if (!Mali400::allocate_window(*device.io, pa, va)) return false;
            bank.cpu = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
            bank.physical = uint32_t(pa);
        }
        auto& slot = slots[count];
        slot.offset = offset;
        slot.bytes = bytes;
        bind(cmd, slot);
        slot.box = box;
        slot.pitch = pitch;
        slot.coverage = coverage;
        return true;
    }
};

// For the first matching pass the PP can start from that same clear value.
struct ColorClear {
    P::Surface surface;
    P::Rect region;
    uint32_t rgba;
};
extern ColorClear color_clear;

extern Mali400 device;
extern RenderPass pass;
extern DepthCache depth_cache;
extern uint64_t vertex_draws, host_draws, pp_draws, pipe_draws, direct_frames;

P::Shader* pp_shader_create(FbDev* dev, const S::Module& ir);
void pp_shader_destroy(FbDev* dev, P::Shader* sh);

void mali_pipe_caps(FbDev* dev, abi::PipeCaps& c);
uint32_t mali_pipe_fmt_caps(FbDev* dev, abi::PipeFmt f);
bool mali_pipe_draw_supported(FbDev* dev, const P::State& st, const P::Draw& draw);
bool mali_pipe_draw(FbDev* dev, P::State& st, const P::Draw& draw);
bool mali_pipe_clear(FbDev* dev, P::State& st, const P::Clear& op);
bool mali_pipe_write(FbDev* dev, uint64_t dst, const void* data, uint32_t bytes);
bool mali_pipe_copy(FbDev* dev, uint64_t dst, uint64_t src, uint64_t bytes);
bool mali_sys_take(FbDev* dev, uint64_t bytes, uint64_t& off, uint8_t*& cpu);
void mali_sys_give(FbDev* dev, uint64_t off);
uint8_t* mali_sys_cpu(const FbDev* dev, uint64_t off, uint64_t bytes);
void mali_wait_idle(FbDev* dev);

void dma_barrier();
void init_job(Job& j);
void transfer(const P::Surface& s, uint8_t* dma, const P::Rect& box, uint32_t pitch,
              const Coverage& coverage, bool store);
bool overlaps(const P::Mem& m, uintptr_t start, uint64_t bytes);
bool uniform_stencil(const P::Surface& s, const P::Rect& r, uint32_t& value);
fb::FbDev::RasterResult present_tiles(FbDev* display, uintptr_t dst, uint32_t dst_pitch, const P::Rect& box);
void discard_host(FbDev* dev, uintptr_t start, uint64_t bytes);

// The two optional DE2 frames share the uncached DMA pool with retained
// tiles. Release idle windows before trying to find contiguous frames.
// Jobs are synchronous here. Never evict a tile with pending contents.
bool reclaim_tiles(FbDev*);
void status(FbDev* display, gpu::Vec<char>& out);
struct Writeback {
    uintptr_t start;
    uint32_t pitch;
    P::Rect rect;
    bool done = false, post = false;
};
Result post_tiles(FbDev*, uintptr_t, uint32_t, const P::Rect&);
bool finish_present(FbDev*, bool submit_vertices = false);
bool execute(FbDev* display, Writeback* copy = nullptr, bool continuing = false);
bool flush_pass(FbDev* display, bool slice_end, Writeback* copy, bool continuing = false);
bool flush(FbDev* display, bool slice_end = false);
bool resolve(FbDev* display, uintptr_t start, uint64_t bytes);
Result clear(FbDev* display, const P::State& st, const P::Clear& op);
bool shade(const P::State& st, const P::Draw& draw, const S::Io& input);
Result raster(FbDev* display, const P::State& st, const P::Draw& draw);
bool triangle_covers(unsigned x, unsigned y);
bool pixel_matches(uint32_t pixel, unsigned x, unsigned y, uint32_t clear);
bool depth_matches(uint32_t sample, unsigned x, unsigned y);
bool verify(Mali400& gpu);


} // namespace fb::mali
