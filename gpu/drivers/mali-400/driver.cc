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

namespace fb {
namespace {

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
constexpr uint32_t kDmaSize = abi::kDmaAllocMaxPages * kPageBytes;
constexpr uint32_t kHeap = kGpuVa + kDmaSize, kColor = kHeap + kDmaSize, kDepth = kColor + kDmaSize;
static_assert(kWindow * kWindow * 4 <= kDmaSize && 4 * kDmaSize <= 1u << 22);
// Leave room for two 256-wide windows in the PP streams. Host
// triangles use separate position, color and 16-bit index storage.
constexpr unsigned kMaxVertices = 3060;
static_assert(kMaxVertices % 3 == 0 && 2 * kWindow / kTileSize <= 32);

struct Reload {
    alignas(64) uint32_t state[16];
    alignas(64) uint32_t texture[16];
    alignas(64) uint32_t samplers[16];
};

struct Job {
    alignas(kPageBytes) uint32_t directory[kPageBytes / 4];
    alignas(kPageBytes) uint32_t table[kPageBytes / 4];
    alignas(kPageBytes) PlbuCommand plbu[48];
    alignas(64) uint32_t plb_addresses[kBlocks];
    alignas(32) uint32_t tiles[4 * (2 * kBlocks + 4)];
    alignas(64) uint32_t render_state[16];
    alignas(32) uint32_t clear_shader[8], reload_shader[8], fragment[8];
    Reload reload[2];
    alignas(64) uint32_t rect[2][4][4];
    alignas(64) uint32_t uv[4][2];
    alignas(64) uint8_t rect_indices[3];
    alignas(64) uint32_t state[16];
    alignas(64) uint32_t positions[kMaxVertices][4], colors[kMaxVertices][4];
    alignas(64) uint16_t indices[kMaxVertices];
    alignas(kPageBytes) uint8_t stack[2][kPageBytes];
    alignas(kPageBytes) uint8_t plb[kBlocks * 512];
};
static_assert(sizeof(Job) <= kDmaSize);

constexpr uint32_t address(size_t offset) { return kGpuVa + offset; }
constexpr uint32_t bits(float f) { return __builtin_bit_cast(uint32_t, f); }

void dma_barrier() {
#if defined(__aarch64__)
    asm volatile("dsb osh" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

struct Mali400 {
    volatile uint32_t* mmio;
    abi::IoRing* io;
    Job* job;
    uint8_t* color;
    uint8_t* depth;
    uint32_t directory;
    unsigned cores = 1;
    bool ready;
    bool halted = false;

    static bool allocate_window(abi::IoRing& ring, uint64_t& pa, uint64_t& va) {
        abi::Sqe alloc = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, kDmaSize, 0, 112);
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
    static constexpr unsigned kPoll = 64, kJobPoll = 8192, kTimeoutMs = 100;

    bool wait(abi::IoRing& ring, uint32_t reg, uint32_t mask, uint32_t expected) const {
        for (unsigned elapsed = 0; elapsed < kPoll + kTimeoutMs; ++elapsed) {
            if ((read(reg) & mask) == expected) return true;
            if (elapsed >= kPoll) usr::sleep_ms(ring, 1);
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

    // Keep our private directory attached for one synchronous sequence.
    // A completed soft reset makes the corresponding engine idle before
    // any command storage or aperture PTEs can be reused.
    struct Batch {
        Mali400& gpu;
        bool mapped = false;

        bool finish() {
            if (!mapped) return true;
            mapped = false;
            const bool ok = gpu.address_space(*gpu.io, 0);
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
        if (halted) return false;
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
            if (elapsed >= kJobPoll) usr::sleep_ms(ring, 1);
        }
        usr::KlogLine(ring).s("[mali400] job did not complete, status=").x(read(interrupt), 8)
            .s(" mmu=").x(read(mmu + 0x14), 8).s(" address=").x(read(mmu + 0x0c), 8);
        return false;
    }

    bool submit(abi::IoRing& ring, uint32_t plbu_bytes, uint32_t width, uint32_t height,
                uint32_t clear, bool write_depth, bool rgba, uint32_t clear_zs, uint32_t depth_va, unsigned active,
                uint32_t color_va, uint32_t color_pitch, uint32_t depth_pitch, uint32_t grid) {
        if (plbu_bytes) {
            const uint32_t plbu = address(offsetof(Job, plbu));
            const uint32_t gp_frame[] = {0, 0, plbu, plbu + plbu_bytes, kHeap, kHeap + kDmaSize};
            write_words(kGeometry, gp_frame);
            write(kGpCommand, 1u << 4); // Set the polygon list heap bounds.
            write(kGpCommand, 1u << 1); // Build the tile list, with no vertex job.
            constexpr uint32_t kGpErrors = (1u << 2) | (1u << 5) | (1u << 6) | (0x7u << 9) |
                                           (3u << 13) | (0x7u << 20);
            if (!complete_job(ring, kGpInterrupt, kGeometryMmu, 1u << 1, kGpErrors))
                return false;
            if (!flush_l2(ring)) return false;
        }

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
            pp_frame[0] = address(offsetof(Job, tiles) + i * sizeof(Job::tiles) / 2);
            pp_frame[12] = address(offsetof(Job, stack) + i * kPageBytes);
            write_words(base, pp_frame);
            write_words(base + 0x100, wb_color);
            if (write_depth) write_words(base + 0x200, wb_depth);
            else write(base + 0x200, 0);
            write(base + 0x300, 0);
            write(kPpControl + i * kPixelStride, 1u << 6);
        }
        constexpr uint32_t kPpErrors = (0x7u << 2) | (0xfu << 8);
        for (unsigned i = 0; i < active; ++i)
            if (!complete_job(ring, kPpInterrupt + i * kPixelStride, kPixelMmu + i * kMmuStride, 1u, kPpErrors))
                return false;
        return flush_l2(ring);
    }
};

Mali400 device{};

#include "drivers/mali-400/vertex_job.h"

constexpr uint32_t kAlways = 7, kAdd = 2, kOne = 11, kZero = 3;
constexpr uint32_t kReplaceColor = (kZero << 20) | (kOne << 16) | (kZero << 11) |
                                   (kOne << 6) | (kAdd << 3) | kAdd;

void init_job(Job& j) {
    for (unsigned i = 0; i < 8; ++i) {
        j.clear_shader[i] = cpu_to_le32(kClearProgram[i]);
        j.reload_shader[i] = cpu_to_le32(kReloadProgram[i]);
    }
    j.render_state[8] = cpu_to_le32(0xf008);
    j.render_state[9] = cpu_to_le32(address(offsetof(Job, clear_shader)));
    j.render_state[13] = cpu_to_le32(0x100);

    // SimpleFragment's identity output lowers to one PP interpolator load
    // into the RGBA output register. The third word is zero padding.
    constexpr uint32_t kWords = 3, kStop = 1u << 5, kVaryingSlot = 1u << 7;
    constexpr uint32_t kVec4 = 3u << 5, kDirectOffset = 15u << 10, kWriteRgba = 15u << 28;
    j.fragment[0] = cpu_to_le32(kWords | kStop | kVaryingSlot);
    j.fragment[1] = cpu_to_le32(kVec4 | kDirectOffset | kWriteRgba);
    j.state[2] = cpu_to_le32(0xfc000000u | kReplaceColor);
    j.state[4] = cpu_to_le32(0xffff0000u);
    j.state[5] = j.state[6] = cpu_to_le32(kAlways);
    j.state[8] = cpu_to_le32(0xf000u | (2u << 10) | kAlways);
    j.state[9] = cpu_to_le32(address(offsetof(Job, fragment)) | kWords);
    j.state[13] = cpu_to_le32(16u / 8u);
    for (unsigned i = 0; i < kMaxVertices; ++i) j.indices[i] = abi::cpu_to_le16(i);
    for (unsigned i = 0; i < 3; ++i) {
        j.rect_indices[i] = i;
        j.rect[0][i][3] = j.rect[1][i][3] = cpu_to_le32(bits(1));
    }
    for (unsigned i = 0; i < kBlocks; ++i)
        j.plb_addresses[i] = cpu_to_le32(address(offsetof(Job, plb)) + 512 * i);
}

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

struct Commands {
    Mali400& gpu;
    Job& j = *gpu.job;
    uint32_t next = 0;
    unsigned active = 1;
    uint32_t clear_zs = 0xffffffu, depth_va = kDepth;
    uint32_t color_va = kColor, color_pitch = 0, depth_pitch = 0, grid = 0;
    bool reuse_bins = false;

    void emit(uint32_t value, uint32_t opcode) {
        j.plbu[next++] = {cpu_to_le32(value), cpu_to_le32(opcode)};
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
        // The two independent PP streams share a read-only set of bins.
        // Give each tile to exactly one core, alternating even for sparse rows.
        uint32_t* stream[] = {j.tiles, j.tiles + sizeof(j.tiles) / (2 * sizeof(uint32_t))};
        unsigned n = 0;
        for (unsigned y = 0; y < rows; ++y) {
            uint32_t row = coverage ? coverage->rows[y] : ~0u >> (32 - cols);
            for (; row; row &= row - 1) {
                const unsigned x = x0 / kTileSize + __builtin_ctz(row), ty = y0 / kTileSize + y;
                const uint32_t block = address(offsetof(Job, plb)) + 512 * ((ty >> sy) * bx + (x >> sx));
                auto& end = stream[n++ % gpu.cores];
                end[1] = cpu_to_le32(0xb8000000u | x | (ty << 8));
                end[2] = cpu_to_le32(0xe0000002u | (block >> 3));
                end[3] = cpu_to_le32(0xb0000000u);
                end += 4;
            }
        }
        active = n < gpu.cores ? n : gpu.cores;
        for (unsigned i = 0; i < active; ++i) {
            auto* end = stream[i];
            end[1] = cpu_to_le32(0xbc000000u);
            end[2] = end[3] = 0;
        }
        emit(0, 0x10000107);
        emit(bits(w), 0x10000108);
        emit(0, 0x10000105);
        emit(bits(h), 0x10000106);
        const P::Rect sc = ww ? vertex.clip : P::Rect{0, 0, w, h};
        emit((sc.x << 30) | ((sc.y + sc.h - 1) << 15) | sc.y,
             0x70000000u | ((sc.x + sc.w - 1) << 13) | (sc.x >> 2));
        emit(0, 0x1000010e);
        emit(bits(1), 0x1000010f);
    }

    // The PP tile buffer starts empty for every job. Reload the old contents
    // with nearest, unnormalized fetches before testing or replacing fragments.
    void reload(uint32_t w, uint32_t h, bool z, bool rgba, uint32_t color_src = kColor, uint32_t x = 0) {
        // Present uses two equal-width color rectangles instead of color
        // and depth. Both sample the same unnormalized texture coordinates.
        const unsigned slot = z || x;
        auto& r = j.reload[slot];
        auto& rect = j.rect[slot];
        const uint32_t base = address(offsetof(Job, reload) + slot * sizeof(Reload));
        const uint32_t pos = address(offsetof(Job, rect) + slot * sizeof(rect)), src = z ? kDepth : color_src;
        rect[0][0] = cpu_to_le32(bits(x + w));
        rect[1][0] = rect[2][0] = cpu_to_le32(bits(x));
        j.uv[0][0] = cpu_to_le32(bits(w));
        rect[2][1] = j.uv[2][1] = cpu_to_le32(bits(h));
        constexpr uint32_t kZ24S8Reload = 0x32, kRgba8888 = 0x16, kSwapRB = 1u << 7;
        const uint32_t fmt = z ? kZ24S8Reload : kRgba8888 | (rgba ? kSwapRB : 0u);
        r.texture[0] = cpu_to_le32(fmt | (w * 4 << 16));
        r.texture[1] = cpu_to_le32((1u << 7) | (1u << 10)); // Unnormalized 2D.
        r.texture[2] = cpu_to_le32((1u << 8) | (3u << 11) | (1u << 13) | (1u << 16) | (1u << 19) | (w << 22));
        r.texture[3] = cpu_to_le32((h << 3) | (1u << 16));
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
                j.positions[i][k] = cpu_to_le32(bits(p[k]));
                j.colors[i][k] = cpu_to_le32(bits(v[i].value[k]));
            }
        }
        draw(count, func, write_z, 0);
    }

    void draw(unsigned count, abi::PipeCompare func, bool write_z, uint32_t cull, bool native = false) {
        // PipeCompare has the Utgard ordering, NEVER through ALWAYS.
        j.state[3] = cpu_to_le32(uint32_t(write_z) | (uint32_t(func) << 1) | (3u << 4));
        const uint32_t pos = native ? VertexJob::kPosition : address(offsetof(Job, positions));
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
                              clear_zs, depth_va, active, color_va, color_pitch, depth_pitch ? depth_pitch : color_pitch, grid);
        });
    }
};

// Host surfaces can be scanout memory or ordinary server allocations with
// no DMA page list. Only transfer the clipped draw region.
void transfer(const P::Surface& s, uint8_t* dma, const P::Rect& box, uint32_t pitch,
              const Coverage& coverage, bool store) {
    for (unsigned y = 0; y < box.h; y += kTileSize) {
        uint32_t row = coverage.rows[y / kTileSize];
        while (row) {
            const unsigned first = __builtin_ctz(row);
            const unsigned last = first + __builtin_ctz(~(row >> first));
            row &= ~0u << last;
            const unsigned x = first * kTileSize;
            const unsigned end = last * kTileSize;
            const unsigned bytes = 4 * ((end < box.w ? end : box.w) - x);
            for (unsigned i = y; i < y + kTileSize && i < box.h; ++i) {
                auto* host = raster32::at(s, box.x + x, box.y + i);
                auto* tile = dma + i * pitch + 4 * x;
                if (store) __builtin_memcpy(host, tile, bytes);
                else __builtin_memcpy(tile, host, bytes);
            }
        }
    }
}

// Each batch owns the post-transform vertices. Only linear render
// attachments remain live, until the next conflicting access or slice end.
struct RenderPass {
    P::Surface color, zs;
    P::Rect box;
    abi::PipeCompare compare;
    bool write_z;
    gpu::sw::RasterBatch batch;

    static bool same(const P::Surface& a, const P::Surface& b) {
        return a.mem.vram == b.mem.vram && a.pitch == b.pitch && a.fmt == b.fmt &&
               a.width == b.width && a.height == b.height;
    }

    bool compatible(const P::Surface& c, const P::Surface& depth, abi::PipeCompare func, bool write,
                    const gpu::sw::RasterBatch& next) const {
        const auto& a = batch.clip;
        const auto& b = next.clip;
        return same(color, c) && same(zs, depth) && compare == func && write_z == write &&
               a.x == b.x && a.y == b.y && a.w == b.w && a.h == b.h &&
               batch.vertices.size() + next.vertices.size() <= kMaxVertices;
    }
};

RenderPass pass{};

bool overlaps(const P::Mem& m, uintptr_t start, uint64_t bytes) {
    return m.size && bytes && (start <= m.vram ? m.vram - start < bytes : start - m.vram < m.size);
}

bool contains(const P::Rect& outer, const P::Rect& inner) {
    return inner.x >= outer.x && inner.y >= outer.y && inner.x + inner.w <= outer.x + outer.w &&
           inner.y + inner.h <= outer.y + outer.h;
}

// A constant plane can start in the PP clear registers without a texture
// upload. Check every relevant bit, including stencil for packed Z.
bool uniform_stencil(const P::Surface& s, const P::Rect& r, uint32_t& value) {
    constexpr uint32_t mask = 0xff000000u;
    value = abi::rd_le32(raster32::at(s, r.x, r.y));
    const auto expected = gpu::splat(cpu_to_le32(value));
    for (unsigned y = 0; y < r.h; ++y) {
        const auto* row = raster32::at(s, r.x, r.y + y);
        gpu::VU different{};
        unsigned x = 0;
        for (; x + 4 <= r.w; x += 4) {
            gpu::VU pixels;
            __builtin_memcpy(&pixels, row + 4 * x, 16);
            different |= pixels ^ expected;
        }
        if ((different[0] | different[1] | different[2] | different[3]) & cpu_to_le32(mask)) return false;
        for (; x < r.w; ++x) if ((abi::rd_le32(row + x * 4) ^ value) & mask) return false;
    }
    return true;
}

// Keep the last clear and its depth writes in GPU memory. A later clear
// often replaces them before the CPU or a shader needs linear pixels.
// Rebind a single aperture while the engines are idle between jobs. Slots
// are allocated on demand. Allow a 2048 by 1280 grid, then spill to linear memory.
struct DepthCache {
    static constexpr unsigned kSlots = (2048 / kWindow) * (1280 / kWindow);
    static constexpr uint32_t kAperture = kDepth + kDmaSize;
    static_assert(kAperture + kDmaSize <= kGpuVa + (1u << 22));
    struct Slot {
        uint8_t* cpu;
        uint32_t physical;
        P::Rect box;
        uint32_t pitch;
        Coverage coverage;
    } slots[kSlots]{};
    P::Surface surface;
    P::Rect region;
    uint32_t value;
    unsigned count = 0;
    uint64_t readbacks = 0;

    void discard() {
        surface = {};
        count = 0;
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
            transfer(surface, s.cpu, s.box, s.pitch, s.coverage, true);
            ++readbacks;
        }
        discard();
    }

    bool reserve(Commands& cmd, const P::Rect& box, unsigned pitch, const Coverage& coverage) {
        if (count == kSlots) return false;
        auto& slot = slots[count];
        if (!slot.cpu) {
            uint64_t pa = 0, va = 0;
            if (!Mali400::allocate_window(*device.io, pa, va)) return false;
            slot.cpu = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
            slot.physical = uint32_t(pa);
        }
        for (unsigned off = 0; off < kDmaSize; off += kPageBytes)
            cmd.j.table[(kAperture - kGpuVa + off) / kPageBytes] = cpu_to_le32((slot.physical + off) | 7u);
        cmd.depth_va = kAperture;
        slot.box = box;
        slot.pitch = pitch;
        slot.coverage = coverage;
        return true;
    }
};

DepthCache depth_cache{};

// For the first matching pass the PP can start from that same clear value.
struct ColorClear {
    P::Surface surface;
    P::Rect region;
    uint32_t rgba;
} color_clear{};

#include "drivers/mali-400/present.h"

uint64_t vertex_draws, host_draws, direct_frames;

void status(FbDev* display, gpu::Vec<char>& out) {
    auto field = [&](const char* key, uint64_t value) {
        char buf[24];
        (void)out.append(key, usr::cstr_len(key));
        (void)out.append(buf, usr::append_uint(buf, 0, value));
    };
    field(" pp=", device.cores);
    field(" gp_vs=", vertex_draws);
    field(" host_vs=", host_draws);
    field(" geo_hits=", vertex.hits);
    field(" geo_uploads=", vertex.uploads);
    field(" fb_dma=", display->fb_dma != 0);
    field(" scanout_dma=", display->scanout_dma != 0);
    field(" direct_frames=", direct_frames);
    field(" color_readbacks=", color_readbacks);
    field(" depth_readbacks=", depth_cache.readbacks);
}

bool execute(FbDev* display) {
    const auto& batch = pass.batch;
    const auto& box = pass.box;
    const auto& c = pass.color;
    const auto& zs = pass.zs;
    const bool z = zs.valid(), write_z = pass.write_z, rgba = c.fmt == abi::PipeFmt::kR8G8B8A8Unorm;
    const bool cleared = RenderPass::same(c, color_clear.surface) && contains(color_clear.region, box);
    auto& cache = depth_cache;
    if (z && (cache.count || !RenderPass::same(zs, cache.surface) || !contains(cache.region, box))) cache.store();
    auto* target = retain_color(c, cleared && contains(batch.clip, color_clear.region));
    const auto area = target ? target->region : box;
    const bool native = vertex.draws != 0;
    DirectFrame frame;
    const bool direct = native && target && frame.bind(device, *display, c, area);
    if (direct) {
        target->discard();
        target = nullptr;
    }
    Mali400::Batch jobs{device};
    if (native && !vertex.run(device, &jobs)) {
        display->hw_info = "mali400-vertex-failed";
        device.ready = false;
        return false;
    }
    bool binned = false;
    for (unsigned y = 0; y < area.h; y += kWindow) {
        for (unsigned x = 0; x < area.w; x += kWindow) {
            const P::Rect r{area.x + x, area.y + y, area.w - x < kWindow ? area.w - x : kWindow,
                            area.h - y < kWindow ? area.h - y : kWindow};
            const unsigned w = (r.w + 15) & ~15u, h = (r.h + 15) & ~15u;
            Coverage coverage;
            if (native) {
                // Direct writeback must also clear every empty tile.
                if (!direct && !vertex.intersects(x, y, w, h)) continue;
                for (unsigned i = 0; i < h / kTileSize; ++i) coverage.rows[i] = (1u << (w / kTileSize)) - 1;
            } else if (!coverage.mark(batch, r.x, r.y, r.w, r.h)) continue;
            Commands cmd{device};
            if (target && !target->bind(cmd, r)) {
                target->store();
                target = nullptr;
            }
            if (native) cmd.begin(area.w, area.h, nullptr, x, y, w, h);
            else cmd.begin(w, h, target ? nullptr : &coverage);
            if (!cleared) {
                transfer(c, device.color, r, w * 4, coverage, false);
                cmd.reload(w, h, false, rgba);
            }
            if (z && (native || cache.surface.valid())) {
                cmd.clear_zs = cache.value;
                if (write_z && cache.surface.valid() && !cache.reserve(cmd, r, w * 4, coverage)) cache.store();
            } else if (z) {
                transfer(zs, device.depth, r, w * 4, coverage, false);
                cmd.reload(w, h, true, false);
            }
            if (native) {
                // Only this window's tiles occur in either PP stream. Bias
                // the writeback addresses to their global tile coordinates.
                const unsigned offset = (y * w + x) * 4;
                cmd.depth_pitch = w * 4;
                cmd.color_pitch = direct ? c.pitch : w * 4;
                cmd.color_va = direct ? DirectFrame::kVa : cmd.color_va - offset;
                cmd.depth_va -= offset;
                cmd.reuse_bins = binned;
                cmd.draw(vertex.indices, pass.compare, write_z, vertex.cull, true);
                binned = true;
            } else cmd.triangles(batch.vertices.data(), batch.vertices.size(), r.x, r.y, pass.compare, write_z);
            if (!cmd.run(native ? area.w : w, native ? area.h : h, write_z, rgba,
                         cleared ? color_clear.rgba : 0, &jobs)) {
                display->hw_info = "mali400-job-failed";
                device.ready = false;
                return false;
            }
            if (target) ++target->count;
            else if (!direct) {
                transfer(c, device.color, r, w * 4, coverage, true);
                ++color_readbacks;
            }
            if (write_z && cache.surface.valid()) ++cache.count;
            else if (write_z) {
                transfer(zs, device.depth, r, w * 4, coverage, true);
                ++cache.readbacks;
            }
        }
    }
    if (!jobs.finish()) {
        display->hw_info = "mali400-mmu-failed";
        device.ready = false;
        return false;
    }
    if (direct) ++direct_frames;
    return true;
}

bool flush(FbDev* display, bool slice_end = false) {
    // Large streams split between draws. All vertex inputs, programs and
    // uniforms have already been copied. Only unshared, offscreen BOs can
    // remain pending until presentation or a conflicting access.
    if (slice_end && vertex.draws) {
        for (const auto& t : colors)
            if (t.surface.valid() && RenderPass::same(pass.color, t.surface)) return true;
    }
    if (!vertex.draws && pass.batch.vertices.empty()) {
        // Creating a client buffer may end an otherwise empty command
        // stream. A private, unmapped clear is still valid after that.
        const auto& m = color_clear.surface.mem;
        if (m.size <= kPageBytes || overlaps(m, reinterpret_cast<uintptr_t>(display->pixels), display->fb_bytes))
            color_clear.surface = {};
        return true;
    }
    const bool ok = execute(display);
    if (ok) vertex_draws += vertex.draws;
    vertex.clear();
    color_clear.surface = {};
    pass.batch.vertices.clear();
    return ok;
}

bool resolve(FbDev* display, uintptr_t start, uint64_t bytes) {
    if ((vertex.draws || !pass.batch.vertices.empty()) && (overlaps(pass.color.mem, start, bytes) || overlaps(pass.zs.mem, start, bytes)) &&
        !flush(display)) return false;
    resolve_colors(start, bytes);
    if (overlaps(color_clear.surface.mem, start, bytes)) color_clear.surface = {};
    if (overlaps(depth_cache.surface.mem, start, bytes)) depth_cache.store();
    return true;
}

Result clear(FbDev* display, const P::State& st, const P::Clear& op) {
    const auto& z = st.zs;
    // Client-mapped depth surfaces can be modified without bo_view.
    // The server only permits such surfaces in its one-page SHM path.
    if (!device.ready || !raster32::valid_surface(z) || z.fmt != abi::PipeFmt::kZ24UnormS8Uint ||
        P::target_samples(st) != 1 || st.stencil.valid() || !(op.mask & abi::kPipeClearDepth) ||
        (!(op.mask & abi::kPipeClearNoMasks) && !st.ds.depth_write) || (op.mask & abi::kPipeClearStencil) ||
        z.mem.size <= kPageBytes) return Result::kDeclined;
    P::Rect r{0, 0, z.width, z.height};
    if (st.scissor_en) {
        const auto& sc = st.scissor;
        if (!sc.w || !sc.h || sc.x >= r.w || sc.y >= r.h || sc.w > r.w - sc.x || sc.h > r.h - sc.y)
            return Result::kDeclined;
        r = sc;
    }
    if (!flush(display)) return Result::kFailed;
    auto& cache = depth_cache;
    uint32_t stencil;
    if (RenderPass::same(z, cache.surface) && contains(cache.region, r) && contains(r, cache.region)) {
        stencil = cache.value;
    } else {
        cache.store();
        if (!uniform_stencil(z, r, stencil)) return Result::kDeclined;
    }
    // Other aspects use the same packing and write masks as software draws.
    color_clear.surface = {};
    prepare_color_clear(st, op, r);
    if (op.mask & abi::kPipeClearColor) {
        P::Clear color = op;
        color.mask &= ~abi::kPipeClearDepth;
        const auto& c = st.color[0];
        uint8_t pixel[16];
        if (st.ncolor == 1 && c.width == z.width && c.height == z.height &&
            (c.fmt == abi::PipeFmt::kB8G8R8A8Unorm || c.fmt == abi::PipeFmt::kR8G8B8A8Unorm) &&
            ((op.mask & abi::kPipeClearNoMasks) || st.blend[0].color_mask == 15) &&
            gpu::sw::sw_pack_clear(abi::PipeFmt::kR8G8B8A8Unorm, color, pixel))
            color_clear = {c, r, abi::rd_le32(pixel)};
        if ((!color_clear.surface.valid() || !defer_color(display, c, color)) &&
            !gpu::sw::sw_pipe_clear(nullptr, UINT64_MAX, st, color)) return Result::kFailed;
    }
    cache.surface = z;
    cache.region = r;
    cache.value = (stencil & 0xff000000u) | gpu::sw::unorm24(op.depth);
    cache.count = 0;
    return Result::kSubmitted;
}

// Accept a cleared pass only when all of its geometry can remain in
// GP output buffers through binning. Unsupported state uses shared T&L.
bool shade(const P::State& st, const P::Draw& draw, const S::Io& input) {
    const auto& c = st.color[0];
    const auto& area = color_clear.region;
    const auto& vp = st.vp;
    const bool z = st.ds.depth_test && st.zs.valid();
    const auto depth = z ? st.zs : P::Surface{};
    const auto func = z ? st.ds.depth_func : abi::PipeCompare::kAlways;
    const bool write = z && st.ds.depth_write;
    if (!vertex.ready || !pass.batch.vertices.empty() || !st.vs_ir || !gpu::sw::can_prepare_triangles(st, draw) ||
        !RenderPass::same(c, color_clear.surface) || !area.w || !area.h || area.w > 4096 || area.h > 4096 ||
        (z && (depth_cache.count || !RenderPass::same(depth, depth_cache.surface) || !contains(depth_cache.region, area))) ||
        (st.rs.flags & abi::kPipeRsTwoSide) || input.interp == S::Interp::kNoPerspective ||
        vertex.draws == VertexJob::kDraws) return false;
    const auto sc = st.scissor_en ? st.scissor : P::Rect{0, 0, c.width, c.height};
    if (sc.x != area.x || sc.y != area.y || sc.w != area.w || sc.h != area.h || !(vp.w > 0 && (vp.h > 0 || vp.h < 0) &&
        vp.znear >= 0 && vp.znear <= 1 && vp.zfar >= 0 && vp.zfar <= 1)) return false;
    namespace fm = gpu::fmath;
    const float x0 = fm::max(0, fm::ceil(vp.x - 0.5f) - area.x);
    const float y0 = fm::max(0, fm::ceil(fm::min(vp.y, vp.y + vp.h) - 0.5f) - area.y);
    const float x1 = fm::min(float(area.w), fm::ceil(vp.x + vp.w - 0.5f) - area.x);
    const float y1 = fm::min(float(area.h), fm::ceil(fm::max(vp.y, vp.y + vp.h) - 0.5f) - area.y);
    if (!(x0 < x1 && y0 < y1)) return false;
    const P::Rect clip{uint32_t(x0), uint32_t(y0), uint32_t(x1 - x0), uint32_t(y1 - y0)};
    const bool ccw = st.rs.flags & abi::kPipeRsFrontCcw;
    uint32_t cull = 0;
    if (st.rs.cull == abi::PipeCull::kBack) cull = ccw ? 0x20000 : 0x40000;
    if (st.rs.cull == abi::PipeCull::kFront) cull = ccw ? 0x40000 : 0x20000;
    if (st.rs.cull == abi::PipeCull::kFrontAndBack) return false;
    if (vertex.draws && (vertex.cull != cull || !RenderPass::same(pass.zs, depth) || pass.compare != func ||
        pass.write_z != write || !contains(vertex.clip, clip) || !contains(clip, vertex.clip))) return false;
    const bool flat = input.interp == S::Interp::kFlat ||
                      (input.sem == S::Sem::kColor && (st.rs.flags & abi::kPipeRsFlatShade));
    static mali::Inputs in;
    static gp::Compiler variants[2];
    auto& compiler = variants[flat];
    auto& cache = vertex.resident;
    P::GeometryKey key;
    const bool cacheable = key.capture(st, draw, flat) &&
                           (vertex.draws < cache.size() || cache.resize(vertex.draws + 1));
    auto* entry = vertex.draws < cache.size() ? &cache[vertex.draws] : nullptr;
    const bool hit = cacheable && entry->valid && entry->key == key;
    gp::AttributeBounds measured;
    if (!hit && (!in.prepare(st, draw, flat, VertexJob::kCapacity - vertex.indices) ||
                 !measured.measure(in, flat) || !vertex.reserve(device, in.data.size() * sizeof(float)))) return false;
    const auto& attributes = hit ? entry->attributes : measured;
    const unsigned n = hit ? entry->vertices : in.data.size() / (attributes.attribs * 4);
    if (n > VertexJob::kCapacity - vertex.vertices || !compiler.compile(st, attributes, input, flat, area)) return false;
    if (!vertex.draws) {
        pass.color = c;
        pass.zs = depth;
        pass.compare = func;
        pass.write_z = write;
        pass.box = pass.batch.clip = area;
        vertex.cull = cull;
        vertex.clip = clip;
    }
    for (unsigned k = 0; k < 2; ++k) vertex.bounds[vertex.draws][k] = compiler.bounds[k];
    if (hit) {
        vertex.indices += entry->indices;
        ++vertex.hits;
    } else {
        for (unsigned i : in.indices) vertex.mem->elements[vertex.indices++] = abi::cpu_to_le16(vertex.vertices + i);
        if (entry) {
            if (!cacheable || !entry->valid || entry->vertices != n || entry->attributes.attribs != attributes.attribs ||
                entry->indices != in.indices.size()) cache.resize(vertex.draws + 1);
            entry->valid = cacheable;
            if (cacheable) {
                entry->key = key;
                entry->attributes = measured;
                entry->vertices = n;
                entry->indices = in.indices.size();
            }
        }
        ++vertex.uploads;
    }
    vertex.append(compiler.program, compiler.words, compiler.nwords, hit ? nullptr : in.data.data(), attributes.attribs, n);
    return true;
}

Result raster(FbDev* display, const P::State& st, const P::Draw& draw) {
    using F = abi::PipeFmt;
    const auto& c = st.color[0];
    const bool rgba = c.fmt == F::kR8G8B8A8Unorm, z = st.ds.depth_test && st.zs.valid();
    const auto& blend = st.blend[0];
    S::SimpleFragment fs;
    if (!device.ready || !st.fs_ir || st.ncolor != 1 || !raster32::valid_surface(c) ||
        (!rgba && c.fmt != F::kB8G8R8A8Unorm) || blend.enable || blend.logic || blend.color_mask != 15 ||
        st.ds.stencil || st.ds.bounds || (z && (!raster32::valid_surface(st.zs) || st.zs.fmt != F::kZ24UnormS8Uint ||
        st.zs.width != c.width || st.zs.height != c.height)) ||
        !fs.match(*st.fs_ir) || fs.sampler != S::kNoRel) return Result::kDeclined;

    if (shade(st, draw, st.fs_ir->inputs[fs.input])) return Result::kSubmitted;
    if (vertex.draws && !flush(display)) return Result::kFailed;
    gpu::sw::RasterBatch batch;
    batch.input = fs.input;
    batch.limit = kMaxVertices;
    P::Rect box;
    if (!gpu::sw::prepare_triangles(st, draw, batch) || !raster32::bounds(batch, box) ||
        box.x + box.w > c.width || box.y + box.h > c.height) return Result::kDeclined;

    // Keep the entire clipped pass in range of every window's local coordinates.
    const auto& clip = batch.clip;
    if (clip.w > 4096 || clip.h > 4096) return Result::kDeclined;
    for (const auto& v : batch.vertices) {
        if (!(v.x >= float(clip.x + clip.w) - 4096 && v.x < float(clip.x) + 4096 &&
              v.y >= float(clip.y + clip.h) - 4096 && v.y < float(clip.y) + 4096 &&
              v.inv_w > 0 && gpu::fmath::isfinite(v.inv_w))) return Result::kDeclined;
    }
    const P::Surface depth = z ? st.zs : P::Surface{};
    const auto func = z ? st.ds.depth_func : abi::PipeCompare::kAlways;
    const bool write = z && st.ds.depth_write;
    auto& vertices = pass.batch.vertices;
    if (!vertices.empty() && !pass.compatible(c, depth, func, write, batch) && !flush(display)) return Result::kFailed;
    if (vertices.empty()) {
        pass.color = c;
        pass.zs = depth;
        pass.compare = func;
        pass.write_z = write;
        pass.box = box;
        pass.batch.clip = clip;
        vertices = static_cast<gpu::Vec<Vertex>&&>(batch.vertices);
    } else {
        if (!vertices.append(batch.vertices.data(), batch.vertices.size())) return Result::kDeclined;
        auto& r = pass.box;
        const unsigned x1 = r.x + r.w > box.x + box.w ? r.x + r.w : box.x + box.w;
        const unsigned y1 = r.y + r.h > box.y + box.h ? r.y + r.h : box.y + box.h;
        if (box.x < r.x) r.x = box.x;
        if (box.y < r.y) r.y = box.y;
        r.w = x1 - r.x;
        r.h = y1 - r.y;
    }
    ++host_draws;
    return Result::kSubmitted;
}

bool triangle_covers(unsigned x, unsigned y) {
    return x >= 2 && y >= 2 && x + y < 15;
}

bool pixel_matches(uint32_t pixel, unsigned x, unsigned y, uint32_t clear) {
    if (!triangle_covers(x, y)) return pixel == clear;

    // The triangle legs span 12 pixels. Use twice the barycentric numerators for pixel centres.
    const unsigned green = 2 * (x - 2) + 1, blue = 2 * (y - 2) + 1;
    const unsigned weights[] = {24 - green - blue, green, blue};
    if ((pixel >> 24) != 255) return false;
    for (unsigned channel = 0; channel < 3; ++channel) {
        const unsigned actual = (pixel >> (8 * channel)) & 0xff;
        const unsigned expected = (weights[channel] * 255 + 12) / 24;
        if (actual + 1 < expected || actual > expected + 1) return false;
    }
    return true;
}

bool depth_matches(uint32_t sample, unsigned x, unsigned y) {
    if (!triangle_covers(x, y)) return sample == 0x00ffffff;
    return sample == 0x003fffff || sample == 0x00400000; // Z=1/4, allowing UNORM rounding.
}

// Use separate submissions to catch stale color, depth or page tables.
bool verify(Mali400& gpu) {
    auto& ring = *gpu.io;
    if (!gpu.reset_engines(ring) || !gpu.flush_l2(ring) || !gpu.allocate(ring)) return false;
    gpu.write(kL2 + 0x1c, 3);
    gpu.write(kL2 + 0x18, 0x1c);
    init_job(*gpu.job);
    if (!verify_present(gpu)) return false;
    usr::KlogLine(ring).s("[mali400] copy test partial=").u(partial_height);
    vertex.ready = vertex.verify(gpu);
    usr::KlogLine(ring).s("[mali400] vertex processor=").u(vertex.ready);
    constexpr uint32_t clear = 0xc35a5a5au;
    // Exercise both writeback units, a gap in the tile list, channel
    // order and a nonzero clear stencil before enabling rasterization.
    Coverage sparse;
    sparse.rows[0] = 5;
    Commands pair{gpu};
    pair.begin(48, 16, &sparse);
    pair.clear_zs = 0xa53fffffu;
    if (!pair.run(48, 16, true, false, 0xff123456u)) return false;
    for (unsigned i = 0; i < 48 * 16; ++i) {
        const bool active = i % 48 / 16 != 1;
        if (abi::rd_le32(gpu.color + 4 * i) != (active ? 0xff563412u : 0u) ||
            abi::rd_le32(gpu.depth + 4 * i) != (active ? pair.clear_zs : 0u)) return false;
    }
    Commands first{gpu};
    first.begin(16, 16);
    if (!first.run(16, 16, true, true, clear)) return false;
    for (unsigned i = 0; i < 256; ++i)
        if (abi::rd_le32(gpu.color + 4 * i) != clear || abi::rd_le32(gpu.depth + 4 * i) != 0xffffff) return false;
    for (unsigned i = 0; i < 256; ++i) abi::wr_le32(gpu.depth + 4 * i, (i << 24) | 0xffffffu);
    Vertex v[] = {{14, 2, 0.25f, 1, {0, 1, 0, 1}}, {2, 2, 0.25f, 1, {1, 0, 0, 1}},
                  {2, 14, 0.25f, 1, {0, 0, 1, 1}}};
    for (unsigned pass = 0; pass < 2; ++pass) {
        Commands cmd{gpu};
        cmd.begin(16, 16);
        cmd.reload(16, 16, false, true);
        cmd.reload(16, 16, true, false);
        cmd.triangles(v, 3, 0, 0, abi::PipeCompare::kLess, true);
        if (!cmd.run(16, 16, true, true)) return false;
        unsigned pixels = 0, depth = 0;
        for (unsigned i = 0; i < 256; ++i) {
            pixels += pixel_matches(abi::rd_le32(gpu.color + 4 * i), i % 16, i / 16, clear);
            const uint32_t zs = abi::rd_le32(gpu.depth + 4 * i);
            depth += (zs >> 24) == i && depth_matches(zs & 0xffffffu, i % 16, i / 16);
        }
        usr::KlogLine(ring).s("[mali400] pass=").u(pass).s(" color=").u(pixels).s("/256 depth=").u(depth)
            .s("/256 sample=").x(abi::rd_le32(gpu.color + 340), 8).s(" z=").x(abi::rd_le32(gpu.depth + 340), 8)
            .s(" outside=").x(abi::rd_le32(gpu.color), 8).s(" z=").x(abi::rd_le32(gpu.depth), 8);
        if (pixels != 256 || depth != 256) return false;
        for (auto& vert : v) {
            vert.z = 0.75f;
            vert.value[0] = vert.value[2] = 0;
            vert.value[1] = 1;
        }
    }
    return true;
}

} // namespace

void attach_mali400(abi::IoRing& ring, FbDev& display) {
    for (uint32_t i = 0;; ++i) {
        abi::PlatformDevInfo info{};
        abi::Sqe map = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info),
                                    sizeof(info), abi::kDevMapPlatform, 110);
        map.aux[0] = i;
        const int32_t rc = usr::ring_call(ring, map);
        if (rc == abi::kErrNoEnt) return;
        if (rc != 0 || info.kind != abi::kPlatformMali400 ||
            info.mmio_size < kPixelVersion + sizeof(uint32_t)) continue;
        auto& gpu = device;
        gpu.mmio = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.mmio_va));
        gpu.io = &ring;
        if (!gpu.power_on(ring)) {
            usr::KlogLine(ring).s("[mali400] PMU power-up failed");
            return;
        }
        const uint32_t gp = gpu.read(kGeometryVersion), pp = gpu.read(kPixelVersion);
        if (gp >> 16 != 0x0b07u || pp >> 16 != 0xcd07u) {
            usr::KlogLine(ring).s("[mali400] unexpected core versions gp=").x(gp, 8).s(" pp=").x(pp, 8);
            return;
        }
        if (info.mmio_size >= kPixelVersion + kPixelStride + sizeof(uint32_t) &&
            gpu.read(kPixelVersion + kPixelStride) == pp) gpu.cores = 2;
        usr::KlogLine(ring).s("[mali400] found Utgard core versions gp=").x(gp, 8).s(" pp=").x(pp, 8)
            .s(" pixel processors=").u(gpu.cores);
        display.hw_info = "mali400-detected";
        if (verify(gpu)) {
            gpu.ready = true;
            display.hw_info = "mali400-raster";
            display.pipe_raster = raster;
            display.pipe_raster_present = present_tiles;
            display.hw_status = status;
            display.pipe_raster_flush = flush;
            display.pipe_resolve_host = resolve;
            display.pipe_raster_clear = clear;
            display.pipe_discard_host = [](FbDev* dev, uintptr_t start, uint64_t bytes) {
                // The other attachment can survive this buffer's release.
                if (vertex.draws && (overlaps(pass.color.mem, start, bytes) || overlaps(pass.zs.mem, start, bytes)))
                    (void)flush(dev);
                if (overlaps(color_clear.surface.mem, start, bytes)) color_clear.surface = {};
                discard_colors(start, bytes);
                if (overlaps(depth_cache.surface.mem, start, bytes)) depth_cache.discard();
            };
            display.hw_3d_accel = true;
            display.hw_depth24 = true;
        } else usr::KlogLine(ring).s("[mali400] raster verification failed");
        return;
    }
}

} // namespace fb
