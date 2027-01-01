// Intel Poulsbo MSVDX H.264 decoder & hardware NV12 overlay integration into gpu::video::Decoder.
//
// Ported 1:1 from intel-poulsbo/driver/gma500/msvdx.c and driver/va/{psb_H264.c,psb_cmdbuf.c,psb_overlay.c}.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "poulsbo_internal.h"
#include "core/mem.h"
#include "drivers/common/firmware.h"
#include "drivers/pvr-sgx/mmu.h"
#include "msvdx.h"
#include "msvdx_h264.h"
#include "msvdx_overlay.h"
#include "video/decode.h"
#include "video/nv12.h"

namespace fb::poulsbo {

namespace {

using namespace gpu::video;

// Fixed MSVDX virtual address space layout inside 0x4F000000..0x5FFFFFFF:
//   0x4F000000..0x4F1FFFFF : RENDEC CCB0 (2 MiB)
//   0x4F400000..0x4F47FFFF : RENDEC CCB1 (512 KiB)
//   0x50000000             : H.264 VLC table (4 KiB)
//   0x50010000             : H.264 intra reference cache (512 KiB)
//   0x500A0000             : H.264 preload save/restore buffer (4 KiB)
//   0x500B0000             : Command stream + LLDMA descriptors (32 KiB)
//   0x50100000             : Bitstream staging buffer (1 MiB + 4 KiB)
//   0x50400000..0x5E3FFFFF : 28 frame slots x 8 MiB (NV12 at +0, colocated MV at +6 MiB)
constexpr uint32_t kVaVlcTable      = 0x50000000u;
constexpr uint32_t kVaRefCache      = 0x50010000u;
constexpr uint32_t kVaPreload       = 0x500A0000u;
constexpr uint32_t kVaCmdBuf        = 0x500B0000u;
constexpr uint32_t kVaBitstream     = 0x50100000u;
constexpr uint32_t kVaFrameBase     = 0x50400000u;
constexpr uint32_t kVaFrameStride   = 0x00800000u; // 8 MiB per slot
constexpr uint32_t kVaColocatedOff  = 0x00600000u; // up to 6 MiB NV12 + 2 MiB colocated

constexpr uint32_t kFramesPerStream = Session::capacity + max_h264_refs;
constexpr uint32_t kTotalFrameSlots = Decoder::sessions * kFramesPerStream;
static_assert(uint64_t{kVaFrameBase} + uint64_t{kTotalFrameSlots} * kVaFrameStride <=
              uint64_t{MSVDX_VM_USER_START} + MSVDX_VM_USER_SIZE,
              "Frame VA pool must fit inside MSVDX user VM window");

constexpr uint32_t kBitstreamBufBytes = max_access_unit + 4096u;

struct MsvdxBuf {
    gpu::Vec<uint32_t> pas;
    uintptr_t va = 0;
    uint32_t handle = 0;
    uint32_t gpu_va = 0;
    uint32_t bytes = 0;

    bool alloc(abi::IoRing& ring, pvr::sgx::Mmu& mmu, uint32_t target_gpu_va, uint32_t size) {
        const uint32_t aligned = (size + 4095u) & ~4095u;
        if (handle && bytes >= aligned) return true;
        release(ring, mmu);
        const uint32_t pages = aligned >> 12;
        if (!pages || !pas.resize(pages)) return false;
        if (!pvr::sgx::ring_dma_alloc_buf(&ring, pages, pas.data(), va, handle, true)) {
            pas.clear();
            return false;
        }
        pvr::sgx::cpu_cache_flush(nullptr, reinterpret_cast<const void*>(va), aligned);
        for (uint32_t i = 0; i < pages; ++i) {
            if (!mmu.map_page(target_gpu_va + (i << 12), pas[i], false)) {
                release(ring, mmu);
                return false;
            }
        }
        gpu_va = target_gpu_va;
        bytes = aligned;
        return true;
    }

    void release(abi::IoRing& ring, pvr::sgx::Mmu& mmu) {
        const uint32_t pages = bytes >> 12;
        for (uint32_t i = 0; i < pages; ++i) {
            mmu.unmap_page(gpu_va + (i << 12));
        }
        if (handle) usr::shm_unmap(ring, handle);
        pas.clear();
        va = 0;
        handle = 0;
        gpu_va = 0;
        bytes = 0;
    }
};

struct FrameSlot {
    MsvdxBuf surface{};
    MsvdxBuf colocated{};
    MsvdxSurfaceLayout layout{};
    uint32_t gtt_base_page = 0;
    uint32_t gtt_pages = 0;
};

struct StreamState {
    FrameSlot frames[kFramesPerStream]{};
    FrameSlot* dpb[max_h264_refs + 1]{};
    FrameSlot* output[Session::capacity]{};
    uint32_t decoded = 0;
    bool fresh = true;

    FrameSlot* pick_available(const H264& prev, bool idr, const FrameSlot* ov0, const FrameSlot* ov1) {
        for (auto& f : frames) {
            bool busy = (&f == ov0 || &f == ov1);
            for (const auto* p : output) busy |= (p == &f);
            if (!idr) {
                for (unsigned i = 0; i < prev.num_refs; ++i) {
                    busy |= (dpb[prev.refs[i].slot] == &f);
                }
            }
            if (!busy) return &f;
        }
        return nullptr;
    }
};

// Row-staged Q10 NV12 -> XRGB8888 converter (avoids slow uncached/WC byte reads on Atom Z530).
struct Nv12Rows {
    static constexpr uint32_t kMaxW = 2048u;
    alignas(16) uint8_t luma[kMaxW];
    alignas(16) uint8_t uv[kMaxW];
    alignas(16) uint32_t rgb[kMaxW];

    static uint32_t clamp8(int x) {
        return x <= 0 ? 0u : (x >= 255 * 1024 ? 255u : static_cast<uint32_t>(x) >> 10);
    }

    bool present(uint8_t* dst, const uint8_t* src, uint32_t src_stride, uint32_t chroma_off,
                 Output out, const FrameInfo& h) {
        nv12::Params p{};
        if (h.visible_width > kMaxW || src_stride > kMaxW ||
            !nv12::setup(p, out.width, out.height, out.pitch,
                         h.visible_width, h.visible_height, src_stride, chroma_off,
                         h.matrix, h.full_range)) {
            return false;
        }
        uint32_t prev_sy = ~0u;
        for (uint32_t y = 0; y < out.height; ++y) {
            auto* row = reinterpret_cast<uint32_t*>(dst + y * out.pitch);
            if (y - p.top >= p.h) {
                for (uint32_t x = 0; x < out.width; ++x) row[x] = 0xff000000u;
                continue;
            }
            const uint32_t sy = ((y - p.top) * p.dy + p.dy / 2u) >> 20;
            if (sy != prev_sy) {
                __builtin_memcpy(luma, src + sy * src_stride, h.visible_width);
                if ((sy >> 1) != (prev_sy >> 1)) {
                    __builtin_memcpy(uv, src + chroma_off + (sy >> 1) * src_stride, h.visible_width);
                }
                for (uint32_t x = 0; x < h.visible_width; ++x) {
                    const int base = (static_cast<int>(luma[x]) - static_cast<int>(p.bias)) *
                                     static_cast<int>(p.gain) + 512;
                    const int u = static_cast<int>(uv[x & ~1u]) - 128;
                    const int v = static_cast<int>(uv[x | 1u]) - 128;
                    rgb[x] = 0xff000000u |
                             (clamp8(base + p.rv * v) << 16) |
                             (clamp8(base + p.gu * u + p.gv * v) << 8) |
                             clamp8(base + p.bu * u);
                }
                prev_sy = sy;
            }
            for (uint32_t x = 0; x < p.left; ++x) row[x] = 0xff000000u;
            if (p.w == h.visible_width) {
                __builtin_memcpy(row + p.left, rgb, p.w * 4u);
            } else {
                for (uint32_t x = 0; x < p.w; ++x) {
                    row[p.left + x] = rgb[(x * p.dx + p.dx / 2u) >> 20];
                }
            }
            for (uint32_t x = p.left + p.w; x < out.width; ++x) row[x] = 0xff000000u;
        }
        return true;
    }
};

struct PoulsboOverlay {
    static constexpr uint32_t kNone = Decoder::sessions;

    uintptr_t reg_va[2]{};
    uint32_t reg_pa[2]{};
    uint32_t next_page = 0;
    MsvdxOverlayRegs last{};
    bool on = false;
    bool coeffs_ready = false;
    uint32_t owner = kNone;
    uint64_t surface_off = 0;
    FrameSlot* shown[2]{};
    uint32_t gtt_pool_base = 0;
    uint32_t gtt_pool_pages = 0;
    uint32_t gtt_slot_stride = 0;

    bool init(PoulsboDev& d) {
        if (!d.gtt_enabled || !d.gtt_va) return false;
        // Reserve two spare GTT windows above framebuffer VRAM for double-buffered overlay scanout.
        // Each 2048x1088 NV12 surface is 3.2 MiB (816 pages); reserve 2 x 1024 pages (8 MiB).
        const uint32_t vram_pages = static_cast<uint32_t>(d.vram_pas.size());
        constexpr uint32_t kSlotPages = 1024u;
        if (d.gtt_max_entries < vram_pages + 2u * kSlotPages) return false;

        pvr::sgx::PlatformOps ops{};
        pvr::sgx::ring_host_ops(ops, *d.ring, true);
        for (uint32_t i = 0; i < 2u; ++i) {
            if (!ops.dma_alloc_page(ops.ctx, reg_pa[i], reg_va[i])) {
                teardown(d);
                return false;
            }
            __builtin_memset(reinterpret_cast<void*>(reg_va[i]), 0, 4096u);
            pvr::sgx::cpu_cache_flush(nullptr, reinterpret_cast<const void*>(reg_va[i]), 4096u);
        }
        gtt_pool_base = vram_pages;
        gtt_pool_pages = 2u * kSlotPages;
        gtt_slot_stride = kSlotPages;
        return true;
    }

    void flip(PoulsboDev& d, const MsvdxOverlayRegs& regs) {
        void* dst = reinterpret_cast<void*>(reg_va[next_page]);
        __builtin_memcpy(dst, &regs, sizeof(regs));
        pvr::sgx::cpu_cache_flush(nullptr, dst, sizeof(regs));
        const uint32_t pa = reg_pa[next_page];
        next_page ^= 1u;
        disp_w32(d.mmio, MSVDX_OV_OVADD, pa | MSVDX_OV_UPDATE);
        (void)disp_r32(d.mmio, MSVDX_OV_OVADD);
    }

    void off(PoulsboDev& d) {
        if (!on) return;
        last.OCMD &= ~MSVDX_OV_OCMD_ENABLE;
        flip(d, last);
        on = false;
        owner = kNone;
        surface_off = 0;
        shown[0] = shown[1] = nullptr;
        usr::sleep_ms(*d.ring, 50u);
        disp_w32(d.mmio, MSVDX_OV_CHICKEN,
                 disp_r32(d.mmio, MSVDX_OV_CHICKEN) & ~MSVDX_OV_CHICKEN_ON);
        for (uint32_t i = 0; i < gtt_pool_pages; ++i) {
            mmio_w32(d.gtt_va, uintptr_t{gtt_pool_base + i} * 4u, 0u);
        }
        if (gtt_pool_pages) (void)mmio_r32(d.gtt_va, uintptr_t{gtt_pool_base + gtt_pool_pages - 1u} * 4u);
    }

    void teardown(PoulsboDev& d) {
        off(d);
        pvr::sgx::PlatformOps ops{};
        pvr::sgx::ring_host_ops(ops, *d.ring, true);
        for (uint32_t i = 0; i < 2u; ++i) {
            if (reg_va[i]) {
                ops.dma_free_page(ops.ctx, reg_va[i]);
                reg_va[i] = 0;
                reg_pa[i] = 0;
            }
        }
    }

    int32_t show(PoulsboDev& d, uint32_t stream_id, FrameSlot* frame, const Output& out,
                 const FrameInfo& h) {
        if (!reg_va[0] || !gtt_slot_stride) return abi::kErrNotImpl;
        if (owner != kNone && (owner != stream_id || out.gpu != surface_off)) return abi::kErrBusy;
        if (out.width != d.base.width || out.height != d.base.height) return abi::kErrNotImpl;
        const uint32_t pages = static_cast<uint32_t>(frame->surface.pas.size());
        if (!pages || pages > gtt_slot_stride) return abi::kErrNotImpl;

        nv12::Params p{};
        if (!nv12::setup(p, out.width, out.height, out.pitch,
                         h.visible_width, h.visible_height, frame->layout.stride,
                         frame->layout.chroma_offset, h.matrix, h.full_range)) {
            return abi::kErrNotImpl;
        }
        const uint32_t dst_w = p.w & ~1u;
        const uint32_t dst_h = p.h & ~1u;
        if (dst_w < 2u || dst_h < 2u) return abi::kErrNotImpl;

        // Ping-pong between the two spare GTT windows so the currently scanned frame stays mapped.
        const uint32_t bank = next_page;
        const uint32_t gtt_page = gtt_pool_base + bank * gtt_slot_stride;
        const uint32_t gtt_byte = gtt_page << 12;

        MsvdxOverlayRegs regs = last;
        const bool bt709 = (h.matrix == 1u);
        const bool pipe_b = (disp_r32(d.mmio, MSVDX_OV_PIPEBCONF) & MSVDX_OV_PIPE_ENABLE) != 0u;
        if (!msvdx_overlay_build_regs(regs, !coeffs_ready,
                                      gtt_byte + frame->layout.luma_offset,
                                      gtt_byte + frame->layout.chroma_offset,
                                      frame->layout.stride,
                                      h.visible_width, h.visible_height,
                                      p.left, p.top, dst_w, dst_h, bt709, pipe_b)) {
            return abi::kErrNotImpl;
        }

        // First activation: clear primary scanout BO so letterbox/pillarbox borders are black.
        if (!on && d.base.pixels && out.gpu + uint64_t{out.pitch} * out.height <= d.base.vram_bytes) {
            auto* fb = reinterpret_cast<uint32_t*>(
                reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(d.base.pixels)) + out.gpu);
            const uint32_t stride_px = out.pitch >> 2;
            for (uint32_t y = 0; y < out.height; ++y) {
                for (uint32_t x = 0; x < out.width; ++x) fb[y * stride_px + x] = 0xff000000u;
            }
        }

        for (uint32_t i = 0; i < pages; ++i) {
            mmio_w32(d.gtt_va, uintptr_t{gtt_page + i} * 4u,
                     (frame->surface.pas[i] & 0xFFFFF000u) | kGttPteValid);
        }
        (void)mmio_r32(d.gtt_va, uintptr_t{gtt_page + pages - 1u} * 4u);

        disp_w32(d.mmio, MSVDX_OV_CHICKEN,
                 disp_r32(d.mmio, MSVDX_OV_CHICKEN) | MSVDX_OV_CHICKEN_ON);
        last = regs;
        coeffs_ready = true;
        flip(d, regs);
        shown[1] = shown[0];
        shown[0] = frame;
        on = true;
        owner = stream_id;
        surface_off = out.gpu;
        return 0;
    }
};

struct MsvdxVideo {
    PoulsboDev* psb = nullptr;
    MsvdxCore core{};
    pvr::sgx::Mmu mmu{};
    uint8_t* fw_buf = nullptr;
    size_t fw_len = 0;

    // Shared MSVDX buffers
    MsvdxBuf ccb0{};
    MsvdxBuf ccb1{};
    MsvdxBuf vlc_table{};
    MsvdxBuf ref_cache{};
    MsvdxBuf preload{};
    MsvdxBuf cmd_mem{};
    MsvdxBuf bitstream{};

    MsvdxCmdBuf cmdbuf{};
    StreamState streams[Decoder::sessions]{};
    Decoder decoder{};
    Nv12Rows rows{};
    PoulsboOverlay overlay{};
    uint32_t total_frames = 0;
    uint32_t total_errors = 0;

    static uint32_t io_rd(void* ctx, uint32_t off) {
        auto* self = static_cast<MsvdxVideo*>(ctx);
        return mmio_r32(self->psb->mmio + MSVDX_MMIO_OFFSET, off);
    }

    static void io_wr(void* ctx, uint32_t off, uint32_t val) {
        auto* self = static_cast<MsvdxVideo*>(ctx);
        mmio_w32(self->psb->mmio + MSVDX_MMIO_OFFSET, off, val);
    }

    static void io_delay_us(void* ctx, uint32_t us) {
        auto* self = static_cast<MsvdxVideo*>(ctx);
        if (us >= 1000u) usr::sleep_ms(*self->psb->ring, (us + 999u) / 1000u);
        else spin_delay(us * 64u);
    }

    static uint64_t io_now_us(void* ctx) {
        auto* self = static_cast<MsvdxVideo*>(ctx);
        return usr::clock_us(*self->psb->ring);
    }

    bool init(PoulsboDev& d) {
        psb = &d;
        if (!d.ring || d.mmio_size < MSVDX_MMIO_OFFSET + MSVDX_MMIO_SIZE) return false;

        // Load msvdx_fw.bin from /nfs/firmware/ or /lib/firmware/
        fb::fw::Reader reader(*d.ring);
        if (!reader.load("msvdx_fw.bin", &fw_buf, &fw_len, sizeof(msvdx_fw_header), 256u * 1024u)) {
            usr::KlogLine(*d.ring).s("[poulsbo] msvdx: no msvdx_fw.bin; HW video decode unavailable");
            return false;
        }

        // Validate firmware header before allocating RENDEC/MMU buffers
        msvdx_fw_header hdr{};
        __builtin_memcpy(&hdr, fw_buf, sizeof(hdr));
        if (msvdx_fw_header_bad(&hdr, fw_len)) {
            usr::KlogLine(*d.ring).s("[poulsbo] msvdx: invalid msvdx_fw.bin header");
            usr::free(fw_buf);
            fw_buf = nullptr;
            fw_len = 0;
            return false;
        }

        // Initialize MSVDX 2-level MMU using the exact shared pvr::sgx::Mmu page table format
        pvr::sgx::PlatformOps sgx_ops{};
        pvr::sgx::ring_host_ops(sgx_ops, *d.ring, true);
        pvr::sgx::MmuAllocOps mmu_ops{};
        mmu_ops.ctx = sgx_ops.ctx;
        mmu_ops.alloc_page = sgx_ops.dma_alloc_page;
        mmu_ops.free_page = sgx_ops.dma_free_page;
        mmu_ops.cache_clean = sgx_ops.cache_clean;
        if (!mmu.init(mmu_ops)) {
            teardown();
            return false;
        }

        // Allocate RENDEC CCB0/CCB1 and shared H.264 scratch/VLC/cmdbuf/bitstream buffers
        if (!ccb0.alloc(*d.ring, mmu, MSVDX_VM_RENDEC_A, MSVDX_RENDEC_A_SIZE) ||
            !ccb1.alloc(*d.ring, mmu, MSVDX_VM_RENDEC_B, MSVDX_RENDEC_B_SIZE) ||
            !vlc_table.alloc(*d.ring, mmu, kVaVlcTable, 4096u) ||
            !ref_cache.alloc(*d.ring, mmu, kVaRefCache, kH264ReferenceCacheSize) ||
            !preload.alloc(*d.ring, mmu, kVaPreload, 4096u) ||
            !cmd_mem.alloc(*d.ring, mmu, kVaCmdBuf, MsvdxCmdBuf::kTotalBytes) ||
            !bitstream.alloc(*d.ring, mmu, kVaBitstream, kBitstreamBufBytes)) {
            usr::KlogLine(*d.ring).s("[poulsbo] msvdx: DMA buffer allocation failed");
            teardown();
            return false;
        }

        __builtin_memcpy(reinterpret_cast<void*>(vlc_table.va),
                         kH264VlcTableData, sizeof(kH264VlcTableData));
        pvr::sgx::cpu_cache_flush(nullptr, reinterpret_cast<const void*>(vlc_table.va),
                                  sizeof(kH264VlcTableData));

        // Bring up MSVDX hardware & boot MTX firmware
        MsvdxIo io{};
        io.ctx = this;
        io.rd = io_rd;
        io.wr = io_wr;
        io.delay_us = io_delay_us;
        io.now_us = io_now_us;

        const MsvdxErr err = core.init(io, d.rev_id, fw_buf, fw_len);
        if (err != MsvdxErr::kOk) {
            usr::KlogLine(*d.ring).s("[poulsbo] msvdx: bring-up failed err=-")
                .u(static_cast<uint32_t>(-static_cast<int32_t>(err)));
            teardown();
            return false;
        }

        // Quick firmware liveness check via FW_VA_TEST1
        uint32_t reply_id = 0;
        const MsvdxErr perr = core.ping(500u, reply_id);

        // Wire hardware NV12 overlay if spare GTT space is available
        const bool ov_ok = overlay.init(d);

        decoder.device = this;
        decoder.h264_slots = Session::capacity;
        decoder.can_display = ov_ok;
        decoder.submit = [](void* dev, unsigned slot, const AccessUnit& pic,
                            const AccessUnit& prev, const uint8_t* data, uint32_t) {
            return static_cast<MsvdxVideo*>(dev)->submit(slot, pic, prev, data);
        };
        decoder.complete = [](void* dev, unsigned slot, uint32_t, Output out, const FrameInfo& h) {
            return static_cast<MsvdxVideo*>(dev)->complete(slot, out, h);
        };
        decoder.close = [](void* dev, unsigned idx) {
            static_cast<MsvdxVideo*>(dev)->close(idx);
        };
        if (ov_ok && !d.base.hw_vram_free) {
            d.base.hw_vram_free = [](FbDev* fb, uint64_t offset, uint64_t) {
                auto* dev = reinterpret_cast<PoulsboDev*>(fb);
                if (!fb->video || !fb->video->device) return;
                auto* mv = static_cast<MsvdxVideo*>(fb->video->device);
                if (mv->overlay.on && mv->overlay.surface_off == offset) {
                    mv->overlay.off(*dev);
                }
            };
        }
        d.base.video = &decoder;

        usr::KlogLine(*d.ring)
            .s("[poulsbo] msvdx: rev=0x").x(d.rev_id, 2)
            .s(" fw=").u(static_cast<uint32_t>(fw_len)).s("B")
            .s(" ping=").u(perr == MsvdxErr::kOk ? 1u : 0u)
            .s(" overlay=").u(ov_ok ? 1u : 0u);
        return true;
    }

    int32_t submit(unsigned slot, const AccessUnit& pic, const AccessUnit& prev,
                   const uint8_t* data) {
        if (!core.hw_up() || !core.fw_loaded()) return abi::kErrIo;
        const H264& h = pic.avc.state;
        const H264& old = prev.avc.state;
        MsvdxSurfaceLayout layout{};
        if (pic.codec != Codec::H264 || !msvdx_surface_layout(h.width, h.height, layout) ||
            !pic.valid(prev) || !pic.size || pic.size > max_access_unit) {
            return abi::kErrNotImpl;
        }

        const uint32_t stream_idx = slot / Session::capacity;
        auto& stream = streams[stream_idx];
        FrameSlot* frame = stream.pick_available(old, pic.idr, overlay.shown[0], overlay.shown[1]);
        if (!frame) return abi::kErrBusy;

        const uint32_t frame_idx = static_cast<uint32_t>(frame - stream.frames);
        const uint32_t global_slot = stream_idx * kFramesPerStream + frame_idx;
        const uint32_t base_va = kVaFrameBase + global_slot * kVaFrameStride;
        const uint32_t col_bytes = msvdx_colocated_bytes(h.width, h.height);

        if (!frame->surface.alloc(*psb->ring, mmu, base_va, layout.size) ||
            !frame->colocated.alloc(*psb->ring, mmu, base_va + kVaColocatedOff, col_bytes)) {
            return abi::kErrNoMem;
        }
        frame->layout = layout;

        // Copy access unit slice payload into MSVDX-mapped bitstream buffer
        auto* bs_cpu = reinterpret_cast<uint8_t*>(bitstream.va);
        __builtin_memcpy(bs_cpu, data, pic.size);
        __builtin_memset(bs_cpu + pic.size, 0, 64u);
        pvr::sgx::cpu_cache_flush(nullptr, bs_cpu, (pic.size + 64u + 63u) & ~63u);

        // Populate buffer addresses for current target and active DPB references
        MsvdxH264Buffers bufs{};
        bufs.vlc_table_va = vlc_table.gpu_va;
        bufs.preload_va = preload.gpu_va;
        bufs.ref_cache_va = ref_cache.gpu_va;
        bufs.target_luma_va = frame->surface.gpu_va + layout.luma_offset;
        bufs.target_chroma_va = frame->surface.gpu_va + layout.chroma_offset;
        bufs.target_colocated_va = frame->colocated.gpu_va;

        if (!pic.idr) {
            for (unsigned i = 0; i < old.num_refs; ++i) {
                const auto& r = old.refs[i];
                if (r.slot >= kH264DpbSlots || !stream.dpb[r.slot]) return abi::kErrInval;
                const FrameSlot* rf = stream.dpb[r.slot];
                bufs.dpb_luma_va[r.slot] = rf->surface.gpu_va + rf->layout.luma_offset;
                bufs.dpb_chroma_va[r.slot] = rf->surface.gpu_va + rf->layout.chroma_offset;
                bufs.dpb_colocated_va[r.slot] = rf->colocated.gpu_va;
                bufs.dpb_poc[r.slot] = r.poc;
                bufs.dpb_valid[r.slot] = true;
            }
        }

        // Build MSVDX command stream across all slices in the Access Unit
        auto flush_batch = [&]() -> int32_t {
            if (!cmdbuf.msg_count()) return 0;
            cmdbuf.finalize_batch();
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            pvr::sgx::cpu_cache_flush(nullptr, reinterpret_cast<const void*>(cmd_mem.va),
                                      MsvdxCmdBuf::kTotalBytes);

            MsvdxBatchResult res{};
            const uint32_t ptd = mmu.pd_phys() | MSVDX_MMUPTD_INVALIDATE;
            const bool fresh = stream.fresh;
            stream.fresh = false;
            const MsvdxErr err = core.run_batch(cmdbuf.msgs(), cmdbuf.msg_count(), ptd,
                                                fresh, 5000u, res);
            if (err != MsvdxErr::kOk || res.status != MSVDX_DECODE_COMPLETED) {
                ++total_errors;
                usr::KlogLine(*psb->ring)
                    .s("[poulsbo] msvdx: decode err=-").u(static_cast<uint32_t>(-static_cast<int32_t>(err)))
                    .s(" status=").u(res.status)
                    .s(" msg=0x").x(res.fw_msg_id, 2)
                    .s(" irq=0x").x(res.irq_status, 8)
                    .s(" mmu=0x").x(res.mmu_status, 8)
                    .s(" entdec=0x").x(res.entdec_info, 8)
                    .s(" vdmc=0x").x(res.vdmc_err, 8)
                    .s(" mb=0x").x(res.vdmc_mb, 8);
                return abi::kErrIo;
            }
            return 0;
        };

        cmdbuf.reset(reinterpret_cast<uint8_t*>(cmd_mem.va), cmd_mem.gpu_va);
        uint32_t slice_idx = 0u;
        const uint32_t ctx_id = stream_idx + 1u;

        for (uint32_t pos = 0; pos < pic.size;) {
            const uint32_t begin = pos + 3u;
            if (begin >= pic.size) return abi::kErrInval;
            pos = start_code(data, begin + 1u, pic.size);
            uint32_t end = pos;
            while (end > begin && !data[end - 1u]) --end;

            MsvdxH264Slice s{};
            if (!s.parse(h, old, data + begin, end - begin)) return abi::kErrNotImpl;

            // Flush intermediate batch if approaching command buffer capacity on multi-slice frames
            if (cmdbuf.msg_count() >= 8u) {
                const int32_t rc = flush_batch();
                if (rc) return rc;
                cmdbuf.reset(reinterpret_cast<uint8_t*>(cmd_mem.va), cmd_mem.gpu_va);
            }

            if (!cmdbuf.emit_h264_slice(h, layout, bufs, s, slice_idx, ctx_id,
                                        bitstream.gpu_va + begin, end - begin)) {
                return abi::kErrIo;
            }
            ++slice_idx;
        }

        const int32_t rc = flush_batch();
        if (rc) return rc;

        pvr::sgx::cpu_cache_flush(nullptr, reinterpret_cast<const void*>(frame->surface.va),
                                  layout.size);

        stream.output[slot % Session::capacity] = stream.dpb[h.slot] = frame;
        ++stream.decoded;
        ++total_frames;
        return 0;
    }

    int32_t complete(unsigned slot, Output out, const FrameInfo& h) {
        const uint32_t stream_idx = slot / Session::capacity;
        FrameSlot*& frame = streams[stream_idx].output[slot % Session::capacity];
        if (!frame) return abi::kErrIo;

        uint8_t* dst = out.cpu;
        if (out.gpu != UINT64_MAX) {
            const uint64_t span = psb->base.vram_bytes ? psb->base.vram_bytes : psb->base.fb_bytes;
            const uint64_t bytes = out.width ? uint64_t{out.pitch} * out.height : h.packed_size();
            if (out.gpu > span || bytes > span - out.gpu || !psb->base.pixels) return abi::kErrInval;
            dst = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(psb->base.pixels)) + out.gpu;
        }

        const auto* src = reinterpret_cast<const uint8_t*>(frame->surface.va);
        if (out.display) {
            const int32_t rc = overlay.show(*psb, stream_idx, frame, out, h);
            if (rc) return rc;
        } else if (out.width) {
            if (overlay.owner == stream_idx) overlay.off(*psb);
            if (!dst || !rows.present(dst, src, frame->layout.stride,
                                      frame->layout.chroma_offset, out, h)) {
                return abi::kErrNotImpl;
            }
        } else if (dst) {
            const uint32_t stride = frame->layout.stride;
            h.copy_planes(stride, [&](unsigned from, unsigned to, unsigned row_bytes, unsigned row_cnt) {
                for (unsigned i = 0; i < row_cnt; ++i) {
                    __builtin_memcpy(dst + to + i * row_bytes, src + from + i * stride, row_bytes);
                }
                return true;
            });
        }
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        frame = nullptr;
        return 0;
    }

    void close(unsigned stream_idx) {
        if (overlay.owner == stream_idx) overlay.off(*psb);
        auto& s = streams[stream_idx];
        usr::KlogLine(*psb->ring).s("[poulsbo] msvdx: H.264 frames decoded=").u(s.decoded);
        for (auto& f : s.frames) {
            f.surface.release(*psb->ring, mmu);
            f.colocated.release(*psb->ring, mmu);
            f.layout = {};
        }
        for (auto*& p : s.dpb) p = nullptr;
        for (auto*& p : s.output) p = nullptr;
        s.decoded = 0;
        s.fresh = true;
    }

    void teardown() {
        if (!psb) return;
        overlay.teardown(*psb);
        core.stop();
        for (auto& s : streams) {
            for (auto& f : s.frames) {
                f.surface.release(*psb->ring, mmu);
                f.colocated.release(*psb->ring, mmu);
                f.layout = {};
            }
            for (auto*& p : s.dpb) p = nullptr;
            for (auto*& p : s.output) p = nullptr;
            s.decoded = 0;
            s.fresh = true;
        }
        bitstream.release(*psb->ring, mmu);
        cmd_mem.release(*psb->ring, mmu);
        preload.release(*psb->ring, mmu);
        ref_cache.release(*psb->ring, mmu);
        vlc_table.release(*psb->ring, mmu);
        ccb1.release(*psb->ring, mmu);
        ccb0.release(*psb->ring, mmu);
        mmu.teardown();
        if (fw_buf) {
            usr::free(fw_buf);
            fw_buf = nullptr;
            fw_len = 0;
        }
        psb->base.video = nullptr;
    }
};

MsvdxVideo* g_msvdx = nullptr;

} // namespace

void psb_init_msvdx(PoulsboDev& d) {
    if (g_msvdx) psb_stop_msvdx(d);
    auto* mv = gpu::make<MsvdxVideo>();
    if (!mv) return;
    if (!mv->init(d)) {
        gpu::destroy(mv);
        return;
    }
    g_msvdx = mv;
}

void psb_stop_msvdx(PoulsboDev& d) {
    (void)d;
    if (!g_msvdx) return;
    g_msvdx->teardown();
    gpu::destroy(g_msvdx);
    g_msvdx = nullptr;
}

void psb_msvdx_overlay_off(PoulsboDev& d) {
    if (!g_msvdx) return;
    g_msvdx->overlay.off(d);
}

void psb_msvdx_overlay_off_if_other(PoulsboDev& d, uint32_t vram_off) {
    if (!g_msvdx || !g_msvdx->overlay.on) return;
    if (g_msvdx->overlay.surface_off != vram_off) g_msvdx->overlay.off(d);
}

void psb_msvdx_status(const PoulsboDev& d, gpu::Vec<char>& out) {
    (void)d;
    if (!g_msvdx) return;
    (void)out.fmt(" msvdx=h264 fw=%u frames=%u err=%u ov=%u",
                  g_msvdx->core.fw_loaded() ? 1u : 0u,
                  g_msvdx->total_frames,
                  g_msvdx->total_errors,
                  g_msvdx->overlay.on ? 1u : 0u);
}

} // namespace fb::poulsbo
