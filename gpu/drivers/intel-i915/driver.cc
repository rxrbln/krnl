// intel-i915: probe and core glue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pnv_profile.h"
#include "i915_internal.h"
#include "fragment.h"
#include "common/klog.h"
#include "drivers/common/legacy_3d.h"
#include "core/mem.h"

namespace fb::i915 {


uintptr_t i915_dma_va_base() {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    return driver_fixed_va(0x0000001000200000ULL);
#elif defined(__i386__)
    return driver_fixed_va(0x20040000U);
#else
    return driver_fixed_va(0x10200000U);
#endif
}

I915Dev g_i915{};

void i915_invalidate_cache(I915Dev* d) {
    d->cache_valid    = false;
    d->pipe_valid     = false;
    d->last_ps_key    = 0xFFFFFFFFu;
    d->last_dst_off   = 0xFFFFFFFFu;
    d->last_pitch     = 0xFFFFFFFFu;
    d->last_z_off     = 0xFFFFFFFFu;
    d->last_fog_rgb   = 0xFFFFFFFFu;
    d->last_sc_xy     = 0xFFFFFFFFu;
    d->last_sc_wh     = 0xFFFFFFFFu;
    d->last_tex0_off  = 0xFFFFFFFFu;
    d->last_tex0_w    = 0u;
    d->last_tex0_h    = 0u;
    d->last_tex1_off  = 0xFFFFFFFFu;
    d->last_tex1_w    = 0u;
    d->last_tex1_h    = 0u;
    d->last_tex_flags = 0xFFFFFFFFu;
}

bool i915_probe_edid_gpio(uintptr_t mmio, uintptr_t gpio_reg, EdidModeInfo* out) {
    return intel_disp::probe_edid_gpio(mmio, gpio_reg, out);
}

// --- Dynamic GTT PTE Inspection & Mapping Helpers ---
[[maybe_unused]] bool i915_gtt_map_page(I915Dev* d, uint32_t page_idx, uint64_t phys_addr, bool valid) {
    if (!d || d->gtt_va == 0 || page_idx >= d->gtt_max_entries) return false;
    uint32_t pte = static_cast<uint32_t>(phys_addr & 0xFFFFF000ULL);
    if (is_g33_or_pnv(d->gen)) {
        pte |= static_cast<uint32_t>((phys_addr >> 28) & 0xFF0ULL);
    }
    if (valid) pte |= kGttPteValid;
    mmio_w32(d->gtt_va, static_cast<uintptr_t>(page_idx) * 4u, pte);
    (void)mmio_r32(d->gtt_va, static_cast<uintptr_t>(page_idx) * 4u);
    i915_mb();
    return true;
}

uint32_t i915_gtt_count_valid_pages(const I915Dev* d, uint32_t max_pages) {
    if (!d || !d->gtt_enabled) return 0u;
    return intel_disp::count_valid_gtt_pages(d->gtt_va, d->gtt_max_entries, max_pages);
}

// Pineview has a separate GTT BAR and no software PGETBL_CTL enable bit.
// Accept only the linear prefix of firmware mappings. A valid PTE may still
// point to a shared scratch page, so leave the last page out at a break.
static uint32_t pineview_pages(I915Dev* d, const abi::PciDevInfo& pci, size_t aperture) {
    if (!abi::pci_bar_is_mem(pci, 3)) return 0;
    d->gtt_va = abi::pci_bar_va(pci, 3);
    if (!d->gtt_va || (d->gtt_va & 3u)) return 0;
    const auto& bar = pci.bar[3];
    const uint64_t bytes = bar.map_size < bar.size ? bar.map_size : bar.size;
    const uint32_t limit = static_cast<uint32_t>(aperture / 4096u);
    d->gtt_max_entries = bytes / 4 < limit ? static_cast<uint32_t>(bytes / 4) : limit;
    uint64_t next = 0;
    uint32_t i = 0;
    for (; i < d->gtt_max_entries; ++i) {
        const uint32_t pte = mmio_r32(d->gtt_va, i * 4u);
        const uint64_t phys = (pte & 0xfffff000u) | (static_cast<uint64_t>(pte & 0xf0u) << 28);
        if (!(pte & kGttPteValid) || pte == ~0u || !phys || (i && phys != next)) break;
        next = phys + 4096u;
    }
    return i ? i - 1u : 0u;
}

static void pineview_stop(I915Dev* d) {
    w32(d->mmio, kRegMiMode, kMiModeMaskStopRing | kMiModeStopRing);
    for (unsigned i = 0; i < 100000u; ++i)
        if (r32(d->mmio, kRegMiMode) & kMiModeIdle) break;
    w32(d->mmio, kRegPrb0Ctl, 0u);
    (void)r32(d->mmio, kRegPrb0Ctl);
    d->ring_ready = false;
    // Quarantine outstanding allocations if completion can no longer be proved.
    if (d->base.hw_fence) d->base.hw_lost = true;
    d->base.hw_3d_accel = false;
    d->base.draw_tris = nullptr;
    d->base.pipe_caps = nullptr;
    d->base.pipe_fmt_caps = nullptr;
    d->base.pipe_clear = nullptr;
    d->base.pipe_blit = nullptr;
    d->base.pipe_tex_size = nullptr;
    d->base.pipe_tex_read = nullptr;
    d->base.pipe_tex_write = nullptr;
    d->base.hw_2d_accel = false;
    d->base.hw_fill_rect = nullptr;
    d->base.hw_blit_2d = nullptr;
    d->base.hw_copy_area = nullptr;
    d->base.hw_wait_idle = nullptr;
}

// --- Primary Ring Buffer (PRB0) Management ---
void i915_ring_reset(I915Dev* d) {
    if (d->gen == I915Gen::kPnv && d->lvds_active) {
        pineview_stop(d);
        return;
    }
    if (!d->dma_va || !d->ring_va) return;
    const uintptr_t mmio = d->mmio;
    ++d->ring_reset_count;

    // Request ring stop via masked MI_MODE write
    w32(mmio, kRegMiMode, kMiModeMaskStopRing | kMiModeStopRing);
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r32(mmio, kRegMiMode) & kMiModeIdle) != 0u) break;
    }

    // Disable PRB0, zero ring memory, reprogram HEAD/TAIL/START/CTL, and resume
    w32(mmio, kRegPrb0Ctl, 0u);
    w32(mmio, kRegPrb0Head, 0u);
    w32(mmio, kRegPrb0Tail, 0u);
    auto* rb = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    for (uint32_t i = 0; i < d->ring_bytes / 4u; ++i) rb[i] = 0u;
    i915_mb();

    w32(mmio, kRegHwsPga, d->hws_addr);
    w32(mmio, kRegPrb0Start, d->ring_gtt_off & ~0xFFFu);
    w32(mmio, kRegPrb0Head, 0u);
    w32(mmio, kRegPrb0Tail, 0u);
    // PRB0_CTL: bits 20:12 = (ring_pages - 1) << 12 = (8 - 1) << 12 = 0x7000, bit 0 = RING_VALID
    w32(mmio, kRegPrb0Ctl, ((d->ring_bytes - 4096u) & 0x001FF000u) | kPrb0CtlValid);
    w32(mmio, kRegMiMode, kMiModeMaskStopRing); // Clear STOP_RING

    d->last_head = ~0u;
    d->ring_tail = d->published_tail = 0u;
    d->last_engine = 0u;
    i915_invalidate_cache(d);
    if (d->irq_claimed) {
        w32(mmio, kRegIir, kIrqUserInterrupt);
        w32(mmio, kRegHwstam, ~kIrqUserInterrupt);
        w32(mmio, kRegImr, ~kIrqUserInterrupt);
        w32(mmio, kRegIer, kIrqUserInterrupt);
    }
}

// The page at gtt_off of the aperture is for the chips that want the status page there
void i915_place_status_page(I915Dev* d, uintptr_t aperture_va, uint32_t gtt_off) {
    const bool gtt = is_g33_or_pnv(d->gen);
    d->hws_va = gtt ? aperture_va + gtt_off : d->dma_va + kHwsOffset;
    d->hws_addr = (gtt ? gtt_off : d->dma_pa + kHwsOffset) & ~0xFFFu;
}

bool i915_ring_init(I915Dev* d) {
    if (!d->ring_va || !d->hws_va) return false;
    if (d->gen != I915Gen::kPnv || !d->lvds_active) {
        if (!d->dma_va || !d->dma_pa) return false;
        auto* z = reinterpret_cast<uint8_t*>(d->dma_va);
        for (uint32_t i = 0; i < kDmaTotalBytes; ++i) z[i] = 0u;
    }
    auto* rb = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    for (uint32_t i = 0; i < d->ring_bytes / 4u; ++i) rb[i] = 0u;
    auto* hws = reinterpret_cast<volatile uint32_t*>(d->hws_va);
    for (uint32_t i = 0; i < kHwsBytes / 4u; ++i) hws[i] = 0u;
    i915_mb();

    const uintptr_t mmio = d->mmio;
    w32(mmio, kRegPrb0Ctl, 0u);
    w32(mmio, kRegPrb0Head, 0u);
    w32(mmio, kRegPrb0Tail, 0u);
    w32(mmio, kRegHwsPga, d->hws_addr);
    w32(mmio, kRegPrb0Start, d->ring_gtt_off & ~0xFFFu);
    w32(mmio, kRegPrb0Ctl, ((d->ring_bytes - 4096u) & 0x001FF000u) | kPrb0CtlValid);
    w32(mmio, kRegMiMode, kMiModeMaskStopRing); // Ensure ring is running

    if (d->irq_claimed) {
        w32(mmio, kRegIir, 0xFFFFFFFFu);
        w32(mmio, kRegHwstam, ~kIrqUserInterrupt);
        w32(mmio, kRegImr, ~kIrqUserInterrupt);
        w32(mmio, kRegIer, kIrqUserInterrupt);
    } else {
        w32(mmio, kRegImr, 0xFFFFFFFFu);
        w32(mmio, kRegIer, 0u);
    }

    d->last_head = ~0u;
    d->ring_tail = d->published_tail = 0u;
    d->fence_seq = 0u;
    d->fence_at_tail = false;
    d->last_engine = 0u;
    i915_invalidate_cache(d);
    d->ring_ready = true;
    return true;
}

// Keep the hardware wrap mask intact. Reserve extra slack to bound
// render-ahead on a 128 KiB ring without changing any packet boundaries.
static uint32_t ring_slack(const I915Dev* d) {
    if (d->gen != I915Gen::kPnv || d->ring_bytes != (128u << 10)) return 0;
    const bool half = pnvtime::options & 512u;
    const bool limit = pnvtime::options & 128u;
    return (half ? (limit ? 64u : 48u) : (limit ? 32u : 0u)) << 10;
}

bool i915_ring_wait_space(I915Dev* d, uint32_t need_dwords) {
    pnvtime::Scope timing(pnvtime::Space);
    if (!d->ring_ready) return false;
    if (need_dwords >= d->ring_bytes / 4u) return false;
    uint32_t need_bytes = (need_dwords << 2) + 64u;
    if (need_bytes >= d->ring_bytes) return false;
    const uint32_t slack = ring_slack(d);
    // A single larger legal packet can still make progress on an empty ring.
    if (slack && need_bytes + slack < d->ring_bytes) need_bytes += slack;

    // The hardware consumer only advances. With a single producer and
    // the 64-byte guard, a previously observed head is a conservative
    // boundary until a read refreshes it. Discard the hint on reset.
    if (pnvtime::cache_head && d->gen == I915Gen::kPnv && d->last_head != ~0u &&
        ((d->last_head - d->ring_tail) & (d->ring_bytes - 1u)) >= need_bytes) {
        if (pnvtime::s.running) ++pnvtime::cached;
        return true;
    }
    pnvtime::Poll polling;

    const uintptr_t mmio = d->mmio;
    const bool panel = d->gen == I915Gen::kPnv && d->lvds_active && d->ring;
    uint32_t previous = ~0u;
    for (uint32_t spin = 0; spin < 400000u; ++spin) {
        const uint32_t head = r32(mmio, kRegPrb0Head) & (d->ring_bytes - 1u);
        // Sleep only on stalled work. A 10 ms tick dwarfs a normal draw.
        if (panel && !(spin % 32768u)) {
            if (previous == head) usr::sleep_ms(*d->ring, 10);
            previous = head;
        }
        const uint32_t free_bytes = (head > d->ring_tail)
            ? (head - d->ring_tail)
            : (d->ring_bytes - d->ring_tail + head);
        if (pnvtime::s.running) ++pnvtime::reads;
        if (free_bytes >= need_bytes) {
            d->last_head = head;
            return true;
        }
        if (!spin && pnvtime::s.running) {
            ++pnvtime::blocked;
            polling.since = pnvtime::now();
        }
    }
    if (panel) usr::KlogLine(*d->ring).s("[i915] ring space timeout, tail ").u(d->ring_tail).s(" head ").u(r32(mmio, kRegPrb0Head));
    // Ring stalled: soft-reset to recover cleanly instead of wedging.
    i915_ring_reset(d);
    return d->ring_ready;
}

void i915_ring_commit(I915Dev* d) {
    pnvtime::Scope timing(pnvtime::Commit);
    if (!d->ring_ready) return;
    d->fence_at_tail = false;
    // PRB0_TAIL must be QWORD (8-byte) aligned.
    if ((d->ring_tail & 7u) != 0u) {
        i915_ring_emit(d, kMiNoop);
    }
    i915_mb();
    w32(d->mmio, kRegPrb0Tail, d->ring_tail & (d->ring_bytes - 1u));
    // Count all published commands including alignment and fence packets.
    if (pnvtime::s.running)
        pnvtime::s.ring_bytes += (d->ring_tail - d->published_tail) & (d->ring_bytes - 1u);
    d->published_tail = d->ring_tail;
}

// Sequence numbers are published by the command streamer only after
// MI_FLUSH. PRB0_HEAD alone says nothing about retirement of pixel writes.
uint64_t submit_fence(I915Dev* d) {
    if (!d->ring_ready || d->base.hw_lost) return 0;
    if (d->base.hw_fence && d->fence_at_tail) return d->fence_seq;
    if (!i915_ring_wait_space(d, 8u)) return 0;
    if (!static_cast<uint32_t>(++d->fence_seq)) ++d->fence_seq;
    i915_ring_emit(d, kMiFlush);
    i915_ring_emit(d, kMiStoreDataIndex);
    i915_ring_emit(d, kHwsFenceIdx << 2);
    i915_ring_emit(d, static_cast<uint32_t>(d->fence_seq));
    if (d->irq_claimed) i915_ring_emit(d, kMiUserInterrupt);
    i915_ring_commit(d);
    d->fence_at_tail = true;
    // Leave last_engine intact until completion: scanout must still wait.
    return d->fence_seq;
}

bool pineview_passed(FbDev* self, uint64_t token) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || self->hw_lost || !token || token > d->fence_seq) return false;
    auto* hws = reinterpret_cast<volatile uint32_t*>(d->hws_va);
    i915_mb();
    const uint32_t done = abi::le32_to_cpu(hws[kHwsFenceIdx]);
    // Outstanding markers fit in one ring. Recover the full sequence even
    // when the hardware counter has wrapped since the caller took its token.
    const uint32_t pending = static_cast<uint32_t>(d->fence_seq) - done;
    return d->fence_seq - token >= pending;
}

bool pineview_options(FbDev* self, bool async, bool batch, bool require_vertices = false) {
    auto& d = g_i915;
    if (self != &d.base || d.gen != I915Gen::kPnv || !d.lvds_active || !d.ring_ready || self->hw_lost) return false;
    if (require_vertices && !d.vertex_base) return false;
    if (!async && self->hw_fence) {
        i915_wait_idle(self); // finish all outstanding tokens before removing their test
        if (!d.ring_ready) return false;
    }
    d.pnv_batch = batch;
    self->hw_fence = async ? +[](FbDev* fb) { return submit_fence(reinterpret_cast<I915Dev*>(fb)); } : nullptr;
    self->hw_fence_passed = async ? pineview_passed : nullptr;
    return true;
}

uintptr_t idle_pc[16];
uint64_t idle_calls[16], idle_ticks[16];
struct IdleCaller {
    uintptr_t pc;
    uint64_t start = pnvtime::s.running ? pnvtime::now() : 0;
    ~IdleCaller() {
        if (!start) return;
        uint64_t elapsed = pnvtime::now() - start;
        unsigned i = 0;
        while (i < 15 && idle_pc[i] && idle_pc[i] != pc) ++i;
        idle_pc[i] = i == 15 ? ~uintptr_t{0} : pc;
        ++idle_calls[i];
        idle_ticks[i] += elapsed;
    }
};

void i915_wait_idle(FbDev* self) {
    pnvtime::Scope timing(pnvtime::Idle);
    IdleCaller caller{reinterpret_cast<uintptr_t>(__builtin_return_address(0))};
    auto* d = reinterpret_cast<I915Dev*>(self);
    const uint32_t seq = static_cast<uint32_t>(submit_fence(d));
    if (!seq) return;
    d->last_engine = 0u;

    auto* hws = reinterpret_cast<volatile uint32_t*>(d->hws_va);
    const uintptr_t mmio = d->mmio;

    // Fast micro-poll first (wait for HWS fence retirement, not just ring fetch)
    const uint32_t fast_spins = (d->irq_claimed && d->ring) ? 256u : 400000u;
    for (uint32_t spin = 0; spin < fast_spins; ++spin) {
        i915_mb();
        const uint32_t hws_seq = abi::le32_to_cpu(hws[kHwsFenceIdx]);
        if (static_cast<int32_t>(hws_seq - seq) >= 0) {
            if (d->irq_claimed) {
                const uint32_t iir = r32(mmio, kRegIir);
                if (iir & kIrqUserInterrupt) w32(mmio, kRegIir, kIrqUserInterrupt);
            }
            return;
        }
    }

    // IRQ-assisted wait
    if (d->irq_claimed && d->ring) {
        for (uint32_t tries = 0; tries < 20u; ++tries) {
            (void)usr::ring_call(*d->ring, usr::make_sqe(abi::OpCode::kIrqWait, d->irq, 0, 0, 50u, 134));
            const uint32_t iir = r32(mmio, kRegIir);
            if (iir & kIrqUserInterrupt) w32(mmio, kRegIir, kIrqUserInterrupt);
            i915_mb();
            const uint32_t hws_seq = abi::le32_to_cpu(hws[kHwsFenceIdx]);
            if (static_cast<int32_t>(hws_seq - seq) >= 0) return;
        }
    }

    // Pineview polls without a user interrupt. A full frame can outlast
    // the spin budget, especially when moving from 1 GHz to 1.67 GHz.
    if (d->gen == I915Gen::kPnv && d->lvds_active && d->ring && !d->irq_claimed) {
        for (unsigned retry = 0; retry < 50; ++retry) {
            usr::sleep_ms(*d->ring, 10);
            i915_mb();
            if (static_cast<int32_t>(abi::le32_to_cpu(hws[kHwsFenceIdx]) - seq) >= 0) return;
        }
    }

    // Fallback poll before soft reset
    for (uint32_t spin = 0; spin < 200000u; ++spin) {
        i915_mb();
        const uint32_t hws_seq = abi::le32_to_cpu(hws[kHwsFenceIdx]);
        if (static_cast<int32_t>(hws_seq - seq) >= 0) return;
    }

    if (d->gen == I915Gen::kPnv && d->ring)
        usr::KlogLine(*d->ring).s("[i915] fence timeout, tail ").u(d->ring_tail).s(" head ").u(r32(mmio, kRegPrb0Head)).s(" sequence ").u(seq);
    i915_ring_reset(d);
}

// XY BLT pitches are signed 16-bit byte counts. Keep both endpoints
// representable and prevent a wrapped coordinate from reaching the ring.
static bool pineview_rect(size_t bytes, uint32_t off, uint32_t pitch, uint32_t x,
                          uint32_t y, uint32_t w, uint32_t h) {
    return !(off & 3u) && pitch && pitch < 8192u && x < pitch && w <= pitch - x &&
           y < 32768u && h <= 32767u - y && uint64_t{off} + (y + h) * pitch * 4u <= bytes;
}

static bool pineview_fill(FbDev* fb, uint32_t dst, uint32_t pitch, uint32_t x, uint32_t y,
                          uint32_t w, uint32_t h, uint32_t color) {
    return pineview_rect(vram_end(*fb, dst), dst, pitch, x, y, w, h) &&
           i915_hw_fill_rect(fb, dst, pitch, x, y, w, h, color);
}

static bool pineview_copy(FbDev* fb, uint32_t dst, uint32_t src, uint32_t pitch, uint32_t dx,
                          uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    return pineview_rect(vram_end(*fb, dst), dst, pitch, dx, dy, w, h) &&
           pineview_rect(vram_end(*fb, src), src, pitch, sx, sy, w, h) &&
           i915_hw_blit_2d(fb, dst, src, pitch, dx, dy, sx, sy, w, h);
}

// Exercise the same fixed-function commands as gpu-srv, in the page reserved
// for the BLT probe. Four 1 KiB regions hold colour, depth, texture and a guard.
static bool pineview_test_3d(I915Dev* d, uint32_t test) {
    auto& fb = d->base;
    struct Probe {
        pipe::State st;
        pipe::Fixed ff;
    };
    auto* p = gpu::make<Probe>();
    if (!p) return false;
    auto& st = p->st;
    st.ff = &p->ff;
    st.ncolor = 1;
    auto& color = st.color[0];
    color.mem = {test, 1024};
    color.width = color.height = color.tex_width = color.tex_height = 16;
    color.pitch = 64;
    color.fmt = PipeFmt::kB8G8R8A8Unorm;
    st.zs = color;
    st.zs.mem.vram += 1024;
    st.zs.fmt = PipeFmt::kZ24UnormS8Uint;
    st.ds.depth_test = st.ds.depth_write = true;
    pipe::Clear clear;
    clear.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
    clear.color[2] = clear.color[3] = 1.0f;

    auto* pixels = fb.pixels + test / 4u;
    for (unsigned i = 0; i < 1024; ++i) pixels[i] = i >= 512 && i < 768 ? 0xff00ff00u : 0x12345678u;
    i915_mb();
    auto& unit = p->ff.unit[0];
    unit.flags = abi::kPipeEnvEnable;
    unit.env.operand_a[0] = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
    auto& tex = st.tex[1][0].tex;
    tex.mem = {test + 2048u, 1024};
    tex.width = tex.height = 16;
    tex.fmt = color.fmt;
    tex.driver_layout = true;
    struct Point {
        tnl::Vertex v;
        float uv[4] = {0.5f, 0.5f, 0.0f, 1.0f};
    };
    Point tri[] = {{{0, 0, 0, 1, 0xffff0000u, 0}},
                   {{16, 0, 0, 1, 0xffff0000u, 0}},
                   {{0, 16, 0, 1, 0xffff0000u, 0}}};
    const tnl::Batch batch{reinterpret_cast<const float*>(tri), sizeof(Point) / sizeof(float), 3, 1};
    // Green from the sampler, then a farther red triangle that must fail depth.
    bool ok = i915_pipe_clear(&fb, st, clear) && i915_draw_tris(&fb, st, batch);
    unit.flags = 0;
    for (auto& point : tri) point.v.z = 0.5f;
    ok = ok && i915_draw_tris(&fb, st, batch);
    i915_wait_idle(&fb);
    gpu::destroy(p);
    i915_invalidate_cache(d);
    if (!ok || !d->ring_ready) return false;
    for (unsigned i = 0; i < 256; ++i) {
        if (pixels[512 + i] != 0xff00ff00u || pixels[768 + i] != 0x12345678u) {
            pineview_stop(d);
            return false;
        }
    }
    for (unsigned i = 0; i < 256; ++i) {
        const unsigned sum = i / 16 + i % 16;
        if (sum != 15 && pixels[i] != (sum < 15 ? 0xff00ff00u : 0xff0000ffu)) return false;
        if (sum != 15 && pixels[256 + i] != (sum < 15 ? 0u : 0x00ffffffu)) return false;
    }
    return true;
}

#if defined(__x86_64__)
static void pineview_vertex_probe(I915Dev* d) {
    auto& fb = d->base;
    constexpr uint32_t reserve = I915Dev::kVertexSlabs * I915Dev::kVertexBytes;
    if (!d->ring_ready || !fb.hw_3d_accel || !fb.vram_heap_start || !fb.pixels ||
        fb.vram_bytes > (1u << 28) || fb.vram_bytes < fb.vram_heap_start + 2u * reserve ||
        (fb.vram_bytes & 4095u) || d->vertex_base) return;
    // Only GTT pages already pinned and checked with the page-tag test.
    // Reserve before publishing the heap, even if the subsequent probe fails.
    fb.vram_bytes -= reserve;
    d->vertex_base = static_cast<uint32_t>(fb.vram_bytes);
    const uint32_t test = d->vertex_base - 4096u;
    const auto saved = pnvtime::options;
    d->vertex_probe = true;
    pnvtime::options = 1024u;
    const bool sequential = pineview_test_3d(d, test) && d->vertex_probe_draws == 3;
    if (sequential) {
        d->vertex_indexed = true;
        d->vertex_probe_draws = 0;
        pnvtime::options |= 8192u;
        d->vertex_indexed = pineview_test_3d(d, test) && d->vertex_probe_draws == 3;
    }
    d->vertex_probe = false;
    pnvtime::options = saved;
    if (!sequential || !d->ring_ready) d->vertex_base = 0;
    if (d->ring) usr::KlogLine(*d->ring).s("[i915] pnv_vbo sequential ").u(sequential)
        .s(" indexed ").u(d->vertex_indexed);
}
#endif

static void pineview_accel(I915Dev* d, bool fp = false) {
    auto& fb = d->base;
    const uint32_t end = d->gtt_valid_pages * 4096u;
    const uint32_t reserve = d->ring_bytes + kHwsBytes + 4096u;
    if (end < reserve || end - reserve < fb.fb_bytes || (r32(d->mmio, kRegPrb0Ctl) & kPrb0CtlValid)) return;

    // No system DMA, IRQ or cursor setup. Keep the ring and HWS in
    // separate verified pages beyond both the scanout and our test page.
    const uintptr_t va = reinterpret_cast<uintptr_t>(fb.pixels);
    d->ring_gtt_off = end - d->ring_bytes;
    d->ring_va = va + d->ring_gtt_off;
    i915_place_status_page(d, va, d->ring_gtt_off - kHwsBytes);
    const uint32_t test = end - reserve;
    auto* pixels = fb.pixels + test / 4u;
    // Check that all reserved pages actually retain distinct writes through
    // GMADR before asking the command streamer to fetch from them.
    for (uint32_t i = 0; i < reserve / 4096u; ++i) pixels[i * 1024u] = 0x12345678u + i;
    i915_mb();
    for (uint32_t i = 0; i < reserve / 4096u; ++i)
        if (pixels[i * 1024u] != 0x12345678u + i) return;
    pixels[0] = 0u;
    pixels[16] = 0u;
    pixels[1] = 0x12345678u;
    pixels[17] = 0x12345678u;
    i915_mb();
    fb.vram_bytes = test + 4096u;
    constexpr uint32_t color = 0xff936ac5u;
    if (i915_ring_init(d) && pineview_fill(&fb, test, 16, 0, 0, 1, 1, color) &&
        pineview_copy(&fb, test, test, 16, 0, 1, 0, 0, 1, 1)) {
        i915_wait_idle(&fb);
        if (d->ring_ready && pixels[0] == color && pixels[16] == color &&
            pixels[1] == 0x12345678u && pixels[17] == 0x12345678u) {
            const bool fixed = pineview_test_3d(d, test);
            const bool programmable = fp && fixed && d->ring_ready && pineview_fragment_test(d, test);
            if (fp && d->ring) usr::KlogLine(*d->ring).s("[i915] pnv_fp ").s(programmable ? "verified" : "failed");
            if (!d->ring_ready) {
                fb.vram_bytes = fb.fb_bytes;
                return;
            }
            fb.vram_bytes = test;
            if (fixed) {
                i915_init_pipe(fb);
                if (programmable) {
                    fb.pipe_caps = [](FbDev* dev, abi::PipeCaps& caps) {
                        i915_pipe_caps(dev, caps);
                        caps.fixed_flags |= abi::kPipeFixedFragment;
                    };
                    fb.fixed_fragment_ok = [](const gpu::shader::Module& m, const float (*env)[4], uint32_t n) {
                        Commands c;
                        uint32_t units = 0;
                        for (const auto& s : m.samplers) {
                            if (s.unit >= kUnits || s.target != gpu::shader::TexTarget::k2D ||
                                s.ret != gpu::shader::TexRet::kFloat) return false;
                            units |= 1u << s.unit;
                        }
                        return lower_fragment(c, units, m, env, n);
                    };
                }
                fb.hw_set_scanout = i915_hw_set_scanout;
                fb.hw_3d_accel = true;
            }
            fb.hw_fill_rect = pineview_fill;
            fb.hw_blit_2d = pineview_copy;
            fb.hw_copy_area = pineview_copy_area;
            fb.hw_wait_idle = i915_wait_idle;
            fb.hw_2d_accel = true;
            return;
        }
    }
    if (d->ring_ready) pineview_stop(d);
    fb.vram_bytes = fb.fb_bytes;
}

// --- KMS Display Modesetting, Page Flip & VBLANK ---
// A sub-window cannot replace the whole scanout. On explicit VSync,
// let the rendering finish before starting the copy at a fresh vblank.
void pineview_sync_copy(FbDev* self) {
    auto* d = &g_i915;
    if (self != &d->base || d->gen != I915Gen::kPnv || !d->lvds_active || !d->ring_ready || !d->ring) return;
    i915_wait_idle(self);
    if (!d->ring_ready) return;
    using namespace intel_disp;
    if (!(disp_r32(d->mmio, pipe_conf_reg(d->display_pipe)) & kPipeConfEnable)) return;
    const auto reg = pipe_stat_reg(d->display_pipe);
    disp_w32(d->mmio, reg, (disp_r32(d->mmio, reg) & 0xffff0000u) | kPipeStatVblank);
    const auto begin = usr::clock_us(*d->ring);
    for (unsigned i = 0; i < 400000; ++i) {
        if (disp_r32(d->mmio, reg) & kPipeStatVblank) {
            ++pnvtime::blanks;
            return;
        }
        if (!(i & 1023) && usr::clock_us(*d->ring) - begin > 25000) break;
    }
    ++pnvtime::timeouts;
}

static bool scanout_pitch(FbDev* self, uint32_t vram_off, uint32_t stride, bool vsync) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (d->gen == I915Gen::kPnv &&
        ((vram_off & 63u) || (vram_off && vram_off < self->fb_bytes && self->vram_low_end) ||
         uint64_t{vram_off} + self->fb_bytes > vram_end(*self, vram_off) ||
         uint64_t{vram_off} + uint64_t{stride} * self->height > vram_end(*self, vram_off))) return false;
    // The plane register is independent of the render ring. A queued
    // flush alone cannot guarantee the pixels are ready at the next latch.
    if (d->gen == I915Gen::kPnv && d->lvds_active && d->last_engine) {
        i915_wait_idle(self);
        if (!d->ring_ready && vram_off) return false;
    }
    if (d->ring_ready && d->last_engine != 0u && i915_ring_wait_space(d, 4u)) {
        i915_ring_emit(d, kMiFlush);
        i915_ring_commit(d);
        d->last_engine = 0u;
    }
    // On the internal panel the stride latches with the next plane base.
    if (d->gen == I915Gen::kPnv && d->lvds_active) {
        const auto reg = intel_disp::dsp_stride_reg(d->display_plane);
        if (intel_disp::disp_r32(d->mmio, reg) != stride) {
            intel_disp::disp_w32(d->mmio, reg, stride);
            vsync = true;
        }
    }
    d->scanout_vram_off = intel_disp::set_plane_scanout(d->mmio, d->display_plane, vram_off, false,
                                                        d->gen == I915Gen::kG33);
    if (vsync) intel_disp::wait_vblank(d->mmio, d->display_pipe);
    return true;
}

bool i915_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    return scanout_pitch(self, vram_off, self->pitch, vsync);
}

static uint64_t latch_begin;

bool pineview_latch_pending() {
    using namespace intel_disp;
    auto& d = g_i915;
    return !(disp_r32(d.mmio, pipe_stat_reg(d.display_pipe)) & kPipeStatVblank) &&
           usr::clock_us(*d.ring) - latch_begin < 25000;
}

bool pineview_finish_latch() {
    using namespace intel_disp;
    auto& d = g_i915;
    const auto reg = pipe_stat_reg(d.display_pipe);
    for (unsigned i = 0; i < 400000; ++i) {
        if (disp_r32(d.mmio, reg) & kPipeStatVblank) {
            ++pnvtime::blanks;
            return true;
        }
        if (!(i & 1023) && usr::clock_us(*d.ring) - latch_begin >= 25000) break;
    }
    ++pnvtime::timeouts;
    return false;
}

bool pineview_padded_flip(FbDev* self, uint64_t off, bool queue = false) {
    const auto& d = g_i915;
    if (self != &d.base || d.gen != I915Gen::kPnv || !d.lvds_active || !d.ring_ready ||
        self->width != 1024 || self->height != 600 || self->pitch != 4096 ||
        !self->vram_heap_start || off < self->fb_bytes || off > 0xffffffffu) return false;
    using namespace intel_disp;
    if (!queue) return scanout_pitch(self, static_cast<uint32_t>(off), 4352, true);
    // Program only after render completion. Stride transitions stay synchronous.
    if (!d.ring || disp_r32(d.mmio, dsp_stride_reg(d.display_plane)) != 4352 ||
        !(disp_r32(d.mmio, pipe_conf_reg(d.display_pipe)) & kPipeConfEnable) ||
        !scanout_pitch(self, static_cast<uint32_t>(off), 4352, false)) return false;
    // The base write was posted above. Clear any stale edge now. If we
    // raced a blank we conservatively hold both surfaces one extra refresh.
    const auto reg = pipe_stat_reg(d.display_pipe);
    disp_w32(d.mmio, reg, (disp_r32(d.mmio, reg) & 0xffff0000u) | kPipeStatVblank);
    (void)disp_r32(d.mmio, reg);
    latch_begin = usr::clock_us(*d.ring);
    return true;
}

} // namespace fb::i915

#include "pineview_gtt.h"

namespace fb {
using namespace i915;

FbDev* probe_intel_i915_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    // BAR0 = MMADR (MMIO, plus the GTT on G33), BAR2 = GMADR graphics aperture.
    if (abi::pci_bar_va(pinfo, 0) == 0 || abi::pci_bar_va(pinfo, 2) == 0) return nullptr;

    I915Dev& d = g_i915;
    d = I915Dev{};
    d.mmio = abi::pci_bar_va(pinfo, 0);
    d.ring = &ring;
    d.device_id = pinfo.device;
    d.irq = pinfo.irq;

    const char* name = i915_chip_name(pinfo.device, &d.gen);

    // Mapped linear GMADR graphics aperture (up to 32 MiB mapped by kernel).
    // Reserve top 52 KiB: 16 KiB HW cursor at the end, 32 KiB PRB0 ring and 4 KiB status page (G33, Pineview) below it.
    constexpr size_t kDefaultVramBytes = 32u * 1024u * 1024u;
    constexpr size_t kCursorReserveBytes = 16384u;
    constexpr size_t kTailReserveBytes = kHwsBytes + kRingBytes + kCursorReserveBytes;

    d.lvds_active = (r32(d.mmio, kRegLvds) & kLvdsPortEn) != 0u;
    const bool pineview_panel = d.gen == I915Gen::kPnv && d.lvds_active;

    // Verify GTT enable status via PGETBL_CTL and clamp usable VRAM if readable GTT has <32 MiB valid.
    d.gtt_enabled = (r32(d.mmio, kRegPgetblCtl) & kPgetblEnabled) != 0u;
    if (!pineview_panel && is_g33_or_pnv(d.gen)) {
        const uintptr_t mapped_bar0 = static_cast<uintptr_t>(pinfo.bar[0].map_size);
        if (mapped_bar0 > kGttMmioOffG33) {
            d.gtt_va = d.mmio + kGttMmioOffG33;
            d.gtt_max_entries = static_cast<uint32_t>((mapped_bar0 - kGttMmioOffG33) / 4u);
        }
    }
    size_t total_vram_bytes = kDefaultVramBytes;
    if (pinfo.bar[2].map_size < total_vram_bytes) total_vram_bytes = static_cast<size_t>(pinfo.bar[2].map_size);
    if (total_vram_bytes <= kTailReserveBytes) return nullptr;
    if (d.gtt_enabled && d.gtt_va != 0) {
        const uint32_t max_pages = static_cast<uint32_t>(kDefaultVramBytes / 4096u);
        d.gtt_valid_pages = i915_gtt_count_valid_pages(&d, max_pages);
        if (d.gtt_valid_pages > 0u) {
            const size_t gtt_bytes = static_cast<size_t>(d.gtt_valid_pages) * 4096u;
            if (gtt_bytes < total_vram_bytes && gtt_bytes > kTailReserveBytes) {
                total_vram_bytes = gtt_bytes;
            }
        }
    }

    // Record BIOS-active SDVO / HDMI outputs.
    d.sdvob_active = (r32(d.mmio, kRegSdvob) & (kSdvoEnable | kSdvoDetected)) != 0u;
    d.sdvoc_active = (r32(d.mmio, kRegSdvoc) & (kSdvoEnable | kSdvoDetected)) != 0u;

    d.base.name        = name;
    d.base.hw_present  = true;
    if (pineview_panel) {
        d.gtt_valid_pages = pineview_pages(&d, pinfo, total_vram_bytes);
        d.gtt_enabled = d.gtt_valid_pages != 0;
        d.base.pixels = reinterpret_cast<volatile uint32_t*>(abi::pci_bar_va(pinfo, 2));
        d.base.vram_bytes = total_vram_bytes - kTailReserveBytes;
        if (!i915_adopt_pineview_lvds(&d)) return nullptr;
        d.base.vram_bytes = d.base.fb_bytes;
        bool fp = false;
#if defined(__x86_64__)
        fp = pineview_requested(ring, "pnv_fp");
        if (pineview_requested(ring, "pnv_ring128")) d.ring_bytes = 128u << 10;
        else if (pineview_requested(ring, "pnv_ring64")) d.ring_bytes = 64u << 10;
#endif
        pineview_accel(&d, fp);
        usr::KlogLine(ring).s("[i915] command ring KiB ").u(d.ring_bytes >> 10);
#if defined(__x86_64__)
        const bool async = pineview_requested(ring, "pnv_async");
        const bool batch = pineview_requested(ring, "pnv_batch");
        if ((async || batch) && pineview_options(&d.base, async, batch))
            usr::KlogLine(ring).s("[i915] async ").u(async).s(" batch ").u(batch);
        if (pineview_requested(ring, "pnv_gtt")) {
            const bool large = pineview_requested(ring, "pnv_gtt64");
            if (large) {
                const auto& a = pinfo.bar[2];
                const auto& t = pinfo.bar[3];
                if (a.map_size >= pnv::extended * pnv::page && a.size >= pnv::extended * pnv::page &&
                    t.map_size >= pnv::extended * 4u && t.size >= pnv::extended * 4u)
                    d.gtt_max_entries = pnv::extended;
            }
            const char* result = pnv::expand(d, pinfo, large);
            if (pineview_requested(ring, "pnv_stage")) pineview_upload_init(&d.base);
            if (pineview_requested(ring, "pnv_vbo")) pineview_vertex_probe(&d);
            const size_t start = d.base.vram_heap_start ? d.base.vram_heap_start : d.base.fb_bytes;
            usr::KlogLine(ring).s("[i915] pnv_gtt ").s(result).s(" heap KiB ").u((d.base.vram_bytes - start + (d.base.vram_low_end ? d.base.vram_low_end - d.base.fb_bytes : 0)) / 1024u);
        }
#endif
        usr::KlogLine(ring).s("[i915] verified GTT pages ").u(d.gtt_valid_pages).s(" BAR3 bytes ").u(pinfo.bar[3].map_size).s(" 2D ").u(d.base.hw_2d_accel).s(" 3D fixed ").u(d.base.hw_3d_accel);
        return &d.base;
    }
    d.base.hw_2d_accel = true;
    d.base.hw_3d_accel = true;
    d.base.hw_warp1    = true;
    d.base.hw_dual_tex = true;
    d.base.hw_tex16    = true;
    d.base.hw_stencil  = true;
    d.base.hw_cursor   = true;
    d.base.pixels      = reinterpret_cast<volatile uint32_t*>(abi::pci_bar_va(pinfo, 2));
    d.cursor_vram_off  = static_cast<uint32_t>(total_vram_bytes - kCursorReserveBytes);
    d.ring_gtt_off     = static_cast<uint32_t>(total_vram_bytes - kCursorReserveBytes - kRingBytes);
    d.ring_va          = abi::pci_bar_va(pinfo, 2) + d.ring_gtt_off;
    d.base.vram_bytes  = total_vram_bytes - kTailReserveBytes;

    d.base.hw_fill_rect            = i915_hw_fill_rect;
    d.base.hw_blit_2d              = i915_hw_blit_2d;
    d.base.hw_blit_mono1bpp        = i915_hw_blit_mono1bpp;
    d.base.hw_set_mode             = i915_hw_set_mode;
    d.base.hw_set_scanout          = i915_hw_set_scanout;
    d.base.hw_wait_idle            = i915_wait_idle;
    d.base.hw_clear_z16            = i915_hw_clear_z16;
    d.base.hw_clear_z24s8          = i915_hw_clear_z24s8;
    d.base.hw_draw_gouraud_tri     = i915_hw_draw_gouraud_tri;
    d.base.hw_draw_tex_tri         = i915_hw_draw_tex_tri;
    d.base.hw_draw_tex_tris        = i915_hw_draw_tex_tris;
    d.base.hw_draw_dual_tex_tris   = i915_hw_draw_dual_tex_tris;
    d.base.hw_draw_tex_tris_f      = i915_hw_draw_tex_tris_f;
    d.base.hw_draw_dual_tex_tris_f = i915_hw_draw_dual_tex_tris_f;
    d.base.hw_upload_tex           = i915_hw_upload_tex;
    d.base.hw_set_3d_state         = i915_hw_set_3d_state;
    legacy_3d_bind_hooks<I915Dev>(d.base);
    d.base.hw_set_tex_meta         = i915_hw_set_tex_meta;
    d.base.hw_create_shader        = i915_hw_create_shader;
    d.base.hw_bind_shader          = i915_hw_bind_shader;
    d.base.hw_cursor_set           = i915_hw_cursor_set;
    d.base.hw_cursor_move          = i915_hw_cursor_move;
    i915_init_pipe(d.base);

    // Claim PCI IRQ line for MI_USER_INTERRUPT fence wakeups (safe poll fallback if unavailable).
    if (pinfo.irq != 0u) {
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, pinfo.irq, 0, 0, 0, 133)) == 0) {
            d.irq_claimed = true;
        }
    }

    // Allocate 64 KiB contiguous <4 GiB DMA memory (32 KiB PRB0 ring + 4 KiB HWS + scratch + 16 KiB cursor).
    uint64_t dma_pa = 0;
    abi::Sqe dma_sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, i915_dma_va_base(), kDmaTotalBytes, 0, 132);
    dma_sqe.aux[0] = reinterpret_cast<uintptr_t>(&dma_pa);
    if (usr::ring_call(ring, dma_sqe) == 0 && dma_pa != 0 && dma_pa + kDmaTotalBytes <= 0x100000000ULL) {
        d.dma_va = i915_dma_va_base();
        d.dma_pa = static_cast<uint32_t>(dma_pa);
        i915_place_status_page(&d, abi::pci_bar_va(pinfo, 2), static_cast<uint32_t>(d.base.vram_bytes));
        (void)i915_ring_init(&d);
    }

    // Adopt firmware/bootloader 32bpp VBE/GOP mode if already active; otherwise natively modeset 1024x768x32.
    abi::FbBootInfo binfo{};
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                           reinterpret_cast<uintptr_t>(&binfo),
                                           sizeof(binfo), 6, 111)) == 0 &&
        binfo.present && binfo.width > 0 && binfo.height > 0 && binfo.bpp == 32u) {
        d.base.width    = binfo.width;
        d.base.height   = binfo.height;
        d.base.pitch    = binfo.pitch;
        d.base.bpp      = binfo.bpp;
        d.base.fb_bytes = static_cast<size_t>(binfo.pitch) * binfo.height;
        return &d.base;
    }

    // Probe monitor EDID over I2C DDC (GPIOA CRT / GPIOB LVDS/DVI) and pick initial mode.
    static EdidModeInfo s_i915_edid{};
    s_i915_edid = EdidModeInfo{};
    const bool got_edid = d.lvds_active
        ? (i915_probe_edid_gpio(d.mmio, kRegGpioB, &s_i915_edid) || i915_probe_edid_gpio(d.mmio, kRegGpioA, &s_i915_edid))
        : (i915_probe_edid_gpio(d.mmio, kRegGpioA, &s_i915_edid) || i915_probe_edid_gpio(d.mmio, kRegGpioB, &s_i915_edid));
    uint32_t init_w = 1024u, init_h = 768u;
    if (got_edid) {
        d.base.edid_data = s_i915_edid.raw;
        d.base.edid_len  = sizeof(s_i915_edid.raw);
        edid_pick_supported_mode(s_i915_edid, &init_w, &init_h);
    }
    if (!i915_hw_set_mode(&d.base, init_w, init_h, 32u)) {
        if ((init_w != 1024u || init_h != 768u) &&
            i915_hw_set_mode(&d.base, 1024u, 768u, 32u)) {
            return &d.base;
        }
        return nullptr;
    }
    return &d.base;
}

} // namespace fb
