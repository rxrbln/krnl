// Optional Pineview aperture storage for 00:02.0 on the Eee PC.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "core/vec.h"
#include "common/pci_client.h"

namespace fb::i915 {

#if defined(__x86_64__)
template<size_t N> static bool pineview_requested(abi::IoRing& ring, const char (&key)[N]) {
    constexpr size_t len = N - 1;
    char buf[1024];
    const int fd = usr::p9_open(ring, "/proc/cmdline", abi::kOpenRead);
    if (fd < 0) return false;
    const int n = usr::p9_read(ring, fd, buf, sizeof(buf));
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, fd, 0, 0, 0, 108));
    if (n >= int(sizeof(buf))) return false;
    for (int i = 0; i < n;) {
        while (i < n && buf[i] <= ' ') ++i;
        const int from = i;
        while (i < n && buf[i] > ' ') ++i;
        if (size_t(i - from) == len && !__builtin_memcmp(buf + from, key, len)) return true;
    }
    return false;
}

namespace pnv {
constexpr uint32_t page = 4096, first = 2048, limit = 8192, extended = 16384;
constexpr uint64_t top = 1ull << 32;

// As in Linux intel-gtt.c (intel_fake_agp_insert_entries), the driver
// owns entries beyond stolen memory once it owns the display and ring.
// The firmware has left arbitrary bits here. Never use them as addresses.
// Require the exact tested 8 MiB layout, including both reserved pages.
static uint32_t space(const I915Dev& d, const abi::PciDevInfo& pci, uint32_t bsm, uint32_t end = limit) {
    if (end != limit && end != extended) return 0;
    if (pci.vendor != 0x8086 || pci.device != 0xa011 || pci.bus || pci.slot != 2 || pci.func ||
        !d.gtt_va || d.gtt_valid_pages != first - 2 || d.gtt_max_entries < end ||
        !abi::pci_bar_is_mem(pci, 2) || !abi::pci_bar_is_mem(pci, 3) ||
        !d.base.pixels || abi::pci_bar_va(pci, 2) != reinterpret_cast<uintptr_t>(d.base.pixels) ||
        abi::pci_bar_va(pci, 3) != d.gtt_va) return 0;
    const auto& a = pci.bar[2];
    const auto& t = pci.bar[3];
    if (a.size < end * page || a.map_size < end * page ||
        t.size < end * 4 || t.map_size < end * 4 || (t.flags & abi::kPciBarWc)) return 0;
    if (bsm != 0x7f800000 || r32(d.mmio, kRegPgetblCtl) != 1 ||
        mmio_r32(d.gtt_va, 0) != (bsm | kGttPteValid) ||
        mmio_r32(d.gtt_va, (first - 2) * 4) != 0x7fffe001 ||
        mmio_r32(d.gtt_va, (first - 1) * 4)) return 0;
    return end - first;
}

// Read each posted write back through the separate PTE BAR. Pineview uses
// i965 PTE encoding (Linux intel-gtt.c), here restricted to low 32-bit DMA.
static bool install(I915Dev& d, const uint64_t* pa, uint32_t n, const uint32_t* before) {
    if (!n || n > extended - first || first + n > d.gtt_max_entries) return false;
    for (uint32_t i = 0; i < n; ++i)
        if (mmio_r32(d.gtt_va, (first + i) * 4) != before[i] || !pa[i] || pa[i] >= top || (pa[i] & (page - 1))) return false;
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t offset = (first + i) * 4;
        if (!i915_gtt_map_page(&d, first + i, pa[i], true) ||
            mmio_r32(d.gtt_va, offset) != (uint32_t(pa[i]) | kGttPteValid)) return false;
    }
    return true;
}

static uint32_t tag(uint32_t index) { return 0x74e52000u ^ index; }

// Use only the aperture from this point. Verify the CPU and blitter see the
// actual page sequence before publishing a larger heap to the GPU server.
static bool verify(I915Dev& d, uint32_t n) {
    auto& fb = d.base;
    i915_wait_idle(&fb); // MI_FLUSH drops the map cache and the fence orders the first access.
    if (!d.ring_ready) return false;
    auto* p = fb.pixels + first * 1024;
    for (uint32_t i = 0; i < n; ++i)
        if (p[i * 1024] != tag(i)) return false;
    const size_t old = fb.vram_bytes;
    fb.vram_bytes = (first + n) * page;
    // Verify GPU reads into the reserved probe page in stolen memory
    // before allowing any writes to the newly mapped pages.
    bool ok = true;
    for (uint32_t i = 0; ok && i < n; i += 1024) {
        const uint32_t count = n - i < 1024 ? n - i : 1024;
        ok = pineview_copy_area(&fb, {old, 4, 0, 0}, {(first + i) * page, page, 0, 0}, 1, count, 4);
        i915_wait_idle(&fb);
        ok = ok && d.ring_ready;
        for (uint32_t j = 0; ok && j < count; ++j) ok = fb.pixels[old / 4 + j] == tag(i + j);
    }
    ok = ok && i915_hw_blit_2d(&fb, first * page, first * page, 1024, 1, 0, 0, 0, 1, n);
    i915_wait_idle(&fb);
    ok = ok && d.ring_ready;
    for (uint32_t i = 0; ok && i < n; ++i)
        ok = p[i * 1024] == tag(i) && p[i * 1024 + 1] == tag(i) && !p[i * 1024 + 2];
    if (ok) fb.vram_low_end = old, fb.vram_heap_start = first * page;
    else fb.vram_bytes = old;
    return ok;
}

static const char* expand(I915Dev& d, const abi::PciDevInfo& pci, bool large) {
    uint32_t bsm = 0;
    const auto bdf = abi::pci_encode_bdf(0, 2, 0);
    if (!usr::pci_cfg_read32(*d.ring, bdf, 0x5c, &bsm)) return "BSM unavailable";
    uint32_t n = large ? space(d, pci, bsm, extended) : 0;
    if (!n) n = space(d, pci, bsm);
    if (!n || !d.ring_ready || !d.base.hw_3d_accel) return "preflight refused";
    const Pipe other = d.display_plane == Pipe::kA ? Pipe::kB : Pipe::kA;
    if ((r32(d.mmio, dsp_cntr_reg(other)) & kDspPlaneEnable) ||
        (r32(d.mmio, kRegCurACntr) & 0x3fu) || (r32(d.mmio, kRegCurBCntr) & 0x3fu) ||
        r32(d.mmio, dsp_addr_reg(d.display_plane))) return "display busy";
    gpu::Vec<uint64_t> pa;
    gpu::Vec<uint32_t> before;
    if (!pa.resize(n) || !before.resize(n)) return "page list allocation failed";
    for (uint32_t i = 0; i < n; ++i) before[i] = mmio_r32(d.gtt_va, (first + i) * 4);
    const uint32_t bytes = n * page;
    auto& ring = *d.ring;
    auto q = usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, bytes, abi::kShmDmaPages, 0);
    q.aux[2] = top;
    const int32_t handle = usr::ring_call(ring, q);
    if (handle <= 0) return "allocation failed";
    uint64_t va = 0;
    q = usr::make_sqe(abi::OpCode::kShmMap, handle, 0, 0, 0, 0);
    q.aux[0] = reinterpret_cast<uintptr_t>(&va);
    bool ok = !usr::ring_call(ring, q) && va;
    q = usr::make_sqe(abi::OpCode::kDmaAlloc, handle, 0, bytes, abi::kDmaShmPages, 0);
    q.aux[0] = reinterpret_cast<uintptr_t>(pa.data());
    ok = ok && !usr::ring_call(ring, q);
    // The retained pin survives gpu-srv exit and blocks kexec. Never unpin
    // after the first PTE write, including on partial setup or fence timeout.
    q = usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapPciDmaKeep, 0);
    q.aux[0] = bdf;
    q.aux[1] = 2;
    if (!ok || usr::ring_call(ring, q)) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmUnmap, handle, 0, 0, 0, 0));
        return "pin or retention failed";
    }
    auto* cpu = reinterpret_cast<uint32_t*>(va);
    for (uint32_t i = 0; i < n; ++i) cpu[i * 1024] = tag(i);
    // Flush kernel zeroing too. The GPU accesses this memory uncached.
    for (uint32_t i = 0; i < bytes / 4; i += 16)
        asm volatile("clflush %0" : "+m"(cpu[i]) : : "memory");
    i915_mb();
    if (!install(d, pa.data(), n, before.data())) return "PTE readback failed";
    return verify(d, n) ? "verified" : "aperture or BLT failed";
}
} // namespace pnv
#endif
} // namespace fb::i915
