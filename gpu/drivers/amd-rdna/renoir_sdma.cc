// Renoir SDMA 4.1.2, one synchronous VMID 0 ring.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-rdna/renoir_sdma.h"
#include "drivers/amd-rdna/renoir_blit.h"
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/common/firmware.h"
#include "drivers/amd-rdna/rdna_fw.h"

namespace fb::rdna {
namespace {
constexpr uint32_t kBase = 0x1260, kHalt = kBase + 0x2a, kRb = kBase + 0x80;
constexpr uint32_t kScratch = 8u << 20;
constexpr uint32_t kWords = 16384, kRing = 4 * kWords;
struct Sdma {
    const char* state = "off";
    uint32_t off = 0, seq = 0, saved = 0;
    uint64_t wp = 0;
    uint32_t fills = 0, copies = 0, staged = 0, scratch = 0;
    bool started = false;
    volatile uint32_t* ring = nullptr;
    void put(uint32_t w) { ring[wp++ % kWords] = abi::cpu_to_le32(w); }
    void address(uint64_t a) { put(static_cast<uint32_t>(a)); put(static_cast<uint32_t>(a >> 32)); }
    bool submit(Device& d) {
        // Retire all padding before the fence. No reuse across submissions
        // until the engine has consumed the preceding batch.
        while ((wp + 4) & 7) put(0);
        put(5);
        address(d.mc + off + kRing);
        put(++seq);
        d.flush();
        d.write(kRb + 5, static_cast<uint32_t>(wp * 4));
        d.write(kRb + 6, static_cast<uint32_t>(wp >> 30));
        const uint64_t start = usr::clock_us(*d.ring);
        for (unsigned i = 0; i < 1000000; ++i) {
            if (abi::le32_to_cpu(ring[kWords]) == seq) return true;
            if (!(i & 255) && usr::clock_us(*d.ring) - start > 50000) break;
        }
        return false;
    }
} q;

bool execute(Device& d, renoir::Blit op, uint64_t origin) {
    if (op.overlap) {
        // Snapshot the complete source before touching any destination
        // row. The two copies must retire in separate fenced batches.
        renoir::Blit save = op;
        save.dst = d.mc + q.scratch - origin;
        save.dp = op.row;
        save.emit(q, origin);
        if (!q.submit(d)) return false;
        op.src = save.dst;
        op.sp = op.row;
    }
    op.emit(q, origin);
    return q.submit(d);
}

bool transfer(FbDev* b, const Area& dst, const Area* src, uint32_t w, uint32_t h,
              uint32_t bytes, uint32_t pixel) {
    auto& d = *reinterpret_cast<Device*>(b);
    renoir::Blit op;
    if (!q.started || !op.plan(b->vram_bytes, dst, src, w, h, bytes, pixel)) return false;
    if (b->vram_low_end) {
        auto crosses = [&](uint64_t at, uint32_t pitch) {
            return at < b->vram_heap_start && at + uint64_t{op.rows - 1} * pitch + op.row > b->vram_low_end;
        };
        if (crosses(op.dst, op.dp) || (src && crosses(op.src, op.sp))) return false;
    }
    if (op.overlap && (!q.scratch || uint64_t{op.row} * op.rows > kScratch)) return false;
    if (!execute(d, op, d.boot_scanout)) {
        q.state = "timeout";
        sdma_stop(d);
        b->hw_2d_accel = false;
        b->hw_lost = true;
        return false;
    }
    if (op.overlap) ++q.staged;
    if (src) ++q.copies;
    else ++q.fills;
    return true;
}

bool smoke(Device& d) {
    // Two disjoint rectangles in the private page following the ring.
    auto* mem = q.ring + kWords + 64;
    const uint64_t base = d.mc + q.off + kRing + 256;
    constexpr uint32_t guard = 0x5ac33ca5, pixel = 0xdeadbeef;
    for (unsigned i = 0; i < 256; ++i) mem[i] = abi::cpu_to_le32(guard);
    const Area a{0, 64, 2, 1}, b{512, 80, 1, 1};
    renoir::Blit op;
    if (!op.plan(1024, a, nullptr, 11, 5, 4, pixel)) return false;
    op.emit(q, base);
    if (!q.submit(d)) return false;
    if (!op.plan(1024, b, &a, 11, 5, 4, 0)) return false;
    op.emit(q, base);
    if (!q.submit(d)) return false;
    for (unsigned i = 0; i < 256; ++i) {
        const bool filled = i >= 16 && i < 96 && i % 16 >= 2 && i % 16 < 13;
        const bool copied = i >= 148 && i < 248 && (i - 128) % 20 >= 1 && (i - 128) % 20 < 12;
        if (abi::le32_to_cpu(mem[i]) != (filled || copied ? pixel : guard)) return false;
    }
    if (q.scratch) {
        for (unsigned i = 0; i < 256; ++i) mem[i] = abi::cpu_to_le32(i);
        const Area first{0, 64}, next{64, 64};
        if (!op.plan(1024, next, &first, 16, 15, 4, 0) || !op.overlap || !execute(d, op, base)) return false;
        for (unsigned i = 0; i < 256; ++i)
            if (abi::le32_to_cpu(mem[i]) != (i < 16 ? i : i - 16)) return false;
    }
    return true;
}
}

void sdma_stop(Device& d) {
    if (!q.started) return;
    d.write(kRb, q.saved);
    d.write(kBase + 0x1c, d.read(kBase + 0x1c) & ~(1u << 18));
    d.write(kHalt, 1);
    (void)d.read(kHalt);
    q.started = false;
}

void sdma_start(Device& d, uint32_t visible) {
    // Keep the cursor allocation and the client heap at the same offsets
    // across service restarts. Optional overlap storage sits above both.
    const uint64_t scratch = (uint64_t{d.floor} + (32u << 20) + 4095) & ~4095ull;
    if (!q.off && scratch + kScratch <= visible) q.scratch = static_cast<uint32_t>(scratch);
    q.saved = d.read(kRb);
    q.state = "busy";
    if ((q.saved | d.read(kBase + 0x140) | d.read(kBase + 0x1a0)) & 1u ||
        d.read(kHalt) != 1 || !(d.read(kBase + 0x25) & 1u)) {
        d.bytes = d.floor;
        return;
    }
    q.state = "no-vram";
    if (!q.off && d.bytes - d.floor < (8u << 20)) return;
    if (q.off && (d.bytes < kRing + 4096 || ((d.bytes - kRing - 4096) & ~4095u) != q.off)) return;
    q.off = d.alloc(kRing + 4096, 4096);
    if (!q.off) return;
    const char* why = renoir_firmware(d);
    if (why) {
        q.state = why;
        if (d.read(0x16080) != 0x80000000u) d.bytes = d.floor;
        return;
    }
    q.ring = reinterpret_cast<volatile uint32_t*>(d.vram + q.off);
    for (unsigned i = 0; i < kWords + 64; ++i) q.ring[i] = 0;
    d.flush();
    const uint64_t addr = d.mc + q.off;
    q.state = "smu";
    if (d.read(0x1629a) != 1 && d.read(0x16282) > 1) return;
    d.write(0x1629a, 0);
    d.write(0x16292, 0);
    d.write(0x16282, 0xe);
    if (!d.wait(0x1629a, ~0u, 1, 100000)) return;
    // SDMA 4.1.2 initialization (AMD golden_settings_sdma_4_3).
    auto set = [&](uint32_t r, uint32_t mask, uint32_t value) {
        d.write(kBase + r, (d.read(kBase + r) & ~mask) | value);
    };
    set(0x1d, 0xfe931f07, 0x02831f07);
    set(0x1b, ~0u, 0x3f000100);
    set(0x1e, 0x0018773f, 2);
    set(0x1f, 0x0018773f, 2);
    set(0x87, 0xfffffff7, 0x00403000);
    set(0x1a, 0x003fff07, 0x40000051);
    set(0x48, 0x3ff, 0x3e0);
    set(0x3d, 0xfc000000, 0x03fbe1fe);
    d.write(kHalt, 0);
    d.write(kBase + 0x1c, d.read(kBase + 0x1c) | (1u << 18));
    d.write(kRb, 14u << 1);
    // The WPTR can survive a service restart. A backwards MMIO write
    // may be ignored, so start the empty queue at its existing position.
    const uint64_t initial = d.read(kRb + 5) | (uint64_t{d.read(kRb + 6)} << 32);
    q.wp = initial / 4;
    d.write(kRb + 3, static_cast<uint32_t>(initial));
    d.write(kRb + 4, static_cast<uint32_t>(initial >> 32));
    d.write(kRb + 1, static_cast<uint32_t>(addr >> 8));
    d.write(kRb + 2, static_cast<uint32_t>(addr >> 40));
    d.write(kRb + 7, 0x00403000); // MMIO WPTR, no polling
    d.write(kRb + 0x12, d.read(kRb + 0x12) & ~(1u << 28));
    d.write(kRb, (14u << 1) | 1u); // log2 ring size in dwords, VMID 0
    q.started = true;
    q.state = "fence-timeout";
    if (!q.submit(d)) { sdma_stop(d); return; }
    q.state = "readback";
    if (!smoke(d)) { sdma_stop(d); return; }
    q.state = "ready";
    d.base.hw_fill_area = [](FbDev* b, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t color) {
        return transfer(b, dst, nullptr, w, h, bytes, color);
    };
    d.base.hw_copy_area = [](FbDev* b, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
        return transfer(b, dst, &src, w, h, bytes, 0);
    };
    d.base.hw_2d_accel = true;
}

void sdma_status(Device& d, gpu::Vec<char>& out) {
    auto text = [&](const char* s) { while (*s) (void)out.push(*s++); };
    auto hex = [&](const char* key, uint32_t value) {
        text(key);
        for (int n = 28; n >= 0; n -= 4) (void)out.push("0123456789abcdef"[value >> n & 15u]);
    };
    text(" sdma="); text(q.state);
    hex(" sdma_fills=", q.fills);
    hex(" sdma_copies=", q.copies);
    hex(" sdma_staged=", q.staged);
    hex(" sdma_seq=", q.seq);
    hex(" sdma_rp=", d.read(kRb + 3));
    hex(" sdma_wp=", d.read(kRb + 5));
    hex(" sdma_psp=", d.psp_status);
}
}
