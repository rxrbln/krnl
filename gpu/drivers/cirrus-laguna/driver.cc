// Cirrus Logic CL-GD5464 / 5464BD / 5465 (Laguna3D): probe, the 3D data port, the BitBLT queue, idle and lockups
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The register path of the mesa-remeber kernel driver (laguna_dma.c lg_pio_run), which ran Quake and piglit on a 5465:
// the CPU writes every packet to the 3D data port and waits as the vendor's port copy loops do.

#include "drivers/cirrus-laguna/laguna.h"

#include "common/klog.h"
#include "common/pci_client.h"

namespace fb::laguna {

LgDev g_lg;

namespace {

constexpr uint64_t kLockupUs = 1000000;  // a full screen textured triangle takes far below this
constexpr uint64_t kSettleUs = 5000000;  // after a lockup: queued work may still finish
constexpr uint32_t kSpinPolls = 2000;

template <typename F> bool poll(LgDev* d, uint64_t timeout_us, F&& done) {
    if (done()) return true;
    const uint64_t start = now_us(d);
    for (uint32_t polls = 0; !done(); ++polls) {
        if (polls < kSpinPolls) continue;
        if (!d->ring || now_us(d) - start > timeout_us) return false;
        sleep_ms(d, 1);
    }
    return true;
}

uint32_t es(LgDev* d) { return r32(d->mmio, kEngStatus); }

// No engine reset is known: wait for the engine to stop, else give the 3D hardware up
void lockup(LgDev* d, const char* what) {
    ++d->lockups;
    if (d->ring)
        usr::KlogLine(*d->ring).s("[laguna] engine lockup at ").s(what).s(": status ").x(es(d)).s(" 2D ").x(r16(d->mmio, kStatus), 4);
    if (!poll(d, kSettleUs, [&] { return engine_idle(d); })) {
        d->dead = d->base.hw_lost = true;
        if (d->ring) usr::KlogLine(*d->ring).s("[laguna] engine does not stop, drawing disabled");
    }
    shadow_reset(d);
    d->last = 0, d->qfree = 0;
}

} // namespace

bool supported_device(uint16_t device) {
    return device == kDev5464 || device == kDev5464Bd || device == kDev5465;
}

// 5464 (00d4): BAR0 = MMIO (32 KiB), BAR1 = FB; 5464BD (00d5) & 5465 (00d6): BAR0 = FB, BAR1 = MMIO
void bar_indices(uint16_t device, uint32_t& fb_bar, uint32_t& mmio_bar) {
    if (device == kDev5464) fb_bar = 1u, mmio_bar = 0u;
    else fb_bar = 0u, mmio_bar = 1u;
}

uint32_t min_mmio_size(uint16_t device) { return device == kDev5465 ? kMmioSize : kMmioSize5464; }

const char* chip_name(uint16_t device) {
    return device == kDev5464 ? "CL-GD5464" : device == kDev5464Bd ? "CL-GD5464BD" : "CL-GD5465";
}

void sleep_ms(LgDev* d, uint32_t ms) {
    if (d->ring) usr::sleep_ms(*d->ring, ms);
}
uint64_t now_us(LgDev* d) { return d->ring ? usr::clock_us(*d->ring) : 0; }

bool wait_status(LgDev* d, uint32_t mask) {
    if (d->dead) return false;
    if (poll(d, kLockupUs, [&] { return !(es(d) & mask); })) return true;
    lockup(d, "3D");
    return false;
}

// Whole chip idle as the GDI driver tests it: twice the engine status, then the BitBLT status
bool engine_idle(LgDev* d) {
    const uint32_t mask = es(d) & kEsDlStopped ? 0x3e0u : kEsBusy;
    return !(es(d) & mask) && !(es(d) & mask) && !r16(d->mmio, kStatus);
}

// The engines share memory: one drains before the other starts
bool use_2d(LgDev* d) {
    if (d->dead) return false;
    if (d->last == 2 && !wait_status(d, kEsBusy)) return false;
    d->last = 1;
    return true;
}
bool use_3d(LgDev* d) {
    if (d->dead) return false;
    if (d->last == 1 && !poll(d, kLockupUs, [&] { return !r16(d->mmio, kStatus); })) return lockup(d, "2D"), false;
    d->last = 2;
    return true;
}

// Room for slots 16 bit writes in the BitBLT queue (a dword takes two)
bool queue(LgDev* d, uint32_t slots) {
    if (d->qfree >= slots) return d->qfree -= slots, true;
    if (!poll(d, kLockupUs, [&] { return (d->qfree = r8(d->mmio, kQfree)) >= slots; })) return lockup(d, "2D queue"), false;
    d->qfree -= slots;
    return true;
}

// A packet through the data port once the port took the last one; textured primitives of a mipmapped texture wait for
// the texture unit after them (CLVMD3D 0xb00b8b10: the engine stalled without)
bool port_packet(LgDev* d, const uint32_t* w, uint32_t n) {
    if (!wait_status(d, kEsPortBusy)) return false;
    for (uint32_t i = 0; i < n; ++i) w32(d->mmio, kPort, w[i]);
    ++d->packets;
    if ((w[0] & kPrimOpMask) == kPrimTriangle && (w[0] & kPrimTexture) && d->tex_wait)
        return wait_status(d, kEsPortBusy) && wait_status(d, kEsTexBusy);
    return true;
}

// One register of the 3D engine through the port, left out when it holds the value already
bool port_reg(LgDev* d, uint32_t reg, uint32_t v) {
    const uint32_t i = (reg - k3dParam) / 4;
    if (d->shadow_ok[i] && d->shadow[i] == v) return true;
    const uint32_t w[2] = {port_regs(reg, 1), v};
    if (!port_packet(d, w, 2)) return false;
    d->shadow[i] = v, d->shadow_ok[i] = true;
    return true;
}

void shadow_reset(LgDev* d) {
    for (bool& b : d->shadow_ok) b = false;
}

void lg_wait_idle(FbDev* self) {
    LgDev* d = dev_of(self);
    if (d->dead) return;
    if (!poll(d, kLockupUs, [&] { return engine_idle(d); })) lockup(d, "idle");
    d->qfree = 0;
}

namespace {

void lg_flush(FbDev*) {} // the port runs every packet at once

void hw_status(FbDev* self, gpu::Vec<char>& out) {
    const LgDev* d = dev_of(self);
    auto num = [&](const char* key, uint64_t v) {
        char s[24];
        int n = 0;
        do s[n++] = static_cast<char>('0' + v % 10), v /= 10;
        while (v);
        out.append(" ", 1), out.append(key, __builtin_strlen(key)), out.append("=", 1);
        while (n) out.append(&s[--n], 1);
    };
    num("triangles", d->triangles), num("primitives", d->prims), num("packets", d->packets), num("fills", d->fills), num("copies", d->copies);
    num("tex_pages", d->pages.size()), num("textures", tex_count(d)), num("lockups", d->lockups);
}

bool hw_vram_reclaim(FbDev* self) { return heap_reclaim(dev_of(self)); }

} // namespace

} // namespace fb::laguna

namespace fb {
using namespace laguna;

FbDev* probe_cirrus_laguna_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    // 5464: BAR0 MMIO / BAR1 FB; 5464BD & 5465: BAR0 FB / BAR1 MMIO; 5462 has no 3D engine
    if (!supported_device(p.device)) {
        usr::KlogLine(ring).s("[laguna] device ").x(p.device, 4).s(" not supported");
        return nullptr;
    }
    uint32_t fb_bar = 0, mmio_bar = 1;
    bar_indices(p.device, fb_bar, mmio_bar);
    const uintptr_t fb_va = abi::pci_bar_va(p, fb_bar), mmio = abi::pci_bar_va(p, mmio_bar);
    if (!fb_va || !mmio || p.bar[mmio_bar].map_size < min_mmio_size(p.device)) return nullptr;
    LgDev& d = g_lg;
    d = LgDev{};
    d.ring = &ring, d.mmio = mmio, d.device = p.device, d.rev = p.rev, d.base.name = "cirrus-laguna";
    d.vram = ((r16(mmio, kRif) & 7u) + 1u) << 20;
    if (p.bar[fb_bar].map_size < d.vram) d.vram = static_cast<uint32_t>(p.bar[fb_bar].map_size);
    if (d.vram < 2u << 20) return nullptr;
    const uint32_t mb = d.vram >> 20;
    d.il = mb == 2 || mb == 6 ? 1u : mb == 4 || mb == 8 ? 2u : 0u; // 1, 2 or 4 way (546X.DR table DS:0xA110)
    usr::KlogLine(ring).s("[laguna] ").s(chip_name(d.device)).s(" revision ").u(d.rev).s(", ").u(mb).s(" MB RDRAM, ").u(1u << d.il).s("-way interleave");

    w32(mmio, kEngClock, 0xc0u | (d.is_5465() && d.rev >= 2 ? 0x03000000u : 0u)); // D3D HAL HardwareInit
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(fb_va);
    d.base.vram_bytes = d.vram;
    d.base.hw_present = d.base.hw_2d_accel = d.base.hw_3d_accel = true;
    d.base.hw_status = hw_status;
    d.base.hw_flush = lg_flush, d.base.hw_wait_idle = lg_wait_idle;
    d.base.hw_vram_reclaim = hw_vram_reclaim;
    d.base.hw_set_mode = lg_hw_set_mode, d.base.hw_set_scanout = lg_hw_set_scanout;
    d.base.depths = kDepth8 | kDepth15 | kDepth16 | kDepth24 | kDepth32;
    init_2d(d.base);
    init_tex(d.base);
    init_pipe(d.base);
    if (!lg_display_init(&d)) return nullptr;
    return &d.base;
}

} // namespace fb
