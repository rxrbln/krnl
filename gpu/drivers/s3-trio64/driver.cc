// S3 Trio64 / Aurora64V+ / Trio64UV+ / Vision864 / Vision968 PCI probe and lifecycle
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/s3-trio64/trio64.h"

#include "abi/pci.h"
#include "common/klog.h"

namespace fb::trio64 {

Trio64Dev g_trio64;

namespace {

struct ChipEntry {
    uint16_t id;
    Chip chip;
    const char* name;
    const char* info;
};

constexpr ChipEntry kChips[] = {
    {abi::kPciDevS3Trio64,     Chip::kTrio64,     "s3-trio64",     "S3 Trio64 / Trio64V+"},
    {abi::kPciDevS3Aurora64Vp, Chip::kAurora64Vp, "s3-aurora64v+", "S3 Aurora64V+"},
    {abi::kPciDevS3Trio64Uvp,  Chip::kTrio64Uvp,  "s3-trio64uv+",  "S3 Trio64UV+"},
    {abi::kPciDevS3Vision864,  Chip::kVision864,  "s3-vision864",  "S3 Vision864"},
    {abi::kPciDevS3Vision968,  Chip::kVision968,  "s3-vision968",  "S3 Vision968"},
};

uint32_t decode_vram_kb(const vga::Io& io) {
    // S3 CR36 bits [7:5]: 0=4M, 2=3M, 4=2M, 6=1M, 7=512K
    switch (io.cr(0x36u) >> 5) {
    case 0u: return 4096u;
    case 2u: return 3072u;
    case 4u: return 2048u;
    case 6u: return 1024u;
    case 7u: return 512u;
    default: return 1024u;
    }
}

void trio64_wait_idle_hook(FbDev* self) { (void)trio64_wait_idle(dev_of(self)); }
void trio64_flush_hook(FbDev* self) { (void)trio64_wait_idle(dev_of(self)); }
void trio64_stop_hook(FbDev* self) {
    Trio64Dev* s = dev_of(self);
    (void)trio64_wait_idle(s);
    (void)trio64_hw_cursor_move(self, 0, 0, false);
}

void trio64_status(FbDev* self, gpu::Vec<char>& out) {
    const Trio64Dev* s = dev_of(self);
    auto put = [&](const char* str) { while (*str) (void)out.push(*str++); };
    auto num = [&](uint64_t v) {
        char b[24];
        int n = 0;
        do b[n++] = static_cast<char>('0' + v % 10u), v /= 10u;
        while (v);
        while (n) (void)out.push(b[--n]);
    };
    put(" vram_kib="), num(s->vram_installed >> 10);
    put(" fills="), num(s->fills);
    put(" copies="), num(s->copies);
    put(" monos="), num(s->monos);
    put(" flips="), num(s->flips);
}

} // namespace

FbDev* attach(abi::IoRing* ring, uint16_t device, uintptr_t vram_va, uint64_t bar0_phys, size_t map_size,
              uintptr_t mmio, const vga::Io& io) {
    const ChipEntry* ent = nullptr;
    for (const ChipEntry& e : kChips)
        if (e.id == device) ent = &e;
    if (!ent || !vram_va || !mmio || !io.ok()) return nullptr;

    Trio64Dev* s = &g_trio64;
    *s = Trio64Dev{};
    s->ring = ring;
    s->device = device;
    s->chip = ent->chip;
    s->mmio = mmio;
    s->io = io;

    // Select color CRTC ports (0x3D4/0x3D5) and unlock S3 extended registers
    if (!(io.misc() & 1u)) io.misc(static_cast<uint8_t>(io.misc() | 1u));
    s3::unlock_ext(io);

    const uint32_t kb = decode_vram_kb(io);
    s->vram_installed = uint64_t{kb} << 10;
    uint64_t vram = s->vram_installed;
    if (map_size && vram > map_size) vram = map_size;
    if (vram < (512u << 10)) return nullptr;

    trio64_linear_setup(s, bar0_phys);

    FbDev& b = s->base;
    b.name = ent->name;
    b.hw_info = ent->info;
    b.hw_present = true;
    b.hw_cursor = true;
    b.pixels = reinterpret_cast<volatile uint32_t*>(vram_va);
    // Reserve top 1 KiB of VRAM for the 64x64 2-bit hardware cursor
    s->cursor_off = static_cast<uint32_t>((vram - kCursorBytes) & ~(kCursorBytes - 1u));
    b.vram_bytes = s->cursor_off;
    b.scanout_align = 4096u;
    b.depths = kDepth8 | kDepth15 | kDepth16 | kDepth24 | kDepth32;
    b.hw_set_mode = trio64_hw_set_mode;
    b.hw_set_scanout = trio64_hw_set_scanout;
    b.hw_cursor_set = trio64_hw_cursor_set;
    b.hw_cursor_move = trio64_hw_cursor_move;
    b.hw_wait_idle = trio64_wait_idle_hook;
    b.hw_flush = trio64_flush_hook;
    b.hw_stop = trio64_stop_hook;
    b.hw_status = trio64_status;
    trio64_init_2d(s);

    // Pick initial mode that fits cleanly inside VRAM
    static constexpr uint32_t kModes[][3] = {
        {1024, 768, 32}, {1024, 768, 16}, {800, 600, 32}, {800, 600, 16}, {640, 480, 16}, {640, 480, 8},
    };
    bool ok = false;
    for (const auto& m : kModes) {
        if (trio64_hw_set_mode(&b, m[0], m[1], m[2])) {
            ok = true;
            break;
        }
    }
    if (!ok) return nullptr;

    if (ring) {
        usr::KlogLine(*ring).s("[s3-trio64] ").s(ent->info).s(" (").x(device, 4).s(") ")
            .u(kb).s(" KiB, ").u(b.width).s("x").u(b.height).s(" depth ").u(b.depth());
    }
    return &b;
}

} // namespace fb::trio64

namespace fb {

FbDev* probe_s3_trio64_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace trio64;
    const uintptr_t bar0 = abi::pci_bar_va(pinfo, 0);
    if (!bar0 || pinfo.bar[0].map_size < kNewMmioOffset + kNewMmioSize) return nullptr;
    const uintptr_t mmio = bar0 + kNewMmioOffset;
    const vga::Io io = vga::mmio_io(mmio + kNewMmioVga);
    return attach(&ring, pinfo.device, bar0, pinfo.bar[0].addr, kNewMmioOffset, mmio, io);
}

} // namespace fb
