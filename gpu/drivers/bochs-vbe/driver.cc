// Bochs/QEMU VBE linear framebuffer driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/fb_drv.h"

namespace fb {
namespace {

// Bochs VBE Dispi register indices
constexpr uint16_t kVbeIdxId          = 0;
constexpr uint16_t kVbeIdxXres        = 1;
constexpr uint16_t kVbeIdxYres        = 2;
constexpr uint16_t kVbeIdxBpp         = 3;
constexpr uint16_t kVbeIdxEnable      = 4;
constexpr uint16_t kVbeIdxVirtWidth   = 6;
constexpr uint16_t kVbeIdxVirtHeight  = 7;
constexpr uint16_t kVbeIdxXOffset     = 8;
constexpr uint16_t kVbeIdxYOffset     = 9;
constexpr uint16_t kVbeIdxVideoMem64k = 10;

// QEMU extended registers at BAR2 + 0x600: their size, then the byte order the display reads pixels in
constexpr uintptr_t kQextSize = 0x600, kQextEndian = 0x604;
constexpr uint32_t kQextLittle = 0x1e1e1e1eu;

constexpr uint16_t kVbeDisabled       = 0x00u;
constexpr uint16_t kVbeEnabled        = 0x01u;
constexpr uint16_t kVbeLfbEnabled     = 0x40u;

#if defined(__i386__) || defined(__x86_64__)
inline void outw(uint16_t port, uint16_t val) { asm volatile("outw %0, %1" : : "a"(val), "Nd"(port)); }
inline uint16_t inw(uint16_t port) { uint16_t v = 0; asm volatile("inw %1, %0" : "=a"(v) : "Nd"(port)); return v; }
#endif

struct BochsVbeDev {
    FbDev base;
    uintptr_t mmio_regs = 0; // BAR2 + 0x500

    void vbe_write(uint16_t idx, uint16_t val) {
        if (mmio_regs != 0) {
            *reinterpret_cast<volatile uint16_t*>(mmio_regs + 0x500u + static_cast<uintptr_t>(idx) * 2u) =
                abi::cpu_to_le16(val);
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            return;
        }
#if defined(__i386__) || defined(__x86_64__)
        outw(0x01CEu, idx);
        outw(0x01CFu, val);
#else
        (void)idx; (void)val;
#endif
    }

    uint16_t vbe_read(uint16_t idx) {
        if (mmio_regs != 0) {
            return abi::le16_to_cpu(
                *reinterpret_cast<const volatile uint16_t*>(mmio_regs + 0x500u + static_cast<uintptr_t>(idx) * 2u));
        }
#if defined(__i386__) || defined(__x86_64__)
        outw(0x01CEu, idx);
        return inw(0x01CFu);
#else
        (void)idx;
        return 0;
#endif
    }
};

BochsVbeDev g_bochs{};

// VGA DAC of the std VGA: its ports 0x3c0.. at BAR2 + 0x400, or the legacy I/O ports
void dac_write(uint16_t port, uint8_t v) {
    if (g_bochs.mmio_regs != 0) {
        *reinterpret_cast<volatile uint8_t*>(g_bochs.mmio_regs + 0x400u + (port - 0x3C0u)) = v;
        return;
    }
#if defined(__i386__) || defined(__x86_64__)
    asm volatile("outb %0, %1" : : "a"(v), "Nd"(port));
#else
    (void)port, (void)v;
#endif
}

bool set_mode(FbDev* self, uint32_t w, uint32_t h, uint32_t depth) {
    const uint32_t bytes = depth_bpp(depth) / 8u, pitch = w * bytes;
    const uint64_t hw_vram = uint64_t{g_bochs.vbe_read(kVbeIdxVideoMem64k)} << 16;
    const uint64_t limit = (self->vram_bytes && self->vram_bytes < hw_vram) ? self->vram_bytes : hw_vram;
    if (!(self->depths & depth_bit(depth)) || !w || !h || w > 0xffffu || h > 0xffffu || uint64_t{pitch} * h > limit) return false;
    g_bochs.vbe_write(kVbeIdxEnable, kVbeDisabled);
    g_bochs.vbe_write(kVbeIdxXres, static_cast<uint16_t>(w));
    g_bochs.vbe_write(kVbeIdxYres, static_cast<uint16_t>(h));
    g_bochs.vbe_write(kVbeIdxBpp, static_cast<uint16_t>(depth));
    g_bochs.vbe_write(kVbeIdxVirtWidth, static_cast<uint16_t>(w));
    g_bochs.vbe_write(kVbeIdxVirtHeight, static_cast<uint16_t>(h));
    g_bochs.vbe_write(kVbeIdxXOffset, 0);
    g_bochs.vbe_write(kVbeIdxYOffset, 0);
    g_bochs.vbe_write(kVbeIdxEnable, kVbeEnabled | kVbeLfbEnabled);
    if (g_bochs.vbe_read(kVbeIdxXres) != w || g_bochs.vbe_read(kVbeIdxYres) != h || g_bochs.vbe_read(kVbeIdxBpp) != depth) return false;
    if (depth == 8) { // 6-bit DAC
        dac_write(0x3C8u, 0);
        for (uint32_t i = 0; i < 256u; ++i) {
            const uint32_t rgb = rgb332_palette(i);
            for (uint32_t sh = 24; sh; sh -= 8) dac_write(0x3C9u, static_cast<uint8_t>((rgb >> (sh - 8) & 0xffu) >> 2));
        }
    }
    self->width = w, self->height = h, self->pitch = pitch, self->fb_bytes = size_t{pitch} * h;
    return self->set_depth(depth);
}

} // namespace

FbDev* probe_bochs_vbe_pci(abi::IoRing& /*ring*/, const abi::PciDevInfo& pinfo) {
    // BAR0 = framebuffer, BAR2 = MMIO (VBE DISPI at +0x500), absent on the ISA-style std VGA.
    if (abi::pci_bar_va(pinfo, 0) == 0) return nullptr;
    g_bochs = BochsVbeDev{};
    g_bochs.mmio_regs = abi::pci_bar_va(pinfo, 2);
    if (!g_bochs.mmio_regs && !g_probe_scope.console) return nullptr; // the VBE ports 0x1ce/0x1cf belong to the console card

    const uint16_t id = g_bochs.vbe_read(kVbeIdxId);
    if ((id & 0xFFF0u) != 0xB0C0u) return nullptr;

    // Screen formats are little-endian pixel words; QEMU starts big-endian targets with big-endian ones
    if (g_bochs.mmio_regs && abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(g_bochs.mmio_regs + kQextSize)) >= 8u)
        *reinterpret_cast<volatile uint32_t*>(g_bochs.mmio_regs + kQextEndian) = kQextLittle;

    FbDev& b = g_bochs.base;
    b.name = "bochs-vbe";
    b.hw_present = true;
    b.depths = kDepth8 | kDepth15 | kDepth16 | kDepth24 | kDepth32;
    b.hw_set_mode = set_mode;
    if (!set_mode(&b, 320, 200, 32)) return nullptr;
    b.pixels = reinterpret_cast<volatile uint32_t*>(abi::pci_bar_va(pinfo, 0));
    // All of the video memory the device reports (vgamem_mb), as far as BAR 0 is mapped, holds BOs, too
    const uint64_t vram = uint64_t{g_bochs.vbe_read(kVbeIdxVideoMem64k)} << 16, mapped = pinfo.bar[0].map_size;
    b.vram_bytes = static_cast<size_t>(mapped && mapped < vram ? mapped : vram);
    return &b;
}

} // namespace fb
