// PC: floppy disk controller at 0x3F0 with ISA DMA channel 2
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/hwio.h"
#include "common/mem.h"
#include "common/read_all.h"
#include "drivers/floppy/fdc.h"
#include "usr/usr.h"

namespace blk {

#if defined(__x86_64__) || defined(__i386__)
namespace {

constexpr uint16_t kFdcBase = 0x3F0u;
constexpr uint32_t kFdcIrq = 6u;
constexpr uint8_t  kRegMsr = 4u;

// 8237 of the 8 bit channels; channel 2 is the floppy
constexpr uint16_t kDmaCh2Addr = 0x04u, kDmaCh2Count = 0x05u, kDmaMask = 0x0Au, kDmaMode = 0x0Bu, kDmaClearFf = 0x0Cu;
constexpr uint16_t kDmaCh2Page = 0x81u;
constexpr uint8_t  kDmaCh2 = 2u, kDmaMaskSet = 0x04u;
constexpr uint8_t  kDmaToMemory = 0x44u, kDmaToDevice = 0x48u; // single transfer mode

// Both sides of a cylinder of 36 sectors: the largest transfer of the driver
constexpr uint32_t kDmaBytes = 2u * 36u * 512u;

struct IsaFdc {
    FdcBus bus{};
    DmaMem dma{};
};

inline IsaFdc& of(FdcBus* bus) { return *reinterpret_cast<IsaFdc*>(bus); }

uint8_t reg_rd(FdcBus*, uint8_t reg) { return usr::inb(static_cast<uint16_t>(kFdcBase + reg)); }
void reg_wr(FdcBus*, uint8_t reg, uint8_t v) { usr::outb(static_cast<uint16_t>(kFdcBase + reg), v); }

void dma_start(FdcBus* bus, bool to_device, const uint8_t* data, uint32_t bytes) {
    IsaFdc& fdc = of(bus);
    if (to_device) __builtin_memcpy(reinterpret_cast<void*>(fdc.dma.va), data, bytes);
    blk_mb();
    const uint32_t pa = static_cast<uint32_t>(fdc.dma.pa), count = bytes - 1u;
    usr::outb(kDmaMask, kDmaMaskSet | kDmaCh2);
    usr::outb(kDmaClearFf, 0xFFu);
    usr::outb(kDmaMode, static_cast<uint8_t>((to_device ? kDmaToDevice : kDmaToMemory) | kDmaCh2));
    usr::outb(kDmaCh2Page, static_cast<uint8_t>(pa >> 16));
    usr::outb(kDmaCh2Addr, static_cast<uint8_t>(pa));
    usr::outb(kDmaCh2Addr, static_cast<uint8_t>(pa >> 8));
    usr::outb(kDmaClearFf, 0xFFu);
    usr::outb(kDmaCh2Count, static_cast<uint8_t>(count));
    usr::outb(kDmaCh2Count, static_cast<uint8_t>(count >> 8));
    usr::outb(kDmaMask, kDmaCh2);
}

uint32_t dma_end(FdcBus* bus, bool to_device, uint8_t* data, uint32_t bytes) {
    IsaFdc& fdc = of(bus);
    usr::outb(kDmaMask, kDmaMaskSet | kDmaCh2);
    usr::outb(kDmaClearFf, 0xFFu);
    uint32_t count = usr::inb(kDmaCh2Count);
    count |= static_cast<uint32_t>(usr::inb(kDmaCh2Count)) << 8;
    // the count is one less than the bytes left and wraps at the terminal count
    const uint32_t left = (count + 1u) & 0xFFFFu;
    const uint32_t moved = left < bytes ? bytes - left : 0u;
    blk_mb();
    if (!to_device && data) __builtin_memcpy(data, reinterpret_cast<const void*>(fdc.dma.va), moved);
    return moved;
}

void release(FdcBus* bus, abi::IoRing& ring) {
    IsaFdc& fdc = of(bus);
    fdc.dma.free(ring);
    usr::destroy(&fdc);
}

bool isa_has_fdc(abi::IoRing& ring) {
    usr::Vec<char> isa;
    if (!usr::read_all(ring, "/dev/isa", isa) || isa.size() < 9u) return false;
    const char* p = isa.data();
    const size_t n = isa.size();
    for (size_t i = 0; i + 7u <= n; ++i) {
        if (__builtin_memcmp(p + i, "PNP0700", 7) == 0) return true;
        if (i + 9u <= n && __builtin_memcmp(p + i, "fdc-82077", 9) == 0) return true;
    }
    return false;
}

} // namespace

BlkDev* probe_floppy_isa(abi::IoRing& ring) {
    if (!isa_has_fdc(ring)) return nullptr;
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, 5, 242)) != 0) return nullptr;
    if (usr::inb(kFdcBase + kRegMsr) == 0xFFu) return nullptr;

    usr::init_heap(&ring);
    IsaFdc* fdc = usr::make<IsaFdc>();
    if (!fdc) return nullptr;
    fdc->bus.rd = reg_rd;
    fdc->bus.wr = reg_wr;
    fdc->bus.dma_start = dma_start;
    fdc->bus.dma_end = dma_end;
    fdc->bus.release = release;
    fdc->bus.irq = kFdcIrq;

    // Memory the 8237 reaches: below 16 MiB, inside one 64 KiB page. Without it the data goes through the FIFO.
    if (fdc->dma.alloc(ring, kDmaBytes, 0, abi::kDmaIsa)) fdc->bus.dma_bytes = kDmaBytes;
    return attach_floppy(ring, &fdc->bus, 0);
}

#else

BlkDev* probe_floppy_isa(abi::IoRing&) { return nullptr; }

#endif

} // namespace blk
