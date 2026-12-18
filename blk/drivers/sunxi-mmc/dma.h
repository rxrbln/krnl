// Allwinner SD host, internal DMA for single and multiple block transfers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "host.h"

namespace blk::sunxi {

// Byte-addressed SDXC descriptors. Keep each segment below the 13-bit
// limit of older controllers, avoiding the per-model zero size encoding.
constexpr uint32_t kMaxTransfer = 64u * 1024, kSegment = 4096, kDmaBytes = kSegment + kMaxTransfer;
constexpr uint32_t kTrigger = 0x40, kAutoArg = 0x58, kDmac = 0x80, kDescBase = 0x84, kIdst = 0x88, kIdie = 0x8c;
constexpr uint32_t kDmaEnable = 1u << 5, kDmaReset = 1u << 2, kFifoReset = 1u << 1;
constexpr uint32_t kDmacOn = 1u << 7, kTxDone = 1u, kRxDone = 1u << 1, kDmaState = 15u << 13;
// IDST[12:10] only describes a fatal bus error. Bits 9,5,4,2 signal
// abnormal completion, card error, unavailable descriptor and bus error.
constexpr uint32_t kDmaErrors = 0x234, kDmaClear = 0x337, kDataBusy = 1u << 10;
constexpr uint32_t kAutoStop = 1u << 12, kAutoDone = 1u << 14, kAbort = 1u << 14;

inline void dma_barrier() {
    // The Pine HAL maps DmaMem as Normal Non-cacheable. Order it with MMIO.
#if defined(__aarch64__)
    asm volatile("dsb osh" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

template<class Bus>
bool dma_idle(Host<Bus>& host) {
    return !(host.io.read(kControl) & (kDmaEnable | kDmaReset | kFifoReset)) &&
           !(host.io.read(kDmac) & kDmacOn) && !(host.io.read(kIdst) & kDmaState);
}

template<class Bus>
bool dma_stop(Host<Bus>& host) {
    auto& io = host.io;
    io.write(kIdie, 0);
    io.write(kDmac, 0);
    io.write(kControl, kPio | kDmaReset | kFifoReset);
    if (!host.wait([&] { return dma_idle(host); })) {
        host.idst = io.read(kIdst);
        return false;
    }
    io.write(kIdst, kDmaClear);
    dma_barrier();
    return true;
}

// A private, contiguous DMA allocation keeps the destination untouched on
// error and avoids sharing cache lines or partial sectors with the client.
template<class Bus, class Mem>
bool dma_transfer(Host<Bus>& host, const Mem& mem, uint64_t sector, uint8_t* dst, const uint8_t* src, uint32_t len) {
    const bool write = src != nullptr;
    if (write ? (dst || !host.writable || (len & 511u)) : !dst) return false;
    if (!len || len > kMaxTransfer || sector >= host.blocks ||
        !mem.va || !mem.pa || (mem.pa & 3u) || (mem.bytes < kDmaBytes) ||
        mem.pa > (uint64_t{1} << 32) - kDmaBytes) return false;
    const uint32_t bytes = (len + 511u) & ~511u;
    if (bytes / 512 > host.blocks - sector) return false;
    const bool multi = bytes > 512;
    const uint32_t cmd = write ? (multi ? 25 : 24) : (multi ? 18 : 17);
    const uint32_t completion = write ? kTxDone : kRxDone;
    host.last_cmd = cmd;
    host.status = host.idst = 0;
    if (!dma_idle(host)) {
        host.idst = host.io.read(kIdst);
        return false;
    }

    constexpr uint32_t own = 1u << 31, card_error = 1u << 30, chain = 16, first = 8, last = 4, end = 32, no_irq = 2;
    auto* desc = reinterpret_cast<uint8_t*>(mem.va);
    if (write) __builtin_memcpy(desc + kSegment, src, len);
    const uint32_t base = static_cast<uint32_t>(mem.pa);
    const uint32_t count = (bytes + kSegment - 1) / kSegment;
    for (uint32_t i = 0; i < count; ++i) {
        uint8_t* d = desc + i * 16;
        const bool final = i + 1 == count;
        abi::wr_le32(d, own | chain | (i ? 0 : first) | (final ? last | end : no_irq));
        abi::wr_le32(d + 4, final ? bytes - i * kSegment : kSegment);
        abi::wr_le32(d + 8, base + (i + 1) * kSegment);
        abi::wr_le32(d + 12, final ? 0 : base + (i + 1) * 16);
    }
    dma_barrier();

    auto& io = host.io;
    if (multi) io.write(kAutoArg, 0);
    io.write(kBlock, 512);
    io.write(kCount, bytes);
    io.write(kTrigger, 0x20070008); // Burst 8, RX watermark 7, TX watermark 8.
    io.write(kControl, kDmaEnable | kDmaReset | kFifoReset);
    if (!host.wait([&] { return !(io.read(kControl) & (kDmaReset | kFifoReset)); })) {
        host.idst = io.read(kIdst);
        dma_stop(host);
        return false;
    }
    io.write(kDmac, 1); // Software reset
    io.write(kDescBase, base);
    io.write(kIdst, kDmaClear);
    io.write(kIdie, completion);
    io.write(kDmac, kDmacOn | 2); // Fixed burst

    const uint32_t arg = static_cast<uint32_t>(host.block_addressed ? sector : sector * 512);
    const uint32_t flags = kR1 | kData | kWaitData | (write ? kWrite : 0) | (multi ? kAutoStop : 0);
    const bool done = host.command(host.last_cmd, arg, flags) && !(io.read(kResp0) & 0xffffe008u) &&
        host.wait([&] {
            host.idst = io.read(kIdst);
            host.status = io.read(kInterrupt);
            if ((host.idst & kDmaErrors) || (host.status & kErrors)) return true;
            if (!(host.idst & completion) || !(host.status & (multi ? kAutoDone : kDataDone))) return false;
            return (io.read(kStatus) & (kEmpty | kBusy | kDataBusy)) == kEmpty;
        }, write ? 1000000u : 250000u);

    // Snapshot both sticky status registers before resetting the engine.
    // A failed engine reset can still leave the card streaming on DAT.
    host.idst |= io.read(kIdst);
    host.status |= io.read(kInterrupt);
    const bool stopped = dma_stop(host);
    if (!done || !stopped || (host.idst & kDmaErrors) || (host.status & kErrors)) {
        if (multi && !(host.status & kAutoDone)) {
            const uint32_t status = host.status;
            host.command(12, 0, kR1 | kAbort);
            host.last_cmd = cmd;
            host.status = status;
        }
        return false;
    }
    for (uint32_t i = 0; i < count; ++i)
        if (abi::rd_le32(desc + i * 16) & (own | card_error)) return false;
    if (write) return host.programmed();
    __builtin_memcpy(dst, desc + kSegment, len);
    return true;
}

template<class Bus, class Mem>
bool dma_read(Host<Bus>& host, const Mem& mem, uint64_t sector, uint8_t* dst, uint32_t len) {
    return dma_transfer(host, mem, sector, dst, nullptr, len);
}

template<class Bus, class Mem>
bool dma_write(Host<Bus>& host, const Mem& mem, uint64_t sector, const uint8_t* src, uint32_t len) {
    return dma_transfer(host, mem, sector, nullptr, src, len);
}

} // namespace blk::sunxi
