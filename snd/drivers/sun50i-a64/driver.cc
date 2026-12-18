// Allwinner A64 codec and DMA playback
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/snd_drv.h"

namespace snd {
namespace {

constexpr uint32_t bit(unsigned n) { return uint32_t{1} << n; }

// The A64's internal I2S controller feeds AIF1 of the digital codec.
enum DaiReg : uint32_t {
    kDaiControl = 0x00, kDaiFormat = 0x04, kDaiFifo = 0x14, kDaiDma = 0x1c,
    kDaiClock = 0x24, kDaiTxCount = 0x28, kDaiTxChannels = 0x30, kDaiTxMap = 0x34,
};
enum CodecReg : uint32_t {
    kSystemClock = 0x0c, kModuleClock = 0x10, kModuleReset = 0x14, kSampleRate = 0x18,
    kAif1Clock = 0x40, kAif1DacData = 0x48, kAif1Volume = 0x58,
    kDacControl = 0x120, kDacVolume = 0x124, kDacRoute = 0x130,
};
enum DmaReg : uint32_t {
    kDmaInterruptEnable = 0x00, kDmaInterruptStatus = 0x10, kDmaGate = 0x28, kDmaStatus = 0x30,
    kChannelEnable = 0x100, kChannelPause = 0x104, kChannelDescriptor = 0x108,
};
constexpr uint32_t kQueueComplete = bit(2), kAllChannelInterrupts = 7;
constexpr uint32_t kPlaybackFifoPhys = 0x01c22c20, kEndOfChain = 0xfffff800u;
constexpr size_t kFrameBytes = 4, kChunkBytes = 16384;

struct DmaMemory {
    struct Descriptor {
        uint32_t config, source, destination, bytes, delay, next;
    } descriptor;
    alignas(64) uint8_t samples[kChunkBytes];
};

struct A64Audio {
    SndDev base;
    volatile uint32_t* dai;
    volatile uint32_t* codec;
    volatile uint32_t* analog;
    volatile uint32_t* dma;
    DmaMemory* memory;
    uint32_t memory_phys;
    uint32_t dma_irq;
};

A64Audio g_audio{};

uint8_t analog_read(const A64Audio& d, uint8_t address) {
    *d.analog = bit(28) | (static_cast<uint32_t>(address) << 16);
    return static_cast<uint8_t>(*d.analog);
}

void analog_write(A64Audio& d, uint8_t address, uint8_t value) {
    const uint32_t request = bit(28) | (static_cast<uint32_t>(address) << 16) | (static_cast<uint32_t>(value) << 8);
    *d.analog = request;
    *d.analog = request | bit(24);
    *d.analog = request;
}

bool set_volume(SndDev* base, uint8_t volume) {
    auto& d = *reinterpret_cast<A64Audio*>(base);
    constexpr uint8_t kHeadphone = 0, kVolumeMask = 0x3f;
    const uint8_t gain = static_cast<uint8_t>(volume * kVolumeMask / 100u);
    analog_write(d, kHeadphone, (analog_read(d, kHeadphone) & ~kVolumeMask) | gain);
    base->volume = volume;
    return true;
}

void configure_playback(A64Audio& d, abi::IoRing& ring) {
    constexpr uint32_t kAif1AndDac = bit(15) | bit(2), kUnityStereo = 0xa0a0;
    d.codec[kSystemClock / 4] = bit(11) | (2u << 8) | bit(3); // AIF1 from the audio PLL
    d.codec[kModuleClock / 4] = kAif1AndDac;
    d.codec[kModuleReset / 4] = kAif1AndDac;
    d.codec[kSampleRate / 4] = 8u << 12; // AIF1 at 48 kHz
    d.codec[kAif1Clock / 4] = bit(15) | (6u << 9) | (1u << 6) | (1u << 4); // Slave I2S, 16-bit stereo
    d.codec[kAif1DacData / 4] = bit(15) | bit(14);
    d.codec[kAif1Volume / 4] = kUnityStereo;
    d.codec[kDacVolume / 4] = kUnityStereo;
    d.codec[kDacRoute / 4] = bit(15) | bit(11); // AIF1 slot 0 left/right to the corresponding DAC
    d.codec[kDacControl / 4] = bit(15);

    d.dai[kDaiControl / 4] = bit(8) | bit(0); // Enable serial output 0 in clock master mode.
    d.dai[kDaiFormat / 4] = 0;               // I2S, 16-bit samples and slots.
    d.dai[kDaiTxChannels / 4] = 1;
    d.dai[kDaiTxMap / 4] = 0x76543210u;
    d.dai[kDaiClock / 4] = bit(7) | (1u << 4) | 2u; // MCLK = PLL/4, BCLK = MCLK/4.
    d.dai[kDaiFifo / 4] = 0x00040000u | bit(25) | bit(2); // Flush TX; pack the low 16 bits.
    d.dai[kDaiTxCount / 4] = 0;
    d.dai[kDaiControl / 4] = bit(8) | bit(2) | bit(0);
    d.dai[kDaiDma / 4] = bit(7);

    // Select the DAC directly, enable the amp muted at low gain, then unmute it.
    analog_write(d, 0x0a, bit(7) | bit(6));
    analog_write(d, 0x00, bit(6));
    set_volume(&d.base, d.base.volume);
    usr::sleep_ms(ring, 20u);
    analog_write(d, 0x0a, bit(7) | bit(6) | bit(3) | bit(2));
}

int32_t write_pcm(SndDev* base, abi::IoRing& ring, const void* pcm, size_t bytes) {
    auto& d = *reinterpret_cast<A64Audio*>(base);
    const size_t count = (bytes < kChunkBytes ? bytes : kChunkBytes) & ~(kFrameBytes - 1u);
    if (!count) return 0;
    __builtin_memcpy(d.memory->samples, pcm, count);
    constexpr uint32_t kConfig = 1u | bit(9) | (1u << 6) | // SDRAM request, 16-bit width, burst of four.
                                 ((15u | bit(5) | bit(9) | (1u << 6)) << 16); // Fixed 16-bit audio FIFO.
    d.memory->descriptor = {kConfig, d.memory_phys + static_cast<uint32_t>(offsetof(DmaMemory, samples)), kPlaybackFifoPhys,
                            static_cast<uint32_t>(count), 8, kEndOfChain};
#if defined(__aarch64__)
    asm volatile("dsb oshst" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
    d.dma[kDmaInterruptStatus / 4] = kAllChannelInterrupts;
    d.dma[kChannelDescriptor / 4] = d.memory_phys;
    d.dma[kChannelEnable / 4] = 1;

    for (unsigned waits = 0; waits < 16; ++waits) {
        if (d.dma[kDmaInterruptStatus / 4] & kQueueComplete) {
            d.dma[kDmaInterruptStatus / 4] = kAllChannelInterrupts;
            base->frames_played += count / kFrameBytes;
            return static_cast<int32_t>(count);
        }
        if (d.dma_irq) {
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqWait, d.dma_irq, 0, 0, 10, 261));
        } else {
            usr::sleep_ms(ring, 10);
        }
    }
    d.dma[kChannelEnable / 4] = 0;
    d.dma[kDmaInterruptStatus / 4] = kAllChannelInterrupts;
    ++base->underruns;
    usr::KlogLine(ring).s("[snd] A64 audio DMA timed out, state=").x(d.dma[kDmaStatus / 4], 8)
        .s(" i2s_tx=").u(d.dai[kDaiTxCount / 4]);
    return abi::kErrIo;
}

} // namespace

SndDev* probe_a64_audio(abi::IoRing& ring) {
    auto& d = g_audio;
    for (uint32_t i = 0; i < 32u; ++i) {
        abi::PlatformDevInfo dev{};
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&dev),
                                  sizeof(dev), abi::kDevMapPlatform, 260);
        q.aux[0] = i;
        const int32_t rc = usr::ring_call(ring, q);
        if (rc == abi::kErrNoEnt) break;
        if (rc != 0) continue;
        auto* mmio = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(dev.mmio_va));
        switch (dev.kind) {
        case abi::kPlatformA64AudioDai: d.dai = mmio; break;
        case abi::kPlatformA64AudioDigital: d.codec = mmio; break;
        case abi::kPlatformA64AudioAnalog: d.analog = mmio; break;
        case abi::kPlatformA64AudioDma: d.dma = mmio; d.dma_irq = dev.irq; break;
        }
    }
    if (!d.dai || !d.codec || !d.analog || !d.dma) return nullptr;

    uint64_t va = 0, pa = 0;
    abi::Sqe alloc = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, sizeof(DmaMemory), 0, 262);
    alloc.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    alloc.aux[1] = reinterpret_cast<uintptr_t>(&va);
    alloc.aux[2] = uint64_t{1} << 32;
    if (usr::ring_call(ring, alloc) != 0) return nullptr;
    d.memory = reinterpret_cast<DmaMemory*>(static_cast<uintptr_t>(va));
    d.memory_phys = static_cast<uint32_t>(pa);

    d.dma[kDmaGate / 4] = bit(2);
    d.dma[kChannelEnable / 4] = 0;
    d.dma[kChannelPause / 4] = 0;
    d.dma[kDmaInterruptStatus / 4] = kAllChannelInterrupts;
    if (d.dma_irq && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, d.dma_irq, 0, 0, 0, 263)) != 0)
        d.dma_irq = 0;
    d.dma[kDmaInterruptEnable / 4] = (d.dma[kDmaInterruptEnable / 4] & ~kAllChannelInterrupts) |
                                    (d.dma_irq ? kQueueComplete : 0u);

    d.base.name = "sun50i-a64-headphone";
    d.base.hw_present = true;
    d.base.volume = 45;
    d.base.write_pcm = write_pcm;
    d.base.set_volume = set_volume;
    configure_playback(d, ring);
    usr::KlogLine(ring).s("[snd] A64 headphone codec ready, DMA IRQ ").u(d.dma_irq);
    return &d.base;
}

} // namespace snd
