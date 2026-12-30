// Generic AC'97 PCI audio controller driver (ICH-class, nForce, AMD, SiS 7012, ALi M5455)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/snd_drv.h"

namespace snd {
namespace {

#if defined(__i386__) || defined(__x86_64__)

constexpr uint32_t kAc97DmaBytes  = 4096u; // descriptors
constexpr uint32_t kAc97BdlCount  = 32u;
constexpr uint32_t kAc97BufBytes  = 1920u;  // of capture: 10 ms @ 48 kHz stereo 16-bit (480 frames = 960 samples)

// NAM (Native Audio Mixer) 16-bit AC'97 2.x codec register offsets
constexpr uint16_t kNamReset          = 0x00u;
constexpr uint16_t kNamMasterVol      = 0x02u;
constexpr uint16_t kNamAuxOutVol      = 0x04u;
constexpr uint16_t kNamMonoVol        = 0x06u;
constexpr uint16_t kNamPcmOutVol      = 0x18u;
constexpr uint16_t kNamRecSel         = 0x1Au;
constexpr uint16_t kNamRecGain        = 0x1Cu;
constexpr uint16_t kNamExtAudioId     = 0x28u;
constexpr uint16_t kNamExtAudioCtrl   = 0x2Au;
constexpr uint16_t kNamPcmFrontDacRate = 0x2Cu;
constexpr uint16_t kNamPcmLrAdcRate   = 0x32u;

// Bus Master PCM Out channel relative register offsets (shared by Intel ICH @ NABM+0x10 and ALi M5455 @ BAR0+0x50)
constexpr uint16_t kPoBdbar = 0x00u; // 32-bit PCM Out BDL physical base address
constexpr uint16_t kPoCiv   = 0x04u; // 8-bit Current Index Value
constexpr uint16_t kPoLvi   = 0x05u; // 8-bit Last Valid Index
constexpr uint16_t kPoSr    = 0x06u; // 16-bit Status Register
constexpr uint16_t kPoPicb  = 0x08u; // 16-bit samples left in the current buffer
constexpr uint16_t kPoCr    = 0x0Bu; // 8-bit Control Register

// Intel ICH NABM global register offsets
constexpr uint16_t kNabmPoOffset = 0x10u;
constexpr uint16_t kNabmGlobCnt  = 0x2Cu; // 32-bit Global Control
constexpr uint16_t kNabmGlobSta  = 0x30u; // 32-bit Global Status

// ALi / ULi M5455 (10b9:5455) single-BAR0 register offsets
constexpr uint16_t kAliScr         = 0x00u; // 32-bit System Control Register
constexpr uint16_t kAliDmacr       = 0x08u; // 32-bit DMA Control Register
constexpr uint16_t kAliInterruptSr = 0x18u; // 32-bit Interrupt Status Register
constexpr uint16_t kAliCpr         = 0x20u; // 16-bit Codec Command Port Data
constexpr uint16_t kAliCprAddr     = 0x22u; // 16-bit Codec Command Port Address
constexpr uint16_t kAliSpr         = 0x24u; // 16-bit Codec Status Port Data
constexpr uint16_t kAliCspsr       = 0x38u; // 32-bit Codec Serial Port Status Register
constexpr uint16_t kAliPoOffset    = 0x50u; // PCM Out bus-master channel block base

constexpr uint32_t kAliScrReset         = 1u << 31;
constexpr uint32_t kAliDmacrPoStart     = 1u << 1;
constexpr uint32_t kAliCspsrWriteOk     = 0x00000001u;
constexpr uint32_t kAliCspsrReadOk      = 0x00000002u;
constexpr uint32_t kAliCspsrCodecReady  = 0x00000008u;
constexpr uint16_t kAliCprAddrRead      = 0x0080u;

// PO_SR status bits
constexpr uint16_t kPoSrClearMask = 0x001Cu; // LVBCI | BCIS | FIFOE

// PO_CR control bits
constexpr uint8_t kPoCrRun   = 0x01u; // Run/Pause Bus Master
constexpr uint8_t kPoCrReset = 0x02u; // Reset Registers


struct [[gnu::packed]] Ac97Bdl {
    uint32_t addr;
    uint16_t samples; // Number of 16-bit samples (not stereo frames)
    uint16_t flags;
};
static_assert(sizeof(Ac97Bdl) == 8);

struct Ac97Dev {
    SndDev   base;
    uint16_t nam = 0;
    uint16_t nabm = 0;
    uint16_t po_base = 0;
    uint16_t pi_base = 0;
    uint16_t po_sr_off = kPoSr;
    bool     variable_rate = false;
    bool     is_ali_5455 = false;
    bool     bdl_in_bytes = false;
    Ac97Bdl* bdl = nullptr;
    uint32_t bdl_pa = 0;
    uint32_t from = 0, ring_bytes = 0;
    Ac97Bdl* pi_bdl = nullptr;
    uint8_t* pi_buf = nullptr;
    uint32_t pi_bdl_pa = 0;
    uint32_t pi_buf_pa = 0;
    uint8_t  pi_idx = 0;
    bool     pi_running = false;
};

Ac97Dev g_ac97{};

inline uintptr_t ac97_dma_va() {
#if __SIZEOF_POINTER__ == 8
    return 0x0000001000240000ULL;
#elif defined(__i386__)
    return 0x20080000U;
#else
    return 0x10240000U;
#endif
}

inline void ac97_mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

inline uint8_t inb(uint16_t port) {
    uint8_t v = 0;
    asm volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}

inline void outb(uint16_t port, uint8_t val) {
    asm volatile("outb %0, %1" : : "a"(val), "Nd"(port));
}

inline uint16_t inw(uint16_t port) {
    uint16_t v = 0;
    asm volatile("inw %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}

inline void outw(uint16_t port, uint16_t val) {
    asm volatile("outw %0, %1" : : "a"(val), "Nd"(port));
}

inline uint32_t inl(uint16_t port) {
    uint32_t v = 0;
    asm volatile("inl %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}

inline void outl(uint16_t port, uint32_t val) {
    asm volatile("outl %0, %1" : : "a"(val), "Nd"(port));
}

void ac97_codec_write(const Ac97Dev* d, uint16_t reg, uint16_t val) {
    if (!d->is_ali_5455) {
        outw(static_cast<uint16_t>(d->nam + reg), val);
        return;
    }
    const uint16_t base = d->nabm;
    outl(static_cast<uint16_t>(base + kAliCspsr), kAliCspsrWriteOk);
    outw(static_cast<uint16_t>(base + kAliCpr), val);
    outw(static_cast<uint16_t>(base + kAliCprAddr), static_cast<uint16_t>(reg & 0x7Eu));
    for (uint32_t s = 0; s < 10000u; ++s) {
        if ((inl(static_cast<uint16_t>(base + kAliCspsr)) & kAliCspsrWriteOk) != 0u) break;
    }
    outl(static_cast<uint16_t>(base + kAliCspsr), kAliCspsrWriteOk);
}

uint16_t ac97_codec_read(const Ac97Dev* d, uint16_t reg) {
    if (!d->is_ali_5455) {
        return inw(static_cast<uint16_t>(d->nam + reg));
    }
    const uint16_t base = d->nabm;
    outl(static_cast<uint16_t>(base + kAliCspsr), kAliCspsrReadOk);
    outw(static_cast<uint16_t>(base + kAliCprAddr), static_cast<uint16_t>((reg & 0x7Eu) | kAliCprAddrRead));
    for (uint32_t s = 0; s < 10000u; ++s) {
        if ((inl(static_cast<uint16_t>(base + kAliCspsr)) & kAliCspsrReadOk) != 0u) break;
    }
    const uint16_t val = inw(static_cast<uint16_t>(base + kAliSpr));
    outl(static_cast<uint16_t>(base + kAliCspsr), kAliCspsrReadOk);
    return val;
}

bool ac97_set_volume(SndDev* self, uint8_t vol) {
    auto* d = reinterpret_cast<Ac97Dev*>(self);
    if (vol > 100u) vol = 100u;
    d->base.volume = vol;

    uint16_t reg = 0x0000u;
    if (vol == 0u) {
        reg = 0x8000u; // Mute
    } else if (vol < 100u) {
        const uint16_t att = static_cast<uint16_t>(((100u - vol) * 31u) / 100u);
        reg = static_cast<uint16_t>((att << 8) | att);
    }
    ac97_codec_write(d, kNamMasterVol, reg);
    ac97_codec_write(d, kNamAuxOutVol, reg);
    ac97_codec_write(d, kNamMonoVol, static_cast<uint16_t>(reg & 0x803Fu));
    ac97_codec_write(d, kNamPcmOutVol, reg);
    return true;
}

// Each of the 32 descriptors has a part of the ring. The controller stops at the last valid one, so that has to stay behind it.
void ac97_keep_going(const Ac97Dev* d) {
    const uint8_t civ = inb(static_cast<uint16_t>(d->po_base + kPoCiv));
    outb(static_cast<uint16_t>(d->po_base + kPoLvi), static_cast<uint8_t>((civ + kAc97BdlCount - 1u) % kAc97BdlCount));
}

bool ac97_open(SndDev* self, abi::IoRing&, uint32_t, const PcmFormat& f, const PlayRing& mem, uint32_t& from) {
    auto* d = reinterpret_cast<Ac97Dev*>(self);
    if (f.channels != 2u || f.bits != 16u || mem.bytes % kAc97BdlCount) return false;
    if (f.rate != d->base.sample_rate) {
        if (!d->variable_rate) return false;
        ac97_codec_write(d, kNamPcmFrontDacRate, static_cast<uint16_t>(f.rate <= 48000u ? f.rate : 0u));
        if (ac97_codec_read(d, kNamPcmFrontDacRate) != f.rate) { // it has set the nearest one that it has
            ac97_codec_write(d, kNamPcmFrontDacRate, static_cast<uint16_t>(d->base.sample_rate));
            return false;
        }
        d->base.sample_rate = f.rate;
    }
    const uint32_t part = mem.bytes / kAc97BdlCount;
    from -= from % part;
    for (uint32_t i = 0; i < kAc97BdlCount; ++i) {
        d->bdl[i].addr = abi::cpu_to_le32(static_cast<uint32_t>(mem.pa) + (from + i * part) % mem.bytes);
        d->bdl[i].samples = abi::cpu_to_le16(static_cast<uint16_t>(d->bdl_in_bytes ? part : part / 2u));
        d->bdl[i].flags = 0;
    }
    ac97_mb();
    outb(static_cast<uint16_t>(d->po_base + kPoCr), kPoCrReset);
    for (uint32_t spin = 0; spin < 100000u && (inb(static_cast<uint16_t>(d->po_base + kPoCr)) & kPoCrReset); ++spin) {}
    outw(static_cast<uint16_t>(d->po_base + d->po_sr_off), kPoSrClearMask);
    outl(static_cast<uint16_t>(d->po_base + kPoBdbar), d->bdl_pa);
    d->from = from, d->ring_bytes = mem.bytes;
    return true;
}

bool ac97_run(SndDev* self, abi::IoRing&, uint32_t, bool on) {
    const auto* d = reinterpret_cast<const Ac97Dev*>(self);
    ac97_keep_going(d);
    outb(static_cast<uint16_t>(d->po_base + kPoCr), on ? kPoCrRun : 0u);
    if (d->is_ali_5455 && on) outl(static_cast<uint16_t>(d->nabm + kAliDmacr), kAliDmacrPoStart);
    return true;
}

uint32_t ac97_position(SndDev* self, abi::IoRing&, uint32_t, uint32_t) {
    const auto* d = reinterpret_cast<const Ac97Dev*>(self);
    const uint32_t part = d->ring_bytes / kAc97BdlCount;
    const uint16_t picb = static_cast<uint16_t>(d->po_base + (d->po_sr_off == kPoSr ? kPoPicb : kPoSr)); // SiS has these two the other way round
    uint32_t civ = 0, left = 0;
    do { // of the same descriptor
        civ = inb(static_cast<uint16_t>(d->po_base + kPoCiv));
        left = inw(picb) * (d->bdl_in_bytes ? 1u : 2u);
    } while (civ != inb(static_cast<uint16_t>(d->po_base + kPoCiv)));
    ac97_keep_going(d);
    return (d->from + civ % kAc97BdlCount * part + (left && left <= part ? part - left : 0u)) % d->ring_bytes;
}

#endif // __i386__ || __x86_64__

} // namespace

SndDev* probe_ac97_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
#if defined(__i386__) || defined(__x86_64__)
    // Generic class-driven probe for PCI Multimedia Audio Controllers (cls=04:01).
    if (pinfo.cls != 0x04u || pinfo.sub != 0x01u) return nullptr;
    const uint16_t bar0 = abi::pci_bar_port(pinfo, 0);
    if (bar0 == 0u) return nullptr;

    const bool is_ali = (pinfo.vendor == abi::kPciVendAli && pinfo.device == abi::kPciDevAliM5455);
    const bool is_sis = (pinfo.vendor == 0x1039u && pinfo.device == 0x7012u);

    uint16_t nam = bar0;
    uint16_t nabm = bar0;
    uint16_t po_base = static_cast<uint16_t>(bar0 + kAliPoOffset);
    const uint16_t po_sr_off = is_sis ? 0x08u : kPoSr;

    if (!is_ali) {
        // Standard ICH-class AC'97 layout: BAR0 = NAM (I/O), BAR1 = NABM (I/O)
        // Covers Intel ICH0-7, AMD 768/8111, NVIDIA nForce, SiS 7012, QEMU/VBox without PCI ID tables.
        uint32_t bar1 = 0u;
        abi::Sqe bsq = usr::make_sqe(abi::OpCode::kDevMap, 0,
                                     reinterpret_cast<uintptr_t>(&bar1),
                                     sizeof(bar1), 4u, 240);
        bsq.aux[0] = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
        bsq.aux[1] = abi::kPciRegBar1;
        if (usr::ring_call(ring, bsq) != 0 || (bar1 & 1u) == 0u) return nullptr;
        nabm = static_cast<uint16_t>(bar1 & ~3u);
        if (nabm == 0u) return nullptr;
        po_base = static_cast<uint16_t>(nabm + kNabmPoOffset);

        // Cold reset via GLOB_CNT (deassert cold reset, 2ch, 16-bit PCM)
        outl(static_cast<uint16_t>(nabm + kNabmGlobCnt), 0x00000002u);

        // Wait up to ~50 ms for Primary Codec Ready (GLOB_STA bit 8 = 0x100)
        bool codec_ready = false;
        for (uint32_t ms = 0; ms < 50u; ++ms) {
            const uint32_t sta = inl(static_cast<uint16_t>(nabm + kNabmGlobSta));
            if (sta != 0xFFFFFFFFu && (sta & 0x00000100u) != 0u) {
                codec_ready = true;
                break;
            }
            usr::sleep_ms(ring, 1u);
        }
        if (!codec_ready) return nullptr;
    } else {
        // ALi M5455 single-BAR0 cold reset via SCR bit 31, then 2ch 16-bit PCM mode
        outl(static_cast<uint16_t>(nabm + kAliScr), kAliScrReset);
        usr::sleep_ms(ring, 1u);
        outl(static_cast<uint16_t>(nabm + kAliScr), 0x00000000u);
        outl(static_cast<uint16_t>(nabm + kAliInterruptSr), 0xFFFFFFFFu);

        // Wait up to ~50 ms for Primary Codec Ready (CSPSR bit 3 = 0x08)
        bool codec_ready = false;
        for (uint32_t ms = 0; ms < 50u; ++ms) {
            const uint32_t sta = inl(static_cast<uint16_t>(nabm + kAliCspsr));
            if (sta != 0xFFFFFFFFu && (sta & kAliCspsrCodecReady) != 0u) {
                codec_ready = true;
                break;
            }
            usr::sleep_ms(ring, 1u);
        }
        if (!codec_ready) return nullptr;
    }

    // Descriptors below 4 GiB
    const uintptr_t va = ac97_dma_va();
    uint64_t pa64 = 0u;
    abi::Sqe dsq = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, va, kAc97DmaBytes, 0u, 242);
    dsq.aux[0] = reinterpret_cast<uintptr_t>(&pa64);
    if (usr::ring_call(ring, dsq) != 0 || pa64 == 0u || pa64 + kAc97DmaBytes > 0xFFFFFFFFULL) {
        return nullptr;
    }

    g_ac97 = Ac97Dev{};
    g_ac97.nam          = nam;
    g_ac97.nabm         = nabm;
    g_ac97.po_base      = po_base;
    g_ac97.po_sr_off    = po_sr_off;
    g_ac97.is_ali_5455  = is_ali;
    g_ac97.bdl_in_bytes = is_sis;
    g_ac97.bdl          = reinterpret_cast<Ac97Bdl*>(va);
    g_ac97.bdl_pa       = static_cast<uint32_t>(pa64);

    // Reset AC'97 2.x codec, unmute Master / Aux / Mono / PCM Out volumes
    ac97_codec_write(&g_ac97, kNamReset, 0x0000u);
    ac97_codec_write(&g_ac97, kNamMasterVol, 0x0000u);
    ac97_codec_write(&g_ac97, kNamAuxOutVol, 0x0000u);
    ac97_codec_write(&g_ac97, kNamMonoVol, 0x0000u);
    ac97_codec_write(&g_ac97, kNamPcmOutVol, 0x0000u);

    // Enable VRA if supported and program 48 kHz Front DAC sample rate
    const uint16_t ext_id = ac97_codec_read(&g_ac97, kNamExtAudioId);
    if (ext_id != 0xFFFFu && (ext_id & 0x0001u) != 0u) {
        const uint16_t ext_ctrl = ac97_codec_read(&g_ac97, kNamExtAudioCtrl);
        ac97_codec_write(&g_ac97, kNamExtAudioCtrl, static_cast<uint16_t>(ext_ctrl | 0x0001u));
        ac97_codec_write(&g_ac97, kNamPcmFrontDacRate, 48000u);
        g_ac97.variable_rate = true;
    }

    const uint16_t init_len = static_cast<uint16_t>(is_sis ? kAc97BufBytes : (kAc97BufBytes / 2u));

    // Reset PCM Out channel and program BDL base address
    outb(static_cast<uint16_t>(po_base + kPoCr), kPoCrReset);
    for (uint32_t spin = 0; spin < 100000u; ++spin) {
        if ((inb(static_cast<uint16_t>(po_base + kPoCr)) & kPoCrReset) == 0u) break;
    }
    if (!is_ali) { // the capture channels, which are not used
        outb(static_cast<uint16_t>(nabm + kPoCr), kPoCrReset);
        outb(static_cast<uint16_t>(nabm + 2u * kNabmPoOffset + kPoCr), kPoCrReset);
    }
    usr::pci_dma_on(ring, pinfo);
    outw(static_cast<uint16_t>(po_base + po_sr_off), kPoSrClearMask);
    outl(static_cast<uint16_t>(po_base + kPoBdbar), g_ac97.bdl_pa);

    g_ac97.base.name          = is_ali ? "ali-ac97" : "ac97";
    g_ac97.base.hw_present    = true;
    g_ac97.base.sample_rate   = 48000u;
    g_ac97.base.channels      = 2u;
    g_ac97.base.bits          = 16u;
    g_ac97.base.volume        = 100u;
    g_ac97.base.frames_played = 0u;
    g_ac97.base.streams       = 1;
    g_ac97.base.dma_limit     = uint64_t{1} << 32;
    g_ac97.base.play_open     = ac97_open;
    g_ac97.base.play_run      = ac97_run;
    g_ac97.base.play_position = ac97_position;
    g_ac97.base.set_volume    = ac97_set_volume;
    g_ac97.base.suspend = +[](SndDev* self, abi::IoRing& r) {
        auto* d = reinterpret_cast<Ac97Dev*>(self);
        (void)ac97_run(self, r, 0u, false);
        if (d->pi_running && d->pi_base) {
            outb(static_cast<uint16_t>(d->pi_base + kPoCr), kPoCrReset);
            d->pi_running = false;
        }
    };
    g_ac97.base.resume = +[](SndDev* self, abi::IoRing& r) -> bool {
        auto* d = reinterpret_cast<Ac97Dev*>(self);
        if (d->base.pci_bdf != SndDev::kNoPci) usr::pci_dma_on(r, d->base.pci_bdf);
        if (!d->is_ali_5455) {
            outl(static_cast<uint16_t>(d->nabm + kNabmGlobCnt), 0x00000002u);
            for (uint32_t ms = 0; ms < 50u; ++ms) {
                const uint32_t sta = inl(static_cast<uint16_t>(d->nabm + kNabmGlobSta));
                if (sta != 0xFFFFFFFFu && (sta & 0x00000100u) != 0u) break;
                usr::sleep_ms(r, 1u);
            }
        } else {
            outl(static_cast<uint16_t>(d->nabm + kAliScr), kAliScrReset);
            usr::sleep_ms(r, 1u);
            outl(static_cast<uint16_t>(d->nabm + kAliScr), 0x00000000u);
            outl(static_cast<uint16_t>(d->nabm + kAliInterruptSr), 0xFFFFFFFFu);
            for (uint32_t ms = 0; ms < 50u; ++ms) {
                const uint32_t sta = inl(static_cast<uint16_t>(d->nabm + kAliCspsr));
                if (sta != 0xFFFFFFFFu && (sta & kAliCspsrCodecReady) != 0u) break;
                usr::sleep_ms(r, 1u);
            }
        }
        ac97_codec_write(d, kNamReset, 0x0000u);
        if (d->variable_rate) {
            const uint16_t ext_ctrl = ac97_codec_read(d, kNamExtAudioCtrl);
            ac97_codec_write(d, kNamExtAudioCtrl, static_cast<uint16_t>(ext_ctrl | 0x0001u));
            ac97_codec_write(d, kNamPcmFrontDacRate, static_cast<uint16_t>(d->base.sample_rate));
        }
        outb(static_cast<uint16_t>(d->po_base + kPoCr), kPoCrReset);
        for (uint32_t spin = 0; spin < 100000u; ++spin) {
            if ((inb(static_cast<uint16_t>(d->po_base + kPoCr)) & kPoCrReset) == 0u) break;
        }
        outw(static_cast<uint16_t>(d->po_base + d->po_sr_off), kPoSrClearMask);
        outl(static_cast<uint16_t>(d->po_base + kPoBdbar), d->bdl_pa);
        if (d->pi_base && d->pi_bdl_pa) {
            ac97_codec_write(d, kNamRecSel, 0x0000u);
            ac97_codec_write(d, kNamRecGain, 0x0808u);
            if (d->variable_rate) ac97_codec_write(d, kNamPcmLrAdcRate, 48000u);
            outw(static_cast<uint16_t>(d->pi_base + d->po_sr_off), kPoSrClearMask);
            outl(static_cast<uint16_t>(d->pi_base + kPoBdbar), d->pi_bdl_pa);
        }
        ac97_set_volume(self, d->base.volume);
        return true;
    };

    // Optional PCM In (PI) capture ring (36 KiB: 4 KiB BDL + 16 x 1920 B = 30720 B buffers).
    {
        constexpr uint32_t kPiDmaBytes = 0x1000u + 16u * kAc97BufBytes;
        constexpr uint32_t kPiAllocBytes = (kPiDmaBytes + 4095u) & ~4095u;
        uint64_t pi_pa64 = 0, pi_va64 = 0;
        abi::Sqe psq = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, kPiAllocBytes, 0u, 246);
        psq.aux[0] = reinterpret_cast<uintptr_t>(&pi_pa64);
        psq.aux[1] = reinterpret_cast<uintptr_t>(&pi_va64);
        psq.aux[2] = uint64_t{1} << 32;
        if (usr::ring_call(ring, psq) == 0 && pi_pa64 != 0 && pi_va64 != 0 && pi_pa64 + kPiAllocBytes <= 0x100000000ULL) {
            const uintptr_t pi_va = static_cast<uintptr_t>(pi_va64);
            auto* praw = reinterpret_cast<uint8_t*>(pi_va);
            for (size_t i = 0; i < kPiAllocBytes; ++i) praw[i] = 0u;
            g_ac97.pi_base   = is_ali ? static_cast<uint16_t>(nabm + 0x40u) : nabm;
            g_ac97.pi_bdl    = reinterpret_cast<Ac97Bdl*>(pi_va);
            g_ac97.pi_buf    = praw + 0x1000u;
            g_ac97.pi_bdl_pa = static_cast<uint32_t>(pi_pa64);
            g_ac97.pi_buf_pa = static_cast<uint32_t>(pi_pa64 + 0x1000u);
            for (uint32_t i = 0; i < 16u; ++i) {
                g_ac97.pi_bdl[i].addr    = abi::cpu_to_le32(g_ac97.pi_buf_pa + i * kAc97BufBytes);
                g_ac97.pi_bdl[i].samples = abi::cpu_to_le16(init_len);
                g_ac97.pi_bdl[i].flags   = abi::cpu_to_le16(0u);
            }
            ac97_mb();
            ac97_codec_write(&g_ac97, kNamRecSel, 0x0000u);  // Mic / Line-In
            ac97_codec_write(&g_ac97, kNamRecGain, 0x0808u); // Unmuted stereo capture gain
            if (ext_id != 0xFFFFu && (ext_id & 0x0001u) != 0u) {
                ac97_codec_write(&g_ac97, kNamPcmLrAdcRate, 48000u);
            }
            outw(static_cast<uint16_t>(g_ac97.pi_base + po_sr_off), kPoSrClearMask);
            outl(static_cast<uint16_t>(g_ac97.pi_base + kPoBdbar), g_ac97.pi_bdl_pa);
            g_ac97.base.read_pcm = +[](SndDev* self, abi::IoRing&, void* pcm, size_t bytes) -> int32_t {
                auto* d = reinterpret_cast<Ac97Dev*>(self);
                if (!pcm || bytes < 4u || !d->pi_buf || !d->pi_base) return 0;
                if (!d->pi_running) {
                    d->pi_idx = 0;
                    outb(static_cast<uint16_t>(d->pi_base + kPoLvi), 15u);
                    outb(static_cast<uint16_t>(d->pi_base + kPoCr), kPoCrRun);
                    d->pi_running = true;
                    return 0;
                }
                const uint8_t civ = inb(static_cast<uint16_t>(d->pi_base + kPoCiv)) & 15u;
                if (d->pi_idx == civ) return 0;
                ac97_mb();
                const uint8_t* src = d->pi_buf + static_cast<size_t>(d->pi_idx) * kAc97BufBytes;
                const size_t n = (bytes < kAc97BufBytes ? bytes : kAc97BufBytes) & ~size_t(3u);
                auto* dst = static_cast<uint8_t*>(pcm);
                for (size_t i = 0; i < n; ++i) dst[i] = src[i];
                const uint8_t prev = d->pi_idx;
                d->pi_idx = static_cast<uint8_t>((d->pi_idx + 1u) & 15u);
                outb(static_cast<uint16_t>(d->pi_base + kPoLvi), prev);
                outw(static_cast<uint16_t>(d->pi_base + d->po_sr_off), kPoSrClearMask);
                d->base.frames_recorded += n / 4u;
                return static_cast<int32_t>(n);
            };
        }
    }

    ac97_set_volume(&g_ac97.base, 100u);
    return &g_ac97.base;
#else
    (void)ring;
    (void)pinfo;
    return nullptr;
#endif
}

} // namespace snd
