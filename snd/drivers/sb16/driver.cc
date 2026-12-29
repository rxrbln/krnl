// ISA Sound Blaster 16 / Pro / 2.0 8237 DMA audio driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/snd_drv.h"
#include "common/dma_mem.h"
#include "hw/i8237.h"
#include "hw/sb16.h"

namespace snd {
namespace {

#if defined(__i386__) || defined(__x86_64__)

using namespace hw;

constexpr uint32_t kSbDmaBufBytes = 8192u; // 8 KiB auto-init ISA DMA ring (2 x 4 KiB halves)

inline uint8_t inb(uint16_t port) {
    uint8_t v = 0;
    asm volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}

inline void outb(uint16_t port, uint8_t val) {
    asm volatile("outb %0, %1" : : "a"(val), "Nd"(port));
}

inline void io_delay() {
    (void)inb(0x80u);
}

struct SbDev {
    SndDev   base;
    uint16_t io_base = 0;
    uint8_t  dsp_major = 0;
    uint8_t  dsp_minor = 0;
    uint8_t  irq = 5;
    uint8_t  dma8 = 1;
    uint8_t  dma16 = 5;
    bool     is_16bit = false;
    bool     dma_running = false;
    bool     dma_capture = false;
    uint8_t* dma_buf = nullptr;
    uint32_t dma_pa = 0;
    size_t   played = 0, queued = 0; // offset of the DMA, and the bytes that are to play from there
    size_t   rd_pos = 0;
};

SbDev g_sb{};

bool dsp_write(uint16_t base, uint8_t val) {
    for (int i = 0; i < 65536; ++i) {
        if ((inb(static_cast<uint16_t>(base + kSbDspWrite)) & 0x80u) == 0u) {
            outb(static_cast<uint16_t>(base + kSbDspWrite), val);
            return true;
        }
        io_delay();
    }
    return false;
}

bool dsp_read(uint16_t base, uint8_t* out) {
    for (int i = 0; i < 65536; ++i) {
        if ((inb(static_cast<uint16_t>(base + kSbDspStat)) & 0x80u) != 0u) {
            *out = inb(static_cast<uint16_t>(base + kSbDspRead));
            return true;
        }
        io_delay();
    }
    return false;
}

bool dsp_reset(uint16_t base) {
    outb(static_cast<uint16_t>(base + kSbDspReset), 1u);
    for (int i = 0; i < 16; ++i) io_delay(); // >= 3 us
    outb(static_cast<uint16_t>(base + kSbDspReset), 0u);
    uint8_t v = 0;
    for (int tries = 0; tries < 64; ++tries) {
        if (dsp_read(base, &v) && v == kSbDspReady) return true;
    }
    return false;
}

uint8_t mixer_read(uint16_t base, uint8_t reg) {
    outb(static_cast<uint16_t>(base + kSbMixerAddr), reg);
    io_delay();
    return inb(static_cast<uint16_t>(base + kSbMixerData));
}

void mixer_write(uint16_t base, uint8_t reg, uint8_t val) {
    outb(static_cast<uint16_t>(base + kSbMixerAddr), reg);
    io_delay();
    outb(static_cast<uint16_t>(base + kSbMixerData), val);
}

void sb_ack_irq(const SbDev* s) {
    if (s->is_16bit) {
        (void)inb(static_cast<uint16_t>(s->io_base + kSbDspAck16));
    } else {
        (void)inb(static_cast<uint16_t>(s->io_base + kSbDspStat));
    }
}

void sb_program_isa_dma(const SbDev* s, bool capture) {
    const uint8_t ch = s->is_16bit ? s->dma16 : s->dma8, sub = ch % kDmaPerController;
    const uint32_t address = s->is_16bit ? s->dma_pa >> 1 : s->dma_pa, count = static_cast<uint32_t>(s->is_16bit ? kSbDmaBufBytes / 2u : kSbDmaBufBytes) - 1u;
    const auto put = [&](uint32_t reg, uint32_t v) { outb(dma_port(ch, reg), static_cast<uint8_t>(v)); };
    put(kDmaMask, kDmaMaskSet | sub);
    put(kDmaClearFlipFlop, 0);
    put(kDmaMode, kDmaModeSingle | kDmaModeAuto | (capture ? kDmaModeWrite : kDmaModeRead) | sub);
    outb(kDmaPage[ch], static_cast<uint8_t>(s->dma_pa >> 16));
    put(dma_address_reg(ch), address), put(dma_address_reg(ch), address >> 8);
    put(dma_count_reg(ch), count), put(dma_count_reg(ch), count >> 8);
    put(kDmaMask, sub);
}

void sb_start_dsp_dma(SbDev* s) {
    sb_program_isa_dma(s, false);
    if (s->is_16bit) {
        const uint16_t rate = (s->base.sample_rate <= 44100u && s->base.sample_rate >= 5000u)
            ? static_cast<uint16_t>(s->base.sample_rate) : 44100u;
        dsp_write(s->io_base, kSbPlayRate);
        dsp_write(s->io_base, static_cast<uint8_t>(rate >> 8));
        dsp_write(s->io_base, static_cast<uint8_t>(rate & 0xFFu));
        // 16-bit D/A, auto-init, FIFO enabled, signed stereo; block = half ring in 16-bit samples
        const uint16_t half_samples = static_cast<uint16_t>((kSbDmaBufBytes / 4u) - 1u);
        dsp_write(s->io_base, kSbDma16 | kSbDmaAuto | kSbDmaFifo);
        dsp_write(s->io_base, kSbFormatSigned | kSbFormatStereo);
        dsp_write(s->io_base, static_cast<uint8_t>(half_samples & 0xFFu));
        dsp_write(s->io_base, static_cast<uint8_t>(half_samples >> 8));
    } else {
        dsp_write(s->io_base, kSbSpeakerOn);
        const uint32_t rate = (s->base.sample_rate <= 22050u && s->base.sample_rate >= 4000u)
            ? s->base.sample_rate : 22050u;
        const uint8_t tc = static_cast<uint8_t>(256u - (1000000u / rate));
        dsp_write(s->io_base, kSbTimeConstant);
        dsp_write(s->io_base, tc);
        const uint16_t half_bytes = static_cast<uint16_t>((kSbDmaBufBytes / 2u) - 1u);
        dsp_write(s->io_base, kSbBlockSize);
        dsp_write(s->io_base, static_cast<uint8_t>(half_bytes & 0xFFu));
        dsp_write(s->io_base, static_cast<uint8_t>(half_bytes >> 8));
        dsp_write(s->io_base, kSbPlay8Auto);
    }
    s->dma_running = true;
    s->dma_capture = false;
}

void sb_start_capture_dma(SbDev* s) {
    sb_program_isa_dma(s, true);
    if (s->is_16bit) {
        const uint16_t rate = (s->base.sample_rate <= 44100u && s->base.sample_rate >= 5000u)
            ? static_cast<uint16_t>(s->base.sample_rate) : 44100u;
        dsp_write(s->io_base, kSbRecordRate);
        dsp_write(s->io_base, static_cast<uint8_t>(rate >> 8));
        dsp_write(s->io_base, static_cast<uint8_t>(rate & 0xFFu));
        const uint16_t half_samples = static_cast<uint16_t>((kSbDmaBufBytes / 4u) - 1u);
        dsp_write(s->io_base, kSbDma16 | kSbDmaRecord | kSbDmaAuto | kSbDmaFifo);
        dsp_write(s->io_base, kSbFormatSigned | kSbFormatStereo);
        dsp_write(s->io_base, static_cast<uint8_t>(half_samples & 0xFFu));
        dsp_write(s->io_base, static_cast<uint8_t>(half_samples >> 8));
    } else {
        const uint32_t rate = (s->base.sample_rate <= 22050u && s->base.sample_rate >= 4000u)
            ? s->base.sample_rate : 22050u;
        const uint8_t tc = static_cast<uint8_t>(256u - (1000000u / rate));
        dsp_write(s->io_base, kSbTimeConstant);
        dsp_write(s->io_base, tc);
        const uint16_t half_bytes = static_cast<uint16_t>((kSbDmaBufBytes / 2u) - 1u);
        dsp_write(s->io_base, kSbBlockSize);
        dsp_write(s->io_base, static_cast<uint8_t>(half_bytes & 0xFFu));
        dsp_write(s->io_base, static_cast<uint8_t>(half_bytes >> 8));
        dsp_write(s->io_base, kSbRecord8Auto);
    }
    s->dma_running = true;
    s->dma_capture = true;
}

size_t sb_dma_hw_pos(const SbDev* s) {
    const uint8_t ch = s->is_16bit ? s->dma16 : s->dma8;
    const uint16_t count_port = dma_port(ch, dma_count_reg(ch));
    outb(dma_port(ch, kDmaClearFlipFlop), 0u);
    const uint32_t lo = inb(count_port), units = (static_cast<uint32_t>(inb(count_port)) << 8 | lo) + 1u;
    const uint32_t left = s->is_16bit ? units * 2u : units;
    if (left >= kSbDmaBufBytes) return 0u;
    return (kSbDmaBufBytes - left) & ~size_t(s->is_16bit ? 3u : 0u);
}

bool sb_set_volume(SndDev* self, uint8_t vol) {
    auto* s = reinterpret_cast<SbDev*>(self);
    if (vol > 100u) vol = 100u;
    s->base.volume = vol;
    if (s->dsp_major >= 3u) {
        const uint8_t v4 = static_cast<uint8_t>((vol * 15u) / 100u);
        const uint8_t pair = static_cast<uint8_t>((v4 << 4) | v4);
        mixer_write(s->io_base, kSbMixerMaster, pair);
        mixer_write(s->io_base, kSbMixerVoice, pair);
    }
    if (s->dsp_major >= 4u) {
        const uint8_t v5 = static_cast<uint8_t>(((vol * 31u) / 100u) << 3);
        mixer_write(s->io_base, kSbMixerMasterLeft, v5);
        mixer_write(s->io_base, kSbMixerMasterLeft + 1, v5);
        mixer_write(s->io_base, kSbMixerVoiceLeft, v5);
        mixer_write(s->io_base, kSbMixerVoiceLeft + 1, v5);
    }
    return true;
}

// The DSP takes the rate at its start
uint32_t sb_set_rate(SndDev* self, abi::IoRing& /*ring*/, uint32_t rate) {
    auto* s = reinterpret_cast<SbDev*>(self);
    const uint32_t low = s->is_16bit ? 5000u : 4000u, high = s->is_16bit ? 44100u : 22050u;
    rate = rate < low ? low : rate > high ? high : rate;
    if (rate != s->base.sample_rate && s->dma_running) {
        dsp_write(s->io_base, s->is_16bit ? kSbEndAuto16 : kSbEndAuto8); // leave auto-init DMA after this block
        s->dma_running = false;
    }
    return s->base.sample_rate = rate;
}

// Silence takes the place of what the DMA has read, so it plays that when no more is written.
void sb_follow(SbDev* s) {
    const size_t hw = sb_dma_hw_pos(s);
    size_t n = (hw + kSbDmaBufBytes - s->played) % kSbDmaBufBytes;
    s->queued -= n < s->queued ? n : s->queued;
    for (; n; --n) {
        s->dma_buf[s->played] = s->is_16bit ? 0u : 0x80u;
        s->played = (s->played + 1u) % kSbDmaBufBytes;
    }
}

uint32_t sb_poll(SndDev* self, abi::IoRing& /*ring*/) {
    auto* s = reinterpret_cast<SbDev*>(self);
    if (!s->dma_running || s->dma_capture) return 0;
    sb_follow(s);
    return s->queued ? 10u : 0u;
}

// Takes what the buffer has room for, in the format of the card.
int32_t sb_write_pcm(SndDev* self, abi::IoRing& ring, const void* pcm, size_t bytes) {
    auto* s = reinterpret_cast<SbDev*>(self);
    if (!pcm || bytes == 0 || !s->dma_buf) return 0;

    if (s->irq != 0) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqPoll, s->irq, 0, 0, 0, 239));
    }
    sb_ack_irq(s);
    if (!s->dma_running || s->dma_capture) {
        if (s->dma_running) dsp_write(s->io_base, s->is_16bit ? kSbPause16 : kSbPause8); // halt capture DMA
        __builtin_memset(s->dma_buf, s->is_16bit ? 0 : 0x80, kSbDmaBufBytes);
        s->played = s->queued = 0u;
        sb_start_dsp_dma(s);
    }
    sb_follow(s);

    constexpr size_t kLead = 256u; // the DMA may get so far until the samples are there
    if (!s->queued) s->queued = kLead;
    const size_t frame = s->base.channels * (s->base.bits / 8u), room = kSbDmaBufBytes - kLead - s->queued;
    size_t n = s->queued < kSbDmaBufBytes - kLead ? room : 0u;
    if (n > bytes) n = bytes;
    n -= n % frame;
    for (size_t done = 0; done < n;) {
        const size_t at = (s->played + s->queued) % kSbDmaBufBytes, part = n - done < kSbDmaBufBytes - at ? n - done : kSbDmaBufBytes - at;
        __builtin_memcpy(s->dma_buf + at, static_cast<const uint8_t*>(pcm) + done, part);
        s->queued += part, done += part;
    }
    s->base.frames_played += n / frame;
    return static_cast<int32_t>(n);
}

int32_t sb_read_pcm(SndDev* self, abi::IoRing& ring, void* pcm, size_t bytes) {
    auto* s = reinterpret_cast<SbDev*>(self);
    if (!pcm || bytes == 0 || !s->dma_buf) return 0;

    if (s->irq != 0) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqPoll, s->irq, 0, 0, 0, 239));
    }
    sb_ack_irq(s);
    if (!s->dma_running || !s->dma_capture) {
        if (s->dma_running) dsp_write(s->io_base, s->is_16bit ? kSbPause16 : kSbPause8); // halt playback DMA
        for (size_t i = 0; i < kSbDmaBufBytes; ++i) s->dma_buf[i] = s->is_16bit ? 0u : 0x80u;
        s->rd_pos = 0u;
        sb_start_capture_dma(s);
        return 0;
    }

    const size_t hw = sb_dma_hw_pos(s);
    const size_t avail = (hw + kSbDmaBufBytes - s->rd_pos) % kSbDmaBufBytes;
    const size_t frame = s->is_16bit ? 4u : 1u;
    size_t n = avail < bytes ? avail : bytes;
    n &= ~(frame - 1u);
    if (n == 0) return 0;

    auto* dst = static_cast<uint8_t*>(pcm);
    for (size_t i = 0; i < n; ++i) {
        dst[i] = s->dma_buf[s->rd_pos];
        if (++s->rd_pos == kSbDmaBufBytes) s->rd_pos = 0u;
    }
    s->base.frames_recorded += n / frame;
    return static_cast<int32_t>(n);
}

#endif // __i386__ || __x86_64__

} // namespace

SndDev* probe_sb16_isa(abi::IoRing& ring) {
#if defined(__i386__) || defined(__x86_64__)
    // Request x86 I/O port privilege (IOPL=3) via kDevMap op_flags=5.
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, 5, 236)) != 0) {
        return nullptr;
    }
    static constexpr uint16_t kSbPorts[4] = {0x220u, 0x240u, 0x260u, 0x280u};
    uint16_t found_base = 0;
    for (uint16_t p : kSbPorts) {
        if (dsp_reset(p)) {
            found_base = p;
            break;
        }
    }
    if (found_base == 0) return nullptr;

    uint8_t major = 0, minor = 0;
    if (!dsp_write(found_base, kSbVersion) || !dsp_read(found_base, &major) || !dsp_read(found_base, &minor)) {
        return nullptr;
    }

    // Below 16 MiB, inside one 64 KiB page
    usr::DmaMem mem;
    if (!mem.alloc(ring, kSbDmaBufBytes, 0, abi::kDmaIsa)) return nullptr;

    g_sb = SbDev{};
    g_sb.io_base   = found_base;
    g_sb.dsp_major = major;
    g_sb.dsp_minor = minor;
    g_sb.is_16bit  = (major >= 4u);
    g_sb.dma_buf   = reinterpret_cast<uint8_t*>(mem.va);
    g_sb.dma_pa    = static_cast<uint32_t>(mem.pa);

    // Read configured IRQ / DMA channels from SB16 mixer registers 0x80 / 0x81 if available.
    if (major >= 4u) {
        const uint8_t irq_reg = mixer_read(found_base, kSbMixerIrq);
        if (irq_reg != 0u && irq_reg != 0xFFu) {
            if (irq_reg & 0x02u)      g_sb.irq = 5u;
            else if (irq_reg & 0x04u) g_sb.irq = 7u;
            else if (irq_reg & 0x08u) g_sb.irq = 10u;
            else if (irq_reg & 0x01u) g_sb.irq = 2u;
        }
        const uint8_t dma_reg = mixer_read(found_base, kSbMixerDma);
        if (dma_reg != 0u && dma_reg != 0xFFu) {
            if (dma_reg & 0x02u)      g_sb.dma8 = 1u;
            else if (dma_reg & 0x08u) g_sb.dma8 = 3u;
            else if (dma_reg & 0x01u) g_sb.dma8 = 0u;
            if (dma_reg & 0x20u)      g_sb.dma16 = 5u;
            else if (dma_reg & 0x40u) g_sb.dma16 = 6u;
            else if (dma_reg & 0x80u) g_sb.dma16 = 7u;
        }
    }

    g_sb.base.name        = (major >= 4u) ? "isa-sb16" : ((major == 3u) ? "isa-sbpro" : "isa-sb");
    g_sb.base.hw_present  = true;
    g_sb.base.sample_rate = (major >= 4u) ? 44100u : 22050u;
    g_sb.base.channels    = (major >= 4u) ? 2u : 1u;
    g_sb.base.bits        = (major >= 4u) ? 16u : 8u;
    g_sb.base.volume      = 100u;
    g_sb.base.write_pcm   = sb_write_pcm;
    g_sb.base.poll        = sb_poll;
    g_sb.base.read_pcm    = sb_read_pcm;
    g_sb.base.set_rate    = sb_set_rate;
    g_sb.base.set_volume  = sb_set_volume;

    if (g_sb.irq != 0) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, g_sb.irq, 0, 0, 0, 238));
    }

    sb_set_volume(&g_sb.base, 100u);
    sb_ack_irq(&g_sb);
    return &g_sb.base;
#else
    (void)ring;
    return nullptr;
#endif
}

} // namespace snd
