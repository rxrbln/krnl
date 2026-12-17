// ISA Sound Blaster 16 / Pro / 2.0 8237 DMA audio driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/snd_drv.h"

namespace snd {
namespace {

#if defined(__i386__) || defined(__x86_64__)

constexpr size_t kSbDmaBufBytes = 8192u; // 8 KiB auto-init ISA DMA ring (2 x 4 KiB halves)

inline uintptr_t sb_dma_va() {
#if __SIZEOF_POINTER__ == 8
    return 0x00000010001F0000ULL;
#else
    return 0x101F0000U;
#endif
}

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

// Sound Blaster I/O register offsets from base (0x220 / 0x240 / 0x260 / 0x280)
constexpr uint16_t kSbMixerAddr = 0x04u;
constexpr uint16_t kSbMixerData = 0x05u;
constexpr uint16_t kSbDspReset  = 0x06u;
constexpr uint16_t kSbDspRead   = 0x0Au;
constexpr uint16_t kSbDspWrite  = 0x0Cu;
constexpr uint16_t kSbDspStat   = 0x0Eu; // Read buffer status / 8-bit IRQ ACK
constexpr uint16_t kSbDspAck16  = 0x0Fu; // SB16 16-bit IRQ ACK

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
    uint8_t* dma_buf = nullptr;
    uint32_t dma_pa = 0;
    size_t   wr_pos = 0;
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
        if (dsp_read(base, &v) && v == 0xAAu) return true;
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

uint16_t dma8_page_port(uint8_t ch) {
    if (ch == 0u) return 0x87u;
    if (ch == 1u) return 0x83u;
    return 0x82u; // ch 3
}

uint16_t dma16_page_port(uint8_t ch) {
    if (ch == 5u) return 0x8Bu;
    if (ch == 6u) return 0x89u;
    return 0x8Au; // ch 7
}

void sb_program_isa_dma(const SbDev* s) {
    if (s->is_16bit) {
        const uint8_t ch = s->dma16;
        const uint8_t sub = static_cast<uint8_t>(ch - 4u);
        const uint16_t addr_port  = static_cast<uint16_t>(0xC0u + sub * 4u);
        const uint16_t count_port = static_cast<uint16_t>(0xC2u + sub * 4u);
        const uint32_t word_addr  = (s->dma_pa >> 1) & 0xFFFFu;
        const uint16_t word_cnt   = static_cast<uint16_t>((kSbDmaBufBytes / 2u) - 1u);

        outb(0xD4u, static_cast<uint8_t>(0x04u | sub)); // Mask channel
        outb(0xD8u, 0u);                                // Clear byte flip-flop
        outb(0xD6u, static_cast<uint8_t>(0x58u | sub)); // Single | Auto-init | Read-from-RAM
        outb(dma16_page_port(ch), static_cast<uint8_t>((s->dma_pa >> 16) & 0xFFu));
        outb(addr_port, static_cast<uint8_t>(word_addr & 0xFFu));
        outb(addr_port, static_cast<uint8_t>((word_addr >> 8) & 0xFFu));
        outb(count_port, static_cast<uint8_t>(word_cnt & 0xFFu));
        outb(count_port, static_cast<uint8_t>((word_cnt >> 8) & 0xFFu));
        outb(0xD4u, sub);                               // Unmask channel
    } else {
        const uint8_t ch = s->dma8;
        const uint16_t addr_port  = static_cast<uint16_t>(ch * 2u);
        const uint16_t count_port = static_cast<uint16_t>(ch * 2u + 1u);
        const uint16_t byte_cnt   = static_cast<uint16_t>(kSbDmaBufBytes - 1u);

        outb(0x0Au, static_cast<uint8_t>(0x04u | ch));  // Mask channel
        outb(0x0Cu, 0u);                                // Clear byte flip-flop
        outb(0x0Bu, static_cast<uint8_t>(0x58u | ch));  // Single | Auto-init | Read-from-RAM
        outb(dma8_page_port(ch), static_cast<uint8_t>((s->dma_pa >> 16) & 0xFFu));
        outb(addr_port, static_cast<uint8_t>(s->dma_pa & 0xFFu));
        outb(addr_port, static_cast<uint8_t>((s->dma_pa >> 8) & 0xFFu));
        outb(count_port, static_cast<uint8_t>(byte_cnt & 0xFFu));
        outb(count_port, static_cast<uint8_t>((byte_cnt >> 8) & 0xFFu));
        outb(0x0Au, ch);                                // Unmask channel
    }
}

void sb_start_dsp_dma(SbDev* s) {
    sb_program_isa_dma(s);
    if (s->is_16bit) {
        const uint16_t rate = (s->base.sample_rate <= 44100u && s->base.sample_rate >= 5000u)
            ? static_cast<uint16_t>(s->base.sample_rate) : 44100u;
        dsp_write(s->io_base, 0x41u); // Set output sample rate
        dsp_write(s->io_base, static_cast<uint8_t>(rate >> 8));
        dsp_write(s->io_base, static_cast<uint8_t>(rate & 0xFFu));
        // 16-bit D/A, auto-init, FIFO enabled, signed stereo; block = half ring in 16-bit samples
        const uint16_t half_samples = static_cast<uint16_t>((kSbDmaBufBytes / 4u) - 1u);
        dsp_write(s->io_base, 0xB6u);
        dsp_write(s->io_base, 0x30u); // Signed stereo
        dsp_write(s->io_base, static_cast<uint8_t>(half_samples & 0xFFu));
        dsp_write(s->io_base, static_cast<uint8_t>(half_samples >> 8));
    } else {
        dsp_write(s->io_base, 0xD1u); // Speaker ON
        const uint32_t rate = (s->base.sample_rate <= 22050u && s->base.sample_rate >= 4000u)
            ? s->base.sample_rate : 22050u;
        const uint8_t tc = static_cast<uint8_t>(256u - (1000000u / rate));
        dsp_write(s->io_base, 0x40u); // Set time constant
        dsp_write(s->io_base, tc);
        const uint16_t half_bytes = static_cast<uint16_t>((kSbDmaBufBytes / 2u) - 1u);
        dsp_write(s->io_base, 0x48u); // Set DMA block size
        dsp_write(s->io_base, static_cast<uint8_t>(half_bytes & 0xFFu));
        dsp_write(s->io_base, static_cast<uint8_t>(half_bytes >> 8));
        dsp_write(s->io_base, 0x1Cu); // 8-bit auto-init DMA playback
    }
    s->dma_running = true;
}

size_t sb_dma_hw_pos(const SbDev* s) {
    if (s->is_16bit) {
        const uint8_t sub = static_cast<uint8_t>(s->dma16 - 4u);
        const uint16_t count_port = static_cast<uint16_t>(0xC2u + sub * 4u);
        outb(0xD8u, 0u);
        const uint16_t lo = inb(count_port);
        const uint16_t hi = inb(count_port);
        const uint32_t rem_words = (static_cast<uint32_t>(hi) << 8) | lo;
        const uint32_t rem_bytes = (rem_words + 1u) * 2u;
        if (rem_bytes >= kSbDmaBufBytes) return 0u;
        return (kSbDmaBufBytes - rem_bytes) & ~size_t(3u);
    }
    const uint16_t count_port = static_cast<uint16_t>(s->dma8 * 2u + 1u);
    outb(0x0Cu, 0u);
    const uint16_t lo = inb(count_port);
    const uint16_t hi = inb(count_port);
    const uint32_t rem_bytes = ((static_cast<uint32_t>(hi) << 8) | lo) + 1u;
    if (rem_bytes >= kSbDmaBufBytes) return 0u;
    return kSbDmaBufBytes - rem_bytes;
}

bool sb_set_volume(SndDev* self, uint8_t vol) {
    auto* s = reinterpret_cast<SbDev*>(self);
    if (vol > 100u) vol = 100u;
    s->base.volume = vol;
    if (s->dsp_major >= 3u) {
        const uint8_t v4 = static_cast<uint8_t>((vol * 15u) / 100u);
        const uint8_t pair = static_cast<uint8_t>((v4 << 4) | v4);
        mixer_write(s->io_base, 0x22u, pair); // Master volume
        mixer_write(s->io_base, 0x04u, pair); // Voice/DAC volume
    }
    if (s->dsp_major >= 4u) {
        const uint8_t v5 = static_cast<uint8_t>(((vol * 31u) / 100u) << 3);
        mixer_write(s->io_base, 0x30u, v5); // SB16 Master Left
        mixer_write(s->io_base, 0x31u, v5); // SB16 Master Right
        mixer_write(s->io_base, 0x32u, v5); // SB16 Voice Left
        mixer_write(s->io_base, 0x33u, v5); // SB16 Voice Right
    }
    return true;
}

// The DSP takes the rate at its start
uint32_t sb_set_rate(SndDev* self, abi::IoRing& /*ring*/, uint32_t rate) {
    auto* s = reinterpret_cast<SbDev*>(self);
    const uint32_t low = s->is_16bit ? 5000u : 4000u, high = s->is_16bit ? 44100u : 22050u;
    rate = rate < low ? low : rate > high ? high : rate;
    if (rate != s->base.sample_rate && s->dma_running) {
        dsp_write(s->io_base, s->is_16bit ? 0xD9u : 0xDAu); // leave auto-init DMA after this block
        s->dma_running = false;
    }
    return s->base.sample_rate = rate;
}

int32_t sb_write_pcm(SndDev* self, abi::IoRing& ring, const void* pcm, size_t bytes) {
    auto* s = reinterpret_cast<SbDev*>(self);
    if (!pcm || bytes == 0 || !s->dma_buf) return 0;

    if (s->irq != 0) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqPoll, s->irq, 0, 0, 0, 239));
    }
    sb_ack_irq(s);
    const uint8_t sil = s->is_16bit ? 0u : 0x80u;
    if (!s->dma_running) {
        for (size_t i = 0; i < kSbDmaBufBytes; ++i) {
            s->dma_buf[i] = sil;
        }
        s->wr_pos = 0u;
        sb_start_dsp_dma(s);
    }

    const size_t hw = sb_dma_hw_pos(s);
    // If write cursor fell behind or wrapped past hw, resync 1 KiB ahead of DMA cursor
    // and silence the gap so stale audio is not played.
    const size_t lead = (s->wr_pos + kSbDmaBufBytes - hw) % kSbDmaBufBytes;
    if (lead < 256u || lead > kSbDmaBufBytes - 512u) {
        for (size_t i = 0; i < 1024u; ++i) {
            s->dma_buf[(hw + i) % kSbDmaBufBytes] = sil;
        }
        s->wr_pos = (hw + 1024u) % kSbDmaBufBytes;
    }

    const auto* src = static_cast<const uint8_t*>(pcm);
    int32_t ret = 0;
    if (s->is_16bit) {
        const size_t n = bytes & ~size_t(3u);
        for (size_t i = 0; i < n; ++i) {
            s->dma_buf[s->wr_pos] = src[i];
            if (++s->wr_pos == kSbDmaBufBytes) s->wr_pos = 0u;
        }
        s->base.frames_played += n / 4u;
        ret = static_cast<int32_t>(n);
    } else {
        // 8-bit unsigned mono conversion from interleaved S16_LE stereo
        const size_t frames = bytes / 4u;
        for (size_t f = 0; f < frames; ++f) {
            const int16_t l = static_cast<int16_t>(static_cast<uint16_t>(src[f * 4u + 0u]) |
                                                   (static_cast<uint16_t>(src[f * 4u + 1u]) << 8));
            const int16_t r = static_cast<int16_t>(static_cast<uint16_t>(src[f * 4u + 2u]) |
                                                   (static_cast<uint16_t>(src[f * 4u + 3u]) << 8));
            const int32_t mono = ((static_cast<int32_t>(l) + static_cast<int32_t>(r)) >> 9) + 128;
            const uint8_t u8 = static_cast<uint8_t>(mono < 0 ? 0 : (mono > 255 ? 255 : mono));
            s->dma_buf[s->wr_pos] = u8;
            if (++s->wr_pos == kSbDmaBufBytes) s->wr_pos = 0u;
        }
        s->base.frames_played += frames;
        ret = static_cast<int32_t>(frames * 4u);
    }

    // Clear unread ring region ahead of wr_pos (up to hw) so auto-init DMA plays silence if writes stop.
    const size_t hw_now = sb_dma_hw_pos(s);
    const size_t tail = (hw_now + kSbDmaBufBytes - s->wr_pos) % kSbDmaBufBytes;
    const size_t clear_n = (tail > 2048u) ? 2048u : tail;
    for (size_t i = 0; i < clear_n; ++i) {
        s->dma_buf[(s->wr_pos + i) % kSbDmaBufBytes] = sil;
    }
    return ret;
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
    if (!dsp_write(found_base, 0xE1u) || !dsp_read(found_base, &major) || !dsp_read(found_base, &minor)) {
        return nullptr;
    }

    // Allocate 8 KiB ISA 24-bit (< 16 MiB, 64 KiB boundary safe) DMA buffer (op_flags=2).
    const uintptr_t va = sb_dma_va();
    uint64_t pa64 = 0;
    abi::Sqe dsq = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, va, static_cast<uint32_t>(kSbDmaBufBytes), 2u, 237);
    dsq.aux[0] = reinterpret_cast<uintptr_t>(&pa64);
    if (usr::ring_call(ring, dsq) != 0 || pa64 == 0 ||
        pa64 + kSbDmaBufBytes > 0x01000000ULL ||
        ((pa64 ^ (pa64 + kSbDmaBufBytes - 1u)) & ~0xFFFFULL) != 0ULL) {
        return nullptr;
    }

    g_sb = SbDev{};
    g_sb.io_base   = found_base;
    g_sb.dsp_major = major;
    g_sb.dsp_minor = minor;
    g_sb.is_16bit  = (major >= 4u);
    g_sb.dma_buf   = reinterpret_cast<uint8_t*>(va);
    g_sb.dma_pa    = static_cast<uint32_t>(pa64);

    // Read configured IRQ / DMA channels from SB16 mixer registers 0x80 / 0x81 if available.
    if (major >= 4u) {
        const uint8_t irq_reg = mixer_read(found_base, 0x80u);
        if (irq_reg != 0u && irq_reg != 0xFFu) {
            if (irq_reg & 0x02u)      g_sb.irq = 5u;
            else if (irq_reg & 0x04u) g_sb.irq = 7u;
            else if (irq_reg & 0x08u) g_sb.irq = 10u;
            else if (irq_reg & 0x01u) g_sb.irq = 2u;
        }
        const uint8_t dma_reg = mixer_read(found_base, 0x81u);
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
