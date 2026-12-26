// ISA Gravis UltraSound (GF1) Classic / MAX / PnP audio driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/snd_drv.h"
#include "common/klog.h"
#include "common/read_all.h"
#include "hw/gus.h"

namespace snd {
namespace {

#if defined(__i386__) || defined(__x86_64__)

using namespace hw;

// Stereo 16-bit planar ring buffers in GUS DRAM bank 0 (< 64 KiB each, works on 256 KiB+ cards).
// Each channel stores kRingFrames samples plus 1 mirrored wrap-guard sample for glitch-free interpolation.
constexpr uint32_t kRingFrames   = 8192u;    // ~185.8 ms at 44100 Hz
constexpr uint32_t kLeadFrames   = 64u;      // ~1.45 ms write lead ahead of voice pointer
constexpr uint32_t kDramLeft     = 0x00000u; // Voice 0 (pan = 0x00): 0x00000..0x04001
constexpr uint32_t kDramRight    = 0x08000u; // Voice 1 (pan = 0x0F): 0x08000..0x0C001
constexpr uint8_t  kActiveVoices = 14u;      // 617400 / 14 = 44100 Hz native GF1 DAC rate

inline uint8_t inb(uint16_t port) {
    uint8_t v = 0;
    asm volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}

inline uint16_t inw(uint16_t port) {
    uint16_t v = 0;
    asm volatile("inw %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}

inline void outb(uint16_t port, uint8_t val) {
    asm volatile("outb %0, %1" : : "a"(val), "Nd"(port));
}

inline void outw(uint16_t port, uint16_t val) {
    asm volatile("outw %0, %1" : : "a"(val), "Nd"(port));
}

inline void io_delay_n(uint32_t n) {
    for (uint32_t i = 0; i < n; ++i) (void)inb(0x80u);
}

// Required GF1 settle delay (~7 ISA reads, >= 3.5 us) between repeated voice/ramp control writes.
inline void gf1_delay(uint16_t base) {
    for (int i = 0; i < 7; ++i) (void)inb(static_cast<uint16_t>(base + kGusDramIo));
}

inline void gf1_write8(uint16_t base, uint8_t reg, uint8_t val) {
    outb(static_cast<uint16_t>(base + kGusRegSel), reg);
    outb(static_cast<uint16_t>(base + kGusDataHi), val);
}

inline void gf1_write8_twice(uint16_t base, uint8_t reg, uint8_t val) {
    gf1_write8(base, reg, val);
    gf1_delay(base);
    gf1_write8(base, reg, val);
}

inline uint8_t gf1_read8(uint16_t base, uint8_t reg) {
    outb(static_cast<uint16_t>(base + kGusRegSel), reg);
    return inb(static_cast<uint16_t>(base + kGusDataHi));
}

inline void gf1_write16(uint16_t base, uint8_t reg, uint16_t val) {
    outb(static_cast<uint16_t>(base + kGusRegSel), reg);
    outw(static_cast<uint16_t>(base + kGusDataLo), val);
}

inline uint16_t gf1_read16(uint16_t base, uint8_t reg) {
    outb(static_cast<uint16_t>(base + kGusRegSel), reg);
    return inw(static_cast<uint16_t>(base + kGusDataLo));
}

inline void gf1_poke(uint16_t base, uint32_t addr, uint8_t val) {
    gf1_write16(base, kGf1DramAddrLo, static_cast<uint16_t>(addr & 0xFFFFu));
    gf1_write8(base, kGf1DramAddrHi, static_cast<uint8_t>((addr >> 16) & 0x0Fu));
    outb(static_cast<uint16_t>(base + kGusDramIo), val);
}

inline uint8_t gf1_peek(uint16_t base, uint32_t addr) {
    gf1_write16(base, kGf1DramAddrLo, static_cast<uint16_t>(addr & 0xFFFFu));
    gf1_write8(base, kGf1DramAddrHi, static_cast<uint8_t>((addr >> 16) & 0x0Fu));
    return inb(static_cast<uint16_t>(base + kGusDramIo));
}

inline void gf1_select_voice(uint16_t base, uint8_t voice) {
    outb(static_cast<uint16_t>(base + kGusVoiceSel), voice);
}

inline void gf1_write_voice_addr(uint16_t base, uint8_t reg_hi, uint8_t reg_lo, uint32_t gf1_addr) {
    gf1_write16(base, reg_hi, gus_addr_hi(gf1_addr));
    gf1_write16(base, reg_lo, gus_addr_lo(gf1_addr));
}

inline void ics2101_write(uint16_t base, uint8_t ch, uint8_t reg, uint8_t val) {
    outb(static_cast<uint16_t>(base + kGusIcsCtrl), static_cast<uint8_t>((ch << 3) | (reg & 0x07u)));
    io_delay_n(2u);
    outb(static_cast<uint16_t>(base + kGusIcsData), val);
    io_delay_n(2u);
}

struct GusDev {
    SndDev   base{};
    uint16_t io_base = 0;
    uint32_t dram_kb = 0;
    uint8_t  board_rev = 0xFFu;
    uint8_t  irq = 0;
    bool     has_ics2101 = false;
    bool     is_pnp = false;
    bool     playing = false;
    uint32_t played_frame = 0;
    uint32_t queued_frames = 0;
    uint32_t dirty_frames = 0;
};

GusDev g_gus{};

inline void gus_poke_frame(uint16_t p_lo, uint16_t p_io, uint32_t f,
                           uint8_t l0, uint8_t l1, uint8_t r0, uint8_t r1) {
    const uint16_t al = static_cast<uint16_t>(kDramLeft + (f << 1));
    const uint16_t ar = static_cast<uint16_t>(kDramRight + (f << 1));
    outw(p_lo, al); outb(p_io, l0); outw(p_lo, static_cast<uint16_t>(al + 1u)); outb(p_io, l1);
    outw(p_lo, ar); outb(p_io, r0); outw(p_lo, static_cast<uint16_t>(ar + 1u)); outb(p_io, r1);
}

// Fast DRAM upload (pcm != nullptr) or silence fill (pcm == nullptr) in bank 0 page 0.
void gus_write_frames(uint16_t base, uint32_t start_frame, const uint8_t* pcm, uint32_t count) {
    if (count == 0u) return;
    gf1_write8(base, kGf1DramAddrHi, 0u);
    outb(static_cast<uint16_t>(base + kGusRegSel), kGf1DramAddrLo);
    const uint16_t p_lo = static_cast<uint16_t>(base + kGusDataLo);
    const uint16_t p_io = static_cast<uint16_t>(base + kGusDramIo);

    uint32_t f = start_frame % kRingFrames;
    for (uint32_t i = 0; i < count; ++i) {
        const uint8_t l0 = pcm ? pcm[0] : 0u, l1 = pcm ? pcm[1] : 0u;
        const uint8_t r0 = pcm ? pcm[2] : 0u, r1 = pcm ? pcm[3] : 0u;
        if (pcm) pcm += 4;
        gus_poke_frame(p_lo, p_io, f, l0, l1, r0, r1);
        if (f == 0u) gus_poke_frame(p_lo, p_io, kRingFrames, l0, l1, r0, r1); // mirror wrap-guard sample
        if (++f == kRingFrames) f = 0u;
    }
}

void gus_ack_irq(const GusDev* g) {
    const uint8_t st = inb(static_cast<uint16_t>(g->io_base + kGusIrqStatus));
    if (st & kGusIrqDmaTc) (void)gf1_read8(g->io_base, kGf1DmaCtrl);
    if (st & (kGusIrqWave | kGusIrqRamp)) {
        for (int i = 0; i < 32; ++i) {
            if ((gf1_read8(g->io_base, kGf1IrqSource) & 0xC0u) == 0xC0u) break;
        }
    }
    if (st & (kGusIrqTimer1 | kGusIrqTimer2)) gf1_write8(g->io_base, kGf1TimerCtrl, 0u);
}

// Read Voice 0 hardware playback position (frame index in 0..kRingFrames-1) atomically.
uint32_t gus_hw_frame(const GusDev* g) {
    gf1_select_voice(g->io_base, 0u);
    uint16_t hi1 = gf1_read16(g->io_base, static_cast<uint8_t>(kGf1CurHi | kGf1ReadBit));
    uint16_t lo  = gf1_read16(g->io_base, static_cast<uint8_t>(kGf1CurLo | kGf1ReadBit));
    const uint16_t hi2 = gf1_read16(g->io_base, static_cast<uint8_t>(kGf1CurHi | kGf1ReadBit));
    if (hi1 != hi2) {
        hi1 = hi2;
        lo  = gf1_read16(g->io_base, static_cast<uint8_t>(kGf1CurLo | kGf1ReadBit));
    }
    const uint32_t byte_addr = gus_16_to_byte(gus_decode_addr(hi1, lo));
    if (byte_addr < kDramLeft) return 0u;
    const uint32_t frame = (byte_addr - kDramLeft) >> 1;
    return frame >= kRingFrames ? (frame % kRingFrames) : frame;
}

void gus_apply_voice_volume(const GusDev* g, uint8_t voice, uint16_t target) {
    gf1_select_voice(g->io_base, voice);
    gf1_write8_twice(g->io_base, kGf1RampCtrl, kGf1RcStop | kGf1RcStopped);
    if (!g->playing) {
        gf1_write16(g->io_base, kGf1Volume, target);
        return;
    }

    const uint16_t cur = gf1_read16(g->io_base, static_cast<uint8_t>(kGf1Volume | kGf1ReadBit));
    const uint8_t cur_hi = static_cast<uint8_t>(cur >> 8);
    const uint8_t dst_hi = static_cast<uint8_t>(target >> 8);
    if (cur_hi == dst_hi) {
        gf1_write16(g->io_base, kGf1Volume, target);
        return;
    }

    const uint8_t lo = cur_hi < dst_hi ? cur_hi : dst_hi;
    const uint8_t hi = cur_hi < dst_hi ? dst_hi : cur_hi;
    gf1_write8(g->io_base, kGf1RampStart, lo);
    gf1_write8(g->io_base, kGf1RampEnd, hi);
    gf1_write8(g->io_base, kGf1RampRate, 0x3Fu); // fast click-free hardware log ramp
    gf1_write8_twice(g->io_base, kGf1RampCtrl, dst_hi < cur_hi ? kGf1RcDown : 0u);
}

void gus_start(GusDev* g) {
    const uint16_t fc = gus_calc_freq(g->base.sample_rate);
    const uint16_t vol = gus_vol_to_gf1(g->base.volume);
    const uint32_t bases[2] = {kDramLeft, kDramRight};
    const uint8_t  pans[2]  = {0x00u, 0x0Fu};

    for (uint8_t v = 0; v < 2u; ++v) {
        const uint32_t start_a = gus_addr_16(bases[v]);
        const uint32_t end_a   = gus_addr_16(bases[v] + (kRingFrames << 1));
        gf1_select_voice(g->io_base, v);
        gf1_write8_twice(g->io_base, kGf1VoiceCtrl, kGf1VcStop | kGf1VcStopped | kGf1Vc16Bit);
        gf1_write8_twice(g->io_base, kGf1RampCtrl, kGf1RcStop | kGf1RcStopped);
        gf1_write_voice_addr(g->io_base, kGf1StartHi, kGf1StartLo, start_a);
        gf1_write_voice_addr(g->io_base, kGf1EndHi, kGf1EndLo, end_a);
        gf1_write_voice_addr(g->io_base, kGf1CurHi, kGf1CurLo, start_a);
        gf1_write16(g->io_base, kGf1Freq, fc);
        gf1_write8(g->io_base, kGf1Pan, pans[v]);
        gf1_write16(g->io_base, kGf1Volume, vol);
    }

    // Start Voice 0 (Left) and Voice 1 (Right) back-to-back to keep stereo phase locked.
    constexpr uint8_t kRunCtrl = kGf1Vc16Bit | kGf1VcLoop;
    gf1_select_voice(g->io_base, 0u); gf1_write8(g->io_base, kGf1VoiceCtrl, kRunCtrl);
    gf1_select_voice(g->io_base, 1u); gf1_write8(g->io_base, kGf1VoiceCtrl, kRunCtrl);
    gf1_delay(g->io_base);
    gf1_select_voice(g->io_base, 0u); gf1_write8(g->io_base, kGf1VoiceCtrl, kRunCtrl);
    gf1_select_voice(g->io_base, 1u); gf1_write8(g->io_base, kGf1VoiceCtrl, kRunCtrl);

    g->playing = true;
    g->played_frame = 0u;
    g->queued_frames = 0u;
}

void gus_stop(GusDev* g) {
    for (uint8_t v = 0; v < 2u; ++v) {
        gf1_select_voice(g->io_base, v);
        gf1_write8_twice(g->io_base, kGf1RampCtrl, kGf1RcStop | kGf1RcStopped);
        gf1_write16(g->io_base, kGf1Volume, 0u);
        gf1_write8_twice(g->io_base, kGf1VoiceCtrl, kGf1VcStop | kGf1VcStopped | kGf1Vc16Bit);
    }
    if (g->dirty_frames != 0u) gus_write_frames(g->io_base, g->played_frame, nullptr, g->dirty_frames);
    g->playing = false;
    g->played_frame = g->queued_frames = g->dirty_frames = 0u;
}

// Clear already-played DRAM frames behind the hardware voice pointer so underruns play silence.
void gus_follow(GusDev* g) {
    const uint32_t hw = gus_hw_frame(g);
    const uint32_t adv = (hw + kRingFrames - g->played_frame) % kRingFrames;
    if (adv == 0u) return;

    const uint32_t clear_n = adv < g->dirty_frames ? adv : g->dirty_frames;
    if (clear_n != 0u) {
        gus_write_frames(g->io_base, g->played_frame, nullptr, clear_n);
        g->dirty_frames -= clear_n;
    }
    g->played_frame = hw;
    g->queued_frames -= adv < g->queued_frames ? adv : g->queued_frames;
}

bool gus_set_volume(SndDev* self, uint8_t vol) {
    auto* g = reinterpret_cast<GusDev*>(self);
    if (vol > 100u) vol = 100u;
    g->base.volume = vol;

    const uint16_t gf1_vol = gus_vol_to_gf1(vol);
    gus_apply_voice_volume(g, 0u, gf1_vol);
    gus_apply_voice_volume(g, 1u, gf1_vol);

    if (g->has_ics2101) {
        const uint8_t attn = vol == 0u ? 0u : 127u;
        ics2101_write(g->io_base, kIcsChMaster, kIcsAttnLeft, attn);
        ics2101_write(g->io_base, kIcsChMaster, kIcsAttnRight, attn);
    }
    return true;
}

uint32_t gus_set_rate(SndDev* self, abi::IoRing& /*ring*/, uint32_t rate) {
    auto* g = reinterpret_cast<GusDev*>(self);
    if (rate < 4000u) rate = 4000u;
    if (rate > 48000u) rate = 48000u;
    g->base.sample_rate = rate;
    if (g->playing) {
        const uint16_t fc = gus_calc_freq(rate);
        gf1_select_voice(g->io_base, 0u); gf1_write16(g->io_base, kGf1Freq, fc);
        gf1_select_voice(g->io_base, 1u); gf1_write16(g->io_base, kGf1Freq, fc);
    }
    return rate;
}

uint32_t gus_poll(SndDev* self, abi::IoRing& ring) {
    auto* g = reinterpret_cast<GusDev*>(self);
    if (!g->playing) return 0u;
    if (g->irq != 0u) (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqPoll, g->irq, 0, 0, 0, 241));
    gus_ack_irq(g);
    gus_follow(g);
    if (g->queued_frames == 0u) {
        gus_stop(g);
        return 0u;
    }
    return 10u;
}

int32_t gus_write_pcm(SndDev* self, abi::IoRing& ring, const void* pcm, size_t bytes) {
    auto* g = reinterpret_cast<GusDev*>(self);
    if (!pcm || bytes < 4u || g->io_base == 0u) return 0;

    if (g->irq != 0u) (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqPoll, g->irq, 0, 0, 0, 241));
    gus_ack_irq(g);

    if (!g->playing) gus_start(g);
    gus_follow(g);

    if (g->queued_frames == 0u) g->queued_frames = kLeadFrames;
    const uint32_t max_q = kRingFrames - kLeadFrames;
    const uint32_t room = g->queued_frames < max_q ? (max_q - g->queued_frames) : 0u;
    uint32_t n_frames = static_cast<uint32_t>(bytes / 4u);
    if (n_frames > room) n_frames = room;
    if (n_frames == 0u) return 0;

    const uint32_t write_at = (g->played_frame + g->queued_frames) % kRingFrames;
    gus_write_frames(g->io_base, write_at, static_cast<const uint8_t*>(pcm), n_frames);
    g->queued_frames += n_frames;
    if (g->queued_frames > g->dirty_frames) g->dirty_frames = g->queued_frames;
    g->base.frames_played += n_frames;
    return static_cast<int32_t>(n_frames * 4u);
}

size_t gus_ctl_status(SndDev* self, char* out, size_t cap) {
    const auto* g = reinterpret_cast<const GusDev*>(self);
    return usr::fmt_buf(out, cap, "gus=gf1 io=0x%x dram_kb=%u rev=0x%x voices=%u ics2101=%u irq=%u\n",
                        static_cast<unsigned>(g->io_base), g->dram_kb, static_cast<unsigned>(g->board_rev),
                        static_cast<unsigned>(kActiveVoices), g->has_ics2101 ? 1u : 0u, static_cast<unsigned>(g->irq));
}

// Probe a candidate base port using only GF1 3X3h..3X7h registers (safe if SB16 is at 2X0h..2XFh).
bool detect_gf1_at(uint16_t base, uint32_t& out_dram_kb) {
    gf1_write8(base, kGf1Reset, 0x00u);
    io_delay_n(200u);
    gf1_write8(base, kGf1Reset, kGf1ResetRun);
    io_delay_n(200u);

    // Round-trip DRAM poke/peek at 0x00000 and 0x00001 with complementary patterns to reject bus float.
    gf1_poke(base, 0x00000u, 0xAAu); gf1_poke(base, 0x00001u, 0x55u);
    if (gf1_peek(base, 0x00000u) != 0xAAu || gf1_peek(base, 0x00001u) != 0x55u) return false;
    gf1_poke(base, 0x00000u, 0x55u); gf1_poke(base, 0x00001u, 0xAAu);
    if (gf1_peek(base, 0x00000u) != 0x55u || gf1_peek(base, 0x00001u) != 0xAAu) return false;

    // Detect 256 KiB DRAM banks (256K / 512K / 768K / 1024K), guarding against bank aliasing.
    for (uint32_t b = 0; b < 4u; ++b) {
        gf1_poke(base, b * kGusBankBytes, 0x00u);
        gf1_poke(base, b * kGusBankBytes + 1u, 0x00u);
    }
    uint32_t banks = 0u;
    for (uint32_t b = 0; b < 4u; ++b) {
        const uint32_t addr = b * kGusBankBytes;
        gf1_poke(base, addr, 0xAAu); gf1_poke(base, addr + 1u, 0x55u);
        const bool ok = gf1_peek(base, addr) == 0xAAu && gf1_peek(base, addr + 1u) == 0x55u &&
                        (b == 0u || (gf1_peek(base, 0x00000u) == 0x00u &&
                                     gf1_peek(base, (b - 1u) * kGusBankBytes) == 0x00u));
        gf1_poke(base, addr, 0x00u); gf1_poke(base, addr + 1u, 0x00u);
        if (!ok) break;
        ++banks;
    }
    if (banks == 0u) return false;
    out_dram_kb = banks * 256u;
    return true;
}

void init_gf1_hardware(GusDev* g) {
    const uint16_t base = g->io_base;

    gf1_write8(base, kGf1Reset, 0x00u);
    io_delay_n(200u);
    gf1_write8(base, kGf1Reset, kGf1ResetRun);
    io_delay_n(200u);

    gf1_write8(base, kGf1DmaCtrl, 0x00u);
    gf1_write8(base, kGf1TimerCtrl, 0x00u);
    gf1_write8(base, kGf1SampleCtrl, 0x00u);
    gf1_write8(base, kGf1ActiveVoices, static_cast<uint8_t>(0xC0u | (kActiveVoices - 1u)));

    (void)inb(static_cast<uint16_t>(base + kGusIrqStatus));
    (void)gf1_read8(base, kGf1DmaCtrl);
    (void)gf1_read8(base, kGf1SampleCtrl);
    for (int i = 0; i < 32; ++i) (void)gf1_read8(base, kGf1IrqSource);

    for (uint8_t v = 0; v < 32u; ++v) {
        gf1_select_voice(base, v);
        gf1_write8_twice(base, kGf1VoiceCtrl, kGf1VcStop | kGf1VcStopped);
        gf1_write8_twice(base, kGf1RampCtrl, kGf1RcStop | kGf1RcStopped);
        gf1_write16(base, kGf1Volume, 0x0000u);
        gf1_write8(base, kGf1Pan, 0x07u);
        gf1_write16(base, kGf1Freq, 0x0000u);
        gf1_write_voice_addr(base, kGf1StartHi, kGf1StartLo, 0u);
        gf1_write_voice_addr(base, kGf1EndHi, kGf1EndLo, 0u);
        gf1_write_voice_addr(base, kGf1CurHi, kGf1CurLo, 0u);
    }
    gus_ack_irq(g);

    // Program DMA/IRQ latches (2XBh) and unmute Line Out with latches enabled (2X0h).
    if (g->board_rev != 0xFFu) outb(static_cast<uint16_t>(base + kGusRegCtrl), 0x05u);
    outb(static_cast<uint16_t>(base + kGusMixCtrl), kGusMixNoLineIn | kGusMixNoOut | kGusMixLatches);
    outb(static_cast<uint16_t>(base + kGusIrqDmaCtrl), 0x00u);
    outb(static_cast<uint16_t>(base + kGusMixCtrl), kGusMixNoLineIn | kGusMixNoOut | kGusMixLatches | kGusMixSelIrq);
    outb(static_cast<uint16_t>(base + kGusIrqDmaCtrl), gus_irq_latch(g->irq));
    outb(static_cast<uint16_t>(base + kGusMixCtrl), kGusMixNoLineIn | kGusMixLatches);

    // Unmute ICS2101 mixer GF1 & Master channels on rev 3.7 boards.
    if (g->has_ics2101) {
        for (uint8_t ch = 0; ch <= kIcsChMaster; ++ch) {
            const bool active = (ch == kIcsChGf1 || ch == kIcsChMaster);
            const uint8_t attn = active ? 127u : 0u;
            ics2101_write(base, ch, kIcsCtrlLeft, active ? 0x01u : 0x00u);
            ics2101_write(base, ch, kIcsCtrlRight, active ? 0x02u : 0x00u);
            ics2101_write(base, ch, kIcsAttnLeft, attn);
            ics2101_write(base, ch, kIcsAttnRight, attn);
            ics2101_write(base, ch, kIcsPan, 0x07u);
        }
    }

    // Restore GF1 active + DAC + IRQ enable (0x4C = 0x07) and zero playback ring.
    gf1_write8(base, kGf1Reset, kGf1ResetRun | kGf1ResetDac | kGf1ResetIrq);
    io_delay_n(100u);
    gus_write_frames(base, 0u, nullptr, kRingFrames);
}

// Parse /dev/isa for an ISAPnP Gravis UltraSound entry (GRV0000 / GRV0001 / GRV0003 / GRV0004).
bool find_gus_isapnp(abi::IoRing& ring, uint16_t& out_io, uint8_t& out_irq) {
    usr::Vec<char> buf;
    if (!usr::read_all(ring, "/dev/isa", buf)) return false;

    const char* p = buf.data();
    while (*p != '\0') {
        const char* ln = p;
        while (*p != '\0' && *p != '\n') ++p;
        const size_t ll = static_cast<size_t>(p - ln);
        if (*p == '\n') ++p;

        bool match = false;
        for (size_t i = 0; i + 10u <= ll; ++i) {
            if (__builtin_memcmp(ln + i, "id=GRV000", 9) == 0 &&
                (ln[i + 9] == '0' || ln[i + 9] == '1' || ln[i + 9] == '3' || ln[i + 9] == '4')) {
                match = true;
                break;
            }
        }
        if (!match) continue;

        uint16_t io = 0;
        uint8_t irq = 0;
        for (size_t i = 0; i + 5u <= ll; ++i) {
            if (__builtin_memcmp(ln + i, "io=0x", 5) == 0) {
                for (size_t j = i + 5u; j < ll; ++j) {
                    const char c = ln[j];
                    if (c >= '0' && c <= '9') io = static_cast<uint16_t>((io << 4) | (c - '0'));
                    else if (c >= 'a' && c <= 'f') io = static_cast<uint16_t>((io << 4) | (10 + c - 'a'));
                    else if (c >= 'A' && c <= 'F') io = static_cast<uint16_t>((io << 4) | (10 + c - 'A'));
                    else break;
                }
            } else if (__builtin_memcmp(ln + i, "irq=", 4) == 0) {
                uint32_t v = 0;
                for (size_t j = i + 4u; j < ll && ln[j] >= '0' && ln[j] <= '9'; ++j) v = v * 10u + static_cast<uint32_t>(ln[j] - '0');
                if (v <= 15u) irq = static_cast<uint8_t>(v);
            }
        }
        if (io != 0u) {
            out_io = io;
            out_irq = irq;
            return true;
        }
    }
    return false;
}

#endif // __i386__ || __x86_64__

} // namespace

SndDev* probe_gus_isa(abi::IoRing& ring) {
#if defined(__i386__) || defined(__x86_64__)
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, 5, 240)) != 0) return nullptr;

    uint16_t found_base = 0, pnp_io = 0;
    uint32_t dram_kb = 0;
    uint8_t  pnp_irq = 0;
    bool     is_pnp = false;

    if (find_gus_isapnp(ring, pnp_io, pnp_irq) && detect_gf1_at(pnp_io, dram_kb)) {
        found_base = pnp_io;
        is_pnp = true;
    }
    if (found_base == 0u) {
        static constexpr uint16_t kGusPorts[6] = {0x220u, 0x240u, 0x260u, 0x210u, 0x230u, 0x250u};
        for (uint16_t port : kGusPorts) {
            if (port != pnp_io && detect_gf1_at(port, dram_kb)) {
                found_base = port;
                break;
            }
        }
    }
    if (found_base == 0u) return nullptr;

    const uint8_t rev = inb(static_cast<uint16_t>(found_base + kGusBoardRev));
    g_gus = GusDev{};
    g_gus.io_base     = found_base;
    g_gus.dram_kb     = dram_kb;
    g_gus.board_rev   = rev;
    g_gus.irq         = is_pnp ? pnp_irq : 0u;
    g_gus.is_pnp      = is_pnp;
    g_gus.has_ics2101 = (rev >= 0x05u && rev <= 0x09u);

    g_gus.base.name        = is_pnp ? "isa-guspnp"
                           : (rev >= 0x0Au && rev <= 0x0Bu) ? "isa-gusmax" : "isa-gus";
    g_gus.base.hw_present  = true;
    g_gus.base.sample_rate = kGusNativeDacRate;
    g_gus.base.channels    = 2u;
    g_gus.base.bits        = 16u;
    g_gus.base.volume      = 100u;
    g_gus.base.write_pcm   = gus_write_pcm;
    g_gus.base.poll        = gus_poll;
    g_gus.base.set_rate    = gus_set_rate;
    g_gus.base.set_volume  = gus_set_volume;
    g_gus.base.ctl_status  = gus_ctl_status;

    if (g_gus.irq != 0u) (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, g_gus.irq, 0, 0, 0, 242));

    init_gf1_hardware(&g_gus);
    usr::KlogLine(ring).s("[gus] detected ").s(g_gus.base.name)
                       .s(" io=0x").x(found_base)
                       .s(" dram=").u(dram_kb).s("KiB rev=0x").x(rev);
    return &g_gus.base;
#else
    (void)ring;
    return nullptr;
#endif
}

} // namespace snd
