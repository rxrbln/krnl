// Gravis UltraSound (GF1) hardware registers and helpers, for drivers and device models
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hw {

// I/O ports relative to the GF1 base address (2X0h / 3X0h / 7X6h)
inline constexpr uint16_t kGusMixCtrl    = 0x000u; // 2X0h W: Mix Control
inline constexpr uint16_t kGusIrqStatus  = 0x006u; // 2X6h R: IRQ Status
inline constexpr uint16_t kGusTimerCtrl  = 0x008u; // 2X8h R/W: Timer Control
inline constexpr uint16_t kGusTimerData  = 0x009u; // 2X9h W: Timer Data
inline constexpr uint16_t kGusIrqDmaCtrl = 0x00Bu; // 2XBh W: DMA / IRQ Control (selected by MixCtrl bit 6)
inline constexpr uint16_t kGusRegCtrl    = 0x00Fu; // 2XFh W: Register Controls (rev 3.7+)
inline constexpr uint16_t kGusVoiceSel   = 0x102u; // 3X2h R/W: Active Voice Select (0..31)
inline constexpr uint16_t kGusRegSel     = 0x103u; // 3X3h R/W: Global / Voice Register Index
inline constexpr uint16_t kGusDataLo     = 0x104u; // 3X4h R/W: 16-bit Data Low (or 16-bit inw/outw)
inline constexpr uint16_t kGusDataHi     = 0x105u; // 3X5h R/W: 8-bit Data / 16-bit Data High
inline constexpr uint16_t kGusBoardRev   = 0x106u; // 3X6h R: Board Version (rev 3.7+ / MAX), W: ICS2101 Data
inline constexpr uint16_t kGusDramIo     = 0x107u; // 3X7h R/W: DRAM Direct Peek / Poke
inline constexpr uint16_t kGusIcsCtrl    = 0x506u; // 7X6h W: ICS2101 Mixer Control (rev 3.7)
inline constexpr uint16_t kGusIcsData    = 0x106u; // 3X6h W: ICS2101 Mixer Data (rev 3.7)

// Mix Control (2X0h) bits
inline constexpr uint8_t kGusMixNoLineIn  = 0x01u; // 1 = disable/mute Line In
inline constexpr uint8_t kGusMixNoOut     = 0x02u; // 1 = disable/mute Line Out (0 = enable output)
inline constexpr uint8_t kGusMixMicIn     = 0x04u; // 1 = enable Mic In
inline constexpr uint8_t kGusMixLatches   = 0x08u; // 1 = enable IRQ/DMA latches
inline constexpr uint8_t kGusMixCombine   = 0x10u; // 1 = combine GF1 and MIDI IRQs
inline constexpr uint8_t kGusMixMidiLoop  = 0x20u; // 1 = enable MIDI loopback
inline constexpr uint8_t kGusMixSelIrq    = 0x40u; // 0 = 2XBh selects DMA ctrl, 1 = IRQ ctrl

// IRQ Status (2X6h) bits
inline constexpr uint8_t kGusIrqMidiTx = 0x01u;
inline constexpr uint8_t kGusIrqMidiRx = 0x02u;
inline constexpr uint8_t kGusIrqTimer1 = 0x04u;
inline constexpr uint8_t kGusIrqTimer2 = 0x08u;
inline constexpr uint8_t kGusIrqWave   = 0x20u;
inline constexpr uint8_t kGusIrqRamp   = 0x40u;
inline constexpr uint8_t kGusIrqDmaTc  = 0x80u;

// GF1 global register indices (3X3h)
enum Gf1GlobalReg : uint8_t {
    kGf1ActiveVoices = 0x0Eu, // bits 4:0 = (voices - 1), bits 7:6 = 0xC0
    kGf1DmaCtrl      = 0x41u,
    kGf1DmaAddr      = 0x42u,
    kGf1DramAddrLo   = 0x43u, // 16-bit DRAM I/O address [15:0]
    kGf1DramAddrHi   = 0x44u, // 8-bit DRAM I/O address [19:16]
    kGf1TimerCtrl    = 0x45u,
    kGf1Timer1Count  = 0x46u,
    kGf1Timer2Count  = 0x47u,
    kGf1SampleCtrl   = 0x49u,
    kGf1JoyTrim      = 0x4Bu,
    kGf1Reset        = 0x4Cu,
    kGf1IrqSource    = 0x8Fu, // R: voice/ramp IRQ FIFO
};

// GF1 Reset (0x4C) bits
inline constexpr uint8_t kGf1ResetRun = 0x01u;
inline constexpr uint8_t kGf1ResetDac = 0x02u;
inline constexpr uint8_t kGf1ResetIrq = 0x04u;

// GF1 per-voice register write indices (OR with kGf1ReadBit to read)
enum Gf1VoiceReg : uint8_t {
    kGf1VoiceCtrl = 0x00u,
    kGf1Freq      = 0x01u, // 16-bit 6.10 fixed-point (bit 0 unused, 0x0400 = 1.0x DAC rate)
    kGf1StartHi   = 0x02u,
    kGf1StartLo   = 0x03u,
    kGf1EndHi     = 0x04u,
    kGf1EndLo     = 0x05u,
    kGf1RampRate  = 0x06u,
    kGf1RampStart = 0x07u,
    kGf1RampEnd   = 0x08u,
    kGf1Volume    = 0x09u, // 16-bit logarithmic volume in bits 15:4 (4-bit exp, 8-bit mant)
    kGf1CurHi     = 0x0Au,
    kGf1CurLo     = 0x0Bu,
    kGf1Pan       = 0x0Cu, // 0x00 = full left, 0x07 = center, 0x0F = full right
    kGf1RampCtrl  = 0x0Du,
};
inline constexpr uint8_t kGf1ReadBit = 0x80u;

// Voice Control (0x00) bits
inline constexpr uint8_t kGf1VcStopped = 0x01u;
inline constexpr uint8_t kGf1VcStop    = 0x02u;
inline constexpr uint8_t kGf1Vc16Bit   = 0x04u;
inline constexpr uint8_t kGf1VcLoop    = 0x08u;
inline constexpr uint8_t kGf1VcBiDir   = 0x10u;
inline constexpr uint8_t kGf1VcWaveIrq = 0x20u;
inline constexpr uint8_t kGf1VcReverse = 0x40u;
inline constexpr uint8_t kGf1VcIrqPend = 0x80u;

// Volume Ramp Control (0x0D) bits
inline constexpr uint8_t kGf1RcStopped  = 0x01u;
inline constexpr uint8_t kGf1RcStop     = 0x02u;
inline constexpr uint8_t kGf1RcRollover = 0x04u;
inline constexpr uint8_t kGf1RcLoop     = 0x08u;
inline constexpr uint8_t kGf1RcBiDir    = 0x10u;
inline constexpr uint8_t kGf1RcIrq      = 0x20u;
inline constexpr uint8_t kGf1RcDown     = 0x40u;
inline constexpr uint8_t kGf1RcIrqPend  = 0x80u;

// ICS2101 mixer channels and register offsets (GUS rev 3.7)
inline constexpr uint8_t kIcsChMic     = 0u;
inline constexpr uint8_t kIcsChLine    = 1u;
inline constexpr uint8_t kIcsChCd      = 2u;
inline constexpr uint8_t kIcsChGf1     = 3u;
inline constexpr uint8_t kIcsChUnused  = 4u;
inline constexpr uint8_t kIcsChMaster  = 5u;
inline constexpr uint8_t kIcsAttnLeft  = 0u;
inline constexpr uint8_t kIcsAttnRight = 1u;
inline constexpr uint8_t kIcsCtrlLeft  = 2u;
inline constexpr uint8_t kIcsCtrlRight = 3u;
inline constexpr uint8_t kIcsPan       = 4u;

inline constexpr uint32_t kGusBankBytes     = 0x40000u; // 256 KiB per DRAM bank
inline constexpr uint32_t kGusNativeDacRate = 44100u;   // 617400 / 14 active voices

// Convert an even 20-bit GUS DRAM byte address to a 16-bit voice address.
// Bits 19:18 preserve the 256 KiB bank; bits 17:1 become the 17-bit word offset in bits 16:0.
constexpr uint32_t gus_addr_16(uint32_t byte_addr) {
    return (byte_addr & 0xC0000u) | ((byte_addr & 0x3FFFFu) >> 1);
}

// Inverse of gus_addr_16: convert a 16-bit voice address back to a 20-bit DRAM byte address.
constexpr uint32_t gus_16_to_byte(uint32_t gf1_addr) {
    return (gf1_addr & 0xC0000u) | ((gf1_addr & 0x1FFFFu) << 1);
}

// Pack a 20-bit GF1 voice address into high (0x02/0x04/0x0A) and low (0x03/0x05/0x0B) registers.
constexpr uint16_t gus_addr_hi(uint32_t gf1_addr) {
    return static_cast<uint16_t>((gf1_addr >> 7) & 0x1FFFu);
}

constexpr uint16_t gus_addr_lo(uint32_t gf1_addr) {
    return static_cast<uint16_t>((gf1_addr << 9) & 0xFE00u);
}

// Unpack GF1 high/low voice address registers (0x8A/0x8B) into a 20-bit GF1 address.
constexpr uint32_t gus_decode_addr(uint16_t hi, uint16_t lo) {
    return ((static_cast<uint32_t>(hi) & 0x1FFFu) << 7) | (static_cast<uint32_t>(lo) >> 9);
}

// Compute GF1 Voice Frequency Control (reg 0x01) for a sample rate at a given DAC rate.
constexpr uint16_t gus_calc_freq(uint32_t rate, uint32_t dac_rate = kGusNativeDacRate) {
    if (dac_rate == 0u) return 0x0400u;
    const uint32_t fc = (((rate << 9) + (dac_rate / 2u)) / dac_rate) << 1;
    return static_cast<uint16_t>(fc > 0xFFFEu ? 0xFFFEu : (fc < 2u ? 2u : fc));
}

// Map linear volume 0..100 into GF1 logarithmic 12-bit volume (bits 15:4, 4-bit exp + 8-bit mant).
constexpr uint16_t gus_vol_to_gf1(uint8_t vol) {
    if (vol == 0u) return 0x0000u;
    if (vol >= 100u) return 0xFFF0u;
    const uint32_t x = (static_cast<uint32_t>(vol) * 0xFFFFu) / 100u;
    uint32_t msb = 15u;
    while (msb > 8u && (x & (1u << msb)) == 0u) --msb;
    const uint32_t mant = (x >> (msb - 8u)) & 0xFFu;
    return static_cast<uint16_t>(((msb << 12) | (mant << 4)) & 0xFFF0u);
}

// Encode ISA IRQ / DMA numbers into GF1 2XBh latch register bitfields.
constexpr uint8_t gus_irq_latch(uint8_t irq) {
    switch (irq) {
        case 2u:
        case 9u:  return 1u;
        case 5u:  return 2u;
        case 3u:  return 3u;
        case 7u:  return 4u;
        case 11u: return 5u;
        case 12u: return 6u;
        case 15u: return 7u;
        default:  return 0u;
    }
}

constexpr uint8_t gus_dma_latch(uint8_t dma) {
    switch (dma) {
        case 1u: return 1u;
        case 3u: return 2u;
        case 5u: return 3u;
        case 6u: return 4u;
        case 7u: return 5u;
        default: return 0u;
    }
}

} // namespace hw
