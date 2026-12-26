// Creative Sound Blaster 16, for drivers and device models
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hw {

// Ports from the base on
inline constexpr uint16_t kSbMixerAddr = 0x4, kSbMixerData = 0x5, kSbDspReset = 0x6, kSbDspRead = 0xA, kSbDspWrite = 0xC, kSbPorts = 0x10;
inline constexpr uint16_t kSbDspStat = 0xE;  // bit 7: there is data; reading it ends the 8-bit interrupt
inline constexpr uint16_t kSbDspAck16 = 0xF; // reading it ends the 16-bit interrupt
inline constexpr uint8_t kSbDspReady = 0xAA, kSbDspBusy = 0x80;

enum SbCommand : uint8_t {
    kSbDirectOut = 0x10,
    kSbPlay8 = 0x14,       // one block
    kSbPlayAdpcm2 = 0x16,  // 2 bits for each sample; + 1: with a reference byte
    kSbPlay8Auto = 0x1C,   // the block again and again
    kSbPlayAdpcm2Auto = 0x1F, // the automatic ones begin with a reference byte
    kSbDirectIn = 0x20,
    kSbRecord8 = 0x24,
    kSbRecord8Auto = 0x2C,
    kSbMidiIn = 0x30,     // what comes in is read like answers; + 1: with an interrupt, until the same command again
    kSbMidiUart = 0x34,   // what is written then is MIDI, until a reset; + 1: an interrupt for what comes in,
                          // + 2: with the time in ms in three bytes before each byte
    kSbMidiOut = 0x38,
    kSbTimeConstant = 0x40, // 256 - 1000000 / rate
    kSbPlayRate = 0x41,     // high byte first
    kSbRecordRate = 0x42,
    kSbBlockSize = 0x48,
    kSbPlayAdpcm4 = 0x74,
    kSbPlayAdpcm3 = 0x76, // 3, 3 and 2 bits
    kSbPlayAdpcm4Auto = 0x7D,
    kSbPlayAdpcm3Auto = 0x7F,
    kSbSilence = 0x80,
    kSbPlay8FastAuto = 0x90,
    kSbPlay8Fast = 0x91,
    kSbRecord8FastAuto = 0x98,
    kSbRecord8Fast = 0x99,
    kSbDma16 = 0xB0, // to 0xCF: with kSbDma bits, then a format and the samples in a block - 1
    kSbDma8 = 0xC0,
    kSbPause8 = 0xD0,
    kSbSpeakerOn = 0xD1,
    kSbSpeakerOff = 0xD3,
    kSbContinue8 = 0xD4,
    kSbPause16 = 0xD5,
    kSbContinue16 = 0xD6,
    kSbSpeaker = 0xD8,
    kSbEndAuto16 = 0xD9, // after this block
    kSbEndAuto8 = 0xDA,
    kSbIdentify = 0xE0, // answers the complement
    kSbVersion = 0xE1,
    kSbDmaId = 0xE2,    // DMA identification byte (CT-VOICE.DRV)
    kSbCopyright = 0xE3,
    kSbWriteTest = 0xE4,
    kSbReadTest = 0xE8,
    kSbInterrupt8 = 0xF2,
    kSbInterrupt16 = 0xF3,
};
inline constexpr uint8_t kSbDmaFifo = 0x02, kSbDmaAuto = 0x04, kSbDmaRecord = 0x08;
inline constexpr uint8_t kSbFormatSigned = 0x10, kSbFormatStereo = 0x20;

enum SbMixer : uint8_t {
    kSbMixerReset = 0x00,
    kSbMixerVoice = 0x04,  // both sides in 4 bits each
    kSbMixerOutput = 0x0E, // of the Sound Blaster Pro, with kSbProStereo
    kSbMixerMaster = 0x22,
    kSbMixerFm = 0x26,
    kSbMixerMasterLeft = 0x30, // the right side follows; 5 bits from bit 3 on, 2 dB each
    kSbMixerVoiceLeft = 0x32,
    kSbMixerFmLeft = 0x34,
    kSbMixerGainLeft = 0x41,   // the right side follows; of the output, 2 bits from bit 6 on, 6 dB each
    kSbMixerIrq = 0x80,        // bit 0: 2, 1: 5, 2: 7, 3: 10
    kSbMixerDma = 0x81,        // a bit for each channel
    kSbMixerIrqStatus = 0x82,  // bit 0: 8-bit, 1: 16-bit, 2: MPU-401
};
inline constexpr uint8_t kSbProStereo = 0x02;
inline constexpr uint8_t kSbIrq8 = 1, kSbIrq16 = 2, kSbIrqMpu = 4;
inline constexpr uint8_t kSbIrqs[] = {2, 5, 7, 10};

} // namespace hw
