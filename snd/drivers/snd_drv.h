// Audio hardware driver interface and probe declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/audio.h"
#include "abi/endian.h"
#include "abi/pci.h"
#include "abi/ring.h"
#include "common/pci_client.h"
#include "common/ring_client.h"
#include "common/vec.h"

namespace snd {

struct SndDev {
    const char* name = "none";
    bool        hw_present = false;
    uint32_t    sample_rate = 48000u;
    uint16_t    channels = 2u;
    uint16_t    bits = 16u;
    uint8_t     volume = 100u; // 0..100
    uint64_t    frames_played = 0u;
    uint64_t    frames_recorded = 0u;
    uint32_t    underruns = 0u; // times that playback had to wait for data

    // Optional capture, fixed at 48 kHz stereo S16LE. Input numbers index the discovered pins.
    struct Input { uint8_t pin, location; bool mic; };
    usr::Vec<Input> inputs{};
    uint8_t input = 0, boost_db = 0;
    void (*stop_capture)(SndDev*, abi::IoRing&) = nullptr;

    // Write interleaved little-endian PCM bytes to hardware; returns bytes accepted, less when there is no room, or <0 on error.
    int32_t (*write_pcm)(SndDev* self, abi::IoRing& ring, const void* pcm, size_t bytes) = nullptr;
    // Optional: read captured interleaved little-endian PCM bytes from hardware; returns bytes read (>=0) or <0 on error.
    int32_t (*read_pcm)(SndDev* self, abi::IoRing& ring, void* pcm, size_t bytes) = nullptr;
    // Set output volume (0..100).
    bool    (*set_volume)(SndDev* self, uint8_t vol) = nullptr;
    // Optional: plays at the rate, or the nearest one the hardware has, from the next write on. Sets and returns sample_rate.
    uint32_t (*set_rate)(SndDev* self, abi::IoRing& ring, uint32_t rate) = nullptr;
    // Optional: ends playback that has run dry; returns the ms until it wants to be called again, 0 = at the next write.
    uint32_t (*poll)(SndDev* self, abi::IoRing& ring) = nullptr;
};

struct Opl3Dev {
    const char* name = "none";
    bool        hw_present = false;
    bool        is_opl3 = false;
    uint16_t    io_base = 0;
    uint8_t     channels = 9;
    void (*write_reg)(Opl3Dev* self, uint8_t bank, uint8_t reg, uint8_t val) = nullptr;
    void (*note)(Opl3Dev* self, uint8_t ch, uint32_t freq_hz, bool key_on) = nullptr;
    void (*reset)(Opl3Dev* self) = nullptr;
};

struct MidiDev {
    const char* name = "none";
    bool        hw_present = false;
    uint16_t    io_base = 0;
    uint64_t    tx_bytes = 0;
    uint64_t    rx_bytes = 0;
    int32_t (*write)(MidiDev* self, const uint8_t* data, size_t len) = nullptr;
    int32_t (*read)(MidiDev* self, uint8_t* out, size_t max_len) = nullptr;
};

constexpr size_t kMaxSndCards = 4;

size_t   probe_all_snd(abi::IoRing& ring, SndDev** out, size_t max_cards);
SndDev*  probe_hda_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
SndDev*  probe_ac97_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
SndDev*  probe_a64_audio(abi::IoRing& ring);
SndDev*  probe_bcm_pwm_audio(abi::IoRing& ring);
SndDev*  probe_rk817_audio(abi::IoRing& ring);
size_t   probe_usb_audio(abi::IoRing& ring, SndDev** out, size_t max); // cards of the USB service
SndDev*  probe_sb16_isa(abi::IoRing& ring);
Opl3Dev* probe_opl3_isa(abi::IoRing& ring);
MidiDev* probe_mpu401_isa(abi::IoRing& ring);

} // namespace snd
