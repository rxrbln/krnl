// JZ4780 display pipe: LCD controller 0, pixel clock and the DesignWare HDMI transmitter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/dw_hdmi.h"
#include "drivers/ingenic-lcdc/lcdc.h"

namespace fb::ingenic {

struct Board {
    uintptr_t lcdc = 0, hdmi = 0; // mapped registers
    DmaBuffer dma;                // Lcdc::init
    uint32_t frames = 0;          // physical address of the memory for frames
    size_t frames_bytes = 0;
    uint32_t max_khz = 0;         // limit of the bus clock, 0 when it is not known
    uint32_t (*pixel_clock)(void* ctx, uint32_t khz) = nullptr; // Hz it became, 0 on failure
    void* ctx = nullptr;
};

struct Display {
    Board board;
    Lcdc lcdc;
    dw_hdmi::Regs hdmi;
    dw_hdmi::Id id;
    dw_hdmi::Ddc ddc;
    modes::EdidInfo edid;
    gpu::Vec<modes::ModeTiming> modes; // what the monitor and the hardware can do
    modes::ModeTiming mode;            // running
    uint32_t pitch = 0, pixel_hz = 0;
    uint32_t audio_rate = 0; // that a sound driver sends, 0: none
    bool sink = false;   // a monitor is there
    bool output = false; // the transmitter runs
    uint32_t hpd_polls = 0, retry_polls = 0, retry_wait = 0;
};

enum class PollEvent : uint8_t { kNone, kRestarted, kPlugged, kUnplugged, kNoOutput };

bool display_probe(Display& d, const Board& b); // stops what the boot loader left; false without the transmitter
bool display_mode_ok(const Display& d, const modes::ModeTiming& m);
const modes::ModeTiming& display_default_mode(const Display& d);
bool display_find_mode(const Display& d, uint32_t w, uint32_t h, modes::ModeTiming& out);
uint32_t display_pitch(uint32_t width);

// Shows the frame at offset 0. On failure the mode before runs again if there was one.
bool display_set_mode(Display& d, const modes::ModeTiming& m);
bool display_flip(Display& d, uint64_t off); // Lcdc::flip_pending until it is shown
PollEvent display_poll(Display& d);          // every kPollUs: stalls, hot plug, a lost PHY lock
void display_stop(Display& d);

uint32_t display_audio_rates(const Display& d); // as in EdidInfo::pcm_rates, 0 while no monitor takes sound
bool display_audio(Display& d, uint32_t rate);  // kept over mode changes and hot plug; 0: off

inline constexpr uint32_t kDisplayPollUs = 250000;

} // namespace fb::ingenic
