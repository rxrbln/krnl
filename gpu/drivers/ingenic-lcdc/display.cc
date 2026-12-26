// JZ4780 display pipe: LCD controller 0, pixel clock and the DesignWare HDMI transmitter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ingenic-lcdc/display.h"

#include "drivers/common/edid.h"

namespace fb::ingenic {
namespace {

// The byte registers of the transmitter are 32 bits apart (jz4780.dtsi: reg-io-width 4)
uint8_t hdmi_read(uintptr_t base, uint32_t reg) { return static_cast<uint8_t>(g_io.rd(base + reg * 4)); }
void hdmi_write(uintptr_t base, uint32_t reg, uint8_t v) { g_io.wr(base + reg * 4, v); }

// PHY values for 8 bits per channel: Linux drivers/gpu/drm/ingenic/ingenic-dw-hdmi.c:16-55
struct PhyRow {
    uint32_t khz;
    dw_hdmi::PhyValues v;
};
constexpr PhyRow kPhy[] = {
    {45250, {0x01e0, 0x0000, 0x091c, 0x800d, 0x0005, 0x01ad}},
    {54000, {0x0140, 0x0005, 0x091c, 0x800d, 0x0005, 0x01ad}},
    {58400, {0x0140, 0x0005, 0x091c, 0x800d, 0x0005, 0x01ad}},
    {74250, {0x0140, 0x0005, 0x06dc, 0x800d, 0x0005, 0x01ad}},
    {92500, {0x0140, 0x0005, 0x091c, 0x800d, 0x0005, 0x01ad}},
    {118800, {0x00a0, 0x000a, 0x091c, 0x800d, 0x0005, 0x01ad}},
    {216000, {0x00a0, 0x000a, 0x06dc, 0x800d, 0x0005, 0x01ad}},
};
constexpr uint32_t kMinKhz = 13500, kMaxKhz = 216000; // ingenic-dw-hdmi.c ingenic_dw_hdmi_mode_valid
constexpr uint32_t kPitchAlign = 128;                 // 32 pixels, the rows a PowerVR SGX renders
constexpr uint32_t kHpdPolls = 2, kRetryMax = 64;

const dw_hdmi::PhyValues& phy_values(uint32_t khz) {
    const PhyRow* p = kPhy;
    while (khz > p->khz && p->khz != kMaxKhz) ++p;
    return p->v;
}

uint32_t max_khz(const Display& d) { return d.board.max_khz && d.board.max_khz < kMaxKhz ? d.board.max_khz : kMaxKhz; }

void read_modes(Display& d) {
    d.modes.clear();
    d.edid.modes.clear();
    d.edid.raw.clear();
    d.edid.valid = false;
    gpu::Vec<uint8_t> raw;
    if (d.sink && edid_read_all(d.ddc.ad, raw) && modes::edid_parse(raw.data(), raw.size(), d.edid)) {
        for (size_t i = 0; i < d.edid.modes.size(); ++i)
            if (display_mode_ok(d, d.edid.modes[i]) && modes::mode_in_range(d.edid, d.edid.modes[i]))
                (void)d.modes.push(d.edid.modes[i]);
    }
    if (!d.modes.empty()) return;
    // No usable EDID: DMT modes up to 1024x768 as Linux drm_add_modes_noedid, the largest first
    constexpr uint16_t kFallback[][2] = {{1024, 768}, {800, 600}, {640, 480}};
    for (const auto& f : kFallback) {
        modes::ModeTiming m;
        if (modes::mode_dmt(f[0], f[1], 60, false, m) && display_mode_ok(d, m)) (void)d.modes.push(m);
    }
}

void output_on(Display& d) {
    d.output = d.sink && d.lcdc.running() &&
               dw_hdmi::enable(d.hdmi, d.id, d.mode, d.edid.valid && d.edid.hdmi, phy_values(d.mode.clock));
    if (d.sink && !d.output) dw_hdmi::disable(d.hdmi);
    if (d.audio_rate && display_audio_rates(d)) (void)dw_hdmi::audio_on(d.hdmi, d.audio_rate, d.mode.clock);
}

// The LCD controller first, then the transmitter; the pixel clock only while the controller stands still
bool run(Display& d, const modes::ModeTiming& m) {
    dw_hdmi::disable(d.hdmi);
    d.output = false;
    (void)d.lcdc.stop();
    const uint32_t hz = d.board.pixel_clock(d.board.ctx, m.clock);
    if (!hz) return false;
    d.mode = m;
    d.pixel_hz = hz;
    d.pitch = display_pitch(m.hdisplay);
    d.lcdc.start(m, d.board.frames, d.pitch);
    d.retry_polls = 0, d.retry_wait = 1;
    output_on(d);
    return true;
}

} // namespace

uint32_t display_pitch(uint32_t width) { return (width * 4 + kPitchAlign - 1) & ~(kPitchAlign - 1); }

bool display_mode_ok(const Display& d, const modes::ModeTiming& m) {
    return m.clock >= kMinKhz && m.clock <= max_khz(d) && Lcdc::mode_ok(m) && dw_hdmi::mode_ok(m) &&
           uint64_t{display_pitch(m.hdisplay)} * m.vdisplay <= d.board.frames_bytes;
}

bool display_probe(Display& d, const Board& b) {
    d.board = b;
    if (!b.hdmi || !b.pixel_clock || b.frames % kFrameAlign || !d.lcdc.init(b.lcdc, b.dma)) return false;
    d.hdmi = {b.hdmi, hdmi_read, hdmi_write};
    d.id = dw_hdmi::identify(d.hdmi);
    if (!d.id.transmitter() || (d.id.phy != dw_hdmi::kPhy3dTx && d.id.phy != dw_hdmi::kPhy3dTxHeac)) return false;
    dw_hdmi::disable(d.hdmi);
    (void)d.lcdc.stop();
    dw_hdmi::mute_interrupts(d.hdmi);
    dw_hdmi::hpd_init(d.hdmi);
    dw_hdmi::ddc_init(d.ddc, d.hdmi, "ingenic-lcdc");
    d.sink = dw_hdmi::hpd(d.hdmi);
    read_modes(d);
    return !d.modes.empty();
}

const modes::ModeTiming& display_default_mode(const Display& d) {
    size_t best = 0;
    if (!d.edid.valid) return d.modes[0];
    auto area = [](const modes::ModeTiming& m) { return uint32_t{m.hdisplay} * m.vdisplay; };
    for (size_t i = 0; i < d.modes.size(); ++i) {
        const modes::ModeTiming& m = d.modes[i];
        if (m.preferred) return m;
        const modes::ModeTiming& b = d.modes[best];
        if (area(m) > area(b) || (area(m) == area(b) && modes::mode_refresh(m) == 60 && modes::mode_refresh(b) != 60)) best = i;
    }
    return d.modes[best];
}

bool display_find_mode(const Display& d, uint32_t w, uint32_t h, modes::ModeTiming& out) {
    uint32_t best = ~0u;
    for (size_t i = 0; i < d.modes.size(); ++i) {
        const modes::ModeTiming& m = d.modes[i];
        if (m.hdisplay != w || m.vdisplay != h) continue;
        const uint32_t hz = modes::mode_refresh(m), off = m.preferred ? 0 : 1 + (hz > 60 ? hz - 60 : 60 - hz);
        if (off < best) best = off, out = m;
    }
    return best != ~0u || (modes::mode_pick(&d.edid, w, h, max_khz(d), out) && display_mode_ok(d, out));
}

bool display_set_mode(Display& d, const modes::ModeTiming& m) {
    if (!display_mode_ok(d, m)) return false;
    const modes::ModeTiming before = d.mode;
    if (run(d, m)) return true;
    if (before.clock) (void)run(d, before);
    return false;
}

bool display_flip(Display& d, uint64_t off) {
    const uint64_t bytes = uint64_t{d.pitch} * d.mode.vdisplay;
    if (!d.lcdc.running() || off % kFrameAlign || off > d.board.frames_bytes || bytes > d.board.frames_bytes - off) return false;
    d.lcdc.flip(d.board.frames + static_cast<uint32_t>(off));
    return true;
}

PollEvent display_poll(Display& d) {
    const bool restarted = d.lcdc.watchdog();
    if (dw_hdmi::hpd(d.hdmi) == d.sink) {
        d.hpd_polls = 0;
    } else if (++d.hpd_polls >= kHpdPolls) { // the same at two polls: contacts bounce, and monitors pulse the line
        d.hpd_polls = 0;
        d.sink = !d.sink;
        read_modes(d);
        d.retry_polls = 0, d.retry_wait = 1;
        if (d.sink) {
            output_on(d);
            return d.output ? PollEvent::kPlugged : PollEvent::kNoOutput;
        }
        dw_hdmi::disable(d.hdmi);
        d.output = false;
        return PollEvent::kUnplugged;
    }
    // Without a lock there is no picture: set the PHY up again, more and more rarely
    if (d.sink && d.lcdc.running() && !(d.output && dw_hdmi::phy_locked(d.hdmi)) && ++d.retry_polls >= d.retry_wait) {
        d.retry_polls = 0;
        d.retry_wait = d.retry_wait < kRetryMax ? d.retry_wait * 2 : kRetryMax;
        output_on(d);
        if (!d.output) return PollEvent::kNoOutput;
    }
    return restarted ? PollEvent::kRestarted : PollEvent::kNone;
}

uint32_t display_audio_rates(const Display& d) {
    return d.output && d.edid.valid && d.edid.hdmi && dw_hdmi::audio_input_i2s(d.hdmi) ? d.edid.pcm_rates : 0;
}

bool display_audio(Display& d, uint32_t rate) {
    const bool on = rate && display_audio_rates(d) && dw_hdmi::audio_on(d.hdmi, rate, d.mode.clock);
    if (!on) dw_hdmi::audio_off(d.hdmi);
    d.audio_rate = on ? rate : 0;
    return on || !rate;
}

void display_stop(Display& d) {
    dw_hdmi::disable(d.hdmi);
    d.output = false;
    (void)d.lcdc.stop();
}

} // namespace fb::ingenic
