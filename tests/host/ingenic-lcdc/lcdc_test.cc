// Host test of the JZ4780 display driver and the CI20 pixel clock against a register model
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ingenic-lcdc/display.h"
#include "gpu/drivers/nvidia-tegra/test/host_alloc.h"
#include "hal/mips/ci20/pixel_clock.h"
#include "jz4780_model.h"
#include "tests/host/edid_build.h"

#include <memory>

namespace {
std::unique_ptr<model::Model> g_m;
} // namespace

namespace i2c {
uint64_t now_us() { return g_m->us; }
void udelay(uint32_t us) { g_m->advance(us); }
} // namespace i2c

namespace {

using namespace fb;
using namespace fb::ingenic;

int g_fail = 0, g_checks = 0;

void expect(const char* what, uint64_t got, uint64_t want) {
    ++g_checks;
    if (got == want) return;
    ++g_fail;
    std::printf("FAIL %s: got 0x%llx, want 0x%llx\n", what, static_cast<unsigned long long>(got), static_cast<unsigned long long>(want));
}
void expect(const char* what, PollEvent got, PollEvent want) { expect(what, static_cast<uint64_t>(got), static_cast<uint64_t>(want)); }

void expect_clean(const char* where) {
    ++g_checks;
    if (g_m->violations.empty()) return;
    ++g_fail;
    for (const std::string& v : g_m->violations) std::printf("FAIL %s: %s\n", where, v.c_str());
    g_m->violations.clear();
}

modes::ModeTiming timing(uint32_t clock, uint16_t hd, uint16_t hss, uint16_t hse, uint16_t ht, uint16_t vd, uint16_t vss,
                         uint16_t vse, uint16_t vt, bool positive) {
    modes::ModeTiming m;
    m.clock = clock;
    m.hdisplay = hd, m.hsync_start = hss, m.hsync_end = hse, m.htotal = ht;
    m.vdisplay = vd, m.vsync_start = vss, m.vsync_end = vse, m.vtotal = vt;
    m.flags = positive ? modes::kModePHSync | modes::kModePVSync : modes::kModeNHSync | modes::kModeNVSync;
    return m;
}

const modes::ModeTiming k1080p = timing(148500, 1920, 2008, 2052, 2200, 1080, 1084, 1089, 1125, true);
const modes::ModeTiming k720p = timing(74250, 1280, 1390, 1430, 1650, 720, 725, 730, 750, true);
const modes::ModeTiming k480p = timing(27000, 720, 736, 798, 858, 480, 489, 495, 525, false);

struct ModelIo {
    static uint32_t read(uint32_t a) { return g_m->read(a); }
    static void write(uint32_t a, uint32_t v) { g_m->write(a, v); }
    static void delay_us(uint32_t us) { g_m->advance(us); }
};

uint32_t hal_pixel_clock(void*, uint32_t khz) {
    ModelIo io;
    uint32_t hz = 0;
    return ci20::set_pixel_clock(io, khz, hz) ? 0 : hz;
}

Board board() {
    Board b;
    b.lcdc = model::kLcdc, b.hdmi = model::kHdmi;
    b.dma = {g_m->dma.data(), model::kDmaBus};
    b.frames = model::kFrames, b.frames_bytes = 32u << 20;
    b.pixel_clock = hal_pixel_clock;
    return b;
}

void cold(std::vector<uint8_t> edid) {
    g_m = std::make_unique<model::Model>();
    g_m->edid = std::move(edid);
    g_io = {[](uintptr_t a) { return g_m->read(static_cast<uint32_t>(a)); },
            [](uintptr_t a, uint32_t v) { g_m->write(static_cast<uint32_t>(a), v); }};
}

std::unique_ptr<Display> bring_up(std::vector<uint8_t> edid) {
    cold(std::move(edid));
    auto d = std::make_unique<Display>();
    expect("probe", display_probe(*d, board()), 1);
    expect("mode set", display_set_mode(*d, display_default_mode(*d)), 1);
    return d;
}

uint32_t lcdc(uint32_t reg) { return g_m->lcdc[reg]; }
uint32_t hreg(uint32_t reg) { return g_m->hdmi[reg]; }
uint32_t hreg16(uint32_t reg) { return hreg(reg) | hreg(reg + 1) << 8; }
uint32_t coef(uint32_t reg) { return hreg(reg) << 8 | hreg(reg + 1); }
uint32_t desc(uint32_t fg, uint32_t word) { return g_m->dma[fg * 8 + word]; }

PollEvent poll(Display& d) {
    g_m->advance(kDisplayPollUs);
    return display_poll(d);
}

void test_pixel_clock() {
    struct Exact {
        uint32_t khz, m, div;
    };
    static const Exact exact[] = {{25200, 84, 40}, {27000, 99, 44}, {40000, 100, 30}, {54000, 99, 22},
                                  {65000, 65, 12}, {74250, 99, 16}, {108000, 99, 11}, {148500, 99, 8}};
    for (const Exact& e : exact) {
        ci20::PixelPll p;
        expect("PLL found", ci20::pixel_pll(e.khz, p), 1);
        expect("PLL Hz", p.hz(), e.khz * 1000);
        expect("PLL multiplier", p.m, e.m);
        expect("PLL reference 12 MHz", p.n, 4);
        expect("PLL divider", p.div, e.div);
    }
    double worst = 0, ntsc = 0;
    for (uint32_t khz = 13500; khz <= 216000; ++khz) {
        ci20::PixelPll p;
        const bool ok = ci20::pixel_pll(khz, p);
        const double off = ok ? (p.hz() > khz * 1000 ? p.hz() - khz * 1000 : khz * 1000 - p.hz()) / (khz * 1000.0) : 1;
        if (off > worst) worst = off;
        if ((khz == 25175 || khz == 74176 || khz == 148352) && off > ntsc) ntsc = off;
    }
    std::printf("pixel clock: worst %.3f %% off from 13.5 to 216 MHz, %.3f %% for the 1000/1001 rates\n", worst * 100, ntsc * 100);
    expect("every clock within 0.5 %", worst <= 0.005, 1);
    expect("1000/1001 rates within 0.15 %", ntsc <= 0.0015, 1);
    ci20::PixelPll p;
    expect("0 kHz refused", ci20::pixel_pll(0, p), 0);
    expect("too fast refused", ci20::pixel_pll(1300000, p), 0);
    expect("no overflow", ci20::pixel_pll(~0u, p), 0);

    cold({});
    ModelIo io;
    uint32_t hz = 0;
    expect("clock set", static_cast<uint32_t>(ci20::set_pixel_clock(io, 74250, hz)), 0);
    expect("clock of the model", g_m->pixel_hz(), 74250000);
    g_m->lcdc[0x30] = 8;
    expect("refused under a running controller", ci20::set_pixel_clock(io, 27000, hz) == abi::kErrBusy, 1);
    expect("clock untouched", g_m->pixel_hz(), 74250000);
    g_m->lcdc[0x30] = 0;
    g_m->vpll_fail = 1;
    expect("no lock reported", ci20::set_pixel_clock(io, 27000, hz) == abi::kErrIo, 1);
    expect("clock stopped", g_m->pixel_hz(), 0);
    expect_clean("pixel clock");
}

void test_bring_up() {
    auto d = bring_up(edid_build::make_edid(k1080p, k720p, true));
    expect("EDID bytes", d->edid.raw.size(), 256);
    expect("DDC reads", g_m->ddc_reads, 256);
    expect("HDMI sink", d->edid.hdmi, 1);
    expect("mode", d->mode.hdisplay << 16 | d->mode.vdisplay, 1920u << 16 | 1080);
    expect("pixel clock", g_m->pixel_hz(), 148500000);
    expect("output", d->output, 1);
    expect("CFG", lcdc(0x00), 1u << 28 | 1u << 25 | 0xfu << 20 | 1u << 6);
    expect("CTRL", lcdc(0x30), 4u << 28 | 1u << 26 | 1u << 3 | 5);
    expect("VSYNC", lcdc(0x04), 5);
    expect("HSYNC", lcdc(0x08), 44);
    expect("VAT", lcdc(0x0c), 2200u << 16 | 1125);
    expect("DAH", lcdc(0x10), 192u << 16 | 2112);
    expect("DAV", lcdc(0x14), 41u << 16 | 1121);
    expect("OSDC", lcdc(0x100), 0x0d);
    expect("OSDCTRL kept", lcdc(0x104), 5);
    expect("SIZE0", lcdc(0x128), 1080u << 16 | 1920);
    expect("DA0", lcdc(0x40), model::kDmaBus);
    expect("DA1", lcdc(0x50), model::kDmaBus + 32);
    const uint32_t want[] = {model::kDmaBus, model::kFrames, 0xf0, 1u << 30 | 1u << 26 | 1920 * 1080, 0, 0, 5u << 27 | 1u << 24,
                             0xffu << 24 | 1079u << 12 | 1919};
    for (uint32_t i = 0; i < 8; ++i) expect("descriptor 0", desc(0, i), want[i]);
    expect("descriptor 1 off", desc(1, 3), 0);
    expect("frame composer flags", hreg(0x1000), 0x78);
    expect("H active", hreg16(0x1001), 1920);
    expect("H blank", hreg16(0x1003), 280);
    expect("V active", hreg16(0x1005), 1080);
    expect("V blank", hreg(0x1007), 45);
    expect("H delay", hreg16(0x1008), 88);
    expect("H width", hreg16(0x100a), 44);
    expect("V delay", hreg(0x100c), 4);
    expect("V width", hreg(0x100d), 5);
    expect("AVI 1", hreg(0x1019), 0x60);
    expect("AVI 2 16:9", hreg(0x101a), 0x28);
    expect("AVI 3 limited range", hreg(0x101b), 0x04);
    expect("AVI VIC", hreg(0x101c), 16);
    expect("clocks on: pixel, TMDS, converter", hreg(0x4001), 0x6c);
    expect("color converter in the path", hreg(0x4004), 1);
    expect("coefficient A1", coef(0x4102), 0x1b7c);
    expect("coefficient A2", coef(0x4104), 0);
    expect("coefficient B4", coef(0x4110), 0x20);
    expect("coefficient C3", coef(0x4116), 0x1b7c);
    expect("PHY set up twice", g_m->phy_resets, 2);
    expect("PHY CPCE", g_m->phy[0x06], 0x00a0);
    expect("PHY GMP", g_m->phy[0x15], 0x000a);
    expect("PHY current", g_m->phy[0x10], 0x06dc);
    expect("PHY symbol", g_m->phy[0x09], 0x800d);
    expect("PHY VLEV", g_m->phy[0x0e], 0x01ad);
    expect("packetizer", hreg(0x0804), 0x47);
    expect("quiet monitor and picture", poll(*d), PollEvent::kNone);

    modes::ModeTiming m;
    expect("720p listed", display_find_mode(*d, 1280, 720, m), 1);
    expect("720p set", display_set_mode(*d, m), 1);
    expect("720p pixel clock", g_m->pixel_hz(), 74250000);
    expect("720p PHY current", g_m->phy[0x10], 0x06dc);
    expect("720p VIC", hreg(0x101c), 4);
    expect("480p set", display_set_mode(*d, k480p), 1);
    expect("480p pixel clock", g_m->pixel_hz(), 27000000);
    expect("480p sync polarity", lcdc(0x00) & 0x900, 0x900);
    expect("480p pitch", d->pitch, 736 * 4);
    expect("480p row gap", desc(0, 4) << 16 | desc(0, 5), 16u << 16 | 720);
    expect("480p PHY", g_m->phy[0x06], 0x01e0);
    expect("more lines than the controller has", display_set_mode(*d, timing(148500, 1920, 2008, 2052, 2200, 2160, 2168, 2178, 2250, true)), 0);
    expect("594 MHz refused", display_set_mode(*d, timing(594000, 1920, 2008, 2052, 2200, 1080, 1084, 1089, 1125, true)), 0);
    display_stop(*d);
    expect("stopped", g_m->scanning, 0);
    expect("PHY off", hreg(0x3000) & 0x18, 0x10);
    expect_clean("bring-up");
}

void test_flip() {
    auto d = bring_up(edid_build::make_edid(k1080p, k720p, true));
    const uint32_t frame = 2048 * 4096;
    uint32_t at = 0, early = 0, late = 0;
    // Every phase of the frame, among them the moment of its end
    for (uint32_t i = 0; i < 400; ++i) {
        g_m->advance(i * 131 % 16700);
        const uint32_t old = model::kFrames + at;
        at = at ? 0 : frame;
        expect("flip taken", display_flip(*d, at), 1);
        uint32_t t = 0;
        while (d->lcdc.flip_pending() && t < 100000) g_m->advance(97), t += 97;
        if (g_m->shown.addr == old) ++early;
        if (t > 2 * 16667 + 200) ++late;
    }
    expect("flips reported while the old frame is read", early, 0);
    expect("flips later than two frames", late, 0);
    expect("flip and wait", display_flip(*d, 0) && d->lcdc.flip_wait(), 1);
    expect("offset beyond the memory", display_flip(*d, (32u << 20) - 4096), 0);
    expect("offset not aligned", display_flip(*d, 128), 0);
    expect_clean("flip");
}

void test_cursor() {
    auto d = bring_up(edid_build::make_edid(k1080p, k720p, true));
    std::vector<uint32_t> image(64 * 64, 0);
    image[0] = 0xffffffff, image[1] = 0x80ff0040, image[63 * 64 + 63] = 0xff0000ff;
    expect("image", d->lcdc.cursor_image(image.data(), 2, 3), 1);
    expect("no cursor before it is shown", lcdc(0x100) & 0x10, 0);
    const uint32_t* buf = g_m->dma.data() + 1024;
    d->lcdc.cursor_move(100, 200, true);
    g_m->advance(40000);
    expect("shown", g_m->shown.cursor, 1);
    expect("position less the hot spot", g_m->shown.cx << 16 | g_m->shown.cy, 98u << 16 | 197);
    expect("opaque pixel", buf[0], 0xffffffff);
    expect("premultiplied pixel", buf[1], 0x80800020);
    expect("cursor buffer", desc(1, 1), model::kDmaBus + 4096);
    d->lcdc.cursor_move(0, 0, true);
    expect("window stays at the left top", desc(1, 6) & 0xffffff, 0);
    expect("image moved out", buf[0], 0);
    expect("last pixel moved", buf[60 * 64 + 61], 0xff0000ff);
    d->lcdc.cursor_move(1919, 1079, true);
    g_m->advance(40000);
    expect("window stays at the right bottom", g_m->shown.cx << 16 | g_m->shown.cy, 1856u << 16 | 1016);
    expect("image moved to the corner", buf[60 * 64 + 61], 0xffffffff);
    d->lcdc.cursor_move(500, 500, false);
    uint32_t left = 0;
    for (uint32_t i = 0; i < 4096; ++i) left |= buf[i];
    expect("hidden is transparent", left, 0);
    d->lcdc.cursor_move(500, 500, true);
    expect("cursor through a mode set", display_set_mode(*d, k720p), 1);
    g_m->advance(40000);
    expect("shown after a mode set", g_m->shown.cursor, 1);
    expect("place after a mode set", g_m->shown.cx << 16 | g_m->shown.cy, 498u << 16 | 497);
    expect_clean("cursor");
}

void test_stall() {
    auto d = bring_up(edid_build::make_edid(k1080p, k720p, true));
    for (int i = 0; i < 8; ++i) (void)poll(*d);
    expect("no restart of a running controller", d->lcdc.restarts(), 0);
    g_m->stalled = true;
    g_m->lcdc[0x34] = 0x0c;
    expect("flip in the stall", display_flip(*d, 1u << 23), 1);
    expect("still pending", d->lcdc.flip_pending(), 1);
    expect("one silent period is let pass", poll(*d), PollEvent::kNone);
    expect("restarted", poll(*d), PollEvent::kRestarted);
    expect("flip done by the restart", d->lcdc.flip_pending(), 0);
    const uint32_t frames = g_m->frames;
    g_m->advance(100000);
    expect("frames go on", g_m->frames > frames + 4, 1);
    expect("new frame shown", g_m->shown.addr, model::kFrames + (1u << 23));
    for (int i = 0; i < 4; ++i) (void)poll(*d);
    expect("one restart", d->lcdc.restarts(), 1);
    // A stalled controller never ends its frame: the regular stop gives way to the quick one
    g_m->stalled = true;
    const uint64_t t = g_m->us;
    expect("mode set out of a stall", display_set_mode(*d, k720p), 1);
    expect("bounded", g_m->us - t < 300000, 1);
    // A gpu-srv that finds the controller running takes it over
    auto again = std::make_unique<Display>();
    expect("second probe", display_probe(*again, board()) && display_set_mode(*again, k1080p), 1);
    expect_clean("stall");
}

void test_failures() {
    auto d = bring_up(edid_build::make_edid(k1080p, k720p, true));
    g_m->vpll_fail = 1;
    expect("mode set fails without a PLL lock", display_set_mode(*d, k720p), 0);
    expect("the mode before is back", d->mode.hdisplay, 1920);
    expect("and runs", g_m->scanning && g_m->pixel_hz() == 148500000 && d->output, 1);
    expect_clean("PLL failure");

    g_m->phy_dead = true;
    expect("lost PHY lock noticed", poll(*d), PollEvent::kNoOutput);
    const uint32_t starts = g_m->phy_starts;
    for (int i = 0; i < 100; ++i) (void)poll(*d);
    expect("retried, but rarely", g_m->phy_starts > starts && g_m->phy_starts < starts + 20, 1);
    g_m->phy_dead = false;
    for (int i = 0; i < 70; ++i) (void)poll(*d);
    expect("output back", d->output, 1);
    expect_clean("PHY failure");
}

void test_hotplug() {
    cold({});
    g_m->plugged = false;
    auto d = std::make_unique<Display>();
    expect("probe without a monitor", display_probe(*d, board()), 1);
    expect("fallback mode set", display_set_mode(*d, display_default_mode(*d)), 1);
    expect("fallback size", d->mode.hdisplay << 16 | d->mode.vdisplay, 1024u << 16 | 768);
    expect("no output", d->output, 0);
    expect("no PHY", g_m->phy_starts, 0);

    // Four blocks: the last two are behind the segment pointer
    std::vector<uint8_t> e = edid_build::make_edid(k1080p, k720p, true);
    const std::vector<uint8_t> ext(e.begin() + 128, e.end());
    e.insert(e.end(), ext.begin(), ext.end());
    e.insert(e.end(), ext.begin(), ext.end());
    e[126] = 3;
    edid_build::checksum(e.data());
    g_m->edid = e;
    g_m->plugged = true;
    expect("one poll may be a bounce", poll(*d), PollEvent::kNone);
    expect("plugged", poll(*d), PollEvent::kPlugged);
    expect("EDID through the segment pointer", d->edid.raw.size(), 512);
    expect("EDID content", !std::memcmp(d->edid.raw.data(), e.data(), e.size()), 1);
    expect("extended reads", g_m->ddc_ext_reads, 256);
    expect("mode kept", d->mode.hdisplay, 1024);
    expect("1024x768 is no CEA format: full range", hreg(0x101b), 0x08);
    expect("converter bypassed", hreg(0x4004), 0);
    expect("unchanged gain", coef(0x4102), 0x2000);

    g_m->plugged = false;
    (void)poll(*d);
    expect("unplugged", poll(*d), PollEvent::kUnplugged);
    expect("PHY off", hreg(0x3000) & 0x18, 0x10);
    expect("frames go on", g_m->scanning, 1);

    // A DVI monitor: no infoframes, full range even for a CEA timing
    g_m->edid = edid_build::make_edid(k720p, k720p, false);
    g_m->plugged = true;
    (void)poll(*d), (void)poll(*d);
    expect("DVI monitor", d->output && !d->edid.hdmi, 1);
    expect("720p for DVI", display_set_mode(*d, display_default_mode(*d)), 1);
    expect("DVI framing", hreg(0x1000) & 0x08, 0);
    expect("DVI full range", hreg(0x4004), 0);

    // A monitor without a readable EDID gets the fallback modes and no HDMI framing
    g_m->plugged = false;
    (void)poll(*d), (void)poll(*d);
    g_m->plugged = true, g_m->eeprom = false;
    (void)poll(*d), (void)poll(*d);
    expect("output without EDID", d->output && !d->edid.valid, 1);
    expect("fallback modes", d->modes.size(), 3);
    expect_clean("hot plug");

    g_m->hdmi[2] = 0;
    auto none = std::make_unique<Display>();
    expect("another device is refused", display_probe(*none, board()), 0);
}

// PCM up to 96 kHz with 16 bits, then AC-3 that must not count
const std::vector<uint8_t> kAudio = {0x09, 0x1f, 0x01, 0x15, 0x67, 0x51};

void expect_audio(uint32_t n, uint32_t rate_code, uint32_t original) {
    expect("audio clock on", hreg(0x4001) & 0x08, 0);
    expect("N", g_m->audio_n(), n);
    expect("channel status: rate", hreg(0x106e), rate_code);
    expect("channel status: original rate, 16 bits", hreg(0x106f), original << 4 | 2);
    expect("infoframe: two channels, front", hreg(0x1025) << 24 | hreg(0x1026) << 16 | hreg(0x1027) << 8 | hreg(0x1028), 0x10000000);
    expect("two channels of samples", hreg(0x1063) << 8 | hreg(0x1065), 0xee);
    expect("clock regeneration and infoframe sent", hreg(0x10b7) & 3, 3);
}

void test_audio() {
    auto d = bring_up(edid_build::make_edid(k1080p, k720p, true, kAudio));
    expect("rates of the monitor", display_audio_rates(*d), 0x1f);
    expect("silent at first", hreg(0x4001) & 0x08, 0x08);
    expect("48 kHz", display_audio(*d, 48000), 1);
    expect_audio(6144, 2, 0xd);
    expect("44.1 kHz", display_audio(*d, 44100), 1);
    expect_audio(6272, 0, 0xf);
    expect("32 kHz", display_audio(*d, 32000), 1);
    expect_audio(4096, 3, 0xc);
    expect("96 kHz", display_audio(*d, 96000), 1);
    expect_audio(12288, 0xa, 0x5);
    expect("another rate", display_audio(*d, 22050), 0);
    expect("ends the one before", d->audio_rate == 0 && (hreg(0x4001) & 0x08), 1);
    expect("88.2 kHz", display_audio(*d, 88200), 1);
    expect_audio(12544, 8, 0x7);

    // A mode set starts the transmitter anew: sound goes on with the N of the new clock
    expect("48 kHz again", display_audio(*d, 48000), 1);
    const uint32_t starts = g_m->audio_starts;
    expect("148.352 MHz", display_set_mode(*d, timing(148352, 1920, 2008, 2052, 2200, 1080, 1084, 1089, 1125, true)), 1);
    expect_audio(5824, 2, 0xd);
    expect("started again", g_m->audio_starts > starts, 1);
    expect("25.175 MHz", display_set_mode(*d, timing(25175, 640, 656, 752, 800, 480, 490, 492, 525, false)), 1);
    expect_audio(6864, 2, 0xd);

    g_m->plugged = false;
    (void)poll(*d), (void)poll(*d);
    expect("no monitor, no rates", display_audio_rates(*d), 0);
    expect("and none can be set", display_audio(*d, 48000), 0);
    g_m->plugged = true;
    (void)poll(*d), (void)poll(*d);
    expect("rates back", display_audio_rates(*d), 0x1f);
    expect("off", display_audio(*d, 0) && (hreg(0x4001) & 0x08), 1);

    g_m->plugged = false;
    (void)poll(*d), (void)poll(*d);
    g_m->edid = edid_build::make_edid(k720p, k720p, true);
    g_m->plugged = true;
    (void)poll(*d), (void)poll(*d);
    expect("HDMI monitor without sound", d->output && d->edid.hdmi && display_audio_rates(*d) == 0, 1);
    expect_clean("audio");
}

} // namespace

int main() {
    test_pixel_clock();
    test_bring_up();
    test_flip();
    test_cursor();
    test_stall();
    test_failures();
    test_hotplug();
    test_audio();
    std::printf("%s: %d checks, %d failed\n", g_fail ? "FAILED" : "ingenic-lcdc OK", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
