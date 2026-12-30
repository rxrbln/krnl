// vrtl: the VGA's modes: registers, palettes and fonts as a BIOS sets them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vga.h"

#include "libc/string.h"

asm(".section .rodata\n"
    "vrtl_font8: .incbin \"assets/font8x8.psf\"\n"
    "vrtl_font16: .incbin \"assets/font8x16.psf\"\n"
    ".text\n");
extern const uint8_t vrtl_font8[] asm("vrtl_font8"), vrtl_font16[] asm("vrtl_font16");

namespace vrtl {

using namespace hw;

constexpr uint32_t kPsfHeader = 4;
const uint8_t* const g_font8 = vrtl_font8 + kPsfHeader;
const uint8_t* const g_font16 = vrtl_font16 + kPsfHeader;

namespace {

enum class Dac : uint8_t { kEga, kCga, kMono, k256 };
constexpr uint8_t kEga[16] = {0, 1, 2, 3, 4, 5, 0x14, 7, 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F}, kPlain[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
constexpr uint8_t kRgbi[16] = {0, 1, 2, 3, 4, 5, 6, 7, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17}, kCga4[16] = {0, 0x13, 0x15, 0x17, 2, 4, 6, 7, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17};
constexpr uint8_t kCga2[16] = {0, 0x17, 0x17, 0x17, 0x17, 0x17, 0x17, 0x17, 0x17, 0x17, 0x17, 0x17, 0x17, 0x17, 0x17, 0x17}, kWhite[16] = {0, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F};
constexpr uint8_t kMonoText[16] = {0, 8, 8, 8, 8, 8, 8, 8, 0x10, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18}, kMonoPlanes[16] = {0, 8, 0, 0, 0x18, 0x18, 0, 0, 0, 8, 0, 0, 0, 0x18, 0, 0};
constexpr uint8_t kWide[6] = {0x5F, 0x4F, 0x50, 0x82, 0x54, 0x80}, kWideText[6] = {0x5F, 0x4F, 0x50, 0x82, 0x55, 0x81}, kHalf[6] = {0x2D, 0x27, 0x28, 0x90, 0x2B, 0x80}, kHalfText[6] = {0x2D, 0x27, 0x28, 0x90, 0x2B, 0xA0};

// The register values of the IBM VGA's BIOS; those of the lines are in set_vertical().
struct Mode {
    uint8_t number, misc, seq[kVgaSeqRegs];
    const uint8_t* horizontal;
    uint16_t lines;
    uint8_t scans; // per row; with kVgaCrtcDoubleScan each twice
    uint8_t offset, underline, mode;
    uint8_t gc[3]; // mode, misc, care
    const uint8_t* colors;
    uint8_t attr_mode, planes;
    Dac dac;
};
constexpr uint8_t kTwice = kVgaCrtcDoubleScan;
constexpr Mode kModes[] = {
    {0x01, 0x67, {3, 8, 3, 0, 2}, kHalfText, 400, 16, 0x14, 0x1F, 0xA3, {0x10, 0x0E, 0}, kEga, 0x0C, 0x0F, Dac::kEga},
    {0x03, 0x67, {3, 0, 3, 0, 2}, kWideText, 400, 16, 0x28, 0x1F, 0xA3, {0x10, 0x0E, 0}, kEga, 0x0C, 0x0F, Dac::kEga},
    {0x04, 0x63, {3, 9, 3, 0, 2}, kHalf, 400, 2 | kTwice, 0x14, 0, 0xA2, {0x30, 0x0F, 0}, kCga4, 1, 3, Dac::kCga},
    {0x06, 0x63, {3, 1, 1, 0, 6}, kWide, 400, 2 | kTwice, 0x28, 0, 0xC2, {0, 0x0D, 0}, kCga2, 1, 1, Dac::kCga},
    {0x07, 0x66, {3, 0, 3, 0, 2}, kWideText, 400, 16, 0x28, 0x0F, 0xA3, {0x10, 0x0A, 0}, kMonoText, 0x0E, 0x0F, Dac::kMono},
    {0x0D, 0x63, {3, 9, 0x0F, 0, 6}, kHalf, 400, 1 | kTwice, 0x14, 0, 0xE3, {0, 5, 0x0F}, kRgbi, 1, 0x0F, Dac::kCga},
    {0x0E, 0x63, {3, 1, 0x0F, 0, 6}, kWide, 400, 1 | kTwice, 0x28, 0, 0xE3, {0, 5, 0x0F}, kRgbi, 1, 0x0F, Dac::kCga},
    {0x0F, 0xA2, {3, 1, 0x0F, 0, 6}, kWide, 350, 1, 0x28, 0x0F, 0xE3, {0, 5, 5}, kMonoPlanes, 0x0B, 5, Dac::kMono},
    {0x10, 0xA3, {3, 1, 0x0F, 0, 6}, kWide, 350, 1, 0x28, 0x0F, 0xE3, {0, 5, 0x0F}, kEga, 1, 0x0F, Dac::kEga},
    {0x11, 0xE3, {3, 1, 0x0F, 0, 6}, kWide, 480, 1, 0x28, 0, 0xC3, {0, 5, 1}, kWhite, 1, 0x0F, Dac::kEga},
    {0x12, 0xE3, {3, 1, 0x0F, 0, 6}, kWide, 480, 1, 0x28, 0, 0xE3, {0, 5, 0x0F}, kEga, 1, 0x0F, Dac::kEga},
    {0x13, 0x63, {3, 1, 0x0F, 0, 0x0E}, kWide, 400, 2, 0x28, 0x40, 0xA3, {0x40, 5, 0x0F}, kPlain, 0x41, 0x0F, Dac::k256},
};

constexpr uint8_t kGrays[16] = {0, 5, 8, 11, 14, 17, 20, 24, 28, 32, 36, 40, 45, 50, 56, 63};
// Five steps for each of three saturations at three intensities
constexpr uint8_t kSteps[9][5] = {{0, 16, 31, 47, 63}, {31, 39, 47, 55, 63}, {45, 49, 54, 58, 63}, {0, 7, 14, 21, 28}, {14, 17, 21, 24, 28}, {20, 22, 24, 26, 28}, {0, 4, 8, 12, 16}, {8, 10, 12, 14, 16}, {11, 12, 13, 15, 16}};

void set_palette(uint8_t (&dac)[256][3], Dac kind) {
    memset(dac, 0, sizeof(dac));
    if (kind == Dac::kMono) {
        for (uint32_t i = 0; i < 64; ++i) memset(dac[i], (i & 0x18u) == 0x18u ? 63 : i & 8u ? 42 : 0, 3);
        return;
    }
    // Bits rgbRGB of the EGA, a third and two thirds of the intensity; of the CGA modes bit 4 brightens all
    const bool cga = kind == Dac::kCga;
    for (uint32_t i = 0; i < 64; ++i) {
        const uint32_t dim = cga ? (i & 0x10u ? 7u : 0u) : i >> 3;
        for (uint32_t c = 0; c < 3; ++c) dac[i][c] = static_cast<uint8_t>((i >> (2u - c) & 1u) * 42u + (dim >> (2u - c) & 1u) * 21u);
        if (cga && (i & 0x17u) == 6u) dac[i][1] = 21; // brown
    }
    if (kind != Dac::k256) return;
    for (uint32_t i = 0; i < 16; ++i)
        for (uint32_t c = 0; c < 3; ++c) {
            dac[i][c] = static_cast<uint8_t>((i >> (2u - c) & 1u) * 42u + (i >> 3) * 21u);
            dac[16 + i][c] = kGrays[i];
        }
    dac[6][1] = 21;
    uint32_t at = 32;
    for (const auto& s : kSteps) // blue, magenta, red, yellow, green, cyan and back
        for (uint32_t hue = 0; hue < 24; ++hue, ++at) {
            const uint32_t step = hue & 3u;
            const uint8_t lo = s[0], hi = s[4], up = s[step], down = s[4 - step];
            const uint8_t rgb[6][3] = {{up, lo, hi}, {hi, lo, down}, {hi, up, lo}, {down, hi, lo}, {lo, hi, up}, {lo, down, hi}};
            memcpy(dac[at], rgb[hue >> 2], 3);
        }
    memset(dac[at], 0, (256 - at) * 3u);
}

} // namespace

Vga::Vga() : _cells(kPlane) { set_mode(3); }

// Of the monitor's timings for 350, 400 and 480 lines; others get a retrace in the same proportion.
void Vga::set_vertical(uint32_t lines) {
    struct Timing { uint32_t shown, total, retrace, retrace_end, blank, blank_end; };
    constexpr Timing kTimings[] = {{350, 0x1BF, 0x183, 0x85, 0x163, 0xBA}, {400, 0x1BF, 0x19C, 0x8E, 0x196, 0xB9}, {480, 0x20B, 0x1EA, 0x8C, 0x1E7, 0x04}};
    Timing t{lines, lines + lines / 20u, lines + 4u, 0x80u | ((lines + 8u) & 15u), lines + 2u, (lines + lines / 20u) & 0xFFu};
    for (const Timing& k : kTimings)
        if (k.shown == lines) t = k;
    const uint32_t last = lines - 1u;
    auto low = [this](uint32_t reg, uint32_t v) { _crtc[reg] = static_cast<uint8_t>(v); };
    low(kVgaCrtcLineTotal, t.total), low(kVgaCrtcLines, last), low(kVgaCrtcRetrace, t.retrace), low(kVgaCrtcRetraceEnd, t.retrace_end), low(kVgaCrtcBlank, t.blank), low(kVgaCrtcBlankEnd, t.blank_end);
    low(kVgaCrtcOverflow, (t.total >> 8 & 1u) | (last >> 8 & 1u) << 1 | (t.retrace >> 8 & 1u) << 2 | (t.blank >> 8 & 1u) << 3 | 0x10u | (t.total >> 9 & 1u) << 5 | (last >> 9 & 1u) << 6 | (t.retrace >> 9 & 1u) << 7);
    low(kVgaCrtcMaxScan, 0x40u | (t.blank >> 9 & 1u) << 5 | (_crtc[kVgaCrtcMaxScan] & 0x9Fu));
    low(kVgaCrtcCompare, 0xFF); // no split
    _misc = static_cast<uint8_t>((_misc & 0x3Fu) | (lines == 350 ? 0x80u : lines == 480 ? 0xC0u : 0x40u)); // the polarity of the syncs tells the monitor
}

void Vga::set_scans(uint32_t height, bool doubled) { _crtc[kVgaCrtcMaxScan] = static_cast<uint8_t>((_crtc[kVgaCrtcMaxScan] & 0x60u) | (height - 1u) | (doubled ? kVgaCrtcDoubleScan : 0)); }

void Vga::set_font(uint32_t height) {
    const uint8_t* const glyphs = height == 8 ? g_font8 : g_font16 + (height == 14 ? kFont14Skip : 0);
    const uint32_t stride = height == 8 ? 8 : 16;
    for (uint32_t c = 0; c < 256; ++c)
        for (uint32_t y = 0; y < kGlyph; ++y) set_glyph(0, c, y, y < height ? glyphs[c * stride + y] : 0);
}

bool Vga::set_mode(uint8_t mode, uint32_t text_lines) {
    const Mode* m = nullptr;
    const uint8_t number = mode == 0 || mode == 2 || mode == 5 ? static_cast<uint8_t>(mode == 5 ? 4 : mode + 1) : mode; // these are the same on a color monitor
    for (const Mode& k : kModes)
        if (k.number == number) m = &k;
    if (!m) return false;
    _vbe.leave();
    _bank = _start_high = 0;
    if (_cells.size() != kPlane) _cells.assign(kPlane, 0);
    _misc = m->misc;
    memcpy(_seq, m->seq, sizeof(_seq)), memset(_crtc, 0, sizeof(_crtc)), memcpy(_crtc, m->horizontal, 6);
    set_scans(m->scans & 0x1Fu, m->scans & kTwice);
    set_vertical(m->lines);
    _crtc[kVgaCrtcOffset] = m->offset, _crtc[kVgaCrtcUnderline] = m->underline, _crtc[kVgaCrtcMode] = m->mode;
    memset(_gc, 0, sizeof(_gc)), memcpy(_gc + kVgaGcMode, m->gc, sizeof(m->gc)), _gc[kVgaGcMask] = 0xFF;
    memcpy(_attr, m->colors, 16);
    _attr[kVgaAttrMode] = m->attr_mode, _attr[kVgaAttrBorder] = 0, _attr[kVgaAttrPlanes] = m->planes, _attr[kVgaAttrPan] = _seq[kVgaSeqClock] & kVgaSeqDots8 ? 0 : 8, _attr[kVgaAttrSelect] = 0;
    _attr_index = kVgaAttrOn, _attr_data = false;
    _dac_mask = 0xFF, _dac_part = 0, _dac_bits = 6;
    set_palette(_dac, m->dac);
    ++_dirty_gen, ++_reg_gen, _dac_dirty = true;
    sync_latch();
    update_direct();
    update_beam();
    if (graphics()) return true;

    if (text_lines == 350) set_vertical(350);
    const uint32_t height = text_lines == 200 ? 8 : text_lines == 350 ? 14 : 16;
    set_scans(height, text_lines == 200);
    set_font(height);
    update_beam();
    return true;
}

bool Vga::set_mode(Vm& vm, const VbeMode& mode) {
    if (mode.linear()) {
        if (!_vbe.open(vm) || !_vbe.fits(mode)) return false;
        set_mode(0x13); // for its palette
        set_vertical(480);
        _vbe.enter(mode);
        update_direct();
        update_beam();
        return true;
    }
    const bool text = mode.bits == VbeMode::kText;
    const uint32_t columns = text ? mode.width : mode.width / 8u, lines = !text ? mode.height : mode.height == 60 ? 480 : mode.height == 43 ? 344 : 400;
    set_mode(text ? 3 : 0x12);
    set_vertical(lines);
    if (text && mode.height != 25) set_scans(8, false), set_font(8);
    if (columns != 80) { // of any width in the time of 80
        _seq[kVgaSeqClock] |= kVgaSeqDots8;
        _attr[kVgaAttrPan] = 0;
        _crtc[kVgaCrtcTotal] = static_cast<uint8_t>(columns * 5u / 4u - 5u < 256 ? columns * 5u / 4u - 5u : 255u), _crtc[kVgaCrtcColumns] = static_cast<uint8_t>(columns - 1u);
        _crtc[kVgaCrtcOffset] = static_cast<uint8_t>(columns / 2u);
    }
    for (size_t n = kPlane; !text && n < size_t{columns} * lines; n *= 2)
        if (_cells.size() < n * 2u) _cells.assign(n * 2u, 0);
    ++_dirty_gen, ++_reg_gen;
    sync_latch();
    update_direct();
    update_beam();
    return true;
}

void Vga::set_dac_bits(uint32_t bits) {
    for (auto& c : _dac)
        for (uint8_t& v : c) v = static_cast<uint8_t>(bits > _dac_bits ? v << 2 | v >> 4 : bits < _dac_bits ? v >> 2 : v);
    _dac_bits = static_cast<uint8_t>(bits);
    ++_dirty_gen, ++_reg_gen, _dac_dirty = true;
}

void Vga::set_start(uint32_t at) {
    _start_high = at >> 16, _crtc[kVgaCrtcStartHigh] = static_cast<uint8_t>(at >> 8), _crtc[kVgaCrtcStartLow] = static_cast<uint8_t>(at);
    sync_latch();
    ++_dirty_gen, ++_reg_gen;
}

} // namespace vrtl
