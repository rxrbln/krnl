// S3 Trio64 / Vision864 / Vision968 modeset (SR/CRTC/PLL SR12/SR13, 8/15/16/24/32 bpp) and HW cursor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/s3-trio64/trio64.h"

namespace fb::trio64 {

namespace {

uint32_t max_clock(const Trio64Dev* s, uint32_t depth) {
    const bool wide = depth >= 24u;
    switch (s->chip) {
    case Chip::kVision968: return wide ? 135000u : 220000u;
    case Chip::kVision864: return wide ? 80000u : 135000u;
    default: return wide ? 80000u : 135000u;
    }
}

uint8_t cr50_width_bits(uint32_t width) {
    // S3 CR50 bits [7:6] and bit 0 encode GE logical screen width
    if (width <= 640u) return 0x40u;
    if (width <= 800u) return 0x80u;
    if (width <= 1024u) return 0x00u;
    if (width <= 1152u) return 0x01u;
    if (width <= 1280u) return 0xC0u;
    if (width <= 1600u) return 0x81u;
    return 0x41u; // 2048
}

uint8_t cr50_depth_bits(uint32_t depth) {
    switch (depth) {
    case 8u: return kCr50Depth8;
    case 15u:
    case 16u: return kCr50Depth16;
    case 24u: return kCr50Depth24;
    default: return kCr50Depth32;
    }
}

void load_palette(const Trio64Dev* s, uint32_t depth) {
    s->io.wr(vga::kPelMask, 0xFFu);
    s->io.wr(vga::kDacWIdx, 0x00u);
    for (uint32_t i = 0; i < 256u; ++i) {
        const uint32_t c = (depth == 8u) ? rgb332_palette(i) : (i * 0x010101u);
        s->io.wr(vga::kDacData, static_cast<uint8_t>((c >> 18) & 0x3Fu));
        s->io.wr(vga::kDacData, static_cast<uint8_t>((c >> 10) & 0x3Fu));
        s->io.wr(vga::kDacData, static_cast<uint8_t>((c >> 2) & 0x3Fu));
    }
}

void program_pll(const Trio64Dev* s, const s3::Pll& pll) {
    const vga::Io& io = s->io;
    // Enable external/programmable PLL in VGA misc output register
    io.misc(static_cast<uint8_t>(io.misc() | 0x0Cu));
    // SR12: R[1:0] in bits [6:5], N[4:0] in bits [4:0]; SR13: M[6:0]
    io.sr(0x12u, static_cast<uint8_t>(((pll.r & 3u) << 5) | (pll.n & 0x1Fu)));
    io.sr(0x13u, static_cast<uint8_t>(pll.m & 0x7Fu));
    // Strobe SR15 bit 5 (0 -> 1 -> 0) to load DCLK PLL
    const uint8_t sr15 = io.sr(0x15u);
    io.sr(0x15u, static_cast<uint8_t>(sr15 & ~0x20u));
    io.sr(0x15u, static_cast<uint8_t>(sr15 | 0x20u));
    io.sr(0x15u, static_cast<uint8_t>(sr15 & ~0x20u));
}

} // namespace

void trio64_linear_setup(Trio64Dev* s, uint64_t bar0_phys) {
    const vga::Io& io = s->io;
    const uint32_t bar = static_cast<uint32_t>(bar0_phys >> 16);
    io.cr(0x5Au, static_cast<uint8_t>(bar & 0xFFu));
    io.cr(0x59u, static_cast<uint8_t>((bar >> 8) & 0xFFu));

    // CR58: linear addressing enable (bit 4) + aperture size (01=1M, 02=2M, 03=4M)
    uint8_t sz_bits = 0x03u;
    if (s->vram_installed <= (1u << 20)) sz_bits = 0x01u;
    else if (s->vram_installed <= (2u << 20)) sz_bits = 0x02u;
    io.cr(0x58u, static_cast<uint8_t>((io.cr(0x58u) & 0x80u) | 0x10u | sz_bits));

    // CR31: enhanced memory mapping + start address enabled
    io.cr(0x31u, static_cast<uint8_t>(io.cr(0x31u) | 0x0Cu));
    // CR53: enable New MMIO (bit 3 = 0x08)
    io.cr(0x53u, static_cast<uint8_t>((io.cr(0x53u) & ~0x10u) | 0x08u));
    // Enable 8514/A enhanced command engine
    w32(s->mmio, kRegAdvFunc, r32(s->mmio, kRegAdvFunc) | kAdvEnhanced);
}

bool trio64_hw_set_mode(FbDev* self, uint32_t w, uint32_t h, uint32_t depth) {
    Trio64Dev* s = dev_of(self);
    const vga::Io& io = s->io;
    if (!(self->depths & depth_bit(depth))) return false;
    if (!w || !h || w > kMaxCoord || h > kMaxCoord) return false;

    const uint32_t cpp = depth_bpp(depth) / 8u;
    const uint32_t pitch = fixed::align_to(w * cpp, 8u);
    if (uint64_t{pitch} * h > self->vram_bytes) return false;

    modes::ModeTiming m;
    if (!modes::mode_pick(nullptr, w, h, max_clock(s, depth), m)) return false;

    const bool pixmux = (depth == 8u && m.clock > 80000u);
    modes::ModeTiming crt = m;
    if ((depth == 15u || depth == 16u) && !pixmux) {
        crt.hdisplay *= 2u;
        crt.hsync_start *= 2u;
        crt.hsync_end *= 2u;
        crt.htotal *= 2u;
    }

    s3::ExtCrtc c;
    s3::Pll pll;
    if (!s3::ext_crtc(crt, pitch, w * cpp, c) || !s3::pll_calc(m.clock, s3::kPllVirge, pll)) return false;

    (void)trio64_wait_idle(s);
    s3::unlock_ext(io);
    io.screen_off(true);

    // Sequencer & Graphics Controller for linear packed-pixel graphics mode
    io.sr(0x01u, 0x21u);
    io.sr(0x02u, 0x0Fu);
    io.sr(0x03u, 0x00u);
    io.sr(0x04u, 0x0Eu);
    for (uint8_t i = 0; i < 9u; ++i) io.gr(i, i == 5u ? 0x40u : i == 6u ? 0x05u : i == 7u ? 0x0Fu : i == 8u ? 0xFFu : 0x00u);
    for (uint8_t i = 0; i < 16u; ++i) io.attr(i, i);
    io.attr(0x10u, 0x41u);
    io.attr(0x11u, 0x00u);
    io.attr(0x12u, 0x0Fu);
    io.attr(0x13u, 0x00u);
    io.attr(0x14u, 0x00u);
    io.attr_enable();

    // Extended color mode (CR67) & GE pixel/width setup (CR50)
    uint8_t cr67 = 0x00u;
    switch (depth) {
    case 8u:  cr67 = pixmux ? 0x10u : 0x00u; break;
    case 15u: cr67 = 0x30u; break;
    case 16u: cr67 = 0x50u; break;
    case 24u: cr67 = 0x70u; break;
    default:  cr67 = 0xD0u; break; // 32 bpp
    }
    io.cr(0x3Au, static_cast<uint8_t>(io.cr(0x3Au) | 0x95u)); // enhanced 256-color + fast page
    io.cr(0x40u, static_cast<uint8_t>(io.cr(0x40u) | 0x01u)); // enable enhanced registers
    io.cr(0x50u, static_cast<uint8_t>(cr50_width_bits(w) | cr50_depth_bits(depth)));
    io.cr(0x67u, cr67);

    // Pixel multiplexing SR15/SR18 if high-clock 8bpp
    if (pixmux) {
        io.sr(0x15u, static_cast<uint8_t>(io.sr(0x15u) | 0x10u));
        io.sr(0x18u, static_cast<uint8_t>(io.sr(0x18u) | 0x80u));
    } else {
        io.sr(0x15u, static_cast<uint8_t>(io.sr(0x15u) & ~0x10u));
        io.sr(0x18u, static_cast<uint8_t>(io.sr(0x18u) & ~0x80u));
    }

    s3::write_ext_crtc(io, c, false);
    program_pll(s, pll);
    s3::set_start(io, 0u);
    load_palette(s, depth);
    io.screen_off(false);

    self->width = w;
    self->height = h;
    self->pitch = pitch;
    self->fb_bytes = size_t{pitch} * h;
    (void)self->set_depth(depth);
    s->scan_off = 0u;

    // Reset 2D scissors to new viewport
    trio64_set_scissor(s, 0u, 0u, w - 1u, h - 1u);
    return true;
}

bool trio64_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    Trio64Dev* s = dev_of(self);
    if ((vram_off & 7u) != 0u || uint64_t{vram_off} + self->fb_bytes > self->vram_bytes) return false;
    (void)trio64_wait_idle(s);
    if (vsync) s->io.wait_vretrace();
    s3::set_start(s->io, vram_off);
    s->scan_off = vram_off;
    ++s->flips;
    return true;
}

bool trio64_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    Trio64Dev* s = dev_of(self);
    if (!argb64x64 || !self->pixels) return false;
    s->curs_hot_x = static_cast<int32_t>(hot_x < 64u ? hot_x : 0u);
    s->curs_hot_y = static_cast<int32_t>(hot_y < 64u ? hot_y : 0u);

    // S3 MS-Windows 64x64 2-bit cursor format in top 1 KiB of VRAM:
    // Each row = 16 bytes = 4 groups of 16 pixels, each group = [AND_lo, AND_hi, XOR_lo, XOR_hi]
    // (AND=1, XOR=0 -> transparent; AND=0, XOR=0 -> bg/black; AND=0, XOR=1 -> fg/white)
    auto* dst = reinterpret_cast<volatile uint8_t*>(self->pixels) + s->cursor_off;
    for (uint32_t y = 0; y < 64u; ++y) {
        for (uint32_t g = 0; g < 4u; ++g) {
            uint16_t and_m = 0xFFFFu;
            uint16_t xor_m = 0x0000u;
            for (uint32_t b = 0; b < 16u; ++b) {
                const uint32_t px = argb64x64[y * 64u + g * 16u + b];
                const uint32_t a = (px >> 24) & 0xFFu;
                if (a >= 0x80u) {
                    const uint32_t r = (px >> 16) & 0xFFu;
                    const uint32_t gr = (px >> 8) & 0xFFu;
                    const uint32_t bl = px & 0xFFu;
                    const uint32_t luma = (r * 3u + gr * 6u + bl) / 10u;
                    const uint16_t bit = static_cast<uint16_t>(0x8000u >> b);
                    and_m &= static_cast<uint16_t>(~bit);
                    if (luma >= 0x80u) xor_m |= bit;
                }
            }
            const uint32_t off = y * 16u + g * 4u;
            dst[off + 0u] = static_cast<uint8_t>(and_m >> 8);
            dst[off + 1u] = static_cast<uint8_t>(and_m & 0xFFu);
            dst[off + 2u] = static_cast<uint8_t>(xor_m >> 8);
            dst[off + 3u] = static_cast<uint8_t>(xor_m & 0xFFu);
        }
    }

    const vga::Io& io = s->io;
    const uint32_t addr_kb = s->cursor_off >> 10;
    io.cr(kCrHgcStartHi, static_cast<uint8_t>((addr_kb >> 8) & 0x0Fu));
    io.cr(kCrHgcStartLo, static_cast<uint8_t>(addr_kb & 0xFFu));

    // Reset FG/BG color stack by reading CR45, then write white FG and black BG (3 bytes for 24/32bpp)
    (void)io.cr(kCrHgcMode);
    io.cr(kCrHgcFgStack, 0xFFu);
    io.cr(kCrHgcFgStack, 0xFFu);
    io.cr(kCrHgcFgStack, 0xFFu);
    (void)io.cr(kCrHgcMode);
    io.cr(kCrHgcBgStack, 0x00u);
    io.cr(kCrHgcBgStack, 0x00u);
    io.cr(kCrHgcBgStack, 0x00u);
    return true;
}

bool trio64_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    Trio64Dev* s = dev_of(self);
    const vga::Io& io = s->io;
    if (!visible) {
        io.cr_rmw(kCrHgcMode, 0xFEu, 0x00u);
        return true;
    }

    int32_t ox = x - s->curs_hot_x;
    int32_t oy = y - s->curs_hot_y;
    uint8_t dx = 0, dy = 0;
    if (ox < 0) {
        dx = static_cast<uint8_t>(-ox < 64 ? -ox : 63);
        ox = 0;
    }
    if (oy < 0) {
        dy = static_cast<uint8_t>(-oy < 64 ? -oy : 63);
        oy = 0;
    }

    io.cr(kCrHgcDspDx, dx);
    io.cr(kCrHgcDspDy, dy);
    io.cr(kCrHgcOrgXHi, static_cast<uint8_t>((ox >> 8) & 0x07u));
    io.cr(kCrHgcOrgXLo, static_cast<uint8_t>(ox & 0xFFu));
    io.cr(kCrHgcOrgYHi, static_cast<uint8_t>((oy >> 8) & 0x07u));
    io.cr(kCrHgcOrgYLo, static_cast<uint8_t>(oy & 0xFFu));
    // Enable MS-Windows cursor mode (bit 0 = enable, bit 4 = 0)
    io.cr_rmw(kCrHgcMode, 0xEEu, 0x01u);
    return true;
}

} // namespace fb::trio64
