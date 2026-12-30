// Cirrus Logic CL-GD543x / CL-GD5446 modesetting, VCLK PLL, and 64x64 HW cursor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/cirrus-gd5446/cirrus.h"
#include "drivers/common/vga_crtc.h"

namespace fb::cirrus {

namespace {

constexpr uint32_t kMaxClockKhz = 135000u;

struct StdRes {
    uint16_t w, h, hz;
};

constexpr StdRes kStdModes[] = {
    {1280u, 1024u, 60u},
    {1024u, 768u,  60u},
    {800u,  600u,  60u},
    {640u,  480u,  60u},
};

bool mode_fits(const CirrusDev* d, uint32_t w, uint32_t h, uint32_t depth) {
    if (w < 320u || h < 200u || w > 1600u || h > 1200u || (w & 7u) != 0) return false;
    const uint32_t cpp = depth_bpp(depth) / 8u;
    if (!cpp) return false;
    const uint32_t pitch = ((w * cpp) + 7u) & ~7u;
    if (pitch > kMaxPitch) return false;
    return uint64_t{pitch} * h <= d->vram_usable;
}

void cirrus_load_dac(const vga::Io& io, uint32_t depth) {
    io.wr(vga::kPelMask, 0xFFu);
    io.wr(vga::kDacWIdx, 0x00u);
    for (uint32_t i = 0; i < 256u; ++i) {
        const uint32_t rgb = dac_ramp(depth, i);
        // Standard 6-bit VGA DAC
        io.wr(vga::kDacData, static_cast<uint8_t>(((rgb >> 16) & 0xFFu) >> 2));
        io.wr(vga::kDacData, static_cast<uint8_t>(((rgb >> 8) & 0xFFu) >> 2));
        io.wr(vga::kDacData, static_cast<uint8_t>((rgb & 0xFFu) >> 2));
    }
}

void cirrus_set_cursor_palette(const vga::Io& io) {
    const uint8_t sr12 = io.sr(kSrCursorAttr);
    io.sr(kSrCursorAttr, static_cast<uint8_t>(sr12 | kSr12ExtraDac));
    // Index 0x00 = cursor color 0 (black outline), Index 0x0F = cursor color 1 (white fill)
    io.wr(vga::kDacWIdx, 0x00u);
    io.wr(vga::kDacData, 0x00u);
    io.wr(vga::kDacData, 0x00u);
    io.wr(vga::kDacData, 0x00u);
    io.wr(vga::kDacWIdx, 0x0Fu);
    io.wr(vga::kDacData, 0x3Fu);
    io.wr(vga::kDacData, 0x3Fu);
    io.wr(vga::kDacData, 0x3Fu);
    io.sr(kSrCursorAttr, static_cast<uint8_t>(sr12 & ~kSr12ExtraDac));
}

void cirrus_write_cursor_pos(CirrusDev* d) {
    int32_t sx = d->cursor_x - static_cast<int32_t>(d->cursor_hot_x);
    int32_t sy = d->cursor_y - static_cast<int32_t>(d->cursor_hot_y);
    if (sx < 0) sx = 0;
    if (sy < 0) sy = 0;
    const uint32_t ux = static_cast<uint32_t>(sx) & 0x7FFu;
    const uint32_t uy = static_cast<uint32_t>(sy) & 0x7FFu;

    // Low 3 bits of X/Y go into SR index bits [7:5], upper 8 bits into data!
    const uint8_t x_idx = static_cast<uint8_t>(kSrCursorX | ((ux & 7u) << 5));
    const uint8_t y_idx = static_cast<uint8_t>(kSrCursorY | ((uy & 7u) << 5));
    d->io.sr(x_idx, static_cast<uint8_t>((ux >> 3) & 0xFFu));
    d->io.sr(y_idx, static_cast<uint8_t>((uy >> 3) & 0xFFu));

    const uint8_t attr = static_cast<uint8_t>(kSr12Cursor64x64 | (d->cursor_visible ? kSr12CursorShow : 0u));
    d->io.sr(kSrCursorAttr, attr);
}

} // namespace

bool cirrus_supported_device(uint16_t device) {
    return device == abi::kPciDevCirrus5446 || device == abi::kPciDevCirrus5430 ||
           device == abi::kPciDevCirrus5434 || device == abi::kPciDevCirrus5436 ||
           device == abi::kPciDevCirrus5480;
}

const char* cirrus_chip_name(uint16_t device) {
    switch (device) {
    case abi::kPciDevCirrus5430: return "CL-GD5430";
    case abi::kPciDevCirrus5434: return "CL-GD5434";
    case abi::kPciDevCirrus5436: return "CL-GD5436";
    case abi::kPciDevCirrus5446: return "CL-GD5446";
    case abi::kPciDevCirrus5480: return "CL-GD5480";
    default: return "CL-GD54xx";
    }
}

bool cirrus_unlock(CirrusDev* d) {
    d->io.sr(kSrUnlock, kSrUnlockKey);
    return d->io.sr(kSrUnlock) == kSrUnlockKey;
}

uint32_t cirrus_detect_vram(CirrusDev* d, uint64_t bar0_map_size) {
    uint32_t sz = (d->device == abi::kPciDevCirrus5446 || d->device == abi::kPciDevCirrus5480)
                      ? (4u << 20)
                      : (2u << 20);
    const uint8_t sr15 = d->io.sr(kSrScratch3);
    if (sr15 == 0x04u) sz = 4u << 20;
    else if (sr15 == 0x03u) sz = 2u << 20;
    else {
        const uint8_t sr0f = d->io.sr(kSrDramCtrl);
        if ((sr0f & 0x98u) == 0x98u) sz = 4u << 20;
        else if ((sr0f & 0x18u) == 0x18u) sz = 2u << 20;
        else if ((sr0f & 0x18u) == 0x10u) sz = 1u << 20;
    }
    if (bar0_map_size && sz > bar0_map_size) {
        sz = static_cast<uint32_t>(bar0_map_size);
    }
    return sz;
}

bool cirrus_vclk_compute(uint32_t target_khz, Vclk& out) {
    if (target_khz < 12000u || target_khz > kMaxClockKhz) return false;
    // Fout = 14318.1818 kHz * N / (D * (P ? 2 : 1)), N in [1..127], D in [1..31], P in {0, 1}
    constexpr uint64_t kRefHz = 14318182ull;
    uint32_t best_err = 0xFFFFFFFFu;
    Vclk best{};
    for (uint32_t p = 0u; p <= 1u; ++p) {
        const uint32_t post_div = p ? 2u : 1u;
        for (uint32_t den = 1u; den <= 31u; ++den) {
            const uint64_t denom = uint64_t{den} * post_div;
            const uint64_t num = (uint64_t{target_khz} * 1000ull * denom + kRefHz / 2ull) / kRefHz;
            if (num < 1u || num > 127u) continue;
            const uint32_t got = static_cast<uint32_t>((kRefHz * num) / (denom * 1000ull));
            const uint32_t err = got > target_khz ? got - target_khz : target_khz - got;
            if (err < best_err) {
                best_err = err;
                best.num = static_cast<uint8_t>(num);
                best.den = static_cast<uint8_t>(den);
                best.post = static_cast<uint8_t>(p);
                best.khz = got;
            }
        }
    }
    if (best_err == 0xFFFFFFFFu) return false;
    out = best;
    return true;
}

void cirrus_write_hdr(const vga::Io& io, uint8_t val) {
    (void)io.rd(vga::kPelMask);
    (void)io.rd(vga::kPelMask);
    (void)io.rd(vga::kPelMask);
    (void)io.rd(vga::kPelMask);
    io.wr(vga::kPelMask, val);
}

void cirrus_set_start_addr(const vga::Io& io, uint32_t vram_off) {
    const uint32_t addr = vram_off >> 2;
    io.cr(0x0Cu, static_cast<uint8_t>((addr >> 8) & 0xFFu));
    io.cr(0x0Du, static_cast<uint8_t>(addr & 0xFFu));

    uint8_t cr1b = io.cr(kCrExtOverlay);
    cr1b = static_cast<uint8_t>((cr1b & 0xF2u) | ((addr >> 16) & 0x01u) | ((addr >> 15) & 0x0Cu));
    io.cr(kCrExtOverlay, cr1b);

    uint8_t cr1d = io.cr(kCrExtOverlay2);
    cr1d = static_cast<uint8_t>((cr1d & 0x7Fu) | ((addr >> 12) & 0x80u));
    io.cr(kCrExtOverlay2, cr1d);
}

bool cirrus_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth) {
    CirrusDev* d = dev_of(self);
    if (!(self->depths & depth_bit(depth)) || !mode_fits(d, width, height, depth)) return false;

    modes::ModeTiming mt{};
    if (!modes::mode_pick(nullptr, width, height, kMaxClockKhz, mt)) {
        if (!modes::mode_dmt(width, height, 60u, false, mt) &&
            !modes::mode_cvt(width, height, 60u, true, mt) &&
            !modes::mode_cvt(width, height, 60u, false, mt))
            return false;
    }
    Vclk vclk{};
    if (!cirrus_vclk_compute(mt.clock, vclk)) return false;

    const uint32_t cpp = depth_bpp(depth) / 8u;
    const uint32_t pitch = ((width * cpp) + 7u) & ~7u;

    cirrus_hw_wait_idle(self);
    (void)cirrus_unlock(d);

    d->io.screen_off(true);
    d->io.seq_reset(true);

    // Program VCLK3 PLL
    d->io.sr(kSrVclk3Num, static_cast<uint8_t>(vclk.num & 0x7Fu));
    d->io.sr(kSrVclk3Den, static_cast<uint8_t>(((vclk.den & 0x1Fu) << 1) | (vclk.post & 1u)));

    // Sequencer linear SVGA mode + bpp encoding + Hidden DAC
    uint8_t sr07 = static_cast<uint8_t>((d->io.sr(kSrExtMode) & 0xE0u) | kSr07SvgaEnable | kSr07LinearAddr);
    uint8_t hdr = kHdrBpp8;
    switch (depth) {
    case 8u:  sr07 |= kSr07Bpp8;  hdr = kHdrBpp8;    break;
    case 15u: sr07 |= kSr07Bpp16; hdr = kHdrBpp15;   break;
    case 16u: sr07 |= kSr07Bpp16; hdr = kHdrBpp16;   break;
    case 24u: sr07 |= kSr07Bpp24; hdr = kHdrBpp24_32; break;
    case 32u: sr07 |= kSr07Bpp32; hdr = kHdrBpp24_32; break;
    default:  return false;
    }

    d->io.sr(0x01u, 0x21u);
    d->io.sr(0x02u, 0x0Fu);
    d->io.sr(0x03u, 0x00u);
    d->io.sr(0x04u, 0x0Eu);
    d->io.sr(kSrExtMode, sr07);

    // Graphics controller: linear packed-pixel graphics mode (GR0B = 0 disables banking)
    d->io.gr(kGrMode, 0x40u);
    d->io.gr(kGrMisc, 0x01u);
    d->io.gr(kGrOffsetMode, 0x00u);

    cirrus_write_hdr(d->io, hdr);

    // Attribute controller
    for (uint8_t i = 0; i < 16u; ++i) d->io.attr(i, i);
    d->io.attr(0x10u, 0x41u);
    d->io.attr(0x11u, 0x00u);
    d->io.attr(0x12u, 0x0Fu);
    d->io.attr(0x13u, 0x00u);
    d->io.attr(0x14u, 0x00u);
    d->io.attr_enable();

    // CRTC timings (matching Linux cirrus-qemu.c & VGA standard)
    const uint32_t htotal = (mt.htotal >> 3) - 5u;
    const uint32_t hdisp = (mt.hdisplay >> 3) - 1u;
    const uint32_t hss = (mt.hsync_start >> 3) + 1u;
    const uint32_t hse = (mt.hsync_end >> 3) + 1u;
    const uint32_t vtotal = mt.vtotal - 2u;
    const uint32_t vdisp = mt.vdisplay - 1u;

    d->io.unlock_crtc();
    d->io.cr(0x11u, 0x20u);
    d->io.cr(0x00u, static_cast<uint8_t>(htotal & 0xFFu));
    d->io.cr(0x01u, static_cast<uint8_t>(hdisp & 0xFFu));
    d->io.cr(0x02u, static_cast<uint8_t>(hdisp & 0xFFu));
    d->io.cr(0x03u, static_cast<uint8_t>(0x80u | ((htotal + 4u) & 0x1Fu)));
    d->io.cr(0x04u, static_cast<uint8_t>(hss & 0xFFu));
    d->io.cr(0x05u, static_cast<uint8_t>(hse & 0x1Fu));
    d->io.cr(0x06u, static_cast<uint8_t>(vtotal & 0xFFu));
    d->io.cr(0x10u, static_cast<uint8_t>(mt.vsync_start & 0xFFu));
    d->io.cr(0x12u, static_cast<uint8_t>(vdisp & 0xFFu));
    d->io.cr(0x15u, static_cast<uint8_t>(vdisp & 0xFFu));
    d->io.cr(0x16u, static_cast<uint8_t>((vtotal + 1u) & 0xFFu));

    uint8_t cr07 = 0x10u;
    if (vtotal & 0x100u) cr07 |= 0x01u;
    if (vdisp & 0x100u)  cr07 |= 0x02u;
    if (mt.vsync_start & 0x100u) cr07 |= 0x04u;
    if ((vdisp + 1u) & 0x100u) cr07 |= 0x08u;
    if (vtotal & 0x200u) cr07 |= 0x20u;
    if (vdisp & 0x200u)  cr07 |= 0x40u;
    if (mt.vsync_start & 0x200u) cr07 |= 0x80u;
    d->io.cr(0x07u, cr07);

    uint8_t cr09 = 0x40u;
    if ((vdisp + 1u) & 0x200u) cr09 |= 0x20u;
    d->io.cr(0x09u, cr09);

    uint8_t cr1a = 0x00u;
    if ((htotal + 5u) & 0x40u) cr1a |= 0x10u;
    if ((htotal + 5u) & 0x80u) cr1a |= 0x20u;
    if (vtotal & 0x100u) cr1a |= 0x40u;
    if (vtotal & 0x200u) cr1a |= 0x80u;
    d->io.cr(kCrExtDisplay, cr1a);

    d->io.cr(0x17u, 0x03u);
    d->io.cr(0x18u, 0xFFu);

    // Pitch and extended overlay (CR13 + CR1B[4])
    const uint32_t offset = pitch >> 3;
    d->io.cr(0x13u, static_cast<uint8_t>(offset & 0xFFu));
    const uint8_t cr1b = static_cast<uint8_t>(0x22u | ((pitch >> 7) & 0x10u));
    d->io.cr(kCrExtOverlay, cr1b);
    cirrus_set_start_addr(d->io, 0u);

    // MISC: select VCLK3 (bits [3:2] = 11), RAM enable, color CRTC, sync polarities
    uint8_t misc = 0x2Fu;
    if (mt.flags & modes::kModeNHSync) misc |= 0x40u;
    if (mt.flags & modes::kModeNVSync) misc |= 0x80u;
    d->io.misc(misc);

    cirrus_load_dac(d->io, depth);
    d->io.lock_crtc();
    d->io.seq_reset(false);
    d->io.screen_off(false);

    self->width = width;
    self->height = height;
    self->pitch = pitch;
    self->set_depth(depth);
    self->fb_bytes = static_cast<size_t>(pitch) * height;
    return true;
}

void cirrus_hw_get_modes(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out) {
    CirrusDev* d = dev_of(self);
    for (const auto& s : kStdModes) {
        if (!mode_fits(d, s.w, s.h, 16u)) continue;
        modes::ModeTiming mt{};
        if (!modes::mode_dmt(s.w, s.h, s.hz, false, mt)) {
            if (!modes::mode_cvt(s.w, s.h, s.hz, false, mt)) continue;
        }
        abi::DrmModeInfo dm{};
        dm.width = mt.hdisplay;
        dm.height = mt.vdisplay;
        dm.refresh_hz = modes::mode_refresh(mt);
        dm.clock_khz = mt.clock;
        dm.hsync_start = mt.hsync_start;
        dm.hsync_end = mt.hsync_end;
        dm.htotal = mt.htotal;
        dm.vsync_start = mt.vsync_start;
        dm.vsync_end = mt.vsync_end;
        dm.vtotal = mt.vtotal;
        if (s.w == 1024u && s.h == 768u) dm.flags |= abi::kDrmModeFlagPreferred;
        if (s.w == self->width && s.h == self->height) dm.flags |= abi::kDrmModeFlagCurrent;
        if (mt.flags & modes::kModePHSync) dm.flags |= abi::kDrmModeFlagPHSync;
        if (mt.flags & modes::kModeNHSync) dm.flags |= abi::kDrmModeFlagNHSync;
        if (mt.flags & modes::kModePVSync) dm.flags |= abi::kDrmModeFlagPVSync;
        if (mt.flags & modes::kModeNVSync) dm.flags |= abi::kDrmModeFlagNVSync;
        (void)out.push(dm);
    }
}

bool cirrus_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    CirrusDev* d = dev_of(self);
    if ((vram_off & 3u) != 0 || uint64_t{vram_off} + self->fb_bytes > d->vram_usable) return false;
    cirrus_hw_wait_idle(self);
    if (vsync) d->io.wait_vretrace();
    cirrus_set_start_addr(d->io, vram_off);
    return true;
}

bool cirrus_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    CirrusDev* d = dev_of(self);
    if (!d->cursor_ready || !argb64x64 || !d->vram) return false;

    // Cirrus 64x64 cursor layout: 64 rows x 16 bytes (8 bytes plane0, 8 bytes plane1).
    // (b1 << 1) | b0: 00 = transparent, 10 = color0 (black), 11 = color1 (white), 01 = XOR.
    auto* dst = reinterpret_cast<volatile uint8_t*>(d->vram + d->cursor_off);
    for (uint32_t y = 0; y < kCursorDim; ++y) {
        uint8_t p0[8]{};
        uint8_t p1[8]{};
        for (uint32_t x = 0; x < kCursorDim; ++x) {
            const uint32_t px = argb64x64[y * kCursorDim + x];
            const uint32_t a = (px >> 24) & 0xFFu;
            if (a >= 0x80u) {
                const uint32_t r = (px >> 16) & 0xFFu;
                const uint32_t g = (px >> 8) & 0xFFu;
                const uint32_t b = px & 0xFFu;
                const uint32_t luma = (r * 3u + g * 6u + b) / 10u;
                const uint8_t bit = static_cast<uint8_t>(0x80u >> (x & 7u));
                p1[x >> 3] |= bit; // opaque pixel
                if (luma >= 128u) p0[x >> 3] |= bit; // white (color1); else black (color0)
            }
        }
        for (uint32_t b = 0; b < 8u; ++b) dst[y * kCursorRowBytes + b] = p0[b];
        for (uint32_t b = 0; b < 8u; ++b) dst[y * kCursorRowBytes + 8u + b] = p1[b];
    }

    d->cursor_hot_x = hot_x < kCursorDim ? hot_x : 0u;
    d->cursor_hot_y = hot_y < kCursorDim ? hot_y : 0u;

    cirrus_set_cursor_palette(d->io);
    d->io.sr(kSrCursorAddr, 0x00u); // Offset 0 within top 16 KiB cursor region
    cirrus_write_cursor_pos(d);
    return true;
}

bool cirrus_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    CirrusDev* d = dev_of(self);
    if (!d->cursor_ready) return false;
    d->cursor_x = x;
    d->cursor_y = y;
    d->cursor_visible = visible;
    cirrus_write_cursor_pos(d);
    return true;
}

bool cirrus_display_init(CirrusDev* d, uint32_t init_w, uint32_t init_h, uint32_t init_depth) {
    if (d->vram_total > kCursorRegionBytes + (256u << 10)) {
        d->cursor_off = d->vram_total - kCursorRegionBytes;
        d->vram_usable = d->cursor_off;
        d->cursor_ready = true;
    } else {
        d->vram_usable = d->vram_total;
        d->cursor_ready = false;
    }
    d->base.vram_bytes = d->vram_usable;
    d->base.hw_cursor = d->cursor_ready;
    if (d->cursor_ready) {
        d->base.hw_cursor_set = cirrus_hw_cursor_set;
        d->base.hw_cursor_move = cirrus_hw_cursor_move;
    }

    uint32_t w = init_w ? init_w : 1024u;
    uint32_t h = init_h ? init_h : 768u;
    uint32_t depth = (init_depth && (d->base.depths & depth_bit(init_depth))) ? init_depth : 32u;
    if (!mode_fits(d, w, h, depth)) {
        if (mode_fits(d, w, h, 16u)) depth = 16u;
        else { w = 800u; h = 600u; depth = 32u; }
    }
    if (!cirrus_hw_set_mode(&d->base, w, h, depth)) {
        return cirrus_hw_set_mode(&d->base, 800u, 600u, 16u) || cirrus_hw_set_mode(&d->base, 640u, 480u, 16u);
    }
    return true;
}

} // namespace fb::cirrus
