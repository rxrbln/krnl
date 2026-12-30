// ATI Mach32 (68800AX) linear aperture setup, 8514/A CRTC modeset, and DAC palette
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ati-mach32/mach32.h"

namespace fb::mach32 {

namespace {

// ATI 8514/A & Mach32 vertical CRTC skip-bit-2 encoding:
// hardware bit 2 is skipped, so bits [10:2] of the line count sit in bits [11:3].
constexpr uint16_t skip2(uint32_t v) {
    return static_cast<uint16_t>(((v & ~3u) << 1) | (v & 3u));
}

// Standard ATI 18811-1 clock generator frequencies (kHz) for indices 0..15
constexpr uint32_t kAtiClocksKhz[16] = {
    100000, 126000, 92400, 36000, 50350, 56640, 0,     44900,
    135000, 32000,  110000, 80000, 39910, 44900, 75000, 65000,
};

// Pick closest ATI clock index (0..15) and post-divider (0=/1, 1=/2, 2=/4)
uint16_t pick_clock_sel(uint32_t target_khz) {
    uint32_t best_err = ~0u;
    uint16_t best_sel = 0;
    for (uint32_t div = 0; div < 3u; ++div) {
        for (uint32_t idx = 0; idx < 16u; ++idx) {
            if (!kAtiClocksKhz[idx]) continue;
            const uint32_t f = kAtiClocksKhz[idx] >> div;
            const uint32_t err = (f > target_khz) ? (f - target_khz) : (target_khz - f);
            if (err < best_err) {
                best_err = err;
                best_sel = static_cast<uint16_t>((div << 6) | (idx << 2) | kClockPass8514);
            }
        }
    }
    return best_sel;
}

uint16_t ext_ge_for_depth(uint32_t depth) {
    switch (depth) {
    case 8u:  return kExtGeDepth8;
    case 15u: return kExtGeDepth15;
    case 16u: return kExtGeDepth16;
    default:  return kExtGeDepth24 | kExtGeDac8Bit;
    }
}

void load_palette(const Mach32Dev* m, uint32_t depth) {
    m->io.w8(kRegDacMask, 0xFFu);
    m->io.w8(kRegDacWIdx, 0x00u);
    const bool dac8 = (depth == 24u);
    for (uint32_t i = 0; i < 256u; ++i) {
        const uint32_t c = (depth == 8u) ? rgb332_palette(i) : (i * 0x010101u);
        if (dac8) {
            m->io.w8(kRegDacData, static_cast<uint8_t>((c >> 16) & 0xFFu));
            m->io.w8(kRegDacData, static_cast<uint8_t>((c >> 8) & 0xFFu));
            m->io.w8(kRegDacData, static_cast<uint8_t>(c & 0xFFu));
        } else {
            m->io.w8(kRegDacData, static_cast<uint8_t>((c >> 18) & 0x3Fu));
            m->io.w8(kRegDacData, static_cast<uint8_t>((c >> 10) & 0x3Fu));
            m->io.w8(kRegDacData, static_cast<uint8_t>((c >> 2) & 0x3Fu));
        }
    }
}

void set_crt_offset(const Mach32Dev* m, uint32_t byte_off) {
    // Mach32 CRT_OFFSET is in 4-byte units: LO[15:0], HI[3:0]
    const uint32_t q = byte_off >> 2;
    m->io.w16(kRegCrtOffsetLo, static_cast<uint16_t>(q & 0xFFFFu));
    m->io.w16(kRegCrtOffsetHi, static_cast<uint16_t>((q >> 16) & 0x000Fu));
}

} // namespace

void mach32_setup_aperture(Mach32Dev* m, uint64_t bar0_phys) {
    m->bar0_phys = bar0_phys;
    // Reset 8514/A engine cleanly and bring into normal operating state
    m->io.w16(kRegSubsysCntl, kSubsysReset);
    m->io.w16(kRegSubsysCntl, kSubsysNormal);
    // Assign all VRAM to Mach32 (no VGA split boundary) and disable shadow sets
    m->io.w16(kRegMemBndry, 0x0000u);
    m->io.w16(kRegShadowSet, 0x0000u);
    m->io.w16(kRegShadowCtl, 0x0000u);
    // Enable 4 MiB linear aperture at PCI BAR0 physical base (bits [15:4] = phys >> 20)
    const uint16_t base_field = static_cast<uint16_t>(((bar0_phys >> 20) & 0x0FFFu) << 4);
    const uint16_t aper_size = (m->vram_installed <= (1u << 20)) ? kMemCfg1M : kMemCfg4M;
    m->io.w16(kRegMemCfg, static_cast<uint16_t>(base_field | aper_size));
    // Enable 8514/A extended accelerator registers
    m->io.w16(kRegAdvFuncCntl, kAdvEnable8514);
}

bool mach32_hw_set_mode(FbDev* self, uint32_t w, uint32_t h, uint32_t depth) {
    Mach32Dev* m = dev_of(self);
    if (!(self->depths & depth_bit(depth))) return false;
    if (!w || !h || w > kMaxCoord || h > kMaxCoord) return false;

    const uint32_t cpp = depth_bpp(depth) / 8u;
    const uint32_t pitch_px = fixed::align_to(w, 8u);
    const uint32_t pitch = pitch_px * cpp;
    if (pitch > kMaxPitch || uint64_t{pitch} * h > self->vram_bytes) return false;

    modes::ModeTiming mt;
    const uint32_t max_clk = (depth == 24u) ? 50000u : (depth >= 15u) ? 80000u : 135000u;
    if (!modes::mode_pick(nullptr, w, h, max_clk, mt)) return false;

    (void)mach32_wait_idle(m);

    // Disable display during timing switch
    m->io.w16(kRegDispCntl, kDispDisable);
    m->io.w16(kRegShadowSet, 0x0000u);
    m->io.w16(kRegShadowCtl, 0x0000u);

    // Horizontal CRTC registers (8-pixel character units)
    m->io.w8(kRegHTotal, static_cast<uint8_t>((mt.htotal / 8u) - 1u));
    m->io.w8(kRegHDisp, static_cast<uint8_t>((mt.hdisplay / 8u) - 1u));
    m->io.w8(kRegHSyncStrt, static_cast<uint8_t>((mt.hsync_start / 8u) - 1u));
    const uint8_t hsw = static_cast<uint8_t>(((mt.hsync_end - mt.hsync_start) / 8u) & 0x1Fu);
    const uint8_t hpol = (mt.flags & modes::kModeNHSync) ? 0x20u : 0x00u;
    m->io.w8(kRegHSyncWid, static_cast<uint8_t>(hsw | hpol));

    // Vertical CRTC registers (skip-bit-2 encoding)
    m->io.w16(kRegVTotal, skip2(mt.vtotal - 1u));
    m->io.w16(kRegVDisp, skip2(mt.vdisplay - 1u));
    m->io.w16(kRegVSyncStrt, skip2(mt.vsync_start - 1u));
    const uint8_t vsw = static_cast<uint8_t>((mt.vsync_end - mt.vsync_start) & 0x1Fu);
    const uint8_t vpol = (mt.flags & modes::kModeNVSync) ? 0x20u : 0x00u;
    m->io.w8(kRegVSyncWid, static_cast<uint8_t>(vsw | vpol));

    // Pixel depth, CRT/GE pitch & offset, and clock selection
    m->ext_ge_cfg = ext_ge_for_depth(depth);
    m->io.w16(kRegExtGeConfig, m->ext_ge_cfg);
    m->io.w16(kRegCrtPitch, static_cast<uint16_t>(pitch_px / 8u));
    m->io.w16(kRegGePitch, static_cast<uint16_t>(pitch_px / 8u));
    set_crt_offset(m, 0u);
    m->io.w16(kRegGeOffsetLo, 0u);
    m->io.w16(kRegGeOffsetHi, 0u);
    m->io.w16(kRegClockSel, pick_clock_sel(mt.clock));
    m->io.w16(kRegAdvFuncCntl, kAdvEnable8514);

    load_palette(m, depth);
    m->io.w16(kRegDispCntl, kDispEnable);

    self->width = w;
    self->height = h;
    self->pitch = pitch;
    self->fb_bytes = size_t{pitch} * h;
    (void)self->set_depth(depth);
    m->scan_off = 0u;

    mach32_set_scissor(m, 0u, 0u, w - 1u, h - 1u);
    return true;
}

bool mach32_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    Mach32Dev* m = dev_of(self);
    if ((vram_off & 3u) != 0u || uint64_t{vram_off} + self->fb_bytes > self->vram_bytes) return false;
    (void)mach32_wait_idle(m);
    if (vsync) {
        // Poll DISP_STATUS bit 1 (vertical blank) bounded
        for (uint32_t i = 0; i < 100000u && (m->io.r16(kRegDispStatus) & 0x0002u); ++i) {}
        for (uint32_t i = 0; i < 100000u && !(m->io.r16(kRegDispStatus) & 0x0002u); ++i) {}
    }
    set_crt_offset(m, vram_off);
    m->scan_off = vram_off;
    ++m->flips;
    return true;
}

} // namespace fb::mach32
