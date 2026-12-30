// ASPEED AST2000-AST2600 chip/VRAM/TX detection, DDC/ASTDP EDID, DPLL, modeset, and 64x64 HW cursor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/aspeed-ast/ast.h"
#include "drivers/common/edid.h"
#include "drivers/common/vga_crtc.h"

namespace fb::ast {

namespace {

struct DclkEntry {
    uint32_t khz;
    DclkParams params;
};

// Linux drm/ast ast_2000_dclk_table (AST2000..AST2400)
constexpr DclkEntry kDclkTable2000[] = {
    {25175u,  {0x2Cu, 0xE7u, 0x03u}},
    {28322u,  {0x95u, 0x62u, 0x03u}},
    {31500u,  {0x67u, 0x63u, 0x01u}},
    {36000u,  {0x76u, 0x63u, 0x01u}},
    {40000u,  {0xEEu, 0x67u, 0x01u}},
    {49500u,  {0x82u, 0x62u, 0x01u}},
    {50000u,  {0xC6u, 0x64u, 0x01u}},
    {56250u,  {0x94u, 0x62u, 0x01u}},
    {65000u,  {0x80u, 0x64u, 0x00u}},
    {71000u,  {0x47u, 0x6Cu, 0x80u}},
    {75000u,  {0x7Bu, 0x63u, 0x00u}},
    {78750u,  {0x67u, 0x62u, 0x00u}},
    {83500u,  {0x68u, 0x6Fu, 0x80u}},
    {85500u,  {0x32u, 0x67u, 0x80u}},
    {88750u,  {0x25u, 0x65u, 0x80u}},
    {94500u,  {0x7Cu, 0x62u, 0x00u}},
    {97750u,  {0x6Au, 0x6Du, 0x80u}},
    {106500u, {0x28u, 0x49u, 0x80u}},
    {108000u, {0x8Eu, 0x62u, 0x00u}},
    {118250u, {0x3Bu, 0x2Cu, 0x81u}},
    {119000u, {0x77u, 0x58u, 0x80u}},
    {135000u, {0x85u, 0x24u, 0x00u}},
    {146250u, {0x37u, 0x49u, 0x80u}},
    {148500u, {0x1Fu, 0x45u, 0x80u}},
    {154000u, {0x4Du, 0x4Cu, 0x80u}},
    {157500u, {0x67u, 0x22u, 0x00u}},
    {162000u, {0x6Au, 0x22u, 0x00u}},
};

// Linux drm/ast ast_2500_dclk_table (AST2500 / AST2600)
constexpr DclkEntry kDclkTable2500[] = {
    {25175u,  {0x2Cu, 0xE7u, 0x03u}},
    {28322u,  {0x95u, 0x62u, 0x03u}},
    {31500u,  {0x67u, 0x63u, 0x01u}},
    {36000u,  {0x76u, 0x63u, 0x01u}},
    {40000u,  {0xEEu, 0x67u, 0x01u}},
    {49500u,  {0x82u, 0x62u, 0x01u}},
    {50000u,  {0xC6u, 0x64u, 0x01u}},
    {56250u,  {0x94u, 0x62u, 0x01u}},
    {65000u,  {0x80u, 0x64u, 0x00u}},
    {71000u,  {0x47u, 0x6Cu, 0x80u}},
    {75000u,  {0x7Bu, 0x63u, 0x00u}},
    {78750u,  {0x67u, 0x62u, 0x00u}},
    {83500u,  {0x68u, 0x6Fu, 0x80u}},
    {85500u,  {0x32u, 0x67u, 0x80u}},
    {88750u,  {0x25u, 0x65u, 0x80u}},
    {94500u,  {0x7Cu, 0x62u, 0x00u}},
    {97750u,  {0x6Au, 0x6Du, 0x80u}},
    {106500u, {0x28u, 0x49u, 0x80u}},
    {108000u, {0x8Eu, 0x62u, 0x00u}},
    {118250u, {0x44u, 0x20u, 0x43u}},
    {119000u, {0x58u, 0x01u, 0x42u}},
    {135000u, {0x85u, 0x24u, 0x00u}},
    {146250u, {0x37u, 0x49u, 0x80u}},
    {148500u, {0x1Fu, 0x45u, 0x80u}},
    {154000u, {0x4Du, 0x4Cu, 0x80u}},
    {157500u, {0x67u, 0x22u, 0x00u}},
    {162000u, {0x6Au, 0x22u, 0x00u}},
};

struct AstDpModeIdx {
    uint16_t w, h;
    uint8_t idx;
};

constexpr AstDpModeIdx kAstDpModes[] = {
    {640u,  480u,  0x00u}, {800u,  600u,  0x05u}, {1024u, 768u,  0x09u},
    {1152u, 864u,  0x1Fu}, {1280u, 800u,  0x16u}, {1280u, 1024u, 0x0Du},
    {1360u, 768u,  0x1Eu}, {1366u, 768u,  0x1Eu}, {1440u, 900u,  0x18u},
    {1600u, 900u,  0x1Cu}, {1600u, 1200u, 0x10u}, {1680u, 1050u, 0x1Au},
    {1920u, 1080u, 0x15u}, {1920u, 1200u, 0x14u},
};

struct StdRes {
    uint16_t w, h, hz;
};

constexpr StdRes kStdModes[] = {
    {1920u, 1200u, 60u}, {1920u, 1080u, 60u}, {1680u, 1050u, 60u},
    {1600u, 1200u, 60u}, {1600u, 900u,  60u}, {1440u, 900u,  60u},
    {1280u, 1024u, 60u}, {1280u, 800u,  60u}, {1280u, 720u,  60u},
    {1024u, 768u,  60u}, {800u,  600u,  60u}, {640u,  480u,  60u},
};

// CRB7 DDC bit-bang callbacks matching Linux drivers/gpu/drm/ast/ast_ddc.c
void ddc_set_lines(void* ctx, bool sda_hi, bool scl_hi) {
    auto* d = static_cast<AstDev*>(ctx);
    const uint8_t sda_bit = sda_hi ? 0x00u : 0x04u;
    const uint8_t scl_bit = scl_hi ? 0x00u : 0x01u;
    const uint8_t want = static_cast<uint8_t>(sda_bit | scl_bit);
    for (uint32_t i = 0; i < 0x1000u; ++i) {
        d->io.cr_rmw(kCrDdc, 0xF0u, want);
        if ((d->io.cr(kCrDdc) & 0x05u) == want) break;
    }
}

bool ddc_getsda(void* ctx) {
    auto* d = static_cast<AstDev*>(ctx);
    uint8_t val = (d->io.cr(kCrDdc) >> 5) & 1u;
    uint32_t pass = 0;
    for (uint32_t i = 0; i < 0x1000u && pass < 5u; ++i) {
        const uint8_t v2 = (d->io.cr(kCrDdc) >> 5) & 1u;
        if (v2 == val) ++pass;
        else { pass = 0; val = v2; }
    }
    return val != 0;
}

bool ddc_getscl(void* ctx) {
    auto* d = static_cast<AstDev*>(ctx);
    uint8_t val = (d->io.cr(kCrDdc) >> 4) & 1u;
    uint32_t pass = 0;
    for (uint32_t i = 0; i < 0x1000u && pass < 5u; ++i) {
        const uint8_t v2 = (d->io.cr(kCrDdc) >> 4) & 1u;
        if (v2 == val) ++pass;
        else { pass = 0; val = v2; }
    }
    return val != 0;
}

const i2c::BitBangOps kAstDdcOps = {
    ddc_set_lines, ddc_getsda, ddc_getscl,
};

bool astdp_read_edid(AstDev* d, uint8_t out[128]) {
    if ((d->io.cr(kCrDpHpdStat) & kCrDfHpd) == 0 || (d->io.cr(kCrDpLinkStat) & kCrDcLinkSuccess) == 0)
        return false;
    d->io.cr_rmw(kCrDpEdidDone, static_cast<uint8_t>(~kCrE5EdidReadDone), 0x00u);
    bool ok = true;
    for (uint32_t i = 0; i < 128u; i += 4u) {
        const uint8_t off = static_cast<uint8_t>(i / 4u);
        d->io.cr(kCrDpEdidPtr, off);
        bool ready = false;
        for (uint32_t t = 0; t < 200u; ++t) {
            if ((d->io.cr(kCrDpEdidStat) & kCrD7EdidValid) != 0 && d->io.cr(kCrDpEdidPtrM) == off) {
                ready = true;
                break;
            }
        }
        if (!ready) { ok = false; break; }
        out[i + 0u] = d->io.cr(kCrDpEdidData0 + 0u);
        out[i + 1u] = d->io.cr(kCrDpEdidData0 + 1u);
        out[i + 2u] = d->io.cr(kCrDpEdidData0 + 2u);
        out[i + 3u] = d->io.cr(kCrDpEdidData0 + 3u);
    }
    d->io.cr_rmw(kCrDpEdidDone, static_cast<uint8_t>(~kCrE5EdidReadDone), kCrE5EdidReadDone);
    if (ok && out[126] != 0) {
        out[127] = static_cast<uint8_t>(out[127] + out[126]);
        out[126] = 0u;
    }
    return ok;
}

uint32_t max_clock_khz(const AstDev* d) {
    if (d->gen >= 6) return 165000u;
    if (d->gen >= 5) return 162000u;
    return 135000u;
}

bool mode_fits(const AstDev* d, uint32_t w, uint32_t h, uint32_t depth) {
    if (w < 320u || h < 200u || w > 1920u || h > 1200u || (w & 7u) != 0) return false;
    if (w > 1600u && !d->support_widescreen) return false;
    if (w == 1920u && h >= 1200u && !d->support_wuxga && d->gen < 6) return false;
    const uint32_t cpp = depth_bpp(depth) / 8u;
    if (!cpp) return false;
    const uint32_t pitch = ((w * cpp) + 7u) & ~7u;
    if ((pitch >> 3) > 0x3FFFu) return false;
    return uint64_t{pitch} * h <= d->vram_usable;
}

void ast_load_dac(AstDev* d, uint32_t depth) {
    for (uint32_t i = 0; i < 256u; ++i) {
        const uint32_t rgb = dac_ramp(depth, i);
        d->io.wr(vga::kDacWIdx, static_cast<uint8_t>(i));
        (void)d->io.rd(vga::kSrIdx);
        d->io.wr(vga::kDacData, static_cast<uint8_t>((rgb >> 16) & 0xFFu));
        (void)d->io.rd(vga::kSrIdx);
        d->io.wr(vga::kDacData, static_cast<uint8_t>((rgb >> 8) & 0xFFu));
        (void)d->io.rd(vga::kSrIdx);
        d->io.wr(vga::kDacData, static_cast<uint8_t>(rgb & 0xFFu));
        (void)d->io.rd(vga::kSrIdx);
    }
}

void ast_set_start_addr(AstDev* d, uint32_t vram_off) {
    const uint32_t addr = vram_off >> 2;
    d->io.cr(0x0Du, static_cast<uint8_t>(addr & 0xFFu));
    d->io.cr(0x0Cu, static_cast<uint8_t>((addr >> 8) & 0xFFu));
    d->io.cr(kCrStartHi, static_cast<uint8_t>((addr >> 16) & 0xFFu));
}

void ast_program_astdp(AstDev* d, uint32_t w, uint32_t h) {
    if (d->tx != TxChip::kAstDp) return;
    uint8_t idx = 0x09u; // 1024x768 default
    for (const auto& m : kAstDpModes) {
        if (m.w == w && m.h == h) { idx = m.idx; break; }
    }
    d->io.cr(kCrDpMisc0, kCrE0Bpp24);
    d->io.cr(kCrDpMisc1, 0x00u);
    d->io.cr(kCrDpModeIdx, idx);
    d->io.cr_rmw(kCrDpCtrl, static_cast<uint8_t>(~(kCrE3PhySleep | kCrE3VideoEn)), kCrE3VideoEn);
}

void ast_write_cursor_location(AstDev* d) {
    const int32_t sx = d->cursor_x - static_cast<int32_t>(d->cursor_hot_x);
    const int32_t sy = d->cursor_y - static_cast<int32_t>(d->cursor_hot_y);

    uint16_t hw_x = 0, hw_y = 0;
    uint8_t x_off = 0, y_off = 0;
    if (sx < 0) {
        const int32_t neg = -sx;
        x_off = static_cast<uint8_t>(neg < static_cast<int32_t>(kHwcWidth) ? neg : static_cast<int32_t>(kHwcWidth - 1u));
        hw_x = 0u;
    } else {
        hw_x = static_cast<uint16_t>(sx);
    }
    if (sy < 0) {
        const int32_t neg = -sy;
        y_off = static_cast<uint8_t>(neg < static_cast<int32_t>(kHwcHeight) ? neg : static_cast<int32_t>(kHwcHeight - 1u));
        hw_y = 0u;
    } else {
        hw_y = static_cast<uint16_t>(sy);
    }

    if (d->vram && d->cursor_off + kHwcSize + kHwcSigSize <= d->vram_total) {
        auto* sig = reinterpret_cast<volatile uint32_t*>(d->vram + d->cursor_off + kHwcSize);
        sig[kHwcSigX / 4u] = static_cast<uint32_t>(sx);
        sig[kHwcSigY / 4u] = static_cast<uint32_t>(sy);
    }

    d->io.cr(kCrHwcXOff, x_off);
    d->io.cr(kCrHwcYOff, y_off);
    d->io.cr(kCrHwcXLo, static_cast<uint8_t>(hw_x & 0xFFu));
    d->io.cr(kCrHwcXHi, static_cast<uint8_t>((hw_x >> 8) & 0x0Fu));
    d->io.cr(kCrHwcYLo, static_cast<uint8_t>(hw_y & 0xFFu));
    d->io.cr(kCrHwcYHi, static_cast<uint8_t>((hw_y >> 8) & 0x07u));

    const uint8_t ctrl = kCrCbHwc16bpp | (d->cursor_visible ? kCrCbHwcEn : 0u);
    d->io.cr_rmw(kCrHwcCtrl, static_cast<uint8_t>(~(kCrCbHwc16bpp | kCrCbHwcEn)), ctrl);
}

void add_drm_mode(gpu::Vec<abi::DrmModeInfo>& out, const modes::ModeTiming& m, bool preferred, uint32_t cur_w, uint32_t cur_h) {
    for (uint32_t i = 0; i < out.size(); ++i)
        if (out[i].width == m.hdisplay && out[i].height == m.vdisplay) return;
    abi::DrmModeInfo dm{};
    dm.width = m.hdisplay;
    dm.height = m.vdisplay;
    dm.refresh_hz = modes::mode_refresh(m);
    dm.clock_khz = m.clock;
    dm.hsync_start = m.hsync_start;
    dm.hsync_end = m.hsync_end;
    dm.htotal = m.htotal;
    dm.vsync_start = m.vsync_start;
    dm.vsync_end = m.vsync_end;
    dm.vtotal = m.vtotal;
    if (preferred) dm.flags |= abi::kDrmModeFlagPreferred;
    if (m.hdisplay == cur_w && m.vdisplay == cur_h) dm.flags |= abi::kDrmModeFlagCurrent;
    if (m.flags & modes::kModePHSync) dm.flags |= abi::kDrmModeFlagPHSync;
    if (m.flags & modes::kModeNHSync) dm.flags |= abi::kDrmModeFlagNHSync;
    if (m.flags & modes::kModePVSync) dm.flags |= abi::kDrmModeFlagPVSync;
    if (m.flags & modes::kModeNVSync) dm.flags |= abi::kDrmModeFlagNVSync;
    (void)out.push(dm);
}

} // namespace

uint8_t chip_gen(Chip c) {
    switch (c) {
    case Chip::kAst2000: return 1u;
    case Chip::kAst1100:
    case Chip::kAst2100: return 2u;
    case Chip::kAst2150:
    case Chip::kAst2200: return 3u;
    case Chip::kAst1300:
    case Chip::kAst2300: return 4u;
    case Chip::kAst1400:
    case Chip::kAst2400: return 5u;
    case Chip::kAst2500:
    case Chip::kAst2510: return 6u;
    case Chip::kAst2600: return 7u;
    }
    return 5u;
}

const char* chip_name(Chip c) {
    switch (c) {
    case Chip::kAst2000: return "AST2000";
    case Chip::kAst1100: return "AST1100";
    case Chip::kAst2100: return "AST2100";
    case Chip::kAst2150: return "AST2150";
    case Chip::kAst2200: return "AST2200";
    case Chip::kAst1300: return "AST1300";
    case Chip::kAst2300: return "AST2300";
    case Chip::kAst1400: return "AST1400";
    case Chip::kAst2400: return "AST2400";
    case Chip::kAst2500: return "AST2500";
    case Chip::kAst2510: return "AST2510";
    case Chip::kAst2600: return "AST2600";
    }
    return "AST";
}

const char* tx_name(TxChip t) {
    switch (t) {
    case TxChip::kVga:    return "VGA-DAC";
    case TxChip::kSil164: return "SIL164-DVO";
    case TxChip::kDp501:  return "DP501";
    case TxChip::kAstDp:  return "ASTDP";
    }
    return "VGA";
}

Quirks chip_quirks(Chip c) {
    Quirks q{};
    const uint8_t g = chip_gen(c);
    if (g >= 7u) {
        q.mem_req_low = 160u;
        q.mem_req_high = 224u;
        q.hsync_precatch = true;
        q.hsync_add4 = true;
        q.dclk_2500 = true;
    } else if (g >= 6u) {
        q.mem_req_low = 96u;
        q.mem_req_high = 120u;
        q.hsync_precatch = true;
        q.hsync_add4 = false;
        q.dclk_2500 = true;
    } else {
        q.mem_req_low = 0x30u;
        q.mem_req_high = 0x40u;
        q.hsync_precatch = false;
        q.hsync_add4 = false;
        q.dclk_2500 = false;
    }
    return q;
}

bool ast_p2a_read32(AstDev* d, uint32_t ahb_addr, uint32_t& out) {
    const uint32_t base = ahb_addr & kP2aBaseMask;
    w32(d->mmio, kP2aBase, base);
    w32(d->mmio, kP2aProtect, kP2aProtectKey);
    bool synced = false;
    for (uint32_t i = 0; i < 1000u; ++i) {
        if ((r32(d->mmio, kP2aBase) & kP2aBaseMask) == base) { synced = true; break; }
    }
    if (!synced) return false;
    out = r32(d->mmio, kP2aWindow + (ahb_addr & 0xFFFFu));
    return true;
}

void ast_unlock(AstDev* d) {
    if ((d->io.rd(kVgaEnableReg) & kVgaEnableBit) == 0) {
        d->io.wr(kVgaEnableReg, kVgaEnableBit);
        d->io.misc(0x01u);
    }
    d->io.cr(kCrKey, kCrKeyPassword);
    d->io.cr(kCrIoCtrl, kCrA1MmioEn | kCrA1VgaIoDis);
}

void ast_detect_chip(AstDev* d) {
    uint32_t scu_rev = 0xFFFFFFFFu;
    d->use_p2a = false;
    if (d->device == abi::kPciDevAspeedAst2000) {
        const uint8_t crd0 = d->io.cr(kCrSocScratch0);
        const uint8_t crd1 = d->io.cr(kCrSocScratch1);
        if (!(crd0 & 0x80u) || !(crd1 & 0x10u)) {
            const uint32_t p2a04 = r32(d->mmio, kP2aBase);
            if (p2a04 != 0xFFFFFFFFu && p2a04 != 0u) {
                uint32_t scu07c = 0;
                if (ast_p2a_read32(d, kScu07c, scu07c)) {
                    d->use_p2a = true;
                    scu_rev = scu07c & kScu07cBondMask;
                }
            }
        }
    }

    if (d->rev >= 0x50u) {
        d->chip = Chip::kAst2600;
    } else if (d->rev >= 0x40u) {
        d->chip = ((scu_rev & 0x300u) == 0x100u) ? Chip::kAst2510 : Chip::kAst2500;
    } else if (d->rev >= 0x30u) {
        d->chip = ((scu_rev & 0x300u) == 0x100u) ? Chip::kAst1400 : Chip::kAst2400;
    } else if (d->rev >= 0x20u) {
        d->chip = ((scu_rev & 0x300u) == 0x000u) ? Chip::kAst1300 : Chip::kAst2300;
    } else if (d->rev >= 0x10u) {
        switch (scu_rev & 0x300u) {
        case 0x200u: d->chip = Chip::kAst1100; break;
        case 0x100u: d->chip = Chip::kAst2200; break;
        case 0x000u: d->chip = Chip::kAst2150; break;
        default:     d->chip = Chip::kAst2100; break;
        }
    } else {
        d->chip = Chip::kAst2000;
    }

    d->gen = chip_gen(d->chip);
    d->quirks = chip_quirks(d->chip);
    d->support_widescreen = d->gen >= 4u || (d->io.cr(kCrSocScratch0) & kCrD0Widescreen) != 0;
    d->support_fullhd = d->gen >= 5u;
    d->support_wuxga = d->gen >= 6u || (d->io.cr(kCrSocScratch1) & kCrD1Wuxga) != 0;
}

uint32_t ast_detect_vram_size(AstDev* d, uint64_t bar0_map_size) {
    uint32_t sz = 8u << 20;
    switch (d->io.cr(kCrVramSize) & 0x03u) {
    case 0: sz = 8u << 20; break;
    case 1: sz = 16u << 20; break;
    case 2: sz = 32u << 20; break;
    case 3: sz = 64u << 20; break;
    }
    switch (d->io.cr(kCrVramRsrv) & 0x03u) {
    case 1: sz = (sz > (1u << 20)) ? (sz - (1u << 20)) : sz; break;
    case 2: sz = (sz > (2u << 20)) ? (sz - (2u << 20)) : sz; break;
    case 3: sz = (sz > (4u << 20)) ? (sz - (4u << 20)) : sz; break;
    default: break;
    }
    if (bar0_map_size && sz > bar0_map_size) sz = static_cast<uint32_t>(bar0_map_size);
    return sz;
}

void ast_detect_tx_chip(AstDev* d) {
    d->tx = TxChip::kVga;
    if (d->gen >= 4u) {
        switch (d->io.cr(kCrSocScratch1) & kCrD1TxTypeMask) {
        case kCrD1TxSil164:  d->tx = TxChip::kSil164; break;
        case kCrD1TxDp501:
        case kCrD1TxDp501Fw: d->tx = TxChip::kDp501;  break;
        case kCrD1TxAstDp:   d->tx = TxChip::kAstDp;  break;
        default:             d->tx = TxChip::kVga;    break;
        }
    } else if ((d->io.cr(kCrColorMode) & kCrA3DvoEn) != 0) {
        d->tx = TxChip::kSil164;
    }
}

bool ast_compute_dclk(bool is_2500_plus, uint32_t khz, DclkParams& out) {
    if (khz < 10000u || khz > 200000u) return false;
    const DclkEntry* tbl = is_2500_plus ? kDclkTable2500 : kDclkTable2000;
    const size_t n = is_2500_plus ? (sizeof(kDclkTable2500) / sizeof(kDclkTable2500[0]))
                                  : (sizeof(kDclkTable2000) / sizeof(kDclkTable2000[0]));
    uint32_t best_err = 0xFFFFFFFFu;
    size_t best_i = 0;
    for (size_t i = 0; i < n; ++i) {
        const uint32_t err = tbl[i].khz > khz ? tbl[i].khz - khz : khz - tbl[i].khz;
        if (err < best_err) { best_err = err; best_i = i; }
    }
    // Use exact VBIOS table entry if within 1.5%
    if (best_err * 1000u <= khz * 15u) {
        out = tbl[best_i].params;
        return true;
    }
    // Fallback PLL search for AST 24 MHz reference: Fout = 24000 * (num + 2) / ((denum + 2) * post)
    // CRC0 = num (7-bit), CRC1 = ((post_code << 5) | denum), CRBB[7] = 1 (new PLL formula).
    constexpr uint32_t kPostDivs[4] = {1u, 2u, 4u, 8u};
    uint32_t best_pll_err = 0xFFFFFFFFu;
    DclkParams best_p = tbl[best_i].params;
    for (uint32_t pi = 0; pi < 4u; ++pi) {
        for (uint32_t den = 0; den < 32u; ++den) {
            const uint64_t denom = uint64_t{den + 2u} * kPostDivs[pi];
            const uint64_t target_n = (uint64_t{khz} * denom + 12000u) / 24000u;
            if (target_n < 2u || target_n > 129u) continue;
            const uint32_t num = static_cast<uint32_t>(target_n - 2u);
            const uint32_t got = static_cast<uint32_t>((uint64_t{24000u} * (num + 2u)) / denom);
            const uint32_t err = got > khz ? got - khz : khz - got;
            if (err < best_pll_err) {
                best_pll_err = err;
                best_p.param1 = static_cast<uint8_t>(num & 0x7Fu);
                best_p.param2 = static_cast<uint8_t>((pi << 5) | (den & 0x1Fu));
                best_p.param3 = 0x80u;
            }
        }
    }
    out = best_p;
    return true;
}

uint16_t ast_argb8888_to_argb4444(uint32_t px) {
    const uint16_t a = static_cast<uint16_t>((px >> 28) & 0x0Fu);
    const uint16_t r = static_cast<uint16_t>((px >> 20) & 0x0Fu);
    const uint16_t g = static_cast<uint16_t>((px >> 12) & 0x0Fu);
    const uint16_t b = static_cast<uint16_t>((px >> 4) & 0x0Fu);
    return static_cast<uint16_t>((a << 12) | (r << 8) | (g << 4) | b);
}

uint32_t ast_cursor_checksum(const uint16_t* argb4444, uint32_t w, uint32_t h) {
    uint32_t csum = 0;
    const uint32_t one = w & 1u;
    const uint32_t two = w - one;
    for (uint32_t y = 0; y < h; ++y) {
        const uint16_t* row = argb4444 + y * kHwcWidth;
        for (uint32_t x = 0; x < two; x += 2u) {
            const uint32_t word = static_cast<uint32_t>(row[x]) | (static_cast<uint32_t>(row[x + 1u]) << 16);
            csum += word;
        }
        if (one) csum += row[two];
    }
    return csum;
}

bool ast_read_edid(AstDev* d) {
    d->has_edid = false;
    d->edid = modes::EdidInfo{};
    if (d->tx == TxChip::kAstDp) {
        uint8_t raw[128]{};
        if (astdp_read_edid(d, raw) && modes::edid_parse(raw, sizeof(raw), d->edid)) {
            d->has_edid = true;
            d->base.edid_data = d->edid.raw.data();
            d->base.edid_len = d->edid.raw.size();
            return true;
        }
        return false;
    }
    i2c::BitBang bb{};
    edid_ddc_init(bb, &kAstDdcOps, d, "ast-ddc");
    gpu::Vec<uint8_t> raw;
    if (edid_read_all(bb.ad, raw, 2u) && modes::edid_parse(raw.data(), raw.size(), d->edid)) {
        d->has_edid = true;
        d->base.edid_data = d->edid.raw.data();
        d->base.edid_len = d->edid.raw.size();
        return true;
    }
    return false;
}

bool ast_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth) {
    AstDev* d = dev_of(self);
    if (!(self->depths & depth_bit(depth)) || !mode_fits(d, width, height, depth)) return false;

    modes::ModeTiming mt{};
    if (!modes::mode_pick(d->has_edid ? &d->edid : nullptr, width, height, max_clock_khz(d), mt)) {
        if (!modes::mode_dmt(width, height, 60u, false, mt) &&
            !modes::mode_cvt(width, height, 60u, true, mt) &&
            !modes::mode_cvt(width, height, 60u, false, mt))
            return false;
    }
    DclkParams dclk{};
    if (!ast_compute_dclk(d->quirks.dclk_2500, mt.clock, dclk)) return false;

    const uint32_t cpp = depth_bpp(depth) / 8u;
    const uint32_t pitch = ((width * cpp) + 7u) & ~7u;
    const uint32_t offset = pitch >> 3;

    ast_hw_wait_idle(self);
    ast_unlock(d);

    d->io.screen_off(true);
    d->io.seq_reset(true);

    // Standard VGA sequencer / graphics / attribute registers for linear graphics mode
    d->io.sr(0x01u, 0x21u);
    d->io.sr(0x02u, 0x0Fu);
    d->io.sr(0x03u, 0x00u);
    d->io.sr(0x04u, 0x0Eu);

    for (uint8_t i = 0; i < 9u; ++i) {
        constexpr uint8_t kGr[9] = {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x40u, 0x05u, 0x0Fu, 0xFFu};
        d->io.gr(i, kGr[i]);
    }
    for (uint8_t i = 0; i < 16u; ++i) d->io.attr(i, i);
    d->io.attr(0x10u, 0x41u);
    d->io.attr(0x11u, 0x00u);
    d->io.attr(0x12u, 0x0Fu);
    d->io.attr(0x13u, 0x00u);
    d->io.attr(0x14u, 0x00u);
    d->io.attr_enable();

    // Extended CRTC timings (Linux ast_set_crtc_reg)
    const uint32_t precatch = (d->quirks.hsync_precatch && width >= 1920u) ? 40u : 0u;
    uint8_t reg05 = 0, reg07 = 0x10u, reg09 = 0x40u, regAC = 0, regAD = 0, regAE = 0x80u;

    d->io.unlock_crtc();

    uint32_t tmp = (mt.htotal >> 3) - 5u;
    if (tmp & 0x100u) regAC |= 0x01u;
    d->io.cr(0x00u, static_cast<uint8_t>(tmp));

    tmp = (mt.hdisplay >> 3) - 1u;
    if (tmp & 0x100u) regAC |= 0x04u;
    d->io.cr(0x01u, static_cast<uint8_t>(tmp));

    tmp = (mt.hdisplay >> 3) - 1u;
    if (tmp & 0x100u) regAC |= 0x10u;
    d->io.cr(0x02u, static_cast<uint8_t>(tmp));

    tmp = ((mt.htotal >> 3) - 1u) & 0x7Fu;
    if (tmp & 0x20u) reg05 |= 0x80u;
    if (tmp & 0x40u) regAD |= 0x01u;
    d->io.cr(0x03u, static_cast<uint8_t>(0x80u | (tmp & 0x1Fu)));

    tmp = ((mt.hsync_start - precatch) >> 3) - 1u;
    if (tmp & 0x100u) regAC |= 0x40u;
    d->io.cr(0x04u, static_cast<uint8_t>(tmp));

    tmp = (((mt.hsync_end - precatch) >> 3) - 1u) & 0x3Fu;
    if (tmp & 0x20u) regAD |= 0x04u;
    d->io.cr(0x05u, static_cast<uint8_t>(reg05 | (tmp & 0x1Fu)));

    d->io.cr(kCrHExt1, regAC);
    d->io.cr(kCrHExt2, regAD);
    d->io.cr_rmw(kCrHsyncAdd4, 0xFDu, (d->quirks.hsync_add4 && height == 1080u) ? 0x02u : 0x00u);

    tmp = mt.vtotal - 2u;
    if (tmp & 0x100u) reg07 |= 0x01u;
    if (tmp & 0x200u) reg07 |= 0x20u;
    if (tmp & 0x400u) regAE |= 0x01u;
    d->io.cr(0x06u, static_cast<uint8_t>(tmp));

    tmp = mt.vsync_start - 1u;
    if (tmp & 0x100u) reg07 |= 0x04u;
    if (tmp & 0x200u) reg07 |= 0x80u;
    if (tmp & 0x400u) regAE |= 0x08u;
    d->io.cr(0x10u, static_cast<uint8_t>(tmp));

    tmp = (mt.vsync_end - 1u) & 0x3Fu;
    if (tmp & 0x10u) regAE |= 0x20u;
    if (tmp & 0x20u) regAE |= 0x40u;
    d->io.cr(0x11u, static_cast<uint8_t>(0x20u | (tmp & 0x0Fu)));

    tmp = mt.vdisplay - 1u;
    if (tmp & 0x100u) reg07 |= 0x02u;
    if (tmp & 0x200u) reg07 |= 0x40u;
    if (tmp & 0x400u) regAE |= 0x02u;
    d->io.cr(0x12u, static_cast<uint8_t>(tmp));

    tmp = mt.vdisplay - 1u; // vblank start
    if (tmp & 0x100u) reg07 |= 0x08u;
    if (tmp & 0x200u) reg09 |= 0x20u;
    if (tmp & 0x400u) regAE |= 0x04u;
    d->io.cr(0x15u, static_cast<uint8_t>(tmp));

    tmp = mt.vtotal - 1u; // vblank end
    if (tmp & 0x100u) regAE |= 0x10u;
    d->io.cr(0x16u, static_cast<uint8_t>(tmp));

    d->io.cr(0x07u, reg07);
    d->io.cr(0x08u, 0x00u);
    d->io.cr(0x09u, reg09);
    d->io.cr(0x14u, 0x00u);
    d->io.cr(0x17u, 0xC3u);
    d->io.cr(0x18u, 0xFFu);
    d->io.cr(kCrVExt, regAE);
    d->io.cr_rmw(kCrSyncCtrl, 0x3Fu, precatch ? 0x80u : 0x00u);

    // Pitch / Offset
    d->io.cr(0x13u, static_cast<uint8_t>(offset & 0xFFu));
    d->io.cr(kCrOffsetHi, static_cast<uint8_t>((offset >> 8) & 0x3Fu));

    // DPLL
    d->io.cr(kCrDclk1, dclk.param1);
    d->io.cr(kCrDclk2, dclk.param2);
    d->io.cr_rmw(kCrDclk3, 0x0Fu,
                 static_cast<uint8_t>((dclk.param3 & 0xC0u) | ((dclk.param3 & 0x03u) << 4)));

    // Color mode & DVO
    uint8_t cra3 = (d->tx == TxChip::kSil164 || d->tx == TxChip::kDp501) ? kCrA3DvoEn : 0u;
    uint8_t cra8 = 0u;
    uint8_t cr8c = 0u;
    switch (depth) {
    case 8u:  cra3 |= kCrA3Bpp8;  cr8c = kCr8cMode8;  break;
    case 15u: cra3 |= kCrA3Bpp15; cr8c = kCr8cMode15; cra8 = kCrA8GammaEn; break;
    case 16u: cra3 |= kCrA3Bpp16; cr8c = kCr8cMode16; cra8 = kCrA8GammaEn; break;
    default:  cra3 |= kCrA3Bpp32; cr8c = kCr8cMode32; cra8 = kCrA8GammaEn; break;
    }
    d->io.cr_rmw(kCrMemAccess, 0x8Fu, kCrA0Chain4 | kCrA0Linear | kCrA0Segmented);
    d->io.cr_rmw(kCrColorMode, 0x70u, cra3);
    d->io.cr_rmw(kCrGammaCtrl, 0xFDu, cra8);

    // VBIOS scratch registers for BMC iKVM capture
    d->io.cr(kCrScratch8C, cr8c);
    d->io.cr(kCrScratch91, kCrKeyPassword);
    d->io.cr(kCrScratch92, static_cast<uint8_t>(depth));
    d->io.cr(kCrScratch93, static_cast<uint8_t>(mt.clock / 1000u));
    d->io.cr(kCrScratch94, static_cast<uint8_t>(width & 0xFFu));
    d->io.cr(kCrScratch95, static_cast<uint8_t>((width >> 8) & 0xFFu));
    d->io.cr(kCrScratch96, static_cast<uint8_t>(height & 0xFFu));
    d->io.cr(kCrScratch97, static_cast<uint8_t>((height >> 8) & 0xFFu));

    // Memory request thresholds
    d->io.cr(kCrThdHigh, d->quirks.mem_req_high);
    d->io.cr(kCrThdLow, d->quirks.mem_req_low);

    // Sync polarity in MISC
    uint8_t misc = 0x2Fu; // RAM enable, IOSEL, external clock select
    if (mt.flags & modes::kModeNVSync) misc |= 0x80u;
    if (mt.flags & modes::kModeNHSync) misc |= 0x40u;
    d->io.misc(misc);

    ast_set_start_addr(d, 0u);
    ast_load_dac(d, depth);
    ast_program_astdp(d, width, height);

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

void ast_hw_get_modes(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out) {
    AstDev* d = dev_of(self);
    if (d->has_edid) {
        for (uint32_t i = 0; i < d->edid.modes.size(); ++i) {
            const auto& m = d->edid.modes[i];
            if (mode_fits(d, m.hdisplay, m.vdisplay, 32u) && m.clock <= max_clock_khz(d))
                add_drm_mode(out, m, m.preferred, self->width, self->height);
        }
    }
    for (const auto& s : kStdModes) {
        if (!mode_fits(d, s.w, s.h, 32u)) continue;
        modes::ModeTiming mt{};
        if (!modes::mode_dmt(s.w, s.h, s.hz, false, mt)) {
            if (!modes::mode_cvt(s.w, s.h, s.hz, false, mt)) continue;
        }
        if (mt.clock > max_clock_khz(d)) continue;
        add_drm_mode(out, mt, !d->has_edid && s.w == 1024u && s.h == 768u, self->width, self->height);
    }
}

bool ast_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    AstDev* d = dev_of(self);
    if ((vram_off & 3u) != 0 || uint64_t{vram_off} + self->fb_bytes > d->vram_usable) return false;
    ast_hw_wait_idle(self);
    if (vsync) d->io.wait_vretrace();
    ast_set_start_addr(d, vram_off);
    return true;
}

bool ast_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    AstDev* d = dev_of(self);
    if (!d->cursor_ready || !argb64x64 || !d->vram) return false;
    uint16_t buf[kHwcWidth * kHwcHeight];
    for (uint32_t i = 0; i < kHwcWidth * kHwcHeight; ++i)
        buf[i] = ast_argb8888_to_argb4444(argb64x64[i]);
    const uint32_t csum = ast_cursor_checksum(buf, kHwcWidth, kHwcHeight);

    auto* dst = reinterpret_cast<volatile uint16_t*>(d->vram + d->cursor_off);
    for (uint32_t i = 0; i < kHwcWidth * kHwcHeight; ++i) dst[i] = buf[i];

    auto* sig = reinterpret_cast<volatile uint32_t*>(d->vram + d->cursor_off + kHwcSize);
    sig[kHwcSigChecksum / 4u] = csum;
    sig[kHwcSigSizeX / 4u] = kHwcWidth;
    sig[kHwcSigSizeY / 4u] = kHwcHeight;
    sig[kHwcSigHotX / 4u] = hot_x;
    sig[kHwcSigHotY / 4u] = hot_y;

    d->cursor_hot_x = hot_x < kHwcWidth ? hot_x : 0u;
    d->cursor_hot_y = hot_y < kHwcHeight ? hot_y : 0u;

    const uint32_t addr = d->cursor_off >> 3;
    d->io.cr(kCrHwcAddr0, static_cast<uint8_t>(addr & 0xFFu));
    d->io.cr(kCrHwcAddr1, static_cast<uint8_t>((addr >> 8) & 0xFFu));
    d->io.cr(kCrHwcAddr2, static_cast<uint8_t>((addr >> 16) & 0xFFu));
    ast_write_cursor_location(d);
    return true;
}

bool ast_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    AstDev* d = dev_of(self);
    if (!d->cursor_ready) return false;
    d->cursor_x = x;
    d->cursor_y = y;
    d->cursor_visible = visible;
    ast_write_cursor_location(d);
    return true;
}

bool ast_display_init(AstDev* d, uint32_t init_w, uint32_t init_h, uint32_t init_depth) {
    // Reserve top of VRAM for 64x64 ARGB4444 HW cursor + 32-byte signature
    const uint32_t cur_need = kHwcSize + kHwcSigSize;
    if (d->vram_total > cur_need + (256u << 10)) {
        d->cursor_off = (d->vram_total - cur_need) & ~7u;
        d->vram_usable = d->cursor_off & ~4095u;
        d->cursor_ready = true;
    } else {
        d->vram_usable = d->vram_total;
        d->cursor_ready = false;
    }
    d->base.vram_bytes = d->vram_usable;
    d->base.hw_cursor = d->cursor_ready;
    if (d->cursor_ready) {
        d->base.hw_cursor_set = ast_hw_cursor_set;
        d->base.hw_cursor_move = ast_hw_cursor_move;
    }

    (void)ast_read_edid(d);

    uint32_t w = init_w, h = init_h, depth = init_depth;
    if (!w || !h) {
        modes::ModeTiming pref{};
        if (d->has_edid && modes::mode_preferred(d->edid, max_clock_khz(d), pref) &&
            mode_fits(d, pref.hdisplay, pref.vdisplay, 32u)) {
            w = pref.hdisplay;
            h = pref.vdisplay;
        } else {
            w = 1024u;
            h = 768u;
        }
    }
    if (!depth || !(d->base.depths & depth_bit(depth))) depth = 32u;
    if (!ast_hw_set_mode(&d->base, w, h, depth)) {
        return ast_hw_set_mode(&d->base, 1024u, 768u, 32u) || ast_hw_set_mode(&d->base, 640u, 480u, 32u);
    }
    return true;
}

} // namespace fb::ast
