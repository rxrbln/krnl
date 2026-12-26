// Synopsys DesignWare HDMI 1.4 transmitter: DDC, hot plug, frame composer, video path, sound and Synopsys 3D TX PHY
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Registers and sequences documented by Linux drivers/gpu/drm/bridge/synopsys/dw-hdmi{.c,.h,-i2s-audio.c}. The SoC driver says how
// the byte registers are wired to the bus and gives the PHY values of its board.

#pragma once

#include "core/i2c.h"
#include "drivers/common/mode.h"

namespace fb::dw_hdmi {

// Registers are 8 bits wide and numbered consecutively; the bus wiring is up to the accessors.
struct Regs {
    uintptr_t base = 0;
    uint8_t (*read)(uintptr_t base, uint32_t reg) = nullptr;
    void (*write)(uintptr_t base, uint32_t reg, uint8_t v) = nullptr;

    uint8_t r(uint32_t reg) const { return read(base, reg); }
    void w(uint32_t reg, uint32_t v) const { write(base, reg, static_cast<uint8_t>(v)); }
    void mod(uint32_t reg, uint32_t mask, uint32_t v) const { w(reg, (r(reg) & ~mask) | (v & mask)); }
};

// Video input mapping, clock gates, software resets and color converter path, for drivers with a PHY of their own
inline constexpr uint32_t kTxInvid0 = 0x0200, kMcClkdis = 0x4001, kMcSwrstz = 0x4002, kMcFlowctrl = 0x4004;

inline constexpr uint8_t kPhy3dTx = 0xf2, kPhy3dTxHeac = 0xe2; // Id::phy

struct Id {
    uint16_t version = 0; // 0x130a: 1.30a
    uint8_t product0 = 0, product1 = 0, phy = 0;
    bool transmitter() const { return product0 == 0xa0 && (product1 & 0x3f) == 0x01; }
};
Id identify(const Regs& r);

// PHY registers of one pixel clock, 3D TX PHY (Linux struct dw_hdmi_mpll_config, dw_hdmi_curr_ctrl, dw_hdmi_phy_config)
struct PhyValues {
    uint16_t cpce, gmp, current, symbol, term, vlevel;
};

// The transmitter as an I2C bus with the monitor's EDID; it can address DDC devices only through a register pointer.
struct Ddc {
    Regs regs;
    i2c::Adapter ad;
};

void mute_interrupts(const Regs& r); // everything is polled
void ddc_init(Ddc& d, const Regs& r, const char* driver);
void hpd_init(const Regs& r);
bool hpd(const Regs& r); // a powered monitor is connected

bool mode_ok(const modes::ModeTiming& m); // fits the frame composer
// Timings and sync polarities of the frame composer, HDMI or DVI framing
void frame_composer(const Regs& r, const modes::ModeTiming& m, bool hdmi);
// RGB 4:4:4 with 8 bits per channel from the video port, data 0 in the blanking
void video_port_rgb888(const Regs& r);

// CEA formats but 640x480 have limited range RGB by default (CEA-861, Linux drm_default_rgb_quant_range)
bool limited_range(const modes::ModeTiming& m, bool hdmi);

// Whole setup for a running pixel clock; false when the PHY does not lock.
bool enable(const Regs& r, const Id& id, const modes::ModeTiming& m, bool hdmi, const PhyValues& phy);
void disable(const Regs& r); // PHY off, no TMDS output
bool phy_locked(const Regs& r);

// Sound from an I2S master that sends 16 bits in slots of 32, stereo on the first data line. enable() and disable() turn it off.
bool audio_input_i2s(const Regs& r); // the transmitter was built with it
bool audio_on(const Regs& r, uint32_t rate, uint32_t tmds_khz); // false for a rate that it does not have
void audio_off(const Regs& r);

} // namespace fb::dw_hdmi
