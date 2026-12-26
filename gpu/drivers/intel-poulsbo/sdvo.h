// Intel GMA 500 (Poulsbo) SDVO transmitter (VGA/RGB and DVI/HDMI) and Pipe A display programming
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Documentation: Linux 7.1 drivers/gpu/drm/gma500/{psb_intel_sdvo.c,psb_intel_sdvo_regs.h,psb_intel_display.c,intel_bios.c,intel_gmbus.c}
//                and drivers/gpu/drm/i915/display/intel_sdvo.c (HDMI AVI InfoFrame HBUF write)

#pragma once

#include "abi/drm.h"
#include "core/i2c.h"
#include "drivers/common/edid.h"
#include "drivers/common/mode.h"
#include "drivers/intel-common/display_i915.h"
#include "panel.h"

namespace fb::poulsbo {

// SDVO I2C protocol registers (psb_intel_sdvo_regs.h:106-123)
constexpr uint8_t kSdvoI2cArg0      = 0x07;
constexpr uint8_t kSdvoI2cOpcode    = 0x08;
constexpr uint8_t kSdvoI2cCmdStatus = 0x09;
constexpr uint8_t kSdvoI2cReturn0   = 0x0A;

// SDVO command status codes (psb_intel_sdvo_regs.h:126-132)
constexpr uint8_t kSdvoStatusSuccess       = 0x01;
constexpr uint8_t kSdvoStatusPending       = 0x04;
constexpr uint8_t kSdvoStatusTargetNotSpec = 0x05;

// SDVO command opcodes (psb_intel_sdvo_regs.h)
constexpr uint8_t kSdvoCmdGetDeviceCaps       = 0x02;
constexpr uint8_t kSdvoCmdGetTrainedInputs    = 0x03;
constexpr uint8_t kSdvoCmdSetActiveOutputs    = 0x05;
constexpr uint8_t kSdvoCmdSetInOutMap         = 0x07;
constexpr uint8_t kSdvoCmdGetAttachedDisplays = 0x0B;
constexpr uint8_t kSdvoCmdSetTargetInput      = 0x10;
constexpr uint8_t kSdvoCmdSetTargetOutput     = 0x11;
constexpr uint8_t kSdvoCmdSetInputTimings1    = 0x14;
constexpr uint8_t kSdvoCmdSetInputTimings2    = 0x15;
constexpr uint8_t kSdvoCmdSetOutputTimings1   = 0x16;
constexpr uint8_t kSdvoCmdSetOutputTimings2   = 0x17;
constexpr uint8_t kSdvoCmdGetInputClockRange  = 0x1D;
constexpr uint8_t kSdvoCmdSetClockRateMult    = 0x21;
constexpr uint8_t kSdvoCmdSetControlBusSwitch = 0x7A;
constexpr uint8_t kSdvoCmdSetColorimetry      = 0x8E;
constexpr uint8_t kSdvoCmdSetHbufIndex        = 0x93;
constexpr uint8_t kSdvoCmdGetHbufInfo         = 0x95;
constexpr uint8_t kSdvoCmdSetHbufData         = 0x98;
constexpr uint8_t kSdvoCmdSetHbufTxRate       = 0x9A;
constexpr uint8_t kSdvoCmdGetSuppEncode       = 0x9D;
constexpr uint8_t kSdvoCmdSetEncode           = 0x9F;

// SDVO output flag bits (psb_intel_sdvo_regs.h:31-45)
constexpr uint16_t kSdvoOutTmds0 = 1u << 0;
constexpr uint16_t kSdvoOutRgb0  = 1u << 1;
constexpr uint16_t kSdvoOutTmds1 = 1u << 8;
constexpr uint16_t kSdvoOutRgb1  = 1u << 9;
constexpr uint16_t kSdvoOutTmdsMask = kSdvoOutTmds0 | kSdvoOutTmds1;
constexpr uint16_t kSdvoOutRgbMask  = kSdvoOutRgb0 | kSdvoOutRgb1;

// SDVO clock multiplier, encoding, colorimetry, and HDMI buffer constants
constexpr uint8_t kSdvoMult1x = 1u << 0;
constexpr uint8_t kSdvoMult2x = 1u << 1;
constexpr uint8_t kSdvoMult4x = 1u << 3;
constexpr uint8_t kSdvoEncodeDvi  = 0x00;
constexpr uint8_t kSdvoEncodeHdmi = 0x01;
constexpr uint8_t kSdvoColorimetryRgb256 = 0x00;
constexpr uint8_t kSdvoHbufIndexAvi = 0x01;
constexpr uint8_t kSdvoHbufTxVsync  = 0x02;

// SDVOB/SDVOC register fields (psb_intel_reg.h:401-427)
constexpr uint32_t kSdvoStallSelect   = 1u << 29;
constexpr uint32_t kSdvoBorderEnable  = 1u << 7;
constexpr uint32_t kSdvoAudioEnable   = 1u << 6;
constexpr uint32_t kSdvoPhaseDefault  = 9u << 19; // psb_intel_sdvo.c:1079
constexpr uint32_t kSdvobPreserveMask = (1u << 17) | (1u << 16) | (1u << 14);
constexpr uint32_t kDpllDacP2By5      = 1u << 24; // else by 10 (psb_intel_reg.h:236-237)
constexpr uint32_t kSdvoMultShift     = 4u;       // SDVO_MULTIPLIER_SHIFT_HIRES (psb_intel_reg.h:280)

struct VbtSdvo {
    bool    found = false;
    uint8_t target_addr = 0x70; // 8-bit I2C address (0x70 or 0x72)
    uint8_t i2c_pin = 5;        // GMBUS_PORT_DPB -> GPIOE (0x5020)
    uint8_t ddc_bus = 2;        // SDVO control bus switch bitmask
    uint8_t crt_ddc_pin = 2;    // GMBUS_PORT_VGADDC -> GPIOA (0x5010)
};

struct SdvoCaps {
    uint8_t  vendor_id = 0;
    uint8_t  device_id = 0;
    uint8_t  device_rev = 0;
    uint8_t  ver_major = 0;
    uint8_t  ver_minor = 0;
    uint8_t  inputs_mask = 0;
    bool     stall_support = false;
    uint16_t output_flags = 0;
};

struct SdvoPll {
    uint32_t n = 0, m1 = 0, m2 = 0, p1 = 0, p2 = 0, dot = 0, mult = 1;
};

struct SdvoDtd {
    uint8_t part1[8]{};
    uint8_t part2[8]{};
};

struct SdvoState {
    bool    present = false;
    bool    connected = false;
    bool    enabled = false;
    bool    is_hdmi = false;
    bool    has_hdmi_monitor = false;
    uint8_t target_addr = 0x38; // 7-bit I2C address
    uint8_t ddc_bus = 2;
    uintptr_t i2c_gpio = intel_disp::kRegGpioE;
    uintptr_t crt_ddc_gpio = intel_disp::kRegGpioA;
    uint16_t output_flag = 0;   // active output bit (RGB0/RGB1 or TMDS0/TMDS1)
    uint32_t clock_min_khz = 25000;
    uint32_t clock_max_khz = 165000;
    SdvoCaps caps{};
    abi::ConnectorKind connector = abi::ConnectorKind::kUnknown;
    char     name[12]{};
    ModeTiming active_mode{};
    uint32_t width = 0, height = 0, pitch = 0, scanout_off = 0;
    modes::EdidInfo edid_info{};
    gpu::Vec<uint8_t> edid;
};

// Map GMBUS pin number to Intel GPIO MMIO offset (intel_gmbus.c:171-180)
inline uintptr_t gmbus_pin_gpio(uint8_t pin) {
    switch (pin) {
    case 1: return intel_disp::kRegGpioB;
    case 2: return intel_disp::kRegGpioA;
    case 3: return intel_disp::kRegGpioC;
    case 4: return intel_disp::kRegGpioD;
    case 5: return intel_disp::kRegGpioE;
    case 7: return intel_disp::kRegGpioF;
    default: return 0u;
    }
}

// Parse VBT Block 2 (BDB_GENERAL_DEFINITIONS) for SDVOB child device mapping (intel_bios.c:340-395)
inline bool vbt_sdvo(const uint8_t* rom, size_t len, VbtSdvo& out) {
    out = {};
    size_t at = 0;
    while (at + 32 <= len && __builtin_memcmp(rom + at, "$VBT", 4) != 0) ++at;
    if (at + 32 > len) return false;
    const uint8_t* v = rom + at;
    const size_t off = static_cast<size_t>(v[28]) | size_t{v[29]} << 8 | size_t{v[30]} << 16 | size_t{v[31]} << 24;
    if (off >= len - at || len - at - off < 22 || __builtin_memcmp(v + off, "BIOS_DATA_BLOCK", 15) != 0) return false;
    size_t blen = 0;
    const uint8_t* def = vbt_block(v + off, len - at - off, 2, blen);
    if (!def || blen < 5) return false;
    if (def[0] >= 1 && def[0] <= 7 && gmbus_pin_gpio(def[0])) out.crt_ddc_pin = def[0];
    const size_t dev_sz = def[4];
    if (dev_sz < 20 || blen < 5 + dev_sz) return false;
    const size_t count = (blen - 5) / dev_sz;
    for (size_t i = 0; i < count; ++i) {
        const uint8_t* c = def + 5 + i * dev_sz;
        const uint16_t dev_type = static_cast<uint16_t>(c[2] | (c[3] << 8));
        const uint8_t dvo_port = c[16], i2c_pin = c[17], target_addr = c[18], ddc_pin = c[19];
        if (!dev_type || dvo_port != 1) continue; // DEVICE_PORT_DVOB == 1
        if (target_addr != 0x70 && target_addr != 0x72) continue;
        out.found = true;
        out.target_addr = target_addr;
        if (gmbus_pin_gpio(i2c_pin)) out.i2c_pin = i2c_pin;
        const uint8_t bus = static_cast<uint8_t>((ddc_pin & 0xF0u) >> 4);
        if (bus >= 1 && bus <= 3) out.ddc_bus = static_cast<uint8_t>(1u << bus);
        return true;
    }
    return false;
}

inline uint32_t sdvo_pixel_multiplier(uint32_t clock_khz) {
    if (clock_khz >= 100000u) return 1u;
    if (clock_khz >= 50000u) return 2u;
    return 4u;
}

// Closest dividers within INTEL_LIMIT_I9XX_SDVO_DAC (psb_intel_display.c:28-38)
inline bool sdvo_pll(uint32_t clock_khz, SdvoPll& out) {
    if (clock_khz < 20000u || clock_khz > 200000u) return false;
    const uint32_t mult = sdvo_pixel_multiplier(clock_khz);
    const uint32_t adj = clock_khz * mult;
    const uint32_t p2 = adj >= 200000u ? 5u : 10u;
    uint32_t best = adj / 50u + 1u;
    for (uint32_t m1 = 8; m1 <= 18; ++m1)
        for (uint32_t m2 = 3; m2 <= 7 && m2 < m1; ++m2)
            for (uint32_t n = 1; n <= 6; ++n) {
                const uint32_t m = 5u * (m1 + 2u) + m2 + 2u, vco = kPanelRefKhz * m / (n + 2u);
                if (m < 70 || m > 120 || vco < 1400000u || vco > 2800000u) continue;
                for (uint32_t p1 = 1; p1 <= 8; ++p1) {
                    const uint32_t p = p1 * p2;
                    if (p < 5 || p > 80) continue;
                    const uint32_t dot = vco / p, err = dot > adj ? dot - adj : adj - dot;
                    if (err >= best) continue;
                    best = err;
                    out = {n, m1, m2, p1, p2, dot, mult};
                }
            }
    return best <= adj / 50u;
}

// Encode ModeTiming into SDVO 16-byte DTD (psb_intel_sdvo.c:753-800)
inline void sdvo_dtd_from_mode(const ModeTiming& m, SdvoDtd& dtd) {
    dtd = {};
    const uint16_t h_blank = static_cast<uint16_t>(m.htotal - m.hdisplay);
    const uint16_t v_blank = static_cast<uint16_t>(m.vtotal - m.vdisplay);
    const uint16_t h_sync_off = static_cast<uint16_t>(m.hsync_start - m.hdisplay);
    const uint16_t h_sync_len = static_cast<uint16_t>(m.hsync_end - m.hsync_start);
    const uint16_t v_sync_off = static_cast<uint16_t>(m.vsync_start - m.vdisplay);
    const uint16_t v_sync_len = static_cast<uint16_t>(m.vsync_end - m.vsync_start);
    const uint16_t clk10 = static_cast<uint16_t>(m.clock / 10u);

    dtd.part1[0] = static_cast<uint8_t>(clk10 & 0xFFu);
    dtd.part1[1] = static_cast<uint8_t>(clk10 >> 8);
    dtd.part1[2] = static_cast<uint8_t>(m.hdisplay & 0xFFu);
    dtd.part1[3] = static_cast<uint8_t>(h_blank & 0xFFu);
    dtd.part1[4] = static_cast<uint8_t>((((m.hdisplay >> 8) & 0x0Fu) << 4) | ((h_blank >> 8) & 0x0Fu));
    dtd.part1[5] = static_cast<uint8_t>(m.vdisplay & 0xFFu);
    dtd.part1[6] = static_cast<uint8_t>(v_blank & 0xFFu);
    dtd.part1[7] = static_cast<uint8_t>((((m.vdisplay >> 8) & 0x0Fu) << 4) | ((v_blank >> 8) & 0x0Fu));

    dtd.part2[0] = static_cast<uint8_t>(h_sync_off & 0xFFu);
    dtd.part2[1] = static_cast<uint8_t>(h_sync_len & 0xFFu);
    dtd.part2[2] = static_cast<uint8_t>(((v_sync_off & 0x0Fu) << 4) | (v_sync_len & 0x0Fu));
    dtd.part2[3] = static_cast<uint8_t>(((h_sync_off & 0x300u) >> 2) | ((h_sync_len & 0x300u) >> 4) |
                                        ((v_sync_off & 0x30u) >> 2) | ((v_sync_len & 0x30u) >> 4));
    uint8_t flags = 0x18u;
    if (m.flags & modes::kModePHSync) flags |= 0x02u;
    if (m.flags & modes::kModePVSync) flags |= 0x04u;
    dtd.part2[4] = flags;
    dtd.part2[5] = 0u;
    dtd.part2[6] = static_cast<uint8_t>(v_sync_off & 0xC0u);
    dtd.part2[7] = 0u;
}

// Build 17-byte CEA-861 AVI InfoFrame for HDMI RGB output
inline void sdvo_build_avi_infoframe(const ModeTiming& m, uint8_t out[17]) {
    for (int i = 0; i < 17; ++i) out[i] = 0;
    uint8_t aspect = 0;
    const uint8_t vic = modes::mode_cea_vic(m, &aspect);
    out[0] = 0x82u; // AVI InfoFrame type
    out[1] = 0x02u; // version 2
    out[2] = 0x0Du; // payload length 13
    out[4] = 0x10u; // RGB, Active Format Information present
    out[5] = static_cast<uint8_t>(((aspect & 3u) << 4) | 0x08u); // picture aspect + same active format
    out[7] = vic;
    uint8_t sum = 0;
    for (int i = 0; i < 17; ++i) sum = static_cast<uint8_t>(sum + out[i]);
    out[3] = static_cast<uint8_t>(-sum);
}

inline bool sdvo_read_byte(i2c::Adapter& ad, uint8_t addr, uint8_t reg, uint8_t& val) {
    i2c::Msg msgs[2] = {
        {addr, 0, 1, &reg},
        {addr, abi::kI2cMsgRead, 1, &val},
    };
    return i2c::transfer(ad, msgs, 2) == 2;
}

// Write SDVO command args backwards to ARG_0..ARG_N, opcode to OPCODE, then read status (psb_intel_sdvo.c:452-505)
inline bool sdvo_write_cmd(i2c::Adapter& ad, uint8_t addr, uint8_t cmd, const uint8_t* args, size_t args_len) {
    if (args_len > 8u) return false;
    uint8_t buf[18]{};
    uint8_t status = kSdvoI2cCmdStatus;
    i2c::Msg msgs[11]{};
    size_t i = 0;
    for (; i < args_len; ++i) {
        buf[2 * i]     = static_cast<uint8_t>(kSdvoI2cArg0 - i);
        buf[2 * i + 1] = args[i];
        msgs[i] = {addr, 0, 2, buf + 2 * i};
    }
    buf[2 * i]     = kSdvoI2cOpcode;
    buf[2 * i + 1] = cmd;
    msgs[i]     = {addr, 0, 2, buf + 2 * i};
    msgs[i + 1] = {addr, 0, 1, &status};
    msgs[i + 2] = {addr, abi::kI2cMsgRead, 1, &status};
    return i2c::transfer(ad, msgs, i + 3) == static_cast<int32_t>(i + 3);
}

template <class Io>
inline bool sdvo_read_response(Io& io, i2c::Adapter& ad, uint8_t addr, uint8_t* resp, size_t resp_len) {
    uint8_t status = 0;
    if (!sdvo_read_byte(ad, addr, kSdvoI2cCmdStatus, status)) return false;
    for (int retry = 0; retry < 5 && (status == kSdvoStatusPending || status == kSdvoStatusTargetNotSpec); ++retry) {
        io.delay_us(15);
        if (!sdvo_read_byte(ad, addr, kSdvoI2cCmdStatus, status)) return false;
    }
    if (status != kSdvoStatusSuccess) return false;
    for (size_t i = 0; i < resp_len; ++i) {
        if (!sdvo_read_byte(ad, addr, static_cast<uint8_t>(kSdvoI2cReturn0 + i), resp[i])) return false;
    }
    return true;
}

template <class Io>
inline bool sdvo_set_value(Io& io, i2c::Adapter& ad, uint8_t addr, uint8_t cmd, const uint8_t* data, size_t len) {
    return sdvo_write_cmd(ad, addr, cmd, data, len) && sdvo_read_response(io, ad, addr, nullptr, 0);
}

template <class Io>
inline bool sdvo_get_value(Io& io, i2c::Adapter& ad, uint8_t addr, uint8_t cmd, uint8_t* out, size_t len) {
    return sdvo_write_cmd(ad, addr, cmd, nullptr, 0) && sdvo_read_response(io, ad, addr, out, len);
}

// I2C proxy adapter that issues SET_CONTROL_BUS_SWITCH immediately before every DDC transaction (psb_intel_sdvo.c:2402)
struct SdvoDdcProxy {
    i2c::Adapter* bus = nullptr;
    uint8_t target_addr = 0x38;
    uint8_t ddc_bus = 2;
    i2c::Adapter ad{};
};

inline int32_t sdvo_ddc_proxy_xfer(i2c::Adapter& ad, i2c::Msg* msgs, size_t n) {
    auto* p = static_cast<SdvoDdcProxy*>(ad.priv);
    if (!p || !p->bus) return abi::kErrIo;
    if (!sdvo_write_cmd(*p->bus, p->target_addr, kSdvoCmdSetControlBusSwitch, &p->ddc_bus, 1)) return abi::kErrIo;
    return i2c::transfer(*p->bus, msgs, n);
}

inline constexpr i2c::AdapterOps kSdvoDdcProxyOps = {sdvo_ddc_proxy_xfer, nullptr};

inline void sdvo_ddc_proxy_init(SdvoDdcProxy& proxy, i2c::Adapter& bus, uint8_t target_addr, uint8_t ddc_bus) {
    proxy = {};
    proxy.bus = &bus;
    proxy.target_addr = target_addr;
    proxy.ddc_bus = ddc_bus;
    proxy.ad.ops = &kSdvoDdcProxyOps;
    proxy.ad.priv = &proxy;
    proxy.ad.hw_func = abi::kI2cFuncI2c;
    proxy.ad.retries = 1;
    proxy.ad.detect = false;
}

// Write SDVOB and SDVOC twice per hardware/BIOS requirement (psb_intel_sdvo.c:232-256)
template <class Io>
inline void sdvo_write_sdvob(Io& io, uint32_t val) {
    const uint32_t cval = io.rd(intel_disp::kRegSdvoc);
    for (int i = 0; i < 2; ++i) {
        io.wr(intel_disp::kRegSdvob, val);
        (void)io.rd(intel_disp::kRegSdvob);
        io.wr(intel_disp::kRegSdvoc, cval);
        (void)io.rd(intel_disp::kRegSdvoc);
    }
}

template <class Io>
inline bool sdvo_write_avi_infoframe(Io& io, i2c::Adapter& ad, uint8_t addr, const ModeTiming& m) {
    uint8_t frame[17]{};
    sdvo_build_avi_infoframe(m, frame);
    const uint8_t idx[2] = {kSdvoHbufIndexAvi, 0};
    if (!sdvo_set_value(io, ad, addr, kSdvoCmdSetHbufIndex, idx, 2)) return false;
    uint8_t hbuf_sz = 0;
    if (!sdvo_get_value(io, ad, addr, kSdvoCmdGetHbufInfo, &hbuf_sz, 1) || hbuf_sz < sizeof(frame)) return false;
    for (size_t off = 0; off < hbuf_sz; off += 8) {
        uint8_t chunk[8]{};
        for (size_t k = 0; k < 8 && off + k < sizeof(frame); ++k) chunk[k] = frame[off + k];
        if (!sdvo_set_value(io, ad, addr, kSdvoCmdSetHbufData, chunk, 8)) return false;
    }
    const uint8_t rate = kSdvoHbufTxVsync;
    return sdvo_set_value(io, ad, addr, kSdvoCmdSetHbufTxRate, &rate, 1);
}

// Probe SDVO transmitter capabilities and output type (VGA vs DVI/HDMI) on i2c adapter `ad`
template <class Io>
inline bool sdvo_probe(Io& io, i2c::Adapter& ad, SdvoState& s) {
    s.present = false;
    uint8_t raw[8]{};
    if (!sdvo_get_value(io, ad, s.target_addr, kSdvoCmdGetDeviceCaps, raw, 8)) return false;
    s.caps.vendor_id    = raw[0];
    s.caps.device_id    = raw[1];
    s.caps.device_rev   = raw[2];
    s.caps.ver_major    = raw[3];
    s.caps.ver_minor    = raw[4];
    s.caps.inputs_mask  = static_cast<uint8_t>(raw[5] & 0x03u);
    s.caps.stall_support = (raw[5] & 0x40u) != 0;
    s.caps.output_flags = static_cast<uint16_t>(raw[6] | (raw[7] << 8));

    const uint16_t fl = s.caps.output_flags;
    if (fl & kSdvoOutTmdsMask) {
        s.output_flag = (fl & kSdvoOutTmds0) ? kSdvoOutTmds0 : kSdvoOutTmds1;
        uint8_t enc[2]{};
        const uint8_t out_arg[2] = {static_cast<uint8_t>(s.output_flag & 0xFFu), static_cast<uint8_t>(s.output_flag >> 8)};
        (void)sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetTargetOutput, out_arg, 2);
        s.is_hdmi = sdvo_get_value(io, ad, s.target_addr, kSdvoCmdGetSuppEncode, enc, 2) && (enc[0] || enc[1]);
        s.connector = s.is_hdmi ? abi::ConnectorKind::kHdmi : abi::ConnectorKind::kDvi;
        const char* nm = s.is_hdmi ? "HDMI-1" : "DVI-1";
        for (size_t i = 0; i < sizeof(s.name) && nm[i]; ++i) s.name[i] = nm[i];
    } else if (fl & kSdvoOutRgbMask) {
        s.output_flag = (fl & kSdvoOutRgb0) ? kSdvoOutRgb0 : kSdvoOutRgb1;
        s.is_hdmi = false;
        s.connector = abi::ConnectorKind::kVga;
        const char* nm = "VGA-1";
        for (size_t i = 0; i < sizeof(s.name) && nm[i]; ++i) s.name[i] = nm[i];
    } else {
        return false;
    }

    const uint8_t in0[2] = {0, 0};
    if (sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetTargetInput, in0, 2)) {
        uint8_t rng[4]{};
        if (sdvo_get_value(io, ad, s.target_addr, kSdvoCmdGetInputClockRange, rng, 4)) {
            const uint32_t mn = static_cast<uint32_t>(rng[0] | (rng[1] << 8)) * 10u;
            const uint32_t mx = static_cast<uint32_t>(rng[2] | (rng[3] << 8)) * 10u;
            if (mn >= 15000u && mx > mn && mx <= 400000u) s.clock_min_khz = mn, s.clock_max_khz = mx;
        }
    }
    s.present = true;
    return true;
}

// Detect attached sink and read EDID over SDVO DDC proxy (with fallback DDC buses and optional analog CRT DDC)
template <class Io>
inline bool sdvo_detect(Io& io, i2c::Adapter& sdvo_ad, i2c::Adapter* crt_ddc, SdvoState& s) {
    s.connected = false;
    s.has_hdmi_monitor = false;
    s.edid.clear();
    s.edid_info = {};
    if (!s.present) return false;

    uint8_t resp[2]{};
    if (!sdvo_get_value(io, sdvo_ad, s.target_addr, kSdvoCmdGetAttachedDisplays, resp, 2)) return false;
    const uint16_t attached = static_cast<uint16_t>(resp[0] | (resp[1] << 8));
    if ((attached & s.output_flag) == 0) return false;

    auto try_ddc = [&](uint8_t bus) -> bool {
        SdvoDdcProxy proxy;
        sdvo_ddc_proxy_init(proxy, sdvo_ad, s.target_addr, bus);
        gpu::Vec<uint8_t> raw;
        modes::EdidInfo info;
        if (!edid_read_all(proxy.ad, raw, 2) || !modes::edid_parse(raw.data(), raw.size(), info) || !info.valid) return false;
        s.ddc_bus = bus;
        s.edid = static_cast<gpu::Vec<uint8_t>&&>(raw);
        s.edid_info = static_cast<modes::EdidInfo&&>(info);
        return true;
    };

    bool got_edid = try_ddc(s.ddc_bus);
    if (!got_edid) {
        static constexpr uint8_t kBuses[] = {2u, 4u, 8u};
        for (uint8_t b : kBuses) {
            if (b != s.ddc_bus && try_ddc(b)) { got_edid = true; break; }
        }
    }
    if (!got_edid && crt_ddc) {
        gpu::Vec<uint8_t> raw;
        modes::EdidInfo info;
        if (edid_read_all(*crt_ddc, raw, 2) && modes::edid_parse(raw.data(), raw.size(), info) && info.valid) {
            s.edid = static_cast<gpu::Vec<uint8_t>&&>(raw);
            s.edid_info = static_cast<modes::EdidInfo&&>(info);
            got_edid = true;
        }
    }

    const bool digital_port = (s.output_flag & kSdvoOutTmdsMask) != 0;
    if (got_edid) {
        if (digital_port && !s.edid_info.digital) return false;
        if (!digital_port && s.edid_info.digital) return false;
        s.connected = true;
        s.has_hdmi_monitor = s.is_hdmi && s.edid_info.hdmi;
        return true;
    }
    // Analog VGA monitors/adapters without DDC still report connected when SDVO senses load.
    s.connected = !digital_port;
    return s.connected;
}

// Disable SDVOB and Pipe A cleanly without disturbing Pipe B / LVDS
template <class Io>
inline void sdvo_pipe_a_disable(Io& io, i2c::Adapter& ad, SdvoState& s) {
    using namespace intel_disp;
    if (s.present) {
        const uint8_t zero[2] = {0, 0};
        (void)sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetActiveOutputs, zero, 2);
    }
    const uint32_t sdvob = io.rd(kRegSdvob);
    if (sdvob & kSdvoEnable) sdvo_write_sdvob(io, sdvob & ~kSdvoEnable);
    if (io.rd(kRegDspACntr) & kDspPlaneEnable) {
        io.wr(kRegDspACntr, 0);
        io.wr(kRegDspAAddr, 0);
        io.delay_us(20000);
    }
    if (io.rd(kRegPipeAConf) & kPipeConfEnable) {
        io.wr(kRegPipeAConf, 0);
        (void)wait_bit(io, kRegPipeAConf, kPipeConfState, false, 100);
    }
    const uint32_t dplla = io.rd(kRegDpllA);
    if (dplla & kDpllVcoEnable) {
        io.wr(kRegDpllA, dplla & ~kDpllVcoEnable);
        (void)io.rd(kRegDpllA);
    }
    s.enabled = false;
    s.width = s.height = s.pitch = s.scanout_off = 0;
    s.active_mode = {};
}

// Program Pipe A + SDVOB transmitter (VGA or DVI/HDMI) at `mode` without touching Pipe B / LVDS
template <class Io>
inline bool sdvo_pipe_a_set(Io& io, i2c::Adapter& ad, SdvoState& s, const ModeTiming& mode,
                            uint32_t pitch, uint32_t vram_off) {
    using namespace intel_disp;
    if (!s.present || !mode.hdisplay || !mode.vdisplay || !mode.clock) return false;
    SdvoPll pll{};
    if (!sdvo_pll(mode.clock, pll)) return false;

    const uint32_t min_stride = ((mode.hdisplay + 15u) & ~15u) * 4u;
    if (pitch && pitch < mode.hdisplay * 4u) return false;
    const uint32_t stride = pitch ? ((pitch + 63u) & ~63u) : min_stride;

    // 1. Quiet SDVOB, Plane A, and Pipe A cleanly.
    const uint8_t zero[2] = {0, 0};
    (void)sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetActiveOutputs, zero, 2);
    const uint32_t orig_sdvob = io.rd(kRegSdvob);
    if (orig_sdvob & kSdvoEnable) sdvo_write_sdvob(io, orig_sdvob & ~kSdvoEnable);
    io.wr(kRegVgaCntrl, kVgaDispDisable);
    if (io.rd(kRegDspACntr) & kDspPlaneEnable) {
        io.wr(kRegDspACntr, 0);
        io.wr(kRegDspAAddr, 0);
        io.delay_us(20000);
    }
    if (io.rd(kRegPipeAConf) & kPipeConfEnable) {
        io.wr(kRegPipeAConf, 0);
        (void)wait_bit(io, kRegPipeAConf, kPipeConfState, false, 100);
        io.delay_us(20000);
    }

    // 2. Program DPLL A (96 MHz DREFCLK, SDVO/DAC serial mode, pixel multiplier in DPLL).
    const uint32_t fp = (pll.n << 16) | (pll.m1 << 8) | pll.m2;
    const uint32_t dpll = kDpllVgaModeDis | kDpllModeDacSerial | kDpllDvoHighSpeed |
                          ((pll.mult - 1u) << kSdvoMultShift) |
                          ((1u << (pll.p1 - 1u)) << 16) | (pll.p2 == 5u ? kDpllDacP2By5 : 0u);
    io.wr(kRegFpa0, fp);
    io.wr(kRegFpa1, fp);
    io.wr(kRegDpllA, dpll);
    (void)io.rd(kRegDpllA);
    io.delay_us(150);
    for (int i = 0; i < 2; ++i) {
        io.wr(kRegDpllA, dpll | kDpllVcoEnable);
        (void)io.rd(kRegDpllA);
        io.delay_us(150);
    }

    // 3. Program Pipe A timings, source size, and linear palette.
    io.wr(kRegHTotalA, (mode.htotal - 1u) << 16 | (mode.hdisplay - 1u));
    io.wr(kRegHBlankA, (mode.htotal - 1u) << 16 | (mode.hdisplay - 1u));
    io.wr(kRegHSyncA,  (mode.hsync_end - 1u) << 16 | (mode.hsync_start - 1u));
    io.wr(kRegVTotalA, (mode.vtotal - 1u) << 16 | (mode.vdisplay - 1u));
    io.wr(kRegVBlankA, (mode.vtotal - 1u) << 16 | (mode.vdisplay - 1u));
    io.wr(kRegVSyncA,  (mode.vsync_end - 1u) << 16 | (mode.vsync_start - 1u));
    io.wr(kRegPipeASrc, (mode.hdisplay - 1u) << 16 | (mode.vdisplay - 1u));
    io.wr(kRegDspASize, (mode.vdisplay - 1u) << 16 | (mode.hdisplay - 1u));
    io.wr(kRegDspAPos, 0);
    for (uint32_t i = 0; i < 256u; ++i) io.wr(kRegPaletteA + i * 4u, (i << 16) | (i << 8) | i);

    // 4. Configure SDVO transmitter over I2C (input->output map, timings, HDMI/DVI encoding, clock mult).
    const uint8_t map[4] = {
        static_cast<uint8_t>(s.output_flag & 0xFFu), static_cast<uint8_t>(s.output_flag >> 8), 0, 0
    };
    const uint8_t out_arg[2] = {map[0], map[1]};
    const uint8_t in0[2] = {0, 0};
    SdvoDtd dtd{};
    sdvo_dtd_from_mode(mode, dtd);

    if (!sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetInOutMap, map, 4)) return false;
    if (!sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetTargetOutput, out_arg, 2)) return false;
    if (!sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetOutputTimings1, dtd.part1, 8)) return false;
    if (!sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetOutputTimings2, dtd.part2, 8)) return false;
    if (!sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetTargetInput, in0, 2)) return false;

    if (s.output_flag & kSdvoOutTmdsMask) {
        if (s.has_hdmi_monitor) {
            const uint8_t enc = kSdvoEncodeHdmi, col = kSdvoColorimetryRgb256;
            (void)sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetEncode, &enc, 1);
            (void)sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetColorimetry, &col, 1);
            (void)sdvo_write_avi_infoframe(io, ad, s.target_addr, mode);
        } else {
            const uint8_t enc = kSdvoEncodeDvi;
            (void)sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetEncode, &enc, 1);
        }
    }
    if (!sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetInputTimings1, dtd.part1, 8)) return false;
    if (!sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetInputTimings2, dtd.part2, 8)) return false;

    const uint8_t rate = pll.mult == 1u ? kSdvoMult1x : (pll.mult == 2u ? kSdvoMult2x : kSdvoMult4x);
    if (!sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetClockRateMult, &rate, 1)) return false;

    // 5. Enable Pipe A, Plane A, and SDVOB port on Pipe A (bit 30 cleared = Pipe A).
    io.wr(kRegPipeAConf, kPipeConfEnable);
    (void)io.rd(kRegPipeAConf);
    io.delay_us(20000);
    io.wr(kRegDspArb, 0x3F3Eu);
    io.wr(kRegDspAStride, stride);
    io.wr(kRegDspACntr, kDspPlaneEnable | kDspPlaneGammaEn | kDspPlaneBgrx888);
    io.wr(kRegDspAAddr, vram_off);
    (void)io.rd(kRegDspAAddr);

    uint32_t sdvob = (orig_sdvob & kSdvobPreserveMask) | kSdvoEnable | kSdvoPhaseDefault | kSdvoBorderEnable;
    if (s.caps.stall_support && (dtd.part2[5] & 1u)) sdvob |= kSdvoStallSelect;
    sdvo_write_sdvob(io, sdvob);

    // Wait two frames for SDVO input training, then enable the output pins.
    io.delay_us(35000);
    uint8_t trained = 0;
    (void)sdvo_get_value(io, ad, s.target_addr, kSdvoCmdGetTrainedInputs, &trained, 1);
    if (!sdvo_set_value(io, ad, s.target_addr, kSdvoCmdSetActiveOutputs, out_arg, 2)) return false;

    s.enabled = true;
    s.active_mode = mode;
    s.width = mode.hdisplay;
    s.height = mode.vdisplay;
    s.pitch = stride;
    s.scanout_off = vram_off;
    return true;
}

} // namespace fb::poulsbo
