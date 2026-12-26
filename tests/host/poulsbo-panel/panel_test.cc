// LVDS panel of the GMA 500: video BIOS table, PLL, and the order of a mode set on a model of the display block
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-poulsbo/gtt.h"
#include "drivers/intel-poulsbo/panel.h"
#include "drivers/intel-poulsbo/sdvo.h"
#include "gpu/drivers/nvidia-tegra/test/host_alloc.h"
#include "tests/host/edid_build.h"

#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>


namespace {
using namespace fb::intel_disp;
using namespace fb::poulsbo;
using Timing = fb::modes::ModeTiming;

unsigned g_passed = 0, g_failed = 0;
#define CHECK(c) ((c) ? void(++g_passed) : (++g_failed, void(std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c))))

struct Model {
    std::map<uintptr_t, uint32_t> r;
    uint64_t us = 0, power_at = 0;
    unsigned pll_starts = 0, power_cycles = 0;
    bool on(uintptr_t reg) { return r[reg] >> 31; }
    uint32_t rd(uintptr_t reg) {
        if (reg == kRegPpStatus) { // the panel follows its power request after 200 ms
            if (us >= power_at) r[reg] = r[kRegPpControl] & 1u ? r[reg] | kPpStatusOn : r[reg] & ~kPpStatusOn;
        }
        if (reg == kRegPipeBConf) return r[reg] | (on(reg) ? kPipeConfState : 0u);
        if (reg == kRegPipeAConf) return r[reg] | (on(reg) ? kPipeConfState : 0u);
        return r[reg];
    }
    void wr(uintptr_t reg, uint32_t v) {
        const uint32_t old = r[reg];
        const bool pipe = on(kRegPipeBConf), lit = rd(kRegPpStatus) >> 31;
        switch (reg) {
        case kRegDpllB: case kRegFpb0: case kRegFpb1: case kRegHTotalB: case kRegHBlankB: case kRegHSyncB:
        case kRegVTotalB: case kRegVBlankB: case kRegVSyncB: case kRegLvds:
            CHECK(!pipe && !lit);
            if (reg == kRegDpllB && v >> 31 && !(old >> 31)) ++pll_starts, CHECK(on(kRegLvds) && (r[kRegLvds] >> 8 & 3) == 3);
            if ((reg == kRegFpb0 || reg == kRegLvds) && v != old) CHECK(reg == kRegFpb0 || !on(kRegDpllB));
            break;
        case kRegPfitCtrl: case kRegPipeBSrc: case kRegDspBSize: CHECK(!pipe); break;
        case kRegPipeBConf: if (v >> 31) CHECK(on(kRegDpllB)); break;
        case kRegDspBCntr: if (v >> 31) CHECK(pipe && on(kRegVgaCntrl)); break;
        case kRegPpControl:
            CHECK(v >> 16 == 0xabcd);
            if ((v ^ old) & 1u) power_at = us + 200000, power_cycles += !(v & 1u);
            if (v & 1u) CHECK(pipe && on(kRegDspBCntr));
            break;
        }
        r[reg] = v;
    }
    void delay_us(uint32_t n) { us += n; }

    // As a BIOS leaves it: the panel's own timing, or the VGA clock
    void firmware(const Timing& m, uint32_t w, uint32_t h, bool vga, bool dual, bool dither) {
        r[kRegLvds] = 0xc0000300u | (dual ? 0x3cu : 0u);
        r[kRegDpllB] = 0x80000000u | (vga ? 0u : kDpllVgaModeDis) | kDpllModeLvds | 0x40020000u;
        r[kRegPipeBConf] = 0x80000000u, r[kRegPpControl] = 1, r[kRegPpStatus] = kPpStatusOn;
        r[kRegVgaCntrl] = vga ? 0u : kVgaDispDisable;
        r[kRegHTotalB] = r[kRegHBlankB] = (m.htotal - 1u) << 16 | (m.hdisplay - 1u);
        r[kRegHSyncB] = (m.hsync_end - 1u) << 16 | (m.hsync_start - 1u);
        r[kRegVTotalB] = r[kRegVBlankB] = (m.vtotal - 1u) << 16 | (m.vdisplay - 1u);
        r[kRegVSyncB] = (m.vsync_end - 1u) << 16 | (m.vsync_start - 1u);
        r[kRegPipeBSrc] = (w - 1u) << 16 | (h - 1u);
        r[kRegPfitCtrl] = (w != m.hdisplay || h != m.vdisplay ? 0x80000660u : 0u) | (dither ? 8u : 0u);
        r[kRegDspBCntr] = vga ? 0u : 0xd9000000u;
    }
    uint32_t dot_khz() {
        const uint32_t fp = r[kRegFpb0], d = r[kRegDpllB];
        const double vco = 96000.0 * (5 * ((fp >> 8 & 63) + 2) + (fp & 63) + 2) / ((fp >> 16 & 63) + 2);
        return static_cast<uint32_t>(vco / (__builtin_ctz(d >> 16 & 0xff) + 1) / (d >> 24 & 1 ? 7 : 14));
    }
};

std::vector<uint8_t> bios(const Timing& m, unsigned type, bool dither, size_t at) {
    std::vector<uint8_t> v(at, 0x5a);
    auto u16 = [&](uint32_t x) { v.push_back(x & 0xff), v.push_back(x >> 8 & 0xff); };
    const char sig[] = "$VBT POULSBO-SCH    ", bdb[] = "BIOS_DATA_BLOCK ";
    v.insert(v.end(), sig, sig + 20);
    u16(100), u16(48), u16(0), u16(0), u16(48), u16(0);
    v.resize(at + 48);
    const size_t start = v.size();
    v.insert(v.end(), bdb, bdb + 16);
    u16(134), u16(22), u16(0);
    v.push_back(254), u16(5), v.insert(v.end(), 5, 40); // a block that looks like others inside
    v.push_back(40), u16(4), v.push_back(uint8_t(type)), v.push_back(0), v.push_back(dither ? 0x20 : 0), v.push_back(0);
    v.push_back(42), u16(16 * 74);
    const size_t data = v.size();
    v.resize(data + 16 * 74);
    if (type < 16) edid_build::put_dtd(&v[data + type * 74 + 46], m);
    v[start + 20] = (v.size() - start) & 0xff, v[start + 21] = uint8_t((v.size() - start) >> 8);
    v.resize(v.size() + 64, 0xff);
    return v;
}

bool same(const Timing& a, const Timing& b, bool clock = true) {
    return a.hdisplay == b.hdisplay && a.hsync_start == b.hsync_start && a.hsync_end == b.hsync_end && a.htotal == b.htotal &&
           a.vdisplay == b.vdisplay && a.vsync_start == b.vsync_start && a.vsync_end == b.vsync_end && a.vtotal == b.vtotal &&
           (!clock || a.clock == b.clock);
}

// Simulated SDVO transmitter + DDC EEPROM behind an i2c::Adapter
struct MockSdvoI2c {
    uint8_t  addr = 0x38;
    uint16_t output_flags = kSdvoOutTmds0;
    uint16_t attached = kSdvoOutTmds0;
    bool     hdmi_capable = true;
    uint8_t  expected_ddc_bus = 2;
    std::vector<uint8_t> edid;

    uint8_t  args[8]{};
    uint8_t  ret[8]{};
    uint8_t  status = kSdvoStatusSuccess;
    uint8_t  pending_left = 0;
    uint8_t  bus_switch = 0;
    uint8_t  encode = 0;
    uint8_t  colorimetry = 0;
    uint8_t  clock_mult = 0;
    uint16_t active_outputs = 0;
    uint16_t in0_map = 0;
    uint8_t  in_dtd[16]{};
    uint8_t  out_dtd[16]{};
    uint8_t  hbuf_idx = 0;
    uint8_t  hbuf_txrate = 0;
    std::vector<uint8_t> hbuf;
    uint8_t  edid_seg = 0;
    i2c::Adapter ad{};

    void exec_cmd(uint8_t op) {
        status = kSdvoStatusSuccess;
        pending_left = 1; // exercise PENDING polling once per command
        std::memset(ret, 0, sizeof(ret));
        switch (op) {
        case kSdvoCmdGetDeviceCaps:
            ret[0] = 0x02; ret[1] = 0x82; ret[2] = 0x01; ret[3] = 1; ret[4] = 1;
            ret[5] = 0x41; // input0 + stall
            ret[6] = static_cast<uint8_t>(output_flags & 0xFFu);
            ret[7] = static_cast<uint8_t>(output_flags >> 8);
            break;
        case kSdvoCmdGetSuppEncode:
            ret[0] = hdmi_capable ? 1u : 0u;
            break;
        case kSdvoCmdGetInputClockRange:
            ret[0] = 0xC4; ret[1] = 0x09; // 2500 * 10 kHz = 25 MHz
            ret[2] = 0x74; ret[3] = 0x40; // 16500 * 10 kHz = 165 MHz
            break;
        case kSdvoCmdGetAttachedDisplays:
            ret[0] = static_cast<uint8_t>(attached & 0xFFu);
            ret[1] = static_cast<uint8_t>(attached >> 8);
            break;
        case kSdvoCmdSetControlBusSwitch:
            bus_switch = args[0];
            pending_left = 0;
            break;
        case kSdvoCmdSetInOutMap:
            in0_map = static_cast<uint16_t>(args[0] | (args[1] << 8));
            break;
        case kSdvoCmdSetActiveOutputs:
            active_outputs = static_cast<uint16_t>(args[0] | (args[1] << 8));
            break;
        case kSdvoCmdSetOutputTimings1: std::memcpy(out_dtd, args, 8); break;
        case kSdvoCmdSetOutputTimings2: std::memcpy(out_dtd + 8, args, 8); break;
        case kSdvoCmdSetInputTimings1:  std::memcpy(in_dtd, args, 8); break;
        case kSdvoCmdSetInputTimings2:  std::memcpy(in_dtd + 8, args, 8); break;
        case kSdvoCmdSetEncode:         encode = args[0]; break;
        case kSdvoCmdSetColorimetry:    colorimetry = args[0]; break;
        case kSdvoCmdSetClockRateMult:  clock_mult = args[0]; break;
        case kSdvoCmdGetTrainedInputs:  ret[0] = 0x01; break;
        case kSdvoCmdSetHbufIndex:      hbuf_idx = args[0]; hbuf.clear(); break;
        case kSdvoCmdGetHbufInfo:       ret[0] = 32; break;
        case kSdvoCmdSetHbufData:       hbuf.insert(hbuf.end(), args, args + 8); break;
        case kSdvoCmdSetHbufTxRate:     hbuf_txrate = args[0]; break;
        case kSdvoCmdSetTargetInput:
        case kSdvoCmdSetTargetOutput:
            break;
        default:
            status = 2; // NOTSUPP
            break;
        }
    }

    static int32_t xfer(i2c::Adapter& a, i2c::Msg* msgs, size_t n) {
        auto* m = static_cast<MockSdvoI2c*>(a.priv);
        uint8_t last_reg = 0;
        for (size_t i = 0; i < n; ++i) {
            const auto& msg = msgs[i];
            if (msg.addr == m->addr) {
                if (msg.flags & abi::kI2cMsgRead) {
                    if (msg.len != 1) return abi::kErrIo;
                    if (last_reg == kSdvoI2cCmdStatus) {
                        if (m->pending_left) --m->pending_left, msg.buf[0] = kSdvoStatusPending;
                        else msg.buf[0] = m->status;
                    } else if (last_reg >= kSdvoI2cReturn0 && last_reg < kSdvoI2cReturn0 + 8) {
                        msg.buf[0] = m->ret[last_reg - kSdvoI2cReturn0];
                    } else {
                        msg.buf[0] = 0;
                    }
                } else {
                    if (msg.len < 1) return abi::kErrIo;
                    last_reg = msg.buf[0];
                    if (msg.len == 2) {
                        if (last_reg <= kSdvoI2cArg0) m->args[kSdvoI2cArg0 - last_reg] = msg.buf[1];
                        else if (last_reg == kSdvoI2cOpcode) m->exec_cmd(msg.buf[1]);
                    }
                }
            } else if (msg.addr == 0x30 && !(msg.flags & abi::kI2cMsgRead) && msg.len == 1) {
                m->edid_seg = msg.buf[0];
            } else if (msg.addr == fb::kEdidI2cAddr) {
                if (m->bus_switch != m->expected_ddc_bus || m->edid.empty()) return abi::kErrIo;
                if (!(msg.flags & abi::kI2cMsgRead)) {
                    last_reg = msg.buf[0];
                } else {
                    const size_t off = size_t{m->edid_seg} * 256u + last_reg;
                    if (off + msg.len > m->edid.size()) return abi::kErrIo;
                    std::memcpy(msg.buf, m->edid.data() + off, msg.len);
                    m->bus_switch = 0;
                }
            } else {
                return abi::kErrIo;
            }
        }
        return static_cast<int32_t>(n);
    }

    static constexpr i2c::AdapterOps kOps = {xfer, nullptr};
    void init() { ad = {}, ad.ops = &kOps, ad.priv = this, ad.hw_func = abi::kI2cFuncI2c; }
};

std::vector<uint8_t> bios_with_sdvo(uint8_t target_addr, uint8_t i2c_pin, uint8_t ddc_pin, uint8_t crt_pin) {
    std::vector<uint8_t> v(64, 0);
    auto u16 = [&](uint32_t x) { v.push_back(x & 0xff), v.push_back(x >> 8 & 0xff); };
    const char sig[] = "$VBT POULSBO-SCH    ", bdb[] = "BIOS_DATA_BLOCK ";
    v.insert(v.end(), sig, sig + 20);
    u16(100), u16(48), u16(0), u16(0), u16(48), u16(0);
    v.resize(64 + 48);
    const size_t start = v.size();
    v.insert(v.end(), bdb, bdb + 16);
    u16(134), u16(22), u16(0);
    // Block 2 (BDB_GENERAL_DEFINITIONS): 5 header bytes + two 33-byte child devices
    v.push_back(2), u16(5 + 2 * 33);
    v.push_back(crt_pin), v.push_back(0), v.push_back(0), v.push_back(0), v.push_back(33);
    std::vector<uint8_t> c0(33, 0), c1(33, 0);
    c0[2] = 0x22; // LVDS child, skipped
    c1[2] = 0x52, c1[3] = 0x60; // EFP DVI/HDMI
    c1[16] = 1;                 // DEVICE_PORT_DVOB
    c1[17] = i2c_pin;
    c1[18] = target_addr;
    c1[19] = ddc_pin;
    v.insert(v.end(), c0.begin(), c0.end());
    v.insert(v.end(), c1.begin(), c1.end());
    v[start + 20] = (v.size() - start) & 0xff, v[start + 21] = uint8_t((v.size() - start) >> 8);
    return v;
}

void test_sdvo_dual_head(std::mt19937& rnd) {
    // 1. VBT Block 2 SDVO mapping parsing and bounds fuzzing
    {
        const auto rom = bios_with_sdvo(0x70, 5, 0x20, 2);
        VbtSdvo vs{};
        CHECK(vbt_sdvo(rom.data(), rom.size(), vs) && vs.found);
        CHECK(vs.target_addr == 0x70 && vs.i2c_pin == 5 && vs.ddc_bus == 4 && vs.crt_ddc_pin == 2);
        for (int i = 0; i < 200; ++i) {
            std::vector<uint8_t> bad(rom.begin(), rom.begin() + rnd() % (rom.size() + 1));
            for (unsigned k = rnd() % 4; k-- && !bad.empty();) bad[rnd() % bad.size()] = uint8_t(rnd());
            VbtSdvo tmp{};
            (void)vbt_sdvo(bad.data(), bad.size(), tmp);
        }
    }

    // 2. SDVO/DAC PLL search across 25..165 MHz (4x / 2x / 1x pixel multipliers)
    for (uint32_t khz = 25000; khz <= 165000; khz += 500) {
        SdvoPll p{};
        CHECK(sdvo_pll(khz, p));
        const uint32_t want_mult = khz >= 100000 ? 1u : (khz >= 50000 ? 2u : 4u);
        const uint32_t adj = khz * want_mult;
        CHECK(p.mult == want_mult && (p.p2 == 5u || p.p2 == 10u));
        CHECK(p.dot + adj / 50u >= adj && p.dot <= adj + adj / 50u);
    }

    // 3. Sony VAIO P: LVDS 1600x768 on Pipe B + SDVO-B VGA on Pipe A
    {
        Timing lvds_mode{}, vga_1024{}, vga_1280{};
        CHECK(fb::modes::mode_cvt(1600, 768, 60, true, lvds_mode));
        CHECK(fb::modes::mode_dmt(1024, 768, 60, false, vga_1024));
        CHECK(fb::modes::mode_dmt(1280, 1024, 60, false, vga_1280));
        auto vga_edid = edid_build::make_edid(vga_1024, vga_1280, false);
        vga_edid[20] = 0x00; // analog VGA input
        edid_build::checksum(vga_edid.data());

        Model io;
        io.firmware(lvds_mode, 1600, 768, false, false, false);
        const auto pipe_b_before = io.r;

        MockSdvoI2c dev;
        dev.output_flags = kSdvoOutRgb0;
        dev.attached = kSdvoOutRgb0;
        dev.hdmi_capable = false;
        dev.expected_ddc_bus = 2;
        dev.edid = vga_edid;
        dev.init();

        SdvoState s{};
        CHECK(sdvo_probe(io, dev.ad, s) && s.present);
        CHECK(s.connector == abi::ConnectorKind::kVga && std::strcmp(s.name, "VGA-1") == 0 && !s.is_hdmi);
        CHECK(sdvo_detect(io, dev.ad, nullptr, s) && s.connected && !s.has_hdmi_monitor && s.edid.size() == 128);

        // Enable VGA at 1024x768 (65 MHz -> 2x pixel mult) and 1280x1024 (108 MHz -> 1x pixel mult)
        CHECK(sdvo_pipe_a_set(io, dev.ad, s, vga_1024, 1600 * 4, 0x00100000u));
        CHECK(s.enabled && s.width == 1024 && s.height == 768 && s.pitch == 1600 * 4 && s.scanout_off == 0x00100000u);
        CHECK(dev.clock_mult == kSdvoMult2x && dev.active_outputs == kSdvoOutRgb0 && dev.in0_map == kSdvoOutRgb0);
        CHECK(io.on(kRegPipeAConf) && io.on(kRegDspACntr) && io.on(kRegSdvob) && !(io.r[kRegSdvob] & kSdvoPipeSelMask));
        CHECK(io.r[kRegDspAAddr] == 0x00100000u && io.r[kRegDspAStride] == 1600 * 4);

        CHECK(sdvo_pipe_a_set(io, dev.ad, s, vga_1280, 0, 0x00400000u));
        CHECK(dev.clock_mult == kSdvoMult1x && io.r[kRegDspAStride] == 1280 * 4);

        // Pipe B / LVDS must remain completely untouched
        for (uintptr_t reg : {kRegPipeBConf, kRegDpllB, kRegFpb0, kRegLvds, kRegPpControl, kRegDspBCntr, kRegDspBStride, kRegHTotalB, kRegVTotalB}) {
            const uint32_t was = pipe_b_before.count(reg) ? pipe_b_before.at(reg) : 0u;
            CHECK(io.r[reg] == was);
        }

        sdvo_pipe_a_disable(io, dev.ad, s);
        CHECK(!s.enabled && !io.on(kRegPipeAConf) && !io.on(kRegDspACntr) && !io.on(kRegSdvob) && !io.on(kRegDpllA));
        CHECK(dev.active_outputs == 0);
        CHECK(io.on(kRegPipeBConf) && io.on(kRegDspBCntr) && io.on(kRegLvds));
    }

    // 4. Nokia Booklet 3G: LVDS 1280x720 on Pipe B + SDVO-B HDMI on Pipe A
    {
        Timing lvds_720{}, hdmi_1080{}, hdmi_720{};
        CHECK(fb::modes::mode_cvt(1280, 720, 60, true, lvds_720));
        CHECK(fb::modes::mode_dmt(1920, 1080, 60, false, hdmi_1080));
        CHECK(fb::modes::mode_dmt(1280, 720, 60, false, hdmi_720));
        const auto hdmi_edid = edid_build::make_edid(hdmi_1080, hdmi_720, true);

        Model io;
        io.firmware(lvds_720, 1280, 720, false, false, false);
        const auto pipe_b_before = io.r;

        MockSdvoI2c dev;
        dev.output_flags = kSdvoOutTmds0;
        dev.attached = kSdvoOutTmds0;
        dev.hdmi_capable = true;
        dev.expected_ddc_bus = 4; // test automatic DDC bus fallback from default 2 -> 4
        dev.edid = hdmi_edid;
        dev.init();

        SdvoState s{};
        CHECK(sdvo_probe(io, dev.ad, s) && s.present);
        CHECK(s.connector == abi::ConnectorKind::kHdmi && std::strcmp(s.name, "HDMI-1") == 0 && s.is_hdmi);
        CHECK(sdvo_detect(io, dev.ad, nullptr, s) && s.connected && s.has_hdmi_monitor && s.ddc_bus == 4 && s.edid.size() == 256);

        // 1280x720@60Hz HDMI (74.25 MHz -> 2x mult, CEA VIC 4)
        CHECK(sdvo_pipe_a_set(io, dev.ad, s, hdmi_720, 1280 * 4, 0u));
        CHECK(dev.encode == kSdvoEncodeHdmi && dev.colorimetry == kSdvoColorimetryRgb256);
        CHECK(dev.clock_mult == kSdvoMult2x && dev.hbuf_idx == kSdvoHbufIndexAvi && dev.hbuf_txrate == kSdvoHbufTxVsync);
        CHECK(dev.hbuf.size() >= 17 && dev.hbuf[0] == 0x82u && dev.hbuf[7] == 4u);
        uint8_t sum = 0;
        for (int i = 0; i < 17; ++i) sum = static_cast<uint8_t>(sum + dev.hbuf[i]);
        CHECK(sum == 0u);

        // 1920x1080@60Hz HDMI (148.5 MHz -> 1x mult, CEA VIC 16)
        CHECK(sdvo_pipe_a_set(io, dev.ad, s, hdmi_1080, 1920 * 4, 0x00800000u));
        CHECK(dev.clock_mult == kSdvoMult1x && dev.hbuf[7] == 16u && io.r[kRegDspAAddr] == 0x00800000u);

        // Pipe B / LVDS untouched
        for (uintptr_t reg : {kRegPipeBConf, kRegDpllB, kRegFpb0, kRegLvds, kRegPpControl, kRegDspBCntr, kRegDspBStride, kRegHTotalB, kRegVTotalB}) {
            const uint32_t was = pipe_b_before.count(reg) ? pipe_b_before.at(reg) : 0u;
            CHECK(io.r[reg] == was);
        }
    }
}

} // namespace

int main() {
    Timing panels[3];
    CHECK(fb::modes::mode_cvt(1280, 720, 60, true, panels[0]));  // size of the Nokia Booklet 3G
    CHECK(fb::modes::mode_cvt(1600, 768, 60, true, panels[1]));  // of the Sony VAIO P
    CHECK(fb::modes::mode_cvt(1024, 600, 60, false, panels[2]));
    std::mt19937 rnd(1);

    for (const Timing& p : panels) {
        for (unsigned type = 0; type < 17; ++type) {
            const auto rom = bios(p, type, type & 1, 100 + type * 7);
            VbtPanel v;
            const bool ok = vbt_panel(rom.data(), rom.size(), v);
            CHECK(ok == (type < 16));
            if (ok) CHECK(same(v.mode, p) && v.dither == bool(type & 1));
            for (int i = 0; i < 400; ++i) { // damaged tables, the sanitizer watches the bounds
                std::vector<uint8_t> bad(rom.begin(), rom.begin() + rnd() % (rom.size() + 1));
                for (unsigned k = rnd() % 4; k-- && !bad.empty();) bad[rnd() % bad.size()] = uint8_t(rnd());
                bad.shrink_to_fit();
                VbtPanel b;
                if (vbt_panel(bad.data(), bad.size(), b)) CHECK(panel_mode_ok(b.mode));
            }
        }
    }

    for (uint32_t khz = 25000; khz <= 224000; khz += 250) {
        for (bool dual : {false, true}) {
            PanelPll q;
            const bool in = dual ? khz >= 30000 : khz <= 112000;
            const bool ok = panel_pll(khz, dual, q);
            if (in) CHECK(ok);
            if (ok) CHECK(q.p2 == (dual ? 7u : 14u) && q.dot + khz / 50 >= khz && q.dot <= khz + khz / 50 && q.m1 > q.m2);
        }
    }

    for (const Timing& p : panels)
        for (bool dual : {false, true})
            for (bool dither : {false, true})
                for (int start = 0; start < 5; ++start) {
                    Model io;
                    Timing vga = p;
                    vga.hdisplay = 720, vga.vdisplay = 400;
                    // own size, scaled VBE mode, VGA text with the panel's timing and with its own, panel off
                    if (start == 0) io.firmware(p, p.hdisplay, p.vdisplay, false, dual, dither);
                    if (start == 1) io.firmware(p, 800, 600, false, dual, dither);
                    if (start == 2) io.firmware(p, 720, 400, true, dual, dither);
                    if (start == 3) io.firmware(vga, 720, 400, true, dual, dither);
                    if (start == 4 && dual) io.r[kRegLvds] = 0x3cu;
                    const Model before = io;
                    CHECK(panel_running(io, p) == (start < 2));
                    const uint32_t sizes[][2] = {{p.hdisplay, p.vdisplay}, {800, 600}, {640, 480}, {p.hdisplay, p.vdisplay}};
                    for (const auto& s : sizes) {
                        const uint32_t pitch = ((s[0] + 15) & ~15u) * 4;
                        CHECK(panel_set(io, p, false, s[0], s[1], pitch));
                        CHECK(same(live_timing(io, Pipe::kB), p, false) && io.on(kRegPipeBConf) && io.on(kRegDspBCntr) && io.on(kRegPpStatus));
                        CHECK(io.r[kRegPipeBSrc] == ((s[0] - 1) << 16 | (s[1] - 1)) && io.r[kRegDspBStride] == pitch);
                        const bool scale = s[0] != p.hdisplay || s[1] != p.vdisplay;
                        const uint32_t fw = io.r[kRegFwBlc3];
                        CHECK(io.r[kRegDspArb] == 0x3F3E && (fw >> 8 & 0xff) > (fw & 0xff) && (fw & 0xff) >= 100 && (fw >> 8 & 0xff) < 128);
                        CHECK(io.r[kRegPfitCtrl] == ((scale ? 0x80000660u : 0u) | (dither && start < 4 ? 8u : 0u)));
                        CHECK((io.r[kRegLvds] >> 2 & 15) == (dual ? 15u : 0u));
                    }
                    if (start < 2) {
                        CHECK(io.pll_starts == 0 && io.power_cycles == 0);
                        for (uintptr_t reg : {kRegDpllB, kRegFpb0, kRegLvds, kRegHTotalB, kRegVTotalB}) CHECK(io.r[reg] == before.r.count(reg) * (before.r.count(reg) ? before.r.at(reg) : 0));
                    } else {
                        CHECK(io.pll_starts == 1 && io.power_cycles == (start < 4 ? 1u : 0u));
                        CHECK(io.dot_khz() + p.clock / 100 >= p.clock && io.dot_khz() <= p.clock + p.clock / 100);
                    }
                    const auto regs = io.r;
                    CHECK(!panel_set(io, p, false, p.hdisplay + 1u, p.vdisplay, 8192) && !panel_set(io, p, false, 0, 0, 0));
                    CHECK(regs == io.r);
                }
    CHECK(stolen_pages(0x3f800000u, 0x3ffc0001u) == 0x7bfu && stolen_pages(0x3f800000u, 0x3ffc0000u) == 0x7bfu);
    CHECK(!stolen_pages(0, 0x3ffc0001u) && !stolen_pages(0x3f800010u, 0x3ffc0001u) && !stolen_pages(0x3ffc0000u, 0x3ffc0001u));
    CHECK(!stolen_pages(0x3f800000u, 1u) && !stolen_pages(0x10000000u, 0x3ffc0001u) && !stolen_pages(0xfffff000u, 0x3ffc0001u));
    for (int start = 0; start < 4; ++start) { // correct, empty, one repeated page, random entries
        std::vector<uint32_t> table(0x800);
        for (uint32_t i = 0; i < table.size(); ++i)
            table[i] = start == 0 ? (0x3f800000u + i * 4096u) | 1u : start == 1 ? 0u : start == 2 ? 0x3f7ff001u : uint32_t(rnd());
        const std::vector<uint32_t> was = table;
        auto rd = [&](uint32_t i) { return table[i]; };
        auto wr = [&](uint32_t i, uint32_t v) { table[i] = v; };
        const uint32_t fixed = map_stolen(rd, wr, 0x3f800000u, 0x7bfu);
        CHECK(start == 0 ? fixed == 0 : fixed >= 0x7beu);
        bool ok = true;
        for (uint32_t i = 0; i < table.size(); ++i) ok &= i < 0x7bfu ? table[i] == ((0x3f800000u + i * 4096u) | 1u) : table[i] == was[i];
        CHECK(ok);
    }
    test_sdvo_dual_head(rnd);
    std::printf("panel_test: %u passed, %u failed\n", g_passed, g_failed);
    return g_failed != 0;
}
