// Synopsys DesignWare HDMI 1.4 transmitter: DDC, hot plug, frame composer, video path, sound and Synopsys 3D TX PHY
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/common/dw_hdmi.h"

#include "abi/i2c.h"
#include "abi/syscall.h"

namespace fb::dw_hdmi {
namespace {

// Register numbers and bits: Linux dw-hdmi.h
constexpr uint32_t kDesignId = 0x0000, kRevisionId = 0x0001, kProductId0 = 0x0002, kProductId1 = 0x0003, kConfig2 = 0x0006;
constexpr uint32_t kIhI2cmStat0 = 0x0105, kIhI2cmPhyStat0 = 0x0108;
constexpr uint32_t kIhMuteFirst = 0x0180, kIhMuteLast = 0x0189, kIhMute = 0x01ff;
constexpr uint32_t kIhMuteFcStat2 = 0x0182;
constexpr uint32_t kStatError = 0x01, kStatDone = 0x02; // both I2C masters

constexpr uint32_t kTxInstuffing = 0x0201, kTxStuffFirst = 0x0202, kTxStuffLast = 0x0207;
constexpr uint32_t kVideoMapRgb888 = 0x01;

constexpr uint32_t kVpPrCd = 0x0801, kVpStuff = 0x0802, kVpRemap = 0x0803, kVpConf = 0x0804, kVpMask = 0x0807;
constexpr uint32_t kColorDepth24 = 4u << 4;
constexpr uint32_t kStuffPr = 0x01, kStuffPp = 0x02, kStuffYcc422 = 0x04, kStuffDefaultPhase = 0x20;
constexpr uint32_t kConfOutputMask = 0x03, kConfOutputBypass = 0x03, kConfBypassPacketizer = 0x04, kConfYcc422 = 0x08;
constexpr uint32_t kConfPrEn = 0x10, kConfPpEn = 0x20, kConfBypassEn = 0x40;

constexpr uint32_t kFcInvidconf = 0x1000, kFcInhactv0 = 0x1001, kFcInhblank0 = 0x1003, kFcInvactv0 = 0x1005;
constexpr uint32_t kFcInvblank = 0x1007, kFcHsyncDelay0 = 0x1008, kFcHsyncWidth0 = 0x100a;
constexpr uint32_t kFcVsyncDelay = 0x100c, kFcVsyncWidth = 0x100d;
constexpr uint32_t kInvidHdmi = 0x08, kInvidDeHigh = 0x10, kInvidHsyncHigh = 0x20, kInvidVsyncHigh = 0x40;
constexpr uint32_t kFcCtrlDur = 0x1011, kFcExCtrlDur = 0x1012, kFcExCtrlSpace = 0x1013;
constexpr uint32_t kFcPreamble0 = 0x1014, kFcPreamble1 = 0x1015, kFcPreamble2 = 0x1016;
constexpr uint32_t kFcAviConf3 = 0x1017, kFcAviConf0 = 0x1019, kFcAviConf1 = 0x101a, kFcAviConf2 = 0x101b, kFcAviVid = 0x101c;
constexpr uint32_t kFcAviBarFirst = 0x101d, kFcAviBarLast = 0x1024;
constexpr uint32_t kFcDatauto3 = 0x10b7, kGcpAuto = 0x04, kAcrAudiAuto = 0x03;
constexpr uint32_t kFcMask0 = 0x10d2, kFcMask1 = 0x10d6, kFcMask2 = 0x10da, kFcPrConf = 0x10e0;

constexpr uint32_t kPhyConf0 = 0x3000, kPhyTst0 = 0x3001, kPhyStat0 = 0x3004, kPhyMask0 = 0x3006, kPhyPol0 = 0x3007;
constexpr uint32_t kPhySelDipif = 0x01, kPhySelDataEnPol = 0x02, kPhyTxPwrOn = 0x08, kPhyPddq = 0x10;
constexpr uint32_t kPhyTestClear = 0x20;
constexpr uint32_t kPhyLock = 0x01, kPhyHpd = 0x02, kPhyRxSense = 0xf0;
constexpr uint32_t kPhyI2cSlave = 0x3020, kPhyI2cAddress = 0x3021, kPhyI2cData1 = 0x3022, kPhyI2cData0 = 0x3023;
constexpr uint32_t kPhyI2cOperation = 0x3026, kPhyI2cInt = 0x3027, kPhyI2cCtlInt = 0x3028;
constexpr uint32_t kPhyI2cGen2 = 0x69, kPhyI2cWrite = 0x10;

constexpr uint32_t kConfig0 = 0x0004, kConfigI2s = 0x10;
constexpr uint32_t kFcAudiConf0 = 0x1025, kFcAudiConf1 = 0x1026, kFcAudiConf2 = 0x1027, kFcAudiConf3 = 0x1028;
constexpr uint32_t kFcAudsConf = 0x1063, kFcAudsValid = 0x1065, kFcAudsRate = 0x106e, kFcAudsWord = 0x106f;
constexpr uint32_t kAudConf0 = 0x3100, kAudConf1 = 0x3101, kAudN1 = 0x3200, kAudCts1 = 0x3203, kAudCts3 = 0x3205, kAudInputClkFs = 0x3206;
constexpr uint32_t kAudReset = 0x80, kAudI2sLine0 = 0x21, kAudWidth16 = 0x10, kAudClock64Fs = 4;
constexpr uint32_t kCtsManual = 0x10, kCtsNShift = 0xe0;
constexpr uint32_t kClkdisAudio = 0x08, kSwrstzI2s = 0x08;
constexpr uint32_t kValidStereo = 0xee; // the validity flag, 1 = not to be played, of the six channels that are not there

constexpr uint32_t kMcPhyRstz = 0x4005, kMcHeacPhyRst = 0x4007;
constexpr uint32_t kClkdisAll = 0x7f, kClkdisPixel = 0x01, kClkdisTmds = 0x02, kClkdisCsc = 0x10;
constexpr uint32_t kFlowCscInPath = 0x01, kSwrstzTmds = 0x02;

constexpr uint32_t kCscCfg = 0x4100, kCscScale = 0x4101, kCscCoef = 0x4102;
constexpr uint32_t kCscScaleMask = 0x03, kCscDepthMask = 0xf0;

constexpr uint32_t kHdcpConf0 = 0x5000, kHdcpConf1 = 0x5001, kHdcpIntMask = 0x5008, kHdcpPol = 0x5009;
constexpr uint32_t kHdcpRxDetect = 0x04, kHdcpEncryptionOff = 0x02, kHdcpDePolHigh = 0x10;

constexpr uint32_t kI2cmSlave = 0x7e00, kI2cmAddress = 0x7e01, kI2cmDataOut = 0x7e02, kI2cmDataIn = 0x7e03;
constexpr uint32_t kI2cmOperation = 0x7e04, kI2cmInt = 0x7e05, kI2cmCtlInt = 0x7e06, kI2cmDiv = 0x7e07;
constexpr uint32_t kI2cmSegAddr = 0x7e08, kI2cmSoftRstz = 0x7e09, kI2cmSegPtr = 0x7e0a;
constexpr uint32_t kI2cmRead = 0x01, kI2cmReadExt = 0x02, kI2cmWrite = 0x10;
constexpr uint32_t kIntDonePol = 0x08, kCtlIntPol = 0x88;
constexpr uint8_t kSegmentAddr = 0x30;

// Registers of the 3D TX PHY behind its own I2C bus, dw-hdmi.h:1110-1154
constexpr uint8_t kPhyCkCalCtrl = 0x05, kPhyCpceCtrl = 0x06, kPhyCkSymTxCtrl = 0x09, kPhyVlevCtrl = 0x0e;
constexpr uint8_t kPhyCurrCtrl = 0x10, kPhyPllPhByCtrl = 0x13, kPhyGmpCtrl = 0x15, kPhyMsmCtrl = 0x17, kPhyTxTerm = 0x19;
constexpr uint16_t kPhyMsmFbClock = 3u << 1, kPhyCkCalOverride = 0x8000;

// One byte or register access takes well below a millisecond; Linux waits 100 ms for DDC, 1 s for the PHY.
constexpr uint32_t kPollUs = 20, kDdcByteUs = 100000, kPhyI2cUs = 20000;
constexpr uint32_t kPhyLockTries = 10, kPhyLockUs = 1000;

void w16_msb_first(const Regs& r, uint32_t lsb_reg, uint32_t v) {
    r.w(lsb_reg + 1, v >> 8);
    r.w(lsb_reg, v);
}

bool phy_write(const Regs& r, uint8_t reg, uint16_t v) {
    r.w(kIhI2cmPhyStat0, 0xff);
    r.w(kPhyI2cAddress, reg);
    r.w(kPhyI2cData1, v >> 8);
    r.w(kPhyI2cData0, v);
    r.w(kPhyI2cOperation, kPhyI2cWrite);
    for (uint32_t us = 0; us < kPhyI2cUs; us += kPollUs) {
        if (const uint32_t st = r.r(kIhI2cmPhyStat0) & (kStatDone | kStatError)) {
            r.w(kIhI2cmPhyStat0, st);
            return !(st & kStatError);
        }
        i2c::udelay(kPollUs);
    }
    return false;
}

bool phy_wait_lock(const Regs& r, bool lock) {
    for (uint32_t i = 0; i < kPhyLockTries; ++i) {
        if (phy_locked(r) == lock) return true;
        i2c::udelay(kPhyLockUs);
    }
    return phy_locked(r) == lock;
}

void phy_power_off(const Regs& r) {
    r.mod(kPhyConf0, kPhyTxPwrOn, 0);
    (void)phy_wait_lock(r, false);
    r.mod(kPhyConf0, kPhyPddq, kPhyPddq);
}

// dw-hdmi.c hdmi_phy_configure, dw_hdmi_phy_power_on
bool phy_power_on(const Regs& r, const PhyValues& p) {
    r.mod(kPhyConf0, kPhySelDataEnPol | kPhySelDipif, kPhySelDataEnPol);
    phy_power_off(r);
    r.w(kMcPhyRstz, 1); // the reset of this PHY generation is active high
    r.w(kMcPhyRstz, 0);
    r.w(kMcHeacPhyRst, 1);
    r.mod(kPhyTst0, kPhyTestClear, kPhyTestClear);
    r.w(kPhyI2cSlave, kPhyI2cGen2);
    r.mod(kPhyTst0, kPhyTestClear, 0);
    const bool written = phy_write(r, kPhyCpceCtrl, p.cpce) && phy_write(r, kPhyGmpCtrl, p.gmp) &&
                         phy_write(r, kPhyCurrCtrl, p.current) && phy_write(r, kPhyPllPhByCtrl, 0) &&
                         phy_write(r, kPhyMsmCtrl, kPhyMsmFbClock) && phy_write(r, kPhyTxTerm, p.term) &&
                         phy_write(r, kPhyCkSymTxCtrl, p.symbol) && phy_write(r, kPhyVlevCtrl, p.vlevel) &&
                         phy_write(r, kPhyCkCalCtrl, kPhyCkCalOverride);
    if (!written) return false;
    r.mod(kPhyConf0, kPhyTxPwrOn, kPhyTxPwrOn);
    r.mod(kPhyConf0, kPhyPddq, 0);
    return phy_wait_lock(r, true);
}

// dw-hdmi.c dw_hdmi_enable_video_path
void video_path(const Regs& r, bool csc) {
    r.w(kFcCtrlDur, 12);
    r.w(kFcExCtrlDur, 32);
    r.w(kFcExCtrlSpace, 1);
    r.w(kFcPreamble0, 0x0b);
    r.w(kFcPreamble1, 0x16);
    r.w(kFcPreamble2, 0x21);
    uint32_t off = kClkdisAll & ~kClkdisPixel;
    r.w(kMcClkdis, off);
    r.w(kMcClkdis, off &= ~kClkdisTmds);
    if (csc) r.w(kMcClkdis, off &= ~kClkdisCsc);
    r.w(kMcFlowctrl, csc ? kFlowCscInPath : 0);
}

// The byte layout of the AVI registers differs from the infoframe, dw-hdmi.c hdmi_config_AVI
void avi_infoframe(const Regs& r, const modes::ModeTiming& m, bool limited) {
    uint8_t aspect = 0;
    const uint8_t vic = modes::mode_cea_vic(m, &aspect);
    r.w(kFcAviConf0, 2u << 4 | 0x40);                 // underscan, RGB, active format present
    r.w(kFcAviConf1, uint32_t{aspect} << 4 | 8);      // active area as the picture
    r.w(kFcAviConf2, (limited ? 1u : 2u) << 2);       // RGB quantization range
    r.w(kFcAviVid, vic);
    r.w(kFcPrConf, 1u << 4);                          // no pixel repetition
    r.w(kFcAviConf3, 0);
    for (uint32_t reg = kFcAviBarFirst; reg <= kFcAviBarLast; ++reg) r.w(reg, 0);
}

// 24 bits per pixel bypass the packetizer, dw-hdmi.c hdmi_video_packetize
void packetizer_rgb24(const Regs& r) {
    r.w(kVpPrCd, kColorDepth24);
    r.mod(kFcDatauto3, kGcpAuto, 0);
    r.mod(kVpStuff, kStuffPr | kStuffDefaultPhase, kStuffPr | kStuffDefaultPhase);
    r.w(kVpRemap, 0);
    r.mod(kVpConf, kConfPrEn | kConfBypassPacketizer | kConfBypassEn | kConfPpEn | kConfYcc422, kConfBypassPacketizer | kConfBypassEn);
    r.mod(kVpStuff, kStuffPp | kStuffYcc422, kStuffPp | kStuffYcc422);
    r.mod(kVpConf, kConfOutputMask, kConfOutputBypass);
}

// 8 bits per channel, full range RGB as it is or scaled to 16-235; matrix from dw-hdmi.c csc_coeff_*
void color_converter(const Regs& r, bool limited) {
    const uint32_t gain = limited ? 0x1b7c : 0x2000, offset = limited ? 0x0020 : 0;
    r.w(kCscCfg, 0);
    r.mod(kCscScale, kCscDepthMask, 0);
    for (uint32_t row = 0; row < 3; ++row)
        for (uint32_t col = 0; col < 4; ++col) {
            const uint32_t v = col == row ? gain : col == 3 ? offset : 0, reg = kCscCoef + (row * 4 + col) * 2;
            r.w(reg + 1, v);
            r.w(reg, v >> 8);
        }
    r.mod(kCscScale, kCscScaleMask, 1);
}

int32_t ddc_wait(Ddc& d) {
    for (uint32_t us = 0; us < kDdcByteUs; us += kPollUs) {
        if (const uint32_t st = d.regs.r(kIhI2cmStat0) & (kStatDone | kStatError)) {
            d.regs.w(kIhI2cmStat0, st);
            return st & kStatError ? int32_t{abi::kI2cErrNak} : 0;
        }
        i2c::udelay(kPollUs);
    }
    return abi::kErrTimedOut;
}

void ddc_reset(const Regs& r) {
    r.w(kI2cmSoftRstz, 0);
    r.w(kI2cmDiv, 0); // standard mode
    r.w(kI2cmInt, kIntDonePol);
    r.w(kI2cmCtlInt, kCtlIntPol);
    r.w(kIhI2cmStat0, kStatDone | kStatError);
}

// Every byte is a whole transaction of the controller: slave, register, data. The first byte written is the register.
int32_t ddc_xfer(i2c::Adapter& ad, i2c::Msg* msgs, size_t n) {
    Ddc& d = *static_cast<Ddc*>(ad.priv);
    const Regs& r = d.regs;
    bool segment = false, have_reg = false;
    uint8_t reg = 0;
    for (size_t i = 0; i < n; ++i) {
        const i2c::Msg& m = msgs[i];
        const bool read = m.flags & abi::kI2cMsgRead;
        if (!m.len || (m.flags & ~abi::kI2cMsgRead)) return abi::kErrNotImpl;
        if (m.addr == kSegmentAddr && !read && m.len == 1) {
            r.w(kI2cmSegAddr, kSegmentAddr);
            r.w(kI2cmSegPtr, m.buf[0]);
            segment = true;
            continue;
        }
        r.w(kI2cmSlave, m.addr);
        uint32_t at = 0;
        if (!read) reg = m.buf[at++], have_reg = true;
        if (!have_reg) return abi::kErrNotImpl;
        for (; at < m.len; ++at) {
            r.w(kI2cmAddress, reg++);
            if (!read) r.w(kI2cmDataOut, m.buf[at]);
            r.w(kI2cmOperation, !read ? kI2cmWrite : segment ? kI2cmReadExt : kI2cmRead);
            if (const int32_t e = ddc_wait(d); e < 0) {
                ddc_reset(r);
                return e;
            }
            if (read) m.buf[at] = r.r(kI2cmDataIn);
        }
    }
    return static_cast<int32_t>(n);
}

constexpr i2c::AdapterOps kDdcOps = {ddc_xfer, nullptr};

} // namespace

Id identify(const Regs& r) {
    Id id;
    id.version = static_cast<uint16_t>(r.r(kDesignId) << 8 | r.r(kRevisionId));
    id.product0 = r.r(kProductId0), id.product1 = r.r(kProductId1), id.phy = r.r(kConfig2);
    return id;
}

void mute_interrupts(const Regs& r) {
    r.mod(kIhMute, 0x03, 0x03);
    static constexpr uint32_t kMasks[] = {kVpMask, kFcMask0, kFcMask1, kFcMask2, kPhyMask0, kPhyI2cInt, kPhyI2cCtlInt, kHdcpIntMask,
                                          kI2cmInt, kI2cmCtlInt};
    for (const uint32_t reg : kMasks) r.w(reg, 0xff);
    for (uint32_t reg = kIhMuteFirst; reg <= kIhMuteLast; ++reg) r.w(reg, 0xff);
    // The masters report done and error in the status registers only with these two set up
    r.w(kPhyI2cInt, kIntDonePol);
    r.w(kPhyI2cCtlInt, kCtlIntPol);
    ddc_reset(r);
}

void ddc_init(Ddc& d, const Regs& r, const char* driver) {
    d.regs = r;
    d.ad = i2c::Adapter{};
    d.ad.ops = &kDdcOps;
    d.ad.priv = &d;
    d.ad.hw_func = abi::kI2cFuncI2c;
    d.ad.no_zero_len = true;
    d.ad.detect = false;
    d.ad.driver = driver;
    i2c::set_name(d.ad, driver, " ddc");
}

void hpd_init(const Regs& r) { r.w(kPhyPol0, kPhyHpd | kPhyRxSense); }

bool hpd(const Regs& r) { return r.r(kPhyStat0) & kPhyHpd; }
bool phy_locked(const Regs& r) { return r.r(kPhyStat0) & kPhyLock; }

bool mode_ok(const modes::ModeTiming& m) {
    return uint32_t{m.htotal} - m.hdisplay <= 0xfff && uint32_t{m.hsync_end} - m.hsync_start <= 0x3ff &&
           uint32_t{m.vtotal} - m.vdisplay <= 0xff && uint32_t{m.vsync_end} - m.vsync_start <= 0x3f;
}

void frame_composer(const Regs& r, const modes::ModeTiming& m, bool hdmi) {
    r.w(kFcInvidconf, kInvidDeHigh | (m.flags & modes::kModePVSync ? kInvidVsyncHigh : 0) |
                          (m.flags & modes::kModePHSync ? kInvidHsyncHigh : 0) | (hdmi ? kInvidHdmi : 0));
    w16_msb_first(r, kFcInhactv0, m.hdisplay);
    w16_msb_first(r, kFcInvactv0, m.vdisplay);
    w16_msb_first(r, kFcInhblank0, m.htotal - m.hdisplay);
    r.w(kFcInvblank, m.vtotal - m.vdisplay);
    w16_msb_first(r, kFcHsyncDelay0, m.hsync_start - m.hdisplay);
    r.w(kFcVsyncDelay, m.vsync_start - m.vdisplay);
    w16_msb_first(r, kFcHsyncWidth0, m.hsync_end - m.hsync_start);
    r.w(kFcVsyncWidth, m.vsync_end - m.vsync_start);
}

void video_port_rgb888(const Regs& r) {
    r.w(kTxInvid0, kVideoMapRgb888);
    r.w(kTxInstuffing, 0x07);
    for (uint32_t reg = kTxStuffFirst; reg <= kTxStuffLast; ++reg) r.w(reg, 0);
}

bool limited_range(const modes::ModeTiming& m, bool hdmi) { return hdmi && modes::mode_cea_vic(m, nullptr) > 1; }

// Order of dw-hdmi.c dw_hdmi_setup
bool enable(const Regs& r, const Id& id, const modes::ModeTiming& m, bool hdmi, const PhyValues& phy) {
    const bool limited = limited_range(m, hdmi);
    r.w(kIhMuteFcStat2, kStatDone | kStatError);
    frame_composer(r, m, hdmi);
    // The PHY specification asks for the whole sequence twice (dw-hdmi.c dw_hdmi_phy_init)
    if (!phy_power_on(r, phy) || !phy_power_on(r, phy)) return false;
    video_path(r, limited);
    if (hdmi) avi_infoframe(r, m, limited);
    packetizer_rgb24(r);
    color_converter(r, limited);
    video_port_rgb888(r);
    r.mod(kHdcpConf0, kHdcpRxDetect, 0);
    r.mod(kHdcpPol, kHdcpDePolHigh, kHdcpDePolHigh);
    r.mod(kHdcpConf1, kHdcpEncryptionOff, kHdcpEncryptionOff);
    // The frame composer can miss writes: reset the TMDS side and write one register again, 4 times on 1.30a
    r.w(kMcSwrstz, ~kSwrstzTmds);
    const uint8_t conf = r.r(kFcInvidconf);
    for (uint32_t i = id.version == 0x130a ? 4 : 1; i; --i) r.w(kFcInvidconf, conf);
    return true;
}

void disable(const Regs& r) {
    phy_power_off(r);
    r.w(kMcClkdis, kClkdisAll);
}

bool audio_input_i2s(const Regs& r) { return r.r(kConfig0) & kConfigI2s; }

// N from dw-hdmi.c hdmi_compute_n; the transmitter measures CTS. Order of dw-hdmi-i2s-audio.c dw_hdmi_i2s_hw_params.
bool audio_on(const Regs& r, uint32_t rate, uint32_t tmds_khz) {
    struct Rate {
        uint32_t hz;
        uint16_t n, n_25175, n_74176, n_148352;
        uint8_t status, original; // IEC 60958 channel status, bytes 3 and 4
    };
    static constexpr Rate kRates[] = {
        {32000, 4096, 4576, 11648, 11648, 0x3, 0xc},  {44100, 6272, 7007, 17836, 8918, 0x0, 0xf},
        {48000, 6144, 6864, 11648, 5824, 0x2, 0xd},   {88200, 12544, 14014, 35672, 17836, 0x8, 0x7},
        {96000, 12288, 13728, 23296, 11648, 0xa, 0x5},
    };
    const Rate* p = nullptr;
    for (const Rate& e : kRates)
        if (e.hz == rate) p = &e;
    if (!p) return false;
    const auto near = [&](uint32_t khz) { return tmds_khz + 1 >= khz && tmds_khz <= khz + 1; };
    const uint32_t n = near(25175) ? p->n_25175 : near(74176) ? p->n_74176 : near(148352) ? p->n_148352 : p->n;

    audio_off(r);
    r.w(kAudConf0, kAudReset);
    r.w(kMcSwrstz, ~kSwrstzI2s);
    r.w(kFcAudsRate, p->status);
    r.w(kFcAudsWord, uint32_t{p->original} << 4 | 2); // 16 bits
    r.w(kFcAudsConf, 0);                              // two channels
    r.w(kFcAudsValid, kValidStereo);
    r.w(kFcAudiConf0, 1u << 4); // infoframe: two channels, all else as the stream says, front left and right
    r.w(kFcAudiConf1, 0), r.w(kFcAudiConf2, 0), r.w(kFcAudiConf3, 0);
    r.mod(kFcDatauto3, kAcrAudiAuto, kAcrAudiAuto); // clock regeneration packets and that infoframe
    r.w(kAudInputClkFs, kAudClock64Fs);
    r.w(kAudConf0, kAudI2sLine0);
    r.w(kAudConf1, kAudWidth16);
    r.mod(kAudCts3, kCtsManual, 0); // before the others
    r.mod(kAudCts3, kCtsNShift, 0);
    r.w(kAudCts3, 0), r.w(kAudCts1 + 1, 0), r.w(kAudCts1, 0);
    r.w(kAudN1 + 2, n >> 16), r.w(kAudN1 + 1, n >> 8), r.w(kAudN1, n);
    r.mod(kMcClkdis, kClkdisAudio, 0);
    return true;
}

void audio_off(const Regs& r) { r.mod(kMcClkdis, kClkdisAudio, kClkdisAudio); }

} // namespace fb::dw_hdmi
