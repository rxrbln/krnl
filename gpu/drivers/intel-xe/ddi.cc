// Intel Xe (DG1) DDI ports: combo PHY signal levels, hotplug, DP AUX channel, DPCD, EDID over AUX and DP link training
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "display.h"
#include "xe_tables.h"

namespace fb::xe {

namespace {

using namespace reg;

// DPCD and AUX request codes (DisplayPort 1.4, include/drm/display/drm_dp.h).
constexpr uint8_t kAuxI2cWrite = 0x0, kAuxI2cRead = 0x1, kAuxI2cMot = 0x4, kAuxNativeWrite = 0x8, kAuxNativeRead = 0x9;
constexpr uint8_t kAuxReplyAck = 0, kAuxReplyDefer = 2;
constexpr uint32_t kDpcdLinkBwSet = 0x100, kDpcdTrainingPatternSet = 0x102, kDpcdDownspreadCtrl = 0x107;
constexpr uint32_t kDpcdLaneStatus = 0x202, kDpcdSetPower = 0x600;
constexpr uint8_t kTpsScramblingDisable = 0x20, kMaxSwingReached = 0x04, kMaxPreemphReached = 0x20;
constexpr uint8_t kLaneCrDone = 1, kLaneEqDone = 2, kLaneSymbolLocked = 4, kInterlaneAlignDone = 1;

const tables::ComboBufTrans* trans_table(OutType t, uint32_t port_clock, uint32_t& n) {
    if (t != OutType::kDp) {
        n = sizeof(tables::kHdmiTrans) / sizeof(tables::kHdmiTrans[0]);
        return tables::kHdmiTrans;
    }
    // dg1_get_combo_buf_trans_dp() (intel_ddi_buf_trans.c:1523-1533)
    if (port_clock > 270000) {
        n = sizeof(tables::kDpTransHbr2Hbr3) / sizeof(tables::kDpTransHbr2Hbr3[0]);
        return tables::kDpTransHbr2Hbr3;
    }
    n = sizeof(tables::kDpTransRbrHbr) / sizeof(tables::kDpTransRbrHbr[0]);
    return tables::kDpTransRbrHbr;
}

// icl_combo_phy_loadgen_select() (intel_ddi.c:1157-1166).
uint32_t loadgen(uint32_t port_clock, uint32_t lanes, uint32_t ln) {
    if (port_clock > 600000) return 0;
    if (lanes == 4) return ln >= 1 ? kTxLoadgenSelect : 0;
    return ln == 1 || ln == 2 ? kTxLoadgenSelect : 0;
}

// index_to_dp_signal_levels[] order (intel_ddi.c:94-105): swing 0..3 with pre-emphasis 3..0 remaining.
uint32_t dp_level(uint8_t vs, uint8_t pe) {
    static constexpr uint8_t kBase[] = {0, 4, 7, 9};
    return kBase[vs] + pe;
}

uint32_t phy_reg(const PortInfo& p, uint32_t off) { return combo_phy_base(p.phy) + off; }

bool aux_send(Device& d, uint32_t ch, const uint8_t* tx, uint32_t tx_len, uint8_t* rx, uint32_t& rx_len) {
    const uint32_t ctl = dp_aux_ch_ctl(ch);
    if (!d.wait(ctl, kAuxSendBusy, 0, 10000)) return false;
    for (uint32_t i = 0; i < 5; ++i) {
        uint32_t w = 0;
        for (uint32_t b = 0; b < 4; ++b) w = w << 8 | (i * 4 + b < tx_len ? tx[i * 4 + b] : 0);
        if (i * 4 < tx_len) d.wr(dp_aux_ch_data(ch, i), w);
    }
    // skl_get_aux_send_ctl(): fast wake sync 18 and sync 32 pulses (intel_dp_aux.c:153-235)
    const uint32_t send = kAuxSendBusy | kAuxDone | bit(29) | kAuxTimeOutError | kAuxTimeOutMax | kAuxReceiveError |
                          tx_len << kAuxSizeShift | (18 - 1) << kAuxFwSyncShift | (32 - 1);
    uint32_t st = 0;
    for (uint32_t attempt = 0; attempt < 5; ++attempt) {
        d.wr(ctl, send);
        if (!d.wait(ctl, kAuxSendBusy, 0, 10000)) return false;
        st = d.rd(ctl);
        d.wr(ctl, st | kAuxDone | kAuxTimeOutError | kAuxReceiveError);
        if (st & kAuxTimeOutError) continue;
        if (st & kAuxReceiveError) {
            d.delay_us(500);
            continue;
        }
        if (st & kAuxDone) break;
    }
    if (!(st & kAuxDone) || (st & (kAuxTimeOutError | kAuxReceiveError))) return false;
    const uint32_t n = (st & kAuxSizeMask) >> kAuxSizeShift;
    if (n == 0 || n > 20) return false;
    rx_len = n < rx_len ? n : rx_len;
    for (uint32_t i = 0; i < rx_len; i += 4) {
        const uint32_t w = d.rd(dp_aux_ch_data(ch, i / 4));
        for (uint32_t b = 0; b < 4 && i + b < rx_len; ++b) rx[i + b] = static_cast<uint8_t>(w >> (24 - 8 * b));
    }
    return true;
}

// One AUX request with DEFER retries (drm_dp_dpcd_access / drm_dp_i2c_do_msg); returns the payload length.
int32_t aux_req(Device& d, const PortInfo& p, uint8_t req, uint32_t addr, const uint8_t* wbuf, uint32_t len,
                uint8_t* rbuf) {
    uint8_t tx[20];
    tx[0] = static_cast<uint8_t>(req << 4 | (addr >> 16 & 0xf));
    tx[1] = static_cast<uint8_t>(addr >> 8);
    tx[2] = static_cast<uint8_t>(addr);
    tx[3] = static_cast<uint8_t>(len ? len - 1 : 0);
    const bool write = !(req & 1);
    uint32_t tx_len = len ? 4 : 3;
    if (write && len)
        for (uint32_t i = 0; i < len; ++i) tx[tx_len++] = wbuf[i];
    for (uint32_t retry = 0; retry < 32; ++retry) {
        uint8_t rx[20];
        uint32_t rx_len = sizeof(rx);
        if (!aux_xfer(d, p, tx, tx_len, rx, rx_len)) return -1;
        const uint8_t reply = req & 8 ? rx[0] >> 4 & 3 : rx[0] >> 6 & 3;
        if ((req & 8) == 0 && (rx[0] >> 4 & 3) != kAuxReplyAck) { // native layer of an I2C reply
            if ((rx[0] >> 4 & 3) == kAuxReplyDefer) {
                d.delay_us(500);
                continue;
            }
            return -1;
        }
        if (reply == kAuxReplyDefer) {
            d.delay_us(500);
            continue;
        }
        if (reply != kAuxReplyAck) return -1;
        if (write) return static_cast<int32_t>(len);
        const uint32_t got = rx_len - 1;
        for (uint32_t i = 0; i < got && i < len; ++i) rbuf[i] = rx[1 + i];
        return static_cast<int32_t>(got < len ? got : len);
    }
    return -1;
}

void set_train_levels(Device& d, Output& o, uint32_t lanes) {
    uint32_t levels[4];
    for (uint32_t ln = 0; ln < 4; ++ln) levels[ln] = dp_level(o.dp.vswing[ln < lanes ? ln : 0], o.dp.preemph[ln < lanes ? ln : 0]);
    combo_phy_set_levels(d, *o.port, OutType::kDp, o.dp.rate, lanes, levels);
}

bool write_train_set(Device& d, Output& o, uint8_t pattern) {
    uint8_t buf[5];
    buf[0] = pattern;
    for (uint32_t ln = 0; ln < o.dp.lanes; ++ln) {
        buf[1 + ln] = static_cast<uint8_t>(o.dp.vswing[ln] | o.dp.preemph[ln] << 3);
        if (o.dp.vswing[ln] == 3) buf[1 + ln] |= kMaxSwingReached;
        if (o.dp.vswing[ln] + o.dp.preemph[ln] >= 3) buf[1 + ln] |= kMaxPreemphReached;
    }
    return dpcd_write(d, *o.port, kDpcdTrainingPatternSet, buf, 1 + o.dp.lanes);
}

// intel_get_adjust_train(): the highest request of all lanes, capped by the level table (intel_dp_link_training.c).
void adjust_train(Output& o, const uint8_t* status) {
    uint8_t vs = 0, pe = 0;
    for (uint32_t ln = 0; ln < o.dp.lanes; ++ln) {
        const uint8_t req = status[4 + ln / 2] >> (ln & 1) * 4;
        if ((req & 3) > vs) vs = req & 3;
        if ((req >> 2 & 3) > pe) pe = req >> 2 & 3;
    }
    if (vs + pe > 3) pe = static_cast<uint8_t>(3 - vs);
    for (uint32_t ln = 0; ln < 4; ++ln) o.dp.vswing[ln] = vs, o.dp.preemph[ln] = pe;
}

bool lanes_ok(const uint8_t* status, uint32_t lanes, uint8_t mask) {
    for (uint32_t ln = 0; ln < lanes; ++ln)
        if (((status[ln / 2] >> (ln & 1) * 4) & mask) != mask) return false;
    return true;
}

void set_source_pattern(Device& d, uint32_t trans, uint32_t pat) { d.rmw(dp_tp_ctl(trans), kDpTpTrainMask, pat); }

} // namespace

// icl_combo_phy_set_signal_levels() with icl_ddi_combo_vswing_program() (intel_ddi.c:1168-1283).
void combo_phy_set_levels(Device& d, const PortInfo& p, OutType t, uint32_t port_clock, uint32_t lanes,
                          const uint32_t* levels) {
    uint32_t n = 0;
    const tables::ComboBufTrans* tr = trans_table(t, port_clock, n);
    uint32_t v = d.rd(phy_reg(p, kPhyPcsDw1Ln0));
    v = t == OutType::kDp ? v | kCommonKeeperEn : v & ~kCommonKeeperEn;
    d.wr(phy_reg(p, kPhyPcsDw1Grp), v);
    for (uint32_t ln = 0; ln < 4; ++ln)
        d.rmw(phy_reg(p, phy_tx_ln(ln) + 4 * 4), kTxLoadgenSelect, loadgen(port_clock, lanes, ln));
    d.rmw(phy_reg(p, kPhyClDw5), 0, kSusClockConfig);
    d.wr(phy_reg(p, kPhyTxGrp + 5 * 4), d.rd(phy_reg(p, phy_tx_ln(0) + 5 * 4)) & ~kTxTrainingEn);

    v = d.rd(phy_reg(p, phy_tx_ln(0) + 5 * 4));
    v &= ~(7u << kTxScalingModeShift | 7u << kTxRtermShift | kTxCoeffPolarity | kTxCursorProgram | kTxTap2Dis | kTxTap3Dis);
    v |= 2u << kTxScalingModeShift | 6u << kTxRtermShift | kTxTap3Dis;
    d.wr(phy_reg(p, kPhyTxGrp + 5 * 4), v);
    for (uint32_t ln = 0; ln < 4; ++ln) {
        const tables::ComboBufTrans& e = tr[levels[ln] < n ? levels[ln] : n - 1];
        d.rmw(phy_reg(p, phy_tx_ln(ln) + 2 * 4), kTxSwingUpper | 7u << kTxSwingLowerShift | kTxRcompScalarMask,
              (e.dw2_swing_sel >> 3 ? kTxSwingUpper : 0) | (e.dw2_swing_sel & 7u) << kTxSwingLowerShift | 0x98);
    }
    for (uint32_t ln = 0; ln < 4; ++ln) { // per lane: a GRP write would overwrite the loadgen selection
        const tables::ComboBufTrans& e = tr[levels[ln] < n ? levels[ln] : n - 1];
        d.rmw(phy_reg(p, phy_tx_ln(ln) + 4 * 4), 0x3fu << kTxPostCursor1Shift | 0x3fu << kTxPostCursor2Shift | 0x3f,
              uint32_t{e.dw4_post_cursor_1} << kTxPostCursor1Shift | uint32_t{e.dw4_post_cursor_2} << kTxPostCursor2Shift |
                  e.dw4_cursor_coeff);
    }
    for (uint32_t ln = 0; ln < 4; ++ln) {
        const tables::ComboBufTrans& e = tr[levels[ln] < n ? levels[ln] : n - 1];
        d.rmw(phy_reg(p, phy_tx_ln(ln) + 7 * 4), kTxNScalarMask, uint32_t{e.dw7_n_scalar} << kTxNScalarShift);
    }
    d.wr(phy_reg(p, kPhyTxGrp + 5 * 4), d.rd(phy_reg(p, phy_tx_ln(0) + 5 * 4)) | kTxTrainingEn);
}

// intel_combo_phy_power_up_lanes() without lane reversal (intel_combo_phy.c:260-307).
void combo_phy_power_up_lanes(Device& d, const PortInfo& p, uint32_t lanes) {
    const uint32_t mask = lanes == 1 ? 0xeu : lanes == 2 ? 0xcu : 0;
    d.rmw(phy_reg(p, kPhyClDw10), 0xfu << 4, mask << 4);
}

// dg1_hpd_irq_setup(): invert DDI A-D, 250 us filter, enable detection on all four pins (intel_hotplug_irq.c:843-903).
void hpd_init(Device& d) {
    d.rmw(kSouthChicken1, 0, kInvertDdiAtoDHpd);
    d.wr(kShpdFilterCnt, kShpdFilter250);
    uint32_t clr = 0, set = 0;
    for (const PortInfo& p : kPorts) clr |= 0xfu << (p.hpd * 4), set |= shotplug_ddi_enable(p.hpd);
    d.rmw(kShotplugCtlDdi, clr, set);
}

bool hpd_connected(Device& d, const PortInfo& p) { return (d.rd(kSdeIsr) & sde_ddi_hotplug(p.hpd)) != 0; }

bool aux_xfer(Device& d, const PortInfo& p, const uint8_t* tx, uint32_t tx_len, uint8_t* rx, uint32_t& rx_len) {
    return aux_send(d, p.port, tx, tx_len, rx, rx_len);
}

bool dpcd_read(Device& d, const PortInfo& p, uint32_t addr, uint8_t* buf, uint32_t len) {
    for (uint32_t off = 0; off < len;) {
        const uint32_t n = len - off > 16 ? 16 : len - off;
        const int32_t got = aux_req(d, p, kAuxNativeRead, addr + off, nullptr, n, buf + off);
        if (got <= 0) return false;
        off += static_cast<uint32_t>(got);
    }
    return true;
}

bool dpcd_write(Device& d, const PortInfo& p, uint32_t addr, const uint8_t* buf, uint32_t len) {
    for (uint32_t off = 0; off < len;) {
        const uint32_t n = len - off > 16 ? 16 : len - off;
        if (aux_req(d, p, kAuxNativeWrite, addr + off, buf + off, n, nullptr) != static_cast<int32_t>(n)) return false;
        off += n;
    }
    return true;
}

// E-DDC over I2C-over-AUX: segment pointer 0x30, offset and 16 byte reads at 0x50 (drm_dp_i2c_xfer).
bool aux_edid(Device& d, const PortInfo& p, gpu::Vec<uint8_t>& out) {
    auto read_block = [&](uint32_t block, uint8_t* dst) {
        const uint8_t seg = static_cast<uint8_t>(block / 2), off = static_cast<uint8_t>(block % 2 * 128);
        if (seg) {
            if (aux_req(d, p, kAuxI2cWrite | kAuxI2cMot, 0x30, nullptr, 0, nullptr) < 0) return false;
            if (aux_req(d, p, kAuxI2cWrite | kAuxI2cMot, 0x30, &seg, 1, nullptr) != 1) return false;
        }
        bool ok = aux_req(d, p, kAuxI2cWrite | kAuxI2cMot, 0x50, nullptr, 0, nullptr) >= 0 &&
                  aux_req(d, p, kAuxI2cWrite | kAuxI2cMot, 0x50, &off, 1, nullptr) == 1 &&
                  aux_req(d, p, kAuxI2cRead | kAuxI2cMot, 0x50, nullptr, 0, nullptr) >= 0;
        for (uint32_t i = 0; ok && i < 128;) {
            const int32_t got = aux_req(d, p, kAuxI2cRead | kAuxI2cMot, 0x50, nullptr, 16, dst + i);
            ok = got > 0;
            i += got > 0 ? static_cast<uint32_t>(got) : 0;
        }
        (void)aux_req(d, p, kAuxI2cRead, 0x50, nullptr, 0, nullptr); // stop
        return ok;
    };
    out.clear();
    if (!out.resize(128) || !read_block(0, out.data())) return false;
    const uint32_t ext = out[126];
    if (ext && out.resize(128u * (1 + ext)))
        for (uint32_t b = 1; b <= ext; ++b)
            if (!read_block(b, out.data() + 128 * b)) {
                (void)out.resize(128u * b);
                break;
            }
    return true;
}

bool dp_sink_power_on(Device& d, const PortInfo& p) {
    const uint8_t d0 = 1;
    for (uint32_t i = 0; i < 3; ++i) {
        if (dpcd_write(d, p, kDpcdSetPower, &d0, 1)) {
            d.delay_us(1000);
            return true;
        }
        d.delay_us(1000);
    }
    return false;
}

// DDI_BUF_CTL / DP_TP_CTL bring-up, clock recovery and channel equalization
// (intel_ddi_prepare_link_retrain(), intel_dp_link_train_phy(); DisplayPort 1.4 section 3.5.1.2).
bool dp_link_train(Device& d, Output& o, uint32_t trans) {
    const PortInfo& p = *o.port;
    const uint32_t lanes = o.dp.lanes;
    for (uint32_t ln = 0; ln < 4; ++ln) o.dp.vswing[ln] = o.dp.preemph[ln] = 0;
    set_train_levels(d, o, lanes);
    combo_phy_power_up_lanes(d, p, lanes);
    (void)dp_sink_power_on(d, p);

    uint8_t cfg[2] = {static_cast<uint8_t>(o.dp.rate / 27000), static_cast<uint8_t>(lanes | (o.dp.enhanced ? 0x80 : 0))};
    const uint8_t spread[2] = {0, 1}; // DOWNSPREAD_CTRL 0, MAIN_LINK_CHANNEL_CODING_SET 8b/10b
    if (!dpcd_write(d, p, kDpcdLinkBwSet, cfg, 2) || !dpcd_write(d, p, kDpcdDownspreadCtrl, spread, 2))
        return d.fail("dp: link configuration write failed");

    d.wr(dp_tp_ctl(trans), kDpTpEnable | kDpTpPat1 | (o.dp.enhanced ? kDpTpEnhancedFrame : 0));
    (void)d.rd(dp_tp_ctl(trans));
    d.wr(ddi_buf_ctl(p.port), kDdiBufEnable | ddi_port_width(lanes));
    (void)d.rd(ddi_buf_ctl(p.port));
    if (!d.wait(ddi_buf_ctl(p.port), kDdiBufIsIdle, 0, 10000)) d.log("dp: DDI buffer still idle");

    uint8_t st[6];
    bool cr = false;
    uint8_t last_vs = 0xff;
    for (uint32_t loop = 0, same = 0; loop < 10 && same < 5; ++loop) {
        if (!write_train_set(d, o, 1 | kTpsScramblingDisable)) return d.fail("dp: TPS1 write failed");
        d.delay_us(100);
        if (!dpcd_read(d, p, kDpcdLaneStatus, st, 6)) return d.fail("dp: lane status read failed");
        if (lanes_ok(st, lanes, kLaneCrDone)) {
            cr = true;
            break;
        }
        adjust_train(o, st);
        same = o.dp.vswing[0] == last_vs ? same + 1 : 0;
        last_vs = o.dp.vswing[0];
        set_train_levels(d, o, lanes);
    }
    if (!cr) return d.fail("dp: clock recovery failed");

    // Channel equalization pattern: TPS4 (HBR3, scrambled), TPS3 (HBR2) or TPS2 (intel_dp_training_pattern()).
    uint8_t pattern = 2;
    uint32_t src_pat = kDpTpPat2;
    if (o.dp.rate >= 810000 && (o.dp.dpcd[3] & 0x80)) pattern = 7, src_pat = kDpTpPat4;
    else if (o.dp.rate >= 540000 && (o.dp.dpcd[2] & 0x40)) pattern = 3, src_pat = kDpTpPat3;
    set_source_pattern(d, trans, src_pat);
    const uint32_t interval = o.dp.dpcd[0xe] & 0x7f;
    bool eq = false;
    for (uint32_t loop = 0; loop < 6; ++loop) {
        if (!write_train_set(d, o, static_cast<uint8_t>(pattern | (pattern == 7 ? 0 : kTpsScramblingDisable))))
            return d.fail("dp: training pattern write failed");
        d.delay_us(interval ? interval * 4000 : 400);
        if (!dpcd_read(d, p, kDpcdLaneStatus, st, 6)) return d.fail("dp: lane status read failed");
        if (!lanes_ok(st, lanes, kLaneCrDone)) break;
        if (lanes_ok(st, lanes, kLaneCrDone | kLaneEqDone | kLaneSymbolLocked) && (st[2] & kInterlaneAlignDone)) {
            eq = true;
            break;
        }
        adjust_train(o, st);
        set_train_levels(d, o, lanes);
    }
    const uint8_t off = 0;
    (void)dpcd_write(d, p, kDpcdTrainingPatternSet, &off, 1);
    if (!eq) return d.fail("dp: channel equalization failed");
    set_source_pattern(d, trans, kDpTpNormal);
    d.log("dp: link trained, rate kHz ", o.dp.rate, " lanes ", lanes);
    return true;
}

// drm_dp_bw_overhead() and intel_dp_effective_data_rate() for 8b/10b SST without FEC; returns kB/s.
uint32_t dp_required_rate(uint32_t pixel_khz, uint32_t hdisplay, uint32_t lanes, uint32_t bpp) {
    const uint32_t bpp16 = bpp * 16, den = hdisplay * bpp16;
    const uint32_t cycles = (den + 16 * 8 * lanes - 1) / (16 * 8 * lanes);
    const uint64_t num = static_cast<uint64_t>(cycles) * 8 * lanes * 1000000 * 16;
    const uint64_t overhead = (num + den - 1) / den;
    const uint64_t rate_num = static_cast<uint64_t>(pixel_khz) * bpp16 * overhead;
    constexpr uint32_t kDen = 1000000u * 16 * 8;
    return static_cast<uint32_t>((rate_num + kDen - 1) / kDen);
}

// intel_link_compute_m_n() with the fixed N values (intel_display.c:2520-2567).
void dp_m_n(uint32_t pixel_khz, uint32_t bpp, uint32_t lanes, uint32_t rate, DpMn& out) {
    auto reduce = [](uint64_t m, uint32_t n, uint32_t& om, uint32_t& on) {
        while (m > 0xffffff || n > 0xffffff) m >>= 1, n >>= 1;
        om = static_cast<uint32_t>(m), on = n;
    };
    const uint64_t data_m = (static_cast<uint64_t>(pixel_khz) * bpp * 16 + 16 * 8 - 1) >> 7;
    const uint32_t data_n = static_cast<uint32_t>((static_cast<uint64_t>(rate) * 10 * lanes * 800000) / 8000000);
    reduce((data_m * 0x8000000) / data_n, 0x8000000, out.data_m, out.data_n);
    reduce((static_cast<uint64_t>(pixel_khz) * 0x80000) / rate, 0x80000, out.link_m, out.link_n);
    out.tu = 64;
}

} // namespace fb::xe
