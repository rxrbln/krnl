// Synopsys DesignWare I2C master driver (JH7110 / StarFive VisionFive 2)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "busses/busses.h"
#include "common/hwio.h"
#include "common/mem.h"
#include "common/pci_client.h"

namespace i2c {
namespace {

// DesignWare I2C register offsets (32-bit MMIO, stride 4 bytes).
constexpr uint32_t kRegCon        = 0x00u; // Control
constexpr uint32_t kRegTar        = 0x04u; // Target address
constexpr uint32_t kRegDataCmd    = 0x10u; // TX/RX data and command
constexpr uint32_t kRegSsHcnt     = 0x14u; // Standard speed SCL high count
constexpr uint32_t kRegSsLcnt     = 0x18u; // Standard speed SCL low count
constexpr uint32_t kRegFsHcnt     = 0x1Cu; // Fast speed SCL high count
constexpr uint32_t kRegFsLcnt     = 0x20u; // Fast speed SCL low count
constexpr uint32_t kRegIntrMask   = 0x30u;
constexpr uint32_t kRegRawIntr    = 0x34u;
constexpr uint32_t kRegRxTl       = 0x38u;
constexpr uint32_t kRegTxTl       = 0x3Cu;
constexpr uint32_t kRegClrIntr    = 0x40u;
constexpr uint32_t kRegClrRxUnder = 0x44u;
constexpr uint32_t kRegClrRxOver  = 0x48u;
constexpr uint32_t kRegClrTxOver  = 0x4Cu;
constexpr uint32_t kRegClrRdReq   = 0x50u;
constexpr uint32_t kRegClrTxAbrt  = 0x54u;
constexpr uint32_t kRegClrRxDone  = 0x58u;
constexpr uint32_t kRegClrActivity = 0x5Cu;
constexpr uint32_t kRegClrStopDet = 0x60u;
constexpr uint32_t kRegClrStartDet = 0x64u;
constexpr uint32_t kRegClrGenCall = 0x68u;
constexpr uint32_t kRegEnable     = 0x6Cu;
constexpr uint32_t kRegStatus     = 0x70u;
constexpr uint32_t kRegTxFlr      = 0x74u;
constexpr uint32_t kRegRxFlr      = 0x78u;
constexpr uint32_t kRegSdaHold    = 0x7Cu;
constexpr uint32_t kRegTxAbrtSrc  = 0x80u;
constexpr uint32_t kRegEnableStat = 0x9Cu;
constexpr uint32_t kRegCompParam1 = 0xF4u;
constexpr uint32_t kRegCompVersion = 0xF8u;
constexpr uint32_t kRegCompType   = 0xFCu;

constexpr uint32_t kConMaster       = 1u << 0;
constexpr uint32_t kConSpeedStd     = 1u << 1;
constexpr uint32_t kConSpeedFast    = 2u << 1;
constexpr uint32_t kConSpeedMask    = 3u << 1;
constexpr uint32_t kConRestartEn    = 1u << 5;
constexpr uint32_t kConSlaveDisable = 1u << 6;

constexpr uint32_t kDataMask    = 0xFFu;
constexpr uint32_t kDataRead    = 1u << 8;
constexpr uint32_t kDataStop    = 1u << 9;
constexpr uint32_t kDataRestart = 1u << 10;

constexpr uint32_t kStatusActivity = 1u << 0;

constexpr uint32_t kRawRxUnder  = 1u << 0;
constexpr uint32_t kRawRxOver   = 1u << 1;
constexpr uint32_t kRawTxOver   = 1u << 3;
constexpr uint32_t kRawTxAbrt   = 1u << 6;
constexpr uint32_t kRawStopDet  = 1u << 9;

constexpr uint32_t kAbrt7bAddrNoAck  = 1u << 0;
constexpr uint32_t kAbrt10Addr1NoAck = 1u << 1;
constexpr uint32_t kAbrt10Addr2NoAck = 1u << 2;
constexpr uint32_t kAbrtTxDataNoAck  = 1u << 3;
constexpr uint32_t kAbrtGCallNoAck   = 1u << 4;
constexpr uint32_t kAbrtGCallRead    = 1u << 5;
constexpr uint32_t kAbrtArbLost      = 1u << 12;
constexpr uint32_t kAbrtNoAck = kAbrt7bAddrNoAck | kAbrt10Addr1NoAck | kAbrt10Addr2NoAck |
                               kAbrtTxDataNoAck | kAbrtGCallNoAck;

constexpr uint32_t kEnableStatusBit = 1u << 0;
constexpr uint32_t kCompTypeValue   = 0x44570140u;
constexpr uint32_t kSdaHoldMinVersion = 0x3131312Au;

constexpr uint32_t kDefaultClk = 49'500'000u;
constexpr uint32_t kTargetHz   = 100'000u;
constexpr uint32_t kFallNs     = 510u;
constexpr uint32_t kSdaHoldNs  = 300u;
constexpr size_t   kMaxMsgs    = abi::kI2cXferMaxMsgs;

struct DwI2c {
    SmbusHost host{};
    uintptr_t base = 0;
    uint32_t clk_hz = 0;
    uint32_t ss_hcnt = 0;
    uint32_t ss_lcnt = 0;
    uint32_t fs_hcnt = 0;
    uint32_t fs_lcnt = 0;
    uint32_t sda_hold = 0;
    uint32_t tx_fifo = 2;
    uint32_t rx_fifo = 2;
    uint32_t master_cfg = 0;

    uint32_t rd(uint32_t off) const { return usr::mmio_le_r32(base + off); }
    void     wr(uint32_t off, uint32_t v) const { usr::mmio_le_w32(base + off, v); }

    static uint32_t scl_hcnt(uint32_t clk, uint32_t ns) {
        const uint64_t cycles = (static_cast<uint64_t>(clk) * (ns + kFallNs) + 500'000'000ULL) / 1'000'000'000ULL;
        return cycles > 3u ? static_cast<uint32_t>(cycles - 3u) : 1u;
    }

    static uint32_t scl_lcnt(uint32_t clk, uint32_t ns) {
        const uint64_t cycles = (static_cast<uint64_t>(clk) * (ns + kFallNs) + 500'000'000ULL) / 1'000'000'000ULL;
        return cycles > 1u ? static_cast<uint32_t>(cycles - 1u) : 1u;
    }

    void clear_intr() const {
        (void)rd(kRegClrIntr);
        (void)rd(kRegClrRxUnder);
        (void)rd(kRegClrRxOver);
        (void)rd(kRegClrTxOver);
        (void)rd(kRegClrRdReq);
        (void)rd(kRegClrTxAbrt);
        (void)rd(kRegClrRxDone);
        (void)rd(kRegClrActivity);
        (void)rd(kRegClrStopDet);
        (void)rd(kRegClrStartDet);
        (void)rd(kRegClrGenCall);
    }

    bool disable(uint32_t timeout_us = 20'000u) const {
        wr(kRegEnable, 0);
        const uint64_t deadline = now_us() + timeout_us;
        for (;;) {
            if ((rd(kRegEnableStat) & kEnableStatusBit) == 0) return true;
            if (now_us() >= deadline) return false;
            udelay(25);
        }
    }

    bool wait_idle(uint32_t timeout_us) const {
        const uint64_t deadline = now_us() + timeout_us;
        for (;;) {
            if ((rd(kRegStatus) & kStatusActivity) == 0) return true;
            if (now_us() >= deadline) return false;
            udelay(10);
        }
    }

    bool write_config() const {
        if (!disable()) return false;
        wr(kRegSsHcnt, ss_hcnt);
        wr(kRegSsLcnt, ss_lcnt);
        wr(kRegFsHcnt, fs_hcnt);
        wr(kRegFsLcnt, fs_lcnt);
        if (sda_hold) wr(kRegSdaHold, sda_hold);
        wr(kRegTxTl, tx_fifo / 2u);
        wr(kRegRxTl, 0);
        wr(kRegIntrMask, 0);
        wr(kRegCon, master_cfg);
        clear_intr();
        return true;
    }

    int32_t xfer(Msg* msgs, size_t n, uint32_t timeout_us) const {
        if (!msgs || n == 0 || n > kMaxMsgs) return abi::kErrInval;
        for (size_t i = 0; i < n; ++i) {
            const Msg& m = msgs[i];
            if (m.flags & abi::kI2cMsgTen) return abi::kErrNotImpl;
            if (m.flags & abi::kI2cMsgNoStart) return abi::kErrNotImpl;
            if (m.len == 0) return abi::kErrNotImpl; // DesignWare has no zero-length message
            if (!m.buf) return abi::kErrInval;
            if (m.addr != msgs[0].addr) return abi::kErrInval;
        }

        if (!write_config()) return abi::kErrTimedOut;
        if (!wait_idle(timeout_us)) {
            wr(kRegEnable, 0);
            return abi::kErrTimedOut;
        }

        wr(kRegTar, static_cast<uint32_t>(msgs[0].addr & 0x7Fu));
        clear_intr();
        wr(kRegEnable, 1);
        (void)rd(kRegEnableStat);

        uint32_t tx_off[kMaxMsgs]{};
        uint32_t rx_total[kMaxMsgs]{};
        uint32_t rx_off[kMaxMsgs]{};
        for (size_t i = 0; i < n; ++i) rx_total[i] = msgs[i].len;

        size_t next_tx = 0;
        size_t next_rx = 0;
        uint32_t rx_outstanding = 0;
        int32_t err = 0;

        auto pump_tx = [&]() {
            for (;;) {
                while (next_tx < n) {
                    const Msg& m = msgs[next_tx];
                    const bool recv_len = (m.flags & abi::kI2cMsgRecvLen) != 0;
                    if (tx_off[next_tx] >= rx_total[next_tx] && !recv_len) {
                        ++next_tx;
                        continue;
                    }
                    break;
                }
                if (next_tx >= n) return;

                Msg& m = msgs[next_tx];
                const bool recv_len = (m.flags & abi::kI2cMsgRecvLen) != 0;
                if (recv_len && tx_off[next_tx] >= rx_total[next_tx]) return;

                const uint32_t txflr = rd(kRegTxFlr);
                const uint32_t rxflr = rd(kRegRxFlr);
                uint32_t tx_limit = tx_fifo > txflr ? tx_fifo - txflr : 0;
                uint32_t rx_space = rx_fifo > rxflr ? rx_fifo - rxflr : 0;
                if (tx_limit == 0) return;

                const bool is_read = (m.flags & abi::kI2cMsgRead) != 0;
                if (is_read && (rx_space == 0 || rx_outstanding >= rx_fifo)) return;

                while (tx_limit > 0 && tx_off[next_tx] < rx_total[next_tx]) {
                    uint32_t cmd = 0;
                    if (next_tx > 0 && tx_off[next_tx] == 0) cmd |= kDataRestart;
                    const bool last_cmd = (next_tx + 1 == n) &&
                                          (tx_off[next_tx] + 1 == rx_total[next_tx]);
                    if (last_cmd && !recv_len) cmd |= kDataStop;

                    if (is_read) {
                        if (rx_space == 0 || rx_outstanding >= rx_fifo) break;
                        wr(kRegDataCmd, cmd | kDataRead);
                        ++rx_outstanding;
                        --rx_space;
                    } else {
                        wr(kRegDataCmd, cmd | m.buf[tx_off[next_tx]]);
                    }
                    ++tx_off[next_tx];
                    --tx_limit;
                }
                if (tx_off[next_tx] < rx_total[next_tx]) return;
                if (msgs[next_tx].flags & abi::kI2cMsgRecvLen) return;
            }
        };

        auto drain_rx = [&]() {
            while (err == 0) {
                const uint32_t rxflr = rd(kRegRxFlr);
                if (rxflr == 0) break;
                while (next_rx < n) {
                    Msg& m = msgs[next_rx];
                    if (!(m.flags & abi::kI2cMsgRead)) { ++next_rx; continue; }
                    if (rx_off[next_rx] >= rx_total[next_rx] &&
                        !(m.flags & abi::kI2cMsgRecvLen)) {
                        ++next_rx;
                        continue;
                    }
                    break;
                }
                if (next_rx >= n) {
                    err = abi::kI2cErrProto;
                    break;
                }
                Msg& m = msgs[next_rx];
                const uint32_t val = rd(kRegDataCmd) & kDataMask;
                if (rx_outstanding) --rx_outstanding;
                const uint32_t off = rx_off[next_rx];
                if ((m.flags & abi::kI2cMsgRecvLen) && off == 0) {
                    if (val == 0 || val > kBlockMax) {
                        err = abi::kI2cErrProto;
                        break;
                    }
                    const uint32_t total = rx_total[next_rx] + val;
                    m.len = static_cast<uint16_t>(total);
                    rx_total[next_rx] = total;
                    m.flags = static_cast<uint16_t>(m.flags & ~abi::kI2cMsgRecvLen);
                }
                if (off >= rx_total[next_rx]) {
                    err = abi::kI2cErrProto;
                    break;
                }
                m.buf[off] = static_cast<uint8_t>(val);
                rx_off[next_rx] = off + 1;
            }
        };

        pump_tx();
        bool got_stop = false;
        const uint64_t deadline = now_us() + timeout_us;
        for (;;) {
            pump_tx();
            drain_rx();
            if (err) break;

            const uint32_t raw = rd(kRegRawIntr);
            if (raw & kRawTxAbrt) {
                const uint32_t src = rd(kRegTxAbrtSrc);
                (void)rd(kRegClrTxAbrt);
                if (src & kAbrtNoAck) err = abi::kI2cErrNak;
                else if (src & kAbrtArbLost) err = abi::kI2cErrArbLost;
                else if (src & kAbrtGCallRead) err = abi::kErrInval;
                else err = abi::kI2cErrProto;
                break;
            }
            if (raw & (kRawRxOver | kRawTxOver | kRawRxUnder)) {
                if (raw & kRawRxOver) (void)rd(kRegClrRxOver);
                if (raw & kRawTxOver) (void)rd(kRegClrTxOver);
                if (raw & kRawRxUnder) (void)rd(kRegClrRxUnder);
                err = abi::kI2cErrProto;
                break;
            }
            if (raw & kRawStopDet) {
                (void)rd(kRegClrStopDet);
                got_stop = true;
                pump_tx();
                drain_rx();
                break;
            }
            if (now_us() >= deadline) {
                err = abi::kErrTimedOut;
                break;
            }
            udelay(5);
        }

        wr(kRegEnable, 0); // Linux does not wait here either; the next transfer disables cleanly
        if (err) return err;
        if (!got_stop || next_tx < n) return abi::kI2cErrProto;
        for (size_t i = 0; i < n; ++i) {
            if (msgs[i].flags & abi::kI2cMsgRead) {
                if (msgs[i].flags & abi::kI2cMsgRecvLen) return abi::kI2cErrProto;
                if (rx_off[i] != rx_total[i]) return abi::kI2cErrProto;
            } else if (tx_off[i] != rx_total[i]) {
                return abi::kI2cErrProto;
            }
        }
        return static_cast<int32_t>(n);
    }
};

int32_t dw_i2c_master_xfer(Adapter& ad, Msg* msgs, size_t n) {
    const auto* dw = static_cast<const DwI2c*>(ad.priv);
    if (!dw) return abi::kErrInval;
    return dw->xfer(msgs, n, ad.timeout_us);
}

constexpr AdapterOps kDwI2cOps = {
    .master_xfer = dw_i2c_master_xfer,
    .smbus_xfer = nullptr,
};

bool already_registered(const Vec<SmbusHost*>& out, uintptr_t mmio_va) {
    for (const SmbusHost* h : out) {
        if (reinterpret_cast<uintptr_t>(h->mmio) == mmio_va) return true;
    }
    return false;
}

} // namespace

size_t probe_dw_i2c(abi::IoRing& /*ring*/, const abi::PlatformDevInfo& dev, Vec<SmbusHost*>& out) {
    if (dev.kind != abi::kPlatformJh7110I2c || !dev.mmio_va || dev.mmio_size < kRegCompType + 4u) return 0;
    const uintptr_t va = static_cast<uintptr_t>(dev.mmio_va);
    if (already_registered(out, va)) return 0;

    if (usr::mmio_le_r32(va + kRegCompType) != kCompTypeValue) {
        Line().s("[i2c] DesignWare I2C at ").hex(static_cast<uint64_t>(va), 8)
              .s(" has no DesignWare type register").log();
        return 0;
    }

    auto* dw = static_cast<DwI2c*>(usr::malloc(sizeof(DwI2c)));
    if (!dw) return 0;
    *dw = DwI2c{};
    dw->base = va;
    dw->clk_hz = dev.clock_hz ? dev.clock_hz : kDefaultClk;

    const uint32_t param = dw->rd(kRegCompParam1);
    dw->tx_fifo = ((param >> 16) & 0xFFu) + 1u;
    dw->rx_fifo = ((param >> 8) & 0xFFu) + 1u;
    if (dw->tx_fifo < 2u) dw->tx_fifo = 2u;
    if (dw->rx_fifo < 2u) dw->rx_fifo = 2u;

    dw->ss_hcnt = DwI2c::scl_hcnt(dw->clk_hz, 4000u);
    dw->ss_lcnt = DwI2c::scl_lcnt(dw->clk_hz, 4700u);
    dw->fs_hcnt = DwI2c::scl_hcnt(dw->clk_hz, 600u);
    dw->fs_lcnt = DwI2c::scl_lcnt(dw->clk_hz, 1300u);

    const uint32_t version = dw->rd(kRegCompVersion);
    if (version >= kSdaHoldMinVersion) {
        const uint32_t tx_cycles = static_cast<uint32_t>(
            (static_cast<uint64_t>(dw->clk_hz) * kSdaHoldNs + 500'000'000ULL) / 1'000'000'000ULL);
        dw->sda_hold = (1u << 16) | (tx_cycles ? tx_cycles : 1u);
    }

    dw->master_cfg = kConMaster | kConSlaveDisable | kConRestartEn | kConSpeedStd;
    if (kTargetHz > 100'000u) {
        dw->master_cfg &= ~kConSpeedMask;
        dw->master_cfg |= kConSpeedFast;
    }

    dw->host.mmio = reinterpret_cast<volatile uint8_t*>(va);
    Adapter& ad = dw->host.ad;
    ad.ops = &kDwI2cOps;
    ad.priv = dw;
    ad.hw_func = abi::kI2cFuncI2c | (abi::kI2cFuncSmbusEmul & ~abi::kI2cFuncQuick) | abi::kI2cFuncReadBlockData;
    ad.no_zero_len = true;
    ad.timeout_us = 100'000u;
    ad.retries = 2;
    ad.driver = "dw-i2c";
    set_name(ad, "DesignWare I2C", nullptr, static_cast<uint32_t>(out.size()));

    if (!dw->write_config()) {
        Line().s("[i2c] ").s(ad.name).s(" is stuck disabled").log();
        usr::free(dw);
        return 0;
    }

    if (!out.push(&dw->host)) {
        usr::free(dw);
        return 0;
    }

    Line().s("[i2c] ").s(ad.name).s(" (clk=").u(dw->clk_hz / 1000u)
          .s(" kHz, hcnt=").u(dw->ss_hcnt).s(" lcnt=").u(dw->ss_lcnt)
          .s(", fifo=").u(dw->tx_fifo).s("/").u(dw->rx_fifo).s(")").log();
    return 1;
}

size_t probe_dw_i2c_pci(PciFn& fn, Vec<SmbusHost*>& out) {
    const bool lpss = intel_lpss_i2c(fn.info.vendor, fn.info.device);
    if ((fn.info.cls != 0x0Cu && !(lpss && fn.info.cls == 0x11u)) || fn.info.sub != 0x80u) return 0;
    const uintptr_t va = abi::pci_bar_va(fn.info, 0);
    if (!va || fn.info.bar[0].size < kRegCompType + 4u) return 0;
    if (already_registered(out, va)) return 0;

    // PCI binding already enables memory decoding. These LPSS hosts use programmed I/O only.
    if (!lpss && fn.ring) usr::pci_dma_on(*fn.ring, fn.bdf);

    // Intel LPSS PCI DesignWare I2C controllers hold the core in reset at private register +0x204.
    constexpr uint32_t kLpssPrivResets = 0x204u;
    constexpr uint32_t kLpssResetRelease = 0x7u; // Host controller + DMA reset release
    uint32_t comp = usr::mmio_le_r32(va + kRegCompType);
    if (comp != kCompTypeValue && fn.info.vendor == kPciVendorIntel && fn.info.bar[0].size >= kLpssPrivResets + 4u) {
        usr::mmio_le_w32(va + kLpssPrivResets, kLpssResetRelease);
        udelay(100);
        comp = usr::mmio_le_r32(va + kRegCompType);
    }
    if (comp != kCompTypeValue) return 0;

    auto* dw = static_cast<DwI2c*>(usr::malloc(sizeof(DwI2c)));
    if (!dw) return 0;
    *dw = DwI2c{};
    dw->base = va;
    // Intel LPSS typical input clock is 133 MHz (120-216 MHz across SKL..MTL); preserve BIOS timing if valid.
    dw->clk_hz = (fn.info.vendor == kPciVendorIntel) ? 133'000'000u : 100'000'000u;

    const uint32_t param = dw->rd(kRegCompParam1);
    dw->tx_fifo = ((param >> 16) & 0xFFu) + 1u;
    dw->rx_fifo = ((param >> 8) & 0xFFu) + 1u;
    if (dw->tx_fifo < 2u) dw->tx_fifo = 2u;
    if (dw->rx_fifo < 2u) dw->rx_fifo = 2u;

    const uint32_t cur_ss_h = dw->rd(kRegSsHcnt) & 0xFFFFu;
    const uint32_t cur_ss_l = dw->rd(kRegSsLcnt) & 0xFFFFu;
    const uint32_t cur_fs_h = dw->rd(kRegFsHcnt) & 0xFFFFu;
    const uint32_t cur_fs_l = dw->rd(kRegFsLcnt) & 0xFFFFu;
    dw->ss_hcnt = (cur_ss_h >= 6u && cur_ss_h < 0x8000u) ? cur_ss_h : DwI2c::scl_hcnt(dw->clk_hz, 4000u);
    dw->ss_lcnt = (cur_ss_l >= 8u && cur_ss_l < 0x8000u) ? cur_ss_l : DwI2c::scl_lcnt(dw->clk_hz, 4700u);
    dw->fs_hcnt = (cur_fs_h >= 6u && cur_fs_h < 0x8000u) ? cur_fs_h : DwI2c::scl_hcnt(dw->clk_hz, 600u);
    dw->fs_lcnt = (cur_fs_l >= 8u && cur_fs_l < 0x8000u) ? cur_fs_l : DwI2c::scl_lcnt(dw->clk_hz, 1300u);

    const uint32_t version = dw->rd(kRegCompVersion);
    if (version >= kSdaHoldMinVersion) {
        const uint32_t cur_hold = dw->rd(kRegSdaHold);
        if (cur_hold & 0xFFFFu) {
            dw->sda_hold = cur_hold;
        } else {
            const uint32_t tx_cycles = static_cast<uint32_t>(
                (static_cast<uint64_t>(dw->clk_hz) * kSdaHoldNs + 500'000'000ULL) / 1'000'000'000ULL);
            dw->sda_hold = (1u << 16) | (tx_cycles ? tx_cycles : 1u);
        }
    }

    // Modern I2C-HID touchpads run at 400 kHz Fast Mode.
    dw->master_cfg = kConMaster | kConSlaveDisable | kConRestartEn | kConSpeedFast;

    dw->host.mmio = reinterpret_cast<volatile uint8_t*>(va);
    Adapter& ad = dw->host.ad;
    ad.ops = &kDwI2cOps;
    ad.priv = dw;
    ad.pci_bdf = fn.bdf;
    ad.hw_func = abi::kI2cFuncI2c | (abi::kI2cFuncSmbusEmul & ~abi::kI2cFuncQuick) | abi::kI2cFuncReadBlockData;
    ad.no_zero_len = true;
    ad.timeout_us = 100'000u;
    ad.retries = 2;
    ad.driver = "dw-i2c";
    set_name(ad, fn.info.vendor == kPciVendorIntel ? "Intel LPSS DesignWare I2C" : "AMD DesignWare I2C",
             nullptr, static_cast<uint32_t>(out.size()));

    if (!dw->write_config()) {
        Line().s("[i2c] ").s(ad.name).s(" at ").bdf(fn.info).s(" is stuck disabled").log();
        usr::free(dw);
        return 0;
    }

    if (!out.push(&dw->host)) {
        usr::free(dw);
        return 0;
    }

    Line().s("[i2c] ").s(ad.name).s(" at ").bdf(fn.info)
          .s(" (fs=").u(dw->fs_hcnt).s("/").u(dw->fs_lcnt)
          .s(", fifo=").u(dw->tx_fifo).s("/").u(dw->rx_fifo).s(")").log();
    return 1;
}

} // namespace i2c
