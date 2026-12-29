// Allwinner TWI (sun6i-a31 / sun20i-d1 / mv64xxx-compatible) I2C master driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/platform.h"
#include "busses/busses.h"
#include "common/mem.h"

namespace i2c {
namespace {

// Allwinner TWI register offsets (32-bit MMIO, stride 4 bytes).
constexpr uint32_t kTwiAddr = 0x00u; // Slave address
constexpr uint32_t kTwiXadr = 0x04u; // Extended slave address
constexpr uint32_t kTwiData = 0x08u; // Data byte
constexpr uint32_t kTwiCntr = 0x0Cu; // Control register
constexpr uint32_t kTwiStat = 0x10u; // Status register
constexpr uint32_t kTwiCcr  = 0x14u; // Clock control register (CLK_M[6:3], CLK_N[2:0])
constexpr uint32_t kTwiSrst = 0x18u; // Software reset
constexpr uint32_t kTwiEfr  = 0x1Cu; // Enhance feature register
constexpr uint32_t kTwiLcr  = 0x20u; // Line control register

// TWI_CNTR bits. Note: on Allwinner sun6i/sun20i-d1, INT_FLAG is write-1-to-clear.
constexpr uint32_t kCntrAck     = 1u << 2; // A_ACK
constexpr uint32_t kCntrIntFlag = 1u << 3; // INT_FLAG (W1C on sun6i/D1)
constexpr uint32_t kCntrStop    = 1u << 4; // M_STP
constexpr uint32_t kCntrStart   = 1u << 5; // M_STA
constexpr uint32_t kCntrBusEn   = 1u << 6; // BUS_EN

// TWI_STAT codes
constexpr uint8_t kStatStart       = 0x08u;
constexpr uint8_t kStatRepStart    = 0x10u;
constexpr uint8_t kStatAddrWrAck   = 0x18u;
constexpr uint8_t kStatAddrWrNak   = 0x20u;
constexpr uint8_t kStatDataWrAck   = 0x28u;
constexpr uint8_t kStatDataWrNak   = 0x30u;
constexpr uint8_t kStatArbLost     = 0x38u;
constexpr uint8_t kStatAddrRdAck   = 0x40u;
constexpr uint8_t kStatAddrRdNak   = 0x48u;
constexpr uint8_t kStatDataRdAck   = 0x50u;
constexpr uint8_t kStatDataRdNak   = 0x58u;

constexpr uint32_t kTargetHz   = 100'000u;
constexpr uint32_t kDefaultClk = 24'000'000u;

struct SunxiTwi {
    SmbusHost host{};
    volatile uint32_t* regs = nullptr;
    uint32_t ccr = 0;

    uint32_t rd(uint32_t off) const {
        return abi::le32_to_cpu(regs[off / 4u]);
    }
    void wr(uint32_t off, uint32_t val) const {
        regs[off / 4u] = abi::cpu_to_le32(val);
    }

    // Compute CLK_M[6:3] and CLK_N[2:0] for f_scl = f_in / (10 * (M + 1) * 2^N) <= target_hz.
    static uint32_t calc_ccr(uint32_t clk_hz, uint32_t target_hz) {
        if (!clk_hz) clk_hz = kDefaultClk;
        uint32_t best_ccr = (11u << 3) | 1u; // 24 MHz / (10 * 12 * 2) = 100 kHz
        uint32_t best_freq = 0;
        for (uint32_t n = 0; n < 8u; ++n) {
            for (uint32_t m = 0; m < 16u; ++m) {
                const uint64_t div = 10ULL * (m + 1u) * (1ULL << n);
                const uint32_t freq = static_cast<uint32_t>(clk_hz / div);
                if (freq <= target_hz && freq > best_freq) {
                    best_freq = freq;
                    best_ccr = (m << 3) | n;
                }
            }
        }
        return best_ccr;
    }

    void reset() const {
        wr(kTwiSrst, 1u);
        for (uint32_t i = 0; i < 100u; ++i) {
            if (!(rd(kTwiSrst) & 1u)) break;
            udelay(10);
        }
        wr(kTwiAddr, 0u);
        wr(kTwiXadr, 0u);
        wr(kTwiEfr, 0u);
        wr(kTwiLcr, 0u);
        wr(kTwiCcr, ccr);
        wr(kTwiCntr, kCntrBusEn);
    }

    bool wait_int(uint32_t timeout_us, uint8_t& stat) const {
        const uint64_t deadline = now_us() + timeout_us;
        for (;;) {
            if (rd(kTwiCntr) & kCntrIntFlag) {
                stat = static_cast<uint8_t>(rd(kTwiStat) & 0xFFu);
                return true;
            }
            if (now_us() >= deadline) return false;
            udelay(5);
        }
    }

    void send_stop() const {
        wr(kTwiCntr, kCntrBusEn | kCntrStop | kCntrIntFlag);
        for (uint32_t i = 0; i < 200u; ++i) {
            if (!(rd(kTwiCntr) & kCntrStop)) break;
            udelay(5);
        }
    }

    int32_t xfer(Msg* msgs, size_t n, uint32_t timeout_us) const {
        if (!msgs || n == 0) return 0;

        for (size_t i = 0; i < n; ++i) {
            Msg& m = msgs[i];
            if (m.flags & abi::kI2cMsgTen) return abi::kErrNotImpl;

            // START for first message, Repeated START for subsequent messages.
            const uint32_t sta_ctl = kCntrBusEn | kCntrStart | (i > 0 ? kCntrIntFlag : 0u);
            wr(kTwiCntr, sta_ctl);

            uint8_t stat = 0;
            if (!wait_int(timeout_us, stat)) {
                send_stop();
                reset();
                return abi::kErrTimedOut;
            }
            if (stat != (i == 0 ? kStatStart : kStatRepStart)) {
                send_stop();
                return stat == kStatArbLost ? abi::kI2cErrArbLost : abi::kI2cErrProto;
            }

            // Send 7-bit target address + R/W bit.
            const bool is_read = (m.flags & abi::kI2cMsgRead) != 0;
            wr(kTwiData, static_cast<uint32_t>((m.addr << 1) | (is_read ? 1u : 0u)));
            wr(kTwiCntr, kCntrBusEn | kCntrIntFlag);

            if (!wait_int(timeout_us, stat)) {
                send_stop();
                reset();
                return abi::kErrTimedOut;
            }
            if (is_read) {
                if (stat == kStatAddrRdNak) { send_stop(); return abi::kI2cErrNak; }
                if (stat == kStatArbLost)   { send_stop(); return abi::kI2cErrArbLost; }
                if (stat != kStatAddrRdAck) { send_stop(); return abi::kI2cErrProto; }
            } else {
                if (stat == kStatAddrWrNak) { send_stop(); return abi::kI2cErrNak; }
                if (stat == kStatArbLost)   { send_stop(); return abi::kI2cErrArbLost; }
                if (stat != kStatAddrWrAck) { send_stop(); return abi::kI2cErrProto; }
            }

            // Data phase.
            if (!is_read) {
                for (uint16_t j = 0; j < m.len; ++j) {
                    wr(kTwiData, m.buf[j]);
                    wr(kTwiCntr, kCntrBusEn | kCntrIntFlag);
                    if (!wait_int(timeout_us, stat)) {
                        send_stop();
                        reset();
                        return abi::kErrTimedOut;
                    }
                    if (stat == kStatDataWrNak) { send_stop(); return abi::kI2cErrNak; }
                    if (stat == kStatArbLost)   { send_stop(); return abi::kI2cErrArbLost; }
                    if (stat != kStatDataWrAck) { send_stop(); return abi::kI2cErrProto; }
                }
            } else {
                uint16_t len = m.len;
                const bool recv_len = (m.flags & abi::kI2cMsgRecvLen) != 0;
                for (uint16_t j = 0; j < len; ++j) {
                    const bool ack = (j + 1u < len) || (recv_len && j == 0);
                    wr(kTwiCntr, kCntrBusEn | kCntrIntFlag | (ack ? kCntrAck : 0u));
                    if (!wait_int(timeout_us, stat)) {
                        send_stop();
                        reset();
                        return abi::kErrTimedOut;
                    }
                    if (stat != (ack ? kStatDataRdAck : kStatDataRdNak)) {
                        send_stop();
                        return stat == kStatArbLost ? abi::kI2cErrArbLost : abi::kI2cErrProto;
                    }
                    const uint8_t byte = static_cast<uint8_t>(rd(kTwiData) & 0xFFu);
                    m.buf[j] = byte;
                    if (recv_len && j == 0) {
                        if (byte == 0 || byte > kBlockMax) {
                            send_stop();
                            return abi::kI2cErrProto;
                        }
                        len = static_cast<uint16_t>(m.len + byte);
                        m.len = len;
                    }
                }
            }
        }

        send_stop();
        return static_cast<int32_t>(n);
    }
};

int32_t sunxi_twi_master_xfer(Adapter& ad, Msg* msgs, size_t n) {
    const auto* twi = static_cast<const SunxiTwi*>(ad.priv);
    if (!twi || !twi->regs) return abi::kErrInval;
    return twi->xfer(msgs, n, ad.timeout_us);
}

constexpr AdapterOps kSunxiTwiOps = {
    .master_xfer = sunxi_twi_master_xfer,
    .smbus_xfer = nullptr,
};

} // namespace

size_t probe_sunxi_twi(abi::IoRing& ring, const abi::PlatformDevInfo& dev, Vec<SmbusHost*>& out) {
    (void)ring;
    if (dev.kind != abi::kPlatformSunxiTwi || !dev.mmio_va || dev.mmio_size < kTwiLcr + 4u) return 0;

    auto* twi = static_cast<SunxiTwi*>(usr::malloc(sizeof(SunxiTwi)));
    if (!twi) return 0;
    *twi = SunxiTwi{};
    twi->regs = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(dev.mmio_va));
    const uint32_t clk_hz = dev.clock_hz ? dev.clock_hz : kDefaultClk;
    twi->ccr = SunxiTwi::calc_ccr(clk_hz, kTargetHz);
    twi->reset();

    Adapter& ad = twi->host.ad;
    ad.ops = &kSunxiTwiOps;
    ad.priv = twi;
    ad.hw_func = abi::kI2cFuncI2c | abi::kI2cFuncSmbusEmul | abi::kI2cFuncReadBlockData;
    ad.timeout_us = 100000;
    ad.retries = 2;
    ad.driver = "sunxi-twi";
    set_name(ad, "Allwinner TWI I2C", nullptr, static_cast<uint32_t>(dev.mmio_va & 0xFFFFu));

    if (!out.push(&twi->host)) {
        usr::free(twi);
        return 0;
    }

    Line().s("[i2c] ").s(ad.name).s(" (clk=").u(clk_hz / 1000u).s(" kHz, ccr=0x").hex(twi->ccr, 2).s(")").log();
    return 1;
}

} // namespace i2c
