// Two-wire interface of the Blackfin processors as an I2C master, polled
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "busses/busses.h"
#include "common/fdt_prop.h"
#include "common/hwio.h"
#include "common/mem.h"

namespace i2c {
namespace {

constexpr uint32_t kClkDiv = 0x00u, kControl = 0x04u, kSlaveCtl = 0x08u, kMasterCtl = 0x14u, kMasterStat = 0x18u, kMasterAddr = 0x1Cu;
constexpr uint32_t kIntStat = 0x20u, kIntMask = 0x24u, kFifoCtl = 0x28u, kFifoStat = 0x2Cu, kSend = 0x80u, kReceive = 0x88u;

constexpr uint32_t kGo = 1u << 0, kFromDevice = 1u << 2, kFast = 1u << 3, kStartAgain = 1u << 5, kCountShift = 6u;
constexpr uint32_t kTimeBase = 10'000'000u; // Hz
constexpr uint32_t kCountMax = 254u; // 255 counts nothing
constexpr uint16_t kArbLost = 1u << 1, kNoAck = 3u << 2, kErrors = 0x3Eu; // master status: address or data without acknowledge
constexpr uint16_t kComplete = 1u << 4, kFailed = 1u << 5, kEvents = 0xFFu;

struct BfinTwi {
    SmbusHost host{};
    uintptr_t base = 0;
    uint32_t fast = 0;

    uint16_t rd(uint32_t reg) const { return usr::mmio_r16(base + reg); }
    void wr(uint32_t reg, uint32_t v) const { usr::mmio_w16(base + reg, static_cast<uint16_t>(v)); }

    // The two FIFOs hold two bytes; their levels are 0, 1 and 3.
    void move(Msg& m, uint32_t& pos) const {
        const uint32_t level = rd(kFifoStat);
        if (m.flags & abi::kI2cMsgRead) {
            for (uint32_t n = level >> 2 & 3u; n && pos < m.len; n >>= 1) m.buf[pos++] = static_cast<uint8_t>(rd(kReceive));
        } else {
            for (uint32_t n = level & 3u; n != 3u && pos < m.len; n = n << 1 | 1u) wr(kSend, m.buf[pos++]);
        }
    }

    // The bus waits between a message and the next one until that is set up.
    int32_t message(Msg& m, bool last, uint64_t deadline) const {
        const bool read = m.flags & abi::kI2cMsgRead;
        uint32_t pos = 0;
        wr(kIntStat, kEvents);
        wr(kFifoCtl, 3u); // empties them
        wr(kFifoCtl, 0u);
        wr(kMasterAddr, m.addr);
        if (!read) move(m, pos);
        wr(kMasterCtl, kGo | fast | (read ? kFromDevice : 0u) | (last ? 0u : kStartAgain) | static_cast<uint32_t>(m.len) << kCountShift);
        for (uint16_t events = 0; (events & kComplete) == 0;) {
            events = rd(kIntStat);
            if (events & kFailed) {
                const uint16_t why = rd(kMasterStat);
                return why & kArbLost ? abi::kI2cErrArbLost : why & kNoAck ? abi::kI2cErrNak : abi::kI2cErrProto;
            }
            move(m, pos);
            if (now_us() >= deadline) return abi::kErrTimedOut;
        }
        return pos == m.len ? 0 : abi::kI2cErrProto;
    }
};

int32_t bfin_twi_xfer(Adapter& ad, Msg* msgs, size_t n) {
    const auto& twi = *static_cast<const BfinTwi*>(ad.priv);
    for (size_t i = 0; i < n; ++i) {
        if (msgs[i].flags & abi::kI2cMsgTen) return abi::kErrNotImpl;
        if (msgs[i].len == 0 || msgs[i].len > kCountMax || msgs[i].addr != msgs[0].addr) return abi::kErrInval;
    }
    const uint64_t deadline = now_us() + ad.timeout_us;
    twi.wr(kMasterStat, kErrors);
    for (size_t i = 0; i < n; ++i) {
        if (const int32_t rc = twi.message(msgs[i], i + 1u == n, deadline); rc < 0) {
            twi.wr(kMasterCtl, 0u);
            return rc;
        }
    }
    return static_cast<int32_t>(n);
}

constexpr AdapterOps kBfinTwiOps = {
    .master_xfer = bfin_twi_xfer,
    .smbus_xfer = nullptr,
};

} // namespace

size_t probe_bfin_twi(abi::IoRing& ring, uint32_t index, const abi::PlatformDevInfo& dev, Vec<SmbusHost*>& out) {
    if (!dev.mmio_va) return 0;
    void* const mem = usr::malloc(sizeof(BfinTwi));
    if (!mem) return 0;
    auto* const twi = new (mem) BfinTwi{};
    twi->base = static_cast<uintptr_t>(dev.mmio_va);
    // From a time base of 10 MHz: 100 or 400 kHz, the clock low for longer with the latter
    uint32_t hz = 0;
    if (!usr::dt_prop_u32(ring, index, "clock-frequency", hz) || hz > 400'000u || hz < 20'000u) hz = 100'000u;
    if (hz > 100'000u) twi->fast = kFast;
    const uint32_t period = (kTimeBase + hz - 1u) / hz, high = period / (twi->fast ? 3u : 2u);
    twi->wr(kControl, 1u << 7 | (dev.clock_hz + kTimeBase - 1u) / kTimeBase);
    twi->wr(kClkDiv, high << 8 | (period - high));
    twi->wr(kSlaveCtl, 0u);
    twi->wr(kIntMask, 0u);
    twi->wr(kMasterCtl, 0u);

    Adapter& ad = twi->host.ad;
    ad.ops = &kBfinTwiOps;
    ad.priv = twi;
    ad.driver = "bfin-twi";
    ad.hw_func = abi::kI2cFuncI2c | abi::kI2cFuncSmbusEmul;
    ad.no_zero_len = true;
    ad.detect = false; // the board says what is on it
    set_name(ad, "Blackfin TWI", nullptr, static_cast<uint32_t>(out.size()));
    if (!out.push(&twi->host)) {
        usr::free(twi);
        return 0;
    }
    Line().s("[i2c] ").s(ad.name).s(" at ").u(kTimeBase / period / 1000u).s(" kHz").log();
    return 1;
}

} // namespace i2c
