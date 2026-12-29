// Generic bit-banged I2C master, modelled on Linux i2c-algo-bit and i2c_generic_scl_recovery
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/algo_bit.h"

namespace i2c {
namespace {

void lines(BitBang& bb, bool sda, bool scl) {
    bb.sda = sda;
    bb.scl = scl;
    bb.ops->set_lines(bb.ctx, sda, scl);
}

void setsda(BitBang& bb, bool hi) { lines(bb, hi, bb.scl); }
void scllo(BitBang& bb) {
    lines(bb, bb.sda, false);
    udelay(bb.half_us / 2);
}

// Release SCL and wait while a slave stretches the clock.
int32_t sclhi(BitBang& bb) {
    lines(bb, bb.sda, true);
    if (bb.ops->get_scl) {
        for (uint32_t waited = 0; !bb.ops->get_scl(bb.ctx); ++waited) {
            if (waited >= bb.stretch_us) {
                return bb.ops->get_scl(bb.ctx) ? 0 : abi::kErrTimedOut;
            }
            udelay(1);
        }
    }
    udelay(bb.half_us);
    return 0;
}

void start(BitBang& bb) {
    setsda(bb, false);
    udelay(bb.half_us);
    scllo(bb);
}

int32_t repstart(BitBang& bb) {
    setsda(bb, true);
    const int32_t r = sclhi(bb);
    if (r < 0) return r;
    setsda(bb, false);
    udelay(bb.half_us);
    scllo(bb);
    return 0;
}

void stop(BitBang& bb) {
    setsda(bb, false);
    udelay(bb.half_us / 2);
    (void)sclhi(bb);
    setsda(bb, true);
    udelay(bb.half_us);
}

// Returns 1 on ACK, 0 on NAK, negative on timeout or lost arbitration.
int32_t outb(BitBang& bb, uint8_t c) {
    for (int i = 7; i >= 0; --i) {
        const bool bit = ((c >> i) & 1u) != 0;
        setsda(bb, bit);
        udelay((bb.half_us + 1) / 2);
        const int32_t r = sclhi(bb);
        if (r < 0) return r;
        if (bit && bb.multi_master && !bb.ops->get_sda(bb.ctx)) {
            scllo(bb);
            setsda(bb, true);
            return abi::kI2cErrArbLost;
        }
        scllo(bb);
    }
    setsda(bb, true);
    const int32_t r = sclhi(bb);
    if (r < 0) return r;
    const bool ack = !bb.ops->get_sda(bb.ctx);
    scllo(bb);
    return ack ? 1 : 0;
}

int32_t inb(BitBang& bb, bool ack) {
    uint32_t v = 0;
    setsda(bb, true);
    for (int i = 0; i < 8; ++i) {
        const int32_t r = sclhi(bb);
        if (r < 0) return r;
        v = (v << 1) | (bb.ops->get_sda(bb.ctx) ? 1u : 0u);
        lines(bb, true, false);
        udelay(i == 7 ? bb.half_us / 2 : bb.half_us);
    }
    if (ack) setsda(bb, false);
    udelay((bb.half_us + 1) / 2);
    const int32_t r = sclhi(bb);
    if (r < 0) return r;
    scllo(bb);
    setsda(bb, true);
    return static_cast<int32_t>(v);
}

int32_t address(BitBang& bb, const Msg& m) {
    const bool rd = (m.flags & abi::kI2cMsgRead) != 0;
    int32_t r;
    if (m.flags & abi::kI2cMsgTen) {
        const uint8_t hi = static_cast<uint8_t>(0xF0u | ((m.addr >> 7) & 0x06u));
        r = outb(bb, hi);
        if (r == 1) r = outb(bb, static_cast<uint8_t>(m.addr));
        if (r == 1 && rd) {
            r = repstart(bb);
            if (r == 0) r = outb(bb, static_cast<uint8_t>(hi | 1u));
        }
    } else {
        r = outb(bb, static_cast<uint8_t>((m.addr << 1) | (rd ? 1u : 0u)));
    }
    if (r < 0) return r;
    return r == 1 ? 0 : abi::kI2cErrNak;
}

int32_t read_msg(BitBang& bb, Msg& m) {
    for (uint16_t i = 0; i < m.len; ++i) {
        bool last = (i + 1u == m.len);
        if (i == 0 && (m.flags & abi::kI2cMsgRecvLen)) last = false;
        const int32_t v = inb(bb, !last);
        if (v < 0) return v;
        m.buf[i] = static_cast<uint8_t>(v);
        if (i == 0 && (m.flags & abi::kI2cMsgRecvLen)) {
            if (v == 0 || static_cast<uint32_t>(v) > kBlockMax) {
                (void)inb(bb, false);   // terminate the read cleanly before STOP
                return abi::kI2cErrProto;
            }
            m.len = static_cast<uint16_t>(m.len + v);
        }
    }
    return 0;
}

int32_t write_msg(BitBang& bb, const Msg& m) {
    for (uint16_t i = 0; i < m.len; ++i) {
        const int32_t r = outb(bb, m.buf[i]);
        if (r < 0) return r;
        if (r == 0) return abi::kI2cErrNak;
    }
    return 0;
}

int32_t bit_xfer(Adapter& ad, Msg* msgs, size_t n) {
    BitBang& bb = *static_cast<BitBang*>(ad.priv);
    lines(bb, true, true);
    udelay(bb.half_us);
    if ((bb.ops->get_scl && !bb.ops->get_scl(bb.ctx)) || !bb.ops->get_sda(bb.ctx)) {
        const int32_t r = bit_recover(bb);
        if (r < 0) return r;
    }
    start(bb);
    int32_t st = 0;
    size_t i = 0;
    for (; i < n && st == 0; ++i) {
        Msg& m = msgs[i];
        if (!(m.flags & abi::kI2cMsgNoStart)) {
            if (i > 0) st = repstart(bb);
            if (st == 0) st = address(bb, m);
        }
        if (st == 0) st = (m.flags & abi::kI2cMsgRead) ? read_msg(bb, m) : write_msg(bb, m);
    }
    stop(bb);
    return st < 0 ? st : static_cast<int32_t>(i);
}

const AdapterOps kBitOps = {bit_xfer, nullptr};

} // namespace

int32_t bit_recover(BitBang& bb) {
    lines(bb, true, true);
    udelay(bb.half_us);
    for (int i = 0; i < 9 && !bb.ops->get_sda(bb.ctx); ++i) {
        lines(bb, true, false);
        udelay(bb.half_us);
        if (sclhi(bb) < 0) return abi::kI2cErrStuck;
    }
    if (bb.ops->get_scl && !bb.ops->get_scl(bb.ctx)) return abi::kI2cErrStuck;
    if (!bb.ops->get_sda(bb.ctx)) return abi::kI2cErrStuck;
    // A STOP condition resets the slaves' state machines.
    lines(bb, false, true);
    udelay(bb.half_us);
    lines(bb, true, true);
    udelay(bb.half_us);
    return 0;
}

void bit_init(BitBang& bb, const BitBangOps* ops, void* ctx, const char* name) {
    bb.ops = ops;
    bb.ctx = ctx;
    bb.ad.ops = &kBitOps;
    bb.ad.priv = &bb;
    bb.ad.hw_func = abi::kI2cFunc10BitAddr | abi::kI2cFuncNoStart | abi::kI2cFuncReadBlockData;
    bb.ad.driver = "algo-bit";
    set_name(bb.ad, name);
}

} // namespace i2c
