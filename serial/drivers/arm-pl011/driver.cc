// ARM PrimeCell PL011 serial port
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/serial_drv.h"

namespace serial {
namespace {

constexpr uint32_t kDr = 0x00u, kFr = 0x18u, kImsc = 0x38u;
constexpr uint32_t kFrTxFull = 1u << 5, kFrRxEmpty = 1u << 4, kImscRx = (1u << 4) | (1u << 6), kImscTx = 1u << 5;
constexpr uint32_t kDrOverrun = 1u << 11;

struct Pl011 : SerialDev {
    uintptr_t base = 0;
    volatile uint32_t& reg(uint32_t off) const { return *reinterpret_cast<volatile uint32_t*>(base + off); }
};

Tx pl_tx(SerialDev* self, uint8_t c) {
    auto* d = static_cast<Pl011*>(self);
    const uint32_t fr = d->reg(kFr);
    if (fr == 0xFFFFFFFFu) return Tx::kGone;
    if (fr & kFrTxFull) return Tx::kBusy;
    d->reg(kDr) = c;
    return Tx::kSent;
}

bool pl_rx(SerialDev* self, uint8_t* out) {
    auto* d = static_cast<Pl011*>(self);
    const uint32_t fr = d->reg(kFr);
    if (fr == 0xFFFFFFFFu || (fr & kFrRxEmpty)) return false;
    const uint32_t dr = d->reg(kDr);
    if (dr & kDrOverrun) ++d->overruns;
    *out = static_cast<uint8_t>(dr);
    return true;
}

void pl_rx_irq_enable(SerialDev* self) { static_cast<Pl011*>(self)->reg(kImsc) = kImscRx; }
void pl_tx_irq(SerialDev* self, bool on) { static_cast<Pl011*>(self)->reg(kImsc) = kImscRx | (on ? kImscTx : 0u); }

} // namespace

SerialDev* probe_arm_pl011(uintptr_t base, uint32_t irq) {
    if (!base) return nullptr;
    auto* d = usr::make<Pl011>();
    if (!d) return nullptr;
    d->name = "arm-pl011";
    d->base = base;
    d->irq = irq;
    d->tx = pl_tx;
    d->rx = pl_rx;
    d->rx_irq_enable = pl_rx_irq_enable;
    d->tx_irq = pl_tx_irq;
    return d;
}

} // namespace serial
