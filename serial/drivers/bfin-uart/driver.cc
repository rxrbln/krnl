// UART of the ADSP-BF5xx Blackfin processors
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/hwio.h"
#include "drivers/serial_drv.h"

namespace serial {
namespace {

constexpr uint32_t kThr = 0x00u, kRbr = 0x00u, kIer = 0x04u, kLsr = 0x14u;
constexpr uint16_t kLsrDr = 1u << 0, kLsrOe = 1u << 1, kLsrThre = 1u << 5, kIerRx = 1u << 0, kIerTx = 1u << 1;

struct BfinUart : SerialDev {
    uintptr_t base = 0;

    uint16_t status() { // reading it clears the overrun
        const uint16_t lsr = usr::mmio_r16(base + kLsr);
        if (lsr & kLsrOe) ++overruns;
        return lsr;
    }
};

Tx uart_tx(SerialDev* self, uint8_t c) {
    auto* d = static_cast<BfinUart*>(self);
    if (!(d->status() & kLsrThre)) return Tx::kBusy;
    usr::mmio_w16(d->base + kThr, c);
    return Tx::kSent;
}

bool uart_rx(SerialDev* self, uint8_t* out) {
    auto* d = static_cast<BfinUart*>(self);
    if (!(d->status() & kLsrDr)) return false;
    *out = static_cast<uint8_t>(usr::mmio_r16(d->base + kRbr));
    return true;
}

void uart_tx_irq(SerialDev* self, bool on) {
    usr::mmio_w16(static_cast<BfinUart*>(self)->base + kIer, on ? kIerRx | kIerTx : kIerRx);
}
void uart_rx_irq_enable(SerialDev* self) { uart_tx_irq(self, false); }
bool uart_pending(SerialDev* self) { return (static_cast<BfinUart*>(self)->status() & kLsrDr) != 0; }

} // namespace

SerialDev* probe_bfin_uart(uintptr_t base, uint32_t irq) {
    if (!base) return nullptr;
    auto* d = usr::make<BfinUart>();
    if (!d) return nullptr;
    d->name = "bfin-uart";
    d->base = base;
    d->irq = irq;
    d->irq_tx = irq ? irq + 1u : 0u; // of the DMA channel behind that of the receiver
    d->tx = uart_tx;
    d->rx = uart_rx;
    d->rx_irq_enable = uart_rx_irq_enable;
    d->tx_irq = uart_tx_irq;
    d->pending = uart_pending;
    return d;
}

} // namespace serial
