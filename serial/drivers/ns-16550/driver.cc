// NS16450/16550 compatible serial port: memory mapped in several register layouts, or PC port I/O
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/serial_drv.h"
#include "hw/uart16550.h"

namespace serial {
namespace {

constexpr uint16_t kPcPorts[kNs16550PcPorts] = {hw::kCom1, hw::kCom2, hw::kCom3, hw::kCom4};
constexpr uint32_t kPcIrqs[kNs16550PcPorts] = {4u, 3u, 4u, 3u};

struct Ns16550 : SerialDev {
    uintptr_t base = 0; // 0: port I/O at io_port
    Ns16550Layout layout{};
    uint32_t burst = 1, room = 0; // bytes it takes at once, and still takes now
    bool tx_wanted = false;

    uint32_t rd(uint32_t reg) const {
        if (base) {
            const uintptr_t at = base + (static_cast<uintptr_t>(reg) << layout.shift);
            return layout.wide ? *reinterpret_cast<volatile uint32_t*>(at) : *reinterpret_cast<volatile uint8_t*>(at);
        }
#if defined(__i386__) || defined(__x86_64__)
        uint8_t v = 0;
        asm volatile("inb %1, %0" : "=a"(v) : "Nd"(static_cast<uint16_t>(io_port + reg)));
        return v;
#else
        return 0xFFu;
#endif
    }
    void wr(uint32_t reg, uint32_t v) const {
        if (base) {
            const uintptr_t at = base + (static_cast<uintptr_t>(reg) << layout.shift);
            if (layout.wide) *reinterpret_cast<volatile uint32_t*>(at) = v;
            else *reinterpret_cast<volatile uint8_t*>(at) = static_cast<uint8_t>(v);
            return;
        }
#if defined(__i386__) || defined(__x86_64__)
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(v)), "Nd"(static_cast<uint16_t>(io_port + reg)));
#endif
    }
    // The line status; reading it clears the overrun.
    uint32_t status() {
        const uint32_t lsr = rd(hw::kUartLsr);
        if (!gone(lsr) && (lsr & hw::kUartLsrOe)) ++overruns;
        return lsr;
    }
    // All bits set: no device drives the bus.
    bool gone(uint32_t v) const { return v == (base && layout.wide ? 0xFFFFFFFFu : 0xFFu); }
    void set_ier() const { wr(hw::kUartIer, hw::kUartIerRx | (tx_wanted ? hw::kUartIerThre : 0u) | layout.ier_keep); }
};

Tx ns_tx(SerialDev* self, uint8_t c) {
    auto* d = static_cast<Ns16550*>(self);
    if (d->room == 0) {
        const uint32_t lsr = d->status();
        if (d->gone(lsr)) return Tx::kGone;
        if (!(lsr & hw::kUartLsrThre)) return Tx::kBusy;
        d->room = d->burst;
    }
    --d->room;
    d->wr(hw::kUartThr, c);
    return Tx::kSent;
}

bool ns_rx(SerialDev* self, uint8_t* out) {
    auto* d = static_cast<Ns16550*>(self);
    const uint32_t lsr = d->status();
    if (d->gone(lsr) || !(lsr & hw::kUartLsrDr)) return false;
    *out = static_cast<uint8_t>(d->rd(hw::kUartRbr));
    return true;
}

// FIFO trigger at 8 of 16 bytes leaves 8 byte times (0.7 ms at 115200) to service the interrupt.
void ns_rx_irq_enable(SerialDev* self) {
    auto* d = static_cast<Ns16550*>(self);
    if (d->layout.fifo) {
        d->wr(hw::kUartFcr, hw::kUartFcrEnable | hw::kUartFcrTrigger8 | d->layout.fcr_keep);
        if (d->layout.burst && (d->rd(hw::kUartIir) & hw::kUartIirFifo) == hw::kUartIirFifo) d->burst = 16;
    }
    d->set_ier();
}

void ns_tx_irq(SerialDev* self, bool on) {
    auto* d = static_cast<Ns16550*>(self);
    d->tx_wanted = on;
    d->set_ier();
}

bool ns_pending(SerialDev* self) {
    return !(static_cast<Ns16550*>(self)->rd(hw::kUartIir) & hw::kUartIirNone); // also none where no device drives the bus
}

// A speed off by more than 3 % is no speed of this port.
bool ns_configure(SerialDev* self, const LineConfig& line) {
    auto* d = static_cast<Ns16550*>(self);
    const uint32_t fastest = d->layout.clock_hz / 16u, div = line.baud ? (fastest + line.baud / 2u) / line.baud : 0u;
    if (div == 0 || div > 65535u) return false;
    const uint32_t baud = fastest / div, off = baud > line.baud ? baud - line.baud : line.baud - baud;
    if (off > line.baud / 32u) return false;
    for (uint32_t i = 0; i < 100000u && !(d->rd(hw::kUartLsr) & hw::kUartLsrTemt); ++i) {} // what is sent keeps its speed
    uint8_t lcr = static_cast<uint8_t>(line.data_bits >= 5 && line.data_bits <= 8 ? line.data_bits - 5u : 3u);
    if (line.stop_bits == 2u) lcr |= hw::kUartLcrStop2;
    if (line.parity == 'o' || line.parity == 'O') lcr |= hw::kUartLcrParity;
    else if (line.parity == 'e' || line.parity == 'E') lcr |= hw::kUartLcrParity | hw::kUartLcrEven;
    d->wr(hw::kUartIer, 0);
    d->wr(hw::kUartLcr, hw::kUartLcrDlab | lcr);
    d->wr(hw::kUartDll, div & 0xFFu);
    d->wr(hw::kUartDlm, div >> 8);
    d->wr(hw::kUartLcr, lcr);
    d->wr(hw::kUartFcr, hw::kUartFcrEnable | hw::kUartFcrClearRx | hw::kUartFcrClearTx | hw::kUartFcrTrigger8 | d->layout.fcr_keep);
    d->wr(hw::kUartMcr, hw::kUartMcrOut2 | (line.dtr ? hw::kUartMcrDtr : 0u) | (line.rts ? hw::kUartMcrRts : 0u));
    d->room = 0;
    d->set_ier();
    return true;
}

Ns16550* create(uintptr_t base, uint32_t port, uint32_t irq, const Ns16550Layout& layout) {
    auto* d = usr::make<Ns16550>();
    if (!d) return nullptr;
    d->name = "ns-16550";
    d->base = base;
    d->io_port = port;
    d->irq = irq;
    d->layout = layout;
    d->tx = ns_tx;
    d->rx = ns_rx;
    if (layout.rx_irq) {
        d->rx_irq_enable = ns_rx_irq_enable;
        d->tx_irq = ns_tx_irq;
        d->pending = ns_pending;
    }
    if (layout.clock_hz) d->configure = ns_configure;
    return d;
}

// The scratch register keeps what was written only where a UART is.
bool answers(const Ns16550& d) {
    const uint32_t saved = d.rd(hw::kUartScr);
    d.wr(hw::kUartScr, 0x5Au);
    const uint32_t first = d.rd(hw::kUartScr);
    d.wr(hw::kUartScr, 0xA5u);
    const bool found = first == 0x5Au && d.rd(hw::kUartScr) == 0xA5u;
    d.wr(hw::kUartScr, saved);
    return found;
}
Ns16550* if_answers(Ns16550* d) {
    if (!d || answers(*d)) return d;
    usr::destroy(d);
    return nullptr;
}

} // namespace

SerialDev* probe_ns16550_mmio(uintptr_t base, uint32_t irq, const Ns16550Layout& layout, bool optional) {
    Ns16550* const d = base ? create(base, 0, irq, layout) : nullptr;
    return optional ? if_answers(d) : d;
}

SerialDev* probe_ns16550_io(uint32_t port, uint32_t irq) {
#if defined(__i386__) || defined(__x86_64__)
    if (!port) return nullptr;
    Ns16550* d = create(0, port, irq, {.clock_hz = 16u * hw::kUartBaseBaud});
    if (d) d->absent = d->gone(d->rd(hw::kUartLsr));
    return d;
#else
    (void)port;
    (void)irq;
    return nullptr;
#endif
}

uint32_t ns16550_pc_port(uint32_t index) { return index < kNs16550PcPorts ? kPcPorts[index] : 0u; }

SerialDev* probe_ns16550_pc(uint32_t index) {
    return index < kNs16550PcPorts ? if_answers(static_cast<Ns16550*>(probe_ns16550_io(kPcPorts[index], kPcIrqs[index]))) : nullptr;
}

} // namespace serial
