// Serial port driver interface and probe declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "common/mem.h"
#include "common/vec.h"
#include "usr/usr.h"

namespace serial {

struct LineConfig {
    uint32_t baud = 115200u;
    uint8_t  data_bits = 8u;
    uint8_t  stop_bits = 1u;
    char     parity = 'n'; // 'n', 'e' or 'o'
    bool     dtr = true;
    bool     rts = true;
};

enum class Tx : uint8_t { kSent, kBusy, kGone }; // kGone: the port does not answer, the byte is dropped

struct SerialDev {
    const char* name = nullptr;
    uint32_t irq = 0;     // receive interrupt, 0 without one
    uint32_t irq_tx = 0;  // transmit interrupt if that is a line of its own
    uint32_t io_port = 0; // PC I/O port, 0 for a memory mapped port
    bool absent = false;  // found by its address only, nothing answered there
    uint32_t overruns = 0; // times the port reported that received bytes were lost

    Tx (*tx)(SerialDev* self, uint8_t c) = nullptr;
    bool (*rx)(SerialDev* self, uint8_t* out) = nullptr;
    // Optional: interrupt on received bytes.
    void (*rx_irq_enable)(SerialDev* self) = nullptr;
    // Optional: interrupt while the transmitter takes bytes.
    void (*tx_irq)(SerialDev* self, bool on) = nullptr;
    // Optional, with rx_irq_enable: whether the port asks for an interrupt now.
    bool (*pending)(SerialDev* self) = nullptr;
    // Optional: line speed, frame format and modem lines; without it the port keeps the setup of the firmware.
    // False: the port cannot do that, nothing was changed.
    bool (*configure)(SerialDev* self, const LineConfig& line) = nullptr;
};

// Register layout of a 16550 compatible port in memory.
struct Ns16550Layout {
    uint8_t shift = 0;     // registers are 1 << shift bytes apart
    bool wide = false;     // 32-bit accesses
    bool fifo = true;      // false for a 16450
    bool rx_irq = true;
    bool burst = true;     // takes 16 bytes when it reports its transmitter empty, if the FIFO is on
    uint8_t fcr_keep = 0;  // further bits the FIFO control register needs
    uint8_t ier_keep = 0;  // and the interrupt enable register
    uint32_t clock_hz = 0; // 16 times the highest speed; unknown: the port keeps its speed
};

// optional: null where no UART answers.
SerialDev* probe_ns16550_mmio(uintptr_t base, uint32_t irq, const Ns16550Layout& layout, bool optional = false);
// A PC port by address, for the console: returned as absent if nothing answers.
SerialDev* probe_ns16550_io(uint32_t port, uint32_t irq);
// COM1.. by index, null where no UART answers. kNs16550PcPorts is their number.
SerialDev* probe_ns16550_pc(uint32_t index);
uint32_t ns16550_pc_port(uint32_t index);
inline constexpr uint32_t kNs16550PcPorts = 4;

SerialDev* probe_arm_pl011(uintptr_t base, uint32_t irq);
// Channel of a Z8530 or Z85C30 with its control and data register at these offsets.
SerialDev* probe_zilog_z8530(uintptr_t base, uint32_t irq, uint32_t ctrl, uint32_t data);
SerialDev* probe_apple_s5l(uintptr_t base, uint32_t irq);
SerialDev* probe_bfin_uart(uintptr_t base, uint32_t irq);
SerialDev* probe_hv_term(abi::IoRing& ring); // keeps the ring

// The ports of the machine: [0] is the console the kernel reported, null if it has none; further entries may be null too.
bool probe_ports(abi::IoRing& ring, const abi::ConsoleDevInfo& console, usr::Vec<SerialDev*>& ports);

} // namespace serial
