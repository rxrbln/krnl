// Generic Yenta PCI-to-CardBus (cls=06:07) 16-bit PC Card / PCMCIA socket controller
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "abi/pci.h"
#include "abi/ring.h"
#include "common/ring_client.h"
#include "pcmcia/cis.h"

namespace pcmcia {

// CardBus Socket Registers (BAR0 MMIO, 32-bit little-endian)
constexpr uintptr_t kCbSocketEvent   = 0x00u;
constexpr uintptr_t kCbSocketMask    = 0x04u;
constexpr uintptr_t kCbSocketState   = 0x08u;
constexpr uintptr_t kCbSocketForce   = 0x0Cu;
constexpr uintptr_t kCbSocketControl = 0x10u;

// SOCKET_STATE bits
constexpr uint32_t kCbStateCdMask    = 0x00000006u; // CD1 | CD2 (both 0 => card present)
constexpr uint32_t kCbState16Bit     = 1u << 4;     // 16-bit PC Card inserted
constexpr uint32_t kCbStateCbCard    = 1u << 5;     // 32-bit CardBus card inserted
constexpr uint32_t kCbState5vCard    = 1u << 10;
constexpr uint32_t kCbState3vCard    = 1u << 11;

// SOCKET_CONTROL bits (Vcc bits 6:4)
constexpr uint32_t kCbCtrlVccOff     = 0x00u;
constexpr uint32_t kCbCtrlVcc5v      = 0x20u;
constexpr uint32_t kCbCtrlVcc3v      = 0x30u;

// ExCA (i82365-compatible) 16-bit PC Card registers at BAR0 + 0x800 (8-bit MMIO)
constexpr uintptr_t kExcaBase        = 0x800u;
constexpr uintptr_t kExcaIdent       = 0x00u;
constexpr uintptr_t kExcaIfStatus    = 0x01u;
constexpr uintptr_t kExcaPower       = 0x02u;
constexpr uintptr_t kExcaIgc         = 0x03u; // Interrupt & General Control
constexpr uintptr_t kExcaCsc         = 0x04u; // Card Status Change
constexpr uintptr_t kExcaCscInt      = 0x05u;
constexpr uintptr_t kExcaAddrWin     = 0x06u; // Address Window Enable
constexpr uintptr_t kExcaIoctl       = 0x07u; // I/O Control
constexpr uintptr_t kExcaIo0StartLo  = 0x08u;
constexpr uintptr_t kExcaIo0StartHi  = 0x09u;
constexpr uintptr_t kExcaIo0StopLo   = 0x0Au;
constexpr uintptr_t kExcaIo0StopHi   = 0x0Bu;
constexpr uintptr_t kExcaMem0StartLo = 0x10u;
constexpr uintptr_t kExcaMem0StartHi = 0x11u;
constexpr uintptr_t kExcaMem0StopLo  = 0x12u;
constexpr uintptr_t kExcaMem0StopHi  = 0x13u;
constexpr uintptr_t kExcaMem0OffLo   = 0x14u;
constexpr uintptr_t kExcaMem0OffHi   = 0x15u;
constexpr uintptr_t kExcaMem0Page    = 0x40u;

// ExCA bit definitions
constexpr uint8_t kExcaIfReady       = 0x20u;
constexpr uint8_t kExcaIfPowerActive = 0x40u;
constexpr uint8_t kExcaPwrOutputEn   = 0x80u;
constexpr uint8_t kExcaPwrResetDrv   = 0x40u;
constexpr uint8_t kExcaIgcReset      = 0x40u; // Active low: 0 = assert reset, 1 = normal
constexpr uint8_t kExcaIgcIoCard     = 0x20u; // 1 = I/O + Memory card
constexpr uint8_t kExcaWinMem0En     = 0x01u;
constexpr uint8_t kExcaWinIo0En      = 0x40u;
constexpr uint8_t kExcaIoctlIo0_16   = 0x01u;
constexpr uint8_t kExcaIoctlIo0Cs16  = 0x02u;
constexpr uint8_t kExcaMemOffRegAct  = 0x40u; // 1 = Attribute Memory (CIS / COR)

struct YentaSocket {
    uintptr_t mmio = 0;       // CardBus BAR0 VA (4 KiB)
    uint32_t  irq = 0;        // CardBus bridge PCI IRQ
    uint16_t  io_base = 0;    // Assigned 16-bit PC Card I/O window base
    uint16_t  io_len = 0;     // Assigned 16-bit PC Card I/O window size
    CisInfo   cis{};
    bool      active = false;

    uint32_t cb_r32(uintptr_t off) const {
        return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(mmio + off));
    }
    void cb_w32(uintptr_t off, uint32_t v) const {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        *reinterpret_cast<volatile uint32_t*>(mmio + off) = abi::cpu_to_le32(v);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
    }
    uint8_t exca_r8(uintptr_t off) const {
        return *reinterpret_cast<const volatile uint8_t*>(mmio + kExcaBase + off);
    }
    void exca_w8(uintptr_t off, uint8_t v) const {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        *reinterpret_cast<volatile uint8_t*>(mmio + kExcaBase + off) = v;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
    }

    bool card_present_16bit() const {
        if (!mmio) return false;
        const uint32_t st = cb_r32(kCbSocketState);
        if (st == 0xFFFFFFFFu) return false;
        return (st & kCbStateCdMask) == 0u && (st & kCbState16Bit) != 0u && (st & kCbStateCbCard) == 0u;
    }

    // Powers on a 16-bit PC Card socket and performs standard PC Card 95 reset.
    bool power_on_and_reset(abi::IoRing& ring) {
        if (!card_present_16bit()) return false;
        const uint32_t st = cb_r32(kCbSocketState);
        const uint32_t vcc = (st & kCbState3vCard) ? kCbCtrlVcc3v : ((st & kCbState5vCard) ? kCbCtrlVcc5v : 0u);
        if (vcc == 0u) return false;

        // Disable all windows and assert reset before applying power.
        exca_w8(kExcaAddrWin, 0x00u);
        exca_w8(kExcaIgc, 0x00u);
        cb_w32(kCbSocketMask, 0x00000000u);
        cb_w32(kCbSocketEvent, 0xFFFFFFFFu);

        // Apply Vcc and enable socket outputs.
        cb_w32(kCbSocketControl, vcc);
        usr::sleep_ms(ring, 50u);
        exca_w8(kExcaPower, kExcaPwrOutputEn | kExcaPwrResetDrv);
        usr::sleep_ms(ring, 20u);

        // Release reset (IGC bit 6 = 1) and wait for card READY.
        exca_w8(kExcaIgc, kExcaIgcReset);
        for (uint32_t ms = 0; ms < 500u; ms += 10u) {
            if ((exca_r8(kExcaIfStatus) & kExcaIfReady) != 0u) return true;
            usr::sleep_ms(ring, 10u);
        }
        return (exca_r8(kExcaIfStatus) & kExcaIfPowerActive) != 0u;
    }

    // Configures ExCA Memory Window 0 to map Attribute Memory at host physical address `host_pa`
    // (4 KiB aligned) with card offset `card_off` (4 KiB aligned), or disables it when `enable == false`.
    void map_attr_window(uint32_t host_pa, uint32_t card_off, bool enable) const {
        uint8_t win = exca_r8(kExcaAddrWin);
        win &= static_cast<uint8_t>(~kExcaWinMem0En);
        exca_w8(kExcaAddrWin, win);
        if (!enable) return;

        const uint32_t start = host_pa >> 12;
        const uint32_t stop = start; // 1 page (4 KiB)
        const uint32_t off = ((card_off - host_pa) >> 12) & 0x3FFFu;
        exca_w8(kExcaMem0Page, static_cast<uint8_t>(host_pa >> 24));
        exca_w8(kExcaMem0StartLo, static_cast<uint8_t>(start & 0xFFu));
        exca_w8(kExcaMem0StartHi, static_cast<uint8_t>((start >> 8) & 0x0Fu));
        exca_w8(kExcaMem0StopLo, static_cast<uint8_t>(stop & 0xFFu));
        exca_w8(kExcaMem0StopHi, static_cast<uint8_t>((stop >> 8) & 0x0Fu));
        exca_w8(kExcaMem0OffLo, static_cast<uint8_t>(off & 0xFFu));
        exca_w8(kExcaMem0OffHi, static_cast<uint8_t>(((off >> 8) & 0x3Fu) | kExcaMemOffRegAct));
        exca_w8(kExcaAddrWin, static_cast<uint8_t>(win | kExcaWinMem0En));
    }

    // Enables ExCA I/O Window 0 for a 16-bit I/O PC Card.
    void enable_io_window(uint16_t base, uint16_t len, bool is_16bit) {
        if (len == 0u) len = 0x40u;
        const uint16_t stop = static_cast<uint16_t>(base + len - 1u);
        uint8_t win = exca_r8(kExcaAddrWin);
        win &= static_cast<uint8_t>(~kExcaWinIo0En);
        exca_w8(kExcaAddrWin, win);

        exca_w8(kExcaIo0StartLo, static_cast<uint8_t>(base & 0xFFu));
        exca_w8(kExcaIo0StartHi, static_cast<uint8_t>(base >> 8));
        exca_w8(kExcaIo0StopLo, static_cast<uint8_t>(stop & 0xFFu));
        exca_w8(kExcaIo0StopHi, static_cast<uint8_t>(stop >> 8));
        exca_w8(kExcaIoctl, is_16bit ? static_cast<uint8_t>(kExcaIoctlIo0_16 | kExcaIoctlIo0Cs16) : uint8_t{0});
        exca_w8(kExcaIgc, static_cast<uint8_t>(kExcaIgcReset | kExcaIgcIoCard));
        exca_w8(kExcaAddrWin, static_cast<uint8_t>(win | kExcaWinIo0En));
        io_base = base;
        io_len = len;
        active = true;
    }

    void power_off() {
        if (!mmio) return;
        exca_w8(kExcaAddrWin, 0x00u);
        exca_w8(kExcaIgc, 0x00u);
        exca_w8(kExcaPower, 0x00u);
        cb_w32(kCbSocketControl, kCbCtrlVccOff);
        active = false;
    }
};

} // namespace pcmcia
