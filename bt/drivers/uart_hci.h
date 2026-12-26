// Bluetooth HCI over a UART (H4): the Broadcom chips of the Raspberry Pi 3, 4 and 5
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/platform.h"
#include "abi/ring.h"
#include "bt/core/bt_types.h"

namespace bt {

// PL011 of the BCM2835 to BCM2711, or the 16550 with registers of 32 bits of the BCM2712
struct UartPort {
    uintptr_t base = 0;
    uint32_t clock_hz = 0;
    bool ns16550 = false, flow = false;

    bool open(uint32_t baud); // 8N1, interrupts off
    bool tx_full() const;
    bool tx_idle() const;
    void put(uint8_t b) const;
    bool get(uint8_t* out, bool* lost) const;
    void rx_irq() const; // on
};

class UartHciTransport final : public HciTransport {
public:
    UartHciTransport() = default;
    ~UartHciTransport() override = default;

    UartHciTransport(const UartHciTransport&) = delete;
    UartHciTransport& operator=(const UartHciTransport&) = delete;

    // The chip behind the UART of kPlatformBcmBtUart answers a reset. Its firmware follows once the file can be read.
    bool probe(abi::IoRing& ring);
    // Looks for the firmware again while there was none; true: it runs now and the chip has to be set up again.
    bool retry_firmware(uint32_t now_ms);
    uint32_t irq() const { return irq_; } // claimed line, 0: polled
    bool pending() const { return evt_ready_len_ || acl_ready_len_; }

    const char* driver_name() const override { return "bcm-bt-uart"; }
    bool   is_up() const override { return up_; }
    bool   send_cmd(const uint8_t* data, size_t len) override;
    bool   send_acl(const uint8_t* data, size_t len) override;
    size_t poll_event(uint8_t* buf, size_t cap) override;
    size_t poll_acl(uint8_t* buf, size_t cap) override;

private:
    void     drain_rx();
    bool     send_raw(uint8_t pkt_type, const uint8_t* data, size_t len);
    // Sends a command and waits for its result; reply: what follows the status.
    bool     command(uint16_t opcode, const uint8_t* params, uint8_t len, uint32_t timeout_ms, uint8_t* reply = nullptr, uint8_t reply_len = 0);
    bool     reset_chip() { return command(0x0C03, nullptr, 0, 1000); }
    bool     set_speed(uint32_t baud);
    bool     load_firmware();
    void     set_address();
    size_t   fetch(uint8_t* buf, size_t cap, const uint8_t* from, size_t& len);

    UartPort port_{};
    abi::IoRing* ring_ = nullptr;
    abi::PlatformDevInfo info_{};
    uint32_t irq_ = 0;
    uint32_t next_try_ms_ = 0, tries_ = 30;
    const char* chip_ = nullptr; // name of the firmware to load, null: none or done
    bool     up_ = false;
    bool     lost_ = false, told_ = false;

    // H4 RX framing state machine
    uint8_t  rx_type_ = 0;
    uint8_t  rx_buf_[2048]{};
    size_t   rx_len_ = 0;
    size_t   rx_expected_ = 0;

    // Completed packets that were not fetched yet. The chip has to wait with more while one kind is full.
    uint8_t  evt_ready_[260]{};
    size_t   evt_ready_len_ = 0;
    uint8_t  acl_ready_[2048]{};
    size_t   acl_ready_len_ = 0;
};

} // namespace bt
