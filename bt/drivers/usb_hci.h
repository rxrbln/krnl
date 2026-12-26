// USB Bluetooth HCI transport driver (Class 0xE0/0x01/0x01 + vendor-specific) for krnl bt-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bt/core/bt_types.h"
#include "core/usb.h"
#include "core/usb_client.h"

namespace bt {

class UsbHciTransport final : public HciTransport {
public:
    static constexpr uint32_t kIntrSlots    = 4;
    static constexpr uint32_t kBulkInSlots  = 4;
    static constexpr uint32_t kBulkOutSlots = 8;

    UsbHciTransport() = default;
    ~UsbHciTransport() override { detach(); }

    UsbHciTransport(const UsbHciTransport&) = delete;
    UsbHciTransport& operator=(const UsbHciTransport&) = delete;

    // Connect to usb-srv (safe to call repeatedly; returns true once attached to usb-srv).
    bool attach_usb_service(abi::IoRing& ring, uint32_t wait_ms = 0);

    // Probe for a USB Bluetooth HCI adapter (handles hotplug via usb::client_generation()).
    // Returns true if a device is currently open and ready.
    bool probe();

    // Verify the currently attached USB device is still present; detaches if unplugged.
    // Returns true if still connected.
    bool check_present();
    void start_acl_rx();

    // Release pipes, interface, and USB device handle.
    void detach();

    uint32_t usb_dev_id() const { return dev_id_; }
    uint16_t vendor_id() const { return vendor_; }
    uint16_t product_id() const { return product_; }
    bool     usb_service_attached() const { return usb_attached_; }

    // HciTransport implementation
    const char* driver_name() const override { return is_mtk_ ? "btmtk-usb" : "usb-hci"; }
    bool   is_up() const override { return up_ && hcd_ != nullptr; }
    bool   send_cmd(const uint8_t* data, size_t len) override;
    bool   send_acl(const uint8_t* data, size_t len) override;
    size_t poll_event(uint8_t* buf, size_t cap) override;
    size_t poll_acl(uint8_t* buf, size_t cap) override;

private:
    struct BtEndpoints {
        bool     valid = false;
        uint8_t  iface_num = 0;
        uint8_t  ep_intr_in = 0;
        uint16_t max_pkt_intr = 16;
        uint8_t  intr_interval = 1;
        uint8_t  ep_bulk_in = 0;
        uint16_t max_pkt_bulk_in = 64;
        uint8_t  ep_bulk_out = 0;
        uint16_t max_pkt_bulk_out = 64;
    };

    static bool is_known_bt_vendor(uint16_t vid);
    static bool parse_bt_endpoints(const abi::UsbDevInfo& info, const uint8_t* cfg,
                                   uint16_t len, BtEndpoints* out);

    bool open_device(const abi::UsbDevInfo& info, const BtEndpoints& eps);
    size_t intel_wait_event(uint16_t opcode, uint8_t event, uint8_t* reply, size_t cap);
    size_t intel_command(const uint8_t* cmd, size_t len, uint8_t event, uint8_t* reply, size_t cap);
    bool prepare_intel_7260();
    void reap_tx();

    bool          usb_attached_ = false;
    uint32_t      last_gen_ = 0;
    bool          up_ = false;
    bool          is_mtk_ = false;
    usb::UsbHcd*  hcd_ = nullptr;
    uint32_t      dev_id_ = 0;
    uint16_t      vendor_ = 0;
    uint16_t      product_ = 0;
    uint8_t       iface_num_ = 0;

    usb::UsbPipe  intr_pipe_{};
    usb::UsbPipe  bulk_in_pipe_{};
    usb::UsbPipe  bulk_out_pipe_{};
    uint32_t      tx_buf_idx_ = 0;

    // HCI event & ACL packet reassembly across USB max_pkt transfers
    uint8_t       evt_buf_[512]{};
    size_t        evt_len_ = 0;
    uint8_t       acl_buf_[2048]{};
    size_t        acl_len_ = 0;
};

} // namespace bt
