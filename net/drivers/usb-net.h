// USB network functions: common transfer engine for USB Ethernet drivers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/usb_client.h"
#include "drivers/nic.h"

namespace net {

constexpr uint32_t kEthHeader = 14, kEthMin = 60, kEthMax = 1514;

struct UsbNet;

// Transfer being taken apart: `pos` and `n` belong to the framing and start at 0.
struct UsbNetRx {
    uint32_t buf = usb::kNoBuf, len = 0;
    uint32_t pos = 0, n = 0, left = 0;
};

// How a kind of function is set up and packs Ethernet frames into bulk transfers.
struct UsbNetFraming {
    const char* name;
    usb::UsbNetKind kind;
    bool send_zlp; // a transfer that fills its last packet is followed by an empty one
    // Before the data pipes are opened: reads the MAC address and settles the limits in UsbNet.
    bool (*setup)(UsbNet* d);
    // With the data pipes open: turns reception on.
    bool (*start)(UsbNet* d);
    // Next frame of the transfer `data`, false at its end.
    bool (*rx_next)(UsbNet* d, const uint8_t* data, UsbNetRx* rx, const uint8_t** frame, uint32_t* len);
    // Appends a frame at d->tx_len; false if the transfer has no room for it.
    bool (*tx_add)(UsbNet* d, uint8_t* buf, const uint8_t* frame, uint32_t len);
    // Optional: completes the headers of a transfer, which may grow d->tx_len.
    void (*tx_end)(UsbNet* d, uint8_t* buf);
    bool (*notify)(UsbNet* d, const uint8_t* msg, uint32_t len); // false if it repeats what is known
    void (*stop)(UsbNet* d); // optional
    bool raw_ip = false;     // true for L3 raw IPv4/IPv6 WWAN modems (MBIM, HSO)
};

struct UsbNet {
    NicDev       base{};
    usb::UsbHcd* hcd = nullptr;
    abi::IoRing* ring = nullptr;
    const UsbNetFraming* ops = nullptr;
    usb::UsbNetFunction fn{};
    usb::UsbPipe rx{}, tx{}, notify{};

    uint32_t max_frame = kEthMax;
    uint32_t rx_size = 2048;             // bytes requested per transfer
    uint32_t tx_size = 2048;             // largest transfer sent
    uint32_t tx_max_frames = 1;          // frames per transfer

    UsbNetRx cur{};
    usr::Vec<uint32_t> held{};           // per receive buffer: frames the stack is reading, plus one while it is `cur`

    uint32_t tx_next = 0, tx_busy = 0;   // data buffers are used and completed in order
    uint32_t tx_open = usb::kNoBuf;      // buffer collecting frames
    uint32_t tx_len = 0, tx_frames = 0;

    bool link = true;                    // until the device reports otherwise, which is optional
    bool gone = false;                   // the device no longer answers
    bool notify_later = false;           // the notification endpoint is read again with the next look at the link

    struct {
        uint16_t seq = 0;
        uint32_t ndp_at = 0, data_at = 0, divisor = 4, remainder = 0, out_max = 0;
    } ncm;
    struct {
        usr::Vec<uint8_t> msg{};         // control message being sent or received
        uint32_t id = 0, align = 1, last = 0;
        bool busy = false;               // a request waits for its completion
    } rndis;
    uint16_t ax_rx_filter = 0;           // reapplied on link-up
    uint32_t ax_rx_trailer = 0;          // original AX88179 includes four trailing bytes
    uint32_t lan_mac = 0;                // LAN95xx: MAC control, LAN78xx: receive filter
    void*    priv = nullptr;             // driver-private state (MBIM, HSO)
    void   (*priv_free)(UsbNet* d) = nullptr;
};

// Control transfer: bytes transferred or a negative value.
int32_t usb_net_request(UsbNet* d, uint8_t type, uint8_t req, uint16_t value, uint16_t index, void* data = nullptr, uint16_t len = 0);
// Parts shared by the CDC models: MAC address string, packet filter, connection notification.
bool usb_net_cdc_mac(UsbNet* d);
void usb_net_cdc_start_filter(UsbNet* d);
bool usb_net_cdc_notify(UsbNet* d, const uint8_t* msg, uint32_t len);
void usb_net_poll_notify(UsbNet* d);
// MAC address that the firmware put into the device tree for a soldered adapter
bool usb_net_dt_address(UsbNet* d);
// Copies a frame and fills it up to the Ethernet minimum; returns its length.
uint32_t usb_net_put_frame(uint8_t* dst, const uint8_t* frame, uint32_t len);

extern const UsbNetFraming kUsbNcm, kUsbEcm, kUsbMbim, kUsbRndis, kUsbAx88179, kUsbSmsc95xx, kUsbLan78xx, kUsbHso;

// Program of an isolated driver: serves the first unused device with this framing as /dev/etherN.
[[noreturn]] void run_usb_nic_server(abi::IoRing& ring, const UsbNetFraming* framing);

// Device of the USB service with one of the `count` framings, or null.
NicDev* probe_usb_net(abi::IoRing& ring, const abi::UsbDevInfo& info, const UsbNetFraming* const* framings, size_t count);

} // namespace net
