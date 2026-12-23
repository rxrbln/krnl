// USB CDC Ethernet Control Model framing (CDC 1.2 ECM; e.g. Realtek RTL8152/RTL8153): one bare frame per transfer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-net.h"
#include "common/klog.h"

namespace net {
namespace {

// PXE can leave the RTL8153 receive path gated even after USB reset.
// PLA_MISC_1 (0xe85a) is byte 2 of the aligned register transfer.
void rtl8153_enable_rx(UsbNet* d) {
    constexpr uint16_t pla = 0x100, misc = 0xe858, byte2 = 0x44;
    constexpr uint8_t rxdy_gated = 0x08;
    uint8_t data[4]{};
    auto read = [&]() { return usb_net_request(d, 0xc0, 5, misc, pla, data, sizeof(data)) == 4; };
    if (!read() || !(data[2] & rxdy_gated)) return;
    data[2] &= ~rxdy_gated;
    const bool ok = usb_net_request(d, 0x40, 5, misc, pla | byte2, data, sizeof(data)) >= 0 &&
                    read() && !(data[2] & rxdy_gated);
    usr::KlogLine(*d->ring).s(ok ? "rtl RX gate cleared" : "rtl RX gate clear failed");
}

bool ecm_start(UsbNet* d) {
    usb_net_cdc_start_filter(d); // optional: devices without a filter pass everything and may stall it
    const auto& dev = usb::client_device(d->hcd);
    if (dev.vendor == 0x0bda && dev.product == 0x8153 && dev.speed == usb::UsbSpeed::kSuper)
        rtl8153_enable_rx(d);
    return true;
}

bool ecm_rx_next(UsbNet* /*d*/, const uint8_t* data, UsbNetRx* rx, const uint8_t** frame, uint32_t* len) {
    if (rx->pos >= rx->len) return false;
    rx->pos = *len = rx->len;
    *frame = data;
    return true;
}

bool ecm_tx_add(UsbNet* d, uint8_t* buf, const uint8_t* frame, uint32_t len) {
    if (d->tx_len) return false;
    d->tx_len = usb_net_put_frame(buf, frame, len);
    return true;
}

} // namespace

const UsbNetFraming kUsbEcm = {
    .name = "usb-ecm",
    .kind = usb::UsbNetKind::kEcm,
    .send_zlp = true,
    .setup = usb_net_cdc_mac,
    .start = ecm_start,
    .rx_next = ecm_rx_next,
    .tx_add = ecm_tx_add,
    .tx_end = nullptr,
    .notify = usb_net_cdc_notify,
    .stop = nullptr,
};

} // namespace net
