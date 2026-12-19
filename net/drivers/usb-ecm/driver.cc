// USB CDC Ethernet Control Model framing (CDC 1.2 ECM; e.g. Realtek RTL8152/RTL8153): one bare frame per transfer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-net.h"

namespace net {
namespace {

bool ecm_start(UsbNet* d) {
    usb_net_cdc_start_filter(d); // optional: devices without a filter pass everything and may stall it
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
