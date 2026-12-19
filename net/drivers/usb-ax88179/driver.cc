// ASIX AX88179 USB Ethernet. Register definitions and framing reference:
// Linux drivers/net/usb/ax88179_178a.c, Copyright (C) 2011-2013 ASIX
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-net.h"

namespace net {
namespace {

constexpr uint8_t kMac = 0x01, kPhy = 0x02, kFirmwareMode = 0x08;
constexpr uint8_t kUsbRegister = 0x81;
constexpr uint16_t kRxControl = 0x0B, kNodeId = 0x10, kMedium = 0x22, kPhyPower = 0x26;
constexpr uint16_t kBulkInQueue = 0x2E, kClock = 0x33, kRxChecksum = 0x34, kTxChecksum = 0x35;
constexpr uint16_t kPauseHigh = 0x54, kPauseLow = 0x55;
constexpr uint16_t kPhyId = 3, kPhyControl = 0, kPhyStatus = 0x11;
constexpr uint16_t kAutoNegotiate = 0x1000, kRestartAutoNegotiation = 0x0200;
constexpr uint16_t kPhyLink = 0x0400, kPhyFullDuplex = 0x2000, kPhySpeed = 0xC000;
constexpr uint16_t kPhyGigabit = 0x8000, kPhyFastEthernet = 0x4000;
constexpr uint16_t kPowerUpPhy = 0x0020;
constexpr uint16_t kMediumGigabit = 0x0001, kMediumFullDuplex = 0x0002, kMediumClock125 = 0x0008;
constexpr uint16_t kMediumFlowControl = 0x0030, kMediumReceive = 0x0100, kMedium100Mbps = 0x0200;
constexpr uint16_t kRxPromisc = 0x0001;
constexpr uint16_t kRxAllMulticast = 0x0002, kRxBroadcast = 0x0008, kRxPhysical = 0x0020;
constexpr uint16_t kRxStart = 0x0080, kRxDropCrc = 0x0100, kRxIpAlign = 0x0200;
constexpr uint16_t kRxFilter = kRxStart | kRxDropCrc | kRxIpAlign | kRxPhysical | kRxAllMulticast | kRxBroadcast;
constexpr uint16_t kFifoStatus = 0x8C;
constexpr uint32_t kFifoBusy = 1u << 30;
constexpr uint32_t kInterruptLink = 1u << 16, kRxBadFrame = (1u << 29) | (1u << 31);
constexpr uint32_t kTxPad = 0x80008000, kTxHeader = 8, kRxPrefix = 2;

bool read_mac(UsbNet* d, uint16_t reg, uint8_t* buf, uint16_t len) {
    return usb_net_request(d, 0xC0u, kMac, reg, len, buf, len) == len;
}

bool write_mac(UsbNet* d, uint16_t reg, uint8_t* buf, uint16_t len) {
    return usb_net_request(d, 0x40u, kMac, reg, len, buf, len) == len;
}

bool write_mac8(UsbNet* d, uint16_t reg, uint8_t value) {
    return write_mac(d, reg, &value, 1u);
}

bool write_mac16(UsbNet* d, uint16_t reg, uint16_t value) {
    uint8_t buf[2];
    abi::wr_le16(buf, value);
    return write_mac(d, reg, buf, sizeof(buf));
}

bool read_phy(UsbNet* d, uint16_t reg, uint16_t* value) {
    uint8_t buf[2];
    if (usb_net_request(d, 0xC0u, kPhy, kPhyId, reg, buf, sizeof(buf)) != sizeof(buf)) return false;
    *value = abi::rd_le16(buf);
    return true;
}

bool restart_autonegotiation(UsbNet* d) {
    uint16_t control;
    if (!read_phy(d, kPhyControl, &control)) return false;
    if (!(control & kAutoNegotiate)) return true;
    uint8_t buf[2];
    abi::wr_le16(buf, control | kRestartAutoNegotiation);
    return usb_net_request(d, 0x40u, kPhy, kPhyId, kPhyControl, buf, sizeof(buf)) == sizeof(buf);
}

bool read_address(UsbNet* d) {
    auto& mac = d->base.mac;
    if (!read_mac(d, kNodeId, mac, sizeof(mac)) || (mac[0] & 1u)) return false;
    for (uint8_t byte : mac) if (byte) return write_mac(d, kNodeId, mac, sizeof(mac));
    return false;
}

bool select_framing(UsbNet* d) {
    uint8_t desc[18];
    if (usb_net_request(d, 0x80u, usb::kReqGetDescriptor, usb::kDescDevice << 8u, 0u, desc, sizeof(desc)) != sizeof(desc)) return false;
    d->ax_rx_trailer = abi::rd_le16(desc + 12u) < 0x0200u ? 4u : 0u;
    if (d->ax_rx_trailer) return true;
    // AX88179A shares the USB ID. Its compatibility mode uses the original AX88179 frame headers.
    uint8_t zero = 0;
    return usb_net_request(d, 0x40u, kFirmwareMode, 0u, 1u, &zero, 1u) == 1;
}

bool setup(UsbNet* d) {
    // Reopening the host pipes resets their sequence numbers. Resynchronise the device on reattach.
    if (usb_net_request(d, 0x02u, usb::kReqClearFeature, 0u, 0x80u | d->fn.ep_in) < 0 ||
        usb_net_request(d, 0x02u, usb::kReqClearFeature, 0u, d->fn.ep_out) < 0) return false;
    if (!write_mac16(d, kPhyPower, 0u) || !write_mac16(d, kPhyPower, kPowerUpPhy)) return false;
    usb::usb_sleep_ms(*d->ring, 500u);
    if (!write_mac8(d, kClock, 0x03u)) return false; // enable the two MAC clocks
    usb::usb_sleep_ms(*d->ring, 200u);
    if (!select_framing(d) || !write_mac16(d, kRxControl, 0u) || !read_address(d)) return false;

    // Larger SuperSpeed reads stall on the ASM1042 with AX88179 revision 1.00.
    // Keep the device queue and host transfer size in sync on every link-up.
    if (usb::client_device(d->hcd).speed != usb::UsbSpeed::kSuper) d->rx_size = d->hcd->max_buf;
    return write_mac8(d, kPauseLow, 0x34u) && write_mac8(d, kPauseHigh, 0x52u) &&
           write_mac8(d, kRxChecksum, 0u) && write_mac8(d, kTxChecksum, 0u) &&
           restart_autonegotiation(d);
}

bool configure_queue(UsbNet* d) {
    // Queue control, little-endian timer, size in KiB minus two, and inter-frame gap.
    uint8_t queue[] = {7u, 0x20u, 0x03u, static_cast<uint8_t>(d->rx_size / 1024u - 2u), 0xFFu};
    const auto speed = usb::client_device(d->hcd).speed;
    if (speed == usb::UsbSpeed::kSuper) {
        // Flush before a second full-size frame can split the aggregate across 2 KiB reads.
        queue[1] = 1u;
        queue[2] = 0u;
        queue[4] = 1u;
    } else if (speed == usb::UsbSpeed::kFull) {
        queue[1] = 0xCCu;
        queue[2] = 0x4Cu;
        queue[4] = 8u;
    }
    return write_mac(d, kBulkInQueue, queue, sizeof(queue));
}

int32_t set_promisc(NicDev* n, abi::IoRing&, bool on) {
    auto* d = reinterpret_cast<UsbNet*>(n);
    if (d->gone) return abi::kErrReset;
    const uint16_t filter = kRxFilter | (on ? kRxPromisc : 0u);
    uint8_t buf[2];
    if (!write_mac16(d, kRxControl, filter) || !read_mac(d, kRxControl, buf, sizeof(buf))) return abi::kErrIo;
    if ((abi::rd_le16(buf) ^ filter) & kRxPromisc) return on ? abi::kErrNotImpl : abi::kErrIo;
    d->ax_rx_filter = filter;
    return abi::kErrOk;
}

bool update_link(UsbNet* d) {
    uint16_t status;
    if (!read_phy(d, kPhyStatus, &status)) return false;
    d->link = false;
    if (!(status & kPhyLink)) return true;

    // Restart the RX MAC on link-up to clear the USB FIFO after a PHY reset.
    for (uint32_t tries = 0; ; ++tries) {
        if (!write_mac16(d, kRxControl, 0u) || !write_mac16(d, kRxControl, d->ax_rx_filter)) return false;
        uint8_t fifo[4];
        if (usb_net_request(d, 0xC0u, kUsbRegister, kFifoStatus, 0u, fifo, sizeof(fifo)) != sizeof(fifo) ||
            !(abi::rd_le32(fifo) & kFifoBusy)) break;
        if (tries == 9u) return false;
        usb::usb_sleep_ms(*d->ring, 10u);
    }

    uint16_t medium = kMediumReceive | kMediumFlowControl;
    if ((status & kPhySpeed) == kPhyGigabit) medium |= kMediumGigabit | kMediumClock125;
    else if ((status & kPhySpeed) == kPhyFastEthernet) medium |= kMedium100Mbps;
    if (status & kPhyFullDuplex) medium |= kMediumFullDuplex;
    d->link = configure_queue(d) && write_mac16(d, kMedium, medium);
    return d->link;
}

bool start(UsbNet* d) {
    d->base.set_promisc = set_promisc;
    d->ax_rx_filter = kRxFilter;
    return d->notify.slots && write_mac16(d, kRxControl, d->ax_rx_filter) &&
           write_mac16(d, kMedium, kMediumReceive | kMediumFlowControl | kMediumGigabit | kMediumFullDuplex) &&
           update_link(d);
}

bool notify(UsbNet* d, const uint8_t* msg, uint32_t len) {
    const bool before = d->link;
    if (len < 8u) return false;
    const bool up = (abi::rd_le32(msg) & kInterruptLink) != 0u;
    if (up != before) (void)update_link(d);
    return d->link != before;
}

void stop(UsbNet* d) {
    (void)write_mac16(d, kRxControl, 0u);
    (void)write_mac8(d, kClock, 0u);
    (void)write_mac16(d, kPhyPower, 0u);
}

bool rx_next(UsbNet* d, const uint8_t* data, UsbNetRx* rx, const uint8_t** frame, uint32_t* len) {
    if (rx->len < 4u) return false;
    // The footer points to a table of packet headers, separate from the aligned frame data.
    const uint8_t* footer = data + rx->len - 4u;
    const uint32_t count = abi::rd_le16(footer), table = abi::rd_le16(footer + 2u);
    if (table > rx->len - 4u || count > (rx->len - 4u - table) / 4u) return false;
    while (rx->n < count) {
        const uint32_t entry = abi::rd_le32(data + table + 4u * rx->n++);
        const uint32_t size = (entry >> 16u) & 0x1FFFu;
        const uint32_t stride = (size + 7u) & ~7u;
        if (stride > table - rx->pos) return false;
        const uint32_t pos = rx->pos;
        rx->pos += stride;
        if (size < kRxPrefix + kEthHeader + d->ax_rx_trailer || (entry & kRxBadFrame)) continue;
        *frame = data + pos + kRxPrefix;
        *len = size - kRxPrefix - d->ax_rx_trailer;
        return true;
    }
    return false;
}

bool tx_add(UsbNet* d, uint8_t* buf, const uint8_t* frame, uint32_t len) {
    const uint32_t size = len < kEthMin ? kEthMin : len;
    const uint32_t total = kTxHeader + size;
    const bool pad = total % d->tx.max_pkt == 0u;
    if (d->tx_len || total + pad > d->tx_size) return false;
    abi::wr_le32(buf, size);
    abi::wr_le32(buf + 4u, pad ? kTxPad : 0u);
    usb_net_put_frame(buf + kTxHeader, frame, len);
    if (pad) buf[total] = 0u;
    d->tx_len = total + pad;
    return true;
}

} // namespace

const UsbNetFraming kUsbAx88179 = {
    .name = "usb-ax88179",
    .kind = usb::UsbNetKind::kAx88179,
    .send_zlp = false,
    .setup = setup,
    .start = start,
    .rx_next = rx_next,
    .tx_add = tx_add,
    .tx_end = nullptr,
    .notify = notify,
    .stop = stop,
};

} // namespace net
