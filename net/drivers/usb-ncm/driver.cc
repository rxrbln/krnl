// USB CDC Network Control Model framing (NCM 1.0): batches of frames in 16-bit transfer blocks (NTB16)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-net.h"

namespace net {
namespace {

constexpr uint8_t kReqGetNtbParameters = 0x80u, kReqSetNtbFormat = 0x84u, kReqSetNtbInputSize = 0x86u,
                  kReqSetMaxDatagramSize = 0x88u, kReqSetCrcMode = 0x8Au;
constexpr uint8_t kCapPacketFilter = 1u << 0, kCapMaxDatagramSize = 1u << 3, kCapCrcMode = 1u << 4;

constexpr uint32_t kNthSig = 0x484D434Eu;                                 // "NCMH"
constexpr uint32_t kNdpSig = 0x304D434Eu, kNdpCrcSig = 0x314D434Eu;       // "NCM0", "NCM1"
constexpr uint32_t kNthLen = 12, kNdpLen = 8, kEntryLen = 4;
constexpr uint32_t kMinBlock = 2048;                                      // every function handles this much

// Alignment values are powers of two from 4 up; functions that report others get the default.
uint32_t alignment(uint32_t v) { return v >= 4u && v <= kMinBlock && !(v & (v - 1u)) ? v : 4u; }

bool ncm_setup(UsbNet* d) {
    const uint8_t iface = d->fn.ctrl_iface, caps = d->fn.ncm_caps;
    auto set = [&](uint8_t req, uint16_t value, void* data, uint16_t len) { return usb_net_request(d, 0x21u, req, value, iface, data, len) >= 0; };
    uint8_t p[28]{};
    if (!usb_net_cdc_mac(d) || usb_net_request(d, 0xA1u, kReqGetNtbParameters, 0u, iface, p, sizeof(p)) < 26) return false;
    const uint32_t in_max = abi::rd_le32(p + 4);
    uint32_t out_max = abi::rd_le32(p + 16);
    uint32_t max_frames = abi::rd_le16(p + 26); // 0 = no limit

    if (caps & kCapCrcMode) (void)set(kReqSetCrcMode, 0u, nullptr, 0u);
    if ((p[2] & 2u) && !set(kReqSetNtbFormat, 0u, nullptr, 0u)) return false; // also speaks NTB32: choose NTB16

    d->rx_size = in_max;
    if (in_max < kMinBlock || in_max > d->hcd->max_buf) {
        d->rx_size = in_max < kMinBlock ? kMinBlock : d->hcd->max_buf;
        uint8_t size[4];
        abi::wr_le32(size, d->rx_size);
        if (!set(kReqSetNtbInputSize, 0u, size, sizeof(size))) return false;
    }
    if ((caps & kCapMaxDatagramSize) && d->fn.max_segment != d->max_frame) {
        uint8_t size[2];
        abi::wr_le16(size, static_cast<uint16_t>(d->max_frame));
        (void)set(kReqSetMaxDatagramSize, 0u, size, sizeof(size));
    }

    if (!out_max) out_max = d->hcd->max_buf;
    d->ncm.out_max = out_max;
    // A block below the maximum must end in a short packet, so one byte stays free for padding.
    d->tx_size = out_max > d->hcd->max_buf ? d->hcd->max_buf - 1u : out_max;
    const uint32_t fit = d->tx_size / 512u ? d->tx_size / 512u : 1u;
    d->tx_max_frames = max_frames && max_frames < fit ? max_frames : fit;

    // The alignment applies to the payload behind the Ethernet header.
    const uint32_t ndp_align = alignment(abi::rd_le16(p + 24));
    d->ncm.divisor = alignment(abi::rd_le16(p + 20));
    const uint32_t rem = abi::rd_le16(p + 22);
    d->ncm.remainder = ((rem < d->ncm.divisor ? rem : 0u) - kEthHeader) & (d->ncm.divisor - 1u);
    d->ncm.ndp_at = (kNthLen + ndp_align - 1u) & ~(ndp_align - 1u);
    d->ncm.data_at = d->ncm.ndp_at + kNdpLen + (d->tx_max_frames + 1u) * kEntryLen;
    const uint32_t overhead = d->ncm.data_at + d->ncm.divisor;
    if (overhead + kEthMin > d->tx_size) return false;
    if (d->max_frame > d->tx_size - overhead) d->max_frame = d->tx_size - overhead;
    return true;
}

bool ncm_start(UsbNet* d) {
    if (d->fn.ncm_caps & kCapPacketFilter) usb_net_cdc_start_filter(d);
    return true;
}

// rx->pos is the datagram pointer table being read, rx->n its next entry and rx->left the tables still allowed.
bool ncm_rx_next(UsbNet* /*d*/, const uint8_t* data, UsbNetRx* rx, const uint8_t** frame, uint32_t* len) {
    if (!rx->pos) {
        if (rx->len < kNthLen || abi::rd_le32(data) != kNthSig || abi::rd_le16(data + 4) < kNthLen) return false;
        const uint32_t block = abi::rd_le16(data + 8); // 0: the short packet ends it
        if (block > rx->len) return false;
        if (block) rx->len = block;
        rx->pos = abi::rd_le16(data + 10);
        rx->left = rx->len / (kNdpLen + 2u * kEntryLen);
    }
    while (rx->pos >= kNthLen && rx->pos + kNdpLen <= rx->len) {
        const uint8_t* ndp = data + rx->pos;
        const uint32_t sig = abi::rd_le32(ndp), size = abi::rd_le16(ndp + 4);
        if ((sig != kNdpSig && sig != kNdpCrcSig) || size > rx->len - rx->pos) return false;
        while (kNdpLen + (rx->n + 1u) * kEntryLen <= size) {
            const uint8_t* e = ndp + kNdpLen + rx->n++ * kEntryLen;
            const uint32_t at = abi::rd_le16(e), crc = sig == kNdpCrcSig ? 4u : 0u;
            uint32_t n = abi::rd_le16(e + 2);
            if (!at || !n) break;
            if (at > rx->len || n > rx->len - at || n <= crc) continue;
            *frame = data + at;
            *len = n - crc;
            return true;
        }
        rx->pos = abi::rd_le16(ndp + 6);
        rx->n = 0;
        if (!rx->left || !--rx->left) return false; // tables that point at each other
    }
    return false;
}

bool ncm_tx_add(UsbNet* d, uint8_t* buf, const uint8_t* frame, uint32_t len) {
    const uint32_t end = d->tx_frames ? d->tx_len : d->ncm.data_at;
    const uint32_t at = end + ((d->ncm.remainder - end) & (d->ncm.divisor - 1u));
    if (d->tx_frames == d->tx_max_frames || at + (len < kEthMin ? kEthMin : len) > d->tx_size) return false;
    if (!d->tx_frames) __builtin_memset(buf, 0, d->ncm.data_at);
    __builtin_memset(buf + end, 0, at - end);
    const uint32_t n = usb_net_put_frame(buf + at, frame, len);
    uint8_t* e = buf + d->ncm.ndp_at + kNdpLen + d->tx_frames * kEntryLen;
    abi::wr_le16(e, static_cast<uint16_t>(at));
    abi::wr_le16(e + 2, static_cast<uint16_t>(n));
    d->tx_len = at + n;
    return true;
}

void ncm_tx_end(UsbNet* d, uint8_t* buf) {
    if (d->tx_len % d->tx.max_pkt == 0u && d->tx_len < d->ncm.out_max) buf[d->tx_len++] = 0u;
    abi::wr_le32(buf, kNthSig);
    abi::wr_le16(buf + 4, kNthLen);
    abi::wr_le16(buf + 6, d->ncm.seq++);
    abi::wr_le16(buf + 8, static_cast<uint16_t>(d->tx_len));
    abi::wr_le16(buf + 10, static_cast<uint16_t>(d->ncm.ndp_at));
    uint8_t* ndp = buf + d->ncm.ndp_at;
    abi::wr_le32(ndp, kNdpSig);
    abi::wr_le16(ndp + 4, static_cast<uint16_t>(kNdpLen + (d->tx_frames + 1u) * kEntryLen)); // with the empty last entry
    abi::wr_le16(ndp + 6, 0u);
}

} // namespace

const UsbNetFraming kUsbNcm = {
    .name = "usb-ncm",
    .kind = usb::UsbNetKind::kNcm,
    .send_zlp = false,
    .setup = ncm_setup,
    .start = ncm_start,
    .rx_next = ncm_rx_next,
    .tx_add = ncm_tx_add,
    .tx_end = ncm_tx_end,
    .notify = usb_net_cdc_notify,
    .stop = nullptr,
};

} // namespace net
