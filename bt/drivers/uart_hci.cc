// Bluetooth HCI over a UART (H4): the Broadcom chips of the Raspberry Pi 3, 4 and 5
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bt/drivers/uart_hci.h"

#include "abi/endian.h"
#include "common/fdt_prop.h"
#include "common/hwio.h"
#include "common/klog.h"
#include "common/pci_client.h"
#include "common/read_all.h"

namespace bt {
namespace {

// Arm PrimeCell UART (PL011) manual, DDI 0183
constexpr uint32_t kPl011Dr = 0x00, kPl011Fr = 0x18, kPl011Ibrd = 0x24, kPl011Fbrd = 0x28, kPl011Lcrh = 0x2C, kPl011Cr = 0x30, kPl011Ifls = 0x34,
                   kPl011Imsc = 0x38, kPl011Icr = 0x44;
constexpr uint32_t kDrOverrun = 1u << 11, kFrBusy = 1u << 3, kFrRxEmpty = 1u << 4, kFrTxFull = 1u << 5, kRxInts = 1u << 4 | 1u << 6; // level, timeout
constexpr uint32_t kCrOn = 0x301, kCrFlow = 0xC000, kLcrh8n1Fifo = 0x70;

// 16550, one register in each 32 bits. Linux drivers/tty/serial/8250/8250_bcm7271.c:966
constexpr uint32_t kNsData = 0x00, kNsIer = 0x04, kNsFcr = 0x08, kNsLcr = 0x0C, kNsMcr = 0x10, kNsLsr = 0x14;
constexpr uint32_t kLsrData = 1, kLsrOverrun = 2, kLsrTxHalf = 1u << 5, kLsrTxIdle = 1u << 6, kMcrDtrRts = 3, kMcrAutoFlow = 1u << 5;

constexpr uint8_t kH4Cmd = 1, kH4Acl = 2, kH4Evt = 4;
constexpr char kBcm7271[] = "brcm,bcm7271-uart";
constexpr uint32_t kFirstBaud = 115200, kFastBaud = 2000000;

constexpr uint16_t kReadVersion = 0x1001, kSetAddress = 0xFC01, kSetBaud = 0xFC18, kDownload = 0xFC2E;

// Linux drivers/bluetooth/btbcm.c:493
constexpr struct { uint16_t subversion; const char* name; } kChips[] = {
    {0x2209, "BCM43430A1"}, {0x410C, "BCM43430B0"}, {0x6119, "BCM4345C0"}, {0x6606, "BCM4345C5"},
};

} // namespace

bool UartPort::open(uint32_t baud) {
    const uint32_t div = static_cast<uint32_t>((uint64_t{clock_hz} * 4u + baud / 2u) / baud); // clock / (16 * baud) in 1/64
    if (ns16550) {
        const uint32_t whole = (div + 32u) / 64u;
        if (!whole || whole > 0xFFFFu) return false;
        usr::mmio_le_w32(base + kNsIer, 0);
        usr::mmio_le_w32(base + kNsLcr, 0x83);
        usr::mmio_le_w32(base + kNsData, whole & 0xFFu);
        usr::mmio_le_w32(base + kNsIer, whole >> 8);
        usr::mmio_le_w32(base + kNsLcr, 0x03);
        usr::mmio_le_w32(base + kNsFcr, 0x07);
        usr::mmio_le_w32(base + kNsMcr, kMcrDtrRts | (flow ? kMcrAutoFlow : 0u));
        return true;
    }
    if (div < 64u || div / 64u > 0xFFFFu) return false;
    usr::mmio_le_w32(base + kPl011Cr, 0);
    usr::mmio_le_w32(base + kPl011Imsc, 0);
    usr::mmio_le_w32(base + kPl011Icr, 0x7FF);
    usr::mmio_le_w32(base + kPl011Ibrd, div / 64u);
    usr::mmio_le_w32(base + kPl011Fbrd, div % 64u);
    usr::mmio_le_w32(base + kPl011Ifls, 1u << 3); // a quarter of the receive FIFO
    usr::mmio_le_w32(base + kPl011Lcrh, kLcrh8n1Fifo);
    usr::mmio_le_w32(base + kPl011Cr, kCrOn | (flow ? kCrFlow : 0u));
    return true;
}

bool UartPort::tx_full() const {
    return ns16550 ? !(usr::mmio_le_r32(base + kNsLsr) & kLsrTxHalf) : (usr::mmio_le_r32(base + kPl011Fr) & kFrTxFull) != 0;
}
bool UartPort::tx_idle() const {
    return ns16550 ? (usr::mmio_le_r32(base + kNsLsr) & kLsrTxIdle) != 0 : !(usr::mmio_le_r32(base + kPl011Fr) & kFrBusy);
}
void UartPort::put(uint8_t b) const { usr::mmio_le_w32(base + (ns16550 ? kNsData : kPl011Dr), b); }

bool UartPort::get(uint8_t* out, bool* lost) const {
    if (ns16550) {
        const uint32_t lsr = usr::mmio_le_r32(base + kNsLsr);
        if (lsr & kLsrOverrun) *lost = true;
        if (!(lsr & kLsrData)) return false;
        *out = static_cast<uint8_t>(usr::mmio_le_r32(base + kNsData));
        return true;
    }
    if (usr::mmio_le_r32(base + kPl011Fr) & kFrRxEmpty) return false;
    const uint32_t v = usr::mmio_le_r32(base + kPl011Dr);
    if (v & kDrOverrun) *lost = true;
    *out = static_cast<uint8_t>(v);
    return true;
}

void UartPort::rx_irq() const {
    if (ns16550) usr::mmio_le_w32(base + kNsIer, 1u);
    else usr::mmio_le_w32(base + kPl011Imsc, kRxInts);
}

bool UartHciTransport::set_speed(uint32_t baud) {
    rx_type_ = 0;
    evt_ready_len_ = acl_ready_len_ = 0;
    if (!port_.open(baud)) return false;
    if (irq_) port_.rx_irq();
    return true;
}

bool UartHciTransport::send_raw(uint8_t pkt_type, const uint8_t* data, size_t len) {
    if (!port_.base || !data || !len) return false;
    for (size_t i = 0; i <= len; ++i) {
        // The chip holds back our bytes while it cannot take more, and its own bytes keep coming.
        for (uint64_t end = 0; port_.tx_full();) {
            drain_rx();
            const uint64_t now = usr::clock_us(*ring_);
            if (!end) end = now + 500000u;
            else if (now >= end) return false;
        }
        port_.put(i ? data[i - 1u] : pkt_type);
    }
    return true;
}

bool UartHciTransport::send_cmd(const uint8_t* data, size_t len) { return up_ && send_raw(kH4Cmd, data, len); }
bool UartHciTransport::send_acl(const uint8_t* data, size_t len) { return up_ && send_raw(kH4Acl, data, len); }

void UartHciTransport::drain_rx() {
    uint8_t b = 0;
    for (;;) {
        if (rx_type_ && rx_expected_ && rx_len_ >= rx_expected_) {
            const bool event = rx_type_ == kH4Evt;
            size_t& ready = event ? evt_ready_len_ : acl_ready_len_;
            if (ready) return; // stays in the FIFO, and the chip stops with flow control
            __builtin_memcpy(event ? evt_ready_ : acl_ready_, rx_buf_, rx_len_);
            ready = rx_len_;
            rx_type_ = 0;
        }
        if (!port_.get(&b, &lost_)) return;
        if (!rx_type_) {
            if (b != kH4Evt && b != kH4Acl) continue;
            rx_type_ = b;
            rx_len_ = 0;
            rx_expected_ = 0;
            continue;
        }
        rx_buf_[rx_len_++] = b;
        if (rx_type_ == kH4Evt && rx_len_ == 2u) rx_expected_ = 2u + rx_buf_[1];
        if (rx_type_ == kH4Acl && rx_len_ == 4u) {
            rx_expected_ = size_t{4} + abi::rd_le16(rx_buf_ + 2);
            if (rx_expected_ > sizeof(rx_buf_)) rx_type_ = 0;
        }
    }
}

// A packet that the caller has no room for is dropped, it would hold up all others.
size_t UartHciTransport::fetch(uint8_t* buf, size_t cap, const uint8_t* from, size_t& len) {
    if (!port_.base) return 0;
    drain_rx();
    if (lost_ && !told_) usr::KlogLine(*ring_).s("bt-srv: the UART lost bytes");
    told_ |= lost_;
    const size_t n = len <= cap ? len : 0;
    if (n) __builtin_memcpy(buf, from, n);
    len = 0;
    return n;
}
size_t UartHciTransport::poll_event(uint8_t* buf, size_t cap) { return fetch(buf, cap, evt_ready_, evt_ready_len_); }
size_t UartHciTransport::poll_acl(uint8_t* buf, size_t cap) { return fetch(buf, cap, acl_ready_, acl_ready_len_); }

bool UartHciTransport::command(uint16_t opcode, const uint8_t* params, uint8_t len, uint32_t timeout_ms, uint8_t* reply, uint8_t reply_len) {
    uint8_t pkt[258];
    abi::wr_le16(pkt, opcode);
    pkt[2] = len;
    if (len) __builtin_memcpy(pkt + 3, params, len);
    if (!send_raw(kH4Cmd, pkt, size_t{3} + len)) return false;
    uint8_t evt[260];
    const uint64_t end = usr::clock_us(*ring_) + timeout_ms * 1000u;
    for (;;) {
        const size_t n = poll_event(evt, sizeof(evt));
        if (n >= 6u && evt[0] == 0x0Eu && abi::rd_le16(evt + 3) == opcode) {
            if (evt[5] || n < size_t{6} + reply_len) return false;
            if (reply_len) __builtin_memcpy(reply, evt + 6, reply_len);
            return true;
        }
        if (n) continue;
        if (usr::clock_us(*ring_) >= end) return false;
        if (irq_) {
            (void)usr::ring_call(*ring_, usr::make_sqe(abi::OpCode::kIrqWait, irq_, 0, 0, 10u, 212));
        } else {
            (void)usr::ring_call(*ring_, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 212));
        }
    }
}

bool UartHciTransport::load_firmware() {
    usr::Vec<char> hcd;
    const char* used = nullptr;
    const auto look = [&](const char* name, const char* board) {
        constexpr const char* kDirs[] = {"/nfs/firmware/brcm/", "/lib/firmware/brcm/", "/ext2/lib/firmware/brcm/"};
        for (const char* dir : kDirs) {
            usr::Vec<char> path;
            const auto add = [&](const char* s) { return path.append(s, usr::cstr_len(s)); };
            hcd.clear();
            if (!add(dir) || !add(name) || (board && (!add(".") || !add(board))) || !add(".hcd") || !path.push('\0')) return false;
            if (!usr::read_all(*ring_, path.data(), hcd) || hcd.size() < 5u) continue;
            used = name;
            return true;
        }
        return false;
    };
    const char* const board = info_.compat[0] ? info_.compat : nullptr;
    if (!(board && look(chip_, board)) && !look(chip_, nullptr) && !(board && look("BCM", board))) return false;
    chip_ = nullptr; // no second attempt with the same file

    hcd.pop(); // the NUL of read_all
    if (!command(kDownload, nullptr, 0, 500)) {
        usr::KlogLine(*ring_).s("bt-srv: the chip refuses new firmware");
        return false;
    }
    usr::sleep_ms(*ring_, 50u);
    const auto* const raw = reinterpret_cast<const uint8_t*>(hcd.data());
    size_t pos = 0;
    while (pos + 3u <= hcd.size() && pos + 3u + raw[pos + 2] <= hcd.size()) {
        if (!command(abi::rd_le16(raw + pos), raw + pos + 3, raw[pos + 2], 500)) break;
        pos += size_t{3} + raw[pos + 2];
    }
    const bool whole = pos == hcd.size();
    usr::sleep_ms(*ring_, 250u);
    const bool ok = set_speed(kFirstBaud) && reset_chip() && whole;
    usr::KlogLine(*ring_).s("bt-srv: ").s(used).s(ok ? " firmware loaded (" : " firmware failed at (").u(static_cast<uint32_t>(pos)).s(" bytes)");
    if (!ok) return false;
    // Linux drivers/bluetooth/hci_bcm.c:178, btbcm.c: the speed stays over the reset
    uint8_t speed[6]{};
    abi::wr_le32(speed + 2, kFastBaud);
    if (!port_.flow || port_.clock_hz / 16u < kFastBaud || !command(kSetBaud, speed, sizeof(speed), 500)) return true;
    for (uint32_t i = 0; i < 100u && !port_.tx_idle(); ++i) usr::sleep_ms(*ring_, 1u);
    (void)set_speed(kFastBaud);
    usr::sleep_ms(*ring_, 10u);
    return reset_chip();
}

// The firmware of the board has written the address into the tree, lowest byte first.
void UartHciTransport::set_address() {
    uint8_t any = 0;
    for (const uint8_t b : info_.mac) any |= b;
    if (any) (void)command(kSetAddress, info_.mac, sizeof(info_.mac), 500);
}

bool UartHciTransport::probe(abi::IoRing& ring) {
    uint32_t index = 0;
    usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
        index = i;
        info_ = dev;
        return false;
    }, abi::kPlatformBcmBtUart);
    if (!info_.mmio_va || info_.mmio_size < 0x20u) return false;
    ring_ = &ring;
    usr::init_heap(&ring);
    usr::Vec<uint8_t> value;
    port_.flow = usr::dt_prop(ring, index, "uart-has-rtscts", value) >= 0;
    port_.ns16550 = usr::dt_prop(ring, index, "compatible", value) > 0 && value.size() >= sizeof(kBcm7271) &&
                    __builtin_memcmp(value.data(), kBcm7271, sizeof(kBcm7271)) == 0;
    port_.clock_hz = info_.clock_hz ? info_.clock_hz : 48000000u;
    port_.base = static_cast<uintptr_t>(info_.mmio_va);
    if (info_.irq && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, info_.irq, 0, 0, 0, 212)) == 0) irq_ = info_.irq;
    bool lost = false;
    uint8_t stale = 0;
    if (set_speed(kFirstBaud)) {
        for (uint32_t i = 0; i < 64u && port_.get(&stale, &lost); ++i) {}
        uint8_t version[8]{}; // HCI and LMP version, revision, maker, LMP subversion
        if (reset_chip() && command(kReadVersion, nullptr, 0, 500, version, sizeof(version))) {
            const uint16_t subversion = abi::rd_le16(version + 6);
            for (const auto& c : kChips)
                if (c.subversion == subversion) chip_ = c.name;
            if (!chip_) usr::KlogLine(ring).s("bt-srv: no firmware known for chip 0x").x(subversion, 4);
            up_ = !chip_ || load_firmware() || chip_; // without a file it runs from its ROM
            if (up_) set_address();
        }
        if (!up_) (void)port_.open(kFirstBaud); // interrupts off
    }
    if (!up_) port_.base = 0;
    return up_;
}

bool UartHciTransport::retry_firmware(uint32_t now_ms) {
    if (!up_ || !chip_ || !tries_ || static_cast<int32_t>(now_ms - next_try_ms_) < 0) return false;
    next_try_ms_ = now_ms + 2000u;
    if (--tries_ == 0) usr::KlogLine(*ring_).s("bt-srv: no firmware file brcm/").s(chip_).s(".hcd");
    const bool loaded = load_firmware();
    if (!loaded && !chip_) up_ = false; // it failed half way
    if (!loaded) return false;
    set_address();
    return true;
}

} // namespace bt
