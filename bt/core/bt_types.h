// Shared Bluetooth core types and transport interface for krnl bt-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace bt {

struct BdAddr {
    uint8_t b[6]{}; // Little-endian on wire (b[0] = LSB, b[5] = MSB)

    bool operator==(const BdAddr& o) const {
        for (int i = 0; i < 6; ++i)
            if (b[i] != o.b[i]) return false;
        return true;
    }
    bool operator!=(const BdAddr& o) const { return !(*this == o); }
    bool is_zero() const {
        return (b[0] | b[1] | b[2] | b[3] | b[4] | b[5]) == 0u;
    }
};

enum class AddrType : uint8_t {
    kPublic = 0,
    kRandom = 1,
};

enum class LinkType : uint8_t {
    kBrEdr = 0,
    kLe    = 1,
};

// Standard Bluetooth L2CAP PSMs
constexpr uint16_t kPsmSdp     = 0x0001u;
constexpr uint16_t kPsmRfcomm  = 0x0003u;
constexpr uint16_t kPsmHidCtrl = 0x0011u;
constexpr uint16_t kPsmHidIntr = 0x0013u;
constexpr uint16_t kPsmAvdtp   = 0x0019u;

// Standard Bluetooth L2CAP fixed CIDs
constexpr uint16_t kCidL2capSig   = 0x0001u;
constexpr uint16_t kCidAtt        = 0x0004u;
constexpr uint16_t kCidLeL2capSig = 0x0005u;
constexpr uint16_t kCidSmp        = 0x0006u;

// Standard 16-bit Service & Characteristic UUIDs
constexpr uint16_t kUuidSdpHid       = 0x1124u; // Human Interface Device
constexpr uint16_t kUuidSdpHfp       = 0x111Eu; // Hands-Free Unit
constexpr uint16_t kUuidSdpHfpAg     = 0x111Fu; // Hands-Free Audio Gateway
constexpr uint16_t kUuidSdpAudioSink = 0x110Bu; // A2DP Audio Sink
constexpr uint16_t kUuidSdpAudioSrc  = 0x110Au; // A2DP Audio Source
constexpr uint16_t kUuidGattHidSvc   = 0x1812u; // HID over GATT Service
constexpr uint16_t kUuidGattReportMap = 0x2A4Bu;
constexpr uint16_t kUuidGattReport    = 0x2A4Du;
constexpr uint16_t kUuidGattBootKbd   = 0x2A22u;
constexpr uint16_t kUuidGattBootMouse = 0x2A33u;
constexpr uint16_t kUuidGattCccd      = 0x2902u;

// Discovered device entry (Classic Inquiry/EIR or BLE Advertising)
struct DeviceInfo {
    BdAddr   addr{};
    AddrType addr_type = AddrType::kPublic;
    LinkType link_type = LinkType::kBrEdr;
    int8_t   rssi = -127;
    uint32_t cod = 0; // Class of Device (Classic)
    uint16_t appearance = 0; // BLE GAP Appearance
    bool     has_hid = false;
    bool     has_a2dp_sink = false;
    bool     has_hfp = false;
    char     name[64]{};
};

// Abstract HCI transport (implemented by USB HCI driver and host/QEMU virtual transport)
struct HciTransport {
    virtual ~HciTransport() = default;
    virtual const char* driver_name() const = 0;
    virtual bool is_up() const = 0;
    virtual bool send_cmd(const uint8_t* data, size_t len) = 0;
    virtual bool send_acl(const uint8_t* data, size_t len) = 0;
    virtual bool send_sco(const uint8_t* /*data*/, size_t /*len*/) { return false; }
    // Non-blocking poll: returns number of bytes read into `buf` (0 if none ready).
    virtual size_t poll_event(uint8_t* buf, size_t cap) = 0;
    virtual size_t poll_acl(uint8_t* buf, size_t cap) = 0;
    virtual size_t poll_sco(uint8_t* /*buf*/, size_t /*cap*/) { return 0u; }
};

// Format BdAddr as "AA:BB:CC:DD:EE:FF" (MSB first) into out[18]
inline void format_bdaddr(const BdAddr& a, char out[18]) {
    static constexpr char kHex[] = "0123456789abcdef";
    for (int i = 0; i < 6; ++i) {
        const uint8_t v = a.b[5 - i];
        out[i * 3 + 0] = kHex[v >> 4];
        out[i * 3 + 1] = kHex[v & 0xFu];
        out[i * 3 + 2] = (i < 5) ? ':' : '\0';
    }
}

inline bool parse_bdaddr(const char* s, BdAddr& out) {
    if (!s) return false;
    auto hex = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    BdAddr a{};
    for (int i = 0; i < 6; ++i) {
        const int hi = hex(s[i * 3 + 0]);
        const int lo = hex(s[i * 3 + 1]);
        if (hi < 0 || lo < 0) return false;
        if (i < 5 && s[i * 3 + 2] != ':') return false;
        a.b[5 - i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    out = a;
    return true;
}

} // namespace bt
