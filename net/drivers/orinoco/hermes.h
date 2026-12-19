// Lucent/Agere Hermes I, Intersil Prism2/2.5/3, and Apple AirPort register & protocol definitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace net::orinoco {

// Hermes / Prism2 16-bit register offsets (shift left by `reg_shift`: 0 for PCMCIA/PCI, 1 for Apple AirPort MMIO)
constexpr uint16_t kRegCmd        = 0x00u;
constexpr uint16_t kRegParam0     = 0x02u;
constexpr uint16_t kRegParam1     = 0x04u;
constexpr uint16_t kRegParam2     = 0x06u;
constexpr uint16_t kRegStatus     = 0x08u;
constexpr uint16_t kRegResp0      = 0x0Au;
constexpr uint16_t kRegResp1      = 0x0Cu;
constexpr uint16_t kRegResp2      = 0x0Eu;
constexpr uint16_t kRegInfoFid    = 0x10u;
constexpr uint16_t kRegControl    = 0x14u;
constexpr uint16_t kRegSelect0    = 0x18u;
constexpr uint16_t kRegSelect1    = 0x1Au;
constexpr uint16_t kRegOffset0    = 0x1Cu;
constexpr uint16_t kRegOffset1    = 0x1Eu;
constexpr uint16_t kRegRxFid      = 0x20u;
constexpr uint16_t kRegAllocFid   = 0x22u;
constexpr uint16_t kRegTxComplFid = 0x24u;
constexpr uint16_t kRegSwSupport0 = 0x28u;
constexpr uint16_t kRegEvStat     = 0x30u;
constexpr uint16_t kRegIntEn      = 0x32u;
constexpr uint16_t kRegEvAck      = 0x34u;
constexpr uint16_t kRegData0      = 0x36u;
constexpr uint16_t kRegData1      = 0x38u;

// Magic value written to SWSUPPORT0 to verify register access
constexpr uint16_t kHermesMagic   = 0x7D1Fu;

// Command codes (kRegCmd)
constexpr uint16_t kCmdBusy       = 0x8000u;
constexpr uint16_t kCmdInit       = 0x0000u;
constexpr uint16_t kCmdEnable     = 0x0001u;
constexpr uint16_t kCmdDisable    = 0x0002u;
constexpr uint16_t kCmdAlloc      = 0x000Au;
constexpr uint16_t kCmdTransmit   = 0x000Bu;
constexpr uint16_t kCmdInquire    = 0x0011u;
constexpr uint16_t kCmdAccess     = 0x0021u;
constexpr uint16_t kCmdWrite      = 0x0100u; // OR with kCmdAccess to write a RID
constexpr uint16_t kCmdReclaim    = 0x0100u; // OR with kCmdTransmit to reclaim TX FID

// BAP offset status bits (kRegOffset0 / kRegOffset1)
constexpr uint16_t kBapBusy       = 0x8000u;
constexpr uint16_t kBapErr        = 0x4000u;
constexpr uint16_t kBapDone       = 0x2000u;
constexpr uint16_t kBapMask       = 0x0FFEu;

// Event bits (kRegEvStat / kRegIntEn / kRegEvAck)
constexpr uint16_t kEvTick        = 0x8000u;
constexpr uint16_t kEvWterr       = 0x4000u;
constexpr uint16_t kEvInfoDrop    = 0x2000u;
constexpr uint16_t kEvInfo        = 0x0080u;
constexpr uint16_t kEvCmd         = 0x0010u;
constexpr uint16_t kEvAlloc       = 0x0008u;
constexpr uint16_t kEvTxExc       = 0x0004u;
constexpr uint16_t kEvTx          = 0x0002u;
constexpr uint16_t kEvRx          = 0x0001u;
constexpr uint16_t kEvDefaultMask = kEvRx | kEvTx | kEvTxExc | kEvAlloc | kEvInfo;

// Status register result mask
constexpr uint16_t kStatusResultMask = 0x7F00u;

// Configuration & Status RIDs (LTV records)
constexpr uint16_t kRidCnfPortType        = 0xFC00u; // 1 = BSS STA, 3 = Ad-Hoc
constexpr uint16_t kRidCnfOwnMacAddr      = 0xFC01u;
constexpr uint16_t kRidCnfDesiredSsid     = 0xFC02u;
constexpr uint16_t kRidCnfOwnChannel      = 0xFC03u;
constexpr uint16_t kRidCnfOwnSsid         = 0xFC04u;
constexpr uint16_t kRidCnfMaxDataLen      = 0xFC07u;
constexpr uint16_t kRidCnfPmEnabled       = 0xFC09u;
constexpr uint16_t kRidCnfCreateIbss      = 0xFC81u;
constexpr uint16_t kRidCnfRtsThresh       = 0xFC83u;
constexpr uint16_t kRidCnfTxRateControl   = 0xFC84u;
constexpr uint16_t kRidCnfPromiscuous     = 0xFC85u;
constexpr uint16_t kRidCnfWepEnabledAgere = 0xFC20u; // Agere Hermes I: 0=off, 1=on
constexpr uint16_t kRidCnfWepKeyId        = 0xFC23u; // Default TX key index 0..3
constexpr uint16_t kRidCnfDefaultKey0     = 0xFC24u; // 4 keys: 0xFC24..0xFC27 (Prism2)
constexpr uint16_t kRidCnfWepFlagsPrism2  = 0xFC28u; // Prism2: bit0=privacy invoke, bit1=exclude unenc
constexpr uint16_t kRidCnfAuthType        = 0xFC2Au; // 1=Open, 2=Shared Key
constexpr uint16_t kRidCnfAgereKeys       = 0xFCB0u; // Agere Hermes I 4-key table (4 * 16 bytes)
constexpr uint16_t kRidCnfAgereKeyId      = 0xFCB1u; // Agere Hermes I default TX key index 0..3
constexpr uint16_t kRidPrism2ScanReq      = 0xFCE1u; // Prism2 active scan request

constexpr uint16_t kRidStaId              = 0xFD20u; // Firmware vendor & version (4 words)
constexpr uint16_t kRidCurrentBssid       = 0xFD42u;
constexpr uint16_t kRidCommsQuality       = 0xFD43u; // 3 words: quality, signal, noise
constexpr uint16_t kRidCurrentTxRate      = 0xFD44u;
constexpr uint16_t kRidCurrentChannel     = 0xFDC1u;

// Information frame types (kCmdInquire / EV_INFO)
constexpr uint16_t kInqScanAgere          = 0xF101u; // Agere Hermes I scan results
constexpr uint16_t kInqHostScanPrism2     = 0xF103u; // Prism2 host scan results
constexpr uint16_t kInqLinkStatus         = 0xF200u; // Link status notification

constexpr uint16_t kLinkConnected         = 1u;
constexpr uint16_t kLinkDisconnected      = 2u;
constexpr uint16_t kLinkApChange          = 3u;
constexpr uint16_t kLinkApOutOfRange      = 4u;
constexpr uint16_t kLinkApInRange         = 5u;

// Hermes TX/RX Frame Descriptor (60 bytes = 0x3C, followed by 802.3 header at 0x2E)
// Standard Hermes layout:
//   0x00..0x0D: Hermes status/tstamp/silence/signal/rate/rxflow/txrtry/txrate/txctrl (14 bytes)
//   0x0E..0x2B: 802.11 header (30 bytes: frame_ctl, dur, addr1..4, seq)
//   0x2C..0x2D: data_len (16-bit LE)
//   0x2E..0x3B: 802.3 header (14 bytes: dst[6], src[6], len[2] BE)
//   0x3C..    : 802.2 LLC/SNAP payload (8 bytes AA AA 03 00 00 00 <ethertype>) + IP/ARP data
constexpr uint16_t kHermesHdrLen          = 0x3Cu;
constexpr uint16_t kHermes8023Off         = 0x2Eu;
constexpr uint16_t kHermesDataLenOff      = 0x2Cu;
constexpr uint16_t kHermesTxCtrlOff       = 0x0Cu;
constexpr uint16_t kHermesTxCtrl8023      = 0x0000u; // 802.3 / Ethernet format
constexpr uint16_t kHermesTxCtrlTxOk      = 0x0002u;
constexpr uint16_t kHermesTxCtrlTxEx      = 0x0004u;
constexpr uint16_t kHermesRxStatErr       = 0x0003u; // BADCRC | UNDECRYPTABLE

enum class FirmwareType : uint8_t {
    kAgere    = 0, // Lucent / Agere Hermes I (incl. Apple AirPort)
    kIntersil = 1, // Intersil Prism 2 / 2.5 / 3
    kSymbol   = 2, // Symbol Spectrum24
};

struct FirmwareInfo {
    FirmwareType type = FirmwareType::kAgere;
    uint16_t     comp_id = 0;
    uint16_t     variant = 0;
    uint16_t     major = 0;
    uint16_t     minor = 0;
};

// Identifies firmware vendor from RID_STAID (4 little-endian 16-bit words).
inline FirmwareInfo identify_firmware(const uint16_t staid[4]) {
    FirmwareInfo fi{};
    fi.comp_id = staid[0];
    fi.variant = staid[1];
    fi.major   = staid[2];
    fi.minor   = staid[3];
    // Agere/Lucent Hermes I uses comp_id 0x001F with variant 0x0001..0x0003 and major >= 4 (e.g. 6.x, 7.x, 8.x)
    // Intersil Prism2/2.5/3 uses comp_id 0x001F with major 0..1 (e.g. 0.8.x, 1.3.x, 1.7.x, 1.8.x)
    // Symbol uses variant 0x0001 with major 2..3 or comp_id != 0x001F
    if (fi.comp_id == 0x001Fu) {
        if (fi.major >= 4u) fi.type = FirmwareType::kAgere;
        else if (fi.major >= 2u && fi.variant == 0x0001u) fi.type = FirmwareType::kSymbol;
        else fi.type = FirmwareType::kIntersil;
    } else {
        fi.type = FirmwareType::kAgere;
    }
    return fi;
}

// RFC 1042 SNAP encapsulation: converts an Ethernet II frame into a Hermes 802.3+SNAP payload
// starting at offset 0x2E (dst[6] + src[6] + len[2] BE + optional 8-byte SNAP + body).
// Returns total bytes written to `out` (starting at 802.3 header), or 0 on error.
inline size_t encap_eth_to_hermes(const uint8_t* eth, size_t eth_len, uint8_t* out, size_t out_cap, uint16_t* data_len_out) {
    if (!eth || !out || eth_len < 14u) return 0;
    const uint16_t etype = static_cast<uint16_t>((static_cast<uint16_t>(eth[12]) << 8) | eth[13]);
    const size_t body_len = eth_len - 14u;

    if (etype >= 0x0600u) {
        // Ethernet II -> 802.3 + RFC 1042 SNAP header (8 bytes)
        const size_t snap_payload = 8u + body_len;
        const size_t total = 14u + snap_payload;
        if (total > out_cap || snap_payload > 0xFFFFu) return 0;
        for (size_t i = 0; i < 12u; ++i) out[i] = eth[i]; // dst + src
        out[12] = static_cast<uint8_t>(snap_payload >> 8);
        out[13] = static_cast<uint8_t>(snap_payload & 0xFFu);
        // RFC 1042 LLC/SNAP (Bridge-Tunnel OUI 00:00:F8 for IPX/AARP, else 00:00:00)
        out[14] = 0xAAu; out[15] = 0xAAu; out[16] = 0x03u;
        const bool bridge_tunnel = (etype == 0x8137u || etype == 0x80F3u);
        out[17] = 0x00u; out[18] = 0x00u; out[19] = bridge_tunnel ? 0xF8u : 0x00u;
        out[20] = eth[12]; out[21] = eth[13];
        for (size_t i = 0; i < body_len; ++i) out[22u + i] = eth[14u + i];
        if (data_len_out) *data_len_out = static_cast<uint16_t>(snap_payload);
        return total;
    }
    // Native 802.3 frame: pass through unchanged
    if (eth_len > out_cap) return 0;
    for (size_t i = 0; i < eth_len; ++i) out[i] = eth[i];
    if (data_len_out) *data_len_out = static_cast<uint16_t>(body_len);
    return eth_len;
}

// RFC 1042 SNAP decapsulation: converts a Hermes 802.3(+SNAP) buffer (starting at 0x2E) into an Ethernet II frame.
// Returns total Ethernet frame length, or 0 on error.
inline size_t decap_hermes_to_eth(const uint8_t* h8023, size_t hlen, uint8_t* eth_out, size_t eth_cap) {
    if (!h8023 || !eth_out || hlen < 14u) return 0;
    const size_t pay_len = hlen - 14u;
    // Check RFC 1042 SNAP header: AA AA 03 (00 00 00 | 00 00 F8) <etype_hi> <etype_lo>
    if (pay_len >= 8u && h8023[14] == 0xAAu && h8023[15] == 0xAAu && h8023[16] == 0x03u &&
        h8023[17] == 0x00u && h8023[18] == 0x00u && (h8023[19] == 0x00u || h8023[19] == 0xF8u)) {
        const size_t body_len = pay_len - 8u;
        const size_t out_len = 14u + body_len;
        if (out_len > eth_cap) return 0;
        for (size_t i = 0; i < 12u; ++i) eth_out[i] = h8023[i];
        eth_out[12] = h8023[20];
        eth_out[13] = h8023[21];
        for (size_t i = 0; i < body_len; ++i) eth_out[14u + i] = h8023[22u + i];
        return out_len;
    }
    if (hlen > eth_cap) return 0;
    for (size_t i = 0; i < hlen; ++i) eth_out[i] = h8023[i];
    return hlen;
}

// Parsed scan result entry (normalized from Agere 0xF101 or Prism2 0xF103 info frames)
struct ScanEntry {
    uint8_t  bssid[6]{};
    uint8_t  ssid[32]{};
    uint8_t  ssid_len = 0;
    uint8_t  channel = 0;
    uint16_t freq_mhz = 0;
    int16_t  rssi_dbm = -95;
    bool     privacy = false;
};

inline uint16_t chan_to_freq_2g(uint8_t ch) {
    if (ch >= 1u && ch <= 13u) return static_cast<uint16_t>(2407u + ch * 5u);
    if (ch == 14u) return 2484u;
    return 0u;
}

inline uint8_t freq_to_chan_2g(uint16_t freq) {
    if (freq == 2484u) return 14u;
    if (freq >= 2412u && freq <= 2472u && ((freq - 2407u) % 5u) == 0u) {
        return static_cast<uint8_t>((freq - 2407u) / 5u);
    }
    return 0u;
}

// Parses Agere Hermes I scan info payload (INQ_SCAN 0xF101: array of 50-byte agere_scan_apinfo records).
// Each record: chid(2), anl(2), sl(2), bssid(6), beacon_iv(2), cap(2), essid_len(2), essid(32).
inline size_t parse_agere_scan(const uint8_t* data, size_t len, ScanEntry* out, size_t max_out) {
    constexpr size_t kRecLen = 50u;
    size_t count = 0;
    for (size_t off = 0; off + kRecLen <= len && count < max_out; off += kRecLen) {
        const uint8_t* r = data + off;
        const uint16_t ch = static_cast<uint16_t>(r[0] | (static_cast<uint16_t>(r[1]) << 8));
        const uint16_t sl = static_cast<uint16_t>(r[4] | (static_cast<uint16_t>(r[5]) << 8));
        const uint16_t cap = static_cast<uint16_t>(r[14] | (static_cast<uint16_t>(r[15]) << 8));
        uint16_t slen = static_cast<uint16_t>(r[16] | (static_cast<uint16_t>(r[17]) << 8));
        if (slen > 32u) slen = 32u;
        if (ch < 1u || ch > 14u) continue;
        ScanEntry& e = out[count++];
        e = ScanEntry{};
        e.channel = static_cast<uint8_t>(ch);
        e.freq_mhz = chan_to_freq_2g(e.channel);
        e.rssi_dbm = static_cast<int16_t>(static_cast<int32_t>(sl) - 149); // Hermes dBm calibration
        if (e.rssi_dbm > -10) e.rssi_dbm = -10;
        if (e.rssi_dbm < -100) e.rssi_dbm = -100;
        e.privacy = (cap & 0x0010u) != 0u;
        for (size_t i = 0; i < 6u; ++i) e.bssid[i] = r[6u + i];
        e.ssid_len = static_cast<uint8_t>(slen);
        for (size_t i = 0; i < slen; ++i) e.ssid[i] = r[18u + i];
    }
    return count;
}

// Parses Intersil Prism2 host scan info payload (INQ_HOSTSCAN 0xF103: 4-byte header + array of 62-byte prism2_scan_apinfo).
// Header: reason(2), reserved(2); each record: chid(2), anl(2), sl(2), bssid(6), beacon_iv(2), cap(2), essid_len(2), essid(32), rates(10), proberesp_rate(2).
inline size_t parse_prism2_scan(const uint8_t* data, size_t len, ScanEntry* out, size_t max_out) {
    constexpr size_t kHdrLen = 4u;
    constexpr size_t kRecLen = 62u;
    if (len < kHdrLen + kRecLen) return 0;
    size_t count = 0;
    for (size_t off = kHdrLen; off + kRecLen <= len && count < max_out; off += kRecLen) {
        const uint8_t* r = data + off;
        const uint16_t ch = static_cast<uint16_t>(r[0] | (static_cast<uint16_t>(r[1]) << 8));
        const uint16_t sl = static_cast<uint16_t>(r[4] | (static_cast<uint16_t>(r[5]) << 8));
        const uint16_t cap = static_cast<uint16_t>(r[14] | (static_cast<uint16_t>(r[15]) << 8));
        uint16_t slen = static_cast<uint16_t>(r[16] | (static_cast<uint16_t>(r[17]) << 8));
        if (slen > 32u) slen = 32u;
        if (ch < 1u || ch > 14u) continue;
        ScanEntry& e = out[count++];
        e = ScanEntry{};
        e.channel = static_cast<uint8_t>(ch);
        e.freq_mhz = chan_to_freq_2g(e.channel);
        e.rssi_dbm = static_cast<int16_t>(static_cast<int32_t>(sl) - 100);
        if (e.rssi_dbm > -10) e.rssi_dbm = -10;
        if (e.rssi_dbm < -100) e.rssi_dbm = -100;
        e.privacy = (cap & 0x0010u) != 0u;
        for (size_t i = 0; i < 6u; ++i) e.bssid[i] = r[6u + i];
        e.ssid_len = static_cast<uint8_t>(slen);
        for (size_t i = 0; i < slen; ++i) e.ssid[i] = r[18u + i];
    }
    return count;
}

} // namespace net::orinoco
