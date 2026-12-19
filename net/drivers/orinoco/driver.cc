// Orinoco (Lucent/Agere Hermes I, Intersil Prism 2/2.5/3) and Apple AirPort 802.11b FullMAC Wi-Fi driver
// Supports: 16-bit PCMCIA (via Yenta CardBus), Apple KeyLargo/Pangea/Intrepid MacIO AirPort, and Prism 2.5 PCI.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nic.h"
#include "drivers/orinoco/hermes.h"

#include "abi/endian.h"
#include "abi/pci.h"
#include "common/klog.h"
#include "common/pci_client.h"
#include "common/yenta.h"
#include "pcmcia/cis.h"

namespace net {
namespace {

using namespace orinoco;

constexpr size_t   kRxRingSize   = 16u;
constexpr size_t   kMaxEthFrame  = 1536u;
constexpr size_t   kMaxBss       = 32u;
constexpr uint16_t kTxAllocSize  = 1600u;

// Apple KeyLargo / Pangea / Intrepid MacIO offsets for the AirPort (Hermes I) slot
constexpr uintptr_t kMacioAirportOff = 0x30000u;
constexpr uintptr_t kKlFcr2          = 0x00040u;
constexpr uintptr_t kKlGpioAirport0  = 0x0006Fu;
constexpr uintptr_t kKlGpioAirport1  = 0x00070u;
constexpr uintptr_t kKlGpioAirport2  = 0x00071u;
constexpr uintptr_t kKlGpioAirport3  = 0x00072u;
constexpr uintptr_t kKlGpioAirport4  = 0x00073u;

enum class BusKind : uint8_t {
    kMmio = 0, // Native PCI Prism 2.5 or Apple AirPort MacIO
    kPio  = 1, // 16-bit PCMCIA I/O ports (x86/x86_64)
};

struct OrinocoDev {
    NicDev            base{};
    abi::IoRing*      ring = nullptr;
    BusKind           bus_kind = BusKind::kMmio;
    uintptr_t         mmio = 0;      // Hermes register base (MMIO)
    uint16_t          io_base = 0;   // Hermes register base (PIO)
    uint8_t           reg_shift = 0; // 0 = 16-bit spacing, 1 = 32-bit spacing (Apple AirPort)
    bool              is_airport = false;
    pcmcia::YentaSocket yenta{};

    FirmwareInfo      fw{};
    uint16_t          tx_fid = 0;
    bool              tx_ready = false;
    bool              port_enabled = false;

    // 802.11 FullMAC state
    WifiState         state = WifiState::kIdle;
    const char*       last_error = nullptr;
    bool              radio_on = true;
    bool              auto_reconnect = true;
    uint8_t           ssid[32]{};
    uint8_t           ssid_len = 0;
    uint8_t           bssid[6]{};
    uint16_t          freq_mhz = 2412u;
    uint8_t           channel = 1u;
    int16_t           rssi_dbm = 0;
    WifiSec           sec = WifiSec::kOpen;
    WifiCipher        cipher = WifiCipher::kNone;
    uint16_t          tx_rate_mbps = 11u;
    uint64_t          tx_frames = 0;
    uint64_t          rx_frames = 0;

    // WEP key state (40-bit or 104-bit)
    uint8_t           wep_key[13]{};
    uint8_t           wep_key_len = 0;

    // Scan results (sorted by RSSI descending)
    WifiBss           bss_list[kMaxBss]{};
    uint32_t          bss_count = 0;
    uint32_t          last_poll_ms = 0;

    // Software RX Ethernet ring (fed by Hermes EV_RX via BAP0)
    uint8_t           rx_buf[kRxRingSize][kMaxEthFrame]{};
    uint32_t          rx_len[kRxRingSize]{};
    uint32_t          rx_head = 0;
    uint32_t          rx_tail = 0;

    // Scratch buffers for BAP TX/RX and info frames
    uint8_t           tx_scratch[1600]{};
    uint8_t           rx_scratch[1600]{};
    uint8_t           info_scratch[2048]{};
};

inline OrinocoDev* self(NicDev* n) { return reinterpret_cast<OrinocoDev*>(n); }
inline const OrinocoDev* self(const NicDev* n) { return reinterpret_cast<const OrinocoDev*>(n); }

// --- Low-level Hermes register I/O (MMIO little-endian or x86 16-bit PIO) ---

inline uint16_t hr16(const OrinocoDev* d, uint16_t reg) {
    const uint16_t off = static_cast<uint16_t>(reg << d->reg_shift);
#if defined(__x86_64__) || defined(__i386__)
    if (d->bus_kind == BusKind::kPio) {
        uint16_t v = 0;
        const uint16_t port = static_cast<uint16_t>(d->io_base + off);
        asm volatile("inw %1, %0" : "=a"(v) : "Nd"(port));
        return v;
    }
#endif
    return abi::le16_to_cpu(*reinterpret_cast<const volatile uint16_t*>(d->mmio + off));
}

inline void hw16(const OrinocoDev* d, uint16_t reg, uint16_t v) {
    const uint16_t off = static_cast<uint16_t>(reg << d->reg_shift);
#if defined(__x86_64__) || defined(__i386__)
    if (d->bus_kind == BusKind::kPio) {
        const uint16_t port = static_cast<uint16_t>(d->io_base + off);
        asm volatile("outw %0, %1" : : "a"(v), "Nd"(port));
        return;
    }
#endif
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    *reinterpret_cast<volatile uint16_t*>(d->mmio + off) = abi::cpu_to_le16(v);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
}

inline void hdelay(const OrinocoDev* d) {
    (void)hr16(d, kRegEvStat);
}

// --- Hermes Command & Buffer Access Path (BAP) primitives ---

bool hermes_docmd(OrinocoDev* d, uint16_t cmd, uint16_t p0 = 0, uint16_t p1 = 0, uint16_t p2 = 0, uint16_t* status_out = nullptr) {
    for (uint32_t i = 0; i < 10000u; ++i) {
        if ((hr16(d, kRegCmd) & kCmdBusy) == 0u) break;
        if (i == 9999u) return false;
    }
    hw16(d, kRegParam2, p2);
    hw16(d, kRegParam1, p1);
    hw16(d, kRegParam0, p0);
    hw16(d, kRegCmd, cmd);

    for (uint32_t i = 0; i < 50000u; ++i) {
        if ((hr16(d, kRegEvStat) & kEvCmd) != 0u) {
            const uint16_t st = hr16(d, kRegStatus);
            hw16(d, kRegEvAck, kEvCmd);
            if (status_out) *status_out = st;
            return (st & kStatusResultMask) == 0u;
        }
        if ((i & 0x3FFu) == 0x3FFu && d->ring) usr::sleep_ms(*d->ring, 1u);
    }
    return false;
}

bool hermes_bap_seek(OrinocoDev* d, uint8_t bap, uint16_t id, uint16_t offset) {
    const uint16_t sel_reg = bap ? kRegSelect1 : kRegSelect0;
    const uint16_t off_reg = bap ? kRegOffset1 : kRegOffset0;
    for (uint32_t i = 0; i < 4000u; ++i) {
        if ((hr16(d, off_reg) & kBapBusy) == 0u) break;
        if (i == 3999u) return false;
    }
    hw16(d, sel_reg, id);
    hw16(d, off_reg, offset & kBapMask);
    for (uint32_t i = 0; i < 8000u; ++i) {
        const uint16_t v = hr16(d, off_reg);
        if ((v & kBapBusy) == 0u) return (v & kBapErr) == 0u;
    }
    return false;
}

bool hermes_bap_read(OrinocoDev* d, uint8_t bap, uint16_t id, uint16_t offset, void* dst, size_t len) {
    if (!hermes_bap_seek(d, bap, id, offset)) return false;
    const uint16_t data_reg = bap ? kRegData1 : kRegData0;
    auto* out = static_cast<uint8_t*>(dst);
    size_t pos = 0;
    while (pos + 2u <= len) {
        const uint16_t w = hr16(d, data_reg);
        out[pos++] = static_cast<uint8_t>(w & 0xFFu);
        out[pos++] = static_cast<uint8_t>(w >> 8);
    }
    if (pos < len) {
        const uint16_t w = hr16(d, data_reg);
        out[pos] = static_cast<uint8_t>(w & 0xFFu);
    }
    return true;
}

bool hermes_bap_write(OrinocoDev* d, uint8_t bap, uint16_t id, uint16_t offset, const void* src, size_t len) {
    if (!hermes_bap_seek(d, bap, id, offset)) return false;
    const uint16_t data_reg = bap ? kRegData1 : kRegData0;
    const auto* in = static_cast<const uint8_t*>(src);
    size_t pos = 0;
    while (pos + 2u <= len) {
        const uint16_t w = static_cast<uint16_t>(in[pos]) | (static_cast<uint16_t>(in[pos + 1u]) << 8);
        hw16(d, data_reg, w);
        pos += 2u;
    }
    if (pos < len) {
        hw16(d, data_reg, static_cast<uint16_t>(in[pos]));
    }
    return true;
}

bool hermes_read_ltv(OrinocoDev* d, uint16_t rid, void* dst, size_t max_bytes, size_t* got_bytes = nullptr) {
    if (!hermes_docmd(d, kCmdAccess, rid)) return false;
    if (!hermes_bap_seek(d, 0u, rid, 0u)) return false;
    const uint16_t words = hr16(d, kRegData0); // length in 16-bit words including type word
    const uint16_t type  = hr16(d, kRegData0);
    if (type != rid || words < 1u) return false;
    const size_t val_bytes = static_cast<size_t>(words - 1u) * 2u;
    const size_t n = val_bytes < max_bytes ? val_bytes : max_bytes;
    auto* out = static_cast<uint8_t*>(dst);
    size_t pos = 0;
    while (pos + 2u <= n) {
        const uint16_t w = hr16(d, kRegData0);
        out[pos++] = static_cast<uint8_t>(w & 0xFFu);
        out[pos++] = static_cast<uint8_t>(w >> 8);
    }
    if (pos < n) out[pos] = static_cast<uint8_t>(hr16(d, kRegData0) & 0xFFu);
    if (got_bytes) *got_bytes = n;
    return true;
}

bool hermes_write_ltv(OrinocoDev* d, uint16_t rid, const void* src, size_t len_bytes) {
    const uint16_t words = static_cast<uint16_t>((len_bytes + 1u) / 2u + 1u);
    if (!hermes_bap_seek(d, 0u, rid, 0u)) return false;
    hw16(d, kRegData0, words);
    hw16(d, kRegData0, rid);
    const auto* in = static_cast<const uint8_t*>(src);
    size_t pos = 0;
    while (pos + 2u <= len_bytes) {
        const uint16_t w = static_cast<uint16_t>(in[pos]) | (static_cast<uint16_t>(in[pos + 1u]) << 8);
        hw16(d, kRegData0, w);
        pos += 2u;
    }
    if (pos < len_bytes) hw16(d, kRegData0, static_cast<uint16_t>(in[pos]));
    return hermes_docmd(d, kCmdAccess | kCmdWrite, rid);
}

bool hermes_write_word(OrinocoDev* d, uint16_t rid, uint16_t val) {
    uint8_t buf[2] = {static_cast<uint8_t>(val & 0xFFu), static_cast<uint8_t>(val >> 8)};
    return hermes_write_ltv(d, rid, buf, 2u);
}

bool hermes_read_word(OrinocoDev* d, uint16_t rid, uint16_t* out) {
    uint8_t buf[2]{};
    size_t got = 0;
    if (!hermes_read_ltv(d, rid, buf, 2u, &got) || got < 2u) return false;
    *out = static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8);
    return true;
}

bool hermes_write_string(OrinocoDev* d, uint16_t rid, const uint8_t* s, size_t len) {
    if (len > 32u) len = 32u;
    uint8_t buf[34]{};
    buf[0] = static_cast<uint8_t>(len & 0xFFu);
    buf[1] = static_cast<uint8_t>(len >> 8);
    for (size_t i = 0; i < len; ++i) buf[2u + i] = s[i];
    return hermes_write_ltv(d, rid, buf, sizeof(buf));
}

bool hermes_alloc_tx(OrinocoDev* d) {
    if (!hermes_docmd(d, kCmdAlloc, kTxAllocSize)) return false;
    for (uint32_t i = 0; i < 20000u; ++i) {
        if ((hr16(d, kRegEvStat) & kEvAlloc) != 0u) {
            d->tx_fid = hr16(d, kRegAllocFid);
            hw16(d, kRegEvAck, kEvAlloc);
            d->tx_ready = (d->tx_fid != 0u);
            return d->tx_ready;
        }
    }
    return false;
}

bool hermes_configure_wep(OrinocoDev* d) {
    const bool enable = (d->wep_key_len == 5u || d->wep_key_len == 13u);
    if (d->fw.type == FirmwareType::kAgere) {
        if (!enable) {
            (void)hermes_write_word(d, kRidCnfWepEnabledAgere, 0u);
            return true;
        }
        // Agere Hermes I 4-key table: 4 entries of (uint16_t len, uint8_t key[14]) = 64 bytes
        uint8_t keys[64]{};
        keys[0] = d->wep_key_len;
        for (size_t i = 0; i < d->wep_key_len; ++i) keys[2u + i] = d->wep_key[i];
        (void)hermes_write_ltv(d, kRidCnfAgereKeys, keys, sizeof(keys));
        (void)hermes_write_word(d, kRidCnfAgereKeyId, 0u);
        (void)hermes_write_word(d, kRidCnfAuthType, 1u); // Open System auth with WEP privacy
        (void)hermes_write_word(d, kRidCnfWepEnabledAgere, 1u);
        return true;
    }
    // Intersil Prism 2 / 2.5 / 3 / Symbol
    if (!enable) {
        (void)hermes_write_word(d, kRidCnfWepFlagsPrism2, 0u);
        return true;
    }
    (void)hermes_write_ltv(d, kRidCnfDefaultKey0, d->wep_key, d->wep_key_len);
    (void)hermes_write_word(d, kRidCnfWepKeyId, 0u);
    (void)hermes_write_word(d, kRidCnfAuthType, 1u);
    (void)hermes_write_word(d, kRidCnfWepFlagsPrism2, 0x0003u); // Privacy invoke + exclude unencrypted
    return true;
}

bool hermes_apply_config(OrinocoDev* d, bool enable_port) {
    if (d->port_enabled) {
        (void)hermes_docmd(d, kCmdDisable, 0u);
        d->port_enabled = false;
    }
    (void)hermes_write_word(d, kRidCnfPortType, 1u); // BSS Infrastructure STA
    (void)hermes_write_word(d, kRidCnfCreateIbss, 0u);
    (void)hermes_write_word(d, kRidCnfPmEnabled, 0u);
    (void)hermes_write_word(d, kRidCnfMaxDataLen, 2304u);
    (void)hermes_write_word(d, kRidCnfPromiscuous, 0u);
    (void)hermes_write_word(d, kRidCnfOwnChannel, d->channel ? d->channel : 1u);
    (void)hermes_write_string(d, kRidCnfDesiredSsid, d->ssid, d->ssid_len);
    (void)hermes_configure_wep(d);

    if (enable_port && d->radio_on) {
        if (!hermes_docmd(d, kCmdEnable, 0u)) return false;
        d->port_enabled = true;
    }
    return true;
}

void hermes_update_link_metrics(OrinocoDev* d) {
    uint8_t bssid[6]{};
    size_t got = 0;
    if (hermes_read_ltv(d, kRidCurrentBssid, bssid, 6u, &got) && got == 6u) {
        for (size_t i = 0; i < 6u; ++i) d->bssid[i] = bssid[i];
    }
    uint16_t ch = 0;
    if (hermes_read_word(d, kRidCurrentChannel, &ch) && ch >= 1u && ch <= 14u) {
        d->channel = static_cast<uint8_t>(ch);
        d->freq_mhz = chan_to_freq_2g(d->channel);
    }
    uint8_t cq[6]{};
    if (hermes_read_ltv(d, kRidCommsQuality, cq, 6u, &got) && got >= 4u) {
        const uint16_t sig = static_cast<uint16_t>(cq[2] | (static_cast<uint16_t>(cq[3]) << 8));
        int32_t dbm = (d->fw.type == FirmwareType::kAgere) ? (static_cast<int32_t>(sig) - 149)
                                                           : (static_cast<int32_t>(sig) - 100);
        if (dbm > -10) dbm = -10;
        if (dbm < -100) dbm = -100;
        d->rssi_dbm = static_cast<int16_t>(dbm);
    }
}

void hermes_store_scan(OrinocoDev* d, const ScanEntry* entries, size_t n) {
    d->bss_count = 0;
    for (size_t i = 0; i < n && d->bss_count < kMaxBss; ++i) {
        WifiBss& b = d->bss_list[d->bss_count++];
        b = WifiBss{};
        for (size_t k = 0; k < 6u; ++k) b.bssid[k] = entries[i].bssid[k];
        b.ssid_len = entries[i].ssid_len;
        for (size_t k = 0; k < b.ssid_len; ++k) b.ssid[k] = entries[i].ssid[k];
        b.channel = entries[i].channel;
        b.freq_mhz = entries[i].freq_mhz;
        b.signal_dbm = entries[i].rssi_dbm;
        b.secure = entries[i].privacy;
        b.sec = entries[i].privacy ? WifiSec::kWep : WifiSec::kOpen;
        b.cipher = entries[i].privacy ? WifiCipher::kWep104 : WifiCipher::kNone;
    }
    // Sort by RSSI descending
    for (uint32_t i = 0; i < d->bss_count; ++i) {
        for (uint32_t j = i + 1u; j < d->bss_count; ++j) {
            if (d->bss_list[j].signal_dbm > d->bss_list[i].signal_dbm) {
                const WifiBss tmp = d->bss_list[i];
                d->bss_list[i] = d->bss_list[j];
                d->bss_list[j] = tmp;
            }
        }
    }
}

void hermes_handle_info(OrinocoDev* d) {
    const uint16_t fid = hr16(d, kRegInfoFid);
    if (!fid) return;
    uint8_t hdr[4]{};
    if (!hermes_bap_read(d, 0u, fid, 0u, hdr, 4u)) return;
    const uint16_t words = static_cast<uint16_t>(hdr[0] | (static_cast<uint16_t>(hdr[1]) << 8));
    const uint16_t type  = static_cast<uint16_t>(hdr[2] | (static_cast<uint16_t>(hdr[3]) << 8));
    if (words < 1u) return;
    size_t pay_bytes = static_cast<size_t>(words - 1u) * 2u;
    if (pay_bytes > sizeof(d->info_scratch)) pay_bytes = sizeof(d->info_scratch);
    if (pay_bytes > 0u && !hermes_bap_read(d, 0u, fid, 4u, d->info_scratch, pay_bytes)) return;

    if (type == kInqLinkStatus && pay_bytes >= 2u) {
        const uint16_t ls = static_cast<uint16_t>(d->info_scratch[0] | (static_cast<uint16_t>(d->info_scratch[1]) << 8));
        if (ls == kLinkConnected || ls == kLinkApChange || ls == kLinkApInRange) {
            d->state = WifiState::kConnected;
            d->last_error = nullptr;
            hermes_update_link_metrics(d);
        } else if (ls == kLinkDisconnected || ls == kLinkApOutOfRange) {
            if (d->state == WifiState::kConnected) d->state = WifiState::kIdle;
        }
    } else if (type == kInqScanAgere || type == kInqHostScanPrism2) {
        ScanEntry parsed[kMaxBss]{};
        const size_t n = (type == kInqScanAgere)
            ? parse_agere_scan(d->info_scratch, pay_bytes, parsed, kMaxBss)
            : parse_prism2_scan(d->info_scratch, pay_bytes, parsed, kMaxBss);
        hermes_store_scan(d, parsed, n);
        if (d->state == WifiState::kScanning) d->state = WifiState::kIdle;
    }
}

void hermes_handle_rx(OrinocoDev* d) {
    const uint16_t fid = hr16(d, kRegRxFid);
    if (!fid) return;
    uint8_t desc[kHermes8023Off]{};
    if (!hermes_bap_read(d, 0u, fid, 0u, desc, sizeof(desc))) return;
    const uint16_t status = static_cast<uint16_t>(desc[0] | (static_cast<uint16_t>(desc[1]) << 8));
    const uint16_t data_len = static_cast<uint16_t>(desc[kHermesDataLenOff] |
                                                    (static_cast<uint16_t>(desc[kHermesDataLenOff + 1u]) << 8));
    if ((status & kHermesRxStatErr) != 0u) return;

    const size_t total_8023 = 14u + static_cast<size_t>(data_len);
    if (total_8023 < 14u || total_8023 > sizeof(d->rx_scratch)) return;
    if (!hermes_bap_read(d, 0u, fid, kHermes8023Off, d->rx_scratch, total_8023)) return;

    if (d->rx_tail - d->rx_head >= kRxRingSize) {
        ++d->base.rx_overflows;
        return;
    }
    const uint32_t slot = d->rx_tail & (kRxRingSize - 1u);
    const size_t eth_len = decap_hermes_to_eth(d->rx_scratch, total_8023, d->rx_buf[slot], kMaxEthFrame);
    if (eth_len >= 14u) {
        d->rx_len[slot] = static_cast<uint32_t>(eth_len);
        ++d->rx_tail;
        ++d->rx_frames;
    }
}

void hermes_service_events(OrinocoDev* d) {
    for (uint32_t guard = 0; guard < 16u; ++guard) {
        const uint16_t ev = hr16(d, kRegEvStat) & kEvDefaultMask;
        if (ev == 0u) break;
        if (ev & kEvRx) {
            hermes_handle_rx(d);
            hw16(d, kRegEvAck, kEvRx);
        }
        if (ev & kEvInfo) {
            hermes_handle_info(d);
            hw16(d, kRegEvAck, kEvInfo);
        }
        if (ev & kEvAlloc) {
            d->tx_fid = hr16(d, kRegAllocFid);
            d->tx_ready = (d->tx_fid != 0u);
            hw16(d, kRegEvAck, kEvAlloc);
        }
        if (ev & (kEvTx | kEvTxExc)) {
            hw16(d, kRegEvAck, static_cast<uint16_t>(ev & (kEvTx | kEvTxExc)));
        }
    }
}

// --- NicDev callbacks ---

void orinoco_tx_frame(NicDev* nic, abi::IoRing& /*ring*/, const uint8_t* frame, size_t len) {
    OrinocoDev* d = self(nic);
    hermes_service_events(d);
    if (!d->port_enabled || !d->tx_ready || !d->tx_fid || len < 14u || len > 1518u) return;

    uint16_t data_len = 0;
    const size_t hlen = encap_eth_to_hermes(frame, len, d->tx_scratch, sizeof(d->tx_scratch), &data_len);
    if (hlen == 0u) return;

    // Write minimal Hermes TX descriptor (tx_control at 0x0C, data_len at 0x2C) + 802.3+SNAP at 0x2E
    uint8_t hdr[kHermes8023Off]{};
    const uint16_t tx_ctrl = kHermesTxCtrl8023 | kHermesTxCtrlTxOk | kHermesTxCtrlTxEx;
    hdr[kHermesTxCtrlOff]      = static_cast<uint8_t>(tx_ctrl & 0xFFu);
    hdr[kHermesTxCtrlOff + 1u] = static_cast<uint8_t>(tx_ctrl >> 8);
    hdr[kHermesDataLenOff]     = static_cast<uint8_t>(data_len & 0xFFu);
    hdr[kHermesDataLenOff + 1u]= static_cast<uint8_t>(data_len >> 8);

    const uint16_t fid = d->tx_fid;
    if (!hermes_bap_write(d, 1u, fid, 0u, hdr, sizeof(hdr))) return;
    if (!hermes_bap_write(d, 1u, fid, kHermes8023Off, d->tx_scratch, hlen)) return;

    d->tx_ready = false;
    if (hermes_docmd(d, kCmdTransmit | kCmdReclaim, fid)) {
        ++d->tx_frames;
    } else {
        d->tx_ready = true;
    }
}

bool orinoco_rx_has_pending(const NicDev* nic) {
    auto* d = const_cast<OrinocoDev*>(self(nic));
    hermes_service_events(d);
    return d->rx_head != d->rx_tail;
}

bool orinoco_rx_pop(NicDev* nic, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    OrinocoDev* d = self(nic);
    hermes_service_events(d);
    if (d->rx_head == d->rx_tail) return false;
    const uint32_t slot = d->rx_head & (kRxRingSize - 1u);
    *frame_out = d->rx_buf[slot];
    *len_out = d->rx_len[slot];
    *token_out = slot;
    return true;
}

void orinoco_rx_repost(NicDev* nic, uint32_t /*token*/) {
    OrinocoDev* d = self(nic);
    if (d->rx_head != d->rx_tail) ++d->rx_head;
}

void orinoco_ack_irq(NicDev* nic) {
    hermes_service_events(self(nic));
}

bool orinoco_link_up(NicDev* nic) {
    return self(nic)->state == WifiState::kConnected;
}

void orinoco_stop(NicDev* nic, abi::IoRing& /*ring*/) {
    OrinocoDev* d = self(nic);
    hw16(d, kRegIntEn, 0u);
    if (d->port_enabled) {
        (void)hermes_docmd(d, kCmdDisable, 0u);
        d->port_enabled = false;
    }
    if (d->yenta.active) d->yenta.power_off();
}

// --- WifiOps callbacks (FullMAC 802.11b) ---

int32_t orinoco_wifi_scan(NicDev* nic, abi::IoRing& /*ring*/) {
    OrinocoDev* d = self(nic);
    if (!d->radio_on) return abi::kErrIo;
    if (!d->port_enabled && !hermes_apply_config(d, true)) return abi::kErrIo;
    d->state = WifiState::kScanning;
    d->bss_count = 0;
    if (d->fw.type == FirmwareType::kAgere) {
        return hermes_docmd(d, kCmdInquire, kInqScanAgere) ? abi::kErrOk : abi::kErrIo;
    }
    // Prism2 host scan: write RID_SCANREQUEST (channel mask 0x3FFF, txrate 0x000F)
    uint8_t req[4] = {0xFFu, 0x3Fu, 0x0Fu, 0x00u};
    return hermes_write_ltv(d, kRidPrism2ScanReq, req, sizeof(req)) ? abi::kErrOk : abi::kErrIo;
}

bool orinoco_wifi_bss(NicDev* nic, uint32_t index, WifiBss* out) {
    OrinocoDev* d = self(nic);
    if (index >= d->bss_count || !out) return false;
    *out = d->bss_list[index];
    return true;
}

int32_t orinoco_wifi_join(NicDev* nic, abi::IoRing& /*ring*/, const uint8_t* ssid, size_t ssid_len,
                          const char* passphrase, size_t passphrase_len) {
    OrinocoDev* d = self(nic);
    if (!ssid || ssid_len == 0u || ssid_len > 32u) return abi::kErrInval;
    if (passphrase && passphrase_len > 0u) {
        // Hermes I / Prism 2 hardware supports Open and WEP (use join_wep for 5/13-byte WEP keys).
        d->last_error = "802.11b hardware supports open/wep only";
        return abi::kErrNotImpl;
    }
    d->ssid_len = static_cast<uint8_t>(ssid_len);
    for (size_t i = 0; i < ssid_len; ++i) d->ssid[i] = ssid[i];
    d->wep_key_len = 0;
    d->sec = WifiSec::kOpen;
    d->cipher = WifiCipher::kNone;
    d->state = WifiState::kAssoc;
    d->last_error = nullptr;
    return hermes_apply_config(d, true) ? abi::kErrOk : abi::kErrIo;
}

int32_t orinoco_wifi_join_wep(NicDev* nic, abi::IoRing& /*ring*/, const uint8_t* ssid, size_t ssid_len,
                              const uint8_t* key, size_t key_len) {
    OrinocoDev* d = self(nic);
    if (!ssid || ssid_len == 0u || ssid_len > 32u) return abi::kErrInval;
    if (!key || (key_len != 5u && key_len != 13u)) return abi::kErrInval;
    d->ssid_len = static_cast<uint8_t>(ssid_len);
    for (size_t i = 0; i < ssid_len; ++i) d->ssid[i] = ssid[i];
    d->wep_key_len = static_cast<uint8_t>(key_len);
    for (size_t i = 0; i < key_len; ++i) d->wep_key[i] = key[i];
    d->sec = WifiSec::kWep;
    d->cipher = (key_len == 5u) ? WifiCipher::kWep40 : WifiCipher::kWep104;
    d->state = WifiState::kAssoc;
    d->last_error = nullptr;
    return hermes_apply_config(d, true) ? abi::kErrOk : abi::kErrIo;
}

int32_t orinoco_wifi_leave(NicDev* nic, abi::IoRing& /*ring*/) {
    OrinocoDev* d = self(nic);
    d->ssid_len = 0;
    d->wep_key_len = 0;
    d->state = WifiState::kIdle;
    if (d->port_enabled) {
        (void)hermes_docmd(d, kCmdDisable, 0u);
        d->port_enabled = false;
    }
    return abi::kErrOk;
}

int32_t orinoco_wifi_set_radio(NicDev* nic, abi::IoRing& /*ring*/, bool on) {
    OrinocoDev* d = self(nic);
    d->radio_on = on;
    if (!on) return orinoco_wifi_leave(nic, *d->ring);
    return hermes_apply_config(d, d->ssid_len > 0u) ? abi::kErrOk : abi::kErrIo;
}

int32_t orinoco_wifi_set_freq(NicDev* nic, abi::IoRing& /*ring*/, uint16_t freq_mhz) {
    OrinocoDev* d = self(nic);
    const uint8_t ch = freq_to_chan_2g(freq_mhz);
    if (ch == 0u) return abi::kErrInval;
    d->channel = ch;
    d->freq_mhz = freq_mhz;
    return hermes_write_word(d, kRidCnfOwnChannel, ch) ? abi::kErrOk : abi::kErrIo;
}

int32_t orinoco_wifi_set_auto_reconnect(NicDev* nic, bool on) {
    self(nic)->auto_reconnect = on;
    return abi::kErrOk;
}

bool orinoco_wifi_status(NicDev* nic, WifiStatus* out) {
    if (!out) return false;
    OrinocoDev* d = self(nic);
    *out = WifiStatus{};
    out->state = d->state;
    out->error = d->last_error;
    out->ssid_len = d->ssid_len;
    for (size_t i = 0; i < d->ssid_len; ++i) out->ssid[i] = d->ssid[i];
    for (size_t i = 0; i < 6u; ++i) out->bssid[i] = d->bssid[i];
    out->freq_mhz = d->freq_mhz;
    out->channel = d->channel;
    out->rssi_dbm = d->rssi_dbm;
    out->sec = d->sec;
    out->cipher = d->cipher;
    out->tx_rate_mbps = d->tx_rate_mbps;
    out->radio_on = d->radio_on;
    out->auto_reconnect = d->auto_reconnect;
    out->tx_frames = d->tx_frames;
    out->rx_frames = d->rx_frames;
    return true;
}

uint32_t orinoco_wifi_tick(NicDev* nic, abi::IoRing& /*ring*/, uint32_t now_ms) {
    OrinocoDev* d = self(nic);
    hermes_service_events(d);
    if (d->state == WifiState::kConnected && (now_ms - d->last_poll_ms) >= 2000u) {
        d->last_poll_ms = now_ms;
        hermes_update_link_metrics(d);
    }
    return d->state == WifiState::kScanning ? 50u : 250u;
}

constexpr WifiOps kOrinocoWifiOps = {
    orinoco_wifi_scan,
    orinoco_wifi_bss,
    orinoco_wifi_join,
    orinoco_wifi_join_wep,
    orinoco_wifi_leave,
    orinoco_wifi_set_radio,
    orinoco_wifi_set_freq,
    orinoco_wifi_set_auto_reconnect,
    orinoco_wifi_status,
    orinoco_wifi_tick,
};

// --- Shared Hermes/Prism2 initialization ---

NicDev* init_orinoco_core(OrinocoDev* d, abi::IoRing& ring, const char* drv_name, uint32_t irq) {
    d->ring = &ring;

    // Verify register accessibility via SWSUPPORT0 magic
    hw16(d, kRegSwSupport0, kHermesMagic);
    hdelay(d);
    if (hr16(d, kRegSwSupport0) != kHermesMagic) return nullptr;

    // Mask all interrupts and issue Hermes CMD_INIT
    hw16(d, kRegIntEn, 0u);
    hw16(d, kRegEvAck, 0xFFFFu);
    if (!hermes_docmd(d, kCmdInit)) return nullptr;
    usr::sleep_ms(ring, 50u);
    hw16(d, kRegEvAck, 0xFFFFu);

    // Identify firmware variant (Agere Hermes I / Intersil Prism2 / Symbol)
    uint8_t staid_raw[8]{};
    size_t got = 0;
    if (hermes_read_ltv(d, kRidStaId, staid_raw, sizeof(staid_raw), &got) && got >= 8u) {
        uint16_t words[4];
        for (size_t i = 0; i < 4u; ++i) {
            words[i] = static_cast<uint16_t>(staid_raw[i * 2u] | (static_cast<uint16_t>(staid_raw[i * 2u + 1u]) << 8));
        }
        d->fw = identify_firmware(words);
    }

    // Read factory MAC address
    if (!hermes_read_ltv(d, kRidCnfOwnMacAddr, d->base.mac, 6u, &got) || got < 6u) {
        if (d->yenta.cis.has_mac) {
            for (size_t i = 0; i < 6u; ++i) d->base.mac[i] = d->yenta.cis.mac[i];
        } else {
            return nullptr;
        }
    }

    if (!hermes_alloc_tx(d)) return nullptr;

    d->base.name = drv_name;
    d->base.mtu = 1500u;
    d->base.wifi = &kOrinocoWifiOps;
    d->base.irq_id = irq;
    d->base.rx_ring_size = kRxRingSize;
    d->base.tx_frame = orinoco_tx_frame;
    d->base.rx_has_pending = orinoco_rx_has_pending;
    d->base.rx_pop = orinoco_rx_pop;
    d->base.rx_repost = orinoco_rx_repost;
    d->base.ack_irq = orinoco_ack_irq;
    d->base.link_up = orinoco_link_up;
    d->base.stop = orinoco_stop;

    hw16(d, kRegIntEn, kEvDefaultMask);

    const char* fw_name = (d->fw.type == FirmwareType::kAgere) ? "Agere/Hermes"
                        : (d->fw.type == FirmwareType::kIntersil) ? "Intersil/Prism2" : "Symbol";
    usr::KlogLine(ring).s(drv_name).s(": ").s(fw_name)
        .s(" fw=").u(d->fw.major).s(".").u(d->fw.minor)
        .s(" mac=").x(d->base.mac[0], 2).s(":").x(d->base.mac[1], 2).s(":").x(d->base.mac[2], 2)
        .s(":").x(d->base.mac[3], 2).s(":").x(d->base.mac[4], 2).s(":").x(d->base.mac[5], 2)
        .s(" irq=").u(irq);
    return &d->base;
}

[[maybe_unused]] bool is_orinoco_cis(const pcmcia::CisInfo& cis) {
    if (cis.has_manfid) {
        switch (cis.manf_id) {
        case 0x0156u: // Lucent / Agere / Orinoco / Apple / Intersil reference
        case 0x0274u: // Intersil Prism2
        case 0x000Bu: // Intersil / Netgear MA401 / Linksys WPC11
        case 0x026Cu: // Symbol Spectrum24
        case 0x0138u: // Compaq WL100/WL200
        case 0x028Au: // D-Link DWL-650 / Prism2
        case 0x01EBu: // Nortel / Avaya
        case 0x0250u: // Samsung / MagicLAN
            return true;
        default: break;
        }
    }
    return pcmcia::cis_contains_str(cis, "WaveLAN") ||
           pcmcia::cis_contains_str(cis, "ORiNOCO") ||
           pcmcia::cis_contains_str(cis, "Orinoco") ||
           pcmcia::cis_contains_str(cis, "Prism") ||
           pcmcia::cis_contains_str(cis, "AirPort") ||
           pcmcia::cis_contains_str(cis, "Lucent");
}

} // namespace

// 1. Native PCI Intersil Prism 2.5 / Orinoco (1260:3873, 1260:3872)
NicDev* probe_orinoco_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 0);
    if (!mmio) return nullptr;
    usr::init_heap(&ring);
    auto* d = usr::make<OrinocoDev>();
    if (!d) return nullptr;
    d->bus_kind = BusKind::kMmio;
    d->mmio = mmio;
    d->reg_shift = 0u;
    if (NicDev* nic = init_orinoco_core(d, ring, "orinoco-pci", pinfo.irq)) return nic;
    usr::destroy(d);
    return nullptr;
}

// 2. Apple AirPort (Hermes I) on KeyLargo / Pangea / Intrepid MacIO (106b:0022/0025/003e)
NicDev* probe_airport_macio(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    const uintptr_t macio = abi::pci_bar_va(pinfo, 0);
    if (!macio || pinfo.bar[0].map_size < kMacioAirportOff + 0x1000u) return nullptr;
    usr::init_heap(&ring);
    auto* d = usr::make<OrinocoDev>();
    if (!d) return nullptr;
    d->bus_kind = BusKind::kMmio;
    d->mmio = macio + kMacioAirportOff;
    d->reg_shift = 1u; // Apple AirPort uses 32-bit register spacing (offset << 1)
    d->is_airport = true;

    // Probe first in case Open Firmware already powered on the AirPort slot;
    // if not responding, run the KeyLargo AirPort power-on & GPIO reset sequence.
    hw16(d, kRegSwSupport0, kHermesMagic);
    hdelay(d);
    if (hr16(d, kRegSwSupport0) != kHermesMagic) {
        auto w8 = [&](uintptr_t off, uint8_t v) {
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            *reinterpret_cast<volatile uint8_t*>(macio + off) = v;
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
        };
        auto w32 = [&](uintptr_t off, uint32_t v) {
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            *reinterpret_cast<volatile uint32_t*>(macio + off) = abi::cpu_to_le32(v);
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
        };
        auto r32 = [&](uintptr_t off) {
            return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(macio + off));
        };
        // KeyLargo AirPort card power-on (mirrors Linux airport.c / keylargo_set_airport_power)
        w8(kKlGpioAirport0, 0x05u);
        usr::sleep_ms(ring, 10u);
        w8(kKlGpioAirport1, 0x05u);
        usr::sleep_ms(ring, 10u);
        w8(kKlGpioAirport2, 0x05u);
        usr::sleep_ms(ring, 10u);
        w8(kKlGpioAirport3, 0x04u);
        usr::sleep_ms(ring, 10u);
        w32(kKlFcr2, r32(kKlFcr2) | 0x00000001u); // KL2_CARD_SEL_16
        usr::sleep_ms(ring, 20u);
        w8(kKlGpioAirport4, 0x04u); // assert reset
        usr::sleep_ms(ring, 20u);
        w8(kKlGpioAirport4, 0x05u); // release reset
        usr::sleep_ms(ring, 100u);
    }

    if (NicDev* nic = init_orinoco_core(d, ring, "airport", pinfo.irq)) return nic;
    usr::destroy(d);
    return nullptr;
}

// 3. 16-bit PCMCIA Orinoco / Prism 2 card behind a Yenta PCI-to-CardBus bridge (cls=06:07)
NicDev* probe_orinoco_pcmcia(abi::IoRing& ring, const abi::PciDevInfo& bridge) {
#if defined(__x86_64__) || defined(__i386__)
    const uintptr_t cb_mmio = abi::pci_bar_va(bridge, 0);
    if (!cb_mmio || bridge.bar[0].map_size < 0x1000u) return nullptr;

    pcmcia::YentaSocket sock{};
    sock.mmio = cb_mmio;
    sock.irq = bridge.irq;
    if (!sock.card_present_16bit()) return nullptr;
    if (!sock.power_on_and_reset(ring)) return nullptr;

    // Allocate a 4 KiB DMA-backed host window for ExCA Attribute Memory (CIS + COR)
    usr::init_heap(&ring);
    auto* d = usr::make<OrinocoDev>();
    if (!d) {
        sock.power_off();
        return nullptr;
    }

    uint64_t attr_pa = 0;
    const uintptr_t attr_va = nic_dma_alloc(&d->base, ring, 4096u, &attr_pa, kDma32);
    if (!attr_va) {
        sock.power_off();
        usr::destroy(d);
        return nullptr;
    }

    // Map Attribute Memory offset 0 to read CIS tuples (even bytes of Attribute Memory)
    sock.map_attr_window(static_cast<uint32_t>(attr_pa), 0u, true);
    uint8_t cis_bytes[256]{};
    const auto* attr = reinterpret_cast<const volatile uint8_t*>(attr_va);
    for (size_t i = 0; i < sizeof(cis_bytes); ++i) cis_bytes[i] = attr[i * 2u];

    const bool parsed = pcmcia::parse_cis(cis_bytes, sizeof(cis_bytes), &sock.cis);
    if (!parsed || !is_orinoco_cis(sock.cis)) {
        sock.map_attr_window(0u, 0u, false);
        sock.power_off();
        nic_free(&d->base);
        return nullptr;
    }

    // Activate 16-bit I/O mode by writing COR (config_index | COR_LEVEL_REQ) in Attribute Memory
    if (sock.cis.has_config && sock.cis.config_base < 0x1000u) {
        const uint8_t cor = static_cast<uint8_t>((sock.cis.config_index & pcmcia::kCorIndexMask) | pcmcia::kCorLevelReq);
        *reinterpret_cast<volatile uint8_t*>(attr_va + sock.cis.config_base) = cor;
        usr::sleep_ms(ring, 20u);
    }
    sock.map_attr_window(0u, 0u, false);

    // Open ExCA I/O Window 0 (use CIS fixed base if specified, else standard 0x0100 + slot*0x40)
    const uint16_t io_base = sock.cis.io_base ? sock.cis.io_base
                                              : static_cast<uint16_t>(0x0100u + (bridge.func & 3u) * 0x40u);
    const uint16_t io_len  = sock.cis.io_len >= 0x40u ? sock.cis.io_len : 0x40u;
    sock.enable_io_window(io_base, io_len, sock.cis.io_16bit);

    d->bus_kind = BusKind::kPio;
    d->io_base = io_base;
    d->reg_shift = 0u;
    d->yenta = sock;

    if (NicDev* nic = init_orinoco_core(d, ring, "orinoco-pcmcia", bridge.irq)) return nic;
    sock.power_off();
    nic_free(&d->base);
    return nullptr;
#else
    (void)ring;
    (void)bridge;
    return nullptr;
#endif
}

} // namespace net
