// Unified Intel Wi-Fi PCI chip table and IEEE 802.11 frequency helpers
// Covers ipw2100/2200, iwlegacy (3945/4965), iwlwifi DVM (1000-6000),
// iwlwifi MVM (7000/8000/9000, AX200/AX201, AX210/AX211), and iwlwifi MLD (BE200/BE201/BE211).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-wifi/common.h"

namespace net::iwl {

// =========================================================================
// IEEE 802.11 Channel / Frequency Tables (2.4 GHz, 5 GHz, 6 GHz)
// =========================================================================
const uint16_t kFreqs2Ghz[13] = {
    2412u, 2417u, 2422u, 2427u, 2432u, 2437u, 2442u,
    2447u, 2452u, 2457u, 2462u, 2467u, 2472u,
};

const uint16_t kFreqsDual[37] = {
    // 2.4 GHz: ch 1..13 (13 channels)
    2412u, 2417u, 2422u, 2427u, 2432u, 2437u, 2442u,
    2447u, 2452u, 2457u, 2462u, 2467u, 2472u,
    // 5 GHz UNII-1: ch 36, 40, 44, 48 (4 channels)
    5180u, 5200u, 5220u, 5240u,
    // 5 GHz UNII-2A: ch 52, 56, 60, 64 (4 channels)
    5260u, 5280u, 5300u, 5320u,
    // 5 GHz UNII-2C: ch 100..140 (11 channels)
    5500u, 5520u, 5540u, 5560u, 5580u, 5600u, 5620u,
    5640u, 5660u, 5680u, 5700u,
    // 5 GHz UNII-3: ch 149, 153, 157, 161, 165 (5 channels)
    5745u, 5765u, 5785u, 5805u, 5825u,
};

const uint16_t kFreqsTri[61] = {
    // 2.4 GHz: ch 1..13 (13 channels)
    2412u, 2417u, 2422u, 2427u, 2432u, 2437u, 2442u,
    2447u, 2452u, 2457u, 2462u, 2467u, 2472u,
    // 5 GHz UNII-1/2A/2C/3 (24 channels)
    5180u, 5200u, 5220u, 5240u,
    5260u, 5280u, 5300u, 5320u,
    5500u, 5520u, 5540u, 5560u, 5580u, 5600u, 5620u,
    5640u, 5660u, 5680u, 5700u,
    5745u, 5765u, 5785u, 5805u, 5825u,
    // 6 GHz UNII-5/6/7/8: all 15 PSC channels + 9 primary 20 MHz channels (24 channels, ch 1..229)
    5955u, 5975u, 5995u, 6015u, 6055u, 6095u, 6135u, 6175u,
    6215u, 6255u, 6295u, 6335u, 6375u, 6415u, 6455u, 6535u,
    6615u, 6695u, 6775u, 6855u, 6935u, 7015u, 7055u, 7095u,
};

uint8_t freq_to_channel(uint16_t freq_mhz) {
    // 2.4 GHz (ch 1..14)
    if (freq_mhz == 2484u) return 14u;
    if (freq_mhz >= 2412u && freq_mhz <= 2472u && ((freq_mhz - 2407u) % 5u) == 0u) {
        return static_cast<uint8_t>((freq_mhz - 2407u) / 5u);
    }
    // 5 GHz (ch 36..177, UNII-1..4; also allows 4.9/5 GHz down to 5005 MHz)
    if (freq_mhz >= 5005u && freq_mhz <= 5895u && ((freq_mhz - 5000u) % 5u) == 0u) {
        return static_cast<uint8_t>((freq_mhz - 5000u) / 5u);
    }
    // 6 GHz (ch 2 at 5935 MHz, ch 1..233 at 5950 + ch * 5)
    if (freq_mhz == 5935u) return 2u;
    if (freq_mhz >= 5955u && freq_mhz <= 7115u && ((freq_mhz - 5950u) % 5u) == 0u) {
        return static_cast<uint8_t>((freq_mhz - 5950u) / 5u);
    }
    return 0u;
}

uint16_t channel_to_freq(uint8_t ch, uint8_t band) {
    if (band == 0u) {
        // 2.4 GHz
        if (ch == 14u) return 2484u;
        if (ch >= 1u && ch <= 13u) return static_cast<uint16_t>(2407u + static_cast<uint16_t>(ch) * 5u);
        return 0u;
    }
    if (band == 1u) {
        // 5 GHz
        if (ch >= 1u && ch <= 196u) return static_cast<uint16_t>(5000u + static_cast<uint16_t>(ch) * 5u);
        return 0u;
    }
    if (band == 2u) {
        // 6 GHz
        if (ch == 2u) return 5935u;
        if (ch >= 1u && ch <= 233u) return static_cast<uint16_t>(5950u + static_cast<uint16_t>(ch) * 5u);
        return 0u;
    }
    return 0u;
}

// =========================================================================
// Unified Intel Wi-Fi PCI Device Table (Vendor 0x8086)
// Verified against Linux ipw2100.c, ipw2200.c, iwlegacy/{3945,4965},
// and iwlwifi/pcie/drv.c + iwlwifi/cfg/*.c.
// =========================================================================
namespace {

constexpr uint16_t kVendorIntel = 0x8086u;

constexpr ChipInfo make_chip(uint16_t dev_id, const char* name, Family fam, TransGen trans,
                             const char* fw_pre, uint8_t api_min, uint8_t api_max,
                             const char* pnvm_pre, uint8_t has_5g, uint8_t has_6g,
                             uint8_t cnvi, uint8_t tfh, bool mvm_aggregation = false) {
    return ChipInfo{
        dev_id, name, fam, trans, fw_pre, api_min, api_max, pnvm_pre,
        has_5g, has_6g, cnvi, tfh, mvm_aggregation, 0u,
    };
}

constexpr ChipInfo kChips[] = {
    // ---------------------------------------------------------------------
    // 1. ipw2100 / ipw2200 (PRO/Wireless 2100, 2200BG, 2225BG, 2915ABG)
    // ---------------------------------------------------------------------
    make_chip(0x1043u, "Intel PRO/Wireless 2100",    Family::kIpw2100, TransGen::kIpw, "ipw2100-1.3.fw", 0u, 0u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x4220u, "Intel PRO/Wireless 2200BG",  Family::kIpw2200, TransGen::kIpw, "ipw2200-bss.fw", 0u, 0u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x4221u, "Intel PRO/Wireless 2225BG",  Family::kIpw2200, TransGen::kIpw, "ipw2200-bss.fw", 0u, 0u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x4223u, "Intel PRO/Wireless 2915ABG", Family::kIpw2200, TransGen::kIpw, "ipw2200-bss.fw", 0u, 0u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x4224u, "Intel PRO/Wireless 2915ABG", Family::kIpw2200, TransGen::kIpw, "ipw2200-bss.fw", 0u, 0u, nullptr, 1u, 0u, 0u, 0u),

    // ---------------------------------------------------------------------
    // 2. iwlegacy (3945ABG / 4965AGN, Gen 1 FH)
    // ---------------------------------------------------------------------
    make_chip(0x4222u, "Intel PRO/Wireless 3945ABG",       Family::kIwl3945, TransGen::kGen1, "iwlwifi-3945-", 1u, 2u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x4227u, "Intel PRO/Wireless 3945ABG",       Family::kIwl3945, TransGen::kGen1, "iwlwifi-3945-", 1u, 2u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x4229u, "Intel Wireless WiFi Link 4965AGN", Family::kIwl4965, TransGen::kGen1, "iwlwifi-4965-", 1u, 2u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x4230u, "Intel Wireless WiFi Link 4965AGN", Family::kIwl4965, TransGen::kGen1, "iwlwifi-4965-", 1u, 2u, nullptr, 1u, 0u, 0u, 0u),

    // ---------------------------------------------------------------------
    // 3. iwlwifi DVM (5000 / 1000 / 2000 / 6000 series, Gen 1 FH)
    // ---------------------------------------------------------------------
    // 5100 / 5300 / 5350 / 5150
    make_chip(0x4232u, "Intel WiFi Link 5100 AGN",            Family::kDvm, TransGen::kGen1, "iwlwifi-5000-",    1u, 5u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x4237u, "Intel WiFi Link 5100 AGN",            Family::kDvm, TransGen::kGen1, "iwlwifi-5000-",    1u, 5u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x4235u, "Intel Ultimate N WiFi Link 5300 AGN", Family::kDvm, TransGen::kGen1, "iwlwifi-5000-",    1u, 5u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x4236u, "Intel Ultimate N WiFi Link 5300 AGN", Family::kDvm, TransGen::kGen1, "iwlwifi-5000-",    1u, 5u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x423Au, "Intel WiMAX/WiFi Link 5350 AGN",      Family::kDvm, TransGen::kGen1, "iwlwifi-5000-",    1u, 5u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x423Bu, "Intel WiMAX/WiFi Link 5350 AGN",      Family::kDvm, TransGen::kGen1, "iwlwifi-5000-",    1u, 5u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x423Cu, "Intel WiMAX/WiFi Link 5150 AGN",      Family::kDvm, TransGen::kGen1, "iwlwifi-5150-",    1u, 2u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x423Du, "Intel WiMAX/WiFi Link 5150 AGN",      Family::kDvm, TransGen::kGen1, "iwlwifi-5150-",    1u, 2u, nullptr, 1u, 0u, 0u, 0u),

    // 1000 / 100 / 105 / 130 / 135 / 2000 / 2030
    make_chip(0x0083u, "Intel Centrino Wireless-N 1000",      Family::kDvm, TransGen::kGen1, "iwlwifi-1000-",    1u, 5u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0084u, "Intel Centrino Wireless-N 1000",      Family::kDvm, TransGen::kGen1, "iwlwifi-1000-",    1u, 5u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x08AEu, "Intel Centrino Wireless-N 100",       Family::kDvm, TransGen::kGen1, "iwlwifi-100-",     5u, 5u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x08AFu, "Intel Centrino Wireless-N 100",       Family::kDvm, TransGen::kGen1, "iwlwifi-100-",     5u, 5u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0894u, "Intel Centrino Wireless-N 105",       Family::kDvm, TransGen::kGen1, "iwlwifi-105-",     5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0895u, "Intel Centrino Wireless-N 105",       Family::kDvm, TransGen::kGen1, "iwlwifi-105-",     5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0896u, "Intel Centrino Wireless-N 130",       Family::kDvm, TransGen::kGen1, "iwlwifi-6000g2b-", 5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0897u, "Intel Centrino Wireless-N 130",       Family::kDvm, TransGen::kGen1, "iwlwifi-6000g2b-", 5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0892u, "Intel Centrino Wireless-N 135",       Family::kDvm, TransGen::kGen1, "iwlwifi-135-",     5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0893u, "Intel Centrino Wireless-N 135",       Family::kDvm, TransGen::kGen1, "iwlwifi-135-",     5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0890u, "Intel Centrino Wireless-N 2200",      Family::kDvm, TransGen::kGen1, "iwlwifi-2000-",    5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0891u, "Intel Centrino Wireless-N 2200",      Family::kDvm, TransGen::kGen1, "iwlwifi-2000-",    5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0887u, "Intel Centrino Wireless-N 2230",      Family::kDvm, TransGen::kGen1, "iwlwifi-2030-",    5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0888u, "Intel Centrino Wireless-N 2230",      Family::kDvm, TransGen::kGen1, "iwlwifi-2030-",    5u, 6u, nullptr, 0u, 0u, 0u, 0u),

    // 6000 / 6200 / 6300 / 6205 / 1030 / 6230 / 6235 / 6250 / 6150
    make_chip(0x422Bu, "Intel Centrino Ultimate-N 6300",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000-",    4u, 6u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x422Cu, "Intel Centrino Advanced-N 6200",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000-",    4u, 6u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x4238u, "Intel Centrino Ultimate-N 6300",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000-",    4u, 6u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x4239u, "Intel Centrino Advanced-N 6200",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000-",    4u, 6u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x0082u, "Intel Centrino Advanced-N 6205",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000g2a-", 5u, 6u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x0085u, "Intel Centrino Advanced-N 6205",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000g2a-", 5u, 6u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x008Au, "Intel Centrino Wireless-N 1030",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000g2b-", 5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x008Bu, "Intel Centrino Wireless-N 1030",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000g2b-", 5u, 6u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0090u, "Intel Centrino Advanced-N 6230",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000g2b-", 5u, 6u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x0091u, "Intel Centrino Advanced-N 6230",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000g2b-", 5u, 6u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x088Eu, "Intel Centrino Advanced-N 6235",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000g2b-", 5u, 6u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x088Fu, "Intel Centrino Advanced-N 6235",      Family::kDvm, TransGen::kGen1, "iwlwifi-6000g2b-", 5u, 6u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x0087u, "Intel Centrino Advanced-N 6250",      Family::kDvm, TransGen::kGen1, "iwlwifi-6050-",    4u, 5u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x0089u, "Intel Centrino Advanced-N 6250",      Family::kDvm, TransGen::kGen1, "iwlwifi-6050-",    4u, 5u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x0885u, "Intel Centrino Wireless-N 6150",      Family::kDvm, TransGen::kGen1, "iwlwifi-6050-",    4u, 5u, nullptr, 0u, 0u, 0u, 0u),
    make_chip(0x0886u, "Intel Centrino Wireless-N 6150",      Family::kDvm, TransGen::kGen1, "iwlwifi-6050-",    4u, 5u, nullptr, 0u, 0u, 0u, 0u),

    // ---------------------------------------------------------------------
    // 4a. iwlwifi MVM Gen 1 FH (7000 / 8000 / 9000 series)
    // ---------------------------------------------------------------------
    make_chip(0x08B1u, "Intel Dual Band Wireless-AC 7260",    Family::kMvm, TransGen::kGen1, "iwlwifi-7260-",            14u, 17u, nullptr, 1u, 0u, 0u, 0u, true),
    make_chip(0x08B2u, "Intel Dual Band Wireless-AC 7260",    Family::kMvm, TransGen::kGen1, "iwlwifi-7260-",            14u, 17u, nullptr, 1u, 0u, 0u, 0u, true),
    make_chip(0x08B3u, "Intel Dual Band Wireless-AC 3160",    Family::kMvm, TransGen::kGen1, "iwlwifi-3160-",            14u, 17u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x08B4u, "Intel Dual Band Wireless-AC 3160",    Family::kMvm, TransGen::kGen1, "iwlwifi-3160-",            14u, 17u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x095Au, "Intel Dual Band Wireless-AC 7265",    Family::kMvm, TransGen::kGen1, "iwlwifi-7265D-",           22u, 29u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x095Bu, "Intel Dual Band Wireless-AC 7265",    Family::kMvm, TransGen::kGen1, "iwlwifi-7265D-",           22u, 29u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x3165u, "Intel Dual Band Wireless-AC 3165",    Family::kMvm, TransGen::kGen1, "iwlwifi-7265D-",           22u, 29u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x3166u, "Intel Dual Band Wireless-AC 3165",    Family::kMvm, TransGen::kGen1, "iwlwifi-7265D-",           22u, 29u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x24FBu, "Intel Dual Band Wireless-AC 3168",    Family::kMvm, TransGen::kGen1, "iwlwifi-3168-",            22u, 29u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x24F3u, "Intel Dual Band Wireless-AC 8260",    Family::kMvm, TransGen::kGen1, "iwlwifi-8000C-",           22u, 36u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x24F4u, "Intel Dual Band Wireless-AC 8260",    Family::kMvm, TransGen::kGen1, "iwlwifi-8000C-",           22u, 36u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x24F5u, "Intel Dual Band Wireless-AC 4165",    Family::kMvm, TransGen::kGen1, "iwlwifi-8000C-",           22u, 36u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x24F6u, "Intel Dual Band Wireless-AC 4165",    Family::kMvm, TransGen::kGen1, "iwlwifi-8000C-",           22u, 36u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x24FDu, "Intel Dual Band Wireless-AC 8265",    Family::kMvm, TransGen::kGen1, "iwlwifi-8265-",            22u, 36u, nullptr, 1u, 0u, 0u, 0u, true),
    make_chip(0x2526u, "Intel Wireless-AC 9260",              Family::kMvm, TransGen::kGen1, "iwlwifi-9260-th-b0-jf-b0-", 30u, 46u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x271Bu, "Intel Wireless-AC 9260",              Family::kMvm, TransGen::kGen1, "iwlwifi-9260-th-b0-jf-b0-", 30u, 46u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x271Cu, "Intel Wireless-AC 9260",              Family::kMvm, TransGen::kGen1, "iwlwifi-9260-th-b0-jf-b0-", 30u, 46u, nullptr, 1u, 0u, 0u, 0u),
    make_chip(0x9DF0u, "Intel Wireless-AC 9560 (CNL-LP)",     Family::kMvm, TransGen::kGen1, "iwlwifi-9000-pu-b0-jf-b0-", 30u, 46u, nullptr, 1u, 0u, 1u, 0u),
    make_chip(0xA370u, "Intel Wireless-AC 9560 (CNL-H)",      Family::kMvm, TransGen::kGen1, "iwlwifi-9000-pu-b0-jf-b0-", 30u, 46u, nullptr, 1u, 0u, 1u, 0u),
    make_chip(0x31DCu, "Intel Wireless-AC 9560 (GLK)",        Family::kMvm, TransGen::kGen1, "iwlwifi-9000-pu-b0-jf-b0-", 30u, 46u, nullptr, 1u, 0u, 1u, 0u),
    make_chip(0x30DCu, "Intel Wireless-AC 9560 (GLK-LL)",     Family::kMvm, TransGen::kGen1, "iwlwifi-9000-pu-b0-jf-b0-", 30u, 46u, nullptr, 1u, 0u, 1u, 0u),

    // ---------------------------------------------------------------------
    // 4b. iwlwifi MVM Gen 2 (22000 / AX200 / Qu / QuZ, TFH + Context Info v1)
    // ---------------------------------------------------------------------
    make_chip(0x2723u, "Intel Wi-Fi 6 AX200",                 Family::kMvm, TransGen::kGen2, "iwlwifi-cc-a0-",         59u, 77u, nullptr, 1u, 0u, 0u, 1u, true),
    make_chip(0x02F0u, "Intel Wi-Fi 6 AX201 (CML-LP)",        Family::kMvm, TransGen::kGen2, "iwlwifi-QuZ-a0-hr-b0-",  59u, 77u, nullptr, 1u, 0u, 1u, 1u),
    make_chip(0x06F0u, "Intel Wi-Fi 6 AX201 (CML-H)",         Family::kMvm, TransGen::kGen2, "iwlwifi-QuZ-a0-hr-b0-",  59u, 77u, nullptr, 1u, 0u, 1u, 1u),
    make_chip(0x34F0u, "Intel Wi-Fi 6 AX201 (ICL-LP)",        Family::kMvm, TransGen::kGen2, "iwlwifi-Qu-c0-hr-b0-",   59u, 77u, nullptr, 1u, 0u, 1u, 1u),
    make_chip(0x3DF0u, "Intel Wi-Fi 6 AX201 (ICL-N)",         Family::kMvm, TransGen::kGen2, "iwlwifi-Qu-c0-hr-b0-",   59u, 77u, nullptr, 1u, 0u, 1u, 1u),
    make_chip(0x4DF0u, "Intel Wi-Fi 6 AX201 (JSL)",           Family::kMvm, TransGen::kGen2, "iwlwifi-Qu-c0-hr-b0-",   59u, 77u, nullptr, 1u, 0u, 1u, 1u),
    make_chip(0x43F0u, "Intel Wi-Fi 6 AX201 (TGL-H)",         Family::kMvm, TransGen::kGen2, "iwlwifi-QuZ-a0-hr-b0-",  59u, 77u, nullptr, 1u, 0u, 1u, 1u),
    make_chip(0xA0F0u, "Intel Wi-Fi 6 AX201 (TGL-LP)",        Family::kMvm, TransGen::kGen2, "iwlwifi-QuZ-a0-hr-b0-",  59u, 77u, nullptr, 1u, 0u, 1u, 1u),

    // ---------------------------------------------------------------------
    // 4c. iwlwifi MVM Gen 3 (AX210 / Ty / So / Ma, Context Info v2 + PNVM + 6 GHz)
    // ---------------------------------------------------------------------
    make_chip(0x2725u, "Intel Wi-Fi 6E AX210",                Family::kMvm, TransGen::kGen3, "iwlwifi-ty-a0-gf-a0-",   59u, 89u, "iwlwifi-ty-a0-gf-a0", 1u, 1u, 0u, 1u),
    make_chip(0x51F0u, "Intel Wi-Fi 6E AX211 (ADL-P)",        Family::kMvm, TransGen::kGen3, "iwlwifi-so-a0-gf-a0-",   66u, 89u, "iwlwifi-so-a0-gf-a0", 1u, 1u, 1u, 1u),
    make_chip(0x51F1u, "Intel Wi-Fi 6E AX211 (RPL-P)",        Family::kMvm, TransGen::kGen3, "iwlwifi-so-a0-gf-a0-",   66u, 89u, "iwlwifi-so-a0-gf-a0", 1u, 1u, 1u, 1u),
    make_chip(0x54F0u, "Intel Wi-Fi 6E AX211 (ADL-N)",        Family::kMvm, TransGen::kGen3, "iwlwifi-so-a0-gf-a0-",   66u, 89u, "iwlwifi-so-a0-gf-a0", 1u, 1u, 1u, 1u),
    make_chip(0x7AF0u, "Intel Wi-Fi 6E AX211 (ADL-S)",        Family::kMvm, TransGen::kGen3, "iwlwifi-so-a0-gf-a0-",   66u, 89u, "iwlwifi-so-a0-gf-a0", 1u, 1u, 1u, 1u),
    make_chip(0x7A70u, "Intel Wi-Fi 6E AX211 (RPL-S)",        Family::kMvm, TransGen::kGen3, "iwlwifi-so-a0-gf-a0-",   66u, 89u, "iwlwifi-so-a0-gf-a0", 1u, 1u, 1u, 1u),
    make_chip(0x7F70u, "Intel Wi-Fi 6E AX211 (MTL-S)",        Family::kMvm, TransGen::kGen3, "iwlwifi-so-a0-gf-a0-",   66u, 89u, "iwlwifi-so-a0-gf-a0", 1u, 1u, 1u, 1u),
    make_chip(0x2729u, "Intel Wi-Fi 6E AX211 (Ma)",           Family::kMvm, TransGen::kGen3, "iwlwifi-ma-b0-gf-a0-",   77u, 89u, "iwlwifi-ma-b0-gf-a0", 1u, 1u, 1u, 1u),
    make_chip(0x7E40u, "Intel Wi-Fi 6E AX211 (MTL-P)",        Family::kMvm, TransGen::kGen3, "iwlwifi-ma-b0-gf-a0-",   77u, 89u, "iwlwifi-ma-b0-gf-a0", 1u, 1u, 1u, 1u),

    // ---------------------------------------------------------------------
    // 5. iwlwifi MLD Gen 4 (BE200 / Gl / Bz / Sc Wi-Fi 7, Context Info v2 + PNVM + 6 GHz)
    // ---------------------------------------------------------------------
    make_chip(0x272Bu, "Intel Wi-Fi 7 BE200",                 Family::kMld, TransGen::kGen4, "iwlwifi-gl-c0-fm-c0-",   83u, 109u, "iwlwifi-gl-c0-fm-c0",  1u, 1u, 0u, 1u),
    make_chip(0xA840u, "Intel Wi-Fi 7 BE201 (LNL)",           Family::kMld, TransGen::kGen4, "iwlwifi-bz-b0-fm-c0-",   83u, 109u, "iwlwifi-bz-b0-fm-c0",  1u, 1u, 1u, 1u),
    make_chip(0x7740u, "Intel Wi-Fi 7 BE201 (ARL)",           Family::kMld, TransGen::kGen4, "iwlwifi-bz-b0-fm-c0-",   83u, 109u, "iwlwifi-bz-b0-fm-c0",  1u, 1u, 1u, 1u),
    make_chip(0x4D40u, "Intel Wi-Fi 7 BE201 (Bz)",            Family::kMld, TransGen::kGen4, "iwlwifi-bz-b0-fm-c0-",   83u, 109u, "iwlwifi-bz-b0-fm-c0",  1u, 1u, 1u, 1u),
    make_chip(0xE440u, "Intel Wi-Fi 7 BE211 (PTL-P)",         Family::kMld, TransGen::kGen4, "iwlwifi-sc-a0-fm-c0-",   89u, 109u, "iwlwifi-sc-a0-fm-c0",  1u, 1u, 1u, 1u),
    make_chip(0xE340u, "Intel Wi-Fi 7 BE211 (PTL-H)",         Family::kMld, TransGen::kGen4, "iwlwifi-sc-a0-fm-c0-",   89u, 109u, "iwlwifi-sc-a0-fm-c0",  1u, 1u, 1u, 1u),
    make_chip(0xD340u, "Intel Wi-Fi 7 BE211 (Sc)",            Family::kMld, TransGen::kGen4, "iwlwifi-sc-a0-fm-c0-",   89u, 109u, "iwlwifi-sc-a0-fm-c0",  1u, 1u, 1u, 1u),
    make_chip(0x6E70u, "Intel Wi-Fi 7 BE211 (Sc-S)",          Family::kMld, TransGen::kGen4, "iwlwifi-sc-a0-fm-c0-",   89u, 109u, "iwlwifi-sc-a0-fm-c0",  1u, 1u, 1u, 1u),
    make_chip(0xD240u, "Intel Wi-Fi 7 BE211 (Sc2)",           Family::kMld, TransGen::kGen4, "iwlwifi-sc2-a0-fm-c0-",  89u, 109u, "iwlwifi-sc2-a0-fm-c0", 1u, 1u, 1u, 1u),
    make_chip(0x9327u, "Intel Wi-Fi 7 BE211 (Sc2)",           Family::kMld, TransGen::kGen4, "iwlwifi-sc2-a0-fm-c0-",  89u, 109u, "iwlwifi-sc2-a0-fm-c0", 1u, 1u, 1u, 1u),
};

constexpr bool chips_have_unique_ids() {
    constexpr size_t n = sizeof(kChips) / sizeof(kChips[0]);
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            if (kChips[i].device_id == kChips[j].device_id) return false;
        }
    }
    return true;
}

static_assert(chips_have_unique_ids(), "Duplicate PCI device_id in kChips[]");

} // namespace

const ChipInfo* find_chip(uint16_t vendor_id, uint16_t device_id) {
    if (vendor_id != kVendorIntel) return nullptr;
    for (const auto& c : kChips) {
        if (c.device_id == device_id) return &c;
    }
    return nullptr;
}

bool claims_pci(uint16_t vendor_id, uint16_t device_id) {
    return find_chip(vendor_id, device_id) != nullptr;
}

// =========================================================================
// CNVi / Silicon-Step Firmware & PNVM Filename Resolution
// Matches Linux 7.4 iwl-csr.h, iwl-config.h, pcie/trans.c, and iwl-drv.c.
// =========================================================================
namespace {

// CSR_HW_REV bitfields (Linux iwl-csr.h + pcie/trans.c)
// Bits 15:4 = MAC type; bits 3:0 = silicon step on 8000+ (9000 / Gen 2..4).
constexpr uint32_t kCsrHwRevTypeMask   = 0x000FFF0u;
constexpr uint32_t kCsrHwRevTypeShift  = 4u;
constexpr uint32_t kCsrHwRevStepMask   = 0x000000Fu;

// CSR_HW_RF_ID bitfields (Linux iwl-csr.h)
// Bits 23:12 = RF type; bits 11:8 = RF step; bit 28 = CDB (4-stream / dual-band).
constexpr uint32_t kCsrHwRfIdTypeMask  = 0x0FFF000u;
constexpr uint32_t kCsrHwRfIdTypeShift = 12u;
constexpr uint32_t kCsrHwRfIdStepMask  = 0x0000F00u;
constexpr uint32_t kCsrHwRfIdStepShift = 8u;
constexpr uint32_t kCsrHwRfIdIsCdbBit  = 1u << 28;

// Silicon step enum values (Linux iwl-csr.h)
constexpr uint32_t kSiliconAStep       = 0x0u;
constexpr uint32_t kSiliconTcStep      = 0xEu;
constexpr uint32_t kSiliconZStep       = 0xFu;

// MAC types: CSR_HW_REV_TYPE(hw_rev) (Linux iwl-config.h IWL_CFG_MAC_TYPE_*)
constexpr uint32_t kMacTypePu          = 0x31u; // 9000 / 9560 CNVi
constexpr uint32_t kMacTypeTh          = 0x32u; // 9260 discrete
constexpr uint32_t kMacTypeQu          = 0x33u; // Qu (ICL/JSL AX201)
constexpr uint32_t kMacTypeCc          = 0x34u; // Cc (AX200 discrete)
constexpr uint32_t kMacTypeQuz         = 0x35u; // QuZ (CML/TGL AX201)
constexpr uint32_t kMacTypeSo          = 0x37u; // So (ADL/RPL AX211)
constexpr uint32_t kMacTypeTy          = 0x42u; // Ty (AX210 discrete)
constexpr uint32_t kMacTypeSof         = 0x43u; // SoF
constexpr uint32_t kMacTypeMa          = 0x44u; // Ma (MTL AX211)
constexpr uint32_t kMacTypeBz          = 0x46u; // Bz (LNL/ARL BE201)
constexpr uint32_t kMacTypeGl          = 0x47u; // Gl (BE200 discrete)
constexpr uint32_t kMacTypeSc          = 0x48u; // Sc (PTL BE211)
constexpr uint32_t kMacTypeSc2         = 0x49u; // Sc2 (BE211)
constexpr uint32_t kMacTypeSc2f        = 0x4Au; // Sc2F (BE211)
constexpr uint32_t kMacTypeBzW         = 0x4Bu; // Bz-W
constexpr uint32_t kMacTypeBr          = 0x4Cu; // Br
constexpr uint32_t kMacTypeDr          = 0x4Du; // Dr

// RF types: CSR_HW_RFID_TYPE(hw_rf_id) (Linux iwl-config.h IWL_CFG_RF_TYPE_* & iwl-csr.h)
constexpr uint32_t kRfTypeJf2          = 0x105u; // CSR_HW_RF_ID_TYPE_JF
constexpr uint32_t kRfTypeJf1          = 0x108u; // IWL_CFG_RF_TYPE_JF1
constexpr uint32_t kRfTypeHrCdb        = 0x109u; // CSR_HW_RF_ID_TYPE_HRCDB
constexpr uint32_t kRfTypeHr2          = 0x10Au; // CSR_HW_RF_ID_TYPE_HR
constexpr uint32_t kRfTypeHr1          = 0x10Cu; // CSR_HW_RF_ID_TYPE_HR1
constexpr uint32_t kRfTypeGf           = 0x10Du; // CSR_HW_RF_ID_TYPE_GF
constexpr uint32_t kRfTypeGf4          = 0x10Eu; // CSR_HW_RF_ID_TYPE_GF4 (legacy CDB ID)
constexpr uint32_t kRfTypeFm           = 0x112u; // CSR_HW_RF_ID_TYPE_FM
constexpr uint32_t kRfTypeWh           = 0x113u; // CSR_HW_RF_ID_TYPE_WP / IWL_CFG_RF_TYPE_WH
constexpr uint32_t kRfTypePe           = 0x114u; // CSR_HW_RF_ID_TYPE_PE

constexpr char silicon_step_char(uint32_t step) {
    step &= 0xFu;
    if (step == kSiliconZStep) return 'z';
    if (step == kSiliconTcStep) return 'a';
    return static_cast<char>('a' + step);
}

bool buf_append_str(char* dst, size_t cap, size_t& pos, const char* src) {
    while (*src != '\0') {
        if (pos + 1u >= cap) return false;
        dst[pos++] = *src++;
    }
    dst[pos] = '\0';
    return true;
}

bool buf_append_ch(char* dst, size_t cap, size_t& pos, char ch) {
    if (pos + 1u >= cap) return false;
    dst[pos++] = ch;
    dst[pos] = '\0';
    return true;
}

} // namespace

bool resolve_fw_prefix(const ChipInfo& chip, uint32_t hw_rev, uint32_t hw_rf_id,
                       char* fw_prefix_out, size_t fw_max,
                       char* pnvm_prefix_out, size_t pnvm_max) {
    if (fw_prefix_out && fw_max > 0u) fw_prefix_out[0] = '\0';
    if (pnvm_prefix_out && pnvm_max > 0u) pnvm_prefix_out[0] = '\0';

    if (!fw_prefix_out || fw_max == 0u) return false;
    if (hw_rev == 0u || hw_rev == 0xFFFFFFFFu) return false;
    if (chip.trans == TransGen::kIpw || chip.family <= Family::kDvm) return false;

    const uint32_t mac_type = (hw_rev & kCsrHwRevTypeMask) >> kCsrHwRevTypeShift;
    const uint32_t mac_step_val = hw_rev & kCsrHwRevStepMask;

    // Discrete AX200 (CC) uses a fixed prefix with no RF suffix or PNVM.
    if (mac_type == kMacTypeCc) {
        size_t pos = 0u;
        if (!buf_append_str(fw_prefix_out, fw_max, pos, "iwlwifi-cc-a0-")) {
            fw_prefix_out[0] = '\0';
            return false;
        }
        return true;
    }

    const char* mac = nullptr;
    char mac_step = silicon_step_char(mac_step_val);
    bool mac_has_pnvm = false;

    switch (mac_type) {
    case kMacTypePu:
        mac = "9000-pu";
        mac_step = (mac_step_val == kSiliconAStep) ? 'a' : 'b';
        break;
    case kMacTypeTh:
        mac = "9260-th";
        mac_step = 'b';
        break;
    case kMacTypeQu:
        mac = "Qu";
        break;
    case kMacTypeQuz:
        mac = "QuZ";
        mac_step = 'a';
        break;
    case kMacTypeSo:
    case kMacTypeSof:
        mac = "so";
        mac_step = 'a';
        mac_has_pnvm = true;
        break;
    case kMacTypeTy:
        mac = "ty";
        mac_step = 'a';
        mac_has_pnvm = true;
        break;
    case kMacTypeMa:
        mac = "ma";
        mac_has_pnvm = true;
        break;
    case kMacTypeBz:
        mac = "bz";
        // Raw CSR_HW_REV step on Bz reads 0 on B0 silicon (true step is in CNVI_AUX_MISC_CHIP).
        mac_step = (mac_step_val == kSiliconAStep) ? 'b' : silicon_step_char(mac_step_val);
        mac_has_pnvm = true;
        break;
    case kMacTypeBzW:
        mac = "bz";
        mac_step = 'b';
        mac_has_pnvm = true;
        break;
    case kMacTypeGl:
        mac = "gl";
        mac_has_pnvm = true;
        break;
    case kMacTypeSc:
        mac = "sc";
        mac_has_pnvm = true;
        break;
    case kMacTypeSc2:
        mac = "sc2";
        mac_has_pnvm = true;
        break;
    case kMacTypeSc2f:
        mac = "sc2f";
        mac_has_pnvm = true;
        break;
    case kMacTypeBr:
        mac = "br";
        mac_has_pnvm = true;
        break;
    case kMacTypeDr:
        mac = "dr";
        mac_has_pnvm = true;
        break;
    default:
        return false;
    }

    if (hw_rf_id == 0u || hw_rf_id == 0xFFFFFFFFu) return false;

    const uint32_t rf_type = (hw_rf_id & kCsrHwRfIdTypeMask) >> kCsrHwRfIdTypeShift;
    const uint32_t rf_step_val = (hw_rf_id & kCsrHwRfIdStepMask) >> kCsrHwRfIdStepShift;
    bool is_cdb = (hw_rf_id & kCsrHwRfIdIsCdbBit) != 0u;

    const char* rf = nullptr;
    char rf_step = silicon_step_char(rf_step_val);
    bool rf_has_pnvm = false;

    switch (rf_type) {
    case kRfTypeJf1:
    case kRfTypeJf2:
        rf = "jf";
        rf_step = 'b';
        break;
    case kRfTypeHr1:
    case kRfTypeHr2:
    case kRfTypeHrCdb:
        rf = "hr";
        // Gen 2 Qu/QuZ distinguishes early hr-a0 vs production hr-b0; Gen 3/4 always uses hr-b0.
        if ((mac_type == kMacTypeQu || mac_type == kMacTypeQuz) && rf_step_val == kSiliconAStep) {
            rf_step = 'a';
        } else {
            rf_step = 'b';
        }
        break;
    case kRfTypeGf:
        rf = "gf";
        rf_step = 'a';
        rf_has_pnvm = true;
        break;
    case kRfTypeGf4:
        rf = "gf";
        rf_step = 'a';
        is_cdb = true;
        rf_has_pnvm = true;
        break;
    case kRfTypeFm:
        rf = "fm";
        rf_has_pnvm = true;
        break;
    case kRfTypeWh:
        rf = "wh";
        rf_has_pnvm = true;
        break;
    case kRfTypePe:
        rf = "pe";
        rf_has_pnvm = true;
        break;
    default:
        return false;
    }

    // Build base prefix: "iwlwifi-<mac>-<mac_step>0-<rf>[4]-<rf_step>0"
    char base[64];
    size_t pos = 0u;
    base[0] = '\0';
    if (!buf_append_str(base, sizeof(base), pos, "iwlwifi-") ||
        !buf_append_str(base, sizeof(base), pos, mac) ||
        !buf_append_ch(base, sizeof(base), pos, '-') ||
        !buf_append_ch(base, sizeof(base), pos, mac_step) ||
        !buf_append_str(base, sizeof(base), pos, "0-") ||
        !buf_append_str(base, sizeof(base), pos, rf) ||
        (is_cdb && !buf_append_ch(base, sizeof(base), pos, '4')) ||
        !buf_append_ch(base, sizeof(base), pos, '-') ||
        !buf_append_ch(base, sizeof(base), pos, rf_step) ||
        !buf_append_ch(base, sizeof(base), pos, '0')) {
        return false;
    }

    // fw_prefix_out gets base + "-"
    size_t fw_pos = 0u;
    if (!buf_append_str(fw_prefix_out, fw_max, fw_pos, base) ||
        !buf_append_ch(fw_prefix_out, fw_max, fw_pos, '-')) {
        fw_prefix_out[0] = '\0';
        return false;
    }

    // pnvm_prefix_out gets base (without trailing "-") when MAC & RF use PNVM
    if (pnvm_prefix_out && pnvm_max > 0u) {
        if (mac_has_pnvm && rf_has_pnvm) {
            size_t pnvm_pos = 0u;
            if (!buf_append_str(pnvm_prefix_out, pnvm_max, pnvm_pos, base)) {
                pnvm_prefix_out[0] = '\0';
            }
        } else {
            pnvm_prefix_out[0] = '\0';
        }
    }

    return true;
}

} // namespace net::iwl
