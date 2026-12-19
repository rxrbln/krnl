// Host unit tests for PCMCIA CIS parser and Orinoco / Apple AirPort Hermes protocol helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "include/pcmcia/cis.h"
#include "net/drivers/orinoco/hermes.h"

static void test_cis_lucent_orinoco() {
    // Representative Lucent/Agere WaveLAN / Orinoco Silver/Gold 16-bit PCMCIA CIS byte stream
    const uint8_t cis_bytes[] = {
        // CISTPL_VERS_1 (0x15): ver 5.0, "Lucent Technologies", "WaveLAN/IEEE", "Version 01.01"
        0x15, 0x32, 0x05, 0x00,
        'L','u','c','e','n','t',' ','T','e','c','h','n','o','l','o','g','i','e','s', 0x00,
        'W','a','v','e','L','A','N','/','I','E','E','E', 0x00,
        'V','e','r','s','i','o','n',' ','0','1','.','0','1', 0x00, 0xFF,
        // CISTPL_MANFID (0x20): manf=0x0156, card=0x0002
        0x20, 0x04, 0x56, 0x01, 0x02, 0x00,
        // CISTPL_FUNCID (0x21): Network Adapter (0x06)
        0x21, 0x02, 0x06, 0x00,
        // CISTPL_FUNCE (0x22): LAN Node ID (MAC 00:02:2d:11:22:33)
        0x22, 0x08, 0x04, 0x06, 0x00, 0x02, 0x2D, 0x11, 0x22, 0x33,
        // CISTPL_CONFIG (0x1A): rasz=1 (2-byte addr), last=0x01, config_base=0x03E0
        0x1A, 0x05, 0x01, 0x01, 0xE0, 0x03, 0x01,
        // CISTPL_CFTABLE_ENTRY (0x1B): idx=0x01|def, fs=0x08 (I/O only), io=0x46 (16-bit, 6 addr lines = 64 bytes)
        0x1B, 0x03, 0x41, 0x08, 0x46,
        // CISTPL_END
        0xFF
    };

    pcmcia::CisInfo cis{};
    assert(pcmcia::parse_cis(cis_bytes, sizeof(cis_bytes), &cis));
    assert(cis.valid);
    assert(cis.has_manfid && cis.manf_id == 0x0156u && cis.card_id == 0x0002u);
    assert(cis.has_funcid && cis.func_id == pcmcia::kFuncNetwork);
    assert(cis.has_config && cis.config_base == 0x03E0u);
    assert(cis.has_cftable && cis.config_index == 0x01u && cis.io_len == 64u && cis.io_16bit);
    assert(cis.has_mac && cis.mac[0] == 0x00u && cis.mac[2] == 0x2Du && cis.mac[5] == 0x33u);
    assert(cis.vers_count == 3u);
    assert(pcmcia::cis_contains_str(cis, "WaveLAN"));
    assert(pcmcia::cis_contains_str(cis, "Lucent"));
    assert(!pcmcia::cis_contains_str(cis, "NonExistent"));
}

static void test_snap_encap_decap() {
    // Ethernet II IPv4 frame (14-byte header + 20-byte payload)
    uint8_t eth[34]{};
    eth[0] = 0xFF; eth[1] = 0xFF; eth[2] = 0xFF; eth[3] = 0xFF; eth[4] = 0xFF; eth[5] = 0xFF;
    eth[6] = 0x00; eth[7] = 0x02; eth[8] = 0x2D; eth[9] = 0xAA; eth[10] = 0xBB; eth[11] = 0xCC;
    eth[12] = 0x08; eth[13] = 0x00; // IPv4
    for (size_t i = 0; i < 20; ++i) eth[14 + i] = static_cast<uint8_t>(0xA0 + i);

    uint8_t hermes[64]{};
    uint16_t dlen = 0;
    const size_t hlen = net::orinoco::encap_eth_to_hermes(eth, sizeof(eth), hermes, sizeof(hermes), &dlen);
    assert(hlen == sizeof(eth) + 8u);
    assert(dlen == 28u);
    assert(hermes[14] == 0xAA && hermes[15] == 0xAA && hermes[16] == 0x03);
    assert(hermes[17] == 0x00 && hermes[18] == 0x00 && hermes[19] == 0x00);
    assert(hermes[20] == 0x08 && hermes[21] == 0x00);

    uint8_t back[64]{};
    const size_t blen = net::orinoco::decap_hermes_to_eth(hermes, hlen, back, sizeof(back));
    assert(blen == sizeof(eth));
    assert(memcmp(eth, back, sizeof(eth)) == 0);

    // Bridge-tunnel OUI for AppleTalk AARP (0x80F3)
    eth[12] = 0x80; eth[13] = 0xF3;
    const size_t hlen2 = net::orinoco::encap_eth_to_hermes(eth, sizeof(eth), hermes, sizeof(hermes), &dlen);
    assert(hlen2 == sizeof(eth) + 8u);
    assert(hermes[19] == 0xF8u);
    const size_t blen2 = net::orinoco::decap_hermes_to_eth(hermes, hlen2, back, sizeof(back));
    assert(blen2 == sizeof(eth) && memcmp(eth, back, sizeof(eth)) == 0);
}

static void test_scan_and_firmware() {
    // Agere Hermes I firmware (Apple AirPort / Orinoco)
    const uint16_t agere_id[4] = {0x001Fu, 0x0001u, 8u, 72u};
    const auto fw_a = net::orinoco::identify_firmware(agere_id);
    assert(fw_a.type == net::orinoco::FirmwareType::kAgere && fw_a.major == 8u && fw_a.minor == 72u);

    // Intersil Prism 2.5 firmware
    const uint16_t prism_id[4] = {0x001Fu, 0x0001u, 1u, 7u};
    const auto fw_p = net::orinoco::identify_firmware(prism_id);
    assert(fw_p.type == net::orinoco::FirmwareType::kIntersil);

    // Agere 50-byte scan record
    uint8_t agere_scan[50]{};
    agere_scan[0] = 6; // channel 6 (2437 MHz)
    agere_scan[4] = 95; // sl -> 95 - 149 = -54 dBm
    agere_scan[6] = 0x00; agere_scan[7] = 0x11; agere_scan[8] = 0x22;
    agere_scan[9] = 0x33; agere_scan[10] = 0x44; agere_scan[11] = 0x55;
    agere_scan[14] = 0x11; // ESS | Privacy
    agere_scan[16] = 7; // ssid_len
    memcpy(agere_scan + 18, "AirPort", 7);

    net::orinoco::ScanEntry out[4]{};
    const size_t n = net::orinoco::parse_agere_scan(agere_scan, sizeof(agere_scan), out, 4);
    assert(n == 1u);
    assert(out[0].channel == 6u && out[0].freq_mhz == 2437u);
    assert(out[0].rssi_dbm == -54 && out[0].privacy);
    assert(out[0].ssid_len == 7u && memcmp(out[0].ssid, "AirPort", 7) == 0);

    // Prism2 4-byte header + 62-byte scan record
    uint8_t prism_scan[66]{};
    prism_scan[4 + 0] = 11; // channel 11 (2462 MHz)
    prism_scan[4 + 4] = 40; // sl -> 40 - 100 = -60 dBm
    prism_scan[4 + 14] = 0x01; // ESS, open
    prism_scan[4 + 16] = 6;
    memcpy(prism_scan + 4 + 18, "Prism2", 6);

    const size_t n2 = net::orinoco::parse_prism2_scan(prism_scan, sizeof(prism_scan), out, 4);
    assert(n2 == 1u);
    assert(out[0].channel == 11u && out[0].freq_mhz == 2462u);
    assert(out[0].rssi_dbm == -60 && !out[0].privacy);
    assert(out[0].ssid_len == 6u && memcmp(out[0].ssid, "Prism2", 6) == 0);
}

int main() {
    test_cis_lucent_orinoco();
    test_snap_encap_decap();
    test_scan_and_firmware();
    printf("test-orinoco: ALL PASS\n");
    return 0;
}
