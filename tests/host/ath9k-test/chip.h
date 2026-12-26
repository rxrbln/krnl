// Register model of an AR9280 with an EEPROM, for ath9k_test.cc and dma_test.cc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "drivers/ath9k/hw.h"

using namespace net::ath9k;

inline int g_failed = 0, g_passed = 0;
#define CHECK(c) do { if (c) ++g_passed; else { ++g_failed; std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

struct Chip {
    std::vector<uint32_t> reg = std::vector<uint32_t>(0x4000);
    std::vector<uint16_t> eeprom = std::vector<uint16_t>(0x100 + sizeof(EepromData) / 2);
    uint32_t eeprom_data = 0;
    uint64_t time_us = 0, writes = 0;
    bool nf_busy = false, cal_hangs = false, measured = false; // the last: enough frames for the receiver calibration

    virtual ~Chip() = default;
    virtual uint32_t read(uint32_t r) {
        if (r >= 0x2000 && r < 0x4000) {
            const uint32_t w = (r - 0x2000) / 4;
            eeprom_data = w < eeprom.size() ? eeprom[w] : 0xFFFF;
            return 0;
        }
        switch (r) {
        case 0x4020: return 0x000801FF;               // AR9280 2.0, PCI Express
        case 0x407C: return eeprom_data;
        case 0x7044: return 2;                        // awake
        case 0x9860: return at(r) & ~((nf_busy ? 0u : 2u) | (cal_hangs ? 0u : 1u)); // calibrations end at once
        case 0x9920: if (measured) at(r) &= ~0x10000u; break;
        case 0x9C20: return 1;
        case 0x0008: case 0x0840: return 0;
        }
        return at(r);
    }
    virtual void write(uint32_t r, uint32_t v) {
        ++writes;
        if (r == 0x7000 && (v & 2)) reset(false);
        if (r == 0x7040 && !v) reset(true);
        at(r) = v;
    }
    uint32_t& at(uint32_t r) { return reg.at(r / 4); }
    void reset(bool all) {
        for (uint32_t r = 0; r < 0x10000; r += 4) if (all || r < 0x2000 || (r >= 0x7800 && r < 0xC000)) at(r) = 0;
    }
};
inline Chip* g_chip;

// Plausible contents of a board; `seed` varies all values.
inline void make_eeprom(Chip& c, unsigned seed, unsigned minor, bool open_loop, int offset) {
    std::srand(seed);
    auto r = [](int lo, int hi) { return static_cast<uint8_t>(lo + std::rand() % (hi - lo + 1)); };
    auto* raw = new uint8_t[sizeof(EepromData)];
    for (size_t i = 0; i < sizeof(EepromData); ++i) raw[i] = r(0, 255);
    EepromData& d = *reinterpret_cast<EepromData*>(raw);
    auto set16 = [](Le16& v, unsigned x) { v.b[0] = static_cast<uint8_t>(x); v.b[1] = static_cast<uint8_t>(x >> 8); };
    EepBase& b = d.base;
    set16(b.length, sizeof(EepromData));
    set16(b.version, 0xE000 | minor);
    set16(b.regdomain[0], 0x60);
    set16(b.rf_silent, seed & 1);
    b.misc = 0;
    b.op_flags = 3;
    b.rx_mask = 3;
    b.tx_mask = seed % 3 ? 3 : 1;
    b.rx_gain_type = r(0, 2);
    b.tx_gain_type = r(0, 1);
    b.open_loop = open_loop;
    b.pwr_table_offset = static_cast<uint8_t>(offset);
    b.frac_n_5g = r(0, 1);
    b.dac_high_power_5g = r(0, 1);
    b.pwd_clk_ind = 0;
    const uint8_t mac[6] = {0x00, 0x24, 0x2C, 1, 2, static_cast<uint8_t>(seed)};
    std::memcpy(b.mac, mac, 6);
    for (int band = 0; band < 2; ++band) {
        EepModal& m = d.modal[band];
        for (uint8_t& g : m.antenna_gain) g = r(0, 6);
        m.pd_gain_overlap = r(4, 8);
        static constexpr uint8_t kMasks[] = {1, 8, 9, 5, 3, 7, 6};
        m.xpd_gain = kMasks[r(0, 6)];
        for (unsigned i = 0; i < 5; ++i) set16(m.spur[i].chan, i < seed % 6 ? (band ? r(10, 190) * 10 % 2000 : 2500 + 10 * (r(0, 255) * 3)) : 0x8000);
        // a rising curve for each detector gain, the next one begins below the end of the one before
        for (unsigned chain = 0; chain < 3; ++chain)
            for (unsigned pier = 0; pier < (band ? 4 : 8); ++pier) {
                EepPier& p = band ? d.cal_2g[chain][pier] : d.cal_5g[chain][pier];
                int start = r(6, 10); // no board has a gain that ends below the table
                for (unsigned g = 0; g < 4; ++g) {
                    int pwr = start * 2, vpd = r(5, 30);
                    for (unsigned i = 0; i < 5; ++i) { p.pwr[g][i] = static_cast<uint8_t>(pwr); p.vpd[g][i] = static_cast<uint8_t>(vpd); pwr += r(4, 9); vpd += r(8, 40); }
                    start += r(6, 9);
                }
                if (open_loop) { auto& o = reinterpret_cast<EepOpenLoop&>(p); o.pwr[0][0] = r(20, 50); o.pcdac[0][0] = r(20, 120); }
            }
    }
    const uint8_t p2[4] = {112, 137, 172, 255}, p5[8] = {76, 80, 104, 140, 165, 185, 200, 205};
    std::memcpy(d.piers_2g, p2, 4);
    std::memcpy(d.piers_5g, p5, 8);
    auto targets = [&](auto& t, const uint8_t* ch, unsigned n) {
        for (auto& e : t) { const unsigned i = static_cast<unsigned>(&e - t); e.chan = i < n ? ch[i] : 255; for (uint8_t& v : e.pwr) v = r(10, 40); }
    };
    targets(d.target_cck, p2, 2); targets(d.target_2g, p2, 3); targets(d.target_2g_ht20, p2, 3); targets(d.target_2g_ht40, p2, 3);
    targets(d.target_5g, p5, 8); targets(d.target_5g_ht20, p5, 6); targets(d.target_5g_ht40, p5, 8);
    static constexpr uint8_t kCtl[] = {0x11, 0x12, 0x15, 0x17, 0x41, 0x42, 0x45, 0x47, 0x31, 0x32, 0x35, 0x37, 0x10, 0x16, 0x18, 0x40, 0x46, 0x48, 0x30, 0x36, 0x38, 0};
    for (unsigned i = 0; i < kCtls; ++i) d.ctl_index[i] = i < sizeof(kCtl) ? kCtl[i] : 0;
    for (unsigned i = 0; i < kCtls; ++i)
        for (auto& chain : d.ctl[i]) {
            int ch = (d.ctl_index[i] & 7) && (d.ctl_index[i] & 0xF) != 6 && (d.ctl_index[i] & 0xF) != 8 ? 112 : 76;
            for (EepEdge& e : chain) { e.chan = static_cast<uint8_t>(ch); e.ctl = static_cast<uint8_t>(r(10, 60) | r(0, 1) << 6); ch += r(5, 20); if (ch > 250) ch = 255; }
        }
    set16(b.checksum, 0);
    uint16_t sum = 0;
    for (size_t i = 0; i + 1 < sizeof(EepromData); i += 2) sum = static_cast<uint16_t>(sum ^ (raw[i] | raw[i + 1] << 8));
    set16(b.checksum, static_cast<unsigned>(sum ^ 0xFFFF));
    c.eeprom[0] = 0xA55A;
    for (size_t i = 0; i < sizeof(EepromData) / 2; ++i) c.eeprom[0x100 + i] = static_cast<uint16_t>(raw[2 * i] | raw[2 * i + 1] << 8);
    delete[] raw;
}

namespace net::ath9k {
uint32_t r32(uintptr_t, uintptr_t o) { return g_chip->read(static_cast<uint32_t>(o)); }
void w32(uintptr_t, uintptr_t o, uint32_t v) { g_chip->write(static_cast<uint32_t>(o), v); }
void delay_us(uint32_t us) { g_chip->time_us += us; }
} // namespace net::ath9k
