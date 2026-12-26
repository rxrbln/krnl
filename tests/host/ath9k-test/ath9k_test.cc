// Host test of net/drivers/ath9k/hw.cc: the registers after a channel change must be those of Linux
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// With -DLINUX_REF and the ath9k objects of a Linux tree (linux_ref.sh) it runs Linux next to the
// driver, shows each difference and prints the table in golden.h.

#include <map>
#include <string>

#include "chip.h"
#include "drivers/ath9k/tx.h"
#include "golden.h"

namespace {

// Registers where the driver differs on purpose or that hold no settings
bool compared(uint32_t r) {
    if (r >= 0x8800 && r < 0x9800) return false; // key table
    switch (r) {
    case 0x0024: case 0x00A0: case 0x00A4: case 0x00A8: case 0x00AC: case 0x00B0: case 0x00B4: // interrupts: driver.cc
    case 0x0080: case 0x0084: case 0x0088: case 0x002C: case 0x0028:
    case 0x4004: case 0x4014: case 0x4040: case 0x4044: // PCI Express setup, Linux does it elsewhere
    case 0x4028: case 0x402C: case 0x4034:
    case 0x4000: case 0x7000: case 0x7040: case 0x704C:
    case 0x8048: case 0x804C: case 0x8050: case 0x8244: // diagnosis: no key search here; clock of the MAC
    case 0x8040: case 0x8044: // multicast filter, set later by Linux
        return false;
    }
    return true;
}
void add_state(uint64_t& h, Chip& c) {
    for (uint32_t r = 0; r < 0x10000; r += 4)
        if (compared(r)) h = (h ^ c.at(r)) * 0x100000001B3u;
}

// What the receiver calibration measures: random, now and then nothing or a large mismatch
void measure(Chip& c, unsigned seed) {
    std::srand(seed);
    for (uint32_t chain = 0; chain < 2; ++chain)
        for (uint32_t i = 0; i < 4; ++i) {
            uint32_t v = static_cast<uint32_t>(std::rand()) >> (std::rand() % 20);
            if (std::rand() % 4 == 0) v = 0u - v;
            c.at(0x9C10 + chain * 0x1000 + i * 4) = std::rand() % 16 ? v : 0;
        }
}

} // namespace

#ifdef LINUX_REF
extern "C" {
unsigned m_rd(unsigned r) { return g_chip->read(r); }
void m_wr(unsigned r, unsigned v) { g_chip->write(r, v); }
unsigned short m_ee(unsigned w) { return w < g_chip->eeprom.size() ? g_chip->eeprom[w] : 0xFFFF; }
int ref_init(void);
int ref_reset(int freq, int second, int max_dbm);
int ref_calibrate(void);
void ref_txdesc(void* ds, const int (*v)[4], int data, int buf_len, int frame_len, int aggr, int aggr_len, int delims, int chains, int noack);
int ref_txtime(int cck, int kbps, int len);
}
#endif

int main() {
#ifdef LINUX_REF
    unsigned total = 0;
    std::map<uint32_t, std::string> seen;
#endif
    size_t at = 0;
    static constexpr struct { unsigned minor; bool open_loop; int offset; } kBoards[] = {
        {0x16, false, -5}, {0x16, false, 0}, {0x16, true, -5}, {0x16, true, 0}, {0x13, false, -5}, {0x10, false, -5}, {0x02, false, -5}};
    static constexpr uint16_t kFreqs[] = {2412, 2437, 2462, 2472, 5180, 5240, 5320, 5500, 5700, 5745, 5825};
    for (unsigned seed = 1; seed <= 28; ++seed) {
        const auto& board = kBoards[seed % 7];
        Chip mine;
        make_eeprom(mine, seed, board.minor, board.open_loop, board.offset);
        g_chip = &mine;
        Hw hw;
        const char* err = hw.start(0);
        CHECK(!err);
        if (err) { std::printf("seed %u: %s\n", seed, err); continue; }
        CHECK(hw.has_2ghz && hw.has_5ghz && hw.mac[5] == seed);
#ifdef LINUX_REF
        Chip linux_chip;
        linux_chip.eeprom = mine.eeprom;
        g_chip = &linux_chip;
        if (const int rc = ref_init()) { std::printf("seed %u: Linux init %d\n", seed, rc); return 1; }
#endif
        for (int second = -1; second <= 1; ++second) {
            uint64_t hash = 0xCBF29CE484222325u;
#ifdef LINUX_REF
            uint64_t linux_hash = hash;
#endif
            for (uint16_t f : kFreqs) {
                // after the reset, then after the calibration of the receiver
                for (int step = 0; step < 2; ++step) {
                    g_chip = &mine;
                    mine.measured = step;
                    if (!step) CHECK(hw.set_channel(f, second));
                    else {
                        CHECK(!mine.at(0x9860) || !(mine.read(0x9860) & 2));
                        measure(mine, seed * f);
                        int left = 8;
                        while (!hw.run_calibration() && --left) {}
                        CHECK(left);
                    }
                    add_state(hash, mine);
#ifdef LINUX_REF
                    g_chip = &linux_chip;
                    linux_chip.measured = step;
                    if (!step) {
                        if (const int rc = ref_reset(f, second, 20)) { std::printf("Linux reset %d\n", rc); return 1; }
                    } else {
                        measure(linux_chip, seed * f);
                        for (int i = 0; i < 8; ++i) ref_calibrate();
                    }
                    add_state(linux_hash, linux_chip);
                    for (uint32_t r = 0; r < 0x10000; r += 4) {
                        const uint32_t a = mine.at(r), b = linux_chip.at(r);
                        if (!compared(r) || a == b) continue;
                        ++total;
                        char line[140];
                        std::snprintf(line, sizeof(line), "%04x: %08x, Linux %08x (seed %u, %u MHz %+d, step %d)", r, a, b, seed, f, second * 20, step);
                        seen.emplace(r, line);
                    }
#endif
                }
            }
#ifdef LINUX_REF
            std::printf("GOLDEN %#018llxull,\n", static_cast<unsigned long long>(linux_hash));
#else
            const bool same = at < sizeof(kLinuxState) / sizeof(kLinuxState[0]) && hash == kLinuxState[at];
            CHECK(same);
            if (!same) std::printf("  seed %u, second channel %+d differs from Linux\n", seed, second * 20);
#endif
            ++at;
        }
    }
    // Transmit descriptors of every kind; the last hash
    {
        uint64_t hash = 0xCBF29CE484222325u;
#ifdef LINUX_REF
        uint64_t linux_hash = hash;
#endif
        std::srand(7);
        for (unsigned n = 0; n < 4000; ++n) {
            TxPlan p;
            const unsigned kinds = 1 + static_cast<unsigned>(std::rand()) % 4;
            for (unsigned i = 0; i < kinds; ++i) {
                Series& x = p.series[i];
                static constexpr uint8_t kLegacy[] = {0x0B, 0x0F, 0x0A, 0x0E, 0x09, 0x0D, 0x08, 0x0C, 0x1B, 0x1A, 0x19, 0x18};
                x.rate.code = std::rand() % 3 ? static_cast<uint8_t>(0x80 | std::rand() % 16) : kLegacy[std::rand() % 12];
                x.rate.wide = x.rate.ht() && std::rand() & 1;
                x.rate.short_gi = x.rate.wide && std::rand() & 1;
                x.tries = static_cast<uint8_t>(1 + std::rand() % 15);
                x.rts = std::rand() & 1;
            }
            const auto part = static_cast<Part>(std::rand() % 4);
            const uint32_t frame = 40 + static_cast<uint32_t>(std::rand()) % 3800, delims = static_cast<uint32_t>(std::rand()) % 256;
            p.len = part == Part::Single ? frame : frame + static_cast<uint32_t>(std::rand()) % 3000;
            p.chains = std::rand() & 1 ? 3 : 1;
            p.no_ack = part == Part::Single && std::rand() & 1;
            Ar5416TxDesc d{};
            fill_tx(d, p, 0x12340000 + n, frame - 2, frame, part, delims);
            auto add = [](uint64_t& h, const Ar5416TxDesc& x) { for (unsigned i = 0; i < 22; ++i) h = (h ^ reinterpret_cast<const uint32_t*>(&x)[2 + i]) * 0x100000001B3u; };
            add(hash, d);
#ifdef LINUX_REF
            Ar5416TxDesc l{};
            int v[4][4]{};
            for (unsigned i = 0; i < 4; ++i) {
                const Series& x = p.series[i];
                if (!x.tries) continue;
                const int us = static_cast<int>(x.rate.duration(p.len));
                if (!x.rate.ht() && us != ref_txtime(x.rate.cck(), static_cast<int>(x.rate.kbps()), static_cast<int>(p.len))) { ++total; seen.emplace(0x20000, "time of a legacy frame"); }
                v[i][0] = x.rate.code; v[i][1] = x.tries; v[i][2] = x.rts | x.rate.wide << 1 | x.rate.short_gi << 2; v[i][3] = us;
            }
            // Linux numbers: none, first, middle, last
            ref_txdesc(&l, v, 0x12340000 + static_cast<int>(n), static_cast<int>(frame) - 2, static_cast<int>(frame), static_cast<int>(part),
                       static_cast<int>(p.len), static_cast<int>(delims), p.chains, p.no_ack);
            add(linux_hash, l);
            for (unsigned i = 0; i < 12; ++i)
                if (d.ds_ctl[i] != l.ds_ctl[i]) {
                    ++total;
                    char line[120];
                    std::snprintf(line, sizeof(line), "descriptor word %u: %08x, Linux %08x (kind %d)", i, d.ds_ctl[i], l.ds_ctl[i], static_cast<int>(part));
                    seen.emplace(0x20001 + i, line);
                }
#endif
        }
#ifdef LINUX_REF
        std::printf("GOLDEN %#018llxull,\n", static_cast<unsigned long long>(linux_hash));
#else
        CHECK(at < sizeof(kLinuxState) / sizeof(kLinuxState[0]) && hash == kLinuxState[at]);
#endif
        ++at;
    }
#ifdef LINUX_REF
    for (auto& e : seen) std::printf("%s\n", e.second.c_str());
    std::printf("%u differences in %zu places, %zu hashes\n", total, seen.size(), at);
    return total != 0;
#endif

    // A board without a valid EEPROM must not transmit.
    {
        Chip c;
        make_eeprom(c, 1, 0x16, false, -5);
        g_chip = &c;
        c.eeprom[0x180] ^= 1;
        Hw hw;
        const char* err = hw.start(0);
        CHECK(err && !std::strcmp(err, "bad checksum"));
        c.eeprom[0] = 0;
        Hw none;
        err = none.start(0);
        CHECK(err && !std::strcmp(err, "bad magic"));
    }
    // The same board stored with the other byte order
    {
        Chip c;
        make_eeprom(c, 5, 0x16, false, 0);
        Hw a, b;
        g_chip = &c;
        CHECK(!a.start(0));
        for (uint16_t& w : c.eeprom) w = __builtin_bswap16(w);
        CHECK(!b.start(0));
        CHECK(!std::memcmp(&a.eep.d, &b.eep.d, sizeof(EepromData)));
    }
    // Noise floor: the median of the readings goes back into the chip, within the limits of the band
    {
        Chip c;
        make_eeprom(c, 2, 0x16, false, -5);
        g_chip = &c;
        Hw hw;
        CHECK(!hw.start(0) && hw.set_channel(2437));
        auto measure = [&](int dbm) {
            c.at(0x9864) = (c.at(0x9864) & ~0x1FF00000u) | (static_cast<uint32_t>(dbm) & 0x1FFu) << 20;
            hw.calibrate();
        };
        for (int v : {-110, -110, -110, -111, -60, -109}) measure(v);
        CHECK(hw.nf[0] == -110);
        for (int i = 0; i < 5; ++i) measure(-60);
        CHECK(hw.nf[0] == -97);
        c.nf_busy = true;
        const uint64_t before = c.writes;
        measure(-120);
        CHECK(c.writes == before && hw.nf[0] == -97);
        c.nf_busy = false;
        c.cal_hangs = true;
        CHECK(!hw.set_channel(2412));
    }
    std::printf("ath9k_test: %d passed, %d failed\n", g_passed, g_failed);
    return g_failed != 0;
}
