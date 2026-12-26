// Atheros AR9280: transmit rates, frame times, descriptors and the choice of the rate
// Frame times and descriptor fields as in Linux drivers/net/wireless/ath/ath9k/{xmit.c,hw.c,ar9002_mac.c}
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/endian.h"
#include "drivers/ath9k/regs.h"

namespace net::ath9k {

struct Rate {
    uint8_t code = kRate6M; // of the hardware, 0x80 + MCS for 802.11n
    bool wide = false;      // 40 MHz
    bool short_gi = false;

    bool ht() const { return code & 0x80; }
    bool cck() const { return code >= 0x18 && code <= 0x1E; }
    unsigned streams() const { return ht() ? (code >> 3 & 1) + 1 : 1; }
    uint32_t bits_per_symbol() const {
        static constexpr uint16_t kBits[8][2] = {{26, 54}, {52, 108}, {78, 162}, {104, 216}, {156, 324}, {208, 432}, {234, 486}, {260, 540}};
        return kBits[code & 7][wide] * streams();
    }
    uint32_t kbps() const {
        static constexpr uint16_t kOfdm[8] = {480, 240, 120, 60, 540, 360, 180, 90}, kCck[4] = {110, 55, 20, 10};
        if (ht()) return short_gi ? bits_per_symbol() * 2500 / 9 : bits_per_symbol() * 250;
        return (cck() ? kCck[code & 3] : kOfdm[code & 7]) * 100u;
    }
    // Time on air in us, for the legacy rates with the space before the frame
    uint32_t duration(uint32_t len) const {
        if (cck()) return 10 + 144 + 48 + len * 8000 / kbps();
        const uint32_t bits = 22 + len * 8, per = ht() ? bits_per_symbol() : kbps() * 4 / 1000, symbols = (bits + per - 1) / per;
        if (!ht()) return 16 + 20 + symbols * 4;
        return (short_gi ? (symbols * 18 + 4) / 5 : symbols * 4) + 32 + 4 * streams();
    }
    // Longest aggregate that takes 4 ms
    uint32_t bytes_in_4ms() const {
        const uint32_t us = 4096 - 32 - 4 * streams(), symbols = short_gi ? (us * 5 - 4) / 18 : us / 4;
        return (symbols * bits_per_symbol() - 22) / 8;
    }
};

struct Series {
    Rate rate;
    uint8_t tries = 0;
    bool rts = false;
    uint8_t entry = 0; // of RateControl
};

enum class Part : uint8_t { Single, First, Middle, Last }; // of an aggregate

struct TxPlan {
    Series series[4];
    uint32_t len = 0; // of the frame or aggregate with check sums
    uint8_t chains = 1;
    bool no_ack = false;

    bool rts() const {
        for (const Series& s : series) if (s.tries && s.rts) return true;
        return false;
    }
};

// The delimiters keep the start of the next frame away from a short one, at least `density_us` for the receiver.
inline uint32_t delimiters(uint32_t len, const Rate& r, unsigned density_us) {
    uint32_t n = len < 256 ? (256 - len + 3) / 4 : 0;
    if (!density_us) return n;
    uint32_t symbols = r.short_gi ? (density_us * 5 - (density_us ? 4 : 0)) / 18 : density_us / 4;
    if (!symbols) symbols = 1;
    const uint32_t least = symbols * r.bits_per_symbol() / 8;
    return len < least && (least - len) / 4 > n ? (least - len) / 4 : n;
}

// All but the link. `buf_len` is without the check sum, but with the padding after the header.
inline void fill_tx(volatile Ar5416TxDesc& d, const TxPlan& p, uint32_t data, uint32_t buf_len, uint32_t frame_len, Part part, uint32_t delims) {
    uint32_t c[12]{};
    c[0] = frame_len | 0x3Fu << 16 | kTxCtl0ClrDestMask | kTxCtl0IntrReq | (p.rts() ? kTxCtl0Rts : 0u);
    c[1] = buf_len | (p.no_ack ? kTxCtl1NoAck : 0u);
    if (part != Part::Single) c[1] |= kTxCtl1Aggr | (part != Part::Last ? kTxCtl1MoreAggr : 0u);
    if (part == Part::First || part == Part::Middle) c[6] = delims << 18;
    if (part == Part::First) c[6] |= p.len;
    if (part == Part::Single || part == Part::First) {
        c[2] = kTxCtl2Duration;
        for (unsigned i = 0; i < 4; ++i) {
            const Series& s = p.series[i];
            if (!s.tries) break;
            c[2] |= static_cast<uint32_t>(s.tries) << (16 + 4 * i);
            c[3] |= static_cast<uint32_t>(s.rate.code) << (8 * i);
            c[4 + i / 2] |= ((s.rate.duration(p.len) & 0x7FFFu) | (s.rts ? 0x8000u : 0u)) << (16 * (i & 1));
            c[7] |= ((s.rate.wide ? 1u : 0u) | (s.rate.short_gi ? 2u : 0u) | static_cast<uint32_t>(p.chains) << 2) << (5 * i);
        }
        c[7] |= static_cast<uint32_t>(kRate6M) << 20; // of the request to send
        for (unsigned i = 9; i < 12; ++i) c[i] = 0x3Fu << 24;
    }
    d.ds_link = 0;
    d.ds_data = abi::cpu_to_le32(data);
    for (unsigned i = 0; i < 12; ++i) d.ds_ctl[i] = abi::cpu_to_le32(c[i]);
    for (auto& s : d.ds_txstatus) s = 0;
}

// Keeps the share of frames that arrive for each rate, and tries another rate from time to time.
class RateControl {
public:
    static constexpr uint32_t kIntervalUs = 50000;

    // Bits of `ofdm` in order of the rate: 6, 9, 12, 18, 24, 36, 48, 54 Mbit/s
    void start_legacy(uint8_t ofdm, bool is_2g) {
        static constexpr uint8_t kCodes[8] = {0x0B, 0x0F, 0x0A, 0x0E, 0x09, 0x0D, 0x08, 0x0C}, kCck[4] = {0x1B, 0x1A, 0x19, 0x18};
        count = 0;
        if (is_2g) for (uint8_t c : kCck) add({c}, 1500, 100);
        if (!is_2g && !ofdm) ofdm = 0x15; // the mandatory rates
        for (unsigned i = 0; i < 8; ++i) if (ofdm >> i & 1) add({kCodes[i]}, 1500, 100);
        begin(24000);
    }
    void start_ht(unsigned streams, bool wide, bool short_gi) {
        count = 0;
        for (unsigned w = 0; w <= (wide ? 1u : 0u); ++w)
            for (unsigned mcs = 0; mcs < 8 * streams; ++mcs) add({static_cast<uint8_t>(0x80 | mcs), w != 0, w && short_gi}, 12000, 200);
        begin(26000);
    }

    // Fills in up to three rates; true if the first is one to be tested, that should cost little time.
    bool choose(Series (&s)[4], bool may_test) {
        uint8_t order[4];
        unsigned n = 0;
        bool test = false;
        if (may_test && test_due) {
            test_due = false;
            for (unsigned k = 0; k < count && !test; ++k) {
                cursor = static_cast<uint8_t>((cursor + (count % 7 ? 7 : 5)) % count);
                test = cursor != best && e[cursor].perfect > throughput(e[best]);
            }
            if (test) order[n++] = cursor;
        }
        const uint8_t good[3] = {best, second, robust};
        for (uint8_t i : good) {
            bool known = false;
            for (unsigned k = 0; k < n; ++k) known |= order[k] == i;
            if (!known) order[n++] = i;
        }
        for (unsigned k = 0; k < 4; ++k) {
            s[k] = {};
            if (k >= n) continue;
            const Rate& r = e[order[k]].rate;
            s[k] = {r, static_cast<uint8_t>(test && !k ? 2 : k + 1 == n ? 4 : 3), k && r.ht(), order[k]};
        }
        return test;
    }

    // `good` of `frames` arrived with try number `tries` of series `last`
    void report(const Series (&s)[4], unsigned last, unsigned tries, unsigned frames, unsigned good, uint32_t now_us) {
        for (unsigned k = 0; k <= last && k < 4 && s[k].tries; ++k) {
            if (s[k].entry >= count) return;
            Entry& r = e[s[k].entry];
            r.tried += frames * (k < last ? s[k].tries : tries);
            if (k == last) r.good += good;
        }
        if (now_us - updated_us < kIntervalUs) return;
        updated_us = now_us;
        update();
    }

    uint32_t best_kbps() const { return e[best].rate.kbps(); }
    const Rate& lowest() const { return e[0].rate; }

private:
    static constexpr uint32_t kOne = 4096;
    struct Entry {
        Rate rate;
        uint32_t perfect = 0; // kbit/s without losses, with the time between frames
        uint32_t tried = 0, good = 0;
        uint32_t share = 0;   // of frames that arrive, of kOne
        bool known = false;
    };
    Entry e[32];
    uint8_t count = 0, best = 0, second = 0, robust = 0, cursor = 0;
    bool test_due = false;
    uint32_t updated_us = 0;

    void add(Rate r, uint32_t bytes, uint32_t gap_us) {
        e[count] = {};
        e[count].rate = r;
        e[count++].perfect = bytes * 8000 / (r.duration(bytes) + gap_us);
    }
    static uint32_t throughput(const Entry& r) {
        if (r.share < kOne / 10) return 0;
        const uint32_t most = kOne * 9 / 10; // a few lost frames say nothing
        return r.perfect / 16 * (r.share < most ? r.share : most) / (kOne / 16);
    }
    // Until something is known: the highest rate up to `kbps`, then the two below
    void begin(uint32_t kbps) {
        best = 0;
        for (uint8_t i = 0; i < count; ++i) {
            if (!e[i].rate.wide && e[i].rate.streams() == 1 && !(e[i].rate.cck() && i && count > 4) && e[i].rate.kbps() <= kbps) best = i;
        }
        e[best].share = kOne / 2;
        second = best ? static_cast<uint8_t>(best - 1) : 0;
        robust = 0;
        cursor = best;
        test_due = true;
    }
    void update() {
        for (unsigned i = 0; i < count; ++i) {
            Entry& r = e[i];
            if (!r.tried) continue;
            const uint32_t now = r.good * kOne / r.tried;
            r.share = r.known ? (r.share * 3 + now) / 4 : now;
            r.known = true;
            r.tried = r.good = 0;
        }
        uint8_t a = 0, b = 0, c = 0;
        for (uint8_t i = 1; i < count; ++i) {
            if (throughput(e[i]) > throughput(e[a])) { b = a; a = i; }
            else if (b == a || throughput(e[i]) > throughput(e[b])) b = i;
            const bool sure = e[i].share > kOne * 19 / 20, sure_c = e[c].share > kOne * 19 / 20;
            if (sure && sure_c ? throughput(e[i]) > throughput(e[c]) : e[i].share > e[c].share) c = i;
        }
        best = a;
        second = throughput(e[b]) ? b : 0;
        robust = c;
        test_due = true;
    }
};

} // namespace net::ath9k
