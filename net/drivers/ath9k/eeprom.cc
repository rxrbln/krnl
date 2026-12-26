// AR5416-type EEPROM of the AR9280: transmit power calculation
// Rules from Linux drivers/net/wireless/ath/ath9k/{eeprom.c,eeprom_def.c}
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ath9k/eeprom.h"

namespace net::ath9k {
namespace {

constexpr unsigned kCurveLen = 64;

int min(int a, int b) { return a < b ? a : b; }
int max(int a, int b) { return a > b ? a : b; }
int at_least_1(int v) { return v < 1 ? 1 : v; }

uint8_t to_bin(uint16_t freq, bool is_2g) { return static_cast<uint8_t>(is_2g ? freq - 2300 : (freq - 4800) / 5); }
int to_freq(uint8_t bin, bool is_2g) { return is_2g ? 2300 + bin : 4800 + 5 * bin; }

int interpolate(int x, int x0, int x1, int y0, int y1) {
    return x0 == x1 ? y0 : ((x - x0) * y1 + (x1 - x) * y0) / (x1 - x0);
}

// Neighbours of `x` in a rising list; both are the same for a match or outside of the list.
void neighbours(uint8_t x, const uint8_t* list, unsigned n, unsigned* lo, unsigned* hi) {
    *lo = *hi = 0;
    if (!n || x <= list[0]) return;
    unsigned i = 0;
    while (i + 1 < n && x >= list[i + 1]) ++i;
    *lo = *hi = i;
    if (i + 1 < n && list[i] != x) ++*hi;
}

unsigned used(const uint8_t* list, unsigned n) {
    unsigned i = 0;
    while (i < n && list[i] != kChanUnused) ++i;
    return i;
}

template <unsigned N, unsigned M>
void target_power(const EepTarget<N> (&t)[M], uint16_t freq, bool is_2g, int out[N]) {
    unsigned n = 0;
    while (n < M && t[n].chan != kChanUnused) ++n;
    unsigned hi = 0;
    while (hi < n && to_freq(t[hi].chan, is_2g) < freq) ++hi;
    const bool exact = !hi || hi == n || to_freq(t[hi].chan, is_2g) == freq;
    const unsigned at = hi && hi == n ? n - 1 : hi;
    for (unsigned i = 0; i < N; ++i)
        out[i] = exact ? t[at].pwr[i]
                       : interpolate(freq, to_freq(t[hi - 1].chan, is_2g), to_freq(t[hi].chan, is_2g), t[hi - 1].pwr[i], t[hi].pwr[i]);
}

int edge_power(const EepEdge (&e)[kEdges], uint16_t freq, bool is_2g) {
    for (unsigned i = 0; i < kEdges && e[i].chan != kChanUnused; ++i) {
        const int f = to_freq(e[i].chan, is_2g);
        if (f == freq) return e[i].ctl & 0x3F;
        if (i && freq < f) return to_freq(e[i - 1].chan, is_2g) < freq && e[i - 1].ctl >> 6 ? e[i - 1].ctl & 0x3F : kMaxRatePower;
    }
    return kMaxRatePower;
}

// Detector voltage for each dB from `lo` to `hi` (half dB), from the measured points
void fill_curve(int lo, int hi, const uint8_t* pwr, const uint8_t* vpd, uint8_t out[kCurveLen]) {
    for (int i = 0; i <= (hi - lo) / 2; ++i) {
        const int p = lo + 2 * i;
        unsigned l, r;
        neighbours(static_cast<uint8_t>(p), pwr, kPdPoints, &l, &r);
        if (r < 1) r = 1;
        if (l == kPdPoints - 1) l = kPdPoints - 2;
        out[i] = static_cast<uint8_t>(interpolate(p, pwr[l], pwr[r], vpd[l], vpd[r]));
    }
}

} // namespace

void Eeprom::swap_fields() {
    auto s16 = [](Le16& v) { const uint8_t t = v.b[0]; v.b[0] = v.b[1]; v.b[1] = t; };
    auto s32 = [](Le32& v) { for (int i = 0; i < 2; ++i) { const uint8_t t = v.b[i]; v.b[i] = v.b[3 - i]; v.b[3 - i] = t; } };
    EepBase& b = d.base;
    Le16* const words[] = {&b.length, &b.checksum, &b.version, &b.regdomain[0], &b.regdomain[1], &b.rf_silent, &b.bluetooth, &b.device_cap};
    for (Le16* v : words) s16(*v);
    for (EepModal& m : d.modal) {
        s32(m.ant_ctrl_common);
        for (Le32& v : m.ant_ctrl_chain) s32(v);
        for (Le16& v : m.xpa_bias_freq) s16(v);
        for (auto& v : m.spur) s16(v.chan);
    }
}

RatePower Eeprom::rate_power(uint16_t freq, int secondary, unsigned chains, int limit) const {
    const bool is_2g = freq < 4800;
    const auto center = static_cast<uint16_t>(freq + 10 * secondary), ext = static_cast<uint16_t>(freq + 20 * secondary);
    RatePower p{};
    int ext_ofdm[4]{}, ext_cck[4]{};
    if (is_2g) {
        target_power(d.target_cck, freq, true, p.cck);
        target_power(d.target_2g, freq, true, p.ofdm);
        target_power(d.target_2g_ht20, freq, true, p.ht20);
        if (secondary) {
            target_power(d.target_2g_ht40, center, true, p.ht40);
            target_power(d.target_cck, ext, true, ext_cck);
            target_power(d.target_2g, ext, true, ext_ofdm);
        }
    } else {
        target_power(d.target_5g, freq, false, p.ofdm);
        target_power(d.target_5g_ht20, freq, false, p.ht20);
        if (secondary) {
            target_power(d.target_5g_ht40, center, false, p.ht40);
            target_power(d.target_5g, ext, false, ext_ofdm);
        }
    }
    int antenna = 0;
    for (uint8_t g : modal(is_2g).antenna_gain) antenna = max(antenna, g);
    limit -= antenna;
    if (chains == 2) limit -= 6; // 10 * log10(chains) in half dB
    if (chains == 3) limit -= 10;
    limit = min(max(limit, 0), kMaxRatePower);

    // Without a country the strictest band edge of all regulatory groups applies.
    auto cap = [&](uint8_t mode, uint16_t at, int* v, unsigned n) {
        int most = limit;
        for (unsigned i = 0; i < kCtls && d.ctl_index[i]; ++i)
            if ((d.ctl_index[i] & 0x0F) == mode) most = min(most, edge_power(d.ctl[i][chains - 1], at, is_2g));
        for (unsigned i = 0; i < n; ++i) v[i] = min(v[i], most);
    };
    if (is_2g) cap(1, freq, p.cck, 4);
    cap(is_2g ? 2 : 0, freq, p.ofdm, 4);
    cap(is_2g ? 5 : 6, freq, p.ht20, 8);
    if (secondary) {
        if (is_2g) cap(1, ext, ext_cck, 1);
        cap(is_2g ? 2 : 0, ext, ext_ofdm, 1);
        cap(is_2g ? 7 : 8, center, p.ht40, 8);
        p.ext_ofdm = ext_ofdm[0];
        p.ext_cck = ext_cck[0];
    }
    return p;
}

unsigned Eeprom::pd_gains(bool is_2g, uint8_t which[kPdGains]) const {
    unsigned n = 0;
    for (unsigned i = kPdGains; i--;)
        if (modal(is_2g).xpd_gain >> i & 1) which[n++] = static_cast<uint8_t>(i);
    return n;
}

void Eeprom::open_loop_pier(uint16_t freq, unsigned chain, uint8_t* pwr, uint8_t* gain) const {
    const bool is_2g = freq < 4800;
    const uint8_t* chans = is_2g ? d.piers_2g : d.piers_5g;
    const auto* pier = reinterpret_cast<const EepOpenLoop*>(is_2g ? d.cal_2g[chain] : d.cal_5g[chain]);
    unsigned l, r;
    neighbours(to_bin(freq, is_2g), chans, used(chans, is_2g ? 4 : 8), &l, &r);
    *gain = pier[r].pcdac[0][0];
    *pwr = static_cast<uint8_t>((pier[l].pwr[0][0] + pier[r].pwr[0][0]) / 2);
}

void Eeprom::pdadc(uint16_t freq, unsigned chain, uint8_t out[kPdadcValues], uint16_t bounds[kPdGains]) const {
    const bool is_2g = freq < 4800;
    const uint8_t* chans = is_2g ? d.piers_2g : d.piers_5g;
    const EepPier* pier = is_2g ? d.cal_2g[chain] : d.cal_5g[chain];
    const int overlap = modal(is_2g).pd_gain_overlap;
    const uint8_t bin = to_bin(freq, is_2g);
    uint8_t which[kPdGains], curve[kPdGains][kCurveLen]{};
    const unsigned gains = pd_gains(is_2g, which);
    int lo[kPdGains]{}, hi[kPdGains]{};
    unsigned l, r;
    neighbours(bin, chans, used(chans, is_2g ? 4 : 8), &l, &r);
    for (unsigned g = 0; g < gains; ++g) {
        const EepPier &a = pier[l], &b = pier[r];
        lo[g] = max(a.pwr[g][0], b.pwr[g][0]);
        hi[g] = max(lo[g], min(min(a.pwr[g][kPdPoints - 1], b.pwr[g][kPdPoints - 1]), lo[g] + 2 * static_cast<int>(kCurveLen - 1)));
        uint8_t left[kCurveLen], right[kCurveLen];
        fill_curve(lo[g], hi[g], a.pwr[g], a.vpd[g], left);
        fill_curve(lo[g], hi[g], b.pwr[g], b.vpd[g], right);
        for (int i = 0; i <= (hi[g] - lo[g]) / 2; ++i)
            curve[g][i] = l == r ? left[i] : static_cast<uint8_t>(interpolate(bin, chans[l], chans[r], left[i], right[i]));
    }

    // One table for all gains; each part continues past its ends with the slope found there.
    unsigned k = 0;
    auto put = [&](int v) { out[k++] = static_cast<uint8_t>(min(max(v, 0), 255)); };
    for (unsigned g = 0; g < gains; ++g) {
        const int first = lo[g] / 2, size = (hi[g] - lo[g]) / 2 + 1;
        bounds[g] = static_cast<uint16_t>(min(kMaxRatePower, g + 1 == gains ? hi[g] / 2 : (hi[g] + lo[g + 1]) / 4));
        int s = g ? bounds[g - 1] - first - overlap + 1 : -first;
        const int slope_lo = at_least_1(curve[g][1] - curve[g][0]);
        const int slope_hi = at_least_1(size < 2 ? 0 : curve[g][size - 1] - curve[g][size - 2]);
        const int end = max(bounds[g] + overlap - first, 0), inside = min(end, size);
        for (; s < 0 && k < kPdadcValues - 1; ++s) put(curve[g][0] + s * slope_lo);
        for (; s < inside && k < kPdadcValues - 1; ++s) put(curve[g][s]);
        for (; s <= end && k < kPdadcValues - 1; ++s) put(curve[g][size - 1] + (s - inside + 1) * slope_hi);
    }
    for (unsigned g = gains; g < kPdGains; ++g) bounds[g] = gains ? bounds[gains - 1] : 0;
    for (; k < kPdadcValues; ++k) out[k] = k ? out[k - 1] : 0;

    // Boards with another start of the power table: shift the curve and its boundaries.
    const int shift = (pwr_table_offset() - kDefaultPwrTableOffset) * 2;
    for (unsigned g = 0; g < gains; ++g) bounds[g] = static_cast<uint16_t>(max(min(bounds[g] - shift, kMaxRatePower - overlap), 0));
    if (shift > 0 && shift < static_cast<int>(kPdadcValues)) {
        const unsigned moved = kPdadcValues - static_cast<unsigned>(shift);
        for (unsigned i = 0; i < moved; ++i) out[i] = out[i + static_cast<unsigned>(shift)];
        for (unsigned i = moved + 1; i < kPdadcValues; ++i) out[i] = out[moved]; // like the vendor code
    }
}

} // namespace net::ath9k
