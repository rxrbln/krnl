// SPDX-License-Identifier: GPL-2.0-only
// RTL8822C rate adaptation and aggregate descriptor fields (Linux rtw88).
#pragma once

struct TxPolicy {
    // MACID 0, OFDM 6/12/24 plus negotiated HT or VHT MCS 0-7 per stream.
    static uint32_t mask(bool vht, bool two) {
        return 0xff150u | (two ? (vht ? 0x3fc00000u : 0x0ff00000u) : 0);
    }

    // MAX_AGG_NUM is in pairs of MPDUs. Apply the peer's HT length
    // exponent as in rtw88, capped by its actual ADDBA response.
    static unsigned limit(unsigned window, unsigned exponent) {
        const unsigned max = (4u << (exponent & 3)) - 1;
        return window / 2 < max ? window / 2 : max;
    }

    static void aggregate(uint32_t* desc, unsigned pairs, unsigned spacing) {
        if (!pairs) return;
        desc[2] |= (1u << 12) | ((spacing & 7) << 20);
        desc[3] |= pairs << 17;
    }

    // C2H RA report for station 0. Rate bit 7 indicates short GI.
    static unsigned mbps(const uint8_t* msg, unsigned len) {
        if (len < 9 || msg[0] != 0x0c || msg[3]) return 0;
        unsigned code = msg[2] & 127, bw = msg[8];
        if (code < 12) {
            constexpr unsigned legacy[] = {1,2,5,11,6,9,12,18,24,36,48,54};
            return legacy[code];
        }
        const bool vht = code >= 0x2c;
        const unsigned index = code - (vht ? 0x2c : 0x0c);
        const unsigned mcs = index % (vht ? 10 : 8);
        const unsigned streams = 1 + index / (vht ? 10 : 8);
        if (streams > 2 || mcs > 7 || bw > (vht ? 2u : 1u)) return 0;
        // Payload bits per OFDM symbol divided by 4 or 3.6 microseconds.
        static constexpr unsigned bits[][8] = {
            {26,52,78,104,156,208,234,260},
            {54,108,162,216,324,432,486,540},
            {117,234,351,468,702,936,1053,1170}
        };
        return bits[bw][mcs] * streams * 10 / ((msg[2] & 128) ? 36 : 40);
    }
};
