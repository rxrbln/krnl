// Intel 8265 OFDM and MCS rate selection.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once
#include <stdint.h>

namespace net::iwl::ac8265 {
constexpr uint8_t kMbps[] = {6, 9, 12, 18, 24, 36, 48, 54};
constexpr uint8_t kPlcp[] = {13, 15, 5, 7, 9, 11, 1, 3};

// Indices 0-7 use one stream. Continue above SISO MCS7 with two
// streams at MCS4-7, giving a strictly increasing long-GI ladder.
constexpr unsigned width_code(unsigned width) { return width == 80 ? 2 : width == 40 ? 1 : 0; }

constexpr unsigned mbps(unsigned index, unsigned width) {
    constexpr unsigned quarters[][8] = {
        {26, 52, 78, 104, 156, 208, 234, 260},
        {54, 108, 162, 216, 324, 432, 486, 540},
        {117, 234, 351, 468, 702, 936, 1053, 1170},
    };
    return quarters[width_code(width)][index < 8 ? index : index - 4] * (index < 8 ? 1 : 2) / 4;
}

constexpr uint32_t rate_word(bool vht, unsigned index, unsigned width, unsigned single_ant) {
    const unsigned mcs = index < 8 ? index : index - 4 + (vht ? 16 : 8);
    return (vht ? 1u << 26 : 1u << 8) | mcs | (width_code(width) << 11) |
           ((index < 8 ? single_ant : 3u) << 14);
}

constexpr unsigned ctrl_pos(int primary, int center) {
    const int delta = primary - center;
    return (delta > 0 ? 4 : 0) | (delta == 6 || delta == -6 ? 1 : 0);
}

// API 36 NVM bits 8/9/10 permit 20/40/80 MHz respectively.
// Check every occupied subchannel, falling back to the primary pair.
template <class Channel>
void limit_channel(Channel& ch, unsigned freq, unsigned chains, const uint16_t* freqs,
                   const uint16_t* flags, unsigned count) {
    if ((chains & 3) != 3) ch.streams = 1;
    auto permits = [&](unsigned mhz, unsigned mask) {
        for (unsigned i = 0; i < count; ++i)
            if (freqs[i] == mhz) return (flags[i] & mask) == mask;
        return false;
    };
    if (ch.width == 80) {
        const int center = 5000 + 5 * ch.center80;
        for (int offset = -30; offset <= 30; offset += 20)
            if (!permits(center + offset, 0x700)) ch.width = 40;
    }
    if (ch.width == 40 && (!permits(freq, 0x300) || !permits(freq + ch.secondary * 20, 0x300)))
        ch.width = 20;
}

// Auto rate fallback. Only count completions for the current rate. A burst of
// delayed completions must not move the controller through several steps.
struct RateControl {
    uint16_t allowed = 1;
    uint8_t index = 0;
    unsigned clean = 0, failures = 0;
    bool probing = false;

    void reset(uint16_t mask) {
        *this = {};
        allowed = mask;
        if (!mask) return;
        while (index < 11 && !(mask & (1u << index))) ++index;
    }

    void complete(unsigned sent, bool ack, unsigned retries) {
        if (sent != index) return;
        if (!ack || retries >= 2) {
            clean = 0;
            if (probing || !ack || ++failures >= 2) {
                for (unsigned i = index; i > 0; --i) {
                    if (allowed & (1u << (i - 1))) {
                        index = i - 1;
                        break;
                    }
                }
                failures = 0;
                probing = false;
            }
            return;
        }
        failures = 0;
        probing = false;
        if (retries) clean = 0;
        else if (++clean >= 8) {
            clean = 0;
            for (unsigned i = index + 1; i < 12; ++i) {
                if (allowed & (1u << i)) {
                    index = i;
                    probing = true;
                    break;
                }
            }
        }
    }
};
} // namespace net::iwl::ac8265
