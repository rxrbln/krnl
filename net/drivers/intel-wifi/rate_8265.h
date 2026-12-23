// Intel 8265 single-stream OFDM and MCS rate selection.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once
#include <stdint.h>

namespace net::iwl::ac8265 {
constexpr uint8_t kMbps[] = {6, 9, 12, 18, 24, 36, 48, 54};
constexpr uint8_t kPlcp[] = {13, 15, 5, 7, 9, 11, 1, 3};

// Auto rate fallback. Only count completions for the current rate. A burst of
// delayed completions must not move the controller through several steps.
struct RateControl {
    uint8_t allowed = 1;
    uint8_t index = 0;
    unsigned clean = 0, failures = 0;
    bool probing = false;

    void reset(uint8_t mask) {
        *this = {};
        allowed = mask;
        if (!mask) return;
        while (index < 7 && !(mask & (1u << index))) ++index;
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
            for (unsigned i = index + 1; i < sizeof(kMbps); ++i) {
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
