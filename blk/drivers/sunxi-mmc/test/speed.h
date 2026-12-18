// Exercise SD mode fallbacks by varying QEMU's SCR and switch responses
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../speed.h"
#include <cassert>
#include <initializer_list>

namespace {

template<class Bus>
void test_speed() {
    using namespace blk::sunxi;
    enum Case { old_card, busy, unsupported, refused, bad_scr, slow_clock };
    struct Card : Bus {
        Case scenario;
        unsigned offset = 0, switches = 0, scrs = 0;
        void write(uint32_t reg, uint32_t value) {
            Bus::write(reg, value);
            if (reg != kCmd) return;
            offset = 0;
            if (this->cmd == 6 && (value & kData)) ++switches;
            if (this->cmd == 51) ++scrs;
        }
        uint32_t read(uint32_t reg) {
            uint32_t word = Bus::read(reg);
            if (reg != kFifo) return word;
            uint8_t bytes[4];
            abi::wr_le32(bytes, word);
            if (this->cmd == 51 && !offset) {
                if (scenario == old_card) {
                    bytes[0] = 0; // SD 1.0
                    bytes[1] &= ~4u; // one data line only
                }
                if (scenario == bad_scr && scrs == 2) bytes[1] ^= 4u;
            }
            if (this->cmd == 6) {
                if (scenario == unsupported && offset == 12) bytes[1] &= ~2u;
                if (scenario == busy && offset == 16) bytes[1] = 1;
                if (scenario == busy && offset == 28) bytes[1] |= 2u;
                if (scenario == refused && switches == 2 && offset == 16) bytes[0] &= 0xf0u;
            }
            offset += 4;
            return abi::rd_le32(bytes);
        }
    };

    for (auto scenario : {old_card, busy, unsupported, refused, bad_scr, slow_clock}) {
        Host<Card> host;
        host.module_hz = scenario == slow_clock ? 12000000 : 50000000;
        host.io.scenario = scenario;
        assert(host.init());
        Speed mode{};
        if (scenario == bad_scr) {
            assert(!negotiate(host, mode, true));
            assert(host.init()); // reset both ends after a failed timing check
        } else {
            assert(negotiate(host, mode, true));
        }
        const bool wide = scenario != old_card && scenario != bad_scr;
        assert(!mode.high_speed && mode.width == (wide ? 4u : 1u));
        assert(host.io.read(kWidth) == (wide ? 1u : 0u));
        assert((host.io.read(kClock) & 255u) == (scenario == slow_clock ? 0u : 1u));
        const bool check = scenario != old_card && scenario != slow_clock;
        const bool change = scenario == refused || scenario == bad_scr;
        assert(host.io.switches == unsigned(check) + unsigned(change));
        uint8_t buf[512];
        assert(host.read(1, buf, sizeof(buf)));
    }
}

} // namespace
