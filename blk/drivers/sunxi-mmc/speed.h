// SD bus width and high speed negotiation on the Allwinner host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "host.h"

namespace blk::sunxi {

struct Speed {
    uint32_t width = 1;
    bool high_speed = false;
};

// Start in 1-bit default speed mode. An unsuccessful transfer can leave
// the card and controller in different modes, so the caller must re-init.
template<class Bus>
bool negotiate(Host<Bus>& host, Speed& mode, bool allow_high_speed) {
    mode = {};
    auto& io = host.io;
    constexpr uint32_t errors = 0xffffe008u, app_cmd = 1u << 5;
    auto app = [&] {
        return host.command(55, host.rca, kR1) && (io.read(kResp0) & (errors | app_cmd)) == app_cmd;
    };
    auto data = [&](uint32_t cmd, uint32_t arg, uint8_t* dst, uint32_t size) {
        io.write(kBlock, size);
        io.write(kCount, size);
        if (!host.command(cmd, arg, kR1 | kData | kWaitData) || (io.read(kResp0) & errors)) return false;
        return host.receive(dst, size, size);
    };

    uint8_t scr[8];
    if (!app() || !data(51, 0, scr, sizeof(scr))) return false;
    if ((scr[0] >> 4) || !(scr[1] & 1u)) return false; // SCR structure 0, mandatory one-bit mode
    const bool wide = scr[1] & 4u;
    bool high = false;
    if (allow_high_speed && host.module_hz > 25000000u && host.switch_class && (scr[0] & 15u)) {
        // CMD6, group 1 function 1. Leave the other five groups unchanged.
        constexpr uint32_t speed = 0x00fffff1u;
        uint8_t status[64];
        if (!data(6, speed, status, sizeof(status))) return false;
        // Version 1 of the status block adds the per-function busy flags.
        if ((status[13] & 2u) && (!status[17] || !(status[29] & 2u))) {
            if (!data(6, speed | (1u << 31), status, sizeof(status))) return false;
            high = (status[16] & 15u) == 1;
            io.sleep_ms(1); // At least eight clocks after the switch status.
        }
    }
    if (wide) {
        if (!app() || !host.command(6, 2, kR1) || (io.read(kResp0) & errors)) return false;
        io.write(kWidth, 1);
    }
    if (high && (!host.clock(0) || !host.clock(1u << 16))) return false;
    // Exercise the new data lines and timing before exposing the card.
    if (high || wide) {
        uint8_t check[8];
        if (!app() || !data(51, 0, check, sizeof(check)) || __builtin_memcmp(scr, check, sizeof(scr))) return false;
    }
    mode = {wide ? 4u : 1u, high};
    return true;
}

} // namespace blk::sunxi
