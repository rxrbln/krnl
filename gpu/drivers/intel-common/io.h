// Intel GPU drivers: polled register access, timeouts and console log
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/util/wait.h"
#include "drivers/intel-xe/mmio.h"

namespace fb::intel {

constexpr uint32_t masked_en(uint32_t b) { return b << 16 | b; }
constexpr uint32_t masked_dis(uint32_t b) { return b << 16; }

struct Io {
    xe::Mmio mmio;
    xe::Sys sys;
    const char* tag = "";
    const char* status = "probe";

    [[nodiscard]] uint32_t rd(uint32_t reg) const { return mmio.rd(reg); }
    void wr(uint32_t reg, uint32_t v) const { mmio.wr(reg, v); }
    void rmw(uint32_t reg, uint32_t clr, uint32_t set) const { wr(reg, (rd(reg) & ~clr) | set); }

    template <class Cond> bool wait_for(Cond&& cond, uint32_t timeout_us) const { return gpu::wait_for(sys, cond, timeout_us); }
    bool wait(uint32_t reg, uint32_t mask, uint32_t val, uint32_t timeout_us) const {
        return wait_for([&] { return (rd(reg) & mask) == val; }, timeout_us);
    }

    void log(const char* a, uint64_t v = ~0ull, const char* b = nullptr, uint64_t w = ~0ull) const;
    bool fail(const char* why);
};

} // namespace fb::intel
