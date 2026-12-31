// vrtl: the platform-level interrupt controller of a RISC-V machine, one context for the supervisor of each hart
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>
#include <vector>

namespace vrtl::riscv {

class Plic {
public:
    static constexpr uint32_t kSources = 64; // source 0 does not exist

    explicit Plic(uint32_t contexts) : _contexts(contexts) {}
    void set_level(uint32_t source, bool on);
    void io(uint32_t at, bool in, uint32_t& v); // a register of 32 bits
    bool output(uint32_t context) const;        // an enabled source above the threshold is pending

private:
    struct Context {
        uint64_t enabled = 0;
        uint32_t threshold = 0;
    };
    uint32_t best(const Context& c) const;

    uint32_t _priority[kSources]{};
    uint64_t _level = 0, _pending = 0, _claimed = 0;
    std::vector<Context> _contexts;
};

} // namespace vrtl::riscv
