// vrtl: the two 8237A DMA controllers with the page registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hw/i8237.h"
#include "vm.h"

namespace vrtl {

class Dma {
public:
    explicit Dma(Vm& vm) : _vm(vm) {}
    using WriteHook = void (*)(void*, uint64_t gpa, uint64_t bytes);
    void set_write_hook(WriteHook fn, void* ctx) { _write_hook = fn, _write_ctx = ctx; }
    static bool has(uint16_t port);
    static bool is_clear_flipflop(uint16_t port, bool in) {
        return !in && (port == hw::kDma1 + hw::kDmaClearFlipFlop || port == hw::kDma2 + hw::kDmaClearFlipFlop * 2u);
    }
    static bool affects_channel(uint16_t port, bool in, uint32_t ch) {
        if (ch >= hw::kDmaChannels) return false;
        if (port >= hw::kDmaPages && port < hw::kDmaPages + hw::kDmaPagePorts) return !in && port == hw::kDmaPage[ch];
        const bool second = port >= hw::kDma2;
        if (second != (ch >= hw::kDmaPerController)) return false;
        const uint32_t reg = second ? (port - hw::kDma2) / 2u : port - hw::kDma1;
        if (reg < hw::kDmaStatus) return reg / 2u == (ch % hw::kDmaPerController);
        if (in) return reg == hw::kDmaStatus;
        return reg != hw::kDmaClearFlipFlop;
    }
    void io(uint16_t port, bool in, uint8_t& v);

    // A device moves up to `units` bytes, or words on channels 5-7, from or to memory. Returns how many: fewer at the end of
    // the transfer, and none while the channel is masked or goes the other way.
    uint32_t read(uint32_t channel, void* to, uint32_t units) { return move(channel, static_cast<uint8_t*>(to), units, hw::kDmaModeRead); }
    uint32_t write(uint32_t channel, const void* from, uint32_t units) { return move(channel, static_cast<uint8_t*>(const_cast<void*>(from)), units, hw::kDmaModeWrite); }

private:
    struct Channel {
        uint16_t base = 0, address = 0, base_count = 0, count = 0;
        uint8_t mode = 0;
        bool masked = true;
    };
    struct Controller {
        bool high = false; // the next byte of an address or a count
        uint8_t ended = 0;
    };
    uint32_t move(uint32_t channel, uint8_t* bytes, uint32_t units, uint8_t direction);
    static void set_half(uint16_t& v, bool high, uint8_t b) { v = static_cast<uint16_t>(high ? (v & 0xFFu) | b << 8 : (v & 0xFF00u) | b); }

    Vm& _vm;
    WriteHook _write_hook = nullptr;
    void* _write_ctx = nullptr;
    Channel _channels[hw::kDmaChannels];
    Controller _controllers[2];
    uint8_t _pages[hw::kDmaPagePorts] = {};
};

} // namespace vrtl
