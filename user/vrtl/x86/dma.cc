// vrtl: the two 8237A DMA controllers with the page registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dma.h"

namespace vrtl {

using namespace hw;

static bool is_page(uint16_t port) { return port >= kDmaPages && port < kDmaPages + kDmaPagePorts; }

bool Dma::has(uint16_t port) { return port < kDma1 + kDmaRegs || is_page(port) || (port >= kDma2 && port < kDma2 + kDmaRegs * 2u); }

void Dma::io(uint16_t port, bool in, uint8_t& v) {
    if (!has(port)) return;
    if (is_page(port)) {
        uint8_t& page = _pages[port - kDmaPages];
        if (in) v = page;
        else page = v;
        return;
    }
    const bool second = port >= kDma2;
    const uint32_t reg = second ? (port - kDma2) / 2u : port - kDma1;
    Controller& c = _controllers[second];
    Channel* const channels = _channels + (second ? kDmaPerController : 0u);
    if (reg < kDmaStatus) {
        Channel& ch = channels[reg / 2u];
        const bool count = reg & 1u, high = c.high;
        c.high = !high;
        if (in) {
            v = static_cast<uint8_t>((count ? ch.count : ch.address) >> (high ? 8 : 0));
        } else {
            uint16_t& base = count ? ch.base_count : ch.base;
            set_half(base, high, v);
            (count ? ch.count : ch.address) = base;
        }
        return;
    }
    if (in) {
        v = 0;
        if (reg == kDmaStatus) v = c.ended, c.ended = 0;
        return;
    }
    Channel& ch = channels[v % kDmaPerController];
    switch (reg) {
    case kDmaMask: ch.masked = v & kDmaMaskSet; break;
    case kDmaMode: ch.mode = v; break;
    case kDmaClearFlipFlop: c.high = false; break;
    case kDmaReset:
        c = {};
        for (uint32_t i = 0; i < kDmaPerController; ++i) channels[i].masked = true;
        break;
    case kDmaClearMask:
    case kDmaMaskAll:
        for (uint32_t i = 0; i < kDmaPerController; ++i) channels[i].masked = reg == kDmaMaskAll && (v >> i & 1u);
        break;
    default: break;
    }
}

uint32_t Dma::move(uint32_t channel, uint8_t* bytes, uint32_t units, uint8_t direction) {
    if (channel >= kDmaChannels || !units || !bytes) return 0;
    Channel& ch = _channels[channel];
    const uint32_t unit = channel < kDmaPerController ? 1 : 2;
    const uint32_t page = _pages[kDmaPage[channel] - kDmaPages] & (unit == 2 ? 0xFEu : 0xFFu);
    uint32_t done = 0;
    while (done < units && !ch.masked && (ch.mode & (kDmaModeRead | kDmaModeWrite)) == direction) {
        const bool down = (ch.mode & kDmaModeDown) != 0;
        const uint32_t until_end = uint32_t{ch.count} + 1u;
        uint32_t chunk = units - done;
        if (chunk > until_end) chunk = until_end;
        if (down) {
            chunk = 1u;
        } else {
            const uint32_t until_wrap = 0x10000u - ch.address;
            if (chunk > until_wrap) chunk = until_wrap;
        }
        const uint64_t gpa = (uint64_t{page} << 16) + uint64_t{ch.address} * unit;
        uint8_t* memory = _vm.at(gpa, uint64_t{chunk} * unit);
        if (!memory && chunk > 1u) {
            chunk = 1u;
            memory = _vm.at(gpa, unit);
        }
        const uint32_t chunk_bytes = chunk * unit;
        if (direction == kDmaModeRead) {
            if (memory) __builtin_memcpy(bytes, memory, chunk_bytes);
            else __builtin_memset(bytes, 0xFF, chunk_bytes);
            bytes += chunk_bytes;
        } else {
            if (memory && !(_vm.has_shown() && _vm.is_readonly_shown(gpa, chunk_bytes))) {
                __builtin_memcpy(memory, bytes, chunk_bytes);
                if (_write_hook) _write_hook(_write_ctx, gpa, chunk_bytes);
            }
            bytes += chunk_bytes;
        }
        ch.address = static_cast<uint16_t>(down ? ch.address - 1u : ch.address + chunk);
        done += chunk;
        const bool hit_end = chunk == until_end;
        ch.count = static_cast<uint16_t>(ch.count - chunk);
        if (!hit_end) continue;
        _controllers[channel / kDmaPerController].ended |= static_cast<uint8_t>(1u << channel % kDmaPerController);
        if (ch.mode & kDmaModeAuto) ch.address = ch.base, ch.count = ch.base_count;
        else ch.masked = true;
    }
    return done;
}

} // namespace vrtl
