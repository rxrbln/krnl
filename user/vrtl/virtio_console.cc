// vrtl: VirtIO Console PCI device (hvc0) bridged to the host Console
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_console.h"

namespace vrtl {

namespace {
constexpr uint16_t kVirtioIdConsole = 3, kVirtioPciConsole = 0x1043;
constexpr uint64_t kFeatSize = 1ull << 0;
} // namespace

VirtioConsole::VirtioConsole(Vm& vm, Console& console)
    : VirtioDevice(vm, {hw::kVirtioPciVendor, kVirtioPciConsole, kVirtioIdConsole, 0x07, 0x80}, kFeatSize, 2), _console(console) {}

const uint8_t* VirtioConsole::config(size_t& size) const {
    size = sizeof(_cfg);
    return reinterpret_cast<const uint8_t*>(&_cfg);
}

bool VirtioConsole::push_input(const uint8_t* p, size_t n) {
    if (!running() || !n) return false;
    Virtqueue& q = queue(kRx);
    Guard g(q.mutex);
    Chain chain;
    if (!q.pop(_vm, chain)) return false;
    const size_t put = n < chain.writable() ? n : chain.writable();
    chain.write(0, p, put);
    q.push(_vm, chain, put);
    interrupt(kRx);
    return true;
}

void VirtioConsole::drain_tx() {
    Virtqueue& q = queue(kTx);
    Guard g(q.mutex);
    Chain chain;
    bool wrote = false;
    while (q.pop(_vm, chain)) {
        chain.each(false, 0, chain.readable(), [&](const uint8_t* p, size_t len) {
            _console.write(p, len);
            wrote = true;
            return true;
        });
        q.push(_vm, chain, 0);
        interrupt(kTx);
    }
    if (wrote) _console.flush();
}

void VirtioConsole::notify(uint32_t queue_idx) {
    if (queue_idx == kTx) drain_tx();
}

} // namespace vrtl
