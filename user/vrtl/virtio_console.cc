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
    size_t offset = 0;
    const uint32_t limit = q.size;
    uint32_t popped = 0;
    for (; offset < n && popped < limit && running() && q.pop(_vm, chain); ++popped) {
        const size_t rem = n - offset;
        const size_t put = rem < chain.writable() ? rem : chain.writable();
        if (put) chain.write(0, p + offset, put);
        q.put(_vm, chain.head(), put);
        offset += put;
    }
    if (!popped) return false;
    q.publish(_vm);
    interrupt(kRx);
    return true;
}

void VirtioConsole::drain_tx() {
    Virtqueue& q = queue(kTx);
    Guard g(q.mutex);
    Chain chain;
    bool wrote = false;
    const uint32_t limit = q.size;
    uint32_t popped = 0;
    for (; popped < limit && running() && q.pop(_vm, chain); ++popped) {
        chain.each(false, 0, chain.readable(), [&](const uint8_t* p, size_t len) {
            _console.write(p, len);
            wrote = true;
            return true;
        });
        q.put(_vm, chain.head(), 0);
    }
    if (popped) {
        q.publish(_vm);
        interrupt(kTx);
    }
    if (running()) (void)q.ask(_vm, true);
    if (wrote) _console.flush();
}

void VirtioConsole::notify(uint32_t queue_idx) {
    if (queue_idx == kTx) drain_tx();
}

} // namespace vrtl
