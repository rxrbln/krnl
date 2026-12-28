// vrtl: VirtIO Console PCI device (hvc0) bridged to the host Console
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_console.h"

#include "libc/string.h"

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

void VirtioConsole::reset() {
    {
        Guard g(queue(kRx).mutex);
        _rx_head = _rx_len = 0;
    }
    Guard g(queue(kTx).mutex);
}

void VirtioConsole::append_rx_locked(const uint8_t* p, size_t n) {
    const size_t tail = (_rx_head + _rx_len) % kMaxRxBuffer;
    const size_t first = kMaxRxBuffer - tail;
    const size_t n1 = n < first ? n : first;
    memcpy(_rx_buf + tail, p, n1);
    if (n > n1) memcpy(_rx_buf, p + n1, n - n1);
    _rx_len += n;
}

bool VirtioConsole::drain_rx_locked(Virtqueue& q) {
    if (!running() || !_rx_len) return false;
    const uint32_t limit = q.size;
    uint32_t popped = 0;
    do {
        while (_rx_len && popped < limit && running() && q.pop(_vm, _rx_chain)) {
            ++popped;
            const size_t avail = _rx_chain.writable();
            const size_t take = _rx_len < avail ? _rx_len : avail;
            if (take) {
                const size_t first = kMaxRxBuffer - _rx_head;
                const size_t n1 = take < first ? take : first;
                _rx_chain.write(0, _rx_buf + _rx_head, n1);
                if (take > n1) _rx_chain.write(n1, _rx_buf, take - n1);
                _rx_head = (_rx_head + take) % kMaxRxBuffer;
                _rx_len -= take;
            }
            q.put(_vm, _rx_chain.head(), take);
        }
    } while (_rx_len && popped < limit && running() && q.ask(_vm, true));
    if (popped) {
        q.publish(_vm);
        if (running()) interrupt(kRx);
    }
    if (_rx_len && running()) (void)q.ask(_vm, true);
    return popped != 0;
}

void VirtioConsole::drain_rx() {
    Virtqueue& q = queue(kRx);
    Guard g(q.mutex);
    (void)drain_rx_locked(q);
}

bool VirtioConsole::push_input(const uint8_t* p, size_t n) {
    if (!running() || !p || !n) return false;
    Virtqueue& q = queue(kRx);
    Guard g(q.mutex);
    if (!running()) return false;
    if (_rx_len) (void)drain_rx_locked(q);
    if (_rx_len) {
        if (n > kMaxRxBuffer - _rx_len) {
            if (running()) (void)q.ask(_vm, true);
            return false;
        }
        append_rx_locked(p, n);
        if (running() && q.ask(_vm, true)) (void)drain_rx_locked(q);
        return true;
    }
    size_t offset = 0;
    const uint32_t limit = q.size;
    uint32_t popped = 0;
    for (; offset < n && popped < limit && running() && q.pop(_vm, _rx_chain); ++popped) {
        const size_t rem = n - offset;
        const size_t put = rem < _rx_chain.writable() ? rem : _rx_chain.writable();
        if (put) _rx_chain.write(0, p + offset, put);
        q.put(_vm, _rx_chain.head(), put);
        offset += put;
    }
    if (popped) {
        q.publish(_vm);
        if (running()) interrupt(kRx);
    }
    if (offset == 0) {
        if (running()) (void)q.ask(_vm, true);
        return false;
    }
    if (offset < n) {
        const size_t rem = n - offset;
        const size_t keep = rem <= kMaxRxBuffer ? rem : kMaxRxBuffer;
        append_rx_locked(p + offset, keep);
        if (running() && q.ask(_vm, true)) (void)drain_rx_locked(q);
    }
    return true;
}

void VirtioConsole::drain_tx() {
    bool wrote = false;
    {
        Virtqueue& q = queue(kTx);
        Guard g(q.mutex);
        const uint32_t limit = q.size;
        uint32_t popped = 0;
        do {
            for (; popped < limit && running() && q.pop(_vm, _tx_chain); ++popped) {
                _tx_chain.each(false, 0, _tx_chain.readable(), [&](const uint8_t* p, size_t len) {
                    _console.write(p, len);
                    wrote = true;
                    return true;
                });
                q.put(_vm, _tx_chain.head(), 0);
            }
        } while (popped < limit && running() && q.ask(_vm, true));
        if (popped) {
            q.publish(_vm);
            if (running()) interrupt(kTx);
        }
        if (popped >= limit && running()) (void)q.ask(_vm, true);
    }
    if (wrote) _console.flush();
}

void VirtioConsole::notify(uint32_t queue_idx) {
    if (queue_idx == kTx) drain_tx();
    else if (queue_idx == kRx) drain_rx();
}

} // namespace vrtl
