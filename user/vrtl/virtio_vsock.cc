// vrtl: the VirtIO device for sockets between guest and host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_vsock.h"

namespace vrtl {

VirtioVsock::VirtioVsock(Vm& vm) : VirtioDevice(vm, {hw::kVirtioPciVendor, hw::kVirtioPciModern + hw::kVirtioIdVsock, hw::kVirtioIdVsock, 0x07, 0x80, 1}, 0, kQueues) {}

VirtioVsock::~VirtioVsock() {
    __atomic_store_n(&_stopping, true, __ATOMIC_SEQ_CST);
    _waker.wake();
    _thread.join();
}

void VirtioVsock::start() {
    if (_waker.open()) _thread.start<VirtioVsock, &VirtioVsock::work>(*this);
}

// running() is false already.
void VirtioVsock::reset() {
    Guard guard(_sockets_mutex);
    ++_resets;
    _sockets.reset();
    _waker.wake();
}

// Both return whether there is more to do at once.
bool VirtioVsock::transmit(Chain& chain) {
    Virtqueue& q = queue(kTransmit);
    Guard guard(q.mutex);
    const uint32_t limit = q.size;
    bool any = false;
    for (uint32_t count = 0; count < limit && running() && q.pop(_vm, chain); ++count, any = true) {
        hw::VirtioVsockHdr h{};
        if (chain.get(0, h)) _sockets.input(h, chain);
        q.put(_vm, chain.head(), 0);
    }
    if (any) {
        q.publish(_vm);
        if (running()) interrupt(kTransmit);
    }
    return running() && q.ask(_vm, true);
}

bool VirtioVsock::receive(Chain& chain) {
    Virtqueue& q = queue(kReceive);
    Guard guard(q.mutex);
    const uint32_t limit = q.size;
    bool any = false;
    bool stalled = false;
    for (uint32_t count = 0; count < limit && running() && _sockets.has_output() && q.pop(_vm, chain); ++count) {
        if (chain.writable() < sizeof(hw::VirtioVsockHdr)) {
            q.put(_vm, chain.head(), 0);
            any = true;
            continue;
        }
        const size_t n = _sockets.output(chain);
        if (n) q.put(_vm, chain.head(), n), any = true;
        else {
            q.unpop(1);
            stalled = true;
            break;
        }
    }
    if (any) {
        q.publish(_vm);
        if (running()) interrupt(kReceive);
    }
    return !stalled && running() && q.ask(_vm, true) && _sockets.has_output();
}

void VirtioVsock::work() {
    Chain chain;
    usr::Vec<pollfd> fds;
    bool wake_in = false;
    while (!__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) {
        _waker.clear(wake_in);
        wake_in = false;
        fds.clear();
        fds.push({_waker.fd(), POLLIN, 0});
        bool more = false;
        uint32_t seen = 0;
        {
            Guard guard(_sockets_mutex);
            seen = _resets;
            if (running()) {
                more = transmit(chain);
                more |= receive(chain);
                _sockets.add_fds(fds);
            }
        }
        if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) break;
        const bool polled = fds.size() > 1;
        const int r = poll(fds.data(), static_cast<nfds_t>(fds.size()), more ? 0 : -1);
        if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) break;
        if (r > 0) wake_in = (fds[0].revents & POLLIN) != 0;
        Guard guard(_sockets_mutex);
        if (r > 0 && polled && running() && seen == _resets) _sockets.service(fds.data() + 1);
    }
}

} // namespace vrtl
