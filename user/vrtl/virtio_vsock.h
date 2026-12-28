// vrtl: the VirtIO device for sockets between guest and host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "vsock.h"

namespace vrtl {

class VirtioVsock : public VirtioDevice {
public:
    explicit VirtioVsock(Vm& vm);
    ~VirtioVsock() override;

    Vsock& sockets() { return _sockets; } // until the machine runs

private:
    enum : uint32_t { kReceive, kTransmit, kEvents, kQueues };

    const uint8_t* config(size_t& size) const override {
        size = sizeof(_cid);
        return reinterpret_cast<const uint8_t*>(&_cid);
    }
    void start() override;
    void activate() override { _waker.wake(); }
    void notify(uint32_t /*queue*/) override { _waker.wake(); }
    void reset() override;

    void work();
    bool transmit(Chain& chain);
    bool receive(Chain& chain);

    uint64_t _cid = Vsock::kGuest;
    Thread _thread;
    Waker _waker;
    Mutex _sockets_mutex; // before those of the queues
    uint32_t _resets = 0;
    bool _stopping = false;
    Vsock _sockets;
};

} // namespace vrtl
