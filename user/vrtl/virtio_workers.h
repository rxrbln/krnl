// vrtl: VirtIO devices whose threads carry out several requests at once, of any queue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "virtio.h"

namespace vrtl {

class VirtioWorkers : public VirtioDevice {
protected:
    VirtioWorkers(Vm& vm, const PciId& id, uint64_t features, uint32_t queues, uint32_t threads = 4)
        : VirtioDevice(vm, id, features, queues), _threads(new Thread[threads]), _queue_active(new uint32_t[queues ? queues : 1u]{}), _thread_count(threads) {}
    ~VirtioWorkers() override {
        stop();
        delete[] _threads;
        delete[] _queue_active;
    }

    // Carries out a request and returns how many bytes it wrote.
    virtual size_t request(uint32_t queue, Chain& chain) = 0;
    void reset() override;
    void stop();
    uint32_t* doorbell_word() override { return &_doorbell; }

private:
    void start() override;
    void notify(uint32_t queue) override {
        if (queue < 64u) __atomic_or_fetch(&_notified[queue >> 5], uint32_t{1} << (queue & 31u), __ATOMIC_RELEASE);
        work_signal(1);
    }
    uint32_t work_count() const { return __atomic_load_n(&_doorbell, __ATOMIC_SEQ_CST); }
    void work_signal(uint32_t threads = 0);
    void work_wait(uint32_t seen);
    void work();
    bool take(uint32_t queue, Chain& chain);
    bool finish_and_take(uint32_t queue, uint16_t head, size_t written, Chain& next, uint32_t& pending);

    Thread* _threads;
    uint32_t* _queue_active;
    uint32_t _thread_count;
    alignas(4) uint32_t _doorbell = 0;
    uint32_t _waiting = 0;
    uint32_t _notified[2]{};
    uint32_t _idle = 0, _busy = 0, _worker_next = 0; // threads, requests, queue cursor
    bool _stopping = false;
};

} // namespace vrtl
