// vrtl: an IA-64 VT-i virtual CPU thread
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/vm.h"
#include "sync.h"
#include "vm.h"

#include <stdint.h>

namespace vrtl::ia64 {

class Machine;

class Vcpu {
public:
    Vcpu(Machine& machine, Vm& vm, uint32_t index);

    uint32_t index() const { return _index; }
    bool start();
    void join();
    void signal();
    void inject_vector(uint8_t vector);
    void wake_ap(uint64_t entry_iip);

private:
    static constexpr uint32_t kBusy = 0, kGuest = 1, kIdle = 2;

    void work();
    bool handle(abi::VmRun& r);
    void wait(uint32_t seen, uint64_t ns);

    Machine&    _machine;
    Vm&         _vm;
    uint32_t    _index = 0;
    abi::IoRing _ring{};
    Thread      _thread{};

    uint32_t    _state = kBusy;
    uint32_t    _signals = 0;
    bool        _running = false;
    bool        _halted = false;
    Mutex       _irq_mutex{};
    uint64_t    _pending_vecs[4]{};
    uint64_t    _start_iip = 0;
    bool        _has_start = false;
};

} // namespace vrtl::ia64
