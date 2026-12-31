// vrtl: a hart of a RISC-V machine, with its thread and the SBI its supervisor calls
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"
#include "sync.h"
#include "vm.h"

namespace vrtl::riscv {

class Machine;

class Hart {
public:
    Hart(Machine& machine, Vm& vm, uint32_t index) : _machine(machine), _vm(vm), _index(index) { usr::ring_init(_ring); }

    bool start() { return _thread.start<Hart, &Hart::work>(*this); }
    void join() { _thread.join(); }

    // From any thread
    void signal(); // something has changed that it has to look at
    void set_external(bool on);
    void send_soft();
    bool power_on(uint64_t pc, uint64_t a1); // false if it runs
    bool running() const { return __atomic_load_n(&_running, __ATOMIC_SEQ_CST); }
    // Two-phase SMP fence: begin_fence() kicks all target harts in parallel, then wait_fence() joins them.
    uint32_t begin_fence(Hart& caller);
    void wait_fence(uint32_t want, Hart& caller);
    void fence(Hart& caller) { wait_fence(begin_fence(caller), caller); }

    static uint64_t time() { // the counter that the guest reads as well
        uint64_t t;
        asm volatile("rdtime %0" : "=r"(t));
        return t;
    }

private:
    enum State : uint32_t { kBusy, kGuest, kIdle };

    void work();
    void wait(uint32_t seen, uint64_t ns);
    void take_signals(abi::VmRun& r);
    bool handle(abi::VmRun& r);
    void sbi(abi::VmRun& r);
    template <class F> void each_hart(uint64_t mask, uint64_t base, F f);

    Machine& _machine;
    Vm& _vm;
    uint32_t _index;
    abi::IoRing _ring;
    Thread _thread;
    uint32_t _state = kBusy, _signals = 0;
    bool _running = false, _waits = false; // _waits: in WFI
    bool _external = false, _soft = false, _start = false;
    uint32_t _fences = 0, _fenced = 0; // asked for, and answered
    bool _flush = false;               // answered while it waited for another hart
    Mutex _start_mutex;
    uint64_t _start_pc = 0, _start_a1 = 0;
    uint64_t _timer = kNever; // of time(): its interrupt is pending from then on
};

} // namespace vrtl::riscv
