// vrtl: IA-64 VT-i vCPU run loop, interrupt injection, and PAL/SAL/MMIO exit handling
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vcpu.h"
#include "firmware.h"
#include "machine.h"

#include "hw/ia64_vti.h"
#include "libc/stdio.h"

namespace vrtl::ia64 {

Vcpu::Vcpu(Machine& machine, Vm& vm, uint32_t index) : _machine(machine), _vm(vm), _index(index) {
    _running = (index == 0);
}

bool Vcpu::start() {
    usr::ring_init(_ring);
    return _thread.start<Vcpu, &Vcpu::work>(*this);
}

void Vcpu::join() { _thread.join(); }

void Vcpu::signal() {
    __atomic_add_fetch(&_signals, 1u, __ATOMIC_SEQ_CST);
    switch (__atomic_exchange_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST)) {
    case kGuest: _vm.kick(_index); break;
    case kIdle:  futex_wake(_state); break;
    default: break;
    }
}

void Vcpu::inject_vector(uint8_t vector) {
    if (vector < 16u && vector != 2u) return;
    {
        Guard guard(_irq_mutex);
        _pending_vecs[vector >> 6] |= (1ULL << (vector & 63u));
        _halted = false;
    }
    signal();
}

void Vcpu::wake_ap(uint64_t entry_iip) {
    {
        Guard guard(_irq_mutex);
        _start_iip = entry_iip;
        _has_start = true;
        _running = true;
        _halted = false;
    }
    signal();
}

void Vcpu::wait(uint32_t seen, uint64_t ns) {
    __atomic_store_n(&_state, uint32_t{kIdle}, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) == seen) futex_wait(_state, kIdle, ns);
    __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST);
}

void Vcpu::work() {
    abi::VmRun r{};
    const bool irqchip = _vm.irqchip();
    uint32_t prev_signals = ~0u;
    bool run_now = false;
    bool halted = false;
    while (!_machine.stopped()) {
        const uint32_t seen = __atomic_load_n(&_signals, __ATOMIC_SEQ_CST);
        uint8_t vec = 0;
        if (!irqchip || seen != prev_signals || !run_now || __atomic_load_n(&_halted, __ATOMIC_RELAXED)) {
            Guard guard(_irq_mutex);
            if (_has_start) {
                abi::VmRegs regs{};
                if (_vm.call(_ring, abi::kVmGetRegs, &regs, _index) == 0) {
                    regs.iip = _start_iip & ~0xFULL;
                    regs.vpsr = hw::ia64_vti::kPsrBn;
                    regs.lid = static_cast<uint64_t>(_index) << 24;
                    _vm.call(_ring, abi::kVmSetRegs, &regs, _index);
                }
                _has_start = false;
            }
            run_now = _running;
            halted = _halted;
            for (int w = 3; w >= 0; --w) {
                if (_pending_vecs[w]) {
                    const int bit = 63 - __builtin_clzll(_pending_vecs[w]);
                    _pending_vecs[w] &= ~(1ULL << bit);
                    vec = static_cast<uint8_t>(w * 64 + bit);
                    halted = false;
                    _halted = false;
                    break;
                }
            }
            prev_signals = seen;
        }

        if (!run_now || halted) {
            // Wake periodically (10 ms) if halted so timer interrupts (cr.itm) can fire
            wait(seen, halted ? 10'000'000ULL : ~0ULL);
            if (halted) {
                Guard guard(_irq_mutex);
                _halted = false;
                halted = false;
            }
            continue;
        }

        if (vec != 0) {
            r.flags |= abi::kVmRunIrqs;
            r.irq_set |= abi::kVmIrqExt;
            r.irq_vector = vec;
        }
        r.limit_us = irqchip ? 0u : 10'000u;

        __atomic_store_n(&_state, uint32_t{kGuest}, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) != seen) {
            __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_RELEASE);
            continue;
        }
        const int32_t e = _vm.call(_ring, abi::kVmRun, &r, _index);
        __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_RELEASE);
        r.flags = 0;
        r.irq_set = 0;
        r.irq_clear = 0;
        r.irq_vector = 0;

        if (e != 0) {
            fprintf(stderr, "\r\nvrtl: cannot run IA-64 vCPU %u: error %d\r\n", _index, e);
            _machine.stop(Stop::kError);
            return;
        }
        if (!handle(r)) {
            const abi::VmExit& ex = r.exit;
            fprintf(stderr, "\r\nvrtl: IA-64 vCPU %u stopped at iip=0x%llx ipsr=0x%llx: exit=%u vec=0x%llx ifa=0x%llx isr=0x%llx iim=0x%llx\r\n",
                    _index, static_cast<unsigned long long>(ex.iip), static_cast<unsigned long long>(ex.ipsr),
                    ex.reason, static_cast<unsigned long long>(ex.vector), static_cast<unsigned long long>(ex.ifa),
                    static_cast<unsigned long long>(ex.isr), static_cast<unsigned long long>(ex.iim));
            _machine.stop(Stop::kError);
            return;
        }
    }
}

bool Vcpu::handle(abi::VmRun& r) {
    const abi::VmExit& ex = r.exit;
    switch (ex.reason) {
    case abi::kVmExitIntr:
        return true;
    case abi::kVmExitHlt: {
        Guard guard(_irq_mutex);
        _halted = true;
        return true;
    }
    case abi::kVmExitShutdown:
        _machine.stop(Stop::kPowerOff);
        return true;
    case abi::kVmExitVmmcall: {
        const uint64_t hz = _vm.caps().counter_hz ? _vm.caps().counter_hz : 1000000000ULL;
        if (ex.iim == abi::kIa64BreakPalCall || ex.iim == abi::kIa64BreakLinuxSyscall) {
            if (Firmware::handle_pal(r, _index, hz)) {
                Guard guard(_irq_mutex);
                _halted = true;
            }
            return true;
        }
        if (ex.iim == abi::kIa64BreakSalCall) {
            Firmware::handle_sal(r, _machine.pci(), hz);
            return true;
        }
        if (ex.iim == abi::kIa64BreakVmmCall) {
            _machine.stop(r.gr[0] == 1u ? Stop::kReset : Stop::kPowerOff);
            return true;
        }
        return false;
    }
    case abi::kVmExitMmio:
        if (!ex.mmio_size) return false;
        r.load = _machine.device(ex.mmio_gpa, ex.mmio_write != 0, ex.mmio_size, ex.mmio_data);
        r.flags |= abi::kVmRunMmio;
        return true;
    default:
        return false;
    }
}

} // namespace vrtl::ia64
