// vrtl: a CPU of an AArch64 machine: its thread and the exits of its guest
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vcpu.h"
#include "machine.h"

#include "hw/arm_el2.h"
#include "libc/stdio.h"

namespace vrtl::arm64 {

using namespace hw::arm;

void Vcpu::signal() {
    __atomic_add_fetch(&_signals, 1u, __ATOMIC_SEQ_CST);
    switch (__atomic_exchange_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST)) {
    case kGuest: _vm.kick(_index); break;
    case kIdle: futex_wake(_state); break;
    default: break;
    }
}

bool Vcpu::power_on(uint64_t pc, uint64_t x0) {
    {
        Guard guard(_start_mutex);
        if (running()) return false;
        _start_pc = pc, _start_x0 = x0;
        __atomic_store_n(&_start, true, __ATOMIC_SEQ_CST);
        __atomic_store_n(&_running, true, __ATOMIC_SEQ_CST);
    }
    signal();
    return true;
}

void Vcpu::wait(uint32_t seen, uint64_t ns) {
    __atomic_store_n(&_state, uint32_t{kIdle}, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) == seen) futex_wait(_state, kIdle, ns);
    __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST);
}

// The interrupt of the physical timer follows its output.
void Vcpu::set_timer(uint64_t now) {
    const bool high = (_physical_control & (kTimerEnable | kTimerMask)) == kTimerEnable && now >= _physical_at;
    if (high != _physical_high) _vm.set_irq(kPhysicalTimerPpi, _physical_high = high, _index);
}

// As the boot protocol of Linux and PSCI's CPU_ON want it: in EL1 with the MMU off and interrupts masked
void Vcpu::take_signals(abi::VmRun& r) {
    if (__atomic_load_n(&_start, __ATOMIC_SEQ_CST)) {
        abi::VmRegs regs{};
        {
            Guard guard(_start_mutex);
            regs.pc = _start_pc, regs.x[0] = _start_x0;
            __atomic_store_n(&_start, false, __ATOMIC_SEQ_CST);
        }
        regs.pstate = KRNL_SPSR_EL1H, regs.sctlr_el1 = KRNL_SCTLR_EL1;
        regs.mpidr_el1 = kMpidrRes1 | abi::vm_gic_affinity(_index);
        regs.cntvoff = _machine.count_offset();
        if (_vm.call(_ring, abi::kVmSetRegs, &regs, _index) != 0) _machine.stop(Stop::kError);
        r = abi::VmRun{};
        _physical_control = 0;
        set_timer(0);
    }
}

void Vcpu::work() {
    abi::VmRun r{};
    const uint64_t hz = _vm.caps().counter_hz;
    constexpr uint64_t kSecond = 1'000'000'000;
    uint32_t prev_signals = ~0u;
    while (!_machine.stopped()) {
        const uint32_t seen = __atomic_load_n(&_signals, __ATOMIC_SEQ_CST);
        if (__builtin_expect(seen != prev_signals, 0)) {
            take_signals(r);
            prev_signals = seen;
        }
        if (!__atomic_load_n(&_running, __ATOMIC_ACQUIRE)) {
            wait(seen, kNever);
            continue;
        }
        const bool timer_armed = (_physical_control & (kTimerEnable | kTimerMask)) == kTimerEnable;
        if (timer_armed) {
            const uint64_t now = count();
            set_timer(now);
            const uint64_t at = !_physical_high ? _physical_at : kNever;
            const uint64_t left = at > now ? at - now : 0;
            const uint64_t ns = at == kNever || left / hz >= kNever / kSecond ? kNever : left / hz * kSecond + left % hz * kSecond / hz;
            constexpr uint64_t kMostUs = 1'000'000;
            r.limit_us = ns == kNever ? 0 : static_cast<uint32_t>(ns / 1000u >= kMostUs ? kMostUs : ns / 1000u + 1u);
        } else {
            if (_physical_high) set_timer(0);
            r.limit_us = 0;
        }
        __atomic_store_n(&_state, uint32_t{kGuest}, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) != seen) {
            __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_RELEASE);
            continue;
        }
        const int32_t e = _vm.call(_ring, abi::kVmRun, &r, _index);
        __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_RELEASE);
        r.flags = 0;
        if (e != 0) {
            fprintf(stderr, "\r\nvrtl: the kernel cannot run CPU %u: error %d%s\r\n", _index, e, e == abi::kErrNoMem ? " (no memory left)" : "");
            return _machine.stop(Stop::kError);
        }
        if (!handle(r)) {
            const abi::VmExit& ex = r.exit;
            fprintf(stderr, "\r\nvrtl: CPU %u cannot go on at %llx: exit %u, syndrome %llx, address %llx, fault address %llx\r\n", _index,
                    static_cast<unsigned long long>(r.pc), ex.reason, static_cast<unsigned long long>(ex.esr),
                    static_cast<unsigned long long>(ex.mmio_gpa), static_cast<unsigned long long>(ex.far));
            return _machine.stop(Stop::kError);
        }
    }
}

bool Vcpu::handle(abi::VmRun& r) {
    const abi::VmExit& ex = r.exit;
    switch (ex.reason) {
    case abi::kVmExitIntr:
        return true;
    case abi::kVmExitVmmcall:
        firmware_call(r);
        return true;
    case abi::kVmExitMsr:
        return system_register(r);
    case abi::kVmExitMmio:
        if (!ex.mmio_size) return false;
        r.load = _machine.device(ex.mmio_gpa, ex.mmio_write, ex.mmio_size, ex.mmio_data);
        r.flags |= abi::kVmRunMmio;
        return true;
    default:
        return false;
    }
}

} // namespace vrtl::arm64
