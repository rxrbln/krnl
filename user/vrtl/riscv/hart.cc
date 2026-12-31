// vrtl: a hart of a RISC-V machine: its thread and the exits of its guest
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hart.h"
#include "machine.h"

#include "libc/stdio.h"

namespace vrtl::riscv {

void Hart::signal() {
    __atomic_add_fetch(&_signals, 1u, __ATOMIC_SEQ_CST);
    switch (__atomic_exchange_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST)) {
    case kGuest: _vm.kick(_index); break;
    case kIdle: futex_wake(_state); break;
    default: break;
    }
}

void Hart::set_external(bool on) {
    if (__atomic_exchange_n(&_external, on, __ATOMIC_SEQ_CST) != on) signal();
}

void Hart::send_soft() {
    __atomic_store_n(&_soft, true, __ATOMIC_SEQ_CST);
    signal();
}

bool Hart::power_on(uint64_t pc, uint64_t a1) {
    {
        Guard guard(_start_mutex);
        if (running()) return false;
        _start_pc = pc, _start_a1 = a1;
        __atomic_store_n(&_start, true, __ATOMIC_SEQ_CST);
        __atomic_store_n(&_running, true, __ATOMIC_SEQ_CST);
    }
    signal();
    return true;
}

uint32_t Hart::begin_fence(Hart& caller) {
    const uint32_t want = __atomic_add_fetch(&_fences, 1u, __ATOMIC_SEQ_CST);
    if (this != &caller) signal();
    return want;
}

void Hart::wait_fence(uint32_t want, Hart& caller) {
    if (this == &caller) return;
    constexpr uint64_t kPollNs = 100'000;
    for (;;) {
        const uint32_t cur = __atomic_load_n(&_fenced, __ATOMIC_SEQ_CST);
        if (static_cast<int32_t>(cur - want) >= 0 || _machine.stopped()) break;
        // Two harts may wait for each other: the caller acknowledges here, and flushes when it runs again
        const uint32_t own = __atomic_load_n(&caller._fences, __ATOMIC_SEQ_CST);
        if (own != caller._fenced) {
            caller._flush = true;
            __atomic_store_n(&caller._fenced, own, __ATOMIC_SEQ_CST);
            futex_wake(caller._fenced);
        }
        futex_wait(_fenced, cur, kPollNs);
    }
}

void Hart::wait(uint32_t seen, uint64_t ns) {
    __atomic_store_n(&_state, uint32_t{kIdle}, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) == seen) futex_wait(_state, kIdle, ns);
    __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST);
}

void Hart::take_signals(abi::VmRun& r) {
    if (__atomic_load_n(&_start, __ATOMIC_SEQ_CST)) {
        abi::VmRegs regs{};
        {
            Guard guard(_start_mutex);
            regs.pc = _start_pc, regs.x[10] = _index, regs.x[11] = _start_a1, regs.supervisor = 1;
            __atomic_store_n(&_start, false, __ATOMIC_SEQ_CST);
        }
        if (_vm.call(_ring, abi::kVmSetRegs, &regs, _index) != 0) _machine.stop(Stop::kError);
        r = abi::VmRun{};
        _timer = kNever, _waits = false;
    }
    const uint32_t fences = __atomic_load_n(&_fences, __ATOMIC_SEQ_CST);
    if (fences != _fenced || _flush) {
        r.flags |= abi::kVmRunFlush;
        _flush = false;
        __atomic_store_n(&_fenced, fences, __ATOMIC_SEQ_CST);
        futex_wake(_fenced);
    }
    r.flags |= abi::kVmRunIrqs;
    const bool external = __atomic_load_n(&_external, __ATOMIC_SEQ_CST);
    r.irq_set = (r.irq_set & ~abi::kVmIrqExt) | (external ? abi::kVmIrqExt : 0);
    r.irq_clear = (r.irq_clear & ~abi::kVmIrqExt) | (external ? 0 : abi::kVmIrqExt);
    if (__atomic_exchange_n(&_soft, false, __ATOMIC_SEQ_CST)) r.irq_set |= abi::kVmIrqSoft;
}

void Hart::work() {
    abi::VmRun r{};
    const uint64_t hz = _vm.caps().counter_hz;
    uint32_t prev_signals = ~0u;
    while (!_machine.stopped()) {
        const uint32_t seen = __atomic_load_n(&_signals, __ATOMIC_SEQ_CST);
        if (__builtin_expect(seen != prev_signals || _flush, 0)) {
            take_signals(r);
            prev_signals = seen;
        }
        if (!__atomic_load_n(&_running, __ATOMIC_ACQUIRE)) {
            wait(seen, kNever);
            continue;
        }
        uint64_t ns = kNever;
        if (_timer != kNever) {
            const uint64_t now = time();
            if (now >= _timer) {
                r.flags |= abi::kVmRunIrqs;
                r.irq_set |= abi::kVmIrqTimer;
            } else {
                const uint64_t left = _timer - now; // split so no part overflows
                ns = left / hz * 1'000'000'000u + left % hz * 1'000'000'000u / hz;
            }
        }
        if (_waits && !(((r.sip & ~r.irq_clear) | r.irq_set) & r.sie)) {
            wait(seen, ns);
            continue;
        }
        _waits = false;
        constexpr uint64_t kMostUs = 1'000'000;
        r.limit_us = ns == kNever ? 0 : static_cast<uint32_t>(ns / 1000u >= kMostUs ? kMostUs : ns / 1000u + 1u);
        __atomic_store_n(&_state, uint32_t{kGuest}, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) != seen) {
            __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_RELEASE);
            continue;
        }
        const int32_t e = _vm.call(_ring, abi::kVmRun, &r, _index);
        __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_RELEASE);
        r.flags = 0, r.irq_set = r.irq_clear = 0;
        if (e != 0) {
            fprintf(stderr, "\r\nvrtl: the kernel cannot run hart %u: error %d%s\r\n", _index, e, e == abi::kErrNoMem ? " (no memory left)" : "");
            return _machine.stop(Stop::kError);
        }
        if (!handle(r)) {
            const abi::VmExit& ex = r.exit;
            fprintf(stderr, "\r\nvrtl: hart %u cannot go on at %llx: exit %u, cause %llx, tval %llx, address %llx, instruction %llx\r\n", _index,
                    static_cast<unsigned long long>(r.pc), ex.reason, static_cast<unsigned long long>(ex.cause),
                    static_cast<unsigned long long>(ex.tval), static_cast<unsigned long long>(ex.mmio_gpa),
                    static_cast<unsigned long long>(ex.tinst));
            return _machine.stop(Stop::kError);
        }
    }
}

bool Hart::handle(abi::VmRun& r) {
    const abi::VmExit& ex = r.exit;
    switch (ex.reason) {
    case abi::kVmExitIntr:
        return true;
    case abi::kVmExitHlt:
        _waits = true;
        return true;
    case abi::kVmExitVmmcall:
        sbi(r);
        return true;
    case abi::kVmExitMmio:
        if (!ex.mmio_size) return false;
        r.load = _machine.device(ex.mmio_gpa, ex.mmio_write, ex.mmio_size, ex.mmio_data);
        r.flags |= abi::kVmRunMmio;
        return true;
    default:
        return false;
    }
}

} // namespace vrtl::riscv
