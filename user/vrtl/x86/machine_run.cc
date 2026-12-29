// vrtl: the loops of a machine: one thread for DOS, a thread for each CPU of others
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"

#include "hw/x86_regs.h"
#include "libc/poll.h"
#include "libc/stdio.h"

namespace vrtl {

static uint64_t min(uint64_t a, uint64_t b) { return a < b ? a : b; }

void Machine::stop(Stop why) {
    Stop none = Stop::kNone;
    if (!__atomic_compare_exchange_n(&_stop, &none, why, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST) || !_apic) return;
    for (Cpu* c : _cpus) c->signal();
    _waker.wake();
}

Machine::Stop Machine::run() {
    _tsc_khz = measure_tsc_khz();
    _clock.start(_tsc_khz);
    _pics.set_level(_pci.level_irqs());
    _apic ? run_cpus() : run_alone();
    if (_sound) _sound->stop_worker();
    flush_output();
    return _stop;
}

void Machine::flush_output() {
    Guard guard(_mutex);
    _uart.flush();
    _console.flush();
}

// --- DOS, in this thread ---

void Machine::take_input(int ms) {
    // The guest may not have read what came before; DOS reads a file or pipe itself.
    const bool input = !_console.at_end() && _console.is_terminal(), typing = input && _firmware->room(*this);
    if (!typing) {
        if (!ms) return;
        constexpr int kFullMs = 100;
        if (input && !_console.waits(0)) {
            _console.waits(ms);
            return;
        }
        if (input && (ms < 0 || ms > kFullMs)) ms = kFullMs;
        poll(nullptr, 0, ms);
        return;
    }
    if (!_console.waits(ms)) return;
    for (int c = 0; _firmware->room(*this) && (c = _console.read(0)) >= 0;) _firmware->type(*this, static_cast<uint8_t>(c));
    if (_console.quit()) stop(Stop::kQuit);
}

void Machine::show_frame(uint64_t now, bool force_poll) {
    if (_screen && !_vga.graphics() && !_vga.text_active() && (force_poll || now >= _next_text_poll)) {
        _vga.poll_text(_vm);
        _next_text_poll = now + kFrameNs;
    }
    if (!screen_shown()) {
        if (_next_frame != kNever) {
            _screen->hide();
            _next_frame = kNever;
        }
        return;
    }
    if (_next_frame != kNever && now < _next_frame) return;
    _screen->frame(*this, now);
    if (!screen_shown()) {
        _next_frame = kNever;
        return;
    }
    const uint64_t step = frame_interval_ns();
    if (_next_frame == kNever) {
        _next_frame = now + step;
    } else {
        _next_frame += step;
        if (_next_frame + step <= now) _next_frame = now + step;
    }
}

// HLT: until an interrupt comes.
void Machine::wait() {
    flush_output();
    for (uint64_t now = now_ns(); !stopped(); now = now_ns()) {
        show_frame(now, true);
        uint64_t due = 0;
        if (tick(now, due)) return;
        due = min(due, _next_frame);
        const int ms = due == kNever ? (_console.at_end() ? 1000 : -1) : due <= now ? 0 : static_cast<int>((due - now + 999'999u) / 1'000'000u);
        take_input(ms);
    }
}

void Machine::run_alone() {
    Cpu& cpu = *_cpus[0];
    if (_firmware && _firmware->linux_user()) {
        abi::x86::VmRun r{};
        while (!stopped()) {
            r.limit_us = _firmware->user_run_limit_us();
            if (!cpu.run(r)) {
                cpu.flush_regs();
                return stop(Stop::kError);
            }
            r.flags = 0, r.event = 0;
            if (r.exit.reason == abi::kVmExitIntr && r.limit_us) {
                abi::x86::VmRegs regs{};
                if (!cpu.get_regs(regs) || (_firmware->user_timer(regs) && !cpu.set_regs(regs))) {
                    cpu.flush_regs();
                    return stop(Stop::kError);
                }
            }
            if (!cpu.handle(r, kNever) && !stopped()) {
                cpu.report(r);
                cpu.flush_regs();
                return stop(Stop::kError);
            }
        }
        cpu.flush_regs();
        return;
    }
    _next_frame = kNever;
    const bool vm86 = !_vm.software() && _vm.caps().backend == abi::kVmBackendVm86;
    uint64_t next_input = _console.is_terminal() && !_console.at_end() ? 0 : kNever;
    uint64_t now = now_ns();
    uint64_t cycle_origin = now, cycle_total = 0;
    abi::x86::VmRun r{};
    while (!stopped()) {
        if (!now) now = now_ns();
        if (_cycles_per_ms) {
            cycle_total += cpu.interpreter().take_executed();
            const uint64_t target_ns = cycle_origin + (cycle_total * 1'000'000ull) / _cycles_per_ms;
            if (target_ns > now + 500'000u) {
                const uint64_t sleep_ms = (target_ns - now) / 1'000'000u;
                poll(nullptr, 0, static_cast<int>(sleep_ms > 10u ? 10u : sleep_ms));
                now = 0;
                continue;
            }
            if (now > target_ns + 50'000'000u) cycle_origin = now, cycle_total = 0;
        }
        if (now >= next_input) {
            flush_output();
            take_input(0);
            next_input = _console.is_terminal() && !_console.at_end() ? now + kInputNs : kNever;
        }
        show_frame(now);
        uint64_t until = 0;
        if (tick(now, until)) {
            if (!r.exit.irq_ready || (r.event & abi::x86::kVmEventValid)) r.flags |= abi::x86::kVmRunIrqWindow;
            else if (const int32_t vec = pic_ack(); vec >= 0) {
                const uint32_t vector = static_cast<uint32_t>(vec);
                if (!cpu.interrupt(r, vector)) r.event = abi::x86::kVmEventIrq | vector;
            }
        }
        until = min(until, min(next_input, _next_frame));
        const bool dpmi_pm = _firmware && _firmware->protected_mode();
        if (_firmware && !dpmi_pm) _dpmi_int31_hooked = _firmware->takes(0x31u);
        // On VM86 ring-3 (user32) with interrupts off and a pending IRQ, the CPU would not tell about a POPF that opens them.
        if (vm86 && dpmi_pm && !r.exit.irq_ready && (r.flags & abi::x86::kVmRunIrqWindow)) {
            abi::x86::VmRegs regs{};
            if (!cpu.get_regs(regs)) {
                cpu.flush_regs();
                return stop(Stop::kError);
            }
            if (r.flags & abi::x86::kVmRunGprs) regs.rax = r.rax, regs.rbx = r.rbx, regs.rcx = r.rcx, regs.rdx = r.rdx, regs.rip = r.rip;
            if (cpu.interpreter().run(until, true, &regs)) {
                r.exit.irq_ready = cpu.interpreter().if_flag() ? 1u : 0u;
                r.flags &= ~(abi::x86::kVmRunIrqWindow | abi::x86::kVmRunGprs);
                now = 0;
                continue;
            }
        }
        if (vm86 && _firmware) {
            if (!dpmi_pm) {
                if (_firmware->takes(0x1Cu) || _firmware->takes(0x23u) || _firmware->takes(0x24u)) {
                    r.flags |= abi::x86::kVmRunTrapDpmiInts;
                }
            } else if (!_dpmi_int31_hooked && !(r.flags & abi::x86::kVmRunIrqWindow)) {
                r.flags |= abi::x86::kVmRunFastDpmiInt31;
            }
        }
        if (until > now) {
            const uint64_t dt = until - now;
            if (dt <= 0xFFFFFFFFull) {
                r.limit_us = static_cast<uint32_t>(dt) / 1000u + 1u;
            } else {
                const uint64_t us = dt / 1000u + 1u;
                r.limit_us = us > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(us);
            }
        } else {
            r.limit_us = 1u;
        }
        if (!cpu.run(r)) {
            cpu.flush_regs();
            return stop(Stop::kError);
        }
        r.flags = 0;
        r.event = 0;
        now = now_ns();
        if (!cpu.handle(r, until, now)) {
            cpu.report(r);
            cpu.flush_regs();
            return stop(Stop::kError);
        }
        if (cpu.take_halt() && !stopped()) {
            wait();
            now = 0;
        }
    }
    cpu.flush_regs();
}

// --- Threads for the CPUs, this one for the console ---

void Machine::run_cpus() {
    if (!_waker.open()) return stop(Stop::kError);
    for (size_t i = 0; i < _pci.size(); ++i) _pci[i].start();
    for (Cpu* c : _cpus) c->lapic().set_tsc_khz(_tsc_khz);
    if (_vm.irqchip()) {
        // Park APs in in-kernel wait-for-SIPI so BSP's in-kernel INIT/SIPI wakes them directly.
        for (size_t i = 1; i < _cpus.size(); ++i) {
            const uint64_t addr = hw::kMsiAddress | (static_cast<uint64_t>(i & 0xFFu) << hw::kMsiDestShift);
            const uint32_t data = static_cast<uint32_t>(hw::kApicInit) << hw::kApicModeShift;
            (void)_vm.msi(addr, data);
        }
    }
    for (size_t i = _cpus.size(); i-- > 0;) {
        if (!_cpus[i]->start()) {
            fprintf(stderr, "vrtl: no thread for a CPU\r\n");
            stop(Stop::kError);
        } else if (i > 0 && _vm.irqchip()) {
            _cpus[i]->startup(0);
        }
    }
    while (!stopped()) {
        bool typing = false;
        {
            Guard guard(_mutex);
            typing = _uart.room() != 0 && !_console.at_end();
            _full = !typing;
        }
        pollfd fds[] = {{_waker.fd(), POLLIN, 0}, {0, POLLIN, 0}};
        poll(fds, typing ? 2 : 1, -1);
        _waker.clear((fds[0].revents & POLLIN) != 0);
        const int c = typing && fds[1].revents ? _console.read(0) : -1;
        if (_console.quit()) stop(Stop::kQuit);
        Guard guard(_mutex);
        if (c >= 0) {
            _uart.receive(static_cast<uint8_t>(c));
            update_lines();
        }
        _uart.flush();
    }
    for (Cpu* c : _cpus) c->join();
}

} // namespace vrtl
