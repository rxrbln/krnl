// vrtl: a virtual CPU
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "interp.h"
#include "lapic.h"
#include "sync.h"
#include "vm.h"

#include <stdint.h>

namespace vrtl {

class Machine;

class Cpu {
public:
    Cpu(Machine& machine, Vm& vm, uint32_t index);
    ~Cpu();

    // For its own thread only
    bool get_regs(abi::x86::VmRegs& r) {
        if (_vm.software()) return _vm.get_regs(r);
        if (_regs_dirty) {
            r = _pending_regs;
            return true;
        }
        return _vm.call(_ring, abi::kVmGetRegs, &r, _index) == 0;
    }
    bool set_regs(const abi::x86::VmRegs& r) {
        _mmio_complete_pending = false;
        if (_vm.software()) return _vm.set_regs(r);
        _pending_regs = r;
        _regs_dirty = true;
        return true;
    }
    bool flush_regs() {
        if (!_regs_dirty || _vm.software()) return true;
        _regs_dirty = false;
        return _vm.call(_ring, abi::kVmSetRegs, &_pending_regs, _index) == 0;
    }
    bool run(abi::x86::VmRun& r); // or prints why it cannot
    bool handle(abi::x86::VmRun& r, uint64_t until, uint64_t& now); // the exit; false if it cannot
    bool handle(abi::x86::VmRun& r, uint64_t until) {
        uint64_t now = 0;
        return handle(r, until, now);
    }
    bool flush_gprs(abi::x86::VmRun& r); // commits pending kVmRunGprs before get_regs/set_regs
    bool interrupt(abi::x86::VmRun& r, uint32_t vector); // to the firmware, if that delivers this vector
    void report(const abi::x86::VmRun& r);
    Lapic& lapic() { return _lapic; }
    Interpreter& interpreter() { return _interpreter; }
    bool take_halt() { // whether it has halted, once
        const bool was = _halted;
        _halted = false;
        return was;
    }

    // As one of several with local APICs: its thread, and what others send to it
    bool start();
    void join() { _thread.join(); }
    void signal(); // something has changed that it has to look at
    void init();
    void startup(uint32_t page);
    void nmi();
    bool dead() const { return __atomic_load_n(&_dead, __ATOMIC_SEQ_CST); } // only a message starts it again

    // For the interpreter: memory of a device, or of nothing
    bool device(uint64_t gpa) const;
    uint64_t device_load(uint64_t gpa, uint32_t bytes);
    void device_store(uint64_t gpa, uint32_t bytes, uint64_t v);
    void cpuid_io(abi::x86::VmRegs& g) const;
    bool msr_io(uint32_t index, bool read, uint64_t& v, abi::x86::VmRegs& g);
    uint64_t star() const { return _star; }
    uint64_t lstar() const { return _lstar; }
    uint64_t cstar() const { return _cstar; }
    uint64_t sfmask() const { return _sfmask; }
    uint64_t& kernel_gs_base() { return _interpreter.state().kernel_gs_base; }
    uint64_t tsc_aux() const { return _tsc_aux; }
    uint64_t sysenter_cs() const { return _sysenter_cs; }
    uint64_t sysenter_esp() const { return _sysenter_esp; }
    uint64_t sysenter_eip() const { return _sysenter_eip; }

private:
    enum State : uint32_t { kBusy, kGuest, kHalted };
    static constexpr uint32_t kInit = 1u << 8, kStartup = 1u << 9, kNmi = 1u << 10; // _asked, with the page of kStartup

    void work();
    void set_dead(bool on) { __atomic_store_n(&_dead, on, __ATOMIC_SEQ_CST); }
    void wait(uint32_t seen, uint64_t until);
    void take_signals(abi::x86::VmRun& r);
    bool run_software(abi::x86::VmRun& r);
    bool fault(abi::x86::VmRun& r, uint32_t vector, uint32_t error);
    void cpuid(abi::x86::VmRun& r, bool osxsave) const;
    bool msr(uint32_t index, bool read, uint64_t& v);

    Machine& _machine;
    Vm& _vm;
    uint32_t _index;
    abi::IoRing _ring;
    Lapic _lapic;
    Interpreter _interpreter{_machine, *this};
    Thread _thread;
    uint32_t _state = kBusy, _signals = 0, _asked = 0, _vga_status_polls = 0;
    bool _stopped = false; // waits for a startup message
    bool _halted = false, _cli_hlt = false, _dead = false;
    bool _regs_dirty = false, _mmio_complete_pending = false;
    uint64_t _mmio_complete_data = 0;
    abi::x86::VmRegs _pending_regs{};
    uint64_t _misc_enable = 0, _pat = 0x0007040600070406ull;
    uint64_t _star = 0, _lstar = 0, _cstar = 0, _sfmask = 0;
    uint64_t _tsc_aux = 0;
    uint64_t _sysenter_cs = 0, _sysenter_esp = 0, _sysenter_eip = 0;
    struct Stats {
        uint64_t start_ns = 0, run_ns = 0, runs = 0;
        uint64_t reasons[16]{};
        struct IoSlot { uint16_t port = 0; uint8_t in = 0, used = 0; uint64_t n = 0; } io[32]{};
        struct MmioSlot { uint64_t page = 0; uint64_t n = 0; bool used = false; } mmio[16]{};
        struct FwSlot { uint32_t key = 0; uint64_t n = 0; bool used = false; } fw[64]{};
        struct FaultSlot { uint32_t key = 0; uint64_t n = 0; bool used = false; } fault[256]{};
        uint64_t io_other = 0, mmio_other = 0, fw_other = 0, fault_other = 0, interp_runs = 0;
    };
    Stats* _stats = nullptr;
};

} // namespace vrtl
