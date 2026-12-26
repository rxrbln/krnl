// vrtl: PowerPC sPAPR hypercalls, RTAS and XICS interrupt controller
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"
#include "sync.h"
#include "vm.h"

#include <stdint.h>
#include <vector>

namespace vrtl::ppc64 {

class Machine;

// PAPR hypercall numbers (LoPAPR / KVM sPAPR)
constexpr uint64_t kHGetXive = 0x14, kHSetXive = 0x18, kHXirrAlt = 0x1C;
constexpr uint64_t kHIntOff = 0x28, kHIntOn = 0x2C;
constexpr uint64_t kHLogicalCiLoad = 0x3C, kHLogicalCiStore = 0x40;
constexpr uint64_t kHGetTermChar = 0x54, kHPutTermChar = 0x58;
constexpr uint64_t kHEoi = 0x64, kHCppr = 0x68, kHIpi = 0x6C, kHIpoll = 0x70, kHXirr = 0x74;
constexpr uint64_t kHCede = 0xE0, kHConfer = 0xE4, kHProd = 0xE8;
constexpr uint64_t kHXirrX = 0x2FC, kHRandom = 0x300, kHSetMode = 0x31C;
constexpr uint64_t kHRegisterProcTbl = 0x37C, kHSignalSysReset = 0x380, kHGetCpuChar = 0x390;
constexpr uint64_t kHRptInvalidate = 0x448;
constexpr uint64_t kHRtas = 0xF000, kHCas = 0xF005;

// PAPR hypercall return codes
constexpr int64_t kHSuccess = 0, kHHardware = -1, kHFunction = -2, kHParameter = -4, kHUnsupportedFlag = -256;

// RTAS tokens advertised in /rtas
constexpr uint32_t kRtasPowerOff = 1, kRtasSystemReboot = 2, kRtasGetTimeOfDay = 3;
constexpr uint32_t kRtasReadPciConfig = 4, kRtasWritePciConfig = 5;
constexpr uint32_t kRtasStartCpu = 6, kRtasStopSelf = 7;
constexpr uint32_t kRtasSetXive = 8, kRtasGetXive = 9, kRtasIntOff = 10, kRtasIntOn = 11;

// Compact XICS interrupt controller (ICP per vCPU + ICS for VTY and PCI lines)
class Xics {
public:
    static constexpr uint32_t kIpiIrq = 2;
    static constexpr uint32_t kIrqBase = 0x1000, kVtyIrq = 0x1000, kPciIrqBase = 0x1001, kIrqCount = 16;

    explicit Xics(uint32_t cpus);

    bool valid_irq(uint32_t irq) const { return irq >= kIrqBase && irq - kIrqBase < kIrqCount; }
    void set_level(uint32_t irq, bool on);
    bool pending(uint32_t cpu) const;

    uint32_t xirr(uint32_t cpu);
    void eoi(uint32_t cpu, uint32_t xirr);
    void cppr(uint32_t cpu, uint8_t prio);
    bool ipi(uint32_t server, uint8_t mfrr);
    bool ipoll(uint32_t server, uint32_t& out_xirr, uint8_t& out_mfrr) const;
    bool set_xive(uint32_t irq, uint32_t server, uint8_t prio);
    bool get_xive(uint32_t irq, uint32_t& server, uint8_t& prio) const;
    bool int_off(uint32_t irq);
    bool int_on(uint32_t irq);

private:
    struct Icp {
        uint8_t cppr = 0x00;
        uint8_t mfrr = 0xFF;
    };
    struct Source {
        uint32_t server = 0;
        uint8_t priority = 0xFF;
        uint8_t saved_priority = 0xFF;
        bool level_sensitive = false;
        bool line = false;
        bool pending = false;
        bool in_service = false;
    };

    void best_pending(uint32_t cpu, uint32_t& out_xisr, uint8_t& out_prio) const;

    std::vector<Icp> _icps;
    Source _sources[kIrqCount]{};
};

// A PowerPC 64 vCPU thread running under nested PAPR
class Vcpu {
public:
    Vcpu(Machine& machine, Vm& vm, uint32_t index) : _machine(machine), _vm(vm), _index(index) { usr::ring_init(_ring); }

    bool start() { return _thread.start<Vcpu, &Vcpu::work>(*this); }
    void join() { _thread.join(); }

    void signal();
    void set_external(bool on);
    void prod();
    void notify_lpcr();
    bool power_on(uint64_t nia, uint64_t r3);
    bool running() const { return __atomic_load_n(&_running, __ATOMIC_SEQ_CST); }

    static uint64_t timebase() {
        uint64_t tb;
        asm volatile("mftb %0" : "=r"(tb));
        return tb;
    }

private:
    enum State : uint32_t { kBusy, kGuest, kIdle };

    void work();
    void wait(uint32_t seen, uint64_t ns);
    void take_signals(abi::VmRun& r);
    bool handle(abi::VmRun& r);
    void hcall(abi::VmRun& r);
    void rtas(abi::VmRun& r, uint64_t args_gpa);
    void cede(abi::VmRun& r);

    Machine& _machine;
    Vm& _vm;
    uint32_t _index;
    abi::IoRing _ring;
    Thread _thread;
    uint32_t _state = kBusy, _signals = 0;
    bool _running = false, _start = false, _external = false, _prodded = false, _lpcr_dirty = false;
    Mutex _start_mutex;
    uint64_t _start_nia = 0, _start_r3 = 0;
};

} // namespace vrtl::ppc64
