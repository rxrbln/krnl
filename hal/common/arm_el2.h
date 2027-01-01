// AArch64 guests of a kernel in EL1: the switch through a stub in EL2 and the second-stage tables
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hw/arm_el2.h"

// Calls of the kernel to the stub, in x16
#define KRNL_EL2_RUN  0x4b520000 // x0 = physical address of a Hyp::Switch; returns with KRNL_EL2_EXIT_* at its next exception
#define KRNL_EL2_STAY 0x4b530000 // returns to the caller in EL2
#define KRNL_EL2_VTR  0x4b540000 // returns ICH_VTR_EL2; only where the host has a GICv3

#define KRNL_EL2_EXIT_SYNC   0
#define KRNL_EL2_EXIT_IRQ    1
#define KRNL_EL2_EXIT_FIQ    2
#define KRNL_EL2_EXIT_SERROR 3

// Offsets in Hyp::Switch
#define KRNL_EL2_PC   248
#define KRNL_EL2_SYS  264
#define KRNL_EL2_TIMER 464
#define KRNL_EL2_ESR  520
#define KRNL_EL2_HOST 544
#define KRNL_EL2_GIC  768
// In VgicRegs, from KRNL_EL2_GIC on
#define KRNL_EL2_GIC_HCR     16
#define KRNL_EL2_GIC_VMCR    24
#define KRNL_EL2_GIC_ACTIVE0 32
#define KRNL_EL2_GIC_ACTIVE1 64
#define KRNL_EL2_GIC_LR      96

// The EL1 registers of a guest and of the host, in the order of Hyp::Switch::sys
#define KRNL_EL2_SYS_REGS                                                                                              \
    sp_el0, sp_el1, elr_el1, spsr_el1, sctlr_el1, cpacr_el1, ttbr0_el1, ttbr1_el1, tcr_el1, esr_el1, far_el1,         \
    afsr0_el1, afsr1_el1, mair_el1, amair_el1, vbar_el1, contextidr_el1, tpidr_el0, tpidrro_el0, tpidr_el1, par_el1, \
    cntkctl_el1, csselr_el1, mdscr_el1, vmpidr_el2

#ifndef __ASSEMBLER__
#include "abi/vm.h"
#include "arm_guest_id.h"
#include "arm_vgic.h"
#include "hal/hal.h"
#include "stage2.h"

extern "C" uint64_t hal_guest_enter(uint64_t switch_pa);
extern "C" uint64_t hal_el2_gic_vtr();

namespace hal::arm {

// A descriptor of the second stage (DDI 0487, "Translation table descriptor formats"). Pages are not executable until the guest executes them.
struct GuestDesc {
    static constexpr unsigned kLevels = 3;
    static bool valid(uint64_t e) { return e & hw::arm::kS2Valid; }
    static bool is_leaf(uint64_t e) { return (e & (hw::arm::kS2Valid | hw::arm::kS2Table)) == hw::arm::kS2Valid; }
    static PhysAddr phys(uint64_t e) { return e & hw::arm::kS2Address; }
    static uint64_t table(PhysAddr pa) { return pa | hw::arm::kS2Valid | hw::arm::kS2Table; }
    static uint64_t leaf(PhysAddr pa, bool writable, bool page) {
        using namespace hw::arm;
        return pa | kS2Valid | (page ? kS2Table : 0) | kS2MemNormal | kS2Read | (writable ? kS2Write : 0) | kS2Inner | kS2Af | kS2Xn;
    }
    static uint64_t device(PhysAddr pa, bool page) {
        using namespace hw::arm;
        return pa | kS2Valid | (page ? kS2Table : 0) | kS2MemDevice | kS2Read | kS2Write | kS2Af | kS2Xn;
    }
    static uint64_t part(uint64_t e, size_t n) { return (e | hw::arm::kS2Table) + n * 4096; }
};

struct Hyp : hal::Stage2<GuestDesc> {
    static constexpr size_t kSysRegs = 25;
    static constexpr unsigned kMaxIpaBits = 40; // two root tables
    static constexpr uint64_t kGuestVmid = 1;   // the host's translations are those of VMID 0
    static constexpr uint32_t kMaxInternalExits = 16u;

    struct Vm : hal::Stage2<GuestDesc>::Vm {
        Vgic gic;
        PhysAddr gic_memory = 0; // of its shared interrupts
        size_t gic_pages = 0;
    };

    // The stub knows this by KRNL_EL2_*. EL2 has no MMU: it reads and writes it past the data cache.
    struct Switch {
        uint64_t x[31], pc, pstate, sys[kSysRegs], cntv_ctl, cntv_cval, cntvoff; // as abi::VmRegs begins
        uint64_t hcr, vttbr, vtcr, flush;                                        // in
        uint64_t esr, far, hpfar;                                                // out
        uint64_t host[kSysRegs + 3]; // sys, the return of the call (ELR_EL2, SPSR_EL2), MDCR_EL2
        VgicRegs gic;
    };
    static_assert(__builtin_offsetof(Switch, gic) == KRNL_EL2_GIC && __builtin_offsetof(VgicRegs, active_regs) == 8);
    static_assert(__builtin_offsetof(VgicRegs, hcr) == KRNL_EL2_GIC_HCR && __builtin_offsetof(VgicRegs, vmcr) == KRNL_EL2_GIC_VMCR);
    static_assert(__builtin_offsetof(VgicRegs, active0) == KRNL_EL2_GIC_ACTIVE0 && __builtin_offsetof(VgicRegs, active1) == KRNL_EL2_GIC_ACTIVE1);
    static_assert(__builtin_offsetof(VgicRegs, lr) == KRNL_EL2_GIC_LR);
    static_assert(__builtin_offsetof(Switch, pc) == KRNL_EL2_PC && __builtin_offsetof(Switch, sys) == KRNL_EL2_SYS);
    static_assert(__builtin_offsetof(Switch, cntv_ctl) == KRNL_EL2_TIMER);
    static_assert(__builtin_offsetof(Switch, esr) == KRNL_EL2_ESR && __builtin_offsetof(Switch, host) == KRNL_EL2_HOST);
    static constexpr size_t kRegsBytes = __builtin_offsetof(Switch, hcr);
    static_assert(__builtin_offsetof(abi::VmRegs, irq) == kRegsBytes && __builtin_offsetof(abi::VmRegs, mpidr_el1) == kRegsBytes - 32);
    static constexpr size_t kSctlr = (__builtin_offsetof(abi::VmRegs, sctlr_el1) - __builtin_offsetof(abi::VmRegs, sp_el0)) / 8;

    struct Vcpu : hal::Vcpu {
        alignas(128) Switch sw{};
        alignas(128) uint8_t fpu[544]{}; // v0 .. v31, FPCR, FPSR (isolated from EL2 dc ivac lines)
        Vm* vm = nullptr;
        Vcpu* next = nullptr;
        uint64_t irq = 0; // kVmIrq*
        VgicCpu gic;
        uint32_t seen = 0, cpu = ~0u;
        struct Access { // the load, store or register access that exited last
            uint8_t size = 0, reg = 0, len = 0;
            bool write = false, sign = false, wide = false;
        } access;
    };
    static_assert(sizeof(abi::VmRegs) - __builtin_offsetof(abi::VmRegs, v) <= sizeof(Vcpu::fpu));

    bool available = false;
    unsigned ipa_bits = 0;
    uint64_t vtcr = 0, pa_range = 0; // pa_range: ipa_bits as ID_AA64MMFR0_EL1 tells them
    uint64_t (*now)() = nullptr;                    // the physical count
    void (*sync_code)(PhysAddr, size_t) = nullptr;  // the instruction cache gives up what it has of this memory
    void (*timer_irq)(bool enable) = nullptr;       // PPI 27 of the calling CPU
    VgicHost gic_host;

    // el2: this CPU was started in EL2 and left the stub there
    void init(bool el2) {
        using namespace hw::arm;
        uint64_t mmfr0;
        asm volatile("mrs %0, id_aa64mmfr0_el1" : "=r"(mmfr0));
        const unsigned gran = (mmfr0 >> kMmfr0TGran4Shift) & 15, gran2 = (mmfr0 >> kMmfr0TGran4_2Shift) & 15;
        const size_t last = sizeof(kPaRangeBits) / sizeof(kPaRangeBits[0]) - 1, range = mmfr0 & 15, ps = range < last ? range : last;
        ipa_bits = kPaRangeBits[ps] < kMaxIpaBits ? kPaRangeBits[ps] : kMaxIpaBits;
        for (pa_range = ps; kPaRangeBits[pa_range] > ipa_bits;) --pa_range;
        vtcr = kVtcrRes1 | (ps << kVtcrPsShift) | kVtcrWalkCached | kVtcrSl0Level1 | (64 - ipa_bits);
        available = el2 && (gran2 >= 2 || (gran2 == 0 && gran != 15)); // TGran4_2, or TGran4 for it
    }

    uint64_t max_gpa() const { return 1ull << ipa_bits; }
    size_t root_pages() const { return max_gpa() / (512 * kGiga) ? max_gpa() / (512 * kGiga) : 1; }

    // On each CPU that runs guests, once gic_host tells the version: vtr is GICH_VTR or ICH_VTR_EL2 of the CPU. The
    // CPUs use as many list registers as all of them have.
    void init_gic_cpu(uint32_t vtr) {
        using namespace hw::gic;
        const uint32_t there = (vtr & (gic_host.version == 3 ? kVtrListRegs : kVtrListRegs * 2 + 1)) + 1, n = there < kMaxListRegs ? there : kMaxListRegs;
        const uint32_t preemption = (vtr >> kVtrPreBitsShift & 7) + 1, priority = (vtr >> kVtrPriBitsShift & 7) + 1;
        if (!gic_host.list_regs || n < gic_host.list_regs) __atomic_store_n(&gic_host.list_regs, n, __ATOMIC_RELAXED);
        gic_host.priority_mask = static_cast<uint8_t>(0xFF00u >> priority);
        gic_host.active_regs = gic_host.version == 3 && preemption > 5 ? 1u << (preemption - 5) : 1;
        if (gic_host.version != 2) return;
        w32(gic_host.control + kHHcr, 0);
        for (uint32_t i = 0; i < there; ++i) w32(gic_host.control + kHLr + i * sizeof(uint32_t), 0);
    }

    Vm* create_vm() const {
        Vm* const vm = available ? Stage2::create_vm<Vm>(root_pages()) : nullptr;
        if (vm) vm->gic.host = &gic_host;
        return vm;
    }
    void destroy_vm(Vm& vm) const {
        if (vm.gic_memory) free_pages(vm.gic_memory, vm.gic_pages);
        Stage2::destroy_vm<Vcpu>(vm, root_pages());
    }

    // A GICv2 has a bit for each CPU in a byte
    // Whether the frames of a guest's controller are apart and below the end of its addresses; a GICv3 has
    // redistributors for `cpus` at `interfaces`
    bool gic_fits(uint64_t distributor, uint64_t interfaces, uint64_t cpus) const {
        using namespace hw::gic;
        const bool v3 = gic_host.version == 3;
        const uint64_t distributor_bytes = v3 ? kDEndV3 : kDEnd, room = max_gpa() - (interfaces < max_gpa() ? interfaces : max_gpa());
        if (v3 ? cpus > room / kREnd : kCEnd > room) return false;
        const uint64_t interface_bytes = v3 ? cpus * kREnd : kCEnd;
        if (distributor >= max_gpa() || distributor_bytes > max_gpa() - distributor) return false;
        return distributor >= interfaces + interface_bytes || interfaces >= distributor + distributor_bytes;
    }

    Vcpu* create_vcpu(Vm& vm) const {
        if (vm.gic.lines && (vm.gic.v3() ? !gic_fits(vm.gic.distributor, vm.gic.interfaces, vm.gic.count + 1u) : vm.gic.count == abi::kVmGicV2Cpus)) return nullptr;
        Vcpu* v = Stage2::create_vcpu<Vcpu>(vm);
        if (!v) return nullptr;
        v->sw.pstate = KRNL_SPSR_EL1H, v->sw.sys[kSctlr] = KRNL_SCTLR_EL1;
        vm.gic.add(v->gic, v->sw.gic);
        return v;
    }

    // The interrupt controller of the VM, of the version of the host's: its distributor at `distributor`; a GICv2 has
    // the host's virtual CPU interface at `interfaces`, a GICv3 its redistributors there. lines: all its interrupts
    bool create_irqchip(Vm& vm, uint64_t distributor, uint64_t interfaces, uint64_t lines) const {
        using namespace hw::gic;
        const bool v3 = gic_host.version == 3;
        if (!gic_host.version || vm.gic.lines || lines % Vgic::kWord || lines <= kPrivate || lines > kMaxLines) return false;
        if ((distributor | interfaces) % kPage || !gic_fits(distributor, interfaces, vm.gic.count)) return false;
        if (!v3 && vm.gic.count > abi::kVmGicV2Cpus) return false;
        size_t pages = 1;
        while (pages * kPage < Vgic::bytes(static_cast<uint32_t>(lines))) pages *= 2;
        const PhysAddr memory = alloc_pages(pages);
        if (!memory) return false;
        if (!v3 && !map_device(vm, max_gpa(), interfaces, gic_host.cpu_interface, kCEnd / kPage)) return free_pages(memory, pages), false;
        vm.gic_memory = memory, vm.gic_pages = pages;
        vm.gic.create(table(memory), distributor, interfaces, static_cast<uint32_t>(lines));
        return true;
    }

    // The level of a shared interrupt, or of a private one of a vCPU; the virtual timer's is the kernel's
    bool set_irq(Vm& vm, uint32_t vcpu, uint32_t id, bool level) const {
        Vgic& g = vm.gic;
        if (id < hw::gic::kSgis || id >= g.lines || id == hw::arm::kVirtualTimerPpi) return false;
        kern::SpinLockGuard guard(g.lock);
        VgicCpu* const c = g.cpu(id < hw::gic::kPrivate ? vcpu : 0);
        if (c) g.set_level(*c, id, level, nullptr);
        return c;
    }

    // After WFI: true if the vCPU has no interrupt to take. Its thread then waits for next_wake() to name it, or for
    // its timer at until (of the host's count; 0: none).
    bool wait(Vcpu& v, uint64_t* until) const {
        using namespace hw::arm;
        Vgic& g = v.vm->gic;
        const Switch& s = v.sw;
        kern::SpinLockGuard guard(g.lock);
        const bool counts = (s.cntv_ctl & (kTimerEnable | kTimerMask)) == kTimerEnable, high = timer_high(s);
        g.set_level(v.gic, kVirtualTimerPpi, high, &v.gic);
        if (g.signals(v.gic)) return false;
        v.gic.waiting = true;
        *until = counts && !high && s.cntv_cval <= ~s.cntvoff ? s.cntv_cval + s.cntvoff : 0;
        return true;
    }

    bool map(Vm& vm, uint64_t gpa, PhysAddr hpa, size_t pages, bool writable, bool zap_on_oom) const {
        return Stage2::map(vm, max_gpa(), gpa, hpa, pages, writable, zap_on_oom);
    }

    void get_regs(const Vcpu& v, abi::VmRegs* out) const {
        __builtin_memcpy(out, &v.sw, kRegsBytes);
        out->irq = v.irq;
        __builtin_memcpy(out->v, v.fpu, sizeof(*out) - __builtin_offsetof(abi::VmRegs, v));
    }

    // Not a pstate of EL2 or EL3
    bool set_regs(Vcpu& v, const abi::VmRegs& in) const {
        using namespace hw::arm;
        const uint64_t mode = in.pstate & kSpsrMode;
        if (mode != kSpsrEl0t && mode != kSpsrEl1t && mode != kSpsrEl1h && mode != kSpsrUser32) return false;
        __builtin_memcpy(&v.sw, &in, kRegsBytes);
        v.irq = in.irq & (kHcrVi | kHcrVf);
        __builtin_memcpy(v.fpu, in.v, sizeof(in) - __builtin_offsetof(abi::VmRegs, v));
        v.access = Vcpu::Access{};
        v.cpu = ~0u; // the TLB may hold what the old registers said
        return true;
    }

    bool timer_high(const Switch& s) const {
        using namespace hw::arm;
        return (s.cntv_ctl & (kTimerEnable | kTimerMask)) == kTimerEnable && now() - s.cntvoff >= s.cntv_cval;
    }

    // The entry that maps gpa becomes executable, once the instruction cache has nothing old of its memory.
    // False where nothing is mapped.
    bool make_executable(Vm& vm, uint64_t gpa) const {
        if (gpa >= max_gpa()) return false;
        uint64_t* e = &table(vm.root)[gpa / kGiga];
        uint64_t d = __atomic_load_n(e, __ATOMIC_ACQUIRE), size = kMega;
        if (!GuestDesc::valid(d)) return false;
        e = &table(GuestDesc::phys(d))[(gpa / kMega) & 511];
        d = __atomic_load_n(e, __ATOMIC_ACQUIRE);
        if (GuestDesc::valid(d) && !GuestDesc::is_leaf(d)) {
            e = &table(GuestDesc::phys(d))[(gpa / kPage) & 511];
            d = __atomic_load_n(e, __ATOMIC_ACQUIRE), size = kPage;
        }
        if (!GuestDesc::valid(d) || (d & hw::arm::kS2MemNormal) != hw::arm::kS2MemNormal) return false;
        if (d & hw::arm::kS2Xn) {
            sync_code(GuestDesc::phys(d), size);
            // Lost against a change of the tables, the guest comes here again
            __atomic_compare_exchange_n(e, &d, d & ~hw::arm::kS2Xn, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
        }
        return true;
    }

    // The stub's accesses do not pass the data cache (DDI 0487: with a stage 1 off, data accesses are of Device memory): it gets what the cache holds, and
    // the cache forgets what it has of the block afterwards. Skip host[] (EL2-private scratch) and unused gic LRs.
    static uintptr_t dcache_line_bytes() {
        static uintptr_t cached = 0;
        if (__builtin_expect(!cached, 0)) {
            uint64_t ctr;
            asm volatile("mrs %0, ctr_el0" : "=r"(ctr));
            cached = uintptr_t{4} << ((ctr >> 16) & 15u);
        }
        return cached;
    }
    uint64_t enter(Switch& s) const {
        const uintptr_t line = dcache_line_bytes();
        const uintptr_t begin = reinterpret_cast<uintptr_t>(&s) & ~(line - 1);
        const uintptr_t main_end = reinterpret_cast<uintptr_t>(&s.host);
        const bool has_gic = s.gic.count != 0;
        const uintptr_t gic_begin = reinterpret_cast<uintptr_t>(&s.gic) & ~(line - 1);
        const uintptr_t gic_end = has_gic ? reinterpret_cast<uintptr_t>(&s.gic.lr[s.gic.count]) : gic_begin;
        for (uintptr_t a = begin; a < main_end; a += line) asm volatile("dc cvac, %0" : : "r"(a) : "memory");
        if (has_gic)
            for (uintptr_t a = gic_begin < main_end ? main_end : gic_begin; a < gic_end; a += line) asm volatile("dc cvac, %0" : : "r"(a) : "memory");
        asm volatile("dsb sy" ::: "memory");
        const uint64_t kind = hal_guest_enter(reinterpret_cast<uintptr_t>(&s) - phys_ptr(0));
        for (uintptr_t a = begin; a < main_end; a += line) asm volatile("dc ivac, %0" : : "r"(a) : "memory");
        if (has_gic)
            for (uintptr_t a = gic_begin < main_end ? main_end : gic_begin; a < gic_end; a += line) asm volatile("dc ivac, %0" : : "r"(a) : "memory");
        asm volatile("dsb sy" ::: "memory");
        return kind;
    }

    static bool mmio_write_info(Vcpu& v, uint64_t* value, uint8_t* size, bool advance) {
        if (!v.access.len || !v.access.write) return false;
        if (value) {
            const uint64_t raw = v.access.reg < 31 ? v.sw.x[v.access.reg] : 0;
            const unsigned unused = 64 - v.access.size * 8u;
            *value = (raw << unused) >> unused;
        }
        if (size) *size = v.access.size;
        if (advance) complete(v, 0);
        return true;
    }

    static uint32_t r32(uintptr_t a) { return *reinterpret_cast<volatile uint32_t*>(a); }
    static void w32(uintptr_t a, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(a) = v; }

    // The access that exited last is done: a load or a register read got `load`
    static void complete(Vcpu& v, uint64_t load) {
        const unsigned unused = 64 - v.access.size * 8u;
        uint64_t value = v.access.sign ? static_cast<uint64_t>(static_cast<int64_t>(load << unused) >> unused) : load << unused >> unused;
        if (!v.access.wide) value = static_cast<uint32_t>(value);
        if (!v.access.write && v.access.reg < 31) v.sw.x[v.access.reg] = value;
        v.sw.pc += v.access.len;
        v.access = Vcpu::Access{};
    }

    // The virtual CPU interface of a GICv2 gets the registers of the vCPU, and gives them back turned off
    void gich_load(const VgicRegs& r) const {
        using namespace hw::gic;
        const uintptr_t h = gic_host.control;
        w32(h + kHVmcr, static_cast<uint32_t>(r.vmcr));
        w32(h + kHApr, static_cast<uint32_t>(r.active0[0]));
        for (uint32_t i = 0; i < gic_host.list_regs; ++i) w32(h + kHLr + i * sizeof(uint32_t), static_cast<uint32_t>(r.lr[i]));
        w32(h + kHHcr, static_cast<uint32_t>(r.hcr));
    }
    void gich_save(VgicRegs& r) const {
        using namespace hw::gic;
        const uintptr_t h = gic_host.control;
        w32(h + kHHcr, 0);
        r.vmcr = r32(h + kHVmcr), r.active0[0] = r32(h + kHApr);
        for (uint32_t i = 0; i < gic_host.list_regs; ++i) r.lr[i] = r32(h + kHLr + i * sizeof(uint32_t));
    }

    // A register of the GICv3 CPU interface that traps: ICC_SRE_EL1 reads as set, and the SGIs of the guest
    bool gic_register(Vcpu& v, uint64_t esr) const {
        using namespace hw::arm;
        const uint64_t reg = esr & kIssSysRegister, rt = (esr >> kIssSysRtShift) & 31, value = rt < 31 ? v.sw.x[rt] : 0;
        if (reg == kSysIccSre) {
            if ((esr & kIssSysRead) && rt < 31) v.sw.x[rt] = hw::gic::kSreEl1;
        } else if ((reg == kSysIccSgi1r || reg == kSysIccSgi0r) && !(esr & kIssSysRead)) {
            v.vm->gic.send_sgis(v.gic, value, reg == kSysIccSgi1r);
        } else {
            return false;
        }
        return true;
    }

    // With interrupts off, and the guest's FP and SIMD registers in the CPU. kVmExitNone: nothing for the caller, but
    // next_wake() has vCPUs for the kernel.
    void run(Vcpu& v, uint32_t cpu, void*& last, abi::VmRun* run) const {
        using namespace hw::arm;
        Switch& s = v.sw;
        Vgic& g = v.vm->gic;
        const bool chip = g.lines, chip3 = chip && g.v3();
        if (run->flags & abi::kVmRunGprs) {
            for (size_t i = 0; i < 8; ++i) s.x[i] = run->x[i];
            s.pc = run->pc;
        }
        if ((run->flags & abi::kVmRunMmio) && v.access.len) complete(v, run->load);
        v.access = Vcpu::Access{};
        if (run->flags & abi::kVmRunIrqs) v.irq = ((v.irq & ~run->irq_clear) | run->irq_set) & (kHcrVi | kHcrVf);

        abi::VmExit& e = run->exit;
        if (chip && (run->flags & abi::kVmRunWait)) {
            e = abi::VmExit{};
            e.reason = abi::kVmExitHlt;
            return;
        }
        for (uint32_t internal_exits = 0;;) {
            e = abi::VmExit{};
            if (chip && __atomic_load_n(&g.wakes, __ATOMIC_SEQ_CST)) break;
            if (internal_exits >= kMaxInternalExits) {
                e.reason = abi::kVmExitIntr;
                break;
            }
            ++internal_exits;
            s.hcr = kHcrGuest | (chip ? 0 : v.irq);
            s.vttbr = v.vm->root | (kGuestVmid << kVttbrVmidShift);
            s.vtcr = vtcr;
            s.flush = stale(v, cpu, last);
            // A timer that is high would end every run: its interrupt comes again once the guest has lowered it.
            const bool high = timer_high(s);
            timer_irq(!high);
            if (chip) {
                __atomic_store_n(&v.gic.in_guest, cpu + 1u, __ATOMIC_SEQ_CST);
                {
                    kern::SpinLockGuard guard(g.lock);
                    v.gic.waiting = false;
                    g.set_level(v.gic, kVirtualTimerPpi, high, &v.gic);
                    g.load(v.gic);
                }
                s.gic.count = chip3 ? gic_host.list_regs : 0, s.gic.active_regs = gic_host.active_regs;
                if (!chip3) gich_load(s.gic);
            }
            const uint64_t kind = enter(s);
            if (chip) {
                if (!chip3) gich_save(s.gic);
                kern::SpinLockGuard guard(g.lock);
                g.unload(v.gic);
                __atomic_store_n(&v.gic.in_guest, 0u, __ATOMIC_SEQ_CST);
            }

            e.reason = abi::kVmExitVendor;
            if (kind == KRNL_EL2_EXIT_IRQ || kind == KRNL_EL2_EXIT_FIQ) {
                // The guest's timer and the maintenance interrupt of its controller are gone by now: they were for the lines above
                uint64_t isr;
                asm volatile("mrs %0, isr_el1" : "=r"(isr));
                if (chip && !(isr & kIsrPending)) continue;
                e.reason = abi::kVmExitIntr;
            }
            if (kind != KRNL_EL2_EXIT_SYNC) break;
            e.esr = s.esr, e.far = s.far, e.hpfar = s.hpfar;
            const uint32_t ec = (s.esr >> kEsrEcShift) & 63, fsc = s.esr & kFscMask;
            const uint8_t len = s.esr & kEsrIl ? 4 : 2;
            const auto reg = [&s](uint64_t n) { return n < 31 ? s.x[n] : 0; };
            if (ec == kEcHvc) {
                e.reason = abi::kVmExitVmmcall, e.insn_len = len;
            } else if (ec == kEcSmc) {
                e.reason = abi::kVmExitVmmcall;
                s.pc += e.insn_len = len;
            } else if (ec == kEcWfx && !(s.esr & kIssWfe)) {
                e.reason = abi::kVmExitHlt;
                s.pc += e.insn_len = len;
            } else if (ec == kEcSys && (s.esr & kSysIdSpaceMask) == kSysIdSpace && (s.esr & kIssSysRead) && ((s.esr >> kIssSysCrmShift) & 15)) {
                // An ID register: the guest reads what it may use, and goes on
                const uint64_t rt = (s.esr >> kIssSysRtShift) & 31;
                const uint32_t id = hw::arm::id::reg((s.esr >> kIssSysCrmShift) & 15, (s.esr >> kIssSysOp2Shift) & 7);
                if (rt < 31) s.x[rt] = guest_id(id, pa_range) | (chip3 && id == hw::arm::id::kAa64Pfr0 ? hw::arm::id::kGicSystemRegisters << hw::arm::id::aa64pfr0::kGic : 0);
                s.pc += len;
                continue;
            } else if (ec == kEcSys && chip3 && gic_register(v, s.esr)) {
                s.pc += len;
                continue;
            } else if (ec == kEcSys) {
                e.reason = abi::kVmExitMsr;
                v.access.size = e.mmio_size = 8, v.access.len = e.insn_len = len, v.access.wide = true;
                v.access.reg = (s.esr >> kIssSysRtShift) & 31;
                v.access.write = e.mmio_write = !(s.esr & kIssSysRead);
                if (v.access.write) e.mmio_data = reg(v.access.reg);
            } else if (ec == kEcInsnAbort || ec == kEcDataAbort) {
                const bool permission = (fsc & ~kFscLevels) == kFscPermission, walk = s.esr & kIssS1Ptw;
                const uint64_t gpa = ((s.hpfar & kHpfarFipa) << 8) | (walk ? 0 : s.far & (kPage - 1));
                // Two sizes of an entry met in the TLB, the stub found no address (the guest's tables changed),
                // or the guest executes a page for the first time: once more
                if (fsc == kFscTlbConflict || s.hpfar == kHpfarNone || (ec == kEcInsnAbort && permission && !walk && make_executable(*v.vm, gpa))) {
                    v.cpu = ~0u;
                    continue;
                }
                if (!permission && (fsc & ~kFscLevels) != kFscTranslation) break;
                e.reason = abi::kVmExitMmio;
                e.mmio_gpa = gpa;
                if (ec == kEcInsnAbort || walk) {
                    e.mmio_write = walk && permission;
                } else {
                    e.mmio_write = (s.esr & (kIssWnr | kIssCm)) == kIssWnr;
                    if (!(s.esr & kIssIsv)) break;
                    v.access.size = e.mmio_size = static_cast<uint8_t>(1u << ((s.esr >> kIssSasShift) & 3));
                    v.access.len = e.insn_len = len;
                    v.access.reg = (s.esr >> kIssSrtShift) & 31;
                    v.access.write = e.mmio_write, v.access.sign = s.esr & kIssSse, v.access.wide = s.esr & kIssSf;
                    if (v.access.write) e.mmio_data = reg(v.access.reg) << (64 - v.access.size * 8u) >> (64 - v.access.size * 8u);
                    if (chip && g.handles(gpa)) {
                        complete(v, g.access(v.gic, gpa, v.access.write, v.access.size, e.mmio_data));
                        continue;
                    }
                }
            }
            break;
        }
        for (size_t i = 0; i < 8; ++i) run->x[i] = s.x[i];
        run->pc = s.pc, run->timer_fired = timer_high(s);
    }
};

} // namespace hal::arm
#endif
