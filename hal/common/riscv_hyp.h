// RISC-V hypervisor extension: guests in VS and VU mode behind a second translation stage (Sv39x4)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/vm.h"
#include "hal/hal.h"
#include "hw/riscv_h.h"
#include "stage2.h"

extern "C" {
struct HalGuestFetch {
    uint64_t value, failed;
};
void hal_guest_enter(void* vcpu);                 // returns at the next trap, with the kernel's stvec again
HalGuestFetch hal_guest_fetch16(uint64_t address); // of the guest that trapped, as executable memory
extern const char hal_guest_fetch_insn[], hal_guest_fetch_fault[];
}

#define KRNL_CSR_READ(csr)                                                                                             \
    ({                                                                                                                 \
        uint64_t v_;                                                                                                   \
        asm volatile("csrr %0, " csr : "=r"(v_));                                                                      \
        v_;                                                                                                            \
    })
#define KRNL_CSR_WRITE(csr, value) asm volatile("csrw " csr ", %0" : : "r"(static_cast<uint64_t>(value)) : "memory")

namespace hal::riscv {

// A PTE of Sv39x4, for the second-stage tables
struct GuestPte {
    static constexpr uint64_t kV = 1, kR = 2, kW = 4, kX = 8, kU = 16, kA = 64, kD = 128;
    static constexpr unsigned kLevels = 3;
    static bool valid(uint64_t e) { return e & kV; }
    static bool is_leaf(uint64_t e) { return (e & kV) && (e & (kR | kW | kX)); }
    static PhysAddr phys(uint64_t e) { return (e >> 10) << 12; }
    static uint64_t table(PhysAddr pa) { return (pa >> 12 << 10) | kV; }
    static uint64_t leaf(PhysAddr pa, bool writable, bool) { return table(pa) | kR | kX | kU | kA | (writable ? kW | kD : 0); }
    static uint64_t part(uint64_t e, size_t n) { return e + (n << 10); }
};

struct Hyp : hal::Stage2<GuestPte> {
    static constexpr size_t kRootPages = 4;
    static constexpr uint64_t kMaxGpa = 1ull << hw::riscv::kSv39x4Bits;

    // The assembly knows x and host by their offsets.
    struct Vcpu : hal::Vcpu {
        uint64_t x[32]{};
        uint64_t host[16]{}; // ra, sp, gp, tp, s0 .. s11
        alignas(16) uint8_t fpu[544]{};
        Vm* vm = nullptr;
        Vcpu* next = nullptr;
        uint64_t pc = 0, sstatus = 0, sie = 0, stvec = 0, sscratch = 0, sepc = 0, scause = 0, stval = 0, satp = 0;
        uint64_t pending = 0, time_delta = 0;
        bool supervisor = true;
        uint32_t seen = 0, cpu = ~0u;
        struct Access { // the load or store that exited last
            uint8_t size = 0, reg = 0, len = 0;
            bool write = false, sign = false;
        } access;
    };
    static_assert(__builtin_offsetof(Vcpu, x) == 0 && __builtin_offsetof(Vcpu, host) == 256);

    bool available = false;

    Vm* create_vm() const { return available ? Stage2::create_vm(kRootPages) : nullptr; }
    void destroy_vm(Vm& vm) const { Stage2::destroy_vm<Vcpu>(vm, kRootPages); }
    Vcpu* create_vcpu(Vm& vm) const { return Stage2::create_vcpu<Vcpu>(vm); }

    bool map(Vm& vm, uint64_t gpa, PhysAddr hpa, size_t pages, bool writable, bool zap_on_oom) const {
        return Stage2::map(vm, kMaxGpa, gpa, hpa, pages, writable, zap_on_oom);
    }

    void get_regs(const Vcpu& v, abi::VmRegs* out) const {
        for (size_t i = 1; i < 32; ++i) out->x[i] = v.x[i];
        __builtin_memcpy(out->f, v.fpu, sizeof(out->f) + sizeof(out->fcsr));
        out->pc = v.pc, out->sstatus = v.sstatus, out->sie = v.sie, out->stvec = v.stvec, out->sscratch = v.sscratch;
        out->sepc = v.sepc, out->scause = v.scause, out->stval = v.stval, out->satp = v.satp, out->sip = v.pending;
        out->time_delta = v.time_delta, out->supervisor = v.supervisor;
    }

    void set_regs(Vcpu& v, const abi::VmRegs& in) {
        for (size_t i = 1; i < 32; ++i) v.x[i] = in.x[i];
        __builtin_memcpy(v.fpu, in.f, sizeof(in.f) + sizeof(in.fcsr));
        v.pc = in.pc, v.sstatus = in.sstatus, v.sie = in.sie, v.stvec = in.stvec, v.sscratch = in.sscratch;
        v.sepc = in.sepc, v.scause = in.scause, v.stval = in.stval, v.satp = in.satp;
        v.pending = in.sip & hw::riscv::kVsInterrupts, v.time_delta = in.time_delta, v.supervisor = in.supervisor != 0;
        v.cpu = ~0u; // the TLB may hold what the old satp said
    }

    // A load or store by its instruction: a standard one, htinst's form of it, or a compressed one
    static bool decode(uint32_t insn, bool transformed, Vcpu::Access& a) {
        a = Vcpu::Access{};
        a.len = 4;
        if ((insn & 3) != 3) {
            a.len = 2;
            if (transformed) insn |= 2;
            else {
                const uint32_t op = insn & 3, kind = (insn >> 13) & 7;
                if (op == 1 || (kind != 2 && kind != 3 && kind != 6 && kind != 7)) return false;
                a.write = kind >= 6;
                a.size = kind & 1 ? 8 : 4;
                a.sign = true;
                a.reg = static_cast<uint8_t>(op == 0 ? 8 + ((insn >> 2) & 7) : a.write ? (insn >> 2) & 31 : (insn >> 7) & 31);
                return true;
            }
        }
        const uint32_t kind = (insn >> 12) & 7;
        a.size = static_cast<uint8_t>(1u << (kind & 3));
        if ((insn & 0x7F) == 0x03 && kind != 7) a.sign = kind < 4, a.reg = (insn >> 7) & 31;
        else if ((insn & 0x7F) == 0x23 && kind < 4) a.write = true, a.reg = (insn >> 20) & 31;
        else return false;
        return true;
    }

    static bool fetch(uint64_t pc, uint32_t* insn) {
        const HalGuestFetch low = hal_guest_fetch16(pc);
        if (low.failed) return false;
        *insn = static_cast<uint32_t>(low.value);
        if ((low.value & 3) != 3) return true;
        const HalGuestFetch high = hal_guest_fetch16(pc + 2);
        *insn |= static_cast<uint32_t>(high.value) << 16;
        return !high.failed;
    }

    static bool mmio_write_info(Vcpu& v, uint64_t* value, uint8_t* size, bool advance) {
        if (!v.access.size || !v.access.write) return false;
        if (value) {
            const uint64_t raw = v.x[v.access.reg];
            const unsigned unused = 64 - v.access.size * 8u;
            *value = (raw << unused) >> unused;
        }
        if (size) *size = v.access.size;
        if (advance) v.pc += v.access.len, v.access.size = 0;
        return true;
    }

    // With interrupts off, and the guest's floating-point registers in the CPU. The caller restores sstatus.
    void run(Vcpu& v, uint32_t cpu, void*& last, abi::VmRun* run) {
        using namespace hw::riscv;
        if (run->flags & abi::kVmRunGprs) {
            for (size_t i = 0; i < 8; ++i) v.x[10 + i] = run->a[i];
            v.pc = run->pc;
        }
        if ((run->flags & abi::kVmRunMmio) && v.access.size) {
            const unsigned unused = 64 - v.access.size * 8u;
            const uint64_t value = v.access.sign ? static_cast<uint64_t>(static_cast<int64_t>(run->load << unused) >> unused) : run->load << unused >> unused;
            if (!v.access.write && v.access.reg) v.x[v.access.reg] = value;
            v.pc += v.access.len;
        }
        v.access.size = 0;
        const bool want_icache = (run->flags & abi::kVmRunFlush) != 0;
        if (want_icache) v.cpu = ~0u;
        if (run->flags & abi::kVmRunIrqs) v.pending = ((v.pending & ~run->irq_clear) | run->irq_set) & kVsInterrupts;

        const uint64_t sstatus = KRNL_CSR_READ("sstatus");
        KRNL_CSR_WRITE("sstatus", (sstatus & ~(kSstatusSpp | kSstatusSpie)) | (v.supervisor ? kSstatusSpp : 0));
        KRNL_CSR_WRITE(KRNL_CSR_HSTATUS, kHstatusSpv | kHstatusVtw | kHstatusVsxl64 | (v.supervisor ? kHstatusSpvp : 0));
        KRNL_CSR_WRITE("sepc", v.pc);
        KRNL_CSR_WRITE(KRNL_CSR_HEDELEG, kGuestExceptions);
        KRNL_CSR_WRITE(KRNL_CSR_HIDELEG, kVsInterrupts);
        KRNL_CSR_WRITE(KRNL_CSR_HCOUNTEREN, 7);
        KRNL_CSR_WRITE(KRNL_CSR_HTIMEDELTA, v.time_delta);
        KRNL_CSR_WRITE(KRNL_CSR_HVIP, v.pending);
        KRNL_CSR_WRITE(KRNL_CSR_VSSTATUS, v.sstatus);
        KRNL_CSR_WRITE(KRNL_CSR_VSIE, v.sie);
        KRNL_CSR_WRITE(KRNL_CSR_VSTVEC, v.stvec);
        KRNL_CSR_WRITE(KRNL_CSR_VSSCRATCH, v.sscratch);
        KRNL_CSR_WRITE(KRNL_CSR_VSEPC, v.sepc);
        KRNL_CSR_WRITE(KRNL_CSR_VSCAUSE, v.scause);
        KRNL_CSR_WRITE(KRNL_CSR_VSTVAL, v.stval);
        KRNL_CSR_WRITE(KRNL_CSR_VSATP, v.satp);
        KRNL_CSR_WRITE(KRNL_CSR_HGATP, kHgatpSv39x4 | (v.vm->root >> 12));
        // Only flush i-cache on explicit kVmRunFlush (remote fence.i / SMC) or CPU migration; normal TLB staleness only needs hfence.
        const bool migrated = v.cpu != cpu;
        if (stale(v, cpu, last)) {
            if (want_icache || migrated) asm volatile(".word %c0\n.word %c1\nfence.i" : : "i"(kInsnHfenceGvma), "i"(kInsnHfenceVvma) : "memory");
            else asm volatile(".word %c0\n.word %c1" : : "i"(kInsnHfenceGvma), "i"(kInsnHfenceVvma) : "memory");
        }

        hal_guest_enter(&v);

        const uint64_t cause = KRNL_CSR_READ("scause"), tval = KRNL_CSR_READ("stval");
        const uint64_t tval2 = KRNL_CSR_READ(KRNL_CSR_HTVAL), tinst = KRNL_CSR_READ(KRNL_CSR_HTINST);
        v.pc = KRNL_CSR_READ("sepc");
        v.supervisor = (KRNL_CSR_READ("sstatus") & kSstatusSpp) != 0;
        v.sstatus = KRNL_CSR_READ(KRNL_CSR_VSSTATUS), v.sie = KRNL_CSR_READ(KRNL_CSR_VSIE);
        v.stvec = KRNL_CSR_READ(KRNL_CSR_VSTVEC), v.sscratch = KRNL_CSR_READ(KRNL_CSR_VSSCRATCH);
        v.sepc = KRNL_CSR_READ(KRNL_CSR_VSEPC), v.scause = KRNL_CSR_READ(KRNL_CSR_VSCAUSE);
        v.stval = KRNL_CSR_READ(KRNL_CSR_VSTVAL), v.satp = KRNL_CSR_READ(KRNL_CSR_VSATP);
        v.pending = KRNL_CSR_READ(KRNL_CSR_HVIP);

        abi::VmExit& e = run->exit;
        e = abi::VmExit{};
        e.cause = cause, e.tval = tval, e.tval2 = tval2, e.tinst = tinst;
        e.reason = abi::kVmExitVendor;
        uint32_t insn = static_cast<uint32_t>(tval);
        if (cause & kCauseInterrupt) {
            e.reason = abi::kVmExitIntr;
        } else if (cause == kCauseEcallVs) {
            e.reason = abi::kVmExitVmmcall;
            v.pc += e.insn_len = 4;
        } else if (cause == kCauseVirtualInsn && (insn == kInsnWfi || (!insn && fetch(v.pc, &insn) && insn == kInsnWfi))) {
            e.reason = abi::kVmExitHlt;
            v.pc += e.insn_len = 4;
        } else if (cause == kCauseGuestFetch || cause == kCauseGuestLoad || cause == kCauseGuestStore) {
            e.reason = abi::kVmExitMmio;
            e.mmio_gpa = (tval2 << 2) | (tval & 3);
            e.mmio_write = cause == kCauseGuestStore;
            insn = static_cast<uint32_t>(tinst);
            if (cause != kCauseGuestFetch && (insn || fetch(v.pc, &insn)) && decode(insn, tinst != 0, v.access) &&
                v.access.write == (cause == kCauseGuestStore)) {
                e.mmio_size = v.access.size, e.insn_len = v.access.len;
                if (v.access.write) e.mmio_data = v.x[v.access.reg] << (64 - v.access.size * 8u) >> (64 - v.access.size * 8u);
            } else {
                v.access.size = 0;
            }
        }
        KRNL_CSR_WRITE(KRNL_CSR_HSTATUS, 0);
        KRNL_CSR_WRITE("sstatus", sstatus);
        for (size_t i = 0; i < 8; ++i) run->a[i] = v.x[10 + i];
        run->pc = v.pc, run->sip = v.pending, run->sie = v.sie << 1; // vsie has the supervisor's bits, one below hvip's
    }
};

} // namespace hal::riscv
