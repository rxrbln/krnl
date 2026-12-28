// Local APIC driver: xAPIC (MMIO, 8-bit ids) and x2APIC (MSR, 32-bit ids)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "x86_hwreg.h"

namespace hal::x86 {

class Lapic {
public:
    enum Reg : uint32_t {
        kId = 0x020, kTpr = 0x080, kEoi = 0x0B0, kSvr = 0x0F0, kEsr = 0x280, kIcrLow = 0x300, kIcrHigh = 0x310,
        kLvtTimer = 0x320, kTimerInit = 0x380, kTimerCount = 0x390, kTimerDiv = 0x3E0,
    };
    static constexpr uint8_t kSpuriousVector = 0xFF;
    static constexpr uint8_t kTimerVector = 0xF1;
    // xAPIC id 0xFF addresses all CPUs; IOAPIC and MSI destinations have the same 8 bits.
    static constexpr uint32_t kMaxXapicId = 0xFEu;

    static bool x2apic_supported() { return (cpuid_native(nullptr, 1, 0).c & (1u << 21)) != 0; }

    // Id of the calling CPU without touching the APIC: 32 bits from leaf 0x0B, else the initial xAPIC id.
    static uint32_t cpuid_apic_id() {
        if (cpuid_native(nullptr, 0, 0).a >= 0x0Bu) {
            const CpuidRegs r = cpuid_native(nullptr, 0x0Bu, 0);
            if (r.b != 0) return r.d;
        }
        return cpuid_native(nullptr, 1, 0).b >> 24;
    }

    // Boot CPU: takes the APIC into use. base is its MMIO address; want_x2apic selects MSR access when supported.
    void init_boot(uintptr_t base, bool want_x2apic) {
        base_ = base;
        uint64_t msr = 0;
        const bool on = cpu_has_msr() && rdmsr_native(nullptr, kApicBaseMsr, &msr) && (msr & kExtd) != 0;
        x2_ = on || (want_x2apic && cpu_has_msr() && x2apic_supported());
        init_cpu();
    }

    // Every CPU: same mode as the boot CPU, all priorities accepted, software enabled.
    void init_cpu() {
        if (base_ == 0) return;
        uint64_t msr = 0;
        if (cpu_has_msr() && rdmsr_native(nullptr, kApicBaseMsr, &msr)) {
            // x2APIC may only be entered from enabled xAPIC mode.
            if ((msr & kEnable) == 0) wrmsr(kApicBaseMsr, msr |= kEnable);
            if (x2_ && (msr & kExtd) == 0) wrmsr(kApicBaseMsr, msr |= kExtd);
        }
        write(kTpr, 0);
        write(kSvr, 0x100u | kSpuriousVector);
        write(kEsr, 0);
        write(kTimerInit, 0);
        write(kTimerDiv, 0x03u); // divide by 16
        write(kLvtTimer, kTimerVector);
    }

    bool active() const { return base_ != 0; }
    bool x2apic() const { return x2_; }
    uint32_t id() const {
        if (base_ == 0) return cpuid_native(nullptr, 1, 0).b >> 24; // a PC without one
        return x2_ ? read(kId) : read(kId) >> 24;
    }
    void eoi() const { if (base_ != 0) write(kEoi, 0); }

    void ipi(uint32_t apic_id, uint8_t vector) const { command(apic_id, 0x4000u | vector); }
    void nmi(uint32_t apic_id) const { command(apic_id, 0x4400u); }
    void init_assert(uint32_t apic_id) const { command(apic_id, 0xC500u); }
    void init_deassert(uint32_t apic_id) const { command(apic_id, 0x8500u); }
    void startup(uint32_t apic_id, uint8_t page) const { command(apic_id, 0x4600u | page); }

    void timer_restore_oneshot(uint8_t vector = kTimerVector) const {
        write(kTimerInit, 0);
        write(kTimerDiv, 0x03u); // divide by 16
        write(kLvtTimer, vector);
        timer_vec_ = vector;
        masked_ = false;
    }
    void timer_oneshot(uint8_t vector, uint32_t count) const {
        if (__builtin_expect(masked_ || vector != timer_vec_, 0)) {
            write(kTimerDiv, 0x03u); // divide by 16
            write(kLvtTimer, vector);
            timer_vec_ = vector;
            masked_ = false;
        }
        write(kTimerInit, count);
    }
    void timer_masked(uint32_t count) const {
        write(kTimerDiv, 0x03u); // divide by 16
        write(kLvtTimer, 1u << 16);
        write(kTimerInit, count);
        masked_ = true;
    } // counts without an interrupt
    uint32_t timer_count() const { return read(kTimerCount); }

private:
    static constexpr uint32_t kApicBaseMsr = 0x1Bu;
    static constexpr uint64_t kEnable = 1u << 11, kExtd = 1u << 10;

    static uint32_t msr_of(uint32_t reg) { return 0x800u + (reg >> 4); }
    static void wrmsr(uint32_t msr, uint64_t v) {
        asm volatile("wrmsr" : : "c"(msr), "a"(static_cast<uint32_t>(v)), "d"(static_cast<uint32_t>(v >> 32)) : "memory");
    }

    uint32_t read(uint32_t reg) const {
        if (x2_) {
            uint32_t lo, hi;
            asm volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr_of(reg)));
            return lo;
        }
        return *reinterpret_cast<const volatile uint32_t*>(base_ + reg);
    }
    void write(uint32_t reg, uint32_t v) const {
        if (x2_) wrmsr(msr_of(reg), v);
        else *reinterpret_cast<volatile uint32_t*>(base_ + reg) = v;
    }

    void command(uint32_t apic_id, uint32_t low) const {
        if (base_ == 0) return;
        if (x2_) {
            // x2APIC register writes are not serializing: make earlier stores visible first.
            asm volatile("mfence; lfence" ::: "memory");
            wrmsr(msr_of(kIcrLow), (static_cast<uint64_t>(apic_id) << 32) | low);
            return;
        }
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        for (uint32_t i = 0; i < 100000u && (read(kIcrLow) & (1u << 12)) != 0; ++i) asm volatile("pause");
        write(kIcrHigh, apic_id << 24);
        write(kIcrLow, low);
    }

    uintptr_t base_ = 0;
    bool x2_ = false;
    mutable uint8_t timer_vec_ = kTimerVector;
    mutable bool masked_ = false;
};

} // namespace hal::x86
