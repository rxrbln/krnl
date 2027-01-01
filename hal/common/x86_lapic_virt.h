// In-kernel virtual Local APIC (xAPIC + x2APIC + TSC-deadline + IPI/MSI + KVM PV hypercalls)
// and shared x86/x86_64 MMIO instruction decoder for AMD SVM and Intel VT-x split-IRQChip
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../../kern/spinlock.h"
#include "hw/apic.h"
#include "hw/x86_regs.h"

namespace hal::x86 {

struct VirtIrqChip;

inline uint64_t lapic_rdtsc() {
    uint32_t lo = 0, hi = 0;
    asm volatile("rdtsc" : "=a"(lo), "=d"(hi));
    return (static_cast<uint64_t>(hi) << 32) | lo;
}

// Portable (a * b) / c without compiler-rt __udivti3; saturates on 64-bit overflow.
inline uint64_t lapic_muldiv(uint64_t a, uint64_t b, uint64_t c) {
    if (c == 0 || a == 0 || b == 0) return 0;
#if defined(__x86_64__)
    uint64_t lo = a, hi = 0;
    asm("mulq %2" : "+a"(lo), "=d"(hi) : "rm"(b) : "cc");
    if (hi >= c) return ~uint64_t{0};
    asm("divq %2" : "+a"(lo), "+d"(hi) : "rm"(c) : "cc");
    return lo;
#else
    const uint64_t q = a / c, r = a % c;
    const uint64_t hi = (q > (~uint64_t{0}) / b) ? ~uint64_t{0} : q * b;
    const uint64_t lo = (r > (~uint64_t{0}) / b) ? ((r >> 16) * (b >> 16) / (c >> 32 ? c >> 32 : 1u)) : (r * b) / c;
    return lo >= ~uint64_t{0} - hi ? ~uint64_t{0} : hi + lo;
#endif
}

// Per-vCPU virtual Local APIC (Intel SDM Vol 3A ch. 12).
// IRR/TMR/ESR/mode/wait flags use atomics so cross-vCPU IPI/MSI/KVM_HC_SEND_IPI delivery is lock-free.
struct VirtLapic {
    static constexpr uint32_t kWords = 8u;
    static constexpr uint32_t kLvts = 6u;
    static constexpr uint32_t kVersion = 0x14u;
    static constexpr uint32_t kLvtTimer = 0u;
    static constexpr uint32_t kLvtLint0 = 2u;
    static constexpr uint64_t kMinPeriodicNs = 10'000ULL; // 100 kHz cap against tiny-period IRQ storm
    static constexpr uint64_t kDefaultBusHz = 1'000'000'000ULL; // 1 GHz (1 ns tick, matches vrtl)

    VirtIrqChip* chip = nullptr;
    VirtLapic*   next = nullptr;
    uint32_t id = 0;
    alignas(8) uint64_t apic_base = hw::kLapicBase | hw::kApicBaseEnable;
    uint32_t svr = 0xFFu;
    uint32_t tpr = 0;
    uint32_t ldr = 0;
    uint32_t dfr = ~0u;
    uint32_t esr = 0;
    uint32_t esr_pending = 0;
    uint32_t lvt[kLvts]{};
    uint32_t irr[kWords]{};
    uint32_t isr[kWords]{};
    uint32_t tmr[kWords]{};
    uint8_t irr_mask = 0;
    uint32_t icr_lo = 0;
    uint32_t icr_hi = 0;
    uint32_t timer_init = 0;
    uint32_t timer_div = 0;
    uint64_t timer_deadline_tsc = 0;
    uint64_t timer_period_tsc = 0;
    uint64_t tsc_deadline = 0;
    uint64_t tsc_offset = 0;

    uint64_t guest_rdtsc() const { return lapic_rdtsc() + tsc_offset; }

    // Cross-vCPU synchronization & wakeup flags
    volatile uint32_t in_guest = 0;    // host CPU id + 1 while inside vCPU run loop
    volatile uint32_t waiting = 0;     // 1 while thread is parked in WaitOn::kVcpu
    volatile uint32_t wake = 0;        // 1 when another vCPU/MSI/IRQ requested wakeup
    volatile uint32_t pending_nmi = 0; // queued NMI from ICR/MSI/kVmSetIrq
    volatile uint32_t pv_unhalt = 0;   // queued KVM_HC_KICK_CPU unhalt
    volatile uint32_t pending_init = 0;
    volatile uint32_t pending_sipi = 0; // 0x100 | vector when SIPI arrived
    bool wait_for_sipi = false;

    void init(VirtIrqChip* owner, uint32_t apic_id) {
        chip = owner;
        id = apic_id;
        apic_base = hw::kLapicBase | hw::kApicBaseEnable | (id == 0 ? hw::kApicBaseBsp : 0ULL);
        wait_for_sipi = false;
        __atomic_store_n(&in_guest, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&waiting, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&wake, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&pending_nmi, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&pv_unhalt, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&pending_init, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&pending_sipi, 0u, __ATOMIC_RELAXED);
        reset();
    }

    void reset() {
        for (uint32_t i = 0; i < kWords; ++i) {
            __atomic_store_n(&irr[i], 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&tmr[i], 0u, __ATOMIC_RELAXED);
            isr[i] = 0u;
        }
        __atomic_store_n(&irr_mask, uint8_t{0}, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        tpr = esr = icr_hi = icr_lo = timer_init = timer_div = 0u;
        __atomic_store_n(&esr_pending, 0u, __ATOMIC_RELAXED);
        svr = 0xFFu;
        __atomic_store_n(&dfr, ~0u, __ATOMIC_RELAXED);
        for (uint32_t& v : lvt) v = hw::kApicLvtMasked;
        if (id == 0) lvt[kLvtLint0] = hw::kApicExtInt << hw::kApicModeShift;
        timer_deadline_tsc = 0;
        timer_period_tsc = 0;
        tsc_deadline = 0;
        set_mode(apic_base);
    }

    uint64_t load_apic_base() const {
        if constexpr (sizeof(uintptr_t) == 8) return __atomic_load_n(&apic_base, __ATOMIC_ACQUIRE);
        return apic_base;
    }
    void store_apic_base(uint64_t v) {
        if constexpr (sizeof(uintptr_t) == 8) __atomic_store_n(&apic_base, v, __ATOMIC_RELEASE);
        else apic_base = v;
    }

    bool x2() const { return (load_apic_base() & hw::kApicBaseX2) != 0ULL; }
    bool hw_enabled() const { return (load_apic_base() & hw::kApicBaseEnable) != 0ULL; }
    bool enabled() const { return hw_enabled() && (__atomic_load_n(&svr, __ATOMIC_RELAXED) & hw::kApicSvrEnable) != 0u; }
    bool in_memory() const { return hw_enabled() && !x2(); }
    uint64_t base_addr() const { return load_apic_base() & 0x000FFFFFFFFFF000ULL; }
    bool tsc_deadline_mode() const { return ((lvt[kLvtTimer] >> 17) & 3u) == 2u; }

    void set_mode(uint64_t v) {
        const uint64_t old = load_apic_base();
        const uint64_t keep_addr = (v & 0x000FFFFFFFFFF000ULL) ? (v & 0x000FFFFFFFFFF000ULL) : static_cast<uint64_t>(hw::kLapicBase);
        const uint64_t nb = keep_addr | (v & (hw::kApicBaseEnable | hw::kApicBaseX2)) | (id == 0 ? hw::kApicBaseBsp : 0ULL);
        store_apic_base(nb);
        if (nb & hw::kApicBaseX2) {
            __atomic_store_n(&ldr, ((id >> 4) << 16) | (1u << (id & 15u)), __ATOMIC_RELEASE);
        } else if ((old & hw::kApicBaseX2) != 0ULL || ((old & hw::kApicBaseEnable) == 0ULL && (nb & hw::kApicBaseEnable) != 0ULL)) {
            __atomic_store_n(&ldr, 0u, __ATOMIC_RELEASE);
        }
    }

    int32_t highest_irr() const {
        const uint8_t mask = __atomic_load_n(&irr_mask, __ATOMIC_RELAXED);
        if (__builtin_expect(mask == 0u, 1)) return -1;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        for (int32_t i = kWords; i-- > 0;)
            if ((mask & (1u << i)) != 0u)
                if (const uint32_t w = __atomic_load_n(&irr[i], __ATOMIC_RELAXED)) return i * 32 + 31 - __builtin_clz(w);
        return -1;
    }

    static int32_t highest_atomic(const uint32_t (&bits)[kWords]) {
        uint32_t any = 0;
        for (uint32_t i = 0; i < kWords; ++i) any |= __atomic_load_n(&bits[i], __ATOMIC_RELAXED);
        if (__builtin_expect(any == 0, 1)) return -1;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        for (int32_t i = kWords; i-- > 0;)
            if (const uint32_t w = __atomic_load_n(&bits[i], __ATOMIC_RELAXED)) return i * 32 + 31 - __builtin_clz(w);
        return -1;
    }

    static int32_t highest_local(const uint32_t (&bits)[kWords]) {
        for (int32_t i = kWords; i-- > 0;)
            if (const uint32_t w = bits[i]) return i * 32 + 31 - __builtin_clz(w);
        return -1;
    }

    uint32_t priority() const {
        const int32_t serving = highest_local(isr);
        const uint32_t in_service = serving < 0 ? 0u : static_cast<uint32_t>(serving) & 0xF0u;
        return (tpr & 0xF0u) >= in_service ? (tpr & 0xF0u) : in_service;
    }

    bool raise(uint32_t vec, bool level = false) {
        if (vec < 16u || vec >= 256u) {
            __atomic_or_fetch(&esr_pending, 1u << 6, __ATOMIC_RELAXED);
            return false;
        }
        const uint32_t word = vec / 32u;
        const uint32_t bit = 1u << (vec % 32u);
        if (level) __atomic_or_fetch(&tmr[word], bit, __ATOMIC_RELEASE);
        else __atomic_and_fetch(&tmr[word], ~bit, __ATOMIC_RELEASE);
        const bool fresh = (__atomic_fetch_or(&irr[word], bit, __ATOMIC_SEQ_CST) & bit) == 0u;
        __atomic_or_fetch(&irr_mask, static_cast<uint8_t>(1u << word), __ATOMIC_RELEASE);
        return fresh;
    }

    bool accepts(uint32_t dest, bool logical) const {
        const bool is_x2 = x2();
        const uint32_t cur_ldr = __atomic_load_n(&ldr, __ATOMIC_ACQUIRE);
        if (!logical) return dest == id || dest == (is_x2 ? ~0u : 0xFFu);
        if (is_x2) return dest == ~0u || ((dest >> 16) == (cur_ldr >> 16) && (dest & cur_ldr & 0xFFFFu) != 0u);
        const bool flat = (__atomic_load_n(&dfr, __ATOMIC_ACQUIRE) >> 28) == 15u;
        return flat ? ((cur_ldr >> 24) & dest) != 0u
                    : ((dest >> 4) == (cur_ldr >> 28) || (dest >> 4) == 15u) && ((dest & (cur_ldr >> 24) & 15u) != 0u);
    }

    int32_t pending_vector() const {
        if (!enabled()) return -1;
        const int32_t vec = highest_irr();
        return (vec >= 0 && (static_cast<uint32_t>(vec) >> 4) > (priority() >> 4)) ? vec : -1;
    }

    // Class of highest IRR vector currently masked solely by TPR (above highest ISR), for VMX TPR_THRESHOLD.
    uint32_t tpr_threshold() const {
        if (!enabled()) return 0u;
        const int32_t vec = highest_irr();
        if (vec < 0) return 0u;
        const uint32_t vclass = static_cast<uint32_t>(vec) >> 4;
        const int32_t serving = highest_local(isr);
        const uint32_t isr_class = serving >= 0 ? (static_cast<uint32_t>(serving) >> 4) : 0u;
        return (vclass > isr_class && vclass <= (tpr >> 4)) ? vclass : 0u;
    }

    void ack_vector(uint32_t vec) {
        if (vec < 16u || vec >= 256u) return;
        const uint32_t word = vec / 32u;
        const uint32_t bit = 1u << (vec % 32u);
        const uint32_t rem = __atomic_and_fetch(&irr[word], ~bit, __ATOMIC_ACQ_REL);
        if (rem == 0u) {
            __atomic_and_fetch(&irr_mask, static_cast<uint8_t>(~(1u << word)), __ATOMIC_SEQ_CST);
            if (__atomic_load_n(&irr[word], __ATOMIC_SEQ_CST) != 0u)
                __atomic_or_fetch(&irr_mask, static_cast<uint8_t>(1u << word), __ATOMIC_RELEASE);
        }
        isr[word] |= bit;
    }

    int32_t eoi_level_vec = -1;

    void eoi() {
        const int32_t vec = highest_local(isr);
        if (vec < 0) return;
        const uint32_t word = static_cast<uint32_t>(vec) / 32u;
        const uint32_t bit = 1u << (vec % 32);
        isr[word] &= ~bit;
        if (__atomic_load_n(&tmr[word], __ATOMIC_ACQUIRE) & bit) eoi_level_vec = vec;
    }

    int32_t take_level_eoi() {
        const int32_t v = eoi_level_vec;
        eoi_level_vec = -1;
        return v;
    }

    bool take_pending_nmi() {
        if (__builtin_expect(__atomic_load_n(&pending_nmi, __ATOMIC_RELAXED) == 0u, 1)) return false;
        return __atomic_exchange_n(&pending_nmi, 0u, __ATOMIC_ACQ_REL) != 0u;
    }

    bool take_pv_unhalt() {
        if (__builtin_expect(__atomic_load_n(&pv_unhalt, __ATOMIC_RELAXED) == 0u, 1)) return false;
        return __atomic_exchange_n(&pv_unhalt, 0u, __ATOMIC_ACQ_REL) != 0u;
    }

    uint32_t divisor() const {
        return 1u << ((((timer_div & 3u) | ((timer_div >> 1) & 4u)) + 1u) & 7u);
    }

    uint32_t* lvt_ptr(uint32_t reg) {
        static constexpr uint32_t kRegs[kLvts] = {
            hw::kApicLvtTimer, hw::kApicLvtPerf, hw::kApicLvtLint0,
            hw::kApicLvtLint1, hw::kApicLvtError, hw::kApicLvtThermal
        };
        for (uint32_t i = 0; i < kLvts; ++i)
            if (kRegs[i] == reg) return &lvt[i];
        return nullptr;
    }

    // Defined out-of-line below once VirtIrqChip is complete.
    inline void start_timer();
    inline void tick_timer();
    inline uint64_t next_deadline_ns() const;
    inline uint32_t read_reg(uint32_t off) const;
    inline void write_reg(uint32_t off, uint32_t val);
    inline bool read_msr(uint32_t msr, uint64_t* val) const;
    inline bool write_msr(uint32_t msr, uint64_t val);
    inline bool deliver_msi(uint64_t addr, uint32_t data);
    inline void send_icr(uint64_t icr);
};

// Per-VM in-kernel x86_64 split-IRQChip coordinator (Local APICs + IPI/MSI/KVM PV routing).
struct VirtIrqChip {
    static constexpr uint32_t kMaxVcpus = 64u;
    static constexpr uint32_t kKvmHcKickCpu = 5u;
    static constexpr uint32_t kKvmHcSendIpi = 10u;

    kern::SpinLock lock;
    bool enabled = false;
    uint32_t count = 0;
    volatile uint32_t wakes = 0;
    uint64_t tsc_hz = 2'000'000'000ULL;
    uint64_t bus_hz = VirtLapic::kDefaultBusHz;
    uint64_t timer_freq_hz = 0;
    uint64_t (*timer_now)() = nullptr;
    void (*kick_cpu)(uint32_t cpu) = nullptr;
    VirtLapic* vcpus[kMaxVcpus]{};

    void enable(uint64_t host_tsc_hz, uint64_t host_timer_hz, uint64_t (*now_fn)(), void (*kick_fn)(uint32_t), uint64_t lapic_bus_hz = 0) {
        kern::SpinLockGuard g(lock);
        tsc_hz = host_tsc_hz ? host_tsc_hz : 2'000'000'000ULL;
        bus_hz = lapic_bus_hz ? lapic_bus_hz : VirtLapic::kDefaultBusHz;
        timer_freq_hz = host_timer_hz;
        timer_now = now_fn;
        kick_cpu = kick_fn;
        enabled = true;
    }

    void add_vcpu(VirtLapic& lapic) {
        kern::SpinLockGuard g(lock);
        const uint32_t id = count;
        lapic.init(this, id);
        if (id < kMaxVcpus) vcpus[id] = &lapic;
        __atomic_store_n(&count, id + 1u, __ATOMIC_RELEASE);
    }

    VirtLapic* by_id(uint32_t apic_id) const {
        const uint32_t n = __atomic_load_n(&count, __ATOMIC_ACQUIRE);
        if (apic_id < n && apic_id < kMaxVcpus && vcpus[apic_id] && vcpus[apic_id]->id == apic_id) return vcpus[apic_id];
        for (uint32_t i = 0; i < n && i < kMaxVcpus; ++i)
            if (vcpus[i] && vcpus[i]->id == apic_id) return vcpus[i];
        return nullptr;
    }

    void poke(VirtLapic& target, const VirtLapic* self = nullptr) {
        if (&target == self) return;
        if (const uint32_t at = __atomic_load_n(&target.in_guest, __ATOMIC_SEQ_CST)) {
            if (kick_cpu) kick_cpu(at - 1u);
        } else if (__atomic_load_n(&target.waiting, __ATOMIC_SEQ_CST)) {
            __atomic_store_n(&target.waiting, 0u, __ATOMIC_SEQ_CST);
            __atomic_store_n(&target.wake, 1u, __ATOMIC_SEQ_CST);
            __atomic_store_n(&wakes, 1u, __ATOMIC_SEQ_CST);
        }
    }

    uint32_t next_wake() {
        if (!__atomic_load_n(&wakes, __ATOMIC_SEQ_CST)) return 0u;
        const uint32_t n = __atomic_load_n(&count, __ATOMIC_ACQUIRE);
        for (uint32_t i = 0; i < n && i < kMaxVcpus; ++i) {
            if (vcpus[i] && __atomic_exchange_n(&vcpus[i]->wake, 0u, __ATOMIC_ACQ_REL) != 0u) {
                return i + 1u;
            }
        }
        __atomic_store_n(&wakes, 0u, __ATOMIC_SEQ_CST);
        // Re-check once to avoid clearing a concurrent wake
        for (uint32_t i = 0; i < n && i < kMaxVcpus; ++i) {
            if (vcpus[i] && __atomic_exchange_n(&vcpus[i]->wake, 0u, __ATOMIC_ACQ_REL) != 0u) {
                __atomic_store_n(&wakes, 1u, __ATOMIC_SEQ_CST);
                return i + 1u;
            }
        }
        return 0u;
    }

    // Returns true if vCPU has no deliverable interrupt/NMI/SIPI/unhalt pending and should park until *until.
    bool vcpu_wait(VirtLapic& lapic, bool irq_enabled, uint64_t* until) {
        if (until) *until = 0;
        __atomic_store_n(&lapic.waiting, 1u, __ATOMIC_SEQ_CST);
        if (!lapic.wait_for_sipi && irq_enabled) lapic.tick_timer();
        const bool ready = (!lapic.wait_for_sipi &&
                            ((irq_enabled && lapic.pending_vector() >= 0) ||
                             __atomic_load_n(&lapic.pending_nmi, __ATOMIC_ACQUIRE) != 0u ||
                             __atomic_load_n(&lapic.pv_unhalt, __ATOMIC_ACQUIRE) != 0u)) ||
                           __atomic_load_n(&lapic.pending_init, __ATOMIC_ACQUIRE) != 0u ||
                           __atomic_load_n(&lapic.pending_sipi, __ATOMIC_ACQUIRE) != 0u;
        if (ready) {
            __atomic_store_n(&lapic.waiting, 0u, __ATOMIC_SEQ_CST);
            return false;
        }
        if (until && !lapic.wait_for_sipi && irq_enabled && timer_now && timer_freq_hz != 0) {
            const uint64_t ns = lapic.next_deadline_ns();
            if (ns != 0) {
                const uint64_t ticks = lapic_muldiv(ns, timer_freq_hz, 1'000'000'000ULL);
                const uint64_t now = timer_now();
                const uint64_t delta = ticks ? ticks : 1u;
                *until = (~uint64_t{0} - now > delta) ? (now + delta) : ~uint64_t{0};
            }
        }
        return true;
    }

    bool deliver_one(VirtLapic& dst, uint32_t vec, uint32_t mode, bool level, const VirtLapic* self) {
        switch (mode) {
        case hw::kApicFixed:
        case hw::kApicLowest:
            if (!dst.enabled()) return false;
            if (dst.raise(vec, level)) poke(dst, self);
            return vec >= 16u && vec < 256u;
        case hw::kApicNmi:
            __atomic_store_n(&dst.pending_nmi, 1u, __ATOMIC_SEQ_CST);
            poke(dst, self);
            return true;
        case hw::kApicInit:
            __atomic_store_n(&dst.pending_init, 1u, __ATOMIC_SEQ_CST);
            poke(dst, self);
            return true;
        case hw::kApicStartup:
            __atomic_store_n(&dst.pending_sipi, 0x100u | (vec & 0xFFu), __ATOMIC_SEQ_CST);
            poke(dst, self);
            return true;
        default:
            return false;
        }
    }

    bool route_interrupt(uint32_t dest, uint32_t vec, uint32_t mode, bool logical, bool level,
                         uint32_t shorthand, const VirtLapic* self) {
        const uint32_t n = __atomic_load_n(&count, __ATOMIC_ACQUIRE);
        if (shorthand == 0u && !logical && dest < n && dest < kMaxVcpus && vcpus[dest] && vcpus[dest]->id == dest) {
            return deliver_one(*vcpus[dest], vec, mode, level, self);
        }
        bool delivered = false;
        for (uint32_t i = 0; i < n && i < kMaxVcpus; ++i) {
            VirtLapic* t = vcpus[i];
            if (!t) continue;
            const bool match = (shorthand == 1u) ? (t == self)
                             : (shorthand == 2u) ? true
                             : (shorthand == 3u) ? (t != self)
                             : t->accepts(dest, logical);
            if (!match) continue;
            if (deliver_one(*t, vec, mode, level, self)) {
                delivered = true;
                if (mode == hw::kApicLowest) return true;
            }
        }
        return delivered;
    }

    bool deliver_msi(uint64_t addr, uint32_t data) {
        if ((addr & hw::kMsiAddressMask) != hw::kMsiAddress) return false;
        const uint32_t dest = static_cast<uint32_t>((addr >> hw::kMsiDestShift) & 0xFFu);
        const bool logical = (addr & hw::kMsiLogical) != 0;
        const uint32_t vec = data & 0xFFu;
        const uint32_t mode = (data & hw::kApicModeMask) >> hw::kApicModeShift;
        const bool level = (data & hw::kApicLevel) != 0;
        return route_interrupt(dest, vec, mode, logical, level, 0u, nullptr);
    }

    bool set_irq(uint32_t vcpu_idx, uint32_t irq, bool level) {
        const uint32_t vec = irq & 0xFFu;
        const bool trig_level = (irq & hw::kApicLevel) != 0u;
        if (vec != hw::kVecNmi && vec < 16u) return false;
        if (!level) return true; // de-assert
        const uint32_t mode = (vec == hw::kVecNmi) ? hw::kApicNmi : hw::kApicFixed;
        if (vcpu_idx == ~0u) {
            return route_interrupt(0xFFu, vec, mode, false, trig_level, 2u, nullptr);
        }
        VirtLapic* dst = by_id(vcpu_idx);
        if (!dst) return false;
        return deliver_one(*dst, vec, mode, trig_level, nullptr);
    }

    void kick_vcpu(uint32_t target_id, const VirtLapic* self = nullptr) {
        if (VirtLapic* dst = by_id(target_id)) {
            __atomic_store_n(&dst->pv_unhalt, 1u, __ATOMIC_SEQ_CST);
            poke(*dst, self);
        }
    }

    void send_ipi_pv(const VirtLapic* self, uint64_t mask_lo, uint64_t mask_hi, uint32_t min_apic_id, uint32_t icr_lo) {
        const uint32_t vec = icr_lo & 0xFFu;
        const uint32_t mode = (icr_lo & hw::kApicModeMask) >> hw::kApicModeShift;
        auto scan = [&](uint64_t mask, uint32_t base_id) {
            while (mask != 0ULL) {
                const uint32_t bit = static_cast<uint32_t>(__builtin_ctzll(mask));
                mask &= mask - 1ULL;
                if (bit > ~0u - base_id) continue;
                if (VirtLapic* dst = by_id(base_id + bit)) {
                    (void)deliver_one(*dst, vec, mode, false, self);
                }
            }
        };
        scan(mask_lo, min_apic_id);
        if (min_apic_id <= ~0u - 64u) scan(mask_hi, min_apic_id + 64u);
    }
};

// Out-of-line VirtLapic method definitions
inline void VirtLapic::start_timer() {
    if (tsc_deadline_mode()) return;
    if (timer_init == 0u || !chip) {
        timer_deadline_tsc = 0;
        timer_period_tsc = 0;
        return;
    }
    uint64_t period_bus = static_cast<uint64_t>(timer_init) * divisor();
    const uint64_t min_bus = lapic_muldiv(kMinPeriodicNs, chip->bus_hz, 1'000'000'000ULL);
    if (((lvt[kLvtTimer] >> 17) & 3u) == 1u && period_bus < min_bus) period_bus = min_bus;
    const uint64_t period_tsc = lapic_muldiv(period_bus, chip->tsc_hz, chip->bus_hz);
    timer_period_tsc = period_tsc;
    const uint64_t now = guest_rdtsc();
    const uint64_t delta = period_tsc ? period_tsc : 1u;
    timer_deadline_tsc = (~uint64_t{0} - now > delta) ? (now + delta) : ~uint64_t{0};
}

inline void VirtLapic::tick_timer() {
    if (!chip) return;
    if (tsc_deadline_mode()) {
        if (tsc_deadline == 0ULL) return;
        const uint64_t now = guest_rdtsc();
        if (now >= tsc_deadline) {
            tsc_deadline = 0ULL;
            timer_deadline_tsc = 0ULL;
            if ((lvt[kLvtTimer] & hw::kApicLvtMasked) == 0u) raise(lvt[kLvtTimer] & 0xFFu, false);
        }
        return;
    }
    if (timer_deadline_tsc == 0ULL) return;
    const uint64_t now = guest_rdtsc();
    if (now < timer_deadline_tsc) return;
    if ((lvt[kLvtTimer] & hw::kApicLvtMasked) == 0u) raise(lvt[kLvtTimer] & 0xFFu, false);
    if (((lvt[kLvtTimer] >> 17) & 3u) == 1u && timer_init != 0u) {
        uint64_t period_tsc = timer_period_tsc;
        if (period_tsc == 0ULL) {
            uint64_t period_bus = static_cast<uint64_t>(timer_init) * divisor();
            const uint64_t min_bus = lapic_muldiv(kMinPeriodicNs, chip->bus_hz, 1'000'000'000ULL);
            if (period_bus < min_bus) period_bus = min_bus;
            period_tsc = lapic_muldiv(period_bus, chip->tsc_hz, chip->bus_hz);
            timer_period_tsc = period_tsc;
        }
        if (period_tsc != 0ULL) {
            const uint64_t steps = (now - timer_deadline_tsc) / period_tsc + 1u;
            const uint64_t adv = steps > (~uint64_t{0} - timer_deadline_tsc) / period_tsc
                               ? (~uint64_t{0} - timer_deadline_tsc)
                               : steps * period_tsc;
            timer_deadline_tsc += adv;
            return;
        }
    }
    timer_deadline_tsc = 0ULL;
}

inline uint64_t VirtLapic::next_deadline_ns() const {
    if (!chip || chip->tsc_hz == 0ULL || !enabled() || (lvt[kLvtTimer] & hw::kApicLvtMasked) != 0u) return 0ULL;
    const uint64_t dl = tsc_deadline_mode() ? tsc_deadline : timer_deadline_tsc;
    if (dl == 0ULL) return 0ULL;
    const uint64_t now = guest_rdtsc();
    if (dl <= now) return 1ULL;
    const uint64_t ns = lapic_muldiv(dl - now, 1'000'000'000ULL, chip->tsc_hz);
    return ns ? ns : 1ULL;
}

inline uint32_t VirtLapic::read_reg(uint32_t off) const {
    if (off >= hw::kApicIsr && off < hw::kApicIsr + kWords * 16u) return isr[(off - hw::kApicIsr) / 16u];
    if (off >= hw::kApicTmr && off < hw::kApicTmr + kWords * 16u) return __atomic_load_n(&tmr[(off - hw::kApicTmr) / 16u], __ATOMIC_ACQUIRE);
    if (off >= hw::kApicIrr && off < hw::kApicIrr + kWords * 16u) return __atomic_load_n(&irr[(off - hw::kApicIrr) / 16u], __ATOMIC_ACQUIRE);
    switch (off) {
    case hw::kApicId: return x2() ? id : (id << 24);
    case hw::kApicVersion: return kVersion | ((kLvts - 1u) << 16);
    case hw::kApicTpr: return tpr;
    case hw::kApicPpr: return priority();
    case hw::kApicLdr: return __atomic_load_n(&ldr, __ATOMIC_ACQUIRE);
    case hw::kApicDfr: return __atomic_load_n(&dfr, __ATOMIC_ACQUIRE);
    case hw::kApicSvr: return __atomic_load_n(&svr, __ATOMIC_ACQUIRE);
    case hw::kApicEsr: return esr;
    case hw::kApicIcrLow: return icr_lo;
    case hw::kApicIcrHigh: return icr_hi;
    case hw::kApicTimerInit: return timer_init;
    case hw::kApicTimerDiv: return timer_div;
    case hw::kApicTimerCount: {
        if (timer_deadline_tsc == 0ULL || tsc_deadline_mode() || !chip || chip->tsc_hz == 0ULL) return 0u;
        const uint64_t now = guest_rdtsc();
        if (timer_deadline_tsc <= now) return 0u;
        const uint64_t rem_bus = lapic_muldiv(timer_deadline_tsc - now, chip->bus_hz, chip->tsc_hz);
        const uint64_t cnt = rem_bus / divisor();
        return cnt > 0xFFFFFFFFULL ? 0xFFFFFFFFu : static_cast<uint32_t>(cnt);
    }
    default: {
        const uint32_t* p = const_cast<VirtLapic*>(this)->lvt_ptr(off);
        return p ? *p : 0u;
    }
    }
}

inline void VirtLapic::send_icr(uint64_t icr) {
    if (!chip) return;
    const uint32_t lo = static_cast<uint32_t>(icr);
    const uint32_t dest = static_cast<uint32_t>(icr >> 32);
    const uint32_t mode = (lo & hw::kApicModeMask) >> hw::kApicModeShift;
    if (mode == hw::kApicInit && (lo & hw::kApicLevel) && !(lo & hw::kApicAssert)) return; // INIT de-assert
    if ((mode == hw::kApicFixed || mode == hw::kApicLowest) && (lo & 0xFFu) < 16u) {
        __atomic_or_fetch(&esr_pending, 1u << 5, __ATOMIC_RELAXED);
        return;
    }
    const uint32_t shorthand = (lo >> hw::kApicShorthandShift) & 3u;
    (void)chip->route_interrupt(dest, lo & 0xFFu, mode, (lo & hw::kApicLogical) != 0u, false, shorthand, this);
}

inline void VirtLapic::write_reg(uint32_t off, uint32_t val) {
    switch (off) {
    case hw::kApicTpr:
        tpr = val & 0xFFu;
        break;
    case hw::kApicEoi:
        eoi();
        break;
    case hw::kApicLdr:
        if (!x2()) __atomic_store_n(&ldr, val & 0xFF000000u, __ATOMIC_RELEASE);
        break;
    case hw::kApicDfr:
        __atomic_store_n(&dfr, val | 0x0FFFFFFFu, __ATOMIC_RELEASE);
        break;
    case hw::kApicSvr:
        if ((svr & hw::kApicSvrEnable) && !(val & hw::kApicSvrEnable)) {
            for (uint32_t& l : lvt) l |= hw::kApicLvtMasked;
        }
        __atomic_store_n(&svr, val & 0x1FFu, __ATOMIC_RELEASE);
        break;
    case hw::kApicEsr:
        esr = __atomic_exchange_n(&esr_pending, 0u, __ATOMIC_RELAXED);
        break;
    case hw::kApicIcrHigh:
        icr_hi = val;
        break;
    case hw::kApicIcrLow:
        icr_lo = val & ~hw::kApicPending;
        send_icr((static_cast<uint64_t>(x2() ? icr_hi : (icr_hi >> 24)) << 32) | val);
        break;
    case hw::kApicTimerInit:
        timer_init = val;
        start_timer();
        break;
    case hw::kApicTimerDiv:
        timer_div = val & 0xBu;
        timer_period_tsc = 0;
        break;
    case hw::kApicSelfIpi:
        if (x2()) (void)raise(val & 0xFFu, false);
        break;
    default:
        if (uint32_t* entry = lvt_ptr(off)) {
            if (entry == &lvt[kLvtTimer]) {
                if (tsc_deadline_mode() != (((val >> 17) & 3u) == 2u)) {
                    timer_deadline_tsc = 0;
                    timer_period_tsc = 0;
                    tsc_deadline = 0;
                } else if (((lvt[kLvtTimer] >> 17) & 3u) != ((val >> 17) & 3u)) {
                    timer_period_tsc = 0;
                }
            }
            *entry = val & 0x7FFFFu & ~hw::kApicPending;
        }
        break;
    }
}

inline bool VirtLapic::read_msr(uint32_t msr, uint64_t* val) const {
    if (!val) return false;
    if (msr == hw::kMsrApicBase) {
        *val = load_apic_base();
        return true;
    }
    if (msr == hw::kMsrTscDeadline) {
        *val = tsc_deadline;
        return true;
    }
    if (!x2() || msr < hw::kMsrX2Apic || msr >= hw::kMsrX2ApicEnd) return false;
    const uint32_t reg = (msr - hw::kMsrX2Apic) * 16u;
    if (reg == hw::kApicIcrHigh || reg == hw::kApicDfr || reg == hw::kApicEoi || reg == hw::kApicSelfIpi) return false;
    uint64_t out = read_reg(reg);
    if (reg == hw::kApicIcrLow) out |= static_cast<uint64_t>(icr_hi) << 32;
    *val = out;
    return true;
}

inline bool VirtLapic::write_msr(uint32_t msr, uint64_t val) {
    if (msr == hw::kMsrApicBase) {
        if ((val & 0x2FFULL) != 0ULL || (val >> 52) != 0ULL) return false;
        if ((val & hw::kApicBaseX2) && !(val & hw::kApicBaseEnable)) return false;
        if (x2() && (val & hw::kApicBaseEnable) && !(val & hw::kApicBaseX2)) return false;
        set_mode(val);
        return true;
    }
    if (msr == hw::kMsrTscDeadline) {
        if (!tsc_deadline_mode()) return true;
        tsc_deadline = val;
        if (val == 0ULL) timer_deadline_tsc = 0ULL;
        else if (val <= guest_rdtsc()) tick_timer();
        return true;
    }
    if (!x2() || msr < hw::kMsrX2Apic || msr >= hw::kMsrX2ApicEnd) return false;
    const uint32_t reg = (msr - hw::kMsrX2Apic) * 16u;
    if (reg == hw::kApicIcrHigh || reg == hw::kApicDfr) return false;
    if (reg == hw::kApicId || reg == hw::kApicVersion || reg == hw::kApicPpr || reg == hw::kApicLdr ||
        reg == hw::kApicTimerCount || (reg >= hw::kApicIsr && reg < hw::kApicIrr + kWords * 16u)) {
        return false;
    }
    if (reg != hw::kApicIcrLow && (val >> 32) != 0ULL) return false;
    if ((reg == hw::kApicEoi || reg == hw::kApicEsr) && val != 0ULL) return false;
    if (reg == hw::kApicIcrLow) icr_hi = static_cast<uint32_t>(val >> 32);
    write_reg(reg, static_cast<uint32_t>(val));
    return true;
}

inline bool VirtLapic::deliver_msi(uint64_t addr, uint32_t data) {
    return chip ? chip->deliver_msi(addr, data) : false;
}

inline bool is_lapic_msr(uint32_t msr) {
    return msr == hw::kMsrApicBase || msr == hw::kMsrTscDeadline ||
           (msr >= hw::kMsrX2Apic && msr < hw::kMsrX2ApicEnd);
}

// Fire-and-forget VGA/OPL OUT port filter for kVmRunOutBuf batching (size 1 or 2, non-string OUT).
// Note: 0x3C4 (Seq idx) and 0x3CE (GC idx) are only safe to batch at size 1 (index only), because
// a 16-bit OUT writes 0x3C5/0x3CF data registers (Chain4 / Misc) that remap the A0000h VGA window.
inline bool vm_out_port_batchable(uint32_t port, uint8_t size) {
    if (size != 1u && size != 2u) return false;
    if (port >= 0x3C6u && port <= 0x3C9u) return true; // VGA DAC
    if (port == 0x3D4u || port == 0x3D5u || port == 0x3B4u || port == 0x3B5u) return true; // VGA CRTC
    if (port == 0x3C0u) return true; // VGA Attr
    if ((port == 0x3C4u || port == 0x3CEu) && size == 1u) return true; // VGA Seq idx / GC idx only
    if ((port == 0x388u || port == 0x38Au || port == 0x228u || port == 0x220u || port == 0x222u) && size == 1u) return true; // OPL2/3 index only; data ports need per-write timestamps
    if (port == 0x80u || port == 0xEDu) return true; // ISA I/O delay ports (no-op)
    return false;
}

// Saved destination state for a single-syscall decoded MMIO load (kVmRunMmio / kVmRunMmioComplete).
struct PendingMmio {
    uint64_t rip = 0;
    uint8_t  reg = 0;
    uint8_t  size = 0;
    uint8_t  dst_size = 0;
    uint8_t  len = 0;
    bool     valid = false;
    bool     high_byte = false;
    bool     zero_ext = false;
    bool     mode64 = false;
};

// Compact x86/x86_64 MMIO load/store/xchg instruction decoder shared by SVM and VMX.
// Supports MOV r/m<->r (88/89/8A/8B), MOV r/m,imm (C6/C7), MOVZX (0F B6/B7), XCHG (87), MOV moffs (A1/A3).
struct DecodedMmioInsn {
    enum class Kind : uint8_t { kLoad, kStoreReg, kStoreImm, kXchg };
    Kind     kind = Kind::kLoad;
    uint8_t  size = 4;      // memory access width: 1, 2, 4, or 8
    uint8_t  dst_size = 4;  // destination register width (for MOVZX: 2, 4, or 8)
    uint8_t  reg = 0;       // GPR index 0..15 (or 0..7 with high_byte for AH/CH/DH/BH)
    bool     high_byte = false;
    bool     zero_ext = false;
    bool     has_lock = false;
    bool     has_seg_override = false;
    uint8_t  len = 0;       // total instruction byte length
    uint64_t imm = 0;
};

inline bool decode_mmio_insn(const uint8_t* buf, size_t avail, bool mode64, bool def32, DecodedMmioInsn& out) {
    size_t pos = 0;
    uint8_t rex = 0;
    bool has_rex = false;
    bool op_override = false, addr_override = false;
    bool has_lock = false, has_seg_override = false;
    while (pos < avail) {
        const uint8_t b = buf[pos];
        if (b == 0x66u) { op_override = true; ++pos; continue; }
        if (b == 0x67u) { addr_override = true; ++pos; continue; }
        if (b == 0xF0u) { has_lock = true; ++pos; continue; } // LOCK
        if (b == 0xF2u || b == 0xF3u) return false; // REP/string: fall back to userspace
        if ((b & 0xE7u) == 0x26u || b == 0x64u || b == 0x65u) { has_seg_override = true; ++pos; continue; } // segment override
        if (mode64 && (b & 0xF0u) == 0x40u) { rex = b; has_rex = true; ++pos; continue; }
        break;
    }
    if (pos >= avail) return false;
    const bool addr64 = mode64 && !addr_override;
    const bool addr32 = mode64 ? addr_override : (def32 != addr_override);
    const uint8_t op_size = (mode64 && (rex & 8u)) ? 8u
                          : op_override            ? (def32 || mode64 ? 2u : 4u)
                          : (def32 || mode64)      ? 4u : 2u;

    auto skip_modrm = [&](uint8_t& modrm_out) -> bool {
        if (pos >= avail) return false;
        const uint8_t modrm = buf[pos++];
        modrm_out = modrm;
        const uint8_t mod = modrm >> 6;
        const uint8_t rm = modrm & 7u;
        if (mod == 3u) return false; // must be memory operand for MMIO
        if (!addr64 && !addr32) {
            if (mod == 0u && rm == 6u) pos += 2u;
            else if (mod == 1u) pos += 1u;
            else if (mod == 2u) pos += 2u;
        } else {
            uint8_t base = rm;
            if (rm == 4u) {
                if (pos >= avail) return false;
                base = buf[pos++] & 7u;
            }
            if (mod == 0u && base == 5u) pos += 4u;
            else if (mod == 1u) pos += 1u;
            else if (mod == 2u) pos += 4u;
        }
        return pos <= avail;
    };

    auto fetch_le = [&](size_t bytes, uint64_t& val, bool sign_ext) -> bool {
        if (pos + bytes > avail) return false;
        uint64_t v = 0;
        for (size_t i = 0; i < bytes; ++i) v |= static_cast<uint64_t>(buf[pos++]) << (i * 8u);
        if (sign_ext && bytes == 4u && (v & 0x80000000ULL)) v |= 0xFFFFFFFF00000000ULL;
        val = v;
        return true;
    };

    const uint8_t op = buf[pos++];
    out = DecodedMmioInsn{};
    out.has_lock = has_lock;
    out.has_seg_override = has_seg_override;
    if (op == 0x88u || op == 0x89u || op == 0x8Au || op == 0x8Bu || op == 0x87u) {
        uint8_t modrm = 0;
        if (!skip_modrm(modrm)) return false;
        const bool byte_op = (op == 0x88u || op == 0x8Au);
        const uint8_t r = static_cast<uint8_t>(((modrm >> 3) & 7u) | ((rex & 4u) ? 8u : 0u));
        out.kind = (op == 0x8Au || op == 0x8Bu) ? DecodedMmioInsn::Kind::kLoad
                 : (op == 0x87u)                ? DecodedMmioInsn::Kind::kXchg
                                                : DecodedMmioInsn::Kind::kStoreReg;
        out.size = byte_op ? 1u : op_size;
        out.dst_size = out.size;
        out.high_byte = byte_op && !has_rex && r >= 4u && r < 8u;
        out.reg = out.high_byte ? static_cast<uint8_t>(r - 4u) : r;
        out.len = static_cast<uint8_t>(pos);
        return true;
    }
    if (op == 0xC6u || op == 0xC7u) {
        uint8_t modrm = 0;
        if (!skip_modrm(modrm)) return false;
        if (((modrm >> 3) & 7u) != 0u) return false;
        const uint8_t sz = (op == 0xC6u) ? 1u : op_size;
        const size_t imm_bytes = (sz == 8u) ? 4u : sz;
        uint64_t imm = 0;
        if (!fetch_le(imm_bytes, imm, sz == 8u)) return false;
        out.kind = DecodedMmioInsn::Kind::kStoreImm;
        out.size = sz;
        out.dst_size = sz;
        out.imm = imm;
        out.len = static_cast<uint8_t>(pos);
        return true;
    }
    if (op == 0xA1u || op == 0xA3u) {
        const size_t moffs_bytes = addr64 ? 8u : addr32 ? 4u : 2u;
        if (pos + moffs_bytes > avail) return false;
        pos += moffs_bytes;
        out.kind = (op == 0xA1u) ? DecodedMmioInsn::Kind::kLoad : DecodedMmioInsn::Kind::kStoreReg;
        out.size = op_size;
        out.dst_size = op_size;
        out.reg = 0u;
        out.len = static_cast<uint8_t>(pos);
        return true;
    }
    if (op == 0x0Fu && pos < avail) {
        const uint8_t op2 = buf[pos++];
        if (op2 == 0xB6u || op2 == 0xB7u) { // MOVZX r, r/m8 or r/m16
            uint8_t modrm = 0;
            if (!skip_modrm(modrm)) return false;
            out.kind = DecodedMmioInsn::Kind::kLoad;
            out.size = (op2 == 0xB6u) ? 1u : 2u;
            out.dst_size = op_size;
            out.reg = static_cast<uint8_t>(((modrm >> 3) & 7u) | ((rex & 4u) ? 8u : 0u));
            out.zero_ext = true;
            out.len = static_cast<uint8_t>(pos);
            return true;
        }
    }
    return false;
}

// Applies a decoded load value into a 64-bit GPR respecting x86/x86_64 partial-register rules.
inline uint64_t mmio_merge_gpr(uint64_t cur, uint64_t val, const DecodedMmioInsn& insn, bool mode64) {
    if (insn.zero_ext) {
        const uint64_t z = (insn.size == 1u) ? (val & 0xFFULL) : (val & 0xFFFFULL);
        if (insn.dst_size == 2u) return (cur & ~0xFFFFULL) | z;
        return mode64 ? z : ((cur & ~0xFFFFFFFFULL) | z);
    }
    switch (insn.size) {
    case 1u:
        return insn.high_byte ? ((cur & ~0xFF00ULL) | ((val & 0xFFULL) << 8))
                              : ((cur & ~0xFFULL) | (val & 0xFFULL));
    case 2u:
        return (cur & ~0xFFFFULL) | (val & 0xFFFFULL);
    case 4u:
        return val & 0xFFFFFFFFULL; // 32-bit write zero-extends to 64-bit in long mode
    default:
        return val;
    }
}

// Extracts the store value from a GPR or immediate for a decoded MMIO store/xchg.
inline uint64_t mmio_extract_val(uint64_t gpr_val, const DecodedMmioInsn& insn) {
    const uint64_t raw = (insn.kind == DecodedMmioInsn::Kind::kStoreImm) ? insn.imm
                       : insn.high_byte ? ((gpr_val >> 8) & 0xFFULL) : gpr_val;
    switch (insn.size) {
    case 1u: return raw & 0xFFULL;
    case 2u: return raw & 0xFFFFULL;
    case 4u: return raw & 0xFFFFFFFFULL;
    default: return raw;
    }
}

} // namespace hal::x86
