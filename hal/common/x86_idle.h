// Idle states of x86 CPUs: HLT, MWAIT and I/O port reads
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "x86_hwreg.h"

namespace hal::x86 {

// Figures of the MWAIT states of an Intel CPU family. The hint is (state << 4) | sub-state.
struct MwaitState {
    char name[6];
    uint8_t hint;
    uint16_t latency_us, residency_us;
};
struct MwaitTable {
    uint8_t models[10]; // of family 6, 0 ends the list
    MwaitState states[8];
};

inline constexpr MwaitTable kIntelStates[] = {
    {{0x1A, 0x1E, 0x1F, 0x25, 0x2C, 0x2E, 0x2F}, {{"C1", 0x00, 3, 6}, {"C1E", 0x01, 10, 20}, {"C3", 0x10, 20, 80}, {"C6", 0x20, 200, 800}}},
    {{0x2A, 0x2D}, {{"C1", 0x00, 2, 2}, {"C1E", 0x01, 10, 20}, {"C3", 0x10, 80, 211}, {"C6", 0x20, 104, 345}, {"C7", 0x30, 109, 345}}},
    {{0x3A, 0x3E}, {{"C1", 0x00, 1, 1}, {"C1E", 0x01, 10, 80}, {"C3", 0x10, 59, 156}, {"C6", 0x20, 82, 300}, {"C7", 0x30, 87, 300}}},
    {{0x3C, 0x45, 0x46, 0x3D, 0x47},
     {{"C1", 0x00, 2, 2}, {"C1E", 0x01, 10, 20}, {"C3", 0x10, 40, 100}, {"C6", 0x20, 133, 400}, {"C7s", 0x32, 166, 500},
      {"C8", 0x40, 300, 900}, {"C9", 0x50, 600, 1800}, {"C10", 0x60, 2600, 7700}}},
    {{0x3F, 0x4F, 0x56}, {{"C1", 0x00, 2, 2}, {"C1E", 0x01, 10, 20}, {"C3", 0x10, 40, 100}, {"C6", 0x20, 133, 400}}},
    {{0x4E, 0x5E, 0x8E, 0x9E},
     {{"C1", 0x00, 2, 2}, {"C1E", 0x01, 10, 20}, {"C3", 0x10, 70, 100}, {"C6", 0x20, 85, 200}, {"C7s", 0x33, 124, 800},
      {"C8", 0x40, 200, 800}, {"C9", 0x50, 480, 5000}, {"C10", 0x60, 890, 5000}}},
    {{0x55, 0x6A, 0x6C}, {{"C1", 0x00, 2, 2}, {"C1E", 0x01, 10, 20}, {"C6", 0x20, 170, 600}}},
    {{0x97, 0x9A}, {{"C1", 0x00, 1, 1}, {"C1E", 0x01, 2, 4}, {"C6", 0x20, 220, 600}, {"C8", 0x40, 280, 800}, {"C10", 0x60, 680, 2000}}},
    {{0xAA}, {{"C1E", 0x01, 1, 1}, {"C6", 0x20, 140, 420}, {"C10", 0x60, 310, 930}}},
    {{0x8F, 0xCF, 0xAD, 0xAE}, {{"C1", 0x00, 1, 1}, {"C1E", 0x01, 4, 4}, {"C6", 0x20, 290, 800}}},
    {{0x7A}, {{"C1", 0x00, 2, 2}, {"C1E", 0x01, 10, 20}, {"C6", 0x20, 133, 133}, {"C7s", 0x31, 155, 155}, {"C8", 0x40, 1000, 1000},
              {"C9", 0x50, 2000, 2000}, {"C10", 0x60, 10000, 10000}}},
    {{0xBE}, {{"C1", 0x00, 1, 1}, {"C1E", 0x01, 2, 4}, {"C6", 0x20, 195, 585}, {"C8", 0x40, 260, 1040}, {"C10", 0x60, 660, 1980}}},
};

class IdleStates {
public:
    static constexpr uint32_t kMax = 10;

    enum class Use { kAuto, kNoMwait, kForceMwait };

    // Boot CPU, once. kForceMwait takes plain MWAIT although CPUID lists no state (QEMU).
    void init(const CpuidSource& src, Use use) {
        const CpuIdent id = identify(src);
        const bool intel = id.vendor == Vendor::kIntel;
        const bool fam6 = intel && id.family == 6;
        // Timer and cycle counter keep their rate in every state.
        deep_ok_ = id.max_leaf >= 6 && (src.cpuid(src.ctx, 6, 0).a & 4u) != 0 && id.max_ext >= 0x80000007u &&
                   (src.cpuid(src.ctx, 0x80000007u, 0).d & 0x100u) != 0;
        // AMD before that: C1E entered on HLT would stop the timer of the local APIC.
        c1e_stops_timer_ = !deep_ok_ && id.vendor == Vendor::kAmd && id.family >= 0x0F && id.family <= 0x11;
        add("HLT", Kind::kHlt, 0, 1, 1);
        if (use == Use::kNoMwait || c1e_stops_timer_ || id.max_leaf < 5 || (id.leaf1_ecx & 8u) == 0) return;
        if (fam6 && (id.model == 0x5C || id.model == 0xBD)) return; // writes do not always end MWAIT
        flush_first_ = fam6 && (id.model == 0x1D || id.model == 0x2E || id.model == 0x2F);
        const CpuidRegs m = src.cpuid(src.ctx, 5, 0);
        const bool extended = (m.c & 1u) != 0;
        masked_wakes_ = use == Use::kAuto && (m.c & 3u) == 3u;
        substates_ = extended ? m.d : 0x10u;
        if (use == Use::kForceMwait) substates_ |= 0x10u;
        if ((substates_ & 0xF0u) == 0) return;
        mwait_ok_ = true;
        atom_c2_ = fam6 && id.model == 0x1C && !deep_ok_ && masked_wakes_ && hint_ok(0x10);
        count_ = 0;
        const MwaitTable* t = fam6 && masked_wakes_ && deep_ok_ ? find(id.model) : nullptr;
        if (!t) {
            add("C1", Kind::kMwait, 0, 2, 2);
            return;
        }
        for (const MwaitState& s : t->states)
            if (s.name[0] && hint_ok(s.hint)) add(s.name, Kind::kMwait, s.hint, s.latency_us, s.residency_us);
        known_ = count_ != 0;
        if (!known_) add("C1", Kind::kMwait, 0, 2, 2);
    }

    // States the firmware describes, shallow ones first; false when this CPU cannot use it. Ignored for known CPUs.
    bool add_firmware(const IdleStateSpec& s) {
        if (known_ || count_ >= kMax || (s.deep && !deep_ok_)) return false;
        if (s.method == IdleStateSpec::kMwait) {
            if (!mwait_ok_ || !hint_ok(s.arg)) return false;
            if (s.deep && !masked_wakes_) return false;
        } else if (s.method != IdleStateSpec::kIoPort || s.arg == 0 || s.arg > 0xFFFFu) {
            return false;
        }
        for (uint32_t i = 0; i < count_; ++i) {
            if (s.latency_us <= states_[i].info.latency_us) return false;
        }
        add(s.name, s.method == IdleStateSpec::kMwait ? Kind::kMwait : Kind::kIoPort, s.arg, s.latency_us, s.residency_us);
        return true;
    }

    // Only with an independent clock and a tested broadcast alarm. The
    // firmware's 1 us would sort before C1. Allow for Atom C2 exit and
    // amortize the extra PIT programming over at least a millisecond.
    bool atom_c2_capable() const { return atom_c2_; }
    bool add_atom_c2(const IdleStateSpec& s) {
        if (!atom_c2_ || count_ != 1 ||
            !s.deep || s.method != IdleStateSpec::kMwait || s.arg != 0x10 ||
            s.name[0] != 'C' || s.name[1] != '2' || s.name[2] || s.latency_us != 1) return false;
        add("C2", Kind::kMwait, 0x10, 20, 1000);
        return true;
    }

    // The caller has verified an independent PIT wake source and PM timer.
    // Keep the 1 us firmware entry behind HLT and amortize I/O port access.
    bool add_banias_c2(const IdleStateSpec& s) {
        if (count_ != 1 || !s.deep || s.method != IdleStateSpec::kIoPort || s.arg != 0x814 ||
            s.name[0] != 'C' || s.name[1] != '2' || s.name[2] || s.latency_us != 1) return false;
        add("C2", Kind::kIoPort, s.arg, 20, 1000);
        return true;
    }

    bool get(uint32_t i, IdleState* out) const {
        if (i >= __atomic_load_n(&count_, __ATOMIC_ACQUIRE)) return false;
        *out = states_[i].info;
        return true;
    }

    // Sleeps until an interrupt, or a write to wake in the states that watch it. Interrupts are masked before and after.
    void enter(uint32_t i, const volatile uint32_t* wake) const {
        const State& s = states_[i];
        if (s.kind == Kind::kHlt) {
            if (c1e_stops_timer_) c1e_off();
            asm volatile("sti; hlt; cli" ::: "memory");
            return;
        }
        if (s.kind == Kind::kIoPort) {
            uint8_t v;
            asm volatile("inb %1, %0" : "=a"(v) : "Nd"(static_cast<uint16_t>(s.arg)) : "memory");
        } else {
            if (flush_first_) asm volatile("mfence; clflush (%0); mfence" : : "r"(wake) : "memory");
            asm volatile("monitor" : : "a"(wake), "c"(0u), "d"(0u) : "memory");
            if (*wake != 0) return;
            if (!masked_wakes_) {
                asm volatile("sti; mwait; cli" : : "a"(s.arg), "c"(0u) : "memory");
                return;
            }
            asm volatile("mwait" : : "a"(s.arg), "c"(1u) : "memory");
        }
        asm volatile("sti; nop; cli" ::: "memory"); // takes the interrupt that ended the sleep
    }

private:
    enum class Kind : uint8_t { kHlt, kMwait, kIoPort };
    struct State {
        IdleState info;
        uint32_t arg;
        Kind kind;
    };

    static const MwaitTable* find(uint32_t model) {
        for (const MwaitTable& t : kIntelStates)
            for (const uint8_t m : t.models)
                if (m != 0 && m == model) return &t;
        return nullptr;
    }
    // CPUID has four bits with the number of sub-states for each state.
    bool hint_ok(uint32_t hint) const {
        const uint32_t state = ((hint >> 4) + 1u) & 0xFu;
        return hint <= 0xFFu && state < 8u && ((substates_ >> (state * 4u)) & 0xFu) != 0;
    }
    void add(const char* name, Kind kind, uint32_t arg, uint32_t latency, uint32_t residency) {
        State& s = states_[count_];
        s = State{};
        for (uint32_t i = 0; i + 1u < sizeof(s.info.name) && name[i]; ++i) s.info.name[i] = name[i];
        s.info.latency_us = latency;
        s.info.residency_us = residency;
        s.info.watches = kind == Kind::kMwait;
        s.kind = kind;
        s.arg = arg;
        __atomic_store_n(&count_, count_ + 1u, __ATOMIC_RELEASE);
    }
    // The firmware may turn it on again at any time.
    static void c1e_off() {
        constexpr uint32_t kMsr = 0xC0010055u, kBits = 3u << 27;
        uint32_t lo, hi;
        asm volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(kMsr));
        if (lo & kBits) asm volatile("wrmsr" : : "a"(lo & ~kBits), "d"(hi), "c"(kMsr));
    }

    State states_[kMax]{};
    uint32_t count_ = 0;
    uint32_t substates_ = 0;
    bool atom_c2_ = false;
    bool deep_ok_ = false, mwait_ok_ = false, masked_wakes_ = false, flush_first_ = false, c1e_stops_timer_ = false, known_ = false;
};

} // namespace hal::x86
