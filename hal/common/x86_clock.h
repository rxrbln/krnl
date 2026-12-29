// System clock from the cycle counters of the CPUs, calibrated and watched with a slower reference counter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "acpi.h"
#include "cmdline.h"
#include "x86_cpu.h"
#include "x86_pstate.h"

namespace hal::x86 {

// Counts in ticks of the reference (HPET). Hw has cycles(), of the calling CPU and ordered after earlier loads, and
// reference(). Until start() and after the counters turned out unusable the time is that of the reference.
template <class Hw>
class CycleClock {
public:
    explicit constexpr CycleClock(const Hw& hw) : hw_(hw) {}

    uint64_t now() const {
        for (;;) {
            const uint32_t turn = __atomic_load_n(&turn_, __ATOMIC_ACQUIRE);
            const Line line = lines_[turn & 1u];
            const uint64_t t = line.rate.mult ? line.at_cycles(hw_.cycles()) : line.at_reference(hw_.reference());
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (__atomic_load_n(&turn_, __ATOMIC_RELAXED) == turn) return t;
        }
    }

    const char* source() const { return __atomic_load_n(&source_, __ATOMIC_RELAXED); }
    void unusable(const char* why) { __atomic_store_n(&source_, why, __ATOMIC_RELAXED); }
    bool active() const { return running(); }
    uint64_t counter_hz() const { return running() ? second_ : 0; }

    using PublishHook = void (*)(uint32_t mult, uint32_t shift, uint64_t cycles, uint64_t ticks);
    void set_publish_hook(PublishHook fn) { on_publish_ = fn; }

    void fall_back(const char* why) {
        while (!try_lock()) hw_.relax();
        if (running()) publish_reference(why);
        unlock();
    }

    // begin() and start() at boot on the only CPU, at best some ms apart: start() waits for the rest of 10 ms.
    void begin() { first_ = sample(); }
    void start(uint64_t reference_hz) {
        const uint64_t wait = reference_hz / 100u;
        Sample s;
        do s = sample(); while (s.reference - first_.reference < wait);
        const uint64_t cycles = s.cycles - first_.cycles, ticks = s.reference - first_.reference;
        const Rate rate = rate_of(ticks, cycles);
        if (rate.mult == 0 || (ticks >> 32) != 0) return unusable("hpet, no usable cycle counter");
        second_ = ((cycles * 100u) / ticks) * wait;
        slack_ = reference_hz / 10000u;
        publish({rate, s.cycles, s.reference + 1u, s.reference});
        unusable("tsc");
    }

    // A started CPU and the boot CPU compare their counters, in turns: neither may read less than the other before it.
    void expect_cpu() {
        last_ = 0;
        skewed_ = false;
        __atomic_store_n(&turns_, 0u, __ATOMIC_RELEASE);
    }
    // Keep comparing after a fallback. Guests still read the hardware TSC, and each
    // secondary CPU needs its own correction relative to the boot CPU. On the AP,
    // two consecutive local samples bracket the intervening boot CPU sample.
    uint64_t compare(bool boot_cpu) {
        if (!second_) return 0;
        uint64_t previous = 0, best = ~uint64_t{0}, offset = 0;
        const uint64_t from = hw_.cycles();
        for (uint32_t mine = boot_cpu ? 0u : 1u;; mine += 2u) {
            uint32_t turn = 0;
            while ((turn = __atomic_load_n(&turns_, __ATOMIC_ACQUIRE)) != mine && turn < kDone) {
                if (hw_.cycles() - from > second_) turn = kFailed, __atomic_store_n(&turns_, turn, __ATOMIC_RELEASE);
                hw_.relax();
            }
            if (turn >= kDone) {
                if (turn != kDone) fall_back("hpet, cycle counters out of step");
                return turn == kSkewed ? offset : 0;
            }
            const uint64_t t = hw_.cycles();
            if (t < last_) skewed_ = true;
            // Shortest round trip bounds the error even if an interrupt delayed a sample.
            if (!boot_cpu && mine > 1 && t >= previous && t - previous < best) {
                best = t - previous;
                offset = last_ - (previous + best / 2);
            }
            previous = t;
            const bool enough = mine >= kTurns || (mine >= kFewTurns && t - from > second_ >> 9);
            last_ = t;
            const bool skewed = skewed_;
            __atomic_store_n(&turns_, enough ? (skewed ? kSkewed : kDone) : mine + 1u, __ATOMIC_RELEASE);
            if (enough) {
                if (skewed) fall_back("hpet, cycle counters out of step");
                return skewed ? offset : 0;
            }
        }
    }

    // From the timer interrupt, once a second per CPU: the reference shows whether its counter is off, and corrects the
    // rate for all. checked belongs to the CPU, 0 at first.
    void check(uint64_t& checked) {
        if (!running()) return;
        const uint64_t cycles = hw_.cycles();
        if (cycles - checked < second_ || !try_lock()) return;
        if (correct()) checked = cycles;
        unlock();
    }

    // Re-anchors the clock monotonically after hardware reset (e.g. ACPI S3 resume),
    // where both the cycle counter and HPET/PM reference may have reset to 0.
    void resume(uint64_t saved_ticks) {
        const Line old = lines_[__atomic_load_n(&turn_, __ATOMIC_ACQUIRE) & 1u];
        if (old.rate.mult == 0) {
            publish({Rate{}, 0, saved_ticks + 1u, hw_.reference()});
            return;
        }
        const Sample s = sample();
        first_ = s;
        publish({old.rate, s.cycles, saved_ticks + 1u, s.reference});
    }

private:
    struct Rate {
        uint32_t mult = 0, shift = 32; // ticks = cycles * mult >> shift
        uint64_t ticks(uint64_t cycles) const {
            return ((cycles >> 32) * mult + (((cycles & 0xFFFFFFFFu) * mult) >> 32)) >> (shift - 32u);
        }
    };
    struct Line {
        Rate rate;
        uint64_t cycles = 0, ticks = 0, reference = 0; // the same moment: counter, clock and reference
        uint64_t at_cycles(uint64_t c) const { return static_cast<int64_t>(c - cycles) > 0 ? ticks + rate.ticks(c - cycles) : ticks; }
        uint64_t at_reference(uint64_t r) const { return ticks + (r - reference); }
    };
    struct Sample {
        uint64_t cycles = 0, reference = 0, width = ~0ULL; // width: cycles the reading took
    };
    static constexpr uint32_t kFewTurns = 64, kTurns = 4000, kDone = 0xFFFFFFF0u, kFailed = 0xFFFFFFF1u, kSkewed = 0xFFFFFFF2u;

    static Rate rate_of(uint64_t ticks, uint64_t cycles) {
        for (; (cycles >> 32) != 0; cycles >>= 1) ticks >>= 1;
        if (ticks == 0 || ticks >= cycles) return {};
        Rate r;
        uint64_t n = ticks << 32;
        for (; r.shift < 63u && n >> 63 == 0 && n << 1 < cycles << 32; n <<= 1) ++r.shift;
        r.mult = static_cast<uint32_t>(n / cycles);
        return r;
    }

    Sample sample() const {
        Sample best;
        for (int i = 0; i < 5; ++i) {
            const uint64_t from = hw_.cycles(), reference = hw_.reference(), width = hw_.cycles() - from;
            if (width < best.width) best = {from + (width >> 1), reference, width};
        }
        return best;
    }

    bool running() const { return lines_[__atomic_load_n(&turn_, __ATOMIC_ACQUIRE) & 1u].rate.mult != 0; }

    // Readers keep the old line until the new one is complete, also one this CPU interrupted.
    void publish(const Line& line) {
        const uint32_t turn = __atomic_load_n(&turn_, __ATOMIC_RELAXED) + 1u;
        lines_[turn & 1u] = line;
        __atomic_store_n(&turn_, turn, __ATOMIC_RELEASE);
        if (on_publish_) on_publish_(line.rate.mult, line.rate.shift, line.cycles, line.ticks);
    }

    // False when the reading was disturbed, by the firmware or a hypervisor: the next interrupt tries again.
    bool correct() {
        const Line old = lines_[turn_ & 1u];
        if (old.rate.mult == 0) return true;
        const uint64_t window = second_ >> 10;
        const Sample s = sample();
        if (s.width > second_ >> 15) return false;
        const uint64_t ticks = old.at_cycles(s.cycles), passed = s.reference - old.reference;
        const uint64_t expected = old.ticks + passed, error = ticks > expected ? ticks - expected : expected - ticks;
        if (static_cast<int64_t>(s.cycles - old.cycles) < 0 || error > (passed >> 8) + slack_) {
            publish_reference("hpet, cycle counter drifted");
            return true;
        }
        if (s.cycles - old.cycles < second_ >> 1) return true; // another CPU has just corrected it
        const Rate rate = rate_of(s.reference - first_.reference, s.cycles - first_.cycles);
        if (rate.mult == 0) return true;
        // CPUs still read the old line for a moment, so a slower new one starts as much ahead as it loses in that time.
        const uint64_t before = old.rate.ticks(window), after = rate.ticks(window);
        const Line line{rate, s.cycles, ticks + 1u + (before > after ? before - after : 0u), s.reference};
        if (hw_.cycles() - s.cycles >= window) return false;
        publish(line);
        return true;
    }

    // The reference continues from the last common moment, ahead by what the rate may have been wrong since.
    void publish_reference(const char* why) {
        const Line old = lines_[turn_ & 1u];
        const uint64_t reference = hw_.reference(), passed = reference - old.reference;
        publish({Rate{}, 0, old.ticks + passed + (passed >> 12) + 2u, reference});
        unusable(why);
    }

    bool try_lock() { return __atomic_exchange_n(&locked_, 1u, __ATOMIC_ACQUIRE) == 0; }
    void unlock() { __atomic_store_n(&locked_, 0u, __ATOMIC_RELEASE); }

    const Hw& hw_;
    PublishHook on_publish_ = nullptr;
    const char* source_ = "hpet";
    Sample first_;
    uint64_t second_ = 0; // cycles
    uint64_t slack_ = 0;  // ticks of 100 us
    alignas(64) uint32_t turn_ = 0;
    Line lines_[2];
    alignas(64) uint32_t locked_ = 0;
    uint32_t turns_ = 0;
    uint64_t last_ = 0;
    bool skewed_ = false;
};

struct TscAndHpet {
    const HpetState& hpet;
    static uint64_t cycles() {
        uint32_t lo, hi;
        asm volatile("rdtscp" : "=a"(lo), "=d"(hi) : : "ecx", "memory");
        return (static_cast<uint64_t>(hi) << 32) | lo;
    }
    uint64_t reference() const { return hpet_read_counter(hpet); }
    static void relax() { asm volatile("pause"); }
};

using TscClock = CycleClock<TscAndHpet>;

// Intel CPUs whose counter has one rate at all speeds although CPUID does not say so (SDM volume 3, "Time-Stamp Counter").
// It may stop in idle states deeper than C1, which these CPUs do not get without the CPUID bit.
inline bool constant_rate(const CpuIdent& id) {
    if (id.vendor != Vendor::kIntel) return false;
    if (id.family == 0xFu) return id.model >= 3u;
    return id.family == 6u && (id.model == 0x0Eu || id.model == 0x0Fu || id.model == 0x17u || id.model == 0x1Cu);
}

enum class TscReadMode : uint8_t { kRdtsc = 0, kLfenceRdtsc, kRdtscp };

// Generalized TSC + reference counter (HPET -> ACPI PM Timer -> PIT) for 32-bit x86 systems.
struct TscAndRef {
    const HpetState& hpet;
    const PmTimerState& pm;
    TscReadMode read_mode = TscReadMode::kRdtsc;

    uint64_t cycles() const {
        uint32_t lo = 0, hi = 0;
        if (read_mode == TscReadMode::kRdtscp) {
            asm volatile("rdtscp" : "=a"(lo), "=d"(hi) : : "ecx", "memory");
        } else if (read_mode == TscReadMode::kLfenceRdtsc) {
            asm volatile("lfence\n\trdtsc" : "=a"(lo), "=d"(hi) : : "memory");
        } else {
            asm volatile("rdtsc" : "=a"(lo), "=d"(hi) : : "memory");
        }
        return (static_cast<uint64_t>(hi) << 32) | lo;
    }
    uint64_t reference() const {
        if (hpet.active) return hpet_read_counter(hpet);
        if (pm.active) return pm_timer_read_counter(pm);
        return 0ULL;
    }
    static void relax() { asm volatile("pause"); }
};

using TscRefClock = CycleClock<TscAndRef>;

inline bool pentium_m(const CpuIdent& id) {
    return id.vendor == Vendor::kIntel && id.family == 6 && (id.model == 9 || id.model == 13);
}

// Selects TSC read instruction and decides whether TSC can be used on 32-bit x86 (including pre-RDTSCP UP CPUs).
inline bool use_cycles_ref(TscRefClock& clock, TscAndRef& hw, const CpuidSource& src, const char* cmdline, uint32_t cpu_count) {
    const CpuIdent id = identify(src);
    const char* ref = hw.hpet.active ? "hpet" : hw.pm.active ? "pmtimer" : "pit";
    const bool off = cmdline_has(cmdline, "notsc");
    if (off) {
        clock.unusable(hw.hpet.active ? "hpet, notsc" : hw.pm.active ? "pmtimer, notsc" : "pit, notsc");
        return false;
    }
    const bool has_tsc = (id.leaf1_edx & (1u << 4)) != 0u;
    if (!has_tsc) {
        clock.unusable(ref);
        return false;
    }
    const bool rdtscp = id.max_ext >= 0x80000001u && (src.cpuid(src.ctx, 0x80000001u, 0).d & (1u << 27)) != 0u;
    const bool sse2 = (id.leaf1_edx & (1u << 26)) != 0u;
    hw.read_mode = rdtscp ? TscReadMode::kRdtscp : sse2 ? TscReadMode::kLfenceRdtsc : TscReadMode::kRdtsc;
    const bool k6_powernow = id.vendor == Vendor::kAmd && id.family == 5u && (id.model == 12u || id.model == 13u);
    const bool steady = (amd_power_features(src, id) & (1u << 8)) != 0u || constant_rate(id) || cmdline_has(cmdline, "tsc");
    if (!steady && (cpu_count > 1u || k6_powernow || pentium_m(id))) {
        clock.unusable(hw.hpet.active ? "hpet, cycle counter not invariant" : "pmtimer, cycle counter not invariant");
        return false;
    }
    clock.unusable(ref);
    return true;
}

// Whether the counters run at one rate in all power states, and RDTSCP reads them. Boot options: notsc, and tsc for
// hypervisors that do not pass the CPUID bit on.
inline bool use_cycles(TscClock& clock, const CpuidSource& src, const char* cmdline) {
    const bool rdtscp = src.cpuid(src.ctx, 0x80000000u, 0).a >= 0x80000001u && (src.cpuid(src.ctx, 0x80000001u, 0).d & (1u << 27)) != 0;
    const bool steady = (amd_power_features(src, identify(src)) & (1u << 8)) != 0 || cmdline_has(cmdline, "tsc");
    const bool off = cmdline_has(cmdline, "notsc");
    if (off) clock.unusable("hpet, notsc");
    else if (!rdtscp || !steady) clock.unusable("hpet, cycle counter not invariant");
    return rdtscp && steady && !off;
}

} // namespace hal::x86
