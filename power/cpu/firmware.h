// Speed control with what the firmware describes: _CPC, or _PSS. Without autonomous selection it chooses the speed.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "acpi/core/fadt.h"
#include "power/cpu/cpc.h"
#include "power/cpu/governor.h"
#include "power/cpu/perf.h"
#include "power/cpu/processor.h"
#include "power/cpu/pstate.h"

namespace power {

class FirmwarePerf {
public:
    // `counters` reads APERF and MPERF.
    FirmwarePerf(acpi::Client& acpi, const Access& machine, const CpuPerf& counters) : acpi_(acpi), regs_(machine), counters_(counters) {}

    // Evaluates the objects of all processors and turns the control on; `pcct` may be empty.
    Method load(const Processors& processors, const usr::Vec<char>& pcct, const acpi::Fadt& fadt, const CpuFacts& facts, uint8_t preference);

    Method method() const { return method_; }
    const char* problem() const { return problem_; } // why an object that is there was not used, or null
    uint8_t preference() const { return preference_; }
    bool set(uint8_t preference); // for all CPUs
    bool range(uint32_t cpu, PerfRange& out) const; // false for a CPU that is given up

    size_t cpus() const { return cpus_.size(); }
    uint32_t cpu_at(size_t i) const { return cpus_[i].id; }
    uint32_t speed(uint32_t cpu) const; // what the governor asked for last, 0 when the platform chooses
    uint32_t given_up() const;          // CPUs whose changes failed too often

    // The governor. `times` is the text of /proc/cpuidle.
    void begin(const usr::Vec<char>& times);
    void step(const usr::Vec<char>& times);
    enum class Need : uint8_t { kNothing, kLoad, kTime }; // what can change the speed: nothing, new load, or any CPU going idle
    Need need() const;
    uint64_t interval_us() const { return interval_us_; }
    void limits_changed(); // after a Notify: _PPC, or the range of _CPC

private:
    static constexpr uint32_t kGiveUp = 10; // failures in a row
    struct Cpu {
        uint32_t id = 0, path = 0, package = 0;
        uint32_t domain = 0, group = 0; // number in _PSD, place in domains_
        bool shared = false;
        bool counted = false;   // actual and base are of the last sample
        uint64_t actual = 0, base = 0;
        LoadMeter load;
        void sample(uint64_t busy, uint64_t idle, uint64_t wait) { load.sample(busy + wait, idle > wait ? idle - wait : 0); }
    };
    // CPUs that change their speed together: cpus_[first] and the following ones.
    struct Domain {
        uint32_t first = 0, count = 0;
        uint32_t first_state = 0, states = 0;  // _PSS
        uint32_t limit = 0;                    // _PPC: first state that is allowed
        uint32_t lowest = 0, nominal = 0, highest = 0;
        uint32_t speed = 0, want = 0;          // 0 before the first successful change
        uint32_t failures = 0;
        bool changing = false;
        bool dead() const { return failures >= kGiveUp; }
    };

    bool load_cpc(const Processors& processors);
    bool load_pss(const Processors& processors, const acpi::Fadt& fadt, const CpuFacts& facts);
    bool load_k6(const CpuFacts& facts);
    void collect(const Processors& processors);
    bool group(bool use_psd, bool by_package);
    void read_limit(Domain& d);
    void apply();   // brings all domains to what they want
    bool change(Domain& d, bool& ok);
    void judge(Cpu& c, const Domain& d);
    const char* path(const Cpu& c) const { return names_->data() + c.path; }
    bool autonomous(const Domain& d) const { return method_ == Method::kCpc && cpc_[d.first].autonomous; }
    const Domain& domain_of(const Cpu& c) const { return domains_[c.group]; }
    const Cpu* find(uint32_t cpu) const { return cpu < index_.size() && index_[cpu] ? &cpus_[index_[cpu] - 1] : nullptr; }
    Cpu* find(uint32_t cpu) { return const_cast<Cpu*>(static_cast<const FirmwarePerf*>(this)->find(cpu)); }

    acpi::Client& acpi_;
    Registers regs_;
    const CpuPerf& counters_;
    Method method_ = Method::kNone;
    const char* problem_ = nullptr;
    PStateMethod how_ = PStateMethod::kNone;
    bool steady_tsc_ = true;
    Register control_;
    uint8_t preference_ = kBalanced;
    uint64_t interval_us_ = 30'000;
    const usr::Vec<char>* names_ = nullptr;
    usr::Vec<Cpu> cpus_;         // by domain
    usr::Vec<uint32_t> index_;   // kernel CPU number -> place in cpus_, plus 1
    usr::Vec<Cpc> cpc_;          // by place in cpus_
    usr::Vec<Domain> domains_;
    usr::Vec<PState> states_;
};

} // namespace power
