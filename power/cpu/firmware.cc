// Speed control with what the firmware describes: _CPC, or _PSS. Without autonomous selection it chooses the speed.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "power/cpu/firmware.h"

namespace power {

void FirmwarePerf::collect(const Processors& processors) {
    names_ = &processors.names;
    cpus_.clear(), index_.clear(), domains_.clear();
    usr::Vec<bool> seen; // some firmware describes a CPU twice; a second domain for it would not see its load
    for (const Processor& p : processors.list) {
        if (p.cpu == Processor::kUnknown) continue;
        while (seen.size() <= p.cpu) if (!seen.push(false)) return cpus_.clear();
        if (seen[p.cpu]) continue;
        seen[p.cpu] = true;
        Cpu c;
        c.id = p.cpu, c.path = p.path, c.package = p.package;
        cpus_.push(c);
    }
}

// Sorts the CPUs by domain. The hardware coordinates the CPUs of a domain unless _PSD leaves that to the OS.
bool FirmwarePerf::group(bool use_psd, bool by_package) {
    for (size_t i = 0; i < cpus_.size(); ++i) {
        Cpu& c = cpus_[i];
        Dependency d;
        const bool psd = use_psd && acpi_.eval(path(c), "_PSD") == 0 && parse_psd(acpi_.reply(), d);
        c.shared = psd ? d.shared() : by_package;
        c.domain = c.shared ? (psd ? d.domain : c.package) : c.id;
    }
    const auto before = [](const Cpu& a, const Cpu& b) { return a.shared != b.shared ? a.shared : a.domain < b.domain; };
    for (size_t i = 1; i < cpus_.size(); ++i) {
        const Cpu c = cpus_[i];
        size_t k = i;
        for (; k > 0 && before(c, cpus_[k - 1]); --k) cpus_[k] = cpus_[k - 1];
        cpus_[k] = c;
    }
    for (size_t i = 0; i < cpus_.size(); ++i) {
        Cpu& c = cpus_[i];
        if (i == 0 || !c.shared || !cpus_[i - 1].shared || before(cpus_[i - 1], c)) {
            Domain d;
            d.first = static_cast<uint32_t>(i);
            if (!domains_.push(d)) return false;
        }
        ++domains_.back().count;
        c.group = static_cast<uint32_t>(domains_.size() - 1);
        while (index_.size() <= c.id) if (!index_.push(0)) return false;
        index_[c.id] = static_cast<uint32_t>(i + 1);
    }
    return !cpus_.empty() && !cpus_.failed() && !domains_.failed();
}

Method FirmwarePerf::load(const Processors& processors, const usr::Vec<char>& pcct, const acpi::Fadt& fadt, const CpuFacts& facts, uint8_t preference) {
    preference_ = preference;
    steady_tsc_ = facts.steady_tsc;
    if (!pcct.empty()) (void)regs_.add_channels(reinterpret_cast<const uint8_t*>(pcct.data()), pcct.size() - 1); // it has a final 0
    if (load_cpc(processors)) return method_;
    if (load_pss(processors, fadt, facts)) return method_;
    if (!load_k6(facts)) method_ = Method::kNone;
    return method_;
}

bool FirmwarePerf::load_cpc(const Processors& processors) {
    method_ = Method::kCpc;
    cpc_.clear();
    collect(processors);
    if (!group(true, false)) return false;
    for (const Cpu& c : cpus_) {
        Cpc x;
        if (acpi_.eval(path(c), "_CPC") != 0) return false;
        if (!x.parse(acpi_.reply())) return problem_ = "_CPC is not valid", false;
        x.cpu = c.id;
        if (!cpc_.push(x)) return false;
    }
    if (!start_cpc(regs_, cpc_.data(), cpc_.size(), preference_)) return problem_ = "the registers of _CPC do not work", false;
    for (Domain& d : domains_) {
        const Cpc& x = cpc_[d.first];
        d.lowest = x.efficient, d.nominal = x.nominal, d.highest = d.speed = d.want = x.highest;
        for (uint32_t i = d.first; i < d.first + d.count; ++i) if (!cpc_[i].running || cpc_[i].autonomous != x.autonomous) d.failures = kGiveUp;
        const uint64_t least = regs_.interval_us(x[CpcField::kDesired].reg);
        if (!x.autonomous && least > interval_us_) interval_us_ = least;
    }
    return true;
}

bool FirmwarePerf::load_pss(const Processors& processors, const acpi::Fadt& fadt, const CpuFacts& facts) {
    Register status;
    method_ = Method::kPss;
    cpc_.clear();
    states_.clear();
    collect(processors);
    if (cpus_.empty() || acpi_.eval(path(cpus_[0]), "_PCT") != 0) return false;
    if (!parse_pct(acpi_.reply(), control_, status)) return problem_ = "invalid _PCT", false;
    if (acpi_.eval(path(cpus_[0]), "_PSS") != 0 || !parse_pss(acpi_.reply(), states_))
        return problem_ = "no usable _PSS states", false;
    how_ = pstate_method(facts, control_, status, states_.data(), states_.size());
    if (how_ == PStateMethod::kNone) return problem_ = "the registers of _PCT do not suit this CPU", false;
    if (!facts.steady_clock) return problem_ = "the clock of the kernel depends on the speed", false;
    states_.clear();
    // Before Zen 3, each AMD CPU has its own register and the hardware takes the highest request, whatever _PSD says.
    if (!group(!(how_ == PStateMethod::kAmd && facts.family < 0x19), how_ == PStateMethod::kK8)) return false;
    for (Domain& d : domains_) {
        d.first_state = static_cast<uint32_t>(states_.size());
        if (acpi_.eval(path(cpus_[d.first]), "_PSS") != 0 || !parse_pss(acpi_.reply(), states_)) return false;
        d.states = static_cast<uint32_t>(states_.size()) - d.first_state;
        const PState* const s = states_.data() + d.first_state;
        if (pstate_method(facts, control_, status, s, d.states) != how_) return false;
        d.nominal = s[0].mhz, d.lowest = s[d.states - 1].mhz;
        read_limit(d);
        // A change may take a twentieth of the interval.
        for (uint32_t i = 0; i < d.states; ++i) if (s[i].latency_us <= 10'000 && s[i].latency_us * 20ull > interval_us_) interval_us_ = s[i].latency_us * 20ull;
    }
    if (fadt.smi_command && fadt.pstates) (void)regs_.write(cpus_[0].id, {acpi::kSystemIo, 8, 0, 0, fadt.smi_command}, fadt.pstates);
    for (Domain& d : domains_) d.want = d.highest;
    apply();
    for (const Domain& d : domains_) if (d.speed) return true;
    return problem_ = "the performance states of _PSS cannot be set", false;
}

bool FirmwarePerf::load_k6(const CpuFacts& facts) {
    if (!facts.k6_powernow) return false;
    if (!facts.steady_clock) return problem_ = "the clock of the kernel depends on the speed", false;
    constexpr uint32_t kK6Epmr = 0xC0000086u;
    // BF2:0 -> multiplier * 2 (AMD App Note 23446), and BF codes sorted from fastest (6.0x) to slowest (2.0x).
    constexpr uint8_t kRatioX2[8] = {9, 10, 8, 11, 4, 6, 12, 7};
    constexpr uint8_t kOrder[8]   = {6, 3, 1, 0, 2, 7, 5, 4};

    const Access& m = regs_.machine();
    constexpr uint64_t kK6Port = 0xFFF0u;
    auto k6_write_bf = [&](uint32_t bf) -> bool {
        uint64_t en = kK6Port | 1u, dis = 0u;
        uint64_t outval = (1u << 12) | (1u << 10) | (1u << 9) | ((bf & 7u) << 5);
        if (!m.unit(m.ctx, 0, acpi::kFixedHardware, kK6Epmr, 8, true, &en)) return false;
        const bool ok = m.unit(m.ctx, 0, acpi::kSystemIo, kK6Port + 8u, 4, true, &outval);
        (void)m.unit(m.ctx, 0, acpi::kFixedHardware, kK6Epmr, 8, true, &dis);
        return ok;
    };
    auto measure_mhz = [&](uint32_t window_us) -> uint32_t {
#if defined(__i386__) || defined(__x86_64__)
        auto rdtsc64 = []() -> uint64_t {
            uint32_t lo = 0, hi = 0;
            asm volatile("rdtsc" : "=a"(lo), "=d"(hi));
            return (static_cast<uint64_t>(hi) << 32) | lo;
        };
        const uint64_t t0 = m.now_us(m.ctx);
        const uint64_t c0 = rdtsc64();
        uint64_t t1 = t0;
        while (t1 >= t0 && t1 - t0 < window_us) t1 = m.now_us(m.ctx);
        const uint64_t c1 = rdtsc64();
        if (t1 > t0 && c1 > c0) {
            const uint64_t dt = t1 - t0, dc = c1 - c0;
            if (dt <= 0xFFFFFFFFull && dc <= 0xFFFFFFFFull)
                return (static_cast<uint32_t>(dc) + static_cast<uint32_t>(dt) / 2u) / static_cast<uint32_t>(dt);
        }
#else
        (void)window_us;
#endif
        return 0u;
    };

    // On K6-2+/K6-III+, the BVC port at 0xFFF8 can read 0 before the first write even when booted at 6.0x.
    // Measure boot MHz, step briefly to the always-safe 2.0x (bf=4) to measure true FSB = min_mhz / 2,
    // infer the exact boot multiplier, and immediately restore it.
    const uint32_t boot_mhz = measure_mhz(10'000u);
    if (boot_mhz < 100u) return false;
    if (m.clock_scale) m.clock_scale(m.ctx, 0u, 0u);
    if (!k6_write_bf(4u)) return false; // 2.0x
    const uint32_t min_mhz = measure_mhz(5'000u);
    uint32_t fsb_mhz = (min_mhz >= 100u && min_mhz <= 300u) ? (min_mhz + 1u) / 2u : 100u;
    constexpr uint32_t kStdFsb[] = {66u, 75u, 83u, 95u, 100u, 133u};
    for (uint32_t s : kStdFsb) {
        const uint32_t diff = fsb_mhz > s ? fsb_mhz - s : s - fsb_mhz;
        if (diff <= 3u) { fsb_mhz = s; break; }
    }
    const uint32_t boot_rx2_est = (boot_mhz * 2u + fsb_mhz / 2u) / fsb_mhz;
    uint32_t max_bf = 4u;
    uint32_t best_diff = 100u;
    for (uint32_t bf = 0; bf < 8u; ++bf) {
        const uint32_t diff = kRatioX2[bf] > boot_rx2_est ? kRatioX2[bf] - boot_rx2_est : boot_rx2_est - kRatioX2[bf];
        if (diff < best_diff) { best_diff = diff; max_bf = bf; }
    }
    const uint32_t max_rx2 = kRatioX2[max_bf];
    (void)k6_write_bf(max_bf);
    const uint32_t nom_mhz = (fsb_mhz * max_rx2 + 1u) / 2u;
    if (m.clock_scale) m.clock_scale(m.ctx, nom_mhz, nom_mhz);

    method_ = Method::kPss;
    how_ = PStateMethod::kK6;
    cpc_.clear();
    states_.clear();
    cpus_.clear();
    index_.clear();
    domains_.clear();

    uint32_t idx = 0;
    for (uint8_t bf : kOrder) {
        if (kRatioX2[bf] > max_rx2) continue;
        const uint32_t mhz = (fsb_mhz * kRatioX2[bf] + 1u) / 2u;
        if (!states_.push(PState{mhz, 100u, bf, bf, idx++})) return false;
    }
    if (states_.size() < 2) return false;

    Cpu c{};
    c.id = 0, c.group = 0;
    if (!cpus_.push(c) || !index_.push(1)) return false;

    Domain d{};
    d.first = 0, d.count = 1, d.first_state = 0, d.states = static_cast<uint32_t>(states_.size());
    d.nominal = d.highest = states_[0].mhz;
    d.lowest = states_.back().mhz;
    d.speed = nom_mhz;
    d.want = d.highest;
    if (!domains_.push(d)) return false;

    apply();
    return domains_[0].speed != 0;
}

void FirmwarePerf::read_limit(Domain& d) {
    uint64_t first = 0;
    d.limit = acpi_.eval_int(path(cpus_[d.first]), "_PPC", &first) ? static_cast<uint32_t>(first) : 0;
    const PState* const s = states_.data() + d.first_state;
    d.highest = s[choose_pstate(s, d.states, d.limit, ~0u)].mhz;
}

bool FirmwarePerf::range(uint32_t cpu, PerfRange& out) const {
    const Cpu* const c = find(cpu);
    if (!c || domain_of(*c).dead()) return false;
    if (method_ == Method::kCpc) {
        const Cpc& x = cpc_[static_cast<size_t>(c - cpus_.data())];
        return out = {x.lowest, x.efficient, x.nominal, x.highest}, true;
    }
    const Domain& d = domain_of(*c);
    return out = {d.lowest, d.lowest, d.nominal, d.highest}, true;
}

bool FirmwarePerf::set(uint8_t preference) {
    bool ok = true;
    preference_ = preference;
    for (const Cpc& c : cpc_) if (c.running && c.autonomous) (void)c.put(regs_, CpcField::kEnergyPreference, preference);
    for (Domain& d : domains_) if (preference == kPerformance) d.want = d.highest;
    apply();
    for (const Domain& d : domains_) ok &= !d.dead() && (d.speed == d.want || autonomous(d));
    return ok;
}

uint32_t FirmwarePerf::speed(uint32_t cpu) const {
    const Cpu* const c = find(cpu);
    return c && !autonomous(domain_of(*c)) ? domain_of(*c).speed : 0;
}

uint32_t FirmwarePerf::given_up() const {
    uint32_t n = 0;
    for (const Domain& d : domains_) if (d.dead()) n += d.count;
    return n;
}

// Where a CPU ends up faster than its nominal speed, the load alone would understate the work done.
void FirmwarePerf::judge(Cpu& c, const Domain& d) {
    constexpr uint32_t kWorthIt = 25; // percent; reading the counters of an idle CPU would wake it
    uint32_t speed = d.speed ? d.speed : d.highest;
    uint64_t actual = 0, base = 0;
    const bool counted = speed >= d.nominal && c.load.load() >= kWorthIt && counters_.counters(c.id, actual, base);
    if (counted && c.counted && base > c.base) {
        const uint64_t real = d.nominal * (actual - c.actual) / (base - c.base);
        if (real > speed && real < d.nominal * 4ull) speed = static_cast<uint32_t>(real);
    }
    c.counted = counted, c.actual = actual, c.base = base;
    c.load.judge(speed, d.highest, preference_);
}

void FirmwarePerf::begin(const usr::Vec<char>& times) {
    each_cpu_time(times.begin(), times.end(), [&](uint32_t cpu, uint64_t busy, uint64_t idle, uint64_t brief) {
        if (Cpu* const c = find(cpu)) c->sample(busy, idle, waiting(brief, preference_)), c->counted = false;
    });
}

void FirmwarePerf::step(const usr::Vec<char>& times) {
    for (Domain& d : domains_) d.want = preference_ == kPerformance ? d.highest : d.lowest;
    each_cpu_time(times.begin(), times.end(), [&](uint32_t cpu, uint64_t busy, uint64_t idle, uint64_t brief) {
        Cpu* const c = find(cpu);
        if (!c) return;
        Domain& d = domains_[c->group];
        if (autonomous(d) || d.dead()) return;
        c->sample(busy, idle, waiting(brief, preference_));
        judge(*c, d);
        if (c->load.needed() > d.want) d.want = c->load.needed();
    });
    apply();
}

FirmwarePerf::Need FirmwarePerf::need() const {
    const bool fixed = preference_ == kPerformance;
    Need n = Need::kNothing;
    for (const Domain& d : domains_) {
        if (autonomous(d) || d.dead()) continue;
        if (d.speed != (fixed ? d.highest : d.lowest)) return Need::kTime;
        if (!fixed) n = Need::kLoad;
    }
    return n;
}

// Asks for the speed a domain wants; true when there was something to change.
bool FirmwarePerf::change(Domain& d, bool& ok) {
    if (d.want > d.highest) d.want = d.highest;
    if (method_ == Method::kCpc) {
        if (d.want < d.lowest) d.want = d.lowest;
        if (d.want == d.speed) return false;
        for (uint32_t i = d.first; i < d.first + d.count; ++i) {
            const Cpc& x = cpc_[i];
            ok &= x.put(regs_, CpcField::kDesired, d.want < x.highest ? d.want : x.highest);
        }
        return true;
    }
    const PState* const s = states_.data() + d.first_state;
    const PState& to = s[choose_pstate(s, d.states, d.limit, d.want)];
    d.want = to.mhz;
    if (d.want == d.speed) return false;
    const uint32_t writers = how_ == PStateMethod::kK8 ? 1 : d.count; // both cores of a K8 have the same register
    const Access& m = regs_.machine();
    const bool rescale = !steady_tsc_ && cpus_.size() == 1 && m.clock_scale != nullptr;
    if (rescale) m.clock_scale(m.ctx, 0u, 0u);
    for (uint32_t i = d.first; i < d.first + writers; ++i) ok &= set_pstate(regs_, how_, control_, cpus_[i].id, to);
    if (rescale) m.clock_scale(m.ctx, ok ? to.mhz : d.speed, d.nominal);
    return true;
}

void FirmwarePerf::apply() {
    const auto done = [](Domain& d, bool ok) {
        d.failures = ok ? 0 : d.failures + 1;
        d.speed = ok ? d.want : 0; // it may have changed on a part of the CPUs
    };
    for (Domain& d : domains_) {
        bool ok = true;
        if (autonomous(d) || d.dead()) continue;
        d.changing = change(d, ok);
        if (d.changing && !ok) done(d, false), d.changing = false;
    }
    const bool sent = regs_.commit();
    for (Domain& d : domains_) if (d.changing) done(d, sent), d.changing = false;
}

void FirmwarePerf::limits_changed() {
    if (how_ == PStateMethod::kK6) return;
    regs_.refresh();
    for (Domain& d : domains_) {
        if (method_ == Method::kPss) {
            read_limit(d);
            acpi::Writer w;
            w.num(0x80).num(0); // the limit was taken
            for (uint32_t i = d.first; i < d.first + d.count; ++i) (void)acpi_.eval(path(cpus_[i]), "_OST", &w);
        } else if (Cpc x = cpc_[d.first]; x.read_range(regs_)) {
            cpc_[d.first] = x;
            d.lowest = x.efficient, d.nominal = x.nominal, d.highest = x.highest;
        }
        if (d.want > d.highest || preference_ == kPerformance) d.want = d.highest;
    }
    apply();
}

} // namespace power
