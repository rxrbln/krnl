// Performance states that _PSS lists, and how the CPUs change between them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "power/cpu/pstate.h"
#include "abi/k8_fidvid.h"
#include "acpi/core/aml.h"

#if defined(__i386__) || defined(__x86_64__)
#include <cpuid.h>
#endif

namespace power {

namespace {

namespace k8 = abi::k8;
using Item = acpi::Reader::Item;

constexpr uint32_t kPerfCtl = 0x199, kPStateCtl = 0xC0010062, kK6Epmr = 0xC0000086;

// The control value of _PSS on K8: the target and the times to wait, as AMD documents it for the firmware.
struct K8Target {
    uint32_t fid, vid;
    uint32_t off;             // the VID code without voltage
    uint32_t settle_us;       // after a voltage step
    uint32_t raise;           // largest voltage step in VID codes
    uint32_t lock_us;         // of the PLL
    uint32_t extra;           // VID codes above the target voltage while the frequency changes
    uint32_t relief_us;       // after a frequency step, for bus masters

    explicit K8Target(const PState& s)
        : fid(s.control & 0x3F), vid((s.control >> 6 & 0x1F) | (s.control >> 27 & 1 ? s.status >> 6 & 0x20 : 0)), off(s.control >> 27 & 1 ? 0x3F : 0x1F),
          settle_us((s.control >> 11 & 0x7F) * 20), raise(1u << (s.control >> 18 & 3)), lock_us(s.control >> 20 & 0x7F),
          extra(s.control >> 28 & 3), relief_us(10u << (s.control >> 30)) {}
};

class K8Transition {
public:
    K8Transition(const Access& m, uint32_t cpu) : m_(m), cpu_(cpu) {}

    bool run(const K8Target& to) {
        if (!settled()) return false;
        if (now_.fid() == to.fid && now_.vid() == to.vid) return true;
        if (to.fid > now_.max_fid() || to.vid < now_.max_vid()) return false;
        // Enough voltage for both speeds, with the offset for the change.
        if (now_.fid() != to.fid) {
            uint32_t vid = to.vid < now_.vid() ? to.vid : now_.vid();
            vid = vid > to.extra ? vid - to.extra : 0;
            if (vid < now_.max_vid()) vid = now_.max_vid();
            while (now_.vid() > vid) {
                const uint32_t next = now_.vid() - vid > to.raise ? now_.vid() - to.raise : vid;
                if (!set_vid(next, to.settle_us)) return false;
            }
        }
        while (now_.fid() != to.fid) {
            const uint32_t next = k8_next_fid(now_.fid(), to.fid);
            if (next > k8::kMaxFid || !write(next, now_.vid(), to.lock_us * 200) || now_.fid() != next) return false;
            m_.sleep_us(m_.ctx, to.relief_us);
        }
        while (now_.vid() > to.vid && now_.vid() - to.vid > to.raise) {
            if (!set_vid(now_.vid() - to.raise, to.settle_us)) return false;
        }
        return now_.vid() == to.vid || set_vid(to.vid, to.settle_us);
    }

private:
    bool settled() {
        constexpr uint64_t kLimit = 100'000;
        for (const uint64_t from = m_.now_us(m_.ctx);;) {
            const bool late = m_.now_us(m_.ctx) - from > kLimit;
            if (!m_.unit(m_.ctx, cpu_, acpi::kFixedHardware, k8::kMsrFidVidStatus, 8, false, &now_.v)) return false;
            if (!now_.pending()) return true;
            if (late) return false;
        }
    }
    bool write(uint32_t fid, uint32_t vid, uint32_t stop_grant) {
        uint64_t v = k8::control(fid, vid, stop_grant);
        return m_.unit(m_.ctx, cpu_, acpi::kFixedHardware, k8::kMsrFidVidCtl, 8, true, &v) && settled();
    }
    bool set_vid(uint32_t vid, uint32_t settle_us) {
        if (!write(now_.fid(), vid, 0) || now_.vid() != vid) return false;
        m_.sleep_us(m_.ctx, settle_us);
        return true;
    }

    const Access& m_;
    uint32_t cpu_;
    k8::Status now_{};
};

} // namespace

CpuFacts cpu_facts() {
    CpuFacts f;
#if defined(__i386__) || defined(__x86_64__)
    uint32_t a = 0, b = 0, c = 0, d = 0, features = 0;
    __cpuid(0, a, b, c, d);
    const uint32_t last = a;
    if (b == 0x756E6547u) f.vendor = CpuFacts::Vendor::kIntel;                     // GenuineIntel
    else if (b == 0x68747541u || b == 0x6F677948u) f.vendor = CpuFacts::Vendor::kAmd; // AuthenticAMD, HygonGenuine
    if (last >= 1) {
        __cpuid(1, a, b, features, d);
        f.family = a >> 8 & 15, f.model = a >> 4 & 15, f.stepping = a & 15;
        if (f.family == 6 || f.family == 15) f.model |= a >> 12 & 0xF0;
        if (f.family == 15) f.family += a >> 20 & 0xFF;
    }
    if (last >= 6) {
        __cpuid(6, a, b, c, d);
        f.arat = a & 4u;
    }
    __cpuid(0x80000000u, a, b, c, d);
    if (a >= 0x80000007u) __cpuid(0x80000007u, a, b, c, d);
    else d = 0;
    f.steady_tsc = f.invariant_tsc = d & 1u << 8;
    if (f.vendor == CpuFacts::Vendor::kIntel) {
        f.perf_ctl = features & 1u << 7;
        // Older ones without the CPUID bit: Core, and Pentium 4 since model 3.
        f.steady_tsc |= (f.family == 6 && f.model >= 14) || (f.family == 15 && f.model >= 3);
    } else if (f.vendor == CpuFacts::Vendor::kAmd) {
        f.hw_pstates = f.family >= 0x10 && (d & 1u << 7);
        f.fidvid = f.family == 15 && (d & 6) == 6;
        f.k6_powernow = f.family == 5 && (f.model == 12 || f.model == 13);
    }
#endif
    return f;
}

// Package(Package(MHz, mW, latency, bus master latency, control, status)...)
bool parse_pss(acpi::Reader r, usr::Vec<PState>& out) {
    Item all, one, rest;
    if (!r.next(all) || all.type != abi::kAcpiPackage) return false;
    const size_t before = out.size();
    for (uint32_t i = 0; i < all.len; ++i) {
        uint64_t v[6]{};
        if (!r.next(one) || one.type != abi::kAcpiPackage || one.len < 6) return false;
        for (uint64_t& x : v) if (!r.next_int(x)) return false;
        for (uint32_t k = 6; k < one.len; ++k) if (!r.next(rest) || !r.skip(rest)) return false;
        const PState s{static_cast<uint32_t>(v[0]), static_cast<uint32_t>(v[2]), static_cast<uint32_t>(v[4]), static_cast<uint32_t>(v[5]), i};
        // Firmware pads the list with states that repeat the last one or are empty.
        if (!s.mhz || (out.size() > before && s.mhz >= out.back().mhz)) continue;
        if (!out.push(s)) return false;
    }
    return out.size() > before;
}

bool parse_pct(acpi::Reader r, Register& control, Register& status) {
    Item all, a, b;
    return r.next(all) && all.type == abi::kAcpiPackage && all.len >= 2 && r.next(a) && r.next(b) && parse_register(a, control) && parse_register(b, status);
}

// Package(Package(5, 0, domain, type, processors))
bool parse_psd(acpi::Reader r, Dependency& out) {
    Item all, one;
    uint64_t v[5]{};
    if (!r.next(all) || all.type != abi::kAcpiPackage || !all.len || !r.next(one) || one.type != abi::kAcpiPackage || one.len < 5) return false;
    for (uint64_t& x : v) if (!r.next_int(x)) return false;
    out = {static_cast<uint32_t>(v[2]), static_cast<uint32_t>(v[3])};
    return v[1] == 0 && (out.shared() || out.type == Dependency::kHardware);
}

PStateMethod pstate_method(const CpuFacts& cpu, const Register& control, const Register& status, const PState* states, size_t count) {
    using V = CpuFacts::Vendor;
    if (count < 2 || control.space != status.space) return PStateMethod::kNone;
    if (cpu.vendor == V::kIntel && cpu.family == 15 && cpu.model == 6 && cpu.stepping == 8) return PStateMethod::kNone; // erratum AL30
    if (control.space == acpi::kSystemIo) {
        const bool k8 = cpu.vendor == V::kAmd && cpu.family == 15;
        return control.addr && control.present() && !k8 ? PStateMethod::kPort : PStateMethod::kNone;
    }
    if (control.space != acpi::kFixedHardware) return PStateMethod::kNone;
    if (cpu.perf_ctl) return PStateMethod::kIntel;
    if (cpu.hw_pstates) return PStateMethod::kAmd;
    return cpu.fidvid && k8_table_ok(states, count) ? PStateMethod::kK8 : PStateMethod::kNone;
}

size_t choose_pstate(const PState* states, size_t count, uint32_t first, uint32_t mhz) {
    size_t i = count - 1;
    while (i > 0 && states[i - 1].index >= first && states[i].mhz < mhz) --i;
    return i;
}

bool set_pstate(Registers& regs, PStateMethod method, const Register& control, uint32_t cpu, const PState& to) {
    const Access& m = regs.machine();
    uint64_t v = 0;
    switch (method) {
    case PStateMethod::kPort: {
        Register port = control;
        port.access = 0; // the width of the port counts here
        return regs.write(cpu, port, to.control);
    }
    case PStateMethod::kIntel: // the upper bits have other controls
        if (!m.unit(m.ctx, cpu, acpi::kFixedHardware, kPerfCtl, 8, false, &v)) return false;
        v = (v & ~0xFFFFull) | (to.control & 0xFFFF);
        return m.unit(m.ctx, cpu, acpi::kFixedHardware, kPerfCtl, 8, true, &v);
    case PStateMethod::kAmd:
        v = to.control & 7;
        return m.unit(m.ctx, cpu, acpi::kFixedHardware, kPStateCtl, 8, true, &v);
    case PStateMethod::kK8: return K8Transition(m, cpu).run(K8Target(to));
    case PStateMethod::kK6: {
        constexpr uint64_t kK6Port = 0xFFF0u;
        uint64_t en = kK6Port | 1u, dis = 0u;
        uint64_t outval = (1u << 12) | (1u << 10) | (1u << 9) | ((to.control & 7u) << 5);
        if (!m.unit(m.ctx, cpu, acpi::kFixedHardware, kK6Epmr, 8, true, &en)) return false;
        const bool ok = m.unit(m.ctx, cpu, acpi::kSystemIo, kK6Port + 8u, 4, true, &outval);
        (void)m.unit(m.ctx, cpu, acpi::kFixedHardware, kK6Epmr, 8, true, &dis);
        return ok;
    }
    default: return false;
    }
}

// One slow state may have a FID of the low table. It must be within a step of the others, or the way to it would
// lead over a higher speed than the voltage is meant for.
bool k8_table_ok(const PState* states, size_t count) {
    const uint32_t last = K8Target(states[count - 1]).fid;
    for (size_t i = 0; i < count; ++i) {
        const K8Target t(states[i]);
        if (t.fid > k8::kMaxFid || t.vid == t.off || states[i].mhz != 800 + 100 * t.fid) return false;
        if (i + 1 < count && (t.fid < 8 || (last < 8 && t.fid + 2 < k8::vco(last)))) return false;
    }
    return true;
}

uint32_t k8_next_fid(uint32_t now, uint32_t last) {
    constexpr uint32_t kNone = ~0u;
    if (now == last) return last;
    const uint32_t even = last & ~1u;
    if (now < 8) {
        if (last < 8 || even + 2 < k8::vco(now)) return kNone;
        return even <= k8::vco(now) + 2 ? even : k8::vco(now) + 2;
    }
    if (last < 8) {
        if (now + 2 < k8::vco(last)) return kNone;
        if (k8::fid_step_ok(now, last) && !(now & 1)) return last;
        return now & 1 ? now - 1 : now - 2;
    }
    if (now == even) return last;
    if (now & 1) return now - 1;
    return now < even ? now + 2 : now - 2;
}

} // namespace power
