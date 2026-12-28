// CPU speed under control of the hardware: Intel HWP and AMD CPPC
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "power/cpu/perf.h"
#include "abi/hwreg.h"

#if defined(__i386__) || defined(__x86_64__)
#include <cpuid.h>
#endif

namespace power {

namespace {

constexpr uint32_t kTsc = 0x10, kMperf = 0xE7, kAperf = 0xE8, kEnergyBias = 0x1B0;
constexpr uint32_t kHwpEnable = 0x770, kHwpCaps = 0x771, kHwpRequest = 0x774;
constexpr uint32_t kCppcCaps = 0xC00102B0, kCppcEnable = 0xC00102B1, kCppcRequest = 0xC00102B3;

constexpr uint8_t byte(uint64_t v, uint32_t i) { return static_cast<uint8_t>(v >> (8 * i)); }

} // namespace

CpuPerf::CpuPerf(abi::IoRing& ring) : ring_(ring) {
#if defined(__i386__) || defined(__x86_64__)
    uint32_t a = 0, b = 0, c = 0, d = 0;
    __cpuid(0, a, b, c, d);
    if (a >= 6) {
        __cpuid(6, a, b, c, d);
        has_counters_ = c & 1;
        if (a & 1u << 7) method_ = Method::kHwp, has_epp_ = a & 1u << 10;
    }
    __cpuid(0x80000000u, a, b, c, d);
    if (method_ == Method::kNone && a >= 0x80000008u) {
        __cpuid(0x80000008u, a, b, c, d);
        if (b & 1u << 27) method_ = Method::kCppc;
    }
#endif
    uint64_t v = 0;
    const uint32_t probe = method_ == Method::kHwp ? kHwpEnable : method_ == Method::kCppc ? kCppcCaps : kMperf;
    // Some Renoir systems advertise CPPC but return zero capabilities.
    // Check every range before enabling CPPC on any core: a zero maximum
    // can pin the whole machine at its lowest speed. Fall back to ACPI.
    bool usable = true;
    while (read(cpus_, probe, v)) {
        if (method_ == Method::kCppc && (!byte(v, 3) || byte(v, 1) > byte(v, 3))) usable = false;
        ++cpus_;
    }
    if (method_ == Method::kCppc && (!usable || !cpus_)) method_ = Method::kNone;
}

const char* name(Method m) {
    static constexpr const char* kNames[] = {"none", "HWP", "CPPC", "_CPC", "_PSS"};
    return kNames[static_cast<size_t>(m)];
}

bool CpuPerf::read(uint32_t cpu, uint32_t reg, uint64_t& v) const {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&v), sizeof(v), abi::kDevMapCpuReg, 1);
    q.aux[0] = cpu, q.aux[1] = reg;
    return usr::ring_call(ring_, q) == 0;
}

bool CpuPerf::write(uint32_t cpu, uint32_t reg, uint64_t v) const {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&v), sizeof(v), abi::kDevMapCpuRegWrite, 1);
    q.aux[0] = cpu, q.aux[1] = reg;
    return usr::ring_call(ring_, q) == 0;
}

bool CpuPerf::range(uint32_t cpu, PerfRange& out) const {
    uint64_t v = 0;
    if (method_ == Method::kHwp && read(cpu, kHwpCaps, v)) return out = {byte(v, 3), byte(v, 2), byte(v, 1), byte(v, 0)}, true;
    if (method_ == Method::kCppc && read(cpu, kCppcCaps, v)) return out = {byte(v, 0), byte(v, 1), byte(v, 2), byte(v, 3)}, true;
    return false;
}

bool CpuPerf::preference(uint32_t cpu, uint8_t& out) const {
    uint64_t v = 0;
    if (method_ == Method::kNone) return false;
    if (method_ == Method::kHwp && !has_epp_) {
        if (!read(cpu, kEnergyBias, v)) return false;
        return out = static_cast<uint8_t>((v & 15) << 4), true;
    }
    if (!read(cpu, method_ == Method::kHwp ? kHwpRequest : kCppcRequest, v)) return false;
    return out = byte(v, 3), true;
}

bool CpuPerf::set(uint32_t cpu, uint8_t preference) const {
    PerfRange r;
    const uint64_t epp = static_cast<uint64_t>(preference) << 24;
    uint64_t v = 0;
    if (method_ == Method::kHwp) {
        // The capabilities can be read once HWP is on.
        if (!read(cpu, kHwpEnable, v) || (!(v & 1) && !write(cpu, kHwpEnable, v | 1)) || !range(cpu, r) || !read(cpu, kHwpRequest, v)) return false;
        v = (v & ~0xFFFFFFFFull) | r.lowest | static_cast<uint64_t>(r.highest) << 8 | (has_epp_ ? epp : v & 0xFF000000ull);
        return write(cpu, kHwpRequest, v) && (has_epp_ || write(cpu, kEnergyBias, preference >> 4));
    }
    if (method_ != Method::kCppc || !read(cpu, kCppcEnable, v) || (!(v & 1) && !write(cpu, kCppcEnable, v | 1)) || !range(cpu, r)) return false;
    return write(cpu, kCppcRequest, r.highest | static_cast<uint64_t>(r.efficient) << 8 | epp);
}

bool CpuPerf::counters(uint32_t cpu, uint64_t& actual, uint64_t& base) const {
    return has_counters_ && read(cpu, kAperf, actual) && read(cpu, kMperf, base);
}

bool CpuPerf::ticks(uint32_t cpu, uint64_t& tsc) const { return read(cpu, kTsc, tsc); }

} // namespace power
