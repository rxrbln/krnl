// CPU speed under control of the hardware: Intel HWP and AMD CPPC
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "user/common/ring_client.h"

namespace power {

// The last two need the firmware, see firmware.h.
enum class Method : uint8_t { kNone, kHwp, kCppc, kCpc, kPss };
const char* name(Method m);

// What the hardware, or the governor, should prefer, as an 8-bit scale from performance to saving.
enum Preference : uint8_t { kPerformance = 0x00, kBalanced = 0x80, kPowerSave = 0xC0 };

struct PerfRange {
    uint32_t lowest = 0, efficient = 0, nominal = 0, highest = 0;
};

class CpuPerf {
public:
    explicit CpuPerf(abi::IoRing& ring);
    Method method() const { return method_; }
    const char* name() const { return power::name(method_); }
    uint32_t cpus() const { return cpus_; }

    bool range(uint32_t cpu, PerfRange& out) const;
    bool preference(uint32_t cpu, uint8_t& out) const;
    bool set(uint32_t cpu, uint8_t preference) const; // turns the control on and allows the full range
    bool counters(uint32_t cpu, uint64_t& actual, uint64_t& base) const; // cycles at the real and the nominal speed
    bool ticks(uint32_t cpu, uint64_t& tsc) const; // also while the CPU sleeps, at the rate of `base`

private:
    bool read(uint32_t cpu, uint32_t reg, uint64_t& v) const;
    bool write(uint32_t cpu, uint32_t reg, uint64_t v) const;

    abi::IoRing& ring_;
    Method method_ = Method::kNone;
    bool has_epp_ = true, has_counters_ = false;
    uint32_t cpus_ = 0;
};

} // namespace power
