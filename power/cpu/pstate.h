// Performance states that _PSS lists, and how the CPUs change between them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "power/cpu/registers.h"

namespace power {

struct PState {
    uint32_t mhz = 0, latency_us = 0, control = 0, status = 0;
    uint32_t index = 0; // in _PSS, for _PPC
};

// CPUs with a common clock: what _PSD tells.
struct Dependency {
    enum : uint32_t { kAll = 0xFC, kAny = 0xFD, kHardware = 0xFE };
    uint32_t domain = 0, type = 0;
    bool shared() const { return type == kAll || type == kAny; }
};

// What the CPU has, from CPUID.
struct CpuFacts {
    enum class Vendor : uint8_t { kOther, kIntel, kAmd } vendor = Vendor::kOther;
    uint32_t family = 0, model = 0, stepping = 0;
    bool perf_ctl = false;   // Intel IA32_PERF_CTL
    bool hw_pstates = false; // AMD PStateCtl
    bool fidvid = false;     // AMD K8
    bool k6_powernow = false; // AMD K6-2+/K6-III+ PowerNow! (MSR_K6_EPMR)
    bool steady_tsc = false; // counts at the same rate in all P-states
    bool steady_clock = false; // the clock of the kernel does, set by the driver
    bool arat = false, invariant_tsc = false; // raw CPUID bits required for deep idle
};
CpuFacts cpu_facts();

enum class PStateMethod : uint8_t { kNone, kPort, kIntel, kAmd, kK8, kK6 };

bool parse_pss(acpi::Reader r, usr::Vec<PState>& out); // adds the usable states, the fastest first
bool parse_pct(acpi::Reader r, Register& control, Register& status);
bool parse_psd(acpi::Reader r, Dependency& out);

// How these states are set on this CPU, kNone when that is not known to be safe.
PStateMethod pstate_method(const CpuFacts& cpu, const Register& control, const Register& status, const PState* states, size_t count);
// The slowest state with at least this speed; `first` is the fastest one that _PPC allows.
size_t choose_pstate(const PState* states, size_t count, uint32_t first, uint32_t mhz);
bool set_pstate(Registers& regs, PStateMethod method, const Register& control, uint32_t cpu, const PState& to);

// The FID to go to next on the way, within the steps of the clock generator; ~0 when there is no way.
uint32_t k8_next_fid(uint32_t now, uint32_t last);
bool k8_table_ok(const PState* states, size_t count);

} // namespace power
