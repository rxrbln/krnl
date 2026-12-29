// The clock that KVM offers its guests (Linux: Documentation/virt/kvm/x86/msr.rst, cpuid.rst)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hw {

inline constexpr uint32_t kKvmNopIoDelay = 1u << 1, kKvmClock2 = 1u << 3, kKvmPvUnhalt = 1u << 7, kKvmPvSendIpi = 1u << 11,
                          kKvmClockStable = 1u << 24; // CPUID 0x40000001 EAX
inline constexpr uint32_t kMsrKvmWallClock = 0x4B564D00, kMsrKvmSystemTime = 0x4B564D01;             // take an address
inline constexpr int32_t kKvmErrNoCall = 1000; // a hypercall the host does not know returns its negative
inline constexpr uint64_t kKvmSystemTimeEnable = 1;                                                  // in that of the second

struct [[gnu::packed]] PvclockWall {
    uint32_t version, sec, nsec; // when the machine started
};
struct [[gnu::packed]] PvclockTime { // time = ((tsc - tsc_timestamp) << tsc_shift) * tsc_to_system_mul >> 32 + system_time
    uint32_t version, pad0;
    uint64_t tsc_timestamp, system_time;
    uint32_t tsc_to_system_mul;
    int8_t tsc_shift;
    uint8_t flags; // 1: the same for all CPUs
    uint8_t pad[2];
};
static_assert(sizeof(PvclockTime) == 32);

} // namespace hw
