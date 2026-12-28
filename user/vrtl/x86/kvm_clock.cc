// vrtl: the time for guests that know the clock of KVM
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "kvm_clock.h"

#include "clock.h"
#include "hw/kvm_para.h"
#include "libc/time.h"

namespace vrtl {

using namespace hw;

constexpr uint64_t kSecond = 1'000'000'000, kNsPerMs = 1'000'000;

void KvmClock::start(uint32_t tsc_khz) {
    timespec now{};
    clock_gettime(CLOCK_REALTIME, &now);
    _tsc = rdtsc();
    const uint64_t sec = now.tv_sec > 0 ? static_cast<uint64_t>(now.tv_sec) : 0u;
    const uint64_t nsec = now.tv_nsec > 0 ? static_cast<uint64_t>(now.tv_nsec) : 0u;
    _realtime = sec * kSecond + nsec;
    // The multiplier takes all of its 32 bits.
    _shift = 0;
    uint64_t ns = kNsPerMs, ticks = tsc_khz ? tsc_khz : 1u;
    for (; ns >= ticks; ticks *= 2) ++_shift;
    for (; ns * 2u < ticks; ns *= 2) --_shift;
    _multiplier = static_cast<uint32_t>((ns << 32) / ticks);
}

bool KvmClock::msr(Vm& vm, uint32_t index, bool read, uint64_t& v) const {
    if (index != kMsrKvmWallClock && index != kMsrKvmSystemTime) return false;
    if (read) v = 0;
    else if (index == kMsrKvmWallClock) vm.put(v, PvclockWall{.version = 2, .sec = static_cast<uint32_t>(_realtime / kSecond), .nsec = static_cast<uint32_t>(_realtime % kSecond)});
    else if (v & kKvmSystemTimeEnable)
        vm.put(v & ~kKvmSystemTimeEnable,
               PvclockTime{.version = 2, .pad0 = 0, .tsc_timestamp = _tsc, .system_time = 0, .tsc_to_system_mul = _multiplier, .tsc_shift = _shift, .flags = 1, .pad = {}});
    return true;
}

} // namespace vrtl
