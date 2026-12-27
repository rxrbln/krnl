// RISC-V Supervisor Binary Interface (SBI v0.2 / v1.0 / v2.0): Base, TIME, sPI, RFNC, HSM, SRST, SUSP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hal::sbi {

// Standard SBI error codes (returned in a0).
inline constexpr intptr_t kSuccess             =  0;
inline constexpr intptr_t kErrFailed           = -1;
inline constexpr intptr_t kErrNotSupported     = -2;
inline constexpr intptr_t kErrInvalidParam     = -3;
inline constexpr intptr_t kErrDenied           = -4;
inline constexpr intptr_t kErrInvalidAddress   = -5;
inline constexpr intptr_t kErrAlreadyAvailable = -6;
inline constexpr intptr_t kErrAlreadyStarted   = -7;
inline constexpr intptr_t kErrAlreadyStopped   = -8;

// Extension IDs (a7).
inline constexpr uintptr_t kEidBase = 0x10u;
inline constexpr uintptr_t kEidTime = 0x54494D45u; // "TIME"
inline constexpr uintptr_t kEidIpi  = 0x735049u;   // "sPI"
inline constexpr uintptr_t kEidRfnc = 0x52464E43u; // "RFNC"
inline constexpr uintptr_t kEidHsm  = 0x48534Du;   // "HSM"
inline constexpr uintptr_t kEidSrst = 0x53525354u; // "SRST"
inline constexpr uintptr_t kEidSusp = 0x53555350u; // "SUSP"

// Base extension FIDs.
inline constexpr uintptr_t kFidBaseGetSpecVersion = 0u;
inline constexpr uintptr_t kFidBaseProbeExtension = 3u;

// HSM extension FIDs and states.
inline constexpr uintptr_t kFidHsmHartStart     = 0u;
inline constexpr uintptr_t kFidHsmHartStop      = 1u;
inline constexpr uintptr_t kFidHsmHartGetStatus = 2u;
inline constexpr uintptr_t kFidHsmHartSuspend   = 3u;

inline constexpr uintptr_t kHsmStateStarted        = 0u;
inline constexpr uintptr_t kHsmStateStopped        = 1u;
inline constexpr uintptr_t kHsmStateStartPending   = 2u;
inline constexpr uintptr_t kHsmStateStopPending    = 3u;
inline constexpr uintptr_t kHsmStateSuspended      = 4u;
inline constexpr uintptr_t kHsmStateSuspendPending = 5u;
inline constexpr uintptr_t kHsmStateResumePending  = 6u;

inline constexpr uint32_t kHsmSuspendRetentive    = 0x00000000u;
inline constexpr uint32_t kHsmSuspendNonRetentive = 0x80000000u;

// SUSP extension FIDs and sleep types.
inline constexpr uintptr_t kFidSuspSystemSuspend   = 0u;
inline constexpr uint32_t  kSuspSleepSuspendToRam  = 0u;

// SRST extension FIDs and reset types.
inline constexpr uintptr_t kFidSrstSystemReset = 0u;
inline constexpr uint32_t  kSrstTypeShutdown   = 0u;
inline constexpr uint32_t  kSrstTypeColdReboot = 1u;
inline constexpr uint32_t  kSrstTypeWarmReboot = 2u;

struct Ret {
    intptr_t error;
    uintptr_t value;
};

inline Ret call(uintptr_t eid, uintptr_t fid, uintptr_t arg0 = 0, uintptr_t arg1 = 0, uintptr_t arg2 = 0) {
    register uintptr_t a0 asm("a0") = arg0;
    register uintptr_t a1 asm("a1") = arg1;
    register uintptr_t a2 asm("a2") = arg2;
    register uintptr_t a6 asm("a6") = fid;
    register uintptr_t a7 asm("a7") = eid;
    asm volatile("ecall" : "+r"(a0), "+r"(a1) : "r"(a2), "r"(a6), "r"(a7) : "memory");
    return Ret{static_cast<intptr_t>(a0), a1};
}

inline bool probe_extension(uintptr_t eid) {
    const Ret r = call(kEidBase, kFidBaseProbeExtension, eid);
    return r.error == kSuccess && r.value != 0;
}

inline Ret set_timer(uint64_t stime) {
    return call(kEidTime, 0u, static_cast<uintptr_t>(stime));
}

inline Ret send_ipi(uintptr_t hart_mask, uintptr_t hart_mask_base) {
    return call(kEidIpi, 0u, hart_mask, hart_mask_base);
}

inline Ret hart_start(uintptr_t hartid, uintptr_t start_addr, uintptr_t opaque) {
    return call(kEidHsm, kFidHsmHartStart, hartid, start_addr, opaque);
}

inline Ret hart_stop() {
    return call(kEidHsm, kFidHsmHartStop);
}

inline Ret hart_get_status(uintptr_t hartid) {
    return call(kEidHsm, kFidHsmHartGetStatus, hartid);
}

inline Ret hart_suspend(uint32_t suspend_type, uintptr_t resume_addr, uintptr_t opaque) {
    return call(kEidHsm, kFidHsmHartSuspend, suspend_type, resume_addr, opaque);
}

inline Ret system_suspend(uint32_t sleep_type, uintptr_t resume_addr, uintptr_t opaque) {
    return call(kEidSusp, kFidSuspSystemSuspend, sleep_type, resume_addr, opaque);
}

inline Ret system_reset(uint32_t reset_type, uint32_t reset_reason = 0) {
    return call(kEidSrst, kFidSrstSystemReset, reset_type, reset_reason);
}

} // namespace hal::sbi
