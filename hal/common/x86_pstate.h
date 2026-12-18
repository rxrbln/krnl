// Limits for the values that user space may write to the x86 frequency and voltage registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/k8_fidvid.h"
#include "x86_cpu.h"

namespace hal::x86 {

inline constexpr uint32_t kMsrPerfCtl = 0x199u;                                        // Intel
inline constexpr uint32_t kMsrK6Epmr = 0xC0000086u;                                    // AMD K6-2+/K6-III+ PowerNow!
inline constexpr uint16_t kK6PowerNowPort = 0xFFF0u;                                   // 16-byte I/O window mapped by EPMR
inline constexpr uint32_t kMsrPstateLimit = 0xC0010061u, kMsrPstateCtl = 0xC0010062u;  // AMD family 10h and later

// Power management features of CPUID 8000_0007 EDX.
inline uint32_t amd_power_features(const CpuidSource& src, const CpuIdent& id) {
    return id.max_ext >= 0x80000007u ? src.cpuid(src.ctx, 0x80000007u, 0).d : 0;
}

// Only one of frequency and voltage changes at a time, in steps the hardware allows and within its limits.
inline bool k8_fidvid_ok(const CpuidSource& src, const CpuIdent& id, uint64_t value) {
    if (id.vendor != Vendor::kAmd || id.family != 0xFu || (amd_power_features(src, id) & 6u) != 6u) return false;
    abi::k8::Status now{};
    if (!src.rdmsr(src.ctx, abi::k8::kMsrFidVidStatus, &now.v) || now.pending()) return false;
    const uint32_t vid_mask = id.model >= 0x40u ? 0x3Fu : 0x1Fu; // 6 bits since revision F
    const uint32_t fid = value & 0x3Fu, vid = value >> 8 & vid_mask, stop_grant = value >> 32 & 0xFFFFFu;
    if (value != abi::k8::control(fid, vid, stop_grant)) return false;
    if (vid == now.vid()) return fid <= now.max_fid() && abi::k8::fid_step_ok(now.fid(), fid);
    constexpr uint32_t kMaxRaise = 8; // the largest voltage step _PSS can ask for
    return fid == now.fid() && vid >= now.max_vid() && vid < vid_mask && vid + kMaxRaise >= now.vid();
}

// Whether this CPU can take the value; called on the CPU that writes it.
inline bool msr_value_ok(const CpuidSource& src, uint32_t msr, uint64_t value) {
    if (msr != kMsrPerfCtl && msr != kMsrK6Epmr && msr != kMsrPstateCtl && msr != abi::k8::kMsrFidVidCtl) return true;
    const CpuIdent id = identify(src);
    uint64_t now = 0;
    if (msr == kMsrPerfCtl) { // the upper part has other controls
        return id.vendor == Vendor::kIntel && (id.leaf1_ecx & 1u << 7) != 0 && src.rdmsr(src.ctx, msr, &now) && (now ^ value) >> 16 == 0;
    }
    if (msr == kMsrK6Epmr) {
        return id.vendor == Vendor::kAmd && id.family == 5u && (id.model == 12u || id.model == 13u) &&
               (value == 0u || value == (kK6PowerNowPort | 1u));
    }
    if (msr == abi::k8::kMsrFidVidCtl) return k8_fidvid_ok(src, id, value);
    return (id.vendor == Vendor::kAmd || id.vendor == Vendor::kHygon) && id.family >= 0x10u && (amd_power_features(src, id) & 1u << 7) != 0 &&
           src.rdmsr(src.ctx, kMsrPstateLimit, &now) && value <= (now >> 4 & 7u);
}

} // namespace hal::x86
