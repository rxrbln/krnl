// x86 CPUID leaves, feature flags and bitfields, for the HALs and virtual machines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hw::cpuid {

// Basic, hypervisor and extended CPUID leaf numbers
inline constexpr uint32_t kLeafVendor             = 0x00000000u;
inline constexpr uint32_t kLeafFeatures           = 0x00000001u;
inline constexpr uint32_t kLeafCacheTlb           = 0x00000002u;
inline constexpr uint32_t kLeafCacheParams        = 0x00000004u;
inline constexpr uint32_t kLeafMonitor            = 0x00000005u;
inline constexpr uint32_t kLeafThermalPower       = 0x00000006u;
inline constexpr uint32_t kLeafStructuredFeatures = 0x00000007u;
inline constexpr uint32_t kLeafReserved8          = 0x00000008u;
inline constexpr uint32_t kLeafDca                = 0x00000009u;
inline constexpr uint32_t kLeafPmu                = 0x0000000Au;
inline constexpr uint32_t kLeafTopology           = 0x0000000Bu;
inline constexpr uint32_t kLeafReservedC          = 0x0000000Cu;
inline constexpr uint32_t kLeafXsave              = 0x0000000Du;
inline constexpr uint32_t kLeafTscCrystal         = 0x00000015u;
inline constexpr uint32_t kLeafProcessorFreq      = 0x00000016u;

inline constexpr uint32_t kLeafHypervisor         = 0x40000000u;
inline constexpr uint32_t kLeafHypervisorTsc      = 0x40000010u;
inline constexpr uint32_t kLeafKvmBase            = 0x40000100u;
inline constexpr uint32_t kLeafKvmFeatures        = 0x40000101u;

inline constexpr uint32_t kLeafExtMax             = 0x80000000u;
inline constexpr uint32_t kLeafExtFeatures        = 0x80000001u;
inline constexpr uint32_t kLeafBrand0             = 0x80000002u;
inline constexpr uint32_t kLeafBrand1             = 0x80000003u;
inline constexpr uint32_t kLeafBrand2             = 0x80000004u;
inline constexpr uint32_t kLeafExtPower           = 0x80000007u;
inline constexpr uint32_t kLeafExtAddrSizes       = 0x80000008u;

inline constexpr uint32_t kExtLeafCount           = kLeafExtAddrSizes - kLeafExtMax + 1u;
inline constexpr uint32_t kBrandChunkBytes        = 16u;

constexpr uint32_t fourcc(const char (&s)[5]) {
    return uint32_t{static_cast<uint8_t>(s[0])} | (uint32_t{static_cast<uint8_t>(s[1])} << 8) |
           (uint32_t{static_cast<uint8_t>(s[2])} << 16) | (uint32_t{static_cast<uint8_t>(s[3])} << 24);
}

constexpr uint32_t signature(uint32_t family, uint32_t model, uint32_t stepping) {
    return (stepping & 0xFu) | ((model & 0xFu) << 4) | ((family & 0xFu) << 8) | (((model >> 4) & 0xFu) << 16);
}

inline constexpr uint32_t kVendorIntelEbx = fourcc("Genu");
inline constexpr uint32_t kVendorIntelEdx = fourcc("ineI");
inline constexpr uint32_t kVendorIntelEcx = fourcc("ntel");

// Leaf 1 EBX: Brand index, CLFLUSH line size (in 8-byte units), max addressable IDs, initial APIC ID
namespace l1_ebx {
inline constexpr uint32_t kClflushSizeShift   = 8u;
inline constexpr uint32_t kClflushSizeMask    = 0xFF00u;
inline constexpr uint32_t kClflushSizeUnit    = 8u;
inline constexpr uint32_t kMaxLogicalIdsShift = 16u;
inline constexpr uint32_t kInitialApicIdShift = 24u;
constexpr uint32_t clflush_bytes(uint32_t bytes) { return ((bytes / kClflushSizeUnit) & 0xFFu) << kClflushSizeShift; }
} // namespace l1_ebx

// Leaf 1 ECX feature flags
namespace l1_ecx {
inline constexpr uint32_t kSse3        = 1u << 0;
inline constexpr uint32_t kDtes64      = 1u << 2;
inline constexpr uint32_t kMonitor     = 1u << 3;
inline constexpr uint32_t kVmx         = 1u << 5;
inline constexpr uint32_t kSmx         = 1u << 6;
inline constexpr uint32_t kEst         = 1u << 7;
inline constexpr uint32_t kTm2         = 1u << 8;
inline constexpr uint32_t kSsse3       = 1u << 9;
inline constexpr uint32_t kFma         = 1u << 12;
inline constexpr uint32_t kCx16        = 1u << 13;
inline constexpr uint32_t kXtpr        = 1u << 14;
inline constexpr uint32_t kPdcm        = 1u << 15;
inline constexpr uint32_t kPcid        = 1u << 17;
inline constexpr uint32_t kDca         = 1u << 18;
inline constexpr uint32_t kSse41       = 1u << 19;
inline constexpr uint32_t kSse42       = 1u << 20;
inline constexpr uint32_t kX2apic      = 1u << 21;
inline constexpr uint32_t kMovbe       = 1u << 22;
inline constexpr uint32_t kPopcnt      = 1u << 23;
inline constexpr uint32_t kTscDeadline = 1u << 24;
inline constexpr uint32_t kXsave       = 1u << 26;
inline constexpr uint32_t kOsxsave     = 1u << 27;
inline constexpr uint32_t kAvx         = 1u << 28;
inline constexpr uint32_t kF16c        = 1u << 29;
inline constexpr uint32_t kHypervisor  = 1u << 31;
} // namespace l1_ecx

// Leaf 1 EDX feature flags
namespace l1_edx {
inline constexpr uint32_t kFpu   = 1u << 0;
inline constexpr uint32_t kPse   = 1u << 3;
inline constexpr uint32_t kTsc   = 1u << 4;
inline constexpr uint32_t kMsr   = 1u << 5;
inline constexpr uint32_t kPae   = 1u << 6;
inline constexpr uint32_t kMce   = 1u << 7;
inline constexpr uint32_t kCx8   = 1u << 8;
inline constexpr uint32_t kApic  = 1u << 9;
inline constexpr uint32_t kSep   = 1u << 11;
inline constexpr uint32_t kMtrr  = 1u << 12;
inline constexpr uint32_t kPge   = 1u << 13;
inline constexpr uint32_t kMca   = 1u << 14;
inline constexpr uint32_t kCmov  = 1u << 15;
inline constexpr uint32_t kPat   = 1u << 16;
inline constexpr uint32_t kPse36 = 1u << 17;
inline constexpr uint32_t kClfsh = 1u << 19;
inline constexpr uint32_t kDs    = 1u << 21;
inline constexpr uint32_t kAcpi  = 1u << 22;
inline constexpr uint32_t kMmx   = 1u << 23;
inline constexpr uint32_t kFxsr  = 1u << 24;
inline constexpr uint32_t kSse   = 1u << 25;
inline constexpr uint32_t kSse2  = 1u << 26;
inline constexpr uint32_t kHtt   = 1u << 28;
inline constexpr uint32_t kTm    = 1u << 29;
inline constexpr uint32_t kPbe   = 1u << 31;
} // namespace l1_edx

// Leaf 4 EAX: Deterministic Cache Parameters
namespace l4_eax {
inline constexpr uint32_t kTypeMask    = 0x1Fu;
inline constexpr uint32_t kLevelShift  = 5u;
inline constexpr uint32_t kLevelMask   = 0x7u;
inline constexpr uint32_t kLlcLevel    = 3u;
inline constexpr uint32_t kAttrMask    = 0x3FFFu;
inline constexpr uint32_t kSharedShift = 14u;
inline constexpr uint32_t kCoresShift  = 26u;
inline constexpr uint32_t kCoresMax    = 63u;
} // namespace l4_eax

// Leaf 6 EAX: Thermal and Power Management
namespace l6_eax {
inline constexpr uint32_t kArat = 1u << 2; // Always Running APIC Timer
} // namespace l6_eax

// Leaf 7, subleaf 0: Structured Extended Feature Flags
namespace l7_ebx {
inline constexpr uint32_t kFsgsbase   = 1u << 0;
inline constexpr uint32_t kBmi1       = 1u << 3;
inline constexpr uint32_t kAvx2       = 1u << 5;
inline constexpr uint32_t kSmep       = 1u << 7;
inline constexpr uint32_t kBmi2       = 1u << 8;
inline constexpr uint32_t kErms       = 1u << 9;
inline constexpr uint32_t kInvpcid    = 1u << 10;
inline constexpr uint32_t kRdseed     = 1u << 18;
inline constexpr uint32_t kAdx        = 1u << 19;
inline constexpr uint32_t kSmap       = 1u << 20;
inline constexpr uint32_t kClflushopt = 1u << 23;
inline constexpr uint32_t kClwb       = 1u << 24;
inline constexpr uint32_t kSha        = 1u << 29;
} // namespace l7_ebx

namespace l7_ecx {
inline constexpr uint32_t kUmip = 1u << 2;
inline constexpr uint32_t kGfni = 1u << 8;
} // namespace l7_ecx

// Leaf 0xB: Extended Topology Enumeration
namespace topo {
inline constexpr uint32_t kSubSmt         = 0u;
inline constexpr uint32_t kSubCore        = 1u;
inline constexpr uint32_t kLevelTypeShift = 8u;
inline constexpr uint32_t kLevelSmt       = 1u;
inline constexpr uint32_t kLevelCore      = 2u;
} // namespace topo

// Leaf 0xD: Processor Extended State (XSAVE) & XCR0 component bits
namespace xsave {
inline constexpr uint32_t kSubMain          = 0u;
inline constexpr uint32_t kSubFeatures      = 1u;
inline constexpr uint32_t kSubYmm           = 2u;
inline constexpr uint32_t kXcr0X87          = 1u << 0;
inline constexpr uint32_t kXcr0Sse          = 1u << 1;
inline constexpr uint32_t kXcr0Ymm          = 1u << 2;
inline constexpr uint32_t kXcr0LegacyMask   = kXcr0X87 | kXcr0Sse;
inline constexpr uint32_t kXcr0AvxMask      = kXcr0X87 | kXcr0Sse | kXcr0Ymm;
inline constexpr uint32_t kLegacyAreaSize   = 576u; // 512-byte FXSAVE area + 64-byte XSAVE header
inline constexpr uint32_t kYmmDefaultSize   = 256u; // 16 x 128-bit upper YMM halves
inline constexpr uint32_t kSub1EaxXsaveopt  = 1u << 0;
inline constexpr uint32_t kCompEcxFlagsMask = 0x3u; // bit 0: IA32_XSS supervisor state, bit 1: 64-byte alignment
} // namespace xsave

// Leaf 0x16 EAX: Processor Base Frequency (MHz)
namespace l16_eax {
inline constexpr uint32_t kBaseMhzMask = 0xFFFFu;
} // namespace l16_eax

// Leaf 0x80000001 ECX extended feature flags
namespace ext1_ecx {
inline constexpr uint32_t kLahfLm      = 1u << 0;
inline constexpr uint32_t kCr8Legacy   = 1u << 4;
inline constexpr uint32_t kLzcnt       = 1u << 5;
inline constexpr uint32_t kSse4a       = 1u << 6;
inline constexpr uint32_t kMisalignSse = 1u << 7;
inline constexpr uint32_t kPrefetchw   = 1u << 8;
} // namespace ext1_ecx

// Leaf 0x80000001 EDX extended feature flags
namespace ext1_edx {
inline constexpr uint32_t kFpu     = 1u << 0;
inline constexpr uint32_t kPse     = 1u << 3;
inline constexpr uint32_t kTsc     = 1u << 4;
inline constexpr uint32_t kMsr     = 1u << 5;
inline constexpr uint32_t kPae     = 1u << 6;
inline constexpr uint32_t kMce     = 1u << 7;
inline constexpr uint32_t kCx8     = 1u << 8;
inline constexpr uint32_t kApic    = 1u << 9;
inline constexpr uint32_t kSyscall = 1u << 11;
inline constexpr uint32_t kMtrr    = 1u << 12;
inline constexpr uint32_t kPge     = 1u << 13;
inline constexpr uint32_t kMca     = 1u << 14;
inline constexpr uint32_t kCmov    = 1u << 15;
inline constexpr uint32_t kPat     = 1u << 16;
inline constexpr uint32_t kPse36   = 1u << 17;
inline constexpr uint32_t kNx      = 1u << 20;
inline constexpr uint32_t kMmx     = 1u << 23;
inline constexpr uint32_t kFxsr    = 1u << 24;
inline constexpr uint32_t kRdtscp  = 1u << 27;
inline constexpr uint32_t kLm      = 1u << 29;
} // namespace ext1_edx

// Leaf 0x80000007 EDX: Advanced Power Management
namespace ext7_edx {
inline constexpr uint32_t kInvariantTsc = 1u << 8;
} // namespace ext7_edx

// Leaf 0x80000008: Physical/Virtual Address Sizes & AMD Core Count
namespace ext8 {
inline constexpr uint32_t kVirtBitsShift   = 8u;
inline constexpr uint32_t kApicIdSizeShift = 12u;
constexpr uint32_t addr_sizes(uint32_t phys_bits, uint32_t virt_bits) {
    return (phys_bits & 0xFFu) | ((virt_bits & 0xFFu) << kVirtBitsShift);
}
} // namespace ext8

} // namespace hw::cpuid
