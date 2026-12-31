// x86 control registers, flags, exceptions and MSRs, for the HALs and virtual machines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hw {

inline constexpr uint64_t kCr0Pe = 1u << 0, kCr0Ts = 1u << 3, kCr0Et = 1u << 4, kCr0Ne = 1u << 5, kCr0Wp = 1u << 16, kCr0Pg = 1u << 31;
inline constexpr uint64_t kCr4Vme = 1u << 0, kCr4Pse = 1u << 4, kCr4Pae = 1u << 5, kCr4Pge = 1u << 7, kCr4Osfxsr = 1u << 9, kCr4Osxmmexcpt = 1u << 10, kCr4Umip = 1u << 11, kCr4Vmxe = 1u << 13, kCr4Fsgsbase = 1u << 16, kCr4Pcide = 1u << 17, kCr4Osxsave = 1u << 18, kCr4Smep = 1u << 20, kCr4Smap = 1u << 21;
inline constexpr uint64_t kEflagsFixed = 1u << 1, kEflagsCf = 1u << 0, kEflagsPf = 1u << 2, kEflagsAf = 1u << 4, kEflagsZf = 1u << 6, kEflagsSf = 1u << 7, kEflagsTf = 1u << 8, kEflagsIf = 1u << 9, kEflagsDf = 1u << 10, kEflagsOf = 1u << 11, kEflagsIopl = 3u << 12, kEflagsNt = 1u << 14, kEflagsRf = 1u << 16, kEflagsVm = 1u << 17, kEflagsAc = 1u << 18, kEflagsVif = 1u << 19, kEflagsVip = 1u << 20, kEflagsId = 1u << 21;
inline constexpr uint64_t kEferSce = 1u << 0, kEferLme = 1u << 8, kEferLma = 1u << 10, kEferNxe = 1u << 11, kEferSvme = 1u << 12;

inline constexpr uint64_t kDr6Bs = 1u << 14; // a single step
inline constexpr uint8_t kVecDe = 0, kVecDb = 1, kVecNmi = 2, kVecBp = 3, kVecUd = 6, kVecNm = 7, kVecDf = 8, kVecGp = 13, kVecPf = 14, kVecMf = 16, kVecAc = 17, kVecMc = 18;

inline constexpr uint32_t kMsrTsc = 0x10, kMsrApicBase = 0x1B, kMsrFeatureControl = 0x3A, kMsrPredCmd = 0x49;
inline constexpr uint32_t kMsrSysenterCs = 0x174, kMsrSysenterEsp = 0x175, kMsrSysenterEip = 0x176;
inline constexpr uint32_t kMsrBiosSignId = 0x8B, kMsrArchCapabilities = 0x10A;
inline constexpr uint64_t kArchCapNoPageSizeMc = 1u << 6;
inline constexpr uint32_t kMsrMiscEnable = 0x1A0, kMsrPat = 0x277;
inline constexpr uint32_t kMsrEfer = 0xC0000080, kMsrStar = 0xC0000081, kMsrLstar = 0xC0000082, kMsrCstar = 0xC0000083, kMsrSfmask = 0xC0000084;
inline constexpr uint32_t kMsrAmdNbConfig = 0xC001001F;
inline constexpr uint32_t kMsrFsBase = 0xC0000100, kMsrGsBase = 0xC0000101, kMsrKernelGsBase = 0xC0000102, kMsrTscAux = 0xC0000103;

// Descriptor attributes as in the VMCB: type, S, DPL and P in bits 0-7, AVL, L, D and G in bits 8-11
inline constexpr uint16_t kSegCode16 = 0x009B, kSegData16 = 0x0093, kSegCode32 = 0x0C9B, kSegData32 = 0x0C93, kSegCode64 = 0x0A9B;
inline constexpr uint16_t kSegLong = 1u << 9, kSegDefault32 = 1u << 10; // L and D
inline constexpr uint16_t kSegLdt = 0x0082, kSegTss32 = 0x008B;

} // namespace hw
