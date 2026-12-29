// Intel VT-x: the MSRs, VMCS fields and controls, and the instructions on them, for 32 and 64-bit hosts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "hw/x86_regs.h"

namespace hal::x86 {

struct Vmcs {
    static constexpr uint32_t kMsrVmxBasic           = 0x00000480u;
    static constexpr uint32_t kMsrVmxPinCtls         = 0x00000481u;
    static constexpr uint32_t kMsrVmxProcCtls        = 0x00000482u;
    static constexpr uint32_t kMsrVmxExitCtls        = 0x00000483u;
    static constexpr uint32_t kMsrVmxEntryCtls       = 0x00000484u;
    static constexpr uint32_t kMsrVmxCr0Fixed0       = 0x00000486u;
    static constexpr uint32_t kMsrVmxCr0Fixed1       = 0x00000487u;
    static constexpr uint32_t kMsrVmxCr4Fixed0       = 0x00000488u;
    static constexpr uint32_t kMsrVmxCr4Fixed1       = 0x00000489u;
    static constexpr uint32_t kMsrVmxProcCtls2       = 0x0000048Bu;
    static constexpr uint32_t kMsrVmxEptCap          = 0x0000048Cu;
    static constexpr uint32_t kMsrVmxTruePinCtls     = 0x0000048Du;
    static constexpr uint32_t kMsrVmxTrueProcCtls    = 0x0000048Eu;
    static constexpr uint32_t kMsrVmxTrueExitCtls    = 0x0000048Fu;
    static constexpr uint32_t kMsrVmxTrueEntryCtls   = 0x00000490u;

    // VMCS field encodings
    static constexpr uint32_t kVmcsGuestEsSel        = 0x0800u;
    static constexpr uint32_t kVmcsGuestCsSel        = 0x0802u;
    static constexpr uint32_t kVmcsGuestSsSel        = 0x0804u;
    static constexpr uint32_t kVmcsGuestDsSel        = 0x0806u;
    static constexpr uint32_t kVmcsGuestFsSel        = 0x0808u;
    static constexpr uint32_t kVmcsGuestGsSel        = 0x080Au;
    static constexpr uint32_t kVmcsGuestLdtrSel      = 0x080Cu;
    static constexpr uint32_t kVmcsGuestTrSel        = 0x080Eu;
    static constexpr uint32_t kVmcsHostEsSel         = 0x0C00u;
    static constexpr uint32_t kVmcsHostCsSel         = 0x0C02u;
    static constexpr uint32_t kVmcsHostSsSel         = 0x0C04u;
    static constexpr uint32_t kVmcsHostDsSel         = 0x0C06u;
    static constexpr uint32_t kVmcsHostFsSel         = 0x0C08u;
    static constexpr uint32_t kVmcsHostGsSel         = 0x0C0Au;
    static constexpr uint32_t kVmcsHostTrSel         = 0x0C0Cu;
    static constexpr uint32_t kVmcsTscOffset         = 0x2010u;
    static constexpr uint32_t kProcTscOffset         = 1u << 3;
    static constexpr uint32_t kVmcsPostedIntrVec     = 0x0002u;
    static constexpr uint32_t kVmcsGuestIntrStatus   = 0x0810u;
    static constexpr uint32_t kVmcsMsrBitmap         = 0x2004u;
    static constexpr uint32_t kVmcsExitMsrStore      = 0x2006u;
    static constexpr uint32_t kVmcsExitMsrLoad       = 0x2008u;
    static constexpr uint32_t kVmcsEntryMsrLoad      = 0x200Au;
    static constexpr uint32_t kVmcsVirtApicPage      = 0x2012u;
    static constexpr uint32_t kVmcsApicAccessAddr    = 0x2014u;
    static constexpr uint32_t kVmcsPostedIntrDesc    = 0x2016u;
    static constexpr uint32_t kVmcsEptp              = 0x201Au;
    static constexpr uint32_t kVmcsEoiExitBitmap0    = 0x201Cu;
    static constexpr uint32_t kVmcsGuestPhysAddr     = 0x2400u;
    static constexpr uint32_t kVmcsLinkPtr           = 0x2800u;
    static constexpr uint32_t kVmcsGuestPat          = 0x2804u;
    static constexpr uint32_t kVmcsGuestPdpte0       = 0x280Au;
    static constexpr uint32_t kVmcsGuestEfer         = 0x2806u;
    static constexpr uint32_t kVmcsHostPat           = 0x2C00u;
    static constexpr uint32_t kVmcsHostEfer          = 0x2C02u;
    static constexpr uint32_t kVmcsPinCtls           = 0x4000u;
    static constexpr uint32_t kVmcsProcCtls          = 0x4002u;
    static constexpr uint32_t kVmcsExcBitmap         = 0x4004u;
    static constexpr uint32_t kVmcsExitCtls          = 0x400Cu;
    static constexpr uint32_t kVmcsExitMsrStoreCount = 0x400Eu;
    static constexpr uint32_t kVmcsExitMsrLoadCount  = 0x4010u;
    static constexpr uint32_t kVmcsEntryCtls         = 0x4012u;
    static constexpr uint32_t kVmcsEntryMsrLoadCount = 0x4014u;
    static constexpr uint32_t kVmcsEntryIntInfo      = 0x4016u;
    static constexpr uint32_t kVmcsEntryIntError     = 0x4018u;
    static constexpr uint32_t kVmcsEntryInstrLen     = 0x401Au;
    static constexpr uint32_t kVmcsTprThreshold      = 0x401Cu;
    static constexpr uint32_t kVmcsProcCtls2         = 0x401Eu;
    static constexpr uint32_t kVmcsPleGap            = 0x4020u;
    static constexpr uint32_t kVmcsPleWindow         = 0x4022u;
    static constexpr uint32_t kVmcsInstrErr          = 0x4400u;
    static constexpr uint32_t kVmcsExitReason        = 0x4402u;
    static constexpr uint32_t kVmcsExitIntInfo       = 0x4404u;
    static constexpr uint32_t kVmcsExitIntError      = 0x4406u;
    static constexpr uint32_t kVmcsIdtVecInfo        = 0x4408u;
    static constexpr uint32_t kVmcsIdtVecError       = 0x440Au;
    static constexpr uint32_t kVmcsExitInstrLen      = 0x440Cu;
    static constexpr uint32_t kVmcsGuestEsLim        = 0x4800u;
    static constexpr uint32_t kVmcsGuestCsLim        = 0x4802u;
    static constexpr uint32_t kVmcsGuestSsLim        = 0x4804u;
    static constexpr uint32_t kVmcsGuestDsLim        = 0x4806u;
    static constexpr uint32_t kVmcsGuestFsLim        = 0x4808u;
    static constexpr uint32_t kVmcsGuestGsLim        = 0x480Au;
    static constexpr uint32_t kVmcsGuestLdtrLim      = 0x480Cu;
    static constexpr uint32_t kVmcsGuestTrLim        = 0x480Eu;
    static constexpr uint32_t kVmcsGuestGdtrLim      = 0x4810u;
    static constexpr uint32_t kVmcsGuestIdtrLim      = 0x4812u;
    static constexpr uint32_t kVmcsGuestEsAr         = 0x4814u;
    static constexpr uint32_t kVmcsGuestCsAr         = 0x4816u;
    static constexpr uint32_t kVmcsGuestSsAr         = 0x4818u;
    static constexpr uint32_t kVmcsGuestDsAr         = 0x481Au;
    static constexpr uint32_t kVmcsGuestFsAr         = 0x481Cu;
    static constexpr uint32_t kVmcsGuestGsAr         = 0x481Eu;
    static constexpr uint32_t kVmcsGuestLdtrAr       = 0x4820u;
    static constexpr uint32_t kVmcsGuestTrAr         = 0x4822u;
    static constexpr uint32_t kVmcsGuestIntState     = 0x4824u;
    static constexpr uint32_t kVmcsGuestPendingDbg   = 0x6822u;
    static constexpr uint32_t kVmcsGuestActState     = 0x4826u;
    static constexpr uint32_t kVmcsGuestSysenterCs   = 0x482Au;
    static constexpr uint32_t kVmcsHostSysenterCs    = 0x4C00u;
    static constexpr uint32_t kVmcsCr0Mask           = 0x6000u;
    static constexpr uint32_t kVmcsCr4Mask           = 0x6002u;
    static constexpr uint32_t kVmcsCr0Shadow         = 0x6004u;
    static constexpr uint32_t kVmcsCr4Shadow         = 0x6006u;
    static constexpr uint32_t kVmcsExitQual          = 0x6400u;
    static constexpr uint32_t kVmcsGuestCr0          = 0x6800u;
    static constexpr uint32_t kVmcsGuestCr3          = 0x6802u;
    static constexpr uint32_t kVmcsGuestCr4          = 0x6804u;
    static constexpr uint32_t kVmcsGuestEsBase       = 0x6806u;
    static constexpr uint32_t kVmcsGuestCsBase       = 0x6808u;
    static constexpr uint32_t kVmcsGuestSsBase       = 0x680Au;
    static constexpr uint32_t kVmcsGuestDsBase       = 0x680Cu;
    static constexpr uint32_t kVmcsGuestFsBase       = 0x680Eu;
    static constexpr uint32_t kVmcsGuestGsBase       = 0x6810u;
    static constexpr uint32_t kVmcsGuestLdtrBase     = 0x6812u;
    static constexpr uint32_t kVmcsGuestTrBase       = 0x6814u;
    static constexpr uint32_t kVmcsGuestGdtrBase     = 0x6816u;
    static constexpr uint32_t kVmcsGuestIdtrBase     = 0x6818u;
    static constexpr uint32_t kVmcsGuestDr7          = 0x681Au;
    static constexpr uint32_t kVmcsGuestRsp          = 0x681Cu;
    static constexpr uint32_t kVmcsGuestRip          = 0x681Eu;
    static constexpr uint32_t kVmcsGuestRflags       = 0x6820u;
    static constexpr uint32_t kVmcsGuestSysenterEsp  = 0x6824u;
    static constexpr uint32_t kVmcsGuestSysenterEip  = 0x6826u;
    static constexpr uint32_t kVmcsHostCr0           = 0x6C00u;
    static constexpr uint32_t kVmcsHostCr3           = 0x6C02u;
    static constexpr uint32_t kVmcsHostCr4           = 0x6C04u;
    static constexpr uint32_t kVmcsHostFsBase        = 0x6C06u;
    static constexpr uint32_t kVmcsHostGsBase        = 0x6C08u;
    static constexpr uint32_t kVmcsHostTrBase        = 0x6C0Au;
    static constexpr uint32_t kVmcsHostGdtrBase      = 0x6C0Cu;
    static constexpr uint32_t kVmcsHostIdtrBase      = 0x6C0Eu;
    static constexpr uint32_t kVmcsHostSysenterEsp   = 0x6C10u;
    static constexpr uint32_t kVmcsHostSysenterEip   = 0x6C12u;
    static constexpr uint32_t kVmcsHostRsp           = 0x6C14u;
    static constexpr uint32_t kVmcsHostRip           = 0x6C16u;

    // EPT page table bits
    static constexpr uint64_t kEptR                  = 1ULL << 0;
    static constexpr uint64_t kEptW                  = 1ULL << 1;
    static constexpr uint64_t kEptX                  = 1ULL << 2;
    static constexpr uint64_t kEptMemWb              = 6ULL << 3;
    static constexpr uint64_t kEptpAd                = 1ULL << 6;
    static constexpr uint64_t kEptLarge              = 1ULL << 7;
    static constexpr uint64_t kEptAddrMask           = 0x000FFFFFFFFFF000ULL;
    static constexpr uint64_t kIdentityPdGpa         = 0xFFFFF000ULL; // page directory of guests that run unpaged

    // Control bits
    static constexpr uint32_t kPinIntr = 1u << 0, kPinNmi = 1u << 3, kPinPostedIntr = 1u << 7;
    static constexpr uint32_t kProcIntrWindow = 1u << 2, kProcHlt = 1u << 7, kProcInvlpg = 1u << 9, kProcMwait = 1u << 10, kProcRdpmc = 1u << 11, kProcCr3 = 3u << 15, kProcCr8 = 3u << 19,
                              kProcTprShadow = 1u << 21, kProcMovDr = 1u << 23, kProcIo = 1u << 24, kProcMsrBitmap = 1u << 28, kProcMonitor = 1u << 29, kProcSecondary = 1u << 31;
    static constexpr uint32_t kProc2VirtApicAccess = 1u << 0, kProc2Ept = 1u << 1, kProc2Rdtscp = 1u << 3, kProc2VirtX2Apic = 1u << 4, kProc2Vpid = 1u << 5, kProc2Wbinvd = 1u << 6,
                              kProc2Unrestricted = 1u << 7, kProc2ApicRegVirt = 1u << 8, kProc2VirtIntrDeliv = 1u << 9, kProc2Ple = 1u << 10, kProc2Invpcid = 1u << 12;
    static constexpr uint32_t kExitDebug = 1u << 2, kExitHost64 = 1u << 9, kExitSavePat = 1u << 18, kExitLoadPat = 1u << 19, kExitSaveEfer = 1u << 20,
                              kExitLoadEfer = 1u << 21;
    static constexpr uint32_t kEntryDebug = 1u << 2, kEntryGuest64 = 1u << 9, kEntryLoadPat = 1u << 14, kEntryLoadEfer = 1u << 15;
    static constexpr uint64_t kShadow = 3u; // kVmcsGuestIntState: after STI and MOV SS
    static constexpr uint32_t kExcBitmap = (1u << hw::kVecDb) | (1u << hw::kVecAc) | (1u << hw::kVecMc); // as in AmdSvm
    static constexpr uint64_t kEventMask = 0x80000FFFu;

    enum ExitReason : uint32_t {
        kExitException = 0, kExitExtInt = 1, kExitTripleFault = 2, kExitIntrWindow = 7, kExitCpuid = 10, kExitGetsec = 11, kExitHlt = 12,
        kExitInvd = 13, kExitInvlpg = 14, kExitRdpmc = 15, kExitVmcall = 18, kExitVmxFirst = 19, kExitVmxLast = 27, kExitCr = 28, kExitDr = 29, kExitIo = 30,
        kExitRdmsr = 31, kExitWrmsr = 32, kExitMwaitInsn = 36, kExitMonitorInsn = 39, kExitPause = 40, kExitTprBelowThresh = 43,
        kExitApicAccess = 44, kExitEpt = 48, kExitInvept = 50,
        kExitInvvpid = 53, kExitWbinvd = 54, kExitXsetbv = 55, kExitApicWrite = 56,
    };

    static inline uint64_t rdmsr(uint32_t msr) {
        uint32_t lo = 0, hi = 0;
        asm volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr));
        return (static_cast<uint64_t>(hi) << 32) | lo;
    }
    static inline void wrmsr(uint32_t msr, uint64_t v) {
        asm volatile("wrmsr" : : "c"(msr), "a"(static_cast<uint32_t>(v)), "d"(static_cast<uint32_t>(v >> 32)));
    }
    static inline void cpuid(uint32_t leaf, uint32_t& a, uint32_t& b, uint32_t& c, uint32_t& d) {
        asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(d) : "a"(leaf), "c"(0u));
    }
    static inline bool vmxon(uint64_t pa) {
        uint8_t err = 0;
        asm volatile("vmxon %1; setna %0" : "=qm"(err) : "m"(pa) : "cc", "memory");
        return err == 0;
    }
    static void leave_cpu() {
        uintptr_t cr4;
        asm volatile("vmxoff; mov %%cr4, %0" : "=r"(cr4) : : "cc", "memory");
        asm volatile("mov %0, %%cr4" : : "r"(cr4 & ~static_cast<uintptr_t>(hw::kCr4Vmxe)) : "memory");
    }
    static inline bool vmclear(uint64_t pa) {
        uint8_t err = 0;
        asm volatile("vmclear %1; setna %0" : "=qm"(err) : "m"(pa) : "cc", "memory");
        return err == 0;
    }
    static inline bool vmptrld(uint64_t pa) {
        uint8_t err = 0;
        asm volatile("vmptrld %1; setna %0" : "=qm"(err) : "m"(pa) : "cc", "memory");
        return err == 0;
    }
    // A 32-bit host accesses the upper half of a 64-bit field by the encoding behind it.
    static constexpr bool split(uint32_t field) { return sizeof(uintptr_t) == 4 && (field >> 13 & 3u) == 1u; }
    static bool vmwrite(uint32_t field, uint64_t val) {
        uint8_t err = 0;
        asm volatile("vmwrite %2, %1; setna %0" : "=qm"(err) : "r"(static_cast<uintptr_t>(field)), "r"(static_cast<uintptr_t>(val)) : "cc");
        if (split(field)) asm volatile("vmwrite %1, %0" : : "r"(static_cast<uintptr_t>(field) + 1u), "r"(static_cast<uintptr_t>(val >> 32)) : "cc");
        return err == 0;
    }
    // 0 for a field that this CPU does not have
    static uint64_t vmread(uint32_t field) {
        uintptr_t val = 0, high = 0;
        asm volatile("vmread %1, %0" : "+r"(val) : "r"(static_cast<uintptr_t>(field)) : "cc");
        if (split(field)) asm volatile("vmread %1, %0" : "+r"(high) : "r"(static_cast<uintptr_t>(field) + 1u) : "cc");
        return split(field) ? static_cast<uint64_t>(high) << 32 | val : val;
    }
    static inline uint32_t adjust_ctl(uint32_t desired, uint32_t msr) {
        const uint64_t v = rdmsr(msr);
        const uint32_t lo = static_cast<uint32_t>(v);
        const uint32_t hi = static_cast<uint32_t>(v >> 32);
        return (desired | lo) & hi;
    }
};

} // namespace hal::x86
