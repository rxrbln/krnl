// Intel IA-64 VT-i (Virtualization Technology for Itanium) hardware constants, PAL_VP_* ABI, and VPD layout
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hw::ia64_vti {

// ============================================================================
// Intel Itanium PAL Procedures (Standard + VT-i Virtual Processor Extensions)
// ============================================================================
constexpr uint64_t kPalCacheFlush        = 1ULL;
constexpr uint64_t kPalCacheInfo         = 2ULL;
constexpr uint64_t kPalCacheInit         = 3ULL;
constexpr uint64_t kPalCacheSummary      = 4ULL;
constexpr uint64_t kPalMemAttrib         = 5ULL;
constexpr uint64_t kPalPtceInfo          = 6ULL;
constexpr uint64_t kPalVmInfo            = 7ULL;
constexpr uint64_t kPalVmSummary         = 8ULL;
constexpr uint64_t kPalBusGetFeatures    = 9ULL;
constexpr uint64_t kPalDebugInfo         = 11ULL;
constexpr uint64_t kPalFixedAddr         = 12ULL;
constexpr uint64_t kPalFreqBase          = 13ULL;
constexpr uint64_t kPalFreqRatios        = 14ULL;
constexpr uint64_t kPalPerfMonInfo       = 15ULL;
constexpr uint64_t kPalPlatformAddr      = 16ULL;
constexpr uint64_t kPalProcGetFeatures   = 17ULL;
constexpr uint64_t kPalProcSetFeatures   = 18ULL;
constexpr uint64_t kPalRseInfo           = 19ULL;
constexpr uint64_t kPalVersion           = 20ULL;
constexpr uint64_t kPalHaltLight         = 29ULL; // 0x1D
constexpr uint64_t kPalVmPageSize        = 34ULL; // 0x22
constexpr uint64_t kPalVmTrRead          = 261ULL;
constexpr uint64_t kPalLogicalToPhysical = 42ULL; // 0x2A

// Intel VT-i PAL_VP_* procedures (Itanium 2 9000 Montecito and later)
constexpr uint64_t kPalVpInfo            = 265ULL; // 0x109: query VT-i support, VPD size & features
constexpr uint64_t kPalVpEnvInfo         = 266ULL; // 0x10A: query per-pCPU env buffer size & config options
constexpr uint64_t kPalVpInitEnv         = 267ULL; // 0x10B: enable VT-i on calling pCPU & register vmm_iva
constexpr uint64_t kPalVpCreate          = 268ULL; // 0x10C: initialize a 64 KiB VPD
constexpr uint64_t kPalVpSave            = 269ULL; // 0x10D: save hidden VT-i state from pCPU to VPD
constexpr uint64_t kPalVpRestore         = 270ULL; // 0x10E: restore hidden VT-i state from VPD to pCPU
constexpr uint64_t kPalVpExitEnv         = 271ULL; // 0x10F: disable VT-i environment on calling pCPU

// PAL_VP_INIT_ENV config_options bits
constexpr uint64_t kVpInitEnable         = 1ULL << 0; // enable VT-i mode on this logical processor
constexpr uint64_t kVpInitPhysVmm        = 0ULL << 1; // VMM runs in physical mode (krnl ia64 HAL)
constexpr uint64_t kVpInitVirtVmm        = 1ULL << 1; // VMM runs in virtual mode

// ============================================================================
// IA-64 PSR Bits (including VT-i PSR.vm = bit 46)
// ============================================================================
constexpr uint64_t kPsrBe       = 1ULL << 1;  // Big-endian data accesses
constexpr uint64_t kPsrUp       = 1ULL << 2;  // User performance monitor enable
constexpr uint64_t kPsrAc       = 1ULL << 3;  // Alignment check
constexpr uint64_t kPsrMfl      = 1ULL << 4;  // Lower FP register written
constexpr uint64_t kPsrMfh      = 1ULL << 5;  // Upper FP register written
constexpr uint64_t kPsrIc       = 1ULL << 13; // Interruption collection
constexpr uint64_t kPsrI        = 1ULL << 14; // External interrupt enable
constexpr uint64_t kPsrPk       = 1ULL << 15; // Protection key enable
constexpr uint64_t kPsrDt       = 1ULL << 17; // Data address translation
constexpr uint64_t kPsrDfl      = 1ULL << 18; // Disabled FP low register set
constexpr uint64_t kPsrDfh      = 1ULL << 19; // Disabled FP high register set
constexpr uint64_t kPsrSp       = 1ULL << 20; // Secure performance monitors
constexpr uint64_t kPsrPp       = 1ULL << 21; // Privileged performance monitor default
constexpr uint64_t kPsrDi       = 1ULL << 22; // Disable instruction set transition
constexpr uint64_t kPsrSi       = 1ULL << 23; // Secure interval timer
constexpr uint64_t kPsrDb       = 1ULL << 24; // Debug breakpoint fault
constexpr uint64_t kPsrLp       = 1ULL << 25; // Lower privilege transfer trap
constexpr uint64_t kPsrTb       = 1ULL << 26; // Taken branch trap
constexpr uint64_t kPsrRt       = 1ULL << 27; // Register stack translation
constexpr uint64_t kPsrCplShift = 32u;
constexpr uint64_t kPsrCplMask  = 3ULL << 32; // Current privilege level [33:32]
constexpr uint64_t kPsrIs       = 1ULL << 34; // Instruction set (0=Itanium, 1=IA-32)
constexpr uint64_t kPsrMc       = 1ULL << 35; // Machine check abort mask
constexpr uint64_t kPsrIt       = 1ULL << 36; // Instruction address translation
constexpr uint64_t kPsrId       = 1ULL << 37; // Instruction debug fault disable
constexpr uint64_t kPsrDa       = 1ULL << 38; // Disable data access & dirty-bit faults
constexpr uint64_t kPsrDd       = 1ULL << 39; // Data debug fault disable
constexpr uint64_t kPsrSs       = 1ULL << 40; // Single step enable
constexpr uint64_t kPsrRiShift  = 41u;
constexpr uint64_t kPsrRiMask   = 3ULL << 41; // Restart instruction slot [42:41]
constexpr uint64_t kPsrEd       = 1ULL << 43; // Exception deferral
constexpr uint64_t kPsrBn       = 1ULL << 44; // Register bank (0=bank0, 1=bank1)
constexpr uint64_t kPsrIa       = 1ULL << 45; // Disable instruction access-bit faults
constexpr uint64_t kPsrVm       = 1ULL << 46; // VT-i Virtual Machine mode!

// Bits of PSR writable by ssm / rsm (system mask: bits[23:0]) and user mask (bits[5:0])
constexpr uint64_t kPsrUmMask   = 0x3EULL;
constexpr uint64_t kPsrSmMask   = 0x00FFFFFFULL;

// Default FPSR for IA-64
constexpr uint64_t kFpsrDefault = 0x0009804c0270033fULL;

// ============================================================================
// VT-i VAC (Virtualization Assist Controls) & VDC (Disable Controls)
// Exact Intel IA-64 VT-i SDM Vol. 2 Part II bit positions.
// ============================================================================
constexpr uint64_t kVacInt       = 1ULL << 0;  // HW-accelerate virtual interrupt delivery
constexpr uint64_t kVacFromIntCr = 1ULL << 1;  // HW-accelerate mov r = cr.* (except VDC-masked)
constexpr uint64_t kVacToIntCr   = 1ULL << 2;  // HW-accelerate mov cr.* = r (except VDC-masked)
constexpr uint64_t kVacFromPsr   = 1ULL << 3;  // HW-accelerate mov r = psr
constexpr uint64_t kVacFromCpuid = 1ULL << 4;  // HW-accelerate mov r = cpuid[r] from vcpuid[]
constexpr uint64_t kVacCover     = 1ULL << 5;  // HW-accelerate cover
constexpr uint64_t kVacBsw       = 1ULL << 6;  // HW-accelerate bsw.0/1 using vgr/vbgr

constexpr uint64_t kVdcVmsw      = 1ULL << 0;  // intercept vmsw
constexpr uint64_t kVdcExtInt    = 1ULL << 1;  // intercept external interrupts
constexpr uint64_t kVdcBrDbr     = 1ULL << 2;  // intercept ibr/dbr
constexpr uint64_t kVdcPmc       = 1ULL << 3;  // intercept pmc/pmd
constexpr uint64_t kVdcFpu       = 1ULL << 4;  // intercept FPU
constexpr uint64_t kVdcItc       = 1ULL << 5;  // intercept ar.itc
constexpr uint64_t kVdcItm       = 1ULL << 6;  // intercept cr.itm
constexpr uint64_t kVdcTpr       = 1ULL << 7;  // intercept cr.tpr
constexpr uint64_t kVdcEoi       = 1ULL << 8;  // intercept cr.eoi
constexpr uint64_t kVdcIrr       = 1ULL << 9;  // intercept cr.irr0..3
constexpr uint64_t kVdcPta       = 1ULL << 10; // intercept cr.pta
constexpr uint64_t kVdcLid       = 1ULL << 11; // intercept cr.lid
constexpr uint64_t kVdcIvr       = 1ULL << 12; // intercept cr.ivr
constexpr uint64_t kVdcRr        = 1ULL << 13; // intercept rr[]
constexpr uint64_t kVdcTlb       = 1ULL << 14; // intercept itr/itc/ptr/ptc
constexpr uint64_t kVdcRfi       = 1ULL << 15; // intercept rfi
constexpr uint64_t kVdcSsmRsm    = 1ULL << 16; // intercept ssm/rsm

// ============================================================================
// IA-64 / VT-i Interruption Vector Table (IVT) Offsets
// ============================================================================
constexpr uint64_t kVecVhptTrans      = 0x0000ULL;
constexpr uint64_t kVecItlbMiss       = 0x0400ULL;
constexpr uint64_t kVecDtlbMiss       = 0x0800ULL;
constexpr uint64_t kVecAltItlbMiss    = 0x0C00ULL;
constexpr uint64_t kVecAltDtlbMiss    = 0x1000ULL;
constexpr uint64_t kVecDataNestedTlb  = 0x1400ULL;
constexpr uint64_t kVecInstKeyMiss    = 0x1800ULL;
constexpr uint64_t kVecDataKeyMiss    = 0x1C00ULL;
constexpr uint64_t kVecDirtyBit       = 0x2000ULL;
constexpr uint64_t kVecInstAccessBit  = 0x2400ULL;
constexpr uint64_t kVecDataAccessBit  = 0x2800ULL;
constexpr uint64_t kVecBreak          = 0x2C00ULL;
constexpr uint64_t kVecExternalInt    = 0x3000ULL;
constexpr uint64_t kVecPageNotPresent = 0x5000ULL;
constexpr uint64_t kVecKeyPermission  = 0x5100ULL;
constexpr uint64_t kVecInstAccessRts  = 0x5200ULL;
constexpr uint64_t kVecDataAccessRts  = 0x5300ULL;
constexpr uint64_t kVecGeneralExc     = 0x5400ULL;
constexpr uint64_t kVecDisabledFp     = 0x5500ULL;
constexpr uint64_t kVecNatConsumption = 0x5600ULL;
constexpr uint64_t kVecSpeculation    = 0x5700ULL;
constexpr uint64_t kVecDebug          = 0x5900ULL;
constexpr uint64_t kVecUnalignedRef   = 0x5A00ULL;
constexpr uint64_t kVecUnsupportedRef = 0x5B00ULL;
constexpr uint64_t kVecFpFault        = 0x5C00ULL;
constexpr uint64_t kVecFpTrap         = 0x5D00ULL;
constexpr uint64_t kVecLowerPriv      = 0x5E00ULL;
constexpr uint64_t kVecTakenBranch    = 0x5F00ULL;
constexpr uint64_t kVecSingleStep     = 0x6000ULL;
constexpr uint64_t kVecVirtFault      = 0x6100ULL; // Intel VT-i Virtualization Fault!
constexpr uint64_t kVecVirtExtInt     = 0x6200ULL; // VT-i Virtual External Interrupt (when intercepted)

// ISR (Interruption Status Register) bits
constexpr uint64_t kIsrX        = 1ULL << 32; // Execute access
constexpr uint64_t kIsrW        = 1ULL << 33; // Write access
constexpr uint64_t kIsrR        = 1ULL << 34; // Read access
constexpr uint64_t kIsrNa       = 1ULL << 35; // Non-access instruction (tpa/tak/lfetch/fc)
constexpr uint64_t kIsrSp       = 1ULL << 36; // Speculative load
constexpr uint64_t kIsrRs       = 1ULL << 37; // Register stack engine access
constexpr uint64_t kIsrIr       = 1ULL << 38; // Incomplete register frame
constexpr uint64_t kIsrNi       = 1ULL << 39; // Nested interruption
constexpr uint64_t kIsrEiShift  = 41u;        // Faulting instruction slot [42:41]
constexpr uint64_t kIsrCodeMask = 0xFFFFULL;

// General Exception ISR codes
constexpr uint64_t kGeIllegalOp   = 0x0000ULL;
constexpr uint64_t kGePrivOp      = 0x0010ULL;
constexpr uint64_t kGePrivReg     = 0x0020ULL;
constexpr uint64_t kGeReservedReg = 0x0030ULL;

// ============================================================================
// IA-64 PTE, RR, PTA, ITIR Bit Definitions
// ============================================================================
constexpr uint64_t kPtePresent  = 1ULL << 0;
constexpr uint64_t kPteMaShift  = 2u;
constexpr uint64_t kPteMaMask   = 7ULL << 2;
constexpr uint64_t kPteMaWb     = 0ULL << 2; // Write-back cacheable
constexpr uint64_t kPteMaUc     = 4ULL << 2; // Uncacheable
constexpr uint64_t kPteMaUce    = 5ULL << 2; // Uncacheable exported
constexpr uint64_t kPteMaWc     = 6ULL << 2; // Write-coalescing
constexpr uint64_t kPteAccessed = 1ULL << 5;
constexpr uint64_t kPteDirty    = 1ULL << 6;
constexpr uint64_t kPtePlShift  = 7u;
constexpr uint64_t kPtePlMask   = 3ULL << 7;
constexpr uint64_t kPteArShift  = 9u;
constexpr uint64_t kPteArMask   = 7ULL << 9;
constexpr uint64_t kPteArR      = 0ULL << 9;
constexpr uint64_t kPteArRx     = 1ULL << 9;
constexpr uint64_t kPteArRw     = 2ULL << 9;
constexpr uint64_t kPteArRwx    = 3ULL << 9;
constexpr uint64_t kPteArR_Rw   = 4ULL << 9; // R for PL, RW for PL-1
constexpr uint64_t kPteArRx_Rwx = 5ULL << 9;
constexpr uint64_t kPteArRwx_Rw = 6ULL << 9;
constexpr uint64_t kPteArX_Rx   = 7ULL << 9;
constexpr uint64_t kPtePpnMask  = 0x0003FFFFFFFFF000ULL;

constexpr uint64_t kPtaVe       = 1ULL << 0; // VHPT walker enable
constexpr uint64_t kPtaVf       = 1ULL << 8; // VHPT format (0=short 8B, 1=long 32B)
constexpr uint64_t kPtaSizeMask = 0x3FULL << 2;
constexpr uint64_t kPtaBaseMask = ~0x7FFFULL;

constexpr uint64_t kRrVe        = 1ULL << 0; // VHPT enable for region
constexpr uint64_t kRrPsShift   = 2u;
constexpr uint64_t kRrPsMask    = 0x3FULL << 2;
constexpr uint64_t kRrRidShift  = 8u;
constexpr uint64_t kRrRidMask   = 0xFFFFFFULL << 8;

constexpr uint64_t kItirPsShift  = 2u;
constexpr uint64_t kItirPsMask   = 0x3FULL << 2;
constexpr uint64_t kItirKeyShift = 8u;
constexpr uint64_t kItirKeyMask  = 0xFFFFFFULL << 8;

// Protection Key Register (PKR[0..15]) fields (Intel IA-64 SDM Vol. 2)
constexpr uint64_t kPkrValid     = 1ULL << 0; // entry valid
constexpr uint64_t kPkrWd        = 1ULL << 1; // write disable
constexpr uint64_t kPkrRd        = 1ULL << 2; // read disable
constexpr uint64_t kPkrXd        = 1ULL << 3; // execute disable
constexpr uint64_t kPkrKeyShift  = 8u;
constexpr uint64_t kPkrKeyMask   = 0xFFFFFFULL << 8;

// Control register numbers (cr0..cr127)
constexpr uint8_t kCrDcr  = 0;
constexpr uint8_t kCrItm  = 1;
constexpr uint8_t kCrIva  = 2;
constexpr uint8_t kCrPta  = 8;
constexpr uint8_t kCrIpsr = 16;
constexpr uint8_t kCrIsr  = 17;
constexpr uint8_t kCrIip  = 19;
constexpr uint8_t kCrIfa  = 20;
constexpr uint8_t kCrItir = 21;
constexpr uint8_t kCrIipa = 22;
constexpr uint8_t kCrIfs  = 23;
constexpr uint8_t kCrIim  = 24;
constexpr uint8_t kCrIha  = 25;
constexpr uint8_t kCrLid  = 64;
constexpr uint8_t kCrIvr  = 65;
constexpr uint8_t kCrTpr  = 66;
constexpr uint8_t kCrEoi  = 67;
constexpr uint8_t kCrIrr0 = 68;
constexpr uint8_t kCrIrr1 = 69;
constexpr uint8_t kCrIrr2 = 70;
constexpr uint8_t kCrIrr3 = 71;
constexpr uint8_t kCrItv  = 72;
constexpr uint8_t kCrPmv  = 73;
constexpr uint8_t kCrCmcv = 74;
constexpr uint8_t kCrLrr0 = 80;
constexpr uint8_t kCrLrr1 = 81;

// Application register numbers
constexpr uint8_t kArK0       = 0;
constexpr uint8_t kArK7       = 7;
constexpr uint8_t kArRsc      = 16;
constexpr uint8_t kArBsp      = 17;
constexpr uint8_t kArBspstore = 18;
constexpr uint8_t kArRnat     = 19;
constexpr uint8_t kArUnat     = 36;
constexpr uint8_t kArFpsr     = 40;
constexpr uint8_t kArItc      = 44;
constexpr uint8_t kArPfs      = 64;
constexpr uint8_t kArLc       = 65;
constexpr uint8_t kArEc       = 66;

// Spurious interrupt vector in cr.ivr / vhpi
constexpr uint8_t kSpuriousVec = 0x0Fu;

// ============================================================================
// Architected Intel VT-i Virtual Processor Descriptor (VPD, 64 KiB aligned)
// Layout matches the Intel Itanium Architecture VT-i Specification.
// ============================================================================
constexpr size_t   kVpdSize        = 65536u;
constexpr size_t   kVpdAlign       = 65536u;

// Per-vCPU Hardware Long-Format Shadow VHPT (64 KiB = 2048 x 32-byte entries, ps=16)
constexpr size_t   kShadowVhptSize = 65536u;
constexpr uint8_t  kShadowVhptPs   = 16u;
constexpr uint64_t kShadowVhptVa   = 0xFF00000000000000ULL; // Reserved VMM Region-7 VA pinned in dtr[7]

struct alignas(65536) Vpd {
    uint64_t vhpi;                  // 0x0000: Virtual Highest Priority Interrupt
    uint64_t vac;                   // 0x0008: Virtualization Architecture Controls
    uint64_t vdc;                   // 0x0010: Virtualization Disable Controls
    uint64_t virt_env_vaddr;        // 0x0018: Virtual Environment address
    uint64_t rsvd0[60];             // 0x0020..0x01FF
    uint64_t vpsr;                  // 0x0200: Virtual PSR
    uint64_t vnat;                  // 0x0208: NaT bits for vgr[0..15]
    uint64_t vbnat;                 // 0x0210: NaT bits for vbgr[0..15]
    uint64_t vcpuid[5];             // 0x0218..0x023F: virtual CPUID[0..4]
    uint64_t vgr[16];               // 0x0240..0x02BF: bank-1 r16..r31
    uint64_t vbgr[16];              // 0x02C0..0x033F: bank-0 r16..r31
    uint64_t vcr[128];              // 0x0340..0x073F: virtual CR0..CR127
    uint64_t vrr[8];                // 0x0740..0x077F: virtual RR0..RR7 (VMM cached)
    uint64_t rsvd1[272];            // 0x0780..0x0FFF: reserved / VMM scratch
    uint8_t  pal_priv[0xF000];      // 0x1000..0xFFFF: PAL hardware-private VP state
};

static_assert(sizeof(Vpd) == kVpdSize, "Vpd must be 64 KiB");
static_assert(offsetof(Vpd, vhpi) == 0x0000u);
static_assert(offsetof(Vpd, vac) == 0x0008u);
static_assert(offsetof(Vpd, vdc) == 0x0010u);
static_assert(offsetof(Vpd, vpsr) == 0x0200u);
static_assert(offsetof(Vpd, vcpuid) == 0x0218u);
static_assert(offsetof(Vpd, vgr) == 0x0240u);
static_assert(offsetof(Vpd, vbgr) == 0x02C0u);
static_assert(offsetof(Vpd, vcr) == 0x0340u);
static_assert(offsetof(Vpd, vrr) == 0x0740u);
static_assert(offsetof(Vpd, pal_priv) == 0x1000u);

// Standard IA-64 guest physical address space bitmask (strip UC bit 63, keep 50-bit physical)
constexpr uint64_t kPhysAddrMask = 0x0003FFFFFFFFFFFFULL;
constexpr uint64_t kPhysUcBit    = 1ULL << 63;

// Advance (iip, ipsr.ri) by one instruction slot (0->1->2->(iip+16, 0)).
inline void advance_slot(uint64_t& iip, uint64_t& psr) {
    const uint64_t ri = (psr >> kPsrRiShift) & 3ULL;
    if (ri < 2ULL) {
        psr = (psr & ~kPsrRiMask) | ((ri + 1ULL) << kPsrRiShift);
    } else {
        psr &= ~kPsrRiMask;
        iip += 16ULL;
    }
}

} // namespace hw::ia64_vti
