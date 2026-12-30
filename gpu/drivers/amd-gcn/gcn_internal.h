// Shared AMD Radeon GCN (GFX6 SI / GFX7 CIK / GFX8 VI / GFX9 wave64) internal structures, ISA & PM4 helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/drm.h"
#include "core/pipe.h"
#include "core/vec.h"
#include "core/shader/ir.h"
#include "core/util/range_heap.h"
#include "drivers/common/gpu_util.h"
#include "drivers/common/pm4.h"
#include "drivers/fb_drv.h"

namespace fb::gcn {

// --- GCN Architecture Generation ---
enum class GcnGen : uint8_t {
    kSi  = 0, // GFX6: Southern Islands (DCE6)
    kCik = 1, // GFX7: Sea Islands / CIK (DCE8) - Bonaire, Hawaii, Kabini, Kaveri, Mullins
    kVi  = 2, // GFX8: Volcanic Islands / VI (DCE10-11) - Tonga, Fiji, Polaris, Carrizo, Stoney
    kGfx9 = 3, // Vega wave64 ISA for Renoir, independent of the SI-VI device driver
};

// --- MMIO Register Byte Offsets (BAR5 on CIK/VI, BAR2 on SI) ---
constexpr uintptr_t kRegVgaRenderControl        = 0x0300;
constexpr uintptr_t kRegVgaHdpControl           = 0x0328;
constexpr uintptr_t kRegD1VgaControl            = 0x0330;
constexpr uintptr_t kRegMcVmFbLocation          = 0x2024;
constexpr uintptr_t kRegMcVmSysAperLow          = 0x2034;
constexpr uintptr_t kRegMcVmSysAperHigh         = 0x2038;
constexpr uintptr_t kRegMcVmSysAperDefault      = 0x203C;
constexpr uintptr_t kRegMcVmAgpTop              = 0x2028; // 4 MiB units
constexpr uintptr_t kRegMcVmAgpBot              = 0x202C;
constexpr uintptr_t kRegMcVmAgpBase             = 0x2030;
constexpr uintptr_t kRegSrbmGfxCntl             = 0x0E44; // PIPEID, MEID, VMID bits 7:4, QUEUEID
constexpr uintptr_t kRegShMemBases              = 0x8C28;
constexpr uintptr_t kRegShMemApe1Base           = 0x8C2C;
constexpr uintptr_t kRegShMemApe1Limit          = 0x8C30;
constexpr uintptr_t kRegShMemConfig             = 0x8C34;
constexpr uintptr_t kRegMcVmMxL1TlbCntl         = 0x2064;
// VM context 0 serves as the GART (gmc_6_0_d.h, gmc_7_1_d.h, gmc_8_1_d.h)
constexpr uintptr_t kRegVmL2Cntl                = 0x1400;
constexpr uintptr_t kRegVmL2Cntl2               = 0x1404;
constexpr uintptr_t kRegVmL2Cntl3               = 0x1408;
constexpr uintptr_t kRegVmContext0Cntl          = 0x1410;
constexpr uintptr_t kRegVmContext0Cntl2         = 0x1430;
constexpr uintptr_t kRegVmInvalidateRequest     = 0x1478;
constexpr uintptr_t kRegVmContext0FaultDefault  = 0x1518;
constexpr uintptr_t kRegVmContext0PtBase        = 0x153C;
constexpr uintptr_t kRegVmContext0PtStart       = 0x155C;
constexpr uintptr_t kRegVmContext0PtEnd         = 0x157C;
constexpr uintptr_t kRegVmL2Cntl4               = 0x15E0; // VI
constexpr uint64_t  kGcnPteSys                  = 0x67u;  // VALID | SYSTEM | SNOOPED | READABLE | WRITEABLE
constexpr uintptr_t kRegHdpNonsurfaceBase       = 0x2C04;
constexpr uintptr_t kRegHdpMemCoherencyFlush    = 0x5480;
constexpr uintptr_t kRegHdpRegCoherencyFlush    = 0x54A0;

// DCE6 / DCE8 / DCE10-11 DDC GPIO Bit-Bang Registers (DDC1..DDC6, stride 0x10)
constexpr uintptr_t kRegDcGpioDdc1MaskDce68     = 0x6530;  // 0x194C * 4 (DCE6 / DCE8)
constexpr uintptr_t kRegDcGpioDdc1MaskDce10     = 0x121A0; // 0x4868 * 4 (DCE10 / DCE11)
constexpr uintptr_t kDdcRegOffA                 = 0x0004;
constexpr uintptr_t kDdcRegOffEn                = 0x0008;
constexpr uintptr_t kDdcRegOffY                 = 0x000C;
constexpr uintptr_t kDdcPortStride              = 0x0010;
constexpr uint32_t  kMaxDdcPorts                = 6u;
constexpr uint32_t  kDdcClkBit                  = 1u << 0;
constexpr uint32_t  kDdcDataBit                 = 1u << 8;

// DCE6 / DCE8 / DCE10-11 Display Engine per-pipe register byte offsets (CRTC0..5)
constexpr uint32_t  kMaxDcePipes                = 6u;
constexpr uintptr_t kDcePipeOffsetsDce68[kMaxDcePipes] = {
    0x0000, 0x0C00, 0x9800, 0xA400, 0xB000, 0xBC00
};
constexpr uintptr_t kDcePipeOffsetsDce10[kMaxDcePipes] = {
    0x0000, 0x0800, 0x1000, 0x9800, 0xA000, 0xA800
};
constexpr uintptr_t kDceVgaControlRegs[kMaxDcePipes] = {
    0x0330, 0x0338, 0x03E0, 0x03E4, 0x03E8, 0x03EC
};

constexpr uintptr_t kRegGrphEnable              = 0x6800;
constexpr uintptr_t kRegGrphControl             = 0x6804;
constexpr uintptr_t kRegGrphSwapCntl            = 0x680C;
constexpr uintptr_t kRegGrphPrimaryAddr         = 0x6810;
constexpr uintptr_t kRegGrphSecondaryAddr       = 0x6814;
constexpr uintptr_t kRegGrphPitch               = 0x6818;
constexpr uintptr_t kRegGrphPrimaryAddrHi       = 0x681C;
constexpr uintptr_t kRegGrphSecondaryAddrHi     = 0x6820;
constexpr uintptr_t kRegGrphSurfOffX            = 0x6824;
constexpr uintptr_t kRegGrphSurfOffY            = 0x6828;
constexpr uintptr_t kRegGrphXStart              = 0x682C;
constexpr uintptr_t kRegGrphYStart              = 0x6830;
constexpr uintptr_t kRegGrphXEnd                = 0x6834;
constexpr uint32_t  kGrphSurfaceUpdatePending   = 1u << 2; // GRPH_UPDATE (bit 8 is SURFACE_XDMA_PENDING_ENABLE)
constexpr uintptr_t kRegGrphYEnd                = 0x6838;
constexpr uintptr_t kRegGrphUpdate              = 0x6844;
constexpr uintptr_t kRegGrphFlipControl         = 0x6848;

constexpr uintptr_t kRegCurControl              = 0x6998;
constexpr uintptr_t kRegCurSurfaceAddr          = 0x699C;
constexpr uintptr_t kRegCurSize                 = 0x69A0;
constexpr uintptr_t kRegCurSurfaceAddrHi        = 0x69A4;
constexpr uintptr_t kRegCurPosition             = 0x69A8;
constexpr uintptr_t kRegCurHotSpot              = 0x69AC;
constexpr uintptr_t kRegCurUpdate               = 0x69B8; // 0x1A6E * 4
constexpr uintptr_t kRegAlphaControl            = 0x6AF0; // 0x1ABC * 4

constexpr uintptr_t kRegLbDataFormat            = 0x6B00; // 0x1AC0 * 4
constexpr uintptr_t kRegDesktopHeightSi         = 0x6B04; // 0x1AC1 * 4 (DCE6)
constexpr uintptr_t kRegLbDesktopHeight         = 0x6B0C; // 0x1AC3 * 4 (DCE8 / DCE10-11)
constexpr uintptr_t kRegSclMode                 = 0x6D08; // 0x1B42 * 4
constexpr uintptr_t kRegSclBypassControl        = 0x6D14; // 0x1B45 * 4
constexpr uintptr_t kRegSclUpdate               = 0x6D44; // 0x1B51 * 4
constexpr uintptr_t kRegViewportStart           = 0x6D70; // 0x1B5C * 4
constexpr uintptr_t kRegViewportSize            = 0x6D74; // 0x1B5D * 4

constexpr uintptr_t kRegCrtcHTotal              = 0x6E00; // 0x1B80 * 4
constexpr uintptr_t kRegCrtcHBlankStartEnd      = 0x6E04; // 0x1B81 * 4
constexpr uintptr_t kRegCrtcHSyncA              = 0x6E08; // 0x1B82 * 4
constexpr uintptr_t kRegCrtcHSyncACntl          = 0x6E0C; // 0x1B83 * 4
constexpr uintptr_t kRegCrtcVTotal              = 0x6E1C; // 0x1B87 * 4
constexpr uintptr_t kRegCrtcVBlankStartEnd      = 0x6E34; // 0x1B8D * 4
constexpr uintptr_t kRegCrtcVSyncA              = 0x6E38; // 0x1B8E * 4
constexpr uintptr_t kRegCrtcVSyncACntl          = 0x6E3C; // 0x1B8F * 4
constexpr uintptr_t kRegCrtcControl             = 0x6E70; // 0x1B9C * 4
constexpr uintptr_t kRegCrtcBlankControl        = 0x6E74; // 0x1B9D * 4
constexpr uintptr_t kRegCrtcInterlaceCntl       = 0x6E78; // 0x1B9E * 4
constexpr uintptr_t kRegCrtcStatus              = 0x6E8C; // 0x1BA3 * 4
constexpr uintptr_t kRegCrtcStatusPosition      = 0x6E90; // 0x1BA4 * 4
constexpr uintptr_t kRegCrtcUpdateLock          = 0x6ED4; // 0x1BB5 * 4
constexpr uintptr_t kRegCrtcMasterUpdateLock    = 0x6EF4; // 0x1BBD * 4
constexpr uintptr_t kRegCrtcMasterUpdateMode    = 0x6EF8; // 0x1BBE * 4

// GRBM & Command Processor (CP)
constexpr uintptr_t kRegGrbmStatus              = 0x8010;
constexpr uintptr_t kRegGrbmSoftReset           = 0x8020;
constexpr uintptr_t kRegCpStat                  = 0x8680;
constexpr uintptr_t kRegSiCpMeCntl              = 0x86D8;
constexpr uintptr_t kRegCpRb0Rptr               = 0x8700;
constexpr uintptr_t kRegCpRb0Base               = 0xC100;
constexpr uintptr_t kRegCpRb0Cntl               = 0xC104;
constexpr uintptr_t kRegCpRb0RptrWr             = 0xC108;
constexpr uintptr_t kRegCpRb0RptrAddr           = 0xC10C;
constexpr uintptr_t kRegCpRb0RptrAddrHi         = 0xC110;
constexpr uintptr_t kRegCpRb0Wptr               = 0xC114;
constexpr uintptr_t kRegCpRbVmid                = 0xC144;
constexpr uintptr_t kRegCpPfpUcodeAddr          = 0xC150;
constexpr uintptr_t kRegCpPfpUcodeData          = 0xC154;
constexpr uintptr_t kRegCpMeRamRaddr            = 0xC158;
constexpr uintptr_t kRegCpMeRamWaddr            = 0xC15C;
constexpr uintptr_t kRegCpMeRamData             = 0xC160;
constexpr uintptr_t kRegCpCeUcodeAddr           = 0xC168;
constexpr uintptr_t kRegCpCeUcodeData           = 0xC16C;
constexpr uintptr_t kRegScratchUmsk             = 0x8500;
constexpr uintptr_t kRegCpSemWaitTimer          = 0x85BC;
constexpr uintptr_t kRegCpSemIncompleteTimer    = 0x85C8;
constexpr uintptr_t kRegCpRbWptrDelay           = 0x8704;
constexpr uintptr_t kRegCikCpMeCntl             = 0x86D8;
constexpr uintptr_t kRegCpMeqThresholds         = 0xC1E8;
constexpr uintptr_t kRegCpDebug                 = 0xC1FC;
constexpr uintptr_t kRegCpIntCntlRing0          = 0xC1A8;
constexpr uintptr_t kRegCpMecCntl               = 0x8234;
constexpr uintptr_t kRegCpMecMe1UcodeAddr       = 0xC194;
constexpr uintptr_t kRegCpMecMe1UcodeData       = 0xC198;
constexpr uintptr_t kRegCpMecMe2UcodeAddr       = 0xC19C;
constexpr uintptr_t kRegCpMecMe2UcodeData       = 0xC1A0;
constexpr uintptr_t kRegSiRlcUcodeAddr          = 0xC32C;
constexpr uintptr_t kRegSiRlcUcodeData          = 0xC330;

// Interrupt Handler (IH) Ring Registers (SI / CIK / VI)
constexpr uintptr_t kRegIhRbCntl                = 0x3E00;
constexpr uintptr_t kRegIhRbBase                = 0x3E04;
constexpr uintptr_t kRegIhRbRptr                = 0x3E08;
constexpr uintptr_t kRegIhRbWptr                = 0x3E0C;
constexpr uintptr_t kRegIhRbWptrAddrHi          = 0x3E10;
constexpr uintptr_t kRegIhRbWptrAddrLo          = 0x3E14;
constexpr uintptr_t kRegIhCntl                  = 0x3E18;
constexpr uintptr_t kRegInterruptCntl           = 0x5468;
constexpr uintptr_t kRegInterruptCntl2          = 0x546C;

constexpr uint32_t  kCpHaltMask                 = (1u << 24) | (1u << 26) | (1u << 28);

// Config / UConfig Registers
constexpr uint32_t  kCfgSiVgtPrimitiveType      = 0x08958u;
constexpr uint32_t  kUcfgCikVgtPrimitiveType    = 0x30908u;

// SH Registers (SET_SH_REG base 0x0B000; LO/HI/RSRC1/RSRC2 are consecutive)
constexpr uint32_t  kShSpiPgmRsrc3Ps            = 0x0B01Cu;
constexpr uint32_t  kShSpiPgmLoPs               = 0x0B020u;
constexpr uint32_t  kShSpiUserDataPs0           = 0x0B030u;

constexpr uint32_t  kShSpiPgmRsrc3Vs            = 0x0B118u;
constexpr uint32_t  kShSpiPgmLoVs               = 0x0B120u;
constexpr uint32_t  kShSpiUserDataVs0           = 0x0B130u;
constexpr uint32_t  kShSpiPgmRsrc3Gs            = 0x0B21Cu; // CIK+
constexpr uint32_t  kShSpiPgmLoGs               = 0x0B220u; // then HI, RSRC1, RSRC2
constexpr uint32_t  kShSpiUserDataGs0           = 0x0B230u;
constexpr uint32_t  kShSpiPgmRsrc3Es            = 0x0B31Cu; // CIK+
constexpr uint32_t  kShSpiPgmLoEs               = 0x0B320u;
constexpr uint32_t  kShSpiUserDataEs0           = 0x0B330u;
constexpr uint32_t  kShSpiPgmRsrc3Hs            = 0x0B41Cu; // CIK+: WAVE_LIMIT, LOCK_LOW_THRESHOLD
constexpr uint32_t  kShSpiPgmLoHs               = 0x0B420u;
constexpr uint32_t  kShSpiUserDataHs0           = 0x0B430u;
constexpr uint32_t  kShSpiPgmRsrc3Ls            = 0x0B51Cu; // CIK+
constexpr uint32_t  kShSpiPgmLoLs               = 0x0B520u;
constexpr uint32_t  kShSpiPgmRsrc2Ls            = 0x0B52Cu;
constexpr uint32_t  kShSpiUserDataLs0           = 0x0B530u;
// Tessellation (radeonsi GFX6-8: LS, HS, the TES as VS or ES; the TF and offchip rings)
constexpr uint32_t  kCtxVgtHosMaxTessLevel      = 0x28A18u; // then MIN
constexpr uint32_t  kCtxVgtLsHsConfig           = 0x28B58u;
constexpr uint32_t  kCtxVgtTfParam              = 0x28B6Cu;
constexpr uint32_t  kCfgVgtTfRingSizeSi         = 0x08988u;
constexpr uint32_t  kCfgVgtHsOffchipParamSi     = 0x089B0u;
constexpr uint32_t  kCfgVgtTfMemoryBaseSi       = 0x089B8u;
constexpr uint32_t  kUcVgtTfRingSize            = 0x30938u; // then HS_OFFCHIP_PARAM, TF_MEMORY_BASE
// Legacy geometry pipeline (radeonsi si_shader_gs_legacy / si_update_gs_ring_buffers)
constexpr uint32_t  kCtxVgtGsMode               = 0x28A40u;
constexpr uint32_t  kCtxVgtGsPerEs              = 0x28A54u; // then ES_PER_GS, GS_PER_VS
constexpr uint32_t  kCtxVgtGsvsRingOffset1      = 0x28A60u; // then _2, _3
constexpr uint32_t  kCtxVgtGsOutPrimType        = 0x28A6Cu;
constexpr uint32_t  kCtxVgtEsgsRingItemsize     = 0x28AACu;
constexpr uint32_t  kCtxVgtGsvsRingItemsize     = 0x28AB0u;
constexpr uint32_t  kCtxVgtGsMaxVertOut         = 0x28B38u;
constexpr uint32_t  kCtxVgtGsVertItemsize       = 0x28B5Cu; // then _1.._3
constexpr uint32_t  kCtxVgtGsInstanceCnt        = 0x28B90u;
constexpr uint32_t  kCfgVgtEsgsRingSizeSi       = 0x088C8u; // SI config, then GSVS; CIK / VI uconfig:
constexpr uint32_t  kUcVgtEsgsRingSize          = 0x30900u;
constexpr uint32_t  kEventVsPartialFlush        = 15u;      // EVENT_INDEX 4
constexpr uint32_t  kEventVgtFlush              = 36u;

// Compute SH registers (gfx6.json / gfx8.json)
constexpr uint32_t  kShComputeNumThreadX        = 0x0B81Cu; // X, Y, Z consecutive
constexpr uint32_t  kShComputePgmLo             = 0x0B830u; // LO, HI
constexpr uint32_t  kShComputePgmRsrc1          = 0x0B848u; // RSRC1, RSRC2
constexpr uint32_t  kShComputeResourceLimits    = 0x0B854u;
constexpr uint32_t  kShComputeStaticThreadMgmtSe0 = 0x0B858u; // SE0, SE1
constexpr uint32_t  kShComputeTmpringSize       = 0x0B860u;
constexpr uint32_t  kShComputeStaticThreadMgmtSe2 = 0x0B864u; // SE2, SE3 (CIK / VI)
constexpr uint32_t  kShComputeUserData0         = 0x0B900u;

// Context Registers (SET_CONTEXT_REG base 0x28000)
constexpr uint32_t  kCtxDbRenderControl         = 0x28000u;
constexpr uint32_t  kCtxDbCountControl          = 0x28004u;
constexpr uint32_t  kCtxDbDepthView             = 0x28008u;
constexpr uint32_t  kCtxDbRenderOverride        = 0x2800Cu;
constexpr uint32_t  kCtxPaScScreenScissorTl     = 0x28030u;
constexpr uint32_t  kCtxPaScScreenScissorBr     = 0x28034u;
constexpr uint32_t  kCtxDbZInfo                 = 0x28040u;
constexpr uint32_t  kCtxDbStencilInfo           = 0x28044u;
constexpr uint32_t  kCtxDbZReadBase             = 0x28048u;
constexpr uint32_t  kCtxDbStencilReadBase       = 0x2804Cu;
constexpr uint32_t  kCtxDbZWriteBase            = 0x28050u;
constexpr uint32_t  kCtxDbStencilWriteBase      = 0x28054u;
constexpr uint32_t  kCtxDbDepthSize             = 0x28058u;
constexpr uint32_t  kCtxDbDepthSlice            = 0x2805Cu;

constexpr uint32_t  kCtxPaScWindowOffset        = 0x28200u;
constexpr uint32_t  kCtxPaScWindowScissorTl     = 0x28204u;
constexpr uint32_t  kCtxPaScWindowScissorBr     = 0x28208u;
constexpr uint32_t  kCtxPaScCliprectRule        = 0x2820Cu;
constexpr uint32_t  kCtxPaScEdgerule            = 0x28230u;
constexpr uint32_t  kCtxPaSuHwScreenOffset      = 0x28234u;
constexpr uint32_t  kCtxCbTargetMask            = 0x28238u;
constexpr uint32_t  kCtxCbShaderMask            = 0x2823Cu;
constexpr uint32_t  kCtxPaScGenericScissorTl    = 0x28240u;
constexpr uint32_t  kCtxPaScGenericScissorBr    = 0x28244u;
constexpr uint32_t  kCtxPaScVportScissor0Tl     = 0x28250u;
constexpr uint32_t  kCtxPaScVportScissor0Br     = 0x28254u;
constexpr uint32_t  kCtxPaScVportZmin0          = 0x282D0u;
constexpr uint32_t  kCtxPaScVportZmax0          = 0x282D4u;

constexpr uint32_t  kCtxVgtMaxVtxIndx           = 0x28400u;
constexpr uint32_t  kCtxVgtMinVtxIndx           = 0x28404u;
constexpr uint32_t  kCtxVgtIndxOffset           = 0x28408u;
constexpr uint32_t  kCtxVgtMultiPrimIbResetIndx = 0x2840Cu;
constexpr uint32_t  kCtxCbBlendRed              = 0x28414u;
constexpr uint32_t  kCtxDbStencilControl        = 0x2842Cu;
constexpr uint32_t  kCtxDbStencilRefMask        = 0x28430u;
constexpr uint32_t  kCtxDbStencilRefMaskBf      = 0x28434u;
constexpr uint32_t  kCtxPaClVportXscale0        = 0x2843Cu;
constexpr uint32_t  kCtxPaClVportXoffset0       = 0x28440u;
constexpr uint32_t  kCtxPaClVportYscale0        = 0x28444u;
constexpr uint32_t  kCtxPaClVportYoffset0       = 0x28448u;
constexpr uint32_t  kCtxPaClVportZscale0        = 0x2844Cu;
constexpr uint32_t  kCtxPaClVportZoffset0       = 0x28450u;
constexpr uint32_t  kCtxVgtMultiPrimIbResetEn   = 0x28A94u;
constexpr uint32_t  kCtxPaSuPolyOffsetDbFmtCntl = 0x28B78u;
constexpr uint32_t  kCtxPaSuPolyOffsetClamp     = 0x28B7Cu;
constexpr uint32_t  kCtxPaSuPolyOffsetFrontScale  = 0x28B80u;
constexpr uint32_t  kCtxPaSuPolyOffsetFrontOffset = 0x28B84u;
constexpr uint32_t  kCtxPaSuPolyOffsetBackScale   = 0x28B88u;
constexpr uint32_t  kCtxPaSuPolyOffsetBackOffset  = 0x28B8Cu;

constexpr uint32_t  kCtxSpiPsInputCntl0         = 0x28644u;
constexpr uint32_t  kCtxSpiVsOutConfig          = 0x286C4u;
constexpr uint32_t  kCtxSpiPsInputEna           = 0x286CCu;
constexpr uint32_t  kCtxSpiPsInputAddr          = 0x286D0u;
constexpr uint32_t  kCtxSpiPsInControl          = 0x286D8u;
constexpr uint32_t  kCtxSpiBarycCntl            = 0x286E0u;
constexpr uint32_t  kCtxSpiTmpringSize          = 0x286E8u; // WAVES [11:0], WAVESIZE [24:12] in 1 KiB units
constexpr uint32_t  kCtxSpiShaderPosFormat      = 0x2870Cu;
constexpr uint32_t  kCtxSpiShaderZFormat        = 0x28710u;
constexpr uint32_t  kCtxSpiShaderColFormat      = 0x28714u;
constexpr uint32_t  kCtxCbBlend0Control         = 0x28780u;
constexpr uint32_t  kCtxDbDepthControl          = 0x28800u;
constexpr uint32_t  kCtxCbColorControl          = 0x28808u;
constexpr uint32_t  kCtxSxMrt0BlendOpt          = 0x28760u; // GFX8.1 RB+ (Stoney)
constexpr uint32_t  kCtxPaClClipCntl            = 0x28810u;
constexpr uint32_t  kCtxPaSuScModeCntl          = 0x28814u;
constexpr uint32_t  kCtxPaClVteCntl             = 0x28818u;
constexpr uint32_t  kCtxPaSuVtxCntl             = 0x28BE4u;

constexpr uint32_t  kCtxDbEqaa                  = 0x28804u;
constexpr uint32_t  kCtxDbShaderControl         = 0x2880Cu;
constexpr uint32_t  kCtxPaClVsOutCntl           = 0x2881Cu;
constexpr uint32_t  kCtxPaScModeCntl0           = 0x28A48u;
constexpr uint32_t  kCtxPaSuPointSize           = 0x28A00u;
constexpr uint32_t  kCtxPaSuPointMinmax         = 0x28A04u;
constexpr uint32_t  kCtxPaSuLineCntl            = 0x28A08u;
constexpr uint32_t  kCtxPaScLineStipple         = 0x28A0Cu;
constexpr uint32_t  kCtxSpiInterpControl0       = 0x286D4u;
constexpr uint32_t  kCtxIaMultiVgtParam         = 0x28AA8u;
constexpr float     kGcnMaxPointSize            = 2048.0f;  // point sizes and line widths (radeonsi)
constexpr uint32_t  kCtxPaScModeCntl1           = 0x28A4Cu;
constexpr uint32_t  kCtxVgtPrimitiveIdEn        = 0x28A84u;
constexpr uint32_t  kCtxVgtShaderStagesEn       = 0x28B54u;
constexpr uint32_t  kCtxPaScAaConfig            = 0x28BE0u;
constexpr uint32_t  kCtxPaScAaMaskX0Y0X1Y0      = 0x28C38u;
constexpr uint32_t  kCtxPaScAaMaskX0Y1X1Y1      = 0x28C3Cu;
constexpr uint32_t  kCtxVgtVertexReuseBlockCntl = 0x28C58u;
constexpr uint32_t  kCtxVgtOutDeallocCntl       = 0x28C5Cu;
constexpr uint32_t  kCtxCbColor0Base            = 0x28C60u;
constexpr uint32_t  kCtxCbColor0Pitch           = 0x28C64u;
constexpr uint32_t  kCtxCbColor0Slice           = 0x28C68u;
constexpr uint32_t  kCtxCbColor0View            = 0x28C6Cu;
constexpr uint32_t  kCtxCbColor0Info            = 0x28C70u;
constexpr uint32_t  kCtxCbColor0Attrib          = 0x28C74u;
constexpr uint32_t  kCtxCbColorStride           = 0x3Cu;

// Coherency bits for SURFACE_SYNC / ACQUIRE_MEM
constexpr uint32_t  kCoherTcActionEna           = 1u << 23;
constexpr uint32_t  kCoherTcl1ActionEna         = 1u << 22;
constexpr uint32_t  kCoherCbActionEna           = 1u << 25;
constexpr uint32_t  kCoherDbActionEna           = 1u << 26;
constexpr uint32_t  kCoherShKcActionEna         = 1u << 27;
constexpr uint32_t  kCoherShIcActionEna         = 1u << 29;
constexpr uint32_t  kCoherCb0DestBaseEna        = 1u << 6;
constexpr uint32_t  kCoherDbDestBaseEna         = 1u << 14;
constexpr uint32_t  kCoherTcWbActionEna         = 1u << 18; // VI: L2 write back (TC_ACTION_ENA alone invalidates)
constexpr uint32_t  kCoherAll                   = kCoherTcActionEna | kCoherTcl1ActionEna |
                                                  kCoherCbActionEna | kCoherDbActionEna |
                                                  kCoherShKcActionEna | kCoherShIcActionEna |
                                                  kCoherCb0DestBaseEna | kCoherDbDestBaseEna;

// EOP Event Types & Extra PM4 Opcodes
constexpr uint32_t  kEventBottomOfPipeTs        = 40u;
constexpr uint32_t  kEventCacheFlushAndInvTs    = 0x14u; // CB and DB flushed and invalidated at the end of the pipe
constexpr uint32_t  kEventIdxEop                = 5u;
constexpr uint32_t  kEopTcWbActionEn            = 1u << 15; // GFX8: write back L2
constexpr uint32_t  kEopTcl1ActionEn            = 1u << 16;
constexpr uint32_t  kEopTcActionEn              = 1u << 17;
constexpr uint32_t  kEventZpassDone             = 21u; // EVENT_INDEX 1: each RB writes its 64-bit sample count
constexpr uint32_t  kPm4DrawIndex2              = 0x27u;
// Stream output (legacy, GFX6-8): VGT counts what fits, the VS stores
constexpr uint32_t  kEventSoVgtStreamoutFlush   = 31u;
constexpr uint32_t  kEventPipelineStatStart     = 25u; // the statistics counters count (EVENT_INDEX 0)
constexpr uint32_t  kEventSamplePipelineStat    = 30u; // EVENT_INDEX 2: the 11 64-bit statistics counters
constexpr uint32_t  kEventSampleStreamoutStats  = 32u; // EVENT_INDEX 3: stream 0 {storage needed, written}
constexpr uint32_t  kPm4StrmoutBufferUpdate     = 0x34u;
constexpr uint32_t  kCtxTaBcBaseAddr            = 0x28080u; // _HI at 0x28084 from CIK
constexpr uint32_t  kUcTaCsBcBaseAddr           = 0x30E00u; // CIK / VI, _HI at 0x30E04; SI config 0x0950C
constexpr uint32_t  kCfgTaCsBcBaseAddrSi        = 0x0950Cu;
constexpr uint32_t  kGcnMaxBorders              = 4096u;    // BORDER_COLOR_PTR, 12 bits
constexpr uint32_t  kCfgCpStrmoutCntlSi         = 0x084FCu; // SI config register, CIK / VI 0x300FC uconfig
constexpr uint32_t  kUcCpStrmoutCntl            = 0x300FCu;
constexpr uint32_t  kCtxVgtStrmoutBufferSize0   = 0x28AD0u; // then VTX_STRIDE_0, 16 bytes per buffer
constexpr uint32_t  kCtxVgtStrmoutConfig        = 0x28B94u; // then VGT_STRMOUT_BUFFER_CONFIG
constexpr uint32_t  kPm4WriteData               = 0x37u;
constexpr uint32_t  kPm4DispatchDirect          = 0x15u;
constexpr uint32_t  kPm4DispatchIndirect        = 0x16u;
constexpr uint32_t  kPm4PfpSyncMe               = 0x42u;
constexpr uint32_t  kPm4ShaderTypeCompute       = 1u << 1; // type 3 header SHADER_TYPE of compute packets
constexpr uint32_t  kEventCsPartialFlush        = 7u;
constexpr uint32_t  kEventFlushAndInvCbMeta     = 46u; // EVENT_INDEX 0
constexpr uint32_t  kEventFlushAndInvDbMeta     = 44u; // EVENT_INDEX 0

// VGT Primitive Types
constexpr uint32_t  kVgtPrimPointList           = 1u;
constexpr uint32_t  kVgtPrimLineList            = 2u;
constexpr uint32_t  kVgtPrimLineStrip           = 3u;
constexpr uint32_t  kVgtPrimTriList             = 4u;
constexpr uint32_t  kVgtPrimTriFan              = 5u;
constexpr uint32_t  kVgtPrimTriStrip            = 6u;
constexpr uint32_t  kVgtPrimLineListAdj         = 10u;
constexpr uint32_t  kVgtPrimLineStripAdj        = 11u;
constexpr uint32_t  kVgtPrimTriListAdj          = 12u;
constexpr uint32_t  kVgtPrimTriStripAdj         = 13u;
constexpr uint32_t  kVgtPrimLineLoop            = 18u;
constexpr uint32_t  kVgtPrimQuadList            = 19u;
constexpr uint32_t  kVgtPrimQuadStrip           = 20u;
constexpr uint32_t  kVgtPrimPolygon             = 21u;
constexpr uint32_t  kVgtPrimPatch               = 9u;

// GCN CB / Texture / Buffer Data Formats
constexpr uint32_t  kGcnCbFmt8                  = 1u;
constexpr uint32_t  kGcnCbFmt16                 = 2u;
constexpr uint32_t  kGcnCbFmt8_8                = 3u;
constexpr uint32_t  kGcnCbFmt32                 = 4u;
constexpr uint32_t  kGcnCbFmt16_16              = 5u;
constexpr uint32_t  kGcnCbFmt10_11_11           = 6u;
constexpr uint32_t  kGcnCbFmt2_10_10_10         = 9u; // 8 is COLOR_10_10_10_2
constexpr uint32_t  kGcnCbFmt8_8_8_8            = 10u;
constexpr uint32_t  kGcnCbFmt32_32              = 11u;
constexpr uint32_t  kGcnCbFmt16_16_16_16        = 12u;
constexpr uint32_t  kGcnCbFmt5_6_5              = 16u;
constexpr uint32_t  kGcnCbFmt1_5_5_5            = 17u;
constexpr uint32_t  kGcnCbFmt4_4_4_4            = 19u;
constexpr uint32_t  kGcnCbFmt32_32_32_32        = 14u;

constexpr uint32_t  kGcnImgFmt8                 = 1u;
constexpr uint32_t  kGcnImgFmt16                = 2u;
constexpr uint32_t  kGcnImgFmt8_8               = 3u;
constexpr uint32_t  kGcnImgFmt32                = 4u;
constexpr uint32_t  kGcnImgFmt16_16             = 5u;
constexpr uint32_t  kGcnImgFmt2_10_10_10        = 9u;
constexpr uint32_t  kGcnImgFmt8_24              = 20u; // Z24 in bits 0-23 (Mesa's depth view of Z_24)
constexpr uint32_t  kGcnImgFmt8_8_8_8           = 10u;
constexpr uint32_t  kGcnImgFmt32_32             = 11u;
constexpr uint32_t  kGcnImgFmt16_16_16_16       = 12u;
constexpr uint32_t  kGcnImgFmt32_32_32_32       = 14u;
constexpr uint32_t  kGcnImgFmt5_6_5             = 16u;
constexpr uint32_t  kGcnImgFmt1_5_5_5           = 17u;
constexpr uint32_t  kGcnImgFmt4_4_4_4           = 19u;
constexpr uint32_t  kGcnImgFmt10_11_11          = 6u;
constexpr uint32_t  kGcnImgFmt5_9_9_9           = 34u;
constexpr uint32_t  kGcnImgFmtBc1               = 35u; // BC2 .. BC7 follow
// Texel buffer elements: index * stride of 16-byte texels stays within the 32-bit MUBUF address
constexpr uint32_t  kGcnMaxTexelBuffer          = 1u << 27;

constexpr uint32_t  kGcnImgType1D               = 8u;  // SQ_RSRC_IMG_TYPE (gfx6.json)
constexpr uint32_t  kGcnImgType2D               = 9u;
constexpr uint32_t  kGcnImgType3D               = 10u;
constexpr uint32_t  kGcnImgTypeCube             = 11u;
constexpr uint32_t  kGcnImgType1DArray          = 12u;
constexpr uint32_t  kGcnImgType2DArray          = 13u;
constexpr uint32_t  kGcnImgType2DMsaa           = 14u;
constexpr uint32_t  kGcnImgType2DMsaaArray      = 15u;

constexpr uint32_t  kGcnImgNumUnorm             = 0u;
constexpr uint32_t  kGcnImgNumSnorm             = 1u;
constexpr uint32_t  kGcnImgNumUint              = 4u;
constexpr uint32_t  kGcnImgNumSint              = 5u;
constexpr uint32_t  kGcnImgNumFloat             = 7u;
constexpr uint32_t  kGcnImgNumSrgb              = 9u;

constexpr uint32_t  kGcnBufFmt8                 = 1u;
constexpr uint32_t  kGcnBufFmt16                = 2u;
constexpr uint32_t  kGcnBufFmt8_8               = 3u;
constexpr uint32_t  kGcnBufFmt32                = 4u;
constexpr uint32_t  kGcnBufFmt16_16             = 5u;
constexpr uint32_t  kGcnBufFmt10_11_11          = 6u;
constexpr uint32_t  kGcnBufFmt2_10_10_10        = 9u;
constexpr uint32_t  kGcnBufFmt8_8_8_8           = 10u;
constexpr uint32_t  kGcnBufFmt32_32             = 11u;
constexpr uint32_t  kGcnBufFmt16_16_16_16       = 12u;
constexpr uint32_t  kGcnBufFmt32_32_32          = 13u;
constexpr uint32_t  kGcnBufFmt32_32_32_32       = 14u;

constexpr uint32_t  kGcnBufNumUnorm             = 0u;
constexpr uint32_t  kGcnBufNumSnorm             = 1u;
constexpr uint32_t  kGcnBufNumUscaled           = 2u;
constexpr uint32_t  kGcnBufNumSscaled           = 3u;
constexpr uint32_t  kGcnBufNumUint              = 4u;
constexpr uint32_t  kGcnBufNumSint              = 5u;
constexpr uint32_t  kGcnBufNumFloat             = 7u;

constexpr uint32_t  kGcnDepthFmt16              = 1u; // Z_16
constexpr uint32_t  kGcnDepthFmt24              = 2u; // Z_24
constexpr uint32_t  kGcnDepthFmt32F             = 3u; // Z_32_FLOAT
constexpr uint32_t  kGcnMaxRtDim                = 16384u; // PA_SC scissors and CB/DB surfaces
constexpr uint32_t  kGcnDbTileModeIndex         = 5u; // 1D depth (amdgpu's tables): DB_Z_INFO TILE_MODE_INDEX, T#s
constexpr uint32_t  kGcnTileModes = 32u, kGcnMacroTileModes = 16u; // GB_TILE_MODE0..31, GB_MACROTILE_MODE0..15

// Depth/stencil level in Mesa's GFX6-8 1D tiled layout (ac_surface gfx6_compute_level on addrlib's micro tiled
// rules): every Z level (Z_16, Z_24 in 32-bit words, Z_32_FLOAT), then every STENCIL_8 level (zs.stencil_offset).
// Pitch and height in 8x8 tiles, the pitch grown until a slice is 256-byte aligned; single-level Z24S8 also aligns
// the stencil slice so both planes share the pitch the DB uses; mip chains are pow2-padded from the level 0 pitch
// as the texture unit addresses them (POW2_PAD). A level holds its layers' slices, pow2-padded in number for mip
// chains (addrlib PostComputeMipLevel). Offsets from the BO start, at the slice of layer; bytes per slice.
struct GcnZsLayout {
    uint32_t pitch_px = 0, height_px = 0, z_bpp = 0, db_fmt = 0;
    uint32_t base_pitch_px = 0; // level 0 pitch: the T# PITCH of the mip chain
    uint64_t z_off = 0, z_bytes = 0, s_off = 0, s_bytes = 0, total = 0;
    bool stencil = false;
};
inline uint32_t gcn_next_pow2(uint32_t v) {
    uint32_t p = 1u;
    while (p < v) p <<= 1;
    return p;
}
inline bool gcn_zs_level(gpu::pipe::PipeFmt fmt, uint32_t width, uint32_t height, uint32_t levels, uint32_t level,
                         GcnZsLayout& o, uint32_t layers = 1u, uint32_t layer = 0u) {
    o = {};
    switch (fmt) {
    case gpu::pipe::PipeFmt::kZ16Unorm:       o.z_bpp = 2, o.db_fmt = kGcnDepthFmt16; break;
    case gpu::pipe::PipeFmt::kZ32Float:       o.z_bpp = 4, o.db_fmt = kGcnDepthFmt32F; break;
    case gpu::pipe::PipeFmt::kZ24UnormS8Uint: o.z_bpp = 4, o.db_fmt = kGcnDepthFmt24, o.stencil = true; break;
    case gpu::pipe::PipeFmt::kZ32FloatS8X24Uint: o.z_bpp = 4, o.db_fmt = kGcnDepthFmt32F, o.stencil = true; break;
    default: return false;
    }
    if (!width || !height || !levels || level >= levels || width > 16384u || height > 16384u || layer >= layers ||
        layers > 16384u)
        return false;
    const uint32_t slices = levels > 1u ? gcn_next_pow2(layers) : layers;
    uint64_t size = 0;
    for (uint32_t plane = 0; plane < (o.stencil ? 2u : 1u); ++plane) {
        const uint32_t bpp = plane ? 1u : o.z_bpp;
        uint32_t base = 0;
        for (uint32_t l = 0; l < levels; ++l) {
            uint32_t w = width >> l ? width >> l : 1u, h = height >> l ? height >> l : 1u;
            if (l) w = base >> l ? base >> l : 1u;
            if (levels > 1u) w = gcn_next_pow2(w), h = gcn_next_pow2(h);
            uint32_t p = (w + 7u) & ~7u;
            const uint32_t hh = (h + 7u) & ~7u;
            while ((uint64_t{p} * hh * bpp) & 255u) p += 8u;
            if (!plane && o.stencil && levels == 1u)
                while ((uint64_t{p} * hh) & 255u) p += 8u;
            if (!l) base = p;
            const uint64_t off = (size + 255u) & ~uint64_t{255}, bytes = uint64_t{p} * hh * bpp;
            size = off + bytes * slices;
            if (l != level) continue;
            if (!plane) {
                o.pitch_px = p, o.height_px = hh, o.base_pitch_px = base, o.z_off = off + bytes * layer, o.z_bytes = bytes;
            } else {
                if (p < o.pitch_px) return false; // the DB addresses stencil with the depth pitch
                o.s_off = off + bytes * layer, o.s_bytes = bytes;
            }
        }
    }
    o.total = size;
    return true;
}
// Single-level BO (FbDev::pipe_zs_size) whose packed rows are pitch bytes
inline bool gcn_zs_layout(gpu::pipe::PipeFmt fmt, uint32_t width, uint32_t height, uint32_t pitch, GcnZsLayout& o) {
    const uint32_t bpp = fmt == gpu::pipe::PipeFmt::kZ16Unorm ? 2u : fmt == gpu::pipe::PipeFmt::kZ32FloatS8X24Uint ? 8u : 4u;
    return gcn_zs_level(fmt, pitch / bpp > width ? pitch / bpp : width, height, 1u, 0u, o);
}

// HTILE of a depth level 0 in the DB's 1D tile mode as addrlib computes it for radeonsi on GFX6-8 (not TC-compatible,
// useHtileSliceAlign): a dword per 8x8 tile over pitch and rows aligned to the cache shape of the tile mode's pipes,
// slices aligned to 2 KiB x the chip's pipes, the base to interleave x pipes (gcn_tiling.cc)
struct GcnHtile {
    uint64_t slice = 0, bytes = 0;
    uint32_t align = 0;
};

constexpr uint32_t  kGcnTileLinearAligned       = 8u; // GB_TILE_MODE8: ARRAY_LINEAR_ALIGNED
constexpr uint32_t  kGcnTileLinearGeneral       = 9u; // GB_TILE_MODE9: the driver's ARRAY_LINEAR_GENERAL
constexpr uint32_t  kGcnTile1dThin              = 13u; // GB_TILE_MODE13: ARRAY_1D_TILED_THIN1, THIN micro tiles

constexpr uint32_t  kGcnTile2dThin              = 14u; // GB_TILE_MODE14: 2D_TILED_THIN1, non-displayable

// Colour mip chain in addrlib's GFX6-8 LINEAR_ALIGNED layout with pow2Pad (the T# POW2_PAD addressing): level 0
// pow2-padded, later levels from the level 0 pitch; pitch in max(8, 64 / bpe) texel steps until a slice is a
// multiple of max(64, 256 / bpe) texels; slices pow2-padded in number; levels 256-byte aligned. slices: stored
// layers (6 per cube), or the 3D depth halved per level. Offsets from the texture start, at the slice of layer.
// Compressed formats (blk 4): sizes pow2-padded in texels, then whole blocks; pitches and rows in blocks (elements).
// interleave (the pipe interleave bytes): ARRAY_1D_TILED_THIN1 instead, pitch in 8s until a slice is a multiple of
// the interleave, rows in 8s. m2: 2D_TILED_THIN1 levels of those macro tile alignments while a level covers a macro tile (addrlib
// ComputeSurfaceMipLevelTileMode), 1D after; level 0 stays 1D when 2D would pad it by half (addrlib opt4Space).
struct GcnTex2d {
    uint32_t pitch_align = 0, height_align = 0, base_align = 0;
    bool mips = false; // later levels may stay 2D (the bank and pipe interleave thresholds hold)
};
struct GcnTexLevel {
    uint32_t pitch_px = 0, height = 0, base_pitch_px = 0, tile_index = 0, align = 256;
    uint64_t off = 0, slice_bytes = 0, total = 0;
    bool macro = false; // 2D_TILED_THIN1
};
// Level 0, layer 0 of a colour chain at a BO offset, with every input of its layout (col_chain_level0)
struct GcnChainEntry {
    uint64_t vram = ~0ull, size = 0u; // ~0: empty slot
    uint32_t width = 0u, height = 0u, depth = 0u, levels = 0u, fmt = 0u, target = 0u;
    bool ok = false;
    GcnTexLevel l;
};
struct GcnChainCache {
    gpu::Vec<GcnChainEntry> slots; // open addressing by offset, a power of two
    uint32_t used = 0u;
    uint64_t mc = 0u;              // the device state the entries were laid out for
    uint32_t addr_config = 0u, gen = 0u, device_id = 0u;
    bool tex_2d = false;
};
inline bool gcn_tex_level_args(uint32_t bpe, uint32_t width, uint32_t height, uint32_t slices, uint32_t levels,
                               uint32_t level, uint32_t blk, uint32_t interleave, const GcnTex2d* m2) {
    return bpe && bpe <= 16u && !(bpe & (bpe - 1u)) && width && height && slices && levels && levels <= 16u &&
           level < levels && width <= 16384u && height <= 16384u && slices <= 16384u && (blk == 1u || blk == 4u) &&
           (!m2 || (interleave && m2->pitch_align && m2->height_align && m2->base_align));
}
// Whether level 0 is 2D_TILED_THIN1 (DegradeTo1D), as gcn_tex_level reports it in macro
inline bool gcn_tex_level0_macro(uint32_t bpe, uint32_t width, uint32_t height, uint32_t slices, bool is3d, uint32_t levels,
                                 uint32_t blk, uint32_t interleave, const GcnTex2d* m2) {
    if (!m2 || !gcn_tex_level_args(bpe, width, height, slices, levels, 0u, blk, interleave, m2)) return false;
    if (is3d) return true;
    uint32_t w = width, h = height;
    if (levels > 1u) w = gcn_next_pow2(w), h = gcn_next_pow2(h);
    w = (w + blk - 1u) / blk, h = (h + blk - 1u) / blk;
    auto up = [](uint32_t v, uint32_t a) { return (v + a - 1u) / a * a; };
    const uint64_t pad = uint64_t{up(w, m2->pitch_align)} * up(h, m2->height_align);
    return w >= m2->pitch_align && h >= m2->height_align && 2u * pad <= 3u * uint64_t{w} * h;
}
inline bool gcn_tex_level(uint32_t bpe, uint32_t width, uint32_t height, uint32_t slices, bool is3d, uint32_t levels,
                          uint32_t level, uint32_t layer, GcnTexLevel& o, uint32_t blk = 1u, uint32_t interleave = 0u,
                          const GcnTex2d* m2 = nullptr) {
    o = {};
    if (!gcn_tex_level_args(bpe, width, height, slices, levels, level, blk, interleave, m2)) return false;
    const bool tiled = interleave != 0u;
    const uint32_t pitch_align = tiled || 64u / bpe <= 8u ? 8u : 64u / bpe;
    const uint32_t slice_align = tiled ? (interleave / bpe > 64u ? interleave / bpe : 64u) : 256u / bpe > 64u ? 256u / bpe : 64u;
    auto up = [](uint32_t v, uint32_t a) { return (v + a - 1u) / a * a; };
    uint64_t size = 0;
    uint32_t base = 0;
    bool two_d = m2 != nullptr;
    for (uint32_t l = 0; l < levels; ++l) {
        const uint32_t base_px = base * blk;
        uint32_t w = l ? (base_px >> l ? base_px >> l : 1u) : width, h = height >> l ? height >> l : 1u;
        uint32_t n = is3d ? (slices >> l ? slices >> l : 1u) : slices;
        if (levels > 1u) w = gcn_next_pow2(w), h = gcn_next_pow2(h), n = gcn_next_pow2(n);
        w = (w + blk - 1u) / blk, h = (h + blk - 1u) / blk;
        if (two_d && !l && !is3d) { // DegradeTo1D
            const uint64_t pad = uint64_t{up(w, m2->pitch_align)} * up(h, m2->height_align);
            two_d = w >= m2->pitch_align && h >= m2->height_align && 2u * pad <= 3u * uint64_t{w} * h;
        }
        if (two_d && l) two_d = m2->mips && w >= m2->pitch_align && h >= m2->height_align;
        uint32_t p, align = 256u;
        if (two_d) {
            p = up(w, m2->pitch_align), h = up(h, m2->height_align), align = m2->base_align;
        } else {
            if (tiled) h = (h + 7u) & ~7u;
            p = up(w, pitch_align);
            while ((uint64_t{p} * h) % slice_align) p += pitch_align;
        }
        if (!l) base = p;
        const uint64_t off = (size + align - 1u) / align * align, bytes = uint64_t{p} * h * bpe;
        size = off + bytes * n;
        if (l != level) continue;
        if (layer >= n) return false;
        o.pitch_px = p, o.height = h, o.off = off + bytes * layer, o.slice_bytes = bytes, o.align = align;
        o.macro = two_d, o.tile_index = two_d ? kGcnTile2dThin : tiled ? kGcnTile1dThin : kGcnTileLinearAligned;
    }
    o.base_pitch_px = base, o.total = size;
    return true;
}
// Byte offset of element (x, y) in a slice of ARRAY_1D_TILED_THIN1 rows of pitch elements: 8x8 micro tiles in
// rows, the elements inside in THIN order (bits x0 y0 x1 y1 x2 y2, addrlib ComputePixelIndexWithinMicroTile)
inline uint64_t gcn_tile1d_off(uint32_t x, uint32_t y, uint32_t pitch, uint32_t bpe) {
    const uint32_t in = (x & 1u) | (y & 1u) << 1 | (x & 2u) << 1 | (y & 2u) << 2 | (x & 4u) << 2 | (y & 4u) << 3;
    return ((uint64_t{y >> 3} * (pitch >> 3) + (x >> 3)) * 64u + in) * bpe;
}

// Compare / Blend / Stencil enums (matching GCN hardware encodings)
constexpr uint32_t  kGcnCmpNever                = 0u;
constexpr uint32_t  kGcnCmpLess                 = 1u;
constexpr uint32_t  kGcnCmpEqual                = 2u;
constexpr uint32_t  kGcnCmpLEqual               = 3u;
constexpr uint32_t  kGcnCmpGreater              = 4u;
constexpr uint32_t  kGcnCmpNotEqual             = 5u;
constexpr uint32_t  kGcnCmpGEqual               = 6u;
constexpr uint32_t  kGcnCmpAlways               = 7u;

constexpr uint32_t  kGcnBlendZero               = 0u;
constexpr uint32_t  kGcnBlendOne                = 1u;
constexpr uint32_t  kGcnBlendSrcColor           = 2u;
constexpr uint32_t  kGcnBlendOneMinusSrcCol     = 3u;
constexpr uint32_t  kGcnBlendSrcAlpha           = 4u;
constexpr uint32_t  kGcnBlendOneMinusSrcA       = 5u;
constexpr uint32_t  kGcnBlendDstAlpha           = 6u;
constexpr uint32_t  kGcnBlendOneMinusDstA       = 7u;
constexpr uint32_t  kGcnBlendDstColor           = 8u;
constexpr uint32_t  kGcnBlendOneMinusDstCol     = 9u;
constexpr uint32_t  kGcnBlendSrcAlphaSat        = 10u;
constexpr uint32_t  kGcnBlendConstColor         = 13u;
constexpr uint32_t  kGcnBlendOneMinusConstCol   = 14u;
constexpr uint32_t  kGcnBlendSrc1Color          = 15u;
constexpr uint32_t  kGcnBlendInvSrc1Color       = 16u;
constexpr uint32_t  kGcnBlendSrc1Alpha          = 17u;
constexpr uint32_t  kGcnBlendInvSrc1Alpha       = 18u;
constexpr uint32_t  kGcnBlendConstAlpha         = 19u;
constexpr uint32_t  kGcnBlendOneMinusConstA     = 20u;

constexpr uint32_t  kGcnStencilKeep             = 0u;
constexpr uint32_t  kGcnStencilZero             = 1u;
constexpr uint32_t  kGcnStencilReplace          = 3u;
constexpr uint32_t  kGcnStencilIncrClamp        = 5u;
constexpr uint32_t  kGcnStencilDecrClamp        = 6u;
constexpr uint32_t  kGcnStencilInvert           = 7u;
constexpr uint32_t  kGcnStencilIncrWrap         = 8u;
constexpr uint32_t  kGcnStencilDecrWrap         = 9u;

// --- VRAM Reserved Tail Layout (top 388 KiB fixed + dynamically sized VB pool below it) ---
// [tail_base + 0x00000 .. +0x20000): 128 KiB Legacy GCN ISA Shader Pool
// [tail_base + 0x20000 .. +0x30000):  64 KiB gpu::pipe Programmable Shader Pool (256 x 256B blocks)
// [tail_base + 0x30000 .. +0x50000): 128 KiB Mono 1bpp Scratch Texture Buffer
// [tail_base + 0x50000 .. +0x58000):  32 KiB CP PM4 Ring Buffer (8192 dwords)
// [tail_base + 0x58000 .. +0x5C000):  16 KiB 64x64 ARGB8888 HW Cursor Surface
// [tail_base + 0x5C000 .. +0x60000):  16 KiB Fallback WB/Fence Scratch Page
// [tail_base + 0x60000 .. +0x61000):   4 KiB MC default page (system aperture misses)
constexpr uint32_t  kTailFixedBytes             = 388u * 1024u;
constexpr uint32_t  kMcDefaultPageRel           = 0x60000u;
constexpr uint32_t  kShaderPoolOffRel           = 0x00000u;
constexpr uint32_t  kShPipeBase                 = 0x20000u;
constexpr uint32_t  kShPipeBlocks               = 256u; // 256 * 256B = 64 KiB
constexpr uint32_t  kMonoScratchRel             = 0x30000u;
constexpr uint32_t  kMonoScratchBytes           = 128u * 1024u;
constexpr uint32_t  kRingOffRel                 = 0x50000u;
constexpr uint32_t  kRingBytes                  = 32u * 1024u;
constexpr uint32_t  kRingDwords                 = kRingBytes >> 2;
constexpr uint32_t  kRingMaskDw                 = kRingDwords - 1u;
constexpr uint32_t  kCursorOffRel               = 0x58000u;
constexpr uint32_t  kWbFallbackRel              = 0x5C000u;
constexpr uint32_t  kIhRingRel                  = 0x5E000u;
constexpr uint32_t  kIhRingBytes                = 8192u; // 512 x 16-byte IV entries (log2(8192/4) = 11)
constexpr uint32_t  kIhRingMask                 = kIhRingBytes - 1u;

constexpr uint32_t  kWbRptrIdx                  = 0u;
constexpr uint32_t  kWbFenceIdx                 = 16u;
constexpr uint32_t  kWbIhWptrIdx                = 32u;
constexpr uint32_t  kWbFlipIdx                  = 48u; // EOP fence of the frame a ring flip shows
constexpr uint32_t  kWbDrawIdx                  = 56u; // bottom-of-pipe fence of the last passed draw

struct GcnPipeShader;
// VS vertex table: 16 V#s, then per location the instance divisor {enabled, m, s1, s2} (gcn_vtx_divisor)
constexpr uint32_t  kGcnVtxDivOff               = 16u * 16u;
constexpr uint32_t  kGcnVtxSoOff                = 2u * 16u * 16u; // stream output buffer V#s
constexpr uint32_t  kGcnVtxRingOff              = kGcnVtxSoOff + abi::kPipeMaxStreamBuffers * 16u; // ES: ESGS, copy: GSVS
constexpr uint32_t  kGcnVtxEdgeOff              = kGcnVtxRingOff + 16u; // VS: edge flag bytes (R8 UINT by vertex)
constexpr uint32_t  kGcnVtxTessOff              = kGcnVtxEdgeOff + 16u; // TES: the offchip ring
constexpr uint32_t  kGcnVtxTabBytes             = kGcnVtxTessOff + 16u;
// GS: s[0:1] ring table (ESGS V#, GSVS V#), s[2:3] constants, s[4:5] textures; gs2vs offset, wave id, scratch follow
constexpr uint32_t  kGcnGsUserSgprs             = 7u;
constexpr uint32_t  kGcnGsTabBytes              = 16u + 16u * gpu::shader::kMaxVertexStreams; // ESGS, GSVS per stream
constexpr uint32_t  kGcnVsUserSgprs             = 7u; // s[0:1] vtab, s[2:3] constants, s[4:5] textures, s6 base instance
// HS: s[0:1] tess table (offchip V#, TF V#), s[2:3] constants, s[4:5] textures, then the layout: s6 LDS bytes of a
// patch's inputs, s7 LDS offset of the outputs, s8 offchip attribute stride, s9 offchip patch base, s10 offchip patch
// stride, s11 input vertices; offchip offset, TF offset, scratch follow. TES: s[0:1] vtab, s[2:3], s[4:5], then s6
// attribute stride, s7 patch base, s8 patch stride, s9 output vertices; the stream output system SGPRs and the
// offchip offset (VS) or the offchip offset, an unused one and the es2gs offset (ES), scratch follow
constexpr uint32_t  kGcnHsUserSgprs             = 12u;
constexpr uint32_t  kGcnTesUserSgprs            = 10u;
constexpr uint32_t  kGcnTessTabBytes            = 32u;
// n / d = (t + ((n - t) >> s1)) >> s2, t = mulhi(m, n), for every 32-bit n and d >= 1
inline void gcn_vtx_divisor(uint32_t d, uint32_t out[4]) {
    uint32_t l = 0u;
    while (l < 32u && (uint64_t{1} << l) < d) ++l;
    out[0] = 1u;
    out[1] = static_cast<uint32_t>((uint64_t{1} << 32) * ((uint64_t{1} << l) - d) / d + 1u);
    out[2] = l ? 1u : 0u, out[3] = l ? l - 1u : 0u;
}
// A query interval's VRAM slot and the EOP fence value that completes it
struct GcnQSlot {
    uint64_t off = 0;
    uint32_t seq = 0;
};
constexpr uint32_t  kGcnMetaShaders             = 18u; // internal clear, blit and compute shaders (gcn_pipe.cc)

// A depth surface the DB has held in its layout (GcnZsLayout), for reads by vram offset (hw_read_rect)
struct GcnZsSeen {
    uint64_t vram = 0;
    gpu::pipe::PipeFmt fmt = gpu::pipe::PipeFmt::kNone;
    uint32_t width = 0, height = 0, pitch = 0;
};

// Border colour of samplers (BORDER_COLOR_PTR): r, g, b, a as the sampler gives them
struct GcnBorder {
    uint32_t c[4] = {};
};

// A fast-cleared level 0 of a colour chain (level 0 of surf, all layers): CMASK says cleared to the words
struct GcnFastClear {
    gpu::pipe::Surface surf;
    uint32_t words[2] = {};
};

// Depth level 0 with HTILE (level 0 of surf, all slices): its HTILE at off from the BO start, slice bytes per layer;
// the DB_DEPTH_CLEAR and DB_STENCIL_CLEAR of its cleared tiles; dirty: drawn since the last decompress
struct GcnHiz {
    gpu::pipe::Surface surf;
    uint64_t off = 0, slice = 0;
    uint32_t slices = 0;
    float zclear = 1.0f;
    uint8_t sclear = 0;
    bool dirty = false;
};

// System pages of a hw_sys_take BO at GART offset off (like a VRAM offset)
struct GcnSysMap {
    uint64_t off = 0u, size = 0u;
    uint8_t* cpu = nullptr;
    uint32_t handle = 0u;
    bool shared = false; // pages of a shared buffer (hw_sys_map), not the driver's to free
};

// PA_SC_AA_CONFIG, PA_SC_LINE_CNTL, DB_EQAA, PA_SC_AA_MASK, DB_ALPHA_TO_MASK and the sample locations of locs_n
// samples, as gcn_emit_static_init leaves them
// PA_SC_MODE_CNTL_1 as radeonsi on GFX6-8 (no out-of-order rasterization): walk order, fence for tiled targets,
// FORCE_EOV_CNTDWN and _REZ, PS_ITER_SAMPLE
constexpr uint32_t gcn_sc_mode_cntl1(uint32_t tile_pipes, bool dst_linear, bool iter) {
    return (dst_linear ? 1u : 1u << 3) | (tile_pipes == 2u ? 2u : 3u) << 4 | 1u << 2 | 1u << 7 | 1u << 8 | 1u << 17 |
           1u << 25 | 1u << 26 | 7u << 28 | (iter ? 1u << 16 : 0u);
}
// DB_EQAA HIGH_QUALITY_INTERSECTIONS, INCOHERENT_EQAA_READS, STATIC_ANCHOR_ASSOCIATIONS
constexpr uint32_t kGcnDbEqaa = 1u << 16 | 1u << 17 | 1u << 20;
struct GcnMsaaRegs {
    uint32_t aa_config = 0, line_cntl = 0, eqaa = kGcnDbEqaa, aa_mask = 0xFFFFFFFFu, a2m = 0, locs_n = 1;
    uint32_t ro2 = 0; // DB_RENDER_OVERRIDE2
    uint32_t mode1 = gcn_sc_mode_cntl1(2u, true, false); // PA_SC_MODE_CNTL_1
    bool iter = false; // SPI_BARYC_CNTL POS_FLOAT_LOCATION at the sample
};

constexpr uint32_t kGcnTexUnits = 32u, kGcnTexUnitsLow = 16u; // texture units per stage

// A draw's state for /dev/fb0/ctl (lost=), kept as numbers each draw and written out only when read
struct GcnDrawNote {
    struct Tex {
        uint32_t unit, fmt, width, height, target, levels, layout, pitch, kib, size;
    };
    bool set = false, color = false, zs = false;
    uint32_t prim = 0, count = 0, indexed = 0, instances = 0;
    uint32_t cfmt = 0, cw = 0, ch = 0, zfmt = 0, zw = 0, zh = 0, zdrv = 0;
    uint32_t vs[4] = {}, fs[4] = {}; // VGPRs, SGPRs, scratch, parameters
    uint32_t ntex = 0;
    Tex tex[kGcnTexUnits] = {};
};
// The note as text: p<prim>,n<count>,x<indexed>,i<instances>[,c<fmt>:<w>x<h>][,z<fmt>:<w>x<h>:<driver_zs>],v..,f..,t..
size_t gcn_draw_note_text(const GcnDrawNote& n, char* buf, size_t size);

// A VRAM range a draw reads or writes (its render targets), passed once kWbDrawIdx reaches seq
struct GcnBusy {
    uint64_t lo = 0, hi = 0;
    uint32_t seq = 0;
    bool write = false;
};

struct UvdState;
struct GcnDev {
    FbDev        base{};
    uintptr_t    mmio = 0;
    abi::IoRing* ring = nullptr;
    GcnGen       gen = GcnGen::kCik;
    uint16_t     device_id = 0;
    uint32_t     gb_addr_config = 0; // GB_ADDR_CONFIG as programmed (gcn_init_gfx_regs)
    uint32_t     irq = 0;
    bool         irq_claimed = false;
    bool         ih_enabled = false;
    bool         irq_wait_broken = false;
    uint32_t     irq_wakeups = 0;
    uint32_t     irq_timeouts = 0;
    uint32_t     ih_rptr = 0;
    uint32_t     ih_vram_off = 0;
    uintptr_t    ih_va = 0;

    uint32_t     crtc_id = 0;
    uintptr_t    crtc_off = 0;
    uint64_t     vram_mc_base = 0;

    uint32_t     vb_vram_off = 0;
    uint32_t     vb_pool_bytes = 128u * 1024u;
    uintptr_t    vb_va = 0;
    uint32_t     vb_write_off = 0;
    uint32_t     vb_hold = 0;      // draws being built: gcn_wait_idle keeps their pool allocations
    bool         tex_2d = true;    // compressed textures in 2D_TILED_THIN1 where radeonsi picks it, else 1D
    bool         upload_gpu = true; // texture uploads and tiled reads on the GPU, else CPU copies and detiling
    bool         ring_write = true; // pipe_write in ring order (WRITE_DATA, staged CP DMA), else CPU copies after an idle wait
    bool         fast_clear = true; // CMASK fast clears of tiled level 0 (new textures), else clear draws
    bool         cb_eliminate = false; // the next draws run CB_ELIMINATE_FAST_CLEAR
    bool         blit_draw = true;  // large 2D copies draw, else CP DMA
    bool         gfx_stores = true; // caps offer stores and images in graphics stages (read at context creation)
    bool         msaa_caps = true;  // caps and format caps offer sample counts above 1 (read at context creation)
    bool         tess = true;       // caps offer tessellation (read at context creation)
    bool         compute = true;    // caps offer compute shaders (read at context creation)
    bool         dma_clear = false; // whole RGBA8 targets and depth planes clear by CP DMA, else by draws
    bool         hiz = true;        // HTILE (HiZ, fast depth clears) on single-sampled depth level 0 (new binds)
    bool         db_decompress = false; // the next draws decompress the bound depth in place
    uint32_t     shader_vram_off = 0;
    uintptr_t    shader_va = 0;
    uint32_t     mono_vram_off = 0;
    uintptr_t    mono_va = 0;
    uint32_t     ring_vram_off = 0;
    uintptr_t    ring_va = 0;
    uint32_t     cursor_vram_off = 0;
    uintptr_t    cursor_va = 0;

    uintptr_t    wb_va = 0;
    uint64_t     wb_mc = 0;

    uint32_t     ring_wptr = 0;
    uint32_t     ring_committed_wptr = 0;
    uint32_t     fence_seq = 0;
    uint32_t     fence_wptr = 0; // ring_wptr after the newest fence: work past it completes with fence_seq + 1
    uint32_t     fence_work = 0; // ring_work at the newest fence
    // CPU writes without ring_write wait for the draws that use their range (gcn_cpu_write_wait); untracked work
    // since the last idle (anything but draws) waits for idle
    gpu::Vec<GcnBusy> busy;
    uint32_t     draw_fence = 0, tracked_work = 0, idles = 0;
    // ctl cpu_waits=: untracked draw, target, fence, none, then idles by the first operation after the last draw
    uint32_t     cpu_waits[4] = {}, cpu_wait_op[64] = {};
    bool         untracked = true;
    uint32_t     ring_work = 0;  // changes with every dword of work, see FbDev::hw_work
    uint32_t     reset_count = 0;
    char         ops[32] = {}; // the last pipe operations (gcn_op), shown with lost=
    uint32_t     nops = 0;
    // Registers at the last ring timeout, for /dev/fb0/ctl (lost=)
    struct {
        uint32_t grbm = 0, grbm2 = 0, cp_stat = 0, sh = 0, rptr = 0, wptr = 0, pkt = 0, done = 0, wait = 0;
        char where = 0; // s: ring space, i: idle fence
        char ops[32] = {};  // GcnDev::ops then, oldest first from nops
        GcnDrawNote draw; // GcnDev::dbg_last then
        uint32_t tex[24] = {}; // GcnDev::dbg_tex then
        uint32_t nops = 0;
    } lost;
    bool         ring_ready = false;
    uint32_t     init_err = 0; // why the CP bring-up failed, for hw_status
    bool         pipeline_inited = false;
    bool         pipe_active = false;
    bool         pipe_cb_dirty = false;
    bool         sh_ic_dirty = true;
    // memory of the last draw's colour targets and depth target (offset, bytes; ~0 offset when unbound)
    uint64_t     last_pipe_cb_vram[gpu::pipe::kMaxTargets] = {}, last_pipe_cb_bytes[gpu::pipe::kMaxTargets] = {};
    uint64_t     last_pipe_zs_vram = ~0ULL, last_pipe_zs_bytes = 0u;
    GcnMsaaRegs  msaa; // multisampling registers as last written
    GcnPipeShader*      meta_sh[kGcnMetaShaders] = {}; // built on first use
    gpu::pipe::State*   meta_st = nullptr;              // state of internal rectangle draws
    gpu::pipe::State*   up_st = nullptr;                // state of texture upload dispatches, apart from meta_st
    gpu::Vec<GcnZsSeen> zs_seen;                        // DB layout depth surfaces by vram offset
    gpu::Vec<GcnFastClear> fc;                          // fast-cleared level 0s awaiting elimination
    gpu::Vec<GcnBorder> bc;                             // border colour table entries (TA_BC_BASE_ADDR)
    uint64_t            bc_off = 0;                     // table in video memory, room for bc_cap entries
    uint32_t            bc_cap = 0;
    gpu::pipe::State*   fce_st = nullptr;               // state of fast clear eliminate draws, apart from meta_st
    gpu::Vec<GcnHiz>    hz;                             // depth level 0s with HTILE
    gpu::pipe::State*   hz_st = nullptr;                // state of depth decompress draws, apart from meta_st

    int32_t      cur_x = 0;
    int32_t      cur_y = 0;
    uint32_t     cur_hot_x = 0;
    uint32_t     cur_hot_y = 0;
    bool         cur_visible = false;

    bool         tc_dirty = true;

    // gpu::pipe shader code: the 64 KiB tail pool at kShPipeBase first, then video memory from gpu-srv (vram_take)
    gpu::RangeHeap* pipe_heap = nullptr;
    gpu::pipe::State* aa_st = nullptr; // the draw of antialiased lines or points, the line constants (line_aa_params)
    uint32_t     aa_cb[8] = {};
    gpu::Vec<GcnPipeShader*> pipe_shaders; // live pipe shaders, least recently drawn evicted first
    uint32_t     draw_serial = 0u;
    // SPI_TMPRING_SIZE scratch ring from vram_take: waves * wave_bytes
    uint64_t     scratch_off = 0u;
    uint32_t     scratch_wave_bytes = 0u, scratch_waves = 0u;
    uint32_t     num_cu = 0u; // active compute units (gcn_count_cus)
    uint32_t     scratch_cap = 0u; // debug (set scratch_waves N in /dev/fb0/ctl): at most N waves, 0 = computed
    bool         scratch_even = false; // debug (set scratch_even 1): WAVESIZE without the odd extra KiB
    bool         dbg_sync = false; // debug (set sync 1): wait for the GPU after every draw
    bool         dbg_cpu_flip = false; // debug (set cpu_flip 1): vsync flips wait on the CPU, not in the ring
    uint32_t     flip_seq = 0u, cp_flips = 0u;
    bool         dbg_novsync = false; // debug (set novsync 1): every flip immediate
    // debug (set trace 1): the context registers of the ring, and per draw those of DB, CB0 and MSAA (trace= in ctl)
    bool         dbg_trace = false;
    uint32_t     trace_parsed = 0u, trace_next = 0u;
    gpu::Vec<uint32_t> trace_ctx, trace_log;
    gpu::Vec<uint64_t> trace_vb; // with trace: vertex ranges of the draws, summed again for ctl (vbnow=)
    gpu::Vec<char> trace_ops; // with trace: 2D and pipe copies, blits and uploads, each with its result
    bool         trace_copies = false; // trace 2: only blits and texture writes in the op log
    char         trace_path = '-'; // with trace: how the blit being traced ran (span, zs convert, DMA, draw, CPU)
    bool         dbg_nobc = false; // debug (set tex_nobc 1): compressed textures sample as 32-bit block channels
    GcnDrawNote  dbg_last; // the last draw's state, shown with lost=
    uint32_t     dbg_tex[24] = {};   // the FS T# and S# of units 0 and 1 then
    gpu::Vec<uint32_t> dbg_fs, lost_fs; // with sync: the last draw's FS code, and that at the timeout (fscode=)
    // Query slots (gcn_pipe.cc): pages, free slots, those of destroyed queries the GPU may still write, the next fence
    gpu::Vec<uint64_t>  qfree;
    gpu::Vec<uint64_t>  qpages; // VRAM pages of the slots
    gpu::Vec<GcnQSlot>  qorphans;
    uint32_t     qseq = 0u;
    // Stream output write positions: a query slot per buffer range holds BUFFER_FILLED_SIZE for appending draws
    struct SoPos {
        uint64_t start, end;
        GcnQSlot slot;
        uint32_t use; // so_serial of the last draw into the range
    };
    gpu::Vec<SoPos> so_pos;
    // ESGS and GSVS rings from vram_take, grown as geometry shaders need (sizes in bytes, 256-byte units in the VGT)
    uint64_t     esgs_off = 0u, gsvs_off = 0u;
    uint32_t     esgs_bytes = 0u, gsvs_bytes = 0u;
    bool         gs_rings_dirty = false; // the VGT ring size registers are behind
    // Tessellation rings from vram_take on the first tessellated draw (ac_fill_tess_info): the offchip ring of the
    // HS outputs, hs_offchip_wg workgroups of gcn_offchip_wg_bytes, then the TF ring of tf_bytes
    uint64_t     tess_off = 0u;
    uint32_t     tess_bytes = 0u, tf_bytes = 0u, hs_offchip_wg = 0u;
    bool         tess_rings_dirty = false; // VGT_TF_RING_SIZE, HS_OFFCHIP_PARAM, TF_MEMORY_BASE are behind
    uint32_t     so_serial = 0u;
    // GART (gcn_gart.cc): system pages at [gart_off, gart_off + gart_bytes) past VRAM, their PTEs at gart_pt_off
    uint64_t     mc_default_off = 0u; // VRAM page for MC accesses outside every aperture
    uint64_t     gart_off = 0u, gart_bytes = 0u, gart_pt_off = 0u, gart_dummy = 0u;
    uint32_t     gart_dummy_handle = 0u;
    gpu::RangeHeap*     gart_heap = nullptr;
    gpu::Vec<GcnSysMap> sys_maps;
    GcnChainCache chains;
    UvdState*     uvd = nullptr;
};

bool gcn_video_init(GcnDev* d);

// --- Shared Driver Helpers (implemented in driver.cc) ---
void     gcn_hdp_flush(const GcnDev* d);
inline void gcn_op(GcnDev* d, char c) { d->ops[d->nops++ % sizeof(d->ops)] = c; }
void     gcn_ring_emit(GcnDev* d, uint32_t dw);
void     gcn_ring_commit(GcnDev* d);
bool     gcn_ring_wait_space(GcnDev* d, uint32_t dwords);
void     gcn_wait_idle(FbDev* self);
// EVENT_WRITE_EOP: L2 written back (and invalidated) once the work before it ended, CIK+ (amdgpu's gfx7/8 fences)
inline uint32_t gcn_eop_tc_cntl(const GcnDev* d) {
    return d->gen == GcnGen::kSi ? 0u : 1u << 17 | (d->gen == GcnGen::kVi ? 1u << 15 : 0u);
}
bool     gcn_track_clean(const GcnDev* d);
uint64_t gcn_clock_us(const GcnDev* d); // 0 without a clock
void     gcn_still_working(const GcnDev* d); // clients of a server that answers nobody for seconds go on waiting

// Blocking waits tell the kernel the server still works at least this often; each keeps its own limit
inline constexpr uint64_t kGcnStillWorkingUs = 1000000u;
// Polls cond(spin) up to spins times, flushing the HDP every flush_mask + 1 polls; false when the limit ran out
template <class Cond> bool gcn_poll(const GcnDev* d, uint32_t spins, uint32_t flush_mask, Cond&& cond) {
    uint64_t told = 0u;
    for (uint32_t spin = 0u; spin < spins; ++spin) {
        if ((spin & flush_mask) == 0u) gcn_hdp_flush(d);
        if (cond(spin)) return true;
        if ((spin & 4095u) == 4095u) { // reading the clock costs more than a poll
            const uint64_t now = gcn_clock_us(d);
            if (!told) told = now;
            else if (now - told >= kGcnStillWorkingUs) gcn_still_working(d), told = now;
        }
        asm volatile("" ::: "memory");
    }
    return false;
}
bool     gcn_track_fence(GcnDev* d);
bool     gcn_track_add(GcnDev* d, uint64_t lo, uint64_t hi, bool write);
void     gcn_track_done(GcnDev* d, bool ok);
uint64_t gcn_fence(FbDev* self);
bool     gcn_fence_passed(FbDev* self, uint64_t token);
bool     gcn_blit_2d_draw(GcnDev* d, uint32_t dst_off, uint32_t src_off, uint32_t pitch_px, uint32_t dx, uint32_t dy,
                          uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
void     gcn_invalidate_cache(GcnDev* d);
void     gcn_log_cons(abi::IoRing& ring, const char* msg, size_t len);
// gcn_ring.cc: a ring that answers its fence again (hw_lost cleared), and one given up after a timeout at where
void     gcn_ring_up(GcnDev* d);
void     gcn_ring_disable(GcnDev* d, char where);
size_t   gcn_lost_str(const GcnDev* d, char* buf, size_t p);
void     gcn_emit_cache_sync(GcnDev* d, uint32_t coher_cntl,
                             uint32_t size_256b = 0xFFFFFFFFu, uint64_t base_mc = 0u);
void     gcn_emit_prim_type(GcnDev* d, uint32_t prim);
bool     gcn_emit_dma_fill(GcnDev* d, uint64_t dst_mc, uint32_t val, uint32_t bytes);
bool     gcn_emit_dma_copy(GcnDev* d, uint64_t dst_mc, uint64_t src_mc, uint32_t bytes);
void gcn_reserve_vb(GcnDev* d, uint32_t bytes);
uint64_t gcn_alloc_vb(GcnDev* d, uint32_t bytes, volatile uint32_t** out_cpu);
void     gcn_emit_static_init(GcnDev* d);
// Zeroed pages the GPU reaches (bus[i]: address of page i), freed by handle
uint8_t* gcn_dma_alloc(GcnDev* d, uint32_t pages, uint64_t* bus, uint32_t* handle);
void     gcn_dma_free(GcnDev* d, uint32_t handle);

// --- Tiling (gcn_tiling.cc) ---
// GB_TILE_MODE PIPE_CONFIG of the chip
uint32_t gcn_pipe_config(const GcnDev* d);
inline uint32_t gcn_tile_pipes(const GcnDev* d) { return 1u << (d->gb_addr_config & 7u); } // GB_ADDR_CONFIG NUM_PIPES
// GB_TILE_MODE / GB_MACROTILE_MODE of CIK / VI: amdgpu's table of the chip, TILE_SPLIT from ROW_SIZE, and index
// kGcnTileLinearGeneral LINEAR_GENERAL
uint32_t gcn_tile_mode(const GcnDev* d, uint32_t index);
uint32_t gcn_macrotile_mode(const GcnDev* d, uint32_t index);
// Whether gcn_init_gfx_regs writes the entry (amdgpu leaves the unused entries of some VI chips alone)
bool     gcn_tile_programmed(const GcnDev* d, uint32_t index);
// DB_DEPTH_INFO of DB surfaces (CIK / VI; 0 on SI, which takes the tile mode index)
uint32_t gcn_db_depth_info(const GcnDev* d);
bool gcn_db_htile(const GcnDev* d, uint32_t pitch_px, uint32_t height_px, uint32_t slices, GcnHtile& h);

// One 2D_TILED_THIN1 surface level of CIK / VI (multisampled targets): the GB_TILE_MODE index and its macro tile
// mode, pitch and height in pixels padded to whole macro tiles, the base alignment and bytes per slice
// (all samples). Stencil follows the depth layout: the DB addresses both with the depth's bank parameters.
enum class GcnSurfKind : uint8_t { kColor, kDepth, kStencil };
struct GcnMacroLayout {
    uint32_t tile_index = 0, macro_index = 0, pitch = 0, height = 0, pitch_align = 0, height_align = 0;
    uint32_t base_align = 0, tile_split = 0, banks = 0, bank_w = 0, bank_h = 0, aspect = 0;
    uint32_t pipes = 0, pipe_config = 0, interleave = 0; // GB_TILE_MODE PIPE_CONFIG, pipe interleave bytes
    uint64_t slice_bytes = 0;
};
// depth: the depth layout a stencil plane goes with (kStencil only)
bool gcn_macro_layout(const GcnDev* d, GcnSurfKind kind, uint32_t bpe, uint32_t samples, uint32_t width,
                      uint32_t height, GcnMacroLayout& o, const GcnMacroLayout* depth = nullptr);
// Pipe interleave bytes (GB_ADDR_CONFIG PIPE_INTERLEAVE_SIZE)
uint32_t gcn_interleave(const GcnDev* d);
// 2D_TILED_THIN1 colour textures of bpe bytes per element (CIK / VI): the macro tile layout and the chain
// alignments for gcn_tex_level
bool     gcn_tex_2d(const GcnDev* d, uint32_t bpe, GcnMacroLayout& m, GcnTex2d& o);
// " upload_gpu=1 ring_write=1 tex_2d=1 fast_clear=1 hiz=1" at buf + p (ctl); returns the end
size_t   gcn_settings_str(const GcnDev* d, char* buf, size_t p);
// Byte offset of element (x, y) of slice `slice` in a single-sample 2D_TILED_THIN1 level of pitch and height
// elements (addrlib ComputeSurfaceAddrFromCoordMacroTiled, non-displayable micro tiles, no bank or pipe swizzle)
uint64_t gcn_tile2d_off(const GcnMacroLayout& m, uint32_t x, uint32_t y, uint32_t slice, uint32_t pitch,
                        uint32_t height, uint32_t bpe);
// DB_DEPTH_INFO of a 2D depth layout: ARRAY_MODE, PIPE_CONFIG and the GB_MACROTILE_MODE bank fields
uint32_t gcn_db_depth_info_2d(const GcnDev* d, const GcnMacroLayout& z);

// Multisampled 2D (array) texture of CIK / VI: the slices of every layer (colour or depth), then for depth with stencil
// the stencil slices at the depth's pitch and height, which the DB addresses both with. The slices start at the
// first boundary of the largest base alignment in the BO; bytes includes the slack for that.
struct GcnMsLayout {
    GcnMacroLayout c, s;
    uint64_t s_off = 0, bytes = 0; // stencil from the first slice; BO size
    uint32_t align = 0, db_fmt = 0;
    bool depth = false, stencil = false;
    // offset of the first slice in a BO at GPU address mc
    uint64_t start(uint64_t mc) const { return ((mc + align - 1u) & ~uint64_t{align - 1u}) - mc; }
};
bool gcn_ms_layout(const GcnDev* d, gpu::pipe::PipeFmt fmt, uint32_t samples, uint32_t width, uint32_t height,
                   uint32_t layers, GcnMsLayout& o);

// --- GART (gcn_gart.cc) ---
// SH_MEM_* apertures of all 16 VMIDs, SRBM_GFX_CNTL back at VMID 0
void gcn_sh_mem_init(GcnDev* d);
// AGP aperture closed, system aperture misses to the reserved default page
void gcn_mc_apertures(GcnDev* d);
// Places the GART after the FB in MC space with up to `want` bytes and sets hw_sys_take/give; nullptr or the refusal
const char* gcn_gart_init(GcnDev* d, uint64_t want);
// CPU view of [off, off + bytes) in VRAM or one system map, nullptr otherwise
volatile uint8_t* gcn_mem_cpu(const GcnDev* d, uint64_t off, uint64_t bytes);
// With the debug setting trace: one operation of the op log (ops= in ctl), name and values; ok: drawn, else refused
void gcn_trace_op(GcnDev* d, const char* name, const uint32_t* v, uint32_t n, bool ok);
// [off, off + bytes) lies in VRAM or one system map
bool     gcn_mem_gpu(const GcnDev* d, uint64_t off, uint64_t bytes);
// [off, off + bytes) lies in one system map: GPU reads go through L2, which keeps no copy across operations
bool     gcn_mem_sys(const GcnDev* d, uint64_t off, uint64_t bytes);
// Before CP DMA reads [off, off + bytes): L2 invalidated when the range is in system pages
bool     gcn_sys_read_sync(GcnDev* d, uint64_t off, uint64_t bytes);

// --- GCN ISA Shader Encoder (GFX6 SI / GFX7 CIK / GFX8 VI / GFX9 wave64) ---
struct GcnShaderProg {
    gpu::Vec<uint32_t> code;
    uint32_t count = 0u;
    GcnGen   gen = GcnGen::kCik;
    bool     overflow = false; // out of memory

    void emit(uint32_t dw) {
        if (code.push(dw)) ++count;
        else overflow = true;
    }

    // SOPP (32-bit): 1011 1111 1 | OP[6:0] | SIMM16[15:0]
    void s_nop(uint16_t cnt = 0u)        { emit(0xBF800000u | (0u << 16) | cnt); }
    void s_endpgm()                      { emit(0xBF810000u); }
    uint32_t s_branch(int16_t rel = 0)   { const uint32_t pos = count; emit(0xBF820000u | static_cast<uint16_t>(rel)); return pos; }
    uint32_t s_cbranch_execz(int16_t rel = 0) { const uint32_t pos = count; emit(0xBF880000u | static_cast<uint16_t>(rel)); return pos; }
    void patch_branch(uint32_t br_pos, uint32_t target_pos) {
        if (br_pos < count) {
            const int32_t rel = static_cast<int32_t>(target_pos) - static_cast<int32_t>(br_pos) - 1;
            code[br_pos] = (code[br_pos] & 0xFFFF0000u) | static_cast<uint16_t>(rel);
        }
    }
    void s_waitcnt(uint8_t vmcnt, uint8_t expcnt, uint8_t lgkmcnt) {
        const uint16_t imm = static_cast<uint16_t>((vmcnt & 0xFu) |
                                                   ((expcnt & 0x7u) << 4) |
                                                   ((lgkmcnt & 0xFu) << 8) |
                                                   (gen == GcnGen::kGfx9 ? (vmcnt & 0x30u) << 10 : 0u));
        emit(0xBF8C0000u | imm);
    }

    // SOP1 (32-bit): 1011 1110 1 | SDST[6:0] | OP[7:0] | SSRC0[7:0]
    void sop1(uint32_t op_si_cik, uint32_t op_vi, uint8_t sdst, uint8_t ssrc0) {
        const uint32_t op = (gen >= GcnGen::kVi) ? op_vi : op_si_cik;
        emit(0xBE800000u | ((sdst & 0x7Fu) << 16) | ((op & 0xFFu) << 8) | ssrc0);
    }
    void s_mov_b32(uint8_t sdst, uint8_t ssrc0)        { sop1(3u,  0u,  sdst, ssrc0); }
    void s_mov_b64(uint8_t sdst, uint8_t ssrc0)        { sop1(4u,  1u,  sdst, ssrc0); }
    void s_wqm_b64(uint8_t sdst, uint8_t ssrc0)        { sop1(10u, 7u,  sdst, ssrc0); }
    void s_and_saveexec_b64(uint8_t sdst, uint8_t s0)  { sop1(36u, 32u, sdst, s0); }

    // SOP2 (32-bit): 10 | OP[6:0] | SDST[6:0] | SSRC1[7:0] | SSRC0[7:0]
    void sop2(uint32_t op_si_cik, uint32_t op_vi, uint8_t sdst, uint8_t ssrc0, uint8_t ssrc1) {
        const uint32_t op = (gen >= GcnGen::kVi) ? op_vi : op_si_cik;
        emit(0x80000000u | ((op & 0x7Fu) << 23) | ((sdst & 0x7Fu) << 16) |
             ((ssrc1 & 0xFFu) << 8) | (ssrc0 & 0xFFu));
    }
    void s_and_b64(uint8_t d, uint8_t s0, uint8_t s1)   { sop2(15u, 13u, d, s0, s1); }
    void s_or_b64(uint8_t d, uint8_t s0, uint8_t s1)    { sop2(17u, 15u, d, s0, s1); }
    void s_xor_b64(uint8_t d, uint8_t s0, uint8_t s1)   { sop2(19u, 17u, d, s0, s1); }
    void s_andn2_b64(uint8_t d, uint8_t s0, uint8_t s1) { sop2(21u, 19u, d, s0, s1); }

    // SMRD (SI/CIK 32-bit) / SMEM (VI 64-bit): op_si_cik: 0=dword, 1=dwordx2, 2=dwordx4, 3=dwordx8
    void s_load_dwords(uint8_t op_si_cik, uint8_t sdst, uint8_t sbase_sgpr, uint8_t imm_dw) {
        if (gen >= GcnGen::kVi) {
            emit(0xC0000000u | (static_cast<uint32_t>(op_si_cik & 0xFFu) << 18) | (1u << 17) |
                 ((sdst & 0x7Fu) << 6) | ((sbase_sgpr >> 1) & 0x3Fu));
            emit(static_cast<uint32_t>(imm_dw) * 4u);
        } else {
            emit(0xC0000000u | (static_cast<uint32_t>(op_si_cik & 0x1Fu) << 22) |
                 ((sdst & 0x7Fu) << 15) | (((sbase_sgpr >> 1) & 0x3Fu) << 9) |
                 (1u << 8) | imm_dw);
        }
    }

    // VOPC (32-bit): v_cmp_OP_{f32,i32,u32} vcc, src0, vsrc1
    // op: 1=LT, 2=EQ, 3=LE, 4=GT, 5=NE/LG, 6=GE
    void v_cmp_f32(uint8_t op, uint16_t src0, uint8_t vsrc1) {
        const uint32_t op_enc = (gen >= GcnGen::kVi) ? (0x40u + op) : op;
        emit(0x7C000000u | ((op_enc & 0xFFu) << 17) |
             (static_cast<uint32_t>(vsrc1) << 9) | (src0 & 0x1FFu));
    }
    void v_cmp_i32(uint8_t op, uint16_t src0, uint8_t vsrc1) {
        const uint32_t op_enc = (gen >= GcnGen::kVi) ? (0xC0u + op) : (0x80u + op);
        emit(0x7C000000u | ((op_enc & 0xFFu) << 17) |
             (static_cast<uint32_t>(vsrc1) << 9) | (src0 & 0x1FFu));
    }
    void v_cmp_u32(uint8_t op, uint16_t src0, uint8_t vsrc1) {
        const uint32_t op_enc = (gen >= GcnGen::kVi) ? (0xC8u + op) : (0xC0u + op);
        emit(0x7C000000u | ((op_enc & 0xFFu) << 17) |
             (static_cast<uint32_t>(vsrc1) << 9) | (src0 & 0x1FFu));
    }

    // VOP1 (32-bit): 0111 111 | VDST[7:0] | OP[7:0] | SRC0[8:0]
    void vop1(uint32_t op_si_cik, uint32_t op_vi, uint8_t vdst, uint16_t src0) {
        const uint32_t op = (gen >= GcnGen::kVi) ? op_vi : op_si_cik;
        emit(0x7E000000u | (static_cast<uint32_t>(vdst) << 17) | ((op & 0xFFu) << 9) | (src0 & 0x1FFu));
    }
    void v_mov_b32(uint8_t d, uint16_t s0)     { vop1(1u,  1u,  d, s0); }
    void v_cvt_f32_i32(uint8_t d, uint16_t s0) { vop1(5u,  5u,  d, s0); }
    void v_cvt_f32_u32(uint8_t d, uint16_t s0) { vop1(6u,  6u,  d, s0); }
    void v_cvt_u32_f32(uint8_t d, uint16_t s0) { vop1(7u,  7u,  d, s0); }
    void v_cvt_i32_f32(uint8_t d, uint16_t s0) { vop1(8u,  8u,  d, s0); }
    void v_fract_f32(uint8_t d, uint16_t s0)   { vop1(32u, 27u, d, s0); }
    void v_trunc_f32(uint8_t d, uint16_t s0)   { vop1(33u, 28u, d, s0); }
    void v_ceil_f32(uint8_t d, uint16_t s0)    { vop1(34u, 29u, d, s0); }
    void v_rndne_f32(uint8_t d, uint16_t s0)   { vop1(35u, 30u, d, s0); }
    void v_floor_f32(uint8_t d, uint16_t s0)   { vop1(36u, 31u, d, s0); }
    void v_exp_f32(uint8_t d, uint16_t s0)     { vop1(37u, 32u, d, s0); }
    void v_log_f32(uint8_t d, uint16_t s0)     { vop1(39u, 33u, d, s0); }
    void v_rcp_f32(uint8_t d, uint16_t s0)     { vop1(42u, 34u, d, s0); }
    void v_rsq_f32(uint8_t d, uint16_t s0)     { vop1(46u, 36u, d, s0); }
    void v_sqrt_f32(uint8_t d, uint16_t s0)    { vop1(51u, 39u, d, s0); }
    void v_sin_f32(uint8_t d, uint16_t s0)     { vop1(53u, 41u, d, s0); }
    void v_cos_f32(uint8_t d, uint16_t s0)     { vop1(54u, 42u, d, s0); }
    void v_not_b32(uint8_t d, uint16_t s0)     { vop1(55u, 43u, d, s0); }

    void v_mov_imm32(uint8_t d, uint32_t imm) {
        v_mov_b32(d, 255u);
        emit(imm);
    }

    // VOP2 (32-bit): 0 | OP[5:0] | VDST[7:0] | VSRC1[7:0] | SRC0[8:0]
    void vop2(uint32_t op_si_cik, uint32_t op_vi, uint8_t vdst, uint16_t src0, uint8_t vsrc1) {
        const uint32_t op = (gen >= GcnGen::kVi) ? op_vi : op_si_cik;
        emit(((op & 0x3Fu) << 25) | (static_cast<uint32_t>(vdst) << 17) |
             (static_cast<uint32_t>(vsrc1) << 9) | (src0 & 0x1FFu));
    }
    void v_cndmask_b32(uint8_t d, uint16_t s0, uint8_t v1) { vop2(0u,  0u,  d, s0, v1); }
    void v_add_f32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(3u,  1u,  d, s0, v1); }
    void v_sub_f32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(4u,  2u,  d, s0, v1); }
    void v_subrev_f32(uint8_t d, uint16_t s0, uint8_t v1)  { vop2(5u,  3u,  d, s0, v1); }
    void v_mul_f32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(8u,  5u,  d, s0, v1); }
    void v_min_f32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(15u, 10u, d, s0, v1); }
    void v_max_f32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(16u, 11u, d, s0, v1); }
    void v_min_i32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(17u, 12u, d, s0, v1); }
    void v_max_i32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(18u, 13u, d, s0, v1); }
    void v_min_u32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(19u, 14u, d, s0, v1); }
    void v_max_u32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(20u, 15u, d, s0, v1); }
    void v_lshrrev_b32(uint8_t d, uint16_t s0, uint8_t v1) { vop2(22u, 16u, d, s0, v1); }
    void v_ashrrev_i32(uint8_t d, uint16_t s0, uint8_t v1) { vop2(24u, 17u, d, s0, v1); }
    void v_lshlrev_b32(uint8_t d, uint16_t s0, uint8_t v1) { vop2(26u, 18u, d, s0, v1); }
    void v_and_b32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(27u, 19u, d, s0, v1); }
    void v_or_b32(uint8_t d, uint16_t s0, uint8_t v1)      { vop2(28u, 20u, d, s0, v1); }
    void v_xor_b32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(29u, 21u, d, s0, v1); }
    void v_mac_f32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(31u, 22u, d, s0, v1); }
    void v_add_i32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(37u, 25u, d, s0, v1); }
    void v_sub_i32(uint8_t d, uint16_t s0, uint8_t v1)     { vop2(38u, 26u, d, s0, v1); }

    // VOP2 with a literal K: v_madmk d = s0 * K + v1, v_madak d = s0 * v1 + K
    void v_madmk_f32(uint8_t d, uint16_t s0, uint8_t v1, uint32_t k) { vop2(32u, 23u, d, s0, v1); emit(k); }
    void v_madak_f32(uint8_t d, uint16_t s0, uint8_t v1, uint32_t k) { vop2(33u, 24u, d, s0, v1); emit(k); }

    // VOP3a (64-bit): OP[25:17] on SI/CIK, OP[25:16] on VI; ABS[10:8]; SRC0..2 9-bit, NEG[31:29]
    void vop3(uint32_t op_si_cik, uint32_t op_vi, uint8_t d, uint16_t s0, uint16_t s1, uint16_t s2 = 0u,
              uint8_t abs = 0u, uint8_t neg = 0u) {
        if (gen >= GcnGen::kVi) emit(0xD0000000u | ((op_vi & 0x3FFu) << 16) | ((abs & 7u) << 8) | d);
        else                    emit(0xD0000000u | ((op_si_cik & 0x1FFu) << 17) | ((abs & 7u) << 8) | d);
        emit((s0 & 0x1FFu) | ((static_cast<uint32_t>(s1) & 0x1FFu) << 9) | ((static_cast<uint32_t>(s2) & 0x1FFu) << 18) |
             ((neg & 7u) << 29));
    }
    void v_mul_lo_u32(uint8_t d, uint16_t s0, uint16_t s1) { vop3(0x169u, 0x285u, d, s0, s1); }
    void v_mul_hi_u32(uint8_t d, uint16_t s0, uint16_t s1) { vop3(0x16Au, 0x286u, d, s0, s1); }
    void v_bfe_u32(uint8_t d, uint16_t s0, uint16_t s1, uint16_t s2) { vop3(0x148u, 0x1C8u, d, s0, s1, s2); }
    // Cube face coordinates of the direction (s0, s1, s2): face id, sc, tc and 2 * major axis (aco_opcodes.py)
    void v_cubeid_f32(uint8_t d, uint16_t x, uint16_t y, uint16_t z) { vop3(0x144u, 0x1C4u, d, x, y, z); }
    void v_cubesc_f32(uint8_t d, uint16_t x, uint16_t y, uint16_t z) { vop3(0x145u, 0x1C5u, d, x, y, z); }
    void v_cubetc_f32(uint8_t d, uint16_t x, uint16_t y, uint16_t z) { vop3(0x146u, 0x1C6u, d, x, y, z); }
    void v_cubema_f32(uint8_t d, uint16_t x, uint16_t y, uint16_t z) { vop3(0x147u, 0x1C7u, d, x, y, z); }

    // VINTRP (32-bit): PS attribute interpolation
    void v_interp(uint32_t op, uint8_t vdst, uint8_t vsrc, uint8_t attr, uint8_t chan) {
        const uint32_t prefix = (gen >= GcnGen::kVi) ? 0xD4000000u : 0xC8000000u;
        emit(prefix | (static_cast<uint32_t>(vdst) << 18) | ((op & 3u) << 16) |
             ((attr & 0x3Fu) << 10) | ((chan & 3u) << 8) | vsrc);
    }
    void v_interp_attr4(uint8_t dst_base, uint8_t attr, uint8_t v_i, uint8_t v_j) {
        for (uint8_t c = 0; c < 4u; ++c) {
            v_interp(0u, static_cast<uint8_t>(dst_base + c), v_i, attr, c);
            v_interp(1u, static_cast<uint8_t>(dst_base + c), v_j, attr, c);
        }
    }
    void v_interp_flat4(uint8_t dst_base, uint8_t attr) {
        for (uint8_t c = 0; c < 4u; ++c) {
            v_interp(2u, static_cast<uint8_t>(dst_base + c), 2u, attr, c); // P0 (provoking)
        }
    }

    // MUBUF (64-bit)
    void mubuf_load(uint32_t op, uint8_t vdata, uint8_t vaddr, uint8_t srsrc_sgpr,
                    uint16_t offset, bool idxen, bool offen, bool glc = false) {
        const uint32_t w0 = 0xE0000000u | ((op & 0x7Fu) << 18) |
                            (glc ? (1u << 14) : 0u) |
                            (idxen ? (1u << 13) : 0u) | (offen ? (1u << 12) : 0u) |
                            (offset & 0xFFFu);
        const uint32_t w1 = vaddr | (static_cast<uint32_t>(vdata) << 8) |
                            (((srsrc_sgpr >> 2) & 0x1Fu) << 16) | (128u << 24);
        emit(w0);
        emit(w1);
    }

    // DS_SWIZZLE_B32 (64-bit): quad-lane swizzle for dFdx / dFdy without LDS allocation
    // Opcode is 53 (0x35) at bit 18 on SI/CIK, and 61 (0x3D) at bit 17 on VI.
    void ds_swizzle_b32(uint8_t vdst, uint8_t vsrc, uint16_t offset16) {
        const uint32_t op = (gen >= GcnGen::kVi) ? 61u : 53u;
        const uint32_t op_shift = (gen >= GcnGen::kVi) ? 17u : 18u;
        emit(0xD8000000u | (op << op_shift) | static_cast<uint32_t>(offset16));
        emit((static_cast<uint32_t>(vdst) << 24) | static_cast<uint32_t>(vsrc));
    }

    // MIMG load (64-bit): op=0 IMAGE_LOAD, 1 IMAGE_LOAD_MIP (unnormalized integer coords, no sampler);
    // da (bit 14, GFX6-9) declares an array or cube address with the slice after the coordinates
    void mimg_load_op(uint32_t op, uint8_t vdata, uint8_t vaddr, uint8_t srsrc_sgpr, uint8_t dmask = 0xFu,
                      bool da = false) {
        const uint32_t w0 = 0xF0000000u | ((op & 0x7Fu) << 18) | (da ? (1u << 14) : 0u) | (1u << 12) /*UNRM*/ |
                            ((dmask & 0xFu) << 8);
        const uint32_t w1 = vaddr | (static_cast<uint32_t>(vdata) << 8) |
                            (((srsrc_sgpr >> 2) & 0x1Fu) << 16);
        emit(w0);
        emit(w1);
    }

    // MIMG (64-bit): op=32 IMAGE_SAMPLE, 36 IMAGE_SAMPLE_L, 37 IMAGE_SAMPLE_B
    void mimg_sample_op(uint32_t op, uint8_t vdata, uint8_t vaddr, uint8_t srsrc_sgpr,
                        uint8_t ssamp_sgpr, uint8_t dmask = 0xFu, bool da = false) {
        const uint32_t w0 = 0xF0000000u | ((op & 0x7Fu) << 18) | (da ? (1u << 14) : 0u) | ((dmask & 0xFu) << 8);
        const uint32_t w1 = vaddr | (static_cast<uint32_t>(vdata) << 8) |
                            (((srsrc_sgpr >> 2) & 0x1Fu) << 16) |
                            (((ssamp_sgpr >> 2) & 0x1Fu) << 21);
        emit(w0);
        emit(w1);
    }
    void mimg_sample(uint8_t vdata, uint8_t vaddr, uint8_t srsrc_sgpr, uint8_t ssamp_sgpr,
                     uint8_t dmask = 0xFu) {
        mimg_sample_op(32u, vdata, vaddr, srsrc_sgpr, ssamp_sgpr, dmask);
    }

    // EXP (64-bit)
    void exp_out(uint8_t target, uint8_t v0, uint8_t v1, uint8_t v2, uint8_t v3,
                 bool done, bool vm, uint8_t en = 0xFu, bool compr = false) {
        const uint32_t prefix = (gen >= GcnGen::kVi) ? 0xC4000000u : 0xF8000000u;
        const uint32_t w0 = prefix | (en & 0xFu) | ((target & 0x3Fu) << 4) |
                            (compr ? (1u << 10) : 0u) |
                            (done ? (1u << 11) : 0u) | (vm ? (1u << 12) : 0u);
        const uint32_t w1 = v0 | (static_cast<uint32_t>(v1) << 8) |
                            (static_cast<uint32_t>(v2) << 16) |
                            (static_cast<uint32_t>(v3) << 24);
        emit(w0);
        emit(w1);
    }

    // Pack two f32 VGPRs into one fp16x2 VGPR (RTZ)
    void v_cvt_pkrtz_f16_f32(uint8_t vdst, uint8_t vsrc0, uint8_t vsrc1) {
        if (gen >= GcnGen::kVi) {
            emit(0xD0000000u | (0x296u << 16) | vdst);
            emit((256u + static_cast<uint32_t>(vsrc0)) |
                 ((256u + static_cast<uint32_t>(vsrc1)) << 9));
        } else {
            vop2(47u, 47u, vdst, static_cast<uint16_t>(256u + vsrc0), vsrc1);
        }
    }

    void exp_mrt_fp16(uint8_t mrt, uint8_t vr, uint8_t vg, uint8_t vb, uint8_t va, bool done) {
        v_cvt_pkrtz_f16_f32(vr, vr, vg);
        v_cvt_pkrtz_f16_f32(vb, vb, va);
        exp_out(mrt, vr, vb, 0u, 0u, done, true, 0xFu, true);
    }

    void exp_mrt0_fp16(uint8_t vr, uint8_t vg, uint8_t vb, uint8_t va) {
        exp_mrt_fp16(0u, vr, vg, vb, va, true);
    }

    // max_bytes: room at pool_off; larger programs are not written
    bool upload(GcnDev* d, uint32_t pool_off, uint32_t max_bytes) const {
        if (d->shader_va == 0 || overflow || count * 4ull > max_bytes) return false;
        auto* dst = reinterpret_cast<volatile uint32_t*>(d->shader_va + pool_off);
        for (uint32_t i = 0; i < count; ++i) dst[i] = abi::cpu_to_le32(code[i]);
        gcn_hdp_flush(d);
        return true;
    }
};

// --- Compiled gpu::pipe GCN Shader ---
// SPI_SHADER_COL_FORMAT of a colour export (4 bits per MRT)
constexpr uint32_t kGcnSpiZero = 0u, kGcnSpi32R = 1u, kGcnSpi32Gr = 2u, kGcnSpi32Ar = 3u, kGcnSpiFp16Abgr = 4u,
                   kGcnSpiUnorm16Abgr = 5u, kGcnSpiSnorm16Abgr = 6u, kGcnSpiUint16Abgr = 7u, kGcnSpiSint16Abgr = 8u,
                   kGcnSpi32Abgr = 9u;
constexpr uint32_t kGcnColFmtAuto = 0xFFFFFFFFu; // every written MRT in FP16_ABGR (32_ABGR with exp_f32)

struct GcnCgOpts {
    uint8_t rt_count = 1u;   // for color0_all (gl_FragColor broadcast to MRT0..rt_count-1)
    bool    exp_f32 = false; // export 32-bit float ABGR instead of packed FP16_ABGR
    uint32_t col_fmt = kGcnColFmtAuto; // SPI_SHADER_COL_FORMAT the exports follow
    bool    sgpr_init_bug = false; // Tonga / Iceland: every wave allocates 96 SGPRs (Mesa SGPRInitBug)
    uint8_t raster = 0u;     // FS: kGcnFs* raster state the code implements
    uint8_t clamp_mask = 0u; // FS: colour targets whose outputs clamp to [0, 1] (float and normalized ones)
    bool    dual_src = false; // FS: the second colour (Sem::kColor1) exports to MRT1 in target 1's format
    const gpu::pipe::StreamOut* so = nullptr; // VS: buffers and captured outputs of stream output
    // VS as ES of a geometry shader: the GS inputs in ESGS ring order; copy shader: the GS's output vertices
    const struct GcnGsIn* es = nullptr;
    uint32_t es_slots = 0u;
    uint16_t gs_copy_max = 0u;
    uint8_t gs_copy_streams = 1u; // copy shader: vertex streams of the GS, those above 0 for stream output only
    bool vs_primid = false; // VS without a GS: export the VGT primitive id (v2, TES: the patch id) for the FS
    // VS as LS: the control shader's per-vertex inputs in LDS slot order; HS: the evaluation shader's per-vertex
    // and patch inputs in offchip ring slot order
    const struct GcnGsIn* ls = nullptr;
    uint32_t ls_slots = 0u;
    const struct GcnGsIn *tes_vtx = nullptr, *tes_patch = nullptr;
    uint32_t tes_vtx_n = 0u, tes_patch_n = 0u;
    uint8_t tes_domain = 0u; // HS: gpu::shader::Domain of the TES, the tess factors it stores
    bool hs = false;         // HS variant for these TES inputs and domain
    bool edge_flag = false; // VS without a GS: export the edge flag of the vertex from its byte (kGcnVtxEdgeOff)
    uint8_t samples = 0u;   // FS: sample count InterpS takes the standard locations of (0: the input's value)
};
// A per-vertex geometry shader input: its ESGS slot is its position in the list
struct GcnGsIn {
    gpu::shader::Sem sem;
    uint8_t index;
};
constexpr uint8_t kGcnFsTwoSide = 1u << 0; // colour inputs take the back colours on back faces
// polygon stipple on front / back faces: pixels whose bit is 0 in the stipple rows are not written
constexpr uint8_t kGcnFsStippleFront = 1u << 1, kGcnFsStippleBack = 1u << 2;
constexpr uint8_t kGcnFsStipple = kGcnFsStippleFront | kGcnFsStippleBack;
constexpr uint8_t kGcnFsPerSample = 1u << 3; // invocations per sample: inputs at their sample (PS_ITER_SAMPLES)

// Stage texture table: T# (8 dwords) and S# (4 dwords) per unit, then the scratch V# (SPI_TMPRING_SIZE ring).
// Units 0..15 and the fixed descriptors stay below the SI / CIK SMRD immediate limit of 256 dwords; units 16..31
// (storage image reads, texel buffers, input attachments beyond 16 samplers) follow the stipple rows and load
// through an SGPR offset (kGcnTexUnits, kGcnTexUnitsLow above GcnDev).
constexpr uint32_t kGcnTexDwords = 12u;
constexpr uint32_t kGcnScratchDescDw = kGcnTexUnitsLow * kGcnTexDwords;
// Stage texture table after the scratch V#: the stipple V#, the addresses of the graphics stage's storage buffer table
// (a V# per binding, as radeonsi's descriptor lists) and storage image table (GcnImgEntry per image of the shader),
// then the 32 stipple rows, row r for pixel rows y % 32 == r with bit i for x % 32 == i (gcn_pipe.cc orients them)
constexpr uint32_t kGcnStippleDescDw = kGcnScratchDescDw + 4u;
constexpr uint32_t kGcnGfxSbufs = 16u, kGcnGfxSbufPtrDw = kGcnStippleDescDw + 4u, kGcnGfxImgPtrDw = kGcnGfxSbufPtrDw + 2u;
constexpr uint32_t kGcnStippleRowsDw = kGcnGfxSbufPtrDw + 4u;
constexpr uint32_t kGcnTexHighDw = kGcnStippleRowsDw + 32u;
constexpr uint32_t kGcnTexTableDw = kGcnTexHighDw + (kGcnTexUnits - kGcnTexUnitsLow) * kGcnTexDwords;
// Dword offset of unit u's T# in the stage texture table
constexpr uint32_t gcn_tex_dw(uint32_t u) {
    return u < kGcnTexUnitsLow ? u * kGcnTexDwords : kGcnTexHighDw + (u - kGcnTexUnitsLow) * kGcnTexDwords;
}
static_assert(kGcnStippleRowsDw <= 256u, "SMRD dword offsets of the texture table");
static_assert(kGcnGfxSbufs <= gpu::pipe::kMaxGfxStorageBufs && kGcnGfxSbufs <= gpu::pipe::kMaxStorageBufs);
// CS user SGPRs: s[0:1] texture table, s[2:3] constant buffer table, s[4:5] storage buffer V#s, s[6:7] workgroup
// counts, s[8:9] storage image table; the system SGPRs TGID X, Y, Z and the scratch wave offset follow
constexpr uint32_t kGcnCsUserSgprs = 10u;
constexpr uint32_t kGcnCsSgprs = kGcnCsUserSgprs + 4u;
// Storage image table entry: a T# of the level (MIMG), or a format V# of it (OFFEN) in the first four dwords, and its
// geometry; 16 entries keep the SI / CIK SMRD dword offsets of all of them below 256
constexpr uint32_t kGcnMaxImages = 16u, kGcnImgEntryBytes = 64u;
struct GcnImgEntry {
    uint32_t desc[8];
    uint32_t w, h, d;     // texels, rows, layers or slices; 0 when unbound
    uint32_t pitch, slice; // V#: bytes between rows and between layers / slices
    uint32_t shift;       // V#: log2 of the texel bytes
    uint32_t atomics;     // 1: 32-bit integer texels take atomics, 2: 32-bit float ones exchanges only
    uint32_t tsharp;      // 1: desc is a T#
};
static_assert(sizeof(GcnImgEntry) == kGcnImgEntryBytes);

struct GcnPipeShader {
    gpu::shader::Stage stage = gpu::shader::Stage::kVertex;
    uint64_t code_off = 0u;    // video memory offset of the resident code, 256-byte aligned
    uint32_t code_bytes = 0u;
    uint32_t* code = nullptr;  // system memory copy: evicted code is uploaded again
    bool     resident = false;
    bool     code_tail = false; // resident in the tail pool, else in vram_take memory
    uint32_t last_use = 0u;    // draw serial
    bool     uses_scratch = false;     // SCRATCH_EN: spills and temp arrays in the scratch ring
    uint32_t scratch_lane_bytes = 0u;  // per invocation
    uint32_t num_vgprs = 0u;
    uint32_t num_sgprs = 0u;
    uint32_t num_params = 0u; // VS: exported PARAM count; FS: interpolated input count
    uint32_t tex_mask = 0u;   // bitmask of texture units [0..7] sampled
    uint32_t cbuf_mask = 0u;  // bitmask of constant buffers [0..15] read
    uint32_t attrib_mask = 0u;// VS: bitmask of input attribute locations [0..15] read
    bool     uses_frag_coord = false;
    bool     uses_front_face = false;
    bool     uses_instance_id = false;
    bool     vs_primid = false; // VS: exports VSPrimID, needs VGT_PRIMITIVEID_EN and VGPR_COMP_CNT 2
    bool     edge_flag = false; // VS: exports the edge flag (misc vector y), needs USE_VTX_EDGE_FLAG
    bool     writes_point_size = false, writes_layer = false, writes_viewport = false;
    uint8_t  clip_dist_mask = 0u, cull_dist_mask = 0u; // VS: the slots of the 8 distances, clip ones first
    uint8_t  pos_exports = 1u; // VS: POS0 and the misc and distance vectors after it
    bool     uses_kill = false;
    bool     writes_mem = false;  // stores or atomics on storage buffers or images
    bool     early_depth = false; // FS: Module::early_depth
    bool     writes_depth = false;
    bool     writes_mask = false;    // FS: Sem::kSampleMask output (MRTZ B)
    bool     per_sample = false;     // FS: gpu::shader::per_sample() of the module
    bool     interp_sample = false;  // FS: InterpS of an interpolated input, compiled per sample count
    uint8_t  samples = 0u;           // FS: GcnCgOpts::samples compiled for
    uint16_t ps_input_ena = 0u;      // FS: SPI_PS_INPUT_ENA and _ADDR
    bool     color0_all = false;
    bool     exp_f32 = false;
    // FS: export formats and broadcast count compiled for, the module to compile variants from, those variants
    uint32_t col_fmt = kGcnColFmtAuto;
    uint8_t  rt_count = 1u;
    uint8_t  raster = 0u, clamp_mask = 0u; // FS: GcnCgOpts::raster and clamp_mask compiled for
    bool     dual_src = false, writes_color1 = false; // FS: GcnCgOpts::dual_src, a Sem::kColor1 output
    // Geometry: ESGS vec4 slots per vertex (ES, GS), GSVS dwords per vertex and output vertices (GS, copy shader)
    bool     es = false, gs_copy = false;
    uint16_t esgs_slots = 0u, gsvs_comps = 0u, gs_max_vert = 0u;
    uint8_t  gs_streams = 1u;         // GS, copy shader: vertex streams, gsvs_comps each
    uint8_t  so_nbuf = 0u;            // VS: stream output buffers (SO_EN, SO_BASE0..n-1_EN)
    // Tessellation: LS, HS: bytes per input vertex in LDS; HS: output vertices, bytes per output vertex and per patch
    // in LDS, offchip ring slots per vertex and per patch; TES: its slots per vertex, the patch id (VGPR_COMP_CNT 3)
    bool     ls = false, hs = false;
    uint16_t lds_in_stride = 0u, lds_out_vtx = 0u, lds_out_patch = 0u;
    uint8_t  hs_out_cp = 0u, hs_domain = 0u;
    uint8_t  tess_vtx_slots = 0u, tess_patch_slots = 0u;
    bool     tes_primid = false;
    bool     uses_tess_primid = false; // HS, TES: reads the patch id (IA SWITCH_ON_EOI)
    struct GcnSoKey* so = nullptr;    // VS: the stream output or ES slots compiled for, owned
    struct GcnGsInfo* gsi = nullptr;  // GS: its inputs, primitives and copy shader, owned
    struct GcnTessIo* tio = nullptr;  // TCS, TES: GcnTessIo, owned
    struct GcnPsVariants* variants = nullptr;
    uint8_t  mrt_mask = 0u;   // FS: bitmask of MRT outputs written
    // CS: storage buffers used, workgroup size, LDS bytes (shared memory and a dummy dword), local id VGPRs
    uint32_t sbuf_mask = 0u;
    uint32_t local_size[3] = {1u, 1u, 1u};
    uint32_t lds_bytes = 0u;
    uint8_t  tid_comps = 1u;
    // CS storage images: unit of each image table entry (GcnImgEntry)
    uint8_t  img_units[kGcnMaxImages] = {};
    uint32_t img_count = 0u;

    // Varying semantic table for VS->FS SPI_PS_INPUT_CNTL matching: PARAM0..31, SPI_PS_INPUT_CNTL_0..31
    static constexpr uint32_t kMaxParams = 32u;
    struct VaryingInfo {
        gpu::shader::Sem    sem = gpu::shader::Sem::kGeneric;
        uint8_t             index = 0u;
        gpu::shader::Interp interp = gpu::shader::Interp::kSmooth;
    };
    VaryingInfo varyings[kMaxParams]{};
};

// Fragment shader variants for other SPI_SHADER_COL_FORMAT / broadcast counts (radeonsi's colour format key)
// Stream output a VS variant was compiled for
struct GcnSoKey {
    gpu::Vec<gpu::pipe::StreamDecl> decl;
    uint32_t nbuf = 0u, stride[abi::kPipeMaxStreamBuffers] = {}, stream[abi::kPipeMaxStreamBuffers] = {};
    gpu::Vec<GcnGsIn> es; // ES variant: the GS inputs
    gpu::Vec<GcnGsIn> ls, tes_vtx, tes_patch; // LS variant: the TCS inputs; HS variant: the TES inputs
};
struct GcnGsInfo {
    gpu::Vec<GcnGsIn> in;            // per-vertex inputs in ESGS slot order
    gpu::Vec<gpu::shader::Io> out;   // outputs: the copy shader's
    GcnPipeShader* copy = nullptr;   // VS stage reading the GSVS ring
    gpu::shader::GsPrim in_prim = gpu::shader::GsPrim::kPoints, out_prim = gpu::shader::GsPrim::kPoints;
    uint8_t invocations = 1u;
    uint8_t streams = 1u;
};
struct GcnLineGs {
    uint64_t key; // flat output mask, provoking vertex first in bit 63
    GcnPipeShader* gs;
};
// Control and evaluation shaders: the per-vertex inputs (TCS: the LS stores them, TES: the HS stores them), the TES's
// patch inputs and domain; owned by the shader created from the module
struct GcnTessIo {
    gpu::Vec<GcnGsIn> vtx, patch;
    gpu::shader::Domain domain = gpu::shader::Domain::kTriangles;
    gpu::shader::Spacing spacing = gpu::shader::Spacing::kEqual;
    bool ccw = true, points = false;
};
struct GcnPsVariants {
    gpu::Vec<uint8_t> wire;           // gpu::shader::serialize() of the module
    gpu::Vec<GcnPipeShader*> list;
    // Antialiased line quads (core/util/prim_aa.h): the FS coverage variant, a base shader, and its constant
    // buffer; the VS outputs and the line geometry shaders made for them
    GcnPipeShader* line_fs = nullptr;
    uint16_t line_cb = 0u;
    GcnPipeShader* point_fs = nullptr; // FS: the smooth point coverage variant (point_aa_fs)
    bool io_read = false;
    gpu::Vec<gpu::shader::Io> io; // VS: its outputs, FS: its inputs (shader_io)
    gpu::Vec<GcnLineGs> line_gs;
};

// Operations on doubles (gpu::shader::double_bit()) the compiler emits natively
constexpr uint32_t gcn_native_doubles(GcnGen gen) {
    using gpu::shader::Op;
    constexpr Op kAll[] = {Op::kDAdd, Op::kDMul, Op::kDMad, Op::kDFma, Op::kDMin, Op::kDMax, Op::kF2D, Op::kI2D,
                           Op::kU2D, Op::kDLt, Op::kDGe, Op::kDEq, Op::kDNe, Op::kD2F, Op::kD2I, Op::kD2U};
    constexpr Op kGfx7[] = {Op::kDFloor, Op::kDCeil, Op::kDTrunc, Op::kDRound}; // v_floor/ceil/trunc/rndne_f64
    uint32_t n = 0;
    for (Op o : kAll) n |= gpu::shader::double_bit(o);
    if (gen != GcnGen::kSi)
        for (Op o : kGfx7) n |= gpu::shader::double_bit(o);
    return n;
}

// Implemented in gcn_cg.cc
bool gcn_compile_pipe_shader(GcnGen gen, const gpu::shader::Module& ir,
                             GcnShaderProg& out_prog, GcnPipeShader& out_meta,
                             GcnCgOpts opts = {});

// Implemented in gcn_pipe.cc
void gcn_pipe_attach(GcnDev* d);
void gcn_pipe_flush_rt(GcnDev* d);
// Records the DB layout depth surface at vram (draws, clears, blits, the legacy 3D path)
void gcn_zs_seen(GcnDev* d, uint64_t vram, gpu::pipe::PipeFmt fmt, uint32_t width, uint32_t height, uint32_t pitch);

} // namespace fb::gcn
