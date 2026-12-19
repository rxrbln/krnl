// AMD Radeon R300 / R400 / R500 (9500-9800, X300-X850, X1300-X1950) KMS, 2D/3D, US Shader & CP PM4 driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/drm.h"
#include "drivers/common/edid.h"
#include "drivers/common/gpu_util.h"
#include "drivers/common/pm4.h"
#include "drivers/fb_drv.h"

// Native AMD R300 / R400 / R500 (R300, R350, R360, RV350, RV360, RV370, RV380,
// R420, R423, R430, R480, RV410, RS480, RS482, RV515, RV516, R520, RV530, RV560, RV570, R580) driver:
// - Display / KMS: Legacy CRTC1 + PPLL + DDC2B (R300/R400) & AVIVO D1CRTC/D1GRPH/D1CUR + P1PLL + DDC1 (R500)
// - 64x64 ARGB8888 Hardware Cursor (Legacy CRTC1 24+8 alpha on R300/R400, AVIVO D1CUR on R500)
// - 32 KiB CP PM4 Ring Buffer in reserved VRAM tail + GEN_INT SW IRQ fence + RBBM_SOFT_RESET recovery
// - Hardware 2D Blitter (fill, blit, 1bpp mono HOST_DATA expansion, Z16 & Z24S8 clears)
// - Full 3D Pipeline (VAP TCL bypass, SC, RB3D, ZB, TX, RS, FG alpha/fog, 3D_DRAW_IMMD_2)
// - Programmable Fragment Shaders: R300/R400 US (0x4600..0x49FF) & R500 Unified US (GA_US_VECTOR_INDEX/DATA)
//   plus TGSI fragment shader compiler via tgsi_parse_line
//
// BAR0 = linear VRAM aperture (mapped write-combining, driver uses up to 32 MiB).
// BAR2 = 64 KiB MMIO register aperture (0x0000..0xFFFF).


#pragma once

namespace fb::r300 {


// --- Chipset Generation ---
enum class R300Gen : uint8_t {
    kR300 = 0, // R300 / R350 / R360 / RV350 / RV360 / RV370 / RV380
    kR400 = 1, // R420 / R423 / R430 / R480 / RV410 / RS480 / RS482
    kR500 = 2, // RV515 / RV516 / R520 / RV530 / RV560 / RV570 / R580 (AVIVO + R500 US)
};

// --- MMIO Register Offsets (BAR2) ---
// Common / Legacy Clock, IRQ, Reset, MC
constexpr uintptr_t kRegClockCntlIndex      = 0x0008;
constexpr uintptr_t kRegClockCntlData       = 0x000C;
constexpr uintptr_t kRegGenIntCntl          = 0x0040;
constexpr uintptr_t kRegGenIntStatus        = 0x0044;
constexpr uintptr_t kRegCrtcGenCntl         = 0x0050;
constexpr uintptr_t kRegCrtcExtCntl         = 0x0054;
constexpr uintptr_t kRegDacCntl             = 0x0058;
constexpr uintptr_t kRegCrtcStatus          = 0x005C;
constexpr uintptr_t kRegGpioVgaDdc          = 0x0060;
constexpr uintptr_t kRegMcIndIndex          = 0x0070;
constexpr uintptr_t kRegMcIndData           = 0x0074;
constexpr uintptr_t kRegPaletteIndex        = 0x00B0;
constexpr uintptr_t kRegPaletteData         = 0x00B4;
constexpr uintptr_t kRegRbbmSoftReset       = 0x00F0;
constexpr uintptr_t kRegMcFbLocation        = 0x0148;

// Legacy CRTC1 & HW Cursor (R300 / R400)
constexpr uintptr_t kRegCrtcHTotalDisp      = 0x0200;
constexpr uintptr_t kRegCrtcHSyncStrtWid    = 0x0204;
constexpr uintptr_t kRegCrtcVTotalDisp      = 0x0208;
constexpr uintptr_t kRegCrtcVSyncStrtWid    = 0x020C;
constexpr uintptr_t kRegCrtcVlineCrnt       = 0x0210;
constexpr uintptr_t kRegCrtcOffset          = 0x0224;
constexpr uintptr_t kRegCrtcOffsetCntl      = 0x0228;
constexpr uintptr_t kRegCrtcPitch           = 0x022C;
constexpr uintptr_t kRegOvrClr              = 0x0230;
constexpr uintptr_t kRegOvrWidLeftRight     = 0x0234;
constexpr uintptr_t kRegOvrWidTopBottom     = 0x0238;
constexpr uintptr_t kRegDisplayBaseAddr     = 0x023C;
constexpr uintptr_t kRegCurOffset           = 0x0260;
constexpr uintptr_t kRegCurHorzVertPosn     = 0x0264;
constexpr uintptr_t kRegCurHorzVertOff      = 0x0268;
constexpr uintptr_t kRegSurfaceCntl         = 0x0B00;

// AVIVO Display, PLL & DDC1 (R500)
constexpr uintptr_t kRegVgaRenderControl    = 0x0300;
constexpr uintptr_t kRegD1VgaControl        = 0x0330;
constexpr uintptr_t kRegP1PllCntl           = 0x0400;
constexpr uintptr_t kRegP1PllFbDiv          = 0x0418;
constexpr uintptr_t kRegP1PllRefDiv         = 0x041C;
constexpr uintptr_t kRegP1PllPostDiv        = 0x0420;
constexpr uintptr_t kRegD1CrtcHTotal        = 0x6000;
constexpr uintptr_t kRegD1CrtcHBlankStartEnd = 0x6004;
constexpr uintptr_t kRegD1CrtcHSyncA        = 0x6008;
constexpr uintptr_t kRegD1CrtcHSyncACntl    = 0x600C;
constexpr uintptr_t kRegD1CrtcVTotal        = 0x6020;
constexpr uintptr_t kRegD1CrtcVBlankStartEnd = 0x6024;
constexpr uintptr_t kRegD1CrtcVSyncA        = 0x6028;
constexpr uintptr_t kRegD1CrtcVSyncACntl    = 0x602C;
constexpr uintptr_t kRegD1CrtcControl       = 0x6080;
constexpr uintptr_t kRegD1CrtcBlankControl  = 0x6084;
constexpr uintptr_t kRegD1CrtcInterlaceCntl = 0x6088;
constexpr uintptr_t kRegD1CrtcUpdateLock    = 0x60E0;
constexpr uintptr_t kRegD1GrphEnable        = 0x6100;
constexpr uintptr_t kRegD1GrphControl       = 0x6104;
constexpr uintptr_t kRegD1GrphPrimaryAddr   = 0x6110;
constexpr uintptr_t kRegD1GrphSecondaryAddr = 0x6118;
constexpr uintptr_t kRegD1GrphPitch         = 0x6120;
constexpr uintptr_t kRegD1GrphSurfOffX      = 0x6124;
constexpr uintptr_t kRegD1GrphSurfOffY      = 0x6128;
constexpr uintptr_t kRegD1GrphXStart        = 0x612C;
constexpr uintptr_t kRegD1GrphYStart        = 0x6130;
constexpr uintptr_t kRegD1GrphXEnd          = 0x6134;
constexpr uintptr_t kRegD1GrphYEnd          = 0x6138;
constexpr uintptr_t kRegD1GrphUpdate        = 0x6144;
constexpr uintptr_t kRegD1GrphFlipControl   = 0x6148;
constexpr uintptr_t kRegD1CurControl        = 0x6400;
constexpr uintptr_t kRegD1CurSurfaceAddr    = 0x6408;
constexpr uintptr_t kRegD1CurSize           = 0x6410;
constexpr uintptr_t kRegD1CurPosition       = 0x6414;
constexpr uintptr_t kRegD1CurHotSpot        = 0x6418;
constexpr uintptr_t kRegD1CurUpdate         = 0x6424;
constexpr uintptr_t kRegD1ModeDesktopSize   = 0x6530;
constexpr uintptr_t kRegD1ModeViewportStart = 0x6580;
constexpr uintptr_t kRegD1ModeViewportSize  = 0x6584;
constexpr uintptr_t kRegDcGpioDdc1Mask      = 0x7E40;
constexpr uintptr_t kRegDcGpioDdc1A         = 0x7E44;
constexpr uintptr_t kRegDcGpioDdc1En        = 0x7E48;
constexpr uintptr_t kRegDcGpioDdc1Y         = 0x7E4C;

// Command Processor (CP) & RBBM
constexpr uintptr_t kRegCpRbBase            = 0x0700;
constexpr uintptr_t kRegCpRbCntl            = 0x0704;
constexpr uintptr_t kRegCpRbRptrAddr        = 0x070C;
constexpr uintptr_t kRegCpRbRptr            = 0x0710;
constexpr uintptr_t kRegCpRbWptr            = 0x0714;
constexpr uintptr_t kRegCpCsqCntl           = 0x0740;
constexpr uintptr_t kRegRbbmStatus          = 0x0E40;

// 2D GUI Engine & Synchronization
constexpr uintptr_t kRegSrcPitchOffset      = 0x1428;
constexpr uintptr_t kRegDstPitchOffset      = 0x142C;
constexpr uintptr_t kRegSrcYX               = 0x1434;
constexpr uintptr_t kRegDstYX               = 0x1438;
constexpr uintptr_t kRegDstHeightWidth      = 0x143C;
constexpr uintptr_t kRegDpGuiMasterCntl     = 0x146C;
constexpr uintptr_t kRegDpBrushFrgdClr      = 0x147C;
constexpr uintptr_t kRegDpSrcFrgdClr        = 0x15D8;
constexpr uintptr_t kRegDpSrcBkgdClr        = 0x15DC;
constexpr uintptr_t kRegDpCntl              = 0x16C0;
constexpr uintptr_t kRegDpDatatype          = 0x16C4;
constexpr uintptr_t kRegDpWriteMask         = 0x16CC;
constexpr uintptr_t kRegDefaultScBottomR    = 0x16E8;
constexpr uintptr_t kRegScTopLeft           = 0x16EC;
constexpr uintptr_t kRegScBottomRight       = 0x16F0;
constexpr uintptr_t kRegWaitUntil           = 0x1720;
constexpr uintptr_t kRegIsyncCntl           = 0x1724;
constexpr uintptr_t kRegHostData0           = 0x17C0;
constexpr uintptr_t kRegHostDataLast        = 0x17E0;
constexpr uintptr_t kRegRb2dDstCacheCtl     = 0x342C;

// 3D VAP (Vertex Array Processor)
constexpr uintptr_t kRegVapCntl             = 0x2080;
constexpr uintptr_t kRegVapVfCntl           = 0x2084;
constexpr uintptr_t kRegVapOutVtxFmt0       = 0x2090;
constexpr uintptr_t kRegVapOutVtxFmt1       = 0x2094;
constexpr uintptr_t kRegVapVportXscale      = 0x2098;
constexpr uintptr_t kRegVapVportXoffset     = 0x209C;
constexpr uintptr_t kRegVapVportYscale      = 0x20A0;
constexpr uintptr_t kRegVapVportYoffset     = 0x20A4;
constexpr uintptr_t kRegVapVportZscale      = 0x20A8;
constexpr uintptr_t kRegVapVportZoffset     = 0x20AC;
constexpr uintptr_t kRegVapVteCntl          = 0x20B0;
constexpr uintptr_t kRegVapVtxSize          = 0x20B4;
constexpr uintptr_t kRegVapCntlStatus       = 0x2140;
constexpr uintptr_t kRegVapInputRoute0_0    = 0x2150;
constexpr uintptr_t kRegVapInputCntl0       = 0x2180;
constexpr uintptr_t kRegVapInputCntl1       = 0x2184;
constexpr uintptr_t kRegVapInputRoute1_0    = 0x21E0;
constexpr uintptr_t kRegVapClipCntl         = 0x221C;

// 3D GB / GA / SU / SC
constexpr uintptr_t kRegGbTileConfig        = 0x4018;
constexpr uintptr_t kRegR500RsIp0           = 0x4074;
constexpr uintptr_t kRegTxInvalTags         = 0x4100;
constexpr uintptr_t kRegTxEnable            = 0x4104;
constexpr uintptr_t kRegGaUsVectorIndex     = 0x4250;
constexpr uintptr_t kRegGaUsVectorData      = 0x4254;
constexpr uintptr_t kRegGaRoundMode         = 0x428C;
constexpr uintptr_t kRegSuVtxCntl           = 0x42B0;
constexpr uintptr_t kRegSuPolyOffsetEn      = 0x42B4;
constexpr uintptr_t kRegSuCullMode          = 0x42B8;
constexpr uintptr_t kRegRsCount             = 0x4300;
constexpr uintptr_t kRegRsInstCount         = 0x4304;
constexpr uintptr_t kRegR300RsIp0           = 0x4310;
constexpr uintptr_t kRegR500RsInst0         = 0x4320;
constexpr uintptr_t kRegR300RsInst0         = 0x4330;
constexpr uintptr_t kRegScClip0A            = 0x43B0;
constexpr uintptr_t kRegScClip0B            = 0x43B4;
constexpr uintptr_t kRegScClipRule          = 0x43D0;
constexpr uintptr_t kRegScScissor0          = 0x43E0;
constexpr uintptr_t kRegScScissor1          = 0x43E4;

// 3D Texture Units (0..1)
constexpr uintptr_t kRegTxFilter0Base       = 0x4400;
constexpr uintptr_t kRegTxFilter1Base       = 0x4440;
constexpr uintptr_t kRegTxFormat0Base       = 0x4480;
constexpr uintptr_t kRegTxFormat1Base       = 0x44C0;
constexpr uintptr_t kRegTxFormat2Base       = 0x4500;
constexpr uintptr_t kRegTxOffsetBase        = 0x4540;

// 3D Unified Shader (R300/R400 & R500)
constexpr uintptr_t kRegUsConfig            = 0x4600;
constexpr uintptr_t kRegUsPixsize           = 0x4604;
constexpr uintptr_t kRegR300UsCodeOffset    = 0x4608;
constexpr uintptr_t kRegR300UsCodeAddr0     = 0x4610;
constexpr uintptr_t kRegR300UsTexInst0      = 0x4620;
constexpr uintptr_t kRegR500UsCodeAddr      = 0x4630;
constexpr uintptr_t kRegR500UsCodeStart     = 0x4634;
constexpr uintptr_t kRegR500UsCodeRange     = 0x4638;
constexpr uintptr_t kRegR500UsCodeOffset    = 0x463C;
constexpr uintptr_t kRegR500UsOutFmt0       = 0x46A4;
constexpr uintptr_t kRegR300UsAluRgbInst0   = 0x46C0;
constexpr uintptr_t kRegR300UsAluRgbAddr0   = 0x47C0;
constexpr uintptr_t kRegR300UsAluAlphaInst0 = 0x48C0;
constexpr uintptr_t kRegR300UsAluAlphaAddr0 = 0x49C0;
constexpr uintptr_t kRegR300UsAluConstR0    = 0x4C00;

// 3D Fog & Alpha Test (FG)
constexpr uintptr_t kRegFgFogBlend          = 0x4BC0;
constexpr uintptr_t kRegFgFogColorR         = 0x4BC8;
constexpr uintptr_t kRegFgFogColorG         = 0x4BCC;
constexpr uintptr_t kRegFgFogColorB         = 0x4BD0;
constexpr uintptr_t kRegFgAlphaFunc         = 0x4BD4;

// 3D Render Backend Color (RB3D)
constexpr uintptr_t kRegRb3dCctl            = 0x4E00;
constexpr uintptr_t kRegRb3dBlendCntl       = 0x4E04;
constexpr uintptr_t kRegRb3dABlendCntl      = 0x4E08;
constexpr uintptr_t kRegRb3dColorChanMask   = 0x4E0C;
constexpr uintptr_t kRegRb3dRopCntl         = 0x4E18;
constexpr uintptr_t kRegRb3dColorOffset0    = 0x4E28;
constexpr uintptr_t kRegRb3dColorPitch0     = 0x4E38;
constexpr uintptr_t kRegRb3dDstCacheCtl     = 0x4E4C;

// 3D Depth & Stencil (ZB)
constexpr uintptr_t kRegZbCntl              = 0x4F00;
constexpr uintptr_t kRegZbZStencilCntl      = 0x4F04;
constexpr uintptr_t kRegZbStencilRefMask    = 0x4F08;
constexpr uintptr_t kRegZbFormat            = 0x4F10;
constexpr uintptr_t kRegZbZCacheCtl         = 0x4F18;
constexpr uintptr_t kRegZbDepthOffset       = 0x4F20;
constexpr uintptr_t kRegZbDepthPitch        = 0x4F24;

// PM4 Type-3 Opcode for R300/R500 Immediate Draw
constexpr uint32_t kPm4DrawImmd2            = 0x35u;

// Indirect Legacy PLL Register Indices
constexpr uint8_t kPllPpllCntl              = 0x02;
constexpr uint8_t kPllPpllRefDiv            = 0x03;
constexpr uint8_t kPllPpllDiv3              = 0x07;
constexpr uint8_t kPllVclkEcpCntl           = 0x08;
constexpr uint8_t kPllHTotalCntl            = 0x09;

// Bitfields
constexpr uint32_t kPllWrEn                 = 1u << 7;
constexpr uint32_t kPllDivSel3              = 3u << 8;
constexpr uint32_t kPpllReset               = 1u << 0;
constexpr uint32_t kPpllSleep               = 1u << 1;
constexpr uint32_t kPpllAtomicUpdateEn      = 1u << 14;
constexpr uint32_t kPpllVgaAtomicUpdateEn   = 1u << 15;

constexpr uint32_t kCrtcPixWidth32          = 6u << 8;
constexpr uint32_t kCrtcCurEn               = 1u << 16;
constexpr uint32_t kCrtcCurModeArgb         = 2u << 20; // 24-bit color + 8-bit pre-mult alpha
constexpr uint32_t kCrtcCurModeMask         = 3u << 20;
constexpr uint32_t kCrtcExtDispEn           = 1u << 24;
constexpr uint32_t kCrtcEn                  = 1u << 25;

constexpr uint32_t kCrtcVgaAtiLinear        = 1u << 3;
constexpr uint32_t kCrtcXcrtCntEn           = 1u << 4;
constexpr uint32_t kCrtcCrtOn               = 1u << 15;

constexpr uint32_t kDac8BitEn               = 1u << 0;
constexpr uint32_t kDacVgaAdrEn             = 1u << 8;
constexpr uint32_t kDacMaskAll              = 0xFF000000u;

constexpr uint32_t kGenIntSwEn              = 1u << 25;
constexpr uint32_t kGenIntSwTest            = 1u << 25;
constexpr uint32_t kGenIntSwFire            = 1u << 26;

constexpr uint32_t kRbbmFifoMask            = 0x7Fu;
constexpr uint32_t kRbbmGuiActive           = 1u << 31;
constexpr uint32_t kSoftResetEngineMask     = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) |
                                              (1u << 4) | (1u << 5) | (1u << 6) | (1u << 7);

constexpr uint32_t kDstCacheFlushAll        = 0x0Fu;
constexpr uint32_t kDstCacheBusy            = 1u << 31;
constexpr uint32_t kZCacheFlushAll          = 0x03u;

// 2D DP_GUI_MASTER_CNTL flags
constexpr uint32_t kGmcSrcPitchOffCntl      = 1u << 0;
constexpr uint32_t kGmcDstPitchOffCntl      = 1u << 1;
constexpr uint32_t kGmcBrushSolidColor      = 13u << 4;
constexpr uint32_t kGmcBrushNone            = 15u << 4;
constexpr uint32_t kGmcDst16Bpp             = 4u << 8;
constexpr uint32_t kGmcDst32Bpp             = 6u << 8;
constexpr uint32_t kGmcSrcDatatypeMonoFgBg  = 0u << 12;
constexpr uint32_t kGmcSrcDatatypeColor     = 3u << 12;
constexpr uint32_t kGmcRop3SrcCopy          = 0xCCu << 16;
constexpr uint32_t kGmcRop3PatCopy          = 0xF0u << 16;
constexpr uint32_t kGmcDpSrcSourceMem       = 2u << 24;
constexpr uint32_t kGmcDpSrcSourceHost      = 3u << 24;
constexpr uint32_t kGmcClrCmpCntlDis        = 1u << 28;
constexpr uint32_t kGmcAuxClipDis           = 1u << 29;
constexpr uint32_t kDpBytePixOrder          = 1u << 24;

// 3D VAP / VF flags
constexpr uint32_t kVfPrimTriList           = 4u << 0;
constexpr uint32_t kVfPrimWalkRing          = 3u << 4;
constexpr uint32_t kVfRadeonMode            = 1u << 8;
constexpr uint32_t kVapTclBypass            = 1u << 8;

// R300 / R500 Blend Factors
constexpr uint32_t kBlendZero               = 1u;
constexpr uint32_t kBlendOne                = 2u;
constexpr uint32_t kBlendSrcColor           = 3u;
constexpr uint32_t kBlendOneMinusSrcColor   = 4u;
constexpr uint32_t kBlendSrcAlpha           = 5u;
constexpr uint32_t kBlendOneMinusSrcAlpha   = 6u;
constexpr uint32_t kBlendDstAlpha           = 7u;
constexpr uint32_t kBlendOneMinusDstAlpha   = 8u;
constexpr uint32_t kBlendDstColor           = 9u;
constexpr uint32_t kBlendOneMinusDstColor   = 10u;

// --- Reserved VRAM Tail Layout (top 64 KiB of mapped VRAM) ---
// [tail + 0x0000 .. +0x8000): 32 KiB CP PM4 Ring Buffer (8192 dwords)
// [tail + 0x8000 .. +0xC000): 16 KiB 64x64 ARGB8888 HW Cursor Surface
// [tail + 0xC000 .. +0xD000):  4 KiB RPTR Writeback fallback scratch
constexpr uint32_t kTailReserveBytes        = 64u * 1024u;
constexpr uint32_t kRingOffRel              = 0x0000u;
constexpr uint32_t kRingBytes               = 32u * 1024u;
constexpr uint32_t kRingDwords              = kRingBytes >> 2;
constexpr uint32_t kRingMaskDw              = kRingDwords - 1u;
constexpr uint32_t kCursorOffRel            = 0x8000u;
constexpr uint32_t kWbFallbackRel           = 0xC000u;

constexpr uint32_t kDmaWbBytes              = 4096u;
constexpr size_t   kMaxCustomShaders        = 16u;

// --- Compiled Fragment Shader Representation ---
struct R300UsProgram {
    uint32_t tex_count = 0;
    uint32_t alu_count = 0;
    uint32_t max_temp = 0;
    uint32_t tex_inst[16]{};
    uint32_t alu_rgb_inst[32]{};
    uint32_t alu_rgb_addr[32]{};
    uint32_t alu_alpha_inst[32]{};
    uint32_t alu_alpha_addr[32]{};
};

struct R500UsInst {
    uint32_t w[6]{};
};

struct R500UsProgram {
    uint32_t   count = 0;
    uint32_t   max_temp = 0;
    R500UsInst inst[48]{};
};

struct R300ShaderSlot {
    uint32_t      id = 0;
    bool          valid = false;
    bool          is_r500 = false;
    R300UsProgram r300{};
    R500UsProgram r500{};
};

struct R300TexMeta {
    uint8_t  fmt = 0;        // 0=ARGB8888, 1=RGB565, 2=ARGB4444, 3=ARGB1555
    uint8_t  mip_levels = 1; // 1..5
    uint32_t mip_off[4]{};
};

struct R300Dev {
    FbDev          base{};
    abi::IoRing*   ring = nullptr;
    uintptr_t      mmio = 0;
    uint16_t       device_id = 0;
    uint32_t       irq = 0;
    bool           irq_claimed = false;
    bool           cp_ucode_loaded = false;
    R300Gen        gen = R300Gen::kR300;
    bool           is_r500 = false;

    uint32_t       mc_fb_base = 0;
    uint32_t       scanout_vram_off = 0;
    uint32_t       ring_vram_off = 0;
    uintptr_t      ring_va = 0;
    uint32_t       cursor_vram_off = 0;
    uintptr_t      cursor_va = 0;
    uint32_t       wb_mc = 0;
    uintptr_t      wb_va = 0;

    // CP Ring state
    bool           cp_enabled = false;
    bool           cp_3d_dirty = false;
    bool           cp_2d_dirty = false;
    uint32_t       cp_csq_cntl = 0;
    uint32_t       cp_wptr = 0;
    uint32_t       cp_pending = 0;
    uint32_t       cp_reset_count = 0;

    // Cursor state
    int32_t        cur_x = 0;
    int32_t        cur_y = 0;
    uint32_t       cur_hot_x = 0;
    uint32_t       cur_hot_y = 0;
    bool           cur_ready = false;
    bool           cur_visible = false;

    // EDID preferred mode
    EdidModeInfo   edid{};

    // 3D pipeline state
    uint32_t       state_flags = 0u;
    uint32_t       sc_x = 0u, sc_y = 0u, sc_w = 0u, sc_h = 0u;
    uint32_t       alpha_func = 4u; // GL_GREATER
    uint8_t        alpha_ref = 128u;
    bool           fog_enabled = false;
    uint32_t       fog_rgb = 0u;
    bool           z_is_24s8 = false;
    uint32_t       stencil_func = 7u; // GL_ALWAYS
    uint8_t        stencil_ref = 0u;
    uint8_t        stencil_mask = 0xFFu;
    uint8_t        stencil_writemask = 0xFFu;
    uint32_t       stencil_sfail = 0u;
    uint32_t       stencil_zfail = 0u;
    uint32_t       stencil_zpass = 0u;
    R300TexMeta    tex_meta[2]{};

    // Custom TGSI fragment shaders
    R300ShaderSlot shaders[kMaxCustomShaders]{};
    uint32_t       bound_fs_id = 0u;

    // Dirty-state cache
    bool           state_dirty = true;
    bool           static_inited = false;
    uint32_t       last_dst_off = 0xFFFFFFFFu;
    uint32_t       last_dst_pitch = 0xFFFFFFFFu;
    uint32_t       last_z_off = 0xFFFFFFFFu;
    uint32_t       last_z_pitch = 0xFFFFFFFFu;
    uint32_t       last_z_fmt = 0xFFFFFFFFu;
    uint32_t       last_zb_cntl = 0xFFFFFFFFu;
    uint32_t       last_zstencil = 0xFFFFFFFFu;
    uint32_t       last_stencilref = 0xFFFFFFFFu;
    uint32_t       last_blend = 0xFFFFFFFFu;
    uint32_t       last_ablend = 0xFFFFFFFFu;
    uint32_t       last_sc0 = 0xFFFFFFFFu;
    uint32_t       last_sc1 = 0xFFFFFFFFu;
    uint32_t       last_alpha = 0xFFFFFFFFu;
    uint32_t       last_fog_blend = 0xFFFFFFFFu;
    uint32_t       last_fog_rgb = 0xFFFFFFFFu;
    uint32_t       last_tx_enable = 0xFFFFFFFFu;
    uint32_t       last_shader_key = 0xFFFFFFFFu;
    uint32_t       last_vtx_key = 0xFFFFFFFFu;
    uint32_t       last_tx_filter0[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t       last_tx_format0[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t       last_tx_format1[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t       last_tx_format2[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t       last_tx_offset[2]  = {0xFFFFFFFFu, 0xFFFFFFFFu};
};

extern R300Dev g_r300;
extern const i2c::BitBangOps kR300DdcOps;

uintptr_t r300_dma_va_base();
void r300_invalidate_cache(R300Dev* d);
const char* r300_classify(uint16_t dev_id, R300Gen* out_gen);
void r300_ddc_set_lines(void* ctx, bool sda_hi, bool scl_hi);
bool r300_ddc_get_sda(void* ctx);
bool r300_ddc_get_scl(void* ctx);
bool r300_probe_edid(R300Dev* d);
void r300_wait_fifo(R300Dev* d, uint32_t entries);
void r300_flush_caches_mmio(R300Dev* d);
bool r300_cp_flush(R300Dev* d);
void r300_cp_reserve(R300Dev* d, uint32_t dwords);
void r300_emit_reg(R300Dev* d, uintptr_t reg, uint32_t val);
void r300_emit_reg_seq(R300Dev* d, uintptr_t reg, const uint32_t* vals, uint32_t count);
void r300_cp_init(R300Dev* d);
void r300_engine_reset(R300Dev* d);
void r300_wait_idle_mmio(R300Dev* d);
void r300_sync_3d_to_2d(R300Dev* d);
void r300_sync_2d_to_3d(R300Dev* d);
void r300_hw_wait_idle(FbDev* self);
void r300_set_legacy_pll(R300Dev* d, uint32_t dotclk_khz);
void r500_set_avivo_pll(R300Dev* d, uint32_t dotclk_khz);
bool r300_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
bool r300_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool r300_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool r300_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
void r300_init_2d(R300Dev* d);
bool r300_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool r300_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool r300_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           uint32_t fg_rgb, uint32_t bg_rgb,
                           const uint8_t* bits, size_t bits_len);
bool r300_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                       uint32_t w, uint32_t h, uint16_t z16);
bool r300_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                         uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t clear_mask);
void r300_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                          uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh);
void r300_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8);
void r300_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb);
void r300_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                         uint32_t sfail, uint32_t zfail, uint32_t zpass);
void r300_hw_set_z_format(FbDev* self, bool z24s8);
void r300_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                          uint8_t mip_levels, const uint32_t* mip_off);
bool r300_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const uint32_t* pixels);
uint32_t r300_map_tgsi_reg(const TgsiReg& reg);
uint32_t r300_rgb_swiz_from_tgsi(const TgsiReg& r);
bool r300_compile_tgsi(bool is_r500, const char* tgsi, size_t len, R300ShaderSlot* slot);
bool r300_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                           const char* tgsi, size_t len);
bool r300_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id);
void r300_emit_r300_us(R300Dev* d, const R300UsProgram& p);
void r300_emit_r500_us(R300Dev* d, const R500UsProgram& p);
void r300_emit_static_3d(R300Dev* d);
void r300_emit_tex_unit(R300Dev* d, uint32_t unit, uint32_t tex_vram_off,
                        uint32_t tex_w, uint32_t tex_h,
                        bool linear, bool clamp_u, bool clamp_v,
                        bool mirror_u, bool mirror_v, bool mipmap);
void r300_emit_rs_and_vap(R300Dev* d, uint32_t tex_count, bool has_color1);
void r300_emit_3d_state(R300Dev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                        uint32_t z_vram_off, bool z_write,
                        uint32_t tex_count,
                        uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                        uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                        uint32_t tex1_flags, bool has_color1);
void r300_begin_draw_immd2(R300Dev* d, uint32_t vcount, uint32_t vtx_dwords);
bool r300_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t z_vram_off, bool z_write,
                              int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                              int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                              int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2);
bool r300_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                          int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                          int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2);
bool r300_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                           const abi::GpuTexVertex3dZ* verts, uint32_t tri_count);
bool r300_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags,
                                const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count);
bool r300_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuWarpVtx1F* verts, uint32_t tri_count);
bool r300_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuWarpVtx2F* verts, uint32_t tri_count);


inline void r300_mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

inline uint32_t r32(const R300Dev* d, uintptr_t reg) { return mmio_r32(d->mmio, reg); }
inline void     w32(const R300Dev* d, uintptr_t reg, uint32_t v) { mmio_w32(d->mmio, reg, v); r300_mb(); }

inline void r300_cp_push(R300Dev* d, uint32_t dw) {
    auto* rb = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    rb[d->cp_wptr] = abi::cpu_to_le32(dw);
    d->cp_wptr = (d->cp_wptr + 1u) & kRingMaskDw;
    ++d->cp_pending;
}

inline void r300_set_cached(R300Dev* d, uint32_t& slot, uintptr_t reg, uint32_t val) {
    if (!d->state_dirty && slot == val) return;
    slot = val;
    r300_emit_reg(d, reg, val);
}

// --- Legacy Indirect PLL (R300 / R400) ---
inline uint32_t r_pll(const R300Dev* d, uint8_t idx) {
    w32(d, kRegClockCntlIndex, (r32(d, kRegClockCntlIndex) & ~0xBFu) | static_cast<uint32_t>(idx & 0x3Fu));
    return r32(d, kRegClockCntlData);
}

inline void w_pll(const R300Dev* d, uint8_t idx, uint32_t val) {
    w32(d, kRegClockCntlIndex, (r32(d, kRegClockCntlIndex) & ~0xBFu) |
        static_cast<uint32_t>(idx & 0x3Fu) | kPllWrEn);
    w32(d, kRegClockCntlData, val);
}

// --- Hardware 2D Blitter ---
inline uint64_t r300_hw_pitch_bytes(uint32_t pitch_px, uint32_t bpp_bytes) {
    return (static_cast<uint64_t>(pitch_px) * bpp_bytes + 63u) & ~uint64_t(63u);
}

inline uint32_t r300_pitch_offset_bpp(uint32_t mc_base, uint32_t vram_off, uint32_t pitch_px, uint32_t bpp_bytes) {
    const uint32_t pitch_64b = ((pitch_px * bpp_bytes) + 63u) >> 6;
    const uint32_t off_1k    = (mc_base + vram_off) >> 10;
    return (pitch_64b << 22) | (off_1k & 0x3FFFFFu);
}

// --- 3D Pipeline Helpers & State Emission ---
inline uint32_t r300_map_cmp(uint32_t abi_func) {
    // ABI: 0=NEVER, 1=LESS, 2=EQUAL, 3=LEQUAL, 4=GREATER, 5=NOTEQUAL, 6=GEQUAL, 7=ALWAYS
    // R300/R500: 0=NEVER, 1=LESS, 2=LEQUAL, 3=EQUAL, 4=GEQUAL, 5=GREATER, 6=NEQUAL, 7=ALWAYS
    static constexpr uint32_t kMap[8] = {0u, 1u, 3u, 2u, 5u, 6u, 4u, 7u};
    return kMap[abi_func & 7u];
}

inline uint32_t r300_depth_func(uint32_t sf) {
    if (sf & abi::k3dStateDepthAlways) return 7u;
    if (sf & abi::k3dStateDepthGeq)    return 4u;
    if (sf & abi::k3dStateDepthGt)     return 5u;
    if (sf & abi::k3dStateDepthEq)     return 3u;
    if (sf & abi::k3dStateDepthNeq)    return 6u;
    if (sf & abi::k3dStateDepthLeq)    return 2u;
    return 1u; // LESS
}

inline void r300_push_vtx_dw(R300Dev* d, uint32_t dw) {
    if (d->cp_enabled) {
        r300_cp_push(d, dw);
    } else {
        // Direct MMIO fallback via VAP_VF_CNTL / port data (0x2000)
        r300_wait_fifo(d, 1u);
        w32(d, 0x2000u, dw);
    }
}

namespace r300_us {
void build_fixed_func(R300UsProgram& p, uint32_t tex_count, uint32_t state_flags, uint32_t tex1_flags);
}
namespace r500_us {
void build_fixed_func(R500UsProgram& p, uint32_t tex_count, uint32_t state_flags, uint32_t tex1_flags);
}

} // namespace fb::r300
