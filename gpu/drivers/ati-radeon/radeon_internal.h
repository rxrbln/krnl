// ATI Radeon R100 / RV100 / RV200 (7000/VE, 7200, Mobility M6, 7500) KMS, 2D/3D, DDC/EDID, and CP DMA driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/cursor.h"
#include "abi/drm.h"
#include "abi/endian.h"
#include "drivers/ati-radeon/mmio.h"
#include "drivers/ati-radeon/state.h"
#include "drivers/common/edid.h"
#include "drivers/common/gpu_util.h"
#include "drivers/common/pm4.h"
#include "drivers/fb_drv.h"

// Native ATI Radeon R100 / RV100 / RV200 (Radeon 7000 / VE, 7200, Mobility M6, 7500)
// KMS Modesetting, 2D/3D Hardware Acceleration, Dual-TMU Pipeline, CP DMA Ring & HW Cursor Driver.
// Register layout & sequences verified against Linux/Mesa radeon_reg.h / radeon_state.c / radeonfb.
// BAR0 = linear VRAM framebuffer aperture (up to 32 MiB mapped);
// BAR2 = 64 KiB MMIO register aperture (0x0000..0xFFFF).


#pragma once

namespace fb::radeon {


using namespace radeon;

// --- MMIO Register Offsets (BAR2) ---
constexpr uintptr_t kRegClockCntlIndex    = 0x0008;
constexpr uintptr_t kRegClockCntlData     = 0x000C;
constexpr uintptr_t kRegGenIntCntl        = 0x0040;
constexpr uintptr_t kRegGenIntStatus      = 0x0044;
constexpr uintptr_t kRegCrtcGenCntl       = 0x0050;
constexpr uintptr_t kRegCrtcExtCntl       = 0x0054;
constexpr uintptr_t kRegDacCntl           = 0x0058;
constexpr uintptr_t kRegCrtcStatus        = 0x005C;
constexpr uintptr_t kRegGpioVgaDdc        = 0x0060;
constexpr uintptr_t kRegGpioDviDdc        = 0x0064;
constexpr uintptr_t kRegPaletteIndex      = 0x00B0;
constexpr uintptr_t kRegPaletteData       = 0x00B4;
constexpr uintptr_t kRegRbbmSoftReset     = 0x00F0;
constexpr uintptr_t kRegConfigMemSize     = 0x00F8;
constexpr uintptr_t kRegHostPathCntl      = 0x0130;
constexpr uintptr_t kRegMcFbLocation      = 0x0148;

constexpr uintptr_t kRegCrtcHTotalDisp    = 0x0200;
constexpr uintptr_t kRegCrtcHSyncStrtWid  = 0x0204;
constexpr uintptr_t kRegCrtcVTotalDisp    = 0x0208;
constexpr uintptr_t kRegCrtcVSyncStrtWid  = 0x020C;
constexpr uintptr_t kRegCrtcVlineCrnt     = 0x0210;
constexpr uintptr_t kRegCrtcOffset        = 0x0224;
constexpr uintptr_t kRegCrtcOffsetCntl    = 0x0228;
constexpr uintptr_t kRegCrtcPitch         = 0x022C;
constexpr uintptr_t kRegOvrClr            = 0x0230;
constexpr uintptr_t kRegOvrWidLeftRight   = 0x0234;
constexpr uintptr_t kRegOvrWidTopBottom   = 0x0238;
constexpr uintptr_t kRegDisplayBaseAddr   = 0x023C;

// Hardware Cursor Registers (CRTC1)
constexpr uintptr_t kRegCurOffset         = 0x0260;
constexpr uintptr_t kRegCurHorzVertPosn   = 0x0264;
constexpr uintptr_t kRegCurHorzVertOff    = 0x0268;
constexpr uintptr_t kRegCurClr0           = 0x026C;
constexpr uintptr_t kRegCurClr1           = 0x0270;

constexpr uintptr_t kRegSurfaceCntl       = 0x0B00;
constexpr uintptr_t kRegRbbmStatus        = 0x0E40;

// Command Processor (CP) Bus-Mastering Ring Buffer Registers (R100/RV100/RV200)
constexpr uintptr_t kRegCpRbBase          = 0x0700;
constexpr uintptr_t kRegCpRbCntl          = 0x0704;
constexpr uintptr_t kRegCpRbRptrAddr      = 0x070C;
constexpr uintptr_t kRegCpRbRptr          = 0x0710;
constexpr uintptr_t kRegCpRbWptr          = 0x0714;
constexpr uintptr_t kRegCpCsqCntl         = 0x0740;
constexpr uint32_t  kCpRingDwords         = 2048u; // 8 KiB ring buffer (power of 2)

// CP Packet3 Opcodes (R100/RV100/RV200)
constexpr uint32_t  kCpOpDrawImmd         = 0x29u; // CP_PACKET3_3D_DRAW_IMMD

// Interrupt & Soft-Reset Bitfields
constexpr uint32_t  kGenIntSwEn           = 1u << 25; // GEN_INT_CNTL: SW_INT_ENABLE
constexpr uint32_t  kGenIntSwTest         = 1u << 25; // GEN_INT_STATUS: SW_INT_TEST / ACK
constexpr uint32_t  kGenIntSwFire         = 1u << 26; // GEN_INT_STATUS: SW_INT_FIRE

constexpr uint32_t  kSoftResetCp          = 1u << 0;
constexpr uint32_t  kSoftResetHi          = 1u << 1;
constexpr uint32_t  kSoftResetSe          = 1u << 2;
constexpr uint32_t  kSoftResetRe          = 1u << 3;
constexpr uint32_t  kSoftResetPp          = 1u << 4;
constexpr uint32_t  kSoftResetE2          = 1u << 5;
constexpr uint32_t  kSoftResetRb          = 1u << 6;
constexpr uint32_t  kSoftResetEngineMask  = kSoftResetCp | kSoftResetHi | kSoftResetSe |
                                            kSoftResetRe | kSoftResetPp | kSoftResetE2 | kSoftResetRb;

// 2D GUI Engine & Synchronization Registers (R100/RV100/RV200)
constexpr uintptr_t kRegSrcPitchOffset    = 0x1428;
constexpr uintptr_t kRegDstPitchOffset    = 0x142C;
constexpr uintptr_t kRegSrcYX             = 0x1434;
constexpr uintptr_t kRegDstYX             = 0x1438;
constexpr uintptr_t kRegDstHeightWidth    = 0x143C;
constexpr uintptr_t kRegDpGuiMasterCntl   = 0x146C;
constexpr uintptr_t kRegDpBrushFrgdClr    = 0x147C;
constexpr uintptr_t kRegDpSrcFrgdClr      = 0x15D8;
constexpr uintptr_t kRegDpSrcBkgdClr      = 0x15DC;
constexpr uintptr_t kRegDpCntl            = 0x16C0;
constexpr uintptr_t kRegDpDatatype        = 0x16C4;
constexpr uintptr_t kRegDpWriteMask       = 0x16CC;
constexpr uint32_t  kDpBytePixOrder       = 1u << 24;
constexpr uintptr_t kRegDefaultScBottomR  = 0x16E8;
constexpr uintptr_t kRegScTopLeft         = 0x16EC;
constexpr uintptr_t kRegScBottomRight     = 0x16F0;
constexpr uintptr_t kRegWaitUntil         = 0x1720;
constexpr uintptr_t kRegIsyncCntl         = 0x1724;
constexpr uintptr_t kRegHostData0         = 0x17C0;
constexpr uintptr_t kRegHostDataLast      = 0x17E0;
constexpr uintptr_t kRegRb2dDstCacheCtl   = 0x342C;

// 3D Setup Engine (SE), Pixel Pipeline (PP) & Render Backend (RB3D) Registers (R100/RV100/RV200)
constexpr uintptr_t kRegPpMisc            = 0x1C14;
constexpr uintptr_t kRegPpFogColor        = 0x1C18;
constexpr uintptr_t kRegRb3dBlendCntl     = 0x1C20;
constexpr uintptr_t kRegRb3dDepthOffset   = 0x1C24;
constexpr uintptr_t kRegRb3dDepthPitch    = 0x1C28;
constexpr uintptr_t kRegRb3dZStencilCntl  = 0x1C2C;
constexpr uintptr_t kRegPpCntl            = 0x1C38;
constexpr uintptr_t kRegRb3dCntl          = 0x1C3C;
constexpr uintptr_t kRegRb3dColorOffset   = 0x1C40;
constexpr uintptr_t kRegReWidthHeight     = 0x1C44;
constexpr uintptr_t kRegRb3dColorPitch    = 0x1C48;
constexpr uintptr_t kRegSeCntl            = 0x1C4C;
constexpr uintptr_t kRegSeCoordFmt        = 0x1C50;
constexpr uintptr_t kRegPpTxFilter0       = 0x1C54;
constexpr uintptr_t kRegPpTxFormat0       = 0x1C58;
constexpr uintptr_t kRegPpTxOffset0       = 0x1C5C;
constexpr uintptr_t kRegPpTxCBlend0       = 0x1C60;
constexpr uintptr_t kRegPpTxABlend0       = 0x1C64;
constexpr uintptr_t kRegPpTxFilter1       = 0x1C6C;
constexpr uintptr_t kRegPpTxFormat1       = 0x1C70;
constexpr uintptr_t kRegPpTxOffset1       = 0x1C74;
constexpr uintptr_t kRegPpTxCBlend1       = 0x1C78;
constexpr uintptr_t kRegPpTxABlend1       = 0x1C7C;
constexpr uintptr_t kRegRb3dPlaneMask     = 0x1D84;
constexpr uintptr_t kRegPpTexSize0        = 0x1D04;
constexpr uintptr_t kRegPpTexPitch0       = 0x1D08;
constexpr uintptr_t kRegPpTexSize1        = 0x1D0C;
constexpr uintptr_t kRegPpTexPitch1       = 0x1D10;
constexpr uintptr_t kRegRb3dStencilRefMsk = 0x1D7C;
constexpr uintptr_t kRegRb3dRopCntl       = 0x1D80;
constexpr uintptr_t kRegSeVportXScale     = 0x1D98;
constexpr uintptr_t kRegSeVportXOffset    = 0x1D9C;
constexpr uintptr_t kRegSeVportYScale     = 0x1DA0;
constexpr uintptr_t kRegSeVportYOffset    = 0x1DA4;
constexpr uintptr_t kRegSeVportZScale     = 0x1DA8;
constexpr uintptr_t kRegSeVportZOffset    = 0x1DAC;
constexpr uintptr_t kRegSeZBiasFactor     = 0x1DB0;
constexpr uintptr_t kRegSeZBiasConstant   = 0x1DB4;
constexpr uintptr_t kRegSePortData0       = 0x2000;
constexpr uintptr_t kRegSeVtxFmt          = 0x2080;
constexpr uintptr_t kRegSeVfCntl          = 0x2084;
constexpr uintptr_t kRegSeCntlStatus      = 0x2140;
constexpr uintptr_t kRegReTopLeft         = 0x26C0;
constexpr uintptr_t kRegReMisc            = 0x26C4;
constexpr uintptr_t kRegReStippleAddr     = 0x1CC8;
constexpr uintptr_t kRegReStippleData     = 0x1CCC;
constexpr uintptr_t kRegRb3dZCacheCtl     = 0x3254;
constexpr uintptr_t kRegRb3dDstCacheMode  = 0x3258;
constexpr uintptr_t kRegRb3dDstCacheCtl   = 0x325C;

// Indirect PLL Register Indices (via CLOCK_CNTL_INDEX / CLOCK_CNTL_DATA)
constexpr uint8_t kPllPpllCntl            = 0x02;
constexpr uint8_t kPllPpllRefDiv          = 0x03;
constexpr uint8_t kPllPpllDiv3            = 0x07;
constexpr uint8_t kPllVclkEcpCntl         = 0x08;
constexpr uint8_t kPllHTotalCntl          = 0x09;

// Clock / CRTC / DAC / RBBM Bitfields
constexpr uint32_t kPllWrEn               = 1u << 7;
constexpr uint32_t kPllDivSel3            = 3u << 8;
constexpr uint32_t kPpllReset             = 1u << 0;
constexpr uint32_t kPpllSleep             = 1u << 1;
constexpr uint32_t kPpllAtomicUpdateEn    = 1u << 14;
constexpr uint32_t kPpllVgaAtomicUpdateEn = 1u << 15;

constexpr uint32_t kCrtcPixWidth32        = 6u << 8;
constexpr uint32_t kCrtcCurEn             = 1u << 16;
constexpr uint32_t kCrtcExtDispEn         = 1u << 24;
constexpr uint32_t kCrtcEn                = 1u << 25;

constexpr uint32_t kCrtcVgaAtiLinear      = 1u << 3;
constexpr uint32_t kCrtcXcrtCntEn         = 1u << 4;
constexpr uint32_t kCrtcCrtOn             = 1u << 15;

constexpr uint32_t kDac8BitEn             = 1u << 0;
constexpr uint32_t kDacVgaAdrEn           = 1u << 8;
constexpr uint32_t kDacMaskAll            = 0xFF000000u;

constexpr uint32_t kRbbmFifoMask          = 0x7Fu;
constexpr uint32_t kRbbmGuiActive         = 1u << 31;

constexpr uint32_t kDstCacheFlushAll      = 0x0Fu;       // RB2D/RB3D_DC_FLUSH | DC_FREE
constexpr uint32_t kDstCacheBusy          = 1u << 31;    // RB2D/RB3D_DC_BUSY, RB3D_ZC_BUSY
constexpr uint32_t kZCacheFlushAll        = 5u;          // RB3D_ZC_FLUSH | ZC_FREE
constexpr uint32_t kWait2dClean = 1u << 16, kWait3dClean = 1u << 17; // WAIT_UNTIL: idle and the caches written back
constexpr uint32_t kHdpReadInvalidate     = 1u << 27;    // HOST_PATH_CNTL: CPU reads fetch VRAM again

// DP_GUI_MASTER_CNTL flags
constexpr uint32_t kGmcSrcPitchOffCntl    = 1u << 0;
constexpr uint32_t kGmcDstPitchOffCntl    = 1u << 1;
constexpr uint32_t kGmcBrushSolidColor    = 13u << 4;
constexpr uint32_t kGmcBrushNone          = 15u << 4;
constexpr uint32_t kGmcDst16Bpp           = 4u << 8;
constexpr uint32_t kGmcDst32Bpp           = 6u << 8;
constexpr uint32_t kGmcSrcDatatypeMonoFgBg = 0u << 12;
constexpr uint32_t kGmcSrcDatatypeColor   = 3u << 12;
constexpr uint32_t kGmcRop3SrcCopy        = 0xCCu << 16;
constexpr uint32_t kGmcRop3PatCopy        = 0xF0u << 16;
constexpr uint32_t kGmcDpSrcSourceMem     = 2u << 24;
constexpr uint32_t kGmcDpSrcSourceHost    = 3u << 24;
constexpr uint32_t kGmcClrCmpCntlDis      = 1u << 28;
constexpr uint32_t kGmcAuxClipDis         = 1u << 29;

// 3D PP_CNTL flags (0x1C38)
constexpr uint32_t kPpScissorEn           = 1u << 1;
constexpr uint32_t kPpTex0En              = 1u << 4;
constexpr uint32_t kPpTex1En              = 1u << 5;
constexpr uint32_t kPpTexBlend0En         = 1u << 12;
constexpr uint32_t kPpTexBlend1En         = 1u << 13;
constexpr uint32_t kPpSpecularEn          = 1u << 21;
constexpr uint32_t kPpFogEn               = 1u << 22;
constexpr uint32_t kPpAlphaTestEn         = 1u << 23;

// 3D RB3D_CNTL flags (0x1C3C)
constexpr uint32_t kRb3dAlphaBlendEn      = 1u << 0;
constexpr uint32_t kRb3dStencilEn         = 1u << 7;
constexpr uint32_t kRb3dZEn               = 1u << 8;
constexpr uint32_t kRb3dColorArgb8888     = 6u << 10;

// 3D RB3D_ZSTENCILCNTL flags (0x1C2C)
constexpr uint32_t kZFmt16                = 0u << 0;
constexpr uint32_t kZFmt24S8              = 2u << 0;
constexpr uint32_t kZWriteEn              = 1u << 30;

// 3D PP_FOG_COLOR flags (0x1C18)
constexpr uint32_t kFogUseSpecAlpha       = (0u << 24) | (0u << 25); // FOG_VERTEX | FOG_USE_SPEC_ALPHA

// 3D PP_TXCBLEND / PP_TXABLEND flags (R100/RV100/RV200 exact hardware enum values)
constexpr uint32_t kCArgZero              = 0u;
constexpr uint32_t kCArgCurrentColor      = 2u;
constexpr uint32_t kCArgDiffuseColor      = 4u;
constexpr uint32_t kCArgT0Color           = 10u;
constexpr uint32_t kCArgT1Color           = 12u;
constexpr uint32_t kCArgT1Alpha           = 13u;
constexpr uint32_t kCCompArgA             = 1u << 15;
constexpr uint32_t kBlendCtlAdd           = 0u << 18;
constexpr uint32_t kBlendCtlBlend         = 3u << 18; // B * C + A * (1 - C)
constexpr uint32_t kScale1x               = 0u << 21;
constexpr uint32_t kScale2x               = 1u << 21;
constexpr uint32_t kClampTx               = 1u << 23;

constexpr uint32_t kAArgZero              = 0u;
constexpr uint32_t kAArgCurrentAlpha      = 1u;
constexpr uint32_t kAArgDiffuseAlpha      = 2u;
constexpr uint32_t kAArgT0Alpha           = 5u;
constexpr uint32_t kAArgT1Alpha           = 6u;

// 3D SE_VTX_FMT flags (0x2080) — R100/RV100/RV200 exact hardware bit positions
constexpr uint32_t kVtxFmtXY              = 0x00000000u; // XY is implicit/always present
constexpr uint32_t kVtxFmtW0              = 0x00000001u;
constexpr uint32_t kVtxFmtPkColor         = 0x00000008u;
constexpr uint32_t kVtxFmtPkSpec          = 0x00000040u;
constexpr uint32_t kVtxFmtST0             = 0x00000080u;
constexpr uint32_t kVtxFmtST1             = 0x00000100u;
constexpr uint32_t kVtxFmtZ               = 0x80000000u;

// 3D SE_VF_CNTL flags (0x2084)
constexpr uint32_t kVfPrimTypeTriList     = 4u << 0;
constexpr uint32_t kVfPrimWalkRing        = 3u << 4;
constexpr uint32_t kVfRadeonMode          = 1u << 8;

// 3D SE_CNTL (0x1C4C) & SE_CNTL_STATUS (0x2140)
constexpr uint32_t kSeCntlDefault         = (3u << 1) | (3u << 3) | (1u << 5) |   // BFACE/FFACE SOLID | BADVTX_CULL_DIS
                                            (2u << 8) | (2u << 10) |              // DIFFUSE/ALPHA GOURAUD
                                            (2u << 12) | (2u << 14) |             // SPECULAR/FOG GOURAUD
                                            (1u << 27) | (1u << 28);              // OGL PIX CENTER | ROUND
constexpr uint32_t kSeTclBypass           = 1u << 8;

enum class RadeonChipset : uint8_t {
    kR100  = 0, // Radeon 7200 (QD/QE/QF/QG)
    kRv100 = 1, // Radeon 7000/VE, Mobility M6, ES1000/RN50
    kRv200 = 2, // Radeon 7500 (QW)
};

struct RadeonTexMeta {
    uint8_t  fmt = 0;        // 0=ARGB8888, 1=RGB565, 2=ARGB4444, 3=ARGB1555
    uint8_t  mip_levels = 1; // 1..5
    uint32_t mip_off[4]{};   // VRAM offsets for mip levels 1..4
};

struct RadeonPllParams {
    uint32_t dotclk_khz;
    // R100/RV100 27.00 MHz XTAL PLL parameters: pclk = (27000 * fb_div) / (ref_div * post_div)
    uint32_t ref_div, fb_div, post_code;
};

constexpr RadeonPllParams kRadeonPllTable[] = {
    {  25175u, 12u,  90u, 3u }, // 640x480@60Hz   (25.175 MHz VESA -> 25.31 MHz)
    {  40000u, 12u,  71u, 2u }, // 800x600@60Hz   (40.000 MHz VESA -> 39.94 MHz)
    {  65000u, 12u, 116u, 2u }, // 1024x768@60Hz  (65.000 MHz VESA -> 65.25 MHz)
    { 108000u, 12u,  96u, 1u }, // 1280x1024@60Hz (108.00 MHz VESA -> 108.00 MHz)
};

struct RadeonDev {
    FbDev         base{};
    abi::IoRing*  ring = nullptr;
    uintptr_t     mmio = 0;
    uint16_t      device_id = 0;
    uint32_t      irq = 0;
    bool          irq_claimed = false;
    RadeonChipset chipset = RadeonChipset::kRv100;
    uint32_t      mc_fb_base = 0;
    uint32_t      scanout_vram_off = 0;
    uint32_t      cursor_vram_off = 0;
    uint32_t      cursor_hot_x = 0, cursor_hot_y = 0;
    bool          cursor_ready = false;
    bool          cursor_visible = false;
    // 3D pipeline state (blend / scissor / depth / alpha / fog / stencil / textures)
    uint32_t      state_flags = 0u;
    uint32_t      sc_x = 0u, sc_y = 0u, sc_w = 0u, sc_h = 0u;
    uint32_t      alpha_func = 4u; // GL_GREATER
    uint8_t       alpha_ref = 128u;
    bool          fog_enabled = false;
    uint32_t      fog_rgb = 0u;
    bool          z_is_24s8 = false;
    uint32_t      stencil_func = 7u; // GL_ALWAYS
    uint8_t       stencil_ref = 0u;
    uint8_t       stencil_mask = 0xFFu;
    uint8_t       stencil_writemask = 0xFFu;
    uint32_t      stencil_sfail = 0u;
    uint32_t      stencil_zfail = 0u;
    uint32_t      stencil_zpass = 0u;
    RadeonTexMeta tex_meta[2]{};
    // Bus-mastering CP ring buffer (8 KiB ring + 4B RPTR writeback in 16 KiB DMA)
    bool          cp_enabled = false;
    bool          cp_3d_dirty = false;
    uintptr_t     cp_dma_va = 0;
    uint32_t      cp_dma_pa = 0;
    uint32_t      cp_csq_cntl = 0;
    uint32_t      cp_wptr = 0;
    uint32_t      cp_pending = 0;
    uint32_t      cp_reset_count = 0;
    // EDID preferred mode (0 if no DDC monitor responded)
    uint32_t      edid_w = 0, edid_h = 0;
    // Dirty-register cache (avoids re-emitting unchanged 3D registers)
    bool          reg_cache_valid = false;
    uint32_t      last_rb3d_cntl = 0xFFFFFFFFu;
    uint32_t      last_blendcntl = 0xFFFFFFFFu;
    uint32_t      last_zstencil = 0xFFFFFFFFu;
    uint32_t      last_stencilref = 0xFFFFFFFFu;
    uint32_t      last_pp_cntl = 0xFFFFFFFFu;
    uint32_t      last_pp_misc = 0xFFFFFFFFu;
    uint32_t      last_pp_fog = 0xFFFFFFFFu;
    uint32_t      last_se_cntl = 0xFFFFFFFFu;
    uint32_t      last_dst_off = 0xFFFFFFFFu;
    uint32_t      last_dst_pitch = 0xFFFFFFFFu;
    uint32_t      last_z_off = 0xFFFFFFFFu;
    uint32_t      last_z_pitch = 0xFFFFFFFFu;
    uint32_t      last_re_tl = 0xFFFFFFFFu;
    uint32_t      last_re_wh = 0xFFFFFFFFu;
    uint32_t      last_txfilter[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t      last_txformat[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t      last_txoffset[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t      last_txsize[2]   = {0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t      last_txpitch[2]  = {0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t      last_txcblend[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t      last_txablend[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    // 3D registers the pipe commands sent last
    bool          pipe_valid = false, pipe_stipple_valid = false;
    Regs          pipe_regs;
    uint32_t      pipe_stipple[32] = {};
};

// --- I2C Bit-Banged DDC2 / VESA EDID 1.3 Probing (GPIO_VGA_DDC 0x0060, GPIO_DVI_DDC 0x0064) ---
struct RadeonDdcCtx {
    uintptr_t mmio;
    uintptr_t reg;
};

// Hardware state of one batch and the layout of its vertices
struct RadeonDraw {
    Regs regs;
    uint32_t stipple[32];
    uint32_t vtx_fmt = kVtxBase, vtx_dwords = 6;
};

constexpr uint32_t kStateDwords = (kStateRegs + 33u + 3u) * 2u;

extern RadeonDev g_radeon;
extern const i2c::BitBangOps kRadeonDdcOps;

uintptr_t radeon_dma_va_base();
void radeon_invalidate_cache(RadeonDev* r);
RadeonChipset radeon_classify(uint16_t dev_id);
const char* radeon_chip_name(RadeonChipset c);
void radeon_ddc_set(void* ctx, bool sda_hi, bool scl_hi);
bool radeon_ddc_get_sda(void* ctx);
bool radeon_ddc_get_scl(void* ctx);
bool radeon_probe_edid(uintptr_t mmio, EdidModeInfo* out);
void radeon_wait_fifo(uintptr_t mmio, uint32_t entries);
void radeon_flush_caches_mmio(uintptr_t mmio);
bool radeon_cp_flush(RadeonDev* r);
void radeon_cp_reserve(RadeonDev* r, uint32_t dwords);
void radeon_emit_reg(RadeonDev* r, uintptr_t reg, uint32_t val);
void radeon_engine_reset(RadeonDev* r);
void radeon_wait_idle_mmio(RadeonDev* r);
void radeon_sync_engines(RadeonDev* r);
void radeon_cp_flush_3d(RadeonDev* r);
void radeon_wait_idle(FbDev* self);
void radeon_init_2d(RadeonDev* r);
void radeon_fill(RadeonDev* r, uint32_t off, uint32_t pitch, uint32_t cpp, const pipe::Rect& to, uint32_t value, uint32_t planes);
void radeon_copy(RadeonDev* r, uint32_t dst, uint32_t dpitch, uint32_t dx, uint32_t dy, uint32_t src, uint32_t spitch, uint32_t sx, uint32_t sy,
                 uint32_t w, uint32_t h, uint32_t cpp);
bool radeon_rect_ok(const RadeonDev* r, uint32_t off, uint32_t pitch_px, uint32_t cpp, uint32_t x, uint32_t y, uint32_t w, uint32_t h);
bool radeon_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool radeon_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                       uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool radeon_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                             uint32_t fg_rgb, uint32_t bg_rgb,
                             const uint8_t* bits, size_t bits_len);
bool radeon_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                         uint32_t w, uint32_t h, uint16_t z16);
bool radeon_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                           uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t clear_mask);
bool radeon_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool radeon_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
bool radeon_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool radeon_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
void radeon_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                            uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh);
void radeon_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8);
void radeon_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb);
void radeon_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                           uint32_t sfail, uint32_t zfail, uint32_t zpass);
void radeon_hw_set_z_format(FbDev* self, bool z24s8);
void radeon_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                            uint8_t mip_levels, const uint32_t* mip_off);
void radeon_setup_tmu(RadeonDev* r, uint32_t unit,
                      uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                      bool filter_lin, bool clamp_u, bool clamp_v,
                      bool mirror_u, bool mirror_v, bool mip_en);
void radeon_setup_3d_target(RadeonDev* r, uint32_t dst_vram_off, uint32_t pitch_px,
                            uint32_t z_vram_off, bool z_write, uint32_t num_tmus);
void radeon_setup_stage0_blend(RadeonDev* r);
void radeon_setup_stage1_blend(RadeonDev* r, uint32_t tex1_flags);
void radeon_emit_immd_tris(RadeonDev* r, uint32_t vtx_fmt, uint32_t num_verts,
                           const uint32_t* dwords, uint32_t total_dwords);
void radeon_finish_3d_draw(RadeonDev* r);
bool radeon_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                                int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                                int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2);
bool radeon_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                            uint32_t z_vram_off, bool z_write,
                            uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                            int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                            int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                            int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2);
bool radeon_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuTexVertex3dZ* verts, uint32_t tri_count);
bool radeon_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                               uint32_t z_vram_off, bool z_write,
                               uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                               const abi::GpuWarpVtx1F* verts, uint32_t tri_count);
bool radeon_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count);
bool radeon_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                    uint32_t z_vram_off, bool z_write,
                                    uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                    uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                    uint32_t tex1_flags,
                                    const abi::GpuWarpVtx2F* verts, uint32_t tri_count);
bool radeon_tiled_depth(const RadeonDev* r);
bool radeon_surface(const RadeonDev* r, const pipe::Surface& s, uint32_t& off, uint32_t& pitch, bool& tiled);
bool radeon_clip_rect(const pipe::State& st, uint32_t w, uint32_t h, pipe::Rect& r);
void radeon_pipe_state(RadeonDev* r, const RadeonDraw& d);
void radeon_base_regs(const pipe::Rect& clip, Regs& g);
bool radeon_target_regs(const RadeonDev* r, const pipe::Surface& color, const pipe::Surface& zs, Regs& g);
bool radeon_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c);
bool radeon_prepare(RadeonDev* r, const pipe::State& st, const tnl::Batch& b, RadeonDraw& d, uint32_t& units, uint32_t& with_q, bool& failed);
bool radeon_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b);
uint64_t radeon_pipe_tex_size(FbDev* self, const pipe::Texture& t);
uint64_t radeon_pipe_zs_size(FbDev* self, PipeFmt, uint32_t, uint32_t h, uint32_t pitch);
void radeon_vram_bytes(RadeonDev* r, uint32_t at, uint8_t* data, uint32_t n, bool write);
bool radeon_tex_rows(RadeonDev* r, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                     uint8_t* data, bool write);
bool radeon_pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           const void* data);
bool radeon_pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                          void* data);
bool radeon_pipe_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr,
                      abi::PipeFilter, bool mirror_x, bool mirror_y);
void radeon_pipe_caps(FbDev* self, abi::PipeCaps& c);
uint32_t radeon_pipe_fmt_caps(FbDev*, PipeFmt f);
void radeon_init_pipe(FbDev& b);


// --- Bus-Mastering Command Processor (CP) Ring Buffer + IRQ Fence + Reset ---
inline void radeon_cp_push_raw(RadeonDev* r, uint32_t dword) {
    auto* ring = reinterpret_cast<volatile uint32_t*>(r->cp_dma_va);
    ring[r->cp_wptr] = abi::cpu_to_le32(dword);
    r->cp_wptr = (r->cp_wptr + 1u) & (kCpRingDwords - 1u);
    ++r->cp_pending;
}

inline void radeon_set_reg(RadeonDev* r, uint32_t& cached, uintptr_t reg, uint32_t val) {
    if (r->reg_cache_valid && cached == val) return;
    cached = val;
    radeon_emit_reg(r, reg, val);
}

inline uint32_t r_pll(uintptr_t mmio, uint8_t idx) {
    w32(mmio, kRegClockCntlIndex, (r32(mmio, kRegClockCntlIndex) & ~0xBFu) | static_cast<uint32_t>(idx & 0x3Fu));
    return r32(mmio, kRegClockCntlData);
}

inline void w_pll(uintptr_t mmio, uint8_t idx, uint32_t val) {
    w32(mmio, kRegClockCntlIndex, (r32(mmio, kRegClockCntlIndex) & ~0xBFu) |
        static_cast<uint32_t>(idx & 0x3Fu) | kPllWrEn);
    w32(mmio, kRegClockCntlData, val);
}

// Pitch in units of 64 bytes and address in units of 1 KiB; what the address has below that is added to x
inline uint32_t radeon_pitch_offset(const RadeonDev* r, uint32_t off, uint32_t pitch, uint32_t cpp, uint32_t& x) {
    const uint32_t at = r->mc_fb_base + off;
    x += (at & 1023u) / cpp;
    return (pitch >> 6) << 22 | (at >> 10 & 0x3FFFFFu);
}

// --- 3D Pipeline Helpers & State Hooks ---
inline uint32_t rad_log2(uint32_t v) {
    uint32_t l = 0;
    while (v > 1u) { v >>= 1; ++l; }
    return l;
}

// Map ABI compare function (0=NEVER, 1=LESS, 2=EQUAL, 3=LEQUAL, 4=GREATER, 5=NOTEQUAL, 6=GEQUAL, 7=ALWAYS)
// to R100 hardware test code (0=NEVER, 1=LESS, 2=LEQUAL, 3=EQUAL, 4=GEQUAL, 5=GREATER, 6=NEQUAL, 7=ALWAYS).
inline uint32_t rad_map_cmp_func(uint32_t abi_func) {
    static constexpr uint32_t kMap[8] = { 0u, 1u, 3u, 2u, 5u, 6u, 4u, 7u };
    return kMap[abi_func & 7u];
}

inline uint32_t rad_depth_func(uint32_t sf) {
    if ((sf & abi::k3dStateDepthAlways) != 0u) return 7u; // ALWAYS
    if ((sf & abi::k3dStateDepthGeq) != 0u)    return 4u; // GEQUAL
    if ((sf & abi::k3dStateDepthGt) != 0u)     return 5u; // GREATER
    if ((sf & abi::k3dStateDepthEq) != 0u)     return 3u; // EQUAL
    if ((sf & abi::k3dStateDepthNeq) != 0u)    return 6u; // NEQUAL
    if ((sf & abi::k3dStateDepthLeq) != 0u)    return 2u; // LEQUAL
    return 1u;                                            // LESS
}

// Triangles of verts vertices. vertex(i, put) puts the dwords of one.
template <typename F>
void radeon_pipe_tris(RadeonDev* r, const RadeonDraw& d, uint32_t verts, F&& vertex) {
    const uint32_t most = (kCpRingDwords - kStateDwords - 32u) / d.vtx_dwords / 3u * 3u;
    for (uint32_t done = 0; done < verts;) {
        const uint32_t n = verts - done < most ? verts - done : most, payload = 2u + n * d.vtx_dwords;
        radeon_cp_reserve(r, kStateDwords + 1u + payload); // a flush later on could lose the state in an engine reset
        radeon_pipe_state(r, d);
        const uint32_t vf_cntl = n << 16 | kVfRadeonMode | kVfPrimWalkRing | kVfPrimTypeTriList;
        if (r->cp_enabled) {
            radeon_cp_push_raw(r, pm4_type3(kCpOpDrawImmd, payload));
            radeon_cp_push_raw(r, d.vtx_fmt);
            radeon_cp_push_raw(r, vf_cntl);
        } else {
            radeon_emit_reg(r, kRegSeVtxFmt, d.vtx_fmt);
            radeon_emit_reg(r, kRegSeVfCntl, vf_cntl);
        }
        uint32_t room = 0;
        auto put = [r, &room](uint32_t v) {
            if (r->cp_enabled) return radeon_cp_push_raw(r, v);
            if (!room) radeon_wait_fifo(r->mmio, room = 32u);
            w32(r->mmio, kRegSePortData0, v), --room;
        };
        for (uint32_t i = 0; i < n; ++i) vertex(done + i, put);
        done += n;
        r->cp_3d_dirty = true;
    }
}

} // namespace fb::radeon
