// Matrox Millennium/Mystique/G200/G400 KMS, 2D/3D WARP, and HW cursor driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/cursor.h"
#include "abi/drm.h"
#include "common/klog.h"
#include "drivers/common/agp.h"
#include "drivers/common/edid.h"
#include "drivers/common/gpu_util.h"
#include "drivers/common/x86_simd.h"
#include "drivers/fb_drv.h"
#include "drivers/matrox-mga/mmio.h"
#include "drivers/matrox-mga/state.h"

// Native Matrox MGA (G200 / G400 / G450 / G550) KMS Modesetting & Hardware 2D Acceleration Driver.
// Register layout & sequences verified against Linux matroxfb_accel.c, mgag200_mode.c, and mga_drv.h.
// BAR0 = VRAM linear framebuffer aperture (up to 16 MiB mapped); BAR1 = 16 KiB MMIO control registers
// (0x0000..0x1BFF ILOAD/DMAWIN, 0x1C00..0x1DFF 2D/3D Drawing Engine, 0x1E00..0x1FFF Status/WARP,
//  0x1FC0..0x1FDF VGA/CRTC/CRTCEXT, 0x2CB4..0x2CB8 SRCORG/DSTORG, 0x3C00..0x3C0F MGA1064 RAMDAC).


#pragma once

namespace fb::mga {


// --- MMIO Register Offsets (BAR1) ---
constexpr uintptr_t kMgaIload       = 0x0000; // Pseudo-DMA / ILOAD aperture (also 3D DMAWIN)
constexpr uintptr_t kMgaDwgCtl      = 0x1C00; // Drawing Control
constexpr uintptr_t kMgaMAccess     = 0x1C04; // Memory Access (pixel depth)
constexpr uintptr_t kMgaZOrg        = 0x1C0C; // 16/32-bit Depth (Z) buffer VRAM origin
constexpr uintptr_t kMgaPlnWt       = 0x1C1C; // Plane Write Mask
constexpr uintptr_t kMgaBCol        = 0x1C20; // Background Color
constexpr uintptr_t kMgaFCol        = 0x1C24; // Foreground Color
constexpr uintptr_t kMgaSgn         = 0x1C58; // Sign register (blit / trapezoid edge signs)
constexpr uintptr_t kMgaLen         = 0x1C5C; // Trapezoid line count
constexpr uintptr_t kMgaAr0         = 0x1C60; // Address Register 0 (trap dyL)
constexpr uintptr_t kMgaAr1         = 0x1C64; // Address Register 1 (trap errL)
constexpr uintptr_t kMgaAr2         = 0x1C68; // Address Register 2 (trap -|dxL|)
constexpr uintptr_t kMgaAr3         = 0x1C6C; // Address Register 3
constexpr uintptr_t kMgaAr4         = 0x1C70; // Address Register 4 (trap errR)
constexpr uintptr_t kMgaAr5         = 0x1C74; // Address Register 5 (source pitch / trap -|dxR|)
constexpr uintptr_t kMgaAr6         = 0x1C78; // Address Register 6 (trap dyR)
constexpr uintptr_t kMgaCxBndry     = 0x1C80; // Clipping X Boundary
constexpr uintptr_t kMgaFxBndry     = 0x1C84; // Fill X Boundary
constexpr uintptr_t kMgaYDstLen     = 0x1C88; // Y Destination & Length
constexpr uintptr_t kMgaPitch       = 0x1C8C; // Destination Pitch (in pixels)
constexpr uintptr_t kMgaYDst        = 0x1C90; // Y Destination start (trapezoid)
constexpr uintptr_t kMgaYDstOrg     = 0x1C94; // Y Destination Origin (legacy)
constexpr uintptr_t kMgaYTop        = 0x1C98; // Clipping Y Top
constexpr uintptr_t kMgaYBot        = 0x1C9C; // Clipping Y Bottom
constexpr uintptr_t kMgaFxLeft      = 0x1CA8; // Trapezoid Left X
constexpr uintptr_t kMgaFxRight     = 0x1CAC; // Trapezoid Right X
constexpr uintptr_t kMgaDr0         = 0x1CC0; // Depth Z start (u16.15)
constexpr uintptr_t kMgaDr2         = 0x1CC8; // Depth dZ/dX (s16.15)
constexpr uintptr_t kMgaDr3         = 0x1CCC; // Depth dZ/dY (s16.15)
constexpr uintptr_t kMgaDr4         = 0x1CD0; // Gouraud Red start (s8.15)
constexpr uintptr_t kMgaDr6         = 0x1CD8; // Gouraud Red dX (s8.15)
constexpr uintptr_t kMgaDr7         = 0x1CDC; // Gouraud Red dY (s8.15)
constexpr uintptr_t kMgaDr8         = 0x1CE0; // Gouraud Green start (s8.15)
constexpr uintptr_t kMgaDr10        = 0x1CE8; // Gouraud Green dX (s8.15)
constexpr uintptr_t kMgaDr11        = 0x1CEC; // Gouraud Green dY (s8.15)
constexpr uintptr_t kMgaDr12        = 0x1CF0; // Gouraud Blue start (s8.15)
constexpr uintptr_t kMgaFogCol      = 0x1CF4; // Fog color
constexpr uintptr_t kMgaDr14        = 0x1CF8; // Gouraud Blue dX (s8.15)
constexpr uintptr_t kMgaDr15        = 0x1CFC; // Gouraud Blue dY (s8.15)
constexpr uintptr_t kMgaWiAddr      = 0x1DC0; // WARP instruction address (G200)
constexpr uintptr_t kMgaWFlag       = 0x1DC4; // WARP / 3D flag register 0
constexpr uintptr_t kMgaWGetMsb     = 0x1DC8; // WARP MSB control
constexpr uintptr_t kMgaWVtxSz      = 0x1DCC; // WARP vertex size
constexpr uintptr_t kMgaWAcceptSeq  = 0x1DD4; // WARP vertex accept sequence
constexpr uintptr_t kMgaWiAddr2     = 0x1DD8; // WARP instruction address 2 (G400/G550)
constexpr uintptr_t kMgaWFlag1      = 0x1DE0; // WARP / 3D flag register 1 (G400/G550)
constexpr uintptr_t kMgaWMisc       = 0x1E70; // WARP misc control (ucode cache / master)
constexpr uintptr_t kMgaSecAddress  = 0x2C40; // Secondary DMA start (WARP vertices)
constexpr uintptr_t kMgaSecEnd      = 0x2C44; // Secondary DMA end (triggers WARP fetch)
constexpr uintptr_t kMgaSoftTrap    = 0x2C48; // Software trap (raises SOFTRAP IRQ when reached in DMA)
constexpr uintptr_t kMgaDwgSync     = 0x2C4C; // Drawing engine / WARP sync tag
constexpr uintptr_t kMgaWr24        = 0x2D60; // G200 WARP tex0 width
constexpr uintptr_t kMgaWr25        = 0x2D64; // G200 WARP magic
constexpr uintptr_t kMgaWr34        = 0x2D88; // G200 WARP tex0 height
constexpr uintptr_t kMgaWr42        = 0x2DA8; // G200 WARP magic
constexpr uintptr_t kMgaWr49        = 0x2DC4;
constexpr uintptr_t kMgaWr52        = 0x2DD0;
constexpr uintptr_t kMgaWr53        = 0x2DD4;
constexpr uintptr_t kMgaWr54        = 0x2DD8;
constexpr uintptr_t kMgaWr56        = 0x2DE0;
constexpr uintptr_t kMgaWr57        = 0x2DE4;
constexpr uintptr_t kMgaWr60        = 0x2DF0;
constexpr uintptr_t kMgaWr61        = 0x2DF4;
constexpr uintptr_t kMgaWr62        = 0x2DF8;
constexpr uintptr_t kMgaExec        = 0x0100; // OR with drawing register to trigger execution

constexpr uintptr_t kMgaFifoStatus  = 0x1E10; // Low 8 bits = free FIFO slots
constexpr uintptr_t kMgaStatus      = 0x1E14; // Bit 0 = SOFTRAPEN, Bit 16 = DWGENGSTS, Bit 17 = ENDPRDMASTS
constexpr uintptr_t kMgaIClear      = 0x1E18; // Interrupt clear register
constexpr uintptr_t kMgaIEn         = 0x1E1C; // Interrupt enable register
constexpr uintptr_t kMgaRst         = 0x1E40; // Soft reset register
constexpr uintptr_t kMgaOpMode      = 0x1E54; // Operating Mode / Endian Swapper
constexpr uintptr_t kMgaPrimAddress = 0x1E58; // Primary DMA start physical address
constexpr uintptr_t kMgaPrimEnd     = 0x1E5C; // Primary DMA end physical address (triggers fetch)
constexpr uintptr_t kMgaAgpPll      = 0x1E4C; // G400/G450/G550 AGP PLL control (bit 0 = AGP 2x/4x PLL)
constexpr uint16_t  kMgaAgpCmdOff   = 0xA4u;  // PCI config offset of AGP_COMMAND (cap 0x9C + 8)
constexpr uint32_t  kMgaAgpRate1x   = 1u << 0;
constexpr uint32_t  kMgaAgpRate2x   = 1u << 1;
constexpr uint32_t  kMgaAgpRate4x   = 1u << 2;
constexpr uint32_t  kMgaAgpEnable   = 1u << 8;
constexpr uint32_t  kMgaAgpSba      = 1u << 9;
constexpr uint32_t  kMgaDmaAgp      = 1u << 0; // PRIMEND / SECEND bit 0: AGP aperture fetch
constexpr uintptr_t kMgaDmaPad      = 0x1C54; // No-op register for DMA_BLOCK padding

constexpr uint32_t  kMgaSoftTrapBit     = 1u << 0;
constexpr uint32_t  kMgaStatusVsyncPen  = 1u << 4; // since CRTC11 cleared it
constexpr uint32_t  kMgaSoftReset       = 1u << 0;
constexpr uint32_t  kMgaStatusDwgBusy   = 1u << 16;
constexpr uint32_t  kMgaStatusEndPrDma  = 1u << 17;
constexpr uint32_t  kMgaMaZWidth24      = 3u << 3;
constexpr uint32_t  kMgaMaFogEn         = 1u << 26;
constexpr uint32_t  kMgaWarpPipeT1      = 2u;     // MGA_WARP_TGZA  (1 TMU, Gouraud, Z, Alpha)
constexpr uint32_t  kMgaWarpPipeT1F     = 3u;     // MGA_WARP_TGZAF (1 TMU, Gouraud, Z, Alpha, Fog)
constexpr uint32_t  kMgaWarpPipeT1SF    = 7u;     // MGA_WARP_TGZSAF (with specular and fog)
constexpr uint32_t  kMgaWarpPipeT2SF    = 15u;    // MGA_WARP_T2GZSAF
constexpr uint32_t  kMgaWarpPipeT2      = 10u;    // MGA_WARP_T2GZA (2 TMUs, Gouraud, Z, Alpha)
constexpr uint32_t  kMgaWarpPipeT2F     = 11u;    // MGA_WARP_T2GZAF (2 TMUs, Gouraud, Z, Alpha, Fog)
constexpr uint32_t  kMgaDwgCtlFlush     = 0x0F0C3076u; // MGA_DWGCTL_FLUSH (T2 -> T1 pipe flush)

enum class MgaChipset : uint8_t {
    kStorm1064 = 0, // Mystique 1064SG (no WARP, no TMU dual-stage)
    kStorm2164 = 1, // Millennium II 2164W (no WARP)
    kG200      = 2, // Millennium G200 (1 TMU, G200 WARP)
    kG400      = 3, // Millennium G400 / G450 (2 TMUs, G400 WARP)
    kG550      = 4, // Millennium G550 (2 TMUs, G400 WARP)
};

// VGA / CRTC / CRTCEXT / RAMDAC registers (MMIO mapped inside BAR1)
constexpr uintptr_t kMgaMiscOut     = 0x1FC2;
constexpr uintptr_t kMgaSeqIndex    = 0x1FC4;
constexpr uintptr_t kMgaSeqData     = 0x1FC5;
constexpr uintptr_t kMgaMiscIn      = 0x1FCC;
constexpr uintptr_t kMgaAttr        = 0x1FC0; // index and data in turn
constexpr uintptr_t kMgaGfxIndex    = 0x1FCE;
constexpr uintptr_t kMgaGfxData     = 0x1FCF;
constexpr uintptr_t kMgaInSts1      = 0x1FDA; // a read makes the next kMgaAttr an index
constexpr uintptr_t kMgaCrtcIndex   = 0x1FD4;
constexpr uintptr_t kMgaCrtcData    = 0x1FD5;
constexpr uintptr_t kMgaExtVgaIdx   = 0x1FDE;
constexpr uintptr_t kMgaExtVgaData  = 0x1FDF;

// G200 / G400 / G550 linear VRAM origin & 3D alpha/stencil control registers (mgaregs.h)
constexpr uintptr_t kMgaAlphaStart  = 0x2C70;
constexpr uintptr_t kMgaAlphaXInc   = 0x2C74;
constexpr uintptr_t kMgaAlphaYInc   = 0x2C78;
constexpr uintptr_t kMgaAlphaCtrl   = 0x2C7C;
constexpr uintptr_t kMgaSrcOrg      = 0x2CB4;
constexpr uintptr_t kMgaDstOrg      = 0x2CB8;
constexpr uintptr_t kMgaStencil     = 0x2CC8;
constexpr uintptr_t kMgaStencilCtl  = 0x2CCC;

// MGA1064 integrated RAMDAC (indexed via 0x3C00 / 0x3C0A) + HW Cursor registers
constexpr uintptr_t kMgaDacIdx      = 0x3C00;
constexpr uintptr_t kMgaDacData     = 0x3C0A;
constexpr uintptr_t kMgaPalData     = 0x3C01; // red, green, blue of the entry at kMgaDacIdx, which counts on
constexpr uintptr_t kMgaPalMask     = 0x3C02;
constexpr uintptr_t kMgaCurPosXL    = 0x3C0C;
constexpr uintptr_t kMgaCurPosXH    = 0x3C0D;
constexpr uintptr_t kMgaCurPosYL    = 0x3C0E;
constexpr uintptr_t kMgaCurPosYH    = 0x3C0F;
constexpr uint8_t   kDacXCurAddL    = 0x04;
constexpr uint8_t   kDacXCurAddH    = 0x05;
constexpr uint8_t   kDacXCurCtrl    = 0x06;
constexpr uint8_t   kDacXCurCol0R   = 0x08;
constexpr uint8_t   kDacXCurCol0G   = 0x09;
constexpr uint8_t   kDacXCurCol0B   = 0x0A;
constexpr uint8_t   kDacXCurCol1R   = 0x0C;
constexpr uint8_t   kDacXCurCol1G   = 0x0D;
constexpr uint8_t   kDacXCurCol1B   = 0x0E;
constexpr uint8_t   kDacXCurCol2R   = 0x10;
constexpr uint8_t   kDacXCurCol2G   = 0x11;
constexpr uint8_t   kDacXCurCol2B   = 0x12;
constexpr uint8_t   kDacXVrefCtrl   = 0x18;
constexpr uint8_t   kDacXMulCtrl    = 0x19;
constexpr uint8_t   kDacXPixClkCtrl = 0x1A;
constexpr uint8_t   kDacXGenCtrl    = 0x1D;
constexpr uint8_t   kDacXMiscCtrl   = 0x1E;
constexpr uint8_t   kDacXPanelDelay = 0x20; // G400 and later
constexpr uint8_t   kDacXZoomCtrl   = 0x38;
constexpr uint8_t   kDacXSyncCtrl   = 0x8B; // G450 and G550
constexpr uint8_t   kDacXDispCtrl   = 0x8A; // G450/G550 DualHead DAC2 routing (bits 3:2)
constexpr uint8_t   kDacXGenIoCtrl  = 0x2A; // GPIO direction control (1=output, 0=input/high-Z)
constexpr uint8_t   kDacXGenIoData  = 0x2B; // GPIO data register (bit 1=DDC1 SCL, bit 3=DDC1 SDA)
constexpr uint8_t   kMgaDdcSclBit   = 1u << 1;
constexpr uint8_t   kMgaDdcSdaBit   = 1u << 3;
constexpr uint8_t   kMgaDdcMask     = kMgaDdcSclBit | kMgaDdcSdaBit;
constexpr uint8_t   kDacXPixPllCM   = 0x4C;
constexpr uint8_t   kDacXPixPllCN   = 0x4D;
constexpr uint8_t   kDacXPixPllCP   = 0x4E;
constexpr uint8_t   kDacXPixPllStat = 0x4F;
constexpr uint8_t   kDacXPwrCtrl    = 0xA0;
constexpr uint8_t   kDacXPanMode    = 0xA2;

// G400/G450/G550 DualHead secondary CRTC (CRTC2) registers (matroxfb_crtc2.c / mgaregs.h)
constexpr uintptr_t kMgaC2Ctl       = 0x3C10; // bit 0: C2EN, bit 1: C2PIXCLKDIS, bits 21:20: C2DEPTH (2=32bpp)
constexpr uintptr_t kMgaC2HParam    = 0x3C14; // ((hdisplay - 8) << 16) | (htotal - 8)
constexpr uintptr_t kMgaC2HSync     = 0x3C18; // ((hsync_end - 8) << 16) | (hsync_start - 8)
constexpr uintptr_t kMgaC2VParam    = 0x3C1C; // ((vdisplay - 1) << 16) | (vtotal - 1)
constexpr uintptr_t kMgaC2VSync     = 0x3C20; // ((vsync_end - 1) << 16) | (vsync_start - 1)
constexpr uintptr_t kMgaC2Preload   = 0x3C24;
constexpr uintptr_t kMgaC2StartAdd0 = 0x3C28; // VRAM byte offset (64-byte aligned)
constexpr uintptr_t kMgaC2StartAdd1 = 0x3C2C;
constexpr uintptr_t kMgaC2Offset    = 0x3C40; // Row stride in bytes (64-byte aligned)
constexpr uintptr_t kMgaC2Misc      = 0x3C44; // Sync polarities (bit 0: HSYNC, bit 1: VSYNC)
constexpr uintptr_t kMgaC2Datactl   = 0x3C4C; // 0 for RGB output

// DWGCTL flags (matroxfb_base.h / mgaregs.h)
constexpr uint32_t kDwgTrap         = 0x00000004u;
constexpr uint32_t kDwgTexTrap      = 0x00000006u; // DC_opcod_texture_trap
constexpr uint32_t kDwgBitBlt       = 0x00000008u;

// Matrox G200/G400 Texture Mapping Unit (TMU) registers (mgaregs.h)
constexpr uintptr_t kMgaTmr0        = 0x2C00; // d(s/w)/dx (signed 12.20)
constexpr uintptr_t kMgaTmr1        = 0x2C04; // d(s/w)/dy
constexpr uintptr_t kMgaTmr2        = 0x2C08; // d(t/w)/dx
constexpr uintptr_t kMgaTmr3        = 0x2C0C; // d(t/w)/dy
constexpr uintptr_t kMgaTmr4        = 0x2C10; // d(1/w)/dx
constexpr uintptr_t kMgaTmr5        = 0x2C14; // d(1/w)/dy
constexpr uintptr_t kMgaTmr6        = 0x2C18; // s/w start
constexpr uintptr_t kMgaTmr7        = 0x2C1C; // t/w start
constexpr uintptr_t kMgaTmr8        = 0x2C20; // 1/w start
constexpr uintptr_t kMgaTexOrg      = 0x2C24;
constexpr uintptr_t kMgaTexWidth    = 0x2C28;
constexpr uintptr_t kMgaTexHeight   = 0x2C2C;
constexpr uintptr_t kMgaTexCtl      = 0x2C30;
constexpr uintptr_t kMgaTexTrans    = 0x2C34;
constexpr uintptr_t kMgaTexTransHi  = 0x2C38;
constexpr uintptr_t kMgaTexCtl2     = 0x2C3C;
constexpr uintptr_t kMgaTexFilter   = 0x2C58;
constexpr uintptr_t kMgaTexBorder   = 0x2C5C;
constexpr uintptr_t kMgaTexOrg1     = 0x2CA4;
constexpr uintptr_t kMgaTexOrg2     = 0x2CA8;
constexpr uintptr_t kMgaTexOrg3     = 0x2CAC;
constexpr uintptr_t kMgaTexOrg4     = 0x2CB0;
constexpr uintptr_t kMgaBumpMat00   = 0x2CE0; // G400 EMBM 2x2 perturbation matrix (signed 2.6)
constexpr uintptr_t kMgaBumpMat01   = 0x2CE4;
constexpr uintptr_t kMgaBumpMat10   = 0x2CE8;
constexpr uintptr_t kMgaBumpMat11   = 0x2CEC;
constexpr uintptr_t kMgaBumpScale   = 0x2CF0; // G400 EMBM luminance scale
constexpr uintptr_t kMgaBumpOffset  = 0x2CF4; // G400 EMBM luminance offset
constexpr uintptr_t kMgaTDualStage0 = 0x2CF8;
constexpr uintptr_t kMgaTDualStage1 = 0x2CFC;
constexpr uint32_t kDwgILoad        = 0x00000009u;
constexpr uint32_t kDwgLinear       = 0x00000080u;
constexpr uint32_t kDwgSolid        = 0x00000800u;
constexpr uint32_t kDwgArZero       = 0x00001000u;
constexpr uint32_t kDwgSgnZero      = 0x00002000u;
constexpr uint32_t kDwgShiftZero    = 0x00004000u;
constexpr uint32_t kDwgReplace      = 0x000C0000u;
constexpr uint32_t kDwgBfCol        = 0x04000000u;
constexpr uint32_t kDwgBMonoWf      = 0x08000000u;

struct MgaDev {
    FbDev     base;
    uintptr_t mmio = 0;
    abi::IoRing* ring = nullptr;
    uint16_t   device_id = 0;
    uint8_t    pci_rev = 0;
    uint32_t   irq = 0;
    bool       irq_claimed = false;
    bool       is_g450_dac = false;
    MgaChipset chipset = MgaChipset::kG400;
    uint32_t  scanout_vram_off = 0;
    bool      flip_pending = false; // the last buffer shown may still be on the screen
    // G400/G450/G550 DualHead CRTC2 state
    bool      crtc2_enabled = false;
    bool      crtc2_clone = false;
    uint32_t  crtc2_width = 0, crtc2_height = 0;
    uint32_t  crtc2_vram_off = 0;

    // AGP GART / AGP 2x/4x DMA preparation state (stays on PCI DMA when chipset GART is absent)
    agp::AgpBridge agp_bridge{};
    bool      agp_capable = false;
    bool      agp_enabled = false;
    uint8_t   agp_rate = 0;       // 0 = PCI, 1/2/4 = AGP 1x/2x/4x
    bool      agp_sba = false;
    uint32_t  agp_aper_pa = 0;    // Chipset GART aperture physical base (0 = not configured)
    uint32_t  agp_aper_size = 0;  // Chipset GART aperture size in bytes
    uint32_t  agp_dma_flag = 0;   // 0 for PCI, kMgaDmaAgp when DMA buffers live in AGP aperture
    uint32_t  cur_pitch_px = 0;
    uint32_t  cursor_vram_off = 0;
    uint32_t  cursor_hot_x = 0, cursor_hot_y = 0;
    bool      cursor_ready = false;

    // Registers (primary DMA) and vertices (secondary DMA) are appended to two buffers that start again once the card is idle
    bool      dma_enabled = false;
    bool      sync_reg = false;   // DWGSYNC reads as the last value executed
    uintptr_t dma_va = 0;
    uint32_t  dma_pa = 0;
    uint32_t  dma_end_pa = 0;
    uint32_t  prim_bytes = 0, prim_start = 0, prim_tail = 0; // start: of what the card was not told about yet
    uint32_t  warp_ucode_off = 0;
    uint32_t  vtx_off = 0, vtx_bytes = 0, vtx_start = 0, vtx_tail = 0;
    uint32_t  busy_prim_lo = 0, busy_prim_hi = 0; // primary DMA range currently in flight
    uint32_t  busy_vtx_lo = 0, busy_vtx_hi = 0;   // vertex/staging range currently in flight
    uint64_t  seq = 1, done = 1; // submissions sent and completed
    uint32_t  bdf = 0;
    uintptr_t pend_reg[4]{};
    uint32_t  pend_val[4]{};
    uint32_t  pend_cnt = 0u;

    // G200 / G400 / G450 / G550 WARP hardware triangle setup & Dual-TMU state
    bool      warp_enabled = false;
    uint32_t  warp_pipe_pa[6]{}; // TGZA, T2GZA, TGZAF, T2GZAF, TGZSAF, T2GZSAF
    uint32_t  warp_active_pipe = 0xFFu;
    uint32_t  last_tdual0 = 0xFFFFFFFFu, last_tdual1 = 0xFFFFFFFFu;
    uint32_t  last_bump_mat[4] = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};
    uint32_t  last_bump_scale = 0xFFFFFFFFu, last_bump_offset = 0xFFFFFFFFu;
    TexRegs   tex_set[2]{}; // of draw_tris in the first tex_stages units, for the WARP or not
    uint32_t  tex_stages = 0u;
    uint8_t   tex_valid_mask = 0u;
    bool      tex_warp = false;
    bool      tex_trans_set = false;

    // Open coalesced secondary DMA vertex stream for consecutive same-state WARP draws
    bool      vtx_open = false;
    uint32_t  vtx_open_off = 0u, vtx_open_bytes = 0u, vtx_open_cap = 0u;
    uint32_t  vtx_open_words = 0u, vtx_open_planes = 0u, vtx_open_pipe = 0xFFu, vtx_open_gen = 0u;
    const pipe::State* vtx_open_st = nullptr;
    bool      vtx_open_fill = false;

    uint32_t  last_fogcol = 0xFFFFFFFFu;
    uint32_t  last_stencil = 0xFFFFFFFFu;
    uint32_t  last_stencilctl = 0xFFFFFFFFu;

    // 3D state & dirty-register cache (avoids redundant MMIO/DMA writes per triangle)
    uint32_t  last_maccess = 0xFFFFFFFFu, last_pitch = 0xFFFFFFFFu;
    uint32_t  last_dst_off = 0xFFFFFFFFu, last_src_off = 0xFFFFFFFFu, last_z_off = 0xFFFFFFFFu;
    uint32_t  last_fcol = 0xFFFFFFFFu, last_alpha_start = 0xFFFFFFFFu;
    uint32_t  last_alphactrl = 0xFFFFFFFFu, last_dwgctl = 0xFFFFFFFFu;
    uint32_t  last_cxbndry = 0xFFFFFFFFu, last_ytop = 0xFFFFFFFFu, last_ybot = 0xFFFFFFFFu;
    uint32_t  fifo_avail = 0u;
    bool      alpha_inc_zeroed = false;
    const pipe::State* prep_st = nullptr;
    uint32_t  prep_gen = 0;
    bool      prep_fill = false, prep_warp = false, prep_ok = false, prep_failed = false;
};

constexpr uint32_t kMgaOrgSystem = 1u;       // SRCORG and DSTORG: system memory over PCI
constexpr uint32_t kMgaSysAlign  = 64u;      // of them there; the G450 ignores bit 5, which the G200 manual allows
constexpr uint32_t kMgaReadCpu   = 1024u;    // bytes the CPU has read before the card starts
constexpr uint32_t kMgaVtxAlign = 32u; // where the vendor's driver starts vertex lists, too
constexpr uint32_t kMgaVtxChunk    = 16384u;
constexpr uint32_t kMgaDmaSpare    = 256u;      // end of the primary buffer, for what a submission adds
constexpr uint32_t kMgaSyncMask    = 0x3FFFFFFFu; // DWGSYNC has no bits 1:0
constexpr uint64_t kMgaSpinUs      = 10000u;   // a sleep takes a 10 ms PIT clock tick at least
constexpr uint64_t kMgaFrameUs     = 50000u;   // longer than a frame of any mode
constexpr uint64_t kMgaStallUs     = 2000000u;  // no register moved: no single triangle takes this long
constexpr uint32_t kMgaBlindPolls  = 2000000u;  // without a clock

// --- Triangles of the trapezoid engine (MGA 4.5.5, Mesa myst_tris.c) ---

struct MgaEdge {
    int32_t  x, dy;
    uint32_t err, nadx;
    bool     neg;
};

// State of one batch
struct MgaDraw {
    uint32_t dst = 0, pitch = 0, z = 0;
    pipe::Rect clip;
    uint32_t maccess = 0, dwgctl = 0, alphactrl = 0, stencil = 0, stencilctl = 0, planes = ~0u, fog_color = 0;
    float zscale = 1.0f;
    bool use_z = false, fog = false, sum = false; // sum: the vertices carry the secondary colour apart
    Combine c;
    TexRegs tex[2];
    bool repeat[2][2] = {}; // by stage and coordinate
    uint8_t cube_mask = 0u; // bit i: stage i samples a cube map
    uint32_t cube_face_bytes[2] = {};
};

// Coordinates of the stages for one triangle: s and t over q, and q. Repeated ones move close to 0, where the hardware
// has its precision.
struct MgaCoords {
    float u[2][3][2], q[3];
    uint8_t face[2] = {0u, 0u};
};

[[maybe_unused]] constexpr uint32_t kMgaOrgAgp = 3u; // SRCORG / DSTORG: system memory over AGP aperture
extern MgaDev g_mga;
extern const i2c::BitBangOps kMgaDdcOps;
extern MgaDraw g_prep_draw;
extern const MgaDraw* g_direct_draw;

uintptr_t mga_dma_va_base();
void mga_invalidate_cache(MgaDev* m);
bool mga_dma_at_end(MgaDev* m);
bool mga_dma_poll(MgaDev* m);
void mga_dma_rewind(MgaDev* m);
bool mga_vram_answers(MgaDev* m);
void mga_engine_reset(MgaDev* m);
bool mga_dma_wait_seq(MgaDev* m, uint64_t seq);
bool mga_dma_wait(MgaDev* m);
void mga_dma_pack_block(MgaDev* m);
void mga_vsync_arm(MgaDev* m, bool irq);
void mga_flip_wait(MgaDev* m);
void mga_vtx_close(MgaDev* m, bool may_kick = true);
void mga_dma_kick(MgaDev* m);
bool mga_dma_room(MgaDev* m, uint32_t prim, uint32_t vtx);
void mga_wait_idle_mmio(uintptr_t mmio);
void mga_wait_idle(FbDev* self);
void mga_init_2d(MgaDev* m);
void mga_ddc_set(void* ctx, bool sda_hi, bool scl_hi);
bool mga_ddc_get_sda(void* ctx);
bool mga_ddc_get_scl(void* ctx);
void mga_g450_program_pixpllc(MgaDev* m, uint32_t clock_khz);
void mga_program_pixpllc(MgaDev* m, uint32_t clock_khz);
void mga_graphics_mode(MgaDev* m);
bool mga_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
void mga_crtc2_disable(MgaDev* m);
bool mga_crtc2_set_scanout(MgaDev* m, uint32_t vram_off);
bool mga_crtc2_set_mode(MgaDev* m, uint32_t width, uint32_t height, uint32_t vram_off, bool clone);
bool mga_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
void mga_draw_sync(MgaDev* m);
void mga_set_clip(MgaDev* m, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1, uint32_t pitch_px, uint32_t dst_add);
uint32_t mga_storm_org(const MgaDev* m, uint32_t off, uint32_t cpp);
void mga_begin(MgaDev* m, uint32_t planes, uint32_t org);
void mga_end(MgaDev* m, uint32_t planes, uint32_t org);
void mga_fill(MgaDev* m, uint32_t off, uint32_t pitch, uint32_t cpp, const pipe::Rect& r, uint32_t pixel, uint32_t planes);
void mga_copy(MgaDev* m, uint32_t dst, uint32_t dpitch, uint32_t dx, uint32_t dy, uint32_t src, uint32_t spitch, uint32_t sx, uint32_t sy,
              uint32_t w, uint32_t h, uint32_t cpp, bool flip = false);
bool mga_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       const uint32_t* pixels);
bool mga_hw_vram_clear(FbDev* self, uint64_t off, uint64_t bytes);
bool mga_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool mga_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool mga_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                          uint32_t fg_rgb, uint32_t bg_rgb,
                          const uint8_t* bits, size_t bits_len);
void mga_emit_warp_pipe(MgaDev* m, uint32_t pipe);
bool mga_install_warp(MgaDev* m, const uint8_t* fw, size_t len);
bool mga_load_warp_fw(abi::IoRing& ring, MgaDev* m);
bool mga_warp_hw_init(MgaDev* m);
bool mga_surface(const pipe::Surface& s, uint32_t& off, uint32_t& pitch);
bool mga_clip_rect(const pipe::State& st, uint32_t w, uint32_t h, pipe::Rect& r);
bool mga_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c);
bool mga_prepare_uncached(MgaDev* m, const pipe::State& st, const tnl::Batch& b, bool warp, MgaDraw& d, bool& failed);
bool mga_prepare(MgaDev* m, const pipe::State& st, const tnl::Batch& b, bool warp, MgaDraw& d, bool& failed);
void mga_draw_state(MgaDev* m, const MgaDraw& d);
void mga_tex_regs(MgaDev* m, uint32_t stage, const TexRegs& t, const TexRegs* prev, bool warp, uint32_t& cur_ctl2);
void mga_textures(MgaDev* m, const MgaDraw& d, bool warp);
uint32_t mga_twice(uint32_t argb);
void mga_coords(const FbDev* dev, const MgaDraw& d, const tnl::Batch& b, uint32_t first, MgaCoords& o);
bool mga_draw_warp(MgaDev* m, const MgaDraw& d, const tnl::Batch& b);
void mga_trapezoids(MgaDev* m, const MgaDraw& d, const tnl::Batch& b, uint32_t first);
void mga_vtx_close(MgaDev* m, bool may_kick);
bool mga_vtx_open_chunk(MgaDev* m, const MgaDraw& d, const pipe::State* st, bool fill, uint32_t pipe, uint32_t words, tnl::DirectSink& sink);
bool mga_draw_flush_chunk(FbDev* self, tnl::DirectSink& sink, bool more);
bool mga_draw_begin(FbDev* self, const pipe::State& st, bool fill, tnl::DirectSink& sink, bool& nothing, bool& failed);
bool mga_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b);
bool mga_dual(const MgaDev* m);
bool mga_depth_fmt(const MgaDev* m, PipeFmt f);
uint64_t mga_pipe_tex_size(FbDev* self, const pipe::Texture& t);
uint64_t mga_pipe_zs_size(FbDev*, PipeFmt f, uint32_t, uint32_t h, uint32_t pitch);
bool mga_tex_rows(MgaDev* m, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data, bool write);
bool mga_image_dma(MgaDev* m, uint32_t at, uint32_t pitch, uint32_t cpp, bool zs, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data,
                   bool write);
bool mga_tex_dma(MgaDev* m, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data, bool write);
bool mga_hw_read_rect(FbDev* self, uint64_t vram_off, uint32_t level_off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                      uint32_t* dst);
bool mga_pipe_tex_write_shm(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                            uint32_t shm_id, uint64_t shm_off);
bool mga_pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const void* data);
bool mga_pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       void* data);
bool mga_pipe_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr,
                   abi::PipeFilter filter, bool mirror_x, bool mirror_y);
void mga_pipe_caps(FbDev* self, abi::PipeCaps& c);
uint32_t mga_pipe_fmt_caps(FbDev* self, PipeFmt f);
void mga_init_pipe(FbDev& b);
bool mga_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool mga_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
size_t mga_probe_vram_bytes(abi::IoRing& ring, volatile uint32_t* fb, size_t max_bytes);
void mga_dma_begin(MgaDev* m);
int32_t mga_dma_keep(MgaDev* m, bool keep);
void mga_take_over(MgaDev* m);
void mga_hw_status(FbDev* self, gpu::Vec<char>& out);
bool mga_hw_set(FbDev* self, const char* key, size_t len, uint32_t value);
void mga_agp_probe(MgaDev* m, const abi::PciDevInfo& pinfo);
[[maybe_unused]] bool mga_agp_configure(MgaDev* m, uint32_t aper_pa, uint32_t aper_size, uint8_t rate, bool sba);
void mga_stop(FbDev* self);
void mga_hw_flush(FbDev* self);
uint64_t mga_hw_fence(FbDev* self);
bool mga_hw_fence_passed(FbDev* self, uint64_t token);


inline uint8_t mga_dmareg(uintptr_t reg) {
    if (reg >= 0x1C00u && reg <= 0x1DFFu) return static_cast<uint8_t>((reg - 0x1C00u) >> 2);
    if (reg >= 0x2C00u && reg <= 0x2DFFu) return static_cast<uint8_t>(((reg - 0x2C00u) >> 2) | 0x80u);
    return static_cast<uint8_t>((kMgaDmaPad - 0x1C00u) >> 2);
}

inline bool mga_is_storm(const MgaDev* m) {
    return m->chipset == MgaChipset::kStorm1064 || m->chipset == MgaChipset::kStorm2164;
}
inline bool mga_is_g200(const MgaDev* m) { return m->chipset == MgaChipset::kG200; }
inline bool mga_is_g400(const MgaDev* m) {
    return m->chipset == MgaChipset::kG400 || m->chipset == MgaChipset::kG550;
}

inline uint8_t r_crtc(uintptr_t mmio, uint8_t idx) {
    w8(mmio, kMgaCrtcIndex, idx);
    return r8(mmio, kMgaCrtcData);
}
inline void w_crtc(uintptr_t mmio, uint8_t idx, uint8_t val) {
    w8(mmio, kMgaCrtcIndex, idx);
    w8(mmio, kMgaCrtcData, val);
}
inline uint8_t r_ecrt(uintptr_t mmio, uint8_t idx) {
    w8(mmio, kMgaExtVgaIdx, idx);
    return r8(mmio, kMgaExtVgaData);
}
inline void w_ecrt(uintptr_t mmio, uint8_t idx, uint8_t val) {
    w8(mmio, kMgaExtVgaIdx, idx);
    w8(mmio, kMgaExtVgaData, val);
}
inline void w_seq(uintptr_t mmio, uint8_t idx, uint8_t val) {
    w8(mmio, kMgaSeqIndex, idx);
    w8(mmio, kMgaSeqData, val);
}
inline uint8_t r_dac(uintptr_t mmio, uint8_t idx) {
    w8(mmio, kMgaDacIdx, idx);
    return r8(mmio, kMgaDacData);
}
inline void w_dac(uintptr_t mmio, uint8_t idx, uint8_t val) {
    w8(mmio, kMgaDacIdx, idx);
    w8(mmio, kMgaDacData, val);
}

inline void mga_fifo(uintptr_t mmio, uint32_t slots) {
    for (uint32_t spin = 0; spin < 200000u; ++spin) {
        const uint32_t fs = r32(mmio, kMgaFifoStatus);
        if ((fs & 0x200u) != 0u || (fs & 0x7Fu) >= slots) return;
    }
}
inline void mga_emit(MgaDev* m, uintptr_t reg, uint32_t val);

inline void mga_emit(MgaDev* m, uintptr_t reg, uint32_t val) {
    if (!m->dma_enabled) {
        if (m->fifo_avail == 0u) {
            for (uint32_t spin = 0; spin < 200000u; ++spin) {
                const uint32_t fs = r32(m->mmio, kMgaFifoStatus);
                if ((fs & 0x200u) != 0u) { m->fifo_avail = 64u; break; }
                const uint32_t slots = fs & 0x7Fu;
                if (slots > 0u) { m->fifo_avail = slots; break; }
            }
        }
        w32_fast(m->mmio, reg, val);
        if (m->fifo_avail > 0u) --m->fifo_avail;
        return;
    }
    // Before a block, as a submission may end any of them: the microcode follows the buffer
    if (m->pend_cnt == 0u &&
        (m->prim_tail + kMgaDmaSpare > m->prim_bytes ||
         (m->busy_prim_lo < m->busy_prim_hi && m->prim_tail < m->busy_prim_hi && m->prim_tail + kMgaDmaSpare > m->busy_prim_lo))) {
        (void)mga_dma_room(m, 0u, 0u);
    }
    m->pend_reg[m->pend_cnt] = reg;
    m->pend_val[m->pend_cnt] = val;
    if (++m->pend_cnt == 4u) mga_dma_pack_block(m);
}

inline void mga_set_reg(MgaDev* m, uint32_t& cached, uintptr_t reg, uint32_t val) {
    if (cached == val) return;
    cached = val;
    mga_emit(m, reg, val);
}

// --- Hardware 2D Acceleration Engine ---

inline void mga_align_block(MgaDev* m) {
    while (m->dma_enabled && m->pend_cnt != 0u) {
        mga_emit(m, kMgaDmaPad, 0u);
    }
}

inline void mga_warp_suspend(MgaDev* m) {
    if (m->vtx_open) mga_vtx_close(m);
    if (!m->warp_enabled || m->warp_active_pipe == 0xFFu) return;
    mga_draw_sync(m);
    mga_emit(m, mga_is_g200(m) ? kMgaWiAddr : kMgaWiAddr2, 0u); // MGA_WMODE_SUSPEND
    mga_emit(m, kMgaDmaPad, 0u);
    mga_emit(m, kMgaDmaPad, 0u);
    mga_emit(m, kMgaDmaPad, 0u);
    m->warp_active_pipe = 0xFFu;
    m->tex_valid_mask = 0u;
    m->tex_trans_set = false;
    m->vtx_open = false;
    m->vtx_open_bytes = 0u;
    m->tex_stages = 0u;
    m->tex_valid_mask = 0u;
}

inline MgaEdge make_edge(int32_t xa, int32_t ya, int32_t xb, int32_t yb) {
    const int32_t dx = xb - xa, dy = yb - ya;
    const bool neg = dx < 0;
    const int32_t adx = neg ? -dx : dx;
    return MgaEdge{
        xa, dy,
        static_cast<uint32_t>(neg ? (dx + dy - 1) : -dx),
        static_cast<uint32_t>(-adx),
        neg,
    };
}

inline void emit_left_edge(MgaDev* m, const MgaEdge& e) {
    mga_emit(m, kMgaFxLeft, static_cast<uint32_t>(e.x));
    mga_emit(m, kMgaAr0,    static_cast<uint32_t>(e.dy));
    mga_emit(m, kMgaAr1,    e.err);
    mga_emit(m, kMgaAr2,    e.nadx);
}

inline void emit_right_edge(MgaDev* m, const MgaEdge& e) {
    mga_emit(m, kMgaFxRight, static_cast<uint32_t>(e.x));
    mga_emit(m, kMgaAr6,     static_cast<uint32_t>(e.dy));
    mga_emit(m, kMgaAr4,     e.err);
    mga_emit(m, kMgaAr5,     e.nadx);
}

inline void emit_trap_run(MgaDev* m, const MgaEdge& l, const MgaEdge& r, int32_t lines) {
    const uint32_t sgn = (l.neg ? 0x00000002u : 0u) | (r.neg ? 0x00000020u : 0u);
    mga_emit(m, kMgaSgn, sgn);
    mga_emit(m, kMgaLen | kMgaExec, static_cast<uint32_t>(lines));
}

inline uint32_t clamp_z15(double v) {
    if (v <= 0.0) return 0u;
    if (v >= 2147483647.0) return 0x7FFFFFFFu;
    return static_cast<uint32_t>(v);
}

inline uint32_t clamp_zslope(double v) {
    if (v >= 2147483647.0) return 0x7FFFFFFFu;
    if (v <= -2147483648.0) return 0x80000000u;
    return static_cast<uint32_t>(static_cast<int32_t>(v));
}

// --- WARP triangle setup ---
// Verified against mesa-remeber linux/drivers/gpu/drm/mga/{mga_warp.c,mga_submit.c,mga_drv.h}
// and mesa/src/mesa/drivers/dri/mga/{mgavb.c,mga_texstate.c,mgastate.c}.

inline uint32_t mga_warp_pipe_pa_for(const MgaDev* m, uint32_t pipe) {
    switch (pipe) {
        case kMgaWarpPipeT1:  return m->warp_pipe_pa[0];
        case kMgaWarpPipeT2:  return m->warp_pipe_pa[1];
        case kMgaWarpPipeT1F: return m->warp_pipe_pa[2] ? m->warp_pipe_pa[2] : m->warp_pipe_pa[0];
        case kMgaWarpPipeT2F: return m->warp_pipe_pa[3] ? m->warp_pipe_pa[3] : m->warp_pipe_pa[1];
        case kMgaWarpPipeT1SF: return m->warp_pipe_pa[4];
        case kMgaWarpPipeT2SF: return m->warp_pipe_pa[5];
        default:              return m->warp_pipe_pa[0];
    }
}

inline uint32_t mga_select_warp_pipe(const MgaDev* m, const MgaDraw& d) {
    if (!d.sum && !d.fog) {
        const uint32_t p = d.c.stages == 2 ? kMgaWarpPipeT2 : kMgaWarpPipeT1;
        if (mga_warp_pipe_pa_for(m, p)) return p;
    }
    return d.c.stages == 2 ? kMgaWarpPipeT2SF : kMgaWarpPipeT1SF;
}

} // namespace fb::mga
