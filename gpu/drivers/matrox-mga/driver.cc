// Matrox Millennium/Mystique/G200/G400 KMS, 2D/3D WARP, and HW cursor driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/cursor.h"
#include "abi/drm.h"
#include "common/klog.h"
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

namespace fb {
using namespace mga;
namespace {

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
[[maybe_unused]] constexpr uint32_t kMgaOrgAgp = 3u; // SRCORG / DSTORG: system memory over AGP aperture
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

inline uint8_t mga_dmareg(uintptr_t reg) {
    if (reg >= 0x1C00u && reg <= 0x1DFFu) return static_cast<uint8_t>((reg - 0x1C00u) >> 2);
    if (reg >= 0x2C00u && reg <= 0x2DFFu) return static_cast<uint8_t>(((reg - 0x2C00u) >> 2) | 0x80u);
    return static_cast<uint8_t>((kMgaDmaPad - 0x1C00u) >> 2);
}

uintptr_t mga_dma_va_base() {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    return driver_fixed_va(0x00000010001C0000ULL);
#elif defined(__i386__)
    return driver_fixed_va(0x20000000U);
#else
    return driver_fixed_va(0x101C0000U);
#endif
}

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

MgaDev g_mga{};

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

void mga_invalidate_cache(MgaDev* m) {
    m->last_tdual0      = 0xFFFFFFFFu;
    m->last_tdual1      = 0xFFFFFFFFu;
    for (uint32_t& b : m->last_bump_mat) b = 0xFFFFFFFFu;
    m->last_bump_scale  = 0xFFFFFFFFu;
    m->last_bump_offset = 0xFFFFFFFFu;
    m->last_fogcol      = 0xFFFFFFFFu;
    m->last_stencil     = 0xFFFFFFFFu;
    m->last_stencilctl  = 0xFFFFFFFFu;
    m->tex_stages       = 0u;
    m->warp_active_pipe = 0xFFu;
    m->tex_valid_mask = 0u;
    m->tex_trans_set = false;
    m->vtx_open = false;
    m->vtx_open_bytes = 0u;
    m->last_maccess     = 0xFFFFFFFFu;
    m->last_pitch       = 0xFFFFFFFFu;
    m->last_dst_off     = 0xFFFFFFFFu;
    m->last_src_off     = 0xFFFFFFFFu;
    m->last_z_off       = 0xFFFFFFFFu;
    m->last_fcol        = 0xFFFFFFFFu;
    m->last_alpha_start = 0xFFFFFFFFu;
    m->last_alphactrl   = 0xFFFFFFFFu;
    m->last_dwgctl      = 0xFFFFFFFFu;
    m->last_cxbndry     = 0xFFFFFFFFu;
    m->last_ytop        = 0xFFFFFFFFu;
    m->last_ybot        = 0xFFFFFFFFu;
    m->alpha_inc_zeroed = false;
}

void mga_init_2d(MgaDev* m);
bool mga_warp_hw_init(MgaDev* m);
void mga_dma_kick(MgaDev* m);
inline void mga_emit(MgaDev* m, uintptr_t reg, uint32_t val);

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

bool mga_dma_at_end(MgaDev* m) {
    const uint32_t st = r32(m->mmio, kMgaStatus);
    return (st & (kMgaStatusEndPrDma | kMgaStatusDwgBusy)) == kMgaStatusEndPrDma && (r32(m->mmio, kMgaPrimAddress) & ~3u) == m->dma_end_pa;
}

// Looks which submissions completed; true if all did
bool mga_dma_poll(MgaDev* m) {
    if (m->done == m->seq) return true;
    if (m->sync_reg) {
        // The number passes with the DMA while the last list may still draw
        uint64_t behind = (static_cast<uint32_t>(m->seq) - (r32(m->mmio, kMgaDwgSync) >> 2)) & kMgaSyncMask;
        if (!behind && !mga_dma_at_end(m)) behind = 1u;
        if (behind < m->seq - m->done) m->done = m->seq - behind;
    } else if (mga_dma_at_end(m)) {
        m->done = m->seq;
    }
    if (m->done == m->seq) {
        m->busy_prim_lo = m->busy_prim_hi = 0u;
        m->busy_vtx_lo = m->busy_vtx_hi = 0u;
        return true;
    }
    return false;
}

void mga_dma_rewind(MgaDev* m) {
    m->prim_start = m->prim_tail = 0u;
    m->vtx_start = m->vtx_tail = 0u;
    m->busy_prim_lo = m->busy_prim_hi = 0u;
    m->busy_vtx_lo = m->busy_vtx_hi = 0u;
}

bool mga_vram_answers(MgaDev* m) {
    volatile uint32_t* p = m->base.pixels + m->base.vram_bytes / 4u - 2u;
    const uint32_t a = p[0], b = p[1];
    p[0] = 0xA55A5678u;
    p[1] = 0x55AA1234u;
    mga_mb();
    const bool ok = p[0] == 0xA55A5678u && p[1] == 0x55AA1234u;
    p[0] = a;
    p[1] = b;
    return ok;
}

// The card stopped. Its memory may not survive a reset in the middle of an access: then it is given up.
void mga_engine_reset(MgaDev* m) {
    const uintptr_t mmio = m->mmio;
    if (m->ring) {
        usr::KlogLine(*m->ring).s("[mga] stopped: primary ").x(r32(mmio, kMgaPrimAddress)).s(" of ").x(m->dma_end_pa).s(", secondary ")
            .x(r32(mmio, kMgaSecAddress)).s(" of ").x(r32(mmio, kMgaSecEnd)).s(", sync ").x(r32(mmio, kMgaDwgSync)).s(" of ")
            .x(static_cast<uint32_t>(m->seq) << 2).s(", status ").x(r32(mmio, kMgaStatus)).s(", fifo ").x(r32(mmio, kMgaFifoStatus));
    }
    const uint32_t hung = static_cast<uint32_t>(m->done) + 1u;
    w32(mmio, kMgaIEn, 0u);
    w32(mmio, kMgaRst, kMgaSoftReset);
    for (uint32_t i = 0; i < 200u; ++i) (void)r32(mmio, kMgaStatus);
    w32(mmio, kMgaRst, 0u);
    for (uint32_t i = 0; i < 200u; ++i) (void)r32(mmio, kMgaStatus);
    w32(mmio, kMgaIClear, 0xFFFFFFFFu);
    m->pend_cnt = 0u;
    m->done = m->seq;
    mga_dma_rewind(m);
    if (m->irq_claimed) w32(mmio, kMgaIEn, kMgaSoftTrapBit);
    mga_init_2d(m);
    bool ok = mga_vram_answers(m) && (!m->warp_enabled || mga_warp_hw_init(m));
    if (ok) {
        mga_emit(m, kMgaDmaPad, 0u);
        mga_dma_kick(m);
        for (uint32_t i = 0; i < 100000u && !mga_dma_poll(m); ++i) {}
        ok = m->done == m->seq;
    }
    if (m->ring) usr::KlogLine(*m->ring).s(ok ? "[mga] reset, it works again" : "[mga] the reset did not help, no more GPU work");
    if (m->base.gpu_reset) m->base.gpu_reset(&m->base, {ok, true, 0u, hung, static_cast<uint32_t>(m->seq)});
    if (ok) return;
    m->done = m->seq;
    m->base.hw_lost = true;
    m->dma_enabled = m->warp_enabled = false;
}

// Returns once submission `seq` completed; false: the card was reset
bool mga_dma_wait_seq(MgaDev* m, uint64_t seq) {
    for (uint32_t spin = 0; spin < 32u; ++spin) {
        if (mga_dma_poll(m) || m->done >= seq) return true;
    }
    if (!m->ring) {
        for (uint32_t i = 0; i < kMgaBlindPolls; ++i) {
            if (mga_dma_poll(m) || m->done >= seq) return true;
        }
        return mga_engine_reset(m), false;
    }
    if (m->irq_claimed && (r32(m->mmio, kMgaStatus) & (kMgaStatusEndPrDma | kMgaSoftTrapBit)) == 0u) {
        (void)usr::ring_call(*m->ring, usr::make_sqe(abi::OpCode::kIrqWait, m->irq, 0, 0, 50u, 134));
        w32(m->mmio, kMgaIClear, kMgaSoftTrapBit);
        if (mga_dma_poll(m) || m->done >= seq) return true;
    }
    for (uint32_t spin = 0; spin < 256u; ++spin) {
        if (mga_dma_poll(m) || m->done >= seq) return true;
    }
    uint32_t seen[3] = {};
    const uint64_t start = usr::clock_us(*m->ring);
    uint64_t t = start;
    uint32_t iter = 0;
    for (uint64_t since = start;;) {
        if (mga_dma_poll(m) || m->done >= seq) return true;
        const bool read = (r32(m->mmio, kMgaStatus) & (kMgaStatusEndPrDma | kMgaSoftTrapBit)) != 0u;
        if (m->irq_claimed && !read) {
            (void)usr::ring_call(*m->ring, usr::make_sqe(abi::OpCode::kIrqWait, m->irq, 0, 0, 50u, 134));
            w32(m->mmio, kMgaIClear, kMgaSoftTrapBit);
            if (mga_dma_poll(m) || m->done >= seq) return true;
            iter = 0u;
        }
        if ((iter++ & 255u) == 0u) {
            const uint32_t now[3] = {r32(m->mmio, kMgaPrimAddress), r32(m->mmio, kMgaSecAddress), r32(m->mmio, kMgaDwgSync)};
            t = usr::clock_us(*m->ring);
            if (now[0] != seen[0] || now[1] != seen[1] || now[2] != seen[2]) {
                since = t;
                for (uint32_t i = 0; i < 3u; ++i) seen[i] = now[i];
            } else if (t - since > kMgaStallUs) {
                return mga_engine_reset(m), false;
            }
            if (t - start > kMgaSpinUs) usr::sleep_ms(*m->ring, 1u);
        }
    }
}

bool mga_dma_wait(MgaDev* m) {
    return mga_dma_wait_seq(m, m->seq);
}

void mga_dma_pack_block(MgaDev* m) {
    auto* dst = reinterpret_cast<uint32_t*>(m->dma_va + m->prim_tail);
    const uint32_t hdr =
        static_cast<uint32_t>(mga_dmareg(m->pend_reg[0])) |
        (static_cast<uint32_t>(mga_dmareg(m->pend_reg[1])) << 8) |
        (static_cast<uint32_t>(mga_dmareg(m->pend_reg[2])) << 16) |
        (static_cast<uint32_t>(mga_dmareg(m->pend_reg[3])) << 24);
    dst[0] = abi::cpu_to_le32(hdr);
    dst[1] = abi::cpu_to_le32(m->pend_val[0]);
    dst[2] = abi::cpu_to_le32(m->pend_val[1]);
    dst[3] = abi::cpu_to_le32(m->pend_val[2]);
    dst[4] = abi::cpu_to_le32(m->pend_val[3]);
    m->prim_tail += 20u;
    m->pend_cnt = 0u;
}

// Forgets the last vertical sync, the status has the next one
void mga_vsync_arm(MgaDev* m, bool irq) {
    const uint8_t v = static_cast<uint8_t>((r_crtc(m->mmio, 0x11) & ~0x30u) | (irq ? 0u : 0x20u));
    w_crtc(m->mmio, 0x11, v);
    w_crtc(m->mmio, 0x11, v | 0x10u);
}

// The display takes a new buffer with the vertical sync, only then the old one may be drawn to
void mga_flip_wait(MgaDev* m) {
    if (!m->flip_pending) return;
    m->flip_pending = false;
    auto shown = [m] { return (r32(m->mmio, kMgaStatus) & kMgaStatusVsyncPen) != 0u; };
    if (!m->ring) {
        for (uint32_t i = 0; i < kMgaBlindPolls && !shown(); ++i) {}
        return;
    }
    if (shown()) return;
    const uint64_t start = usr::clock_us(*m->ring);
    const uint8_t v = r_crtc(m->mmio, 0x11);
    if (m->irq_claimed) w_crtc(m->mmio, 0x11, v & ~0x20u); // a sync since then interrupts at once
    while (!shown() && usr::clock_us(*m->ring) - start < kMgaFrameUs) {
        if (m->irq_claimed) (void)usr::ring_call(*m->ring, usr::make_sqe(abi::OpCode::kIrqWait, m->irq, 0, 0, 20u, 134));
        else usr::sleep_ms(*m->ring, 1u);
        if (m->irq_claimed) w32(m->mmio, kMgaIClear, kMgaSoftTrapBit);
    }
    mga_vsync_arm(m, false);
}

void mga_vtx_close(MgaDev* m, bool may_kick = true);

// Sends what was emitted as one submission, after the one before
void mga_dma_kick(MgaDev* m) {
    if (!m->dma_enabled) return;
    if (m->vtx_open) mga_vtx_close(m, false);
    if (m->pend_cnt > 0u) {
        for (; m->pend_cnt < 4u; ++m->pend_cnt) {
            m->pend_reg[m->pend_cnt] = kMgaDmaPad;
            m->pend_val[m->pend_cnt] = 0u;
        }
        mga_dma_pack_block(m);
    }
    if (m->prim_tail == m->prim_start || !mga_dma_wait(m)) return;
    mga_flip_wait(m);
    ++m->seq;
    const bool sync = !mga_is_storm(m);
    m->pend_reg[0] = m->pend_reg[1] = kMgaDmaPad;
    m->pend_val[0] = m->pend_val[1] = m->pend_val[3] = 0u;
    m->pend_reg[2] = sync ? kMgaDwgSync : kMgaDmaPad;
    m->pend_val[2] = sync ? static_cast<uint32_t>(m->seq) << 2 : 0u;
    m->pend_reg[3] = m->irq_claimed ? kMgaSoftTrap : kMgaDmaPad;
    mga_dma_pack_block(m);
    // The card reads up to 32 bytes past the end, so the next commands start behind them
    const uint32_t pad4 = abi::cpu_to_le32(static_cast<uint32_t>(mga_dmareg(kMgaDmaPad)) * 0x01010101u);
    auto* pad = reinterpret_cast<uint32_t*>(m->dma_va + m->prim_tail);
    for (uint32_t i = 0; i < 10u; ++i) pad[i] = i % 5u ? 0u : pad4;
    mga_mb();
    const uintptr_t mmio = m->mmio;
    if (m->irq_claimed) w32(mmio, kMgaIClear, kMgaSoftTrapBit);
    w32(mmio, kMgaPrimAddress, m->dma_pa + m->prim_start); // MGA_DMA_GENERAL = 0
    m->dma_end_pa = m->dma_pa + m->prim_tail;
    w32(mmio, kMgaPrimEnd, m->dma_end_pa);
    m->busy_prim_lo = m->prim_start;
    m->busy_prim_hi = m->prim_tail + 40u;
    m->busy_vtx_lo = m->vtx_start;
    m->busy_vtx_hi = m->vtx_tail;
    m->prim_start = m->prim_tail += 40u;
    m->vtx_start = m->vtx_tail;
}

// Space for so many bytes of registers and vertices, without a submission in between.
// Tracks the in-flight DMA ranges so wrapping to offset 0 can overlap CPU fill with GPU execution.
bool mga_dma_room(MgaDev* m, uint32_t prim, uint32_t vtx) {
    auto overlaps = [](uint32_t lo, uint32_t hi, uint32_t blo, uint32_t bhi) {
        return blo < bhi && lo < bhi && hi > blo;
    };
    const uint32_t pneed = prim + kMgaDmaSpare, vneed = vtx + kMgaVtxAlign;
    const bool sent = m->pend_cnt == 0u && m->prim_tail == m->prim_start;
    if (sent && (m->prim_tail > m->prim_bytes / 4u || m->vtx_tail > m->vtx_bytes / 4u) && mga_dma_poll(m)) mga_dma_rewind(m);
    if (m->prim_tail + pneed <= m->prim_bytes && m->vtx_tail + vneed <= m->vtx_bytes &&
        !overlaps(m->prim_tail, m->prim_tail + pneed, m->busy_prim_lo, m->busy_prim_hi) &&
        !overlaps(m->vtx_tail, m->vtx_tail + vneed, m->busy_vtx_lo, m->busy_vtx_hi)) {
        return true;
    }
    mga_dma_kick(m);
    if (mga_dma_poll(m)) {
        mga_dma_rewind(m);
        return m->dma_enabled;
    }
    if (pneed <= m->prim_bytes && vneed <= m->vtx_bytes &&
        !overlaps(0u, pneed, m->busy_prim_lo, m->busy_prim_hi) &&
        !overlaps(0u, vneed, m->busy_vtx_lo, m->busy_vtx_hi)) {
        m->prim_start = m->prim_tail = 0u;
        m->vtx_start = m->vtx_tail = 0u;
        return m->dma_enabled;
    }
    if (mga_dma_wait(m)) mga_dma_rewind(m);
    return m->dma_enabled;
}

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

void mga_wait_idle_mmio(uintptr_t mmio) {
    (void)r32(mmio, kMgaStatus);
    for (uint32_t spin = 0; spin < 1000000u; ++spin) {
        const uint32_t st = r32(mmio, kMgaStatus);
        const uint32_t fs = r32(mmio, kMgaFifoStatus);
        if ((st & kMgaStatusDwgBusy) == 0u && (fs & 0x200u) != 0u) return;
    }
}

void mga_wait_idle(FbDev* self) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    mga_dma_kick(m);
    mga_dma_wait(m);
    mga_flip_wait(m); // the CPU draws next
    mga_wait_idle_mmio(m->mmio);
    w8(m->mmio, 0x1FFFu, 0u); // MGAREG_CACHEFLUSH: flush G400 3D pixel write cache to VRAM
    mga_wait_idle_mmio(m->mmio);
    // Flush MGA host-read cache (MGA-1064SG 5.1.6) so CPU VRAM reads never return stale pixels.
    w8(m->mmio, kMgaCrtcIndex, r8(m->mmio, kMgaCrtcIndex));
}

void mga_init_2d(MgaDev* m) {
    const uintptr_t mmio = m->mmio;
    const uint32_t max_x = (m->base.width > 0) ? (m->base.width - 1u) : 0x0FFFu;
    const uint32_t max_y = (m->base.height > 0 && m->cur_pitch_px > 0)
        ? ((m->base.height - 1u) * m->cur_pitch_px) : 0x01FFFFFFu;
    mga_wait_idle(&m->base);
    mga_fifo(mmio, 16);
    w32(mmio, kMgaPitch, m->cur_pitch_px);
    w32(mmio, kMgaYDstOrg, 0u);
    w32(mmio, kMgaZOrg, 0u);
    w32(mmio, kMgaPlnWt, 0xFFFFFFFFu);
    w32(mmio, kMgaSrcOrg, 0u);
    w32(mmio, kMgaDstOrg, 0u);
    w32(mmio, kMgaOpMode, m->dma_enabled ? 0x00000000u : 0x00000004u); // DMAMOD=GENERAL when primary DMA active
    w32(mmio, kMgaCxBndry, (max_x << 16) | 0u);
    w32(mmio, kMgaYTop, 0u);
    w32(mmio, kMgaYBot, max_y);
    w32(mmio, kMgaMAccess, 0x00000002u); // 32-bpp (PW32)
    w32(mmio, kMgaFogCol, 0u);
    w32(mmio, kMgaWFlag, 0u);
    if (mga_is_g400(m)) {
        // Suspend WARP engine first (MGA_WIADDR2 = MGA_WMODE_SUSPEND) so no stale WARP
        // microcode can fetch over PCI/AGP on cold boot, zero TMU state, and toggle
        // TEXCTL2 with LEN|EXEC=0 (no 1-pixel trap draw) to reset the G400 TMU pipe.
        w32(mmio, kMgaWiAddr2, 0u);
        w32(mmio, kMgaWFlag1, 0u);
        w32(mmio, kMgaStencil, 0u);
        w32(mmio, kMgaStencilCtl, 0u);
        mga_fifo(mmio, 16);
        w32(mmio, kMgaTexOrg, 0u);
        w32(mmio, kMgaTexOrg1, 0u);
        w32(mmio, kMgaTexOrg2, 0u);
        w32(mmio, kMgaTexOrg3, 0u);
        w32(mmio, kMgaTexOrg4, 0u);
        w32(mmio, kMgaTexCtl, 0x00000006u);
        w32(mmio, kMgaTexCtl2, 0x00008000u);
        w32(mmio, kMgaTexWidth, 0u);
        w32(mmio, kMgaTexHeight, 0u);
        w32(mmio, kMgaTexFilter, 0x01E00000u);
        w32(mmio, kMgaTDualStage0, 0u);
        w32(mmio, kMgaTDualStage1, 0u);
        w32(mmio, kMgaAlphaCtrl, 0x00000001u);
        mga_fifo(mmio, 12);
        w32(mmio, kMgaTmr0, 0u);
        w32(mmio, kMgaTmr1, 0u);
        w32(mmio, kMgaTmr2, 0u);
        w32(mmio, kMgaTmr3, 0u);
        w32(mmio, kMgaTmr4, 0u);
        w32(mmio, kMgaTmr5, 0u);
        w32(mmio, kMgaTmr6, 0u);
        w32(mmio, kMgaTmr7, 0u);
        w32(mmio, kMgaTmr8, 0x01000000u);
        mga_fifo(mmio, 8);
        w32(mmio, kMgaTexCtl2, 0x00008000u);
        w32(mmio, kMgaLen | kMgaExec, 0u);
        w32(mmio, kMgaTexCtl2, 0x00008080u);
        w32(mmio, kMgaLen | kMgaExec, 0u);
        w32(mmio, kMgaTexCtl2, 0x00008000u);
        mga_wait_idle_mmio(mmio);
    }
    mga_invalidate_cache(m);
}

// --- I2C Bit-Banged DDC2B / VESA EDID Probing (MGA1064 XGENIOCTRL/XGENIODATA) ---
void mga_ddc_set(void* ctx, bool sda_hi, bool scl_hi) {
    const uintptr_t mmio = reinterpret_cast<uintptr_t>(ctx);
    // Open-drain I2C: keep XGENIODATA DDC bits 0; XGENIOCTRL=1 drives low, 0 releases high.
    const uint8_t data = static_cast<uint8_t>(r_dac(mmio, kDacXGenIoData) & ~kMgaDdcMask);
    w_dac(mmio, kDacXGenIoData, data);
    uint8_t ctrl = static_cast<uint8_t>(r_dac(mmio, kDacXGenIoCtrl) & ~kMgaDdcMask);
    if (!sda_hi) ctrl |= kMgaDdcSdaBit;
    if (!scl_hi) ctrl |= kMgaDdcSclBit;
    w_dac(mmio, kDacXGenIoCtrl, ctrl);
}

bool mga_ddc_get_sda(void* ctx) {
    const uintptr_t mmio = reinterpret_cast<uintptr_t>(ctx);
    return (r_dac(mmio, kDacXGenIoData) & kMgaDdcSdaBit) != 0u;
}

bool mga_ddc_get_scl(void* ctx) {
    const uintptr_t mmio = reinterpret_cast<uintptr_t>(ctx);
    return (r_dac(mmio, kDacXGenIoData) & kMgaDdcSclBit) != 0u;
}

const i2c::BitBangOps kMgaDdcOps = {mga_ddc_set, mga_ddc_get_sda, mga_ddc_get_scl};

// --- Hardware KMS Modesetting (CRTC + CRTCEXT + MGA1064 Pixel PLL C) ---

// G450 / G550 native dual-head DAC Pixel PLL C programming (matroxfb g450_pll.c).
void mga_g450_program_pixpllc(MgaDev* m, uint32_t clock_khz) {
    const uintptr_t mmio = m->mmio;
    constexpr uint32_t ref_freq = 27000u;
    constexpr uint32_t vco_min  = 256000u;
    constexpr uint32_t vco_max  = 600000u; // of cards whose BIOS does not name another
    constexpr uint32_t kNoMore  = 0x01FFFFFFu;

    auto vco2f = [](uint32_t p, uint32_t fvco) -> uint32_t {
        return (p & 0x40u) ? fvco : (fvco >> ((p & 3u) + 1u));
    };
    auto mnp2vco = [&](uint32_t mnp) -> uint32_t {
        const uint32_t dm = ((mnp >> 16) & 0xFFu) + 1u;
        const uint32_t dn = ((mnp >> 7) & 0x1FEu) + 4u;
        return (ref_freq * dn + (dm >> 1)) / dm;
    };
    auto next_pll = [&](uint32_t& fvco, uint32_t mnp) -> uint32_t {
        uint32_t dm = (mnp >> 16) & 0xFFu;
        uint32_t dp = mnp & 0xFFu;
        uint32_t dn = 0u;
        uint32_t tvco = fvco;
        do {
            if (dm == 0u || dm == 0xFFu) {
                if (dm == 0u) {
                    if (dp & 0x40u) return kNoMore;
                    if (dp & 3u) --dp; else dp = 0x40u;
                    tvco >>= 1;
                    if (tvco < vco_min) return kNoMore;
                    fvco = tvco;
                }
                dp &= 0x43u;
                if      (tvco < 550000u)  { /* dp |= 0x00u; */ }
                else if (tvco < 700000u)  dp |= 0x08u;
                else if (tvco < 1000000u) dp |= 0x10u;
                else if (tvco < 1150000u) dp |= 0x18u;
                else                      dp |= 0x20u;
                dm = 9u;
            } else {
                --dm;
            }
            dn = ((tvco * (dm + 1u) + ref_freq) / (ref_freq * 2u)) - 2u;
        } while (dn < 0x03u || dn > 0x7Au);
        return (dm << 16) | (dn << 8) | dp;
    };

    // Disable pixel clock & power up PLL C
    const uint8_t xpwr = r_dac(mmio, kDacXPwrCtrl);
    w_dac(mmio, kDacXPwrCtrl, static_cast<uint8_t>(xpwr & ~0x04u));
    uint8_t pixclk = r_dac(mmio, kDacXPixClkCtrl);
    pixclk |= 0x0Cu; // DIS (0x04) | PLL_UP (0x08)
    w_dac(mmio, kDacXPixClkCtrl, pixclk);
    w_dac(mmio, kDacXPwrCtrl, xpwr);

    uint8_t misc = static_cast<uint8_t>((r8(mmio, kMgaMiscIn) & ~0x0Cu) | 0x0Cu); // Select PLL C
    w8(mmio, kMgaMiscOut, misc);

    // Enumerate and sort all valid (M, N, P) candidates by frequency error
    uint32_t cands[64]{};
    uint32_t deltas[64]{};
    uint32_t count = 0u;
    uint32_t xvco = 0u;
    uint32_t p0 = 0x40u;
    if (clock_khz > (vco_max / 2u)) {
        xvco = (clock_khz > vco_max) ? vco_max : clock_khz;
    } else {
        p0 = 3u;
        uint32_t tvco = clock_khz << (p0 + 1u);
        while (p0 > 0u && tvco > vco_max) { --p0; tvco >>= 1; }
        if (tvco < vco_min) tvco = vco_min;
        xvco = tvco;
    }
    for (uint32_t mnp = next_pll(xvco, 0xFF0000u | p0); mnp != kNoMore && count < 64u; mnp = next_pll(xvco, mnp)) {
        const uint32_t vco = mnp2vco(mnp);
        const uint32_t fout = vco2f(mnp, vco);
        const uint32_t delta = (fout >= clock_khz) ? (fout - clock_khz) : (clock_khz - fout);
        uint32_t idx = count;
        while (idx > 0u && delta <= deltas[idx - 1u]) {
            if (delta == deltas[idx - 1u] && vco != mnp2vco(cands[idx - 1u]) && vco < (vco_min * 17u / 16u)) {
                break;
            }
            cands[idx] = cands[idx - 1u];
            deltas[idx] = deltas[idx - 1u];
            --idx;
        }
        cands[idx] = mnp;
        deltas[idx] = delta;
        ++count;
    }
    if (count == 0u) return;

    auto set_and_test = [&](uint32_t mnp) -> bool {
        w_dac(mmio, kDacXPixPllCM, static_cast<uint8_t>((mnp >> 16) & 0xFFu));
        w_dac(mmio, kDacXPixPllCN, static_cast<uint8_t>((mnp >> 8) & 0xFFu));
        w_dac(mmio, kDacXPixPllCP, static_cast<uint8_t>(mnp & 0xFFu));
        for (uint32_t j = 0; j < 1000u; ++j) {
            if ((r_dac(mmio, kDacXPixPllStat) & 0x40u) != 0u) {
                uint32_t ok = 0u;
                for (uint32_t k = 0; k < 100u; ++k) {
                    if ((r_dac(mmio, kDacXPixPllStat) & 0x40u) != 0u) ++ok;
                }
                return ok >= 90u;
            }
        }
        return false;
    };

    uint32_t chosen = cands[0];
    bool locked = false, some = false;
    for (uint32_t i = 0; i < count && !locked; ++i) {
        uint32_t tries[3]{};
        uint32_t ntry = 0u;
        const uint32_t base = cands[i];
        tries[ntry++] = base;
        if ((base & 0x38u) != 0x38u) tries[ntry++] = base + 8u;
        if ((base & 0x38u) != 0u)    tries[ntry++] = base - 8u;
        for (uint32_t t = 0; t < ntry && !locked; ++t) {
            // It has to lock at the frequencies around it, too
            bool margin = true;
            for (uint32_t d = 3; d > 0u && margin; --d) margin = set_and_test(tries[t] - (d << 8)) && set_and_test(tries[t] + (d << 8));
            if (!set_and_test(tries[t])) continue;
            if (margin || !some) chosen = tries[t], some = true;
            locked = margin;
        }
    }
    if (!locked) {
        w_dac(mmio, kDacXPixPllCM, static_cast<uint8_t>((chosen >> 16) & 0xFFu));
        w_dac(mmio, kDacXPixPllCN, static_cast<uint8_t>((chosen >> 8) & 0xFFu));
        w_dac(mmio, kDacXPixPllCP, static_cast<uint8_t>(chosen & 0xFFu));
    }

    // Program G450/G550 panel mode filter (matroxfb_DAC1064.c g450_set_plls)
    uint8_t pan = 0x38u;
    if (m->chipset == MgaChipset::kG550) {
        if      (clock_khz <  45000u) pan = 0x00u;
        else if (clock_khz <  55000u) pan = 0x08u;
        else if (clock_khz <  70000u) pan = 0x10u;
        else if (clock_khz <  85000u) pan = 0x18u;
        else if (clock_khz < 100000u) pan = 0x20u;
        else if (clock_khz < 115000u) pan = 0x28u;
        else if (clock_khz < 125000u) pan = 0x30u;
    } else {
        if      (clock_khz <  45000u) pan = 0x00u;
        else if (clock_khz <  65000u) pan = 0x08u;
        else if (clock_khz <  85000u) pan = 0x10u;
        else if (clock_khz < 105000u) pan = 0x18u;
        else if (clock_khz < 135000u) pan = 0x20u;
        else if (clock_khz < 160000u) pan = 0x28u;
        else if (clock_khz < 175000u) pan = 0x30u;
    }
    w_dac(mmio, kDacXPanMode, pan);

    // Select PLL source and re-enable pixel clock
    pixclk = static_cast<uint8_t>((r_dac(mmio, kDacXPixClkCtrl) & ~0x07u) | 0x01u); // SRC_PLL, EN
    w_dac(mmio, kDacXPixClkCtrl, pixclk);
}

void mga_program_pixpllc(MgaDev* m, uint32_t clock_khz) {
    if (m->is_g450_dac) {
        mga_g450_program_pixpllc(m, clock_khz);
        return;
    }
    // G400/G450/G550 reference clock = 27.0 MHz; G200/Storm = 14.318 MHz (mgag200_g200.c).
    const uint32_t ref_clk = mga_is_g400(m) ? 27000u : 14318u;
    const uint32_t vco_min = 50000u;
    uint32_t testp = 0;
    while (testp < 8u && (clock_khz * (testp + 1u)) < vco_min) {
        testp = (testp << 1) | 1u;
    }
    const uint32_t p = testp + 1u;
    const uint32_t target_vco = clock_khz * p;
    uint32_t best_delta = 0xFFFFFFFFu;
    uint32_t best_m = 1u, best_n = 8u;
    for (uint32_t tm = 1u; tm <= 31u; ++tm) {
        for (uint32_t tn = 7u; tn <= 127u; ++tn) {
            const uint32_t fvco = (ref_clk * (tn + 1u)) / (tm + 1u);
            const uint32_t d = (fvco >= target_vco) ? (fvco - target_vco) : (target_vco - fvco);
            if (d < best_delta) {
                best_delta = d;
                best_m = tm + 1u;
                best_n = tn + 1u;
            }
        }
    }
    const uint32_t fvco = (ref_clk * best_n) / best_m;
    uint8_t s = 3u;
    if (fvco < 100000u) s = 0u;
    else if (fvco < 140000u) s = 1u;
    else if (fvco < 180000u) s = 2u;

    uint8_t misc = r8(m->mmio, kMgaMiscIn);
    misc = static_cast<uint8_t>((misc & ~0x0Cu) | 0x08u); // Select MGA Pixel PLL C
    w8(m->mmio, kMgaMiscOut, misc);

    w_dac(m->mmio, kDacXPixPllCM, static_cast<uint8_t>(best_m - 1u));
    w_dac(m->mmio, kDacXPixPllCN, static_cast<uint8_t>(best_n - 1u));
    w_dac(m->mmio, kDacXPixPllCP, static_cast<uint8_t>((s << 3) | (p - 1u)));
}

// What a text mode leaves behind in the VGA part and the DAC
void mga_graphics_mode(MgaDev* m) {
    const uintptr_t mmio = m->mmio;
    constexpr uint8_t kGfx[9] = {0, 0, 0, 0, 0, 0x40, 0x05, 0x0F, 0xFF};
    for (uint8_t i = 0; i < 9u; ++i) {
        w8(mmio, kMgaGfxIndex, i);
        w8(mmio, kMgaGfxData, kGfx[i]);
    }
    constexpr uint8_t kAttrMode[5] = {0x41, 0xFF, 0x0F, 0, 0};
    for (uint8_t i = 0; i < 21u; ++i) {
        (void)r8(mmio, kMgaInSts1);
        w8(mmio, kMgaAttr, i);
        w8(mmio, kMgaAttr, i < 16u ? i : kAttrMode[i - 16u]);
    }
    (void)r8(mmio, kMgaInSts1);
    w8(mmio, kMgaAttr, 0x20u);
    w_crtc(mmio, 0x08, 0u);
    for (uint8_t i = 0x0A; i < 0x10u; ++i) w_crtc(mmio, i, 0u);
    w_ecrt(mmio, 0x04, 0u);
    if (!mga_is_storm(m)) w_ecrt(mmio, 0x06, 0x24u); // the display fetches with priority before its FIFO is nearly empty
    if (!mga_is_storm(m)) w_dac(mmio, kDacXVrefCtrl, 0x03u);
    w_dac(mmio, kDacXGenCtrl, 0x20u); // no sync on green
    w_dac(mmio, kDacXZoomCtrl, 0u);
    w_dac(mmio, kDacXMiscCtrl, m->is_g450_dac ? 0x19u : 0x1Fu); // DAC and palette on, 8 bits; no feature connector
    if (mga_is_g400(m)) w_dac(mmio, kDacXPanelDelay, 0x04u);
    if (m->is_g450_dac) w_dac(mmio, kDacXSyncCtrl, 0xCCu);
    // 32 bpp colours pass the palette
    w8(mmio, kMgaPalMask, 0xFFu);
    w8(mmio, kMgaDacIdx, 0u);
    for (uint32_t i = 0; i < 768u; ++i) w8(mmio, kMgaPalData, static_cast<uint8_t>(i / 3u));
}

bool mga_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (vram_off >= m->base.vram_bytes) return false;
    const uintptr_t mmio = m->mmio;
    // Async double-buffered flip when vsync==false: kick pending DMA without stalling the CPU.
    if (vsync) {
        mga_wait_idle(self);
    } else if (m->dma_enabled) {
        mga_dma_kick(m);
    } else {
        mga_wait_idle_mmio(mmio);
    }
    // mgag200_set_startadd(): startadd = byte_offset / 8; CRTCEXT0 written last (hardware latches at VBLANK).
    const uint32_t startadd = vram_off / 8u;
    const uint8_t crtcc = static_cast<uint8_t>((startadd >> 8) & 0xFFu);
    const uint8_t crtcd = static_cast<uint8_t>(startadd & 0xFFu);
    uint8_t crtcext0 = r_ecrt(mmio, 0x00);
    crtcext0 &= 0xB0u;
    crtcext0 |= static_cast<uint8_t>(((startadd >> 14) & 0x40u) | ((startadd >> 16) & 0x0Fu));
    w_crtc(mmio, 0x0C, crtcc);
    w_crtc(mmio, 0x0D, crtcd);
    w_ecrt(mmio, 0x00, crtcext0);
    if (vsync && vram_off != m->scanout_vram_off) {
        mga_vsync_arm(m, false);
        m->flip_pending = true;
        if (!m->dma_enabled) mga_flip_wait(m); // drawing starts with the next register
    }
    if (m->crtc2_enabled && m->crtc2_clone && mga_is_g400(m)) {
        const uint32_t aligned = vram_off & ~63u;
        w32(mmio, kMgaC2StartAdd0, aligned);
        w32(mmio, kMgaC2StartAdd1, aligned);
        m->crtc2_vram_off = aligned;
    }
    m->scanout_vram_off = vram_off;
    return true;
}

// --- G400/G450/G550 DualHead Secondary CRTC (CRTC2) ---

void mga_crtc2_disable(MgaDev* m) {
    if (!mga_is_g400(m)) return;
    const uintptr_t mmio = m->mmio;
    w32(mmio, kMgaC2Ctl, 0u);
    if (m->is_g450_dac) {
        const uint8_t disp = static_cast<uint8_t>(r_dac(mmio, kDacXDispCtrl) & ~0x0Cu);
        w_dac(mmio, kDacXDispCtrl, disp);
        const uint8_t pwr = static_cast<uint8_t>(r_dac(mmio, kDacXPwrCtrl) & ~0x08u);
        w_dac(mmio, kDacXPwrCtrl, pwr);
    }
    m->crtc2_enabled = false;
    m->crtc2_clone = false;
    m->crtc2_width = m->crtc2_height = 0u;
    m->crtc2_vram_off = 0u;
}

bool mga_crtc2_set_scanout(MgaDev* m, uint32_t vram_off) {
    if (!mga_is_g400(m) || !m->crtc2_enabled || vram_off >= m->base.vram_bytes) return false;
    const uint32_t aligned = vram_off & ~63u;
    w32(m->mmio, kMgaC2StartAdd0, aligned);
    w32(m->mmio, kMgaC2StartAdd1, aligned);
    m->crtc2_vram_off = aligned;
    return true;
}

bool mga_crtc2_set_mode(MgaDev* m, uint32_t width, uint32_t height, uint32_t vram_off, bool clone) {
    if (!mga_is_g400(m)) return false;
    const VesaModeTiming* mode = find_vesa_mode(width, height);
    if (!mode || vram_off >= m->base.vram_bytes) return false;
    const uintptr_t mmio = m->mmio;
    const uint32_t aligned_off = vram_off & ~63u;
    const uint32_t stride = (width * 4u + 63u) & ~63u;

    // Hold CRTC2 clock disabled while programming timings.
    w32(mmio, kMgaC2Ctl, 0x00000002u); // C2PIXCLKDIS
    w32(mmio, kMgaC2HParam, ((mode->w - 8u) << 16) | (mode->h_total - 8u));
    w32(mmio, kMgaC2HSync,  ((mode->h_sync_end - 8u) << 16) | (mode->h_sync_start - 8u));
    w32(mmio, kMgaC2VParam, ((mode->h - 1u) << 16) | (mode->v_total - 1u));
    w32(mmio, kMgaC2VSync,  ((mode->v_sync_end - 1u) << 16) | (mode->v_sync_start - 1u));
    w32(mmio, kMgaC2Preload, 0u);
    w32(mmio, kMgaC2StartAdd0, aligned_off);
    w32(mmio, kMgaC2StartAdd1, aligned_off);
    w32(mmio, kMgaC2Offset, stride);
    uint32_t c2misc = 0u;
    if (!mode->hsync_pos) c2misc |= 1u;
    if (!mode->vsync_pos) c2misc |= 2u;
    w32(mmio, kMgaC2Misc, c2misc);
    w32(mmio, kMgaC2Datactl, 0u);

    // Enable CRTC2 in 32-bpp RGB mode (C2DEPTH=2 << 20), sharing CRTC1 pixel clock (C2PIXCLKSEL=0).
    constexpr uint32_t kC2En32 = 0x00200001u;
    w32(mmio, kMgaC2Ctl, kC2En32 | 0x00000002u);
    w32(mmio, kMgaC2Ctl, kC2En32);

    if (m->is_g450_dac) {
        // Route DAC2 to CRTC2 (bits 3:2 = 2) and power DAC2 on (XPWRCTRL bit 3).
        const uint8_t disp = static_cast<uint8_t>((r_dac(mmio, kDacXDispCtrl) & ~0x0Cu) | 0x08u);
        w_dac(mmio, kDacXDispCtrl, disp);
        const uint8_t pwr = static_cast<uint8_t>(r_dac(mmio, kDacXPwrCtrl) | 0x08u);
        w_dac(mmio, kDacXPwrCtrl, pwr);
    }
    m->crtc2_enabled = true;
    m->crtc2_clone = clone;
    m->crtc2_width = width;
    m->crtc2_height = height;
    m->crtc2_vram_off = aligned_off;
    return true;
}

bool mga_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (bpp != 32u) return false;
    // If already in the requested mode, just ensure scanout origin & 2D engine are synced.
    if (m->base.width == width && m->base.height == height && m->base.bpp == bpp) {
        mga_init_2d(m);
        return true;
    }
    const VesaModeTiming* mode = find_vesa_mode(width, height);
    if (!mode) return false;

    const uintptr_t mmio = m->mmio;
    mga_wait_idle(self);

    // Unlock CRTC 0..7
    w_seq(mmio, 0x01, 0x21u); // 8 pixels per character, screen off
    w_seq(mmio, 0x02, 0x0Fu);
    w_seq(mmio, 0x03, 0x00u);
    w_seq(mmio, 0x04, 0x0Eu);
    uint8_t crtc11 = r_crtc(mmio, 0x11);
    w_crtc(mmio, 0x11, static_cast<uint8_t>(crtc11 & ~0x80u));

    uint32_t hdispend = mode->w / 8u - 1u;
    uint32_t hsyncstr = mode->h_sync_start / 8u - 1u;
    uint32_t hsyncend = mode->h_sync_end / 8u - 1u;
    uint32_t htotal   = mode->h_total / 8u - 1u;
    if ((htotal & 0x07u) == 0x06u || (htotal & 0x07u) == 0x04u) ++htotal;
    uint32_t hblkstr  = hdispend;
    uint32_t hblkend  = htotal;

    uint32_t vdispend = mode->h - 1u;
    uint32_t vsyncstr = mode->v_sync_start - 1u;
    uint32_t vsyncend = mode->v_sync_end - 1u;
    uint32_t vtotal   = mode->v_total - 2u;
    uint32_t vblkstr  = vdispend;
    uint32_t vblkend  = vtotal + 1u;
    uint32_t linecomp = vdispend;

    w_crtc(mmio, 0x00, static_cast<uint8_t>(htotal - 4u));
    w_crtc(mmio, 0x01, static_cast<uint8_t>(hdispend));
    w_crtc(mmio, 0x02, static_cast<uint8_t>(hblkstr));
    w_crtc(mmio, 0x03, static_cast<uint8_t>((hblkend & 0x1Fu) | 0x80u));
    w_crtc(mmio, 0x04, static_cast<uint8_t>(hsyncstr));
    w_crtc(mmio, 0x05, static_cast<uint8_t>(((hblkend & 0x20u) << 2) | (hsyncend & 0x1Fu)));
    w_crtc(mmio, 0x06, static_cast<uint8_t>(vtotal & 0xFFu));
    w_crtc(mmio, 0x07, static_cast<uint8_t>(
        ((vtotal & 0x100u) >> 8) | ((vdispend & 0x100u) >> 7) |
        ((vsyncstr & 0x100u) >> 6) | ((vblkstr & 0x100u) >> 5) |
        ((linecomp & 0x100u) >> 4) | ((vtotal & 0x200u) >> 4) |
        ((vdispend & 0x200u) >> 3) | ((vsyncstr & 0x200u) >> 2)));
    w_crtc(mmio, 0x09, static_cast<uint8_t>(((vblkstr & 0x200u) >> 4) | ((linecomp & 0x200u) >> 3)));
    w_crtc(mmio, 0x10, static_cast<uint8_t>(vsyncstr & 0xFFu));
    w_crtc(mmio, 0x11, static_cast<uint8_t>((vsyncend & 0x0Fu) | 0x20u));
    w_crtc(mmio, 0x12, static_cast<uint8_t>(vdispend & 0xFFu));
    w_crtc(mmio, 0x14, 0x00u);
    w_crtc(mmio, 0x15, static_cast<uint8_t>(vblkstr & 0xFFu));
    w_crtc(mmio, 0x16, static_cast<uint8_t>(vblkend & 0xFFu));
    w_crtc(mmio, 0x17, 0xC3u);
    w_crtc(mmio, 0x18, static_cast<uint8_t>(linecomp & 0xFFu));

    const uint8_t crtcext1 = static_cast<uint8_t>(
        (((htotal - 4u) & 0x100u) >> 8) | ((hblkstr & 0x100u) >> 7) |
        ((hsyncstr & 0x100u) >> 6) | (hblkend & 0x40u));
    const uint8_t crtcext2 = static_cast<uint8_t>(
        ((vtotal & 0xC00u) >> 10) | ((vdispend & 0x400u) >> 8) |
        ((vblkstr & 0xC00u) >> 7) | ((vsyncstr & 0xC00u) >> 5) |
        ((linecomp & 0x400u) >> 3));
    w_ecrt(mmio, 0x01, crtcext1);
    w_ecrt(mmio, 0x02, crtcext2);
    w_ecrt(mmio, 0x05, 0x00u);

    // 32-bpp format: CRTCEXT3 MGAMODE (0x80) | scale=3 (32-bpp), DAC XMULCTRL=0x07 (32-bpp).
    uint8_t crtcext3 = r_ecrt(mmio, 0x03);
    crtcext3 = static_cast<uint8_t>((crtcext3 & ~0x07u) | 0x83u);
    w_ecrt(mmio, 0x03, crtcext3);
    w_dac(mmio, kDacXMulCtrl, 0x07u);
    mga_graphics_mode(m);

    // Pitch in 16-byte units (CRTC 0x13 + CRTCEXT0 bits 5..4).
    const uint32_t pitch = width * 4u;
    const uint32_t offset = pitch / 16u;
    w_crtc(mmio, 0x13, static_cast<uint8_t>(offset & 0xFFu));
    uint8_t crtcext0 = r_ecrt(mmio, 0x00);
    crtcext0 = static_cast<uint8_t>((crtcext0 & ~0x30u) | ((offset >> 4) & 0x30u));
    w_ecrt(mmio, 0x00, crtcext0);

    // Sync polarity + Pixel PLL C.
    uint8_t misc = static_cast<uint8_t>(r8(mmio, kMgaMiscIn) | 0x01u);
    if (!mode->hsync_pos) misc |= 0x40u; else misc &= ~0x40u;
    if (!mode->vsync_pos) misc |= 0x80u; else misc &= ~0x80u;
    w8(mmio, kMgaMiscOut, misc);
    mga_program_pixpllc(m, mode->dotclk_khz);

    m->base.width    = width;
    m->base.height   = height;
    m->base.bpp      = 32u;
    m->base.pitch    = pitch;
    m->base.fb_bytes = static_cast<size_t>(pitch) * height;
    m->cur_pitch_px  = width;
    mga_hw_set_scanout(self, 0u, false);
    mga_init_2d(m);
    if (self->hw_fill_rect) (void)self->hw_fill_rect(self, 0u, width, 0u, 0u, width, height, 0u);
    mga_wait_idle(self);
    w_seq(mmio, 0x00, 0x03u);
    w_seq(mmio, 0x01, 0x01u);
    return true;
}

// --- Hardware 2D Acceleration Engine ---

inline void mga_align_block(MgaDev* m) {
    while (m->dma_enabled && m->pend_cnt != 0u) {
        mga_emit(m, kMgaDmaPad, 0u);
    }
}

// What follows waits for the drawing before. DWGSYNC keeps its value, the number of the last submission: the card mixes
// the bits of different ones written right after each other.
void mga_draw_sync(MgaDev* m) {
    if (!m->dma_enabled || mga_is_storm(m)) return;
    mga_align_block(m);
    mga_emit(m, kMgaDmaPad, 0u);
    mga_emit(m, kMgaDmaPad, 0u);
    mga_emit(m, kMgaDwgSync, static_cast<uint32_t>(m->seq) << 2);
    mga_emit(m, kMgaDwgSync, static_cast<uint32_t>(m->seq) << 2);
}

// Draws only touch pixels x0 <= x < x1, y0 <= y < y1; dst_add: the origin in pixels where it is part of the addresses
void mga_set_clip(MgaDev* m, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1, uint32_t pitch_px, uint32_t dst_add) {
    const uint32_t cx = (x0 & 0xFFFu) | (((x1 - 1u) & 0xFFFu) << 16);
    const uint32_t yt = y0 * pitch_px + dst_add;
    const uint32_t yb = (y1 - 1u) * pitch_px + dst_add;
    if (cx == m->last_cxbndry && yt == m->last_ytop && yb == m->last_ybot) return;
    // Force reset of internal CLIPDIS latch on G400/G550 (mga_submit.c:119-124)
    if (mga_is_g400(m) && m->last_dwgctl != 0xFFFFFFFFu) {
        mga_align_block(m);
        mga_emit(m, kMgaDwgCtl,         m->last_dwgctl);
        mga_emit(m, kMgaLen | kMgaExec, 0x80000000u);
        mga_emit(m, kMgaDwgCtl,         m->last_dwgctl);
        mga_emit(m, kMgaLen | kMgaExec, 0x80000000u);
    }
    m->last_cxbndry = cx;
    m->last_ytop    = yt;
    m->last_ybot    = yb;
    mga_emit(m, kMgaCxBndry, cx);
    mga_emit(m, kMgaYTop,    yt);
    mga_emit(m, kMgaYBot,    yb);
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

// Destination in pixels where the chip has no DSTORG and SRCORG: YDSTORG, part of the clip and source addresses
uint32_t mga_storm_org(const MgaDev* m, uint32_t off, uint32_t cpp) { return mga_is_storm(m) ? off / cpp : 0u; }

// The plane mask and YDSTORG are only set between these two
void mga_begin(MgaDev* m, uint32_t planes, uint32_t org) {
    if (planes != ~0u) mga_emit(m, kMgaPlnWt, planes);
    if (org) mga_emit(m, kMgaYDstOrg, org);
}
void mga_end(MgaDev* m, uint32_t planes, uint32_t org) {
    if (planes != ~0u) mga_emit(m, kMgaPlnWt, ~0u);
    if (org) mga_emit(m, kMgaYDstOrg, 0u);
}

void mga_fill(MgaDev* m, uint32_t off, uint32_t pitch, uint32_t cpp, const pipe::Rect& r, uint32_t pixel, uint32_t planes) {
    if (!planes) return;
    mga_warp_suspend(m);
    const uint32_t org = mga_storm_org(m, off, cpp);
    mga_set_clip(m, 0, 0, r.x + r.w, r.y + r.h, pitch, org);
    mga_set_reg(m, m->last_maccess, kMgaMAccess, cpp == 2 ? 1u : 2u);
    mga_set_reg(m, m->last_pitch, kMgaPitch, pitch);
    mga_set_reg(m, m->last_dst_off, kMgaDstOrg, off);
    mga_set_reg(m, m->last_dwgctl, kMgaDwgCtl, kDwgTrap | kDwgSolid | kDwgArZero | kDwgSgnZero | kDwgShiftZero | kDwgReplace);
    mga_set_reg(m, m->last_fcol, kMgaFCol, pixel);
    mga_begin(m, planes, org);
    mga_emit(m, kMgaFxBndry, (r.x + r.w) << 16 | r.x);
    mga_emit(m, kMgaYDstLen | kMgaExec, r.y << 16 | r.h);
    mga_end(m, planes, org);
    if (!m->dma_enabled) mga_mb();
}

// Copy inside one format; back: from the last pixel to the first, for an overlap; flip: the last source row comes first.
// Offsets with kMgaOrgSystem are bus addresses.
void mga_copy(MgaDev* m, uint32_t dst, uint32_t dpitch, uint32_t dx, uint32_t dy, uint32_t src, uint32_t spitch, uint32_t sx, uint32_t sy,
              uint32_t w, uint32_t h, uint32_t cpp, bool flip = false) {
    const bool back = !flip && dst == src && (dy > sy || (dy == sy && dx > sx));
    const uint32_t org = mga_storm_org(m, dst, cpp);
    mga_warp_suspend(m);
    mga_set_clip(m, 0, 0, dx + w, dy + h, dpitch, org);
    mga_set_reg(m, m->last_maccess, kMgaMAccess, cpp == 2 ? 1u : 2u);
    mga_set_reg(m, m->last_pitch, kMgaPitch, dpitch);
    mga_set_reg(m, m->last_src_off, kMgaSrcOrg, src);
    mga_set_reg(m, m->last_dst_off, kMgaDstOrg, dst);
    mga_set_reg(m, m->last_dwgctl, kMgaDwgCtl, kDwgBitBlt | kDwgShiftZero | (back ? 0u : kDwgSgnZero) | kDwgBfCol | kDwgReplace);
    const uint32_t row = sy + (back || flip ? h - 1u : 0u), left = mga_storm_org(m, src, cpp) + row * spitch + sx, right = left + w - 1u;
    mga_begin(m, ~0u, org);
    if (back) mga_emit(m, kMgaSgn, 5u);
    mga_emit(m, kMgaAr5, back || flip ? 0u - spitch : spitch);
    mga_emit(m, kMgaAr0, back ? left : right);
    mga_emit(m, kMgaAr3, back ? right : left);
    mga_emit(m, kMgaFxBndry, (dx + w - 1u) << 16 | dx);
    mga_emit(m, kMgaYDstLen | kMgaExec, (dy + (back ? h - 1u : 0u)) << 16 | h);
    mga_end(m, ~0u, org);
    m->tex_stages = 0;
    m->tex_valid_mask = 0u;
    if (!m->dma_enabled) mga_mb();
}

// Hardware ILOAD 32-bit texture upload (avoids slow uncached PCI MMIO VRAM writes for large textures).
bool mga_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       const uint32_t* pixels) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!pixels || w == 0 || h == 0 || tex_w < 32u || (tex_w & 31u) != 0u || tex_w > 2048u || tex_h == 0u) return false;
    if ((tex_vram_off & 31u) != 0u || static_cast<uint64_t>(w) * h < 16u) return false;
    if (x > tex_w || w > tex_w - x || y > tex_h || h > tex_h - y) return false;
    if (static_cast<uint64_t>(tex_vram_off) + static_cast<uint64_t>(tex_h) * tex_w * 4u > m->base.vram_bytes) {
        return false;
    }

    mga_warp_suspend(m);
    mga_wait_idle(self);
    const uintptr_t mmio = m->mmio;
    if (m->dma_enabled) w32(mmio, kMgaOpMode, 0x00000004u);

    const uint32_t org = mga_storm_org(m, tex_vram_off, 4u);
    mga_fifo(mmio, 14);
    w32(mmio, kMgaCxBndry, ((tex_w - 1u) << 16) | 0u);
    w32(mmio, kMgaYTop, org);
    w32(mmio, kMgaYBot, (tex_h - 1u) * tex_w + org);
    w32(mmio, kMgaMAccess, 0x00000002u); // PW32
    w32(mmio, kMgaPitch, tex_w);
    w32(mmio, kMgaDstOrg, tex_vram_off);
    w32(mmio, kMgaYDstOrg, org);
    w32(mmio, kMgaPlnWt, 0xFFFFFFFFu);
    w32(mmio, kMgaDwgCtl, kDwgILoad | kDwgSgnZero | kDwgShiftZero |
                          kDwgBfCol | kDwgLinear | kDwgReplace);
    w32(mmio, kMgaFxBndry, ((x + w - 1u) << 16) | (x & 0xFFFFu));
    w32(mmio, kMgaAr0, w * h - 1u);
    w32(mmio, kMgaAr3, 0u);
    w32(mmio, kMgaYDstLen | kMgaExec, (y << 16) | (h & 0xFFFFu));

    const size_t total = static_cast<size_t>(w) * static_cast<size_t>(h);
    uint32_t avail = 0u;
    for (size_t i = 0; i < total; ++i) {
        if (avail == 0u) {
            for (uint32_t spin = 0; spin < 200000u; ++spin) {
                avail = r32(mmio, kMgaFifoStatus) & 0xFFu;
                if (avail > 0u) break;
            }
        }
        w32_fast(mmio, kMgaIload, pixels[i]);
        if (avail > 0u) --avail;
    }
    mga_wait_idle_mmio(mmio);
    w32(mmio, kMgaYDstOrg, 0u);
    if (m->dma_enabled) w32(mmio, kMgaOpMode, 0x00000000u);
    mga_invalidate_cache(m);
    return true;
}

// Hardware VRAM zeroing for new BOs >= 64 KiB (avoids slow uncached aperture CPU stores).
bool mga_hw_vram_clear(FbDev* self, uint64_t off, uint64_t bytes) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!bytes || (off & 31u) || (bytes & 3u) || off + bytes > m->base.vram_bytes) return false;
    uint64_t cur = off, rem = bytes;
    while (rem >= 4096u) {
        const uint64_t avail = rem / 4096u;
        const uint32_t rows = static_cast<uint32_t>(avail < 2048u ? avail : 2048u);
        mga_fill(m, static_cast<uint32_t>(cur), 1024u, 4u, {0, 0, 1024u, rows}, 0u, ~0u);
        cur += uint64_t{rows} * 4096u;
        rem -= uint64_t{rows} * 4096u;
    }
    if (rem) {
        const uint32_t px = static_cast<uint32_t>(rem / 4u);
        const uint32_t pitch = (px + 31u) & ~31u;
        if (cur + uint64_t{pitch} * 4u <= m->base.vram_bytes) {
            mga_fill(m, static_cast<uint32_t>(cur), pitch, 4u, {0, 0, px, 1u}, 0u, ~0u);
        } else {
            mga_wait_idle(self);
            auto* z = reinterpret_cast<volatile uint32_t*>(reinterpret_cast<volatile uint8_t*>(m->base.pixels) + cur);
            for (uint32_t i = 0; i < px; ++i) z[i] = 0u;
        }
    }
    if (m->dma_enabled) mga_dma_kick(m);
    return true;
}

bool mga_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (w == 0 || h == 0) return true;
    if (pitch_px == 0 || pitch_px > 4096u || x > pitch_px || w > pitch_px - x || y > 4095u || h > 4095u - y) {
        return false;
    }
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(y + h) * pitch_px * 4u > m->base.vram_bytes) {
        return false;
    }
    mga_fill(m, dst_vram_off, pitch_px, 4u, {x, y, w, h}, rgb & 0x00FFFFFFu, ~0u);
    if (m->dma_enabled) mga_dma_kick(m);
    return true;
}

bool mga_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (w == 0 || h == 0) return true;
    if (pitch_px == 0 || pitch_px > 4096u ||
        dx > pitch_px || w > pitch_px - dx || sx > pitch_px || w > pitch_px - sx ||
        dy > 4095u || h > 4095u - dy || sy > 4095u || h > 4095u - sy) {
        return false;
    }
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(dy + h) * pitch_px * 4u > m->base.vram_bytes ||
        static_cast<uint64_t>(src_vram_off) + static_cast<uint64_t>(sy + h) * pitch_px * 4u > m->base.vram_bytes) {
        return false;
    }
    mga_copy(m, dst_vram_off, pitch_px, dx, dy, src_vram_off, pitch_px, sx, sy, w, h, 4u);
    if (m->dma_enabled) mga_dma_kick(m);
    return true;
}

bool mga_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                          uint32_t fg_rgb, uint32_t bg_rgb,
                          const uint8_t* bits, size_t bits_len) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!bits || w == 0 || h == 0 || (w & 7u) != 0u || pitch_px == 0 || pitch_px > 4096u) return false;
    if (x > m->base.width || w > m->base.width - x || y > m->base.height || h > m->base.height - y) return false;
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(y + h) * pitch_px * 4u > m->base.vram_bytes) {
        return false;
    }
    const size_t row_bytes = w / 8u;
    const size_t need_bytes = row_bytes * h;
    if (bits_len < need_bytes) return false;

    // Bus-master DMA path: expand 1bpp into cached DMA staging and copy via bus-master BITBLT (no idle drain or MMIO ILOAD).
    if (m->dma_enabled && !mga_is_storm(m) && !(dst_vram_off & 31u) && (pitch_px & 31u) == 0u &&
        x + w < 4096u && y + h < 4096u) {
        const uint32_t spitch = (w + 31u) & ~31u, sbytes = spitch * 4u;
        if (sbytes + kMgaSysAlign + kMgaVtxAlign <= m->vtx_bytes) {
            const uint32_t half_rows = m->vtx_bytes > 2u * (kMgaSysAlign + kMgaVtxAlign)
                ? (m->vtx_bytes / 2u - kMgaSysAlign - kMgaVtxAlign) / sbytes : 0u;
            const uint32_t most = fm::max(half_rows ? half_rows : (m->vtx_bytes / 4u / sbytes), 1u);
            const uint32_t fg = fg_rgb & 0x00FFFFFFu, bg = bg_rgb & 0x00FFFFFFu;
            for (uint32_t done = 0; done < h;) {
                const uint32_t n = fm::min(h - done, most), bytes = n * sbytes;
                if (!mga_dma_room(m, 512u, bytes + kMgaSysAlign)) return false;
                m->vtx_tail = (m->vtx_tail + kMgaSysAlign - 1u) & ~(kMgaSysAlign - 1u);
                const uint32_t off = m->vtx_off + m->vtx_tail, sys = (m->dma_pa + off) | kMgaOrgSystem;
                auto* stage = reinterpret_cast<uint32_t*>(m->dma_va + off);
                m->vtx_tail += bytes;
                for (uint32_t r = 0; r < n; ++r) {
                    const uint8_t* src_row = bits + size_t{done + r} * row_bytes;
                    uint32_t* dst_row = stage + size_t{r} * spitch;
                    for (size_t b = 0; b < row_bytes; ++b) {
                        const uint8_t byte = src_row[b];
                        uint32_t* p = dst_row + b * 8u;
                        p[0] = (byte & 0x80u) ? fg : bg;
                        p[1] = (byte & 0x40u) ? fg : bg;
                        p[2] = (byte & 0x20u) ? fg : bg;
                        p[3] = (byte & 0x10u) ? fg : bg;
                        p[4] = (byte & 0x08u) ? fg : bg;
                        p[5] = (byte & 0x04u) ? fg : bg;
                        p[6] = (byte & 0x02u) ? fg : bg;
                        p[7] = (byte & 0x01u) ? fg : bg;
                    }
                }
                mga_copy(m, dst_vram_off, pitch_px, x, y + done, sys, spitch, 0, 0, w, n, 4u);
                if (m->vtx_tail - m->vtx_start >= kMgaVtxChunk && mga_dma_poll(m)) mga_dma_kick(m);
                done += n;
            }
            return true;
        }
    }

    // Fallback: drain any in-flight primary DMA before switching OPMODE to ILOAD.
    const uint32_t org = mga_storm_org(m, dst_vram_off, 4u);
    mga_warp_suspend(m);
    mga_set_clip(m, 0, 0, x + w, y + h, pitch_px, org);
    mga_wait_idle(self);
    const uintptr_t mmio = m->mmio;
    if (m->dma_enabled) w32(mmio, kMgaOpMode, 0x00000004u);

    const size_t full_words = need_bytes / 4u;
    const size_t rem_bytes = need_bytes & 3u;

    // Hardware 1-bpp monochrome expansion via ILOAD (32x less PCI bus traffic than 32-bpp writes).
    mga_fifo(mmio, 11);
    w32(mmio, kMgaMAccess, 0x00000002u);
    w32(mmio, kMgaPitch, pitch_px);
    w32(mmio, kMgaDstOrg, dst_vram_off);
    w32(mmio, kMgaYDstOrg, org);
    w32(mmio, kMgaDwgCtl, kDwgILoad | kDwgSgnZero | kDwgShiftZero |
                          kDwgBMonoWf | kDwgLinear | kDwgReplace);
    w32(mmio, kMgaFCol, fg_rgb & 0x00FFFFFFu);
    w32(mmio, kMgaBCol, bg_rgb & 0x00FFFFFFu);
    w32(mmio, kMgaFxBndry, ((x + w - 1u) << 16) | (x & 0xFFFFu));
    w32(mmio, kMgaAr0, h * w - 1u);
    w32(mmio, kMgaAr3, 0u);
    w32(mmio, kMgaYDstLen | kMgaExec, (y << 16) | (h & 0xFFFFu));

    uint32_t avail = 0;
    auto push_iload = [&](uint32_t word) {
        if (avail == 0) {
            for (uint32_t spin = 0; spin < 200000u; ++spin) {
                avail = r32(mmio, kMgaFifoStatus) & 0xFFu;
                if (avail > 0) break;
            }
        }
        w32_fast(mmio, kMgaIload, word);
        if (avail > 0) --avail;
    };
    for (size_t i = 0; i < full_words; ++i) {
        push_iload(abi::rd_le32(bits + i * 4u));
    }
    if (rem_bytes > 0) {
        uint8_t tail[4]{};
        for (size_t k = 0; k < rem_bytes; ++k) tail[k] = bits[full_words * 4u + k];
        push_iload(abi::rd_le32(tail));
    }
    mga_mb();
    mga_wait_idle_mmio(mmio);
    w32(mmio, kMgaYDstOrg, 0u);
    if (m->dma_enabled) w32(mmio, kMgaOpMode, 0x00000000u);
    mga_invalidate_cache(m);
    return true;
}

// --- Triangles of the trapezoid engine (MGA 4.5.5, Mesa myst_tris.c) ---

struct MgaEdge {
    int32_t  x, dy;
    uint32_t err, nadx;
    bool     neg;
};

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

void mga_emit_warp_pipe(MgaDev* m, uint32_t pipe) {
    if (m->warp_active_pipe == pipe) return;
    const uint32_t ucode_pa = mga_warp_pipe_pa_for(m, pipe);
    if (mga_is_g200(m)) {
        // G200 WARP pipe switch requires idle engine (mga_submit.c:285-305, 382-397)
        mga_dma_kick(m);
        mga_dma_wait(m);
        mga_wait_idle_mmio(m->mmio);
        mga_align_block(m);
        mga_emit(m, kMgaWiAddr, 0u);          // MGA_WMODE_SUSPEND
        mga_emit(m, kMgaWVtxSz, 0x00000007u); // 8 dwords/vertex
        mga_emit(m, kMgaWFlag,  0u);
        mga_emit(m, kMgaWr24,   0u);

        mga_emit(m, kMgaWr25,   0x00000100u);
        mga_emit(m, kMgaWr34,   0u);
        mga_emit(m, kMgaWr42,   0x0000FFFFu);
        mga_emit(m, kMgaWr60,   0x0000FFFFu);

        mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
        mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
        mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
        mga_emit(m, kMgaWiAddr, ucode_pa | 3u); // MGA_WMODE_START
        m->warp_active_pipe = pipe;
        m->tex_stages    = 0u;
        return;
    }

    const bool is_t2 = (pipe == kMgaWarpPipeT2 || pipe == kMgaWarpPipeT2F || pipe == kMgaWarpPipeT2SF);
    mga_draw_sync(m); // also for copies to a texture
    mga_align_block(m);
    // Exact G400/G450/G550 WARP pipe-switch DMA_BLOCK sequence (mga_submit.c:312-376)
    mga_emit(m, kMgaWiAddr2, 0u); // MGA_WMODE_SUSPEND
    mga_emit(m, kMgaDmaPad,  0u);
    mga_emit(m, kMgaDmaPad,  0u);
    mga_emit(m, kMgaDmaPad,  0u);

    if (is_t2) {
        mga_emit(m, kMgaWVtxSz,     0x00001E09u);
        mga_emit(m, kMgaDmaPad,     0u);
        mga_emit(m, kMgaDmaPad,     0u);
        mga_emit(m, kMgaDmaPad,     0u);

        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0x1E000000u);
    } else {
        const bool prev_t2 = (m->warp_active_pipe == kMgaWarpPipeT2 ||
                              m->warp_active_pipe == kMgaWarpPipeT2F ||
                              m->warp_active_pipe == kMgaWarpPipeT2SF ||
                              m->warp_active_pipe == 0xFFu);
        if (prev_t2) {
            mga_emit(m, kMgaYDst,    0u);
            mga_emit(m, kMgaFxLeft,  0u);
            mga_emit(m, kMgaFxRight, 1u);
            mga_emit(m, kMgaDwgCtl,  kMgaDwgCtlFlush);

            mga_emit(m, kMgaLen | kMgaExec, 1u);
            mga_emit(m, kMgaDwgSync,        static_cast<uint32_t>(m->seq) << 2);
            mga_emit(m, kMgaTexCtl2,        0x00008000u); // MGA_G400_TC2_MAGIC
            mga_emit(m, kMgaLen | kMgaExec, 0u);

            mga_emit(m, kMgaTexCtl2,        0x00008080u); // MGA_DUALTEX | MGA_G400_TC2_MAGIC
            mga_emit(m, kMgaLen | kMgaExec, 0u);
            mga_emit(m, kMgaTexCtl2,        0x00008000u); // MGA_G400_TC2_MAGIC
            mga_emit(m, kMgaDmaPad,         0u);
            m->last_dwgctl = 0xFFFFFFFFu;
        }
        mga_emit(m, kMgaWVtxSz,     0x00001807u);
        mga_emit(m, kMgaDmaPad,     0u);
        mga_emit(m, kMgaDmaPad,     0u);
        mga_emit(m, kMgaDmaPad,     0u);

        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0u);
        mga_emit(m, kMgaWAcceptSeq, 0x18000000u);
    }
    mga_emit(m, kMgaWFlag,  0u);
    mga_emit(m, kMgaWFlag1, 0u);
    mga_emit(m, kMgaWr56,   0x46480000u); // MGA_G400_WR56_MAGIC (12800.0f)
    mga_emit(m, kMgaDmaPad, 0u);

    mga_emit(m, kMgaWr49,   0u);
    mga_emit(m, kMgaWr57,   0u);
    mga_emit(m, kMgaWr53,   0u);
    mga_emit(m, kMgaWr61,   0u);

    mga_emit(m, kMgaWr54,   0x00000040u); // MGA_G400_WR_MAGIC
    mga_emit(m, kMgaWr62,   0x00000040u);
    mga_emit(m, kMgaWr52,   0x00000040u);
    mga_emit(m, kMgaWr60,   0x00000040u);

    // Hardware bug padding before WIADDR2 start (mga_submit.c:371-376):
    // WIADDR2 MUST land in slot 3 of a DMA_BLOCK preceded by 3x DMAPAD in slots 0..2.
    mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
    mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
    mga_emit(m, kMgaDmaPad, 0xFFFFFFFFu);
    mga_emit(m, kMgaWiAddr2, ucode_pa | 3u); // MGA_WMODE_START
    m->warp_active_pipe = pipe;
    m->tex_stages    = 0u;
    m->tex_valid_mask = 0u;
}

// Places the microcode of the pipes in use into the DMA memory, at multiples of 256 bytes. The file has Linux ihex_binrec
// records of be32 address, be16 length and data, padded to 4 bytes, one per pipe.
bool mga_install_warp(MgaDev* m, const uint8_t* fw, size_t len) {
    constexpr uint32_t kPipes[6] = {kMgaWarpPipeT1, kMgaWarpPipeT2, kMgaWarpPipeT1F, kMgaWarpPipeT2F, kMgaWarpPipeT1SF, kMgaWarpPipeT2SF};
    const uint32_t count = mga_is_g200(m) ? 8u : 16u;
    auto* dst = reinterpret_cast<uint8_t*>(m->dma_va + m->warp_ucode_off);
    uint32_t used = 0;
    size_t off = 0;
    for (uint32_t i = 0; i < count && off + 6u <= len; ++i) {
        const uint32_t n = static_cast<uint32_t>(fw[off + 4]) << 8 | fw[off + 5];
        if (n == 0u || off + 6u + n > len) break;
        for (uint32_t k = 0; k < 6u; ++k) {
            if (kPipes[k] != i || used + n > m->vtx_off - m->warp_ucode_off) continue;
            for (uint32_t b = 0; b < n; ++b) dst[used + b] = fw[off + 6u + b];
            m->warp_pipe_pa[k] = m->dma_pa + m->warp_ucode_off + used;
            used = (used + n + 255u) & ~255u;
        }
        off = (off + 6u + n + 3u) & ~size_t(3u);
    }
    return m->warp_pipe_pa[0] && (mga_is_g200(m) || m->warp_pipe_pa[1]);
}

bool mga_load_warp_fw(abi::IoRing& ring, MgaDev* m) {
    const bool g200 = mga_is_g200(m);
    const char* const kPaths[2] = {
        g200 ? "/nfs/firmware/matrox/g200_warp.fw" : "/nfs/firmware/matrox/g400_warp.fw",
        g200 ? "/lib/firmware/matrox/g200_warp.fw" : "/lib/firmware/matrox/g400_warp.fw",
    };
    int32_t fd = -1;
    for (const char* p : kPaths) {
        int32_t r = abi::kErrAgain;
        for (uint32_t tries = 0; tries < 256u && r == abi::kErrAgain; ++tries) {
            r = usr::p9_open(ring, p, abi::kOpenRead);
            if (r == abi::kErrAgain) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 138));
            }
        }
        if (r >= 0) { fd = r; break; }
    }
    if (fd < 0) { m->base.hw_warp_info = 2u; return false; }

    const int32_t shmid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096u, 0, 132));
    if (shmid <= 0) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 133));
        m->base.hw_warp_info = 3u;
        return false;
    }
    const uintptr_t shm_va = usr::shm_map(ring, static_cast<uint32_t>(shmid), 4096u);
    if (shm_va == 0) {
        usr::shm_unmap(ring, static_cast<uint32_t>(shmid));
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 133));
        m->base.hw_warp_info = 4u;
        return false;
    }
    static uint8_t fw_buf[20480];
    size_t fw_len = 0;
    const auto* sbuf = reinterpret_cast<const uint8_t*>(shm_va);
    while (fw_len < sizeof(fw_buf)) {
        size_t ch = sizeof(fw_buf) - fw_len;
        if (ch > 1024u) ch = 1024u;
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, static_cast<uint32_t>(ch), 0, 135);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = static_cast<uint32_t>(shmid);
        rd.offset = 0;
        rd.aux[1] = fw_len;
        int32_t rr = abi::kErrAgain;
        for (uint32_t tries = 0; tries < 256u && rr == abi::kErrAgain; ++tries) {
            rr = usr::ring_call(ring, rd);
            if (rr == abi::kErrAgain) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 139));
            }
        }
        if (rr <= 0) break;
        const size_t got = (static_cast<size_t>(rr) < ch) ? static_cast<size_t>(rr) : ch;
        for (size_t i = 0; i < got; ++i) fw_buf[fw_len + i] = sbuf[i];
        fw_len += got;
        if (got < ch) break;
    }
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 136));
    usr::shm_unmap(ring, static_cast<uint32_t>(shmid));

    if (!mga_install_warp(m, fw_buf, fw_len)) { m->base.hw_warp_info = 500000u + static_cast<uint32_t>(fw_len); return false; }
    mga_mb();
    if (!mga_warp_hw_init(m)) return false;
    m->warp_enabled = true;
    return true;
}

bool mga_warp_hw_init(MgaDev* m) {
    // Initialize WARP engine (mga_warp.c:127-160); also called after mga_engine_reset().
    const uintptr_t mmio = m->mmio;
    const bool g200 = mga_is_g200(m);
    mga_wait_idle_mmio(mmio);
    if (g200) {
        w32(mmio, kMgaWiAddr,  0u);          // MGA_WMODE_SUSPEND
        w32(mmio, kMgaWGetMsb, 0x00001606u);
        w32(mmio, kMgaWVtxSz,  7u);
    } else {
        w32(mmio, kMgaWiAddr2,    0u);       // MGA_WMODE_SUSPEND
        w32(mmio, kMgaWGetMsb,    0x00000E00u);
        w32(mmio, kMgaWVtxSz,     0x00001807u);
        w32(mmio, kMgaWAcceptSeq, 0x18000000u);
    }
    w32(mmio, kMgaWMisc, 0x0000000Bu); // WUCODECACHE (1<<0) | WMASTER (1<<1) | WCACHEFLUSH (1<<3)
    const uint32_t wmisc = r32(mmio, kMgaWMisc);
    if (wmisc != 0x00000003u) { m->base.hw_warp_info = 600000u + (wmisc & 0xFFFFu); return false; }
    m->warp_active_pipe = 0xFFu;
    m->tex_valid_mask = 0u;
    m->tex_trans_set = false;
    m->vtx_open = false;
    m->vtx_open_bytes = 0u;
    return true;
}

// --- PipeLevel::kFixed: triangles of the shared T&L layer, clears, textures and blits of the pipe commands ---

// Pixel (0, 0) of a surface and its pitch in pixels
bool mga_surface(const pipe::Surface& s, uint32_t& off, uint32_t& pitch) {
    const uint32_t cpp = pipe::fmt_info(s.fmt).bytes;
    if (s.pitch) {
        off = static_cast<uint32_t>(s.mem.vram), pitch = s.pitch / cpp;
    } else {
        pipe::Texture t;
        t.target = s.target, t.fmt = s.fmt, t.width = s.tex_width, t.height = s.tex_height, t.levels = s.levels;
        off = static_cast<uint32_t>(s.mem.vram) + s.layer * face_size(t) + level_offset(t, s.level), pitch = level_pitch(t, s.level);
    }
    return pitch && !(pitch & 31u) && pitch < 4096u && s.height < 4096u;
}

// Part of a w x h target inside the scissor, false: none
bool mga_clip_rect(const pipe::State& st, uint32_t w, uint32_t h, pipe::Rect& r) {
    r = {0, 0, w, h};
    if (!st.scissor_en) return w && h;
    const pipe::Rect& s = st.scissor;
    if (s.x >= w || s.y >= h || !s.w || !s.h) return false;
    r = {s.x, s.y, s.w < w - s.x ? s.w : w - s.x, s.h < h - s.y ? s.h : h - s.y};
    return true;
}

bool mga_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    const bool all = c.mask & abi::kPipeClearNoMasks;
    uint32_t off, pitch;
    pipe::Rect r;
    if (const pipe::Surface& s = st.color[0]; (c.mask & abi::kPipeClearColor) && st.ncolor && s.valid()) {
        if (!mga_surface(s, off, pitch)) return pipe_decline(*self, "clear: colour pitch", s.width);
        const uint32_t cpp = pipe::fmt_info(s.fmt).bytes, v = pack_constant(c.color);
        uint32_t px = v;
        if (cpp == 2) {
            auto field = [&c](uint32_t i, uint32_t max) { return static_cast<uint32_t>(fm::iround(fm::clamp(c.color[i], 0.0f, 1.0f) * static_cast<float>(max))); };
            px = field(0, 31) << 11 | field(1, 63) << 5 | field(2, 31), px |= px << 16;
        }
        if (mga_clip_rect(st, s.width, s.height, r)) mga_fill(m, off, pitch, cpp, r, px, plane_mask(s.fmt, all ? 15u : st.blend[0].color_mask));
    }
    if (const pipe::Surface& s = st.zs; (c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil)) && s.valid()) {
        if (!mga_surface(s, off, pitch)) return pipe_decline(*self, "clear: depth pitch", s.width);
        const bool z = (c.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write), z16 = s.fmt == PipeFmt::kZ16Unorm;
        const double d = static_cast<double>(fm::clamp(c.depth, 0.0f, 1.0f));
        const uint32_t sten = !z16 && (c.mask & abi::kPipeClearStencil) ? (all ? 255u : st.ds.front.writemask) : 0u;
        uint32_t px = static_cast<uint32_t>(static_cast<int32_t>(d * (z16 ? 65535.0 : 16777215.0) + 0.5));
        px = z16 ? px | px << 16 : px << 8 | uint32_t{c.stencil};
        if (mga_clip_rect(st, s.width, s.height, r)) mga_fill(m, off, pitch, z16 ? 2 : 4, r, px, (z ? z16 ? ~0u : 0xffffff00u : 0u) | sten);
    }
    return true;
}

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

// False: nothing to draw, or with `failed` set nothing the hardware can do
bool mga_prepare_uncached(MgaDev* m, const pipe::State& st, const tnl::Batch& b, bool warp, MgaDraw& d, bool& failed) {
    const FbDev* dev = &m->base;
    const bool g400 = mga_is_g400(m);
    const pipe::Surface &color = st.color[0], &zs = st.zs;
    const bool has_color = st.ncolor && color.valid();
    uint32_t zpitch = 0;
    failed = true;
    if (has_color && !mga_surface(color, d.dst, d.pitch)) return pipe_decline(*dev, "draw: colour pitch", color.width);
    if (zs.valid() && !mga_surface(zs, d.z, zpitch)) return pipe_decline(*dev, "draw: depth pitch", zs.width);
    if (has_color && zs.valid() && zpitch != d.pitch) return pipe_decline(*dev, "draw: depth pitch differs from colour", zpitch);
    if (!has_color && !zs.valid()) return pipe_decline(*dev, "draw: no target");
    failed = false;
    if (!has_color) d.dst = d.z, d.pitch = zpitch, d.planes = 0; // depth only
    uint32_t w = has_color ? color.width : zs.width, h = has_color ? color.height : zs.height;
    if (has_color && zs.valid()) w = w < zs.width ? w : zs.width, h = h < zs.height ? h : zs.height;
    if (!mga_clip_rect(st, w, h, d.clip)) return false;

    const bool z24 = zs.fmt == PipeFmt::kZ24UnormS8Uint, stencil = st.ds.stencil && z24;
    const uint32_t stipple = b.fill && (st.rs.flags & abi::kPipeRsPolyStipple) ? stipple_index(dev, st, h) : 0u;
    if (!dwgctl(dev, st, stencil, stipple, d.dwgctl)) return false;
    if (stencil) stencil_regs(dev, st, d.stencil, d.stencilctl);
    if (has_color) d.planes = plane_mask(color.fmt, st.blend[0].color_mask);
    d.use_z = zs.valid(), d.zscale = z24 ? 16777215.0f / 16777216.0f : 65535.0f / 65536.0f;
    d.maccess = (pipe::fmt_info(has_color ? color.fmt : zs.fmt).bytes == 2 ? 1u : 2u) | (z24 ? kMgaMaZWidth24 : 0u);

    uint32_t units = tnl::tex_units(st);
    for (uint32_t n = units; n; n &= n - 1) {
        const auto u = static_cast<uint32_t>(__builtin_ctz(n));
        const pipe::Texture& t = st.tex[1][u].tex;
        if (sampled_fmt(t.fmt) && t.driver_layout && !(t.width & (t.width - 1u)) && !(t.height & (t.height - 1u))) continue;
        note(dev, "texture of this size or format"), units &= ~(1u << u);
    }
    d.c = g400 ? combine_g400(dev, st, units, warp) : combine_g200(dev, st, units);
    d.sum = pipe::color_sum(*st.ff) && warp && d.c.stages;
    if (d.sum) d.c.ctl2 |= kTc2Specular;
    else if (pipe::color_sum(*st.ff) && d.c.stages) note(dev, "colour sum without WARP microcode");
    for (uint32_t i = 0; i < d.c.stages; ++i) {
        const pipe::TexBinding& tb = st.tex[1][d.c.unit[i]];
        d.tex[i] = texture_regs(dev, tb, d.c, g400, warp);
        if (d.c.stages == 2) d.tex[i].ctl2 |= kTc2Dual | (i ? kTc2Map1 : 0u);
        if (tb.tex.target == abi::PipeTexTarget::kCube) {
            d.cube_mask |= static_cast<uint8_t>(1u << i);
            d.cube_face_bytes[i] = face_size(tb.tex);
            d.repeat[i][0] = d.repeat[i][1] = false;
        } else {
            for (uint32_t k = 0; k < 2; ++k) d.repeat[i][k] = tb.samp.wrap[k] == abi::PipeWrap::kRepeat || tb.samp.wrap[k] == abi::PipeWrap::kMirroredRepeat;
        }
    }
    d.alphactrl = alphactrl(dev, st, d.c.alpha_sel);
    d.dwgctl |= d.c.stages ? kDwgTexTrap : kDwgTrap;
    if (st.ff->fog != abi::PipeFog::kOff) {
        if (warp) d.fog = true, d.maccess |= kMgaMaFogEn, d.fog_color = pack_constant(st.ff->fog_color) & 0xffffffu;
        else note(dev, "fog without WARP microcode");
    }
    return true;
}

MgaDraw g_prep_draw;

bool mga_prepare(MgaDev* m, const pipe::State& st, const tnl::Batch& b, bool warp, MgaDraw& d, bool& failed) {
    if (&st == m->prep_st && st.gen_render && st.gen_render == m->prep_gen && b.fill == m->prep_fill && warp == m->prep_warp) {
        d = g_prep_draw;
        failed = m->prep_failed;
        return m->prep_ok;
    }
    const bool ok = mga_prepare_uncached(m, st, b, warp, d, failed);
    m->prep_st = &st, m->prep_gen = st.gen_render, m->prep_fill = b.fill, m->prep_warp = warp, m->prep_ok = ok, m->prep_failed = failed;
    if (ok) g_prep_draw = d;
    return ok;
}

// Registers both ways of drawing share, except DWGCTL
void mga_draw_state(MgaDev* m, const MgaDraw& d) {
    if (mga_is_g400(m) && d.c.stages) {
        mga_set_reg(m, m->last_tdual0, kMgaTDualStage0, d.c.td[0]);
        mga_set_reg(m, m->last_tdual1, kMgaTDualStage1, d.c.td[1]);
        if (d.c.bump) {
            mga_set_reg(m, m->last_bump_mat[0], kMgaBumpMat00, d.c.bump_mat[0]);
            mga_set_reg(m, m->last_bump_mat[1], kMgaBumpMat01, d.c.bump_mat[1]);
            mga_set_reg(m, m->last_bump_mat[2], kMgaBumpMat10, d.c.bump_mat[2]);
            mga_set_reg(m, m->last_bump_mat[3], kMgaBumpMat11, d.c.bump_mat[3]);
            mga_set_reg(m, m->last_bump_scale, kMgaBumpScale, d.c.bump_scale);
            mga_set_reg(m, m->last_bump_offset, kMgaBumpOffset, d.c.bump_offset);
        }
    }
    if (d.fog) mga_set_reg(m, m->last_fogcol, kMgaFogCol, d.fog_color);
    if (d.use_z) mga_set_reg(m, m->last_z_off, kMgaZOrg, d.z);
    mga_set_reg(m, m->last_maccess, kMgaMAccess, d.maccess);
    if (mga_is_g400(m)) {
        mga_set_reg(m, m->last_stencil, kMgaStencil, d.stencil);
        mga_set_reg(m, m->last_stencilctl, kMgaStencilCtl, d.stencilctl);
    }
    mga_set_reg(m, m->last_pitch, kMgaPitch, d.pitch);
    mga_set_reg(m, m->last_src_off, kMgaSrcOrg, d.dst);
    mga_set_reg(m, m->last_dst_off, kMgaDstOrg, d.dst);
    mga_set_reg(m, m->last_fcol, kMgaFCol, d.c.fcol);
    mga_set_reg(m, m->last_alphactrl, kMgaAlphaCtrl, d.alphactrl);
}

void mga_tex_regs(MgaDev* m, uint32_t stage, const TexRegs& t, const TexRegs* prev, bool warp, uint32_t& cur_ctl2) {
    if (!prev || cur_ctl2 != t.ctl2) {
        mga_emit(m, kMgaTexCtl2, t.ctl2);
        cur_ctl2 = t.ctl2;
    }
    if (!prev || prev->ctl != t.ctl) mga_emit(m, kMgaTexCtl, t.ctl);
    if (!prev || prev->filter != t.filter) mga_emit(m, kMgaTexFilter, t.filter);
    if (!prev || prev->border != t.border) mga_emit(m, kMgaTexBorder, t.border);
    constexpr uintptr_t kOrg[5] = {kMgaTexOrg, kMgaTexOrg1, kMgaTexOrg2, kMgaTexOrg3, kMgaTexOrg4};
    if (!prev || prev->org[0] != t.org[0]) mga_emit(m, kOrg[0], t.org[0]);
    const bool has_mips = (t.filter & 0x0Fu) != 0u || (prev && (prev->filter & 0x0Fu) != 0u);
    if (has_mips) {
        for (uint32_t i = 1; i < 5; ++i)
            if (!prev || prev->org[i] != t.org[i]) mga_emit(m, kOrg[i], t.org[i]);
    }
    const bool wh_changed = !prev || prev->width != t.width || prev->height != t.height;
    if (!prev || prev->width != t.width) mga_emit(m, kMgaTexWidth, t.width);
    if (!prev || prev->height != t.height) mga_emit(m, kMgaTexHeight, t.height);
    if (wh_changed && warp && mga_is_g200(m)) {
        mga_emit(m, kMgaWr24, t.width);
        mga_emit(m, kMgaWr34, t.height);
    } else if (wh_changed && warp) {
        if (!stage && !prev) mga_emit(m, kMgaWr52, 0x40u), mga_emit(m, kMgaWr60, 0x40u);
        if (!prev || prev->width != t.width) mga_emit(m, stage ? kMgaWr52 : kMgaWr54, t.width);
        if (!prev || prev->height != t.height) mga_emit(m, stage ? kMgaWr60 : kMgaWr62, t.height);
    }
    if (!m->tex_trans_set) {
        mga_emit(m, kMgaTexTrans, 0xffffu);
        mga_emit(m, kMgaTexTransHi, 0xffffu);
        m->tex_trans_set = true;
    }
}

void mga_textures(MgaDev* m, const MgaDraw& d, bool warp) {
    if (!d.c.stages) return;
    if (m->tex_stages != d.c.stages || m->tex_warp != warp) {
        m->tex_valid_mask = 0u;
    }
    if (m->tex_valid_mask == ((1u << d.c.stages) - 1u) && m->tex_set[0] == d.tex[0] &&
        (d.c.stages == 1 || m->tex_set[1] == d.tex[1]))
        return;
    uint32_t cur_ctl2 = (m->tex_valid_mask & 1u) ? m->tex_set[0].ctl2 : 0xFFFFFFFFu;
    for (uint32_t i = 0; i < d.c.stages; ++i) {
        const bool valid = (m->tex_valid_mask & (1u << i)) != 0u;
        if (valid && m->tex_set[i] == d.tex[i]) continue;
        mga_tex_regs(m, i, d.tex[i], valid ? &m->tex_set[i] : nullptr, warp, cur_ctl2);
        m->tex_set[i] = d.tex[i];
        m->tex_valid_mask |= static_cast<uint8_t>(1u << i);
    }
    if (cur_ctl2 != d.tex[0].ctl2) mga_emit(m, kMgaTexCtl2, d.tex[0].ctl2);
    m->tex_stages = d.c.stages, m->tex_warp = warp;
}

uint32_t mga_twice(uint32_t argb) {
    uint32_t r = argb & 0xff000000u;
    for (uint32_t k = 0; k < 24; k += 8) {
        const uint32_t c = (argb >> k & 255u) * 2u;
        r |= (c < 255u ? c : 255u) << k;
    }
    return r;
}

// Coordinates of the stages for one triangle: s and t over q, and q. Repeated ones move close to 0, where the hardware
// has its precision.
struct MgaCoords {
    float u[2][3][2], q[3];
    uint8_t face[2] = {0u, 0u};
};
void mga_coords(const FbDev* dev, const MgaDraw& d, const tnl::Batch& b, uint32_t first, MgaCoords& o) {
    for (uint32_t i = 0; i < d.c.stages; ++i) {
        if (d.cube_mask & (1u << i)) {
            float sx = 0.0f, sy = 0.0f, sz = 0.0f;
            float dirs[3][3];
            for (uint32_t k = 0; k < 3; ++k) {
                const float* t = b.tex(first + k, d.c.unit[i]);
                if (!i) o.q[k] = 1.0f;
                dirs[k][0] = t[0], dirs[k][1] = t[1], dirs[k][2] = t[2];
                sx += t[0], sy += t[1], sz += t[2];
            }
            float du = 0.0f, dv = 0.0f;
            const uint32_t face = cube_project(sx, sy, sz, du, dv);
            o.face[i] = static_cast<uint8_t>(face);
            for (uint32_t k = 0; k < 3; ++k) {
                const float x = dirs[k][0], y = dirs[k][1], z = dirs[k][2];
                float ma = 1.0f, sc = 0.0f, tc = 0.0f;
                switch (face) {
                    case 0u: ma = x;  sc = -z; tc = -y; break;
                    case 1u: ma = -x; sc =  z; tc = -y; break;
                    case 2u: ma = y;  sc =  x; tc =  z; break;
                    case 3u: ma = -y; sc =  x; tc = -z; break;
                    case 4u: ma = z;  sc =  x; tc = -y; break;
                    default: ma = -z; sc = -x; tc = -y; break;
                }
                const float inv = 0.5f / (ma > 1e-6f ? ma : 1e-6f);
                o.u[i][k][0] = fm::clamp(sc * inv + 0.5f, 0.0f, 1.0f);
                o.u[i][k][1] = fm::clamp(tc * inv + 0.5f, 0.0f, 1.0f);
            }
            continue;
        }
        for (uint32_t k = 0; k < 3; ++k) {
            const float* t = b.tex(first + k, d.c.unit[i]);
            if (t[3] == 1.0f) {
                if (!i) o.q[k] = 1.0f;
                else if (fm::fabs(1.0f - o.q[k]) > 1e-4f * o.q[k]) note(dev, "projective texture on one of two units");
                o.u[i][k][0] = t[0], o.u[i][k][1] = t[1];
            } else {
                const float q = t[3] > 1e-6f ? t[3] : 1e-6f;
                if (!i) o.q[k] = q;
                else if (fm::fabs(q - o.q[k]) > 1e-4f * q) note(dev, "projective texture on one of two units");
                o.u[i][k][0] = t[0] / q, o.u[i][k][1] = t[1] / q;
            }
        }
        for (uint32_t c = 0; c < 2; ++c) {
            if (!d.repeat[i][c]) continue;
            const float lo = fm::min(fm::min(o.u[i][0][c], o.u[i][1][c]), o.u[i][2][c]);
            if (!(fm::fabs(lo) < 1e6f) || (lo >= 0.0f && lo < 1.0f)) continue;
            const float by = fm::floor(lo);
            for (uint32_t k = 0; k < 3; ++k) o.u[i][k][c] -= by;
        }
    }
}

bool mga_draw_warp(MgaDev* m, const MgaDraw& d, const tnl::Batch& b) {
    const bool two = d.c.stages == 2;
    const uint32_t words = two ? 10u : 8u, tri_bytes = words * 12u, pipe = two ? kMgaWarpPipeT2SF : kMgaWarpPipeT1SF;
    const uint32_t most = kMgaVtxChunk / tri_bytes;
    for (uint32_t done = 0, tris = b.verts / 3u; done < tris;) {
        uint32_t n = tris - done < most ? tris - done : most;
        // Before the vertices, as the G200 sends all and waits here. The switch flushes the units with a pixel at the origin.
        if (m->warp_active_pipe != pipe) {
            mga_set_clip(m, 1, 1, 2, 2, d.pitch, 0);
            mga_emit_warp_pipe(m, pipe);
        }
        // for all registers, too: the buffers must not start again in between
        if (!mga_dma_room(m, 1024u, n * tri_bytes)) return false;
        const uint32_t off = m->vtx_off + m->vtx_tail;
        auto* out = reinterpret_cast<uint32_t*>(m->dma_va + off);
        uint8_t cur_face[2] = {0u, 0u};
        uint32_t emitted = 0u;
        for (uint32_t t = 0; t < n; ++t) {
            MgaCoords tc;
            if (d.c.stages) mga_coords(&m->base, d, b, (done + t) * 3u, tc);
            if (d.cube_mask) {
                if (t == 0u) {
                    cur_face[0] = tc.face[0], cur_face[1] = tc.face[1];
                } else if (((d.cube_mask & 1u) && tc.face[0] != cur_face[0]) ||
                           ((d.cube_mask & 2u) && tc.face[1] != cur_face[1])) {
                    break; // split batch when cube face changes
                }
            }
            for (uint32_t k = 0; k < 3; ++k, out += words) {
                const tnl::Vertex& v = b.vertex((done + t) * 3u + k);
                const uint32_t argb = d.sum ? v.argb : tnl::color_with_spec(v);
                // the WARP samples at integer coordinates, rows 1/8 pixel lower
                out[0] = abi::cpu_to_le32(fm::bits(v.x - 0.5f));
                out[1] = abi::cpu_to_le32(fm::bits(v.y - 0.375f));
                out[2] = abi::cpu_to_le32(fm::bits(v.z * d.zscale));
                out[3] = abi::cpu_to_le32(fm::bits(d.c.stages ? v.rhw * tc.q[k] : v.rhw));
                out[4] = abi::cpu_to_le32(d.c.double_color ? mga_twice(argb) : argb);
                out[5] = abi::cpu_to_le32((d.fog ? v.spec & 0xff000000u : 0xff000000u) | (d.sum ? v.spec & 0xffffffu : 0u));
                if (d.c.stages) {
                    out[6] = abi::cpu_to_le32(fm::bits(tc.u[0][k][0]));
                    out[7] = abi::cpu_to_le32(fm::bits(tc.u[0][k][1]));
                    if (two) {
                        out[8] = abi::cpu_to_le32(fm::bits(tc.u[1][k][0]));
                        out[9] = abi::cpu_to_le32(fm::bits(tc.u[1][k][1]));
                    }
                } else {
                    out[6] = 0u;
                    out[7] = 0u;
                }
            }
            ++emitted;
        }
        const uint32_t bytes = emitted * tri_bytes;
        m->vtx_tail += (bytes + kMgaVtxAlign - 1u) & ~(kMgaVtxAlign - 1u);
        mga_set_clip(m, d.clip.x, d.clip.y, d.clip.x + d.clip.w, d.clip.y + d.clip.h, d.pitch, 0);
        if (d.cube_mask) {
            MgaDraw df = d;
            for (uint32_t i = 0; i < df.c.stages; ++i) {
                if (!(df.cube_mask & (1u << i))) continue;
                const uint32_t foff = cur_face[i] * df.cube_face_bytes[i];
                df.tex[i].org[0] += foff;
                if (!mga_is_g400(m))
                    for (uint32_t l = 1; l < 5; ++l) df.tex[i].org[l] += foff;
            }
            mga_textures(m, df, true);
        } else {
            mga_textures(m, d, true);
        }
        mga_draw_state(m, d);
        mga_set_reg(m, m->last_dwgctl, kMgaDwgCtl, d.dwgctl);
        mga_begin(m, d.planes, 0);
        const uint32_t pa = m->dma_pa + off;
        mga_align_block(m);
        mga_emit(m, kMgaDmaPad, 0u);
        mga_emit(m, kMgaDmaPad, 0u);
        mga_emit(m, kMgaSecAddress, pa | 3u); // MGA_DMA_VERTEX
        mga_emit(m, kMgaSecEnd, pa + bytes);
        mga_end(m, d.planes, 0);
        done += emitted;
        if (m->vtx_tail - m->vtx_start >= kMgaVtxChunk && mga_dma_poll(m)) mga_dma_kick(m); // the card starts while the CPU goes on
    }
    return true;
}

// One triangle through the trapezoid registers, for cards without WARP microcode: edges at whole pixels
void mga_trapezoids(MgaDev* m, const MgaDraw& d, const tnl::Batch& b, uint32_t first) {
    MgaCoords tc;
    mga_coords(&m->base, d, b, first, tc);
    float qmax = 0.0f, q[3];
    for (uint32_t k = 0; k < 3; ++k) q[k] = b.vertex(first + k).rhw * (d.c.stages ? tc.q[k] : 1.0f), qmax = fm::max(qmax, q[k]);
    enum { kZ, kR, kG, kB, kA, kS, kT, kQ, kAttrs };
    struct Corner {
        int32_t x, y;
        double a[kAttrs];
    } c[3];
    for (uint32_t k = 0; k < 3; ++k) {
        const tnl::Vertex& v = b.vertex(first + k);
        uint32_t argb = tnl::color_with_spec(v);
        if (d.c.double_color) argb = mga_twice(argb);
        c[k].x = -fm::ifloor(0.5f - v.x), c[k].y = -fm::ifloor(0.5f - v.y); // first pixel with its centre inside
        // Z in 15 bits above 16 of fraction, colours above 15, coordinates above 24
        c[k].a[kZ] = static_cast<double>(v.z) * 32767.5 * 65536.0;
        for (uint32_t i = 0; i < 4; ++i) c[k].a[kR + i] = static_cast<double>(argb >> (i == 3 ? 24u : 16u - 8u * i) & 255u) * 32768.0;
        const float qn = qmax > 0.0f ? q[k] / qmax : 1.0f;
        for (uint32_t i = 0; i < 2; ++i) c[k].a[kS + i] = d.c.stages ? static_cast<double>(tc.u[0][k][i] * qn) * 16777216.0 : 0.0;
        c[k].a[kQ] = static_cast<double>(qn) * 16777216.0;
    }
    auto order = [&c](uint32_t i, uint32_t j) {
        if (c[i].y <= c[j].y) return;
        const Corner t = c[i];
        c[i] = c[j], c[j] = t;
    };
    order(0, 1), order(1, 2), order(0, 1);
    const int32_t dx1 = c[1].x - c[0].x, dy1 = c[1].y - c[0].y, dx2 = c[2].x - c[0].x, dy2 = c[2].y - c[0].y;
    const int32_t cross = dx1 * dy2 - dx2 * dy1; // corners are within -2049 and 4097 pixels (tnl::kPointReach)
    if (!cross) return;
    const uint32_t from = cross < 0 && !dy1 ? 1 : 0; // the corner the left edge starts at
    const double area = 1.0 / static_cast<double>(cross);
    auto setup = [&](uint32_t i, uintptr_t start, uintptr_t inc_x, uintptr_t inc_y, double max) {
        const double a1 = c[1].a[i] - c[0].a[i], a2 = c[2].a[i] - c[0].a[i], v = c[from].a[i];
        mga_emit(m, start, i >= kS ? clamp_zslope(v) : clamp_z15(v < max ? v : max));
        mga_emit(m, inc_x, clamp_zslope((a1 * dy2 - a2 * dy1) * area));
        mga_emit(m, inc_y, clamp_zslope((dx1 * a2 - dx2 * a1) * area));
    };
    constexpr double kColorMax = 255.0 * 32768.0 + 32767.0;
    if (d.use_z) setup(kZ, kMgaDr0, kMgaDr2, kMgaDr3, 2147483647.0);
    setup(kR, kMgaDr4, kMgaDr6, kMgaDr7, kColorMax);
    setup(kG, kMgaDr8, kMgaDr10, kMgaDr11, kColorMax);
    setup(kB, kMgaDr12, kMgaDr14, kMgaDr15, kColorMax);
    setup(kA, kMgaAlphaStart, kMgaAlphaXInc, kMgaAlphaYInc, kColorMax);
    if (d.c.stages) {
        setup(kS, kMgaTmr6, kMgaTmr0, kMgaTmr1, 0.0);
        setup(kT, kMgaTmr7, kMgaTmr2, kMgaTmr3, 0.0);
        setup(kQ, kMgaTmr8, kMgaTmr4, kMgaTmr5, 0.0);
    }
    const MgaEdge e02 = make_edge(c[0].x, c[0].y, c[2].x, c[2].y), e01 = make_edge(c[0].x, c[0].y, c[1].x, c[1].y),
                  e12 = make_edge(c[1].x, c[1].y, c[2].x, c[2].y);
    mga_emit(m, kMgaYDst, static_cast<uint32_t>(c[0].y));
    if (cross > 0) {
        emit_left_edge(m, e02);
        if (dy1) emit_right_edge(m, e01), emit_trap_run(m, e02, e01, dy1);
        if (c[2].y > c[1].y) emit_right_edge(m, e12), emit_trap_run(m, e02, e12, c[2].y - c[1].y);
    } else {
        emit_right_edge(m, e02);
        if (dy1) emit_left_edge(m, e01), emit_trap_run(m, e01, e02, dy1);
        if (c[2].y > c[1].y) emit_left_edge(m, e12), emit_trap_run(m, e12, e02, c[2].y - c[1].y);
    }
}

const MgaDraw* g_direct_draw = nullptr;

inline uint32_t mga_select_warp_pipe(const MgaDev* m, const MgaDraw& d) {
    if (!d.sum && !d.fog) {
        const uint32_t p = d.c.stages == 2 ? kMgaWarpPipeT2 : kMgaWarpPipeT1;
        if (mga_warp_pipe_pa_for(m, p)) return p;
    }
    return d.c.stages == 2 ? kMgaWarpPipeT2SF : kMgaWarpPipeT1SF;
}

void mga_vtx_close(MgaDev* m, bool may_kick) {
    if (!m->vtx_open) return;
    m->vtx_open = false;
    if (m->vtx_open_bytes > 0u) {
        m->vtx_tail += (m->vtx_open_bytes + kMgaVtxAlign - 1u) & ~(kMgaVtxAlign - 1u);
        const uint32_t pa = m->dma_pa + m->vtx_open_off;
        mga_align_block(m);
        mga_emit(m, kMgaDmaPad, 0u);
        mga_emit(m, kMgaDmaPad, 0u);
        mga_emit(m, kMgaSecAddress, pa | 3u); // MGA_DMA_VERTEX
        mga_emit(m, kMgaSecEnd, pa + m->vtx_open_bytes);
        m->vtx_open_bytes = 0u;
    }
    mga_end(m, m->vtx_open_planes, 0);
    if (may_kick && m->vtx_tail - m->vtx_start >= kMgaVtxChunk && mga_dma_poll(m)) mga_dma_kick(m);
}

bool mga_vtx_open_chunk(MgaDev* m, const MgaDraw& d, const pipe::State* st, bool fill, uint32_t pipe, uint32_t words, tnl::DirectSink& sink) {
    const uint32_t tri_bytes = words * 12u;
    const uint32_t most = kMgaVtxChunk / tri_bytes;
    if (!mga_dma_room(m, 1024u, most * tri_bytes)) return pipe_decline(m->base, "draw: engine reset");
    if (m->warp_active_pipe != pipe) {
        mga_set_clip(m, 1, 1, 2, 2, d.pitch, 0);
        mga_emit_warp_pipe(m, pipe);
    }
    mga_set_clip(m, d.clip.x, d.clip.y, d.clip.x + d.clip.w, d.clip.y + d.clip.h, d.pitch, 0);
    mga_textures(m, d, true);
    mga_draw_state(m, d);
    mga_set_reg(m, m->last_dwgctl, kMgaDwgCtl, d.dwgctl);
    mga_begin(m, d.planes, 0);
    m->vtx_open = true;
    m->vtx_open_off = m->vtx_off + m->vtx_tail;
    m->vtx_open_bytes = 0u;
    m->vtx_open_cap = most * tri_bytes;
    m->vtx_open_words = words;
    m->vtx_open_planes = d.planes;
    m->vtx_open_pipe = pipe;
    m->vtx_open_gen = st ? st->gen_render : 0u;
    m->vtx_open_st = st;
    m->vtx_open_fill = fill;
    sink.dst = reinterpret_cast<uint32_t*>(m->dma_va + m->vtx_open_off);
    sink.tri_left = most;
    return true;
}

bool mga_draw_flush_chunk(FbDev* self, tnl::DirectSink& sink, bool more) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (sink.tri_emitted > 0u) {
        m->vtx_open_bytes += sink.tri_emitted * sink.words * 12u;
        sink.tri_emitted = 0u;
    }
    if (more) {
        const MgaDraw& d = *g_direct_draw;
        const pipe::State* st = m->vtx_open_st;
        const bool fill = m->vtx_open_fill;
        const uint32_t pipe = m->vtx_open_pipe;
        mga_vtx_close(m, true);
        return mga_vtx_open_chunk(m, d, st, fill, pipe, sink.words, sink);
    }
    if (m->vtx_open && m->vtx_open_bytes >= m->vtx_open_cap) mga_vtx_close(m, true);
    return true;
}

bool mga_draw_begin(FbDev* self, const pipe::State& st, bool fill, tnl::DirectSink& sink, bool& nothing, bool& failed) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    nothing = false, failed = false;
    const bool warp = m->warp_enabled && m->dma_enabled && m->warp_pipe_pa[4] && (mga_is_g200(m) || m->warp_pipe_pa[5]);
    if (!warp) return false;
    if (&st != m->prep_st || !st.gen_render || st.gen_render != m->prep_gen || fill != m->prep_fill || !m->prep_warp) {
        tnl::Batch dummy{};
        dummy.fill = fill;
        g_prep_draw = MgaDraw{};
        const bool ok = mga_prepare_uncached(m, st, dummy, true, g_prep_draw, failed);
        m->prep_st = &st, m->prep_gen = st.gen_render, m->prep_fill = fill, m->prep_warp = true, m->prep_ok = ok, m->prep_failed = failed;
        if (!ok) {
            nothing = !failed;
            return false;
        }
    } else if (!m->prep_ok) {
        failed = m->prep_failed;
        nothing = !failed;
        return false;
    }
    g_direct_draw = &g_prep_draw;
    const MgaDraw& d = g_prep_draw;
    if (d.cube_mask) return false; // cube maps use per-triangle face selection in mga_draw_warp
    const uint32_t words = d.c.stages == 2 ? 10u : 8u;
    const uint32_t pipe = mga_select_warp_pipe(m, d);
    sink = tnl::DirectSink{};
    sink.words = words;
    sink.stages = d.c.stages;
    sink.unit[0] = d.c.unit[0], sink.unit[1] = d.c.unit[1];
    for (uint32_t i = 0; i < 2u; ++i)
        for (uint32_t c = 0; c < 2u; ++c) sink.repeat[i][c] = d.repeat[i][c];
    sink.sum = d.sum, sink.fog = d.fog, sink.double_color = d.c.double_color;
    sink.zscale = d.zscale;
    sink.x_bias = -0.5f, sink.y_bias = -0.375f;
    sink.flush = mga_draw_flush_chunk;
    if (m->vtx_open && m->vtx_open_st == &st && st.gen_render && m->vtx_open_gen == st.gen_render &&
        m->vtx_open_fill == fill && m->vtx_open_pipe == pipe && m->vtx_open_words == words) {
        const uint32_t tri_bytes = words * 12u;
        const uint32_t rem = (m->vtx_open_cap - m->vtx_open_bytes) / tri_bytes;
        if (rem > 0u) {
            sink.dst = reinterpret_cast<uint32_t*>(m->dma_va + m->vtx_open_off + m->vtx_open_bytes);
            sink.tri_left = rem;
            return true;
        }
    }
    if (m->vtx_open) mga_vtx_close(m, true);
    if (!mga_vtx_open_chunk(m, d, &st, fill, pipe, words, sink)) {
        failed = true;
        return false;
    }
    return true;
}

bool mga_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (m->vtx_open) mga_vtx_close(m, true);
    const bool warp = m->warp_enabled && m->dma_enabled && m->warp_pipe_pa[4] && (mga_is_g200(m) || m->warp_pipe_pa[5]);
    MgaDraw d;
    bool failed;
    if (!mga_prepare(m, st, b, warp, d, failed)) return !failed;
    if (warp) return mga_draw_warp(m, d, b) || pipe_decline(*self, "draw: engine reset");
    const uint32_t org = mga_storm_org(m, d.dst, d.maccess & 2u ? 4u : 2u);
    mga_warp_suspend(m);
    mga_set_clip(m, d.clip.x, d.clip.y, d.clip.x + d.clip.w, d.clip.y + d.clip.h, d.pitch, org);
    mga_textures(m, d, false);
    mga_draw_state(m, d);
    mga_set_reg(m, m->last_dwgctl, kMgaDwgCtl, d.dwgctl);
    mga_begin(m, d.planes, org);
    for (uint32_t i = 0; i + 3 <= b.verts; i += 3) mga_trapezoids(m, d, b, i);
    mga_end(m, d.planes, org);
    m->last_alpha_start = 0xffffffffu, m->alpha_inc_zeroed = false;
    if (!m->dma_enabled) mga_mb();
    return true;
}

// Two texture units, stencil and 24 bits of depth: the trapezoid path has neither
bool mga_dual(const MgaDev* m) { return mga_is_g400(m) && m->warp_pipe_pa[5]; }

bool mga_depth_fmt(const MgaDev* m, PipeFmt f) {
    return f == PipeFmt::kZ16Unorm || (f == PipeFmt::kZ24UnormS8Uint && mga_dual(m));
}

uint64_t mga_pipe_tex_size(FbDev* self, const pipe::Texture& t) {
    const auto* m = reinterpret_cast<const MgaDev*>(self);
    const bool cube = t.target == abi::PipeTexTarget::kCube && mga_is_g400(m);
    const bool flat = t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::k1D || t.target == abi::PipeTexTarget::kRect;
    if (!(flat || cube) || t.samples > 1 || t.width > 2048 || t.height > 2048 || !(sampled_fmt(t.fmt) || mga_depth_fmt(m, t.fmt))) return 0;
    if (flat && t.depth != 1) return 0;
    if (cube && (t.depth != 6 || t.width != t.height)) return 0;
    const bool pow2 = !(t.width & (t.width - 1u)) && !(t.height & (t.height - 1u));
    if (cube) return pow2 ? uint64_t{level_offset(t, t.levels)} * 6u : 0;
    return pow2 || t.levels == 1 ? level_offset(t, t.levels) : 0; // other sizes are render targets only
}

// The card has the stencil value in the low byte of a word, kZ24UnormS8Uint in the high one
uint64_t mga_pipe_zs_size(FbDev*, PipeFmt f, uint32_t, uint32_t h, uint32_t pitch) {
    return f == PipeFmt::kZ24UnormS8Uint ? uint64_t{pitch} * h : 0;
}

// Rows of a level through the aperture, in memory order
bool mga_tex_rows(MgaDev* m, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data, bool write) {
    const uint32_t cpp = pipe::fmt_info(t.fmt).bytes, pitch = level_pitch(t, level) * cpp, row = w * cpp;
    const uint64_t at = t.mem.vram + uint64_t{layer} * face_size(t) + level_offset(t, level);
    if (at + uint64_t{y + h - 1u} * pitch + x * cpp + row > m->base.vram_bytes) return false;
    auto* base = reinterpret_cast<volatile uint8_t*>(m->base.pixels) + at + size_t{y} * pitch + x * cpp;
    for (uint32_t r = 0; r < h; ++r, base += pitch, data += row) {
        if (t.fmt == PipeFmt::kZ24UnormS8Uint) {
            auto* p = reinterpret_cast<volatile uint32_t*>(base);
            for (uint32_t i = 0; i < w; ++i) {
                if (write) {
                    const uint32_t v = abi::rd_le32(data + i * 4u);
                    p[i] = v << 8 | v >> 24;
                } else {
                    const uint32_t v = p[i];
                    abi::wr_le32(data + i * 4u, v >> 8 | v << 24);
                }
            }
            continue;
        }
        uint32_t i = 0;
        auto unit = [&](auto v) {
            auto* p = reinterpret_cast<volatile decltype(v)*>(base + i);
            if (write) {
                __builtin_memcpy(&v, data + i, sizeof(v));
                *p = v;
            } else {
                v = *p;
                __builtin_memcpy(data + i, &v, sizeof(v));
            }
            i += sizeof(v);
        };
        if ((reinterpret_cast<uintptr_t>(base) & 2u) && row) unit(uint16_t{});
        while (i + 4u <= row) unit(uint32_t{});
        if (i < row) unit(uint16_t{});
    }
    return true;
}

// Moves w x h pixels of the image at `at` by the card as bus master, through the vertex buffer: writes become part of
// the list, reads wait for it. zs: depth above stencil there, below it in data. false: not started
bool mga_image_dma(MgaDev* m, uint32_t at, uint32_t pitch, uint32_t cpp, bool zs, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data,
                   bool write) {
    if (m->vtx_open) mga_vtx_close(m, true);
    const uint32_t row = w * cpp;
    if (!m->dma_enabled || mga_is_storm(m) || (cpp != 2u && cpp != 4u) || (at & (kMgaSysAlign - 1u)) || !pitch || (pitch & 31u) || x + w >= 4096u || y + h >= 4096u)
        return false;
    if (at + uint64_t{y + h} * pitch * cpp > m->base.vram_bytes) return false;
    const uint32_t spitch = (w + 31u) & ~31u, sbytes = spitch * cpp;
    if (sbytes + kMgaSysAlign + kMgaVtxAlign > m->vtx_bytes) return false;
    const uint32_t half_rows = m->vtx_bytes > 2u * (kMgaSysAlign + kMgaVtxAlign)
        ? (m->vtx_bytes / 2u - kMgaSysAlign - kMgaVtxAlign) / sbytes : 0u;
    const uint32_t most = fm::max(half_rows ? half_rows : (m->vtx_bytes / 4u / sbytes), 1u);
    auto copy_rows = [&](uint8_t* dst, const uint8_t* src, uint32_t n) {
        if (!zs && sbytes == row) {
            simd::memcpy_fast(dst, src, size_t{n} * row);
            return;
        }
        for (uint32_t r = 0; r < n; ++r) {
            uint8_t* d = dst + size_t{r} * (write ? sbytes : row);
            const uint8_t* s = src + size_t{r} * (write ? row : sbytes);
            if (!zs) {
                simd::memcpy_fast(d, s, row);
            } else {
                for (uint32_t i = 0; i < w; ++i) {
                    const uint32_t v = abi::rd_le32(s + i * 4u);
                    abi::wr_le32(d + i * 4u, write ? v << 8 | v >> 24 : v >> 8 | v << 24);
                }
            }
        }
    };
    // Double-buffered reads: overlap GPU DMA of chunk k+1 with CPU copy of chunk k.
    if (!write && half_rows > 0u && h > half_rows) {
        if (!mga_dma_wait(m)) return false;
        m->vtx_tail = m->vtx_start = 0u;
        const uint32_t half_off[2] = {
            (m->vtx_off + kMgaSysAlign - 1u) & ~(kMgaSysAlign - 1u),
            ((m->vtx_off + m->vtx_bytes / 2u) + kMgaSysAlign - 1u) & ~(kMgaSysAlign - 1u),
        };
        uint32_t cur = 0u, done = 0u;
        uint32_t cur_n = fm::min(h, half_rows);
        mga_copy(m, (m->dma_pa + half_off[0]) | kMgaOrgSystem, spitch, 0, 0, at, pitch, x, y, w, cur_n, cpp);
        mga_dma_kick(m);
        while (done < h) {
            if (!mga_dma_wait(m)) return false;
            mga_mb();
            const uint32_t next_done = done + cur_n;
            const uint32_t next_buf = cur ^ 1u;
            const uint32_t next_n = next_done < h ? fm::min(h - next_done, half_rows) : 0u;
            if (next_n) {
                mga_copy(m, (m->dma_pa + half_off[next_buf]) | kMgaOrgSystem, spitch, 0, 0, at, pitch, x, y + next_done, w, next_n, cpp);
                mga_dma_kick(m);
            }
            copy_rows(data + size_t{done} * row, reinterpret_cast<const uint8_t*>(m->dma_va + half_off[cur]), cur_n);
            done = next_done;
            cur = next_buf;
            cur_n = next_n;
        }
        return true;
    }
    for (uint32_t done = 0; done < h;) {
        const uint32_t n = fm::min(h - done, most), bytes = n * sbytes;
        if (!mga_dma_room(m, 512u, bytes + kMgaSysAlign)) return false;
        m->vtx_tail = (m->vtx_tail + kMgaSysAlign - 1u) & ~(kMgaSysAlign - 1u);
        const uint32_t off = m->vtx_off + m->vtx_tail, sys = (m->dma_pa + off) | kMgaOrgSystem;
        auto* stage = reinterpret_cast<uint8_t*>(m->dma_va + off);
        m->vtx_tail += bytes;
        if (write) {
            copy_rows(stage, data + size_t{done} * row, n);
            mga_copy(m, at, pitch, x, y + done, sys, spitch, 0, 0, w, n, cpp);
            if (m->vtx_tail - m->vtx_start >= kMgaVtxChunk && mga_dma_poll(m)) mga_dma_kick(m);
        } else {
            mga_copy(m, sys, spitch, 0, 0, at, pitch, x, y + done, w, n, cpp);
            mga_dma_kick(m);
            if (!mga_dma_wait(m)) return false;
            mga_mb();
            copy_rows(data + size_t{done} * row, stage, n);
        }
        done += n;
    }
    return true;
}

bool mga_tex_dma(MgaDev* m, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data, bool write) {
    return mga_image_dma(m, static_cast<uint32_t>(t.mem.vram) + layer * face_size(t) + level_offset(t, level), level_pitch(t, level), pipe::fmt_info(t.fmt).bytes,
                         t.fmt == PipeFmt::kZ24UnormS8Uint, x, y, w, h, data, write);
}

bool mga_hw_read_rect(FbDev* self, uint64_t vram_off, uint32_t level_off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                      uint32_t* dst) {
    const uint64_t at = vram_off + level_off;
    if (uint64_t{w} * h <= kMgaReadCpu / 4u || (pitch & 3u) || at >= self->vram_bytes) return false;
    return mga_image_dma(reinterpret_cast<MgaDev*>(self), static_cast<uint32_t>(at), pitch / 4u, 4u, false, x, y, w, h,
                         reinterpret_cast<uint8_t*>(dst), false);
}

bool mga_pipe_tex_write_shm(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                            uint32_t shm_id, uint64_t shm_off) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    const uint32_t cpp = pipe::fmt_info(t.fmt).bytes;
    const uint32_t row = w * cpp;
    if (!m->dma_enabled || mga_is_storm(m) || !m->ring || !shm_id || (cpp != 2u && cpp != 4u) ||
        t.fmt == PipeFmt::kZ24UnormS8Uint || (w & 31u) || (shm_off & (kMgaSysAlign - 1u)) ||
        row == 0u || row > 4096u || (4096u % row) != 0u || uint64_t{row} * h < 4096u)
        return false;
    const uint32_t at = static_cast<uint32_t>(t.mem.vram) + level_offset(t, level) + layer * face_size(t);
    const uint32_t pitch = level_pitch(t, level);
    if ((at & (kMgaSysAlign - 1u)) || !pitch || (pitch & 31u) || x + w >= 4096u || y + h >= 4096u) return false;
    if (uint64_t{at} + uint64_t{y + h} * pitch * cpp > m->base.vram_bytes) return false;
    if (m->vtx_open) mga_vtx_close(m, true);

    const uint32_t rows_per_page = 4096u / row;
    uint32_t done = 0u;
    uint64_t cur_off = shm_off;
    uint64_t pas[abi::kDmaAllocMaxPages]{};
    while (done < h) {
        const uint64_t page_base = cur_off & ~4095ULL;
        const uint32_t first_off = static_cast<uint32_t>(cur_off & 4095ULL);
        const uint32_t rem_rows = h - done;
        const uint64_t rem_bytes = uint64_t{rem_rows} * row;
        uint32_t npages = static_cast<uint32_t>((first_off + rem_bytes + 4095ULL) >> 12);
        if (npages > abi::kDmaAllocMaxPages) npages = abi::kDmaAllocMaxPages;
        abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, shm_id, 0, uint64_t{npages} << 12, abi::kDmaShmPages, 136);
        sqe.offset = page_base;
        sqe.aux[0] = reinterpret_cast<uintptr_t>(pas);
        sqe.aux[2] = 0xFFFFFFFFULL;
        if (usr::ring_call(*m->ring, sqe) != 0) return done == 0u ? false : (mga_dma_kick(m), mga_dma_wait(m), false);
        for (uint32_t p = 0u; p < npages && done < h;) {
            const uint32_t p_off = (p == 0u) ? first_off : 0u;
            uint32_t run_pages = 1u;
            while (p + run_pages < npages && pas[p + run_pages] == pas[p + run_pages - 1u] + 4096ULL) ++run_pages;
            const uint32_t run_bytes = run_pages * 4096u - p_off;
            uint32_t run_rows = run_bytes / row;
            if (run_rows > h - done) run_rows = h - done;
            if (pas[p] + p_off + uint64_t{run_rows} * row > 0x100000000ULL) return false;
            if (!mga_dma_room(m, 512u, 0u)) return false;
            mga_copy(m, at, pitch, x, y + done, static_cast<uint32_t>(pas[p] + p_off) | kMgaOrgSystem, w, 0, 0, w, run_rows, cpp);
            done += run_rows;
            cur_off += uint64_t{run_rows} * row;
            p += run_pages;
        }
        (void)rows_per_page;
    }
    mga_dma_kick(m);
    return mga_dma_wait(m);
}

bool mga_pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const void* data) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    auto* src = static_cast<const uint8_t*>(data);
    if (mga_tex_dma(m, t, level, layer, x, y, w, h, const_cast<uint8_t*>(src), true)) return true;
    mga_wait_idle(self);
    m->tex_stages = 0; // the next draw loads the texture again
    m->tex_valid_mask = 0u;
    const uint32_t pitch = level_pitch(t, level);
    // the engine writes faster than the CPU
    if (t.fmt == PipeFmt::kB8G8R8A8Unorm && pitch >= 32u && size_t{w} * h >= 16u) {
        gpu::Vec<uint32_t> px;
        if (!px.resize(size_t{w} * h)) return false;
        for (size_t i = 0; i < px.size(); ++i) px[i] = abi::rd_le32(src + i * 4u);
        if (mga_hw_upload_tex(self, static_cast<uint32_t>(t.mem.vram) + layer * face_size(t) + level_offset(t, level), pitch, level_dim(t.height, level), x, y, w, h,
                              px.data()))
            return true;
    }
    return mga_tex_rows(m, t, level, layer, x, y, w, h, const_cast<uint8_t*>(src), true);
}

bool mga_pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       void* data) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    auto* dst = static_cast<uint8_t*>(data);
    if (size_t{w} * h * pipe::fmt_info(t.fmt).bytes > kMgaReadCpu && mga_tex_dma(m, t, level, layer, x, y, w, h, dst, false)) return true;
    mga_wait_idle(self);
    return mga_tex_rows(m, t, level, layer, x, y, w, h, dst, false);
}

// 2D fast path for same-format 1:1 copies; scaled, horizontally mirrored or format-converting
// blits draw a textured quad through the 3D engine when the source pitch is a power of two.
bool mga_pipe_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr,
                   abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    uint32_t dst, dpitch, src, spitch;
    if (!mga_surface(ds, dst, dpitch) || !mga_surface(ss, src, spitch)) return pipe_decline(*self, "blit: pitch");
    if (!mirror_x && ds.fmt == ss.fmt && dr.w == sr.w && dr.h == sr.h) {
        if (mirror_y && dst == src) return pipe_decline(*self, "blit: mirrored in place");
        mga_copy(m, dst, dpitch, dr.x, dr.y, src, spitch, sr.x, sr.y, sr.w, sr.h, pipe::fmt_info(ds.fmt).bytes, mirror_y);
        return true;
    }
    const bool dst_ok = ds.fmt == PipeFmt::kB8G8R8A8Unorm || ds.fmt == PipeFmt::kB5G6R5Unorm;
    const bool src_pow2 = spitch >= 32u && spitch <= 2048u && !(spitch & (spitch - 1u)) && ss.height <= 2048u;
    if (!dst_ok || !sampled_fmt(ss.fmt) || !src_pow2 || dst == src || (src & 31u))
        return pipe_decline(*self, "blit: scaled, mirrored or converting");
    uint32_t th = 8u;
    while (th < ss.height) th <<= 1u;
    const uint32_t scpp = pipe::fmt_info(ss.fmt).bytes;
    if (uint64_t{src} + uint64_t{spitch} * th * scpp > m->base.vram_bytes)
        return pipe_decline(*self, "blit: scaled, mirrored or converting");

    pipe::Fixed ff{};
    ff.unit[0].flags = abi::kPipeEnvEnable;
    ff.unit[0].env.op_rgb = static_cast<uint32_t>(abi::PipeEnvOp::kReplace);
    ff.unit[0].env.op_a = static_cast<uint32_t>(abi::PipeEnvOp::kReplace);
    ff.unit[0].env.src_rgb[0] = static_cast<uint32_t>(abi::PipeEnvSrc::kTexture);
    ff.unit[0].env.src_a[0] = static_cast<uint32_t>(abi::PipeEnvSrc::kTexture);
    ff.unit[0].env.operand_rgb[0] = static_cast<uint32_t>(abi::PipeEnvOperand::kColor);
    ff.unit[0].env.operand_a[0] = static_cast<uint32_t>(abi::PipeEnvOperand::kAlpha);
    pipe::State st{};
    st.ff = &ff;
    st.ncolor = 1u;
    st.color[0] = ds;
    st.blend[0].color_mask = 0xfu;
    st.tex[1][0].tex.target = abi::PipeTexTarget::k2D;
    st.tex[1][0].tex.fmt = ss.fmt;
    st.tex[1][0].tex.width = spitch;
    st.tex[1][0].tex.height = th;
    st.tex[1][0].tex.depth = 1u;
    st.tex[1][0].tex.levels = 1u;
    st.tex[1][0].tex.samples = 1u;
    st.tex[1][0].tex.mem.vram = src;
    st.tex[1][0].tex.mem.size = uint64_t{spitch} * th * scpp;
    st.tex[1][0].tex.driver_layout = true;
    st.tex[1][0].samp.min = filter;
    st.tex[1][0].samp.mag = filter;
    st.tex[1][0].samp.mip = abi::PipeMipFilter::kNone;
    st.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClampToEdge;
    st.tex[1][0].samp.wrap[1] = abi::PipeWrap::kClampToEdge;

    const float x0 = static_cast<float>(dr.x), y0 = static_cast<float>(dr.y);
    const float x1 = static_cast<float>(dr.x + dr.w), y1 = static_cast<float>(dr.y + dr.h);
    float u0 = static_cast<float>(sr.x) / static_cast<float>(spitch);
    float u1 = static_cast<float>(sr.x + sr.w) / static_cast<float>(spitch);
    float v0 = static_cast<float>(sr.y) / static_cast<float>(th);
    float v1 = static_cast<float>(sr.y + sr.h) / static_cast<float>(th);
    if (mirror_x) { const float t = u0; u0 = u1; u1 = t; }
    if (mirror_y) { const float t = v0; v0 = v1; v1 = t; }
    constexpr uint32_t kStride = sizeof(tnl::Vertex) / sizeof(float) + 4u;
    float verts[6 * kStride];
    auto put = [&](uint32_t idx, float x, float y, float u, float v) {
        float* o = verts + idx * kStride;
        auto& vx = *reinterpret_cast<tnl::Vertex*>(o);
        vx.x = x, vx.y = y, vx.z = 0.0f, vx.rhw = 1.0f;
        vx.argb = 0xffffffffu, vx.spec = 0xff000000u;
        o[sizeof(tnl::Vertex) / sizeof(float) + 0] = u;
        o[sizeof(tnl::Vertex) / sizeof(float) + 1] = v;
        o[sizeof(tnl::Vertex) / sizeof(float) + 2] = 0.0f;
        o[sizeof(tnl::Vertex) / sizeof(float) + 3] = 1.0f;
    };
    put(0, x0, y0, u0, v0);
    put(1, x1, y0, u1, v0);
    put(2, x1, y1, u1, v1);
    put(3, x0, y0, u0, v0);
    put(4, x1, y1, u1, v1);
    put(5, x0, y1, u0, v1);
    const tnl::Batch batch{verts, kStride, 6u, 1u, true};
    return mga_draw_tris(self, st, batch);
}

void mga_pipe_caps(FbDev* self, abi::PipeCaps& c) {
    const auto* m = reinterpret_cast<const MgaDev*>(self);
    const bool g400 = mga_is_g400(m);
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed), c.features = abi::kPipeFeatHw | (g400 ? abi::kPipeFeatTexCube : 0u);
    c.max_tex_size = 2048, c.max_fs_units = mga_dual(m) ? 2 : 1, c.max_targets = 1, c.max_attribs = pipe::kMaxAttribs;
    c.max_point_size = c.max_line_width = fm::bits(64.0f);
    auto bit = [](auto e) { return 1u << static_cast<uint32_t>(e); };
    c.env_ops = bit(PipeEnvOp::kReplace) | bit(PipeEnvOp::kModulate) | bit(PipeEnvOp::kInterpolate);
    if (g400) c.env_ops |= bit(PipeEnvOp::kAdd) | bit(PipeEnvOp::kAddSigned) | bit(PipeEnvOp::kSubtract) | (mga_dual(m) ? bit(PipeEnvOp::kBump) : 0u);
    c.blend_src = 0x43f3, c.blend_dst = 0x3cf; // the factors alphactrl() has
    c.blend_eqs = bit(abi::PipeBlendEq::kAdd), c.stencil_ops = mga_dual(m) ? 0xffu : 0u;
    c.tex_wraps = bit(abi::PipeWrap::kRepeat) | bit(abi::PipeWrap::kClampToEdge) | bit(abi::PipeWrap::kClamp);
    c.fixed_flags = abi::kPipeFixedLogicOp | abi::kPipeFixedColorMask;
    c.target_align = 32; // PITCH
}

uint32_t mga_pipe_fmt_caps(FbDev* self, PipeFmt f) {
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u; // the CPU reads vertices
    if (sampled_fmt(f)) c |= abi::kFmtCapFilter;
    if (f == PipeFmt::kB8G8R8A8Unorm || f == PipeFmt::kB5G6R5Unorm) c |= abi::kFmtCapRender | abi::kFmtCapBlend;
    return mga_depth_fmt(reinterpret_cast<const MgaDev*>(self), f) ? c | abi::kFmtCapRender : c;
}

void mga_init_pipe(FbDev& b) {
    b.pipe_caps = mga_pipe_caps, b.pipe_fmt_caps = mga_pipe_fmt_caps;
    b.pipe_tex_size = mga_pipe_tex_size, b.pipe_tex_write = mga_pipe_tex_write, b.pipe_tex_write_shm = mga_pipe_tex_write_shm, b.pipe_tex_read = mga_pipe_tex_read;
    b.pipe_zs_size = mga_pipe_zs_size;
    b.pipe_clear = mga_pipe_clear, b.pipe_blit = mga_pipe_blit, b.draw_tris = mga_draw_tris, b.draw_begin = mga_draw_begin;
}

bool mga_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!argb64x64 || !m->base.pixels || m->base.vram_bytes < 8192u) return false;
    const uint32_t cur_off = static_cast<uint32_t>((m->base.vram_bytes - 4096u) & ~0xFFFu);
    uint8_t enc[1024];
    abi::cursor::encode_2bpp_planes_msb(argb64x64, enc);
    auto* dst = reinterpret_cast<volatile uint8_t*>(m->base.pixels) + cur_off;
    for (size_t i = 0; i < sizeof(enc); ++i) dst[i] = enc[i];
    mga_mb();

    // Program MGA1064 cursor VRAM address & 3-color palette
    w_dac(m->mmio, kDacXCurCtrl, 0x00u);
    w_dac(m->mmio, kDacXCurAddL, static_cast<uint8_t>((cur_off >> 10) & 0xFFu));
    w_dac(m->mmio, kDacXCurAddH, static_cast<uint8_t>((cur_off >> 18) & 0x3Fu));
    w_dac(m->mmio, kDacXCurCol0R, 0x00u); w_dac(m->mmio, kDacXCurCol0G, 0x00u); w_dac(m->mmio, kDacXCurCol0B, 0x00u);
    w_dac(m->mmio, kDacXCurCol1R, 0xFFu); w_dac(m->mmio, kDacXCurCol1G, 0xFFu); w_dac(m->mmio, kDacXCurCol1B, 0xFFu);
    w_dac(m->mmio, kDacXCurCol2R, 0x38u); w_dac(m->mmio, kDacXCurCol2G, 0xB2u); w_dac(m->mmio, kDacXCurCol2B, 0xACu);
    m->cursor_vram_off = cur_off;
    m->cursor_hot_x = hot_x < 64u ? hot_x : 0u;
    m->cursor_hot_y = hot_y < 64u ? hot_y : 0u;
    m->cursor_ready = true;
    return true;
}

bool mga_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!m->cursor_ready) return false;
    int32_t px = x + 64 - static_cast<int32_t>(m->cursor_hot_x);
    int32_t py = y + 64 - static_cast<int32_t>(m->cursor_hot_y);
    if (px < 0) px = 0;
    if (py < 0) py = 0;
    w8(m->mmio, kMgaCurPosXL, static_cast<uint8_t>(px & 0xFF));
    w8(m->mmio, kMgaCurPosXH, static_cast<uint8_t>((px >> 8) & 0x0F));
    w8(m->mmio, kMgaCurPosYL, static_cast<uint8_t>(py & 0xFF));
    w8(m->mmio, kMgaCurPosYH, static_cast<uint8_t>((py >> 8) & 0x0F));
    w_dac(m->mmio, kDacXCurCtrl, visible ? 0x03u : 0x00u);
    return true;
}

size_t mga_probe_vram_bytes(abi::IoRing& ring, volatile uint32_t* fb, size_t max_bytes) {
    if (!fb || max_bytes <= 2u * 1024u * 1024u) return max_bytes;
    constexpr uint32_t kPat0 = 0xA55A5678u;
    constexpr uint32_t kPatP = 0x55AA1234u;
    size_t detected = 2u * 1024u * 1024u;
    for (size_t probe = 2u * 1024u * 1024u; probe < max_bytes; probe <<= 1) {
        const size_t idx = probe >> 2;
        const uint32_t orig0 = fb[0];
        const uint32_t origP = fb[idx];
        fb[0] = kPat0;
        fb[idx] = kPatP;
        mga_mb();
        const uint32_t v0 = fb[0];
        const uint32_t vP = fb[idx];
        fb[idx] = origP;
        fb[0] = orig0;
        mga_mb();
        if (vP != kPatP || v0 != kPat0) {
            usr::KlogLine(ring).s("[mga] vram probe stopped at ").u(probe >> 20).s(" MiB (v0=0x").x(v0).s(" vP=0x").x(vP).s(")");
            return probe;
        }
        detected = probe << 1;
    }
    return (detected < max_bytes) ? detected : max_bytes;
}

} // namespace

namespace {

// Finds out what DWGSYNC does here, with the engine idle
void mga_dma_begin(MgaDev* m) {
    if (mga_is_storm(m)) return;
    w32(m->mmio, kMgaDwgSync, 0x275F4200u);
    mga_wait_idle_mmio(m->mmio);
    const bool first = r32(m->mmio, kMgaDwgSync) == 0x275F4200u;
    w32(m->mmio, kMgaDwgSync, static_cast<uint32_t>(m->seq) << 2);
    mga_wait_idle_mmio(m->mmio);
    m->sync_reg = first && r32(m->mmio, kMgaDwgSync) == static_cast<uint32_t>(m->seq) << 2;
}

int32_t mga_dma_keep(MgaDev* m, bool keep) {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapPciDmaKeep, 0);
    q.aux[0] = m->bdf;
    q.aux[1] = keep;
    return usr::ring_call(*m->ring, q);
}

// An earlier driver may have left the card in the middle of its lists, whose memory is kept until mga_dma_keep
void mga_take_over(MgaDev* m) {
    const uintptr_t mmio = m->mmio;
    auto idle = [&] { return (r32(mmio, kMgaStatus) & (kMgaStatusEndPrDma | kMgaStatusDwgBusy)) == kMgaStatusEndPrDma; };
    for (const uint64_t end = usr::clock_us(*m->ring) + kMgaStallUs; !idle() && usr::clock_us(*m->ring) < end;) usr::sleep_ms(*m->ring, 1u);
    if (!idle()) {
        usr::KlogLine(*m->ring).s("[mga] busy before the start, reset: status ").x(r32(mmio, kMgaStatus));
        w32(mmio, kMgaRst, kMgaSoftReset);
        for (uint32_t i = 0; i < 200u; ++i) (void)r32(mmio, kMgaStatus);
        w32(mmio, kMgaRst, 0u);
        for (uint32_t i = 0; i < 200u; ++i) (void)r32(mmio, kMgaStatus);
    }
    if (const int32_t r = mga_dma_keep(m, true); r < 0) usr::KlogLine(*m->ring).s("[mga] memory is not kept after a crash, error ").u(static_cast<uint32_t>(-r));
}

void mga_hw_status(FbDev* self, gpu::Vec<char>& out) {
    const auto* m = reinterpret_cast<const MgaDev*>(self);
    auto append = [&](const char* s) {
        while (*s) (void)out.push(*s++);
    };
    auto append_u = [&](uint32_t v) {
        char buf[12];
        uint32_t n = 0;
        do { buf[n++] = static_cast<char>('0' + (v % 10u)); v /= 10u; } while (v);
        while (n) (void)out.push(buf[--n]);
    };
    if (mga_is_g400(m)) {
        append(" crtc2=");
        if (m->crtc2_enabled) {
            append_u(m->crtc2_width);
            (void)out.push('x');
            append_u(m->crtc2_height);
            append(m->crtc2_clone ? "(clone)" : "(indep)");
        } else {
            append("off");
        }
    }
    append(" agp=");
    if (m->agp_enabled) {
        append_u(m->agp_rate);
        append(m->agp_sba ? "x+sba" : "x");
    } else if (m->agp_capable) {
        append("ready(pci)");
    } else {
        append("pci");
    }
}

bool mga_hw_set(FbDev* self, const char* key, size_t len, uint32_t value) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    auto eq = [&](const char* k) {
        size_t i = 0;
        while (k[i] && i < len && key[i] == k[i]) ++i;
        return !k[i] && i == len;
    };
    if (eq("crtc2")) {
        if (!mga_is_g400(m)) return false;
        if (value == 0u) {
            mga_crtc2_disable(m);
            return true;
        }
        return mga_crtc2_set_mode(m, m->base.width, m->base.height, m->scanout_vram_off, value == 1u);
    }
    if (eq("crtc2_off")) {
        return mga_crtc2_set_scanout(m, value);
    }
    return false;
}

// Probe AGP capability from PCI device ID / G400 AGP PLL register and prepare AGP 2x/4x configuration.
void mga_agp_probe(MgaDev* m, const abi::PciDevInfo& pinfo) {
    m->agp_capable = false;
    m->agp_enabled = false;
    m->agp_rate = 0u;
    m->agp_sba = false;
    m->agp_aper_pa = 0u;
    m->agp_aper_size = 0u;
    m->agp_dma_flag = 0u;
    if (mga_is_storm(m)) {
        m->agp_capable = (pinfo.device == abi::kPciDevMatrox2164W_AGP);
        return;
    }
    // G200 AGP (0x0521) and G400/G450/G550 AGP boards have AGP capability; G200 PCI (0x0520) is PCI-only.
    // On G400/G450/G550, PCI boards keep MGA_AGP_PLL bit 0 clear until AGP is negotiated with a chipset GART.
    if (pinfo.device == abi::kPciDevMatroxG200_PCI) return;
    if (pinfo.device == abi::kPciDevMatroxG200 || mga_is_g400(m)) {
        const uint32_t agp_pll = mga_is_g400(m) ? r32(m->mmio, kMgaAgpPll) : 0u;
        m->agp_capable = (pinfo.device == abi::kPciDevMatroxG200) || (pinfo.bus > 0u) || ((agp_pll & 1u) != 0u);
    }
}

// Configure AGP rate (1x/2x/4x) and GART aperture once a chipset AGP bridge provides aper_pa/aper_size.
[[maybe_unused]] bool mga_agp_configure(MgaDev* m, uint32_t aper_pa, uint32_t aper_size, uint8_t rate, bool sba) {
    if (!m->agp_capable || !m->ring || aper_pa == 0u || aper_size < 4u * 1024u * 1024u) return false;
    uint32_t rate_bit = kMgaAgpRate1x;
    if (rate >= 4u && mga_is_g400(m)) rate_bit = kMgaAgpRate4x, rate = 4u;
    else if (rate >= 2u) rate_bit = kMgaAgpRate2x, rate = 2u;
    else rate = 1u;
    const uint32_t cmd = rate_bit | kMgaAgpEnable | (sba ? kMgaAgpSba : 0u);
    abi::PciCfgWrite w{cmd, kMgaAgpRate1x | kMgaAgpRate2x | kMgaAgpRate4x | kMgaAgpEnable | kMgaAgpSba};
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&w), sizeof(w), abi::kDevMapPciCfgWrite, 137);
    sqe.aux[0] = m->bdf;
    sqe.aux[1] = kMgaAgpCmdOff;
    if (usr::ring_call(*m->ring, sqe) != 0) return false;
    if (mga_is_g400(m)) w32(m->mmio, kMgaAgpPll, rate >= 2u ? 1u : 0u);
    m->agp_enabled = true;
    m->agp_rate = rate;
    m->agp_sba = sba;
    m->agp_aper_pa = aper_pa;
    m->agp_aper_size = aper_size;
    m->agp_dma_flag = kMgaDmaAgp;
    return true;
}

void mga_stop(FbDev* self) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!m->base.hw_lost) {
        mga_crtc2_disable(m);
        mga_warp_suspend(m), mga_wait_idle(self);
    }
    w32(m->mmio, kMgaIEn, 0u);
    if (!m->base.hw_lost) (void)mga_dma_keep(m, false);
}

void mga_hw_flush(FbDev* self) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (m->vtx_open) mga_vtx_close(m, false);
    if (m->dma_enabled && m->prim_tail != m->prim_start && mga_dma_poll(m)) mga_dma_kick(m);
}

uint64_t mga_hw_fence(FbDev* self) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    mga_dma_kick(m);
    return m->seq;
}

bool mga_hw_fence_passed(FbDev* self, uint64_t token) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    return m->done >= token || mga_dma_poll(m) || m->done >= token;
}

} // namespace

FbDev* probe_matrox_mga_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    // BAR0 = framebuffer aperture, BAR1 = 16 KiB control registers (1064SG/2164W/G-series).
    if (abi::pci_bar_va(pinfo, 0) == 0 || abi::pci_bar_va(pinfo, 1) == 0) return nullptr;

    MgaDev& m = g_mga;
    m = MgaDev{};
    m.mmio      = abi::pci_bar_va(pinfo, 1);
    m.ring      = &ring;
    m.device_id = pinfo.device;
    m.pci_rev   = pinfo.rev;
    m.irq       = pinfo.irq;
    m.bdf       = static_cast<uint32_t>(pinfo.bus) << 8 | static_cast<uint32_t>(pinfo.slot) << 3 | pinfo.func;
    switch (pinfo.device) {
        case abi::kPciDevMatrox1064SG:
        case abi::kPciDevMatrox1064SG_2:
            m.chipset = MgaChipset::kStorm1064; m.base.name = "matrox-1064sg"; break;
        case abi::kPciDevMatrox2164W:
        case abi::kPciDevMatrox2164W_AGP:
            m.chipset = MgaChipset::kStorm2164; m.base.name = "matrox-2164w"; break;
        case abi::kPciDevMatroxG200_PCI:
        case abi::kPciDevMatroxG200:
            m.chipset = MgaChipset::kG200; m.base.name = "matrox-g200"; break;
        case abi::kPciDevMatroxG550:
            m.chipset = MgaChipset::kG550; m.base.name = "matrox-g550"; break;
        default:
            m.chipset = MgaChipset::kG400;
            m.base.name = (pinfo.rev >= 0x80u) ? "matrox-g450" : "matrox-g400";
            break;
    }
    m.is_g450_dac = (m.chipset == MgaChipset::kG550) ||
                    (m.device_id == abi::kPciDevMatroxG400 && m.pci_rev >= 0x80u);

    mga_take_over(&m);
    mga_agp_probe(&m, pinfo);

    // Claim PCI IRQ for MGA_SOFTRAP DMA fence completion (falls back gracefully to MMIO polling).
    if (pinfo.irq != 0u) {
        w32(m.mmio, kMgaIEn, 0u);
        w32(m.mmio, kMgaIClear, 0xFFFFFFFFu);
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, pinfo.irq, 0, 0, 0, 133)) == 0) {
            m.irq_claimed = true;
            w32(m.mmio, kMgaIEn, kMgaSoftTrapBit);
        }
    }

    const size_t chip_max_vram = mga_is_storm(&m) ? (8u * 1024u * 1024u)
                               : (m.chipset == MgaChipset::kG200) ? (16u * 1024u * 1024u)
                               : (32u * 1024u * 1024u);
    const size_t bar_vram = (pinfo.bar[0].map_size < chip_max_vram)
        ? static_cast<size_t>(pinfo.bar[0].map_size) : chip_max_vram;
    auto* fb_ptr = reinterpret_cast<volatile uint32_t*>(abi::pci_bar_va(pinfo, 0));
    mga_wait_idle_mmio(m.mmio);
    const size_t mapped_vram = mga_probe_vram_bytes(ring, fb_ptr, bar_vram);
    usr::KlogLine(ring).s("[mga] ").s(m.base.name).s(", video memory ").u(mapped_vram >> 10).s(" KiB");

    m.base.hw_present         = true;
    m.base.hw_2d_accel        = true;
    m.base.hw_3d_accel        = true;
    m.base.hw_stencil         = mga_is_g400(&m);
    m.base.hw_cursor          = true;
    m.base.pixels             = fb_ptr;
    m.base.vram_bytes         = mapped_vram;
    m.base.hw_fill_rect       = mga_hw_fill_rect;
    m.base.hw_blit_2d         = mga_hw_blit_2d;
    m.base.hw_blit_mono1bpp   = mga_hw_blit_mono1bpp;
    m.base.hw_vram_clear      = mga_hw_vram_clear;
    m.base.hw_set_mode        = mga_hw_set_mode;
    m.base.hw_set_scanout     = mga_hw_set_scanout;
    m.base.hw_wait_idle       = mga_wait_idle;
    m.base.hw_read_rect       = mga_hw_read_rect;
    m.base.hw_flush           = mga_hw_flush;
    m.base.hw_fence           = mga_hw_fence;
    m.base.hw_fence_passed    = mga_hw_fence_passed;
    m.base.hw_stop            = mga_stop;
    m.base.hw_status          = mga_hw_status;
    m.base.hw_set             = mga_hw_set;
    m.base.hw_cursor_set       = mga_hw_cursor_set;
    m.base.hw_cursor_move      = mga_hw_cursor_move;

    // Contiguous DMA memory below 4 GiB: registers, 8 KiB of microcode and the vertices
    const bool want_warp = !mga_is_storm(&m);
    auto try_dma = [&](uint32_t total, uint32_t prim, uint32_t ucode) -> bool {
        uint64_t dma_pa = 0;
        abi::Sqe dma_sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, mga_dma_va_base(), total, 0, 131);
        dma_sqe.aux[0] = reinterpret_cast<uintptr_t>(&dma_pa);
        if (usr::ring_call(ring, dma_sqe) == 0 && dma_pa != 0 &&
            dma_pa + total <= 0xFFFFFFFFULL && (dma_pa & 0x3Fu) == 0u) {
            m.dma_va              = mga_dma_va_base();
            m.dma_pa              = static_cast<uint32_t>(dma_pa);
            m.prim_bytes     = prim;
            m.warp_ucode_off = prim;
            m.vtx_off        = prim + ucode;
            m.vtx_bytes      = total - prim - ucode;
            m.dma_enabled    = true;
            mga_dma_begin(&m);
            return true;
        }
        return false;
    };
    bool dma_ok = false;
    if (want_warp) {
        dma_ok = try_dma(1048576u, 262144u, 8192u) || try_dma(262144u, 65536u, 8192u) || try_dma(65536u, 16384u, 8192u);
    } else {
        dma_ok = try_dma(65536u, 65536u, 0u) || try_dma(16384u, 16384u, 0u);
    }
    if (dma_ok) {
        if (want_warp) m.base.hw_warp1 = mga_load_warp_fw(ring, &m);
    } else {
        m.base.hw_warp_info = 1u;
    }

    mga_init_pipe(m.base);

    // Check if the bootloader already initialized a 32-bpp VBE mode so we adopt it seamlessly.
    abi::FbBootInfo binfo{};
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                           reinterpret_cast<uintptr_t>(&binfo),
                                           sizeof(binfo), 6, 111)) == 0 &&
        binfo.present && binfo.width > 0 && binfo.height > 0 && binfo.bpp == 32u) {
        m.base.width    = binfo.width;
        m.base.height   = binfo.height;
        m.base.pitch    = binfo.pitch;
        m.base.bpp      = binfo.bpp;
        m.base.fb_bytes = static_cast<size_t>(binfo.pitch) * binfo.height;
        m.cur_pitch_px  = binfo.pitch / 4u;
        mga_init_2d(&m);
        return &m.base;
    }

    // No VBE/GOP mode active: probe monitor EDID over DDC2B (G200/G400/G450/G550) and natively modeset.
    uint32_t pref_w = 1024u, pref_h = 768u;
    if (!mga_is_storm(&m)) {
        i2c::BitBang ddc;
        edid_ddc_init(ddc, &kMgaDdcOps, reinterpret_cast<void*>(m.mmio), "mga DDC");
        static EdidModeInfo s_mga_edid{};
        s_mga_edid = EdidModeInfo{};
        if (edid_read(ddc.ad, &s_mga_edid)) {
            m.base.edid_data = s_mga_edid.raw;
            m.base.edid_len  = sizeof(s_mga_edid.raw);
            edid_pick_supported_mode(s_mga_edid, &pref_w, &pref_h);
        }
    }
    if (!mga_hw_set_mode(&m.base, pref_w, pref_h, 32u)) return nullptr;
    return &m.base;
}

} // namespace fb
