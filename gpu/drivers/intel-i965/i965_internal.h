// Intel Gen4 / Gen4.5 / Gen5 (G965/GM965/G35, G45/GM45/G41, Ironlake) GPU driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/drm.h"
#include "drivers/common/edid.h"
#include "drivers/common/gpu_util.h"
#include "drivers/fb_drv.h"

// Native Intel Gen4 (946GZ/G35/Q965/G965/GM965/GME965 - GMA X3000/X3100/X3500),
// Gen4.5 (GM45/Q45/G45/G41/B43 - GMA X4500/X4500HD/4500MHD), and
// Gen5 (Ironlake Arrandale/Clarkdale - HD Graphics) driver:
// - KMS Modesetting (Gen4/4.5 integrated GMCH Pipe A; Gen5 CPU North + FDI + PCH South)
// - Primary Ring Buffer (PRB0), Hardware Status Page (HWS), and IRQ Fence
// - 2D Blitter (XY_COLOR_BLT, XY_SRC_COPY_BLT, XY_MONO_SRC_COPY_IMMEDIATE_BLT)
// - Programmable 3D Pipeline (VS/CLIP/SF/WM EU ISA + Gen4/4.5/5 3D state & 3DPRIMITIVE)
// - 64x64 ARGB8888 Hardware Cursor
//
// BAR0 = GTTMMADR (MMIO + GTT: Gen4 512 KiB MMIO, Gen4.5/Gen5 2 MiB MMIO).
// BAR2 = linear GMADR graphics aperture (mapped write-combining, driver uses up to 32 MiB).

namespace fb::i965 {

struct I965PipeState;

// --- Chipset Family ---
enum class I965Gen : uint8_t {
    kGen4  = 0, // Broadwater / Crestline (946GZ, G35, Q965, G965, GM965, GME965)
    kGen45 = 1, // Cantiga / Eaglelake (GM45, Q45, G45, G41, B43)
    kGen5  = 2, // Ironlake (Clarkdale / Arrandale - HD Graphics)
};

// --- MMIO Register Offsets (BAR0) ---
constexpr uintptr_t kRegPgetblCtl  = 0x02020;
constexpr uintptr_t kRegPrb0Tail   = 0x02030;
constexpr uintptr_t kRegPrb0Head   = 0x02034;
constexpr uintptr_t kRegPrb0Start  = 0x02038;
constexpr uintptr_t kRegPrb0Ctl    = 0x0203C;
constexpr uintptr_t kRegHwsPga     = 0x02080;
constexpr uintptr_t kRegHwstam     = 0x02098;
constexpr uintptr_t kRegMiMode     = 0x0209C;
constexpr uintptr_t kRegIer        = 0x020A0;
constexpr uintptr_t kRegIir        = 0x020A4;
constexpr uintptr_t kRegImr        = 0x020A8;

// Gen4 / Gen4.5 GPIO DDC I2C Bit-Bang Registers
constexpr uintptr_t kRegGpioA      = 0x05010; // CRT / VGA DDC
constexpr uintptr_t kRegGpioB      = 0x05014; // LVDS / DVI DDC

// Gen4 / Gen4.5 Display PLL & Palette
constexpr uintptr_t kRegDpllA      = 0x06014;
constexpr uintptr_t kRegDpllAMd    = 0x0601C;
constexpr uintptr_t kRegFpa0       = 0x06040;
constexpr uintptr_t kRegFpa1       = 0x06044;
constexpr uintptr_t kRegPaletteA   = 0x0A000;

// Gen5 (Ironlake) North Display & Split GT/DE Interrupt Registers
constexpr uintptr_t kRegCpuVgaCntrl = 0x41000;
constexpr uintptr_t kRegDeImr       = 0x44004;
constexpr uintptr_t kRegDeIir       = 0x44008;
constexpr uintptr_t kRegDeIer       = 0x4400C;
constexpr uintptr_t kRegGtImr       = 0x44014;
constexpr uintptr_t kRegGtIir       = 0x44018;
constexpr uintptr_t kRegGtIer       = 0x4401C;
constexpr uintptr_t kRegIlkPaletteA = 0x4A000;

// Pipe A Timings & FDI TX (Gen4/4.5/5 North Display)
constexpr uintptr_t kRegHTotalA     = 0x60000;
constexpr uintptr_t kRegHBlankA     = 0x60004;
constexpr uintptr_t kRegHSyncA      = 0x60008;
constexpr uintptr_t kRegVTotalA     = 0x6000C;
constexpr uintptr_t kRegVBlankA     = 0x60010;
constexpr uintptr_t kRegVSyncA      = 0x60014;
constexpr uintptr_t kRegPipeASrc    = 0x6001C;
constexpr uintptr_t kRegPipeADataM1 = 0x60030;
constexpr uintptr_t kRegPipeADataN1 = 0x60034;
constexpr uintptr_t kRegPipeALinkM1 = 0x60040;
constexpr uintptr_t kRegPipeALinkN1 = 0x60044;
constexpr uintptr_t kRegFdiTxACtl   = 0x60100;

// Gen4 / Gen4.5 Integrated Outputs
constexpr uintptr_t kRegAdpa        = 0x61100;
constexpr uintptr_t kRegSdvob       = 0x61140;
constexpr uintptr_t kRegSdvoc       = 0x61160;
constexpr uintptr_t kRegLvds        = 0x61180;
constexpr uintptr_t kRegPpStatus    = 0x61200;
constexpr uintptr_t kRegPpControl   = 0x61204;

// Pipe A Config, Cursor A & Primary Plane A (Gen4/4.5/5)
constexpr uintptr_t kRegPipeADsl    = 0x70000;
constexpr uintptr_t kRegPipeAConf   = 0x70008;
constexpr uintptr_t kRegPipeAStat   = 0x70024;
constexpr uintptr_t kRegCurACntr    = 0x70080;
constexpr uintptr_t kRegCurABase    = 0x70084;
constexpr uintptr_t kRegCurAPos     = 0x70088;
constexpr uintptr_t kRegDspACntr    = 0x70180;
constexpr uintptr_t kRegDspALinOff  = 0x70184;
constexpr uintptr_t kRegDspAStride  = 0x70188;
constexpr uintptr_t kRegDspASurf    = 0x7019C;
constexpr uintptr_t kRegDspATileOf  = 0x701A4;
constexpr uintptr_t kRegVgaCntrl    = 0x71400;

// Gen5 (Ironlake) PCH (Ibex Peak) South Display Registers
constexpr uintptr_t kRegPchGpioA     = 0xC5010;
constexpr uintptr_t kRegPchGpioB     = 0xC5014;
constexpr uintptr_t kRegPchDpllA     = 0xC6014;
constexpr uintptr_t kRegPchFpa0      = 0xC6040;
constexpr uintptr_t kRegPchFpa1      = 0xC6044;
constexpr uintptr_t kRegPchDrefCtl   = 0xC6200;
constexpr uintptr_t kRegPchPpStatus  = 0xC7200;
constexpr uintptr_t kRegPchPpControl = 0xC7204;
constexpr uintptr_t kRegTransHTotalA = 0xE0000;
constexpr uintptr_t kRegTransHBlankA = 0xE0004;
constexpr uintptr_t kRegTransHSyncA  = 0xE0008;
constexpr uintptr_t kRegTransVTotalA = 0xE000C;
constexpr uintptr_t kRegTransVBlankA = 0xE0010;
constexpr uintptr_t kRegTransVSyncA  = 0xE0014;
constexpr uintptr_t kRegPchAdpa      = 0xE1100;
constexpr uintptr_t kRegPchHdmiB     = 0xE1140;
constexpr uintptr_t kRegPchHdmiC     = 0xE1150;
constexpr uintptr_t kRegPchHdmiD     = 0xE1160;
constexpr uintptr_t kRegPchLvds      = 0xE1180;
constexpr uintptr_t kRegTransAConf   = 0xF0008;
constexpr uintptr_t kRegFdiRxACtl    = 0xF000C;
constexpr uintptr_t kRegFdiRxAMisc   = 0xF0010;
constexpr uintptr_t kRegFdiRxATuSize1 = 0xF0030;

// --- Bitfields ---
constexpr uint32_t kPgetblEnabled      = 1u << 0;
constexpr uint32_t kGttPteValid        = 1u << 0;
constexpr uintptr_t kGttMmioOffGen4    = 0x080000u; // Gen4 GTTMMADR GTT offset (512 KiB)
constexpr uintptr_t kGttMmioOffGen45   = 0x200000u; // Gen4.5 GTTMMADR GTT offset (2 MiB)
constexpr uintptr_t kGttMmioOffGen5    = 0x200000u; // Gen5 Ironlake GTTMMADR GTT offset (2 MiB)

constexpr uint32_t kGpioClkDirMask     = 1u << 0;
constexpr uint32_t kGpioClkDirOut      = 1u << 1;
constexpr uint32_t kGpioClkValMask     = 1u << 2;
constexpr uint32_t kGpioDataDirMask    = 1u << 8;
constexpr uint32_t kGpioDataDirOut     = 1u << 9;
constexpr uint32_t kGpioDataValMask    = 1u << 10;
constexpr uint32_t kGpioClkValIn       = 1u << 4;
constexpr uint32_t kGpioDataValIn      = 1u << 12;

constexpr uint32_t kPrb0CtlValid       = 1u << 0;
constexpr uint32_t kMiModeStopRing     = 1u << 8;
constexpr uint32_t kMiModeIdle         = 1u << 9;
constexpr uint32_t kMiModeMaskStopRing = 1u << 24;
constexpr uint32_t kIrqUserInterrupt   = 1u << 1;   // Gen4/4.5 IIR/IMR/IER
constexpr uint32_t kDeIrqMaster        = 1u << 31;  // Gen5 DEIER master enable
constexpr uint32_t kDeIrqPipeAVblank   = 1u << 7;   // Gen5 DEIIR Pipe A vblank
constexpr uint32_t kGtIrqRcsUser       = 1u << 0;   // Gen5 GTIIR/GTIMR/GTIER RCS user IRQ

constexpr uint32_t kVgaDispDisable     = 1u << 31;
constexpr uint32_t kDpllVcoEnable      = 1u << 31;
constexpr uint32_t kDpllVgaModeDis     = 1u << 28;
constexpr uint32_t kDpllModeDacSerial  = 1u << 26;
constexpr uint32_t kDpllModeLvds       = 2u << 26;
constexpr uint32_t kFpCbTune           = 3u << 22;
constexpr uint32_t kDrefCpuNonspread   = 3u << 13;
constexpr uint32_t kDrefNonspreadOn    = 2u << 9;
constexpr uint32_t kAdpaDacEnable      = 1u << 31;
constexpr uint32_t kAdpaVsyncHigh      = 1u << 4;
constexpr uint32_t kAdpaHsyncHigh      = 1u << 3;
constexpr uint32_t kSdvoEnable         = 1u << 31;
constexpr uint32_t kSdvoPipeSelMask    = 1u << 30;
constexpr uint32_t kSdvoVsyncHigh      = 1u << 4;
constexpr uint32_t kSdvoHsyncHigh      = 1u << 3;
constexpr uint32_t kSdvoDetected       = 1u << 2;
constexpr uint32_t kLvdsPortEn         = 1u << 31;
constexpr uint32_t kLvdsPipeSelMask    = 1u << 30;
constexpr uint32_t kLvdsDetected       = 1u << 1;
constexpr uint32_t kPpStatusOn         = 1u << 31;
constexpr uint32_t kPpControlPowerOn   = 1u << 0;
constexpr uint32_t kPpControlUnlock    = 0xABCD0000u;
constexpr uint32_t kPipeConfEnable     = 1u << 31;
constexpr uint32_t kPipeConfState      = 1u << 30;
constexpr uint32_t kPipeStatVblank     = 1u << 1;
constexpr uint32_t kFdiEnable          = 1u << 31;
constexpr uint32_t kFdiTxPllEn         = 1u << 14;
constexpr uint32_t kFdiRxPllEn         = 1u << 13;
constexpr uint32_t kFdiPcdclkEn        = 1u << 4;
constexpr uint32_t kFdiTxEnhanced      = 1u << 18;
constexpr uint32_t kFdiRxEnhanced      = 1u << 6;
constexpr uint32_t kDspPlaneEnable     = 1u << 31;
constexpr uint32_t kDspPlaneBgrx888    = 6u << 26;
constexpr uint32_t kCurModeArgb64x64   = 0x27u;

// --- DMA Allocation Layout (64 KiB contiguous <4 GiB) ---
constexpr uint32_t kDmaTotalBytes = 65536u;
constexpr uint32_t kRingBytes     = 32768u; // 8192 dwords in GTT aperture
constexpr uint32_t kRingDwords    = kRingBytes >> 2;
constexpr uint32_t kRingMask      = kRingBytes - 1u;
constexpr uint32_t kHwsOffset     = 32768u; // [0x8000..0x8FFF] 4 KiB Hardware Status Page
constexpr uint32_t kHwsFenceIdx   = 0x20u;  // Dword index in HWS for MI_STORE_DATA_INDEX
constexpr uint32_t kCursorDmaOff  = 40960u; // [0xA000..0xDFFF] 16 KiB 64x64 ARGB8888 cursor

// --- GMADR Reserved Tail Layout (top 1 MiB of 32 MiB aperture) ---
// [tail_base + 0x00000 .. +0x40000): 256 KiB EU Instruction / Shader Kernel Pool
// [tail_base + 0x40000 .. +0xE0000): 640 KiB Dynamic 3D State / Surface / Sampler / CURBE Arena
// [tail_base + 0xE0000 .. +0xF4000):  80 KiB Scratch / Helper Staging Buffer
// [tail_base + 0xF4000 .. +0xFC000):  32 KiB PRB0 Primary Ring Buffer (GTT)
// [tail_base + 0xFC000 .. +0x100000): 16 KiB HW Cursor (GTT, used on Gen4.5 / Gen5)
constexpr uint32_t kTailReserveBytes = 1024u * 1024u;
constexpr uint32_t kInstPoolOffRel   = 0u;
constexpr uint32_t kInstPoolBytes    = 256u * 1024u;
constexpr uint32_t kStatePoolOffRel  = kInstPoolOffRel + kInstPoolBytes;
constexpr uint32_t kStatePoolBytes   = 640u * 1024u;
constexpr uint32_t kScratchOffRel    = kStatePoolOffRel + kStatePoolBytes;
constexpr uint32_t kScratchBytes     = 80u * 1024u;
constexpr uint32_t kRingOffRel       = kTailReserveBytes - kRingBytes - 16384u;
constexpr uint32_t kCursorOffRel     = kTailReserveBytes - 16384u;

static_assert(kScratchOffRel + kScratchBytes == kRingOffRel);

// --- MI Command Opcodes ---
constexpr uint32_t kMiNoop           = 0x00000000u;
constexpr uint32_t kMiUserInterrupt  = 0x02u << 23;
constexpr uint32_t kMiFlush          = (0x04u << 23) | (1u << 1);
constexpr uint32_t kMiStoreDataIndex = (0x21u << 23) | 1u;

// --- 2D Blitter Command Opcodes ---
constexpr uint32_t kXyColorBlt       = (0x2u << 29) | (0x50u << 22);
constexpr uint32_t kXySrcCopyBlt     = (0x2u << 29) | (0x53u << 22);
constexpr uint32_t kXyMonoSrcCopyImm = (0x2u << 29) | (0x71u << 22);
constexpr uint32_t kBltWriteRgb      = 1u << 20;
constexpr uint32_t kBltWriteAlpha    = 1u << 21;
constexpr uint32_t kBltDepth16       = 0x1u << 24;
constexpr uint32_t kBltDepth32       = 0x3u << 24;

// --- Gen4 / Gen4.5 / Gen5 PIPE_CONTROL (flush bits live in DW0, address in DW1) ---
constexpr uint32_t kCmdPipeControl          = 0x7A000002u; // 4 dwords (len = 2)
constexpr uint32_t kPipeCtrlNotify          = 1u << 8;
constexpr uint32_t kPipeCtrlTexCacheFlush   = 1u << 10;    // Gen4.5 / Gen5
constexpr uint32_t kPipeCtrlInstCacheInval  = 1u << 11;
constexpr uint32_t kPipeCtrlWriteCacheFlush = 1u << 12;
constexpr uint32_t kPipeCtrlDepthStall      = 1u << 13;

struct I965Dev {
    FbDev base;
    uintptr_t mmio = 0;
    abi::IoRing* ring = nullptr;
    I965Gen gen = I965Gen::kGen4;
    uint16_t device_id = 0;
    uint32_t irq = 0;
    bool irq_claimed = false;

    // DMA allocation (HWS + physical cursor for Gen4)
    uintptr_t dma_va = 0;
    uint32_t dma_pa = 0;

    // GMADR reserved regions
    uintptr_t inst_pool_va = 0;
    uint32_t inst_pool_gtt_off = 0;
    uintptr_t state_pool_va = 0;
    uint32_t state_pool_gtt_off = 0;
    uintptr_t scratch_va = 0;
    uint32_t scratch_gtt_off = 0;
    uintptr_t ring_va = 0;
    uint32_t ring_gtt_off = 0;
    uint32_t cursor_gtt_off = 0;

    // Ring state
    uint32_t ring_tail = 0;
    uint32_t fence_seq = 0;
    uint32_t ring_reset_count = 0;
    bool ring_ready = false;

    // Cursor & detected output state
    int32_t cur_x = 0;
    int32_t cur_y = 0;
    uint32_t cur_hot_x = 0;
    uint32_t cur_hot_y = 0;
    bool cur_visible = false;
    bool lvds_active = false;
    bool sdvob_active = false;
    bool sdvoc_active = false;
    bool hdmi_b_active = false;
    bool hdmi_c_active = false;
    bool hdmi_d_active = false;

    // GTT inspection & mapping state
    bool gtt_enabled = false;
    uintptr_t gtt_va = 0;
    uint32_t gtt_max_entries = 0;
    uint32_t gtt_valid_pages = 0;

    // 3D programmable pipeline state
    I965PipeState* pipe3d = nullptr;
};

// --- Intel GPIO I2C DDC Bit-Bang Adapter (GPIOA / GPIOB) ---
struct I965GpioI2cCtx {
    const I965Dev* dev;
    uintptr_t reg;
};

extern I965Dev g_i965;

bool i965_probe_edid_gpio(const I965Dev* d, uintptr_t gpio_reg, EdidModeInfo* out);
[[maybe_unused]] bool i965_gtt_map_page(I965Dev* d, uint32_t page_idx, uint64_t phys_addr, bool valid);
uint32_t i965_gtt_count_valid_pages(const I965Dev* d, uint32_t max_pages);
bool i965_ring_init(I965Dev* d);
void i965_ring_reset(I965Dev* d);
bool i965_ring_wait_space(I965Dev* d, uint32_t dwords);
void i965_wait_idle(FbDev* self);
bool i965_calc_dpll(I965Gen gen, uint32_t target_khz, bool lvds, uint32_t* out_fp, uint32_t* out_dpll);
bool i965_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
bool i965_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool i965_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool i965_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
bool i965_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool i965_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool i965_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           uint32_t fg_rgb, uint32_t bg_rgb,
                           const uint8_t* bits, size_t bits_len);
const char* i965_chip_name(uint16_t dev_id, I965Gen* out_gen);
void i965_attach_3d(I965Dev* d);

// --- Gen helpers ---
inline constexpr bool i965_is_gen5(I965Gen g)  { return g == I965Gen::kGen5; }
inline constexpr bool i965_has_pln(I965Gen g)  { return g >= I965Gen::kGen45; }
inline constexpr bool i965_gtt_cursor(I965Gen g) { return g >= I965Gen::kGen45; }
inline constexpr uintptr_t i965_gtt_mmio_offset(I965Gen g) {
    return (g == I965Gen::kGen4) ? kGttMmioOffGen4 : kGttMmioOffGen45;
}

// --- MMIO Helpers ---
inline uint32_t r32(const I965Dev* d, uintptr_t reg) {
    return mmio_r32(d->mmio, reg);
}

inline void w32(const I965Dev* d, uintptr_t reg, uint32_t val) {
    mmio_w32(d->mmio, reg, val);
}

inline void mmio_flush(const I965Dev* d) {
    (void)r32(d, kRegPrb0Head);
}

inline void i965_ring_emit(I965Dev* d, uint32_t dw) {
    auto* ring_mem = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    ring_mem[(d->ring_tail >> 2) & (kRingDwords - 1u)] = dw;
    d->ring_tail = (d->ring_tail + 4u) & kRingMask;
}

inline void i965_ring_commit(I965Dev* d) {
    if ((d->ring_tail & 4u) != 0u) i965_ring_emit(d, kMiNoop);
    asm volatile("" ::: "memory");
    w32(d, kRegPrb0Tail, d->ring_tail);
}

} // namespace fb::i965
