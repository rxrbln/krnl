// Intel Gen4 / Gen4.5 (G965/GM965/G35 GMA X3000 & G45/GM45/G41 GMA X4500) GPU driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/drm.h"
#include "drivers/common/edid.h"
#include "drivers/common/gpu_util.h"
#include "drivers/fb_drv.h"

// Native Intel Gen4 (946GZ/G35/Q965/G965/GM965/GME965 - GMA X3000/X3100/X3500)
// and Gen4.5 (GM45/Q45/G45/G41/B43 - GMA X4500/X4500HD/4500MHD) driver:
// - KMS Modesetting (Pipe A / DPLL A / ADPA CRT / Plane A)
// - Primary Ring Buffer (PRB0), Hardware Status Page (HWS), and IRQ Fence
// - 2D Blitter (XY_COLOR_BLT, XY_SRC_COPY_BLT, XY_MONO_SRC_COPY_IMMEDIATE_BLT)
// - Gen4 Unified EU 3D Pipeline (State Pool, Surface/Sampler/CC/SF/WM States,
//   assembled Gen4 128-bit EU SF + SIMD8 WM shader kernels, 16-bit Z & 24-bit Z + 8-bit Stencil)
// - 64x64 ARGB8888 Hardware Cursor
//
// BAR0 = 512 KiB MMIO register aperture (0x00000..0x7FFFF).
// BAR2 = linear GMADR graphics aperture (mapped write-combining, driver uses up to 32 MiB).


#pragma once

namespace fb::i965 {


// --- Chipset Family ---
enum class I965Gen : uint8_t {
    kGen4  = 0, // Broadwater / Crestline (946GZ, G35, Q965, G965, GM965, GME965)
    kGen45 = 1, // Cantiga / Eaglelake (GM45, Q45, G45, G41, B43)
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

// GPIO DDC I2C Bit-Bang Registers
constexpr uintptr_t kRegGpioA      = 0x05010; // CRT / VGA DDC
constexpr uintptr_t kRegGpioB      = 0x05014; // LVDS / DVI DDC

// Display PLL & Pipe A / CRT / LVDS / SDVO / Plane A / Cursor A
constexpr uintptr_t kRegDpllA      = 0x06014;
constexpr uintptr_t kRegDpllAMd    = 0x0601C;
constexpr uintptr_t kRegFpa0       = 0x06040;
constexpr uintptr_t kRegFpa1       = 0x06044;
constexpr uintptr_t kRegPaletteA   = 0x0A000;

constexpr uintptr_t kRegHTotalA    = 0x60000;
constexpr uintptr_t kRegHBlankA    = 0x60004;
constexpr uintptr_t kRegHSyncA     = 0x60008;
constexpr uintptr_t kRegVTotalA    = 0x6000C;
constexpr uintptr_t kRegVBlankA    = 0x60010;
constexpr uintptr_t kRegVSyncA     = 0x60014;
constexpr uintptr_t kRegPipeASrc   = 0x6001C;
constexpr uintptr_t kRegAdpa       = 0x61100;
constexpr uintptr_t kRegSdvob      = 0x61140;
constexpr uintptr_t kRegSdvoc      = 0x61160;
constexpr uintptr_t kRegLvds       = 0x61180;
constexpr uintptr_t kRegPpStatus   = 0x61200;
constexpr uintptr_t kRegPpControl  = 0x61204;

constexpr uintptr_t kRegPipeAConf  = 0x70008;
constexpr uintptr_t kRegPipeAStat  = 0x70024;
constexpr uintptr_t kRegCurACntr   = 0x70080;
constexpr uintptr_t kRegCurABase   = 0x70084;
constexpr uintptr_t kRegCurAPos    = 0x70088;
constexpr uintptr_t kRegDspACntr   = 0x70180;
constexpr uintptr_t kRegDspALinOff = 0x70184;
constexpr uintptr_t kRegDspAStride = 0x70188;
constexpr uintptr_t kRegDspASurf   = 0x7019C;
constexpr uintptr_t kRegDspATileOf = 0x701A4;
constexpr uintptr_t kRegVgaCntrl   = 0x71400;

// --- Bitfields ---
constexpr uint32_t kPgetblEnabled      = 1u << 0;
constexpr uint32_t kGttPteValid        = 1u << 0;
constexpr uintptr_t kGttMmioOffGen4    = 0x80000u;  // Gen4 GTTMMADR GTT offset (512 KiB)
constexpr uintptr_t kGttMmioOffGen45   = 0x200000u; // Gen4.5 GTTMMADR GTT offset (2 MiB)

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
constexpr uint32_t kIrqUserInterrupt   = 1u << 1;

constexpr uint32_t kVgaDispDisable     = 1u << 31;
constexpr uint32_t kDpllVcoEnable      = 1u << 31;
constexpr uint32_t kDpllVgaModeDis     = 1u << 28;
constexpr uint32_t kDpllModeDacSerial  = 1u << 26;
constexpr uint32_t kDpllModeLvds       = 2u << 26;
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
constexpr uint32_t kPpStatusOn         = 1u << 31;
constexpr uint32_t kPpControlPowerOn   = 1u << 0;
constexpr uint32_t kPpControlUnlock    = 0xABCD0000u;
constexpr uint32_t kPipeConfEnable     = 1u << 31;
constexpr uint32_t kPipeStatVblank     = 1u << 1;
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

// --- GMADR Reserved Tail Layout (top 512 KiB of 32 MiB aperture) ---
// [31.5 MiB + 0x00000 .. +0x20000): 128 KiB Dynamic Vertex Buffer (GTT)
// [31.5 MiB + 0x20000 .. +0x40000): 128 KiB Gen4 State Pool & EU Shader Kernels (GTT)
// [32.0 MiB - 0x0C000 .. -0x04000): 32 KiB PRB0 Primary Ring Buffer (GTT)
// [32.0 MiB - 0x04000 .. -0x00000): 16 KiB HW Cursor (GTT, used on Gen4.5 / G4X)
constexpr uint32_t kTailReserveBytes = 512u * 1024u;
constexpr uint32_t kVbPoolOffRel     = 0x00000u;
constexpr uint32_t kVbPoolBytes      = 128u * 1024u;
constexpr uint32_t kStatePoolOffRel  = 0x20000u;
constexpr uint32_t kRingOffRel       = kTailReserveBytes - kRingBytes - 16384u;
constexpr uint32_t kCursorOffRel     = kTailReserveBytes - 16384u;

// --- Gen4 State Pool Internal Offsets (relative to State Base Address) ---
constexpr uint32_t kStSurfRt         = 0x0000u; // 32 B (Surface State 0: Render Target)
constexpr uint32_t kStSurfTex0       = 0x0020u; // 32 B (Surface State 1: Texture Unit 0)
constexpr uint32_t kStSurfTex1       = 0x0040u; // 32 B (Surface State 2: Texture Unit 1)
constexpr uint32_t kStBindTable      = 0x0080u; // 32 B (Binding Table: 3 entries)
constexpr uint32_t kStSampler0       = 0x0100u; // 16 B (Sampler State 0)
constexpr uint32_t kStSampler1       = 0x0110u; // 16 B (Sampler State 1)
constexpr uint32_t kStBorderColor    = 0x0140u; // 64 B (Sampler Default Color)
constexpr uint32_t kStCcViewport     = 0x0180u; // 32 B (CC Viewport)
constexpr uint32_t kStCurbeData      = 0x01C0u; // 64 B (CURBE constants: fog RGB + 1.0 + 2.0)
constexpr uint32_t kStCcState        = 0x0200u; // 64 B (Color Calc State: Depth/Stencil/Alpha/Blend)
constexpr uint32_t kStVsState        = 0x0240u; // 64 B (VS Unit State)
constexpr uint32_t kStSfState        = 0x0280u; // 64 B (SF Unit State)
constexpr uint32_t kStWmState        = 0x02C0u; // 64 B (WM Unit State)
constexpr uint32_t kStKernelSf0      = 0x0400u; // 1024 B (SF EU Kernel: Gouraud + Spec/Fog)
constexpr uint32_t kStKernelSf1      = 0x0800u; // 1024 B (SF EU Kernel: 1-Tex + Spec/Fog)
constexpr uint32_t kStKernelSf2      = 0x0C00u; // 1024 B (SF EU Kernel: 2-Tex + Spec/Fog)
constexpr uint32_t kStKernelWmDyn    = 0x1000u; // 2048 B (Dynamic Gen4/Gen4.5 WM EU Kernel)
constexpr uint32_t kStKernelTgsiBase = 0x2000u; // 16 x 2048 B (Compiled TGSI Fragment Shaders)
constexpr uint32_t kStKernelTgsiSize = 0x0800u;
constexpr size_t   kMaxI965Shaders   = 16u;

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

// --- Gen4 / Gen4.5 3D Pipeline Command Opcodes ---
constexpr uint32_t kCmdPipelineSelectGen4  = 0x61040000u; // 3D pipeline (Broadwater/Crestline)
constexpr uint32_t kCmdPipelineSelectGen45 = 0x69040000u; // 3D pipeline (Cantiga/Eaglelake)
constexpr uint32_t kCmdStateBaseAddress    = 0x61010004u; // 6 dwords (len-2 = 4)
constexpr uint32_t kCmdStateSip            = 0x61020000u; // 2 dwords
constexpr uint32_t kCmdUrbFence            = 0x60000001u; // 3 dwords
constexpr uint32_t kCmdCsUrbState          = 0x60010000u; // 2 dwords
constexpr uint32_t kCmdConstantBuffer      = 0x60020000u; // 2 dwords (+ valid bit 8)
constexpr uint32_t kCmdPipelinedPointers   = 0x78000005u; // 7 dwords
constexpr uint32_t kCmdBindingTablePtrs    = 0x78010004u; // 6 dwords
constexpr uint32_t kCmdVertexBuffers       = 0x78080003u; // 5 dwords (1 VB)
constexpr uint32_t kCmdVertexElements      = 0x78090000u; // + (2*N - 1)
constexpr uint32_t kCmdDrawingRectangle    = 0x79000002u; // 4 dwords
constexpr uint32_t kCmdDepthBufferGen4     = 0x79050003u; // 5 dwords
constexpr uint32_t kCmdDepthBufferGen45    = 0x79050004u; // 6 dwords
constexpr uint32_t kCmdPipeControl         = 0x7A000002u; // 4 dwords
constexpr uint32_t kCmd3dPrimitive         = 0x7B000004u; // 6 dwords

// Gen4 Surface Formats
constexpr uint32_t kSurfFmtB8G8R8A8Unorm   = 0x0C0u;
constexpr uint32_t kSurfFmtB5G6R5Unorm     = 0x140u;
constexpr uint32_t kSurfFmtB4G4R4A4Unorm   = 0x144u;
constexpr uint32_t kSurfFmtB5G5R5A1Unorm   = 0x142u;
constexpr uint32_t kSurfFmtR32G32B32A32F   = 0x000u;
constexpr uint32_t kSurfFmtR32G32F         = 0x085u;
constexpr uint32_t kSurfType2D             = 1u << 29;
constexpr uint32_t kDepthFmtD16Unorm       = 5u;
constexpr uint32_t kDepthFmtD24UnormS8Uint = 1u;

// Gen4 Compare Functions (0=ALWAYS, 1=NEVER, 2=LESS, 3=EQUAL, 4=LEQUAL, 5=GREATER, 6=NOTEQUAL, 7=GEQUAL)
constexpr uint32_t kCmpAlways   = 0u;
constexpr uint32_t kCmpNever    = 1u;
constexpr uint32_t kCmpLess     = 2u;
constexpr uint32_t kCmpEqual    = 3u;
constexpr uint32_t kCmpLEqual   = 4u;
constexpr uint32_t kCmpGreater  = 5u;
constexpr uint32_t kCmpNotEqual = 6u;
constexpr uint32_t kCmpGEqual   = 7u;

// Gen4 Blend Factors
constexpr uint32_t kBlendOne         = 1u;
constexpr uint32_t kBlendSrcColor    = 2u;
constexpr uint32_t kBlendSrcAlpha    = 3u;
constexpr uint32_t kBlendDstAlpha    = 4u;
constexpr uint32_t kBlendDstColor    = 5u;
constexpr uint32_t kBlendZero        = 0x11u;
constexpr uint32_t kBlendInvSrcColor = 0x12u;
constexpr uint32_t kBlendInvSrcAlpha = 0x13u;
constexpr uint32_t kBlendInvDstAlpha = 0x14u;
constexpr uint32_t kBlendInvDstColor = 0x15u;

// Gen4 Stencil Ops
constexpr uint32_t kStencilKeep     = 0u;
constexpr uint32_t kStencilZero     = 1u;
constexpr uint32_t kStencilReplace  = 2u;
constexpr uint32_t kStencilIncrSat  = 3u;
constexpr uint32_t kStencilDecrSat  = 4u;
constexpr uint32_t kStencilInvert   = 5u;
constexpr uint32_t kStencilIncrWrap = 6u;
constexpr uint32_t kStencilDecrWrap = 7u;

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
    uintptr_t ring_va = 0;
    uint32_t ring_gtt_off = 0;
    uint32_t vb_gtt_off = 0;
    uintptr_t vb_va = 0;
    uint32_t vb_write_off = 0;
    uint32_t state_gtt_off = 0;
    uintptr_t state_va = 0;
    uint32_t cursor_gtt_off = 0;

    // Ring state
    uint32_t ring_tail = 0;
    uint32_t fence_seq = 0;
    uint32_t ring_reset_count = 0;
    bool ring_ready = false;
    bool kernels_uploaded = false;
    bool pipeline_inited = false;

    // Cursor & detected output state
    int32_t cur_x = 0;
    int32_t cur_y = 0;
    uint32_t cur_hot_x = 0;
    uint32_t cur_hot_y = 0;
    bool cur_visible = false;
    bool lvds_active = false;
    bool sdvob_active = false;
    bool sdvoc_active = false;

    // GTT inspection & mapping state
    bool gtt_enabled = false;
    uintptr_t gtt_va = 0;
    uint32_t gtt_max_entries = 0;
    uint32_t gtt_valid_pages = 0;

    // 3D pipeline state
    uint32_t state_flags = 0;
    uint32_t scissor_x = 0, scissor_y = 0, scissor_w = 0, scissor_h = 0;
    uint32_t alpha_func = 0;
    uint8_t alpha_ref = 0;
    bool fog_enabled = false;
    uint32_t fog_rgb = 0;
    uint32_t stencil_func = 7u;
    uint8_t stencil_ref = 0, stencil_mask = 0xFFu, stencil_writemask = 0xFFu;
    uint32_t stencil_sfail = 0, stencil_zfail = 0, stencil_zpass = 0;
    bool z24s8 = false;
    uint8_t tex_fmt[2] = {0, 0};
    uint8_t tex_mips[2] = {1, 1};
    uint32_t tex_mip_off[2][4] = {{0, 0, 0, 0}, {0, 0, 0, 0}};
    bool state_dirty = true;

    // 3D dirty-state cache + custom TGSI shader slots
    uint32_t last_wm_key = 0xFFFFFFFFu;
    uint32_t last_fog_rgb = 0xFFFFFFFFu;
    uint32_t last_dst_off = 0xFFFFFFFFu;
    uint32_t last_z_off = 0xFFFFFFFFu;
    uint32_t last_pitch = 0xFFFFFFFFu;
    uint32_t last_tex_count = 0xFFFFFFFFu;
    uint32_t last_tex0_off = 0xFFFFFFFFu;
    uint32_t last_tex1_off = 0xFFFFFFFFu;
    uint32_t shader_ids[kMaxI965Shaders]{};
    bool     shader_valid[kMaxI965Shaders]{};
    uint32_t bound_fs_id = 0u;
    uint8_t  last_engine = 0u; // 0=flushed, 1=2D, 2=3D
};

// --- Intel GPIO I2C DDC Bit-Bang Adapter (GPIOA / GPIOB) ---
struct I965GpioI2cCtx {
    const I965Dev* dev;
    uintptr_t reg;
};

// --- Gen4 128-bit EU ISA Instruction Encoder ---
struct EuInst {
    uint32_t dw0;
    uint32_t dw1;
    uint32_t dw2;
    uint32_t dw3;
};

// Gen4 EU Opcodes
constexpr uint32_t kEuOpMov  = 0x01u;
constexpr uint32_t kEuOpSend = 0x31u;
constexpr uint32_t kEuOpAdd  = 0x40u;
constexpr uint32_t kEuOpMul  = 0x41u;
constexpr uint32_t kEuOpMac  = 0x48u;
constexpr uint32_t kEuOpDp4  = 0x54u;
constexpr uint32_t kEuOpDp3  = 0x56u;
constexpr uint32_t kEuOpLine = 0x59u;
constexpr uint32_t kEuOpPln  = 0x5Au;

// Gen4 Execution Sizes
constexpr uint32_t kEuExec4 = 2u << 21;
constexpr uint32_t kEuExec8 = 3u << 21;

// Gen4 Register Files & Data Types
constexpr uint32_t kEuFileGrf = 1u;
constexpr uint32_t kEuFileMrf = 2u;
constexpr uint32_t kEuFileImm = 3u;
constexpr uint32_t kEuTypeUd  = 0u;
constexpr uint32_t kEuTypeF   = 7u;

// Gen4 Shared Function IDs for SEND
constexpr uint32_t kSfidSampler  = 2u;
constexpr uint32_t kSfidDataPort = 5u;
constexpr uint32_t kSfidUrb      = 6u;

EuInst eu_op2(uint32_t op, uint32_t exec_sz,
              uint32_t dst_file, uint32_t dst_reg, uint32_t dst_type,
              uint32_t s0_file, uint32_t s0_reg, uint32_t s0_type,
              uint32_t s1_file, uint32_t s1_reg, uint32_t s1_type,
              uint32_t mask_ctl = 0u, bool neg_s1 = false, bool sat = false);

struct EuProg {
    EuInst insns[96]{};
    uint32_t count = 0u;
    bool overflow = false;
    void emit(const EuInst& ins) {
        if (count < 96u) insns[count++] = ins;
        else overflow = true;
    }
    // Emit Gen4.5 single-instruction `pln` or Gen4 `line` + `mac` pair for attribute interpolation.
    void emit_interp(I965Gen gen, uint32_t dst_file, uint32_t dst_reg, uint32_t coeff_grf, uint32_t xy_grf) {
        if (gen == I965Gen::kGen45) {
            emit(eu_op2(kEuOpPln, kEuExec8, dst_file, dst_reg, kEuTypeF,
                        kEuFileGrf, coeff_grf, kEuTypeF, kEuFileGrf, xy_grf, kEuTypeF));
        } else {
            // Gen4 (G965/GM965/G35): line acc0, coeff, x_deltas; mac dst, coeff+1, y_deltas
            emit(eu_op2(kEuOpLine, kEuExec8, kEuFileGrf, 30, kEuTypeF,
                        kEuFileGrf, coeff_grf, kEuTypeF, kEuFileGrf, xy_grf, kEuTypeF));
            emit(eu_op2(kEuOpMac,  kEuExec8, dst_file, dst_reg, kEuTypeF,
                        kEuFileGrf, coeff_grf, kEuTypeF, kEuFileGrf, xy_grf + 1u, kEuTypeF));
        }
    }
};

extern I965Dev g_i965;
extern const i2c::BitBangOps kI965GpioI2cOps;

uintptr_t i965_dma_va_base();
void i965_gpio_set_lines(void* ctx, bool sda_hi, bool scl_hi);
bool i965_gpio_get_sda(void* ctx);
bool i965_gpio_get_scl(void* ctx);
bool i965_probe_edid_gpio(const I965Dev* d, uintptr_t gpio_reg, EdidModeInfo* out);
[[maybe_unused]] bool i965_gtt_map_page(I965Dev* d, uint32_t page_idx, uint64_t phys_addr, bool valid);
uint32_t i965_gtt_count_valid_pages(const I965Dev* d, uint32_t max_pages);
uint32_t map_cmp_func(uint32_t f);
uint32_t map_stencil_op(uint32_t op);
uint32_t map_tex_format(uint8_t fmt);
EuInst eu_mov_imm_f(uint32_t exec_sz, uint32_t dst_file, uint32_t dst_reg, float val);
EuInst eu_send(uint32_t exec_sz, uint32_t dst_reg, uint32_t base_mrf,
               uint32_t target_sfid, uint32_t msg_len, uint32_t resp_len,
               uint32_t msg_desc, bool eot);
void write_kernel(I965Dev* d, uint32_t pool_off, const EuInst* prog, size_t count);
void emit_sf_barycentric_kernel(I965Dev* d, uint32_t pool_off, uint32_t num_attrs);
void i965_upload_eu_kernels(I965Dev* d);
void i965_compile_wm_kernel(I965Dev* d, uint32_t tex_count, uint32_t tex1_flags);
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
bool i965_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                       uint32_t w, uint32_t h, uint16_t z16);
bool i965_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                         uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t /*clear_mask*/);
void i965_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                          uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh);
void i965_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8);
void i965_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb);
void i965_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                         uint32_t sfail, uint32_t zfail, uint32_t zpass);
void i965_hw_set_z_format(FbDev* self, bool z24s8);
void i965_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                          uint8_t mip_levels, const uint32_t* mip_off);
void write_surface_state(I965Dev* d, uint32_t pool_off, uint32_t gtt_addr,
                         uint32_t w, uint32_t h, uint32_t pitch_bytes, uint32_t surf_fmt,
                         uint32_t mip_count);
void write_sampler_state(I965Dev* d, uint32_t pool_off, bool filter_linear, bool mip_en,
                         bool clamp_u, bool clamp_v, bool mirror_u, bool mirror_v);
void i965_build_pipeline_states(I965Dev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex_count, uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags);
void i965_emit_3d_pipeline(I965Dev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t tex_count, uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                           uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                           uint32_t tex1_flags, uint32_t vb_off, uint32_t vtx_stride_bytes);
uint32_t i965_alloc_vb(I965Dev* d, uint32_t bytes, volatile uint32_t** out_cpu);
void i965_emit_3d_primitive(I965Dev* d, uint32_t vtx_count);
bool i965_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t z_vram_off, bool z_write,
                              int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                              int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                              int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2);
bool i965_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                          int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                          int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2);
bool i965_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                           const abi::GpuTexVertex3dZ* verts, uint32_t tri_count);
bool i965_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags,
                                const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count);
bool i965_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuWarpVtx1F* verts, uint32_t tri_count);
bool i965_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuWarpVtx2F* verts, uint32_t tri_count);
bool i965_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const uint32_t* pixels);
bool i965_map_tgsi_reg(const TgsiReg& reg, uint32_t* out_file, uint32_t* out_grf);
bool i965_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                           const char* tgsi, size_t len);
bool i965_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id);
const char* i965_chip_name(uint16_t dev_id, I965Gen* out_gen);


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
