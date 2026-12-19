// AMD Radeon R600 / R700 (HD 2000 / 3000 / 4000 TeraScale 1) 2D/3D GPU & AVIVO KMS driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/drm.h"
#include "drivers/common/gpu_util.h"
#include "drivers/common/pm4.h"
#include "drivers/fb_drv.h"

// Native AMD R600 / R700 (R600, RV610, RV630, RV670, RV620, RV635, RS780, RS880,
// RV770, RV730, RV710, RV740) driver:
// - AVIVO Display / KMS (D1CRTC / D1GRPH / D1CUR / P1PLL) + 64x64 ARGB8888 HW Cursor
// - CP PM4 Ring Buffer (32 KiB) + DMA WB/EOP Fence + SURFACE_SYNC + GRBM_SOFT_RESET
// - R600 / R700 VLIW5 Shader ISA Encoder (CF, ALU, VTX, TEX) + TGSI Fragment Compiler
// - 2D Acceleration via 3D-blitter quads (fill, blit, 1bpp mono blit, Z16/Z24S8 clears)
// - Full 3D Pipeline (CB, DB, PA/SC, SPI, SQ, Texture/Sampler constants, dirty-state cache)
//
// BAR0 = linear VRAM aperture (mapped write-combining, driver uses up to 32 MiB).
// BAR2 = 64 KiB MMIO register aperture (0x0000..0xFFFF).


#pragma once

namespace fb::r600 {


// --- Chipset Family ---
enum class R600Gen : uint8_t {
    kR600 = 0, // R600, RV610, RV630, RV670, RV620, RV635, RS780, RS880
    kR700 = 1, // RV770, RV730, RV710, RV740
};

// --- MMIO Register Offsets (BAR2) ---
// Memory Controller & Reset
constexpr uintptr_t kRegVgaRenderControl     = 0x0300;
constexpr uintptr_t kRegD1VgaControl         = 0x0330;
constexpr uintptr_t kRegP1PllCntl            = 0x0400;
constexpr uintptr_t kRegP1PllFbDiv           = 0x0418;
constexpr uintptr_t kRegP1PllRefDiv          = 0x041C;
constexpr uintptr_t kRegP1PllPostDiv         = 0x0420;
constexpr uintptr_t kRegR700McVmFbLocation   = 0x2024;
constexpr uintptr_t kRegR600McVmFbLocation   = 0x2180;

// AVIVO D1CRTC / D1GRPH / D1CUR Display Engine
constexpr uintptr_t kRegD1CrtcHTotal         = 0x6000;
constexpr uintptr_t kRegD1CrtcHBlankStartEnd = 0x6004;
constexpr uintptr_t kRegD1CrtcHSyncA         = 0x6008;
constexpr uintptr_t kRegD1CrtcHSyncACntl     = 0x600C;
constexpr uintptr_t kRegD1CrtcVTotal         = 0x6020;
constexpr uintptr_t kRegD1CrtcVBlankStartEnd = 0x6024;
constexpr uintptr_t kRegD1CrtcVSyncA         = 0x6028;
constexpr uintptr_t kRegD1CrtcVSyncACntl     = 0x602C;
constexpr uintptr_t kRegD1CrtcControl        = 0x6080;
constexpr uintptr_t kRegD1CrtcBlankControl   = 0x6084;
constexpr uintptr_t kRegD1CrtcInterlaceCntl  = 0x6088;
constexpr uintptr_t kRegD1CrtcUpdateLock     = 0x60E0;

constexpr uintptr_t kRegD1GrphEnable         = 0x6100;
constexpr uintptr_t kRegD1GrphControl        = 0x6104;
constexpr uintptr_t kRegD1GrphPrimaryAddr    = 0x6110;
constexpr uintptr_t kRegD1GrphSecondaryAddr  = 0x6118;
constexpr uintptr_t kRegD1GrphPitch          = 0x6120;
constexpr uintptr_t kRegD1GrphSurfOffX       = 0x6124;
constexpr uintptr_t kRegD1GrphSurfOffY       = 0x6128;
constexpr uintptr_t kRegD1GrphXStart         = 0x612C;
constexpr uintptr_t kRegD1GrphYStart         = 0x6130;
constexpr uintptr_t kRegD1GrphXEnd           = 0x6134;
constexpr uintptr_t kRegD1GrphYEnd           = 0x6138;
constexpr uintptr_t kRegD1GrphUpdate         = 0x6144;
constexpr uintptr_t kRegD1GrphFlipControl    = 0x6148;

constexpr uintptr_t kRegD1CurControl         = 0x6400;
constexpr uintptr_t kRegD1CurSurfaceAddr     = 0x6408;
constexpr uintptr_t kRegD1CurSize            = 0x6410;
constexpr uintptr_t kRegD1CurPosition        = 0x6414;
constexpr uintptr_t kRegD1CurHotSpot         = 0x6418;
constexpr uintptr_t kRegD1CurUpdate          = 0x6424;

constexpr uintptr_t kRegD1ModeDesktopSize    = 0x6530;
constexpr uintptr_t kRegD1ModeViewportStart  = 0x6580;
constexpr uintptr_t kRegD1ModeViewportSize   = 0x6584;

// GRBM & Command Processor (CP)
constexpr uintptr_t kRegGrbmStatus           = 0x8010;
constexpr uintptr_t kRegGrbmSoftReset        = 0x8020;
constexpr uintptr_t kRegCpMeCntl             = 0x86D8;
constexpr uintptr_t kRegCpQueueThresholds    = 0x8760;
constexpr uintptr_t kRegCpRbBase             = 0xC100;
constexpr uintptr_t kRegCpRbCntl             = 0xC104;
constexpr uintptr_t kRegCpRbRptrWr           = 0xC108;
constexpr uintptr_t kRegCpRbRptrAddr         = 0xC10C;
constexpr uintptr_t kRegCpRbRptrAddrHi       = 0xC110;
constexpr uintptr_t kRegCpRbRptr             = 0xC114;
constexpr uintptr_t kRegCpRbWptr             = 0xC118;
constexpr uintptr_t kRegCpIntCntl            = 0xC124;
constexpr uintptr_t kRegCpIntStatus          = 0xC128;

// Config Registers (SET_CONFIG_REG base 0x08000)
constexpr uint32_t kCfgVgtPrimitiveType      = 0x08958u;
constexpr uint32_t kCfgSqConfig              = 0x08C00u;
constexpr uint32_t kCfgSqGprResMgmt1         = 0x08C04u;
constexpr uint32_t kCfgSqGprResMgmt2         = 0x08C08u;
constexpr uint32_t kCfgSqThreadResMgmt       = 0x08C0Cu;
constexpr uint32_t kCfgSqStackResMgmt1       = 0x08C10u;
constexpr uint32_t kCfgSqStackResMgmt2       = 0x08C14u;
constexpr uint32_t kCfgSpiConfigCntl         = 0x09100u;

// Context Registers (SET_CONTEXT_REG base 0x28000)
constexpr uint32_t kCtxDbDepthSize           = 0x28000u;
constexpr uint32_t kCtxDbDepthView           = 0x28004u;
constexpr uint32_t kCtxDbDepthBase           = 0x2800Cu;
constexpr uint32_t kCtxDbDepthInfo           = 0x28010u;
constexpr uint32_t kCtxDbStencilClear        = 0x28028u;
constexpr uint32_t kCtxDbDepthClear          = 0x2802Cu;
constexpr uint32_t kCtxPaScScreenScissorTl   = 0x28030u;
constexpr uint32_t kCtxPaScScreenScissorBr   = 0x28034u;
constexpr uint32_t kCtxCbColor0Base          = 0x28040u;
constexpr uint32_t kCtxCbColor0Size          = 0x28060u;
constexpr uint32_t kCtxCbColor0View          = 0x28080u;
constexpr uint32_t kCtxCbColor0Info          = 0x280A0u;
constexpr uint32_t kCtxCbColor0Tile          = 0x280C0u;
constexpr uint32_t kCtxCbColor0Frag          = 0x280E0u;
constexpr uint32_t kCtxCbColor0Mask          = 0x28100u;
constexpr uint32_t kCtxPaScWindowOffset      = 0x28200u;
constexpr uint32_t kCtxPaScWindowScissorTl   = 0x28204u;
constexpr uint32_t kCtxPaScWindowScissorBr   = 0x28208u;
constexpr uint32_t kCtxCbTargetMask          = 0x28238u;
constexpr uint32_t kCtxCbShaderMask          = 0x2823Cu;
constexpr uint32_t kCtxPaScGenericScissorTl  = 0x28240u;
constexpr uint32_t kCtxPaScGenericScissorBr  = 0x28244u;
constexpr uint32_t kCtxPaScVportScissor0Tl   = 0x28250u;
constexpr uint32_t kCtxPaScVportScissor0Br   = 0x28254u;
constexpr uint32_t kCtxPaScVportZmin0        = 0x282D0u;
constexpr uint32_t kCtxPaScVportZmax0        = 0x282D4u;
constexpr uint32_t kCtxSxAlphaTestControl    = 0x28410u;
constexpr uint32_t kCtxDbStencilRefMask      = 0x28430u;
constexpr uint32_t kCtxDbStencilRefMaskBf    = 0x28434u;
constexpr uint32_t kCtxSxAlphaRef            = 0x28438u;
constexpr uint32_t kCtxPaClVportXscale0      = 0x2843Cu;
constexpr uint32_t kCtxPaClVportXoffset0     = 0x28440u;
constexpr uint32_t kCtxPaClVportYscale0      = 0x28444u;
constexpr uint32_t kCtxPaClVportYoffset0     = 0x28448u;
constexpr uint32_t kCtxPaClVportZscale0      = 0x2844Cu;
constexpr uint32_t kCtxPaClVportZoffset0     = 0x28450u;
constexpr uint32_t kCtxSpiVsOutId0           = 0x28614u;
constexpr uint32_t kCtxSpiPsInputCntl0       = 0x28644u;
constexpr uint32_t kCtxSpiVsOutConfig        = 0x286C4u;
constexpr uint32_t kCtxSpiPsInControl0       = 0x286CCu;
constexpr uint32_t kCtxSpiPsInControl1       = 0x286D0u;
constexpr uint32_t kCtxSpiInputZ             = 0x286D8u;
constexpr uint32_t kCtxCbBlend0Control       = 0x28780u;
constexpr uint32_t kCtxDbDepthControl        = 0x28800u;
constexpr uint32_t kCtxCbColorControl        = 0x28808u;
constexpr uint32_t kCtxPaClClipCntl          = 0x28810u;
constexpr uint32_t kCtxPaSuScModeCntl        = 0x28814u;
constexpr uint32_t kCtxPaClVteCntl           = 0x28818u;
constexpr uint32_t kCtxSqPgmStartPs          = 0x28840u;
constexpr uint32_t kCtxSqPgmResourcesPs      = 0x28850u;
constexpr uint32_t kCtxSqPgmExportsPs        = 0x28854u;
constexpr uint32_t kCtxSqPgmStartVs          = 0x28858u;
constexpr uint32_t kCtxSqPgmResourcesVs      = 0x28868u;
constexpr uint32_t kCtxSqPgmStartFs          = 0x28894u;
constexpr uint32_t kCtxVgtMaxVtxIndx         = 0x28400u;
constexpr uint32_t kCtxVgtMinVtxIndx         = 0x28404u;
constexpr uint32_t kCtxPaSuVtxCntl           = 0x28C08u;

// ALU Constant Registers (PS constants start at 0x30000)
constexpr uint32_t kAluConstPs0              = 0x30000u;

// SURFACE_SYNC coherency bits
constexpr uint32_t kCoherTcActionEna         = 1u << 23;
constexpr uint32_t kCoherVcActionEna         = 1u << 24;
constexpr uint32_t kCoherCbActionEna         = 1u << 25;
constexpr uint32_t kCoherDbActionEna         = 1u << 26;
constexpr uint32_t kCoherShActionEna         = 1u << 27;
constexpr uint32_t kCoherCb0DestBaseEna      = 1u << 6;
constexpr uint32_t kCoherDbDestBaseEna       = 1u << 14;
constexpr uint32_t kCoherAll                 = kCoherTcActionEna | kCoherVcActionEna |
                                               kCoherCbActionEna | kCoherDbActionEna |
                                               kCoherShActionEna | kCoherCb0DestBaseEna |
                                               kCoherDbDestBaseEna;

// GRBM_SOFT_RESET bits
constexpr uint32_t kSoftResetAll             = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) |
                                               (1u << 4) | (1u << 5) | (1u << 6) | (1u << 7) |
                                               (1u << 8) | (1u << 9) | (1u << 11) | (1u << 12);

// CP_INT_CNTL / STATUS
constexpr uint32_t kCpIntTimeStamp           = 1u << 26;

// EOP Event Types
constexpr uint32_t kEventCacheFlushAndInv    = 22u;
constexpr uint32_t kEventIdxEop              = 5u;

// VGT Primitive Types
constexpr uint32_t kVgtPrimTriList           = 4u;
constexpr uint32_t kVgtPrimRectList          = 17u;

// R600 Surface / Texture Data Formats
constexpr uint32_t kFmt8_8_8_8               = 26u; // ARGB8888 / BGRA8888
constexpr uint32_t kFmt5_6_5                 = 8u;  // RGB565
constexpr uint32_t kFmt4_4_4_4               = 10u; // ARGB4444
constexpr uint32_t kFmt1_5_5_5               = 9u;  // ARGB1555
constexpr uint32_t kFmt32_32_Float           = 29u; // RG32F
constexpr uint32_t kFmt32_32_32_32_Float     = 34u; // RGBA32F
constexpr uint32_t kDepthFmt16               = 1u;  // DEPTH_16
constexpr uint32_t kDepthFmt8_24             = 3u;  // DEPTH_8_24 (24-bit Z + 8-bit S)

// R600 Compare Functions (0=NEVER, 1=LESS, 2=EQUAL, 3=LEQUAL, 4=GREATER, 5=NOTEQUAL, 6=GEQUAL, 7=ALWAYS)
constexpr uint32_t kR600CmpNever             = 0u;
constexpr uint32_t kR600CmpLess              = 1u;
constexpr uint32_t kR600CmpEqual             = 2u;
constexpr uint32_t kR600CmpLEqual            = 3u;
constexpr uint32_t kR600CmpGreater           = 4u;
constexpr uint32_t kR600CmpNotEqual          = 5u;
constexpr uint32_t kR600CmpGEqual            = 6u;
constexpr uint32_t kR600CmpAlways            = 7u;

// R600 Blend Factors
constexpr uint32_t kR600BlendZero            = 0u;
constexpr uint32_t kR600BlendOne             = 1u;
constexpr uint32_t kR600BlendSrcColor        = 2u;
constexpr uint32_t kR600BlendOneMinusSrcCol  = 3u;
constexpr uint32_t kR600BlendSrcAlpha        = 4u;
constexpr uint32_t kR600BlendOneMinusSrcA    = 5u;
constexpr uint32_t kR600BlendDstAlpha        = 6u;
constexpr uint32_t kR600BlendOneMinusDstA    = 7u;
constexpr uint32_t kR600BlendDstColor        = 8u;
constexpr uint32_t kR600BlendOneMinusDstCol  = 9u;

// R600 Stencil Ops
constexpr uint32_t kR600StencilKeep          = 0u;
constexpr uint32_t kR600StencilZero          = 1u;
constexpr uint32_t kR600StencilReplace       = 2u;
constexpr uint32_t kR600StencilIncrClamp     = 3u;
constexpr uint32_t kR600StencilDecrClamp     = 4u;
constexpr uint32_t kR600StencilInvert        = 5u;
constexpr uint32_t kR600StencilIncrWrap      = 6u;
constexpr uint32_t kR600StencilDecrWrap      = 7u;

// --- VRAM Reserved Tail Layout (top 512 KiB of mapped VRAM) ---
// [tail + 0x00000 .. +0x20000): 128 KiB Dynamic Vertex Buffer Pool
// [tail + 0x20000 .. +0x40000): 128 KiB VLIW5 Shader Pool (256-byte aligned)
// [tail + 0x40000 .. +0x60000): 128 KiB Mono 1bpp Scratch Texture Buffer
// [tail + 0x60000 .. +0x68000):  32 KiB CP PM4 Ring Buffer (8192 dwords)
// [tail + 0x68000 .. +0x6C000):  16 KiB 64x64 ARGB8888 HW Cursor Surface
// [tail + 0x6C000 .. +0x70000):  16 KiB Fallback WB/Fence Scratch Page
constexpr uint32_t kTailReserveBytes = 512u * 1024u;
constexpr uint32_t kVbPoolOffRel     = 0x00000u;
constexpr uint32_t kVbPoolBytes      = 128u * 1024u;
constexpr uint32_t kShaderPoolOffRel = 0x20000u;
constexpr uint32_t kMonoScratchRel   = 0x40000u;
constexpr uint32_t kMonoScratchBytes = 128u * 1024u;
constexpr uint32_t kRingOffRel       = 0x60000u;
constexpr uint32_t kRingBytes        = 32u * 1024u;
constexpr uint32_t kRingDwords       = kRingBytes >> 2;
constexpr uint32_t kRingMaskDw       = kRingDwords - 1u;
constexpr uint32_t kCursorOffRel     = 0x68000u;
constexpr uint32_t kWbFallbackRel    = 0x6C000u;

// Shader Pool Internal Offsets (all 256-byte aligned for SQ_PGM_START_*)
constexpr uint32_t kShFsGouraud      = 0x0000u;
constexpr uint32_t kShFsTex1         = 0x0200u;
constexpr uint32_t kShFsTex2         = 0x0400u;
constexpr uint32_t kShVsPass         = 0x0600u;
constexpr uint32_t kShPsSolid        = 0x0800u;
constexpr uint32_t kShPsBlit2d       = 0x0A00u;
constexpr uint32_t kShPsDyn3d        = 0x0C00u; // 2 KiB dynamic 3D PS
constexpr uint32_t kShPsTgsiBase     = 0x2000u; // 16 x 2 KiB compiled TGSI PS
constexpr uint32_t kShPsTgsiStride   = 0x0800u;
constexpr size_t   kMaxR600Shaders   = 16u;

// DMA allocation for CP writeback & EOP fence (16 KiB contiguous < 4 GiB)
constexpr uint32_t kDmaWbBytes       = 16384u;
constexpr uint32_t kWbRptrIdx        = 0u;
constexpr uint32_t kWbFenceIdx       = 16u;

struct R600Dev {
    FbDev        base{};
    uintptr_t    mmio = 0;
    abi::IoRing* ring = nullptr;
    R600Gen      gen = R600Gen::kR600;
    uint16_t     device_id = 0;
    uint32_t     irq = 0;
    bool         irq_claimed = false;
    bool         cp_ucode_loaded = false;

    // GPU MC VRAM base address
    uint64_t     vram_mc_base = 0;

    // Reserved VRAM tail offsets & CPU VAs
    uint32_t     vb_vram_off = 0;
    uintptr_t    vb_va = 0;
    uint32_t     vb_write_off = 0;
    uint32_t     shader_vram_off = 0;
    uintptr_t    shader_va = 0;
    uint32_t     mono_vram_off = 0;
    uintptr_t    mono_va = 0;
    uint32_t     ring_vram_off = 0;
    uintptr_t    ring_va = 0;
    uint32_t     cursor_vram_off = 0;
    uintptr_t    cursor_va = 0;

    // CP Writeback & Fence buffer (DMA or fallback VRAM)
    uintptr_t    wb_va = 0;
    uint64_t     wb_mc = 0;

    // CP Ring state
    uint32_t     ring_wptr = 0; // dword index
    uint32_t     fence_seq = 0;
    uint32_t     reset_count = 0;
    bool         ring_ready = false;
    bool         shaders_inited = false;
    bool         pipeline_inited = false;

    // Cursor state
    int32_t      cur_x = 0;
    int32_t      cur_y = 0;
    uint32_t     cur_hot_x = 0;
    uint32_t     cur_hot_y = 0;
    bool         cur_visible = false;

    // 3D pipeline state
    uint32_t     state_flags = 0;
    uint32_t     sc_x = 0, sc_y = 0, sc_w = 0, sc_h = 0;
    uint32_t     alpha_func = 4u; // GL_GREATER
    uint8_t      alpha_ref = 128u;
    bool         fog_enabled = false;
    uint32_t     fog_rgb = 0;
    uint32_t     stencil_func = 7u; // GL_ALWAYS
    uint8_t      stencil_ref = 0, stencil_mask = 0xFFu, stencil_writemask = 0xFFu;
    uint32_t     stencil_sfail = 0, stencil_zfail = 0, stencil_zpass = 0;
    bool         z24s8 = false;
    uint8_t      tex_fmt[2] = {0, 0};
    uint8_t      tex_mips[2] = {1, 1};
    uint32_t     tex_mip_off[2][4] = {{0, 0, 0, 0}, {0, 0, 0, 0}};

    // Dirty-state cache
    bool         state_dirty = true;
    uint32_t     last_ps_key = 0xFFFFFFFFu;
    uint32_t     last_dst_off = 0xFFFFFFFFu;
    uint32_t     last_z_off = 0xFFFFFFFFu;
    uint32_t     last_pitch = 0xFFFFFFFFu;
    uint32_t     last_tex_count = 0xFFFFFFFFu;
    uint32_t     last_tex0_off = 0xFFFFFFFFu;
    uint32_t     last_tex1_off = 0xFFFFFFFFu;
    uint32_t     last_fog_rgb = 0xFFFFFFFFu;

    // Custom TGSI fragment shaders
    uint32_t     shader_ids[kMaxR600Shaders]{};
    bool         shader_valid[kMaxR600Shaders]{};
    uint32_t     bound_fs_id = 0u;
};

// --- R600 / R700 VLIW5 Shader ISA Encoder ---
// Control Flow (CF) opcodes (bits 29:23 of CF_WORD1)
constexpr uint32_t kCfOpTex         = 0x01u;
constexpr uint32_t kCfOpVtx         = 0x02u;
constexpr uint32_t kCfOpAlu         = 0x08u;
constexpr uint32_t kCfOpCallFs      = 0x13u;
constexpr uint32_t kCfOpRet         = 0x15u;
constexpr uint32_t kCfOpExport      = 0x27u;
constexpr uint32_t kCfOpExportDone  = 0x28u;

// CF Export types
constexpr uint32_t kExportPixel     = 0u;
constexpr uint32_t kExportPos       = 1u;
constexpr uint32_t kExportParam     = 2u;

// ALU OP2 opcodes (bits 17:7 of ALU_WORD1_OP2)
constexpr uint32_t kAluOp2Add       = 0x00u;
constexpr uint32_t kAluOp2Mul       = 0x01u;
constexpr uint32_t kAluOp2Max       = 0x03u;
constexpr uint32_t kAluOp2Min       = 0x04u;
constexpr uint32_t kAluOp2KillGt    = 0x16u;
constexpr uint32_t kAluOp2Mov       = 0x19u;
constexpr uint32_t kAluOp2Dot4      = 0x50u;
constexpr uint32_t kAluOp2Rcp       = 0x60u;
constexpr uint32_t kAluOp2Rsq       = 0x66u;

// ALU OP3 opcodes (bits 17:13 of ALU_WORD1_OP3)
constexpr uint32_t kAluOp3MulAdd    = 0x10u;

// ALU special source selectors
constexpr uint32_t kAluSrcConstBase = 0x100u; // C0..C255
constexpr uint32_t kAluSrcZero      = 0xF8u;

struct R600Qword {
    uint32_t w0;
    uint32_t w1;
};

inline R600Qword cf_alu(uint32_t addr_qw, uint32_t count_qw);
inline R600Qword cf_vtx(uint32_t addr_qw, uint32_t count_fetch);
inline R600Qword cf_tex(uint32_t addr_qw, uint32_t count_tex);

// Assemble a structured R600/R700 VLIW5 program with CF header + ALU/VTX/TEX clauses.
struct R600ShaderProg {
    static constexpr uint32_t kMaxCf = 32u;
    static constexpr uint32_t kMaxClauseQw = 192u;

    R600Qword cf[kMaxCf]{};
    uint32_t  cf_count = 0u;
    // Track which CF entries reference clause offsets so we can patch ADDR after CF section size is known
    uint8_t   cf_patch_kind[kMaxCf]{}; // 0=none, 1=alu, 2=vtx/tex
    uint32_t  cf_rel_qw[kMaxCf]{};

    R600Qword clauses[kMaxClauseQw]{};
    uint32_t  clause_qw = 0u;

    void emit_cf(R600Qword q) {
        if (cf_count < kMaxCf) {
            cf_patch_kind[cf_count] = 0u;
            cf[cf_count++] = q;
        }
    }

    uint32_t begin_alu() { return clause_qw; }

    void emit_alu(R600Qword q) {
        if (clause_qw < kMaxClauseQw) clauses[clause_qw++] = q;
    }

    void end_alu(uint32_t start_qw) {
        if (clause_qw > start_qw && cf_count < kMaxCf) {
            cf_patch_kind[cf_count] = 1u;
            cf_rel_qw[cf_count] = start_qw;
            cf[cf_count++] = cf_alu(0u, clause_qw - start_qw);
        }
    }

    void emit_vtx_fetch(uint32_t buf_id, uint32_t src_gpr, uint32_t dst_gpr,
                        uint32_t offset_bytes, uint32_t data_fmt,
                        uint32_t sel_x, uint32_t sel_y, uint32_t sel_z, uint32_t sel_w) {
        // VTX fetch is 128-bit (2 qwords), must be 16-byte (even qword) aligned
        if ((clause_qw & 1u) != 0u) emit_alu({0u, 0u});
        if (clause_qw + 2u > kMaxClauseQw || cf_count >= kMaxCf) return;
        const uint32_t rel = clause_qw;
        // VTX_WORD0: VTX_INST=0 (FETCH), FETCH_TYPE=0 (VERTEX_DATA), BUFFER_ID[15:8], SRC_GPR[22:16]
        const uint32_t w0 = ((buf_id & 0xFFu) << 8) | ((src_gpr & 0x7Fu) << 16);
        // VTX_WORD1: DST_GPR[6:0], DST_SEL_X..W[20:9], USE_CONST_FIELDS=0, DATA_FORMAT[27:22]
        const uint32_t w1 = (dst_gpr & 0x7Fu) |
                            ((sel_x & 7u) << 9) | ((sel_y & 7u) << 12) |
                            ((sel_z & 7u) << 15) | ((sel_w & 7u) << 18) |
                            ((data_fmt & 0x3Fu) << 22);
        // VTX_WORD2: OFFSET[15:0]
        const uint32_t w2 = offset_bytes & 0xFFFFu;
        clauses[clause_qw++] = {w0, w1};
        clauses[clause_qw++] = {w2, 0u};

        cf_patch_kind[cf_count] = 2u;
        cf_rel_qw[cf_count] = rel;
        cf[cf_count++] = cf_vtx(0u, 1u);
    }

    void emit_tex_sample(uint32_t res_id, uint32_t samp_id, uint32_t src_gpr, uint32_t dst_gpr) {
        if ((clause_qw & 1u) != 0u) emit_alu({0u, 0u});
        if (clause_qw + 2u > kMaxClauseQw || cf_count >= kMaxCf) return;
        const uint32_t rel = clause_qw;
        // TEX_WORD0: TEX_INST=0x10 (SAMPLE), RESOURCE_ID[15:8], SRC_GPR[22:16]
        const uint32_t w0 = 0x10u | ((res_id & 0xFFu) << 8) | ((src_gpr & 0x7Fu) << 16);
        // TEX_WORD1: DST_GPR[6:0], DST_SEL_XYZW=0,1,2,3 (bits 9..20), COORD_TYPE_XY=1 (normalized, bits 21..22)
        const uint32_t w1 = (dst_gpr & 0x7Fu) |
                            (0u << 9) | (1u << 12) | (2u << 15) | (3u << 18) |
                            (1u << 21) | (1u << 22);
        // TEX_WORD2: SAMPLER_ID[19:15], SRC_SEL_XYZW=0,1,2,3 (bits 20..31)
        const uint32_t w2 = ((samp_id & 0x1Fu) << 15) |
                            (0u << 20) | (1u << 23) | (2u << 26) | (3u << 29);
        clauses[clause_qw++] = {w0, w1};
        clauses[clause_qw++] = {w2, 0u};

        cf_patch_kind[cf_count] = 2u;
        cf_rel_qw[cf_count] = rel;
        cf[cf_count++] = cf_tex(0u, 1u);
    }

    void upload(R600Dev* d, uint32_t pool_off) const {
        if (d->shader_va == 0) return;
        // Align clause base to even qword (16 bytes) after CF section
        const uint32_t clause_base_qw = (cf_count + 1u) & ~1u;
        auto* dst = reinterpret_cast<volatile uint32_t*>(d->shader_va + pool_off);
        for (uint32_t i = 0; i < cf_count; ++i) {
            R600Qword q = cf[i];
            if (cf_patch_kind[i] == 1u) {
                q.w0 = (clause_base_qw + cf_rel_qw[i]) & 0x3FFFFFu;
            } else if (cf_patch_kind[i] == 2u) {
                q.w0 = clause_base_qw + cf_rel_qw[i];
            }
            dst[i * 2u + 0u] = abi::cpu_to_le32(q.w0);
            dst[i * 2u + 1u] = abi::cpu_to_le32(q.w1);
        }
        for (uint32_t i = cf_count; i < clause_base_qw; ++i) {
            dst[i * 2u + 0u] = 0u;
            dst[i * 2u + 1u] = 0u;
        }
        for (uint32_t i = 0; i < clause_qw; ++i) {
            dst[(clause_base_qw + i) * 2u + 0u] = abi::cpu_to_le32(clauses[i].w0);
            dst[(clause_base_qw + i) * 2u + 1u] = abi::cpu_to_le32(clauses[i].w1);
        }
        asm volatile("" ::: "memory");
    }
};

extern R600Dev g_r600;

uintptr_t r600_dma_va_base();
void r600_build_fetch_shader(R600Dev* d, uint32_t pool_off, uint32_t tex_count);
void r600_build_pass_vs(R600Dev* d, uint32_t pool_off);
void r600_build_solid_ps(R600Dev* d, uint32_t pool_off);
void r600_build_blit2d_ps(R600Dev* d, uint32_t pool_off);
void r600_init_base_shaders(R600Dev* d);
void r600_compile_dyn_ps(R600Dev* d, uint32_t tex_count, uint32_t tex1_flags);
void r600_invalidate_cache(R600Dev* d);
bool r600_ring_init(R600Dev* d);
void r600_ring_reset(R600Dev* d);
bool r600_ring_wait_space(R600Dev* d, uint32_t dwords);
void r600_wait_idle(FbDev* self);
bool r600_set_pll(R600Dev* d, uint32_t dotclk_khz);
bool r600_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
bool r600_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool r600_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool r600_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
uint64_t r600_alloc_vb(R600Dev* d, uint32_t bytes, volatile uint32_t** out_cpu);
uint32_t r600_map_cmp(uint32_t f);
uint32_t r600_map_stencil_op(uint32_t op);
uint32_t r600_map_tex_fmt(uint8_t fmt);
void r600_emit_static_init(R600Dev* d);
void r600_emit_cb_surface(R600Dev* d, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t height_px);
void r600_emit_tex_unit(R600Dev* d, uint32_t unit, uint32_t tex_vram_off,
                        uint32_t tex_w, uint32_t tex_h, bool linear,
                        bool clamp_u, bool clamp_v, bool mirror_u, bool mirror_v, bool mipmap);
void r600_emit_vb_resource(R600Dev* d, uint64_t vb_mc, uint32_t vb_bytes, uint32_t stride);
void r600_emit_3d_state(R600Dev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                        uint32_t z_vram_off, bool z_write,
                        uint32_t tex_count,
                        uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                        uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                        uint32_t tex1_flags, uint64_t vb_mc, uint32_t vb_bytes, uint32_t stride);
void r600_emit_draw(R600Dev* d, uint32_t prim_type, uint32_t num_verts);
bool r600_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool r600_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool r600_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           uint32_t fg_rgb, uint32_t bg_rgb,
                           const uint8_t* bits, size_t bits_len);
bool r600_clear_depth_common(R600Dev* d, uint32_t z_vram_off, uint32_t pitch_px,
                             uint32_t w, uint32_t h, float z_val, uint8_t s_val,
                             bool is_z24s8, uint32_t clear_mask);
bool r600_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                       uint32_t w, uint32_t h, uint16_t z16);
bool r600_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                         uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t clear_mask);
void r600_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                          uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh);
void r600_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8);
void r600_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb);
void r600_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                         uint32_t sfail, uint32_t zfail, uint32_t zpass);
void r600_hw_set_z_format(FbDev* self, bool z24s8);
void r600_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                          uint8_t mip_levels, const uint32_t* mip_off);
bool r600_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t z_vram_off, bool z_write,
                              int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                              int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                              int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2);
bool r600_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                          int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                          int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2);
bool r600_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                           const abi::GpuTexVertex3dZ* verts, uint32_t tri_count);
bool r600_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags,
                                const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count);
bool r600_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuWarpVtx1F* verts, uint32_t tri_count);
bool r600_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuWarpVtx2F* verts, uint32_t tri_count);
bool r600_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const uint32_t* pixels);
bool r600_map_tgsi_reg(const TgsiReg& reg, uint32_t* out_sel);
bool r600_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                           const char* tgsi, size_t len);
bool r600_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id);
const char* r600_chip_name(uint16_t dev_id, R600Gen* out_gen);


inline uint32_t r32(const R600Dev* d, uintptr_t reg) { return mmio_r32(d->mmio, reg); }
inline void     w32(const R600Dev* d, uintptr_t reg, uint32_t v) { mmio_w32(d->mmio, reg, v); }

inline R600Qword cf_call_fs() {
    return {0u, (kCfOpCallFs << 23) | (1u << 31)};
}

inline R600Qword cf_ret() {
    return {0u, (kCfOpRet << 23) | (1u << 31)};
}

inline R600Qword cf_alu(uint32_t addr_qw, uint32_t count_qw) {
    // CF_ALU_WORD0: ADDR[21:0], CF_ALU_WORD1: COUNT[24:18] (count-1), CF_INST[29:26]=8, BARRIER=31
    const uint32_t cnt = (count_qw > 0u) ? (count_qw - 1u) : 0u;
    return {addr_qw & 0x3FFFFFu, ((cnt & 0x7Fu) << 18) | (kCfOpAlu << 26) | (1u << 31)};
}

inline R600Qword cf_vtx(uint32_t addr_qw, uint32_t count_fetch) {
    const uint32_t cnt = (count_fetch > 0u) ? (count_fetch - 1u) : 0u;
    return {addr_qw & 0xFFFFFFFFu, ((cnt & 0x7u) << 10) | (kCfOpVtx << 23) | (1u << 31)};
}

inline R600Qword cf_tex(uint32_t addr_qw, uint32_t count_tex) {
    const uint32_t cnt = (count_tex > 0u) ? (count_tex - 1u) : 0u;
    return {addr_qw & 0xFFFFFFFFu, ((cnt & 0x7u) << 10) | (kCfOpTex << 23) | (1u << 31)};
}

inline R600Qword cf_export(uint32_t type, uint32_t array_base, uint32_t rw_gpr,
                           bool done, bool eop) {
    const uint32_t op = done ? kCfOpExportDone : kCfOpExport;
    const uint32_t w0 = (array_base & 0x1FFFu) | ((type & 3u) << 13) | ((rw_gpr & 0x7Fu) << 15);
    // Swizzle XYZW = 0,1,2,3 in bits 0..11
    const uint32_t swiz = (0u << 0) | (1u << 3) | (2u << 6) | (3u << 9);
    const uint32_t w1 = swiz | (eop ? (1u << 21) : 0u) | (op << 23) | (1u << 31);
    return {w0, w1};
}

inline R600Qword alu_op2(uint32_t op, uint32_t dst_gpr, uint32_t dst_chan,
                         uint32_t src0_sel, uint32_t src0_chan, bool src0_neg,
                         uint32_t src1_sel, uint32_t src1_chan, bool src1_neg,
                         bool write_mask, bool clamp, bool last) {
    const uint32_t w0 = (src0_sel & 0x1FFu) |
                        ((src0_chan & 3u) << 10) |
                        (src0_neg ? (1u << 12) : 0u) |
                        ((src1_sel & 0x1FFu) << 13) |
                        ((src1_chan & 3u) << 23) |
                        (src1_neg ? (1u << 25) : 0u) |
                        (last ? (1u << 31) : 0u);
    const uint32_t w1 = (write_mask ? (1u << 4) : 0u) |
                        ((op & 0x7FFu) << 7) |
                        ((dst_gpr & 0x7Fu) << 21) |
                        ((dst_chan & 3u) << 29) |
                        (clamp ? (1u << 31) : 0u);
    return {w0, w1};
}

inline R600Qword alu_op3(uint32_t op, uint32_t dst_gpr, uint32_t dst_chan,
                         uint32_t src0_sel, uint32_t src0_chan, bool src0_neg,
                         uint32_t src1_sel, uint32_t src1_chan, bool src1_neg,
                         uint32_t src2_sel, uint32_t src2_chan, bool src2_neg,
                         bool clamp, bool last) {
    const uint32_t w0 = (src0_sel & 0x1FFu) |
                        ((src0_chan & 3u) << 10) |
                        (src0_neg ? (1u << 12) : 0u) |
                        ((src1_sel & 0x1FFu) << 13) |
                        ((src1_chan & 3u) << 23) |
                        (src1_neg ? (1u << 25) : 0u) |
                        (last ? (1u << 31) : 0u);
    const uint32_t w1 = (src2_sel & 0x1FFu) |
                        ((src2_chan & 3u) << 10) |
                        (src2_neg ? (1u << 12) : 0u) |
                        ((op & 0x1Fu) << 13) |
                        ((dst_gpr & 0x7Fu) << 21) |
                        ((dst_chan & 3u) << 29) |
                        (clamp ? (1u << 31) : 0u);
    return {w0, w1};
}

// --- CP PM4 Ring Buffer Management ---
inline void r600_ring_emit(R600Dev* d, uint32_t dw) {
    auto* ring_mem = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    ring_mem[d->ring_wptr & kRingMaskDw] = abi::cpu_to_le32(dw);
    d->ring_wptr = (d->ring_wptr + 1u) & kRingMaskDw;
}

inline void r600_ring_commit(R600Dev* d) {
    asm volatile("" ::: "memory");
    w32(d, kRegCpRbWptr, d->ring_wptr);
    (void)r32(d, kRegCpRbWptr);
}

} // namespace fb::r600
