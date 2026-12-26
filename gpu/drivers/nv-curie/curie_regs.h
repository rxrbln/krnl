// NVIDIA GeForce FX (NV30, Rankine) to GeForce 7 (NV40, Curie): registers, instance memory, objects and classes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Register names follow envytools rnndb and nouveau dispnv04/nvreg.h; the channel 0 setup without context switches
// follows xf86-video-nv 2.1.24 nv_hw.c NVLoadStateExt.

#pragma once

#include "drivers/nv-common/nv04_chan.h"

namespace fb::curie {

using namespace nv04; // channel 0, its push buffer and the 2D objects

// PMC, PBUS, PFB
constexpr uint32_t kPmcUnits = 0x001540;         // enabled vertex and pixel units
constexpr uint32_t kPbusPowerCtrl2 = 0x001588;
constexpr uint32_t kPfbCfg0 = 0x100200, kPfbCfg1 = 0x100204;

// PCRTC of head A
constexpr uint32_t kPcrtcConfig = 0x600804, kPcrtcGpioExt = 0x60081c, kPcrtc830 = 0x600830, kPcrtc834 = 0x600834;
constexpr uint32_t kPcrtc850 = 0x600850, kPcrtcEngineCtrl = 0x600860;
constexpr uint32_t kCrtcCfgStartHsync10 = 2;                        // NV10_PCRTC_CONFIG_START_ADDRESS_HSYNC
constexpr uint32_t kCrtcFselI2c = 1u << 4;
constexpr uint32_t kCursorCfg = 4u << 24 | 1u << 16 | 1u << 12 | 1u << 8; // 64 lines, 64 pixels, 32 bpp, in video memory

// PVIDEO, stopped while the mode changes
constexpr uint32_t kPvideoStop = 0x008704, kPvideoIntrEn = 0x008140, kPvideoOffset = 0x008900, kPvideoLimit = 0x008908;
constexpr uint32_t kPvideoUvLimit = 0x008918;

// PRAMDAC of head A
constexpr uint32_t kRamdacCursorPos = 0x680300, kRamdacCursync = 0x680404, kRamdacVpll2 = 0x680520, kRamdacSelClk = 0x680524;
constexpr uint32_t kRamdacVpllB = 0x680578, kRamdac580 = 0x680580;
constexpr uint32_t kRamdacTestCtrl = 0x680608, kRamdac630 = 0x680630, kRamdac634 = 0x680634, kRamdacTvSetup = 0x680700;
constexpr uint32_t kRamdacFpVert = 0x680800, kRamdacFpHoriz = 0x680820; // display end, total, CRTC, sync start/end, valid start/end
constexpr uint32_t kRamdacFpDither = 0x68083c, kRamdacFpTgCtrl = 0x680848, kRamdacFpMargin = 0x68084c;
constexpr uint32_t kRamdacFpDebug0 = 0x680880, kRamdacFpDebug1 = 0x680884, kRamdacFpDebug2 = 0x680888;
constexpr uint32_t kRamdacFpTmdsCtrl = 0x6808b0, kRamdacFpTmdsData = 0x6808b4;
constexpr uint32_t kRamdac8c0 = 0x6808c0, kRamdac900 = 0x680900, kRamdacA20 = 0x680a20, kRamdacA24 = 0x680a24, kRamdacA34 = 0x680a34;
constexpr uint32_t kPllSelUseVpll2 = 4, kPllSelProgMpll = 0x100, kPllSelProgNvpll = 0x400; // NV_PRAMDAC_PLL_COEFF_SELECT
constexpr uint32_t kPllSelVpll1 = 0x10000200, kPllSelVpll2 = 0x20000800, kPllSelTv = 0x000f0000; // PLLSEL_*_MASK
constexpr uint32_t kGenBpc8 = 1u << 20, kGenVgaState = 1u << 8, kGenPixmix = 3u << 4, kGenAltMode = 1u << 12, kGenPipeLong = 2u << 28;
constexpr uint32_t kTgVsyncPos = 1, kTgHsyncPos = 1u << 4, kTgModeScale = 0, kTgModeCenter = 1u << 8, kTgModeNative = 2u << 8;
constexpr uint32_t kTgReadProg = 1u << 20, kTgWidth12 = 1u << 24, kTgDispenPos = 1u << 28;
constexpr uint32_t kFpDbgXscale = 1, kFpDbgYscale = 1u << 4, kFpDbgTmds = 8u << 4, kFpDbgXbilinear = 1u << 8, kFpDbgYbilinear = 1u << 12;
constexpr uint32_t kFpDbgXround = 1u << 20, kFpDbgYround = 1u << 24, kFpDbgPwrdownFpclk = 1u << 28;

// PGRAPH beyond the NV04 ones
constexpr uint32_t kGrDebug4 = 0x400090, kGrCtxCtl = 0x400144, kGrState = 0x400714, kGrSurface = 0x400710;
constexpr uint32_t kGrLimitViolPix = 0x400610, kGrBetaAnd = 0x400608, kGrPatternShape = 0x400810;
constexpr uint32_t kGrRdiIndex = 0x400750, kGrRdiData = 0x400754;

// PGRAPH context (nouveau gr/regs.h): NV4x context program and its transfers, NV3x context table and transfers
constexpr uint32_t kGrCpStat = 0x400300, kGrCpXfer = 0x400304, kGrCpIp = 0x400308, kGrCpFlags = 0x400310;
constexpr uint32_t kGrCpIndex = 0x400324, kGrCpData = 0x400328, kGrCtxCur = 0x40032c, kGrCtxNext = 0x400330;
constexpr uint32_t kGrCpXferCtx = 1, kGrCpFlagLoad = 0x40, kGrCtxLoaded = 0x01000000;
constexpr uint32_t kGrCtxTable = 0x400780, kGrCtxPointer = 0x400784, kGrCtxXfer = 0x400788, kGrCtxXferLoad = 1;
constexpr uint32_t kFifoGrCtx = 0x0032e0; // CACHE1 GRCTX_INST of NV4x: the context PGRAPH has to hold
// Instance memory of the context: the NV3x table of 32 channels, the image (NV40 174324 bytes at most)
constexpr uint32_t kGrCtxTableInst = 0x1f000, kGrCtxInst = 0x20000;

// Instance memory: the top of video memory is kept for it, enough for both layouts of the window
constexpr uint32_t kRaminTop = 1u << 20;

// Objects: handle kHandle + index; NV40 objects are 32 bytes, NV30 ones 16 (xf86-video-nv)
// 3D: the engine object, DMA objects of video memory and of the semaphores; the 2D ones need none
enum Obj : uint32_t { kObjSurf2d, kObjRop, kObjPattern, kObjClip, kObjBlit, kObjGdi, kObjCount, kObjVram = kObjCount, kObjPush, kObj3d, kObjDma3d, kObjSem, kObjQuery, kObjAll };
constexpr uint32_t kHandle = 0x80000010;
constexpr uint32_t kCtxGraph04 = 0x00010000; // RAMHT context word of NV30: valid, PGRAPH, instance
constexpr uint32_t kCtxGraph40 = 0x00100000; // NV40: PGRAPH in bits 20-22, channel 0, no valid bit
constexpr uint32_t kObjFlags30 = 0x01008000; // valid, operation ROP_AND
constexpr uint32_t kObjFlags40 = 0x02080000;
constexpr uint32_t kDmaInMemory = 0x3d;      // DMA object class of nouveau's DMA objects (usernv04.c)

// 2D classes of NV30 and NV40 (envytools rnndb graph/nv04-2d etc.)
constexpr uint32_t kClsBlitSync = 0x9f; // image blit with the vsync wait of NV11 and later

// Push buffer and the driver areas below the instance memory
constexpr uint32_t kPushBytes = 256u << 10;
constexpr uint32_t kCursorBytes = 64 * 64 * 4;
constexpr uint32_t kSemBytes = 4096, kFpArenaBytes = 256u << 10; // 3D semaphores, fragment programs of draws
constexpr uint32_t kQueryBytes = 4096;                            // occlusion query reports, 16 bytes each
constexpr uint32_t kFetch = 0x000f0078;  // CACHE1 DMA fetch: trigger at 128 bytes, 15 requests (xf86-video-nv)
constexpr uint32_t kPush1Dma30 = 0x100, kPush1Dma40 = 0x10000;

} // namespace fb::curie
