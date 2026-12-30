// Vivante GC registers, front end opcodes and state addresses
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

// Numbers from the rnndb headers: Linux drivers/gpu/drm/etnaviv/{state_hi,state,cmdstream}.xml.h (L) and
// Mesa src/etnaviv/hw/{state_3d,common}.xml.h (M); each group names its lines.
namespace fb::viv {

// Host interface, L state_hi.xml.h:54-254
namespace hi {
constexpr uint32_t kClockControl = 0x0000;
constexpr uint32_t kClk3dDis = 1u << 0, kClk2dDis = 1u << 1, kFscaleCmdLoad = 1u << 9, kDisableDebugRegs = 1u << 11;
constexpr uint32_t kSoftReset = 1u << 12, kIdle3d = 1u << 16, kIdle2d = 1u << 17, kIsolateGpu = 1u << 19;
constexpr uint32_t fscale(uint32_t v) { return (v & 0x7fu) << 2; }
constexpr uint32_t kIdleState = 0x0004;
constexpr uint32_t kIdleFe = 1u << 0, kIdleDe = 1u << 1, kIdlePe = 1u << 2, kIdleSh = 1u << 3, kIdlePa = 1u << 4;
constexpr uint32_t kIdleSe = 1u << 5, kIdleRa = 1u << 6, kIdleTx = 1u << 7, kIdleAxiLp = 1u << 31;
constexpr uint32_t kAxiConfig = 0x0008;
constexpr uint32_t axi_cache(uint32_t aw, uint32_t ar) { return (aw & 0xfu) << 8 | (ar & 0xfu) << 12; }
constexpr uint32_t kAxiStatus = 0x000c;
constexpr uint32_t kIntrAck = 0x0010;
constexpr uint32_t kIntrMmuException = 1u << 30, kIntrAxiBusError = 1u << 31, kIntrEvents = 0x3fffffffu;
constexpr uint32_t kIntrEnable = 0x0014;
constexpr uint32_t kChipIdentity = 0x0018; // family 31:24, product 23:16, revision 15:12
constexpr uint32_t kChipFeature = 0x001c;
constexpr uint32_t kChipModel = 0x0020;
constexpr uint32_t kChipRev = 0x0024;
constexpr uint32_t kChipDate = 0x0028;
constexpr uint32_t kChipTime = 0x002c;
constexpr uint32_t kChipCustomerId = 0x0030;
constexpr uint32_t kChipMinorFeature0 = 0x0034;
constexpr uint32_t kChipSpecs = 0x0048;
constexpr uint32_t kChipMinorFeature1 = 0x0074;
constexpr uint32_t kChipSpecs2 = 0x0080;
constexpr uint32_t kChipMinorFeature2 = 0x0084;
constexpr uint32_t kChipMinorFeature3 = 0x0088;
constexpr uint32_t kChipSpecs3 = 0x008c;
constexpr uint32_t kChipMinorFeature4 = 0x0094;
constexpr uint32_t kChipSpecs4 = 0x009c;
constexpr uint32_t kChipMinorFeature5 = 0x00a0;
constexpr uint32_t kChipProductId = 0x00a8;
constexpr uint32_t kChipEcoId = 0x00e8;
} // namespace hi

// Power management, L state_hi.xml.h:256-304 (GC300 before 2.0 has them 0x100 higher, L etnaviv_gpu.h:187-195)
namespace pm {
constexpr uint32_t kPowerControls = 0x0100;
constexpr uint32_t kEnableModuleClockGating = 1u << 0, kDisableStallGating = 1u << 1;
constexpr uint32_t kModuleControls = 0x0104;
constexpr uint32_t kNoGatingPe = 1u << 2, kNoGatingPa = 1u << 4, kNoGatingSe = 1u << 5, kNoGatingRa = 1u << 6;
constexpr uint32_t kNoGatingTx = 1u << 7, kNoGatingRaEz = 1u << 16, kNoGatingRaHz = 1u << 17;
constexpr uint32_t kPulseEater = 0x010c;
constexpr uint32_t kPulseEaterBase = 0x01590880u; // L etnaviv_gpu.c:750 (from the vendor driver)
} // namespace pm

// MMU version 2, L state_hi.xml.h:306-406
namespace mmu2 {
constexpr uint32_t kSafeAddress = 0x0180;
constexpr uint32_t kConfiguration = 0x0184;
constexpr uint32_t kMode4K = 0, kModeMask = 1u << 3, kFlush = 1u << 4, kAddressMask = 0xfffffc00u;
constexpr uint32_t kStatus = 0x0188; // exception of unit n in bits 4n+3:4n
constexpr uint32_t kControl = 0x018c;
constexpr uint32_t kEnable = 1u << 0;
constexpr uint32_t exception_addr(uint32_t i) { return 0x0190 + 4 * i; }
constexpr uint32_t kSecControl = 0x0388;
constexpr uint32_t kAhbControl = 0x03a8;
// PTE bits, L etnaviv_iommu_v2.c:21-29
constexpr uint32_t kPtePresent = 1u << 0, kPteException = 1u << 1, kPteWritable = 1u << 2;
} // namespace mmu2

// Memory controller, L state_hi.xml.h:408-480
namespace mc {
constexpr uint32_t kMmuFePageTable = 0x0400, kMmuTxPageTable = 0x0404, kMmuPePageTable = 0x0408;
constexpr uint32_t kMmuPezPageTable = 0x040c, kMmuRaPageTable = 0x0410;
constexpr uint32_t kDebugMemory = 0x0414;
constexpr uint32_t kBaseRa = 0x0418, kBaseFe = 0x041c, kBaseTx = 0x0420, kBasePez = 0x0424, kBasePe = 0x0428;
constexpr uint32_t kBusConfig = 0x0480;
} // namespace mc

// Front end registers, L state.xml.h:119-187
namespace fe {
constexpr uint32_t kCommandAddress = 0x0654;
constexpr uint32_t kCommandControl = 0x0658; // prefetch in 64-bit words 15:0
constexpr uint32_t kCommandEnable = 1u << 16;
constexpr uint32_t kDmaStatus = 0x065c;
constexpr uint32_t kDmaDebugState = 0x0660;
constexpr uint32_t kDmaAddress = 0x0664;
constexpr uint32_t kDmaLow = 0x0668;
constexpr uint32_t kDmaHigh = 0x066c;
} // namespace fe

// Front end opcodes, L cmdstream.xml.h:44-271: bits 31:27 of the first word, commands start on 64-bit words
namespace op {
constexpr uint32_t kLoadState = 1, kEnd = 2, kNop = 3, kDraw2d = 4, kDrawPrimitives = 5, kDrawIndexed = 6;
constexpr uint32_t kWait = 7, kLink = 8, kStall = 9, kCall = 10, kReturn = 11, kDrawInstanced = 12, kChipSelect = 13;
constexpr uint32_t header(uint32_t o) { return o << 27; }
constexpr uint32_t of(uint32_t word) { return word >> 27; }
// LOAD_STATE: fixp 26, count 25:16 (0 means 1024), state word index 15:0
constexpr uint32_t kFixp = 1u << 26;
constexpr uint32_t load_state(uint32_t reg, uint32_t count) {
    return header(kLoadState) | (count & 0x3ffu) << 16 | (reg >> 2 & 0xffffu);
}
constexpr uint32_t kEndEventEnable = 1u << 8; // END with event id 4:0
} // namespace op

// Sync recipients of semaphores and stalls, M common.xml.h:45-49
namespace sync {
constexpr uint32_t kFe = 1, kRa = 5, kPe = 7, kDe = 11, kBlt = 16;
constexpr uint32_t token(uint32_t from, uint32_t to) { return (from & 0x1fu) | (to & 0x1fu) << 8; }
} // namespace sync

// Global states, L state.xml.h:250-296
namespace gl {
constexpr uint32_t kPipeSelect = 0x3800; // 0: 3D, 1: 2D
constexpr uint32_t kEvent = 0x3804;      // id 4:0
constexpr uint32_t kEventFromFe = 1u << 5, kEventFromPe = 1u << 6, kEventFromBlt = 1u << 7;
constexpr uint32_t kSemaphoreToken = 0x3808;
constexpr uint32_t kFlushCache = 0x380c;
constexpr uint32_t kFlushDepth = 1u << 0, kFlushColor = 1u << 1, kFlushTexture = 1u << 2, kFlushPe2d = 1u << 3;
constexpr uint32_t kFlushTextureVs = 1u << 4, kFlushShaderL1 = 1u << 5, kFlushShaderL2 = 1u << 6;
constexpr uint32_t kFlushMmu = 0x3810;
constexpr uint32_t kFlushMmuAll = 0x1f; // FEMMU, two unknown, PEMMU, one unknown: L etnaviv_buffer.c, the MMUv1 flush
constexpr uint32_t kStallToken = 0x3c00; // L state.xml.h:500
} // namespace gl

// Resolve engine, M state_3d.xml.h:84-96 (formats) and 1373-1474
namespace rs {
constexpr uint32_t kFmtX4r4g4b4 = 0x00, kFmtA4r4g4b4 = 0x01, kFmtX1r5g5b5 = 0x02, kFmtA1r5g5b5 = 0x03;
constexpr uint32_t kFmtR5g6b5 = 0x04, kFmtX8r8g8b8 = 0x05, kFmtA8r8g8b8 = 0x06, kFmtYuy2 = 0x07, kFmtS8 = 0x10;
constexpr uint32_t kFmt64bppClear = 0x15, kFmtA2r10g10b10 = 0x16, kFmtD32 = 0x17, kFmtD16 = 0x18;
constexpr uint32_t kKicker = 0x1600;
constexpr uint32_t kKick = 0xbeebbeeb; // M etnaviv_emit.c, the value written to start a resolve
constexpr uint32_t kConfig = 0x1604;
constexpr uint32_t kDownsampleX = 1u << 5, kDownsampleY = 1u << 6, kSourceTiled = 1u << 7, kDestTiled = 1u << 14;
constexpr uint32_t kSwapRb = 1u << 29, kFlip = 1u << 30;
constexpr uint32_t config(uint32_t src_fmt, uint32_t dst_fmt) { return (src_fmt & 0x1fu) | (dst_fmt & 0x1fu) << 8; }
constexpr uint32_t kSourceAddr = 0x1608;
constexpr uint32_t kSourceStride = 0x160c; // stride 17:0, times 4 for tiled layouts
constexpr uint32_t kStrideSuperTiledNew = 1u << 27, kStrideMulti = 1u << 30, kStrideTiling = 1u << 31;
constexpr uint32_t kDestAddr = 0x1610;
constexpr uint32_t kDestStride = 0x1614;
constexpr uint32_t kWindowSize = 0x1620; // height 31:16, width 15:0
constexpr uint32_t dither(uint32_t i) { return 0x1630 + 4 * i; }
constexpr uint32_t kClearControl = 0x163c; // bits 15:0 mask per byte lane, mode 17:16
constexpr uint32_t kClearDisabled = 0, kClearEnabled1 = 1u << 16, kClearEnabled4 = 2u << 16, kClearEnabled4_2 = 3u << 16;
constexpr uint32_t fill(uint32_t i) { return 0x1640 + 4 * i; }
constexpr uint32_t kExtraConfig = 0x16a0; // aa 1:0, endian 9:8
constexpr uint32_t kKickerInplace = 0x16b0;
constexpr uint32_t kSingleBuffer = 0x16b8;
constexpr uint32_t pipe_source(uint32_t i) { return 0x16c0 + 4 * i; }
constexpr uint32_t pipe_dest(uint32_t i) { return 0x16e0 + 4 * i; }
constexpr uint32_t pipe_offset(uint32_t i) { return 0x1700 + 4 * i; }
constexpr uint32_t kWidthAlign = 16, kHeightAlign = 4; // M etnaviv_internal.h:56-58
} // namespace rs

// Tile status, M state_3d.xml.h:1478-1568
namespace ts {
constexpr uint32_t kFlushCache = 0x1650;
constexpr uint32_t kFlush = 1u << 0;
constexpr uint32_t kMemConfig = 0x1654;
constexpr uint32_t kDepthFastClear = 1u << 0, kColorFastClear = 1u << 1, kDepth16bpp = 1u << 3;
constexpr uint32_t kDepthAutoDisable = 1u << 4, kColorAutoDisable = 1u << 5;
constexpr uint32_t kColorStatusBase = 0x1658, kColorSurfaceBase = 0x165c, kColorClearValue = 0x1660;
constexpr uint32_t kDepthStatusBase = 0x1664, kDepthSurfaceBase = 0x1668, kDepthClearValue = 0x166c;
constexpr uint32_t kDepthAutoDisableCount = 0x1670, kColorAutoDisableCount = 0x1674;
constexpr uint32_t kColorClearValueExt = 0x16bc;
} // namespace ts

// Compute / OpenCL engine (GC2000+ / HALTI2+), M state_3d.xml.h:375-474
namespace cl {
constexpr uint32_t kShControl = 0x0860, kShConfig = 0x15600;
constexpr uint32_t kConfig = 0x0900;
constexpr uint32_t kConfigDimMask = 0x3u, kConfigValueOrderShift = 24;
constexpr uint32_t kGlobalX = 0x0904, kGlobalY = 0x0908, kGlobalZ = 0x090c;
constexpr uint32_t kWorkgroupX = 0x0910, kWorkgroupY = 0x0914, kWorkgroupZ = 0x0918;
constexpr uint32_t kThreadAllocation = 0x091c;
constexpr uint32_t kKicker = 0x0920;
constexpr uint32_t kKick = 0xbadabeeb;
constexpr uint32_t kGlobalWorkOffsetX = 0x092c, kGlobalWorkOffsetY = 0x0934, kGlobalWorkOffsetZ = 0x093c;
constexpr uint32_t kWorkgroupCountX = 0x0940, kWorkgroupCountY = 0x0944, kWorkgroupCountZ = 0x0948;
constexpr uint32_t kWorkgroupSizeX = 0x094c, kWorkgroupSizeY = 0x0950, kWorkgroupSizeZ = 0x0954;
constexpr uint32_t kGlobalScaleX = 0x0958, kGlobalScaleY = 0x095c, kGlobalScaleZ = 0x0960;
constexpr uint32_t workgroup(uint32_t size, uint32_t count) {
    return ((size - 1u) & 0x3ffu) | (((count - 1u) & 0xffffu) << 16);
}
} // namespace cl

// BLT engine, L state_blt.xml.h:49-52
namespace blt {
constexpr uint32_t kSetCommand = 0x140ac, kEnable = 0x140b8;
} // namespace blt

} // namespace fb::viv
