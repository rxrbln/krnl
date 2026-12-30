// Registers of the Rendition Verite V1000 and V2x00 and the FIFO protocol of the GL microcode v2000gl.uc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::verite {

constexpr uint16_t kVendorRendition = 0x1163;
constexpr uint16_t kDevV1000 = 0x0001, kDevV2x00 = 0x2000; // V2000, V2100 and V2200 share the id

// BAR2 (V2x00): input FIFO windows per byte swap at 0 and 0x8000 (each repeats over 32K), registers at 0x20000
constexpr uint32_t kFifoNoSwap = 0x00000, kFifoSwapB3B0 = 0x08000, kRegBase = 0x20000, kMmioSize = 0x40000;

// Control registers (spec table 5.2), byte offsets from kRegBase or the I/O BAR
constexpr uint32_t kFifoInFree = 0x40, kFifoOutValid = 0x41, kComm = 0x42, kMemEndian = 0x43, kIntr = 0x44, kIntrEn = 0x46,
                   kDebug = 0x48, kLowWaterMark = 0x49, kStatus = 0x4a, kDmaCmdPtr = 0x50, kStateIndex = 0x60, kStateData = 0x64,
                   kSclkPll = 0x68, kMode = 0x72, kCrtcCtl = 0x84, kFrameBaseA = 0x94, kCrtcStatus = 0x9c, kMemCtl = 0xa0;
constexpr uint8_t kMemEndianMask = 0x03, kMemEndianDmaBusy = 0x80;
constexpr uint16_t kIntrHalt = 0x0008, kIntrFifoErr = 0x0010, kIntrDmaErr = 0x0020;
constexpr uint8_t kDebugSoftReset = 0x01, kDebugHoldRisc = 0x02, kDebugStepRisc = 0x04;
constexpr uint8_t kStatusHalted = 0x01, kStatusHeld = 0x02, kStatusPixelIdle = 0x04, kStatusFillIdle = 0x08,
                  kStatusInStall = 0x10, kStatusIdle = 0x80;
constexpr uint8_t kStateIr = 0x80; // StateIndex of the decode stage instruction register
constexpr uint8_t kModeVesa = 0x01, kModeVga = 0x02, kModeDmaEn = 0x08;
constexpr uint32_t kCrtcVideoEn = 0x1000;
constexpr uint32_t kMemCtlDefaultRefresh = 0x330000u; // V1000 default DRAM refresh period (vmodes.c)
constexpr uint8_t kDacClkDoubler = 0x08u;             // Bt485A DACCOMMAND3 clock doubler (V1000 > 110 MHz)
constexpr uint32_t kFifoEntries = 31; // FIFOInFree of an empty input FIFO

// Bus master command list: (address, length) pairs in a 16 KiB block, length bit 31 links, bits 23:2 words, 1:0 byte swap
constexpr uint32_t kDmaPairBlock = 16384, kDmaLink = 1u << 31;

// RISC, forced through the decode stage while held (spec chapter 10)
constexpr uint32_t kRiscSp = 252, kRiscRa = 254, kRiscFlag = 37;
constexpr uint32_t kOpAddi = 0x00, kOpAdd = 0x10, kOpAndn = 0x12, kOpOr = 0x15, kOpAddif = 0x40, kOpAddsl8 = 0x4b, kOpJmp = 0x6c,
                   kOpHalt = 0x6d, kOpLi = 0x76, kOpLui = 0x77;
constexpr uint32_t kIcacheBytes = 2048, kIcacheLine = 32, kFlagIcacheOff = 0x20008;
constexpr uint32_t insn(uint32_t op, uint32_t d, uint32_t s2, uint32_t s1) { return op << 24 | d << 16 | s2 << 8 | s1; }
constexpr uint32_t insn_imm(uint32_t op, uint32_t d, uint32_t imm) { return op << 24 | d << 16 | (imm & 0xffffu); }

// Local memory the driver keeps for the module: the return trap, stack, context block and v2000gl.uc (linked at 0x8000)
constexpr uint32_t kUcReserve = 0x28000, kUcHalt = 0x07f0, kUcStack = 0x07e0, kUcCtx = 0x7800, kUcCtxBytes = 0x240;
constexpr const char* kUcFile = "rendition/v2000gl.uc";

// GL microcode commands: (vertex format << 16) | command; a word equal to the previous command repeats it
constexpr uint32_t kCmdSync = 8, kCmdClear = 13, kCmdTriangle = 24, kCmdTriStrip = 26, kCmdTriFan = 27, kCmdBlit = 30,
                   kCmdStripNext = 48, kCmdFanNext = 49;
// State word: group bits 15:12, value shift bits 11:7, index bits 6:0, the value follows
constexpr uint32_t state_word(uint32_t group, uint32_t shift, uint32_t index) { return group << 12 | shift << 7 | index; }
constexpr uint32_t kGroupSpr = 1, kGroupUvScale = 5, kGroupUvOffset = 6;

// Vertex formats 1 + 6 * geometry + attributes: [R G B | R A G B] [F] X Y [Z] [U V Q] as floats
enum Geom : uint32_t { kXy, kXyz, kXyUvq, kXyzUvq };
enum Attr : uint32_t { kNoAttr, kK, kKa, kF, kKf, kKaf };
constexpr uint32_t vertex_format(Geom g, Attr a) { return 1 + 6 * g + a; }
constexpr uint32_t vertex_words(uint32_t fmt) {
    constexpr uint8_t attr[6] = {0, 3, 4, 1, 4, 5}, geom[4] = {2, 3, 5, 6};
    return attr[(fmt - 1) % 6] + geom[(fmt - 1) / 6];
}

// Pixel engine registers (spec table 4)
constexpr uint32_t kSrcBase = 0, kSrcMode = 1, kSrcMask = 2, kStride = 3, kDstBase = 4, kDstMode = 5, kDstFmt = 6, kPMask = 7,
                   kScissorX = 14, kScissorY = 15, kZBase = 16, kFgColor = 19, kFogColor = 21, kAlphaThres = 29;
constexpr uint32_t kPeRegs = 40;

// Pixel formats of SrcFmt and DstFmt
enum Fmt : uint32_t { kFmtSame = 0, kFmt332 = 1, kFmtI8 = 2, kFmtA8 = 3, kFmt565 = 4, kFmt4444 = 5, kFmt1555 = 6, kFmt8888 = 12 };

// SrcMode
constexpr uint32_t kSrcFuncShift = 4, kSrcFilter = 1u << 7, kSrcUClamp = 1u << 15, kSrcVClamp = 1u << 16;
enum SrcFunc : uint32_t { kFuncNone, kFuncReplace, kFuncDecal, kFuncModulate };

// DstMode
constexpr uint32_t kBlendSrcShift = 4, kBlendDstShift = 8, kZModeShift = 12, kZWrite = 1u << 16, kBlendEn = 1u << 19,
                   kDither = 1u << 20, kFogEn = 1u << 21, kDstNoPad = 1u << 22, kTranspReject = 1u << 25;
constexpr uint32_t kAluCopy = 0xc;
enum Blend : uint32_t {
    kBDstColor, kBDstColorInv, kBSrcAlpha, kBSrcAlphaInv, kBDstAlpha, kBDstAlphaInv, kBZero, kBOne, kBSrcAlphaSat,
    kBSrcAlphaSatInv, kBSrcColor, kBSrcColorInv
}; // source factor codes; the destination factors swap SrcColor and DstColor
enum ZMode : uint32_t { kZAlways, kZLess, kZEqual, kZLequal, kZGreater, kZNotEqual, kZGequal, kZNever };

// Stride: the row address is base + (y << s0a) + (y << s0b) + (y << s1), two 3 bit codes per surface
constexpr uint8_t kStride0[8][2] = {{0, 0}, {8, 0}, {9, 0}, {10, 0}, {2, 0}, {8, 9}, {9, 6}, {10, 7}};
constexpr uint8_t kStride1[8] = {0, 4, 5, 6, 7, 10, 11, 12};
constexpr uint32_t stride_pitch(uint32_t code) {
    const uint32_t c0 = code & 7u, c1 = code >> 4 & 7u;
    return (kStride0[c0][0] ? 1u << kStride0[c0][0] : 0u) + (kStride0[c0][1] ? 1u << kStride0[c0][1] : 0u) +
           (kStride1[c1] ? 1u << kStride1[c1] : 0u);
}
// Code of a pitch, -1 if the engine cannot address it
constexpr int stride_code(uint32_t pitch) {
    for (uint32_t c = 0; c < 0x80; ++c)
        if (!(c & 8u) && pitch && stride_pitch(c) == pitch) return static_cast<int>(c);
    return -1;
}
// Smallest pitch the engine addresses of at least row bytes, 0 if there is none
// On V1000, stride0 codes 5..7 do not exist (xf86-video-rendition vmodes.c width_to_stride_table)
constexpr uint32_t stride_fit(uint32_t row, bool v1000 = false) {
    uint32_t best = 0;
    for (uint32_t c = 0; c < 0x80; ++c) {
        if ((c & 8u) || (v1000 && (c & 7u) > 4u)) continue;
        const uint32_t p = stride_pitch(c);
        if (p >= row && p && (!best || p < best)) best = p;
    }
    return best;
}
constexpr uint32_t kMaxCoord = 2048; // pixel engine X, Y and scissor range

} // namespace fb::verite
