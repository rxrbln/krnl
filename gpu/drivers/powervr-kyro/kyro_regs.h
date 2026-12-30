// STMicro KYRO / KYRO II (STG4000 / STG4500, PowerVR Series 3): registers, VRAM layout and opaque init tables
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Offsets and fields from KYRO-Architecture-Notes (powervr/series1/Documentation) §§10, 22, 18, 43, 47; tables cite the
// Linux fbdev STG4000 sources by file:line.

#pragma once

#include <stdint.h>

namespace fb::kyro {

constexpr uint16_t kPciRevKyro2 = 5; // revisions below are KYRO I: other SDRAM configuration, no 175 MHz core
constexpr uint32_t kRegsBytes = 0x4000;
constexpr uint32_t kVramMin = 16u << 20, kVramMax = 64u << 20;

// Core, reset, interrupts
constexpr uint32_t kThread0 = 0x000, kThread1 = 0x004;
// PCore firmware (kyro_ucode.c): thread 0 entry, doorbells of the two threads' COMIF and CCB, core 1 translation
constexpr uint32_t kThread0Entry = 0x020, kDoorbell0 = 0x040, kDoorbell1 = 0x050, kCore1Translation = 0xc00;
constexpr uint32_t kOutputMux = 0x054;
constexpr uint32_t kI2cEncoder = 0x064, kI2cDdc = 0x084; // §22.12: chip 0x10 has the monitor DDC on 0x084
constexpr uint32_t kSoftReset = 0x080;
constexpr uint32_t kIntMask = 0x130;
constexpr uint32_t kDacPll = 0x184;
constexpr uint32_t kTaConfig = 0x818;
constexpr uint32_t kAlutWindow = 0x3000;

// SoftwareReset bits (STG4000InitDevice.c:28-39)
constexpr uint32_t kRstDac = 0x0001, kRst3d = 0x0010, kRstVga = 0x0100, kRstRom = 0x0200, kRstTa = 0x0400, kRstReg = 0x4000;
constexpr uint32_t kRstAll = 0x7fff;

// SDRAM controller
constexpr uint32_t kSdramArb = 0xc60, kSdramConf0 = 0xc64, kSdramConf1 = 0xc68, kSdramConf2 = 0xc6c, kSdramRefresh = 0xc70;
constexpr uint32_t kSdramPower = 0xc74;
constexpr uint32_t kSdramClockStop = 1u << 1; // conf2: SDRAM clock stopped; power bit 0 reads it running

// Core PLL through PCI configuration word 0x70: byte select in 9:8, strobe bit 14 (STG4000InitDevice.c:48,53-54)
constexpr uint16_t kCfgCorePll = 0x70, kCorePllLo = 0x0300, kCorePllHi = 0x0200, kCorePllStrobe = 1u << 14;
// PMX2GetCorePLLValues results, kyro_legacy.c (René Rebe): 100 MHz, 175 MHz and its refresh value
constexpr uint16_t kCorePll100 = 0x00db, kCorePll175 = 0x00bd, kRefresh175 = 0x0038;
constexpr uint16_t kSubsysVbiosVendor = 0x1681, kSubsysVbiosDevice = 0xc010; // board with the captured VBIOS SDRAM words

// SDRAM tables of InitSDRAMRegisters (STG4000InitDevice.c:85-89, 102-110), by subsystem id fields
constexpr uint8_t kSdramArbCfg[5] = {0xa0, 0x80, 0xa0, 0xa0, 0xa0};
constexpr uint16_t kSdramCfgKyro1[5] = {0x8732, 0x8732, 0xa732, 0xa732, 0x8732};
constexpr uint16_t kSdramCfgKyro2[5] = {0x87d2, 0x87d2, 0xa7d2, 0x87d2, 0xa7d2};
constexpr uint8_t kSdramRsh[3] = {36, 39, 40};
constexpr uint16_t kSdramConf0Kyro1 = 0x49a1, kSdramConf0Kyro2 = 0x4df1, kSdramConf2Value = 0x31;

// Display (§22.1-22.8)
constexpr uint32_t kScanBase = 0x1400;   // base / 16 in 20:0
constexpr uint32_t kScanSize = 0x1404;   // (width bytes / 16 - 1) << 23 | (height - 1) << 12 | stride / 16
constexpr uint32_t kCursorAddr = 0x1408; // image / 16 in 20:0
constexpr uint32_t kCursorCtl = 0x140c;  // 31 enable, 27:16 x, 11:0 y
constexpr uint32_t kDacFormat = 0x144c;  // 2:0 pixel format, 9:8 LUT use
constexpr uint32_t kDac145c = 0x145c;
constexpr uint32_t kVtgH0 = 0x1460, kVtgH1 = 0x1464, kVtgH2 = 0x1468;
constexpr uint32_t kVtgV0 = 0x146c, kVtgV1 = 0x1470, kVtgV2 = 0x1474;
constexpr uint32_t kBorder = 0x1478;
constexpr uint32_t kSyncCtl = 0x147c;
constexpr uint32_t kStreamCtl = 0x1480;
constexpr uint32_t kLutIndex = 0x1484, kLutData = 0x1488;
constexpr uint32_t kBurstCtl = 0x148c;
constexpr uint32_t kLineCount = 0x14a0; // 15:0 line, 0 at the first active line, counting through the blanking
constexpr uint32_t kDigVidPort = 0x1700;

constexpr uint32_t kLutGraphics = 2u << 8;
constexpr uint32_t kSyncHStop = 1u << 0, kSyncVNeg = 1u << 1, kSyncVStop = 1u << 2, kSyncHNeg = 1u << 3, kSyncBlank = 1u << 10;
constexpr uint32_t kSyncVtg = 1u << 31;
constexpr uint32_t kStreamGraphics = 1u << 0;
constexpr uint32_t kBurstKyro = 0x010a; // vendor value for chip 0x10 (§22.7)
constexpr uint32_t kMuxCrtClear = 0x00150200u; // bits 20, 18, 16, 9 (§22.10)
constexpr uint32_t kMuxLcdClear = 0x00600000u, kMuxLcdSet = 0x00110200u;

// Pixel PLL (§22.5)
constexpr uint32_t kRefHz = 14318181, kVcoMinHz = 100000000, kVcoMaxHz = 500000000;
constexpr uint32_t kPllFallback = 0x18ab;   // R 5, F 44, /4: 31.5 MHz
constexpr uint32_t kMaxPixelKhz = 350000;   // psUnit+0x2104
constexpr uint64_t kMaxScanBytesPerS = 650000000; // psGlobals+0x2bc

// Cursor: 32 x 32, RGB 3:3:2; codes 0x04 transparent, 0x20 invert
constexpr uint32_t kCursorSize = 32, kCursorSlot = 4096, kCursorOn = 1u << 31;
constexpr uint8_t kCursorClear = 0x04, kCursorInvert = 0x20;

// I2C port bits
constexpr uint16_t kI2cSdaOut = 1u << 0, kI2cSclOut = 1u << 1, kI2cSdaIn = 1u << 2, kI2cSclIn = 1u << 3;
constexpr uint16_t kI2cPreserve = 0x00fc;

// CH7009 / CH7010 TMDS encoder on the 0x064 bus (kyro_output.c, notes 28, 34)
constexpr uint8_t kCh7009Addr = 0x75, kCh7009RegId = 0x4a;

// ISP / TSP render registers (§3, §18.16, kyro_render.c kyro_render_registers)
constexpr uint32_t kFogTable = 0x400; // 128 words
constexpr uint32_t kRegionBase = 0x608, kParamBase = 0x60c, kZsCtl = 0x610;
constexpr uint32_t kFogScale = 0x640, kFsaa = 0x644, kPackMode = 0x650, kExtentX = 0x654, kExtentY = 0x658;
constexpr uint32_t kTarget = 0x65c, kTargetStride = 0x660, kZsAddr = 0x674, kStartRender = 0x680;
constexpr uint32_t kTexWindow = 0xbfc, kTexRemap = 0xc04;
constexpr uint32_t kRenderSig0 = 0xce4; // nonzero once a render ran; with 0xcc0, 0xccc, 0xcc8, 0xcd4 the busy signature
constexpr uint32_t kZsLoadStencil = 1u << 1, kZsLoadDepth = 1u << 2, kZsStoreStencil = 1u << 4, kZsStoreDepth = 1u << 5;
constexpr uint32_t kPackArgb1555 = 0, kPackRgb565 = 1, kPackArgb4444 = 2, kPackRgb888 = 4, kPackArgb8888 = 6, kPackDither = 8;
constexpr uint32_t kTileW = 32, kTileH = 16;

// 2D PMX2 firmware CCB packet constants (§17.5, §17.8, §20.13.33, §36.2, §49.1)
constexpr uint32_t k2dFillPacket   = 0x40u;
constexpr uint32_t k2dBlitPacket   = 0x80u;
constexpr uint32_t k2dFmtPal8      = 0x01000e23u;
constexpr uint32_t k2dFmtRgb565    = 0x02220102u;
constexpr uint32_t k2dFmtRgb888    = 0x03240304u;
constexpr uint32_t k2dFmtArgb8888  = 0x04001400u;

} // namespace fb::kyro
