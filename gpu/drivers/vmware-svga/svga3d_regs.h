// VMware SVGA3D: command buffers, guest-backed objects and DX context numbers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Sources, Linux drivers/gpu/drm/vmwgfx/device_include: S = svga_reg.h, C = svga3d_cmd.h, D = svga3d_dx.h,
// T = svga3d_types.h, V = svga3d_devcaps.h; record sizes measured from these headers.

#pragma once

#include <stdint.h>

namespace fb::svga {

// S:276-327 command buffer header, 64 bytes, in memory the device reads by physical address
constexpr uint32_t kCbHeaderBytes = 64, kCbAlign = 64, kCbMaxCommand = 32u * 1024u; // S:258
enum CbHeader : uint32_t {
    kCbStatus = 0, kCbErrorOffset = 1, kCbIdLo = 2, kCbIdHi = 3, kCbFlags = 4, kCbLength = 5, kCbPaLo = 6, kCbPaHi = 7,
    kCbOffset = 8, kCbDxContext = 9,
};
constexpr uint32_t kCbContextDevice = 0x3f, kCbContext0 = 0, kCbContextMask = 0x3f; // S:260-266
constexpr uint32_t kCbStatusNone = 0, kCbStatusCompleted = 1, kCbStatusQueueFull = 2, kCbStatusCommandError = 3,
                   kCbStatusHeaderError = 4, kCbStatusPreempted = 5, kCbStatusSubmissionError = 6,
                   kCbStatusPartial = 7; // S:268-286
constexpr uint32_t kCbFlagNoIrq = 1u << 0, kCbFlagDxContext = 1u << 1; // S:289-291
constexpr uint32_t kDcCmdStartStopContext = 1; // S:315; body {enable, context}

// S:446 capabilities in SVGA_REG_CAP2
constexpr uint32_t kCap2GrowOtable = 1u << 0, kCap2Dx2 = 1u << 2, kCap2OtablePtdepth2 = 1u << 5, kCap2Dx3 = 1u << 10;

// V: indices for SVGA_REG_DEV_CAP
constexpr uint32_t kDevCap3d = 0, kDevCapMaxRenderTargets = 8, kDevCapMaxTextureWidth = 19, kDevCapMaxTextureHeight = 20,
                   kDevCapMaxContextIds = 77, kDevCapMaxSurfaceIds = 78, kDevCapLineStipple = 88, kDevCapMaxLineWidth = 89,
                   kDevCapMaxAaLineWidth = 90, kDevCapDxContext = 95,
                   kDevCapDxFmtR8G8B8A8Unorm = 167, kDevCapDxFmtB8G8R8A8Unorm = 240, kDevCapSm41 = 244, kDevCapSm5 = 258,
                   kDevCapMultisample2x = 245, kDevCapMultisample4x = 246, kDevCapMultisample8x = 259,
                   kDevCapMax = 262; // V:58-354
constexpr uint32_t kDxFmtSupported = 1u << 0, kDxFmtSample = 1u << 1, kDxFmtColorTarget = 1u << 2,
                   kDxFmtDepthTarget = 1u << 3, kDxFmtMultisample = 1u << 9; // V:356-365

// C:43-304 command ids; every SVGA3D command from 1000 on is {id, size in bytes} and its body
constexpr uint32_t kCmd3dBase = 1000;
enum Cmd3d : uint32_t {
    kCmdSetOtableBase64 = 1115, kCmdReadbackOtable = 1092, kCmdDefineGbMob64 = 1135, kCmdDestroyGbMob = 1094,
    kCmdDefineGbSurfaceV2 = 1134, kCmdDestroyGbSurface = 1098, kCmdBindGbSurface = 1099, kCmdUpdateGbImage = 1101,
    kCmdUpdateGbSurface = 1102, kCmdReadbackGbImage = 1103, kCmdReadbackGbSurface = 1104, kCmdInvalidateGbSurface = 1106, kCmdDxDefineContext = 1143, kCmdDxDestroyContext = 1144,
    kCmdDxBindContext = 1145, kCmdDxReadbackContext = 1146, kCmdDxSetRenderTargets = 1161, kCmdDxSetViewports = 1174,
    kCmdDxClearRenderTargetView = 1176, kCmdDxDefineRenderTargetView = 1187, kCmdDxDestroyRenderTargetView = 1188,
    kCmdDxSetCotable = 1207, kCmdDxReadbackCotable = 1208, kCmdDefineGbScreentarget = 1124,
    kCmdDestroyGbScreentarget = 1125, kCmdBindGbScreentarget = 1126, kCmdUpdateGbScreentarget = 1127,
    kCmdDxSetSingleConstantBuffer = 1148, kCmdDxSetShaderResources = 1149, kCmdDxSetShader = 1150,
    kCmdDxSetSamplers = 1151, kCmdDxDraw = 1152, kCmdDxDrawIndexed = 1153, kCmdDxDrawInstanced = 1154,
    kCmdDxDrawIndexedInstanced = 1155, kCmdDxSetInputLayout = 1157, kCmdDxSetVertexBuffers = 1158,
    kCmdDxSetIndexBuffer = 1159, kCmdDxSetTopology = 1160, kCmdDxSetBlendState = 1162, kCmdDxSetDepthStencilState = 1163,
    kCmdDxSetRasterizerState = 1164, kCmdDxSetScissorRects = 1175, kCmdDxClearDepthStencilView = 1177,
    kCmdDxPredCopyRegion = 1178, kCmdDxDefineSrView = 1185, kCmdDxDestroySrView = 1186, kCmdDxDefineDsView = 1189,
    kCmdDxDestroyDsView = 1190, kCmdDxDefineElementLayout = 1191, kCmdDxDestroyElementLayout = 1192,
    kCmdDxDefineBlendState = 1193, kCmdDxDestroyBlendState = 1194, kCmdDxDefineDepthStencilState = 1195,
    kCmdDxDestroyDepthStencilState = 1196, kCmdDxDefineRasterizerState = 1197, kCmdDxDestroyRasterizerState = 1198,
    kCmdDxDefineSamplerState = 1199, kCmdDxDestroySamplerState = 1200, kCmdDxDefineShader = 1201,
    kCmdDxDestroyShader = 1202, kCmdDxBindShader = 1203, kCmdDxBufferCopy = 1209, kCmdDxSetSoTargets = 1173,
    kCmdDxDefineStreamOutput = 1204, kCmdDxDestroyStreamOutput = 1205, kCmdDxSetStreamOutput = 1206,
    kCmdDefineGbSurfaceV3 = 1239, kCmdDxResolveCopy = 1240,
    kCmdDxDefineUaView = 1245, kCmdDxDestroyUaView = 1246, kCmdDxSetUaViews = 1250,
    kCmdDxDispatch = 1253, kCmdDxDispatchIndirect = 1254, kCmdDxSetCsUaViews = 1268,
};
// T:1240-1263 shader types; T:1145-1157 primitives
constexpr uint32_t kShaderVs = 1, kShaderPs = 2, kShaderGs = 3, kShaderHs = 4, kShaderDs = 5, kShaderCs = 6;
constexpr uint32_t kPrimTriList = 1, kPrimPointList = 2, kPrimLineList = 3, kPrimLineStrip = 4, kPrimTriStrip = 5;
constexpr uint32_t kPrimLineListAdj = 7, kPrimLineStripAdj = 8, kPrimTriListAdj = 9, kPrimTriStripAdj = 10;
constexpr uint32_t kStFlagPrimary = 1u << 0; // C:983

// T:1471-1489 object tables, with their record sizes (C:938-997, D:132-136)
enum OTable : uint32_t { kOtMob, kOtSurface, kOtContext, kOtShader, kOtScreenTarget, kOtDxContext, kOtCount };
constexpr uint32_t kOtEntryBytes[kOtCount] = {16, 64, 8, 16, 64, 8};

// T:1512-1520 page table formats of a MOB; PT64 entries are 64-bit page numbers
constexpr uint32_t kMobPt64Depth0 = 4, kMobPt64Depth1 = 5, kMobPt64Depth2 = 6;
constexpr uint32_t kPage = 4096, kPtEntries = kPage / 8;

// T:1492-1506 DX context object tables, with their record sizes
enum CoTable : uint32_t {
    kCoRtView, kCoDsView, kCoSrView, kCoElementLayout, kCoBlendState, kCoDepthStencil, kCoRasterizerState, kCoSampler,
    kCoStreamOutput, kCoDxQuery, kCoDxShader, kCoUaView, kCoCount,
};
constexpr uint32_t kCoEntryBytes[kCoCount] = {32, 32, 32, 1024, 128, 16, 32, 64, 2048, 16, 32, 64};
constexpr uint32_t kDxContextMobBytes = 8192; // SVGADXContextMobFormat, D:1644-1707

// T:146-311 surface formats
constexpr uint32_t kFmtX8R8G8B8 = 1, kFmtA8R8G8B8 = 2, kFmtR5G6B5 = 3, kFmtBuffer = 37, kFmtR8G8B8A8Unorm = 68,
                   kFmtR32Typeless = 75, kFmtD24UnormS8Uint = 80, kFmtR32Float = 131, kFmtB8G8R8A8Unorm = 141,
                   kFmtB8G8R8X8Unorm = 142;
// T:330-389 surface flags (the low 32 bits)
constexpr uint32_t kSurfCubemap = 1u << 0, kSurfHintTexture = 1u << 5, kSurfHintRenderTarget = 1u << 6,
                   kSurfVolume = 1u << 15, kSurfScreenTarget = 1u << 16, kSurfArray = 1u << 19,
                   kSurfBindVertexBuffer = 1u << 20, kSurfBindIndexBuffer = 1u << 21, kSurfBindConstantBuffer = 1u << 22,
                   kSurfBindShaderResource = 1u << 23, kSurfBindRenderTarget = 1u << 24, kSurfBindDepthStencil = 1u << 25,
                   kSurfBindStreamOutput = 1u << 26;
constexpr uint32_t kSurfMultisampleHi = 1u << 0; // T:374 MULTISAMPLE, bit 32
constexpr uint32_t kSurfBindUaviewHi = 1u << 1;  // T:376 BIND_UAVIEW, bit 33
constexpr uint32_t kSurfBindRawViewsHi = 1u << 4; // T:382 BIND_RAW_VIEWS, bit 36
constexpr uint32_t kSurfDrawIndirectArgsHi = 1u << 6; // T:385 DRAWINDIRECT_ARGS, bit 38
constexpr uint32_t kUaBufferRaw = 1u << 0; // D:1014 SVGA3D_UABUFFER_RAW
constexpr uint32_t kMsPatternStandard = 1, kMsQualityFull = 1; // T:1532-1544
// T:42-50 resource dimensions
constexpr uint32_t kResBuffer = 1, kResTexture1d = 2, kResTexture2d = 3, kResTexture3d = 4, kResTextureCube = 5;

constexpr uint32_t kInvalidId = 0xffffffffu; // SVGA3D_INVALID_ID

} // namespace fb::svga
