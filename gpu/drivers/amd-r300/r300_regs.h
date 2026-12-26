// 3D registers and fields of the R300 to R500, from the AMD R3xx 3D register reference and the R5xx acceleration
// manual (r5xx: R5xx_Acceleration_v1.5, r3xx: R3xx_3D_Registers)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::r300 {

// --- CP microengine and host data path (Linux radeon_reg.h, r100.c:1146-1245) ---
constexpr uintptr_t kRegCpMeRamAddr = 0x07d4, kRegCpMeRamDataH = 0x07dc, kRegCpMeRamDataL = 0x07e0;
constexpr uintptr_t kRegCpRbWptrDelay = 0x0718, kRegCpRbRptrWr = 0x071c, kRegCpCsqMode = 0x0744;
// CP_RB_CNTL: 2^(12+1) dwords, fetch blocks of 2^9 quad words, RPTR_WR_ENA while it is set, no read pointer in memory
constexpr uint32_t kRbBufSz = 12u, kRbBlkSz = 9u << 8, kRbMaxFetch = 1u << 18, kRbNoUpdate = 1u << 27, kRbRptrWrEna = 1u << 31;
constexpr uint32_t kCsqPribmIndbm = 4u << 28; // CP_CSQ_CNTL: primary and indirect buffers by bus master
// Pipes and sync (Linux r300.c:246-400, r420.c:90-160, r500_reg.h:32-102)
constexpr uintptr_t kRegDstPipeConfig = 0x170c, kRegRb2dDstCacheMode = 0x3428, kRegGbPipeSelect = 0x402c, kRegSuRegDest = 0x42c8;
constexpr uintptr_t kRegVapIndexOffset = 0x208c;
constexpr uint32_t kPipeAutoConfig = 1u << 31, kDcAutoflush = 1u << 8, kDcDisableIgnorePe = 1u << 17;
constexpr uint32_t kIsyncAnyIdle2d = 1u << 0, kIsyncAnyIdle3d = 1u << 1, kIsyncWaitIdleGui = 1u << 4, kIsyncCpscratchIdleGui = 1u << 5;
constexpr uint32_t kGaDeadlockCntl = 1u << 0, kGaFastsync = 1u << 1, kGaRoundNearest = 1u << 0 | 1u << 2;
constexpr uint32_t kGaPolyTriangles = 2u << 4 | 2u << 7;
constexpr uintptr_t kRegHostPathCntl = 0x0130;
constexpr uint32_t kHdpReadInvalidate = 1u << 27; // HOST_PATH_CNTL.HDP_READ_BUFFER_INVALIDATE
// HDP surfaces, the CPU's linear view of tiled memory (Linux radeon_reg.h:1720-1760, r300_reg.h:30-31)
constexpr uintptr_t kRegSurfaceInfo0 = 0x0b0c, kRegSurfaceLower0 = 0x0b04, kRegSurfaceUpper0 = 0x0b08;
constexpr uint32_t kSurfaces = 8, kSurfStride = 16;
constexpr uint32_t kSurfMacro = 1u << 16, kSurfMicro = 2u << 16; // UNVERIFIED: radeon_reg.h:1737-1739 differs

// --- VAP (r3xx 1.10, r5xx 11.11) ---
constexpr uintptr_t kRegVapCntl = 0x2080, kRegVapVfCntl = 0x2084, kRegVapOutVtxFmt0 = 0x2090, kRegVapOutVtxFmt1 = 0x2094;
constexpr uintptr_t kRegVapVteCntl = 0x20b0, kRegVapVtxSize = 0x20b4, kRegVapCntlStatus = 0x2140;
constexpr uintptr_t kRegVapProgStreamCntl0 = 0x2150, kRegVapVtxStateCntl = 0x2180, kRegVapPscSgnNormCntl = 0x21dc;
constexpr uintptr_t kRegGaColorControlPs3 = 0x4258; // R5xx
constexpr uint32_t kRsColFbuf = 2u << 16;            // R5xx RS_INST COL_CN: write fbuffer XY00 -> RGBA
constexpr uintptr_t kRegVapProgStreamCntlExt0 = 0x21e0, kRegVapClipCntl = 0x221c, kRegVapGbVertClipAdj = 0x2220;
constexpr uintptr_t kRegVapTexToColorCntl = 0x2218, kRegVapPvsStateFlush = 0x2284, kRegVapPvsVtxTimeout = 0x2288;
constexpr uintptr_t kRegVapVport0 = 0x2098; // XSCALE, XOFFSET, YSCALE, YOFFSET, ZSCALE, ZOFFSET
constexpr uintptr_t kRegVapVfMaxVtxIndx = 0x2134, kRegVapVfMinVtxIndx = 0x2138;
// PVS code, constants and flow control (r5xx 7.4.11, 7.5); the vector memory takes code from 0, constants from
// 1024 on R500 (r5xx 7.4.11) and from 512 on R300 (UNVERIFIED: Mesa r300_reg.h:402-407)
constexpr uintptr_t kRegVapPvsVectorIndx = 0x2200, kRegVapPvsVectorData128 = 0x2208, kRegVapPvsCodeCntl0 = 0x22d0;
constexpr uintptr_t kRegVapPvsConstCntl = 0x22d4, kRegVapPvsCodeCntl1 = 0x22d8, kRegVapPvsFlowCntlOpc = 0x22dc;
constexpr uintptr_t kRegVapPvsFlowAddrs0 = 0x2230, kRegVapPvsFlowLoopIndex0 = 0x2290, kRegVapPvsFlowAddrsLw0 = 0x2500;
constexpr uint32_t kPvsConstR300 = 512, kPvsConstR500 = 1024;
constexpr uint32_t kVapPvsBypass = 1u << 8;       // VAP_CNTL_STATUS
constexpr uint32_t kVapDxClipSpace = 1u << 22;    // VAP_CNTL: clip z in [0, w]
constexpr uint32_t kVteViewport = 0x3fu, kVteW0Fmt = 1u << 10; // scale and offset of x, y, z; W0 is w, not 1/w
constexpr uint32_t kVapClipDisable = 1u << 16;    // VAP_CLIP_CNTL
constexpr uint32_t kVteXyFmt = 1u << 8, kVteZFmt = 1u << 9; // x, y, z already divided by w; W0 is 1/w
constexpr uint32_t vap_cntl(uint32_t slots, uint32_t cntlrs, uint32_t fpus, uint32_t max_vtx) {
    return slots | cntlrs << 4 | fpus << 8 | max_vtx << 18;
}
// VAP_VF_CNTL: triangle list, vertex data in the packet
constexpr uint32_t kVfTriList = 4u, kVfWalkData = 3u << 4;
// PROG_STREAM_CNTL element: data type, destination vector, last; the second element of a register at bit 16
constexpr uint32_t kPscFloat4 = 3u, kPscD3dColor = 5u, kPscLast = 1u << 13;
constexpr uint32_t psc(uint32_t type, uint32_t dst, bool last) { return type | dst << 8 | (last ? kPscLast : 0u); }
constexpr uint32_t kPscExtXyzw = 0u | 1u << 3 | 2u << 6 | 3u << 9 | 15u << 12; // swizzles and all four written
// TCL bypass: PSC destinations are GA input locations, UNVERIFIED (Mesa r300_state_derived.c:336-410)
constexpr uint32_t kGaPos = 0, kGaColor0 = 2, kGaTex0 = 6;
constexpr uint32_t kOutPos = 1u << 0, kOutColor0 = 1u << 1; // VAP_OUT_VTX_FMT_0

// --- GB, GA, SU, SC (r5xx 11.6-11.8) ---
constexpr uintptr_t kRegGbEnable = 0x4008, kRegGbMsPos0 = 0x4010, kRegGbMsPos1 = 0x4014, kRegGbTileConfig = 0x4018;
constexpr uintptr_t kRegGbSelect = 0x401c, kRegGbAaConfig = 0x4020;
constexpr uintptr_t kRegGaPointSize = 0x421c, kRegGaUsVectorIndex = 0x4250, kRegGaUsVectorData = 0x4254;
constexpr uintptr_t kRegGaEnhance = 0x4274, kRegGaColorControl = 0x4278, kRegGaPolyMode = 0x4288, kRegGaRoundMode = 0x428c;
constexpr uintptr_t kRegGaOffset = 0x4290, kRegSuTexWrap = 0x42a0, kRegSuPolyOffsetEnable = 0x42b4, kRegSuCullMode = 0x42b8;
constexpr uint32_t kCullFace = 1u << 2; // SU_CULL_MODE.FACE
constexpr uintptr_t kRegSuDepthScale = 0x42c0, kRegSuDepthOffset = 0x42c4;
constexpr uintptr_t kRegGaPointS0 = 0x4200, kRegGaPointMinmax = 0x4230, kRegGaLineCntl = 0x4234, kRegGaLineStippleConfig = 0x4238;
constexpr uintptr_t kRegGaLineStippleValue = 0x4260, kRegSuPolyOffsetFrontScale = 0x42a4; // S0, T0, S1, T1; front, back scale and offset
constexpr uint32_t kGaFlat = 1u | 1u << 2 | 1u << 4 | 1u << 6 | 1u << 8 | 1u << 10 | 1u << 12 | 1u << 14; // GA_COLOR_CONTROL
constexpr uint32_t kGaProvokingShift = 16, kGaPolyDual = 1u, kGaLineEndSquare = 2u << 16;
constexpr uint32_t kGbPointStuff = 1u << 0, kGbLineStuff = 1u << 1, kGbTexSourceShift = 16, kGbTexSt = 1u, kGbTexStr = 2u; // GB_ENABLE
constexpr uint32_t kGaStippleResetLine = 1u, kGaStippleResetPacket = 2u; // GA_LINE_STIPPLE_CONFIG LINE_RESET
constexpr uintptr_t kRegScHyperzEn = 0x43a4, kRegScEdgeRule = 0x43a8, kRegScClip0A = 0x43b0, kRegScClip0B = 0x43b4;
constexpr uintptr_t kRegScClipRule = 0x43d0, kRegScScissor0 = 0x43e0, kRegScScissor1 = 0x43e4, kRegScScreenDoor = 0x43e8;
// GB_TILE_CONFIG; 1/16 subpixels (r3xx and r5xx: SUBPIXEL bit 16) are the software pipe's 1/256 exactly, where Linux
// and Mesa take 1/12 (UNVERIFIED on hardware)
constexpr uint32_t kTileEnable = 1u << 0, kTileSize16 = 1u << 4, kTileSubpixel16 = 1u << 16;
constexpr uint32_t kGouraud = 2u | 2u << 2 | 2u << 4 | 2u << 6 | 2u << 8 | 2u << 10 | 2u << 12 | 2u << 14; // GA_COLOR_CONTROL
constexpr uint32_t kGouraudPs3 = kGouraud; // GA_COLOR_CONTROL_PS3 textures 0-7, 1 flat
constexpr uint32_t kTexFlatFunc = 3u;      // VAP_TEX_TO_COLOR_CNTL RGB and ALPHA shade functions of a texture, 4 bits each
// SC_EDGERULE for triangles: left and top edges in (L-in, R-out, HT-in, HB-out)
constexpr uint32_t kEdgeTopLeft = 5u;
// SC_EDGERULE: top-left for triangles and points; lines take a tie where the edge's inward normal points along their
// direction, else top-left (the software pipe's rule): LR 5, RL 9 (L-out R-in HT-in HB-out), TB 25 (T-in B-out VL-in
// VR-out), BT 21 (T-out B-in VL-in VR-out). UNVERIFIED: values 16-31 by the POSSIBLE VALUES table, whose T and B
// bits the field text swaps
constexpr uint32_t kEdgeRules = 0x2b9494a5u, kEdgePointShift = 5u;
// ER_TRI of the triangles of a CPU line, which classify edges as left or right: the same rule as the GA's by the
// line's direction, x major +x, -x; y major +y, -y, each with dx > 0, else
constexpr uint32_t kEdgeLineTris[6] = {5u, 9u, 9u, 5u, 10u /* L-out R-in HT-out HB-in */, 6u /* L-in R-out HT-out HB-in */};
// ER_POINT of points on GL's pixel grid (GL 2.1 3.4.1): ties on the right in, and on the side of larger GL y, the top
// row when GL's y runs against the rows (UNVERIFIED: the manual's top and bottom of a point)
constexpr uint32_t kEdgePointGrid = 10u /* L-out R-in HT-out HB-in */, kEdgePointGridLower = 9u /* L-out R-in HT-in HB-out */;
// non-AA sample positions at the pixel centre, 8/16; MSBD0_X takes 7 for a distance of 8 (r5xx 10.4.6)
constexpr uint32_t kMsPosCentre0 = 0x78888888u, kMsPosCentre1 = 0x08888888u;
// GB_AA_CONFIG AA_ENABLE and NUM_AA_SUBSAMPLES of 2 and 4; FG_ALPHA_FUNC AM_EN (alpha to mask, AM_CFG 0: 2 or 4 samples)
constexpr uint32_t kAaEnable = 1u, kAaSamples4 = 2u << 1, kFgAlphaToMask = 1u << 16, kAaResolve = 1u;
constexpr uint32_t kSubpixels = 16;
constexpr float kMaxPointSize = 64.0f; // pipe_caps of points and lines
// Mesa adds 1440 to scissor and clip rectangle coordinates on the R300 and R400 (r300_emit.c:416-424); UNVERIFIED
constexpr uint32_t kScOffsetR300 = 1440;

// --- RS (r3xx 1.5, r5xx 11.6) ---
constexpr uintptr_t kRegRsCount = 0x4300, kRegRsInstCount = 0x4304;
constexpr uintptr_t kRegR300RsIp0 = 0x4310, kRegR300RsInst0 = 0x4330, kRegR500RsIp0 = 0x4074, kRegR500RsInst0 = 0x4320;
constexpr uint32_t rs_count(uint32_t tex_comps, uint32_t colors) { return tex_comps | colors << 7 | 1u << 18; }

// --- TX (r5xx 11.9) ---
constexpr uintptr_t kRegTxInvalTags = 0x4100, kRegTxEnable = 0x4104, kRegTxFilter0 = 0x4400, kRegTxFilter1 = 0x4440;
constexpr uintptr_t kRegTxFormat0 = 0x4480, kRegTxFormat1 = 0x44c0, kRegTxFormat2 = 0x4500, kRegTxOffset = 0x4540;
constexpr uintptr_t kRegTxBorderColor = 0x45c0;
constexpr uint32_t kTxPitchEn = 1u << 31;                         // FORMAT0
constexpr uint32_t kTxOffsetMacro = 1u << 2, kTxOffsetMicro = 1u << 3; // TX_OFFSET tiling
// TX_FORMAT1 formats (r5xx 11.9 TX_FORMAT1.TXFORMAT)
constexpr uint32_t kTxI8 = 0, kTx16 = 1, kTx16_16 = 4, kTx565 = 6, kTx4444 = 10, kTx1555 = 11, kTx8888 = 12;
constexpr uint32_t kTx24_8 = 6, kTxFormatMsb = 1u << 14; // R5xx: TX_FMT_24_8 with TX_FORMAT2.TXFORMAT_MSB
// R5xx: TX_FMT_ATI1N (3_3_2 with TXFORMAT_MSB) and TX_FMT_ATI2N, TX_FORMAT1.SIGNED_COMP0-3 (r5xx TX_FORMAT1)
constexpr uint32_t kTxAti1n = 5, kTxAti2n = 31, kTxSignedComp0 = 1u << 5;
// 16f, 16f_16f, 16f_16f_16f_16f, 32f, 32f_32f, 32f_32f_32f_32f (r3xx and r5xx TX_FORMAT1.TXFORMAT 24 to 29)
constexpr uint32_t kTx16f = 24, kTx16f2 = 25, kTx16f4 = 26, kTx32f = 27, kTx32f2 = 28, kTx32f4 = 29;
constexpr uint32_t kTxDxt1 = 15, kTxDxt3 = 16, kTxDxt5 = 17; // reserved in the manual, UNVERIFIED (Mesa r300_reg.h:1538-1540)
constexpr uint32_t kTx3d = 1u << 25, kTxCube = 2u << 25; // TX_FORMAT1.TEX_COORD_TYPE
constexpr uint32_t kTxGamma = 1u << 21; // TX_FORMAT1.GAMMA: "remove gamma from texture before passing to shader"
constexpr uint32_t kTxSelZero = 4, kTxSelOne = 5;

// --- US (r3xx 1.9, r5xx 11.10) ---
constexpr uintptr_t kRegUsConfig = 0x4600, kRegUsPixsize = 0x4604, kRegUsOutFmt0 = 0x46a4, kRegUsWFmt = 0x46b4;
// R300 and R400
constexpr uintptr_t kRegR300UsCodeOffset = 0x4608, kRegR300UsCodeAddr0 = 0x4610, kRegR300UsTexInst0 = 0x4620;
constexpr uintptr_t kRegR300UsRgbAddr0 = 0x46c0, kRegR300UsAlphaAddr0 = 0x47c0, kRegR300UsRgbInst0 = 0x48c0;
constexpr uintptr_t kRegR300UsAlphaInst0 = 0x49c0, kRegR300UsConst0 = 0x4c00;
constexpr uint32_t kR300MaxAlu = 64, kR300MaxTex = 32, kR300Temps = 32, kR300Consts = 32;
// R500
constexpr uintptr_t kRegR500UsCodeAddr = 0x4630, kRegR500UsCodeRange = 0x4634, kRegR500UsCodeOffset = 0x4638;
constexpr uintptr_t kRegR500UsFcCtrl = 0x4624, kRegR500UsFormat0 = 0x4640;
constexpr uint32_t kR500MaxInst = 512, kR500Temps = 128, kR500Consts = 256;
constexpr uint32_t kUsVectorConst = 1u << 16; // GA_US_VECTOR_INDEX.TYPE
// US_OUT_FMT: C4_8 with components B, G, R, A (Mesa r300_texture.c:786-797 for BGRA formats)
constexpr uint32_t kUsOutBgra8 = 3u << 8 | 2u << 10 | 1u << 12 | 0u << 14;
// C4_16_FP and C4_32_FP with components R, G, B, A (r3xx US_OUT_FMT 18, 21), target unused
constexpr uint32_t kUsOutRgba16f = 18u | 1u << 8 | 2u << 10 | 3u << 12 | 0u << 14, kUsOutRgba32f = 21u | 1u << 8 | 2u << 10 | 3u << 12 | 0u << 14;
constexpr uint32_t kUsOutUnused = 15u;

// --- FG (r5xx 11.3) ---
constexpr uintptr_t kRegFgFogBlend = 0x4bc0, kRegFgAlphaFunc = 0x4bd4, kRegFgDepthSrc = 0x4bd8;
constexpr uint32_t kAlphaTestEn = 1u << 11, kAlphaTest8Bit = 1u << 12;

// --- CB (r5xx 11.2) ---
constexpr uintptr_t kRegRb3dCctl = 0x4e00, kRegRb3dBlendCntl = 0x4e04, kRegRb3dAblendCntl = 0x4e08;
constexpr uintptr_t kRegRb3dColorChannelMask = 0x4e0c, kRegRb3dConstantColor = 0x4e10, kRegRb3dRopCntl = 0x4e18;
constexpr uintptr_t kRegRb3dColorOffset0 = 0x4e28, kRegRb3dColorPitch0 = 0x4e38, kRegRb3dDstCacheCtlstat = 0x4e4c;
constexpr uintptr_t kRegRb3dDitherCtl = 0x4e50, kRegRb3dAaresolveOffset = 0x4e80, kRegRb3dAaresolvePitch = 0x4e84, kRegRb3dAaresolveCtl = 0x4e88;
constexpr uint32_t kDitherRound = 1u | 1u << 2; // RB3D_DITHER_CTL: colour and alpha rounded, not truncated
constexpr uintptr_t kRegRb3dConstantColorAr = 0x4ef8, kRegRb3dConstantColorGb = 0x4efc;
constexpr uint32_t kBlendEnable = 1u << 0, kBlendSepAlpha = 1u << 1, kBlendReadEnable = 1u << 2;
constexpr uint32_t kRopEnable = 1u << 2;
constexpr uint32_t kDcFlushFree = 2u | 2u << 2; // DC_FLUSH and DC_FREE of 3D data
// RB3D_COLORPITCH
constexpr uint32_t kColorTile = 1u << 16, kColorMicroTile = 1u << 17, kColorSquare = 2u << 17;
constexpr uint32_t kCb1555 = 3, kCb565 = 4, kCb8888 = 6, kCb4444 = 15;
constexpr uint32_t kCb32323232 = 7, kCb16161616 = 10; // ARGB32323232, ARGB16161616: R5xx floats (r5xx 10.1.17)

// --- ZB (r5xx 11.12) ---
constexpr uintptr_t kRegZbCntl = 0x4f00, kRegZbZStencilCntl = 0x4f04, kRegZbStencilRefMask = 0x4f08;
constexpr uintptr_t kRegZbFormat = 0x4f10, kRegZbZtop = 0x4f14, kRegZbZcacheCtlstat = 0x4f18, kRegZbBwCntl = 0x4f1c;
constexpr uintptr_t kRegZbDepthOffset = 0x4f20, kRegZbDepthPitch = 0x4f24, kRegZbDepthClearValue = 0x4f28;
constexpr uintptr_t kRegZbStencilRefMaskBf = 0x4fd4;
constexpr uint32_t kZbStencil = 1u << 0, kZbZ = 1u << 1, kZbZWrite = 1u << 2, kZbStencilFrontBack = 1u << 4, kZbRefmaskFrontBack = 1u << 6;
constexpr uint32_t kZbZ16 = 0, kZbZ24S8 = 2;
constexpr uint32_t kZbMacro = 1u << 16, kZbMicro = 1u << 17;
constexpr uint32_t kZcFlushFree = 3u; // ZC_FLUSH and ZC_FREE
// ZB_BW_CNTL (r3xx/r5xx: bit 1 HIZ_MIN, 1 = update with the minimum; Mesa names it HIZ_MAX)
constexpr uint32_t kBwHizEnable = 1u << 0, kBwHizMin = 1u << 1, kBwFastFill = 1u << 2, kBwRdComp = 1u << 3, kBwWrComp = 1u << 4;
// HiZ RAM (r5xx 9.3) and zmask RAM: the zmask registers are not in the AMD docs (Linux r300_reg.h:1528-1532, UNVERIFIED)
// occlusion counts per raster pipe (r3xx ZB_ZPASS_DATA, ZB_ZPASS_ADDR); the RV530 selects its Z pipes with FG_ZBREG_DEST
// (r5xx 10.1.15; address from Mesa r300_reg.h:2233, UNVERIFIED)
constexpr uintptr_t kRegZbZpassData = 0x4f58, kRegZbZpassAddr = 0x4f5c, kRegRv530FgZbregDest = 0x4be8;
constexpr uintptr_t kRegZbZmaskOffset = 0x4f30, kRegZbZmaskPitch = 0x4f34, kRegZbHizOffset = 0x4f44, kRegZbHizPitch = 0x4f54;
constexpr uintptr_t kRegGbZPeqConfig = 0x4028; // Z_PEQ_SIZE: 8x8 plane equations, RV350 and later (r5xx 10.4.9)
constexpr uintptr_t kRegRv530GbPipeSelect2 = 0x4124; // Z pipes of the RV530 (Linux radeon_reg.h:3708, r420.c:150-159)
// SC_HYPERZ_EN (r5xx 11.10): HZ_MAX takes the maximum of a triangle's z, HZ_ADJ widens it the most (as Mesa)
constexpr uint32_t kHzEnable = 1u << 0, kHzMax = 1u << 1, kHzAdjHalf = 7u << 2;

// --- PM4 type 3 (r5xx 6) ---
constexpr uint32_t kPm4DrawImmd2 = 0x35, kPm4Nop = 0x10;
constexpr uint32_t kPm4LoadVbpntr = 0x2f, kPm4DrawVbuf2 = 0x34, kPm4DrawIndx2 = 0x36; // r5xx 6.2.3
// VAP_VF_CNTL: PRIM_WALK indices or vertex list, INDEX_SIZE 32 bits (r5xx VAP_VF_CNTL)
constexpr uint32_t kVfWalkIndices = 1u << 4, kVfWalkList = 2u << 4, kVfIndex32 = 1u << 11;
// 3D_CLEAR_HIZ (r5xx 9.4): start, count, value; 3D_CLEAR_ZMASK the same (Linux r300d.h:51, UNVERIFIED)
constexpr uint32_t kPm4ClearZmask = 0x32, kPm4ClearHiz = 0x37, kClearHizMax = 0x3fff;

// Unpipelined 3D registers that need idle caches (r5xx 11.2, 11.12)
constexpr uint32_t kWaitUntil3dIdleClean = 1u << 17, kWaitUntil2dIdleClean = 1u << 16;

} // namespace fb::r300
