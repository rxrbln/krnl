// Intel Poulsbo MSVDX H.264 command buffer, LLDMA, RENDEC, and slice header builder.
//
// Ported 1:1 from intel-poulsbo/driver/va/{psb_H264.c,psb_cmdbuf.c,psb_surface.c,hwdefs/*}.
// OS- and bus-agnostic so host unit tests can validate complete MSVDX H.264 command streams.
//
// Copyright (c) 2007 Intel Corporation. All Rights Reserved.
// Copyright (c) Imagination Technologies Limited, UK
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only AND MIT

#pragma once

#include "msvdx_msg.h"
#include "video/annexb.h"
#include "video/h264.h"
#include <stddef.h>
#include <stdint.h>

namespace fb::poulsbo {

// --- MSVDX internal register block offsets (from hwdefs/msvdx_defs.h & msvdx_offsets.h) ---
constexpr uint32_t kMsvdxMtxRegBase         = 0x04800000u;
constexpr uint32_t kRegMsvdxMtxOff          = 0x00000000u;
constexpr uint32_t kRegMsvdxVdmcOff         = 0x00000400u;
constexpr uint32_t kRegMsvdxVecIqramOff     = 0x00000700u;
constexpr uint32_t kRegMsvdxVecOff          = 0x00000800u;
constexpr uint32_t kRegMsvdxCmdOff          = 0x00001000u;
constexpr uint32_t kRegMsvdxVecRamOff       = 0x00002000u;
constexpr uint32_t kRegMsvdxVecVlcOff       = 0x00003000u;

// --- Firmware control commands (from hwdefs/dxva_fw_ctrl.h) ---
constexpr uint32_t kCmdRegValPairWrite      = 0x10000000u;
constexpr uint32_t kCmdRendecWrite          = 0x20000000u;
constexpr uint32_t kCmdCompletion           = 0x60000000u;
constexpr uint32_t kCmdHeader               = 0x70000000u;
constexpr uint32_t kCmdConditionalSkip      = 0x80000000u;
constexpr uint32_t kCmdHeaderVc1            = 0x90000000u;
constexpr uint32_t kCmdLldma                = 0xA0000000u;
constexpr uint32_t kCmdSrSetup              = 0xB0000000u;
constexpr uint32_t kCmdSlldma               = 0xC0000000u;
constexpr uint32_t kCmdNextSeg              = 0xD0000000u;
constexpr uint32_t kCmdEnableRbduExtraction = 0x00000001u;
constexpr uint32_t kSkipOnContextSwitch     = 1u;

// --- Firmware render message flags (from hwdefs/dxva_fw_flags.h) ---
constexpr uint32_t kFwRenderIsFirstSlice    = 0x00000001u;
constexpr uint32_t kFwRenderIsH264Mbaff     = 0x00000002u;
constexpr uint32_t kFwRenderIsLastSlice     = 0x00000004u;
constexpr uint32_t kFwRenderIsTwoPassDeblk  = 0x00000008u;
constexpr uint32_t kFwRenderIsVldNotMc      = 0x00000800u;
constexpr uint32_t kFwLastSliceOfExtDma     = 0x00001000u;
constexpr uint32_t kFwRenderNoResponseMsg   = 0x00002000u;
constexpr uint32_t kFwRenderHostInt         = 0x00004000u;
constexpr uint32_t kFwRenderVc1Bitplane     = 0x00008000u;

// --- Key MTX / VEC / CMDS register offsets ---
constexpr uint32_t kRegMtxSyscCdmat         = kRegMsvdxMtxOff + 0x0350u;
constexpr uint32_t kRegVecEntdecFeCtrl      = kRegMsvdxVecOff + 0x000Cu;
constexpr uint32_t kRegVecEntdecBeCtrl      = kRegMsvdxVecOff + 0x0010u;
constexpr uint32_t kRegVecShiftregStreamin  = kRegMsvdxVecOff + 0x0020u;
constexpr uint32_t kRegVecVlcTableAddr0     = kRegMsvdxVecOff + 0x00ECu;
constexpr uint32_t kRegVecVlcTableWidth0    = kRegMsvdxVecOff + 0x012Cu;
constexpr uint32_t kRegVecVlcTableWidth1    = kRegMsvdxVecOff + 0x0130u;
constexpr uint32_t kRegVecVlcTableOpcode0   = kRegMsvdxVecOff + 0x013Cu;
constexpr uint32_t kRegVecVlcTableOpcode1   = kRegMsvdxVecOff + 0x0140u;

constexpr uint32_t kRegVecH264FeSps0        = kRegMsvdxVecOff + 0x0200u;
constexpr uint32_t kRegVecH264FePps0        = kRegMsvdxVecOff + 0x0204u;
constexpr uint32_t kRegVecH264FeCurPic0     = kRegMsvdxVecOff + 0x0208u;
constexpr uint32_t kRegVecH264FeSlice0      = kRegMsvdxVecOff + 0x020Cu;
constexpr uint32_t kRegVecH264FeSlice1      = kRegMsvdxVecOff + 0x0210u;
constexpr uint32_t kRegVecH264FeBaseAddrSgm = kRegMsvdxVecOff + 0x0214u;
constexpr uint32_t kRegVecH264FeSlice2      = kRegMsvdxVecOff + 0x0218u;

constexpr uint32_t kRegVecH264BeFoc0        = kRegMsvdxVecOff + 0x0250u;
constexpr uint32_t kRegVecH264BeSps0        = kRegMsvdxVecOff + 0x02D8u;
constexpr uint32_t kRegVecH264BeColPic0     = kRegMsvdxVecOff + 0x02F4u;
constexpr uint32_t kRegVecH264BeList0       = kRegMsvdxVecOff + 0x033Cu;

constexpr uint32_t kRegCmdsDisplayPicSize   = kRegMsvdxCmdOff + 0x0000u;
constexpr uint32_t kRegCmdsMcCacheConfig    = kRegMsvdxCmdOff + 0x001Cu;
constexpr uint32_t kRegCmdsVc1LumaRangeMap  = kRegMsvdxCmdOff + 0x0028u;
constexpr uint32_t kRegCmdsRefPicBaseAddrs  = kRegMsvdxCmdOff + 0x0100u;
constexpr uint32_t kRegCmdsH264WeightA      = kRegMsvdxCmdOff + 0x0200u;
constexpr uint32_t kRegCmdsH264WeightB      = kRegMsvdxCmdOff + 0x0300u;
constexpr uint32_t kRegCmdsSliceParams      = kRegMsvdxCmdOff + 0x0400u;

// Standard MPEG-2 / MPEG-4 zigzag-to-raster scan order (ISO/IEC 13818-2 Fig 7-2)
inline constexpr uint8_t kMsvdxScan0[64] = {
     0,  1,  5,  6, 14, 15, 27, 28,
     2,  4,  7, 13, 16, 26, 29, 42,
     3,  8, 12, 17, 25, 30, 41, 43,
     9, 11, 18, 24, 31, 40, 44, 53,
    10, 19, 23, 32, 39, 45, 52, 54,
    20, 22, 33, 38, 46, 51, 55, 60,
    21, 34, 37, 47, 50, 56, 59, 61,
    35, 36, 48, 49, 57, 58, 62, 63,
};

// --- Constants from psb_H264.c ---
constexpr uint32_t kH264CacheRefOffset      = 72u;
constexpr uint32_t kH264CacheRowOffset      = 4u;
constexpr uint32_t kH264ReferenceCacheSize  = 512u * 1024u;
constexpr uint32_t kH264PreloadBytes        = 8u + 80u + 80u * 4u; // sizeof(PRELOAD) = 408
constexpr uint32_t kH264DpbSlots            = 16u;

// MSVDX row stride encodings (from psb_surface.h / psb_surface.c)
struct MsvdxSurfaceLayout {
    uint32_t stride_mode = 0;
    uint32_t stride = 0;
    uint32_t luma_offset = 0;
    uint32_t chroma_offset = 0;
    uint32_t size = 0;
};

inline bool msvdx_surface_layout(uint32_t width, uint32_t height, MsvdxSurfaceLayout& out) {
    if (!width || !height || width > 2048u || height > 1088u || ((width | height) & 15u)) {
        return false;
    }
    if (width <= 512u)       { out.stride_mode = 4u; out.stride = 512u; }
    else if (width <= 1024u) { out.stride_mode = 5u; out.stride = 1024u; }
    else if (width <= 1280u) { out.stride_mode = 2u; out.stride = 1280u; }
    else                     { out.stride_mode = 6u; out.stride = 2048u; }
    out.luma_offset = 0u;
    out.chroma_offset = out.stride * height;
    out.size = (out.stride * height * 3u) / 2u;
    return true;
}

inline uint32_t msvdx_colocated_bytes(uint32_t width, uint32_t height) {
    const uint32_t size_mb = (width >> 4) * (height >> 4);
    return ((size_mb + 100u) * 128u + 0xfffu) & ~0xfffu;
}

// Truncates a signed 32-bit POC to 17-bit signed field order count (SIGNTRUNC in psb_H264.c).
inline uint32_t msvdx_signtrunc17(int32_t v) {
    const uint32_t u = static_cast<uint32_t>(v);
    return ((u >> 15) & 0x10000u) | (u & 0xffffu);
}

// Prepacked H.264 VLC table (exact 504 halfwords from psb_H264.c).
inline constexpr uint16_t kH264VlcTableData[] = {
    0x4000,0x4205,0x440a,0x2204,0x2206,0x0208,0x040b,0x400f,
    0x4204,0x4209,0x4013,0x420e,0x4217,0x421b,0x4212,0x420d,
    0x4208,0x2a08,0x0232,0x0035,0x0036,0x441f,0x4416,0x4411,
    0x440c,0x0407,0x040e,0x0415,0x041c,0x0223,0x4a35,0x3a00,
    0x4420,0x4426,0x4421,0x441c,0x442b,0x4422,0x441d,0x4418,
    0x4433,0x442e,0x4429,0x4428,0x442f,0x442a,0x4425,0x4424,
    0x443b,0x4436,0x4431,0x4430,0x4437,0x4432,0x442d,0x442c,
    0x4443,0x443e,0x443d,0x4438,0x443f,0x443a,0x4439,0x4434,
    0x4240,0x4242,0x4241,0x423c,0x4227,0x421e,0x4219,0x4214,
    0x4023,0x401a,0x4015,0x4010,0x0410,0x0249,0x024c,0x004f,
    0x4613,0x460f,0x440a,0x440a,0x4205,0x4205,0x4205,0x4205,
    0x4200,0x4200,0x4200,0x4200,0x2a08,0x0231,0x0034,0x0035,
    0x4423,0x4416,0x4415,0x440c,0x0407,0x040e,0x0415,0x121c,
    0x0222,0x4a3f,0x3a00,0x442f,0x4426,0x4425,0x4420,0x442b,
    0x4422,0x4421,0x441c,0x442c,0x442e,0x442d,0x4428,0x4433,
    0x442a,0x4429,0x4424,0x443b,0x4436,0x4435,0x4434,0x4437,
    0x4432,0x4431,0x4430,0x0203,0x423a,0x4238,0x423d,0x423c,
    0x423e,0x4239,0x4243,0x4242,0x4241,0x4240,0x4227,0x421e,
    0x421d,0x4218,0x4014,0x401a,0x4019,0x4010,0x421f,0x4212,
    0x4211,0x4208,0x421b,0x420e,0x420d,0x4204,0x4017,0x4009,
    0x2210,0x0432,0x0239,0x023c,0x600a,0x6008,0x003d,0x003e,
    0x461f,0x461b,0x4617,0x4613,0x460f,0x460a,0x4605,0x4600,
    0x0403,0x040a,0x0611,0x4433,0x442e,0x4429,0x4424,0x442f,
    0x442a,0x4425,0x4420,0x4430,0x4436,0x4431,0x442c,0x4437,
    0x4432,0x442d,0x4428,0x3600,0x4640,0x4643,0x4642,0x4641,
    0x463c,0x463f,0x463e,0x463d,0x4638,0x463b,0x463a,0x4639,
    0x4634,0x4435,0x4435,0x441c,0x4418,0x4426,0x4414,0x442b,
    0x4422,0x4421,0x4410,0x420c,0x421e,0x421d,0x4208,0x4227,
    0x421a,0x4219,0x4204,0x400d,0x4023,0x400e,0x4009,0x2208,
    0x5406,0x540a,0x540e,0x5412,0x5416,0x541a,0x541e,0x5204,
    0x0002,0x5002,0x3000,0x4000,0x4005,0x4200,0x440a,0x0401,
    0x1208,0x000a,0x4410,0x440c,0x4408,0x440f,0x4409,0x4404,
    0x4013,0x4212,0x4211,0x400e,0x400d,0x4000,0x4205,0x440a,
    0x0404,0x480f,0x4a13,0x2609,0x441b,0x4417,0x4412,0x440e,
    0x440d,0x4409,0x4408,0x4404,0x0205,0x0208,0x020b,0x020e,
    0x1411,0x4216,0x4211,0x4210,0x420c,0x421f,0x421a,0x4215,
    0x4214,0x4223,0x421e,0x4219,0x4218,0x4222,0x4221,0x421d,
    0x421c,0x3400,0x3400,0x3400,0x4420,0x4000,0x0006,0x0007,
    0x0008,0x0009,0x000a,0x040b,0x4002,0x4001,0x4004,0x4003,
    0x4006,0x4005,0x4008,0x4007,0x400a,0x4009,0x3400,0x440f,
    0x440e,0x440d,0x420c,0x420c,0x420b,0x420b,0x1208,0x000e,
    0x000f,0x4404,0x4403,0x4402,0x4401,0x4400,0x0203,0x420a,
    0x4209,0x420e,0x420d,0x420c,0x420b,0x4008,0x4007,0x4006,
    0x4005,0x0208,0x000d,0x000e,0x4407,0x4406,0x4403,0x4402,
    0x4401,0x0004,0x420c,0x420a,0x4209,0x400d,0x400b,0x4008,
    0x4005,0x4004,0x4000,0x0208,0x000b,0x000c,0x4408,0x4406,
    0x4405,0x4404,0x4401,0x420c,0x420b,0x420a,0x4200,0x4009,
    0x4007,0x4003,0x4002,0x2208,0x000a,0x000b,0x4407,0x4406,
    0x4405,0x4404,0x4403,0x400a,0x4209,0x420b,0x4008,0x4002,
    0x4001,0x4000,0x2408,0x4409,0x4407,0x4406,0x4405,0x4404,
    0x4403,0x4402,0x4008,0x4201,0x4400,0x440a,0x2408,0x4408,
    0x4406,0x4404,0x4403,0x4402,0x4205,0x4205,0x4007,0x4201,
    0x4400,0x4409,0x2604,0x0008,0x4205,0x4204,0x4007,0x4201,
    0x4402,0x4600,0x4608,0x4006,0x4003,0x2604,0x4206,0x4204,
    0x4203,0x4005,0x4202,0x4407,0x4600,0x4601,0x2404,0x4205,
    0x4204,0x4203,0x4002,0x4206,0x4400,0x4401,0x4004,0x0003,
    0x4402,0x5000,0x4003,0x4005,0x4003,0x4202,0x4404,0x5000,
    0x4002,0x4203,0x5000,0x5000,0x4002,0x4000,0x4001,0x4000,
    0x4201,0x4402,0x4403,0x4000,0x4201,0x4202,0x4001,0x4000,
    0x4001,0x4000,0x4000,0x4201,0x4202,0x4203,0x4202,0x4201,
    0x4200,0x0004,0x4202,0x4201,0x4200,0x4004,0x4003,0x0203,
    0x4201,0x4200,0x4205,0x4204,0x4203,0x4202,0x4401,0x4402,
    0x4404,0x4403,0x4406,0x4405,0x4200,0x4200,0x2a08,0x4406,
    0x4405,0x4404,0x4403,0x4402,0x4401,0x4400,0x4007,0x4208,
    0x4409,0x460a,0x480b,0x4a0c,0x2201,0x400d,0x420e,0x3200,
};

// VLC table register offsets and values (22 pairs from psb_H264.c)
inline constexpr uint32_t kH264VlcTableRegVals[22] = {
    0x00026000u, 0x000738a0u, 0x000828f4u, 0x000a312du,
    0x000b5959u, 0x000c517bu, 0x000d1196u, 0x000db1adu,
    0x000e21beu, 0x000e59c8u, 0x000e79cdu, 0x000eb1d3u,
    0x000ed1d8u, 0x000f09ddu, 0x000f71e7u, 0x000001f6u,
    0x1256a4ddu, 0x01489292u, 0x11248050u, 0x00000002u,
    0x00002a02u, 0x0108282au,
};

// --- DMAC Linked List descriptor (32 bytes, matches hwdefs/msvdx_dmac_linked_list.h) ---
struct MsvdxLldmaDesc {
    uint32_t w[8];
};
static_assert(sizeof(MsvdxLldmaDesc) == MSVDX_LLDMA_RECORD_SIZE, "LLDMA descriptor is 32 bytes");

enum class MsvdxLldmaKind : uint32_t {
    kVlcTable = 0,
    kBitstream,
    kRenderBuffVld,
    kH264PreloadSave,
    kH264PreloadRestore,
    kMpeg4FeStateSave,
    kMpeg4FeStateRestore,
    kVc1PreloadSave,
    kVc1PreloadRestore,
};

struct MsvdxLldmaDetail {
    uint32_t dev_dest;
    uint32_t pw;         // 0=32-bit, 1=16-bit, 2=8-bit
    uint32_t incr_size;  // 0=4B, 1=2B, 2=1B
    uint32_t incr;       // 0=off, 1=on
    bool sync;           // true=CMD_SLLDMA, false=CMD_LLDMA
    uint32_t mmu_group;  // 0 or 1
    uint32_t dir;        // 0=mem->periph, 1=periph->mem
    uint32_t burst;      // DMA_BURST_*
};

inline constexpr MsvdxLldmaDetail kMsvdxLldmaDetails[] = {
    // kVlcTable
    { kRegMsvdxVecVlcOff, 1u, 0u, 1u, true, 0u, 0u, 2u },
    // kBitstream
    { kRegVecShiftregStreamin, 2u, 2u, 0u, false, 0u, 0u, 4u },
    // kRenderBuffVld
    { kRegMtxSyscCdmat, 0u, 2u, 0u, true, 0u, 0u, 1u },
    // kH264PreloadSave (MTX -> host)
    { kRegMtxSyscCdmat, 0u, 2u, 0u, true, 1u, 1u, 1u },
    // kH264PreloadRestore (host -> MTX)
    { kRegMtxSyscCdmat, 0u, 2u, 0u, true, 1u, 0u, 1u },
    // kMpeg4FeStateSave (VEC RAM + 0x700 -> host)
    { kRegMsvdxVecRamOff + 0x0700u, 0u, 0u, 1u, true, 0u, 1u, 2u },
    // kMpeg4FeStateRestore (host -> VEC RAM + 0x700)
    { kRegMsvdxVecRamOff + 0x0700u, 0u, 0u, 1u, true, 0u, 0u, 2u },
    // kVc1PreloadSave (MTX -> host)
    { kRegMtxSyscCdmat, 0u, 2u, 0u, true, 1u, 1u, 1u },
    // kVc1PreloadRestore (host -> MTX)
    { kRegMtxSyscCdmat, 0u, 2u, 0u, true, 1u, 0u, 1u },
};

// --- Per-slice parsed H.264 header fields required by MSVDX ---
struct MsvdxH264Slice {
    uint32_t first_mb = 0;
    uint32_t slice_type = 2; // 0=P, 1=B, 2=I
    uint32_t direct_spatial = 0;
    uint32_t num_ref_l0_minus1 = 0;
    uint32_t num_ref_l1_minus1 = 0;
    uint8_t ref_list0[32]{}; // DPB slot indices (0..15) or 0xff unused
    uint8_t ref_list1[32]{};
    uint32_t luma_log2_weight_denom = 0;
    uint32_t chroma_log2_weight_denom = 0;
    int16_t luma_weight_l0[32]{};
    int16_t luma_offset_l0[32]{};
    int16_t chroma_weight_l0[32][2]{};
    int16_t chroma_offset_l0[32][2]{};
    int16_t luma_weight_l1[32]{};
    int16_t luma_offset_l1[32]{};
    int16_t chroma_weight_l1[32][2]{};
    int16_t chroma_offset_l1[32][2]{};
    uint32_t cabac_init_idc = 0;
    uint32_t slice_qpy = 26;
    uint32_t deblock_idc = 0;
    int32_t alpha_c0 = 0;
    int32_t beta = 0;
    uint32_t bit_offset = 0; // NAL header (8 bits) + unescaped slice header RBSP bits

    static bool build_ref_list(gpu::video::Bits& b, const gpu::video::H264& h,
                               const gpu::video::H264& prev, unsigned list,
                               unsigned count, unsigned type, unsigned* order,
                               uint8_t out_slots[32]) {
        const unsigned n = prev.num_refs;
        if (!n || n > gpu::video::max_h264_refs || count > 16u) return false;
        auto before = [&](unsigned a, unsigned z) {
            if (type == 0u) return a > z; // P-slice: most recent frame_num first
            const int32_t x = prev.refs[a].poc, y = prev.refs[z].poc;
            if ((x < h.poc) != (y < h.poc)) return (x < h.poc) != bool(list);
            return x < h.poc ? x > y : x < y;
        };
        unsigned sorted[32]{};
        for (unsigned i = 0; i < n; ++i) {
            unsigned j = i;
            while (j && before(i, sorted[j - 1])) {
                sorted[j] = sorted[j - 1];
                --j;
            }
            sorted[j] = i;
        }
        if (list == 0u) {
            for (unsigned i = 0; i < n; ++i) order[i] = sorted[i];
        } else if (n > 1u && !__builtin_memcmp(order, sorted, n * sizeof(unsigned))) {
            const unsigned tmp = sorted[0];
            sorted[0] = sorted[1];
            sorted[1] = tmp;
        }

        unsigned length = n;
        if (b.read()) { // ref_pic_list_modification_flag_l{0,1}
            const uint32_t mask = (1u << h.frame_bits) - 1u;
            uint32_t pred = h.frame;
            for (unsigned pos = 0; b.ok; ++pos) {
                const unsigned op = b.ue(3);
                if (op == 3u) break;
                if (op == 2u || pos == count || pos > length) return false;
                const unsigned step = b.ue(mask) + 1u;
                pred = (op ? pred + step : pred - step) & mask;
                unsigned ref = 0;
                while (ref < n && prev.refs[ref].frame != pred) ++ref;
                if (ref == n) return false;
                unsigned at = pos;
                while (at < length && sorted[at] != ref) ++at;
                if (at == length) ++length;
                while (at > pos) {
                    sorted[at] = sorted[at - 1];
                    --at;
                }
                sorted[pos] = ref;
            }
        }
        if (length < count) return false;
        for (unsigned i = 0; i < count; ++i) {
            const unsigned slot = prev.refs[sorted[i]].slot;
            if (slot >= kH264DpbSlots) return false;
            out_slots[i] = static_cast<uint8_t>(slot);
        }
        return b.ok;
    }

    static void read_weights(gpu::video::Bits& b, unsigned count, uint32_t y_denom, uint32_t c_denom,
                             int16_t* lw, int16_t* lo, int16_t (*cw)[2], int16_t (*co)[2]) {
        const int16_t y_def = static_cast<int16_t>(1u << y_denom);
        const int16_t c_def = static_cast<int16_t>(1u << c_denom);
        for (unsigned i = 0; i < count; ++i) {
            if (b.read()) {
                lw[i] = static_cast<int16_t>(b.se(128));
                lo[i] = static_cast<int16_t>(b.se(128));
            } else {
                lw[i] = y_def;
                lo[i] = 0;
            }
            if (b.read()) {
                for (unsigned c = 0; c < 2; ++c) {
                    cw[i][c] = static_cast<int16_t>(b.se(128));
                    co[i][c] = static_cast<int16_t>(b.se(128));
                }
            } else {
                cw[i][0] = cw[i][1] = c_def;
                co[i][0] = co[i][1] = 0;
            }
        }
    }

    bool parse(const gpu::video::H264& h, const gpu::video::H264& prev,
               const uint8_t* nal, uint32_t bytes) {
        *this = {};
        __builtin_memset(ref_list0, 0xff, sizeof(ref_list0));
        __builtin_memset(ref_list1, 0xff, sizeof(ref_list1));
        if (bytes < 2u || !h.width || !h.height || h.frame_bits > 16u || h.poc_bits > 16u) {
            return false;
        }
        gpu::video::Bits b(nal + 1, nal + bytes);
        first_mb = b.ue((h.width >> 4) * (h.height >> 4) - 1u);
        slice_type = b.ue(9) % 5u;
        if (slice_type > 2u || b.ue(255) != h.pps || b.read(h.frame_bits) != h.frame) {
            return false;
        }
        const bool idr = (nal[0] & 31u) == 5u;
        if (idr) (void)b.ue(65535);
        if (h.poc_type == 0u) (void)b.read(h.poc_bits);

        if (slice_type != 2u) {
            if (slice_type == 1u) direct_spatial = b.read();
            unsigned l0 = h.l0;
            unsigned l1 = (slice_type == 1u) ? h.l1 : 1u;
            if (b.read()) {
                l0 = b.ue(15) + 1u;
                if (slice_type == 1u) l1 = b.ue(15) + 1u;
            }
            num_ref_l0_minus1 = l0 - 1u;
            num_ref_l1_minus1 = (slice_type == 1u) ? (l1 - 1u) : 0u;

            unsigned order[gpu::video::max_h264_refs]{};
            if (!build_ref_list(b, h, prev, 0u, l0, slice_type, order, ref_list0)) return false;
            if (slice_type == 1u &&
                !build_ref_list(b, h, prev, 1u, l1, slice_type, order, ref_list1)) {
                return false;
            }
            if ((slice_type == 0u && h.weighted_pred) ||
                (slice_type == 1u && h.weighted_bipred == 1u)) {
                luma_log2_weight_denom = b.ue(7);
                chroma_log2_weight_denom = b.ue(7);
                read_weights(b, l0, luma_log2_weight_denom, chroma_log2_weight_denom,
                             luma_weight_l0, luma_offset_l0, chroma_weight_l0, chroma_offset_l0);
                if (slice_type == 1u) {
                    read_weights(b, l1, luma_log2_weight_denom, chroma_log2_weight_denom,
                                 luma_weight_l1, luma_offset_l1, chroma_weight_l1, chroma_offset_l1);
                }
            }
        }

        if (idr) {
            (void)b.read(2);
        } else if (h.reference && b.read()) {
            while (const unsigned op = b.ue(6)) {
                if (op != 1u) return false;
                (void)b.ue((1u << h.frame_bits) - 1u);
            }
        }
        cabac_init_idc = (slice_type != 2u && h.cabac) ? b.ue(2) : 0u;
        const int32_t q = 26 + h.qp + b.se(51);
        if (h.deblock) {
            deblock_idc = b.ue(2);
            if (deblock_idc != 1u) {
                alpha_c0 = b.se(6);
                beta = b.se(6);
            }
        }
        if (!b.ok || q < 0 || q > 51) return false;
        slice_qpy = static_cast<uint32_t>(q);
        bit_offset = 8u + b.consumed;
        return true;
    }
};

// --- Command Buffer & LLDMA builder (1:1 port of psb_cmdbuf.c + psb_H264.c) ---
struct MsvdxH264Buffers {
    uint32_t vlc_table_va = 0;
    uint32_t preload_va = 0;
    uint32_t ref_cache_va = 0;
    uint32_t target_luma_va = 0;
    uint32_t target_chroma_va = 0;
    uint32_t target_colocated_va = 0;
    uint32_t dpb_luma_va[kH264DpbSlots]{};
    uint32_t dpb_chroma_va[kH264DpbSlots]{};
    uint32_t dpb_colocated_va[kH264DpbSlots]{};
    int32_t dpb_poc[kH264DpbSlots]{};
    bool dpb_valid[kH264DpbSlots]{};
};

class MsvdxCmdBuf {
public:
    static constexpr uint32_t kCmdBytes   = 0x4000u; // 16 KiB command stream
    static constexpr uint32_t kLldmaBytes = 0x4000u; // 16 KiB LLDMA descriptors (512 descriptors)
    static constexpr uint32_t kTotalBytes = kCmdBytes + kLldmaBytes; // 32 KiB
    static constexpr uint32_t kMaxMsgs    = 32u;

    void reset(uint8_t* cpu_base, uint32_t gpu_va) {
        base_ = cpu_base;
        gpu_va_ = gpu_va;
        cmd_start_ = reinterpret_cast<uint32_t*>(cpu_base);
        cmd_ = cmd_start_;
        cmd_end_ = reinterpret_cast<uint32_t*>(cpu_base + kCmdBytes);
        lldma_ = reinterpret_cast<MsvdxLldmaDesc*>(cpu_base + kCmdBytes);
        lldma_end_ = reinterpret_cast<MsvdxLldmaDesc*>(cpu_base + kTotalBytes);
        reg_start_ = nullptr;
        rendec_block_start_ = nullptr;
        rendec_chunk_start_ = nullptr;
        skip_start_ = nullptr;
        skip_cond_ = 0u;
        msg_count_ = 0u;
        overflow_ = false;
    }

    bool ok() const { return !overflow_; }
    uint32_t msg_count() const { return msg_count_; }
    uint32_t* msgs() { return msgs_; }
    const uint32_t* msgs() const { return msgs_; }

    // Emit one H.264 slice into the command buffer and queue its FW_VA_RENDER message.
    bool emit_h264_slice(const gpu::video::H264& h,
                         const MsvdxSurfaceLayout& layout,
                         const MsvdxH264Buffers& bufs,
                         const MsvdxH264Slice& s,
                         uint32_t slice_index,
                         uint32_t context_id,
                         uint32_t bitstream_va,
                         uint32_t bitstream_bytes) {
        if (overflow_ || msg_count_ >= kMaxMsgs) return false;
        if (!bitstream_bytes || !h.width || !h.height) return false;

        // Profile mapping (psb_H264.c):
        // Constrained Baseline (66) > 720x576 uses Main (1/1) since krnl only accepts
        // progressive 1-slice-group streams without ASO/FMO.
        uint32_t profile = 1u, profile_idc = 1u;
        if (h.profile == 66u && h.width <= 720u && h.height <= 576u) {
            profile = 0u;
            profile_idc = 0u;
        } else if (h.profile == 100u) {
            profile = 2u;
            profile_idc = 3u;
        }

        const uint32_t width_mb = h.width >> 4;
        const uint32_t height_mb = h.height >> 4;
        const uint32_t size_mb = width_mb * height_mb;
        const uint32_t first_mb_x = s.first_mb % width_mb;
        const uint32_t first_mb_y = s.first_mb / width_mb;

        static constexpr uint8_t kSliceTypeMsvdx[3] = { 1u, 2u, 0u }; // P=1, B=2, I=0
        const uint32_t msvdx_slice_type = kSliceTypeMsvdx[s.slice_type];
        constexpr uint32_t kFieldTypeFrame = 2u;

        // Assemble SPS0 / PPS0 / PIC0 / SLICE0 / SLICE1 registers (1:1 psb_H264.c)
        const uint32_t reg_sps0 =
            (profile_idc << 12) |
            ((h.level >= 31u ? 1u : 0u) << 11) |
            ((h.direct ? 1u : 0u) << 10) |
            (1u << 9) | // chroma_format_idc = 1 (4:2:0)
            (1u << 8) | // frame_mbs_only_flag = 1 (progressive)
            ((width_mb - 1u) & 0x7fu);

        const uint32_t reg_pps0 =
            ((static_cast<uint32_t>(h.second_chroma) & 0x1fu) << 24) |
            ((static_cast<uint32_t>(h.chroma) & 0x1fu) << 16) |
            ((h.weighted_bipred & 3u) << 8) |
            ((h.cabac ? 1u : 0u) << 2) |
            ((h.constrained ? 1u : 0u) << 1) |
            (h.transform8 ? 1u : 0u);

        const uint32_t reg_pic0 =
            (((size_mb - 1u) & 0x1fffu) << 16) |
            (((height_mb - 1u) & 0x7fu) << 8) |
            ((h.reference ? 1u : 0u) << 3);

        const uint32_t slice0_params =
            ((s.direct_spatial & 1u) << 31) |
            ((s.deblock_idc & 3u) << 28) |
            ((static_cast<uint32_t>(s.alpha_c0) & 0xfu) << 24) |
            ((static_cast<uint32_t>(s.beta) & 0xfu) << 20) |
            (kFieldTypeFrame << 18) |
            (msvdx_slice_type << 16) |
            ((s.cabac_init_idc & 3u) << 14) |
            (slice_index & 0x3fffu);

        const uint32_t slice1_params =
            ((first_mb_y & 0x7fu) << 24) |
            ((first_mb_x & 0x7fu) << 16) |
            ((s.slice_qpy & 0x3fu) << 10) |
            ((s.num_ref_l1_minus1 & 0x1fu) << 5) |
            (s.num_ref_l0_minus1 & 0x1fu);

        // Compute DPB table length (at least max_refs, covering highest active slot)
        uint32_t dpb_entries = h.max_refs;
        for (uint32_t slot = 0; slot < kH264DpbSlots; ++slot) {
            if (bufs.dpb_valid[slot] && slot >= dpb_entries) dpb_entries = slot + 1u;
        }

        // 1. CMD_HEADER + Preload Save/Restore LLDMAs (psb__H264_FE_state)
        emit(kCmdHeader);
        uint32_t* p_slice_params = cmd_;
        emit(0u);
        const uint32_t save_off = lldma_create(bufs.preload_va, kH264PreloadBytes, 0u,
                                               MsvdxLldmaKind::kH264PreloadSave);
        emit(gpu_va_ + save_off);
        const uint32_t restore_off = lldma_create(bufs.preload_va, kH264PreloadBytes, 0u,
                                                  MsvdxLldmaKind::kH264PreloadRestore);
        emit(gpu_va_ + restore_off);

        // 2. Conditional-skip VLC table upload + register offsets (psb__H264_write_VLC_tables)
        skip_start(kSkipOnContextSwitch);
        lldma_write_cmd(bufs.vlc_table_va, sizeof(kH264VlcTableData), 0u,
                        MsvdxLldmaKind::kVlcTable);
        reg_start();
        for (uint32_t i = 0; i < 22u; ++i) {
            reg_set(kMsvdxMtxRegBase + kRegVecVlcTableAddr0 + i * 4u, kH264VlcTableRegVals[i]);
        }
        reg_end();
        skip_end();

        // 3. Shift-register bitstream setup + LLDMA (psb_cmdbuf_lldma_write_bitstream)
        emit(kCmdSrSetup | kCmdEnableRbduExtraction);
        emit(s.bit_offset);
        emit(bitstream_bytes);
        lldma_write_cmd(bitstream_va, bitstream_bytes, 0u, MsvdxLldmaKind::kBitstream);

        // 4. Front-end register block (psb__H264_build_register)
        reg_start();
        reg_set(kMsvdxMtxRegBase + kRegVecEntdecFeCtrl, (profile << 3) | 1u);
        reg_set(kMsvdxMtxRegBase + kRegVecH264FeSps0, reg_sps0);
        reg_set(kMsvdxMtxRegBase + kRegVecH264FePps0, reg_pps0);
        reg_set(kMsvdxMtxRegBase + kRegVecH264FeCurPic0, reg_pic0);
        reg_set(kMsvdxMtxRegBase + kRegVecH264FeSlice0, slice0_params);
        reg_set(kMsvdxMtxRegBase + kRegVecH264FeSlice1, slice1_params);
        reg_set(kMsvdxMtxRegBase + kRegVecH264FeSlice2, (s.first_mb & 0x3fffu) << 16);
        reg_end();

        // 5. RENDEC back-end parameter block (psb__H264_build_rendec_params)
        rendec_start();

        // CHUNK: Entdec back-end profile & mode
        rendec_chunk_start(kRegVecEntdecBeCtrl);
        emit((profile << 3) | 1u);
        rendec_chunk_end();

        // CHUNK: SEQ Registers (BE_SPS0..BE_REF0)
        rendec_chunk_start(kRegVecH264BeSps0);
        emit(reg_sps0);
        emit(reg_pps0);
        emit(reg_pic0);
        emit(slice0_params);
        emit(slice1_params);
        emit(bufs.target_colocated_va);
        emit(0u); // BE_LONGTERMFRAMEFLAG = 0 (krnl parser disallows long-term refs)
        rendec_chunk_end();

        // CHUNK: SCA (Flat_4x4_16 and Flat_8x8_16 IQ RAM — always write to avoid stale RAM)
        rendec_chunk_start(kRegMsvdxVecIqramOff);
        // 2x 8x8 (128B) + 6x 4x4 (96B) = 224 bytes = 56 dwords of 0x10101010
        for (uint32_t i = 0; i < 56u; ++i) emit(0x10101010u);
        rendec_chunk_end();

        // CHUNK: POC (B-slices)
        if (s.slice_type == 1u) {
            rendec_chunk_start(kRegVecH264BeFoc0);
            emit(msvdx_signtrunc17(h.poc));
            emit(msvdx_signtrunc17(h.poc));
            for (uint32_t i = 0; i < dpb_entries; ++i) {
                const int32_t p = bufs.dpb_valid[i] ? bufs.dpb_poc[i] : 0;
                emit(msvdx_signtrunc17(p));
                emit(msvdx_signtrunc17(p));
            }
            rendec_chunk_end();
        }

        // CHUNK: BIN (B-slice colocated picture, inverse L0 map, and RefPicList1)
        if (s.slice_type == 1u) {
            rendec_chunk_start(kRegVecH264BeColPic0);
            const uint8_t col_slot = s.ref_list1[0];
            if (col_slot < kH264DpbSlots && bufs.dpb_valid[col_slot]) {
                // Progressive frame: TopFieldOrderCnt == BottomFieldOrderCnt -> bottom_field_flag = 1
                emit(1u);
                emit(bufs.dpb_colocated_va[col_slot]);
            } else {
                emit(0u);
                emit(0xDEADBEEFu);
            }
            uint8_t list0_inv[32];
            __builtin_memset(list0_inv, 0xff, sizeof(list0_inv));
            for (int32_t i = static_cast<int32_t>(s.num_ref_l0_minus1); i >= 0; --i) {
                const uint8_t slot = s.ref_list0[i];
                if (slot < kH264DpbSlots) list0_inv[slot] = static_cast<uint8_t>(i);
            }
            for (uint32_t i = 0; i < 32u; i += 4u) {
                emit(static_cast<uint32_t>(list0_inv[i]) |
                     (static_cast<uint32_t>(list0_inv[i + 1]) << 8) |
                     (static_cast<uint32_t>(list0_inv[i + 2]) << 16) |
                     (static_cast<uint32_t>(list0_inv[i + 3]) << 24));
            }
            for (uint32_t i = 0; i <= s.num_ref_l1_minus1; i += 4u) {
                emit(static_cast<uint32_t>(s.ref_list1[i]) |
                     (static_cast<uint32_t>(s.ref_list1[i + 1]) << 8) |
                     (static_cast<uint32_t>(s.ref_list1[i + 2]) << 16) |
                     (static_cast<uint32_t>(s.ref_list1[i + 3]) << 24));
            }
            rendec_chunk_end();
        }

        // CHUNK: PIN (RefPicList0 for P and B slices)
        if (s.slice_type == 0u || s.slice_type == 1u) {
            rendec_chunk_start(kRegVecH264BeList0);
            for (uint32_t i = 0; i <= s.num_ref_l0_minus1; i += 4u) {
                emit(static_cast<uint32_t>(s.ref_list0[i]) |
                     (static_cast<uint32_t>(s.ref_list0[i + 1]) << 8) |
                     (static_cast<uint32_t>(s.ref_list0[i + 2]) << 16) |
                     (static_cast<uint32_t>(s.ref_list0[i + 3]) << 24));
            }
            rendec_chunk_end();
        }

        // CHUNK: DPB reference picture luma/chroma base addresses
        if (dpb_entries > 0u) {
            bool is_used[kH264DpbSlots]{};
            if (s.slice_type == 0u || s.slice_type == 1u) {
                for (uint32_t i = 0; i <= s.num_ref_l0_minus1; ++i) {
                    if (s.ref_list0[i] < kH264DpbSlots) is_used[s.ref_list0[i]] = true;
                }
            }
            if (s.slice_type == 1u) {
                for (uint32_t i = 0; i <= s.num_ref_l1_minus1; ++i) {
                    if (s.ref_list1[i] < kH264DpbSlots) is_used[s.ref_list1[i]] = true;
                }
            }
            rendec_chunk_start(kRegCmdsRefPicBaseAddrs);
            for (uint32_t i = 0; i < dpb_entries; ++i) {
                if (bufs.dpb_valid[i] && is_used[i]) {
                    emit(bufs.dpb_luma_va[i]);
                    emit(bufs.dpb_chroma_va[i]);
                } else {
                    emit(0xDEADBEEFu);
                    emit(0xDEADBEEFu);
                }
            }
            rendec_chunk_end();
        }

        // CHUNK: MVA and MVB (weighted prediction tables)
        if ((h.weighted_pred && s.slice_type == 0u) ||
            (h.weighted_bipred != 0u && s.slice_type == 1u)) {
            rendec_chunk_start(kRegCmdsH264WeightA);
            for (uint32_t i = 0; i < 32u; ++i) {
                if (i <= s.num_ref_l0_minus1) {
                    emit(((static_cast<uint32_t>(s.chroma_weight_l0[i][1]) & 0x1ffu) << 18) |
                         ((static_cast<uint32_t>(s.chroma_weight_l0[i][0]) & 0x1ffu) << 9) |
                         (static_cast<uint32_t>(s.luma_weight_l0[i]) & 0x1ffu));
                } else {
                    emit(0u);
                }
            }
            for (uint32_t i = 0; i < 32u; ++i) {
                if (i <= s.num_ref_l0_minus1) {
                    emit(((static_cast<uint32_t>(s.chroma_offset_l0[i][1]) & 0xffu) << 16) |
                         ((static_cast<uint32_t>(s.chroma_offset_l0[i][0]) & 0xffu) << 8) |
                         (static_cast<uint32_t>(s.luma_offset_l0[i]) & 0xffu));
                } else {
                    emit(0u);
                }
            }
            rendec_chunk_end();

            if (s.slice_type == 1u) {
                rendec_chunk_start(kRegCmdsH264WeightB);
                for (uint32_t i = 0; i < 32u; ++i) {
                    if (i <= s.num_ref_l1_minus1) {
                        emit(((static_cast<uint32_t>(s.chroma_weight_l1[i][1]) & 0x1ffu) << 18) |
                             ((static_cast<uint32_t>(s.chroma_weight_l1[i][0]) & 0x1ffu) << 9) |
                             (static_cast<uint32_t>(s.luma_weight_l1[i]) & 0x1ffu));
                    } else {
                        emit(0u);
                    }
                }
                for (uint32_t i = 0; i < 32u; ++i) {
                    if (i <= s.num_ref_l1_minus1) {
                        emit(((static_cast<uint32_t>(s.chroma_offset_l1[i][1]) & 0xffu) << 16) |
                             ((static_cast<uint32_t>(s.chroma_offset_l1[i][0]) & 0xffu) << 8) |
                             (static_cast<uint32_t>(s.luma_offset_l1[i]) & 0xffu));
                    } else {
                        emit(0u);
                    }
                }
                rendec_chunk_end();
            }
        }

        // CHUNK: SEQ Commands 1
        const uint32_t pic_size = (((height_mb * 16u - 1u) & 0xfffu) << 12) |
                                  ((width_mb * 16u - 1u) & 0xfffu);
        const uint32_t operating_mode =
            ((layout.stride_mode & 7u) << 24) |
            ((profile & 3u) << 20) |
            (1u << 16) | // CODEC_MODE = H.264
            (1u << 12);  // CHROMA_FORMAT = 4:2:0

        rendec_chunk_start(kRegCmdsDisplayPicSize);
        emit(pic_size); // DISPLAY_PICTURE_SIZE
        emit(pic_size); // CODED_PICTURE_SIZE
        emit(operating_mode);
        emit(bufs.target_luma_va);
        emit(bufs.target_chroma_va);
        emit(0u); // AUX_MSB unused in H.264
        emit(bufs.ref_cache_va);
        emit((kH264CacheRefOffset << 12) | kH264CacheRowOffset);
        emit(0u); // VC1 intensity comp unused
        emit(((s.chroma_log2_weight_denom & 7u) << 4) | (s.luma_log2_weight_denom & 7u));
        rendec_chunk_end();

        // CHUNK: SEQ Commands 2 (SLICE_PARAMS, also copied into CMD_HEADER word 1)
        const uint32_t mode_cfg = (h.weighted_pred ? 1u : 0u) | ((h.weighted_bipred & 3u) << 1);
        const uint32_t cmds_slice_params =
            ((h.constrained ? 1u : 0u) << 23) |
            ((mode_cfg & 0x1fu) << 17) |
            ((s.deblock_idc & 3u) << 12) |
            ((static_cast<uint32_t>(s.alpha_c0) & 0xfu) << 8) |
            ((static_cast<uint32_t>(s.beta) & 0xfu) << 4) |
            (kFieldTypeFrame << 2) |
            msvdx_slice_type;

        rendec_chunk_start(kRegCmdsSliceParams);
        emit(cmds_slice_params);
        if (!overflow_) *p_slice_params = cmds_slice_params;
        rendec_chunk_end();

        rendec_end();

        // 6. CMD_COMPLETION + top-level render message
        const uint32_t first_mb = ((first_mb_y & 0xffu) << 8) | (first_mb_x & 0xffu);
        const uint32_t last_mb = (((height_mb - 1u) & 0xffu) << 8) | ((width_mb - 1u) & 0xffu);
        const uint32_t flags = (slice_index == 0u ? kFwRenderIsFirstSlice : 0u);
        return finish_slice(context_id, operating_mode, first_mb, last_mb, flags);
    }

    // Complete the current slice command stream and append a FW_VA_RENDER message.
    bool finish_slice(uint32_t context_id, uint32_t operating_mode,
                      uint32_t first_mb, uint32_t last_mb, uint32_t flags) {
        emit(kCmdCompletion);
        if (overflow_ || msg_count_ >= kMaxMsgs) return false;

        // Trailing safety zero word without advancing cmd_ (matches psb_context_submit_cmdbuf)
        if (cmd_ < cmd_end_) *cmd_ = 0u;

        const uint32_t cmd_bytes = static_cast<uint32_t>(
            reinterpret_cast<uint8_t*>(cmd_) - reinterpret_cast<uint8_t*>(cmd_start_));
        if (cmd_bytes > MSVDX_RENDER_BUFFER_SIZE_MAX) return false;
        const uint32_t cmd_off = static_cast<uint32_t>(
            reinterpret_cast<uint8_t*>(cmd_start_) - base_);
        const uint32_t lldma_off = lldma_create(gpu_va_ + cmd_off, cmd_bytes, 0u,
                                                MsvdxLldmaKind::kRenderBuffVld);
        if (overflow_) return false;

        msvdx_render_params rp{};
        rp.buffer_size = cmd_bytes;
        rp.mmu_ptd = 0u; // filled by MsvdxCore::run_batch
        rp.lldma_va = gpu_va_ + lldma_off;
        rp.context = context_id;
        rp.fence = 0u;   // filled by MsvdxCore::run_batch
        rp.operating_mode = operating_mode;
        rp.first_mb_in_slice = first_mb;
        rp.last_mb_in_frame = last_mb;
        rp.flags = flags;

        uint32_t* msg = msgs_ + msg_count_ * (MSVDX_RENDER_MSG_SIZE / 4u);
        if (msvdx_render_msg_build(msg, &rp) != 0) return false;
        ++msg_count_;

        cmd_start_ = cmd_;
        return true;
    }

    // Apply per-batch flags before submitting msgs() to MsvdxCore::run_batch (1:1 psb_context_flush_cmdbuf).
    void finalize_batch() {
        for (uint32_t i = 0; i < msg_count_; ++i) {
            uint32_t* msg = msgs_ + i * (MSVDX_RENDER_MSG_SIZE / 4u);
            const bool last = (i + 1u == msg_count_);
            uint32_t flags = msg[7];
            flags |= kFwRenderIsVldNotMc;
            if (last) {
                flags |= kFwRenderHostInt | kFwLastSliceOfExtDma;
            } else {
                flags |= kFwRenderNoResponseMsg;
            }
            msg[7] = flags;
        }
    }

    // Low-level command-stream primitives shared by MPEG-2, MPEG-4, and VC-1 builders.
    uint32_t gpu_va() const { return gpu_va_; }
    uint32_t* cmd_ptr() const { return cmd_; }
    bool has_room_for_msg() const { return !overflow_ && msg_count_ < kMaxMsgs; }

    void emit(uint32_t v) {
        if (cmd_ < cmd_end_) *cmd_++ = v;
        else overflow_ = true;
    }

    void reg_start() {
        reg_start_ = cmd_;
        emit(0u);
    }

    void reg_set(uint32_t reg, uint32_t val) {
        emit(reg);
        emit(val);
    }

    void reg_end() {
        if (!overflow_ && reg_start_) {
            const uint32_t count = static_cast<uint32_t>((cmd_ - reg_start_) - 1u) / 2u;
            *reg_start_ = kCmdRegValPairWrite | count;
        }
        reg_start_ = nullptr;
    }

    void rendec_start() {
        rendec_block_start_ = cmd_;
        emit(0u); // MTX_CTRL_HEADER
        // SL_HDR: routing=1 (<<3), encoding=3 (<<0), num_symbols_less1=1 (<<16)
        emit((1u << 16) | (1u << 3) | 3u);
        emit(0u); // SL_NULL
    }

    void rendec_chunk_start(uint32_t dest_addr) {
        rendec_chunk_start_ = cmd_;
        // CK_HDR: encoding=3, start_address=(dest_addr >> 2) << 4
        emit((((dest_addr >> 2) & 0xfffu) << 4) | 3u);
    }

    void rendec_chunk_end() {
        if (!overflow_ && rendec_chunk_start_) {
            const uint32_t dwords = static_cast<uint32_t>(cmd_ - rendec_chunk_start_) - 1u;
            *rendec_chunk_start_ |= (((2u * dwords - 1u) & 0x7ffu) << 16);
        }
        rendec_chunk_start_ = nullptr;
    }

    void rendec_end() {
        const uint32_t block_size = static_cast<uint32_t>(cmd_ - rendec_block_start_);
        emit(7u); // SLICE_SEPARATOR: SL_SEP_SUFFIX = 7
        if (!overflow_ && rendec_block_start_) {
            rendec_block_start_[0] = kCmdRendecWrite | block_size;
        }
        rendec_block_start_ = nullptr;
    }

    void skip_start(uint32_t cond) {
        skip_cond_ = cond;
        skip_start_ = cmd_;
        emit(0u);
    }

    void skip_end() {
        if (!overflow_ && skip_start_) {
            const uint32_t words = static_cast<uint32_t>(cmd_ - (skip_start_ + 1u));
            *skip_start_ = kCmdConditionalSkip | (skip_cond_ << 20) | words;
        }
        skip_start_ = nullptr;
    }

    uint32_t lldma_create(uint32_t src_va, uint32_t size, uint32_t dest_off, MsvdxLldmaKind kind) {
        return lldma_create_internal(nullptr, src_va, size, dest_off, kind);
    }

    void lldma_write_cmd(uint32_t src_va, uint32_t size, uint32_t dest_off, MsvdxLldmaKind kind) {
        uint32_t* slot = (cmd_ < cmd_end_) ? cmd_++ : nullptr;
        if (!slot) {
            overflow_ = true;
            return;
        }
        (void)lldma_create_internal(slot, src_va, size, dest_off, kind);
    }

private:

    uint32_t lldma_create_internal(uint32_t* cmd_slot, uint32_t src_va, uint32_t size,
                                   uint32_t dest_off, MsvdxLldmaKind kind) {
        static constexpr uint32_t kWidthBytes[3] = { 4u, 2u, 1u };
        constexpr uint32_t kMaxDmaLen = 0xffffu;

        const MsvdxLldmaDetail& det = kMsvdxLldmaDetails[static_cast<uint32_t>(kind)];
        const uint32_t unit = kWidthBytes[det.pw];
        uint32_t count = size / unit;
        if (!count) {
            overflow_ = true;
            return 0u;
        }

        const uint32_t first_off = static_cast<uint32_t>(
            reinterpret_cast<uint8_t*>(lldma_) - base_);
        if (cmd_slot) {
            const uint32_t op = det.sync ? kCmdSlldma : kCmdLldma;
            *cmd_slot = op | (((gpu_va_ + first_off) >> 4) & 0x0fffffffu);
        }

        uint32_t dev_dest = det.dev_dest + dest_off;
        uint32_t cur_off = first_off;
        while (count) {
            if (lldma_ >= lldma_end_) {
                overflow_ = true;
                return first_off;
            }
            MsvdxLldmaDesc* d = lldma_++;
            __builtin_memset(d, 0, sizeof(*d));

            const bool more = count > kMaxDmaLen;
            const uint32_t chunk = more ? kMaxDmaLen : count;

            // Word 0: BSWAP(31)=0, DIR(30), PW(29:28)
            d->w[0] = ((det.dir & 1u) << 30) | ((det.pw & 3u) << 28);
            // Word 1: LIST_FIN(31), PI(18:17), INCR(16), LEN(15:0)
            d->w[1] = (more ? 0u : (1u << 31)) |
                      ((det.incr_size & 3u) << 17) |
                      ((det.incr & 1u) << 16) |
                      (chunk & 0xffffu);
            // Word 2: peripheral destination address
            d->w[2] = dev_dest;
            // Word 3: ACC_DEL(31:29)=0, BURST(28:26), EXT_SA/MMU_GROUP(3:0)
            d->w[3] = ((det.burst & 7u) << 26) | (det.mmu_group & 0xfu);
            // Word 4 & 5: 2D disabled (0)
            d->w[4] = 0u;
            d->w[5] = 0u;
            // Word 6: host/device source address
            d->w[6] = src_va;
            // Word 7: next descriptor pointer >> 4 (or 0 if final)
            if (more) {
                cur_off += MSVDX_LLDMA_RECORD_SIZE;
                d->w[7] = ((gpu_va_ + cur_off) >> 4) & 0x0fffffffu;
                if (det.incr) dev_dest += chunk * kWidthBytes[det.incr_size];
                src_va += chunk * unit;
                count -= chunk;
            } else {
                d->w[7] = 0u;
                count = 0u;
            }
        }
        return first_off;
    }

    uint8_t* base_ = nullptr;
    uint32_t gpu_va_ = 0u;
    uint32_t* cmd_start_ = nullptr;
    uint32_t* cmd_ = nullptr;
    uint32_t* cmd_end_ = nullptr;
    MsvdxLldmaDesc* lldma_ = nullptr;
    MsvdxLldmaDesc* lldma_end_ = nullptr;
    uint32_t* reg_start_ = nullptr;
    uint32_t* rendec_block_start_ = nullptr;
    uint32_t* rendec_chunk_start_ = nullptr;
    uint32_t* skip_start_ = nullptr;
    uint32_t skip_cond_ = 0u;
    uint32_t msgs_[kMaxMsgs * (MSVDX_RENDER_MSG_SIZE / 4u)]{};
    uint32_t msg_count_ = 0u;
    bool overflow_ = false;
};

} // namespace fb::poulsbo
