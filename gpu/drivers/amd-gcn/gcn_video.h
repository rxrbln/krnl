// AMD Radeon GCN (SI / CIK / VI) UVD 4/5/6 H.264 hardware video decode
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/amd-gcn/gcn_internal.h"
#include "video/decode.h"

namespace fb::gcn {

namespace uvd {

// UVD MMIO register byte offsets (identical dword offsets across UVD 4.2 / 5.0 / 6.0)
constexpr uintptr_t kRegGpcomVcpuCmd    = 0xEF0C; // mmUVD_GPCOM_VCPU_CMD    (0x3BC3 * 4)
constexpr uintptr_t kRegGpcomVcpuData0  = 0xEF10; // mmUVD_GPCOM_VCPU_DATA0  (0x3BC4 * 4)
constexpr uintptr_t kRegGpcomVcpuData1  = 0xEF14; // mmUVD_GPCOM_VCPU_DATA1  (0x3BC5 * 4)
constexpr uintptr_t kRegEngineCntl      = 0xEF18; // mmUVD_ENGINE_CNTL       (0x3BC6 * 4)
constexpr uintptr_t kRegNoOp            = 0xEFFC; // mmUVD_NO_OP             (0x3BFF * 4)
constexpr uintptr_t kRegLmiRbcIb64Hi    = 0xF198; // mmUVD_LMI_RBC_IB_64BIT_BAR_HIGH (0x3C66 * 4, UVD 5/6)
constexpr uintptr_t kRegLmiRbcIb64Lo    = 0xF19C; // mmUVD_LMI_RBC_IB_64BIT_BAR_LOW  (0x3C67 * 4, UVD 5/6)
constexpr uintptr_t kRegLmiRbcRb64Hi    = 0xF1A0; // mmUVD_LMI_RBC_RB_64BIT_BAR_HIGH (0x3C68 * 4, UVD 5/6)
constexpr uintptr_t kRegLmiRbcRb64Lo    = 0xF1A4; // mmUVD_LMI_RBC_RB_64BIT_BAR_LOW  (0x3C69 * 4, UVD 5/6)
constexpr uintptr_t kRegRbcIbBase       = 0xF684; // mmUVD_RBC_IB_BASE (UVD 4) / mmUVD_LMI_RBC_IB_VMID (UVD 5/6)
constexpr uintptr_t kRegRbcIbSize       = 0xF688; // mmUVD_RBC_IB_SIZE       (0x3DA2 * 4)
constexpr uintptr_t kRegRbcRbBase       = 0xF68C; // mmUVD_RBC_RB_BASE (UVD 4) / mmUVD_LMI_RBC_RB_VMID (UVD 5/6)
constexpr uintptr_t kRegRbcRbRptr       = 0xF690; // mmUVD_RBC_RB_RPTR       (0x3DA4 * 4)
constexpr uintptr_t kRegRbcRbWptr       = 0xF694; // mmUVD_RBC_RB_WPTR       (0x3DA5 * 4)
constexpr uintptr_t kRegRbcRbCntl       = 0xF6A4; // mmUVD_RBC_RB_CNTL       (0x3DA9 * 4)
constexpr uintptr_t kRegStatus          = 0xF6BC; // mmUVD_STATUS            (0x3DAF * 4)
constexpr uintptr_t kRegContextId       = 0xF6F4; // mmUVD_CONTEXT_ID        (0x3DBD * 4)

// PM4 Type-0 packet for UVD RBC ring & IB (dword register index in bits 15:0, count-1 in bits 29:16)
constexpr uint32_t pkt0(uintptr_t byte_reg, uint32_t count_minus_1 = 0) {
    return ((count_minus_1 & 0x3FFFu) << 16) | (static_cast<uint32_t>(byte_reg >> 2) & 0xFFFFu);
}
constexpr uint32_t pkt2() { return 2u << 30; }

// UVD VCPU GPCOM command IDs (shifted left by 1 when written to GPCOM_VCPU_CMD)
constexpr uint32_t kCmdMsgBuffer             = 0x000u;
constexpr uint32_t kCmdDpbBuffer             = 0x001u;
constexpr uint32_t kCmdDecodingTargetBuffer  = 0x002u;
constexpr uint32_t kCmdFeedbackBuffer        = 0x003u;
constexpr uint32_t kCmdSessionContextBuffer  = 0x005u;
constexpr uint32_t kCmdBitstreamBuffer       = 0x100u;
constexpr uint32_t kCmdItScalingTableBuffer  = 0x204u;
constexpr uint32_t kCmdContextBuffer         = 0x206u;

// UVD message types
constexpr uint32_t kMsgCreate  = 0u;
constexpr uint32_t kMsgDecode  = 1u;
constexpr uint32_t kMsgDestroy = 2u;

// UVD stream types
constexpr uint32_t kCodecH264     = 0u;
constexpr uint32_t kCodecH264Perf = 7u;

// UVD tiling/array modes (linear NV12 target for direct scanout/CPU readback)
constexpr uint32_t kTileLinear      = 0u;
constexpr uint32_t kArrayModeLinear = 0u;

// H.264 profiles
constexpr uint32_t kProfileBaseline = 0u;
constexpr uint32_t kProfileMain     = 1u;
constexpr uint32_t kProfileHigh     = 2u;

// Constants & session memory layout
constexpr uint32_t kRingBytes        = 16u * 1024u;
constexpr uint32_t kRingWords        = kRingBytes / 4u;
constexpr uint32_t kSessionCtxBytes  = 128u * 1024u;
constexpr uint32_t kItScalingBytes   = 992u;
constexpr uint32_t kFeedbackBytes    = 2048u;
constexpr uint32_t kStreams          = gpu::video::Decoder::sessions;
constexpr uint32_t kSlots            = gpu::video::Session::capacity;
constexpr uint32_t kMaxRefs          = gpu::video::max_h264_refs;

// Per-job page layout inside a stream slot (relative to slot base):
//   0x0000: UvdMsg (3300 bytes)
//   0x1000: IT scaling table (992 bytes)
//   0x1800: Feedback buffer (2048 bytes)
//   0x2000: Indirect buffer (512 bytes) + 4-byte completion fence at 0x2200
//   0x3000: Bitstream buffer (max_access_unit, rounded to 64 KiB)
//   bitstream_end: Linear NV12 decode target
constexpr uint32_t kOffMsg        = 0x0000u;
constexpr uint32_t kOffItScaling  = 0x1000u;
constexpr uint32_t kOffFeedback   = 0x1800u;
constexpr uint32_t kOffIb         = 0x2000u;
constexpr uint32_t kOffFence      = 0x2200u;
constexpr uint32_t kOffBitstream  = 0x3000u;
constexpr uint32_t kOffOutput     = (kOffBitstream + gpu::video::max_access_unit + 65535u) & ~65535u;

constexpr uint32_t align256(uint32_t n) { return (n + 255u) & ~255u; }
constexpr uint32_t align64(uint32_t n)  { return (n + 63u) & ~63u; }
constexpr uint32_t align64k(uint32_t n) { return (n + 65535u) & ~65535u; }
constexpr uint32_t target_pitch(uint32_t w) { return align256(w); }
constexpr uint32_t chroma_offset(uint32_t w, uint32_t h) { return target_pitch(w) * align64(h); }

// Wire structures matching AMD UVD 4/5/6 firmware ABI (Mesa ac_uvd_dec.h)
struct UvdH264 {
    uint32_t profile;
    uint32_t level;
    uint32_t sps_info_flags;
    uint32_t pps_info_flags;
    uint8_t  chroma_format;
    uint8_t  bit_depth_luma_minus8;
    uint8_t  bit_depth_chroma_minus8;
    uint8_t  log2_max_frame_num_minus4;
    uint8_t  pic_order_cnt_type;
    uint8_t  log2_max_pic_order_cnt_lsb_minus4;
    uint8_t  num_ref_frames;
    uint8_t  reserved_8bit;
    int8_t   pic_init_qp_minus26;
    int8_t   pic_init_qs_minus26;
    int8_t   chroma_qp_index_offset;
    int8_t   second_chroma_qp_index_offset;
    uint8_t  num_slice_groups_minus1;
    uint8_t  slice_group_map_type;
    uint8_t  num_ref_idx_l0_active_minus1;
    uint8_t  num_ref_idx_l1_active_minus1;
    uint16_t slice_group_change_rate_minus1;
    uint16_t reserved_16bit_1;
    uint8_t  scaling_list_4x4[6][16];
    uint8_t  scaling_list_8x8[2][64];
    uint32_t frame_num;
    uint32_t frame_num_list[16];
    int32_t  curr_field_order_cnt_list[2];
    int32_t  field_order_cnt_list[16][2];
    uint32_t decoded_pic_idx;
    uint32_t curr_pic_ref_frame_num;
    uint8_t  ref_frame_list[16];
    uint32_t reserved[122];
};
static_assert(sizeof(UvdH264) == 976, "UvdH264 layout mismatch");

struct UvdItScalingAvc {
    uint8_t scaling_list_4x4[6][16];
    uint8_t scaling_list_8x8[2][64];
};
static_assert(sizeof(UvdItScalingAvc) == 224, "UvdItScalingAvc layout mismatch");

struct UvdCreateBody {
    uint32_t stream_type;
    uint32_t session_flags;
    uint32_t asic_id;
    uint32_t width_in_samples;
    uint32_t height_in_samples;
    uint32_t dpb_buffer;
    uint32_t dpb_size;
    uint32_t dpb_model;
    uint32_t version_info;
};
static_assert(sizeof(UvdCreateBody) == 36, "UvdCreateBody layout mismatch");

struct UvdDecodeBody {
    uint32_t stream_type;
    uint32_t decode_flags;
    uint32_t width_in_samples;
    uint32_t height_in_samples;

    uint32_t dpb_buffer;
    uint32_t dpb_size;
    uint32_t dpb_model;
    uint32_t dpb_reserved;

    uint32_t db_offset_alignment;
    uint32_t db_pitch;
    uint32_t db_tiling_mode;
    uint32_t db_array_mode;
    uint32_t db_field_mode;
    uint32_t db_surf_tile_config;
    uint32_t db_aligned_height;
    uint32_t db_reserved;

    uint32_t use_addr_macro;

    uint32_t bsd_buffer;
    uint32_t bsd_size;

    uint32_t pic_param_buffer;
    uint32_t pic_param_size;
    uint32_t mb_cntl_buffer;
    uint32_t mb_cntl_size;

    uint32_t dt_buffer;
    uint32_t dt_pitch;
    uint32_t dt_tiling_mode;
    uint32_t dt_array_mode;
    uint32_t dt_field_mode;
    uint32_t dt_luma_top_offset;
    uint32_t dt_luma_bottom_offset;
    uint32_t dt_chroma_top_offset;
    uint32_t dt_chroma_bottom_offset;
    uint32_t dt_surf_tile_config;
    uint32_t dt_uv_surf_tile_config;
    uint32_t dt_wa_chroma_top_offset;
    uint32_t dt_wa_chroma_bottom_offset;

    uint32_t reserved[16];

    union {
        UvdH264  h264;
        uint32_t info[768];
    } codec;

    uint8_t extension_support;
    uint8_t reserved_8bit[3];
};
static_assert(sizeof(UvdDecodeBody) == 52 * 4 + 768 * 4 + 4, "UvdDecodeBody layout mismatch");

struct UvdMsg {
    uint32_t size;
    uint32_t msg_type;
    uint32_t stream_handle;
    uint32_t status_report_feedback_number;
    union {
        UvdCreateBody create;
        UvdDecodeBody decode;
    } body;
};
static_assert(sizeof(UvdMsg) == 16 + sizeof(UvdDecodeBody), "UvdMsg layout mismatch");
static_assert(sizeof(UvdMsg) == 3300, "UvdMsg must be 3300 bytes");

struct Layout {
    uint32_t session_ctx_bytes = 0; // 128 KiB on UVD 6 (VI), 0 on UVD 4/5
    uint32_t hw_ctx_bytes = 0;      // AVC context buffer on UVD 6 (VI)
    uint32_t dpb_bytes = 0;         // DPB reference surfaces
    uint32_t slot_bytes = 0;        // Per-slot msg/ib/bitstream/linear target
    uint32_t slots = 0;             // Active queue slots (<= kSlots)

    // Session layout in VRAM:
    //   0: create control page (16 KiB)
    //   16 KiB: destroy control page (16 KiB)
    //   32 KiB: session_ctx + hw_ctx
    //   ...: DPB buffer
    //   ...: slot[0 .. slots-1]
    static constexpr uint32_t kOffCreate  = 0u;
    static constexpr uint32_t kOffDestroy = 0x4000u;
    static constexpr uint32_t kOffCtx     = 0x8000u;

    uint32_t dpb_off() const { return align64k(kOffCtx + session_ctx_bytes + hw_ctx_bytes); }
    uint32_t slot_off(unsigned s) const { return dpb_off() + dpb_bytes + s * slot_bytes; }
    uint32_t total_bytes() const { return slot_off(slots); }
};

struct CmdBuf {
    uint32_t words[64]{};
    uint32_t count = 0;

    void emit(uint32_t w) { if (count < 64) words[count++] = w; }
    void reg(uintptr_t byte_reg, uint32_t val) {
        emit(pkt0(byte_reg, 0));
        emit(val);
    }
    void cmd(uint32_t id, uint64_t mc_addr) {
        reg(kRegGpcomVcpuData0, static_cast<uint32_t>(mc_addr));
        reg(kRegGpcomVcpuData1, static_cast<uint32_t>(mc_addr >> 32));
        reg(kRegGpcomVcpuCmd, id << 1);
    }
    void pad(uint32_t align_dw) {
        while (count & (align_dw - 1u)) emit(pkt2());
    }
};

// Pure packet & layout builders (shared by runtime and host unit tests)
Layout compute_layout(GcnGen gen, const gpu::video::FrameInfo& h);
void build_create_msg(UvdMsg& msg, GcnGen gen, uint32_t handle, const gpu::video::FrameInfo& h,
                      uint32_t dpb_size);
void build_destroy_msg(UvdMsg& msg, uint32_t handle);
void build_decode_msg(UvdMsg& msg, UvdItScalingAvc* its, GcnGen gen, uint32_t handle, uint32_t seq,
                      const gpu::video::Picture& pic, const gpu::video::H264& prev,
                      const Layout& lay);
CmdBuf build_create_ib(uint64_t msg_mc, uint64_t session_ctx_mc);
CmdBuf build_destroy_ib(uint64_t msg_mc);
CmdBuf build_decode_ib(uint64_t msg_mc, uint64_t dpb_mc, uint64_t session_ctx_mc,
                       uint64_t hw_ctx_mc, uint64_t its_mc, uint64_t fb_mc,
                       uint64_t bs_mc, uint64_t target_mc, bool perf_codec);
CmdBuf build_rbc_dispatch(GcnGen gen, uint64_t ib_mc, uint32_t ib_dw,
                          uint64_t fence_mc, uint32_t seq);

} // namespace uvd

struct UvdStream {
    uvd::Layout lay{};
    uint64_t    vram_off = 0;
    uint32_t    bytes = 0;
    uint32_t    handle = 0;
    uint32_t    retiring = 0;
    uint64_t    closed_us = 0;
    uint64_t    submitted_us[uvd::kSlots]{};
    uint32_t    pending_seq[uvd::kSlots]{};
    uint32_t    width = 0;
    uint32_t    height = 0;
};

struct UvdState {
    GcnDev*              dev = nullptr;
    gpu::video::Decoder  decoder{};
    UvdStream            streams[uvd::kStreams]{};
    uint32_t             ring_vram_off = 0;
    uint64_t             ring_mc = 0;
    uint32_t             probe_fence_off = 0;
    uint64_t             probe_fence_mc = 0;
    uint32_t             wptr = 0; // in dwords
    uint32_t             next_handle = 1;
    bool                 lost = false;
};

// Probe and attach UVD H.264 decode to `d->base.video` if UVD engine responds.
bool gcn_video_init(GcnDev* d);

// Attach UVD state with an already-reserved RBC ring offset (used by init and host tests).
bool gcn_video_attach(GcnDev* d, uint32_t ring_vram_off, uint32_t probe_fence_off, bool run_probe);

} // namespace fb::gcn
