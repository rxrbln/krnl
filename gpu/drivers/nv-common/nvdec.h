// NVIDIA VP5 / NVDEC (0x95B0 / 0xA0B0 / 0xB0B0 / 0xC1B0) H.264 hardware video decode
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-common/gpu.h"
#include "drivers/nv-common/pushbuf.h"
#include "video/decode.h"

namespace fb::nv {

// Falcon / NVDEC video decoder engine classes across Fermi..Pascal
inline constexpr uint32_t kClassNvdecFermi   = 0x95B0u; // GF119 / VP5
inline constexpr uint32_t kClassNvdecKepler  = 0xA0B0u; // GK104-GK208
inline constexpr uint32_t kClassNvdecMaxwell = 0xB0B0u; // GM107-GM206 (NVDEC1)
inline constexpr uint32_t kClassNvdecPascal  = 0xC1B0u; // GP100-GP108 (NVDEC2)

// Falcon / NVDEC method offsets (cl95b0 / cla0b0 / clb0b0 / clc1b0 / clc5b0)
namespace nvdec_mthd {
inline constexpr uint32_t kSetObject                = 0x0000u;
inline constexpr uint32_t kNop                      = 0x0100u;
inline constexpr uint32_t kSetApplicationId         = 0x0200u;
inline constexpr uint32_t kSetWatchdogTimer         = 0x0204u;
inline constexpr uint32_t kSemaphoreA               = 0x0240u;
inline constexpr uint32_t kSemaphoreB               = 0x0244u;
inline constexpr uint32_t kSemaphoreC               = 0x0248u;
inline constexpr uint32_t kExecute                  = 0x0300u;
inline constexpr uint32_t kSemaphoreD               = 0x0304u;
inline constexpr uint32_t kSetControlParams         = 0x0400u;
inline constexpr uint32_t kSetDrvPicSetupOffset     = 0x0404u;
inline constexpr uint32_t kSetInBufBaseOffset       = 0x0408u;
inline constexpr uint32_t kSetPictureIndex          = 0x040Cu;
inline constexpr uint32_t kSetSliceOffsetsBufOffset = 0x0410u;
inline constexpr uint32_t kSetColocDataOffset       = 0x0414u;
inline constexpr uint32_t kSetHistoryOffset         = 0x0418u;
inline constexpr uint32_t kSetDisplayBufSize        = 0x041Cu;
inline constexpr uint32_t kSetNvdecStatusOffset     = 0x0424u;
inline constexpr uint32_t kSetDisplayBufLumaOffset  = 0x0428u;
inline constexpr uint32_t kSetDisplayBufChromaOffset= 0x042Cu;
inline constexpr uint32_t kSetPictureLumaOffset0    = 0x0430u; // 17 slots (0x0430..0x0470)
inline constexpr uint32_t kSetPictureChromaOffset0  = 0x0474u; // 17 slots (0x0474..0x04B4)
inline constexpr uint32_t kH264SetMbhistBufOffset   = 0x0500u;

inline constexpr uint32_t kAppIdH264                = 3u;
inline constexpr uint32_t kCodecH264                = 3u;
} // namespace nvdec_mthd

// Official NVIDIA NVDEC H.264 firmware wire structures (nvdec_drv.h)
struct NvdecPass2Otf {
    uint32_t wrapped_session_key[4];
    uint32_t wrapped_content_key[4];
    uint32_t initialization_vector[4];
    uint32_t flags;
};
static_assert(sizeof(NvdecPass2Otf) == 52, "NvdecPass2Otf must be 52 bytes");

struct NvdecDpbEntry {
    // bits 6:0 index, 11:7 col_idx, 13:12 state (3=frame ref), 14 is_long_term,
    // 15 not_existing, 16 is_field, 20:17 top_field_marking, 24:21 bot_field_marking,
    // 25 output_memory_layout (0=NV12)
    uint32_t flags;
    uint32_t field_order_cnt[2];
    int32_t  frame_idx;
};
static_assert(sizeof(NvdecDpbEntry) == 16, "NvdecDpbEntry must be 16 bytes");

struct NvdecDisplayParam {
    uint32_t flags;
    int32_t  output_top[2];
    int32_t  output_bottom[2];
    uint32_t hist_start;
    uint32_t hist_end;
};
static_assert(sizeof(NvdecDisplayParam) == 28, "NvdecDisplayParam must be 28 bytes");

struct NvdecPass2OtfExt {
    uint32_t ssm_nums;
    uint32_t real_stream_length;
    uint32_t non_slice_and_drm;
};
static_assert(sizeof(NvdecPass2OtfExt) == 12, "NvdecPass2OtfExt must be 12 bytes");

struct NvdecH264Pic {
    NvdecPass2Otf encryption_params;
    uint8_t  eos[16];
    uint8_t  explicit_eos_present_flag;
    uint8_t  hint_dump_en;
    uint8_t  reserved0[2];
    uint32_t stream_len;
    uint32_t slice_count;
    uint32_t mbhist_buffer_size;
    uint32_t gptimer_timeout_value;

    // msvld_h264_seq_s
    int32_t  log2_max_pic_order_cnt_lsb_minus4;
    int32_t  delta_pic_order_always_zero_flag;
    int32_t  frame_mbs_only_flag;
    int32_t  pic_width_in_mbs;
    int32_t  frame_height_in_mbs;
    uint32_t surface_format; // bits 1:0 tileFormat, 4:2 gob_height

    // msvld_h264_pic_s
    int32_t  entropy_coding_mode_flag;
    int32_t  pic_order_present_flag;
    int32_t  num_ref_idx_l0_active_minus1;
    int32_t  num_ref_idx_l1_active_minus1;
    int32_t  deblocking_filter_control_present_flag;
    int32_t  redundant_pic_cnt_present_flag;
    int32_t  transform_8x8_mode_flag;

    // mspdec_h264_picture_setup_s
    uint32_t pitch_luma;
    uint32_t pitch_chroma;
    uint32_t luma_top_offset;
    uint32_t luma_bot_offset;
    uint32_t luma_frame_offset;
    uint32_t chroma_top_offset;
    uint32_t chroma_bot_offset;
    uint32_t chroma_frame_offset;
    uint32_t hist_buffer_size;

    // Packed H.264 control words matching nvdec_h264_pic_s bitfields
    uint32_t pic_flags0;
    uint32_t pic_flags1;

    int32_t       curr_field_order_cnt[2];
    NvdecDpbEntry dpb[16];
    uint8_t       weight_scale_4x4[6][16];
    uint8_t       weight_scale_8x8[2][64];

    // MVC setup (zero for non-MVC)
    uint8_t  num_inter_view_refs[2];
    uint8_t  reserved1[14];
    int8_t   inter_view_refidx[2][16];

    uint32_t lossless_flags;
    NvdecDisplayParam display_para;
    NvdecPass2OtfExt  ssm;
};
static_assert(sizeof(NvdecH264Pic) == 764, "NvdecH264Pic must match NVIDIA nvdec_h264_pic_s (764 bytes)");
static_assert(__builtin_offsetof(NvdecH264Pic, dpb) == 192, "NvdecH264Pic::dpb offset mismatch");
static_assert(__builtin_offsetof(NvdecH264Pic, display_para) == 724, "NvdecH264Pic::display_para offset mismatch");

// Constants and session layout
inline constexpr uint32_t kNvdecStreams     = gpu::video::Decoder::sessions;
inline constexpr uint32_t kNvdecSlots       = gpu::video::Session::capacity;
inline constexpr uint32_t kNvdecDpbSurfaces = 17u; // 16 refs + 1 current decode target
inline constexpr uint32_t kNvdecMaxSlices   = 255u;

struct NvdecLayout {
    uint32_t pitch = 0;         // 256-byte aligned NV12 stride
    uint32_t luma_bytes = 0;    // 256-byte aligned Y plane bytes
    uint32_t chroma_bytes = 0;  // 256-byte aligned UV plane bytes
    uint32_t surf_bytes = 0;    // luma + chroma per DPB surface (4 KiB aligned)
    uint32_t coloc_bytes = 0;   // co-located MV buffer
    uint32_t mbhist_bytes = 0;  // macroblock history buffer
    uint32_t history_bytes = 0; // decode history buffer
    uint32_t slot_bytes = 0;    // per-job pic_setup + slice_offsets + status + bitstream
    uint32_t slots = 0;

    // Offsets inside per-slot command/bitstream region:
    static constexpr uint32_t kSlotPicSetup  = 0x0000u; // 1024 bytes (NvdecH264Pic = 768 B)
    static constexpr uint32_t kSlotSlices    = 0x0400u; // 1024 bytes (256 * u32)
    static constexpr uint32_t kSlotStatus    = 0x0800u; // 4096 bytes (NVDEC status report)
    static constexpr uint32_t kSlotBitstream = 0x1800u; // max_access_unit + 256 B padding

    uint32_t mbhist_off() const { return coloc_bytes; }
    uint32_t history_off() const { return mbhist_off() + mbhist_bytes; }
    uint32_t dpb_off() const { return (history_off() + history_bytes + 4095u) & ~4095u; }
    uint32_t dpb_surf_off(unsigned idx) const { return dpb_off() + idx * surf_bytes; }
    uint32_t slots_off() const { return dpb_off() + kNvdecDpbSurfaces * surf_bytes; }
    uint32_t slot_off(unsigned s) const { return slots_off() + s * slot_bytes; }
    uint32_t total_bytes() const { return slot_off(slots); }
};

struct NvdecPushBuf {
    uint32_t words[96]{};
    uint32_t count = 0;

    void word(uint32_t w) { if (count < 96) words[count++] = w; }
    void mthd(uint32_t subc, uint32_t m, uint32_t v) {
        word(pb_hdr(kPbIncr, subc, m, 1));
        word(v);
    }
    void mthd_array(uint32_t subc, uint32_t m, const uint32_t* vals, uint32_t n) {
        word(pb_hdr(kPbIncr, subc, m, n));
        for (uint32_t i = 0; i < n; ++i) word(vals[i]);
    }
};

struct NvdecDecodeAddrs {
    uint64_t pic_setup_va = 0;
    uint64_t bitstream_va = 0;
    uint64_t slice_offsets_va = 0;
    uint64_t coloc_va = 0;
    uint64_t history_va = 0;
    uint64_t mbhist_va = 0;
    uint64_t status_va = 0;
    uint64_t luma_va[kNvdecDpbSurfaces]{};
    uint64_t chroma_va[kNvdecDpbSurfaces]{};
};

// Generation-specific channel submission callbacks (implemented by nv-fermi / nv-kepler / nv-maxwell)
struct NvdecOps {
    bool (*push)(void* drv, const uint32_t* words, uint32_t count, uint32_t& out_seq) = nullptr;
    bool (*fence_done)(void* drv, uint32_t seq) = nullptr;
    uint64_t (*clock_ns)(void* drv) = nullptr;
};

struct NvdecState;

// Pure helpers (shared by runtime and host unit tests)
[[nodiscard]] uint32_t nvdec_class(uint32_t chipset);
[[nodiscard]] NvdecLayout nvdec_layout(const gpu::video::FrameInfo& h);
[[nodiscard]] uint32_t nvdec_scan_slices(const uint8_t* data, uint32_t size,
                                         uint32_t slice_offsets[256]);
bool nvdec_build_h264_pic(NvdecH264Pic& out, uint32_t slice_offsets[256],
                          const gpu::video::Picture& pic, const gpu::video::H264& prev,
                          const uint8_t* data, const NvdecLayout& lay);
NvdecPushBuf nvdec_emit_decode(uint32_t subc, uint32_t cls, bool bind_object,
                               uint32_t pic_index, uint32_t err_frm_idx,
                               const NvdecDecodeAddrs& addrs);

// Attach an NVDEC H.264 decoder to `g.base.video` (returns non-null state on success).
NvdecState* nvdec_attach(Gpu& g, uint32_t cls, uint32_t subc, const NvdecOps& ops, void* drv);
void nvdec_detach(Gpu& g, NvdecState*& state);

} // namespace fb::nv
