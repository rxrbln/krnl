// NVIDIA VP5 / NVDEC (0x95B0 / 0xA0B0 / 0xB0B0 / 0xC1B0) H.264 hardware video decode
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-common/nvdec.h"
#include "core/mem.h"
#include "video/annexb.h"

namespace fb::nv {

namespace {

constexpr uint32_t align_up(uint32_t v, uint32_t a) { return (v + a - 1u) & ~(a - 1u); }

// Falcon methods take GPU virtual addresses shifted right by 8 (256-byte aligned, 40-bit VA).
inline uint32_t va_hi(uint64_t va) { return static_cast<uint32_t>(va >> 8); }

constexpr uint8_t kH264Eos[16] = {
    0x00, 0x00, 0x01, 0x0b, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x0b, 0x00, 0x00, 0x00, 0x00,
};

struct NvdecStream {
    NvdecLayout lay{};
    uint64_t    vram_off = 0; // relative to g.base.pixels (scanout_vram + vram_off = physical VRAM)
    uint32_t    bytes = 0;
    uint32_t    width = 0;
    uint32_t    height = 0;
    uint32_t    frame_num = 0;
    uint32_t    retire_seq = 0;
    uint64_t    closed_ns = 0;
    bool        active = false;
    bool        retiring = false;

    struct Frame {
        uint32_t dpb_slot = kNvdecDpbSurfaces; // surface index in [0..16], or kNvdecDpbSurfaces if saved/unused
        uint32_t seq = 0;
        uint64_t submitted_ns = 0;
        uint64_t saved_off = 0; // snapshot VRAM offset if dpb_slot was recycled before complete()
        uint32_t saved_bytes = 0;
    } frames[kNvdecSlots]{};
};

} // namespace

struct NvdecState {
    Gpu*                gpu = nullptr;
    uint32_t            cls = 0;
    uint32_t            subc = 0;
    NvdecOps            ops{};
    void*               drv = nullptr;
    bool                bound = false;
    bool                lost = false;
    gpu::video::Decoder decoder{};
    NvdecStream         streams[kNvdecStreams]{};
};

uint32_t nvdec_class(uint32_t chipset) {
    if (chipset >= 0x130u && chipset <= 0x13fu) return kClassNvdecPascal;  // GP10x (0xC1B0)
    if (chipset >= 0x110u && chipset <= 0x12fu) return kClassNvdecMaxwell; // GM10x/GM20x (0xB0B0)
    if (chipset >= 0x0e0u && chipset <= 0x10fu) return kClassNvdecKepler;  // GK10x/GK11x/GK20x (0xA0B0)
    if (chipset >= 0x0c0u && chipset <= 0x0dfu) return kClassNvdecFermi;   // GF10x/GF11x VP5 (0x95B0)
    return 0u;
}

NvdecLayout nvdec_layout(const gpu::video::FrameInfo& h) {
    const uint32_t w = align_up(h.width, 16u);
    const uint32_t y = align_up(h.height, 16u);
    const uint32_t mb_w = w / 16u;
    const uint32_t mb_h = y / 16u;

    NvdecLayout l{};
    l.pitch = align_up(w, 256u);
    l.luma_bytes = align_up(l.pitch * align_up(y, 16u), 256u);
    l.chroma_bytes = align_up(l.pitch * align_up(y / 2u, 16u), 256u);
    l.surf_bytes = align_up(l.luma_bytes + l.chroma_bytes, 4096u);

    // NVIDIA NVDEC H.264 scratch sizes (Mesa NVK video/decode/h264.rs compute_opaque_buffer_sizes)
    const uint32_t coloc_per_ref = align_up(align_up(mb_h, 2u) * mb_w * 64u, 256u);
    l.coloc_bytes = align_up(coloc_per_ref * kNvdecDpbSurfaces, 4096u);
    l.mbhist_bytes = align_up(align_up(mb_w * 104u, 256u), 4096u);
    l.history_bytes = align_up(align_up(mb_w * 0x300u, 512u), 4096u);

    l.slot_bytes = align_up(NvdecLayout::kSlotBitstream + gpu::video::max_access_unit + 256u, 4096u);
    l.slots = h.queue_depth(kNvdecSlots);
    if (l.slots == 0) l.slots = 1;
    return l;
}

uint32_t nvdec_scan_slices(const uint8_t* data, uint32_t size, uint32_t slice_offsets[256]) {
    __builtin_memset(slice_offsets, 0, 256u * sizeof(uint32_t));
    if (!data || size < 5u) return 0u;

    uint32_t count = 0u;
    uint32_t pos = gpu::video::start_code(data, 0u, size);
    while (pos + 3u < size && count < kNvdecMaxSlices) {
        // start_code() returns the 3-byte 00 00 01 prefix; include a preceding 0x00 for 4-byte prefixes.
        const uint32_t start = (pos > 0u && data[pos - 1u] == 0u) ? (pos - 1u) : pos;
        const uint32_t nal_off = pos + 3u;
        const uint8_t nal_type = data[nal_off] & 0x1fu;
        if (nal_type == 1u || nal_type == 5u) {
            slice_offsets[count++] = start;
        }
        pos = gpu::video::start_code(data, nal_off + 1u, size);
    }
    if (count > 0u) slice_offsets[count] = size;
    return count;
}

bool nvdec_build_h264_pic(NvdecH264Pic& out, uint32_t slice_offsets[256],
                          const gpu::video::Picture& pic, const gpu::video::H264& prev,
                          const uint8_t* data, const NvdecLayout& lay) {
    const auto& h = pic.state;
    if (!h.valid_extent() || ((h.width | h.height) & 15u) || h.ten_bit ||
        h.slot >= kNvdecDpbSurfaces || !data || pic.size < 5u)
        return false;

    const uint32_t slices = nvdec_scan_slices(data, pic.size, slice_offsets);
    if (slices == 0u) return false;

    __builtin_memset(&out, 0, sizeof(out));
    __builtin_memcpy(out.eos, kH264Eos, sizeof(kH264Eos));
    out.explicit_eos_present_flag = 1u;
    out.stream_len = pic.size;
    out.slice_count = slices;
    out.mbhist_buffer_size = lay.mbhist_bytes;

    // Sequence parameters (msvld_h264_seq_s)
    out.log2_max_pic_order_cnt_lsb_minus4 = h.poc_bits >= 4u ? static_cast<int32_t>(h.poc_bits - 4u) : 0;
    out.delta_pic_order_always_zero_flag = 0;
    out.frame_mbs_only_flag = 1;
    out.pic_width_in_mbs = static_cast<int32_t>(h.width / 16u);
    out.frame_height_in_mbs = static_cast<int32_t>(h.height / 16u);
    // tileFormat=0 (linear/TBL pitch), gob_height=0
    out.surface_format = 0u;

    // Picture parameters (msvld_h264_pic_s)
    out.entropy_coding_mode_flag = h.cabac ? 1 : 0;
    out.pic_order_present_flag = 0;
    out.num_ref_idx_l0_active_minus1 = h.l0 ? static_cast<int32_t>(h.l0 - 1u) : 0;
    out.num_ref_idx_l1_active_minus1 = h.l1 ? static_cast<int32_t>(h.l1 - 1u) : 0;
    out.deblocking_filter_control_present_flag = h.deblock ? 1 : 0;
    out.redundant_pic_cnt_present_flag = 0;
    out.transform_8x8_mode_flag = h.transform8 ? 1 : 0;

    // Surface pitches and offsets (mspdec_h264_picture_setup_s)
    out.pitch_luma = lay.pitch;
    out.pitch_chroma = lay.pitch;
    out.luma_top_offset = 0u;
    out.luma_bot_offset = 0u;
    out.luma_frame_offset = 0u;
    out.chroma_top_offset = 0u;
    out.chroma_bot_offset = 0u;
    out.chroma_frame_offset = 0u;
    out.hist_buffer_size = lay.history_bytes >> 8;

    // Pack pic_flags0 matching nvdec_h264_pic_s bits:
    //   0: MbaffFrameFlag (0)
    //   1: direct_8x8_inference_flag
    //   2: weighted_pred_flag
    //   3: constrained_intra_pred_flag
    //   4: ref_pic_flag
    //   5: field_pic_flag (0)
    //   6: bottom_field_flag (0)
    //   7: second_field (0)
    //   11:8: log2_max_frame_num_minus4
    //   13:12: chroma_format_idc (1 = 4:2:0)
    //   15:14: pic_order_cnt_type
    //   21:16: pic_init_qp_minus26 (signed 6-bit)
    //   26:22: chroma_qp_index_offset (signed 5-bit)
    //   31:27: second_chroma_qp_index_offset (signed 5-bit)
    const uint32_t fnum_m4 = h.frame_bits >= 4u ? ((h.frame_bits - 4u) & 0xfu) : 0u;
    out.pic_flags0 = (h.direct ? (1u << 1) : 0u) |
                     (h.weighted_pred ? (1u << 2) : 0u) |
                     (h.constrained ? (1u << 3) : 0u) |
                     (h.reference ? (1u << 4) : 0u) |
                     (fnum_m4 << 8) |
                     (1u << 12) |
                     ((h.poc_type & 3u) << 14) |
                     ((static_cast<uint32_t>(h.qp) & 0x3fu) << 16) |
                     ((static_cast<uint32_t>(h.chroma) & 0x1fu) << 22) |
                     ((static_cast<uint32_t>(h.second_chroma) & 0x1fu) << 27);

    // Pack pic_flags1 matching nvdec_h264_pic_s bits:
    //   1:0: weighted_bipred_idc
    //   8:2: CurrPicIdx
    //   13:9: CurrColIdx
    //   29:14: frame_num
    //   30: frame_surfaces (1 = frame surface)
    //   31: output_memory_layout (0 = NV12)
    out.pic_flags1 = (h.weighted_bipred & 3u) |
                     ((h.slot & 0x7fu) << 2) |
                     ((h.slot & 0x1fu) << 9) |
                     ((h.frame & 0xffffu) << 14) |
                     (1u << 30);

    out.curr_field_order_cnt[0] = h.poc;
    out.curr_field_order_cnt[1] = h.poc;

    // Populate DPB entries from previous state (cleared on IDR)
    const unsigned num_refs = pic.idr ? 0u : prev.num_refs;
    for (unsigned i = 0; i < num_refs && i < 16u; ++i) {
        const auto& ref = prev.refs[i];
        if (ref.slot >= kNvdecDpbSurfaces) return false;
        auto& dpb = out.dpb[i];
        // state=3 (top+bottom progressive frame ref), marking=1 (short-term) or 2 (long-term)
        const uint32_t mark = ref.long_term ? 2u : 1u;
        dpb.flags = (ref.slot & 0x7fu) |
                    ((ref.slot & 0x1fu) << 7) |
                    (3u << 12) |
                    (ref.long_term ? (1u << 14) : 0u) |
                    (mark << 17) |
                    (mark << 21);
        dpb.field_order_cnt[0] = static_cast<uint32_t>(ref.poc);
        dpb.field_order_cnt[1] = static_cast<uint32_t>(ref.poc);
        dpb.frame_idx = static_cast<int32_t>(ref.frame);
    }

    // Default flat-16 scaling matrices (raster scan order)
    __builtin_memset(out.weight_scale_4x4, 16, sizeof(out.weight_scale_4x4));
    __builtin_memset(out.weight_scale_8x8, 16, sizeof(out.weight_scale_8x8));
    return true;
}

NvdecPushBuf nvdec_emit_decode(uint32_t subc, uint32_t cls, bool bind_object,
                               uint32_t pic_index, uint32_t err_frm_idx,
                               const NvdecDecodeAddrs& addrs) {
    using namespace nvdec_mthd;
    NvdecPushBuf pb{};

    if (bind_object) {
        pb.mthd(subc, kSetObject, cls);
    }
    pb.mthd(subc, kSetApplicationId, kAppIdH264);

    // Control params: codec=H264(3), gptimer_on(bit 4), err_conceal_on(bit 6),
    // error_frm_idx(bits 12:7), mbtimer_on(bit 13)
    const uint32_t ctrl = kCodecH264 | (1u << 4) | (1u << 6) |
                          ((err_frm_idx & 0x3fu) << 7) | (1u << 13);
    pb.mthd(subc, kSetControlParams, ctrl);
    pb.mthd(subc, kSetDrvPicSetupOffset, va_hi(addrs.pic_setup_va));
    pb.mthd(subc, kSetInBufBaseOffset, va_hi(addrs.bitstream_va));
    pb.mthd(subc, kSetPictureIndex, pic_index);
    pb.mthd(subc, kSetSliceOffsetsBufOffset, va_hi(addrs.slice_offsets_va));
    pb.mthd(subc, kSetColocDataOffset, va_hi(addrs.coloc_va));
    pb.mthd(subc, kSetHistoryOffset, va_hi(addrs.history_va));
    pb.mthd(subc, kSetNvdecStatusOffset, va_hi(addrs.status_va));

    uint32_t luma_hi[kNvdecDpbSurfaces];
    uint32_t chroma_hi[kNvdecDpbSurfaces];
    for (uint32_t i = 0; i < kNvdecDpbSurfaces; ++i) {
        luma_hi[i] = va_hi(addrs.luma_va[i]);
        chroma_hi[i] = va_hi(addrs.chroma_va[i]);
    }
    pb.mthd_array(subc, kSetPictureLumaOffset0, luma_hi, kNvdecDpbSurfaces);
    pb.mthd_array(subc, kSetPictureChromaOffset0, chroma_hi, kNvdecDpbSurfaces);
    pb.mthd(subc, kH264SetMbhistBufOffset, va_hi(addrs.mbhist_va));
    pb.mthd(subc, kExecute, 0u);
    return pb;
}

namespace {

inline uint8_t* vram_ptr(Gpu& g, uint64_t bo_off) {
    return reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(g.base.pixels)) + bo_off;
}

inline uint64_t bo_va(const Gpu& g, uint64_t bo_off) {
    return kVmBase + g.scanout_vram + bo_off;
}

bool nvdec_reap(void* opaque);

void free_stream_mem(Gpu& g, NvdecStream& s) {
    if (!g.base.vram_give) return;
    for (auto& f : s.frames) {
        if (f.saved_bytes) {
            g.base.vram_give(&g.base, f.saved_off, f.saved_bytes);
            f.saved_off = 0;
            f.saved_bytes = 0;
        }
    }
    if (s.bytes) {
        g.base.vram_give(&g.base, s.vram_off, s.bytes);
        s.vram_off = 0;
        s.bytes = 0;
    }
}

void nvdec_close(void* opaque, unsigned idx) {
    auto& st = *static_cast<NvdecState*>(opaque);
    if (idx >= kNvdecStreams) return;
    auto& s = st.streams[idx];
    if (!s.active) return;

    s.active = false;
    s.retiring = true;
    s.closed_ns = st.ops.clock_ns ? st.ops.clock_ns(st.drv) : 0ull;

    // Immediately reap if last submitted fence has already completed
    if (s.retire_seq == 0u || (st.ops.fence_done && st.ops.fence_done(st.drv, s.retire_seq))) {
        free_stream_mem(*st.gpu, s);
        s = NvdecStream{};
        return;
    }
    st.decoder.reap = nvdec_reap;
}

bool nvdec_reap(void* opaque) {
    auto& st = *static_cast<NvdecState*>(opaque);
    bool pending = false;
    for (auto& s : st.streams) {
        if (!s.retiring) continue;
        const bool done = s.retire_seq == 0u ||
                          (st.ops.fence_done && st.ops.fence_done(st.drv, s.retire_seq));
        if (!done) {
            const uint64_t now = st.ops.clock_ns ? st.ops.clock_ns(st.drv) : 0ull;
            if (now - s.closed_ns < 2000ull * kMsec) {
                pending = true;
                continue;
            }
            st.lost = true;
            st.decoder.reap = nullptr;
            return false;
        }
        free_stream_mem(*st.gpu, s);
        s = NvdecStream{};
    }
    if (!pending) st.decoder.reap = nullptr;
    return pending;
}

int32_t nvdec_submit(void* opaque, unsigned idx, const gpu::video::AccessUnit& pic,
                     const gpu::video::AccessUnit& prev, const uint8_t* data, uint32_t) {
    auto& st = *static_cast<NvdecState*>(opaque);
    Gpu& g = *st.gpu;
    if (st.lost || g.base.hw_lost) return abi::kErrIo;
    if (pic.codec != gpu::video::Codec::H264) return abi::kErrNotImpl;
    if (idx >= kNvdecStreams * kNvdecSlots) return abi::kErrInval;

    const unsigned stream_idx = idx / kNvdecSlots;
    const unsigned slot_idx = idx % kNvdecSlots;
    auto& s = st.streams[stream_idx];
    if (s.retiring) return abi::kErrAgain;

    const auto& h = pic.avc.state;
    if (h.ten_bit || !h.valid_extent() || h.slot >= kNvdecDpbSurfaces) return abi::kErrNotImpl;

    // Lazy allocation on first frame of a stream
    if (!s.active) {
        if (!g.base.vram_take || !g.base.vram_give) return abi::kErrIo;
        const NvdecLayout lay = nvdec_layout(h);
        const uint32_t total = lay.total_bytes();
        uint64_t off = 0;
        if (!g.base.vram_take(&g.base, total, 4096u, off)) return abi::kErrNoMem;

        __builtin_memset(vram_ptr(g, off), 0, total);
        s.lay = lay;
        s.vram_off = off;
        s.bytes = total;
        s.width = h.width;
        s.height = h.height;
        s.frame_num = 0;
        s.active = true;
    }

    if (slot_idx >= s.lay.slots) return abi::kErrInval;

    // Build H.264 picture setup & slice offset table before mutating DPB
    NvdecH264Pic pic_setup{};
    uint32_t slice_offsets[256]{};
    if (!nvdec_build_h264_pic(pic_setup, slice_offsets, pic.avc, prev.avc.state, data, s.lay))
        return abi::kErrNotImpl;

    // Preserve any uncompleted reordered frame whose DPB surface is about to be overwritten
    for (unsigned i = 0; i < s.lay.slots; ++i) {
        auto& f = s.frames[i];
        if (f.dpb_slot != h.slot) continue;
        if (!f.saved_bytes) {
            uint64_t snap_off = 0;
            if (!g.base.vram_take(&g.base, s.lay.surf_bytes, 4096u, snap_off))
                return abi::kErrNoMem;
            f.saved_off = snap_off;
            f.saved_bytes = s.lay.surf_bytes;
        }
        const uint64_t src_off = s.vram_off + s.lay.dpb_surf_off(h.slot);
        __builtin_memcpy(vram_ptr(g, f.saved_off), vram_ptr(g, src_off), s.lay.surf_bytes);
        f.dpb_slot = kNvdecDpbSurfaces;
    }

    // Upload pic_setup, slice_offsets, zero status, and bitstream into job slot
    const uint64_t jbase = s.vram_off + s.lay.slot_off(slot_idx);
    __builtin_memcpy(vram_ptr(g, jbase + NvdecLayout::kSlotPicSetup), &pic_setup, sizeof(pic_setup));
    __builtin_memcpy(vram_ptr(g, jbase + NvdecLayout::kSlotSlices), slice_offsets, sizeof(slice_offsets));
    __builtin_memset(vram_ptr(g, jbase + NvdecLayout::kSlotStatus), 0, 4096u);
    __builtin_memcpy(vram_ptr(g, jbase + NvdecLayout::kSlotBitstream), data, pic.size);
    const uint32_t pad = (-pic.size) & 255u;
    if (pad) __builtin_memset(vram_ptr(g, jbase + NvdecLayout::kSlotBitstream + pic.size), 0, pad);
    if (g.ops) g.bar_flush();

    NvdecDecodeAddrs addrs{};
    addrs.pic_setup_va = bo_va(g, jbase + NvdecLayout::kSlotPicSetup);
    addrs.slice_offsets_va = bo_va(g, jbase + NvdecLayout::kSlotSlices);
    addrs.status_va = bo_va(g, jbase + NvdecLayout::kSlotStatus);
    addrs.bitstream_va = bo_va(g, jbase + NvdecLayout::kSlotBitstream);
    addrs.coloc_va = bo_va(g, s.vram_off);
    addrs.mbhist_va = bo_va(g, s.vram_off + s.lay.mbhist_off());
    addrs.history_va = bo_va(g, s.vram_off + s.lay.history_off());
    for (uint32_t i = 0; i < kNvdecDpbSurfaces; ++i) {
        const uint64_t surf_va = bo_va(g, s.vram_off + s.lay.dpb_surf_off(i));
        addrs.luma_va[i] = surf_va;
        addrs.chroma_va[i] = surf_va + s.lay.luma_bytes;
    }

    const uint32_t err_idx = h.max_refs ? (s.frame_num % h.max_refs) : 0u;
    const NvdecPushBuf pb = nvdec_emit_decode(st.subc, st.cls, !st.bound, s.frame_num, err_idx, addrs);

    uint32_t seq = 0;
    if (!st.ops.push || !st.ops.push(st.drv, pb.words, pb.count, seq)) {
        st.lost = true;
        return abi::kErrIo;
    }
    st.bound = true;

    auto& fr = s.frames[slot_idx];
    fr.dpb_slot = h.slot;
    fr.seq = seq;
    fr.submitted_ns = st.ops.clock_ns ? st.ops.clock_ns(st.drv) : 0ull;
    s.retire_seq = seq;
    ++s.frame_num;
    return 0;
}

int32_t nvdec_complete(void* opaque, unsigned idx, uint32_t, gpu::video::Output out,
                       const gpu::video::FrameInfo& h) {
    auto& st = *static_cast<NvdecState*>(opaque);
    Gpu& g = *st.gpu;
    if (st.lost || g.base.hw_lost) return abi::kErrIo;
    if (idx >= kNvdecStreams * kNvdecSlots) return abi::kErrInval;

    const unsigned stream_idx = idx / kNvdecSlots;
    const unsigned slot_idx = idx % kNvdecSlots;
    auto& s = st.streams[stream_idx];
    if (!s.active || slot_idx >= s.lay.slots) return abi::kErrIo;

    auto& fr = s.frames[slot_idx];
    if (st.ops.fence_done && !st.ops.fence_done(st.drv, fr.seq)) {
        const uint64_t now = st.ops.clock_ns ? st.ops.clock_ns(st.drv) : 0ull;
        if (now - fr.submitted_ns < 2000ull * kMsec) return abi::kErrAgain;
        st.lost = true;
        return abi::kErrIo;
    }

    const bool from_saved = fr.dpb_slot >= kNvdecDpbSurfaces;
    if (from_saved && !fr.saved_bytes) return abi::kErrIo;
    const uint64_t surf_off = from_saved ? fr.saved_off
                                         : (s.vram_off + s.lay.dpb_surf_off(fr.dpb_slot));
    fr.dpb_slot = kNvdecDpbSurfaces;

    auto release_saved = [&]() {
        if (from_saved && fr.saved_bytes && g.base.vram_give) {
            g.base.vram_give(&g.base, fr.saved_off, fr.saved_bytes);
            fr.saved_off = 0;
            fr.saved_bytes = 0;
        }
    };

    if (!out.width && !out.cpu && out.gpu == UINT64_MAX) {
        release_saved();
        return 0;
    }
    if (out.width) {
        release_saved();
        return abi::kErrNotImpl;
    }

    const uint8_t* src_y = vram_ptr(g, surf_off);
    const uint8_t* src_uv = src_y + s.lay.luma_bytes;
    const uint32_t pitch = s.lay.pitch;
    const uint32_t vw = h.visible_width ? h.visible_width : h.width;
    const uint32_t vh = h.visible_height ? h.visible_height : h.height;

    auto copy_nv12 = [&](uint8_t* dst) {
        for (uint32_t y = 0; y < vh; ++y) {
            __builtin_memcpy(dst, src_y + y * pitch, vw);
            dst += vw;
        }
        for (uint32_t y = 0; y < vh / 2u; ++y) {
            __builtin_memcpy(dst, src_uv + y * pitch, vw);
            dst += vw;
        }
    };

    if (out.gpu == UINT64_MAX) {
        copy_nv12(out.cpu);
        release_saved();
        return 0;
    }

    const uint32_t packed = h.packed_size();
    if (out.gpu + packed > g.base.vram_bytes) {
        release_saved();
        return abi::kErrInval;
    }
    copy_nv12(vram_ptr(g, out.gpu));
    if (g.ops) g.bar_flush();
    release_saved();
    return 0;
}

} // namespace

NvdecState* nvdec_attach(Gpu& g, uint32_t cls, uint32_t subc, const NvdecOps& ops, void* drv) {
    if (!cls || !ops.push || !ops.fence_done) return nullptr;
    auto* st = gpu::make<NvdecState>();
    if (!st) return nullptr;
    st->gpu = &g;
    st->cls = cls;
    st->subc = subc;
    st->ops = ops;
    st->drv = drv;
    st->decoder.device = st;
    st->decoder.h264_slots = kNvdecSlots;
    st->decoder.submit = nvdec_submit;
    st->decoder.complete = nvdec_complete;
    st->decoder.close = nvdec_close;
    g.base.video = &st->decoder;
    return st;
}

void nvdec_detach(Gpu& g, NvdecState*& state) {
    if (!state) return;
    if (g.base.video == &state->decoder) g.base.video = nullptr;
    for (auto& s : state->streams) free_stream_mem(g, s);
    gpu::destroy(state);
    state = nullptr;
}

} // namespace fb::nv
