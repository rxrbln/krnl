// AMD Radeon GCN (SI / CIK / VI) UVD 4/5/6 H.264 hardware video decode
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-gcn/gcn_video.h"
#include "drivers/amd-gcn/gcn_drv_internal.h"
#include "core/mem.h"

namespace fb::gcn {

namespace uvd {

namespace {

// Default H.264 flat 16 scaling lists (Annex A / Mesa radeon_uvd.c default)
void fill_default_scaling(uint8_t list4[6][16], uint8_t list8[2][64]) {
    __builtin_memset(list4, 16, 6 * 16);
    __builtin_memset(list8, 16, 2 * 64);
}

inline uint32_t stream_type_for(GcnGen gen) {
    return gen >= GcnGen::kVi ? kCodecH264Perf : kCodecH264;
}

inline uint32_t dpb_alignment_for(GcnGen gen) {
    return gen >= GcnGen::kVi ? 32u : 16u;
}

} // namespace

Layout compute_layout(GcnGen gen, const gpu::video::FrameInfo& h) {
    const uint32_t w = (h.width + 15u) & ~15u;
    const uint32_t y = (h.height + 15u) & ~15u;
    const uint32_t count = kMaxRefs + 1u;

    // Reference DPB surface + MV collocated buffer (Mesa ac_uvd_dec.c / radeon_uvd.c)
    const uint32_t pitch = target_pitch(w);
    const uint32_t surf_nv12 = pitch * align64(y) * 3u / 2u;
    const uint32_t mb_w = w / 16u;
    const uint32_t mb_h = (y / 16u + 1u) & ~1u;
    const uint32_t dpb_bytes = align64k(count * surf_nv12);

    Layout l{};
    if (gen >= GcnGen::kVi) {
        l.session_ctx_bytes = kSessionCtxBytes;
        l.hw_ctx_bytes = align64k(count * align256(mb_w * mb_h * 192u));
    }
    l.dpb_bytes = dpb_bytes;
    l.slot_bytes = align64k(kOffOutput + surf_nv12);
    l.slots = h.queue_depth(kSlots);
    if (l.slots == 0) l.slots = 1;
    return l;
}

void build_create_msg(UvdMsg& msg, GcnGen gen, uint32_t handle, const gpu::video::FrameInfo& h,
                      uint32_t dpb_size) {
    __builtin_memset(&msg, 0, sizeof(msg));
    msg.size = sizeof(msg);
    msg.msg_type = kMsgCreate;
    msg.stream_handle = handle;
    msg.body.create.stream_type = stream_type_for(gen);
    msg.body.create.width_in_samples = h.width;
    msg.body.create.height_in_samples = h.height;
    msg.body.create.dpb_size = dpb_size;
}

void build_destroy_msg(UvdMsg& msg, uint32_t handle) {
    __builtin_memset(&msg, 0, sizeof(msg));
    msg.size = sizeof(msg);
    msg.msg_type = kMsgDestroy;
    msg.stream_handle = handle;
}

void build_decode_msg(UvdMsg& msg, UvdItScalingAvc* its, GcnGen gen, uint32_t handle, uint32_t seq,
                      const gpu::video::Picture& pic, const gpu::video::H264& prev,
                      const Layout& lay) {
    const auto& h = pic.state;
    __builtin_memset(&msg, 0, sizeof(msg));
    msg.size = sizeof(msg);
    msg.msg_type = kMsgDecode;
    msg.stream_handle = handle;
    msg.status_report_feedback_number = seq;

    auto& d = msg.body.decode;
    d.stream_type = stream_type_for(gen);
    d.decode_flags = 1u;
    d.width_in_samples = h.width;
    d.height_in_samples = h.height;
    d.dpb_size = lay.dpb_bytes;
    d.dpb_reserved = lay.hw_ctx_bytes;

    const uint32_t db_align = dpb_alignment_for(gen);
    d.db_pitch = (h.width + db_align - 1u) & ~(db_align - 1u);
    d.db_aligned_height = align64(h.height);
    d.bsd_size = (pic.size + 127u) & ~127u;

    // Linear NV12 decode target for direct CPU readback / scanout transfer
    d.dt_pitch = target_pitch(h.width);
    d.dt_tiling_mode = kTileLinear;
    d.dt_array_mode = kArrayModeLinear;
    d.dt_field_mode = 0u;
    d.dt_luma_top_offset = 0u;
    d.dt_chroma_top_offset = chroma_offset(h.width, h.height);
    d.extension_support = 1u;

    auto& a = d.codec.h264;
    a.profile = h.profile == 100u ? kProfileHigh
              : h.profile == 77u  ? kProfileMain
                                  : kProfileBaseline;
    a.level = h.level;
    // Progressive frame_mbs_only (bit 2) + direct_8x8_inference (bit 0)
    a.sps_info_flags = (1u << 2) | (h.direct ? 1u : 0u);
    a.pps_info_flags = (h.transform8 ? 1u : 0u) |
                       (h.constrained ? (1u << 2) : 0u) |
                       (h.deblock ? (1u << 3) : 0u) |
                       ((h.weighted_bipred & 3u) << 4) |
                       (h.weighted_pred ? (1u << 6) : 0u) |
                       (h.cabac ? (1u << 8) : 0u);
    a.chroma_format = 1u; // 4:2:0
    a.log2_max_frame_num_minus4 = h.frame_bits >= 4u ? static_cast<uint8_t>(h.frame_bits - 4u) : 0u;
    a.pic_order_cnt_type = static_cast<uint8_t>(h.poc_type);
    a.log2_max_pic_order_cnt_lsb_minus4 =
        h.poc_bits >= 4u ? static_cast<uint8_t>(h.poc_bits - 4u) : 0u;
    a.num_ref_frames = static_cast<uint8_t>(h.max_refs);
    a.pic_init_qp_minus26 = static_cast<int8_t>(h.qp);
    a.chroma_qp_index_offset = static_cast<int8_t>(h.chroma);
    a.second_chroma_qp_index_offset = static_cast<int8_t>(h.second_chroma);
    a.num_ref_idx_l0_active_minus1 = h.l0 ? static_cast<uint8_t>(h.l0 - 1u) : 0u;
    a.num_ref_idx_l1_active_minus1 = h.l1 ? static_cast<uint8_t>(h.l1 - 1u) : 0u;

    fill_default_scaling(a.scaling_list_4x4, a.scaling_list_8x8);
    if (its) {
        __builtin_memcpy(its->scaling_list_4x4, a.scaling_list_4x4, sizeof(a.scaling_list_4x4));
        __builtin_memcpy(its->scaling_list_8x8, a.scaling_list_8x8, sizeof(a.scaling_list_8x8));
    }

    a.frame_num = h.frame;
    a.curr_field_order_cnt_list[0] = h.poc;
    a.curr_field_order_cnt_list[1] = h.poc;
    a.decoded_pic_idx = h.slot;
    __builtin_memset(a.ref_frame_list, 0xff, sizeof(a.ref_frame_list));

    const unsigned num_refs = pic.idr ? 0u : prev.num_refs;
    for (unsigned i = 0; i < num_refs && i < 16u; ++i) {
        const auto& ref = prev.refs[i];
        a.frame_num_list[i] = ref.frame | (ref.long_term ? (1u << 31) : 0u);
        a.field_order_cnt_list[i][0] = ref.poc;
        a.field_order_cnt_list[i][1] = ref.poc;
        a.ref_frame_list[i] = static_cast<uint8_t>(ref.slot);
    }
}

CmdBuf build_create_ib(uint64_t msg_mc, uint64_t session_ctx_mc) {
    CmdBuf b{};
    if (session_ctx_mc) b.cmd(kCmdSessionContextBuffer, session_ctx_mc);
    b.cmd(kCmdMsgBuffer, msg_mc);
    b.pad(16);
    return b;
}

CmdBuf build_destroy_ib(uint64_t msg_mc) {
    CmdBuf b{};
    b.cmd(kCmdMsgBuffer, msg_mc);
    b.pad(16);
    return b;
}

CmdBuf build_decode_ib(uint64_t msg_mc, uint64_t dpb_mc, uint64_t session_ctx_mc,
                       uint64_t hw_ctx_mc, uint64_t its_mc, uint64_t fb_mc,
                       uint64_t bs_mc, uint64_t target_mc, bool perf_codec) {
    CmdBuf b{};
    if (session_ctx_mc) b.cmd(kCmdSessionContextBuffer, session_ctx_mc);
    b.cmd(kCmdMsgBuffer, msg_mc);
    if (dpb_mc) b.cmd(kCmdDpbBuffer, dpb_mc);
    if (hw_ctx_mc) b.cmd(kCmdContextBuffer, hw_ctx_mc);
    if (perf_codec && its_mc) b.cmd(kCmdItScalingTableBuffer, its_mc);
    b.cmd(kCmdFeedbackBuffer, fb_mc);
    b.cmd(kCmdBitstreamBuffer, bs_mc);
    b.cmd(kCmdDecodingTargetBuffer, target_mc);
    b.reg(kRegEngineCntl, 1u);
    b.pad(16);
    return b;
}

CmdBuf build_rbc_dispatch(GcnGen gen, uint64_t ib_mc, uint32_t ib_dw,
                          uint64_t fence_mc, uint32_t seq) {
    CmdBuf b{};
    if (ib_dw > 0) {
        if (gen >= GcnGen::kVi) {
            // UVD 5/6 (VI): 64-bit IB address + VMID 0
            b.reg(kRegRbcIbBase, 0u); // mmUVD_LMI_RBC_IB_VMID = 0
            b.reg(kRegLmiRbcIb64Lo, static_cast<uint32_t>(ib_mc));
            b.reg(kRegLmiRbcIb64Hi, static_cast<uint32_t>(ib_mc >> 32));
            b.reg(kRegRbcIbSize, ib_dw);
        } else {
            // UVD 4.x (SI/CIK): 32-bit IB base
            b.reg(kRegRbcIbBase, static_cast<uint32_t>(ib_mc));
            b.reg(kRegRbcIbSize, ib_dw);
        }
    }
    // Emit UVD fence write + trap (amdgpu uvd_v6_0_ring_emit_fence / uvd_v4_2_ring_emit_fence)
    b.reg(kRegContextId, seq);
    b.reg(kRegGpcomVcpuData0, static_cast<uint32_t>(fence_mc));
    b.reg(kRegGpcomVcpuData1, static_cast<uint32_t>((fence_mc >> 32) & 0xffu));
    b.reg(kRegGpcomVcpuCmd, 0u); // fence write
    b.reg(kRegGpcomVcpuData0, 0u);
    b.reg(kRegGpcomVcpuData1, 0u);
    b.reg(kRegGpcomVcpuCmd, 2u); // trap / signal
    // Pad to 32-dword alignment with UVD NOP pairs
    while (b.count & 31u) {
        b.reg(kRegNoOp, 0u);
    }
    return b;
}

} // namespace uvd

namespace {

inline uint8_t* vram_cpu(GcnDev* d, uint64_t off) {
    return reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(d->base.pixels)) + off;
}

inline uint32_t load_fence(GcnDev* d, uint64_t off) {
    gcn_hdp_flush(d);
    return *reinterpret_cast<const volatile uint32_t*>(vram_cpu(d, off));
}

void rbc_submit(UvdState& u, uint64_t ib_off, uint32_t ib_dw,
                uint64_t fence_off, uint32_t seq) {
    GcnDev* d = u.dev;
    const uint64_t ib_mc = ib_dw ? (d->vram_mc_base + ib_off) : 0ull;
    const uint64_t fence_mc = d->vram_mc_base + fence_off;
    *reinterpret_cast<volatile uint32_t*>(vram_cpu(d, fence_off)) = 0u;
    const uvd::CmdBuf pkt = uvd::build_rbc_dispatch(d->gen, ib_mc, ib_dw, fence_mc, seq);

    auto* ring_dw = reinterpret_cast<volatile uint32_t*>(vram_cpu(d, u.ring_vram_off));
    for (uint32_t i = 0; i < pkt.count; ++i) {
        ring_dw[u.wptr] = pkt.words[i];
        u.wptr = (u.wptr + 1u) & (uvd::kRingWords - 1u);
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    gcn_hdp_flush(d);
    w32(d, uvd::kRegRbcRbWptr, u.wptr);
}

int32_t poll_fence(UvdState& u, uint64_t fence_off, uint32_t seq, uint64_t since_us) {
    if (u.lost) return abi::kErrIo;
    if (load_fence(u.dev, fence_off) == seq) return 0;
    if (gcn_clock_us(u.dev) - since_us < 2000000ull) return abi::kErrAgain;
    u.lost = true;
    return abi::kErrIo;
}

bool uvd_reap(void* opaque);

void uvd_close(void* opaque, unsigned idx) {
    auto& u = *static_cast<UvdState*>(opaque);
    if (idx >= uvd::kStreams) return;
    auto& s = u.streams[idx];
    if (!s.handle || u.lost) return;

    const uint64_t base = s.vram_off + uvd::Layout::kOffDestroy;
    uvd::UvdMsg msg{};
    uvd::build_destroy_msg(msg, s.handle);
    __builtin_memcpy(vram_cpu(u.dev, base + uvd::kOffMsg), &msg, sizeof(msg));

    const uvd::CmdBuf ib = uvd::build_destroy_ib(u.dev->vram_mc_base + base + uvd::kOffMsg);
    __builtin_memcpy(vram_cpu(u.dev, base + uvd::kOffIb), ib.words, ib.count * 4u);

    s.retiring = s.handle;
    s.handle = 0;
    s.closed_us = gcn_clock_us(u.dev);
    u.decoder.reap = uvd_reap;
    rbc_submit(u, base + uvd::kOffIb, ib.count, base + uvd::kOffFence, s.retiring);
}

bool uvd_reap(void* opaque) {
    auto& u = *static_cast<UvdState*>(opaque);
    bool pending = false;
    for (auto& s : u.streams) {
        if (!s.retiring) continue;
        const uint64_t base = s.vram_off + uvd::Layout::kOffDestroy;
        const int32_t rc = poll_fence(u, base + uvd::kOffFence, s.retiring, s.closed_us);
        if (rc == abi::kErrAgain) {
            pending = true;
            continue;
        }
        if (rc || u.dev->base.hw_lost) {
            u.lost = true;
            u.decoder.reap = nullptr;
            return false;
        }
        if (u.dev->base.vram_give)
            u.dev->base.vram_give(&u.dev->base, s.vram_off, s.bytes);
        s = UvdStream{};
    }
    if (!pending) u.decoder.reap = nullptr;
    return pending;
}

int32_t uvd_submit(void* opaque, unsigned idx, const gpu::video::AccessUnit& pic,
                   const gpu::video::AccessUnit& prev, const uint8_t* data, uint32_t seq) {
    auto& u = *static_cast<UvdState*>(opaque);
    GcnDev* d = u.dev;
    if (u.lost || d->base.hw_lost) return abi::kErrIo;
    if (pic.codec != gpu::video::Codec::H264) return abi::kErrNotImpl;
    if (idx >= uvd::kStreams * uvd::kSlots) return abi::kErrInval;

    const unsigned stream_idx = idx / uvd::kSlots;
    const unsigned slot_idx = idx % uvd::kSlots;
    auto& s = u.streams[stream_idx];
    if (s.retiring) return abi::kErrAgain;

    const auto& h = pic.avc.state;
    if (h.ten_bit || !h.valid_extent()) return abi::kErrNotImpl;

    // Lazy session creation + VRAM allocation on first frame of a stream
    if (!s.handle) {
        if (!d->base.vram_take || !d->base.vram_give) return abi::kErrIo;
        const uvd::Layout lay = uvd::compute_layout(d->gen, h);
        const uint32_t total = lay.total_bytes();
        uint64_t off = 0;
        if (!d->base.vram_take(&d->base, total, 65536u, off)) return abi::kErrNoMem;

        __builtin_memset(vram_cpu(d, off), 0, total);
        s.lay = lay;
        s.vram_off = off;
        s.bytes = total;
        s.width = h.width;
        s.height = h.height;
        s.handle = u.next_handle++;
        if (u.next_handle == 0) u.next_handle = 1;

        const uint64_t cbase = off + uvd::Layout::kOffCreate;
        uvd::UvdMsg cmsg{};
        uvd::build_create_msg(cmsg, d->gen, s.handle, h, lay.dpb_bytes);
        __builtin_memcpy(vram_cpu(d, cbase + uvd::kOffMsg), &cmsg, sizeof(cmsg));

        const uint64_t ctx_mc = lay.session_ctx_bytes
            ? (d->vram_mc_base + off + uvd::Layout::kOffCtx) : 0ull;
        const uvd::CmdBuf cib = uvd::build_create_ib(d->vram_mc_base + cbase + uvd::kOffMsg, ctx_mc);
        __builtin_memcpy(vram_cpu(d, cbase + uvd::kOffIb), cib.words, cib.count * 4u);
        rbc_submit(u, cbase + uvd::kOffIb, cib.count, cbase + uvd::kOffFence, s.handle);
    }

    if (slot_idx >= s.lay.slots) return abi::kErrInval;

    const uint64_t sbase = s.vram_off + s.lay.slot_off(slot_idx);
    const uint64_t sbase_mc = d->vram_mc_base + sbase;

    // Copy Annex B bitstream and zero-pad to 128-byte boundary
    __builtin_memcpy(vram_cpu(d, sbase + uvd::kOffBitstream), data, pic.size);
    const uint32_t pad = (-pic.size) & 127u;
    if (pad) __builtin_memset(vram_cpu(d, sbase + uvd::kOffBitstream + pic.size), 0, pad);

    // Initialize feedback buffer header
    auto* fb_buf = reinterpret_cast<uint32_t*>(vram_cpu(d, sbase + uvd::kOffFeedback));
    __builtin_memset(fb_buf, 0, uvd::kFeedbackBytes);
    fb_buf[0] = uvd::kFeedbackBytes;

    // Build H.264 decode message and optional IT scaling table
    uvd::UvdMsg dmsg{};
    uvd::UvdItScalingAvc its{};
    const bool perf = d->gen >= GcnGen::kVi;
    uvd::build_decode_msg(dmsg, perf ? &its : nullptr, d->gen, s.handle, seq,
                          pic.avc, prev.avc.state, s.lay);
    __builtin_memcpy(vram_cpu(d, sbase + uvd::kOffMsg), &dmsg, sizeof(dmsg));
    if (perf) {
        __builtin_memcpy(vram_cpu(d, sbase + uvd::kOffItScaling), &its, sizeof(its));
    }

    const uint64_t dpb_mc = d->vram_mc_base + s.vram_off + s.lay.dpb_off();
    const uint64_t sctx_mc = s.lay.session_ctx_bytes
        ? (d->vram_mc_base + s.vram_off + uvd::Layout::kOffCtx) : 0ull;
    const uint64_t hctx_mc = s.lay.hw_ctx_bytes
        ? (d->vram_mc_base + s.vram_off + uvd::Layout::kOffCtx + s.lay.session_ctx_bytes) : 0ull;

    const uvd::CmdBuf dib = uvd::build_decode_ib(
        sbase_mc + uvd::kOffMsg,
        dpb_mc,
        sctx_mc,
        hctx_mc,
        sbase_mc + uvd::kOffItScaling,
        sbase_mc + uvd::kOffFeedback,
        sbase_mc + uvd::kOffBitstream,
        sbase_mc + uvd::kOffOutput,
        perf);
    __builtin_memcpy(vram_cpu(d, sbase + uvd::kOffIb), dib.words, dib.count * 4u);

    s.submitted_us[slot_idx] = gcn_clock_us(d);
    s.pending_seq[slot_idx] = seq;
    rbc_submit(u, sbase + uvd::kOffIb, dib.count, sbase + uvd::kOffFence, seq);
    return 0;
}

int32_t uvd_complete(void* opaque, unsigned idx, uint32_t seq, gpu::video::Output out,
                     const gpu::video::FrameInfo& h) {
    auto& u = *static_cast<UvdState*>(opaque);
    GcnDev* d = u.dev;
    if (idx >= uvd::kStreams * uvd::kSlots) return abi::kErrInval;

    const unsigned stream_idx = idx / uvd::kSlots;
    const unsigned slot_idx = idx % uvd::kSlots;
    auto& s = u.streams[stream_idx];
    if (!s.handle || slot_idx >= s.lay.slots) return abi::kErrIo;

    const uint64_t sbase = s.vram_off + s.lay.slot_off(slot_idx);
    if (int32_t rc = poll_fence(u, sbase + uvd::kOffFence, seq, s.submitted_us[slot_idx]))
        return rc;

    // Discard-only completion (no output requested)
    if (!out.width && !out.cpu && out.gpu == UINT64_MAX) return 0;
    if (out.width) return abi::kErrNotImpl; // direct XRGB presentation not wired

    const uint32_t src_pitch = uvd::target_pitch(s.width);
    const uint32_t uv_off = uvd::chroma_offset(s.width, s.height);
    const uint8_t* src_y = vram_cpu(d, sbase + uvd::kOffOutput);
    const uint8_t* src_uv = src_y + uv_off;

    auto copy_nv12 = [&](uint8_t* dst) {
        const uint32_t vw = h.visible_width ? h.visible_width : h.width;
        const uint32_t vh = h.visible_height ? h.visible_height : h.height;
        for (uint32_t y = 0; y < vh; ++y) {
            __builtin_memcpy(dst, src_y + y * src_pitch, vw);
            dst += vw;
        }
        for (uint32_t y = 0; y < vh / 2u; ++y) {
            __builtin_memcpy(dst, src_uv + y * src_pitch, vw);
            dst += vw;
        }
    };

    if (out.gpu == UINT64_MAX) {
        copy_nv12(out.cpu);
        return 0;
    }

    const uint32_t packed = h.packed_size();
    if (out.gpu + packed > d->base.vram_bytes) return abi::kErrInval;
    copy_nv12(vram_cpu(d, out.gpu));
    gcn_hdp_flush(d);
    return 0;
}

bool probe_uvd_ring(UvdState& u) {
    GcnDev* d = u.dev;
    // Check that UVD block is powered and responding to MMIO
    const uint32_t status = r32(d, uvd::kRegStatus);
    if (status == 0u || status == 0xFFFFFFFFu) return false;

    // Configure RBC ring base, size (4 KiB = 1024 dwords -> log2(16 KiB/4) = 12), rptr/wptr
    if (d->gen >= GcnGen::kVi) {
        w32(d, uvd::kRegRbcRbBase, 0u); // VMID 0
        w32(d, uvd::kRegLmiRbcRb64Lo, static_cast<uint32_t>(u.ring_mc));
        w32(d, uvd::kRegLmiRbcRb64Hi, static_cast<uint32_t>(u.ring_mc >> 32));
    } else {
        w32(d, uvd::kRegRbcRbBase, static_cast<uint32_t>(u.ring_mc >> 8));
    }
    // Enable RBC ring fetch with 16 KiB buffer size (RB_BUFSZ = 12 for 2^12 dwords = 16 KiB)
    w32(d, uvd::kRegRbcRbCntl, (12u << 1));
    w32(d, uvd::kRegRbcRbRptr, 0u);
    u.wptr = r32(d, uvd::kRegRbcRbRptr) & (uvd::kRingWords - 1u);
    w32(d, uvd::kRegRbcRbWptr, u.wptr);

    // Bounded fence self-test: submit a no-IB fence write and poll for completion
    constexpr uint32_t kProbeMagic = 0x55564431u; // "UVD1"
    rbc_submit(u, 0, 0, u.probe_fence_off, kProbeMagic);
    const uint64_t t0 = gcn_clock_us(d);
    while (gcn_clock_us(d) - t0 < 50000ull) {
        if (load_fence(d, u.probe_fence_off) == kProbeMagic) return true;
    }
    return false;
}

} // namespace

bool gcn_video_attach(GcnDev* d, uint32_t ring_vram_off, uint32_t probe_fence_off, bool run_probe) {
    if (!d) return false;
    auto* u = gpu::make<UvdState>();
    if (!u) return false;
    u->dev = d;
    u->ring_vram_off = ring_vram_off;
    u->ring_mc = d->vram_mc_base + ring_vram_off;
    u->probe_fence_off = probe_fence_off;
    u->probe_fence_mc = d->vram_mc_base + probe_fence_off;

    if (run_probe && !probe_uvd_ring(*u)) {
        gpu::destroy(u);
        return false;
    }

    u->decoder.device = u;
    u->decoder.h264_slots = uvd::kSlots;
    u->decoder.submit = uvd_submit;
    u->decoder.complete = uvd_complete;
    u->decoder.close = uvd_close;
    d->uvd = u;
    d->base.video = &u->decoder;
    return true;
}

bool gcn_video_init(GcnDev* d) {
    if (!d || d->base.vram_bytes <= 65536u) return false;
    // Fast non-destructive check before reserving VRAM
    const uint32_t status = r32(d, uvd::kRegStatus);
    if (status == 0u || status == 0xFFFFFFFFu) return false;

    const uint32_t reserve = 32u * 1024u; // 16 KiB RBC ring + 16 KiB fence/scratch
    const uint32_t ring_off = static_cast<uint32_t>((d->base.vram_bytes - reserve) & ~4095ull);
    const uint32_t fence_off = ring_off + uvd::kRingBytes;
    if (!gcn_video_attach(d, ring_off, fence_off, true)) return false;

    d->base.vram_bytes = ring_off;
    return true;
}

} // namespace fb::gcn
