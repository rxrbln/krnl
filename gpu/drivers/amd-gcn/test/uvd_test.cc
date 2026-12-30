// Host unit test for AMD Radeon GCN UVD 4/5/6 H.264 hardware video decode
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-gcn/gcn_video.h"
#include "core/mem.h"

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace {

int g_checks = 0;
int g_fails = 0;

void check_impl(bool cond, const char* expr, int line) {
    ++g_checks;
    if (!cond) {
        ++g_fails;
        std::fprintf(stderr, "FAIL line %d: %s\n", line, expr);
    }
}

#define CHECK(x) check_impl(bool(x), #x, __LINE__)

uint64_t g_clock_us = 1000;

} // namespace

// Link-time runtime stubs for gcn_video.cc
namespace fb::gcn {
void gcn_hdp_flush(const GcnDev*) {}
uint64_t gcn_clock_us(const GcnDev*) { return g_clock_us; }
} // namespace fb::gcn

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void* realloc(void* p, size_t n) { return std::realloc(p, n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace {

struct MockVram {
    std::vector<uint8_t> vram;
    std::vector<uint8_t> mmio;
    uint64_t next_off = 0x100000;
    uint32_t allocs = 0;
    uint32_t frees = 0;
    uint64_t last_freed_off = 0;
    uint64_t last_freed_size = 0;
    uint64_t vram_mc_base = 0x100000000ull;

    // Simulated UVD RBC state
    uint32_t rptr = 0;
    uint32_t creates_seen = 0;
    uint32_t decodes_seen = 0;
    uint32_t destroys_seen = 0;
    uint32_t fences_written = 0;
    uint32_t last_decode_refs = 0;
    uint8_t  last_ref_slot0 = 0xff;
    uint32_t last_ref_fnum0 = 0;
    uint8_t  pattern_seed = 1;

    MockVram() : vram(64u << 20, 0), mmio(0x10000, 0) {}

    uint8_t* mc_ptr(uint64_t mc) {
        if (mc < vram_mc_base) return nullptr;
        const uint64_t off = mc - vram_mc_base;
        if (off >= vram.size()) return nullptr;
        return vram.data() + off;
    }

    uint32_t mmio_r(uintptr_t reg) const {
        uint32_t v = 0;
        std::memcpy(&v, mmio.data() + reg, 4);
        return v;
    }

    // Execute one UVD IB (GPCOM_VCPU commands + ENGINE_CNTL kick)
    void exec_ib(uint64_t ib_mc, uint32_t ib_dw) {
        using namespace fb::gcn::uvd;
        auto* dw = reinterpret_cast<const uint32_t*>(mc_ptr(ib_mc));
        if (!dw) return;
        uint32_t data0 = 0, data1 = 0;
        uint64_t msg_mc = 0, target_mc = 0, dpb_mc = 0, bs_mc = 0, fb_mc = 0;
        uint32_t i = 0;
        while (i < ib_dw) {
            const uint32_t pkt = dw[i++];
            if ((pkt >> 30) == 2u) continue; // PACKET2 NOP
            if ((pkt >> 30) != 0u) break;
            const uintptr_t reg = static_cast<uintptr_t>(pkt & 0xFFFFu) << 2;
            const uint32_t cnt = ((pkt >> 16) & 0x3FFFu) + 1u;
            if (i + cnt > ib_dw) break;
            const uint32_t val = dw[i];
            i += cnt;
            if (reg == kRegGpcomVcpuData0) data0 = val;
            else if (reg == kRegGpcomVcpuData1) data1 = val;
            else if (reg == kRegGpcomVcpuCmd) {
                const uint32_t cmd = val >> 1;
                const uint64_t addr = (uint64_t(data1) << 32) | data0;
                if (cmd == kCmdMsgBuffer) msg_mc = addr;
                else if (cmd == kCmdDpbBuffer) dpb_mc = addr;
                else if (cmd == kCmdDecodingTargetBuffer) target_mc = addr;
                else if (cmd == kCmdBitstreamBuffer) bs_mc = addr;
                else if (cmd == kCmdFeedbackBuffer) fb_mc = addr;
            } else if (reg == kRegEngineCntl && val == 1u && msg_mc) {
                auto* m = reinterpret_cast<const UvdMsg*>(mc_ptr(msg_mc));
                if (m && m->msg_type == kMsgDecode && target_mc && dpb_mc && bs_mc && fb_mc) {
                    ++decodes_seen;
                    const auto& d = m->body.decode;
                    const auto& a = d.codec.h264;
                    last_decode_refs = 0;
                    for (int r = 0; r < 16; ++r)
                        if (a.ref_frame_list[r] != 0xffu) ++last_decode_refs;
                    last_ref_slot0 = a.ref_frame_list[0];
                    last_ref_fnum0 = a.frame_num_list[0];
                    // Write deterministic linear NV12 output into target_mc
                    uint8_t* dst = mc_ptr(target_mc);
                    for (uint32_t y = 0; y < d.height_in_samples; ++y)
                        for (uint32_t x = 0; x < d.width_in_samples; ++x)
                            dst[y * d.dt_pitch + x] =
                                uint8_t((pattern_seed * 29u + y * 7u + x * 3u) & 0xffu);
                    uint8_t* uv = dst + d.dt_chroma_top_offset;
                    for (uint32_t y = 0; y < d.height_in_samples / 2u; ++y)
                        for (uint32_t x = 0; x < d.width_in_samples; ++x)
                            uv[y * d.dt_pitch + x] =
                                uint8_t((pattern_seed * 53u + y * 11u + x * 5u + 0x40u) & 0xffu);
                }
            }
        }
        // CREATE and DESTROY IBs do not write ENGINE_CNTL; inspect msg directly
        if (msg_mc && !target_mc) {
            auto* m = reinterpret_cast<const UvdMsg*>(mc_ptr(msg_mc));
            if (m && m->msg_type == kMsgCreate) ++creates_seen;
            else if (m && m->msg_type == kMsgDestroy) ++destroys_seen;
        }
    }

    // Drain RBC ring from rptr to MMIO wptr
    void pump_rbc(uint32_t ring_off, fb::gcn::GcnGen gen) {
        using namespace fb::gcn::uvd;
        const uint32_t wptr = mmio_r(kRegRbcRbWptr) & (kRingWords - 1u);
        const auto* ring = reinterpret_cast<const uint32_t*>(vram.data() + ring_off);
        uint32_t ctx_id = 0, data0 = 0, data1 = 0;
        uint32_t ib_lo = 0, ib_hi = 0;
        while (rptr != wptr) {
            const uint32_t pkt = ring[rptr];
            rptr = (rptr + 1u) & (kRingWords - 1u);
            if ((pkt >> 30) == 2u) continue;
            const uintptr_t reg = static_cast<uintptr_t>(pkt & 0xFFFFu) << 2;
            const uint32_t val = ring[rptr];
            rptr = (rptr + 1u) & (kRingWords - 1u);

            if (reg == kRegNoOp) continue;
            if (gen >= fb::gcn::GcnGen::kVi) {
                if (reg == kRegLmiRbcIb64Lo) ib_lo = val;
                else if (reg == kRegLmiRbcIb64Hi) ib_hi = val;
                else if (reg == kRegRbcIbSize) exec_ib((uint64_t(ib_hi) << 32) | ib_lo, val);
            } else {
                if (reg == kRegRbcIbBase) ib_lo = val;
                else if (reg == kRegRbcIbSize) exec_ib(ib_lo, val);
            }
            if (reg == kRegContextId) ctx_id = val;
            else if (reg == kRegGpcomVcpuData0) data0 = val;
            else if (reg == kRegGpcomVcpuData1) data1 = val;
            else if (reg == kRegGpcomVcpuCmd && val == 0u) {
                const uint64_t faddr = (uint64_t(data1) << 32) | data0;
                if (auto* p = mc_ptr(faddr)) {
                    std::memcpy(p, &ctx_id, 4);
                    ++fences_written;
                }
            }
        }
    }
};

MockVram* g_mv = nullptr;

bool mock_vram_take(fb::FbDev*, uint64_t bytes, uint64_t align, uint64_t& off) {
    const uint64_t aligned = (g_mv->next_off + align - 1u) & ~(align - 1u);
    if (aligned + bytes > g_mv->vram.size()) return false;
    off = aligned;
    g_mv->next_off = aligned + bytes;
    ++g_mv->allocs;
    return true;
}

void mock_vram_give(fb::FbDev*, uint64_t off, uint64_t bytes) {
    g_mv->last_freed_off = off;
    g_mv->last_freed_size = bytes;
    ++g_mv->frees;
}

void test_wire_and_packets() {
    using namespace fb::gcn;
    using namespace fb::gcn::uvd;

    CHECK(sizeof(UvdH264) == 976);
    CHECK(sizeof(UvdMsg) == 3300);
    CHECK(offsetof(UvdMsg, body.decode.codec) == 224);
    CHECK(pkt0(kRegGpcomVcpuCmd, 0) == 0x3BC3u);
    CHECK(pkt0(kRegGpcomVcpuData0, 0) == 0x3BC4u);
    CHECK(pkt0(kRegGpcomVcpuData1, 0) == 0x3BC5u);
    CHECK(pkt0(kRegEngineCntl, 0) == 0x3BC6u);
    CHECK(pkt2() == 0x80000000u);

    // Layout checks: CIK (UVD 4) vs VI (UVD 6)
    gpu::video::FrameInfo fi{};
    fi.width = fi.visible_width = 1920;
    fi.height = 1088;
    fi.visible_height = 1080;
    const Layout lay_cik = compute_layout(GcnGen::kCik, fi);
    const Layout lay_vi = compute_layout(GcnGen::kVi, fi);
    CHECK(lay_cik.session_ctx_bytes == 0 && lay_cik.hw_ctx_bytes == 0);
    CHECK(lay_vi.session_ctx_bytes == kSessionCtxBytes && lay_vi.hw_ctx_bytes > 0);
    CHECK((lay_vi.dpb_off() & 65535u) == 0);
    CHECK((lay_vi.slot_bytes & 65535u) == 0);
    CHECK(lay_vi.dpb_bytes == lay_cik.dpb_bytes);

    // Create / Destroy messages
    UvdMsg msg{};
    build_create_msg(msg, GcnGen::kVi, 42u, fi, lay_vi.dpb_bytes);
    CHECK(msg.size == sizeof(UvdMsg) && msg.msg_type == kMsgCreate && msg.stream_handle == 42u);
    CHECK(msg.body.create.stream_type == kCodecH264Perf);
    CHECK(msg.body.create.width_in_samples == 1920 && msg.body.create.height_in_samples == 1088);

    build_destroy_msg(msg, 42u);
    CHECK(msg.size == sizeof(UvdMsg) && msg.msg_type == kMsgDestroy && msg.stream_handle == 42u);

    // Decode message with P-frame references & IT scaling table
    gpu::video::H264 h{};
    h.width = h.visible_width = 1920;
    h.height = 1088;
    h.visible_height = 1080;
    h.profile = 100;
    h.level = 41;
    h.frame_bits = 4;
    h.poc_bits = 6;
    h.max_refs = 4;
    h.l0 = 2;
    h.l1 = 1;
    h.qp = -2;
    h.chroma = -1;
    h.second_chroma = 1;
    h.direct = true;
    h.cabac = true;
    h.deblock = true;
    h.transform8 = true;
    h.frame = 5;
    h.poc = 10;
    h.slot = 2;

    gpu::video::H264 prev = h;
    prev.num_refs = 2;
    prev.refs[0] = {4, 1, 8, false};
    prev.refs[1] = {0, 0, 0, true}; // long-term ref

    gpu::video::Picture pic{h, 0, 513, false};
    UvdItScalingAvc its{};
    build_decode_msg(msg, &its, GcnGen::kVi, 42u, 99u, pic, prev, lay_vi);
    CHECK(msg.msg_type == kMsgDecode && msg.status_report_feedback_number == 99u);
    CHECK(msg.body.decode.stream_type == kCodecH264Perf);
    CHECK(msg.body.decode.bsd_size == 640u); // 513 aligned to 128
    CHECK(msg.body.decode.dt_tiling_mode == kTileLinear);
    CHECK(msg.body.decode.dt_array_mode == kArrayModeLinear);
    CHECK(msg.body.decode.dt_pitch == target_pitch(1920));
    CHECK(msg.body.decode.dt_chroma_top_offset == chroma_offset(1920, 1088));
    CHECK(msg.body.decode.codec.h264.profile == kProfileHigh);
    CHECK(msg.body.decode.codec.h264.level == 41u);
    CHECK(msg.body.decode.codec.h264.decoded_pic_idx == 2u);
    CHECK(msg.body.decode.codec.h264.frame_num_list[0] == 4u);
    CHECK(msg.body.decode.codec.h264.frame_num_list[1] == (1u << 31));
    CHECK(msg.body.decode.codec.h264.ref_frame_list[0] == 1u);
    CHECK(msg.body.decode.codec.h264.ref_frame_list[1] == 0u);
    CHECK(msg.body.decode.codec.h264.ref_frame_list[2] == 0xffu);
    CHECK(its.scaling_list_4x4[0][0] == 16u && its.scaling_list_8x8[1][63] == 16u);

    // RBC dispatch packet format: CIK (32-bit IB base) vs VI (64-bit IB base + VMID)
    const CmdBuf rbc_cik = build_rbc_dispatch(GcnGen::kCik, 0x12340000ull, 32u, 0x12350000ull, 7u);
    CHECK((rbc_cik.count & 31u) == 0u);
    CHECK(rbc_cik.words[0] == pkt0(kRegRbcIbBase, 0) && rbc_cik.words[1] == 0x12340000u);
    CHECK(rbc_cik.words[2] == pkt0(kRegRbcIbSize, 0) && rbc_cik.words[3] == 32u);
    CHECK(rbc_cik.words[4] == pkt0(kRegContextId, 0) && rbc_cik.words[5] == 7u);

    const CmdBuf rbc_vi = build_rbc_dispatch(GcnGen::kVi, 0x1002340000ull, 48u, 0x1002350000ull, 9u);
    CHECK((rbc_vi.count & 31u) == 0u);
    CHECK(rbc_vi.words[0] == pkt0(kRegRbcIbBase, 0) && rbc_vi.words[1] == 0u); // VMID 0
    CHECK(rbc_vi.words[2] == pkt0(kRegLmiRbcIb64Lo, 0) && rbc_vi.words[3] == 0x02340000u);
    CHECK(rbc_vi.words[4] == pkt0(kRegLmiRbcIb64Hi, 0) && rbc_vi.words[5] == 0x10u);
    CHECK(rbc_vi.words[6] == pkt0(kRegRbcIbSize, 0) && rbc_vi.words[7] == 48u);
    CHECK(rbc_vi.words[8] == pkt0(kRegContextId, 0) && rbc_vi.words[9] == 9u);
}

void test_end_to_end_session() {
    using namespace fb::gcn;
    using namespace gpu::video;

    MockVram mv;
    g_mv = &mv;

    GcnDev d{};
    d.gen = GcnGen::kVi;
    d.mmio = reinterpret_cast<uintptr_t>(mv.mmio.data());
    d.vram_mc_base = mv.vram_mc_base;
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(mv.vram.data());
    d.base.vram_bytes = mv.vram.size();
    d.base.vram_take = mock_vram_take;
    d.base.vram_give = mock_vram_give;

    constexpr uint32_t kRingOff = 0x10000u;
    constexpr uint32_t kProbeOff = 0x14000u;
    CHECK(gcn_video_attach(&d, kRingOff, kProbeOff, false));
    CHECK(d.base.video != nullptr);
    auto* dec = d.base.video;
    CHECK(dec->h264_slots == uvd::kSlots);
    CHECK(dec->hevc_slots == 0 && dec->av1_slots == 0);

    // 1. Submit IDR frame (128x64)
    H264 h0{};
    h0.width = h0.visible_width = 128;
    h0.height = h0.visible_height = 64;
    h0.profile = 100;
    h0.level = 31;
    h0.frame_bits = 4;
    h0.poc_bits = 4;
    h0.max_refs = 2;
    h0.l0 = 1;
    h0.l1 = 1;
    h0.slot = 0;

    const uint8_t idr_bs[] = {0, 0, 1, 0x65, 0x11, 0x22, 0x33, 0x44};
    AccessUnit au0{};
    au0.codec = Codec::H264;
    au0.size = sizeof(idr_bs);
    au0.avc = Picture{h0, 0, sizeof(idr_bs), true};
    AccessUnit empty{};

    mv.pattern_seed = 5;
    CHECK(dec->submit(dec->device, 0, au0, empty, idr_bs, 101u) == 0);
    CHECK(mv.allocs == 1);

    // Before UVD executes the ring, complete() returns kErrAgain
    std::vector<uint8_t> out_nv12(128u * 64u * 3u / 2u, 0);
    Output out_cpu{};
    out_cpu.cpu = out_nv12.data();
    out_cpu.gpu = UINT64_MAX;
    CHECK(dec->complete(dec->device, 0, 101u, out_cpu, h0) == abi::kErrAgain);

    // Pump simulated UVD RBC ring -> executes CREATE IB + DECODE IB + writes fences!
    mv.pump_rbc(kRingOff, d.gen);
    CHECK(mv.creates_seen == 1);
    CHECK(mv.decodes_seen == 1);
    CHECK(mv.fences_written == 2); // create fence + decode fence
    CHECK(mv.last_decode_refs == 0);

    // Now complete() succeeds and copies linear NV12 to CPU buffer!
    CHECK(dec->complete(dec->device, 0, 101u, out_cpu, h0) == 0);
    bool y_ok = true, uv_ok = true;
    for (uint32_t y = 0; y < 64 && y_ok; ++y)
        for (uint32_t x = 0; x < 128 && y_ok; ++x)
            if (out_nv12[y * 128 + x] != uint8_t((5u * 29u + y * 7u + x * 3u) & 0xffu))
                y_ok = false;
    for (uint32_t y = 0; y < 32 && uv_ok; ++y)
        for (uint32_t x = 0; x < 128 && uv_ok; ++x)
            if (out_nv12[128u * 64u + y * 128 + x] !=
                uint8_t((5u * 53u + y * 11u + x * 5u + 0x40u) & 0xffu))
                uv_ok = false;
    CHECK(y_ok);
    CHECK(uv_ok);

    // 2. Submit P-frame referencing IDR slot 0 -> complete into GPU VRAM offset!
    H264 prev_refs = h0;
    prev_refs.num_refs = 1;
    prev_refs.refs[0] = {7, 0, 0, false};
    AccessUnit prev_au{};
    prev_au.codec = Codec::H264;
    prev_au.avc.state = prev_refs;

    H264 h1 = h0;
    h1.frame = 8;
    h1.poc = 2;
    h1.slot = 1;
    const uint8_t p_bs[] = {0, 0, 1, 0x41, 0xaa, 0xbb};
    AccessUnit au1{};
    au1.codec = Codec::H264;
    au1.size = sizeof(p_bs);
    au1.avc = Picture{h1, 0, sizeof(p_bs), false};

    mv.pattern_seed = 13;
    CHECK(dec->submit(dec->device, 1, au1, prev_au, p_bs, 102u) == 0);
    mv.pump_rbc(kRingOff, d.gen);
    CHECK(mv.decodes_seen == 2);
    CHECK(mv.last_decode_refs == 1 && mv.last_ref_slot0 == 0u && mv.last_ref_fnum0 == 7u);

    constexpr uint64_t kGpuOutOff = 0x20000u;
    Output out_gpu{};
    out_gpu.gpu = kGpuOutOff;
    CHECK(dec->complete(dec->device, 1, 102u, out_gpu, h1) == 0);
    CHECK(mv.vram[kGpuOutOff] == uint8_t((13u * 29u) & 0xffu));
    CHECK(mv.vram[kGpuOutOff + 63 * 128 + 127] ==
          uint8_t((13u * 29u + 63u * 7u + 127u * 3u) & 0xffu));

    // 3. Unsupported codec and 10-bit rejected cleanly
    AccessUnit bad = au1;
    bad.codec = Codec::Hevc;
    CHECK(dec->submit(dec->device, 2, bad, prev_au, p_bs, 103u) == abi::kErrNotImpl);
    bad = au1;
    bad.avc.state.ten_bit = true;
    CHECK(dec->submit(dec->device, 2, bad, prev_au, p_bs, 103u) == abi::kErrNotImpl);

    // 4. Close stream -> DESTROY IB emitted -> reap() frees VRAM once fence retires!
    dec->close(dec->device, 0);
    CHECK(dec->reap != nullptr);
    CHECK(dec->reap(dec->device) == true); // still pending before RBC runs
    CHECK(mv.frees == 0);

    mv.pump_rbc(kRingOff, d.gen);
    CHECK(mv.destroys_seen == 1);
    CHECK(dec->reap(dec->device) == false); // retired and freed!
    CHECK(dec->reap == nullptr);
    CHECK(mv.frees == 1 && mv.allocs == mv.frees);

    gpu::destroy(d.uvd);
    g_mv = nullptr;
}

} // namespace

int main() {
    test_wire_and_packets();
    test_end_to_end_session();
    std::printf("amd-gcn uvd_test: %d checks, %d failed\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
