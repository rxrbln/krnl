// Host unit test for NVIDIA VP5 / NVDEC (0x95B0/0xA0B0/0xB0B0/0xC1B0) H.264 decode
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-common/nvdec.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void* realloc(void* p, size_t n) { return std::realloc(p, n); }
void free(void* p) { std::free(p); }
} // namespace usr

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

struct MockNvdecHw {
    std::vector<uint8_t> vram;
    uint64_t scanout_vram = 0x100000;
    uint64_t next_off = 0x200000;
    uint32_t allocs = 0;
    uint32_t frees = 0;
    uint32_t seq = 0;
    uint32_t completed_seq = 0;
    uint64_t clock_ns = 1000000;

    // Decoded push buffer observations
    uint32_t pushes = 0;
    uint32_t set_obj_count = 0;
    uint32_t last_obj_cls = 0;
    uint32_t last_app_id = 0;
    uint32_t last_ctrl = 0;
    uint32_t last_pic_index = 0;
    uint32_t last_exec_count = 0;
    uint32_t last_slice_count = 0;
    uint32_t last_dpb_refs = 0;
    uint8_t  pattern_seed = 1;

    MockNvdecHw() : vram(64u << 20, 0) {}

    uint8_t* va_ptr(uint64_t va) {
        if (va < fb::nv::kVmBase) return nullptr;
        const uint64_t phys = va - fb::nv::kVmBase;
        if (phys >= vram.size()) return nullptr;
        return vram.data() + phys;
    }

    // Parse GPFIFO push buffer emitted by nvdec_emit_decode and execute H.264 decode
    bool execute_push(const uint32_t* words, uint32_t count, uint32_t& out_seq) {
        using namespace fb::nv::nvdec_mthd;
        ++pushes;
        uint64_t pic_va = 0, slice_va = 0, bs_va = 0;
        uint64_t luma_va[fb::nv::kNvdecDpbSurfaces]{};
        uint64_t chroma_va[fb::nv::kNvdecDpbSurfaces]{};

        uint32_t i = 0;
        while (i < count) {
            const uint32_t hdr = words[i++];
            const uint32_t n = (hdr >> 16) & 0x1fffu;
            const uint32_t mthd = (hdr & 0x1fffu) << 2;
            if (i + n > count) return false;
            for (uint32_t k = 0; k < n; ++k) {
                const uint32_t m = mthd + k * 4u;
                const uint32_t v = words[i++];
                if (m == kSetObject) {
                    ++set_obj_count;
                    last_obj_cls = v;
                } else if (m == kSetApplicationId) {
                    last_app_id = v;
                } else if (m == kSetControlParams) {
                    last_ctrl = v;
                } else if (m == kSetDrvPicSetupOffset) {
                    pic_va = uint64_t(v) << 8;
                } else if (m == kSetInBufBaseOffset) {
                    bs_va = uint64_t(v) << 8;
                } else if (m == kSetPictureIndex) {
                    last_pic_index = v;
                } else if (m == kSetSliceOffsetsBufOffset) {
                    slice_va = uint64_t(v) << 8;
                } else if (m >= kSetPictureLumaOffset0 &&
                           m < kSetPictureLumaOffset0 + fb::nv::kNvdecDpbSurfaces * 4u) {
                    luma_va[(m - kSetPictureLumaOffset0) / 4u] = uint64_t(v) << 8;
                } else if (m >= kSetPictureChromaOffset0 &&
                           m < kSetPictureChromaOffset0 + fb::nv::kNvdecDpbSurfaces * 4u) {
                    chroma_va[(m - kSetPictureChromaOffset0) / 4u] = uint64_t(v) << 8;
                } else if (m == kExecute) {
                    ++last_exec_count;
                    auto* pic = reinterpret_cast<const fb::nv::NvdecH264Pic*>(va_ptr(pic_va));
                    if (pic && slice_va && bs_va) {
                        last_slice_count = pic->slice_count;
                        last_dpb_refs = 0;
                        for (int r = 0; r < 16; ++r)
                            if ((pic->dpb[r].flags >> 12) & 3u) ++last_dpb_refs;
                        const uint32_t cur_idx = (pic->pic_flags1 >> 2) & 0x7fu;
                        const uint32_t w = uint32_t(pic->pic_width_in_mbs) * 16u;
                        const uint32_t h = uint32_t(pic->frame_height_in_mbs) * 16u;
                        uint8_t* dst_y = va_ptr(luma_va[cur_idx]);
                        uint8_t* dst_uv = va_ptr(chroma_va[cur_idx]);
                        if (dst_y && dst_uv) {
                            for (uint32_t y = 0; y < h; ++y)
                                for (uint32_t x = 0; x < w; ++x)
                                    dst_y[y * pic->pitch_luma + x] =
                                        uint8_t((pattern_seed * 41u + y * 5u + x * 3u) & 0xffu);
                            for (uint32_t y = 0; y < h / 2u; ++y)
                                for (uint32_t x = 0; x < w; ++x)
                                    dst_uv[y * pic->pitch_chroma + x] =
                                        uint8_t((pattern_seed * 67u + y * 9u + x * 7u + 0x50u) & 0xffu);
                        }
                    }
                }
            }
        }
        out_seq = ++seq;
        return true;
    }
};

MockNvdecHw* g_hw = nullptr;

bool mock_vram_take(fb::FbDev*, uint64_t bytes, uint64_t align, uint64_t& off) {
    const uint64_t aligned = (g_hw->next_off + align - 1u) & ~(align - 1u);
    if (g_hw->scanout_vram + aligned + bytes > g_hw->vram.size()) return false;
    off = aligned;
    g_hw->next_off = aligned + bytes;
    ++g_hw->allocs;
    return true;
}

void mock_vram_give(fb::FbDev*, uint64_t, uint64_t) {
    ++g_hw->frees;
}

void test_class_and_packets() {
    using namespace fb::nv;
    using namespace gpu::video;

    // Class ID selection across Fermi / Kepler / Maxwell / Pascal
    CHECK(nvdec_class(0x0c0) == kClassNvdecFermi);   // GF100 -> 0x95B0
    CHECK(nvdec_class(0x0d9) == kClassNvdecFermi);   // GF119 -> 0x95B0
    CHECK(nvdec_class(0x0e4) == kClassNvdecKepler);  // GK104 -> 0xA0B0
    CHECK(nvdec_class(0x0f0) == kClassNvdecKepler);  // GK110 -> 0xA0B0
    CHECK(nvdec_class(0x108) == kClassNvdecKepler);  // GK208 -> 0xA0B0
    CHECK(nvdec_class(0x117) == kClassNvdecMaxwell); // GM107 -> 0xB0B0
    CHECK(nvdec_class(0x120) == kClassNvdecMaxwell); // GM200 -> 0xB0B0
    CHECK(nvdec_class(0x130) == kClassNvdecPascal);  // GP100 -> 0xC1B0
    CHECK(nvdec_class(0x134) == kClassNvdecPascal);  // GP104 -> 0xC1B0
    CHECK(nvdec_class(0x050) == 0u);                 // Tesla unsupported
    CHECK(nvdec_class(0x140) == 0u);                 // Volta+ out of range

    // Multi-slice Annex B scanner (skips SPS=7, PPS=8; captures IDR=5 and P=1)
    const uint8_t multi_slice[] = {
        0, 0, 0, 1, 0x67, 0x42, 0x00, // SPS (ignored)
        0, 0, 1, 0x68, 0xce,          // PPS (ignored)
        0, 0, 0, 1, 0x65, 0x88, 0x11, // slice 0 at offset 12
        0, 0, 1, 0x65, 0x99, 0x22     // slice 1 at offset 19
    };
    uint32_t offs[256]{};
    const uint32_t ns = nvdec_scan_slices(multi_slice, sizeof(multi_slice), offs);
    CHECK(ns == 2u);
    CHECK(offs[0] == 12u && offs[1] == 19u && offs[2] == sizeof(multi_slice));

    // Picture setup build (1920x1088 P-frame with short-term + long-term DPB refs)
    H264 h{};
    h.width = h.visible_width = 1920;
    h.height = 1088;
    h.visible_height = 1080;
    h.frame_bits = 6;
    h.poc_bits = 8;
    h.max_refs = 4;
    h.l0 = 2;
    h.l1 = 1;
    h.qp = -3;
    h.chroma = -2;
    h.second_chroma = 2;
    h.direct = true;
    h.cabac = true;
    h.deblock = true;
    h.transform8 = true;
    h.reference = true;
    h.frame = 11;
    h.poc = 22;
    h.slot = 3;

    H264 prev = h;
    prev.num_refs = 2;
    prev.refs[0] = {10, 1, 20, false};
    prev.refs[1] = {0, 2, 0, true};

    const NvdecLayout lay = nvdec_layout(h);
    CHECK((lay.pitch & 255u) == 0 && lay.pitch >= 1920u);
    CHECK((lay.luma_bytes & 255u) == 0 && (lay.chroma_bytes & 255u) == 0);
    CHECK((lay.surf_bytes & 4095u) == 0);
    CHECK(lay.coloc_bytes > 0 && lay.mbhist_bytes > 0 && lay.history_bytes > 0);

    const uint8_t p_nal[] = {0, 0, 1, 0x41, 0xaa, 0xbb, 0xcc};
    Picture pic{h, 0, sizeof(p_nal), false};
    NvdecH264Pic setup{};
    CHECK(nvdec_build_h264_pic(setup, offs, pic, prev, p_nal, lay));
    CHECK(setup.explicit_eos_present_flag == 1u && setup.eos[2] == 1u && setup.eos[3] == 0x0bu);
    CHECK(setup.stream_len == sizeof(p_nal) && setup.slice_count == 1u);
    CHECK(setup.pic_width_in_mbs == 120 && setup.frame_height_in_mbs == 68);
    CHECK(setup.entropy_coding_mode_flag == 1 && setup.transform_8x8_mode_flag == 1);
    CHECK(setup.pitch_luma == lay.pitch && setup.pitch_chroma == lay.pitch);
    CHECK(((setup.pic_flags1 >> 2) & 0x7fu) == 3u);   // CurrPicIdx == 3
    CHECK(((setup.pic_flags1 >> 14) & 0xffffu) == 11u); // frame_num == 11
    CHECK(setup.curr_field_order_cnt[0] == 22 && setup.curr_field_order_cnt[1] == 22);
    CHECK((setup.dpb[0].flags & 0x7fu) == 1u && ((setup.dpb[0].flags >> 12) & 3u) == 3u);
    CHECK(((setup.dpb[0].flags >> 14) & 1u) == 0u && setup.dpb[0].frame_idx == 10);
    CHECK((setup.dpb[1].flags & 0x7fu) == 2u && ((setup.dpb[1].flags >> 14) & 1u) == 1u);
    CHECK(setup.weight_scale_4x4[0][0] == 16u && setup.weight_scale_8x8[1][63] == 16u);

    // Rejection checks
    pic.state.ten_bit = true;
    CHECK(!nvdec_build_h264_pic(setup, offs, pic, prev, p_nal, lay));
    pic.state.ten_bit = false;
    pic.state.slot = kNvdecDpbSurfaces;
    CHECK(!nvdec_build_h264_pic(setup, offs, pic, prev, p_nal, lay));
    pic.state.slot = 0;
    const uint8_t no_slice[] = {0, 0, 1, 0x67, 0x42}; // SPS only, no slice NAL
    CHECK(!nvdec_build_h264_pic(setup, offs, pic, prev, no_slice, lay));

    // Falcon method push stream verification
    NvdecDecodeAddrs addrs{};
    addrs.pic_setup_va = 0x100100000ull;
    addrs.bitstream_va = 0x100102000ull;
    addrs.slice_offsets_va = 0x100100400ull;
    addrs.coloc_va = 0x100200000ull;
    addrs.history_va = 0x100210000ull;
    addrs.mbhist_va = 0x100220000ull;
    addrs.status_va = 0x100100800ull;
    for (uint32_t i = 0; i < kNvdecDpbSurfaces; ++i) {
        addrs.luma_va[i] = 0x100300000ull + i * 0x10000ull;
        addrs.chroma_va[i] = addrs.luma_va[i] + 0x8000ull;
    }
    const NvdecPushBuf pb = nvdec_emit_decode(0u, kClassNvdecMaxwell, true, 5u, 1u, addrs);
    CHECK(pb.count > 40u && pb.count < 96u);
    CHECK(pb.words[0] == pb_hdr(kPbIncr, 0u, nvdec_mthd::kSetObject, 1u));
    CHECK(pb.words[1] == kClassNvdecMaxwell);
    CHECK(pb.words[2] == pb_hdr(kPbIncr, 0u, nvdec_mthd::kSetApplicationId, 1u));
    CHECK(pb.words[3] == nvdec_mthd::kAppIdH264);
    CHECK(pb.words[pb.count - 2] == pb_hdr(kPbIncr, 0u, nvdec_mthd::kExecute, 1u));
    CHECK(pb.words[pb.count - 1] == 0u);
}

void test_end_to_end_decoder() {
    using namespace fb::nv;
    using namespace gpu::video;

    MockNvdecHw hw;
    g_hw = &hw;

    Gpu g{};
    g.chipset = 0x120; // GM200 Maxwell
    g.bar1 = hw.vram.data();
    g.bar1_size = hw.vram.size();
    g.scanout_vram = hw.scanout_vram;
    g.base.pixels = reinterpret_cast<volatile uint32_t*>(hw.vram.data() + hw.scanout_vram);
    g.base.vram_bytes = hw.vram.size() - hw.scanout_vram;
    g.base.vram_take = mock_vram_take;
    g.base.vram_give = mock_vram_give;

    constexpr NvdecOps ops = {
        .push = [](void* drv, const uint32_t* w, uint32_t n, uint32_t& seq) -> bool {
            return static_cast<MockNvdecHw*>(drv)->execute_push(w, n, seq);
        },
        .fence_done = [](void* drv, uint32_t seq) -> bool {
            return static_cast<MockNvdecHw*>(drv)->completed_seq >= seq;
        },
        .clock_ns = [](void* drv) -> uint64_t {
            return static_cast<MockNvdecHw*>(drv)->clock_ns;
        },
    };

    NvdecState* st = nvdec_attach(g, nvdec_class(g.chipset), 0u, ops, &hw);
    CHECK(st != nullptr && g.base.video != nullptr);
    auto* dec = g.base.video;
    CHECK(dec->h264_slots == kNvdecSlots);

    // 1. Submit IDR frame into DPB slot 0 (128x64)
    H264 h0{};
    h0.width = h0.visible_width = 128;
    h0.height = h0.visible_height = 64;
    h0.frame_bits = 4;
    h0.poc_bits = 4;
    h0.max_refs = 2;
    h0.l0 = 1;
    h0.l1 = 1;
    h0.slot = 0;

    const uint8_t idr_bs[] = {0, 0, 1, 0x65, 0x11, 0x22, 0x33};
    AccessUnit au0{};
    au0.codec = Codec::H264;
    au0.size = sizeof(idr_bs);
    au0.avc = Picture{h0, 0, sizeof(idr_bs), true};
    AccessUnit empty{};

    hw.pattern_seed = 3;
    CHECK(dec->submit(dec->device, 0, au0, empty, idr_bs, 1u) == 0);
    CHECK(hw.pushes == 1 && hw.set_obj_count == 1 && hw.last_obj_cls == kClassNvdecMaxwell);
    CHECK(hw.last_app_id == nvdec_mthd::kAppIdH264 && hw.last_exec_count == 1);
    CHECK(hw.last_slice_count == 1 && hw.last_dpb_refs == 0);

    // Fence not yet signaled -> complete() returns kErrAgain
    std::vector<uint8_t> nv12_0(128u * 64u * 3u / 2u, 0);
    Output out0{};
    out0.cpu = nv12_0.data();
    out0.gpu = UINT64_MAX;
    CHECK(dec->complete(dec->device, 0, 1u, out0, h0) == abi::kErrAgain);

    // 2. Submit second frame recycling slot 0 BEFORE frame 0 is completed -> snapshots frame 0!
    hw.completed_seq = 1;
    H264 h1 = h0;
    h1.slot = 0;
    h1.poc = 2;
    h1.frame = 1;
    const uint8_t p_bs[] = {0, 0, 1, 0x41, 0x44, 0x55, 0, 0, 1, 0x41, 0x66};
    AccessUnit au1{};
    au1.codec = Codec::H264;
    au1.size = sizeof(p_bs);
    au1.avc = Picture{h1, 0, sizeof(p_bs), false};
    H264 prev1 = h0;
    prev1.num_refs = 1;
    prev1.refs[0] = {0, 1, 0, false};
    AccessUnit prev_au{};
    prev_au.codec = Codec::H264;
    prev_au.avc.state = prev1;

    hw.pattern_seed = 9;
    CHECK(dec->submit(dec->device, 1, au1, prev_au, p_bs, 2u) == 0);
    CHECK(hw.pushes == 2 && hw.set_obj_count == 1); // object already bound!
    CHECK(hw.last_slice_count == 2 && hw.last_dpb_refs == 1);
    CHECK(hw.allocs == 2); // stream alloc + snapshot alloc

    // Complete frame 0 -> must read preserved seed=3 snapshot and free snapshot VRAM!
    CHECK(dec->complete(dec->device, 0, 1u, out0, h0) == 0);
    CHECK(hw.frees == 1); // snapshot freed
    bool y_ok = true, uv_ok = true;
    for (uint32_t y = 0; y < 64 && y_ok; ++y)
        for (uint32_t x = 0; x < 128 && y_ok; ++x)
            if (nv12_0[y * 128 + x] != uint8_t((3u * 41u + y * 5u + x * 3u) & 0xffu))
                y_ok = false;
    for (uint32_t y = 0; y < 32 && uv_ok; ++y)
        for (uint32_t x = 0; x < 128 && uv_ok; ++x)
            if (nv12_0[128u * 64u + y * 128 + x] !=
                uint8_t((3u * 67u + y * 9u + x * 7u + 0x50u) & 0xffu))
                uv_ok = false;
    CHECK(y_ok);
    CHECK(uv_ok);

    // Complete frame 1 into GPU VRAM offset once fence 2 completes!
    hw.completed_seq = 2;
    constexpr uint64_t kGpuOut = 0x40000u;
    Output out1{};
    out1.gpu = kGpuOut;
    CHECK(dec->complete(dec->device, 1, 2u, out1, h1) == 0);
    const uint8_t* gpu_out = hw.vram.data() + hw.scanout_vram + kGpuOut;
    CHECK(gpu_out[0] == uint8_t((9u * 41u) & 0xffu));
    CHECK(gpu_out[63 * 128 + 127] == uint8_t((9u * 41u + 63u * 5u + 127u * 3u) & 0xffu));

    // Reject non-H.264 codec cleanly
    AccessUnit bad = au0;
    bad.codec = Codec::Av1;
    CHECK(dec->submit(dec->device, 2, bad, prev_au, idr_bs, 3u) == abi::kErrNotImpl);

    // Submit frame 2 into recycled slot 0 and close stream while fence 3 is still pending -> deferred reap!
    CHECK(dec->submit(dec->device, 0, au0, empty, idr_bs, 3u) == 0);
    dec->close(dec->device, 0);
    CHECK(dec->reap != nullptr);
    if (dec->reap) CHECK(dec->reap(dec->device) == true);
    CHECK(hw.frees == 1);

    // Complete fence 3 -> reap frees stream VRAM with zero leaks!
    hw.completed_seq = 3;
    if (dec->reap) CHECK(dec->reap(dec->device) == false);
    CHECK(dec->reap == nullptr);
    CHECK(hw.frees == hw.allocs);

    nvdec_detach(g, st);
    CHECK(st == nullptr && g.base.video == nullptr);
    g_hw = nullptr;
}

} // namespace

int main() {
    test_class_and_packets();
    test_end_to_end_decoder();
    std::printf("nv-common nvdec_test: %d checks, %d failed\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
