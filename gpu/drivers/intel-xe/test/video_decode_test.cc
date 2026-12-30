// Host unit test for Intel Gen12/Xe VDBOX/MFX H.264 video decode
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-xe/video_decode.h"
#include "drivers/intel-xe/avc_packets.h"
#include "video/decode.h"
#include "core/mem.h"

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

struct MockAlloc {
    uint64_t lmem = 0;
    uint64_t gtt = 0;
    uint64_t size = 0;
    bool live = false;
};

struct MockState {
    std::vector<uint8_t> arena;
    std::vector<MockAlloc> allocs;
    uint64_t next_lmem = 0x1000;
    uint64_t next_gtt = 0x1000000;
    uint32_t alloc_count = 0;
    uint32_t free_count = 0;
    uint32_t fw_requested = 0;
    bool fw_fail = false;
    bool engine_start_fail = false;
    uint32_t engine_starts = 0;
    uint32_t last_engine_base = 0;
    uint32_t last_engine_tlb = 0;
    uint32_t last_engine_lrc_pages = 0;
    uint32_t last_batch = 0;
    uint32_t submits = 0;
    uint32_t flushes = 0;
    uint32_t waits = 0;
    bool idle = true;
    uint8_t pattern_seed = 1;
    bool execute_mfx = true;
    uint32_t last_mfx_pipe_mode = 0;
    uint32_t last_mfx_dst_gtt = 0;
    uint32_t last_mfx_pitch = 0;
    uint32_t last_mfx_uv_off = 0;
    uint32_t last_mfx_w = 0;
    uint32_t last_mfx_h = 0;
    bool last_batch_ended = false;
} g_mock;

void reset_mock() {
    g_mock = MockState{};
    g_mock.arena.assign(16u << 20, 0);
}

MockAlloc* find_by_gtt(uint64_t gtt) {
    for (auto& a : g_mock.allocs)
        if (a.live && gtt >= a.gtt && gtt < a.gtt + a.size) return &a;
    return nullptr;
}

MockAlloc* find_by_lmem(uint64_t lmem) {
    for (auto& a : g_mock.allocs)
        if (a.live && lmem >= a.lmem && lmem < a.lmem + a.size) return &a;
    return nullptr;
}

// Write a Tile-Y NV12 frame into `dst` matching intel-common/video_decode.h::unpack().
// Tile-Y: 128-byte wide x 32-row tiles, 16-byte columns (OWord).
void write_tile_y_nv12(uint8_t* dst, uint32_t pitch, uint32_t uv_off,
                       uint32_t w, uint32_t h, uint8_t seed) {
    for (uint32_t y = 0; y < h; ++y) {
        uint8_t* row = dst + (y & ~31u) * pitch + (y & 31u) * 16u;
        for (uint32_t x = 0; x < w; ++x) {
            const uint32_t off = (x & ~15u) * 32u + (x & 15u);
            row[off] = uint8_t((seed * 37u + y * 5u + x * 3u) & 0xffu);
        }
    }
    const uint32_t ch = h / 2;
    for (uint32_t y = 0; y < ch; ++y) {
        uint8_t* row = dst + uv_off + (y & ~31u) * pitch + (y & 31u) * 16u;
        for (uint32_t x = 0; x < w; ++x) {
            const uint32_t off = (x & ~15u) * 32u + (x & 15u);
            row[off] = uint8_t((seed * 73u + y * 7u + x * 11u + 0x80u) & 0xffu);
        }
    }
}

void simulate_mfx_batch(uint32_t batch_gtt) {
    auto* a = find_by_gtt(batch_gtt);
    if (!a) return;
    const uint32_t off = uint32_t(batch_gtt - a->gtt);
    const auto* dw = reinterpret_cast<const uint32_t*>(g_mock.arena.data() + a->lmem + off);
    const uint32_t max_dw = uint32_t((a->size - off) / 4);
    g_mock.last_mfx_pipe_mode = 0;
    g_mock.last_mfx_dst_gtt = 0;
    g_mock.last_batch_ended = false;
    uint32_t i = 0;
    while (i < max_dw) {
        const uint32_t hdr = dw[i];
        if (hdr == 0x05000000u) { // MI_BATCH_BUFFER_END
            g_mock.last_batch_ended = true;
            break;
        }
        if (hdr == 0x00000000u) { ++i; continue; } // MI_NOOP
        const uint32_t len = (hdr & 0xffu) + 2u;
        if (hdr == 0x70000003u && i + 1 < max_dw) {
            g_mock.last_mfx_pipe_mode = dw[i + 1];
        } else if (hdr == 0x70010004u && i + 4 < max_dw) {
            // MFX_SURFACE_STATE
            g_mock.last_mfx_h = ((dw[i + 2] >> 18) & 0x3fffu) + 1u;
            g_mock.last_mfx_w = ((dw[i + 2] >> 4) & 0x3fffu) + 1u;
            g_mock.last_mfx_pitch = ((dw[i + 3] >> 3) & 0x1ffffu) + 1u;
            g_mock.last_mfx_uv_off = (dw[i + 4] & 0xffffu) * g_mock.last_mfx_pitch;
        } else if (hdr == 0x70020042u && i + 4 < max_dw) {
            // MFX_PIPE_BUF_ADDR_STATE (64-bit addresses)
            g_mock.last_mfx_dst_gtt = dw[i + 4];
        }
        i += len;
    }
    if (g_mock.last_mfx_dst_gtt && g_mock.last_mfx_pitch && g_mock.last_mfx_w && g_mock.last_mfx_h) {
        if (auto* surf = find_by_gtt(g_mock.last_mfx_dst_gtt)) {
            const uint32_t soff = uint32_t(g_mock.last_mfx_dst_gtt - surf->gtt);
            write_tile_y_nv12(g_mock.arena.data() + surf->lmem + soff, g_mock.last_mfx_pitch,
                              g_mock.last_mfx_uv_off, g_mock.last_mfx_w, g_mock.last_mfx_h,
                              g_mock.pattern_seed);
        }
    }
}

} // namespace

// Provide link-time stubs for the fb::xe runtime primitives called by video_decode.cc.
namespace fb::xe {

Mem mem_alloc(Device&, uint64_t size, bool) {
    const uint64_t aligned = (size + kPage - 1) & ~uint64_t(kPage - 1);
    if (g_mock.next_lmem + aligned > g_mock.arena.size()) return {};
    MockAlloc a;
    a.lmem = g_mock.next_lmem;
    a.gtt = g_mock.next_gtt;
    a.size = aligned;
    a.live = true;
    std::memset(g_mock.arena.data() + a.lmem, 0, aligned);
    g_mock.next_lmem += aligned + kPage;
    g_mock.next_gtt += aligned + kPage;
    g_mock.allocs.push_back(a);
    ++g_mock.alloc_count;
    Mem m{};
    m.lmem = a.lmem;
    m.gtt = a.gtt;
    m.size = aligned;
    return m;
}

void lmem_free(Device&, Mem& m) {
    if (!m) return;
    if (auto* a = find_by_lmem(m.lmem)) {
        a->live = false;
        ++g_mock.free_count;
    }
    m = {};
}

bool fw_get(Device&, uint32_t domains) {
    g_mock.fw_requested |= domains;
    return !g_mock.fw_fail;
}

bool engine_start(Device&, Engine& e) {
    ++g_mock.engine_starts;
    g_mock.last_engine_base = e.base;
    g_mock.last_engine_tlb = e.tlb_inv;
    g_mock.last_engine_lrc_pages = e.lrc_pages;
    if (g_mock.engine_start_fail) {
        e.ok = false;
        return false;
    }
    e.ok = true;
    return true;
}

bool request_batch(Engine& e, uint64_t bb) {
    g_mock.last_batch = uint32_t(bb);
    ++g_mock.submits;
    e.open = true;
    return true;
}

bool request_flush(Engine& e) {
    ++g_mock.flushes;
    ++e.seqno;
    e.open = false;
    if (g_mock.execute_mfx) simulate_mfx_batch(g_mock.last_batch);
    return true;
}

bool engine_wait(Engine&, uint32_t) {
    ++g_mock.waits;
    return true;
}

bool engine_idle(Engine&) { return g_mock.idle; }

void Device::log(const char*, uint64_t, const char*, uint64_t) const {}

} // namespace fb::xe

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void* realloc(void* p, size_t n) { return std::realloc(p, n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace {

void test_avc_packets() {
    using namespace gpu::video;
    namespace avc = fb::xe::avc;

    H264 h{};
    h.width = h.visible_width = 1920;
    h.height = 1088;
    h.visible_height = 1080;
    h.frame_bits = 4;
    h.poc_bits = 4;
    CHECK(avc::surface(h, 0) >= max_access_unit);
    CHECK(avc::bytes(h) < (128u << 20));
    CHECK((avc::uv_offset(h) & 4095u) == 0);
    CHECK((avc::bytes(h) & 4095u) == 0);

    // Multi-slice IDR picture
    const uint8_t idr_data[] = {0, 0, 1, 0x65, 0x88, 0, 0, 1, 0x65, 0x99};
    Picture idr{h, 0, sizeof(idr_data), true};
    uint32_t batch[1024]{};
    constexpr uint32_t base = 0x2000000;
    const uint32_t n = avc::build(batch, 1024, base, idr, {}, idr_data);
    CHECK(n > 0 && (n & 1u) == 0 && n <= 1024);
    CHECK(batch[0] == 0x70000003u && batch[1] == 0x202u); // MFX_PIPE_MODE_SELECT (AVC decode)
    CHECK(batch[5] == 0x70010004u);                        // MFX_SURFACE_STATE
    CHECK(batch[9] * avc::pitch(h) == avc::uv_offset(h));
    CHECK(batch[11] == 0x70020042u);                       // MFX_PIPE_BUF_ADDR_STATE (64-bit)
    CHECK(batch[15] == base + avc::surface(h, h.slot));
    CHECK(batch[79] == 0x70030018u && batch[80] == base + avc::bitstream);
    CHECK(n >= 2 && (batch[n - 1] == 0x05000000u || batch[n - 2] == 0x05000000u));

    // P-frame with 2 DPB references (Reference = {frame, slot, poc, long_term}; slots < 7)
    H264 refs = h;
    refs.num_refs = 2;
    refs.refs[0] = {15, 1, -2, false};
    refs.refs[1] = {2, 5, 4, false};
    const uint8_t p_data[] = {0, 0, 1, 0x41, 0xaa};
    Picture p_pic{h, 0, sizeof(p_data), false};
    const uint32_t pn = avc::build(batch, 1024, base, p_pic, refs, p_data);
    CHECK(pn == 324);
    CHECK(batch[30 + 2 * 1] == base + avc::surface(h, 1));
    CHECK(batch[30 + 2 * 5] == base + avc::surface(h, 5));
    CHECK(batch[246 + 2 * 1] == base + avc::mv(h, 1));
    CHECK(batch[246 + 2 * 5] == base + avc::mv(h, 5));
    CHECK(batch[117] == ((3u << (2 * 1)) | (3u << (2 * 5))));

    // Rejection checks
    CHECK(!avc::build(batch, 1024, base + 1, p_pic, refs, p_data));    // unaligned GTT
    CHECK(!avc::build(batch, 1024, 0xfffff000u, p_pic, refs, p_data)); // GTT overflow
    CHECK(!avc::build(batch, pn - 1, base, p_pic, refs, p_data));      // short batch buffer
    p_pic.state.ten_bit = true;
    CHECK(!avc::build(batch, 1024, base, p_pic, refs, p_data));        // 10-bit rejected
    p_pic.state.ten_bit = false;
    p_pic.state.slot = refs.refs[0].slot;
    CHECK(!avc::build(batch, 1024, base, p_pic, refs, p_data));        // slot collision rejected
}

void test_vcs_variants() {
    // 1. Gen12 / DG1 integrated GT: VCS0 at kVcsBase (0x1c0000), kFwVdbox0
    reset_mock();
    {
        fb::xe::Device d{};
        d.gfx = 1200;
        d.fw_present = fb::xe::kFwVdbox0 | fb::xe::kFwRender;
        CHECK(fb::xe::vcs_start(d));
        CHECK(d.vcs != nullptr && d.vcs->ok);
        CHECK(d.vcs->kind == fb::xe::EngineKind::kVideo);
        CHECK(g_mock.last_engine_base == fb::xe::kVcsBase);
        CHECK(g_mock.last_engine_tlb == fb::xe::kVdTlbInv);
        CHECK(g_mock.last_engine_lrc_pages == 3u);
        CHECK((g_mock.fw_requested & fb::xe::kFwVdbox0) != 0);
        CHECK((g_mock.fw_requested & fb::xe::kFwMediaGt) == 0);
        // Second call is idempotent
        const uint32_t starts = g_mock.engine_starts;
        CHECK(fb::xe::vcs_start(d));
        CHECK(g_mock.engine_starts == starts);
        gpu::destroy(d.vcs);
    }

    // 2. Meteor Lake standalone Media GT: kMediaGsi + kVcsBase, kFwMediaGt | kFwVdbox0
    reset_mock();
    {
        fb::xe::Device d{};
        d.gfx = 1270;
        d.mtl = true;
        d.media = true;
        d.fw_present = fb::xe::kFwMediaGt | fb::xe::kFwVdbox0;
        CHECK(fb::xe::vcs_start(d));
        CHECK(g_mock.last_engine_base == fb::xe::kMediaGsi + fb::xe::kVcsBase);
        CHECK(g_mock.last_engine_tlb == fb::xe::kMediaGsi + fb::xe::kVdTlbInv);
        CHECK((g_mock.fw_requested & (fb::xe::kFwMediaGt | fb::xe::kFwVdbox0)) ==
              (fb::xe::kFwMediaGt | fb::xe::kFwVdbox0));
        gpu::destroy(d.vcs);
    }

    // 3. Battlemage Xe2: lrc_pages == 2
    reset_mock();
    {
        fb::xe::Device d{};
        d.gfx = 2001;
        d.bmg = true;
        d.media = true;
        d.fw_present = fb::xe::kFwMediaGt | fb::xe::kFwVdbox0;
        CHECK(fb::xe::vcs_start(d));
        CHECK(g_mock.last_engine_lrc_pages == 2u);
        gpu::destroy(d.vcs);
    }

    // 4. Forcewake failure propagates cleanly
    reset_mock();
    g_mock.fw_fail = true;
    {
        fb::xe::Device d{};
        d.gfx = 1200;
        d.fw_present = fb::xe::kFwVdbox0;
        CHECK(!fb::xe::vcs_start(d));
        CHECK(d.vcs == nullptr);
    }
}

void test_decoder_session_and_unpack() {
    using namespace gpu::video;
    reset_mock();

    fb::xe::Device d{};
    d.gfx = 1250; // DG2 / Alchemist
    d.fw_present = fb::xe::kFwVdbox0;
    d.lmem_cpu = g_mock.arena.data();
    CHECK(fb::xe::video_start(d));
    CHECK(d.base.video != nullptr);
    auto* dec = d.base.video;
    CHECK(dec->h264_slots == Session::capacity);
    CHECK(dec->hevc_slots == 0 && dec->av1_slots == 0 && dec->jpeg_slots == 0);
    CHECK(dec->submit != nullptr && dec->complete != nullptr && dec->close != nullptr);

    // Build an IDR AccessUnit for a 128x64 frame
    H264 h{};
    h.width = h.visible_width = 128;
    h.height = h.visible_height = 64;
    h.frame_bits = 4;
    h.poc_bits = 4;
    h.slot = 0;

    const uint8_t idr_nal[] = {0, 0, 1, 0x65, 0x11, 0x22, 0x33};
    AccessUnit au0{};
    au0.codec = Codec::H264;
    au0.size = sizeof(idr_nal);
    au0.avc = Picture{h, 0, sizeof(idr_nal), true};
    AccessUnit prev{};

    g_mock.pattern_seed = 7;
    CHECK(dec->submit(dec->device, 0, au0, prev, idr_nal, 0) == 0);
    CHECK(g_mock.submits == 1 && g_mock.flushes == 1);
    CHECK(g_mock.last_mfx_pipe_mode == 0x202u);
    CHECK(g_mock.last_mfx_w == 128 && g_mock.last_mfx_h == 64);
    CHECK(g_mock.last_batch_ended);

    // Submit a second frame reusing slot 0 BEFORE completing frame 0 — triggers snapshot save!
    H264 h1 = h;
    h1.slot = 0;
    h1.poc = 2;
    const uint8_t idr_nal2[] = {0, 0, 1, 0x65, 0x44, 0x55};
    AccessUnit au1{};
    au1.codec = Codec::H264;
    au1.size = sizeof(idr_nal2);
    au1.avc = Picture{h1, 0, sizeof(idr_nal2), true};

    g_mock.pattern_seed = 19;
    CHECK(dec->submit(dec->device, 1, au1, au0, idr_nal2, 0) == 0);
    CHECK(g_mock.submits == 2 && g_mock.flushes == 2);

    // Complete frame 0 -> must read the preserved seed=7 Tile-Y snapshot!
    std::vector<uint8_t> nv12_0(128u * 64u * 3u / 2u, 0);
    FrameInfo fi{};
    fi.width = 128;
    fi.height = 64;
    Output out0{};
    out0.cpu = nv12_0.data();
    out0.gpu = UINT64_MAX;
    CHECK(dec->complete(dec->device, 0, 0, out0, fi) == 0);
    bool y_ok = true, uv_ok = true;
    for (uint32_t y = 0; y < 64 && y_ok; ++y)
        for (uint32_t x = 0; x < 128 && y_ok; ++x)
            if (nv12_0[y * 128 + x] != uint8_t((7u * 37u + y * 5u + x * 3u) & 0xffu))
                y_ok = false;
    for (uint32_t y = 0; y < 32 && uv_ok; ++y)
        for (uint32_t x = 0; x < 128 && uv_ok; ++x)
            if (nv12_0[128u * 64u + y * 128 + x] !=
                uint8_t((7u * 73u + y * 7u + x * 11u + 0x80u) & 0xffu))
                uv_ok = false;
    CHECK(y_ok);
    CHECK(uv_ok);

    // Complete frame 1 -> must read the live seed=19 Tile-Y surface!
    std::vector<uint8_t> nv12_1(128u * 64u * 3u / 2u, 0);
    Output out1{};
    out1.cpu = nv12_1.data();
    out1.gpu = UINT64_MAX;
    CHECK(dec->complete(dec->device, 1, 0, out1, fi) == 0);
    CHECK(nv12_1[0] == uint8_t((19u * 37u) & 0xffu));
    CHECK(nv12_1[63 * 128 + 127] == uint8_t((19u * 37u + 63u * 5u + 127u * 3u) & 0xffu));
    CHECK(nv12_1[128 * 64 + 31 * 128 + 127] ==
          uint8_t((19u * 73u + 31u * 7u + 127u * 11u + 0x80u) & 0xffu));

    // Non-H.264 codec rejected cleanly
    AccessUnit bad = au0;
    bad.codec = Codec::Hevc;
    CHECK(dec->submit(dec->device, 2, bad, au1, idr_nal, 0) == abi::kErrNotImpl);

    // Close stream frees all VideoMem buffers with zero leaks
    dec->close(dec->device, 0);
    CHECK(g_mock.alloc_count > 0 && g_mock.alloc_count == g_mock.free_count);

    gpu::destroy(d.vcs);
}

} // namespace

int main() {
    test_avc_packets();
    test_vcs_variants();
    test_decoder_session_and_unpack();
    std::printf("intel-xe video_decode_test: %d checks, %d failed\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
