// Kaby Lake VP9 command and entropy context checks
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/intel-gen8/vp9_packets.h"
#include <cassert>
#include <cstring>

using namespace gpu::video;
using fb::gen8::hcp::Batch;
namespace vp9 = fb::gen8::vp9;

static uint8_t pages[5 * 4096];
static uint32_t words[80];
static AccessUnit pic, prev;

static void packet(unsigned count) {
    for (unsigned i = 0; i < count; ++i) {
        words[i] = 0xdeadbeef;
        Batch short_batch{words, i};
        assert(!vp9::emit(short_batch, pic, prev, nullptr, pages));
        assert(words[i] == 0xdeadbeef);
    }
    Batch batch{words, count};
    assert(vp9::emit(batch, pic, prev, nullptr, pages) && batch.used == count);
    prev = pic;
}

int main() {
    auto& h = pic.vp9;
    pic.codec = Codec::Vp9;
    pic.size = 2048;
    h.width = h.visible_width = 638;
    h.height = h.visible_height = 358;
    h.uncompressed_size = 18;
    h.header_size = 270;
    h.show_frame = h.key_frame = h.refresh_context = h.lossless = true;
    h.context_idx = 2;
    std::memset(pages, 0xcc, sizeof(pages));
    packet(24);
    assert(words[0] == 0x73b20006 && words[1] == 0 && words[3] == 0 && words[4] == 0);
    assert(words[5] == 0x00040004 && words[6] == 0x00040004 && !words[7]);
    assert(words[8] == 0x73b0000b && words[9] == (639 | (359 << 16)));
    assert(words[10] == 0xa0004002 && words[18] == (18 | (270 << 16)));
    assert(words[21] == 0x73a00001 && words[22] == 2030 && words[23] == 18);

    auto* temp = pages + 4 * 4096;
    assert(vp9::context(h) == 4);
    assert(temp[0] == 100 && temp[11] == 13 && !temp[12]);
    assert(temp[64] == 195 && temp[73] == 31 && temp[163] == 191 && temp[1647] == 6);
    assert(!temp[1648] && temp[1664] == 192 && temp[1666] == 64 && !temp[1667]);
    assert(temp[1756] == 158 && temp[1920] == 144 && temp[2019] == 255);
    for (unsigned i = 0; i < 4; ++i) {
        auto* p = pages + i * 4096;
        assert(!std::memcmp(p, temp, 1667) && p[1667] == 2 && p[1756] == 199);
        assert(p[1804] == 32 && p[1829] == 128 && p[1830] == 216);
        const uint8_t fractional[] = {128,128,64, 96,112,64, 64,96,64};
        assert(!std::memcmp(p + 1851, fractional, 9) && !std::memcmp(p + 1860, fractional, 9));
        assert(p[1869] == 160 && p[1870] == 128 && p[1871] == 160 && p[1872] == 128);
        assert(p[1920] == 120 && p[2020] == 0 && p[2048] == 0xcc);
    }

    // Model the device writing back an adapted key-frame table.
    temp[64] = 45;
    h.key_frame = h.lossless = false;
    h.high_precision_mv = h.use_prev_mvs = true;
    h.frame_filter = 4;
    h.sign_bias[3] = 1;
    h.context_idx = 0;
    h.base_q = 12;
    h.delta_q_y_dc = -3;
    h.delta_q_uv_ac = 1;
    h.lf_level = 32;
    h.lf_delta_enabled = true;
    h.lf_mode_deltas[1] = -2;
    packet(24);
    assert(vp9::context(h) == 0 && pages[64] == 45 && pages[1756] == 199);
    assert(words[3] == 0x1c202222 && words[4] == 0x1a1e1a1e);
    assert(words[5] == (14 | (19 << 16)) && words[6] == (17 | (20 << 16)));
    assert(words[10] == 0x40424b); // no temporal prediction immediately after a key
    for (unsigned i = 0; i < 3; ++i) {
        assert(words[12 + i] == 0x40004000);
        assert(words[15 + i] == (637 | (357 << 16)));
    }

    // Non-refreshing inter pictures must not destroy the reference context.
    pages[1667] = 61;
    h.refresh_context = false;
    h.seg_enabled = h.seg_update_map = h.seg_temporal = true;
    h.seg_tree_probs[3] = 92;
    h.seg_pred_probs[1] = 179;
    h.tile_cols_log2 = 1;
    h.tile_rows_log2 = 2;
    for (auto& e : h.seg_feature_enabled[7]) e = true;
    h.seg_feature_data[7][0] = 253;
    h.seg_feature_data[7][1] = -40;
    h.seg_feature_data[7][2] = 2;
    packet(80);
    assert(words[57] == 7 && words[58] == 13 && words[59] == 0x202 && !words[60]);
    assert(words[62] == (1336 | (1828 << 16)));
    assert(words[66] == 0x5c40264b && words[67] == 0x201);
    assert(vp9::context(h) == 4 && temp[1667] == 61 && temp[2013] == 92 && temp[2018] == 179);
    temp[1667] = 7;

    // Switching contexts must leave updates in the original page.
    h.context_idx = 3;
    h.refresh_context = true;
    h.seg_enabled = h.seg_update_map = h.seg_temporal = false;
    h.parallel_mode = true;
    packet(24);
    assert(vp9::context(h) == 3 && (words[10] & 0x14002) == 0x14000);
    pages[3 * 4096 + 64] = 21;
    h.context_idx = 0;
    h.parallel_mode = false;
    packet(24);
    assert(pages[64] == 45 && pages[1667] == 61 && (words[10] & 0x14002) == 0x4002);

    h = Vp9{};
    h.intra_only = true;
    h.context_idx = 1;
    h.reset_context = 2;
    pages[4096 + 64] = 4;
    vp9::prepare(pages, h, prev.vp9);
    assert(pages[4096 + 64] == 195 && temp[64] == 45 && pages[1667] == 61);
    assert(pages[3 * 4096 + 64] == 21);
    h.intra_only = false;
    h.error_resilient = true;
    vp9::prepare(pages, h, {});
    assert(temp[64] == 195 && temp[1667] == 2 && pages[1667] == 2);

    // Profile 2 selects the 10-bit tables for all four quantizers.
    h.ten_bit = h.key_frame = true;
    h.width = h.visible_width = 638;
    h.height = h.visible_height = 358;
    h.uncompressed_size = 18;
    h.header_size = 270;
    h.base_q = 12;
    h.delta_q_y_dc = -3;
    h.delta_q_uv_ac = 1;
    h.seg_enabled = h.seg_feature_enabled[7][0] = true;
    h.seg_feature_data[7][0] = 253;
    packet(80);
    assert(words[5] == (28 | (40 << 16)) && words[6] == (37 | (44 << 16)));
    assert(words[62] == (5347 | (7312 << 16)));
    assert(words[67] == 0x22000000);
}
