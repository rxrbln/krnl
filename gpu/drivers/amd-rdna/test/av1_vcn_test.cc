// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-rdna/rdna_av1.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace v = fb::rdna::vcn;
using gpu::video::Av1;

static void check_context() {
    // FNV-1a per quantizer bank from Mesa 26.3.2 ac_vcn_av1_init_probs(0).
    constexpr uint32_t expected[] = {0x309f8d38, 0x7b107971, 0x1967d06c, 0x482553ec};
    std::vector<uint8_t> context(4 * 22528, 0xcc);
    v::seed_av1(context.data());
    for (unsigned i = 0; i < 4; ++i) {
        uint32_t sum = 2166136261u;
        for (unsigned j = 0; j < 22528; ++j)
            sum = (sum ^ context[i * 22528 + j]) * 16777619u;
        assert(sum == expected[i]);
    }
    const auto mem = v::layout(0x13, {.width = 3840, .height = 2160});
    for (unsigned i = 0; i < 2; ++i) {
        auto b = v::commands(0x1200000000, mem.slot(i), 0x1323450000, true);
        assert(b.count == 64 && b.words[13] == 0x23450000 && b.words[15] == 0x13 && b.words[19] == v::hardware);
        assert(b.words[25] == mem.slot(i) + v::scaling && b.words[29] == (4u << 1));
    }
}

int main(int argc, char** argv) {
    check_context();
    assert(argc == 2);
    auto* in = std::fopen(argv[1], "rb");
    uint8_t header[32];
    assert(in && std::fread(header, 1, 32, in) == 32);
    assert(!std::memcmp(header, "DKIF", 4) && !std::memcmp(header + 8, "AV01", 4));
    Av1 prev{};
    unsigned refs[8]{};
    for (unsigned i = 0; i < 40; ++i) {
        assert(std::fread(header, 1, 12, in) == 12);
        uint32_t size;
        std::memcpy(&size, header, sizeof(size));
        assert(size && size <= gpu::video::max_access_unit);
        std::vector<uint8_t> data(size);
        assert(std::fread(data.data(), 1, size, in) == size);
        Av1 f{};
        uint32_t offset, bytes;
        bool key;
        if (i < 2) {
            for (unsigned n = 0; n < size; ++n)
                assert(!parse_av1(prev, data.data(), n, f, offset, bytes, key));
            data.front() |= 0x80;
            assert(!parse_av1(prev, data.data(), size, f, offset, bytes, key));
            data.front() &= 0x7f;
            if (i) assert(!parse_av1({}, data.data(), size, f, offset, bytes, key));
        }
        assert(parse_av1(prev, data.data(), size, f, offset, bytes, key));
        assert(key == (i % 20 == 0) && offset + bytes <= size);
        auto m = v::av1_picture(17, i + 1, f, prev, bytes);
        assert(m.header.total == 3828 && m.header.sequence == i + 1 && m.codec.id == 0x11);
        assert(m.decode.stream == 0x13 && m.decode.context_size == 36416512);
        assert(m.decode.dpb_size == v::layout(0x13, f).dpb_bytes && m.decode.db_uv_pitch == 192);
        const auto& a = m.av1;
        assert(a.width == 320 && a.height == 240 && a.curr_pic_idx < 9 && (a.flags & 1));
        assert(a.tile_info[0].size && a.tile_info[0].offset + a.tile_info[0].size == bytes);
        unsigned occupied = 1u << a.curr_pic_idx;
        for (auto id : a.ref_frame_map) {
            assert(id < 9);
            occupied |= 1u << id;
        }
        assert(occupied == 0x1ff);
        for (unsigned j = 0; j < 7; ++j) {
            assert(a.frame_refs[j] == (key ? 0x7f : refs[f.frame_refs[j]]));
            assert(a.frame_refs[j] != a.curr_pic_idx);
        }
        for (unsigned j = 0; j < 8; ++j)
            if (f.refresh_frame_flags & (1u << j)) refs[j] = a.curr_pic_idx;
        prev = f;
    }
    assert(std::fgetc(in) == EOF);
    std::fclose(in);
    std::puts("VCN3 AV1 context and 40 frame packets passed");
}
