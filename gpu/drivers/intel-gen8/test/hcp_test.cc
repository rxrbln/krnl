// Kaby Lake HCP address and batch bounds
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/intel-gen8/hcp.h"
#include <cassert>

using namespace fb::gen8::hcp;

static void check(Standard mode, unsigned w, unsigned h, bool ten = false) {
    FrameInfo frame{};
    frame.ten_bit = ten;
    frame.width = frame.visible_width = w;
    frame.height = frame.visible_height = h;
    const bool vp9 = mode == Standard::Vp9;
    constexpr uint32_t base = 0x100000;
    Job job(frame, mode, 3, 1, vp9 ? 9 : 7, vp9 ? 5 * 4096 : 0);
    job.refs[2] = 4;
    job.collocated[2] = 0;
    const unsigned blocks = ((w + 63) / 64) * ((h + 63) / 64);
    assert(layout::pitch(job.image) == ((w * (ten ? 2 : 1) + 127) & ~127u));
    if (ten) assert(job.row_size() >= 16 * ((h + 6 * ((h + 15) / 16) + 31) & ~31u));
    assert(job.row(0) >= max_access_unit && job.row(job.stores) == job.surface(0));
    assert(job.surface(1) - job.surface(0) >= layout::pitch(job.image) * job.image.height * 3 / 2);
    assert(job.surface(job.pictures) == job.mv(0));
    assert(job.mv(1) - job.mv(0) >= blocks * 64 * (vp9 ? 9 : 4));
    assert(job.mv(job.vectors) == job.aux() && !(job.bytes() & 4095));

    uint32_t words[160];
    Batch b{words, 160};
    auto* addr = job.begin(b, base);
    assert(addr && words[0] == 0x73800004 && words[1] == (vp9 ? 32u : 0u));
    assert(words[6] == 0x73810001 && words[7] == layout::pitch(job.image) - 1);
    for (unsigned i = 0; i < (vp9 ? 4u : 1u); ++i)
        assert(words[8 + 3 * i] == ((ten ? 0xd0000000u : 0x40000000u) | job.image.height));
    assert(addr == words + (vp9 ? 18 : 9) && addr[0] == 0x73820066);
    assert(addr[1] == base + job.surface(3) && addr[31] == base + job.mv(1));
    assert(addr[vp9 ? 92 : 28] == base + job.row(job.stores - 1));
    assert(addr[41] == base + job.surface(4) && addr[70] == base + job.mv(0));
    assert(addr[104] == 0x7383000c && addr[105] == base && addr[108] == base + max_access_unit);
    const unsigned before = b.used;
    assert(b.finish() && !(b.used & 1));
    assert(words[before] == 0x77800000 && words[before + 2] == 0x05000000);
    for (unsigned n = 0; n < b.used; ++n) {
        words[n] = 0xbaadf00d;
        Batch limited{words, n};
        assert(!job.begin(limited, base) || !limited.finish());
        assert(words[n] == 0xbaadf00d);
    }
    b.used = 0;
    assert(!job.begin(b, base + 1) && !job.begin(b, 0xfffff000));
    job.refs[0] = job.pictures;
    assert(!job.begin(b, base));
    b.used = 0;
    job.refs[0] = 0;
    job.collocated[0] = job.vectors;
    assert(!job.begin(b, base));
}

int main() {
    for (unsigned i = 0; i < 2; ++i) {
        const auto mode = i ? Standard::Vp9 : Standard::Hevc;
        check(mode, 320, 238);
        check(mode, 1920, 1080);
        check(mode, max_width, max_height);
        check(mode, 134, 238, true);
        check(mode, max_width, max_height, true);
    }
}
