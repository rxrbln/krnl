// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/intel-gen8/avc_pak.h"
#include <cassert>
#include <vector>

using namespace fb::gen8;
static void check(unsigned w, unsigned h, unsigned qp) {
    std::vector<uint8_t> input(abi::avc_input_bytes(w, h));
    for (unsigned i = 0; i < input.size(); ++i) input[i] = (i * 13 + i / w) & 255;
    gpu::video::EncodeJob job{input.data(), nullptr, w, h, qp, abi::kAvcOutputBytes};
    pak::Layout l(job);
    std::vector<uint32_t> storage(l.bytes / 4);
    auto* mem = reinterpret_cast<uint8_t*>(storage.data());
    l.tile(mem, job);
    for (unsigned plane = 0; plane < 2; ++plane) {
        unsigned rows = h >> plane;
        for (unsigned y = 0; y < (l.h.height >> plane); ++y) for (unsigned x = 0; x < w; ++x) {
            unsigned tile = (y / 32) * (avc::pitch(l.h) / 128) + x / 128;
            unsigned within = (x % 128) / 16 * 512 + (y % 32) * 16 + x % 16;
            auto byte = mem[l.raw + plane * avc::uv_offset(l.h) + tile * 4096 + within];
            assert(byte == input[plane * w * h + (y < rows ? y : rows - 1) * w + x]);
        }
    }
    uint32_t* start = storage.data() + l.batch / 4;
    pak::Batch batch{start};
    batch.build(l, job, 0x100000);
    assert(batch.dst <= storage.data() + l.stream / 4);
    assert(l.guard + 4096 == l.bytes && l.guard > l.stream);
    unsigned count = 0;
    for (auto* p = start; p < batch.dst - 1; p += (*p & 0xff) + 2) {
        if ((*p & 0xffff0000) != 0x71490000) continue;
        assert((p[4] & 0xffff) == (count / l.mbw * 256 + count % l.mbw));
        assert(p[6] == (qp | ((count + 1 == l.mbw * l.mbh) << 26)));
        // A missing edge mask makes DC prediction drift even in a valid stream.
        if (l.mbw > 2 && l.mbh > 1) {
            if (!count) assert(p[9] == 0);
            if (count == 1) assert(p[9] == 0x60);
            if (count == l.mbw) assert(p[9] == 0x18);
            if (count == l.mbw + 1) assert(p[9] == 0x7c);
            if (count == 2 * l.mbw - 1) assert(p[9] == 0x74);
        }
        ++count;
    }
    assert(count == l.mbw * l.mbh && batch.dst[-1] == reg::kMiBatchEnd);
}

int main() {
    check(16, 16, 1);
    check(320, 238, 26);
    check(1920, 1080, 51);
    check(1920, 1088, 16);
}
