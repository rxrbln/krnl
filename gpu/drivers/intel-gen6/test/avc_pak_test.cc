// Haswell AVC PAK commands, bounds, macroblocks and output validation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-gen6/avc_pak.h"
#include <cassert>
#include <vector>

using namespace fb::gen6;

static void check(unsigned width, unsigned height, unsigned qp) {
    constexpr uint32_t base = 0x81000000;
    std::vector<uint8_t> input(abi::avc_input_bytes(width, height));
    uint8_t output[32]{};
    gpu::video::EncodeJob job{input.data(), output, width, height, qp, sizeof(output)};
    const pak::Layout l(job);
    assert(l.status + 16 * l.mbw * l.mbh <= l.batch);
    std::vector<uint32_t> words(l.bytes / 4);
    auto* mem = reinterpret_cast<uint8_t*>(words.data());
    l.prepare(mem, job);
    auto* start = words.data() + l.batch / 4;
    pak::Batch batch{start};
    batch.build(l, job, base);
    assert(batch.dst <= words.data() + l.stream / 4 && batch.dst[-1] == reg::kBatchEnd);
    unsigned surfaces = 0, blocks = 0, inserts = 0, stores = 0;
    for (auto* p = start; p < batch.dst - 1;) {
        const unsigned len = (*p & 0x7f) + 2;
        assert(p + len <= batch.dst - 1);
        switch (*p & 0xffff0000) {
        case 0x70010000:
            assert(len == 6 && p[1] == 0 && p[4] == ((height + 31) & ~31u) && p[5] == 0);
            ++surfaces;
            break;
        case 0x70020000:
            assert(len == 61 && p[1] == base + l.recon && p[7] == base + l.raw);
            assert(p[10] == base + l.status && p[52] == p[10]);
            break;
        case 0x70030000:
            assert(len == 26 && p[21] == base + l.stream && p[24] == base + l.guard - 4096);
            break;
        case 0x71000000:
            assert(len == 16 && p[1] + 1 == l.mbw * l.mbh);
            break;
        case 0x70480000:
            if (!inserts) assert(!__builtin_memcmp(p + 2, gpu::video::avc_aud, sizeof(gpu::video::avc_aud)));
            if (inserts == 1) assert((p[1] & 255) == 0x5c && !__builtin_memcmp(p + 2, "\0\0\0\1\x65", 5));
            if (inserts == 2) assert(p[1] == 0x826 && blocks == l.mbw * l.mbh);
            ++inserts;
            break;
        case 0x71490000:
            assert(inserts == 2 && len == 12);
            assert((p[4] & 0xffff) == (blocks / l.mbw * 256 + blocks % l.mbw));
            assert(p[6] == (qp | ((blocks + 1 == l.mbw * l.mbh) << 26)));
            ++blocks;
            break;
        case 0x12400000:
            assert(len == 3 && p[1] == 0x124a0 && p[2] == base && p + len == batch.dst - 1);
            ++stores;
            break;
        }
        p += len;
    }
    assert(surfaces == 1 && inserts == 3 && stores == 1);
    uint32_t written = 0;
    words[0] = abi::cpu_to_le32(16);
    assert(l.finish(mem, job, written) == abi::kErrIo);
    __builtin_memcpy(mem + l.stream, gpu::video::avc_aud, sizeof(gpu::video::avc_aud));
    assert(!l.finish(mem, job, written) && written == 16 && !__builtin_memcmp(output, mem + l.stream, written));
    words[0] = abi::cpu_to_le32(sizeof(output) + 1);
    assert(l.finish(mem, job, written) == abi::kErrTooBig);
    mem[l.guard] = 0;
    assert(l.finish(mem, job, written) == abi::kErrIo);
}

int main() {
    check(16, 16, 1);
    check(320, 238, 26);
    check(1920, 1080, 51);
    check(1920, 1088, 16);
}
