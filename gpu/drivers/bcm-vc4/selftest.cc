// VideoCore IV bring-up check: an empty frame bins and renders a clear colour into memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/pipe.h"

namespace fb::vc4 {

namespace {

constexpr uint32_t kSize = 64, kClear = 0xff3366ccu, kUnset = 0xdeadbeefu;

uint32_t put(const Bo& to, uint32_t at, const cl::List& l) {
    __builtin_memcpy(to.cpu + at, l.data(), l.size());
    return to.gpu + at + l.size();
}

} // namespace

bool selftest(Device& d, Queue& q) {
    constexpr uint32_t kRclAt = 2048, kPixels = kSize * kSize;
    Bo lists, target, tiles;
    const TileMemory m = tile_memory(1, 0);
    bool lost = false, ok = bo_alloc(d, kPage, lists) && bo_alloc(d, kPixels * 4, target) && bin_alloc(d, m.bytes, tiles);
    uint64_t seq = 0;
    if (ok) {
        for (uint32_t i = 0; i < kPixels; ++i) abi::wr_le32(target.cpu + i * 4, kUnset);
        cl::List b, r;
        cl::binning_config(b, tiles.gpu + m.lists, m.list_bytes, tiles.gpu, 1, 1);
        cl::simple(b, cl::kStartTileBinning);
        cl::prim_list_format(b);
        cl::simple(b, cl::kIncrementSemaphore);
        cl::simple(b, cl::kFlush);
        Frame f;
        f.width = f.height = kSize, f.x1 = f.y1 = 1, f.tiles_x = 1;
        f.color.addr = target.gpu, f.color.store = true;
        f.clear = true, f.clear_color = kClear, f.lists = tiles.gpu + m.lists;
        rcl(r, f);
        Job j;
        j.bin_start = lists.gpu, j.bin_end = put(lists, 0, b), j.tile_mem = tiles.gpu;
        j.render_start = lists.gpu + kRclAt, j.render_end = put(lists, kRclAt, r);
        j.lost = &lost;
        seq = b.ok() && r.ok() ? submit(d, q, j) : 0;
        ok = seq && wait(d, q, seq, 2000000u) && !lost;
    }
    uint32_t wrong = 0, first = 0;
    for (uint32_t i = 0; ok && i < kPixels; ++i)
        if (abi::rd_le32(target.cpu + i * 4) != kClear && !wrong++) first = i;
    if (!seq) report(d, "self test: no memory");
    else if (!ok) report(d, "self test: no end of the frame");
    else if (wrong) report(d, "self test: wrong pixels, the first", wrong, abi::rd_le32(target.cpu + first * 4));
    if (seq && !passed(q, seq)) stop_all(d, q); // nothing may write the buffers after they are gone
    bo_free(d, lists), bo_free(d, target), bin_free(d, tiles);
    return ok && !wrong;
}

} // namespace fb::vc4
