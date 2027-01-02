// Kaby Lake HCP long-format decode. Intel KBL PRM volumes 2a, 2d and 10.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "abi/endian.h"
#include "drivers/intel-common/avc_layout.h"

namespace fb::gen8::hcp {
using namespace gpu::video;
namespace layout = fb::intel::avc;

struct Batch {
    uint32_t* dst;
    unsigned capacity, used = 0;

    uint32_t* command(unsigned op, unsigned count) {
        if (count < 2 || count > capacity - used) return nullptr;
        auto* p = dst + used;
        used += count;
        __builtin_memset(p, 0, count * 4);
        p[0] = 0x73800000 | (op << 16) | (count - 2);
        return p;
    }

    bool finish() {
        if (capacity - used < 3 + ((used + 3) & 1)) return false;
        dst[used++] = 0x77800000; // VD_PIPELINE_FLUSH
        dst[used++] = (1u << 16) | (1u << 4) | 1; // HCP flush, wait for parser and HCP
        dst[used++] = 0x05000000; // MI_BATCH_BUFFER_END
        if (used & 1) dst[used++] = 0;
        if constexpr (abi::is_big_endian())
            for (unsigned i = 0; i < used; ++i) dst[i] = abi::cpu_to_le32(dst[i]);
        return true;
    }
};

enum class Standard { Hevc, Vp9 };

// One fenced job per stream. The bitstream, row stores and batch page
// can be reused after the fence. Keep the DPB, MVs and codec state live.
struct Job {
    FrameInfo image;
    Standard mode;
    unsigned slot, current_mv, pictures, vectors, stores, extra;
    unsigned refs[8]{}, collocated[8]{};

    Job(const FrameInfo& h, Standard codec, unsigned output, unsigned mv, unsigned surfaces,
        unsigned aux = 0)
        : image(h), mode(codec), slot(output), current_mv(mv), pictures(surfaces),
          vectors(mode == Standard::Vp9 ? 2 : pictures), stores(mode == Standard::Vp9 ? 8 : 9), extra(aux) {
        image.height = (h.height + 63) & ~63u;
    }
    // Bound each row store by the longest edge in pixels. At 10 bits the
    // deblock column needs 16 bytes per row plus six rows per 16-row CTB.
    uint32_t row_size() const {
        const unsigned width = (image.width + 63) & ~63u;
        return layout::page((image.ten_bit ? 24 : 18) * (width > image.height ? width : image.height));
    }
    uint32_t row(unsigned i) const { return layout::scratch + i * row_size(); }
    uint32_t surface(unsigned i) const { return row(stores) + i * layout::image(image); }
    uint32_t mv(unsigned i) const {
        // Per 64x64 region, allow four HEVC or nine VP9 cache lines.
        const unsigned blocks = ((image.width + 63) / 64) * (image.height / 64);
        return surface(pictures) + i * layout::page(blocks * 64 * (mode == Standard::Vp9 ? 9 : 4));
    }
    uint32_t aux() const { return mv(vectors); }
    uint32_t bytes() const { return aux() + extra; }

    uint32_t* begin(Batch& b, uint32_t base) const {
        if (!image.width || image.width > max_width || !image.height ||
            image.height > ((max_height + 63) & ~63u) || image.format != Format::NV12 || slot >= pictures ||
            current_mv >= vectors || (base & 4095) || bytes() > UINT32_MAX - base) return nullptr;
        auto* pipe = b.command(0, 6); // HCP_PIPE_MODE_SELECT
        if (!pipe) return nullptr;
        pipe[1] = uint32_t(mode) << 5;
        for (unsigned i = 0; i < (mode == Standard::Vp9 ? 4u : 1u); ++i) {
            auto* surf = b.command(1, 3);
            if (!surf) return nullptr;
            surf[1] = ((i ? i + 1 : 0) << 28) | (layout::pitch(image) - 1);
            surf[2] = ((image.ten_bit ? 13u : 4u) << 28) | image.height;
        }
        auto* addr = b.command(2, 104); // HCP_PIPE_BUF_ADDR_STATE
        if (!addr) return nullptr;
        addr[1] = base + surface(slot);
        // Deblocking and metadata line/tile stores. HEVC adds SAO,
        // VP9 places its two bitstream row stores after the segment map.
        for (unsigned i = 0; i < stores; ++i) {
            unsigned dw = mode == Standard::Vp9 && i >= 6 ? 89 + 3 * (i - 6) : 4 + 3 * i;
            addr[dw] = base + row(i);
        }
        addr[31] = base + mv(current_mv);
        for (unsigned i = 0; i < 8; ++i) {
            if (refs[i] >= pictures || collocated[i] >= vectors) return nullptr;
            addr[37 + i * 2] = base + surface(refs[i]);
            addr[66 + i * 2] = base + mv(collocated[i]);
        }
        auto* indirect = b.command(3, 14); // HCP_IND_OBJ_BASE_ADDR_STATE
        if (!indirect) return nullptr;
        indirect[1] = base;
        indirect[4] = base + max_access_unit;
        return addr;
    }
};
} // namespace fb::gen8::hcp
