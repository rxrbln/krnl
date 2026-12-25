// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-rdna/rdna_hevc.h"
#include "video/annexb.h"
#include <cassert>
#include <cstdio>
#include <vector>

using namespace gpu::video;
namespace v = fb::rdna::vcn;

int main(int argc, char** argv) {
    assert(argc == 2);
    FILE* f = fopen(argv[1], "rb");
    assert(f);
    std::vector<uint8_t> data(max_access_unit);
    unsigned size = fread(data.data(), 1, data.size(), f);
    assert(size && feof(f));
    fclose(f);

    Hevc prev{};
    uint32_t frames = 0, seen = 0;
    bool future = false, non_reference = false;
    for (unsigned pos = 0; pos < size;) {
        // AUD_NUT delimits the access units produced by the test encoder.
        unsigned end = start_code(data.data(), pos + 4, size);
        while (end + 3 < size && data[end + 3] != 70)
            end = start_code(data.data(), end + 3, size);
        auto* p = data.data() + pos;
        Hevc h{};
        uint32_t offset, bytes;
        bool idr;
        assert(parse_hevc(prev, p, end - pos, h, offset, bytes, idr));
        assert(idr == (frames % 20 == 0));
        assert(h.visible_width == 320 && h.visible_height == 238);
        assert(h.time_scale && h.time_scale == 30 * h.num_units_in_tick);
        assert(h.poc >= 0 && h.poc < 20 && !(seen & (1u << h.poc)));
        seen |= 1u << h.poc;
        assert(offset + bytes <= end - pos && !p[offset] && !p[offset + 1] && p[offset + 2] == 1);

        auto m = v::hevc_picture(1, ++frames, h, prev, bytes);
        const auto& a = m.hevc;
        assert(m.header.total == sizeof(m) && m.header.sequence == frames);
        assert(m.decode.stream == 0x10 && m.codec.id == 0x0d && m.codec.size == 296);
        assert(m.decode.bitstream_bytes >= bytes && !(m.decode.bitstream_bytes % 128));
        assert(a.current <= max_hevc_refs && a.poc == h.poc);
        assert((a.rps_bits == 0) == idr && !!(a.sps & (1u << 11)) == !idr);
        non_reference |= a.non_reference;
        unsigned occupied = 1u << a.current;
        for (unsigned i = 0; i < 16; ++i) {
            unsigned slot = a.slots[i];
            if (slot == 0x7f) continue;
            assert(!idr && slot <= max_hevc_refs && !(occupied & (1u << slot)));
            occupied |= 1u << slot;
            unsigned j = 0;
            while (j < prev.num_refs && prev.refs[j].slot != slot) ++j;
            assert(j < prev.num_refs && prev.refs[j].poc == a.orders[i]);
        }
        for (unsigned i = 0; i < 8; ++i) {
            assert(a.long_term[i] == 0xff);
            if (a.before[i] != 0xff) {
                unsigned j = a.before[i];
                assert(j < 16 && a.slots[j] != 0x7f && a.orders[j] < h.poc);
            }
            if (a.after[i] != 0xff) {
                unsigned j = a.after[i];
                assert(j < 16 && a.slots[j] != 0x7f && a.orders[j] > h.poc);
                future = true;
            }
        }
        Hevc invalid{};
        if (frames == 1) {
            assert(!parse_hevc({}, p, size, invalid, offset, bytes, idr));
            assert(!parse_hevc({}, p, offset + 5, invalid, offset, bytes, idr));
        } else if (frames == 2) {
            assert(!parse_hevc({}, p, end - pos, invalid, offset, bytes, idr));
            Hevc missing = prev;
            missing.num_refs = 0;
            assert(!parse_hevc(missing, p, end - pos, invalid, offset, bytes, idr));
        }
        if (!(frames % 20)) {
            assert(seen == (1u << 20) - 1);
            seen = 0;
        }
        prev = h;
        pos = end;
    }
    assert(frames == 40 && future && non_reference);
}
