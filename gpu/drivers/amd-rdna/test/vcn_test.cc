// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "video/decode.h"
#include "drivers/amd-rdna/rdna_vcn_packets.h"
#include <cassert>
#include <cstdio>
#include <vector>

using namespace gpu::video;
namespace v = fb::rdna::vcn;
static int closes;
static bool ready;
static uint32_t active[v::slots * v::streams], displayed;
static int32_t last_poc;
static bool reordered;

static int32_t submit(void*, unsigned i, const AccessUnit& unit, const AccessUnit& old, const uint8_t* p, uint32_t seq) {
    const auto& pic = unit.avc;
    const auto& prev = old.avc.state;
    assert(i < v::slots * v::streams && !active[i] && seq && !p[0] && !p[1] && p[2] == 1);
    active[i] = seq;
    auto m = v::picture(1, seq, pic, prev);
    assert(m.header.total == sizeof(m) && m.header.sequence == seq);
    assert(m.avc.references == (pic.idr ? 0 : prev.num_refs) && m.decode.bitstream_bytes >= pic.size && !(m.decode.bitstream_bytes % 128));
    for (unsigned j = 0; j < m.avc.references; ++j) {
        assert(m.avc.slots[j] == prev.refs[j].slot && m.avc.slots[j] != m.avc.current);
        assert(m.avc.frames[j] == prev.refs[j].frame && m.avc.orders[j][0] == prev.refs[j].poc);
    }
    const auto mem = v::layout(7, pic.state);
    auto b = v::commands(0x1234000000, mem.slot(i % v::slots), 0x1300000000);
    assert(b.count == 64 && b.words[3] == 0x12);
    assert(v::dispatch(0x1234000000, b.count, seq).count == 32);
    return 0;
}

int main(int argc, char** argv) {
    assert(argc > 1);
    // Every backend should see the same checks before it receives an AVC
    // picture, including when the previous decoded picture is still live.
    AccessUnit old{}, next{};
    auto& a = next.avc.state;
    a.width = a.visible_width = 320;
    a.height = a.visible_height = 240;
    old.avc.state.num_refs = 1;
    old.avc.state.refs[0].slot = 0;
    assert(!next.valid(old));
    a.slot = 1;
    assert(next.valid(old));
    a.visible_height = 242;
    assert(!next.valid(old));
    a.visible_height = 240;
    a.slot = max_h264_refs + 1;
    assert(!next.valid(old));
    for (uint32_t width : {320u, 1920u, 2560u, 3440u, 3840u}) {
        FrameInfo h{.width = width, .height = width == 3840 ? 2160u : 1440u};
        for (auto type : {7u, 0x10u, 0x13u}) {
            auto mem = v::layout(type, h);
            assert(mem.pages == 2 && mem.slot(0) >= v::hardware + mem.context_bytes);
            assert(mem.slot(1) + v::output + v::uv_offset(h) * 3 / 2 <= mem.bytes());
            assert(mem.dpb_bytes >= (type == 0x13 ? 9 : 7) * v::uv_offset(h) * 3 / 2);
            h.max_reorder = 6;
            assert(v::layout(type, h).pages == (type == 0x13 ? 2 : 8));
            h.max_reorder = 0;
        }
    }
    for (int arg = 1; arg < argc; ++arg) {
        FILE* f = fopen(argv[arg], "rb");
        assert(f);
        std::vector<uint8_t> data(max_access_unit);
        size_t n = fread(data.data(), 1, data.size(), f);
        fclose(f);
        Decoder d{};
        d.h264_slots = v::slots;
        d.av1_slots = v::av1_slots;
        d.submit = submit;
        auto& s = d.streams[0];
        displayed = 0;
        reordered = false;
        ready = true;
        d.complete = [](void*, unsigned i, uint32_t seq, Output, const FrameInfo& h) -> int32_t {
            assert(active[i] == seq);
            if (!ready) return abi::kErrAgain;
            assert(h.poc == 0 || h.poc == last_poc + 2);
            last_poc = h.poc;
            active[i] = 0;
            reordered |= ++displayed != seq;
            return 0;
        };
        d.close = [](void*, unsigned stream) {
            ++closes;
            for (unsigned i = 0; i < v::slots; ++i) active[stream * v::slots + i] = 0;
        };
        Result r{};
        assert(d.decode(&d, nullptr, 1, r, Codec::Hevc) == abi::kErrNotImpl);
        assert(d.decode(&d, nullptr, max_access_unit + 1, r) == abi::kErrInval);
        uint32_t frames = 0, first_bytes = 0;
        for (size_t pos = 0; pos < n;) {
            size_t end = pos + 1;
            while (end + 4 < n && __builtin_memcmp(data.data() + end, "\0\0\0\1\11", 5)) ++end;
            if (end + 4 >= n) end = n;
            auto* p = data.data() + pos;
            if (!frames) {
                first_bytes = end;
                for (size_t len = 0; len < end; ++len) {
                    Picture pic{};
                    parse({}, p, len, pic);
                }
                assert(d.decode(&d, p, 5, r) == abi::kErrInval);
                // Two access units, incomplete headers and forbidden NALs must
                // not claim the decoder or advance reference state.
                assert(d.decode(&d, p, n, r) == abi::kErrInval);
                Picture first{};
                assert(parse({}, p, end, first) && first.idr);
                assert(d.decode(&d, p, first.offset + 4, r) == abi::kErrInval);
                p[first.offset + 3] |= 0x80;
                assert(d.decode(&d, p, end, r) == abi::kErrInval);
                p[first.offset + 3] &= 0x7f;
                assert(!s.owner && !s.previous.avc.state.width && !s.sequence);
            } else if (frames == 1) {
                Picture dependent{};
                assert(!parse({}, p, end - pos, dependent));
                auto skipped = s.previous.avc.state;
                ++skipped.frame;
                assert(!parse(skipped, p, end - pos, dependent));
            }
            assert(!d.decode(&d, p, end - pos, r));
            assert(r.frame.visible_width == 320 && r.frame.visible_height == 238 && r.frame.packed_size() == 320*238*3/2);
            assert(r.sequence == ++frames);
            if (frames == 1) {
                Result other{};
                // A backend still destroying the last stream can defer a new
                // owner. Retrying must see a clean reference chain and sequence.
                d.submit = [](void*, unsigned, const AccessUnit&, const AccessUnit&,
                              const uint8_t*, uint32_t) -> int32_t { return abi::kErrAgain; };
                assert(d.decode(&other, p, end - pos, other) == abi::kErrAgain);
                assert(!d.find(&other) && s.count == 1);
                d.submit = submit;
                assert(!d.decode(&other, p, end - pos, other));
                assert(other.sequence == 1 && active[v::slots] == 1);
                assert(d.decode(&r, p, end - pos, other) == abi::kErrBusy);
                assert(d.decode(&other, p, end - pos, other, Codec::Av1) == abi::kErrInval);
                d.release(&other);
                assert(!active[v::slots] && active[0] == 1 && s.count == 1);
            }
            assert(r.depth >= 2 && r.depth <= s.slots);
            if (frames == 1 && s.previous.avc.state.max_reorder)
                assert(d.receive(&d, 0, {}, 0, false, r) == abi::kErrAgain);
            if (s.count == s.slots) {
                assert(d.decode(&d, p, end - pos, r) == abi::kErrAgain);
                assert(d.receive(&d, frames, {}, 0, false, r) == abi::kErrInval);
                assert(d.receive(&r, 0, {}, 0, false, r) == abi::kErrPerm);
                assert(d.receive(&d, 0, {.cpu = p}, 1, false, r) == abi::kErrInval);
                assert(d.receive(&d, 0, {.gpu = 4096}, 1, false, r) == abi::kErrInval);
                ready = false;
                assert(d.receive(&d, 0, {}, 0, false, r) == abi::kErrAgain);
                ready = true;
                assert(!d.receive(&d, 0, {}, 0, false, r));
                assert(r.duration_us == 33333);
            }
            pos = end;
        }
        assert(frames == 35);
        while (s.count) assert(!d.receive(&d, 0, {}, 0, true, r));
        assert(displayed == frames && reordered == (s.previous.avc.state.max_reorder != 0));
        assert(d.receive(&d, 0, {}, 0, true, r) == abi::kErrInval);
        // The original explicit-sequence API can receive the oldest picture
        // immediately, even for a stream with display reordering.
        assert(!d.decode(&d, data.data(), first_bytes, r));
        uint32_t seq = r.sequence;
        assert(d.receive(&d, seq, {}, 0, true, r) == abi::kErrInval);
        assert(!d.receive(&d, seq, {}, 0, false, r) && r.sequence == seq);
        // Closing with outstanding work must not leak state to a new owner.
        assert(!d.decode(&d, data.data(), first_bytes, r));
        d.release(&r);
        assert(s.owner == &d);
        d.release(&d);
        assert(!s.owner && !s.count && !s.previous.avc.state.width && closes == 2 * arg);
        for (auto& slot : active) slot = 0;
        printf("%s: %u pictures passed\n", argv[arg], frames);
    }
}
