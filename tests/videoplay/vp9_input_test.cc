// VP9 packet framing, parser and decode queue on the host. No VCS emulation.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "abi/endian.h"
#include "abi/vp9.h"
#include "video/decode.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
}

using namespace gpu::video;
static uint32_t pending[Session::capacity];
static bool busy, ten_bit;

static int32_t submit(void*, unsigned index, const AccessUnit& pic, const AccessUnit& prev,
                      const uint8_t* data, uint32_t seq) {
    assert(pic.codec == Codec::Vp9 && !pending[index] && seq);
    const auto& h = pic.vp9;
    assert(h.slot < 9 && h.width == 512 && h.height == 238 && h.native() == (ten_bit ? Format::P010 : Format::NV12));
    if (h.show_existing) {
        assert(h.slot == prev.vp9.slots[data[0] & 7] && h.show_frame);
    } else {
        assert(unsigned(h.uncompressed_size) + h.header_size < pic.size && h.header_size);
        if (!h.key_frame) {
            assert(h.mv_slot != prev.vp9.mv_slot);
            for (auto slot : prev.vp9.slots) assert(h.slot != slot);
            for (auto ref : h.refs) assert(ref < 9 && ref != h.slot);
        }
        for (unsigned i = 0; i < 8; ++i)
            assert(h.slots[i] == ((h.refresh_flags & (1u << i)) ? h.slot : prev.vp9.slots[i]));
    }
    if (busy) return abi::kErrAgain;
    if (h.show_frame) pending[index] = seq;
    return 0;
}

static void check(const char* path, bool tiled, bool altref) {
    FILE* f = fopen(path, "rb");
    assert(f);
    uint8_t header[32];
    assert(fread(header, 1, 32, f) == 32);
    Decoder d{};
    d.submit = submit;
    d.complete = [](void*, unsigned index, uint32_t seq, Output, const FrameInfo&) {
        assert(pending[index] == seq);
        pending[index] = 0;
        return 0;
    };
    d.close = [](void*, unsigned) {};
    auto& stream = d.streams[0];
    Result result{};
    const uint8_t repeat = ten_bit ? 0x98 : 0x88;
    auto decode = [&](const uint8_t* p, unsigned n) { return d.decode(&d, p, n, result, Codec::Vp9, ten_bit); };
    assert(decode(&repeat, 1) == abi::kErrNotImpl);
    d.vp9_slots = Session::capacity;
    assert(decode(&repeat, 1) == abi::kErrInval);
    unsigned shown = 0, hidden = 0, received = 0;
    auto receive = [&] {
        assert(!d.receive(&d, 0, {}, 0, false, result));
        ++received;
    };
    while (fread(header, 1, 12, f) == 12) {
        std::vector<uint8_t> packet(abi::rd_le32(header));
        assert(fread(packet.data(), 1, packet.size(), f) == packet.size());
        abi::Vp9Packet split;
        assert(split.split(packet.data(), packet.size()));
        do {
            auto* p = split.data();
            unsigned n = split.size();
            if (stream.count == 2) {
                assert(decode(p, n) == abi::kErrAgain);
                receive();
            }
            unsigned seq = stream.sequence;
            if (ten_bit && !seq) {
                // AV1 support cannot authorize VP9. Require both the backend
                // capability and an explicit opt-in on each submission.
                d.av1_10 = true;
                assert(decode(p, n) == abi::kErrNotImpl);
                d.vp9_10 = true;
                assert(d.decode(&d, p, n, result, Codec::Vp9) == abi::kErrNotImpl);
                assert(!stream.owner && !stream.sequence);
            }
            busy = true;
            assert(decode(p, n) == abi::kErrAgain && stream.sequence == seq);
            busy = false;
            assert(!decode(p, n) && result.depth == 2);
            const auto& h = d.candidate.vp9;
            if (h.show_frame) {
                assert(result.sequence == seq + 1);
                ++shown;
            } else {
                assert(!result.sequence);
                ++hidden;
            }
            assert(stream.count == shown - received);
            if (h.key_frame) {
                assert(h.refresh_flags == 255 && h.error_resilient == tiled);
                assert(h.tile_cols_log2 == tiled && h.tile_rows_log2 == tiled);
                Vp9 bad{};
                for (unsigned len = 0; len <= h.uncompressed_size + h.header_size; ++len)
                    assert(!parse_vp9({}, p, len, bad));
                auto corrupt = packet;
                if (ten_bit) {
                    corrupt[4] |= 0x80; // twelve_bit
                    assert(!parse_vp9({}, corrupt.data(), n, bad));
                    corrupt = packet;
                }
                corrupt[0] |= 0x20; // profile 1 or 3
                assert(!parse_vp9({}, corrupt.data(), n, bad));
                corrupt = packet;
                corrupt[1] ^= 1;
                assert(!parse_vp9({}, corrupt.data(), n, bad));
                if (tiled) {
                    corrupt = packet;
                    corrupt[h.uncompressed_size + h.header_size] = 255;
                    assert(!parse_vp9({}, corrupt.data(), n, bad));
                }
            }
        } while (split.next());
    }
    fclose(f);
    assert(shown == 40 && (!altref || hidden > 0));
    while (stream.count) receive();
    assert(received == shown);
    auto last = stream.previous.vp9;
    const uint8_t wrong_depth = repeat ^ 0x10;
    assert(decode(&wrong_depth, 1) == abi::kErrInval);
    assert(!decode(&repeat, 1));
    assert(!stream.previous.vp9.show_existing && stream.previous.vp9.slot == last.slot);
    receive();
    d.release(&d);
    assert(decode(&repeat, 1) == abi::kErrInval);
    printf("VP9 queue passed: %u shown, %u hidden and one repeated reference\n", shown, hidden);
}

int main(int argc, char** argv) {
    assert(argc == 5);
    abi::Vp9Packet split;
    uint8_t packet[] = {0x88, 0x89, 0xc1, 1, 1, 0xc1};
    assert(split.split(packet, sizeof(packet)) && split.size() == 1 && split.data() == packet);
    assert(split.next() && split.data() == packet + 1 && !split.next() && !split.data());
    packet[3] = 0;
    assert(!split.split(packet, sizeof(packet)));
    packet[3] = 2;
    assert(!split.split(packet, sizeof(packet)));
    check(argv[1], false, false);
    check(argv[2], true, false);
    check(argv[3], false, true);
    ten_bit = true;
    check(argv[4], false, false);
}
