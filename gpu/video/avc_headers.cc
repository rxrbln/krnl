// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "avc_headers.h"

namespace gpu::video {
unsigned avc_headers(uint8_t* dst, unsigned capacity, unsigned width, unsigned height, bool cabac) {
    if (!dst || !abi::avc_input_bytes(width, height)) return 0;
    unsigned n = 0, zeros = 0, pending = 0, word = 0;
    auto byte = [&](unsigned b) {
        if (n < capacity) dst[n] = uint8_t(b);
        ++n;
    };
    auto unit = [&](unsigned type) {
        byte(0); byte(0); byte(0); byte(1); byte(0x60 | type);
        zeros = 0;
    };
    auto bit = [&](unsigned b) {
        word = (word << 1) | (b & 1);
        if (++pending != 8) return;
        if (zeros == 2 && word <= 3) { byte(3); zeros = 0; }
        byte(word);
        zeros = word ? 0 : zeros + 1;
        pending = word = 0;
    };
    auto ue = [&](unsigned v) {
        const unsigned len = 31 - __builtin_clz(++v);
        for (unsigned i = 0; i < len; ++i) bit(0);
        for (int i = int(len); i >= 0; --i) bit(v >> i);
    };
    auto end = [&] { bit(1); while (pending) bit(0); };

    unit(7);
    byte(cabac ? 77 : 66); byte(cabac ? 0x40 : 0xc0); byte(42);
    ue(0); ue(0); ue(0); ue(0); // SPS id, frame_num, POC type, POC LSB
    ue(1); bit(0); // max_num_ref_frames, gaps
    ue(width / 16 - 1); ue((height + 15) / 16 - 1);
    bit(1); bit(1); // frame_mbs_only, direct_8x8_inference
    bit(bool(height % 16));
    if (height % 16) { ue(0); ue(0); ue(0); ue((16 - height % 16) / 2); }
    bit(0); // no VUI
    end();
    unit(8);
    ue(0); ue(0); bit(cabac); bit(0);
    ue(0); ue(0); ue(0); // one slice group, default list sizes
    bit(0); bit(0); bit(0); // no weighted prediction
    ue(0); ue(0); ue(0); // signed zero QP, QS and chroma deltas
    bit(1); bit(0); bit(0); // deblock control, unconstrained intra, no redundant pictures
    end();
    return n <= capacity ? n : 0;
}
} // namespace gpu::video
