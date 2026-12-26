// EDID blocks for host tests of display drivers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/mode.h"

#include <cstdint>
#include <cstring>
#include <vector>

namespace edid_build {

inline void put_dtd(uint8_t* p, const fb::modes::ModeTiming& m) {
    const uint32_t c = m.clock / 10, hb = m.htotal - m.hdisplay, vb = m.vtotal - m.vdisplay;
    const uint32_t hso = m.hsync_start - m.hdisplay, hsw = m.hsync_end - m.hsync_start;
    const uint32_t vso = m.vsync_start - m.vdisplay, vsw = m.vsync_end - m.vsync_start;
    p[0] = c & 0xff, p[1] = c >> 8;
    p[2] = m.hdisplay & 0xff, p[3] = hb & 0xff, p[4] = ((m.hdisplay >> 8) << 4) | (hb >> 8);
    p[5] = m.vdisplay & 0xff, p[6] = vb & 0xff, p[7] = ((m.vdisplay >> 8) << 4) | (vb >> 8);
    p[8] = hso & 0xff, p[9] = hsw & 0xff, p[10] = ((vso & 0xf) << 4) | (vsw & 0xf);
    p[11] = ((hso >> 8) << 6) | ((hsw >> 8) << 4) | ((vso >> 4) << 2) | (vsw >> 4);
    p[17] = 0x18 | (m.flags & fb::modes::kModePHSync ? 2 : 0) | (m.flags & fb::modes::kModePVSync ? 4 : 0);
}

inline void checksum(uint8_t* b) {
    uint8_t s = 0;
    for (int i = 0; i < 127; ++i) s = static_cast<uint8_t>(s + b[i]);
    b[127] = static_cast<uint8_t>(0x100 - s);
}

// EDID 1.3 with one preferred timing; with hdmi a CEA extension with the HDMI VSDB, a second timing and an audio data block
// of these descriptors, three bytes each
inline std::vector<uint8_t> make_edid(const fb::modes::ModeTiming& preferred, const fb::modes::ModeTiming& second, bool hdmi, const std::vector<uint8_t>& audio = {}) {
    std::vector<uint8_t> e(hdmi ? 256 : 128, 0);
    const uint8_t hdr[8] = {0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0};
    std::memcpy(e.data(), hdr, 8);
    e[18] = 1, e[19] = 3, e[20] = 0x80, e[24] = 0x0a;
    put_dtd(&e[54], preferred);
    for (int d = 1; d < 4; ++d) e[54 + d * 18 + 3] = 0x10;
    e[126] = hdmi ? 1 : 0;
    checksum(e.data());
    if (hdmi) {
        uint8_t* c = &e[128];
        c[0] = 2, c[1] = 3;
        const uint8_t blocks[] = {0x42, 0x90, 0x04, 0x65, 0x03, 0x0c, 0x00, 0x10, 0x00};
        std::memcpy(c + 4, blocks, sizeof(blocks));
        c[2] = static_cast<uint8_t>(4 + sizeof(blocks));
        if (!audio.empty()) {
            c[3] = 0x40; // basic audio
            c[c[2]++] = static_cast<uint8_t>(1 << 5 | audio.size());
            for (const uint8_t b : audio) c[c[2]++] = b;
        }
        put_dtd(c + c[2], second);
        checksum(c);
    }
    return e;
}

} // namespace edid_build
