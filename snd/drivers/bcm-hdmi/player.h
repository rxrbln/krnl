// Samples through the HDMI transmitter of the BCM2835 to BCM2711, on the display that the firmware has set up
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/bcm-common/ring_player.h"

namespace snd::bcm {

// By the EDID, whether it takes basic audio (CEA-861 7.5). read(n, block) gets a block of 128 bytes.
template <typename Read>
bool display_has_sound(Read read) {
    uint8_t b[128]{};
    if (!read(0u, b) || b[0] || b[1] != 0xFFu) return false;
    for (uint32_t i = 1, n = b[126]; i <= n && read(i, b); ++i)
        if (b[0] == 2u && b[1] >= 2u && (b[3] & 0x40u)) return true;
    return false;
}

class HdmiPlayer : public RingPlayer<HdmiPlayer> {
public:
    // core, hd: registers of the transmitter and of the block with the FIFO. clock_hz: what the latter runs at
    bool init(const Dma& dma, uintptr_t core, uintptr_t hd, bool bcm2711, uint32_t clock_hz, uint32_t pixel_hz);
    uint32_t set_rate(uint32_t hz); // the one that it takes, at least hz if there is one
    static uint32_t fifo(bool bcm2711) { return bcm2711 ? 0x1Cu : 0x20u; } // offset in hd

private:
    friend class RingPlayer<HdmiPlayer>;
    void stop();
    void start();
    uint32_t lead() const { return 0; }
    void lead_in(uint32_t at, uint32_t, uint32_t (&v)[2]) const { silent(at, v); }
    void convert(uint32_t at, const int32_t (&s)[2], uint32_t (&v)[2]) const;
    void silent(uint32_t at, uint32_t (&v)[2]) const { convert(at, {0, 0}, v); }

    void wr(uint32_t off, uint32_t v) const { usr::mmio_le_w32(_core + off, v); }
    uint32_t rd(uint32_t off) const { return usr::mmio_le_r32(_core + off); }
    bool wait_packet(bool on) const;
    void infoframe() const;

    uintptr_t _core = 0, _hd = 0;
    uint32_t _clock_hz = 0, _pixel_hz = 0;
    bool _bcm2711 = false;
};

} // namespace snd::bcm
