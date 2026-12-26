// Samples through the HDMI transmitter of the BCM2835 to BCM2711, on the display that the firmware has set up
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Linux drivers/gpu/drm/vc4: vc4_hdmi_regs.h:184-242 and 247-271 (places), vc4_regs.h:748-1005 (fields),
// vc4_hdmi.c:651-728, 1890-2030 and 2105-2210 (order)

#include "drivers/bcm-hdmi/player.h"

namespace snd::bcm {
namespace {

struct Layout {
    uint32_t map, config, packet, ram_config, ram_status, crp, cts0, cts1, scheduler, ram, phy, phy_random;
    uint32_t control, threshold, format, rate; // in the other block
    uint32_t thresholds, channels;
};
constexpr Layout kBcm2835{0x090, 0x094, 0x09C, 0x0A0, 0x0A4, 0x0A8, 0x0AC, 0x0B0, 0x0C0, 0x400, 0x2C4, 1u << 25,
                          0x14, 0x18, 0x1C, 0x2C, 0x08080608u, 1u << 3};
// From 0xF00000: the transmitter at 0x700, the packets at 0x1B00, the PHY at 0xF00
constexpr Layout kBcm2711{0x79C, 0x7A0, 0x7B8, 0x7BC, 0x7C4, 0x7C8, 0x7CC, 0x7D0, 0x7E0, 0x1B00, 0xF04, 1u << 4,
                          0x10, 0x14, 0x18, 0x20, 0x10101C1Cu, 1u << 4};
const Layout& layout(bool bcm2711) { return bcm2711 ? kBcm2711 : kBcm2835; }

constexpr uint32_t kFifoReset = 1u << 0, kErrorFull = 1u << 1, kErrorEmpty = 1u << 2, kEnable = 1u << 3, kTwoChannels = 2u << 4;
constexpr uint32_t kFlush = 1u << 9, kWholeSamples = 1u << 12, kAlign = 1u << 13, kLate = 1u << 15;
constexpr uint32_t kPcm = 2u << 16;
constexpr uint32_t kReverse = 1u << 27 | 1u << 26, kStereo = 3u;
constexpr uint32_t kZeroFlat = 1u << 29, kZeroInactive = 1u << 24, kBlockStart = 8u;
constexpr uint32_t kOwnCts = 1u << 24, kModeHdmi = 1u << 0;
constexpr uint32_t kPacketsOn = 1u << 16, kAudioPacket = 4u, kPacketStride = 0x24u;

struct Rate {
    uint32_t hz, format, n, status; // n: HDMI 1.4 7.2.3; status: IEC 60958-3 bits 24-27
};
constexpr Rate kRates[] = {{32000, 7, 4096, 3}, {44100, 8, 6272, 0}, {48000, 9, 6144, 2}};
const Rate& rate_of(uint32_t hz) {
    for (const Rate& r : kRates)
        if (hz <= r.hz) return r;
    return kRates[2];
}

// The fraction n/m closest to clock/rate, m up to 256
uint32_t divider(uint32_t clock, uint32_t rate) {
    uint64_t best = ~uint64_t{0};
    uint32_t n = 0, m = 1;
    for (uint32_t t = 1; t <= 256u; ++t) {
        const uint64_t product = uint64_t{clock} * t, v = (product + rate / 2u) / rate, back = v * rate;
        const uint64_t error = (back > product ? back - product : product - back) * 256u / t;
        if (error < best) best = error, n = static_cast<uint32_t>(v), m = t;
    }
    return n << 8 | (m - 1u);
}

constexpr bool odd(uint32_t v) {
    v ^= v >> 16, v ^= v >> 8, v ^= v >> 4;
    return (0x6996u >> (v & 15u) & 1u) != 0;
}

} // namespace

bool HdmiPlayer::init(const Dma& dma, uintptr_t core, uintptr_t hd, bool bcm2711, uint32_t clock_hz, uint32_t pixel_hz) {
    _dma = dma, _core = core, _hd = hd, _bcm2711 = bcm2711, _clock_hz = clock_hz, _pixel_hz = pixel_hz;
    if (!clock_hz || !pixel_hz || !(rd(layout(bcm2711).scheduler) & kModeHdmi)) return false; // DVI has no sound
    (void)set_rate(48000u);
    return true;
}

uint32_t HdmiPlayer::set_rate(uint32_t hz) {
    const uint32_t want = rate_of(hz).hz;
    if (want != _rate) {
        _rate = want;
        restart();
    }
    return _rate;
}

bool HdmiPlayer::wait_packet(bool on) const {
    for (uint32_t i = 0; i < 1'000'000u; ++i) // up to a frame
        if (((rd(layout(_bcm2711).ram_status) >> kAudioPacket & 1u) != 0u) == on) return true;
    return false;
}

void HdmiPlayer::infoframe() const {
    const Layout& l = layout(_bcm2711);
    // Audio InfoFrame, HDMI 1.4 8.2.2: version 1, 10 bytes, two channels, the rest as in the stream
    uint8_t b[kPacketStride / 8u * 7u + 7u] = {0x84, 0x01, 0x0A, 0x00, 0x01};
    b[3] = static_cast<uint8_t>(0u - b[0] - b[1] - b[2] - b[4]);
    wr(l.ram_config, (rd(l.ram_config) | kPacketsOn) & ~(1u << kAudioPacket));
    (void)wait_packet(false);
    for (uint32_t w = 0; w < kPacketStride / 4u; ++w) {
        const uint8_t* const p = b + w / 2u * 7u + (w & 1u) * 3u; // three bytes, then four
        wr(l.ram + kAudioPacket * kPacketStride + w * 4u, uint32_t{p[0]} | uint32_t{p[1]} << 8 | uint32_t{p[2]} << 16 | (w & 1u ? uint32_t{p[3]} << 24 : 0u));
    }
    wr(l.ram_config, rd(l.ram_config) | 1u << kAudioPacket);
}

void HdmiPlayer::stop() {
    const uintptr_t control = _hd + layout(_bcm2711).control;
    constexpr uint32_t kSteps[] = {kLate | kErrorEmpty | kErrorFull, kFifoReset, kErrorFull, kFlush};
    for (const uint32_t v : kSteps) usr::mmio_le_w32(control, v);
}

void HdmiPlayer::start() {
    const Layout& l = layout(_bcm2711);
    const Rate& r = rate_of(_rate);
    usr::mmio_le_w32(_hd + l.control, kFifoReset | kFlush | kLate | kErrorEmpty | kErrorFull);
    wr(l.phy, rd(l.phy) & ~l.phy_random);
    usr::mmio_le_w32(_hd + l.rate, divider(_clock_hz, _rate));
    usr::mmio_le_w32(_hd + l.control, kTwoChannels | kWholeSamples | kAlign | kEnable);
    usr::mmio_le_w32(_hd + l.format, r.format << 8 | kPcm);
    usr::mmio_le_w32(_hd + l.threshold, l.thresholds);
    wr(l.config, kReverse | kStereo);
    wr(l.map, l.channels);
    wr(l.packet, kZeroFlat | kZeroInactive | kBlockStart << 10 | kStereo);
    const auto cts = static_cast<uint32_t>((uint64_t{_pixel_hz} * r.n + 64u * _rate) / (uint64_t{128} * _rate));
    wr(l.crp, kOwnCts | r.n);
    wr(l.cts0, cts);
    wr(l.cts1, cts);
    infoframe();
}

// Subframes of IEC 60958: start in bits 0-3, the sample up to bit 27, channel status in bit 30, even parity in bit 31
void HdmiPlayer::convert(uint32_t at, const int32_t (&s)[2], uint32_t (&v)[2]) const {
    const uint32_t frame = at % 192u;
    const uint64_t status = uint64_t{1} << 2 | uint64_t{rate_of(_rate).status} << 24 | uint64_t{2} << 32; // may be copied, 16 bit
    const uint32_t bit = frame < 40u ? static_cast<uint32_t>(status >> frame & 1u) : 0u;
    for (uint32_t ch = 0; ch < 2u; ++ch) {
        const uint32_t x = (static_cast<uint32_t>(s[ch]) & 0xFFFFu) << 12 | bit << 30;
        v[ch] = x | uint32_t{odd(x)} << 31 | (ch ? 4u : frame ? 2u : kBlockStart);
    }
}

} // namespace snd::bcm
