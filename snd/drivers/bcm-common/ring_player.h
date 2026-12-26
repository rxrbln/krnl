// Samples from a ring in memory that a DMA channel of the BCM2835 to BCM2711 plays without end
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Registers: BCM2835 ARM Peripherals 4.2, BCM2711 ARM Peripherals 4.2

#pragma once

#include <stdint.h>

#include "abi/endian.h"
#include "common/hwio.h"

namespace snd::bcm {

struct Dma {
    uintptr_t channel = 0;       // its registers
    uint32_t  target_bus = 0;    // FIFO of the output, as the DMA sees it
    uint32_t  request = 0;       // its line to the DMA
    uint8_t*  ring = nullptr;    // kBytes, uncached; behind them kControlBytes
    uint32_t  ring_bus = 0;
};

// Output is the class that inherits and has, with the place of the frame in the ring as `at`:
//   void stop(), void start()                      the block behind the DMA, start() with the ring filled
//   uint32_t lead() and lead_in(at, n, v)          frames before the first samples, v: the words of frame `at` of n
//   void convert(at, const int32_t (&s)[2], v)     16-bit samples into words
//   void silent(at, v)
template <typename Output>
class RingPlayer {
public:
    // Blocks are a multiple of the 192 frames of IEC 958 and below the 64 KiB of a lite channel; 320 ms at 48 kHz.
    static constexpr uint32_t kFrame = 8; // two words
    static constexpr uint32_t kBlock = 10 * 192 * kFrame, kBlocks = 8, kBytes = kBlock * kBlocks, kControlBytes = kBlocks * 32u;

    uint32_t rate() const { return _rate; }
    uint32_t underruns() const { return _underruns; }

    // 16-bit stereo; how many fit
    uint32_t write(const uint8_t* pcm, uint32_t frames, uint8_t volume) {
        if (!_running) run(true);
        advance();
        if (_dry) {
            _underruns += _quiet < kSoon;
            _ready = kMargin; // of silence
        }
        const uint32_t room = _ready + 2u * kMargin < kBytes ? (kBytes - _ready - 2u * kMargin) / kFrame : 0u, n = frames < room ? frames : room;
        for (uint32_t i = 0; i < n; ++i) {
            int32_t s[2];
            for (uint32_t ch = 0; ch < 2u; ++ch) s[ch] = static_cast<int16_t>(abi::rd_le16(pcm + i * 4u + ch * 2u)) * int32_t{volume} / 100;
            put((_heard + _ready) % kBytes, [&](uint32_t at, uint32_t (&v)[2]) { out().convert(at, s, v); });
            _ready += kFrame;
        }
        usr::dma_wmb();
        if (n) _dry = false;
        return n;
    }

    // Makes silence of what was heard; true while it wants to be called again
    bool poll() {
        if (!_running) return false;
        if (usr::mmio_le_r32(_dma.channel + kDmaControl) & kDmaError) {
            ++_underruns;
            run(false);
        }
        advance();
        return !_dry || _quiet < kSoon;
    }

protected:
    void restart() {
        if (_running) run(false);
    }

    Dma _dma{};
    uint32_t _rate = 0;

private:
    static constexpr uint32_t kDmaControl = 0x00, kDmaBlock = 0x04, kDmaSource = 0x0C;
    static constexpr uint32_t kActive = 1u << 0, kDmaError = 1u << 8, kPriority = 8u << 16, kPanic = 15u << 20, kWaitWrites = 1u << 28, kReset = 1u << 31;
    static constexpr uint32_t kWaitResponse = 1u << 3, kDestRequest = 1u << 6, kSourceStep = 1u << 8, kNoWideBursts = 1u << 26;
    static constexpr uint32_t kMargin = 256;       // bytes the DMA may have read ahead of its position
    static constexpr uint32_t kSoon = kBytes / 4u; // samples within this time come too late

    Output& out() { return static_cast<Output&>(*this); }

    template <typename Words>
    void put(uint32_t at, Words words) {
        uint32_t v[2];
        words(at / kFrame, v);
        abi::wr_le32(_dma.ring + at, v[0]);
        abi::wr_le32(_dma.ring + at + 4u, v[1]);
    }

    void silence(uint32_t from, uint32_t bytes) {
        for (uint32_t i = 0; i < bytes; i += kFrame) put((from + i) % kBytes, [&](uint32_t at, uint32_t (&v)[2]) { out().silent(at, v); });
    }

    uint32_t position() const {
        const uint32_t at = usr::mmio_le_r32(_dma.channel + kDmaSource) - _dma.ring_bus;
        return at < kBytes ? at & ~(kFrame - 1u) : _heard;
    }

    void run(bool lead) {
        usr::mmio_le_w32(_dma.channel + kDmaControl, kReset);
        for (uint32_t i = 0; i < 1000u && (usr::mmio_le_r32(_dma.channel + kDmaControl) & (kReset | kActive)); ++i) {}
        out().stop();
        _heard = 0;
        silence(0, kBytes);
        const uint32_t n = lead ? out().lead() : 0u;
        for (uint32_t i = 0; i < n; ++i) put(i * kFrame, [&](uint32_t at, uint32_t (&v)[2]) { out().lead_in(at, n, v); });
        _ready = n * kFrame, _dry = !n, _quiet = kSoon;

        uint8_t* const control = _dma.ring + kBytes;
        for (uint32_t i = 0; i < kBlocks; ++i) {
            const uint32_t words[8] = {kNoWideBursts | _dma.request << 16 | kSourceStep | kDestRequest | kWaitResponse,
                                       _dma.ring_bus + i * kBlock, _dma.target_bus, kBlock, 0u, _dma.ring_bus + kBytes + (i + 1u) % kBlocks * 32u, 0u, 0u};
            for (uint32_t w = 0; w < 8u; ++w) abi::wr_le32(control + i * 32u + w * 4u, words[w]);
        }
        usr::dma_wmb();
        out().start();
        usr::mmio_le_w32(_dma.channel + kDmaBlock, _dma.ring_bus + kBytes);
        usr::mmio_le_w32(_dma.channel + kDmaControl, kWaitWrites | kPanic | kPriority | kActive);
        _running = true;
    }

    void advance() {
        const uint32_t at = position(), done = (at + kBytes - _heard) % kBytes;
        silence(_heard, done);
        _heard = at;
        if (done < _ready) return void(_ready -= done);
        _quiet = _dry ? _quiet + done : done - _ready;
        if (_quiet > kSoon) _quiet = kSoon;
        _dry = true, _ready = 0;
    }

    uint32_t _heard = 0;        // offset up to which the ring is silent again
    uint32_t _ready = 0;        // bytes behind it that have samples
    uint32_t _quiet = 0;        // bytes of silence since the last of them, up to kSoon
    uint32_t _underruns = 0;
    bool _running = false, _dry = true;
};

} // namespace snd::bcm
