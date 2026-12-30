// An open /dev/snd/pcmC*D0p: a ring of samples that its program or its writes fill
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/shm_map.h"
#include "common/pcm_position.h"
#include "snd-srv/dsp.h"
#include "snd-srv/ring_mem.h"
#include "snd-srv/source.h"

namespace snd {

class Stream final : public Source {
public:
    enum State : uint8_t { kIdle, kFilling, kRunning };

    void init(uint32_t id, uint32_t client) { _id = id, _client = client; }

    uint32_t id() const { return _id; }
    uint32_t client() const { return _client; }
    const PcmFormat& format() const { return _format; }
    const RingMem& mem() const { return _mem; }
    const RingSize& size() const { return _size; }
    StreamDsp& dsp() { return _dsp; }
    const StreamDsp& dsp() const { return _dsp; }
    void set_resampler_quality(ResamplerQuality q) { _quality = q; _resampler.set_quality(q); }
    ResamplerQuality resampler_quality() const { return _quality; }
    State state = kIdle;
    bool closing = false;
    uint64_t since_us = 0; // of kFilling

    // Requests; they return the status, or kLater: tick() answers.
    static constexpr int32_t kLater = INT32_MIN;
    int32_t set_params(const abi::PcmParams& p);
    int32_t info(abi::IoRing& ring, const SndDev& drv, abi::PcmInfo& out);
    int32_t write(abi::IoRing& ring, const SndDev& drv, usr::ShmVaMap& shm, const abi::IpcMsg& msg);
    void finish_writes(abi::IoRing& ring, usr::ShmVaMap& shm);  // as there is room
    void fail_writes(abi::IoRing& ring, int32_t status);
    bool waits() const { return !_writes.empty(); }
    bool shared() const { return _shared; }

    int32_t queued() const { return _size.distance(_played, written()); } // negative: the hardware has gone on into silence
    uint32_t at() const { return _played; }
    void consume(uint32_t n); // it has been read; silence takes its place
    void drop() { _played = written(); }
    void publish(abi::IoRing& ring);
    void run(bool on);
    bool enough() const { return queued() >= static_cast<int32_t>(_shared ? 1u : _format.bytes(kFillMs)); }
    uint64_t take_frames(); // written since the last call

    bool begin(uint32_t rate, uint32_t channels) override { return _dry = 0, _rate = rate, _channels = channels, _resampler.set(_format, rate, channels, _quality); }
    bool mix(int32_t* sum, size_t frames, uint32_t gain) override;

    void release(abi::IoRing& ring) { _mem.release(ring); }
    static constexpr uint32_t kFillMs = 60; // written data waits so long for more before it is played

private:
    struct Write {
        uint32_t request, shm_id, offset, bytes, done;
    };
    bool create(abi::IoRing& ring, const SndDev& drv);
    uint32_t written() const;
    uint32_t copy_in(const uint8_t* p, uint32_t n);

    uint32_t _id = 0, _client = 0;
    PcmFormat _format{};
    RingMem _mem{};
    RingSize _size{};
    uint32_t _played = 0, _published = 0, _counted = 0;
    bool _shared = false;
    StreamDsp _dsp{};
    ResamplerQuality _quality = ResamplerQuality::kSinc;
    DspResampler _resampler{};
    usr::Vec<Write> _writes{};
    uint32_t _rate = 0, _channels = 0, _dry = 0; // of the mix, and its frames without samples
};

} // namespace snd
