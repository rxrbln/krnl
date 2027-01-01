// vrtl: the VirtIO sound card. Each of its streams is one of the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "sound_in.h"
#include "sound_out.h"
#include "virtio.h"

#include <deque>

namespace vrtl {

// Playback (streams 0..3) and capture (stream 4). A single thread takes requests and samples.
class VirtioSound : public VirtioDevice {
public:
    explicit VirtioSound(Vm& vm);
    ~VirtioSound() override;

private:
    static constexpr uint32_t kOutStreams = 4, kInStream = 4, kStreams = 5;

    // Samples of the guest, given back once the host has played them
    struct Buffer {
        Chain chain;
        size_t copied = 0;   // of its samples
        uint64_t end = 0;    // position of the stream behind them, once all are copied
        bool done = false;
    };
    struct Stream {
        abi::PcmParams params{};
        usr::PcmStream out{};
        std::deque<Buffer> buffers{};
        uint64_t written = 0;
        bool started = false;
    };

    void start() override { (void)_thread.start<VirtioSound, &VirtioSound::work>(*this); }
    void notify(uint32_t /*queue*/) override { _work.signal(); }
    uint32_t* doorbell_word() override { return _work.word(); }
    void reset() override;
    const uint8_t* config(size_t& size) const override { return size = sizeof(_config), reinterpret_cast<const uint8_t*>(&_config); }

    void work();
    bool take(uint32_t queue, Chain& chain);
    void give(uint32_t queue, const Chain& chain, size_t written);
    void flush_queues();
    uint32_t request(const Chain& chain, Chain& answer, size_t& written);
    uint32_t set_params(const hw::VirtioSoundPcmParams& p, Stream& s);
    void queue_samples(Chain& chain, uint32_t limit, bool rx);
    void play(Stream& s);
    void capture(Stream& s);
    void finish(Buffer& b, uint32_t status, uint32_t latency, bool rx = false);
    void release(Stream& s);

    hw::VirtioSoundConfig _config{0, kStreams, 0};
    abi::IoRing _ring; // of the thread
    Thread _thread;
    Event _work;
    Mutex _mutex; // while the thread works
    SoundIn _in;
    Stream _streams[kStreams];
    uint32_t _dirty_queues = 0;
    bool _stopping = false;
};

} // namespace vrtl
