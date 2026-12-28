// vrtl: the VirtIO sound card. Each of its streams is one of the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_snd.h"

namespace vrtl {

using namespace hw;

VirtioSound::VirtioSound(Vm& vm) : VirtioDevice(vm, {kVirtioPciVendor, kVirtioPciModern + kVirtioIdSound, kVirtioIdSound, 0x04, 0x01, 1}, 0, kVirtioSoundQueues) {
    usr::ring_init(_ring);
    constexpr size_t kMaxAudioBuf = 256u << 10;
    queue(kVirtioSoundTx).most_bytes = kMaxAudioBuf;
    queue(kVirtioSoundRx).most_bytes = kMaxAudioBuf;
}

VirtioSound::~VirtioSound() {
    __atomic_store_n(&_stopping, true, __ATOMIC_SEQ_CST);
    _work.signal();
    _thread.join();
    for (Stream& s : _streams) {
        s.buffers.clear();
        if (s.out) s.out.close(_ring);
    }
}

// running() is false: the thread takes nothing more.
void VirtioSound::reset() {
    {
        Guard guard(_mutex);
        _dirty_queues = 0;
        for (Stream& s : _streams) {
            s.buffers.clear();
            s.params = {};
            s.written = 0;
            s.started = false;
            if (s.out) s.out.close(_ring);
        }
    }
    _work.signal();
}

bool VirtioSound::take(uint32_t i, Chain& chain) {
    Guard guard(queue(i).mutex);
    return running() && queue(i).pop(_vm, chain);
}

void VirtioSound::give(uint32_t i, const Chain& chain, size_t written) {
    Guard guard(queue(i).mutex);
    queue(i).put(_vm, chain.head(), written);
    _dirty_queues |= 1u << i;
}

void VirtioSound::flush_queues() {
    uint32_t mask = _dirty_queues;
    _dirty_queues = 0;
    while (mask) {
        const uint32_t i = static_cast<uint32_t>(__builtin_ctz(mask));
        mask &= mask - 1u;
        Virtqueue& q = queue(i);
        Guard guard(q.mutex);
        q.publish(_vm);
        if (running()) interrupt(i);
    }
}

void VirtioSound::work() {
    constexpr uint64_t kMinStepNs = 2'000'000, kMaxStepNs = 20'000'000;
    Chain ctrl_chain, tx_chain, rx_chain;
    while (!__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) {
        const uint32_t seen = _work.count();
        uint64_t wait_ns = kNever;
        {
            Guard guard(_mutex);
            uint32_t ctrl_limit = 0;
            {
                Guard qg(queue(kVirtioSoundControl).mutex);
                ctrl_limit = queue(kVirtioSoundControl).size;
            }
            for (uint32_t popped = 0; popped < ctrl_limit && take(kVirtioSoundControl, ctrl_chain); ++popped) {
                size_t written = sizeof(uint32_t);
                const uint32_t code = request(ctrl_chain, ctrl_chain, written);
                (void)ctrl_chain.put(0, code);
                give(kVirtioSoundControl, ctrl_chain, written);
            }
            uint32_t tx_limit = 0, rx_limit = 0;
            {
                Guard qg(queue(kVirtioSoundTx).mutex);
                tx_limit = queue(kVirtioSoundTx).size;
            }
            {
                Guard qg(queue(kVirtioSoundRx).mutex);
                rx_limit = queue(kVirtioSoundRx).size;
            }
            for (uint32_t popped = 0; popped < tx_limit && take(kVirtioSoundTx, tx_chain); ++popped)
                queue_samples(tx_chain, tx_limit, false);
            for (uint32_t popped = 0; popped < rx_limit && take(kVirtioSoundRx, rx_chain); ++popped)
                queue_samples(rx_chain, rx_limit, true);
            for (uint32_t idx = 0; idx < kStreams; ++idx) {
                Stream& s = _streams[idx];
                if (!running() && s.out) s.out.close(_ring);
                if (!s.started) continue;
                if (idx == kInStream) {
                    capture(s);
                    if (!s.buffers.empty() && s.params.rate) {
                        const uint32_t frame_bytes = (s.params.bits / 8u) * s.params.channels;
                        const Buffer& b = s.buffers.front();
                        const size_t avail = b.chain.writable() > sizeof(VirtioSoundPcmStatus)
                                                 ? b.chain.writable() - sizeof(VirtioSoundPcmStatus)
                                                 : 0u;
                        const size_t full = frame_bytes ? (avail / frame_bytes) * frame_bytes : 0u;
                        const size_t rem_frames = (frame_bytes && full > b.copied) ? (full - b.copied) / frame_bytes : 1u;
                        const uint64_t need_ns = (uint64_t{rem_frames} * 1'000'000'000ULL + s.params.rate - 1u) / s.params.rate;
                        const uint64_t now = now_ns();
                        const uint64_t elapsed = (s.written && now > s.written) ? (now - s.written) : 0u;
                        uint64_t step = need_ns > elapsed ? (need_ns - elapsed) : kMinStepNs;
                        if (step < kMinStepNs) step = kMinStepNs;
                        if (step > kMaxStepNs) step = kMaxStepNs;
                        if (step < wait_ns) wait_ns = step;
                    }
                    continue;
                }
                play(s);
                if (!s.buffers.empty()) {
                    const uint64_t bps = uint64_t{s.params.rate} * s.params.channels * (s.params.bits / 8u);
                    const uint64_t queued = s.out.queued();
                    uint64_t step = bps && queued ? (queued * 1'000'000'000ULL) / (bps * 2u) : kMinStepNs;
                    if (step < kMinStepNs) step = kMinStepNs;
                    if (step > kMaxStepNs) step = kMaxStepNs;
                    if (step < wait_ns) wait_ns = step;
                }
            }
            flush_queues();
            for (const uint32_t i : {uint32_t{kVirtioSoundControl}, uint32_t{kVirtioSoundTx}, uint32_t{kVirtioSoundRx}}) {
                Guard queue_guard(queue(i).mutex);
                if (running() && queue(i).ask(_vm, true)) _work.signal();
            }
        }
        if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) break;
        _work.wait(seen, wait_ns);
    }
}

// --- Requests ---

uint32_t VirtioSound::request(const Chain& chain, Chain& answer, size_t& written) {
    uint32_t code = 0;
    if (!chain.get(0, code)) return kVirtioSoundBadMessage;
    if (code == kVirtioSoundPcmInfo) {
        VirtioSoundQuery q{};
        if (!chain.get(0, q) || q.first > kStreams || q.count > kStreams - q.first || q.size < sizeof(VirtioSoundPcmInfo) ||
            answer.writable() < sizeof(code) || q.size > answer.writable() || q.count > (answer.writable() - sizeof(code)) / q.size)
            return kVirtioSoundBadMessage;
        VirtioSoundPcmInfo info{};
        info.formats = 1ull << kVirtioSoundU8 | 1ull << kVirtioSoundS16 | 1ull << kVirtioSoundS24Packed | 1ull << kVirtioSoundS32;
        for (uint32_t i = 0; i < sizeof(kVirtioSoundRates) / sizeof(kVirtioSoundRates[0]); ++i)
            if (kVirtioSoundRates[i] >= abi::kPcmMinRate && kVirtioSoundRates[i] <= abi::kPcmMaxRate) info.rates |= 1ull << i;
        info.min_channels = 1, info.max_channels = 2;
        for (uint32_t i = 0; i < q.count; ++i, written += q.size) {
            info.direction = (q.first + i == kInStream) ? kVirtioSoundInput : kVirtioSoundOutput;
            if (!answer.put(sizeof(code) + size_t{i} * q.size, info)) return kVirtioSoundBadMessage;
        }
        return kVirtioSoundOk;
    }
    if (code < kVirtioSoundPcmSetParams || code > kVirtioSoundPcmStop) return kVirtioSoundUnsupported;
    VirtioSoundPcmRequest r{};
    if (!chain.get(0, r) || r.stream >= kStreams) return kVirtioSoundBadMessage;
    Stream& s = _streams[r.stream];
    const bool is_in = r.stream == kInStream;
    switch (code) {
    case kVirtioSoundPcmSetParams: {
        VirtioSoundPcmParams p{};
        return chain.get(0, p) ? set_params(p, s) : uint32_t{kVirtioSoundBadMessage};
    }
    case kVirtioSoundPcmPrepare:
        if (!s.params.rate) return kVirtioSoundBadMessage;
        if (!is_in && !s.out && s.out.open(_ring, kSoundPath, s.params) < 0) return kVirtioSoundIoError;
        return kVirtioSoundOk;
    case kVirtioSoundPcmStart:
        if (!(is_in ? s.params.rate != 0 : static_cast<bool>(s.out))) return kVirtioSoundBadMessage;
        if (is_in && !s.started) s.written = now_ns();
        s.started = true;
        return kVirtioSoundOk;
    case kVirtioSoundPcmStop:
        s.started = false;
        if (is_in) s.written = 0;
        return kVirtioSoundOk;
    default: return release(s), kVirtioSoundOk;
    }
}

uint32_t VirtioSound::set_params(const VirtioSoundPcmParams& p, Stream& s) {
    constexpr uint32_t kRates = sizeof(kVirtioSoundRates) / sizeof(kVirtioSoundRates[0]);
    const uint32_t bits = p.format == kVirtioSoundU8 ? 8 : p.format == kVirtioSoundS16 ? 16 : p.format == kVirtioSoundS24Packed ? 24 : p.format == kVirtioSoundS32 ? 32 : 0;
    if (!bits || p.rate >= kRates || kVirtioSoundRates[p.rate] < abi::kPcmMinRate || kVirtioSoundRates[p.rate] > abi::kPcmMaxRate || !p.channels || p.channels > 2u || p.features) return kVirtioSoundUnsupported;
    if (s.started) return kVirtioSoundBadMessage;
    release(s);
    s.params = {kVirtioSoundRates[p.rate], p.channels, static_cast<uint16_t>(bits)};
    return kVirtioSoundOk;
}

void VirtioSound::release(Stream& s) {
    const bool rx = (&s == &_streams[kInStream]);
    for (Buffer& b : s.buffers) finish(b, kVirtioSoundOk, 0, rx);
    s.buffers.clear();
    s.out.close(_ring);
    s.written = 0, s.started = false;
}

// --- Samples ---

void VirtioSound::finish(Buffer& b, uint32_t status, uint32_t latency, bool rx) {
    const VirtioSoundPcmStatus st{status, latency};
    const size_t data_bytes = rx && b.chain.writable() >= sizeof(st) ? b.chain.writable() - sizeof(st) : 0u;
    const size_t written = b.chain.put(data_bytes, st) ? data_bytes + sizeof(st) : 0u;
    give(rx ? kVirtioSoundRx : kVirtioSoundTx, b.chain, written);
}

void VirtioSound::queue_samples(Chain& chain, uint32_t limit, bool rx) {
    uint32_t number = 0;
    const bool valid = chain.get(0, number) && number < kStreams &&
                       (rx ? (number == kInStream && _streams[number].params.rate != 0) : (number < kOutStreams && static_cast<bool>(_streams[number].out))) &&
                       _streams[number].buffers.size() < limit;
    if (valid) {
        _streams[number].buffers.push_back(Buffer{std::move(chain)});
    } else {
        const VirtioSoundPcmStatus st{kVirtioSoundBadMessage, 0};
        const size_t off = rx && chain.writable() >= sizeof(st) ? chain.writable() - sizeof(st) : 0u;
        const size_t written = chain.put(off, st) ? off + sizeof(st) : 0u;
        give(rx ? kVirtioSoundRx : kVirtioSoundTx, chain, written);
    }
}

void VirtioSound::capture(Stream& s) {
    const uint32_t sample_bytes = s.params.bits / 8u, frame_bytes = sample_bytes * s.params.channels;
    if (!frame_bytes || !s.params.rate) return;
    const uint64_t now = now_ns();
    if (s.buffers.empty()) {
        s.written = now;
        return;
    }
    if (!s.written || now < s.written) s.written = now;
    uint64_t elapsed = now - s.written;
    constexpr uint64_t kMaxElapsedNs = 250'000'000ULL;
    if (elapsed > kMaxElapsedNs) {
        s.written = now - kMaxElapsedNs;
        elapsed = kMaxElapsedNs;
    }
    uint64_t due = (elapsed * s.params.rate) / 1'000'000'000ULL;
    if (!due) return;
    uint64_t produced = 0;
    while (!s.buffers.empty() && due > 0) {
        Buffer& b = s.buffers.front();
        const size_t avail = b.chain.writable() > sizeof(VirtioSoundPcmStatus)
                                 ? b.chain.writable() - sizeof(VirtioSoundPcmStatus)
                                 : 0u;
        const size_t full = (avail / frame_bytes) * frame_bytes;
        uint8_t tmp[512];
        while (b.copied < full && due > 0) {
            size_t chunk = 0;
            while (b.copied + chunk < full && chunk + frame_bytes <= sizeof(tmp) && due > 0) {
                int16_t sides[2]{};
                _in.frame(s.params.rate, sides);
                for (uint32_t ch = 0; ch < s.params.channels; ++ch) {
                    const int16_t v = s.params.channels == 1 ? static_cast<int16_t>((sides[0] + sides[1]) / 2) : sides[ch];
                    if (s.params.bits == 8) tmp[chunk++] = static_cast<uint8_t>((v >> 8) + 128);
                    else if (s.params.bits == 16) tmp[chunk++] = static_cast<uint8_t>(v), tmp[chunk++] = static_cast<uint8_t>(v >> 8);
                    else if (s.params.bits == 24) tmp[chunk++] = 0, tmp[chunk++] = static_cast<uint8_t>(v), tmp[chunk++] = static_cast<uint8_t>(v >> 8);
                    else tmp[chunk++] = 0, tmp[chunk++] = 0, tmp[chunk++] = static_cast<uint8_t>(v), tmp[chunk++] = static_cast<uint8_t>(v >> 8);
                }
                --due;
                ++produced;
            }
            b.chain.write(b.copied, tmp, chunk);
            b.copied += chunk;
        }
        if (b.copied >= full) {
            finish(b, kVirtioSoundOk, 0, true);
            s.buffers.pop_front();
        }
    }
    if (produced) {
        s.written += (produced * 1'000'000'000ULL) / s.params.rate;
        if (s.written > now) s.written = now;
    }
    if (s.buffers.empty()) s.written = now;
}

void VirtioSound::play(Stream& s) {
    constexpr size_t kHeader = sizeof(uint32_t);
    for (Buffer& b : s.buffers) {
        if (b.done) continue;
        const size_t bytes = b.chain.readable() - kHeader;
        while (b.copied < bytes) {
            const size_t left = bytes - b.copied;
            uint32_t n = left < s.out.bytes() ? static_cast<uint32_t>(left) : s.out.bytes();
            uint8_t* const to = s.out.room(n);
            if (!to || !n) break;
            b.chain.read(kHeader + b.copied, to, n);
            if (!s.out.commit(_ring, n)) break;
            b.copied += n, s.written += n;
        }
        if (b.copied < bytes) break;
        b.end = s.written;
        b.done = true;
    }
    const uint32_t queued = s.out.queued();
    while (!s.buffers.empty() && s.buffers.front().done && s.written >= queued && s.buffers.front().end <= s.written - queued) {
        finish(s.buffers.front(), kVirtioSoundOk, 0);
        s.buffers.pop_front();
    }
}

} // namespace vrtl
