// vrtl: the VirtIO sound card. Each of its streams is one of the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_snd.h"

namespace vrtl {

using namespace hw;

VirtioSound::VirtioSound(Vm& vm) : VirtioDevice(vm, {kVirtioPciVendor, kVirtioPciModern + kVirtioIdSound, kVirtioIdSound, 0x04, 0x01, 1}, 0, kVirtioSoundQueues) {
    usr::ring_init(_ring);
}

// running() is false: the thread takes nothing more.
void VirtioSound::reset() {
    {
        Guard guard(_mutex);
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
    queue(i).push(_vm, chain, written);
    interrupt(i);
}

void VirtioSound::work() {
    constexpr uint64_t kMinStepNs = 2'000'000, kMaxStepNs = 20'000'000;
    for (;;) {
        const uint32_t seen = _work.count();
        uint64_t wait_ns = kNever;
        {
            Guard guard(_mutex);
            uint32_t ctrl_limit = 0;
            {
                Guard qg(queue(kVirtioSoundControl).mutex);
                ctrl_limit = queue(kVirtioSoundControl).size;
            }
            Chain ctrl_chain;
            for (uint32_t popped = 0; popped < ctrl_limit && take(kVirtioSoundControl, ctrl_chain); ++popped) {
                size_t written = sizeof(uint32_t);
                const uint32_t code = request(ctrl_chain, ctrl_chain, written);
                (void)ctrl_chain.put(0, code);
                give(kVirtioSoundControl, ctrl_chain, written);
            }
            uint32_t tx_limit = 0;
            {
                Guard qg(queue(kVirtioSoundTx).mutex);
                tx_limit = queue(kVirtioSoundTx).size;
            }
            Chain tx_chain;
            for (uint32_t popped = 0; popped < tx_limit && take(kVirtioSoundTx, tx_chain); ++popped)
                queue_samples(tx_chain, tx_limit);
            for (Stream& s : _streams) {
                if (!running() && s.out) s.out.close(_ring);
                if (!s.started) continue;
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
            for (const uint32_t i : {uint32_t{kVirtioSoundControl}, uint32_t{kVirtioSoundTx}}) {
                Guard queue_guard(queue(i).mutex);
                if (running() && queue(i).ask(_vm, true)) _work.signal();
            }
        }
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
        info.direction = kVirtioSoundOutput, info.min_channels = 1, info.max_channels = 2;
        for (uint32_t i = 0; i < q.count; ++i, written += q.size)
            if (!answer.put(sizeof(code) + size_t{i} * q.size, info)) return kVirtioSoundBadMessage;
        return kVirtioSoundOk;
    }
    if (code < kVirtioSoundPcmSetParams || code > kVirtioSoundPcmStop) return kVirtioSoundUnsupported;
    VirtioSoundPcmRequest r{};
    if (!chain.get(0, r) || r.stream >= kStreams) return kVirtioSoundBadMessage;
    Stream& s = _streams[r.stream];
    switch (code) {
    case kVirtioSoundPcmSetParams: {
        VirtioSoundPcmParams p{};
        return chain.get(0, p) ? set_params(p, s) : uint32_t{kVirtioSoundBadMessage};
    }
    case kVirtioSoundPcmPrepare:
        if (!s.params.rate) return kVirtioSoundBadMessage;
        if (!s.out && s.out.open(_ring, kSoundPath, s.params) < 0) return kVirtioSoundIoError;
        return kVirtioSoundOk;
    case kVirtioSoundPcmStart: return s.out ? s.started = true, kVirtioSoundOk : kVirtioSoundBadMessage;
    case kVirtioSoundPcmStop: return s.started = false, kVirtioSoundOk;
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
    for (Buffer& b : s.buffers) finish(b, kVirtioSoundOk, 0);
    s.buffers.clear();
    s.out.close(_ring);
    s.written = 0, s.started = false;
}

// --- Samples ---

void VirtioSound::finish(Buffer& b, uint32_t status, uint32_t latency) {
    const VirtioSoundPcmStatus st{status, latency};
    (void)b.chain.put(0, st);
    give(kVirtioSoundTx, b.chain, sizeof(st));
}

void VirtioSound::queue_samples(Chain& chain, uint32_t limit) {
    uint32_t number = 0;
    if (chain.get(0, number) && number < kStreams && _streams[number].out && _streams[number].buffers.size() < limit) {
        _streams[number].buffers.push_back(Buffer{std::move(chain)});
    } else {
        const VirtioSoundPcmStatus st{kVirtioSoundBadMessage, 0};
        (void)chain.put(0, st);
        give(kVirtioSoundTx, chain, sizeof(st));
    }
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
            if (!n) break;
            b.chain.read(kHeader + b.copied, to, n);
            if (!s.out.commit(_ring, n)) break;
            b.copied += n, s.written += n;
        }
        if (b.copied < bytes) break;
        b.end = s.written;
        b.done = true;
    }
    const uint32_t queued = s.out.queued();
    while (!s.buffers.empty() && s.buffers.front().done && s.buffers.front().end + queued <= s.written) {
        finish(s.buffers.front(), kVirtioSoundOk, 0);
        s.buffers.pop_front();
    }
}

} // namespace vrtl
