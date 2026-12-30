// An open /dev/snd/pcmC*D0p: a ring of samples that its program or its writes fill
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd-srv/stream.h"

#include "snd-srv/output.h"

namespace snd {

namespace {

void reply(abi::IoRing& ring, uint32_t request, int32_t status) {
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, request, 0, 0, static_cast<uint32_t>(status), 257));
}

} // namespace

int32_t Stream::set_params(const abi::PcmParams& p) {
    if (p.rate < abi::kPcmMinRate || p.rate > abi::kPcmMaxRate || !p.channels || p.channels > abi::kPcmMaxChannels || (p.bits != 8 && p.bits != 16 && p.bits != 24 && p.bits != 32)) return abi::kErrInval;
    const PcmFormat f{p.rate, p.channels, p.bits};
    if (_mem && !(f == _format)) return abi::kErrBusy;
    _format = f;
    return sizeof(p);
}

bool Stream::create(abi::IoRing& ring, const SndDev& drv) {
    if (_mem) return true;
    _size = RingSize::of(kRingRoom, _format.frame());
    return _mem.create(ring, drv.streams != 0, drv.dma_limit, _client);
}

int32_t Stream::info(abi::IoRing& ring, const SndDev& drv, abi::PcmInfo& out) {
    if (!create(ring, drv)) return abi::kErrNoMem;
    _shared = true;
    out = {.params = {_format.rate, static_cast<uint16_t>(_format.channels), static_cast<uint16_t>(_format.bits)}, .shm_id = _mem.id(), .bytes = _size.bytes, .wrap = _size.wrap,
           .lead = _format.bytes(Output::kLeadMs)};
    return sizeof(out);
}

// The program can write anything there: what makes no sense counts as nothing written.
uint32_t Stream::written() const {
    if (!_mem) return _played;
    const uint32_t w = __atomic_load_n(&_mem.header().written, __ATOMIC_ACQUIRE);
    return w < _size.wrap && _size.distance(_played, w) <= static_cast<int32_t>(_size.bytes) ? w : _played;
}

uint32_t Stream::copy_in(const uint8_t* p, uint32_t n) {
    uint32_t at = written();
    const int32_t have = _size.distance(_played, at);
    if (have < 0) at = _size.add(_played, state == kRunning ? _format.bytes(Output::kLeadMs) : 0u);
    const uint32_t limit = _size.bytes / 8u * 5u, used = have < 0 ? 0u : static_cast<uint32_t>(have);
    if (n > limit - (used < limit ? used : limit)) n = limit - (used < limit ? used : limit);
    for (uint32_t done = 0; done < n;) {
        const uint32_t off = _size.offset(at), part = n - done < _size.bytes - off ? n - done : _size.bytes - off;
        __builtin_memcpy(_mem.data() + off, p + done, part);
        at = _size.add(at, part), done += part;
    }
    __atomic_store_n(&_mem.header().written, at, __ATOMIC_RELEASE);
    return n;
}

int32_t Stream::write(abi::IoRing& ring, const SndDev& drv, usr::ShmVaMap& shm, const abi::IpcMsg& msg) {
    if (_shared) return abi::kErrBusy; // the ring is the program's
    if (_writes.size() >= 32u) return abi::kErrAgain;
    if (!create(ring, drv)) return abi::kErrNoMem;
    if (!_writes.push({msg.req_id, msg.shm_id, msg.shm_offset, msg.len, 0})) return abi::kErrNoMem;
    finish_writes(ring, shm);
    return kLater;
}

void Stream::finish_writes(abi::IoRing& ring, usr::ShmVaMap& shm) {
    size_t finished = 0;
    for (; finished < _writes.size(); ++finished) {
        Write& w = _writes[finished];
        const bool ok_off = w.done <= w.bytes && w.offset <= UINT32_MAX - w.done;
        const char* const buf = ok_off ? shm.slice(ring, w.shm_id, w.offset + w.done, w.bytes - w.done) : nullptr;
        if (buf) w.done += copy_in(reinterpret_cast<const uint8_t*>(buf), w.bytes - w.done);
        if (buf && w.done < w.bytes) break;
        reply(ring, w.request, buf ? static_cast<int32_t>(w.bytes) : abi::kErrInval);
    }
    for (size_t i = finished; finished && i < _writes.size(); ++i) _writes[i - finished] = _writes[i];
    if (finished) (void)_writes.resize(_writes.size() - finished);
}

void Stream::fail_writes(abi::IoRing& ring, int32_t status) {
    for (const Write& w : _writes) reply(ring, w.request, status);
    _writes.clear();
}

void Stream::consume(uint32_t n) {
    const uint32_t off = _size.offset(_played), end = n < _size.bytes - off ? n : _size.bytes - off;
    __builtin_memset(_mem.data() + off, 0, end);
    __builtin_memset(_mem.data(), 0, n - end);
    if (_format.bits == 8u) {
        __builtin_memset(_mem.data() + off, 0x80, end);
        __builtin_memset(_mem.data(), 0x80, n - end);
    }
    _played = _size.add(_played, n);
}

void Stream::publish(abi::IoRing& ring) {
    if (_played == _published) return;
    abi::PcmRing& h = _mem.header();
    __atomic_store_n(&h.played, _published = _played, __ATOMIC_SEQ_CST);
    if (__atomic_exchange_n(&h.waiting, 0u, __ATOMIC_SEQ_CST)) (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFutexWake, 0, reinterpret_cast<uintptr_t>(&h.played), 0, 0, 272));
}

void Stream::run(bool on) {
    state = on ? kRunning : kIdle;
    __atomic_store_n(&_mem.header().running, on ? 1u : 0u, __ATOMIC_SEQ_CST);
}

uint64_t Stream::take_frames() {
    if (!_mem) return 0;
    const uint32_t frame = _format.frame();
    const int32_t n = _size.distance(_counted, written());
    const uint32_t frames = n > 0 ? static_cast<uint32_t>(n) / frame : 0u;
    _counted = _size.add(_counted, frames * frame);
    return frames;
}

bool Stream::mix(int32_t* sum, size_t frames, uint32_t gain) {
    constexpr uint32_t kDryMs = 100;
    size_t made = 0;
    for (int32_t have; made < frames && (have = queued()) > 0;) {
        const uint32_t off = _size.offset(_played), part = static_cast<uint32_t>(have) < _size.bytes - off ? static_cast<uint32_t>(have) : _size.bytes - off;
        size_t used = 0;
        const size_t n = _resampler.add(_mem.data() + off, part, gain, _dsp, sum, frames - made, used);
        if (!n && !used) break; // a part of a frame
        made += n, sum += n * (_channels);
        consume(static_cast<uint32_t>(used));
    }
    _dry = made < frames ? _dry + static_cast<uint32_t>(frames - made) : 0u;
    if (!_dry || (!closing && _dry < _rate * kDryMs / 1000u)) return true;
    run(false);
    return false;
}

} // namespace snd
