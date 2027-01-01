// A playback stream of the hardware: it reads the ring of a program, or that of the mixer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd-srv/output.h"

#include "snd-srv/stream.h"

namespace snd {

bool Output::open(abi::IoRing& ring, const PcmFormat& f, const RingMem& mem, const RingSize& size, uint32_t at) {
    if (_drv->streams && !mem.pa()) return false;
    const PlayRing r{mem.data(), mem.pa(), size.bytes};
    _offset = size.offset(at);
    if (!(_drv->streams ? _drv->play_open(_drv, ring, _index, f, r, _offset) : _pushed.open(_drv, ring, f, r, _offset))) return false;
    _skip = size.offset(at) - _offset;
    _format = f, _size = size, _data = mem.data();
    _running = _idle = true, _started = _failed = false, _dry_us = 0;
    return true;
}

bool Output::play(abi::IoRing& ring, Stream& s) {
    if (!open(ring, s.format(), s.mem(), s.size(), s.at())) return false;
    _direct = &s;
    s.run(true);
    return true;
}

bool Output::start_mix(abi::IoRing& ring, uint32_t rate) {
    if (!_mem && !_mem.create(ring, _drv->streams != 0, _drv->dma_limit, _drv->bits)) return false;
    _played = _written = 0;
    const uint32_t rates[] = {rate >= 44100u ? rate : 48000u, 48000u, 44100u, _drv->sample_rate};
    for (const uint32_t r : rates) {
        const PcmFormat f{r, _drv->channels, _drv->bits};
        if (!open(ring, f, _mem, RingSize::of(kRingRoom, f.frame()), 0)) continue;
        // Silence for the time it stays ahead: a stream keeps what its program has queued, as when it joins later.
        _written = _size.add(0, f.bytes(kAheadMs));
        return true;
    }
    return false;
}

bool Output::join(Source& s) { return s.begin(_format.rate, _format.channels) && _sources.push(&s); }

bool Output::mixes(const Source& s) const {
    for (const Source* o : _sources)
        if (o == &s) return true;
    return false;
}

void Output::leave(const Source& s) {
    for (size_t i = 0; i < _sources.size(); ++i) {
        if (_sources[i] != &s) continue;
        _sources[i] = _sources.back(), _sources.pop();
        return;
    }
}

Stream* Output::stop(abi::IoRing& ring) {
    if (_started && _drv->streams) {
        (void)_drv->play_run(_drv, ring, _index, false);
        if (_direct) _direct->consume(advance(ring, 0, 0));
    }
    Stream* const s = _direct;
    _direct = nullptr, _running = _started = false;
    for (Source* o : _sources) o->playing = false;
    _sources.clear();
    if (_mem) pcm_fill_silence(_mem.data(), kRingRoom, _drv->bits); // _format may be a stream's
    return s;
}

uint32_t Output::advance(abi::IoRing& ring, uint64_t now, int32_t ready) {
    const uint32_t feed = (ready > 0 ? static_cast<uint32_t>(ready) : 0u) + _skip;
    const uint32_t at = _drv->streams ? _drv->play_position(_drv, ring, _index, feed) : _pushed.position(_drv, ring, now, feed);
    uint32_t n = (at + _size.bytes - _offset) % _size.bytes;
    n -= n % _format.frame();
    _offset = (_offset + n) % _size.bytes;
    if (n || !feed) _moved_us = now;
    else if (now > _moved_us + kStalledMs * 1000u) _failed = true;
    _failed |= !_drv->streams && _pushed.failed();
    const uint32_t skipped = n < _skip ? n : _skip;
    _skip -= skipped;
    return n - skipped;
}

bool Output::is_dry(uint64_t now, int32_t queued) const { return queued <= 0 && (_drv->streams || _pushed.empty(now)); }

void Output::fill(uint32_t gain) {
    const uint32_t frame = _format.frame(), ahead = _format.bytes(kAheadMs), unit = _format.bytes(kTickMs);
    for (int32_t have; (have = _size.distance(_played, _written)) < static_cast<int32_t>(ahead);) {
        const uint32_t off = _size.offset(_written);
        uint32_t n = unit < _size.bytes - off ? unit : _size.bytes - off;
        if (_sum.clear(); !_sum.resize(n / frame * _format.channels)) return;
        for (size_t i = 0; i < _sources.size();) {
            if (_sources[i]->mix(_sum.data(), n / frame, gain)) ++i;
            else _sources[i] = _sources.back(), _sources.pop();
        }
        if (_dsp) _dsp->process_mix(_sum.data(), n / frame, _format.channels, _format.rate);
        pcm_encode(_sum.data(), _sum.size(), _format.bits, _data + off);
        _written = _size.add(_written, n);
    }
}

void Output::follow_mix(abi::IoRing& ring, uint64_t now, uint32_t gain) {
    const bool was_idle = _idle;
    if (_started) {
        if (!_drv->streams && !was_idle && _pushed.empty(now)) ++underruns;
        const uint32_t n = advance(ring, now, _size.distance(_played, _written)), off = _size.offset(_played);
        const uint32_t end = n < _size.bytes - off ? n : _size.bytes - off;
        pcm_fill_silence(_data + off, end, _format.bits);
        pcm_fill_silence(_data, n - end, _format.bits);
        _played = _size.add(_played, n);
        if (n) _idle = false;
    }
    const bool dry = is_dry(now, _size.distance(_played, _written));
    if (_sources.empty()) {
        _idle = true;
        if (!dry) _dry_us = now;
        else if (now > _dry_us + kTailMs * 1000u) (void)stop(ring);
        return;
    }
    if (dry && _started) underruns += !was_idle && _drv->streams, _written = _size.add(_played, _format.bytes(kLeadMs));
    _dry_us = now;
    fill(gain);
}

void Output::follow(abi::IoRing& ring, uint64_t now, uint32_t gain) {
    if (!_running) return;
    if (!_started) _moved_us = now;
    if (!_direct) follow_mix(ring, now, gain);
    if (_running && !_started) {
        _started = true;
        if (_drv->streams && !_drv->play_run(_drv, ring, _index, true)) _failed = true;
    }
    if (!_direct) return;

    Stream& s = *_direct;
    s.consume(advance(ring, now, s.queued()));
    if (!is_dry(now, s.queued())) {
        if (_dry_us) ++underruns;
        _dry_us = 0;
    } else if (!_dry_us) {
        _dry_us = now;
    } else if (now > _dry_us + kTailMs * 1000u) {
        (void)stop(ring);
        s.run(false);
    }
}

} // namespace snd
