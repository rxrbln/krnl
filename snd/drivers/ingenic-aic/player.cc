// CI20 sound card: samples from memory to the headphone jack or over HDMI, and from the microphone
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ingenic-aic/player.h"

#include "abi/ring.h"

namespace snd::ingenic {
namespace {

constexpr uint32_t kFrame = 4, kUnit = usr::pdma::Ring::kUnit;
constexpr uint32_t kWindowMs = 80;   // copied ahead of the DMA: so long the server may be late
constexpr uint32_t kFadeMs = 5;
constexpr uint32_t kFadeLead = 2 * kUnit, kFifoMs = 8; // what the DMA may have taken already; 64 samples at 8 kHz last 4 ms
constexpr uint32_t kHoldMs = 10'000; // silence keeps the output on between two sounds
constexpr uint32_t kJackMs = 200;    // debounces the contacts as vendor Linux 3.18 ci20.c:71
constexpr uint32_t kRetryMs = 1000;
constexpr uint32_t kRingMinMs = 40; // so that a fade ends before the DMA comes round

int16_t load16(const uint8_t* p) { return static_cast<int16_t>(p[0] | p[1] << 8); }
void store16(uint8_t* p, int32_t v) { p[0] = static_cast<uint8_t>(v), p[1] = static_cast<uint8_t>(v >> 8); }

void scale(uint8_t* to, const uint8_t* from, uint32_t at, uint32_t length) {
    for (uint32_t c = 0; c < kFrame; c += 2)
        store16(to + c, load16(from + c) * static_cast<int32_t>(at) / static_cast<int32_t>(length));
}

} // namespace

uint32_t hdmi_rate_bit(uint32_t hz) {
    static constexpr uint32_t kRates[] = {32000, 44100, 48000, 88200, 96000};
    for (uint32_t i = 0; i < sizeof(kRates) / sizeof(kRates[0]); ++i)
        if (kRates[i] == hz) return 1u << i;
    return 0;
}

void Player::init(const Io& io, uintptr_t aic, uintptr_t pdma, uint32_t aic_pa, Board& board, const Memory& mem) {
    _board = &board, _mem = mem;
    _aic.init(io, aic);
    _codec.init(_aic, [](void* b, bool on) { static_cast<Board*>(b)->mute(on); }, &board);
    usr::pdma::Ring::Setup s;
    s.regs = pdma, s.fifo = aic_pa + kFifoPort, s.desc = mem.desc, s.desc_pa = mem.desc_pa;
    _tx.init(io, s);
    s.channel = usr::pdma::kChannelAicRx, s.request = usr::pdma::kRequestAicRx, s.to_device = false;
    s.desc = mem.desc + usr::pdma::Ring::kDescBytes / 4, s.desc_pa = mem.desc_pa + usr::pdma::Ring::kDescBytes;
    _rx.init(io, s);
    // A server before this one may have left them running
    board.mute(true);
    (void)_tx.stop(), (void)_rx.stop();
    _aic.off();
    _plugged = board.jack();
}

Player::Link Player::route() const {
    if (_recording || _prefer == Output::kJack || !_board->hdmi_rates()) return Link::kCodec;
    return _prefer == Output::kHdmi || !_plugged ? Link::kHdmi : Link::kCodec;
}

Player::Link Player::target() const {
    const Link l = route();
    return l == Link::kHdmi && !(_board->hdmi_rates() & hdmi_rate_bit(_rate)) ? Link::kCodec : l;
}

// The DMA reads a copy: the caches do not see it, and the copy can fade. Behind the samples that are ready comes silence.
void Player::refill(uint32_t ready) {
    uint32_t window = bytes_of_ms(kWindowMs);
    if (window > _bytes / 2) window = _bytes / 2;
    window -= window % kUnit;
    const uint32_t fade = bytes_of_ms(kFadeMs);
    ready = ready < window ? ready - ready % kFrame : window;
    uint32_t done = 0;
    for (; done < ready && _heard + done < fade; done += kFrame) {
        const uint32_t at = (_at + done) % _bytes;
        scale(_mem.play + at, _ring + at, (_heard + done) / kFrame, fade / kFrame);
    }
    while (done < window) {
        const uint32_t at = (_at + done) % _bytes, end = done < ready ? ready : window;
        const uint32_t n = end - done < _bytes - at ? end - done : _bytes - at;
        if (done < ready) __builtin_memcpy(_mem.play + at, _ring + at, n);
        else __builtin_memset(_mem.play + at, 0, n);
        done += n;
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST); // out of the write buffer
}

// Moves _at to where the DMA is, with silence behind it in case nobody comes in time
void Player::consume() {
    const uint32_t to = _tx.position(), n = (to + _bytes - _at) % _bytes;
    const uint32_t end = n < _bytes - _at ? n : _bytes - _at;
    __builtin_memset(_mem.play + _at, 0, end);
    __builtin_memset(_mem.play, 0, n - end);
    _at = to;
    if (_heard < bytes_of_ms(kFadeMs)) _heard += n;
}

void Player::start_dma(uint64_t now) {
    __builtin_memset(_mem.play, 0, _bytes);
    _heard = 0;
    refill(~0u); // what is not ready yet is silence in the ring
    _tx.start(_mem.play_pa, _bytes, _at);
    _aic.replay_dma(true);
    _dma = Dma::kRunning;
    _primed = false, _primed_us = now + kFifoMs * 1000u;
}

void Player::halt_dma() {
    _aic.replay_dma(false);
    (void)_tx.stop();
    _dma = Dma::kStopped;
}

// The samples it fades over are played again when the stream goes on
void Player::fade_out(uint64_t now) {
    consume();
    const uint32_t fade = bytes_of_ms(kFadeMs) / kFrame, rest = bytes_of_ms(kWindowMs + 2 * kFadeMs) / kFrame;
    for (uint32_t i = 0; i < rest && kFadeLead + (i + 1) * kFrame < _bytes; ++i) {
        uint8_t* const p = _mem.play + (_at + kFadeLead + i * kFrame) % _bytes;
        scale(p, p, i < fade ? fade - i : 0, fade);
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    _dma = Dma::kFading;
    _fade_end = now + (kFadeMs + kFifoMs) * 1000u + kFadeLead / kFrame * 1000'000ull / _rate;
}

bool Player::open(uint32_t rate, const uint8_t* ring, uint32_t bytes, uint32_t& from) {
    if (Codec::rate_code(rate) < 0 || bytes > _mem.play_bytes || bytes % kUnit || bytes / kFrame < uint64_t{rate} * kRingMinMs / 1000u) return false;
    _want = false;
    if (_dma == Dma::kRunning) fade_out(_board->now_us());
    while (_dma != Dma::kStopped) _board->sleep_ms(1), (void)step();
    if (!active(_board->now_us())) _plugged = _board->jack(), _unplug_seen = false;
    if (route() == Link::kHdmi && !(_board->hdmi_rates() & hdmi_rate_bit(rate))) return false;
    _rate = rate, _ring = ring, _bytes = bytes;
    _at = from -= from % kUnit;
    return true;
}

void Player::run(bool on) {
    const uint64_t now = _board->now_us();
    _want = on;
    if (!on) _hold_until = now + kHoldMs * 1000u;
    if (!on && _dma == Dma::kRunning) fade_out(now);
    (void)step();
}

uint32_t Player::position(uint32_t ready) {
    if (_dma != Dma::kRunning) return _at;
    const uint32_t before = _at;
    consume();
    const uint32_t moved = (_at + _bytes - before) % _bytes;
    refill(ready > moved ? ready - moved : 0);
    return _at;
}

void Player::look_at_jack(uint64_t now) {
    if (now < _jack_due) return;
    _jack_due = now + kJackMs * 1000u;
    const bool now_in = _board->jack();
    if (now_in == _plugged) _unplug_seen = false;
    else if (!_unplug_seen) _unplug_seen = true;
    else _plugged = now_in, _unplug_seen = false;
}

void Player::link_down() {
    if (_link == Link::kHdmi) {
        (void)_board->hdmi_stream(0);
        _aic.replay_stop();
    }
    _aic.off();
    _link = Link::kNone, _link_rate = 0;
}

// The codec gets its 12 MHz. For HDMI 12.288 or 11.2896 MHz give all rates of a family through the divider of the AIC.
void Player::link_up(Link to, uint64_t now) {
    if (now < _retry) return;
    const uint32_t hz = to == Link::kCodec ? kCodecHz : _rate % 11025u ? 12'288'000u : 11'289'600u;
    if (!_board->clock(hz)) {
        _retry = now + kRetryMs * 1000u;
        return;
    }
    _link = to;
    if (to == Link::kCodec) {
        _aic.use_codec();
        _codec.set_rate(_link_rate = _rate);
        return;
    }
    _aic.use_hdmi(hz / (_rate * kBitsPerFrame));
    _aic.replay_start();
    _link_rate = _rate;
    if (!_board->hdmi_stream(_rate)) link_down();
}

// One link at a time: the clocks change only between them, with the codec asleep
void Player::follow_link(uint64_t now) {
    const Link want = active(now) ? target() : route() == Link::kCodec ? Link::kCodec : Link::kNone;
    const bool other_rate = _link != Link::kNone && _want && _link_rate != _rate;
    if (_link != want || (other_rate && _link == Link::kHdmi)) {
        if (_dma == Dma::kRunning) fade_out(now);
        if (_dma != Dma::kStopped) return;
        if (_link == Link::kCodec) {
            _codec.play(false), _codec.wake(false);
            _codec.advance(now);
            if (!_codec.asleep()) return;
        }
        if (_link != Link::kNone) link_down();
        if (want != Link::kNone) link_up(want, now);
        else (void)_board->clock(0);
    } else if (other_rate) {
        if (_dma == Dma::kStopped) _codec.set_rate(_link_rate = _rate);
    }
    if (_link != Link::kCodec) return;
    _codec.wake(true);
    _codec.play(_want || _dma != Dma::kStopped || now < _hold_until);
    _codec.record(_recording);
    _codec.advance(now);
}

uint32_t Player::step() {
    const uint64_t now = _board->now_us();
    if (_dma == Dma::kFading && now >= _fade_end) halt_dma();
    if (active(now)) look_at_jack(now);
    follow_link(now);
    if (_want && _dma == Dma::kStopped && _link == target() && _link_rate == _rate && link_ready()) start_dma(now);
    if (_dma == Dma::kRunning) { // the first look after the start finds the silence before it
        _underruns += _aic.underrun() && _primed;
        _primed = now >= _primed_us;
    }
    if (_recording && !_record_dma && _codec.recording()) {
        _aic.record_start();
        _rx.start(_mem.record_pa, _mem.record_bytes, 0);
        _record_dma = true, _record_at = 0, _record_us = now;
    }

    uint32_t ms = _link == Link::kCodec ? _codec.wait_ms(now) : 0;
    const auto by = [&](uint64_t at) {
        const uint32_t n = at > now ? static_cast<uint32_t>((at - now + 999u) / 1000u) : 1u;
        if (!ms || n < ms) ms = n;
    };
    if (_dma == Dma::kFading) by(_fade_end);
    if (active(now)) by(_jack_due);
    if (_hold_until > now) by(_hold_until);
    else if (_link == Link::kHdmi && !_want) by(now);
    if (_link == Link::kNone && now < _retry) by(_retry);
    return ms;
}

int32_t Player::record(uint8_t* out, uint32_t bytes) {
    if (!_recording) {
        if (_link == Link::kHdmi && (_want || _dma != Dma::kStopped)) return abi::kErrBusy; // the link has one direction and rate then
        _recording = true;
    }
    (void)step();
    if (!_record_dma) return 0;
    const uint64_t now = _board->now_us();
    const uint32_t at = _rx.position();
    // Around the ring in less time than this the position alone cannot tell
    if (now - _record_us > uint64_t{_mem.record_bytes} / kFrame * 1000'000u / 48000u * 3u / 4u) _record_at = at;
    _record_us = now;
    uint32_t n = 0;
    for (; n + kFrame <= bytes && _record_at != at; n += kFrame) {
        const uint32_t v = abi::le32_to_cpu(_mem.record[_record_at / kFrame]);
        // One microphone: its samples come on one of both channels, the other one is silent
        const int32_t s = static_cast<int16_t>(v) + static_cast<int16_t>(v >> 16);
        const int32_t c = s > INT16_MAX ? INT16_MAX : s < INT16_MIN ? INT16_MIN : s;
        store16(out + n, c), store16(out + n + 2, c);
        _record_at = (_record_at + kFrame) % _mem.record_bytes;
    }
    return static_cast<int32_t>(n);
}

void Player::record_stop() {
    if (_record_dma) _aic.record_stop(), (void)_rx.stop();
    _recording = _record_dma = false;
    (void)step();
}

} // namespace snd::ingenic
