// A sound card: its hardware streams, and the streams of programs that play on them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd-srv/card.h"
#include "common/klog.h"
#include "common/pci_client.h"

namespace snd {

bool Tones::mix(int32_t* sum, size_t frames, uint32_t gain) {
    constexpr int32_t kLoud = 10000 << (kSumBits - 16u);
    for (; frames && !_notes.empty(); --frames) {
        const Note& n = _notes[0];
        const int32_t v = _at * 2u * n.hz / _rate % 2u ? kLoud : -kLoud;
        for (uint32_t c = 0; c < _channels; ++c) *sum++ += v * static_cast<int32_t>(gain) / 100;
        if (++_at < uint64_t{_rate} * n.ms / 1000u) continue;
        for (size_t i = 1; i < _notes.size(); ++i) _notes[i - 1] = _notes[i];
        _notes.pop(), _at = 0;
    }
    return playing = !_notes.empty();
}

bool Card::init(SndDev* d, uint32_t index) {
    drv = d, _index = index, _volume = d->volume;
    for (uint32_t i = 0; i < (d->streams ? d->streams : 1u); ++i) {
        Output* const o = usr::make<Output>();
        if (!o || !_outputs.push(o)) return false;
        o->init(d, i);
    }
    return true;
}

// --- Playback ---

Stream* Card::open(uint32_t client) {
    _last_id = _last_id < INT32_MAX ? _last_id + 1u : 1u;
    Stream* const s = usr::make<Stream>();
    if (s && _streams.push(s)) return s->init(_last_id, client), s;
    if (s) usr::destroy(s);
    return nullptr;
}

Stream* Card::find(uint32_t id) const {
    for (Stream* s : _streams)
        if (s->id() == id && !s->closing) return s;
    return nullptr;
}

void Card::close(Stream& s) { s.closing = true; } // tick() plays what is left

Output* Card::free_output() const {
    for (Output* o : _outputs)
        if (o->free()) return o;
    return nullptr;
}

Output* Card::mixer(abi::IoRing& ring, uint32_t rate) {
    for (Output* o : _outputs)
        if (o->mixes()) return o;
    if (Output* const o = free_output()) return o->start_mix(ring, rate) ? o : nullptr;
    Output* const o = _outputs.back();
    Stream* const s = o->stop(ring);
    if (o->start_mix(ring, s->format().rate) && o->join(*s)) return o;
    s->run(false);
    return nullptr;
}

bool Card::mix_in(abi::IoRing& ring, Source& s) {
    Output* const o = mixer(ring, 48000u);
    return o && o->join(s);
}

void Card::leave(const Source& s) {
    for (Output* o : _outputs) o->leave(s);
}

int32_t Card::start(abi::IoRing& ring, Stream& s) {
    if (s.state == Stream::kRunning || s.queued() <= 0) return 0;
    Output* const free = gain() == 100u ? free_output() : nullptr;
    if (free && free->play(ring, s)) return 0;
    Output* const o = mixer(ring, s.format().rate);
    if (!o || !o->join(s)) return abi::kErrIo;
    s.run(true);
    return 0;
}

void Card::fail(abi::IoRing& ring, Output& o) {
    Stream* const direct = o.direct();
    for (Stream* s : _streams) {
        if (s != direct && (direct || !o.mixes(*s))) continue;
        s->run(false), s->drop();
        s->fail_writes(ring, abi::kErrIo);
    }
    (void)o.stop(ring);
}

bool Card::beep(abi::IoRing& ring, uint32_t hz, uint32_t ms) { return _tones.add(hz, ms) && (_tones.playing || mix_in(ring, _tones)); }

uint32_t Card::tick(abi::IoRing& ring, usr::ShmVaMap& shm, uint64_t now) {
    if (_suspended) return 0u;
    uint32_t wait = 0u;
    if (drv->poll) {
        if (now >= _poll_due_us) {
            _poll_ms = drv->poll(drv, ring);
            _poll_due_us = _poll_ms ? now + uint64_t{_poll_ms} * 1000u : 0u;
            wait = _poll_ms;
        } else if (_poll_ms) {
            wait = static_cast<uint32_t>((_poll_due_us - now + 999u) / 1000u);
        }
    }
    bool active = false;
    for (Output* o : _outputs) {
        o->follow(ring, now, gain());
        if (o->failed()) fail(ring, *o);
        active |= !o->free();
    }
    for (size_t i = 0; i < _streams.size();) {
        Stream& s = *_streams[i];
        s.finish_writes(ring, shm);
        _frames += s.take_frames();
        const bool more = s.mem() && s.queued() > 0;
        if (s.state == Stream::kIdle && more) s.state = Stream::kFilling, s.since_us = now;
        if (s.state == Stream::kFilling && (s.enough() || s.closing || now > s.since_us + Stream::kFillMs * 1000u) && start(ring, s) < 0) s.drop(), s.state = Stream::kIdle, s.fail_writes(ring, abi::kErrIo);
        if (s.mem()) s.publish(ring);
        active |= s.state != Stream::kIdle;
        if (s.closing && s.state == Stream::kIdle) {
            s.fail_writes(ring, abi::kErrInval);
            s.release(ring);
            usr::destroy(&s);
            _streams[i] = _streams.back(), _streams.pop();
        } else ++i;
    }
    if (_reading.pending) { // a driver without an end of its own gives up after a while
        constexpr uint32_t kLookMs = 2, kGiveUpMs = 50;
        char* const buf = shm.map(ring, _reading.shm_id, 0);
        const int32_t got = buf ? drv->read_pcm(drv, ring, buf + _reading.offset, _reading.bytes) : abi::kErrInval;
        if (got > 0) _recorded += static_cast<uint32_t>(got) / (uint32_t{drv->channels} * (drv->bits / 8u));
        if (got || (!drv->stop_capture && now > _reading.since_us + kGiveUpMs * 1000u)) answer_reading(ring, got);
        else wait = kLookMs;
    }
    // Runtime PCI PM: park idle PCI audio controllers in D3hot after 5 s with no open streams.
    constexpr uint64_t kIdleSuspendUs = 5'000'000u;
    if (drv->pci_bdf != SndDev::kNoPci && drv->resume && !_pm_unsupported && !active && _streams.empty() && !_capture_open && !_reading.pending && !_tones.playing) {
        if (_idle_since_us == 0u) _idle_since_us = now;
        if (now - _idle_since_us >= kIdleSuspendUs) {
            suspend(ring, true);
            return 0u;
        }
        const uint32_t rem = static_cast<uint32_t>((kIdleSuspendUs - (now - _idle_since_us) + 999u) / 1000u);
        if (!wait || rem < wait) wait = rem ? rem : 1u;
    } else {
        _idle_since_us = 0u;
    }
    return active && (!wait || wait > Output::kTickMs) ? Output::kTickMs : wait;
}

void Card::suspend(abi::IoRing& ring, bool runtime) {
    if (_suspended) return;
    for (Output* o : _outputs) {
        if (!o->free()) (void)o->stop(ring);
    }
    if (_capture_open && drv->stop_capture) drv->stop_capture(drv, ring);
    if (drv->suspend) drv->suspend(drv, ring);
    if (drv->pci_bdf != SndDev::kNoPci) {
        const int32_t rc = usr::pci_set_power_state(ring, drv->pci_bdf, 3u);
        if (runtime && rc != 0) {
            if (rc == abi::kErrNotImpl) _pm_unsupported = true;
            if (drv->resume) (void)drv->resume(drv, ring);
            _idle_since_us = 0u;
            return;
        }
    }
    _suspended = true;
    _idle_since_us = 0u;
    if (runtime) {
        usr::KlogLine(ring).s("snd-srv: card").u(_index).s(" runtime suspend (D3hot)");
    }
}

void Card::resume(abi::IoRing& ring) {
    if (drv->pci_bdf != SndDev::kNoPci) {
        (void)usr::pci_set_power_state(ring, drv->pci_bdf, 0u);
    }
    if (drv->resume) (void)drv->resume(drv, ring);
    if (drv->set_volume) drv->set_volume(drv, _mute ? 0u : static_cast<uint8_t>(_volume));
    _suspended = false;
    _idle_since_us = 0u;
    _poll_due_us = 0u;
}

void Card::wake(abi::IoRing& ring) {
    if (!_suspended) return;
    resume(ring);
    usr::KlogLine(ring).s("snd-srv: card").u(_index).s(" runtime resume (D0)");
}

// --- Control ---

namespace {

bool begins(const char* p, size_t n, const char* with) {
    const size_t len = usr::cstr_len(with);
    return n >= len && !__builtin_memcmp(p, with, len);
}

// The number behind a word, with nothing but a line end after it
bool number(const char* p, size_t n, const char* word, uint32_t max, uint32_t& v) {
    size_t at = usr::cstr_len(word);
    if (!begins(p, n, word) || at >= n) return false;
    if (n && p[n - 1] == '\n') --n;
    const size_t first = at;
    for (v = 0; at < n && p[at] >= '0' && p[at] <= '9' && v <= max; ++at) v = v * 10u + static_cast<uint32_t>(p[at] - '0');
    return at > first && at == n && v <= max;
}

} // namespace

void Card::set_volume(uint32_t v) {
    _volume = v;
    if (drv->set_volume) drv->set_volume(drv, static_cast<uint8_t>(v));
}

// Streams that the hardware plays by itself are mixed as soon as only software can change how loud they are.
void Card::unshare_volume(abi::IoRing& ring) {
    if (gain() == 100u) return;
    for (Output* o : _outputs) {
        if (!o->direct()) continue;
        Stream* const s = o->stop(ring);
        s->run(false);
        (void)start(ring, *s);
    }
}

int32_t Card::control(abi::IoRing& ring, const char* p, size_t n, bool root) {
    uint32_t v = 0;
    const auto is = [&](const char* word) { return begins(p, n, word) && (n == usr::cstr_len(word) || (n == usr::cstr_len(word) + 1u && p[n - 1] == '\n')); };
    if (begins(p, n, "input ") || begins(p, n, "boost ")) {
        if (!root) return abi::kErrPerm;
        if (_capture_open) return abi::kErrBusy;
        if (drv->inputs.empty()) return abi::kErrInval;
        if (number(p, n, "input ", static_cast<uint32_t>(drv->inputs.size()) - 1u, v)) drv->input = static_cast<uint8_t>(v);
        else if (number(p, n, "boost ", 30, v)) drv->boost_db = static_cast<uint8_t>(v);
        else return abi::kErrInval;
    } else if (is("beep")) {
        if (!beep(ring, 440u, 40u)) return abi::kErrIo;
    } else if (is("toggle")) _mute = !_mute;
    else if (is("louder")) set_volume(_volume < 95u ? _volume + 5u : 100u);
    else if (is("quieter")) set_volume(_volume > 5u ? _volume - 5u : 0u);
    else if (number(p, n, "vol ", 100, v)) set_volume(v);
    else if (number(p, n, "mute ", 1, v)) _mute = v;
    else return drv->ctl_cmd ? drv->ctl_cmd(drv, ring, p, n) : abi::kErrInval;
    unshare_volume(ring);
    return static_cast<int32_t>(n);
}

size_t Card::status(char* out, size_t room) const {
    uint32_t open = 0, direct = 0, mixed = 0, underruns = 0;
    for (const Output* o : _outputs) direct += o->direct() != nullptr, underruns += o->underruns;
    for (const Stream* s : _streams) open += !s->closing, mixed += s->state == Stream::kRunning;
    size_t p = usr::fmt_buf(out, room, "card=%u drv=%s hw=%u rate=%u ch=%u bits=%u vol=%u mute=%u streams=%u open=%u direct=%u mixed=%u underruns=%u frames=%u cap=%u", _index, drv->name,
                            drv->hw_present ? 1u : 0u, drv->sample_rate, static_cast<unsigned>(drv->channels), static_cast<unsigned>(drv->bits), _volume, _mute ? 1u : 0u,
                            static_cast<unsigned>(_outputs.size()), open, direct, mixed - direct, drv->underruns + underruns, static_cast<unsigned>(_frames), drv->read_pcm ? 1u : 0u);
    if (drv->read_pcm) p = usr::fmt_append(out, room, p, " rec_frames=%u", static_cast<unsigned>(_recorded));
    if (drv->pci_bdf != SndDev::kNoPci) p = usr::fmt_append(out, room, p, " pm=%s", _suspended ? "D3" : "D0");
    p = usr::fmt_append(out, room, p, "\n");
    if (!drv->inputs.empty()) {
        p = usr::fmt_append(out, room, p, "capture=48000/2/16 input=%u boost_db=%u", static_cast<unsigned>(drv->input), static_cast<unsigned>(drv->boost_db));
        for (size_t i = 0; i < drv->inputs.size(); ++i) {
            const auto& src = drv->inputs[i];
            const char* const at = src.location == 0x10 ? " internal" : src.location == 1 ? " rear" : src.location == 2 ? " front" : "";
            p = usr::fmt_append(out, room, p, "\n%zu %s%s pin=%u", i, src.mic ? "mic" : "line", at, static_cast<unsigned>(src.pin));
        }
        p = usr::fmt_append(out, room, p, "\n");
    }
    return drv->ctl_status && p < room ? p + drv->ctl_status(drv, out + p, room - p) : p;
}

// --- Capture ---

int32_t Card::capture(abi::IoRing& ring, const abi::IpcMsg& msg, char* buf) {
    const auto op = static_cast<abi::OpCode>(msg.op);
    const uint32_t frame = uint32_t{drv->channels} * (drv->bits / 8u);
    int32_t got = 0;
    if (!drv->stop_capture) {
        if (op != abi::OpCode::kRead || !buf || !msg.len) return abi::kErrInval;
    } else {
        if (op == abi::OpCode::kClose) return answer_reading(ring, abi::kErrIo), drv->stop_capture(drv, ring), _capture_open = false, 0;
        if (!abi::client_root(msg)) return abi::kErrPerm;
        if (op == abi::OpCode::kOpen) {
            if (msg.file_offset & abi::kOpenWrite) return abi::kErrInval;
            if (_capture_open) return abi::kErrBusy;
            return _capture_open = true, _poll_due_us = 0, 1;
        }
        if (op != abi::OpCode::kRead || !buf || !_capture_open || msg.fid != 1) return abi::kErrInval;
    }
    if (_reading.pending) return abi::kErrBusy;
    got = drv->read_pcm(drv, ring, buf, msg.len);
    if (got > 0) _recorded += static_cast<uint32_t>(got) / frame;
    if (got || !msg.shm_id) return got;
    _reading = {true, msg.req_id, msg.shm_id, msg.shm_offset, msg.len, usr::clock_us(ring)};
    return Stream::kLater;
}

void Card::answer_reading(abi::IoRing& ring, int32_t status) {
    if (!_reading.pending) return;
    _reading.pending = false;
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, _reading.request, 0, 0, static_cast<uint32_t>(status), 257));
}

} // namespace snd
