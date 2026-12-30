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
    _dsp.init(static_cast<float>(d->sample_rate ? d->sample_rate : 48000u));
    for (uint32_t i = 0; i < (d->streams ? d->streams : 1u); ++i) {
        Output* const o = usr::make<Output>();
        if (!o || !_outputs.push(o)) return false;
        o->init(d, i, &_dsp);
    }
    return true;
}

// --- Playback ---

Stream* Card::open(uint32_t client) {
    if (_streams.size() >= 64u) return nullptr;
    _last_id = _last_id < INT32_MAX ? _last_id + 1u : 1u;
    Stream* const s = usr::make<Stream>();
    if (s && _streams.push(s)) {
        s->init(_last_id, client);
        s->set_resampler_quality(_dsp.resampler_quality);
        return s;
    }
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

bool Card::needs_mixer(const Stream& s) const {
    if (gain() != 100u || !s.dsp().is_unity()) return true;
    if (_dsp.eq.active() || _dsp.aec.enabled()) return true;
    if (_dsp.limiter.enabled() && _dsp.limiter.threshold_db() < -2.0f) return true;
    return false;
}

int32_t Card::start(abi::IoRing& ring, Stream& s) {
    if (s.state == Stream::kRunning || s.queued() <= 0) return 0;
    Output* const free = !needs_mixer(s) ? free_output() : nullptr;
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
        char* const buf = shm.slice(ring, _reading.shm_id, _reading.offset, _reading.bytes);
        const int32_t got = buf ? drv->read_pcm(drv, ring, buf, _reading.bytes) : abi::kErrInval;
        if (got > 0) {
            if (drv->bits == 16u) _dsp.process_capture_pcm16(reinterpret_cast<uint8_t*>(buf), static_cast<size_t>(got), drv->channels);
            _recorded += static_cast<uint32_t>(got) / (uint32_t{drv->channels} * (drv->bits / 8u));
        }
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
        if (o->free()) continue;
        Stream* const direct = o->direct();
        for (Stream* s : _streams)
            if (s == direct || (!direct && o->mixes(*s))) s->run(false);
        (void)o->stop(ring);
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
    _resume_ok = !drv->resume || drv->resume(drv, ring);
    if (!_resume_ok) return;
    if (drv->set_volume) drv->set_volume(drv, _mute ? 0u : static_cast<uint8_t>(_volume));
    _suspended = false;
    _idle_since_us = 0u;
    _poll_due_us = 0u;
}

int32_t Card::check_resume(abi::IoRing& ring) const {
    if (!_resume_ok) return abi::kErrIo;
    if (drv->pci_bdf == SndDev::kNoPci) return drv->resume ? abi::kErrOk : abi::kErrNotImpl;
    const auto state = usr::pci_get_power_state(ring, drv->pci_bdf);
    if (state == abi::kErrNotImpl && drv->resume) return abi::kErrOk;
    if (state < 0) return state;
    return state == (_suspended ? 3 : 0) ? abi::kErrOk : abi::kErrIo;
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

bool tok_eq(const char* p, size_t len, const char* lit) {
    const size_t n = usr::cstr_len(lit);
    return len == n && !__builtin_memcmp(p, lit, n);
}

bool next_tok(const char* p, size_t n, size_t& pos, const char*& out, size_t& out_len) {
    while (pos < n && (p[pos] == ' ' || p[pos] == '\t' || p[pos] == '\r' || p[pos] == '\n')) ++pos;
    if (pos >= n) return false;
    out = p + pos;
    const size_t start = pos;
    while (pos < n && p[pos] != ' ' && p[pos] != '\t' && p[pos] != '\r' && p[pos] != '\n') ++pos;
    out_len = pos - start;
    return out_len > 0u;
}

bool parse_i32(const char* s, size_t n, int32_t& out) {
    if (!n) return false;
    size_t i = 0;
    bool neg = false;
    if (s[i] == '-') { neg = true; ++i; }
    else if (s[i] == '+') { ++i; }
    if (i >= n) return false;
    int64_t acc = 0;
    for (; i < n; ++i) {
        if (s[i] < '0' || s[i] > '9') return false;
        acc = acc * 10 + (s[i] - '0');
        if (acc > 2000000000LL) return false;
    }
    out = static_cast<int32_t>(neg ? -acc : acc);
    return true;
}

bool parse_float(const char* s, size_t n, float& out) {
    if (!n) return false;
    size_t i = 0;
    bool neg = false;
    if (s[i] == '-') { neg = true; ++i; }
    else if (s[i] == '+') { ++i; }
    if (i >= n) return false;
    float whole = 0.0f;
    bool any = false;
    while (i < n && s[i] >= '0' && s[i] <= '9') {
        whole = whole * 10.0f + static_cast<float>(s[i] - '0');
        any = true;
        ++i;
    }
    float frac = 0.0f;
    float scale = 0.1f;
    if (i < n && s[i] == '.') {
        ++i;
        while (i < n && s[i] >= '0' && s[i] <= '9') {
            frac += static_cast<float>(s[i] - '0') * scale;
            scale *= 0.1f;
            any = true;
            ++i;
        }
    }
    if (!any || i != n) return false;
    out = neg ? -(whole + frac) : (whole + frac);
    return true;
}

bool parse_bool_tok(const char* s, size_t n, bool& out) {
    if (tok_eq(s, n, "1") || tok_eq(s, n, "on") || tok_eq(s, n, "true")) return out = true, true;
    if (tok_eq(s, n, "0") || tok_eq(s, n, "off") || tok_eq(s, n, "false")) return out = false, true;
    return false;
}

} // namespace

void Card::set_volume(uint32_t v) {
    _volume = v;
    if (drv->set_volume) drv->set_volume(drv, static_cast<uint8_t>(v));
}

// Streams that the hardware plays by itself are mixed as soon as only software can change how loud they are or apply DSP.
void Card::unshare_volume(abi::IoRing& ring) {
    for (Output* o : _outputs) {
        if (!o->direct() || !needs_mixer(*o->direct())) continue;
        Stream* const s = o->stop(ring);
        s->run(false);
        (void)start(ring, *s);
    }
}

int32_t Card::control(abi::IoRing& ring, const char* p, size_t n, bool root, uint32_t client_pid) {
    uint32_t v = 0;
    const auto is = [&](const char* word) { return begins(p, n, word) && (n == usr::cstr_len(word) || (n == usr::cstr_len(word) + 1u && p[n - 1] == '\n')); };
    // Non-root clients may only control their own audio stream; global card/DSP/driver controls require root.
    if (!root && !begins(p, n, "stream ")) return abi::kErrPerm;
    if (!begins(p, n, "stream ")) wake(ring);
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
    else if (begins(p, n, "eq ")) {
        size_t pos = 3;
        const char* t0 = nullptr; size_t l0 = 0;
        if (!next_tok(p, n, pos, t0, l0)) return abi::kErrInval;
        bool bval = false;
        if (parse_bool_tok(t0, l0, bval)) {
            _dsp.eq.set_enabled(bval);
        } else if (tok_eq(t0, l0, "reset")) {
            _dsp.eq.reset_defaults(static_cast<float>(drv->sample_rate ? drv->sample_rate : 48000u));
        } else {
            int32_t band = -1;
            const char* t1 = nullptr; size_t l1 = 0;
            if (!parse_i32(t0, l0, band) || band < 0 || static_cast<size_t>(band) >= ParametricEq::kMaxBands ||
                !next_tok(p, n, pos, t1, l1)) return abi::kErrInval;
            BiquadConfig cfg = _dsp.eq.band_config(static_cast<size_t>(band));
            if (tok_eq(t1, l1, "off") || tok_eq(t1, l1, "bypass")) {
                cfg.type = BiquadType::kBypass;
                cfg.gain_db = 0.0f;
            } else {
                if (tok_eq(t1, l1, "lowshelf")) cfg.type = BiquadType::kLowShelf;
                else if (tok_eq(t1, l1, "peak") || tok_eq(t1, l1, "peaking")) cfg.type = BiquadType::kPeaking;
                else if (tok_eq(t1, l1, "highshelf")) cfg.type = BiquadType::kHighShelf;
                else if (tok_eq(t1, l1, "lowpass") || tok_eq(t1, l1, "lpf")) cfg.type = BiquadType::kLowPass;
                else if (tok_eq(t1, l1, "highpass") || tok_eq(t1, l1, "hpf")) cfg.type = BiquadType::kHighPass;
                else return abi::kErrInval;

                const char* t2 = nullptr; size_t l2 = 0;
                const char* t3 = nullptr; size_t l3 = 0;
                const char* t4 = nullptr; size_t l4 = 0;
                if (next_tok(p, n, pos, t2, l2)) {
                    if (!parse_float(t2, l2, cfg.freq_hz)) return abi::kErrInval;
                }
                if (next_tok(p, n, pos, t3, l3)) {
                    if (!parse_float(t3, l3, cfg.gain_db)) return abi::kErrInval;
                }
                if (next_tok(p, n, pos, t4, l4)) {
                    if (!parse_float(t4, l4, cfg.q)) return abi::kErrInval;
                }
            }
            if (!_dsp.eq.set_band(static_cast<size_t>(band), cfg)) return abi::kErrInval;
        }
    } else if (begins(p, n, "limiter ")) {
        size_t pos = 8;
        const char* t0 = nullptr; size_t l0 = 0;
        if (!next_tok(p, n, pos, t0, l0)) return abi::kErrInval;
        bool bval = false;
        if (parse_bool_tok(t0, l0, bval)) {
            _dsp.limiter.set_enabled(bval);
        } else if (tok_eq(t0, l0, "threshold") || tok_eq(t0, l0, "ceiling")) {
            const char* t1 = nullptr; size_t l1 = 0;
            float fval = 0.0f;
            if (!next_tok(p, n, pos, t1, l1) || !parse_float(t1, l1, fval)) return abi::kErrInval;
            const float fs = static_cast<float>(drv->sample_rate ? drv->sample_rate : 48000u);
            if (tok_eq(t0, l0, "threshold")) _dsp.limiter.configure(fs, fval, _dsp.limiter.ceiling_db());
            else _dsp.limiter.configure(fs, _dsp.limiter.threshold_db(), fval);
        } else {
            return abi::kErrInval;
        }
    } else if (begins(p, n, "resample ")) {
        size_t pos = 9;
        const char* t0 = nullptr; size_t l0 = 0;
        if (!next_tok(p, n, pos, t0, l0)) return abi::kErrInval;
        ResamplerQuality q = ResamplerQuality::kSinc;
        if (tok_eq(t0, l0, "linear") || tok_eq(t0, l0, "0")) q = ResamplerQuality::kLinear;
        else if (tok_eq(t0, l0, "cubic") || tok_eq(t0, l0, "1")) q = ResamplerQuality::kCubic;
        else if (tok_eq(t0, l0, "sinc") || tok_eq(t0, l0, "2")) q = ResamplerQuality::kSinc;
        else return abi::kErrInval;
        _dsp.resampler_quality = q;
        for (Stream* s : _streams) s->set_resampler_quality(q);
    } else if (begins(p, n, "aec ")) {
        size_t pos = 4;
        const char* t0 = nullptr; size_t l0 = 0;
        bool bval = false;
        if (!next_tok(p, n, pos, t0, l0) || !parse_bool_tok(t0, l0, bval)) return abi::kErrInval;
        _dsp.aec.set_enabled(bval);
        if (bval) _dsp.aec.reset();
    } else if (begins(p, n, "agc ")) {
        size_t pos = 4;
        const char* t0 = nullptr; size_t l0 = 0;
        bool bval = false;
        if (!next_tok(p, n, pos, t0, l0) || !parse_bool_tok(t0, l0, bval)) return abi::kErrInval;
        _dsp.agc.set_enabled(bval);
        if (bval) _dsp.agc.reset();
    } else if (begins(p, n, "stream ")) {
        size_t pos = 7;
        const char* tid = nullptr; size_t lid = 0;
        const char* tcmd = nullptr; size_t lcmd = 0;
        const char* tval = nullptr; size_t lval = 0;
        int32_t sid = 0;
        if (!next_tok(p, n, pos, tid, lid) || !parse_i32(tid, lid, sid) || sid <= 0 ||
            !next_tok(p, n, pos, tcmd, lcmd) || !next_tok(p, n, pos, tval, lval)) return abi::kErrInval;
        Stream* const s = find(static_cast<uint32_t>(sid));
        if (!s) return abi::kErrNoEnt;
        if (!root && s->client() != client_pid) return abi::kErrPerm;
        wake(ring);
        if (tok_eq(tcmd, lcmd, "gain")) {
            int32_t pct = 0;
            if (!parse_i32(tval, lval, pct) || pct < 0 || pct > 200) return abi::kErrInval;
            s->dsp().set_gain_pct(static_cast<uint32_t>(pct));
        } else if (tok_eq(tcmd, lcmd, "gain_db")) {
            float db = 0.0f;
            if (!parse_float(tval, lval, db)) return abi::kErrInval;
            s->dsp().set_gain_db(db);
        } else if (tok_eq(tcmd, lcmd, "pan")) {
            int32_t pan = 0;
            if (!parse_i32(tval, lval, pan) || pan < -100 || pan > 100) return abi::kErrInval;
            s->dsp().set_pan(pan);
        } else if (tok_eq(tcmd, lcmd, "mute")) {
            bool m = false;
            if (!parse_bool_tok(tval, lval, m)) return abi::kErrInval;
            s->dsp().mute = m;
        } else {
            return abi::kErrInval;
        }
    } else return drv->ctl_cmd ? drv->ctl_cmd(drv, ring, p, n) : abi::kErrInval;
    unshare_volume(ring);
    return static_cast<int32_t>(n);
}

size_t Card::dsp_status(char* out, size_t room) const {
    const int32_t thr10 = static_cast<int32_t>(_dsp.limiter.threshold_db() * 10.0f);
    const int32_t ceil10 = static_cast<int32_t>(_dsp.limiter.ceiling_db() * 10.0f);
    size_t p = usr::fmt_buf(
        out, room,
        "dsp card=%u resample=%s eq=%s limiter=%s thr_d10=%d ceil_d10=%d aec=%u agc=%u\n",
        _index, resampler_quality_name(_dsp.resampler_quality),
        _dsp.eq.enabled() ? (_dsp.eq.active() ? "active" : "flat") : "off",
        _dsp.limiter.enabled() ? "on" : "off", thr10, ceil10,
        _dsp.aec.enabled() ? 1u : 0u, _dsp.agc.enabled() ? 1u : 0u);
    for (size_t i = 0; i < ParametricEq::kMaxBands && p < room; ++i) {
        const BiquadConfig& c = _dsp.eq.band_config(i);
        p = usr::fmt_append(out, room, p, "eq%zu type=%s freq=%u gain_d10=%d q_x100=%u\n",
                            i, biquad_type_name(c.type), static_cast<unsigned>(c.freq_hz),
                            static_cast<int>(c.gain_db * 10.0f), static_cast<unsigned>(c.q * 100.0f));
    }
    for (const Stream* s : _streams) {
        if (s->closing || p >= room) continue;
        p = usr::fmt_append(out, room, p, "stream=%u rate=%u ch=%u bits=%u gain_pct=%u pan=%d mute=%u\n",
                            s->id(), s->format().rate, s->format().channels, s->format().bits,
                            static_cast<unsigned>(s->dsp().gain_linear * 100.0f + 0.5f),
                            static_cast<int>(s->dsp().pan), s->dsp().mute ? 1u : 0u);
    }
    return p;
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
        if (!abi::client_root(msg)) return abi::kErrPerm;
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
    if (got > 0) {
        if (drv->bits == 16u) _dsp.process_capture_pcm16(reinterpret_cast<uint8_t*>(buf), static_cast<size_t>(got), drv->channels);
        _recorded += static_cast<uint32_t>(got) / frame;
    }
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
