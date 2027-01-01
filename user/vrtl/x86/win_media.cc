// vrtl: Win16 multimedia devices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/time.h"

#include <algorithm>

namespace vrtl {
namespace {
uint32_t far_va(Win& w, uint32_t ptr) {
    return w.win16_far_to_va(ptr >> 16, ptr & 0xffff);
}

std::string lower(std::string s) {
    for (char& c : s)
        if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
    return s;
}

// Win16 Pascal arguments are pushed left to right, with segmented pointers.
struct Args {
    Win& w;
    uint32_t top;
    uint16_t word() { return w.rd16(top -= 2); }
    uint32_t dword() { return w.rd32(top -= 4); }
    uint32_t ptr() { return far_va(w, dword()); }
};

uint32_t le32(const uint8_t* p) {
    uint32_t n;
    memcpy(&n, p, 4);
    return n;
}

constexpr uint32_t kRiff = 0x46464952, kList = 0x5453494c, kWave = 0x45564157;
constexpr uint16_t kOpen = 0x803, kClose = 0x804, kPlay = 0x806, kSeek = 0x807, kStop = 0x808, kPause = 0x809,
                   kCaps = 0x80b, kSet = 0x80d, kStatus = 0x814, kWindow = 0x841, kPut = 0x842, kWhere = 0x843, kResume = 0x855;
constexpr uint32_t kNotify = 1, kWait = 2, kFrom = 4, kTo = 8, kTrack = 16;
constexpr uint32_t kNotReady = 276, kBadParam = 297, kUnsupported = 274, kNoDevice = 257;
constexpr uint32_t kMs = 0, kMsf = 2, kFrames = 3, kTmsf = 10;

uint32_t msf(uint32_t lba) {
    return (lba / 4500) | ((lba / 75 % 60) << 8) | ((lba % 75) << 16);
}

uint32_t sectors(uint32_t t) {
    return ((t & 255) * 60 + ((t >> 8) & 255)) * 75 + ((t >> 16) & 255);
}

void wait_tick() {
    timespec ts{0, 2000000};
    nanosleep(&ts, nullptr);
}
} // namespace

void WinMedia::wake(Win& w) {
    w.mix_dsound_audio();
    w._dsound_wake.signal();
}

void WinMedia::Pcm::mix(const std::vector<uint8_t>& samples, int32_t* dst, uint32_t frames) {
    if (!running) return;
    const unsigned stride = channels * bytes;
    const uint64_t limit = stride ? samples.size() / stride * 44100ull : 0;
    for (unsigned i = 0; i < frames; ++i) {
        if (cursor >= limit) {
            if (!loop || !limit) {
                running = false;
                break;
            }
            cursor %= limit;
        }
        if (dst) {
            const uint8_t* p = samples.data() + (cursor / 44100) * stride;
            auto sample = [&](unsigned off) -> int32_t {
                if (bytes == 1) return (int32_t{p[off]} - 128) * 256;
                return static_cast<int16_t>(p[off] | (p[off+1] << 8));
            };
            dst[i*2] += sample(0);
            dst[i*2+1] += sample(stride - bytes);
        }
        cursor += rate;
    }
}

bool WinMedia::active(const Win& w) const {
    return effect.running || soundtrack.running || w._cd_audio.playing();
}

void WinMedia::mix(Win& w, int32_t* dst, uint32_t frames) {
    effect.mix(effect.data, dst, frames);
    if (soundtrack.running && avi) soundtrack.mix(avi->pcm(), dst, frames);
    if (w._cd_audio.playing()) w._cd_audio.mix(dst, frames, 44100);
}

void WinMedia::beep(Win& w) {
    if (!w._allow_sound) return;
    Pcm tone;
    tone.rate = 8000;
    tone.channels = tone.bytes = 1;
    tone.running = true;
    for (int i = 0; i < 800; ++i) {
        const int level = std::min(800 - i, 80) / 4;
        tone.data.push_back(128 + (i % 10 < 5 ? level : -level));
    }
    {
        Guard g(w._dsound_mutex);
        if (effect.running) return;
        effect = std::move(tone);
    }
    wake(w);
}

uint32_t WinMedia::play_sound(Win& w, uint32_t ptr, uint16_t flags) {
    {
        Guard g(w._dsound_mutex);
        if (!ptr) {
            effect.running = false;
            return 1;
        }
        if ((flags & 16) && effect.running) return 0;
    }
    Pcm s;
    std::vector<uint8_t> data;
    if (flags & 4) { // SND_MEMORY
        const uint32_t n = w.rd32(ptr + 4);
        if (n > 32 * 1024 * 1024 || !w.gptr(ptr, n + 8)) return 0;
        data.assign(w.gptr(ptr), w.gptr(ptr) + n + 8);
    } else if (!w.win_read_file(w.read_cstr(ptr), data, 32 * 1024 * 1024)) return 0;
    if (data.size() < 12 || le32(data.data()) != kRiff || le32(data.data() + 8) != kWave) return 0;
    for (size_t off = 12; off + 8 <= data.size();) {
        const auto p = data.data() + off;
        const uint32_t id = le32(p), n = le32(p + 4);
        if (n > data.size() - off - 8) return 0;
        if (id == 0x20746d66 && n >= 16) {
            const uint32_t format = le32(p + 8), bits = le32(p + 20) >> 16;
            s.channels = format >> 16;
            s.rate = le32(p + 12);
            if ((format & 65535) != 1 || !s.channels || s.channels > 2 || !s.rate || s.rate > 192000 || (bits != 8 && bits != 16)) return 0;
            s.bytes = bits / 8;
        } else if (id == 0x61746164) s.data.assign(p + 8, p + 8 + n);
        off += 8 + n + (n & 1u);
    }
    if (!s.rate || s.data.size() < s.channels * s.bytes) return 0;
    s.loop = (flags & 9) == 9;
    s.running = true;
    {
        Guard g(w._dsound_mutex);
        effect = std::move(s);
    }
    wake(w);
    while (!(flags & 1)) {
        {
            Guard g(w._dsound_mutex);
            if (!effect.running) break;
        }
        wait_tick();
        w.mix_dsound_audio();
    }
    return 1;
}

void WinMedia::notify(Win& w, Device& d, uint16_t result) {
    if (d.callback) w.push_msg({d.callback, 0x3b9, result, d.id, w.tick_ms()}); // MM_MCINOTIFY
    d.callback = 0;
}

void WinMedia::draw(Win& w) {
    if (!avi || drawing) return;
    const uint32_t frame = avi->frame_at(movie.position);
    if (frame == last_frame) return;
    drawing = true;
    if (avi->decode(frame)) {
        w.present_movie(window, avi->pixels(), avi->width(), avi->height(), x, y, width, height);
        last_frame = frame;
    }
    drawing = false;
}

void WinMedia::pump(Win& w) {
    if (drawing) return;
    if (!w._dsound_started && (wave_callback || cd_playing || playing)) w.mix_dsound_audio();
    if (wave_callback) {
        Guard g(w._dsound_mutex);
        for (uint32_t header : completed) w.push_msg({wave_callback, 0x3bd, 1, header, w.tick_ms()});
        completed.clear();
    }
    if (cd_playing && !w._cd_audio.playing() && !w._cd_audio.paused()) {
        cd_playing = false;
        cd.position = w._cd_audio.position();
        notify(w, cd, 1);
    }
    if (!playing || !avi) return;
    movie.position = std::min(movie_end, w.tick_ms() - movie_start);
    draw(w);
    if (movie.position >= movie_end) {
        playing = false;
        {
            Guard g(w._dsound_mutex);
            soundtrack.running = false;
        }
        notify(w, movie, 1);
    }
}

uint32_t WinMedia::command(Win& w, uint16_t id, uint16_t msg, uint32_t flags, uint32_t p) {
    pump(w);
    const CdImage* disc = w.cd_image();
    if (disc && disc->tracks.empty()) disc = nullptr;
    if (w._trace) fprintf(stderr, "win16: MCI id=%u msg=%x flags=%x params=%x\n", id, msg, flags, p);
    if (msg == kOpen) {
        const uint32_t need = (flags & 0x20000) ? 26u : (flags & 0x10000) ? 24u : 20u;
        if (!p || !w.gptr(p, need)) return kBadParam;
        const auto type = flags & 0x2000 ? lower(w.read_cstr(far_va(w, w.rd32(p+8)))) : "";
        const auto file = flags & 0x200 ? w.read_cstr(far_va(w, w.rd32(p+12))) : "";
        if (w._trace) fprintf(stderr, "win16: MCI open '%s' file '%s'\n", type.c_str(), file.c_str());
        if (type == "cdaudio" || ((flags & 0x1000) && w.rd16(p+8) == 516)) {
            if (!disc) return kNotReady;
            if (!cd.id) {
                cd.id = 1;
                cd.format = kMsf;
                cd.position = disc->tracks.front().start_lba;
            }
            id = cd.id;
        } else if (type == "avivideo" || type == "digitalvideo" || (type.empty() && !file.empty())) {
            // A type-only open probes the installed driver. It can remain open
            // while the application opens a second device with an AVI file.
            if (!(flags & 0x200)) {
                avi_probe = 3;
                w.wr16(p+4, avi_probe);
                return 0;
            }
            if (movie.id) return 263;
            auto clip = std::make_unique<Avi>();
            std::vector<uint8_t> bytes;
            if (!w.win_read_file(file, bytes, 128 * 1024 * 1024)) return 275;
            if (!clip->open(std::move(bytes))) return 296;
            avi = std::move(clip);
            id = movie.id = 2;
            movie.format = kFrames;
            x = y = width = height = 0;
            last_frame = ~0u;
            Win::HandleObj ho;
            ho.kind = Win::HandleKind::kWindow;
            ho.wnd = std::make_unique<Win::WinWnd>();
            ho.wnd->class_name = "MCIAVI";
            ho.wnd->wndproc = w._win16_def_wndproc;
            ho.wnd->w = avi->width();
            ho.wnd->h = avi->height();
            if (flags & 0x10000) ho.wnd->style = w.rd32(p+20);
            if (flags & 0x20000) ho.wnd->parent = w.rd16(p+24);
            if (!ho.wnd->parent) {
                ho.wnd->x = (int(w._win16_width) - ho.wnd->w) / 2;
                ho.wnd->y = (int(w._win16_height) - ho.wnd->h) / 2;
            }
            window = child = w.alloc_handle(std::move(ho));
        } else return kUnsupported;
        w.wr16(p + 4, id);
        if (flags & 0x400) (id == 1 ? cd : movie).alias = lower(w.read_cstr(far_va(w, w.rd32(p+16))));
    }
    if (avi_probe && id == avi_probe) {
        if (msg != kClose) return kNotReady;
        avi_probe = 0;
        return 0;
    }
    if (id == 0xffff && (msg == kClose || msg == kStop)) {
        if (msg == kClose) avi_probe = 0;
        if (movie.id) command(w, movie.id, msg, 0, 0);
        if (cd.id) command(w, cd.id, msg, 0, 0);
        return 0;
    }
    if (!id || (id != cd.id && id != movie.id)) return kNoDevice;
    const bool audio = id == cd.id;
    if (audio && !disc) return kNotReady;
    Device& d = audio ? cd : movie;
    const uint16_t cb = (flags & kNotify) && p ? w.rd16(p) : 0;
    const auto track = [&](uint32_t n) -> const CueTrack* {
        if (disc) for (const auto& t : disc->tracks) if (t.number == n) return &t;
        return nullptr;
    };
    const auto containing = [&](uint32_t lba) -> const CueTrack& {
        for (auto it = disc->tracks.rbegin(); it != disc->tracks.rend(); ++it)
            if (lba >= it->start_lba) return *it;
        return disc->tracks.front();
    };
    const uint32_t end = audio ? disc->tracks.back().start_lba + disc->tracks.back().length_lba : avi->duration_ms();
    const auto encode = [&](uint32_t pos, bool length) -> uint32_t {
        if (!audio) return d.format == kFrames ? (length ? avi->frames() : avi->frame_at(pos)) : pos;
        if (d.format == kMs) return uint64_t{pos} * 1000 / 75;
        if (d.format == kTmsf && !length) {
            const auto& t = containing(pos);
            return t.number | (msf(pos - t.start_lba) << 8);
        }
        return msf(pos);
    };
    const auto decode = [&](uint32_t value) -> uint32_t {
        if (!audio) return d.format == kFrames ? avi->frame_ms(std::min(value, avi->frames())) : value;
        if (d.format == kMs) return uint64_t{value} * 75 / 1000;
        if (d.format == kTmsf) {
            const CueTrack* t = track(value & 255);
            return t ? t->start_lba + sectors(value >> 8) : ~0u;
        }
        return sectors(value);
    };
    auto& drive = w._cd_audio;
    if (audio && (drive.playing() || drive.paused())) d.position = drive.position();
    switch (msg) {
    case kOpen: break;
    case kClose:
    case kStop:
        if (audio) {
            drive.stop();
            cd_playing = false;
        } else {
            playing = paused = false;
            Guard g(w._dsound_mutex);
            soundtrack.running = false;
        }
        notify(w, d, 4);
        if (msg == kClose) {
            if (!audio) {
                if (child) w.close_handle(child);
                child = window = 0;
                avi.reset();
            }
            d = {};
        }
        break;
    case kSet:
        if (flags & 0x400) {
            if (!p || !w.gptr(p, 8)) return kBadParam;
            const uint32_t fmt = w.rd32(p+4);
            if (fmt != kMs && !(audio ? fmt == kMsf || fmt == kTmsf : fmt == kFrames)) return kUnsupported;
            d.format = fmt;
        }
        break;
    case kSeek: {
        if (!(flags & 0x300) && (!p || !w.gptr(p, 8))) return kBadParam;
        const uint32_t pos = flags & 0x100 ? 0 : flags & 0x200 ? end : decode(w.rd32(p+4));
        if (pos > end) return 282;
        notify(w, d, 4);
        d.position = pos;
        if (audio) {
            drive.stop();
            cd_playing = false;
        } else {
            playing = paused = false;
            {
                Guard g(w._dsound_mutex);
                soundtrack.running = false;
            }
            draw(w);
        }
        break;
    }
    case kPlay: {
        if ((flags & kTo) && (!p || !w.gptr(p, 12))) return kBadParam;
        if ((flags & kFrom) && (!p || !w.gptr(p, 8))) return kBadParam;
        uint32_t start = flags & kFrom ? decode(w.rd32(p+4)) : d.position;
        const uint32_t stop = flags & kTo ? decode(w.rd32(p+8)) : end;
        if (audio && start < end && !containing(start).audio) {
            for (const auto& t : disc->tracks)
                if (t.audio && t.start_lba >= start) { start = t.start_lba; break; }
        }
        if (start >= stop || stop > end) return 282;
        notify(w, d, 4);
        d.callback = cb;
        d.position = start;
        if (audio) {
            if (w._trace) fprintf(stderr, "win16: MCI CD play track=%u from=%u to=%u\n", containing(start).number, start, stop);
            drive.play(*disc, start, stop);
            cd_playing = true;
        } else {
            movie_end = stop;
            movie_start = w.tick_ms() - start;
            playing = true;
            paused = false;
            draw(w);
            Guard g(w._dsound_mutex);
            soundtrack.rate = avi->rate();
            soundtrack.channels = avi->channels();
            soundtrack.bytes = 1;
            soundtrack.cursor = uint64_t{start} * soundtrack.rate * 44100 / 1000;
            soundtrack.running = !avi->pcm().empty() && soundtrack.rate && soundtrack.channels;
        }
        wake(w);
        while ((flags & kWait) && (audio ? drive.playing() : playing)) {
            wait_tick();
            w.mix_dsound_audio();
            w.pump_window_events();
            pump(w);
        }
        return 0;
    }
    case kPause:
        if (audio) drive.pause();
        else if (playing) {
            playing = false;
            paused = true;
            Guard g(w._dsound_mutex);
            soundtrack.running = false;
        }
        break;
    case kResume:
        if (audio) drive.resume();
        else if (paused) {
            movie_start = w.tick_ms() - movie.position;
            playing = true;
            paused = false;
            Guard g(w._dsound_mutex);
            soundtrack.running = !avi->pcm().empty() && soundtrack.rate && soundtrack.channels;
        }
        wake(w);
        break;
    case kCaps: {
        if (!p || !w.gptr(p, 12)) return kBadParam;
        const uint32_t item = w.rd32(p+8);
        uint32_t result = 0;
        if (item == 2) result = !audio;
        if (item == 3) result = audio || !avi->pcm().empty();
        if (item == 4) result = audio ? 516 : 520;
        if (item == 5 || item == 6) result = !audio;
        if (item == 7) result = audio;
        if (item == 8) result = 1;
        w.wr32(p+4, result);
        break;
    }
    case kStatus: {
        if (!p || !w.gptr(p, (flags & kTrack) && audio ? 16u : 12u)) return kBadParam;
        const uint32_t item = w.rd32(p+8);
        const CueTrack* t = (flags & kTrack) && audio ? track(w.rd32(p+12)) : nullptr;
        if ((flags & kTrack) && audio && !t) return 282;
        uint32_t result = 0;
        switch (item) {
        case 1: result = encode(t ? t->length_lba : end, true); break;
        case 2: result = encode(t ? t->start_lba : flags & 0x200 ? 0 : d.position, false); break;
        case 3: result = audio ? disc->tracks.size() : 1; break;
        case 4: result = (audio ? drive.paused() : paused) ? 529 : (audio ? drive.playing() : playing) ? 526 : 525; break;
        case 5: case 7: result = 1; break;
        case 6: result = d.format; break;
        case 8: result = audio ? containing(d.position).number : 1; break;
        case 0x4001: result = audio ? ((t ? t->audio : containing(d.position).audio) ? 1088 : 1089) : window; break;
        case 0x4003: result = audio ? 0 : avi->rate(); break;
        case 0x4004: result = 0; break; // True-color DIB, no palette
        case 0x4014: result = audio || !avi->pcm().empty(); break;
        case 0x4018: result = !audio; break;
        default: return kUnsupported;
        }
        w.wr32(p+4, result);
        if (w._trace) fprintf(stderr, "win16: MCI status %x -> %x\n", item, result);
        break;
    }
    case kWindow:
        if (audio) return kUnsupported;
        if ((flags & 0x40000) && (!p || !w.gptr(p, 10))) return kBadParam;
        if ((flags & 0x10000) && (!p || !w.gptr(p, 6))) return kBadParam;
        if (flags & 0x10000) window = w.rd16(p+4) ? w.rd16(p+4) : child;
        if (auto* o = w.get_handle(window, Win::HandleKind::kWindow); o && o->wnd && (flags & 0x40000)) o->wnd->visible = w.rd16(p+8) != 0;
        break;
    case kPut:
        if (audio || !p || !w.gptr(p, 12)) return kBadParam;
        if (flags & 0x10000) {
            x = static_cast<int16_t>(w.rd16(p+4));
            y = static_cast<int16_t>(w.rd16(p+6));
            width = static_cast<int16_t>(w.rd16(p+8)) - x;
            height = static_cast<int16_t>(w.rd16(p+10)) - y;
            if (width <= 0 || height <= 0) return kBadParam;
            if ((flags & 0x200000) && child == window) { // MCI_DGV_PUT_WINDOW
                if (auto* o = w.get_handle(child, Win::HandleKind::kWindow); o && o->wnd) {
                    o->wnd->x = x;
                    o->wnd->y = y;
                    o->wnd->w = width;
                    o->wnd->h = height;
                    x = y = 0;
                }
            }
            last_frame = ~0u;
        }
        break;
    case kWhere:
        if (audio || !p || !w.gptr(p, 12)) return kBadParam;
        w.wr32(p+4, 0);
        w.wr16(p+8, avi->width());
        w.wr16(p+10, avi->height());
        break;
    case 0x840: // MCI_REALIZE
    case 0x876: // MCI_SETVIDEO (palette)
        if (audio) return kUnsupported;
        break;
    default: return kUnsupported;
    }
    if (cb) w.push_msg({cb, 0x3b9, 1, id, w.tick_ms()});
    return 0;
}

void WinMedia::wave_done(uint32_t header) {
    for (auto i = pending.begin(); i != pending.end(); ++i) {
        if (i->va != header) continue;
        if (wave_callback) completed.push_back(i->farptr);
        pending.erase(i);
        break;
    }
}

uint32_t WinMedia::wave(Win& w, uint16_t ord, uint32_t args) {
    Args a{w, args};
    if (ord == 401) return 1;
    if (ord == 404) { // waveOutOpen
        const auto out = a.ptr();
        (void)a.word();
        const auto fmt = a.ptr(), callback = a.dword();
        (void)a.dword();
        const auto flags = a.dword();
        if (!fmt || !w.gptr(fmt, 16) || w.rd16(fmt) != 1) return 32;
        const uint32_t channels = w.rd16(fmt+2), rate = w.rd32(fmt+4), bits = w.rd16(fmt+14);
        if ((channels != 1 && channels != 2) || (bits != 8 && bits != 16) || rate < 4000 || rate > 96000) return 32;
        if (flags & 1) return 0; // WAVE_FORMAT_QUERY
        if (!out || !w.gptr(out, 2) || (flags & 0x70000) > 0x10000) return 11;
        Guard g(w._dsound_mutex);
        if (w._wave_rate) return 4;
        w._wave_rate = rate;
        w._wave_channels = channels;
        w._wave_bytes = bits / 8;
        wave_frames = 0;
        traced_second = ~0u;
        wave_callback = flags & 0x10000 ? callback : 0;
        w.wr16(out, 1);
        if (wave_callback) w.push_msg({wave_callback, 0x3bb, 1, 0, w.tick_ms()});
        return 0;
    }
    const auto id = a.word();
    if (ord == 402 || ord == 403) {
        const uint32_t p = a.ptr(), n = a.word();
        if (!p || !w.gptr(p, n)) return 11;
        if (ord == 403) w.write_cstr(p, n, "Wave output error");
        else {
            if (n < 48) return 11;
            memset(w.gptr(p), 0, 48);
            w.write_cstr(p+6, 32, "vrtl PCM");
            w.wr32(p+38, 0xfff);
            w.wr16(p+42, 2);
        }
        return 0;
    }
    if (id != 1) return 5;
    // Polling guests can spend an entire movie in waveOutGetPosition,
    // without dispatching messages. Keep the fallback mixer moving when
    // the host could not start its audio thread.
    if (ord == 412 && !w._dsound_started) w.mix_dsound_audio();
    // Some players recycle headers based only on WHDR_DONE. Deliver any
    // outstanding MM_WOM_DONE notifications before the header is reused.
    if (wave_callback && (ord == 408 || ord == 405)) pump(w);
    {
        Guard g(w._dsound_mutex);
        if (!w._wave_rate) return 5;
        if (ord == 405) {
            if (!w._wave_queue.empty()) return 33;
            if (wave_callback) w.push_msg({wave_callback, 0x3bc, 1, 0, w.tick_ms()});
            wave_callback = 0;
            completed.clear();
            w._wave_rate = 0;
            w._wave_pos = 0;
            return 0;
        }
        if (ord == 411) {
            while (!w._wave_queue.empty()) w.wave_done();
            wave_frames = w._wave_pos = 0;
            return 0;
        }
        const auto fp = a.dword(), p = far_va(w, fp);
        const auto size = a.word();
        if (!p || !w.gptr(p, size)) return 11;
        if (ord == 412) {
            if (size < 6) return 11;
            if (w._trace && wave_frames / w._wave_rate != traced_second) {
                traced_second = wave_frames / w._wave_rate;
                fprintf(stderr, "win16: waveOutPosition %u s, %u frames, %u queued\n", traced_second,
                        static_cast<uint32_t>(wave_frames), static_cast<uint32_t>(w._wave_queue.size()));
            }
            const auto type = w.rd16(p);
            if (type == 2) w.wr32(p+2, wave_frames);
            else if (type == 4) w.wr32(p+2, wave_frames * w._wave_channels * w._wave_bytes);
            else {
                w.wr16(p, 1);
                w.wr32(p+2, wave_frames * 1000 / w._wave_rate);
            }
            return 0;
        }
        if (size < 32) return 11;
        const auto flags = w.rd32(p+16);
        if (flags & 16) return 33;
        if (ord == 406 || ord == 407) {
            w.wr32(p+16, ord == 406 ? flags | 2 : flags & ~2u);
            return 0;
        }
        if (ord != 408) return 8;
        if (!(flags & 2)) return 34;
        if (w._wave_queue.size() + completed.size() >= 256) return 7;
        const uint32_t ptr = far_va(w, w.rd32(p)), n = w.rd32(p+4);
        const uint32_t frames = n / (w._wave_channels * w._wave_bytes);
        if (!ptr || !frames || !w.gptr(ptr, n)) return 11;
        pending.push_back({p, fp});
        w._wave_queue.push_back({p, ptr, frames});
        w.wr32(p+16, (flags & ~1u) | 16u);
    }
    wake(w);
    return 0;
}

// Win16 MMIO uses a 66-byte MMIOINFO with segmented pointers. File
// streams refill a window; FOURCC_MEM streams are filled by the guest.
uint32_t WinMedia::mmio(Win& w, uint16_t ord, uint32_t args) {
    Args a{w, args};
    if (ord == 1210) {
        const auto name = a.ptr(), info = a.ptr(), flags = a.dword();
        if (info && !w.gptr(info, 44)) return 0;
        const bool memory = info && w.rd32(info+4) == 0x204d454d; // FOURCC_MEM
        if (!memory && ((flags & 3) || !name)) return 0;
        const uint32_t requested = info ? w.rd32(info+16) : 0;
        const uint32_t capacity = requested ? requested : 8192u;
        if (w._trace) fprintf(stderr, "win16: MMIO open %s capacity=%u flags=%x\n",
                              memory ? "memory" : w.read_cstr(name).c_str(), capacity, flags);
        if (capacity > 65536) return 0;
        size_t i = 0;
        while (i < streams.size() && streams[i].used) ++i;
        if (i == 16) return 0;
        if (i == streams.size()) streams.emplace_back();
        auto& s = streams[i];
        if (!memory && !w.win_read_file(w.read_cstr(name), s.data, 32 * 1024 * 1024)) {
            s.data.clear();
            return 0;
        }
        s.buffer = memory ? w.rd32(info+20) : 0;
        s.capacity = capacity;
        if (s.buffer && ((s.buffer & 65535) + capacity > 65536 || !far_va(w, s.buffer) || !w.gptr(far_va(w, s.buffer), capacity))) {
            s.data.clear();
            return 0;
        }
        if (!s.buffer && !s.owned) {
            const uint32_t va = w.vm_alloc(0, 65536);
            if (!va) { s.data.clear(); return 0; }
            const auto sel = w.win16_alloc_seg(va, 65535, false);
            if (!sel) {
                w.vm_free(va);
                s.data.clear();
                return 0;
            }
            s.owned = uint32_t{sel} << 16;
        }
        if (!s.buffer) s.buffer = s.owned;
        if (memory && s.buffer == s.owned) memset(w.gptr(far_va(w, s.buffer)), 0, capacity);
        s.memory = memory;
        s.used = true;
        s.next = s.pos = 0;
        return i + 1;
    }
    const uint32_t id = a.word();
    if (!id || id > streams.size() || !streams[id-1].used) return ord == 1212 || ord == 1214 ? ~0u : 5;
    auto& s = streams[id-1];
    const uint32_t n = s.memory ? s.capacity : s.data.size();
    const uint8_t* data = s.memory ? w.gptr(far_va(w, s.buffer), n) : s.data.data();
    if (s.memory && !data) return 5;
    if (ord == 1211) {
        s.used = false;
        s.data = {};
        return 0;
    }
    if (ord == 1214) {
        const int32_t off = a.dword();
        const auto whence = a.word();
        const int64_t pos = int64_t{off} + (whence == 2 ? n : whence == 1 ? s.pos : 0u);
        if (pos < 0 || pos > n || whence > 2) return ~0u;
        return s.next = s.pos = pos;
    }
    const auto p = a.ptr();
    if (ord == 1212) {
        const auto bytes = std::min(a.dword(), n - s.pos);
        if (!p || !w.gptr(p, bytes)) return ~0u;
        if (bytes) memmove(w.gptr(p), data+s.pos, bytes);
        s.pos += bytes;
        s.next = s.pos;
        return bytes;
    }
    if (ord == 1215 || ord == 1219) {
        if (!p || !w.gptr(p, 44)) return 11;
        // mmioGetInfo describes the current view. Only mmioAdvance may
        // consume a buffer, otherwise GetInfo followed by Advance loses
        // the first block of the data chunk.
        if (ord == 1219 && !s.memory) {
            if (s.next > s.pos) s.pos = s.next;
            const auto count = std::min(s.capacity, n - s.pos);
            auto* dst = w.gptr(far_va(w, s.buffer), count);
            if (!dst) return 11;
            if (count) memcpy(dst, data+s.pos, count);
            s.next = s.pos + count;
        }
        const auto bytes = s.next > s.pos ? s.next - s.pos : 0;
        w.wr32(p+16, s.capacity);
        w.wr32(p+20, s.buffer);
        w.wr32(p+24, s.buffer);
        // The one-past pointer on a full 64 KiB window uses the next
        // Win16 selector (__AHINCR = 8), not the selector's low bits.
        auto end_ptr = [&](uint32_t length) {
            const uint32_t off = (s.buffer & 0xffffu) + length;
            return off == 65536 ? (s.buffer & 0xffff0000u) + (8u << 16) : s.buffer + length;
        };
        w.wr32(p+28, end_ptr(bytes));
        w.wr32(p+32, end_ptr(s.capacity));
        w.wr32(p+36, s.pos);
        w.wr32(p+40, s.next);
        return 0;
    }
    if (!p || !w.gptr(p, 20)) return 11;
    if (ord == 1224) {
        const uint64_t end = uint64_t{w.rd32(p+12)} + w.rd32(p+4) + (w.rd32(p+4) & 1);
        if (end > n) return 265;
        s.next = s.pos = end;
        return 0;
    }
    if (ord != 1223) return 8;
    const uint32_t parent = a.ptr(), flags = a.word();
    const uint32_t wanted = flags & 32 ? kRiff : flags & 64 ? kList : w.rd32(p);
    uint32_t end = n;
    if (parent) {
        if (!w.gptr(parent, 20)) return 11;
        const uint64_t limit = uint64_t{w.rd32(parent+12)} + w.rd32(parent+4);
        if (limit < end) end = limit;
    }
    for (uint32_t pos = s.pos; pos <= end && end - pos >= 8;) {
        const auto* header = data + pos;
        const uint32_t tag = le32(header), size = le32(header+4);
        const bool group = tag == kRiff || tag == kList;
        if (size > end-pos-8 || (group && size < 4)) break;
        const uint32_t type = group ? le32(header+8) : 0;
        if (!(flags & 0x70) || (wanted == tag && (!(flags & 0x60) || type == w.rd32(p+8)))) {
            w.wr32(p, tag);
            w.wr32(p+4, size);
            w.wr32(p+8, type);
            w.wr32(p+12, pos+8);
            w.wr32(p+16, 0);
            s.next = s.pos = pos + (group ? 12 : 8);
            return 0;
        }
        pos += 8 + size + (size & 1);
    }
    return 265;
}

uint32_t WinMedia::dispatch(Win& w, uint16_t ord, uint32_t args) {
    Args a{w, args};
    if (ord == 2) {
        const auto src = a.ptr();
        return play_sound(w, src, a.word());
    }
    if (ord >= 401 && ord <= 412) return wave(w, ord, args);
    if (ord >= 1210 && ord <= 1224) return mmio(w, ord, args);
    if (ord == 701) {
        const uint16_t id = a.word(), msg = a.word();
        const uint32_t flags = a.dword(), p = a.ptr();
        const auto result = command(w, id, msg, flags, p);
        if (result && w._trace) fprintf(stderr, "win16: MCI msg=%x error=%u\n", msg, result);
        return result;
    }
    if (ord == 703) {
        const auto name = lower(w.read_cstr(a.ptr()));
        if (name.empty()) return 0;
        if (name == "cdaudio" || name == cd.alias) return cd.id;
        if (name == "avivideo" && avi_probe) return avi_probe;
        if (name == "avivideo" || name == movie.alias) return movie.id;
        return 0;
    }
    if (ord == 707 || ord == 708) {
        const auto id = a.word();
        if (!id || (id != cd.id && id != movie.id)) return 0;
        auto& dev = id == cd.id ? cd : movie;
        if (ord == 708) return dev.data;
        dev.data = a.dword();
        return 1;
    }
    return 0;
}

} // namespace vrtl
