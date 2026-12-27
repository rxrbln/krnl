// midplay: Standard MIDI File (.mid) and OPL3 stream player via libsndsynth plugin or HW /dev/snd/midi
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/audio.h"
#include "common/pcm_stream.h"
#include "libc/fcntl.h"
#include "libc/internal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include "snd/synth_plugin.h"

namespace {

constexpr char kPcmPath[] = "/dev/snd/pcmC0D0p";
constexpr char kMidiPath[] = "/dev/snd/midi";

bool pcm_push(abi::IoRing& ring, usr::PcmStream& pcm, const int16_t* samples, size_t frames) {
    const uint8_t* src = reinterpret_cast<const uint8_t*>(samples);
    size_t left = frames * 4u;
    int stalls = 0;
    while (left) {
        uint32_t n = left > 16384u ? 16384u : static_cast<uint32_t>(left);
        uint8_t* dst = pcm.room(n);
        if (!dst) return false;
        if (!n) {
            if (++stalls > 40) return false;
            pcm.wait(ring, 50);
            continue;
        }
        stalls = 0;
        memcpy(dst, src, n);
        if (!pcm.commit(ring, n)) return false;
        src += n;
        left -= n;
    }
    return true;
}

bool render_opl_stream(uint32_t rate, bool quiet) {
    const KrnlSynthOps* ops = krnl_load_synth_plugin();
    if (!ops) return fprintf(stderr, "midplay: libsndsynth plugin unavailable\n"), false;
    void* synth = ops->opl3_create(rate);
    if (!synth) return fprintf(stderr, "midplay: failed to create OPL3 synth\n"), false;

    abi::IoRing& ring = krnl_libc::ring();
    usr::PcmStream pcm{};
    if (const int32_t err = pcm.open(ring, kPcmPath, {rate, 2, 16}); err < 0) {
        ops->opl3_destroy(synth);
        return fprintf(stderr, "midplay: cannot open %s (%d)\n", kPcmPath, err), false;
    }
    if (!quiet) fprintf(stderr, "chip=libsndsynth-opl3 rate=%u\n", rate);

    bool have_origin = false;
    uint32_t origin_us = 0;
    uint64_t rendered_frames = 0;
    int16_t buf[512 * 2];

    auto render_frames = [&](uint64_t count) -> bool {
        while (count) {
            const size_t n = count > 512u ? 512u : static_cast<size_t>(count);
            ops->opl3_render(synth, buf, n);
            if (!pcm_push(ring, pcm, buf, n)) return false;
            count -= n;
            rendered_frames += n;
        }
        return true;
    };

    abi::OplWrite rec[128];
    uint8_t partial[sizeof(abi::OplWrite)];
    size_t partial_len = 0;
    bool ok = true;
    while (ok) {
        const ssize_t r = read(0, reinterpret_cast<uint8_t*>(rec) + partial_len, sizeof(rec) - partial_len);
        if (r <= 0) break;
        const size_t total = partial_len + static_cast<size_t>(r);
        const size_t count = total / sizeof(abi::OplWrite);
        const size_t rem = total % sizeof(abi::OplWrite);
        if (rem) memcpy(partial, reinterpret_cast<const uint8_t*>(rec) + count * sizeof(abi::OplWrite), rem);

        for (size_t i = 0; i < count && ok; ++i) {
            const abi::OplWrite& w = rec[i];
            if (!have_origin) origin_us = w.at_us, have_origin = true;
            const uint32_t dt_us = static_cast<uint32_t>(w.at_us - origin_us);
            const uint64_t target = (static_cast<uint64_t>(dt_us) * rate) / 1000000ULL;
            if (target > rendered_frames) {
                const uint64_t gap = target - rendered_frames;
                ok = render_frames(gap > rate ? rate : gap);
            }
            if (w.bank == abi::kOplLevel) ops->opl3_set_level(synth, w.reg, w.value);
            else if (w.bank < 2u) ops->opl3_write(synth, w.bank, w.reg, w.value);
        }
        partial_len = rem;
        if (rem) memcpy(rec, partial, rem);
    }

    // Drain short release tail (up to 0.5s) until silent.
    for (uint32_t tail = 0; ok && tail < rate / 2u && !ops->opl3_silent(synth); tail += 512u)
        ok = render_frames(512u);

    pcm.close(ring);
    ops->opl3_destroy(synth);
    return ok;
}

uint16_t rd_be16(const uint8_t* p) { return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]); }
uint32_t rd_be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | p[3];
}

uint32_t rd_vlq(const uint8_t* p, size_t& at, size_t end) {
    uint32_t v = 0;
    for (int i = 0; i < 4 && at < end; ++i) {
        const uint8_t b = p[at++];
        v = (v << 7) | (b & 0x7Fu);
        if (!(b & 0x80u)) break;
    }
    return v;
}

struct TrackState {
    const uint8_t* data = nullptr;
    size_t pos = 0, end = 0;
    uint64_t next_tick = 0;
    uint8_t running = 0;
    bool done = true;
};

bool play_midi_file(const char* path, const char* sf2_path, uint32_t rate, bool force_sw) {
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return fprintf(stderr, "midplay: cannot open %s\n", path), false;
    size_t cap = 65536, len = 0;
    uint8_t* data = static_cast<uint8_t*>(malloc(cap));
    if (!data) return close(fd), fprintf(stderr, "midplay: out of memory\n"), false;
    for (;;) {
        if (len == cap) {
            cap *= 2u;
            uint8_t* grown = static_cast<uint8_t*>(realloc(data, cap));
            if (!grown) return free(data), close(fd), fprintf(stderr, "midplay: out of memory\n"), false;
            data = grown;
        }
        const ssize_t r = read(fd, data + len, cap - len);
        if (r <= 0) break;
        len += static_cast<size_t>(r);
    }
    close(fd);

    if (len < 14 || memcmp(data, "MThd", 4) != 0 || rd_be32(data + 4) < 6) {
        free(data);
        return fprintf(stderr, "midplay: %s is not a Standard MIDI File\n", path), false;
    }
    const uint32_t hdr_len = rd_be32(data + 4);
    const uint16_t ntracks = rd_be16(data + 10);
    const uint16_t div = rd_be16(data + 12);
    if (!ntracks || (div & 0x8000u) || !div) {
        free(data);
        return fprintf(stderr, "midplay: unsupported MIDI header in %s\n", path), false;
    }

    constexpr size_t kMaxTracks = 64;
    TrackState tracks[kMaxTracks]{};
    size_t tcount = 0;
    size_t off = 8u + hdr_len;
    while (off + 8u <= len && tcount < kMaxTracks && tcount < ntracks) {
        const uint32_t clen = rd_be32(data + off + 4u);
        if (off + 8u + clen > len) break;
        if (memcmp(data + off, "MTrk", 4) == 0) {
            TrackState& t = tracks[tcount++];
            t.data = data + off + 8u;
            t.pos = 0;
            t.end = clen;
            t.done = clen == 0;
            if (!t.done) t.next_tick = rd_vlq(t.data, t.pos, t.end);
        }
        off += 8u + clen;
    }
    if (!tcount) return free(data), fprintf(stderr, "midplay: no tracks in %s\n", path), false;

    int hw_fd = (!force_sw && !sf2_path) ? open(kMidiPath, O_WRONLY) : -1;
    const KrnlSynthOps* ops = nullptr;
    void* bank = nullptr;
    void* synth = nullptr;
    abi::IoRing& ring = krnl_libc::ring();
    usr::PcmStream pcm{};

    if (hw_fd < 0) {
        ops = krnl_load_synth_plugin();
        if (!ops) return free(data), fprintf(stderr, "midplay: libsndsynth plugin unavailable\n"), false;
        bank = ops->sf2_load(sf2_path);
        synth = ops->midi_create(rate, bank);
        if (!synth) {
            if (bank) ops->sf2_free(bank);
            free(data);
            return fprintf(stderr, "midplay: failed to create MIDI synth\n"), false;
        }
        if (const int32_t err = pcm.open(ring, kPcmPath, {rate, 2, 16}); err < 0) {
            ops->midi_destroy(synth);
            if (bank) ops->sf2_free(bank);
            free(data);
            return fprintf(stderr, "midplay: cannot open %s (%d)\n", kPcmPath, err), false;
        }
        printf("midplay: %s (%s, %u Hz, %u tracks)\n", path, bank ? "libsndsynth-sf2" : "libsndsynth-opl3", rate,
               static_cast<unsigned>(tcount));
    } else {
        printf("midplay: %s (hw %s, %u tracks)\n", path, kMidiPath, static_cast<unsigned>(tcount));
    }

    uint32_t tempo_us = 500000u; // 120 BPM default
    uint64_t cur_tick = 0;
    uint64_t frac_us = 0;
    int16_t buf[512 * 2];
    bool ok = true;

    auto send_byte = [&](uint8_t b) {
        if (hw_fd >= 0) (void)write(hw_fd, &b, 1);
        else ops->midi_write(synth, b);
    };
    auto advance_us = [&](uint64_t us) -> bool {
        if (!us) return true;
        if (hw_fd >= 0) {
            usleep(static_cast<useconds_t>(us > 1000000ULL ? 1000000ULL : us));
            return true;
        }
        uint64_t frames = ((us * rate) + frac_us) / 1000000ULL;
        frac_us = ((us * rate) + frac_us) % 1000000ULL;
        while (frames) {
            const size_t n = frames > 512u ? 512u : static_cast<size_t>(frames);
            ops->midi_render(synth, buf, n);
            if (!pcm_push(ring, pcm, buf, n)) return false;
            frames -= n;
        }
        return true;
    };

    while (ok) {
        size_t best = tcount;
        for (size_t i = 0; i < tcount; ++i)
            if (!tracks[i].done && (best == tcount || tracks[i].next_tick < tracks[best].next_tick)) best = i;
        if (best == tcount) break;

        TrackState& t = tracks[best];
        if (t.next_tick > cur_tick) {
            const uint64_t dt_ticks = t.next_tick - cur_tick;
            const uint64_t dt_us = (dt_ticks * tempo_us) / div;
            ok = advance_us(dt_us);
            cur_tick = t.next_tick;
        }
        if (!ok || t.pos >= t.end) { t.done = true; continue; }

        uint8_t status = t.data[t.pos];
        if (status & 0x80u) {
            ++t.pos;
            if (status < 0xF0u) t.running = status;
        } else {
            status = t.running;
        }

        if (status == 0xFFu) {
            if (t.pos >= t.end) { t.done = true; continue; }
            const uint8_t meta = t.data[t.pos++];
            const uint32_t mlen = rd_vlq(t.data, t.pos, t.end);
            if (meta == 0x2Fu) { t.done = true; continue; }
            if (meta == 0x51u && mlen == 3u && t.pos + 3u <= t.end) {
                tempo_us = (static_cast<uint32_t>(t.data[t.pos]) << 16) |
                           (static_cast<uint32_t>(t.data[t.pos + 1u]) << 8) | t.data[t.pos + 2u];
                if (!tempo_us) tempo_us = 500000u;
            }
            t.pos = (t.pos + mlen <= t.end) ? t.pos + mlen : t.end;
        } else if (status == 0xF0u || status == 0xF7u) {
            const uint32_t slen = rd_vlq(t.data, t.pos, t.end);
            t.pos = (t.pos + slen <= t.end) ? t.pos + slen : t.end;
        } else if (status >= 0x80u && status < 0xF0u) {
            const uint8_t hi = status & 0xF0u;
            const size_t need = (hi == 0xC0u || hi == 0xD0u) ? 1u : 2u;
            if (t.pos + need <= t.end) {
                send_byte(status);
                for (size_t k = 0; k < need; ++k) send_byte(t.data[t.pos++]);
            } else {
                t.done = true;
                continue;
            }
        }
        if (t.pos < t.end) t.next_tick += rd_vlq(t.data, t.pos, t.end);
        else t.done = true;
    }

    if (hw_fd < 0) {
        for (uint32_t tail = 0; ok && tail < rate && !ops->midi_silent(synth); tail += 512u)
            ok = advance_us((512ULL * 1000000ULL) / rate);
        pcm.close(ring);
        ops->midi_destroy(synth);
        if (bank) ops->sf2_free(bank);
    } else {
        close(hw_fd);
    }
    free(data);
    return ok;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    bool opl_mode = false, quiet = false, force_sw = false;
    uint32_t rate = 44100u;
    const char* sf2_path = nullptr;
    int argi = 1;
    while (argi < argc && argv[argi][0] == '-') {
        if (strcmp(argv[argi], "--opl") == 0) opl_mode = true, ++argi;
        else if (strcmp(argv[argi], "-q") == 0) quiet = true, ++argi;
        else if (strcmp(argv[argi], "--sw") == 0) force_sw = true, ++argi;
        else if (strcmp(argv[argi], "--rate") == 0 && argi + 1 < argc) {
            rate = static_cast<uint32_t>(strtoul(argv[argi + 1], nullptr, 10));
            if (rate < 8000u || rate > 96000u) rate = 44100u;
            argi += 2;
        } else if (strcmp(argv[argi], "--sf2") == 0 && argi + 1 < argc) {
            sf2_path = argv[argi + 1];
            argi += 2;
        } else {
            fprintf(stderr, "usage: midplay [--sf2 FILE] [--rate HZ] [--sw] FILE.mid...\n"
                            "       midplay --opl [-q] [--rate HZ]\n");
            return 2;
        }
    }
    if (opl_mode) return render_opl_stream(rate, quiet) ? 0 : 1;
    if (argi >= argc) {
        fprintf(stderr, "usage: midplay [--sf2 FILE] [--rate HZ] [--sw] FILE.mid...\n");
        return 2;
    }
    bool ok = true;
    for (; argi < argc; ++argi)
        if (!play_midi_file(argv[argi], sf2_path, rate, force_sw)) ok = false;
    return ok ? 0 : 1;
}
