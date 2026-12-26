// Loadable OPL3 FM + General MIDI / SoundFont 2 synthesis plugin implementation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd/synth_plugin.h"

#include "common/mem.h"
#include "synth/midi_synth.h"
#include "synth/opl3.h"
#include "synth/sf2_synth.h"

namespace {

// Fixed-point (Q16) linear-interpolation resampler from Opl3Synth::kRate (49716 Hz) to arbitrary output rates.
// Keeps the inner mixing loop completely division-free while keeping native lookahead minimal (~1-2 samples).
struct Resampler {
    static constexpr size_t kBufFrames = 256;
    int16_t buf[kBufFrames * 2] = {};
    size_t pos = 0, avail = 0;
    uint32_t frac = 0;

    template <class RenderFn>
    void mix(int32_t* accum, size_t frames, uint32_t out_rate, int32_t g0, int32_t g1, bool unity, RenderFn&& render_fn) {
        if (!frames) return;
        if (!out_rate) out_rate = snd::Opl3Synth::kRate;
        const uint32_t step = static_cast<uint32_t>((uint64_t{snd::Opl3Synth::kRate} << 16) / out_rate);

        auto refill = [&](size_t rem_out) {
            const size_t rem = avail - pos;
            if (rem && pos) {
                for (size_t i = 0; i < rem * 2u; ++i) buf[i] = buf[pos * 2u + i];
            }
            pos = 0;
            avail = rem;
            const size_t need_total = static_cast<size_t>((uint64_t{rem_out} * step + frac) >> 16) + 2u;
            size_t want = kBufFrames - avail;
            if (need_total > avail && need_total - avail < want) want = need_total - avail;
            else if (need_total <= avail) want = 0;
            if (want) {
                render_fn(buf + avail * 2u, want);
                avail += want;
            }
        };

        for (size_t i = 0; i < frames; ++i) {
            if (avail - pos < 2u) refill(frames - i);
            const int16_t* const s0 = buf + pos * 2u;
            const int16_t* const s1 = s0 + 2;
            const int32_t f = static_cast<int32_t>(frac);
            int32_t l = s0[0] + (((static_cast<int32_t>(s1[0]) - s0[0]) * f) >> 16);
            int32_t r = s0[1] + (((static_cast<int32_t>(s1[1]) - s0[1]) * f) >> 16);
            if (!unity) {
                l = (l * g0) >> 16;
                r = (r * g1) >> 16;
            }
            accum[i * 2u] += l;
            accum[i * 2u + 1u] += r;
            frac += step;
            const uint32_t adv = frac >> 16;
            frac &= 0xFFFFu;
            pos += adv;
            while (pos >= avail && i + 1u < frames) {
                const size_t skip = pos - avail;
                pos = avail;
                refill(frames - i - 1u);
                if (skip < avail) {
                    pos = skip;
                    break;
                }
                pos = skip;
            }
            if (pos > avail && i + 1u == frames) {
                const size_t skip = pos - avail;
                pos = avail = 0;
                // Advance synth silently by any trailing whole native frames skipped past the buffer
                size_t left = skip;
                while (left) {
                    const size_t n = left < kBufFrames ? left : kBufFrames;
                    render_fn(buf, n);
                    left -= n;
                }
            }
        }
    }
};

struct Opl3Handle {
    snd::Opl3Synth synth{};
    Resampler resamp{};
    uint32_t out_rate = snd::Opl3Synth::kRate;
    uint8_t level[2] = {255, 255};
};

struct MidiHandle {
    explicit MidiHandle(uint32_t rate, const snd::Sf2Bank* bank) : synth(bank), out_rate(rate ? rate : snd::Opl3Synth::kRate) {}
    snd::MidiSynth synth;
    Resampler resamp{};
    uint32_t out_rate;
};

int16_t clamp_i16(int32_t v) { return static_cast<int16_t>(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }

void* opl3_create(uint32_t out_rate) {
    Opl3Handle* const h = usr::make<Opl3Handle>();
    if (!h) return nullptr;
    h->out_rate = out_rate ? out_rate : snd::Opl3Synth::kRate;
    return h;
}

void opl3_destroy(void* p) { usr::destroy(static_cast<Opl3Handle*>(p)); }

void opl3_write(void* p, uint8_t bank, uint8_t reg, uint8_t value) {
    if (auto* h = static_cast<Opl3Handle*>(p)) h->synth.write(bank, reg, value);
}

void opl3_set_level(void* p, uint8_t left, uint8_t right) {
    if (auto* h = static_cast<Opl3Handle*>(p)) h->level[0] = left, h->level[1] = right;
}

void opl3_mix(void* p, int32_t* stereo_accum, size_t frames, uint32_t out_rate) {
    auto* const h = static_cast<Opl3Handle*>(p);
    if (!h || !stereo_accum || !frames) return;
    const uint32_t rate = out_rate ? out_rate : h->out_rate;
    const bool unity = h->level[0] == 255u && h->level[1] == 255u;
    const int32_t g0 = static_cast<int32_t>(h->level[0] * 257u), g1 = static_cast<int32_t>(h->level[1] * 257u);
    h->resamp.mix(stereo_accum, frames, rate, g0, g1, unity, [&](int16_t* dst, size_t n) { h->synth.render(dst, n); });
}

void opl3_render(void* p, int16_t* stereo_out, size_t frames) {
    auto* const h = static_cast<Opl3Handle*>(p);
    if (!h || !stereo_out || !frames) return;
    if (h->out_rate == snd::Opl3Synth::kRate && h->resamp.pos == h->resamp.avail && h->resamp.frac == 0) {
        h->synth.render(stereo_out, frames);
        if (h->level[0] == 255u && h->level[1] == 255u) return;
        const int32_t g0 = static_cast<int32_t>(h->level[0] * 257u), g1 = static_cast<int32_t>(h->level[1] * 257u);
        for (size_t i = 0; i < frames * 2u; i += 2u) {
            stereo_out[i] = static_cast<int16_t>((static_cast<int32_t>(stereo_out[i]) * g0) >> 16);
            stereo_out[i + 1u] = static_cast<int16_t>((static_cast<int32_t>(stereo_out[i + 1u]) * g1) >> 16);
        }
        return;
    }
    int32_t tmp[256 * 2];
    for (size_t done = 0; done < frames;) {
        const size_t n = frames - done < 256u ? frames - done : 256u;
        __builtin_memset(tmp, 0, n * 2u * sizeof(int32_t));
        opl3_mix(h, tmp, n, h->out_rate);
        for (size_t i = 0; i < n * 2u; ++i) stereo_out[done * 2u + i] = clamp_i16(tmp[i]);
        done += n;
    }
}

bool opl3_silent(const void* p) {
    const auto* const h = static_cast<const Opl3Handle*>(p);
    return !h || h->synth.silent();
}

void* sf2_load(const char* path) {
    auto* const bank = usr::make<snd::Sf2Bank>();
    if (!bank) return nullptr;
    const bool ok = (path && *path) ? bank->load(path) : bank->load_default();
    if (!ok) {
        usr::destroy(bank);
        return nullptr;
    }
    return bank;
}

void sf2_free(void* bank) { usr::destroy(static_cast<snd::Sf2Bank*>(bank)); }

void* midi_create(uint32_t out_rate, const void* sf2_bank) {
    return usr::make<MidiHandle>(out_rate, static_cast<const snd::Sf2Bank*>(sf2_bank));
}

void midi_destroy(void* p) { usr::destroy(static_cast<MidiHandle*>(p)); }

void midi_write(void* p, uint8_t byte) {
    if (auto* h = static_cast<MidiHandle*>(p)) h->synth.write(byte);
}

void midi_mix(void* p, int32_t* stereo_accum, size_t frames, uint32_t out_rate) {
    auto* const h = static_cast<MidiHandle*>(p);
    if (!h || !stereo_accum || !frames) return;
    const uint32_t rate = out_rate ? out_rate : h->out_rate;
    h->resamp.mix(stereo_accum, frames, rate, 65536, 65536, true, [&](int16_t* dst, size_t n) { h->synth.render(dst, n); });
}

void midi_render(void* p, int16_t* stereo_out, size_t frames) {
    auto* const h = static_cast<MidiHandle*>(p);
    if (!h || !stereo_out || !frames) return;
    if (h->out_rate == snd::Opl3Synth::kRate && h->resamp.pos == h->resamp.avail && h->resamp.frac == 0) {
        h->synth.render(stereo_out, frames);
        return;
    }
    int32_t tmp[256 * 2];
    for (size_t done = 0; done < frames;) {
        const size_t n = frames - done < 256u ? frames - done : 256u;
        __builtin_memset(tmp, 0, n * 2u * sizeof(int32_t));
        midi_mix(h, tmp, n, h->out_rate);
        for (size_t i = 0; i < n * 2u; ++i) stereo_out[done * 2u + i] = clamp_i16(tmp[i]);
        done += n;
    }
}

bool midi_silent(const void* p) {
    const auto* const h = static_cast<const MidiHandle*>(p);
    return !h || h->synth.silent();
}

const KrnlSynthOps kOps = {
    .abi_version = kKrnlSynthAbiVersion,
    .opl3_create = &opl3_create,
    .opl3_destroy = &opl3_destroy,
    .opl3_write = &opl3_write,
    .opl3_set_level = &opl3_set_level,
    .opl3_render = &opl3_render,
    .opl3_mix = &opl3_mix,
    .opl3_silent = &opl3_silent,
    .sf2_load = &sf2_load,
    .sf2_free = &sf2_free,
    .midi_create = &midi_create,
    .midi_destroy = &midi_destroy,
    .midi_write = &midi_write,
    .midi_render = &midi_render,
    .midi_mix = &midi_mix,
    .midi_silent = &midi_silent,
};

} // namespace

extern "C" const KrnlSynthOps* krnl_synth_plugin(void) { return &kOps; }
