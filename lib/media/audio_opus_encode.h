// Opus encoder: frames of 20 ms of the CELT layer, full band, at a constant rate (RFC 6716, section 5)
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The layout of the stream comes from the sources that the decoder uses, here is only what an encoder decides.

#pragma once

#include "media/audio_opus_bands.h"
#include "media/audio_opus_mdct.h"
#include "media/audio_opus_range.h"
#include "media/audio_opus_side.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media::opus::celt {

class CeltEncoder {
public:
    static constexpr int kFrame = kMaxFrame, kDelay = kOverlap; // samples at 48 kHz

    explicit CeltEncoder(int channels) : channels_(channels), window_(overlap_window()), long_(kMaxLm), short_(0) { reset(); }

    void reset() {
        for (Channel& c : state_) c = Channel{};
        first_ = true;
        coded_ = kBands;
        final_range_ = 0;
    }

    // State of the range coder after the last frame; the decoder has to have the same.
    uint32_t final_range() const { return final_range_; }

    // kFrame interleaved samples to a frame of this size (without the first byte of the packet); empty if it is too small
    std::vector<uint8_t> encode(const float* in, size_t bytes, int kbps) {
        bool silence = true;
        for (int c = 0; c < channels_; c++) {
            Channel& s = state_[c];
            std::copy_n(s.signal + kFrame, kOverlap, s.signal);
            for (int i = 0; i < kFrame; i++) {
                const float v = 32768 * std::clamp(in[i * channels_ + c], -1.f, 1.f);
                s.signal[kOverlap + i] = v - kPreemphasis * s.emphasis;
                s.emphasis = v;
            }
            for (const float v : s.signal) silence &= std::abs(v) < 1e-3f;
        }

        RangeEncoder coder(silence ? std::min<size_t>(bytes, 2) : bytes);
        coder.bit_logp(15, silence);
        if (silence) {
            for (Channel& s : state_) std::fill_n(s.energy, kBands, -28.f);
            return finish(coder);
        }
        const bool transient = is_transient();
        analyse(transient);

        coder.bit_logp(1, false); // no pitch filter
        coder.bit_logp(3, transient);
        float* const energy[2] = {state_[0].energy, state_[1].energy};
        const bool intra = first_ || intra_is_better();
        coder.bit_logp(3, intra);
        code_energy(coder, 0, kBands, kMaxLm, channels_, intra, energy, target_);

        int tf[kBands];
        code_resolution(coder, 0, kBands, kMaxLm, transient, tf);
        const int spread = coder.icdf(kSpreadIcdf, 5, transient ? int(kSpreadNormal) : spread_for_shape());

        Allocation a{};
        int boosts[kBands];
        want_boosts(boosts, coder.bits() << 3);
        const int trim = code_boosts(coder, a, 0, kBands, kMaxLm, channels_, boosts);
        // At low rates the high bands have one shape for both channels.
        a.intensity = channels_ == 2 ? std::clamp(12 + (kbps - 24) / 6, 4, kBands) : 0;
        a.dual = channels_ == 2 && channels_are_simpler();
        a.coded = coded_;
        const int all = coder.bits() << 3, left = all - coder.tell_frac() - 1;
        const int reserve = transient && left >= (kMaxLm + 2) << 3 ? 8 : 0;
        allocate(coder, a, 0, kBands, kMaxLm, channels_, trim, left - reserve);
        coded_ = a.coded;

        for (int b = 0; b < kBands; b++)
            for (int c = 0; c < channels_ && a.fine[b] > 0; c++) {
                const int steps = 1 << a.fine[b];
                const int q = std::clamp(int(std::floor((target_[c][b] - energy[c][b] + .5f) * float(steps))), 0, steps - 1);
                coder.raw(unsigned(a.fine[b]), uint32_t(q));
                energy[c][b] += (float(q) + .5f) / float(steps) - .5f;
            }

        float* const x[2] = {shape_[0], shape_[1]};
        uint8_t masks[2][kBands] = {};
        uint32_t seed = 0;
        bands_.run(coder, {0, kBands, kMaxLm, transient, spread, tf, all - reserve, false, level_}, a, channels_, x, masks, seed);
        if (reserve) coder.raw(1, 1); // noise into blocks that got nothing

        int spare = coder.bits() - coder.tell();
        for (int late = 0; late < 2; late++)
            for (int b = 0; b < kBands && spare >= channels_; b++) {
                if (a.fine[b] >= 8 || a.late[b] != bool(late)) continue;
                for (int c = 0; c < channels_; c++, spare--) {
                    const bool up = target_[c][b] >= energy[c][b];
                    coder.raw(1, up);
                    energy[c][b] += (up ? .5f : -.5f) / float(2 << a.fine[b]);
                }
            }
        first_ = false;
        return finish(coder);
    }

private:
    struct Channel {
        float signal[kOverlap + kFrame] = {}; // with pre-emphasis, from the overlap with the last frame on
        float energy[kBands] = {};            // as the decoder has it, log2
        float emphasis = 0;
    };

    std::vector<uint8_t> finish(RangeEncoder& coder) {
        final_range_ = coder.range();
        return coder.finish();
    }

    // An attack after something much quieter would be heard before its time: short blocks keep it in its place.
    bool is_transient() const {
        constexpr int kPart = 30, kParts = (kOverlap + kFrame) / kPart, kLook = 8; // 5 ms, a period of the lowest sounds
        for (int c = 0; c < channels_; c++) {
            float energy[kParts + 1] = {}; // summed up
            for (int i = 0; i < kParts; i++) {
                float e = 1;
                for (int j = 0; j < kPart; j++) e += state_[c].signal[i * kPart + j] * state_[c].signal[i * kPart + j];
                energy[i + 1] = energy[i] + e;
            }
            for (int i = kLook; i + 4 <= kParts; i++)
                if ((energy[i + 4] - energy[i]) * kLook > 64 * (energy[i] - energy[i - kLook])) return true;
        }
        return false;
    }

    // Spectrum, amplitude and shape of the bands
    void analyse(bool transient) {
        constexpr int kBlocks = 1 << kMaxLm;
        for (int c = 0; c < channels_; c++) {
            float* x = shape_[c];
            if (transient)
                for (int i = 0; i < kBlocks; i++)
                    short_.forward(state_[c].signal + i * kShortSize, x + i, kBlocks, window_.data());
            else long_.forward(state_[c].signal, x, 1, window_.data());
            for (int b = 0; b < kBands; b++) {
                const int from = kEdges[b] * kBlocks, to = kEdges[b + 1] * kBlocks;
                float e = 1e-15f;
                for (int i = from; i < to; i++) e += x[i] * x[i];
                level_[c][b] = std::sqrt(e);
                target_[c][b] = std::clamp(std::log2(level_[c][b]) - kMeanEnergy[b], -28.f, 32.f);
                for (int i = from; i < to; i++) x[i] /= level_[c][b];
            }
        }
    }

    // Whether the energies are nearer to those of the band below alone than to the last frame
    bool intra_is_better() const {
        float with_frame = 0, alone = 0;
        for (int c = 0; c < channels_; c++)
            for (int b = 0; b < kBands; b++) {
                const float below = b ? target_[c][b - 1] : 0, e = target_[c][b];
                const float last = std::max(-9.f, state_[c].energy[b]), last_below = b ? std::max(-9.f, state_[c].energy[b - 1]) : 0;
                with_frame += std::abs(e - kPredFrame[kMaxLm] * last - (1 - kPredBand[kMaxLm]) * (below - kPredFrame[kMaxLm] * last_below));
                alone += std::abs(e - (1 - kPredBandIntra) * below);
            }
        return alone < with_frame;
    }

    // A band that stands out of those around it needs as many bits more per coefficient as it is louder, in log2.
    void want_boosts(int* boosts, int bits) const {
        int sum = 0;
        for (int b = 0; b < kBands; b++) {
            float most = 0;
            for (int c = 0; c < channels_; c++) {
                float around = 0;
                int count = 0;
                for (int i = std::max(0, b - 3); i <= std::min(kBands - 1, b + 3); i++)
                    if (i != b) around += std::max(target_[c][i], -3.f), count++;
                most = std::max(most, target_[c][b] - around / float(count) - 1);
            }
            boosts[b] = int(std::min(most, 4.f) * .75f * float(channels_ * width(b) << kMaxLm << 3));
            sum += boosts[b];
        }
        const int limit = int(float(bits) * .4f);
        if (sum > limit)
            for (int b = 0; b < kBands; b++) boosts[b] = int(int64_t(boosts[b]) * limit / sum);
    }

    // Single lines must not be spread over their band.
    int spread_for_shape() const {
        float sum = 0;
        int count = 0;
        for (int c = 0; c < channels_; c++)
            for (int b = 0; b < kBands; b++) {
                const int n = width(b) << kMaxLm;
                if (n <= 8 || target_[c][b] < -6) continue;
                float magnitude = 0;
                for (int i = 0; i < n; i++) magnitude += std::abs(shape_[c][(kEdges[b] << kMaxLm) + i]);
                sum += magnitude * magnitude / float(n); // 2 / pi for noise, 1 / n for one line
                count++;
            }
        const float flat = count ? sum / float(count) : 1;
        return flat > .5f ? kSpreadNormal : flat > .3f ? kSpreadLight : kSpreadNone;
    }

    // Left and right against middle and side: what has the smaller sum of magnitudes takes fewer bits.
    bool channels_are_simpler() const {
        float apart = 0, together = 0;
        for (int i = 0; i < kEdges[13] << kMaxLm; i++) {
            const float l = shape_[0][i], r = shape_[1][i];
            apart += std::abs(l) + std::abs(r);
            together += .70710678f * (std::abs(l + r) + std::abs(l - r));
        }
        return apart < .95f * together;
    }

    int channels_;
    std::vector<float> window_;
    Mdct long_, short_;
    Channel state_[2];
    float shape_[2][kMaxFrame] = {}, level_[2][kBands] = {}, target_[2][kBands] = {};
    BandCoder<RangeEncoder> bands_;
    bool first_ = true;
    int coded_ = kBands;
    uint32_t final_range_ = 0;
};

} // namespace media::opus::celt
