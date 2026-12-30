// Freestanding System Audio DSP Pipeline for snd-srv:
// - Arbitrary-rate resampler (Linear, Catmull-Rom Cubic + AA, 16-tap Windowed-Sinc Polyphase)
// - RBJ Audio EQ Cookbook Parametric Biquad EQ (LowShelf, Peaking, HighShelf, LowPass, HighPass)
// - Per-stream gain/dB, stereo balance/pan, mute
// - Lookahead-free master soft limiter / soft clipper
// - Voice NLMS Acoustic Echo Canceller & Automatic Gain Control (AGC)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "common/pcm_convert.h"

namespace snd {

namespace dsp {

constexpr float kPi     = 3.14159265358979323846f;
constexpr float kTwoPi  = 6.28318530717958647692f;
constexpr float kHalfPi = 1.57079632679489661923f;

inline float fabs_f(float x) { return x < 0.0f ? -x : x; }

inline float clamp_f(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

// Freestanding trig (no libm): range reduction + degree-11 Horner polynomial, < 1e-7 error
inline float sin_f(float x) {
    constexpr float kInvTwoPi = 0.15915494309189533577f;
    const float kf = x * kInvTwoPi;
    const int32_t k = static_cast<int32_t>(kf >= 0.0f ? kf + 0.5f : kf - 0.5f);
    x -= static_cast<float>(k) * kTwoPi;
    if (x > kHalfPi) x = kPi - x;
    else if (x < -kHalfPi) x = -kPi - x;
    const float x2 = x * x;
    return x * (1.0f + x2 * (-1.66666667e-1f +
                       x2 * (8.33333333e-3f +
                       x2 * (-1.98412698e-4f +
                       x2 * (2.75573192e-6f +
                       x2 * (-2.50521084e-8f))))));
}

inline float cos_f(float x) {
    return sin_f(x + kHalfPi);
}

// Freestanding IEEE-754 Newton-Raphson square root
inline float sqrt_f(float x) {
    if (x <= 0.0f) return 0.0f;
    uint32_t bits = 0;
    __builtin_memcpy(&bits, &x, sizeof(bits));
    bits = (bits >> 1) + 0x1FC00000u;
    float y = 0.0f;
    __builtin_memcpy(&y, &bits, sizeof(y));
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    return y;
}

// Freestanding 2^x via IEEE-754 exponent + Taylor series on [0, 1)
inline float exp2_f(float x) {
    x = clamp_f(x, -126.0f, 126.0f);
    int32_t xi = static_cast<int32_t>(x);
    if (x < static_cast<float>(xi)) --xi;
    const float f = x - static_cast<float>(xi);
    // 2^f = exp(f * ln(2))
    const float u = f * 0.6931471805599453f;
    const float poly = 1.0f + u * (1.0f + u * (0.5f + u * (1.66666667e-1f +
                       u * (4.16666667e-2f + u * (8.33333333e-3f + u * 1.38888889e-3f)))));
    const uint32_t eb = static_cast<uint32_t>(xi + 127) << 23;
    float scale = 1.0f;
    __builtin_memcpy(&scale, &eb, sizeof(scale));
    return scale * poly;
}

inline float exp_f(float x) {
    return exp2_f(x * 1.4426950408889634f);
}

inline float db_to_linear(float db) {
    // 10^(db/20) = 2^(db * log2(10) / 20)
    return exp2_f(db * 0.16609640474436812f);
}

inline float tanh_f(float x) {
    if (x > 8.0f) return 1.0f;
    if (x < -8.0f) return -1.0f;
    if (fabs_f(x) < 1e-4f) return x;
    const float e2x = exp_f(2.0f * x);
    return (e2x - 1.0f) / (e2x + 1.0f);
}

inline float flush_denormal(float x) {
    return fabs_f(x) < 1e-20f ? 0.0f : x;
}

} // namespace dsp

// --- Parametric Biquad Filter (RBJ Audio EQ Cookbook) ---

enum class BiquadType : uint8_t {
    kBypass    = 0,
    kLowShelf  = 1,
    kPeaking   = 2,
    kHighShelf = 3,
    kLowPass   = 4,
    kHighPass  = 5,
};

inline const char* biquad_type_name(BiquadType t) {
    switch (t) {
        case BiquadType::kBypass:    return "off";
        case BiquadType::kLowShelf:  return "lowshelf";
        case BiquadType::kPeaking:   return "peak";
        case BiquadType::kHighShelf: return "highshelf";
        case BiquadType::kLowPass:   return "lowpass";
        case BiquadType::kHighPass:  return "highpass";
    }
    return "off";
}

struct BiquadConfig {
    BiquadType type    = BiquadType::kBypass;
    float      freq_hz = 1000.0f;
    float      gain_db = 0.0f;
    float      q       = 0.70710678f;
};

class BiquadFilter {
public:
    static constexpr uint32_t kMaxCh = 8;

    void reset() {
        for (uint32_t c = 0; c < kMaxCh; ++c) {
            _z1[c] = 0.0f;
            _z2[c] = 0.0f;
        }
    }

    void configure(const BiquadConfig& cfg, float sample_rate) {
        _cfg = cfg;
        _sample_rate = sample_rate > 100.0f ? sample_rate : 48000.0f;
        recompute();
    }

    const BiquadConfig& config() const { return _cfg; }

    bool is_bypass() const {
        if (_cfg.type == BiquadType::kBypass) return true;
        if ((_cfg.type == BiquadType::kLowShelf || _cfg.type == BiquadType::kPeaking ||
             _cfg.type == BiquadType::kHighShelf) && dsp::fabs_f(_cfg.gain_db) < 0.01f) {
            return true;
        }
        return false;
    }

    float process_sample(uint32_t ch, float x) {
        if (is_bypass() || ch >= kMaxCh) return x;
        const float y = _b0 * x + _z1[ch];
        _z1[ch] = dsp::flush_denormal(_b1 * x - _a1 * y + _z2[ch]);
        _z2[ch] = dsp::flush_denormal(_b2 * x - _a2 * y);
        return y;
    }

    void process_interleaved(float* buf, size_t frames, uint32_t channels) {
        if (is_bypass() || !buf || channels == 0u) return;
        const uint32_t nch = channels < kMaxCh ? channels : kMaxCh;
        for (size_t f = 0; f < frames; ++f) {
            float* frame = buf + f * channels;
            for (uint32_t c = 0; c < nch; ++c) {
                const float x = frame[c];
                const float y = _b0 * x + _z1[c];
                _z1[c] = dsp::flush_denormal(_b1 * x - _a1 * y + _z2[c]);
                _z2[c] = dsp::flush_denormal(_b2 * x - _a2 * y);
                frame[c] = y;
            }
        }
    }

    // Normalized coefficients (exposed for testing/inspection)
    float b0() const { return _b0; }
    float b1() const { return _b1; }
    float b2() const { return _b2; }
    float a1() const { return _a1; }
    float a2() const { return _a2; }

private:
    void recompute() {
        if (is_bypass()) {
            _b0 = 1.0f; _b1 = 0.0f; _b2 = 0.0f;
            _a1 = 0.0f; _a2 = 0.0f;
            return;
        }
        const float fs = _sample_rate;
        const float f0 = dsp::clamp_f(_cfg.freq_hz, 10.0f, 0.48f * fs);
        const float q  = dsp::clamp_f(_cfg.q, 0.1f, 20.0f);
        const float g  = dsp::clamp_f(_cfg.gain_db, -24.0f, 24.0f);
        const float a  = dsp::db_to_linear(g * 0.5f); // 10^(gain_db / 40)
        const float w0 = dsp::kTwoPi * f0 / fs;
        const float cw = dsp::cos_f(w0);
        const float sw = dsp::sin_f(w0);
        const float alpha = sw / (2.0f * q);

        float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
        float a0 = 1.0f, a1 = 0.0f, a2 = 0.0f;

        switch (_cfg.type) {
            case BiquadType::kLowPass:
                b0 = (1.0f - cw) * 0.5f;
                b1 = 1.0f - cw;
                b2 = (1.0f - cw) * 0.5f;
                a0 = 1.0f + alpha;
                a1 = -2.0f * cw;
                a2 = 1.0f - alpha;
                break;

            case BiquadType::kHighPass:
                b0 = (1.0f + cw) * 0.5f;
                b1 = -(1.0f + cw);
                b2 = (1.0f + cw) * 0.5f;
                a0 = 1.0f + alpha;
                a1 = -2.0f * cw;
                a2 = 1.0f - alpha;
                break;

            case BiquadType::kPeaking:
                b0 = 1.0f + alpha * a;
                b1 = -2.0f * cw;
                b2 = 1.0f - alpha * a;
                a0 = 1.0f + alpha / a;
                a1 = -2.0f * cw;
                a2 = 1.0f - alpha / a;
                break;

            case BiquadType::kLowShelf: {
                const float sa = 2.0f * dsp::sqrt_f(a) * alpha;
                b0 = a * ((a + 1.0f) - (a - 1.0f) * cw + sa);
                b1 = 2.0f * a * ((a - 1.0f) - (a + 1.0f) * cw);
                b2 = a * ((a + 1.0f) - (a - 1.0f) * cw - sa);
                a0 = (a + 1.0f) + (a - 1.0f) * cw + sa;
                a1 = -2.0f * ((a - 1.0f) + (a + 1.0f) * cw);
                a2 = (a + 1.0f) + (a - 1.0f) * cw - sa;
                break;
            }

            case BiquadType::kHighShelf: {
                const float sa = 2.0f * dsp::sqrt_f(a) * alpha;
                b0 = a * ((a + 1.0f) + (a - 1.0f) * cw + sa);
                b1 = -2.0f * a * ((a - 1.0f) + (a + 1.0f) * cw);
                b2 = a * ((a + 1.0f) + (a - 1.0f) * cw - sa);
                a0 = (a + 1.0f) - (a - 1.0f) * cw + sa;
                a1 = 2.0f * ((a - 1.0f) - (a + 1.0f) * cw);
                a2 = (a + 1.0f) - (a - 1.0f) * cw - sa;
                break;
            }

            case BiquadType::kBypass:
                break;
        }

        const float inv_a0 = (dsp::fabs_f(a0) > 1e-12f) ? (1.0f / a0) : 1.0f;
        _b0 = b0 * inv_a0;
        _b1 = b1 * inv_a0;
        _b2 = b2 * inv_a0;
        _a1 = a1 * inv_a0;
        _a2 = a2 * inv_a0;
    }

    BiquadConfig _cfg{};
    float _sample_rate = 48000.0f;
    float _b0 = 1.0f, _b1 = 0.0f, _b2 = 0.0f;
    float _a1 = 0.0f, _a2 = 0.0f;
    float _z1[kMaxCh]{};
    float _z2[kMaxCh]{};
};

// Multi-band Parametric EQ (5 configurable bands: 3 default EQ bands + 2 optional HPF/LPF/extra)
class ParametricEq {
public:
    static constexpr size_t kMaxBands = 5;

    ParametricEq() { reset_defaults(48000.0f); }

    void reset_defaults(float sample_rate) {
        _sample_rate = sample_rate > 100.0f ? sample_rate : 48000.0f;
        _bands[0].configure({BiquadType::kLowShelf,  100.0f,  0.0f, 0.7071f}, _sample_rate);
        _bands[1].configure({BiquadType::kPeaking,   1000.0f, 0.0f, 1.0f},    _sample_rate);
        _bands[2].configure({BiquadType::kHighShelf, 8000.0f, 0.0f, 0.7071f}, _sample_rate);
        _bands[3].configure({BiquadType::kBypass,    40.0f,   0.0f, 0.7071f}, _sample_rate);
        _bands[4].configure({BiquadType::kBypass,    18000.0f,0.0f, 0.7071f}, _sample_rate);
        for (size_t i = 0; i < kMaxBands; ++i) _bands[i].reset();
    }

    void set_sample_rate(float sample_rate) {
        if (sample_rate < 100.0f || dsp::fabs_f(sample_rate - _sample_rate) < 0.5f) return;
        _sample_rate = sample_rate;
        for (size_t i = 0; i < kMaxBands; ++i) {
            _bands[i].configure(_bands[i].config(), _sample_rate);
        }
    }

    void set_enabled(bool on) { _enabled = on; }
    bool enabled() const { return _enabled; }

    bool set_band(size_t idx, const BiquadConfig& cfg) {
        if (idx >= kMaxBands) return false;
        _bands[idx].configure(cfg, _sample_rate);
        return true;
    }

    const BiquadConfig& band_config(size_t idx) const {
        return _bands[idx < kMaxBands ? idx : 0].config();
    }

    bool active() const {
        if (!_enabled) return false;
        for (size_t i = 0; i < kMaxBands; ++i) {
            if (!_bands[i].is_bypass()) return true;
        }
        return false;
    }

    void reset_state() {
        for (size_t i = 0; i < kMaxBands; ++i) _bands[i].reset();
    }

    void process_interleaved(float* buf, size_t frames, uint32_t channels) {
        if (!_enabled) return;
        for (size_t i = 0; i < kMaxBands; ++i) {
            _bands[i].process_interleaved(buf, frames, channels);
        }
    }

private:
    BiquadFilter _bands[kMaxBands]{};
    float _sample_rate = 48000.0f;
    bool  _enabled = true;
};

// --- Lookahead-Free Master Soft Limiter & Soft Clipper ---

class SoftLimiter {
public:
    void configure(float sample_rate, float threshold_db = -1.5f, float ceiling_db = -0.15f,
                   float attack_ms = 0.5f, float release_ms = 50.0f) {
        _sample_rate = sample_rate > 100.0f ? sample_rate : 48000.0f;
        _threshold_db = dsp::clamp_f(threshold_db, -24.0f, -0.1f);
        _ceiling_db = dsp::clamp_f(ceiling_db, _threshold_db + 0.05f, 0.0f);
        _threshold = dsp::db_to_linear(_threshold_db);
        _ceiling = dsp::db_to_linear(_ceiling_db);
        const float att_s = (attack_ms > 0.05f ? attack_ms : 0.05f) * 0.001f;
        const float rel_s = (release_ms > 1.0f ? release_ms : 1.0f) * 0.001f;
        _attack_coeff = dsp::exp_f(-1.0f / (_sample_rate * att_s));
        _release_coeff = dsp::exp_f(-1.0f / (_sample_rate * rel_s));
    }

    void set_sample_rate(float sample_rate) {
        if (sample_rate < 100.0f || dsp::fabs_f(sample_rate - _sample_rate) < 0.5f) return;
        configure(sample_rate, _threshold_db, _ceiling_db);
    }

    void set_enabled(bool on) { _enabled = on; }
    bool enabled() const { return _enabled; }
    float threshold_db() const { return _threshold_db; }
    float threshold_linear() const { return _threshold; }
    float ceiling_db() const { return _ceiling_db; }
    float ceiling_linear() const { return _ceiling; }
    float last_gain() const { return _last_gain; }
    bool is_idle() const { return _env <= _threshold; }
    void notify_subthreshold(float block_peak) {
        if (block_peak > _env) _env = block_peak < _threshold ? block_peak : _threshold;
        else _env *= _release_coeff;
        _env = dsp::flush_denormal(_env);
        _last_gain = 1.0f;
    }
    void reset() { _env = 0.0f; _last_gain = 1.0f; }

    void process_interleaved(float* buf, size_t frames, uint32_t channels) {
        if (!_enabled || !buf || channels == 0u) return;
        const float thresh = _threshold;
        const float ceil = _ceiling;
        const float head = ceil - thresh;
        const float inv_head = head > 1e-6f ? (1.0f / head) : 1.0f;

        for (size_t f = 0; f < frames; ++f) {
            float* frame = buf + f * channels;
            float peak = 0.0f;
            for (uint32_t c = 0; c < channels; ++c) {
                const float a = dsp::fabs_f(frame[c]);
                if (a > peak) peak = a;
            }
            if (peak > _env) {
                _env = _attack_coeff * _env + (1.0f - _attack_coeff) * peak;
            } else {
                _env = _release_coeff * _env + (1.0f - _release_coeff) * peak;
            }
            _env = dsp::flush_denormal(_env);

            float g = 1.0f;
            if (_env > thresh) {
                const float target = thresh + head * dsp::tanh_f((_env - thresh) * inv_head);
                g = target / _env;
            }
            _last_gain = g;

            for (uint32_t c = 0; c < channels; ++c) {
                float y = frame[c] * g;
                // Instantaneous lookahead-free soft clip ceiling safety net
                const float ay = dsp::fabs_f(y);
                if (ay > thresh) {
                    const float limited = thresh + head * dsp::tanh_f((ay - thresh) * inv_head);
                    y = (y >= 0.0f) ? limited : -limited;
                }
                frame[c] = y;
            }
        }
    }

private:
    float _sample_rate = 48000.0f;
    float _threshold_db = -1.5f;
    float _ceiling_db = -0.15f;
    float _threshold = 0.841395f;
    float _ceiling = 0.982879f;
    float _attack_coeff = 0.959189f;
    float _release_coeff = 0.999583f;
    float _env = 0.0f;
    float _last_gain = 1.0f;
    bool  _enabled = true;
};

// --- Per-Stream DSP Parameters (Gain, Stereo Pan/Balance, Mute) ---

struct StreamDsp {
    float   gain_linear = 1.0f; // 0.0 .. 4.0 (default 1.0 = 0 dB)
    float   gain_db     = 0.0f; // -60 .. +12 dB
    int8_t  pan         = 0;    // -100 (left) .. 0 (center) .. +100 (right)
    bool    mute        = false;

    void set_gain_pct(uint32_t pct) {
        if (pct > 200u) pct = 200u;
        gain_linear = static_cast<float>(pct) * 0.01f;
        gain_db = (pct == 0u) ? -60.0f : (pct == 100u ? 0.0f : (static_cast<float>(pct) - 100.0f) * 0.06f);
    }

    void set_gain_db(float db) {
        gain_db = dsp::clamp_f(db, -60.0f, 12.0f);
        gain_linear = (gain_db <= -59.9f) ? 0.0f : dsp::db_to_linear(gain_db);
    }

    void set_pan(int32_t p) {
        if (p < -100) p = -100;
        if (p > 100) p = 100;
        pan = static_cast<int8_t>(p);
    }

    bool is_unity() const {
        return !mute && pan == 0 && dsp::fabs_f(gain_linear - 1.0f) < 1e-4f;
    }

    // Channel gain multiplier including stereo balance law (0 dB at center)
    float channel_gain(uint32_t ch, uint32_t total_ch) const {
        if (mute || gain_linear <= 0.0f) return 0.0f;
        float g = gain_linear;
        if (total_ch >= 2u && pan != 0) {
            const float p = static_cast<float>(pan) * 0.01f; // -1..+1
            if (ch == 0u && p > 0.0f) g *= (1.0f - p);
            else if (ch == 1u && p < 0.0f) g *= (1.0f + p);
        }
        return g;
    }
};

// --- High-Quality Arbitrary-Rate Resampler ---

enum class ResamplerQuality : uint8_t {
    kLinear = 0, // Fast linear interpolation
    kCubic  = 1, // Catmull-Rom 4-point cubic + Butterworth anti-aliasing lowpass on downsample
    kSinc   = 2, // 16-tap Blackman-windowed polyphase sinc with automatic AA cutoff scaling
};

inline const char* resampler_quality_name(ResamplerQuality q) {
    switch (q) {
        case ResamplerQuality::kLinear: return "linear";
        case ResamplerQuality::kCubic:  return "cubic";
        case ResamplerQuality::kSinc:   return "sinc";
    }
    return "sinc";
}

class DspResampler {
public:
    static constexpr uint32_t kMaxCh    = 8;
    static constexpr size_t   kTaps     = 16;
    static constexpr size_t   kHalfTaps = kTaps / 2; // 8
    static constexpr size_t   kPhases   = 64;

    bool set(const PcmFormat& in, uint32_t out_rate, uint32_t out_channels,
             ResamplerQuality quality = ResamplerQuality::kSinc) {
        if (in.rate == 0u || out_rate == 0u || in.channels == 0u || out_channels == 0u) return false;
        _in = in;
        _out_rate = out_rate;
        _out_channels = out_channels;
        _quality = quality;
        _step_q32 = ((static_cast<uint64_t>(in.rate) << 32) + (out_rate / 2u)) / out_rate;
        _downsampling = (in.rate > out_rate);

        // Configure anti-aliasing lowpass filter for Cubic/Linear downsampling
        if (_downsampling) {
            const float aa_fc = 0.45f * static_cast<float>(out_rate);
            _aa_filter.configure({BiquadType::kLowPass, aa_fc, 0.0f, 0.70710678f},
                                 static_cast<float>(in.rate));
        } else {
            _aa_filter.configure({BiquadType::kBypass, 1000.0f, 0.0f, 0.70710678f},
                                 static_cast<float>(in.rate));
        }

        if (_quality == ResamplerQuality::kSinc && in.rate != out_rate) {
            build_sinc_table();
        }

        restart();
        return true;
    }

    void set_quality(ResamplerQuality quality) {
        if (_quality == quality) return;
        _quality = quality;
        if (_quality == ResamplerQuality::kSinc && _in.rate != _out_rate && _out_rate > 0u) {
            build_sinc_table();
        }
    }

    ResamplerQuality quality() const { return _quality; }

    void restart() {
        _phase_q32 = static_cast<uint64_t>(kHalfTaps) << 32; // prime center tap
        _primed = false;
        _aa_filter.reset();
        for (uint32_t c = 0; c < kMaxCh; ++c) {
            for (size_t t = 0; t < kTaps; ++t) _hist[c][t] = 0.0f;
        }
    }

    // Mixes resampled PCM frames from `p[0..n)` into 24-bit mixer `sum`, applying card `gain` (0..100)
    // and per-stream `sdsp` (gain/pan/mute). Returns output frames produced; `used` = input bytes consumed.
    size_t add(const uint8_t* p, size_t n, uint32_t card_gain, const StreamDsp& sdsp,
               int32_t* sum, size_t max_out_frames, size_t& used) {
        used = 0;
        const size_t frame_bytes = _in.frame();
        if (!p || frame_bytes == 0u || max_out_frames == 0u) return 0u;
        const size_t have = n / frame_bytes;
        if (have == 0u) return 0u;

        const uint32_t nch = _out_channels < kMaxCh ? _out_channels : kMaxCh;
        const float master_scale = static_cast<float>(card_gain) * 0.01f;
        float ch_gain[kMaxCh]{};
        bool all_muted = true;
        for (uint32_t c = 0; c < nch; ++c) {
            ch_gain[c] = master_scale * sdsp.channel_gain(c, _out_channels);
            if (ch_gain[c] > 0.0f) all_muted = false;
        }

        // Fast exact-rate pass-through (zero resampling overhead)
        if (_in.rate == _out_rate) {
            const size_t made = have < max_out_frames ? have : max_out_frames;
            if (!all_muted) {
                for (size_t f = 0; f < made; ++f) {
                    const uint8_t* fp = p + f * frame_bytes;
                    int32_t* dst = sum + f * _out_channels;
                    for (uint32_t c = 0; c < nch; ++c) {
                        const float s = static_cast<float>(decode_channel(fp, c)) * ch_gain[c];
                        dst[c] += static_cast<int32_t>(s);
                    }
                }
            }
            used = made * frame_bytes;
            return made;
        }

        size_t from = 0;
        size_t made = 0;
        constexpr uint64_t kOneQ32 = uint64_t{1} << 32;

        for (; made < max_out_frames; ++made) {
            // Advance input history until fractional phase is in [0, 1)
            while (_phase_q32 >= kOneQ32) {
                if (from >= have) {
                    used = from * frame_bytes;
                    return made;
                }
                push_input_frame(p + from * frame_bytes, nch);
                ++from;
                _phase_q32 -= kOneQ32;
                _primed = true;
            }

            if (!all_muted) {
                const float mu = static_cast<float>(_phase_q32) * (1.0f / 4294967296.0f);
                int32_t* dst = sum + made * _out_channels;
                for (uint32_t c = 0; c < nch; ++c) {
                    const float val = interpolate_channel(c, mu);
                    dst[c] += static_cast<int32_t>(val * ch_gain[c]);
                }
            }

            _phase_q32 += _step_q32;
        }

        used = from * frame_bytes;
        return made;
    }

    // Convenience float-to-float resampler (mono/stereo/N-ch interleaved) for DSP & host tests
    size_t process_float(const float* in, size_t in_frames, float* out, size_t max_out_frames,
                         size_t& in_consumed) {
        in_consumed = 0;
        if (!in || !out || in_frames == 0u || max_out_frames == 0u) return 0u;
        const uint32_t nch = _out_channels < kMaxCh ? _out_channels : kMaxCh;

        if (_in.rate == _out_rate) {
            const size_t made = in_frames < max_out_frames ? in_frames : max_out_frames;
            for (size_t f = 0; f < made; ++f) {
                for (uint32_t c = 0; c < nch; ++c) {
                    const uint32_t sc = (_in.channels == 1u) ? 0u : (c < _in.channels ? c : 0u);
                    out[f * _out_channels + c] = in[f * _in.channels + sc];
                }
            }
            in_consumed = made;
            return made;
        }

        size_t from = 0;
        size_t made = 0;
        constexpr uint64_t kOneQ32 = uint64_t{1} << 32;

        for (; made < max_out_frames; ++made) {
            while (_phase_q32 >= kOneQ32) {
                if (from >= in_frames) {
                    in_consumed = from;
                    return made;
                }
                const float* src = in + from * _in.channels;
                for (uint32_t c = 0; c < nch; ++c) {
                    float s = 0.0f;
                    if (_in.channels == 1u) s = src[0];
                    else if (_out_channels == 1u && _in.channels >= 2u) s = 0.5f * (src[0] + src[1]);
                    else if (c < _in.channels) s = src[c];
                    if (_downsampling && _quality != ResamplerQuality::kSinc) {
                        s = _aa_filter.process_sample(c, s);
                    }
                    shift_sample(c, s);
                }
                ++from;
                _phase_q32 -= kOneQ32;
                _primed = true;
            }

            const float mu = static_cast<float>(_phase_q32) * (1.0f / 4294967296.0f);
            float* dst = out + made * _out_channels;
            for (uint32_t c = 0; c < nch; ++c) {
                dst[c] = interpolate_channel(c, mu);
            }
            _phase_q32 += _step_q32;
        }

        in_consumed = from;
        return made;
    }

private:
    int32_t decode_channel(const uint8_t* frame, uint32_t c) const {
        const uint32_t bsz = _in.bits / 8u;
        if (_in.channels == 1u) return pcm_decode(frame, _in.bits);
        if (_out_channels == 1u) return (pcm_decode(frame, _in.bits) + pcm_decode(frame + bsz, _in.bits)) / 2;
        return c < _in.channels ? pcm_decode(frame + c * bsz, _in.bits) : 0;
    }

    void shift_sample(uint32_t c, float s) {
        float* h = _hist[c];
        for (size_t i = 0; i + 1 < kTaps; ++i) h[i] = h[i + 1];
        h[kTaps - 1] = s;
    }

    void push_input_frame(const uint8_t* frame, uint32_t nch) {
        for (uint32_t c = 0; c < nch; ++c) {
            float s = static_cast<float>(decode_channel(frame, c));
            if (_downsampling && _quality != ResamplerQuality::kSinc) {
                s = _aa_filter.process_sample(c, s);
            }
            shift_sample(c, s);
        }
    }

    float interpolate_channel(uint32_t c, float mu) const {
        const float* h = _hist[c];
        // Center sample is h[kHalfTaps - 1] = h[7], next sample is h[8], fractional offset mu in [0, 1).
        if (_quality == ResamplerQuality::kLinear) {
            return h[7] + (h[8] - h[7]) * mu;
        }
        if (_quality == ResamplerQuality::kCubic) {
            const float y0 = h[6];
            const float y1 = h[7];
            const float y2 = h[8];
            const float y3 = h[9];
            const float a0 = -0.5f * y0 + 1.5f * y1 - 1.5f * y2 + 0.5f * y3;
            const float a1 =  y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
            const float a2 = -0.5f * y0 + 0.5f * y2;
            const float a3 =  y1;
            return ((a0 * mu + a1) * mu + a2) * mu + a3;
        }
        // 16-tap Blackman-windowed polyphase sinc with linear phase interpolation
        const float pf = mu * static_cast<float>(kPhases);
        size_t p0 = static_cast<size_t>(pf);
        if (p0 >= kPhases) p0 = kPhases - 1u;
        const size_t p1 = p0 + 1u;
        const float frac = pf - static_cast<float>(p0);
        const float* t0 = _sinc_lut[p0];
        const float* t1 = _sinc_lut[p1];
        float acc0 = 0.0f;
        float acc1 = 0.0f;
        for (size_t i = 0; i < kTaps; ++i) {
            acc0 += h[i] * t0[i];
            acc1 += h[i] * t1[i];
        }
        return acc0 + (acc1 - acc0) * frac;
    }

    void build_sinc_table() {
        float ratio = static_cast<float>(_out_rate) / static_cast<float>(_in.rate);
        if (ratio > 1.0f) ratio = 1.0f;
        const float fc = ratio * 0.92f; // anti-aliasing lowpass cutoff when downsampling

        for (size_t p = 0; p <= kPhases; ++p) {
            const float mu = static_cast<float>(p) / static_cast<float>(kPhases);
            float sum = 0.0f;
            for (size_t m = 0; m < kTaps; ++m) {
                const float d = (static_cast<float>(m) - static_cast<float>(kHalfTaps - 1)) - mu;
                const float ad = dsp::fabs_f(d);
                float sinc = 1.0f;
                if (ad > 1e-6f) {
                    const float x = dsp::kPi * fc * d;
                    sinc = dsp::sin_f(x) / x;
                }
                // Blackman window over [-kHalfTaps, +kHalfTaps]
                float win = 0.0f;
                if (ad < static_cast<float>(kHalfTaps)) {
                    const float t = d / static_cast<float>(kHalfTaps); // in (-1, 1)
                    win = 0.42f + 0.50f * dsp::cos_f(dsp::kPi * t) +
                          0.08f * dsp::cos_f(dsp::kTwoPi * t);
                }
                const float w = fc * sinc * win;
                _sinc_lut[p][m] = w;
                sum += w;
            }
            if (dsp::fabs_f(sum) > 1e-6f) {
                const float inv = 1.0f / sum;
                for (size_t m = 0; m < kTaps; ++m) _sinc_lut[p][m] *= inv;
            }
        }
    }

    PcmFormat        _in{};
    uint32_t         _out_rate = 48000;
    uint32_t         _out_channels = 2;
    ResamplerQuality _quality = ResamplerQuality::kSinc;
    bool             _downsampling = false;
    bool             _primed = false;
    uint64_t         _step_q32 = uint64_t{1} << 32;
    uint64_t         _phase_q32 = 0;

    BiquadFilter     _aa_filter{};
    float            _hist[kMaxCh][kTaps]{};
    // kPhases + 1 rows so linear interpolation between p and p+1 never branches
    float            _sinc_lut[kPhases + 1][kTaps]{};
};

// --- Voice NLMS Acoustic Echo Canceller (AEC) ---

class NlmsEchoCanceller {
public:
    static constexpr size_t kMaxTaps = 256;

    explicit NlmsEchoCanceller(size_t taps = 128, float mu = 0.4f, float eps = 1e-3f) {
        init(taps, mu, eps);
    }

    void init(size_t taps = 128, float mu = 0.4f, float eps = 1e-3f) {
        _taps = (taps == 0u) ? 64u : (taps > kMaxTaps ? kMaxTaps : taps);
        _mu = dsp::clamp_f(mu, 0.01f, 0.95f);
        _eps = eps > 1e-6f ? eps : 1e-6f;
        reset();
    }

    void reset() {
        _pos = 0;
        _energy_in = 0.0f;
        _energy_err = 0.0f;
        for (size_t i = 0; i < kMaxTaps; ++i) {
            _x[i] = 0.0f;
            _w[i] = 0.0f;
        }
    }

    void set_enabled(bool on) { _enabled = on; }
    bool enabled() const { return _enabled; }
    size_t taps() const { return _taps; }

    // Processes one sample: far_end = speaker reference, near_end = microphone input.
    // Returns echo-cancelled residual microphone sample.
    float process_sample(float far_end, float near_end) {
        if (!_enabled) return near_end;

        _x[_pos] = far_end;

        float y = 0.0f;
        float power = 0.0f;
        size_t idx = _pos;
        for (size_t k = 0; k < _taps; ++k) {
            const float xv = _x[idx];
            y += _w[k] * xv;
            power += xv * xv;
            idx = (idx == 0u) ? (_taps - 1u) : (idx - 1u);
        }

        const float err = near_end - y;

        // Track smoothed input/error energy for diagnostics
        _energy_in  = 0.995f * _energy_in  + 0.005f * (near_end * near_end);
        _energy_err = 0.995f * _energy_err + 0.005f * (err * err);

        // NLMS weight update (skip when far-end is silent to prevent noise drift)
        if (power > 1e-6f) {
            const float step = dsp::clamp_f((_mu * err) / (power + _eps), -0.5f, 0.5f);
            idx = _pos;
            for (size_t k = 0; k < _taps; ++k) {
                _w[k] = dsp::clamp_f(dsp::flush_denormal(_w[k] + step * _x[idx]), -4.0f, 4.0f);
                idx = (idx == 0u) ? (_taps - 1u) : (idx - 1u);
            }
        }

        _pos = (_pos + 1u) % _taps;
        return err;
    }

    // In-place 16-bit PCM block helper (mono or interleaved stereo averaged to mono ref)
    void process_pcm16(const int16_t* far_ref, int16_t* near_io, size_t samples) {
        if (!_enabled || !far_ref || !near_io) return;
        constexpr float kInv = 1.0f / 32768.0f;
        for (size_t i = 0; i < samples; ++i) {
            const float f = static_cast<float>(far_ref[i]) * kInv;
            const float n = static_cast<float>(near_io[i]) * kInv;
            const float e = dsp::clamp_f(process_sample(f, n), -1.0f, 1.0f);
            const int32_t q = static_cast<int32_t>(e * 32767.0f);
            near_io[i] = static_cast<int16_t>(q > 32767 ? 32767 : (q < -32768 ? -32768 : q));
        }
    }

    float weight(size_t k) const { return k < _taps ? _w[k] : 0.0f; }
    float energy_in() const { return _energy_in; }
    float energy_err() const { return _energy_err; }

private:
    size_t _taps = 128;
    size_t _pos = 0;
    float  _mu = 0.4f;
    float  _eps = 1e-3f;
    float  _x[kMaxTaps]{};
    float  _w[kMaxTaps]{};
    float  _energy_in = 0.0f;
    float  _energy_err = 0.0f;
    bool   _enabled = false;
};

// --- Lightweight Voice Automatic Gain Control (AGC) ---

class VoiceAgc {
public:
    void configure(float sample_rate, float target_level = 0.25f, float max_gain_db = 18.0f,
                   float min_gain_db = -12.0f, float noise_gate = 0.003f) {
        _sample_rate = sample_rate > 100.0f ? sample_rate : 16000.0f;
        _target = dsp::clamp_f(target_level, 0.02f, 0.8f);
        _max_gain = dsp::db_to_linear(dsp::clamp_f(max_gain_db, 0.0f, 30.0f));
        _min_gain = dsp::db_to_linear(dsp::clamp_f(min_gain_db, -24.0f, 0.0f));
        _noise_gate = noise_gate;
        _att = dsp::exp_f(-1.0f / (_sample_rate * 0.010f)); // 10 ms attack
        _rel = dsp::exp_f(-1.0f / (_sample_rate * 0.200f)); // 200 ms release
    }

    void reset() {
        _env = 0.0f;
        _gain = 1.0f;
    }

    void set_enabled(bool on) { _enabled = on; }
    bool enabled() const { return _enabled; }
    float current_gain() const { return _gain; }

    float process_sample(float x) {
        if (!_enabled) return x;
        const float ax = dsp::fabs_f(x);
        if (ax > _env) _env = _att * _env + (1.0f - _att) * ax;
        else           _env = _rel * _env + (1.0f - _rel) * ax;
        _env = dsp::flush_denormal(_env);

        if (_env > _noise_gate) {
            const float desired = dsp::clamp_f(_target / _env, _min_gain, _max_gain);
            const float coeff = (desired < _gain) ? _att : _rel;
            _gain = coeff * _gain + (1.0f - coeff) * desired;
        }
        return dsp::tanh_f(x * _gain);
    }

    void process_pcm16(int16_t* buf, size_t samples) {
        if (!_enabled || !buf) return;
        constexpr float kInv = 1.0f / 32768.0f;
        for (size_t i = 0; i < samples; ++i) {
            const float y = process_sample(static_cast<float>(buf[i]) * kInv);
            const int32_t q = static_cast<int32_t>(dsp::clamp_f(y, -1.0f, 1.0f) * 32767.0f);
            buf[i] = static_cast<int16_t>(q > 32767 ? 32767 : (q < -32768 ? -32768 : q));
        }
    }

private:
    float _sample_rate = 16000.0f;
    float _target = 0.25f;
    float _max_gain = 7.94328f;
    float _min_gain = 0.251189f;
    float _noise_gate = 0.003f;
    float _att = 0.99377f;
    float _rel = 0.99969f;
    float _env = 0.0f;
    float _gain = 1.0f;
    bool  _enabled = false;
};

// --- Master DSP Chain attached to each Card ---

struct MasterDsp {
    ParametricEq      eq{};
    SoftLimiter       limiter{};
    ResamplerQuality  resampler_quality = ResamplerQuality::kSinc;
    NlmsEchoCanceller aec{128, 0.4f, 1e-3f};
    VoiceAgc          agc{};

    // Small far-end mono reference ring for capture AEC (4096 samples = ~85 ms @ 48 kHz)
    static constexpr size_t kRefCap = 4096;
    int16_t ref_ring[kRefCap]{};
    size_t  ref_w = 0;
    size_t  ref_r = 0;

    void init(float sample_rate) {
        eq.reset_defaults(sample_rate);
        limiter.configure(sample_rate);
        agc.configure(sample_rate);
        aec.reset();
        ref_w = ref_r = 0;
    }

    void set_sample_rate(float sample_rate) {
        eq.set_sample_rate(sample_rate);
        limiter.set_sample_rate(sample_rate);
    }

    bool active() const {
        return eq.active() || limiter.enabled();
    }

    void push_far_ref(const int32_t* sum, size_t frames, uint32_t channels) {
        if (!aec.enabled() || !sum || channels == 0u) return;
        for (size_t f = 0; f < frames; ++f) {
            int64_t acc = 0;
            for (uint32_t c = 0; c < channels; ++c) acc += sum[f * channels + c];
            const int32_t avg = static_cast<int32_t>(acc / static_cast<int64_t>(channels));
            const int32_t s16 = avg >> (kSumBits - 16u);
            ref_ring[ref_w] = static_cast<int16_t>(s16 > 32767 ? 32767 : (s16 < -32768 ? -32768 : s16));
            ref_w = (ref_w + 1u) % kRefCap;
            if (ref_w == ref_r) ref_r = (ref_r + 1u) % kRefCap;
        }
    }

    // Apply master EQ + Soft Limiter in-place on 24-bit mixer sum buffer
    void process_mix(int32_t* sum, size_t frames, uint32_t channels, uint32_t sample_rate) {
        if (!sum || frames == 0u || channels == 0u) return;
        if (!active() && !aec.enabled()) return;

        set_sample_rate(static_cast<float>(sample_rate));

        constexpr float kScale = static_cast<float>((1 << (kSumBits - 1u)) - 1);
        constexpr float kInvScale = 1.0f / kScale;
        const size_t total = frames * channels;

        if (active()) {
            // Fast integer peak scan: when master EQ is inactive and the limiter is idle,
            // skip float conversion and per-sample limiting if the entire block stays below threshold.
            bool skip_dsp = false;
            if (!eq.active() && limiter.enabled() && limiter.is_idle()) {
                const int32_t thresh_i32 = static_cast<int32_t>(limiter.threshold_linear() * kScale);
                int32_t peak_i32 = 0;
                for (size_t i = 0; i < total; ++i) {
                    const int32_t v = sum[i];
                    const int32_t a = (v == INT32_MIN) ? INT32_MAX : (v < 0 ? -v : v);
                    if (a > peak_i32) peak_i32 = a;
                }
                if (peak_i32 < thresh_i32) {
                    limiter.notify_subthreshold(static_cast<float>(peak_i32) * kInvScale);
                    skip_dsp = true;
                }
            }
            if (!skip_dsp) {
                // Process in stack chunks of 256 samples to avoid heap allocation
                constexpr size_t kChunkFrames = 64;
                float fbuf[kChunkFrames * BiquadFilter::kMaxCh]{};
                const uint32_t nch = channels < BiquadFilter::kMaxCh ? channels : BiquadFilter::kMaxCh;
                size_t done = 0;
                while (done < frames) {
                    const size_t batch = (frames - done < kChunkFrames) ? (frames - done) : kChunkFrames;
                    const size_t n = batch * nch;
                    for (size_t f = 0; f < batch; ++f) {
                        for (uint32_t c = 0; c < nch; ++c) {
                            fbuf[f * nch + c] = static_cast<float>(sum[(done + f) * channels + c]) * kInvScale;
                        }
                    }
                    eq.process_interleaved(fbuf, batch, nch);
                    limiter.process_interleaved(fbuf, batch, nch);
                    for (size_t f = 0; f < batch; ++f) {
                        for (uint32_t c = 0; c < nch; ++c) {
                            const float v = dsp::clamp_f(fbuf[f * nch + c], -1.0f, 1.0f);
                            sum[(done + f) * channels + c] = static_cast<int32_t>(v * kScale);
                        }
                    }
                    (void)n;
                    done += batch;
                }
            }
        }
        (void)total;

        if (aec.enabled()) {
            push_far_ref(sum, frames, channels);
        }
    }

    // Apply optional AEC + AGC on captured 16-bit little-endian PCM bytes
    void process_capture_pcm16(uint8_t* pcm, size_t bytes, uint32_t channels) {
        if ((!aec.enabled() && !agc.enabled()) || !pcm || bytes < 2u || channels == 0u) return;
        const size_t frame_bytes = static_cast<size_t>(channels) * 2u;
        const size_t frames = bytes / frame_bytes;
        constexpr float kInv = 1.0f / 32768.0f;

        for (size_t f = 0; f < frames; ++f) {
            int16_t far_s = 0;
            if (ref_r != ref_w) {
                far_s = ref_ring[ref_r];
                ref_r = (ref_r + 1u) % kRefCap;
            }
            const float far_f = static_cast<float>(far_s) * kInv;

            for (uint32_t c = 0; c < channels; ++c) {
                uint8_t* sp = pcm + f * frame_bytes + c * 2u;
                const int16_t raw = static_cast<int16_t>(static_cast<uint16_t>(sp[0]) |
                                                         (static_cast<uint16_t>(sp[1]) << 8));
                float s = static_cast<float>(raw) * kInv;
                if (aec.enabled() && c == 0u) s = aec.process_sample(far_f, s);
                if (agc.enabled()) s = agc.process_sample(s);
                const int32_t q = static_cast<int32_t>(dsp::clamp_f(s, -1.0f, 1.0f) * 32767.0f);
                const uint16_t u = static_cast<uint16_t>(static_cast<int16_t>(
                    q > 32767 ? 32767 : (q < -32768 ? -32768 : q)));
                sp[0] = static_cast<uint8_t>(u & 0xFFu);
                sp[1] = static_cast<uint8_t>((u >> 8) & 0xFFu);
            }
        }
    }
};

} // namespace snd
