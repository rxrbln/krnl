// Several sources of sound for one output, and sound of another speed with the same pitch
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace media {

// Stereo sound that waits for the output. Whoever uses it from several threads has to lock it
class AudioTrack {
public:
    void push(const float* stereo, size_t frames) {
        if (_at > _wait.size() / 2) _wait.erase(_wait.begin(), _wait.begin() + static_cast<std::ptrdiff_t>(_at)), _at = 0;
        _wait.insert(_wait.end(), stereo, stereo + frames * 2);
    }
    void clear() { _wait.clear(), _at = 0; }
    size_t waiting() const { return (_wait.size() - _at) / 2; }
    void set_gain(float gain) { _gain = gain; }

    // Adds the next frames to `stereo` and returns how many there were. A change of the volume is spread over them
    size_t mix(float* stereo, size_t frames) {
        const size_t n = std::min(frames, waiting());
        if (n == 0) return 0;
        const float step = (_gain - _heard) / static_cast<float>(std::max<size_t>(frames, 1));
        for (size_t i = 0; i < n; ++i) {
            _heard += step;
            stereo[i * 2] += _wait[_at + i * 2] * _heard;
            stereo[i * 2 + 1] += _wait[_at + i * 2 + 1] * _heard;
        }
        if (n == frames) _heard = _gain;
        _at += n * 2;
        return n;
    }

private:
    std::vector<float> _wait;
    size_t _at = 0; // of the next sample
    float _gain = 1.0f, _heard = 1.0f;
};

// Changes the speed of sound and keeps its pitch: pieces of it overlap where they fit best (WSOLA)
class TempoStretch {
public:
    static constexpr size_t kHop = 960, kSeek = 480;      // frames that come out at once; how far a piece moves to fit
    static constexpr size_t kNeeds = 2 * kHop + 2 * kSeek; // from position() - kSeek on, times the speed if that is more

    void reset(double frame) { _pos = frame, _last = -1; }
    double position() const { return _pos; }
    // `at(i)` gives the two samples of frame i, silence outside of what there is; kHop frames are added to `out`
    template<class At> void step(double speed, const At& at, std::vector<float>& out) {
        if (!(speed > 0.0) || speed > 16.0) speed = 1.0;
        if (!(_pos >= 0.0) || _pos > 1e15) _pos = 0.0;
        int64_t from = static_cast<int64_t>(_pos);
        if (_last >= 0) from = best_fit(from, _last + static_cast<int64_t>(kHop), at);
        for (size_t i = 0; i < kHop; ++i) {
            const float in = _last < 0 ? 1.0f : (static_cast<float>(i) + 0.5f) / static_cast<float>(kHop);
            const float* next = at(from + static_cast<int64_t>(i));
            float l = next[0] * in, r = next[1] * in;
            if (_last >= 0) {
                const float* prev = at(_last + static_cast<int64_t>(kHop + i));
                l += prev[0] * (1.0f - in), r += prev[1] * (1.0f - in);
            }
            out.push_back(l), out.push_back(r);
        }
        _last = from;
        _pos += static_cast<double>(kHop) * speed;
    }

private:
    double _pos = 0;
    int64_t _last = -1; // where the piece before began

    // The start near `from` whose sound is most like what would follow the piece before
    template<class At> static int64_t best_fit(int64_t from, int64_t follows, const At& at) {
        if (from - follows <= static_cast<int64_t>(kSeek) && follows - from <= static_cast<int64_t>(kSeek)) return follows;
        int64_t best = from;
        double best_score = -1e30;
        const auto score = [&](int64_t s) {
            double dot = 0, energy = 1e-9;
            for (size_t i = 0; i < kHop; i += 8) {
                const float* a = at(follows + static_cast<int64_t>(i));
                const double x = a[0] + a[1];
                const float* b = at(s + static_cast<int64_t>(i));
                const double y = b[0] + b[1];
                dot += x * y, energy += y * y;
            }
            return dot * (dot < 0 ? -dot : dot) / energy;
        };
        const auto search = [&](int64_t a, int64_t b, int64_t step) {
            for (int64_t s = a; s <= b; s += step)
                if (const double v = score(s); v > best_score) best_score = v, best = s;
        };
        const int64_t lo = from - static_cast<int64_t>(kSeek);
        const int64_t hi = from + static_cast<int64_t>(kSeek);
        search(lo, hi, 8);
        search(std::max(lo, best - 7), std::min(hi, best + 7), 1);
        return best;
    }
};

} // namespace media
