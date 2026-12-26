// Writes tunes for radplay (.rad, file format 2.1): one to listen to, and random ones that have all effects
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <string>
#include <vector>

namespace {

using Bytes = std::vector<uint8_t>;

constexpr int kChannels = 9, kLines = 64;
constexpr int kEffects[] = {1, 2, 3, 5, 10, 12, 13, 15, 18, 22, 27, 29, 30, 31};

struct Note {
    int channel = 0, key = 0, octave = 0, instrument = 0, effect = 0, value = 0;
    bool same_instrument = false;
};

class Track {
public:
    void line(int number, const std::vector<Note>& notes) {
        if (notes.empty()) return;
        _last = _bytes.size();
        _bytes.push_back(static_cast<uint8_t>(number));
        for (size_t i = 0; i < notes.size(); ++i) {
            const Note& n = notes[i];
            const bool key = n.key || n.same_instrument;
            _bytes.push_back(static_cast<uint8_t>((i + 1 == notes.size() ? 0x80 : 0) | (key ? 0x40 : 0) | (n.instrument ? 0x20 : 0) | (n.effect ? 0x10 : 0) | n.channel));
            if (key) _bytes.push_back(static_cast<uint8_t>((n.same_instrument ? 0x80 : 0) | n.octave << 4 | n.key));
            if (n.instrument) _bytes.push_back(static_cast<uint8_t>(n.instrument));
            if (n.effect) _bytes.push_back(static_cast<uint8_t>(n.effect)), _bytes.push_back(static_cast<uint8_t>(n.value));
        }
    }
    bool empty() const { return _bytes.empty(); }
    void put(Bytes& out) const {
        out.push_back(static_cast<uint8_t>(_bytes.size())), out.push_back(static_cast<uint8_t>(_bytes.size() >> 8));
        const size_t at = out.size();
        out.insert(out.end(), _bytes.begin(), _bytes.end());
        out[at + _last] |= 0x80;
    }

private:
    Bytes _bytes;
    size_t _last = 0;
};

struct Instrument {
    int algorithm = 0, pan_a = 0, pan_b = 0, feedback_a = 0, feedback_b = 0, detune = 0, riff_speed = 0, volume = 64;
    uint8_t ops[4][5] = {};
    Track riff{};
};

void header(Bytes& out, int flags, int bpm, const char* title) {
    for (const char* p = "RAD by REALiTY!!"; *p; ++p) out.push_back(static_cast<uint8_t>(*p));
    out.push_back(0x21), out.push_back(static_cast<uint8_t>(flags));
    if (flags & 0x20) out.push_back(static_cast<uint8_t>(bpm)), out.push_back(static_cast<uint8_t>(bpm >> 8));
    out.insert(out.end(), title, title + strlen(title) + 1);
}

void put(Bytes& out, int number, const Instrument& in) {
    const std::string name = "i" + std::to_string(number);
    out.push_back(static_cast<uint8_t>(number)), out.push_back(static_cast<uint8_t>(name.size()));
    out.insert(out.end(), name.begin(), name.end());
    out.push_back(static_cast<uint8_t>((in.riff.empty() ? 0 : 0x80) | in.pan_b << 5 | in.pan_a << 3 | in.algorithm));
    if (in.algorithm == 7) {
        for (const int v : {0, 3, 1, 1, 1, 64}) out.push_back(static_cast<uint8_t>(v));
    } else {
        for (const int v : {in.feedback_b << 4 | in.feedback_a, in.detune << 4 | in.riff_speed, in.volume}) out.push_back(static_cast<uint8_t>(v));
        out.insert(out.end(), &in.ops[0][0], &in.ops[0][0] + sizeof(in.ops));
    }
    if (!in.riff.empty()) in.riff.put(out);
}

// --- To listen to ---

// Two seconds each: the waves, the algorithms, left and right, all channels, and slides
Bytes check_tune() {
    constexpr int kWaves = 8, kAlgorithms = 7, kSpeed = 6;
    Bytes out;
    header(out, kSpeed, 0, "radplay check");
    int number = 0;
    const auto add = [&](Instrument in) { put(out, ++number, in); };
    for (int w = 0; w < kWaves; ++w) {
        Instrument in;
        in.algorithm = 1;
        const uint8_t op[5] = {0x21, 0x08, 0xF2, 0x26, static_cast<uint8_t>(w)};
        memcpy(in.ops[0], op, 5), memcpy(in.ops[1], op, 5);
        add(in);
    }
    for (int a = 0; a < kAlgorithms; ++a) {
        Instrument in;
        in.algorithm = a, in.feedback_a = 3, in.feedback_b = 2;
        for (int o = 0; o < 4; ++o) {
            const uint8_t op[5] = {static_cast<uint8_t>(0x20 | (o ? o : 1)), static_cast<uint8_t>(o ? 0x18 : 0x04), 0xF3, 0x37, 0};
            memcpy(in.ops[o], op, 5);
        }
        add(in);
    }
    for (int side = 1; side <= 2; ++side) { // 1 turns the left side off, 2 the right one
        Instrument in;
        in.algorithm = 0, in.pan_a = in.pan_b = side;
        const uint8_t carrier[5] = {0x21, 0x04, 0xF3, 0x37, 0}, modulator[5] = {0x61, 0x1C, 0xF3, 0x37, 0};
        memcpy(in.ops[0], carrier, 5), memcpy(in.ops[1], modulator, 5);
        add(in);
    }
    out.push_back(0);
    out.push_back(4);
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>(i));

    constexpr int kScale[8][2] = {{12, 2}, {2, 3}, {4, 3}, {5, 3}, {7, 3}, {9, 3}, {11, 3}, {12, 3}};
    Track part[4];
    for (int i = 0; i < kWaves; ++i) part[0].line(i * 8, {{0, kScale[i][0], kScale[i][1], i + 1}});
    for (int i = 0; i < kAlgorithms; ++i) part[1].line(i * 8, {{0, 12, 3, kWaves + i + 1}});
    part[1].line(56, {{0, 15}});
    for (int i = 0; i < 8; ++i) part[2].line(i * 4, {{i % 2, kScale[i][0], kScale[i][1], kWaves + kAlgorithms + 1 + i % 2}});
    for (int c = 0; c < kChannels; ++c) part[2].line(32 + c * 3, {{c, kScale[c % 8][0], kScale[c % 8][1] + c / 8, kWaves + 7}});
    std::vector<Note> off;
    for (int c = 0; c < kChannels; ++c) off.push_back({c, 15});
    part[3].line(0, off);
    part[3].line(4, {{0, 12, 2, 1}});
    for (int l = 8; l < 24; ++l) part[3].line(l, {{0, 0, 0, 0, l < 16 ? 1 : 2, 8}});
    part[3].line(24, {{0, 12, 3, 0, 3, 6}});
    for (int l = 25; l < 40; ++l) part[3].line(l, {{0, 0, 0, 0, 3, 6}});
    for (int l = 40; l < 56; ++l) part[3].line(l, {{0, 0, 0, 0, 10, 1}});
    part[3].line(56, {{0, 15}});
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>(i)), part[i].put(out);
    out.push_back(0xFF), out.push_back(0xFF);
    return out;
}

// --- Random ---

class Random {
public:
    explicit Random(uint32_t seed) : _state(seed * 2654435761u + 1u) {}
    int below(int n) {
        _state ^= _state << 13, _state ^= _state >> 17, _state ^= _state << 5;
        return static_cast<int>(_state % static_cast<uint32_t>(n));
    }
    bool one_in(int n) { return !below(n); }

private:
    uint32_t _state;
};

Bytes random_tune(uint32_t seed) {
    Random r(seed);
    constexpr int kInstruments = 12, kTracks = 5;
    const auto note = [&](int channel, bool riff) {
        Note n{channel};
        if (!r.one_in(3)) n.key = r.one_in(8) ? 15 : 1 + r.below(12), n.octave = r.below(8), n.same_instrument = r.one_in(4);
        if (!riff || r.one_in(12))
            if (r.one_in(3)) n.instrument = 1 + r.below(kInstruments);
        if (!r.one_in(3)) {
            n.effect = kEffects[r.below(static_cast<int>(std::size(kEffects)))], n.value = r.below(r.one_in(2) ? 20 : 100);
            if (n.effect == 15) n.value = 1 + r.below(9);
        }
        return n;
    };
    const auto track = [&](int columns, bool riff) {
        Track t;
        // A slide needs a note before it.
        std::vector<Note> first;
        for (int c = 0; c < columns && !riff; ++c) first.push_back({c, 1 + r.below(12), r.below(8)});
        t.line(0, first);
        for (int l = 1 + r.below(3); l < kLines; l += 1 + r.below(4)) {
            std::vector<Note> notes;
            for (int c = 0; c < columns; ++c)
                if (r.one_in(columns > 1 ? 3 : 1)) notes.push_back(note(c, riff));
            t.line(l, notes);
        }
        if (t.empty()) t.line(0, {{0, 15}});
        return t;
    };

    Bytes out;
    header(out, (1 + r.below(8)) | (r.one_in(3) ? 0x20 : 0), 46 + r.below(254), "random");
    for (int i = 1; i <= kInstruments; ++i) {
        Instrument in;
        in.algorithm = r.one_in(10) ? 7 : r.below(7);
        in.pan_a = r.below(4), in.pan_b = r.below(4), in.feedback_a = r.below(8), in.feedback_b = r.below(8);
        in.detune = r.below(16), in.riff_speed = r.below(5), in.volume = r.below(65);
        for (auto& op : in.ops)
            for (uint8_t& v : op) v = static_cast<uint8_t>(r.below(256));
        if (r.one_in(2)) in.riff = track(5, true);
        put(out, i, in);
    }
    out.push_back(0);
    const int orders = 2 + r.below(6);
    out.push_back(static_cast<uint8_t>(orders));
    for (int i = 0; i < orders; ++i) out.push_back(static_cast<uint8_t>(i && r.one_in(4) ? 0x80 | r.below(orders) : r.below(kTracks + 1)));
    for (int i = 0; i < kTracks; ++i) out.push_back(static_cast<uint8_t>(i)), track(kChannels, false).put(out);
    out.push_back(0xFF);
    for (int riff = 0; riff < 10; ++riff)
        for (int c = 1; c <= kChannels; ++c)
            if (r.one_in(2)) out.push_back(static_cast<uint8_t>(riff << 4 | c)), track(1, true).put(out);
    out.push_back(0xFF);
    return out;
}

// A random tune with a few wrong bytes, or cut off
Bytes damaged_tune(uint32_t seed) {
    Bytes b = random_tune(seed);
    Random r(~seed);
    for (int i = r.one_in(2) ? 1 : 1 + r.below(8); i; --i) b[17 + static_cast<size_t>(r.below(static_cast<int>(b.size()) - 17))] = static_cast<uint8_t>(r.below(256));
    if (r.one_in(3)) b.resize(static_cast<size_t>(r.below(static_cast<int>(b.size()))));
    return b;
}

} // namespace

int main(int argc, char** argv) {
    const std::string kind = argc > 1 ? argv[1] : "";
    const uint32_t seed = argc > 2 ? static_cast<uint32_t>(strtoul(argv[2], nullptr, 0)) : 0;
    Bytes b;
    if (kind == "check") b = check_tune();
    else if (kind == "random" && argc > 2) b = random_tune(seed);
    else if (kind == "damaged" && argc > 2) b = damaged_tune(seed);
    else return fprintf(stderr, "usage: make_tune check | random SEED | damaged SEED > TUNE\n"), 2;
    return fwrite(b.data(), 1, b.size(), stdout) == b.size() ? 0 : 1;
}
