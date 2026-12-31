// Makes random but valid VP9 streams that use the whole syntax: the parser of the decoder runs with a
// "bool decoder" that chooses each bit by its probability, writes it down and returns it.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Usage: vp9_gen seed output.ivf [profile, -1: any] [-v]

#include "media/media.h"

#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

using namespace media::vp9_detail;
using Bytes = std::vector<uint8_t>;

static std::mt19937 rng;
static int pick(int n) { return static_cast<int>(rng() % static_cast<unsigned>(n)); }
static bool chance(int percent) { return pick(100) < percent; }

// The inverse of section 9.2
struct BoolEncoder {
    Bytes out;
    uint64_t low = 0; // 8 + pending bits, and a carry
    uint32_t range = 255;
    int pending = 0;

    void write(int prob, int bit) {
        const uint32_t split = 1 + (((range - 1) * static_cast<uint32_t>(prob)) >> 8);
        if (bit) low += split, range -= split;
        else range = split;
        while (range < 128) range <<= 1, low <<= 1, ++pending;
        while (pending >= 8) byte();
    }
    void byte() {
        const uint64_t b = low >> pending;
        if (b > 255) for (size_t i = out.size(); ++out[--i] == 0;) {}
        out.push_back(static_cast<uint8_t>(b));
        low &= (uint64_t(1) << pending) - 1;
        pending -= 8;
    }
    // The zero at the end keeps the last byte from looking like a superframe index
    void finish() {
        low <<= 16 - pending;
        pending = 16;
        while (pending > 0) byte();
        out.push_back(0);
    }
};

struct GenBool {
    static inline std::vector<BoolEncoder> parts; // compressed header, then the tiles
    static inline BasicDecoder<GenBool>* dec = nullptr;
    static inline int sharpness = 256;   // 256: bits follow the probabilities, less: more even
    static inline int split_percent = -1; // of 8x8 blocks, if set
    static inline bool replay = false;    // decode real data
    static inline bool too_large = false;
    BoolDecoder real;

    GenBool() = default;
    GenBool(const GenBool&) = default;
    // The parser copies its bool decoder back when the coefficients of a block are complete. Section 8.7.2 does
    // not allow values of more than 8 + BitDepth bits in the transforms, a bound of the sum avoids them.
    GenBool& operator=(const GenBool& o) {
        real = o.real;
        if (replay || !dec) return *this;
        int64_t sum = 0, largest = 0;
        if (dec->bit_depth_ == 8) for (int i = 0; i < 1024; ++i) sum += std::abs(reinterpret_cast<int16_t*>(dec->coefs_)[i]);
        else for (int32_t c : dec->coefs_) sum += std::abs(static_cast<int64_t>(c)), largest = std::max<int64_t>(largest, std::abs(c));
        // ffmpeg's decoder, the reference for these, keeps 16 bits of a coefficient and of all sums with 10 bit video
        const int64_t limit = dec->bit_depth_ == 8 ? 16000 : dec->bit_depth_ == 10 ? 32000 : 256000;
        if (sum > limit || largest > 32767) too_large = true;
        return *this;
    }
    static void describe(size_t packet) {
        const auto& d = *dec;
        std::printf("  packet %zu: %s%s %ux%u ctx %u%s%s%s tiles %dx%d q %d%s lf %d/%d%s seg %d%d%d", packet,
                    d.key_frame_ ? "KEY" : d.intra_only_ ? "intra-only" : "inter", d.show_frame_ ? "" : " hidden", d.width_,
                    d.height_, d.context_idx_, d.error_resilient_ ? " resilient" : "", d.refresh_context_ ? " save" : "",
                    d.parallel_mode_ ? "" : " adapt", 1 << d.tile_cols_log2_, 1 << d.tile_rows_log2_, d.base_q_,
                    d.lossless_ ? " lossless" : "", d.lf_level_, d.lf_sharpness_, d.lf_delta_enabled_ ? " deltas" : "",
                    d.seg_enabled_, d.seg_update_map_, d.seg_temporal_);
        if (d.seg_enabled_)
            for (int j = 0; j < 4; ++j) for (int i = 0; i < 8; ++i) if (d.seg_feature_enabled_[i][j]) { std::printf("%c", "QLRS"[j]); break; }
        if (!d.intra_frame_) {
            std::printf(" bias %d%d%d comp %d filter %d hp %d prevmv %d scale", d.sign_bias_[1], d.sign_bias_[2], d.sign_bias_[3],
                        d.reference_mode_, d.frame_filter_, d.high_precision_mv_, d.use_prev_mvs_);
            for (const auto& ref : d.refs_) std::printf(" %.2f,%.2f", ref.scale_x / 16384.0, ref.scale_y / 16384.0);
        }
        std::printf(" txmode %d\n", d.tx_mode_);
    }

    bool init(const uint8_t* data, size_t size) {
        if (replay) return real.init(data, size);
        parts.emplace_back();
        parts.back().write(128, 0);
        return true;
    }
    static int emit(int prob, int bit) {
        parts.back().write(prob, bit);
        return bit;
    }
    int read(int prob) {
        if (replay) return real.read(prob);
        const int p = 128 + (prob - 128) * sharpness / 256;
        return emit(prob, pick(256) >= p);
    }
    int literal(int n) {
        int x = 0;
        while (n-- > 0) x = 2 * x + read(128);
        return x;
    }
    int tree(const int8_t* t, const uint8_t* probs) {
        if (!replay && t == tab::partition_tree && split_percent >= 0) {
            const uint8_t *kf = tab::kf_partition_probs[0], *p = dec->probs_.partition[0];
            if (((probs >= kf && probs < kf + 12) || (probs >= p && probs < p + 12)) && !chance(split_percent))
                return emit(probs[0], 0);
        }
        int n = 0;
        do n = t[n + read(probs[n >> 1])]; while (n > 0);
        return -n;
    }
    bool overrun() const { return replay ? real.overrun() : too_large; }
};

struct BitWriter {
    Bytes out;
    int free = 0;
    void put(uint32_t v, int n) {
        while (n-- > 0) {
            if (!free) out.push_back(0), free = 8;
            out.back() = static_cast<uint8_t>(out.back() | (((v >> n) & 1) << --free));
        }
    }
    uint32_t flag(int percent) {
        const bool v = chance(percent);
        put(v, 1);
        return v;
    }
    void any(int n) { put(rng(), n); }
};

struct Size { int w, h; };
struct Format { int profile, depth, ss_x, ss_y; bool rgb; };

struct Generator {
    BasicDecoder<GenBool> dec;
    Format fmt;
    Size slots[8] = {}, size;
    size_t tiles = 0;
    int max_q = 255;

    static bool usable(Size cur, Size ref) {
        return 2 * cur.w >= ref.w && 2 * cur.h >= ref.h && cur.w <= 16 * ref.w && cur.h <= 16 * ref.h;
    }
    static Size random_size() {
        const int kind = pick(10);
        if (kind == 0) return {1 + pick(16), 1 + pick(16)};
        if (kind == 1) return {500 + pick(600), 1 + pick(150)}; // several tile columns
        if (kind == 2) return {1 + pick(150), 200 + pick(500)};
        return {1 + pick(260), 1 + pick(260)};
    }

    void color(BitWriter& w) const {
        if (fmt.profile >= 2) w.put(fmt.depth == 12, 1);
        // BT.601 is what intra-only frames of profile 0 imply; ffmpeg converts the frames if it changes
        w.put(fmt.rgb ? 7 : 1, 3);
        if (!fmt.rgb) w.put(0, 1);
        if (fmt.profile & 1) {
            if (!fmt.rgb) w.put(static_cast<uint32_t>(fmt.ss_x), 1), w.put(static_cast<uint32_t>(fmt.ss_y), 1);
            w.put(0, 1);
        }
    }
    static void put_size(BitWriter& w, Size s) {
        w.put(static_cast<uint32_t>(s.w - 1), 16);
        w.put(static_cast<uint32_t>(s.h - 1), 16);
    }
    static void render(BitWriter& w) { if (w.flag(5)) w.any(32); }

    // Returns the refresh flags
    uint32_t header(BitWriter& w, bool key, bool show, bool resize) {
        uint32_t refresh = 0xff;
        w.put(2, 2);
        w.put(static_cast<uint32_t>(fmt.profile & 1), 1);
        w.put(static_cast<uint32_t>(fmt.profile >> 1), 1);
        if (fmt.profile == 3) w.put(0, 1);
        w.put(0, 1); // show_existing_frame
        w.put(!key, 1);
        w.put(show, 1);
        const bool resilient = w.flag(15);
        bool intra = key;
        if (key) {
            w.put(0x498342, 24);
            color(w);
            put_size(w, size);
            render(w);
        } else {
            intra = !show && w.flag(30);
            // The only reference for more than 8 bits is ffmpeg's own decoder, which treats other values of
            // reset_frame_context in another way than the specification and libvpx
            if (!resilient) w.put(fmt.profile >= 2 ? 3 : rng() & 3, 2);
            if (intra) {
                w.put(0x498342, 24);
                if (fmt.profile > 0) color(w);
                refresh = rng() & 0xff;
                w.put(refresh, 8);
                if (resize) size = random_size();
                put_size(w, size);
            } else {
                refresh = chance(20) ? 0 : rng() & rng() & 0xff;
                w.put(refresh, 8);
                int idx[3];
                const bool bias = chance(60);
                for (int& i : idx) {
                    i = pick(8);
                    w.put(static_cast<uint32_t>(i), 3);
                    w.put(bias && chance(50), 1);
                }
                if (resize) {
                    const Size r = slots[idx[0]];
                    const auto scaled = [&](int v) {
                        const int f = pick(4);
                        return std::max(1, f == 0 ? (v + 1) / 2 : f == 1 ? v * 2 : f == 2 ? v * (50 + pick(150)) / 100 + 1
                                                                                         : v + pick(9) - 4);
                    };
                    size = {std::min(scaled(r.w), 1200), std::min(scaled(r.h), 800)};
                }
                bool found = false;
                for (int i = 0; i < 3 && !found; ++i) {
                    found = slots[idx[i]].w == size.w && slots[idx[i]].h == size.h && chance(80);
                    w.put(found, 1);
                }
                if (!found) put_size(w, size);
            }
            render(w);
            if (!intra) {
                w.any(1); // allow_high_precision_mv
                if (!w.flag(60)) w.any(2);
            }
        }
        if (!resilient) w.flag(70), w.flag(25); // refresh_frame_context, frame_parallel_decoding_mode
        w.any(2);
        // loop filter
        w.put(chance(15) ? 0 : static_cast<uint32_t>(pick(64)), 6);
        w.put(chance(50) ? 0 : static_cast<uint32_t>(pick(8)), 3);
        if (w.flag(60) && w.flag(50))
            for (int i = 0; i < 6; ++i) if (w.flag(40)) w.any(7);
        // quantizer
        const bool lossless = chance(10);
        w.put(lossless ? 0 : static_cast<uint32_t>(pick(max_q + 1)), 8);
        for (int i = 0; i < 3; ++i)
            if (!lossless && chance(15)) w.put(1, 1), w.any(5);
            else w.put(0, 1);
        // segmentation
        GenBool::split_percent = -1;
        if (w.flag(35)) {
            const auto prob = [&] { if (w.flag(70)) w.put(static_cast<uint32_t>(1 + pick(255)), 8); };
            if (w.flag(60)) {
                for (int i = 0; i < 7; ++i) prob();
                if (w.flag(!key && !resilient && !intra ? 50 : 0)) for (int i = 0; i < 3; ++i) prob();
            }
            if (w.flag(60)) {
                const bool skips = chance(30);
                const bool abs = w.flag(50);
                for (int i = 0; i < 8; ++i) {
                    if (w.flag(30)) w.put(static_cast<uint32_t>(pick(abs ? max_q + 1 : 40)), 8), w.put(!abs && chance(50), 1);
                    if (w.flag(30)) w.any(6), w.put(!abs && chance(50), 1);
                    if (w.flag(20)) w.any(2);
                    w.flag(skips ? 30 : 0);
                }
            }
            GenBool::split_percent = 0; // skipped segments must not have smaller blocks
        }
        // tiles
        const int sb = (((size.w + 7) >> 3) + 7) >> 3;
        int min_log2 = 0, max_log2 = 1;
        while ((64 << min_log2) < sb) ++min_log2;
        while ((sb >> max_log2) >= 4) ++max_log2;
        --max_log2;
        int cols = min_log2, rows = 0;
        while (cols < max_log2 && w.flag(60)) ++cols;
        if (w.flag(40)) rows = 1 + static_cast<int>(w.flag(50));
        tiles = static_cast<size_t>(1) << (cols + rows);
        return refresh;
    }

    // One frame that the decoder accepts, so all rules of conformance that it checks are kept
    Bytes frame(bool key, bool show, bool resize) {
        for (int tries = 0;;) {
            const Size old = size;
            if (key && (resize || tries > 40)) size = random_size();
            BitWriter w;
            const uint32_t refresh = header(w, key, show, resize);
            BitWriter f = w;
            f.put(1, 16);
            Bytes fake = f.out;
            fake.push_back(0);
            for (size_t i = 1; i < tiles; ++i) fake.insert(fake.end(), {0, 0, 0, 1, 0});
            fake.push_back(0);

            GenBool::parts.clear();
            GenBool::too_large = false;
            GenBool::dec = &dec;
            GenBool::sharpness = chance(60) ? 256 : 128 + pick(180);
            const bool ok = dec.decode_chunk(fake.data(), fake.size(), [](const Picture&) {});
            if (!ok || GenBool::too_large || GenBool::parts.size() != tiles + 1) {
                ++retries;
                if (++tries % 20 == 0) max_q = std::max(8, max_q * 3 / 4);
                key |= tries > 100; // the saved probabilities make too many large coefficients
                size = old;
                GenBool::replay = true;
                dec.reset();
                for (const Bytes& d : done)
                    if (!dec.decode_chunk(d.data(), d.size(), [](const Picture&) {})) std::abort();
                GenBool::replay = false;
                continue;
            }
            for (BoolEncoder& p : GenBool::parts) p.finish();
            const Bytes& ch = GenBool::parts[0].out;
            w.put(static_cast<uint32_t>(ch.size()), 16);
            Bytes out = w.out;
            out.insert(out.end(), ch.begin(), ch.end());
            for (size_t i = 1; i <= tiles; ++i) {
                const Bytes& t = GenBool::parts[i].out;
                if (i < tiles) for (int s = 24; s >= 0; s -= 8) out.push_back(static_cast<uint8_t>(t.size() >> s));
                out.insert(out.end(), t.begin(), t.end());
            }
            for (int i = 0; i < 8; ++i) if ((refresh >> i) & 1) slots[i] = size;
            done.push_back(out);
            if (verbose) GenBool::describe(packet);
            return out;
        }
    }
    size_t retries = 0, packet = 0;
    bool verbose = false;
    std::vector<Bytes> done;

    Bytes show_existing(int slot) {
        BitWriter w;
        w.put(2, 2);
        w.put(static_cast<uint32_t>(fmt.profile & 1), 1);
        w.put(static_cast<uint32_t>(fmt.profile >> 1), 1);
        if (fmt.profile == 3) w.put(0, 1);
        w.put(1, 1);
        w.put(static_cast<uint32_t>(slot), 3);
        w.put(0, 8);
        dec.decode_chunk(w.out.data(), w.out.size(), [](const Picture&) {});
        done.push_back(w.out);
        return w.out;
    }
};

static void put_le(FILE* f, uint64_t v, int bytes) { while (bytes-- > 0) std::fputc(static_cast<int>(v & 255), f), v >>= 8; }

int main(int argc, char** argv) {
    if (argc < 3) return 2;
    rng.seed(static_cast<unsigned>(std::atoi(argv[1])));
    static constexpr Format kFormats[] = {{0, 8, 1, 1, false},  {1, 8, 0, 0, false},  {1, 8, 1, 0, false},  {1, 8, 0, 1, false},
                                          {1, 8, 0, 0, true},   {2, 10, 1, 1, false}, {2, 12, 1, 1, false}, {3, 10, 0, 0, false},
                                          {3, 12, 1, 0, false}, {3, 10, 0, 1, false}};
    auto g = std::make_unique<Generator>();
    const int profile = argc > 3 ? std::atoi(argv[3]) : -1;
    do g->fmt = kFormats[profile < 0 && chance(50) ? 0 : pick(10)]; while (profile >= 0 && g->fmt.profile != profile);
    g->size = Generator::random_size();
    g->max_q = chance(50) ? 60 : 255;

    g->verbose = argc > 4;

    std::vector<Bytes> packets;
    const int count = 6 + pick(12), resize_percent = chance(50) ? 0 : 25;
    Size first = g->size;
    for (int n = 0; n < count; ++n) {
        std::vector<Bytes> frames;
        g->packet = packets.size();
        if (n && chance(8)) {
            frames.push_back(g->show_existing(pick(8)));
        } else {
            for (int hidden = chance(30) ? 1 + pick(2) : 0; hidden > 0 && n; --hidden)
                frames.push_back(g->frame(chance(5), false, chance(resize_percent)));
            frames.push_back(g->frame(n == 0 || chance(4), true, n && chance(resize_percent)));
        }
        if (n == 0) first = g->size;
        Bytes p;
        for (const Bytes& f : frames) p.insert(p.end(), f.begin(), f.end());
        if (frames.size() > 1) {
            const uint8_t mark = static_cast<uint8_t>(0xc0 | (3 << 3) | (frames.size() - 1));
            p.push_back(mark);
            for (const Bytes& f : frames) for (int s = 0; s < 32; s += 8) p.push_back(static_cast<uint8_t>(f.size() >> s));
            p.push_back(mark);
        }
        packets.push_back(std::move(p));
    }

    FILE* f = std::fopen(argv[2], "wb");
    if (!f) return 2;
    std::fwrite("DKIF\0\0\x20\0VP90", 1, 12, f);
    put_le(f, static_cast<uint64_t>(first.w), 2);
    put_le(f, static_cast<uint64_t>(first.h), 2);
    put_le(f, 25, 4);
    put_le(f, 1, 4);
    put_le(f, packets.size(), 4);
    put_le(f, 0, 4);
    for (size_t i = 0; i < packets.size(); ++i) {
        put_le(f, packets[i].size(), 4);
        put_le(f, i, 8);
        std::fwrite(packets[i].data(), 1, packets[i].size(), f);
    }
    std::fclose(f);
    std::printf("seed %s: %zu packets, profile %d, %d bit, %dx%d, %zu retries\n", argv[1], packets.size(), g->fmt.profile,
                g->fmt.depth, first.w, first.h, g->retries);
    return 0;
}
