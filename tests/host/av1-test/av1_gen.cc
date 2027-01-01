// Writes an AV1 key frame or intra-only frame with a random header and random tile data. The symbols follow from
// the CDFs, so that such frames use all tools and block sizes, also combinations that encoders do not write.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Usage: av1_gen seed picture.obu

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

struct Bits {
    std::vector<uint8_t> out;
    int used = 0; // bits of the last byte

    void put(uint32_t v, int n) {
        while (n-- > 0) {
            if (!used) out.push_back(0);
            out.back() |= static_cast<uint8_t>(((v >> n) & 1) << (7 - used));
            used = (used + 1) & 7;
        }
    }
    void put_su(int v, int n) { put(static_cast<uint32_t>(v) & ((1u << n) - 1), n); }
    void put_ns(uint32_t v, uint32_t n) {
        int w = 0;
        while (n >> w) ++w;
        const uint32_t m = (1u << w) - n;
        if (v < m) put(v, w - 1);
        else put(v + m, w);
    }
    void align() { used = 0; }
    void trailing() {
        put(1, 1);
        align();
    }
};

static std::mt19937 rng;
static int rnd(int lo, int hi) { return lo + static_cast<int>(rng() % static_cast<uint32_t>(hi - lo + 1)); }
static bool chance(int percent) { return rnd(0, 99) < percent; }

static void put_obu(std::vector<uint8_t>& out, int type, const std::vector<uint8_t>& body) {
    out.push_back(static_cast<uint8_t>(type << 3 | 2));
    size_t n = body.size();
    do {
        out.push_back(static_cast<uint8_t>((n & 127) | (n > 127 ? 128 : 0)));
        n >>= 7;
    } while (n);
    out.insert(out.end(), body.begin(), body.end());
}

static int log2_up(int size, int target) {
    int k = 0;
    while (size << k < target) ++k;
    return k;
}

int main(int argc, char** argv) {
    if (argc < 3) return 2;
    rng.seed(static_cast<uint32_t>(std::strtoul(argv[1], nullptr, 10)));

    // Sequence header
    const int profile = rnd(0, 2), depth = profile == 2 ? (chance(60) ? 12 : 10 - 2 * rnd(0, 1)) : 8 + 2 * rnd(0, 1);
    const bool mono = profile != 1 && chance(10);
    int sx = 1, sy = 1;
    if (profile == 1) sx = sy = 0;
    if (profile == 2) {
        sx = depth == 12 && !mono ? rnd(0, 1) : 1;
        sy = depth == 12 && !mono ? sx && chance(50) : 0;
    }
    const bool reduced = chance(50), sb128 = chance(50), superres_on = chance(40), cdef_on = chance(80), lr_on = chance(80), grain_on = chance(40);
    const int w = chance(20) ? rnd(1, 40) : rnd(16, 400), h = chance(20) ? rnd(1, 40) : rnd(16, 300);
    const bool separate_uv = !mono && chance(50);
    Bits s;
    s.put(static_cast<uint32_t>(profile), 3);
    const bool still = reduced || chance(30);
    s.put(still, 1);
    s.put(reduced, 1);
    if (reduced) {
        s.put(8, 5);
    } else {
        s.put(0, 1); // timing_info_present_flag
        s.put(0, 1); // initial_display_delay_present_flag
        s.put(0, 5);
        s.put(0, 12);
        s.put(8, 5); // seq_level_idx
        s.put(0, 1); // seq_tier
    }
    s.put(9, 4);
    s.put(9, 4);
    s.put(static_cast<uint32_t>(w - 1), 10);
    s.put(static_cast<uint32_t>(h - 1), 10);
    if (!reduced) s.put(0, 1); // frame_id_numbers_present_flag
    s.put(sb128, 1);
    s.put(chance(80), 1); // enable_filter_intra
    s.put(chance(80), 1); // enable_intra_edge_filter
    if (!reduced) {
        s.put(0, 4);
        s.put(0, 1); // enable_order_hint
        s.put(1, 1); // seq_choose_screen_content_tools
        s.put(1, 1); // seq_choose_integer_mv
    }
    s.put(superres_on, 1);
    s.put(cdef_on, 1);
    s.put(lr_on, 1);
    s.put(depth > 8, 1);
    if (profile == 2 && depth > 8) s.put(depth == 12, 1);
    if (profile != 1) s.put(mono, 1);
    s.put(0, 1); // color_description_present_flag
    s.put(chance(50), 1); // color_range
    if (!mono) {
        if (profile == 2 && depth == 12) {
            s.put(static_cast<uint32_t>(sx), 1);
            if (sx) s.put(static_cast<uint32_t>(sy), 1);
        }
        if (sx && sy) s.put(0, 2);
        s.put(separate_uv, 1);
    }
    s.put(grain_on, 1);
    s.trailing();

    // Frame header
    Bits f;
    const bool intra_only = !still && chance(50), hidden = !still && chance(30);
    if (!reduced) {
        f.put(0, 1); // show_existing_frame
        f.put(intra_only ? 2 : 0, 2);
        f.put(!hidden, 1); // show_frame
        if (hidden) f.put(1, 1); // showable_frame
        if (intra_only || hidden) f.put(chance(50), 1); // error_resilient_mode
    }
    f.put(chance(10), 1); // disable_cdf_update
    const bool no_cdf_update = f.out.back() >> ((8 - f.used) & 7) & 1;
    const bool screen = chance(40);
    f.put(screen, 1);
    if (screen) f.put(1, 1); // force_integer_mv of the frame
    if (!reduced) f.put(0, 1); // frame_size_override_flag
    if (intra_only || hidden) f.put(0x7f, 8); // refresh_frame_flags
    int width = w;
    bool scaled = false;
    if (superres_on) {
        const int denom = rnd(9, 16), sw = (w * 8 + denom / 2) / denom;
        scaled = chance(60) && sw < w && sw >= 16;
        f.put(scaled, 1);
        if (scaled) {
            f.put(static_cast<uint32_t>(denom - 9), 3);
            width = sw;
        }
    }
    f.put(0, 1); // render_and_frame_size_different
    constexpr bool intrabc = false; // random vectors are rarely valid
    if (screen && !scaled) f.put(intrabc, 1);
    if (!reduced && !no_cdf_update) f.put(chance(50), 1); // disable_frame_end_update_cdf

    // Tiles
    const int mi_cols = 2 * ((width + 7) >> 3), mi_rows = 2 * ((h + 7) >> 3), sb = sb128 ? 5 : 4;
    const int sb_cols = (mi_cols + (1 << sb) - 1) >> sb, sb_rows = (mi_rows + (1 << sb) - 1) >> sb;
    int cols = 0, rows = 0, cols_log2 = 0, rows_log2 = 0;
    const bool uniform = chance(60);
    f.put(uniform, 1);
    if (uniform) {
        for (; cols_log2 < log2_up(1, std::min(sb_cols, 64)); ++cols_log2) {
            const bool more = chance(40);
            f.put(more, 1);
            if (!more) break;
        }
        for (; rows_log2 < log2_up(1, std::min(sb_rows, 64)); ++rows_log2) {
            const bool more = chance(40);
            f.put(more, 1);
            if (!more) break;
        }
        const int tw = (sb_cols + (1 << cols_log2) - 1) >> cols_log2, th = (sb_rows + (1 << rows_log2) - 1) >> rows_log2;
        cols = (sb_cols + tw - 1) / tw;
        rows = (sb_rows + th - 1) / th;
    } else {
        int widest = 0;
        for (int at = 0; at < sb_cols; ++cols) {
            const int max = std::min(sb_cols - at, 4096 >> (sb + 2)), n = rnd(1, max);
            f.put_ns(static_cast<uint32_t>(n - 1), static_cast<uint32_t>(max));
            widest = std::max(widest, n);
            at += n;
        }
        for (int at = 0; at < sb_rows; ++rows) {
            const int max = std::min(sb_rows - at, std::max(sb_rows * sb_cols / widest, 1)), n = rnd(1, max);
            f.put_ns(static_cast<uint32_t>(n - 1), static_cast<uint32_t>(max));
            at += n;
        }
        cols_log2 = log2_up(1, cols);
        rows_log2 = log2_up(1, rows);
    }
    if (cols_log2 || rows_log2) {
        f.put(0, cols_log2 + rows_log2);
        f.put(3, 2); // sizes of 4 bytes
    }

    // Quantizers and segments
    const int base_q = chance(10) ? 0 : chance(50) ? rnd(1, 60) : rnd(1, 255);
    bool deltas = false;
    const auto put_delta = [&] {
        const int d = chance(25) ? rnd(-20, 20) : 0;
        f.put(d != 0, 1);
        if (d) f.put_su(d, 7);
        deltas = deltas || d;
    };
    f.put(static_cast<uint32_t>(base_q), 8);
    put_delta();
    if (!mono) {
        const bool diff = separate_uv && chance(50);
        if (separate_uv) f.put(diff, 1);
        for (int i = 0; i < (diff ? 4 : 2); ++i) put_delta();
    }
    const bool qm = chance(40);
    f.put(qm, 1);
    if (qm)
        for (int i = 0; i < (separate_uv ? 3 : 2); ++i) f.put(static_cast<uint32_t>(rnd(0, 15)), 4);
    const bool segments = chance(40);
    f.put(segments, 1);
    bool lossless[8];
    for (int i = 0; i < 8; ++i) {
        int q = base_q;
        for (int k = 0; segments && k < 8; ++k) {
            // Each id up to the last one may be read, so the last segment always has a feature
            const bool on = (i == 7 && k == 0) || (k < 5 ? chance(30) : k == 6 && chance(3));
            f.put(on, 1);
            if (!on) continue;
            static constexpr int kBits[5] = {8, 6, 6, 6, 6};
            if (k < 5) {
                const int v = k ? rnd(-63, 63) : chance(20) ? -255 : rnd(-60, 60);
                f.put_su(v, kBits[k] + 1);
                if (!k) q = std::clamp(base_q + v, 0, 255);
            }
        }
        lossless[i] = q == 0 && !deltas;
    }
    const bool coded_lossless = std::all_of(lossless, lossless + 8, [](bool b) { return b; });
    const bool delta_q = base_q > 0 && !coded_lossless && chance(40);
    if (base_q > 0) f.put(delta_q, 1);
    if (delta_q) {
        f.put(static_cast<uint32_t>(rnd(0, 3)), 2);
        const bool delta_lf = chance(70);
        if (!intrabc) f.put(delta_lf, 1);
        if (delta_lf) {
            f.put(static_cast<uint32_t>(rnd(0, 3)), 2);
            f.put(chance(50), 1);
        }
    }

    // Filters
    if (!coded_lossless) {
        const int a = chance(20) ? 0 : rnd(0, 63), b = chance(20) ? 0 : rnd(0, 63);
        f.put(static_cast<uint32_t>(a), 6);
        f.put(static_cast<uint32_t>(b), 6);
        if (!mono && (a || b)) {
            f.put(static_cast<uint32_t>(chance(20) ? 0 : rnd(0, 63)), 6);
            f.put(static_cast<uint32_t>(chance(20) ? 0 : rnd(0, 63)), 6);
        }
        f.put(static_cast<uint32_t>(chance(50) ? 0 : rnd(0, 7)), 3);
        const bool enabled = chance(60), update = chance(50);
        f.put(enabled, 1);
        if (enabled) f.put(update, 1);
        for (int i = 0; enabled && update && i < 10; ++i) {
            const bool on = chance(50);
            f.put(on, 1);
            if (on) f.put_su(rnd(-63, 63), 7);
        }
        if (cdef_on) {
            f.put(static_cast<uint32_t>(rnd(0, 3)), 2);
            const int bits = rnd(0, 3);
            f.put(static_cast<uint32_t>(bits), 2);
            for (int i = 0; i < (mono ? 1 : 2) << bits; ++i) f.put(chance(20) ? 0u : static_cast<uint32_t>(rnd(0, 63)), 6);
        }
    }
    if (lr_on && (!coded_lossless || scaled)) {
        bool used = false, chroma = false;
        for (int p = 0; p < (mono ? 1 : 3); ++p) {
            const int t = rnd(0, 3);
            f.put(static_cast<uint32_t>(t), 2);
            used = used || t;
            chroma = chroma || (p && t);
        }
        if (used) {
            const bool shift = chance(40);
            f.put(shift, 1);
            if (!sb128 && shift) f.put(chance(50), 1);
            if (sx && sy && chroma) f.put(chance(50), 1);
        }
    }
    if (!coded_lossless) f.put(chance(80), 1); // tx_mode_select
    f.put(chance(20), 1); // reduced_tx_set

    if (grain_on) {
        const bool apply = chance(80);
        f.put(apply, 1);
        if (apply) {
            f.put(rng() & 0xffff, 16);
            const auto points = [&](int max) {
                const int n = chance(20) ? 0 : rnd(1, max);
                f.put(static_cast<uint32_t>(n), 4);
                int at = rnd(0, 20);
                for (int i = 0; i < n; ++i) {
                    f.put(static_cast<uint32_t>(at), 8);
                    f.put(static_cast<uint32_t>(rnd(0, 255)), 8);
                    at += rnd(1, (255 - at - (n - i)) / (n - i) + 1);
                }
                return n;
            };
            int n[3] = {points(14), 0, 0};
            const bool from_luma = !mono && chance(25);
            if (!mono) f.put(from_luma, 1);
            if (!mono && !from_luma && !(sx && sy && !n[0])) {
                if (sx && sy) { // both or none
                    for (int c = 1; c < 3; ++c) {
                        n[c] = 1;
                        f.put(1, 4);
                        f.put(rng() & 255, 8);
                        f.put(rng() & 255, 8);
                    }
                } else {
                    for (int c = 1; c < 3; ++c) n[c] = points(10);
                }
            }
            f.put(static_cast<uint32_t>(rnd(0, 3)), 2);
            const int lag = rnd(0, 3), count = 2 * lag * (lag + 1);
            f.put(static_cast<uint32_t>(lag), 2);
            const auto coefs = [&](int k) { while (k-- > 0) f.put(static_cast<uint32_t>(rnd(108, 148)), 8); };
            if (n[0]) coefs(count);
            for (int c = 1; c < 3; ++c)
                if (n[c] || from_luma) coefs(count + (n[0] > 0));
            f.put(static_cast<uint32_t>(rnd(0, 3)), 2);
            f.put(static_cast<uint32_t>(rnd(0, 3)), 2);
            for (int c = 1; c < 3; ++c) {
                if (!n[c]) continue;
                f.put(rng() & 255, 8);
                f.put(rng() & 255, 8);
                f.put(rng() & 511, 9);
            }
            f.put(chance(70), 1);
            f.put(chance(50), 1);
        }
    }
    f.align();

    // Tile group; the tiles have more data than they can need
    const int tiles = cols * rows;
    if (tiles > 1) f.put(0, 1);
    f.align();
    for (int t = 0; t < tiles; ++t) {
        const size_t size = static_cast<size_t>(rnd(1, 2)) * static_cast<size_t>(w * h * 6 / tiles) + 64;
        if (t < tiles - 1)
            for (int i = 0; i < 4; ++i) f.out.push_back(static_cast<uint8_t>((size - 1) >> (8 * i)));
        for (size_t i = 0; i < size; ++i) f.out.push_back(static_cast<uint8_t>(rng() >> 7));
    }

    std::vector<uint8_t> out;
    put_obu(out, 2, {});
    put_obu(out, 1, s.out);
    put_obu(out, 6, f.out);
    if (hidden) { // then a header that shows one of its slots
        Bits e;
        e.put(1, 1);
        e.put(static_cast<uint32_t>(rnd(0, 6)), 3);
        e.trailing();
        put_obu(out, 3, e.out);
    }
    FILE* file = std::fopen(argv[2], "wb");
    if (!file) return 2;
    std::fwrite(out.data(), 1, out.size(), file);
    std::fclose(file);
    return 0;
}
