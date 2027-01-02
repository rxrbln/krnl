// AV1 motion fields, predictor stacks and motion vector syntax (sections 7.9 and 7.10).
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

// Included inside av1_detail::Decoder.
    enum InterMode {
        NEARESTMV = 14, NEARMV, GLOBALMV, NEWMV, NEAREST_NEARESTMV, NEAR_NEARMV, NEAREST_NEWMV,
        NEW_NEARESTMV, NEAR_NEWMV, NEW_NEARMV, GLOBAL_GLOBALMV, NEW_NEWMV,
    };

    int ref_distance(int ref) const {
        return seq_.relative_dist(hdr_.ref_order_hint[ref], hdr_.order_hint);
    }

    static Mv scale_motion(const MotionField& src, int distance) {
        const int scale = std::clamp(distance, -31, 31) * (16384 / src.distance);
        const auto component = [scale](int v) {
            const int64_t product = int64_t(v) * scale;
            const int rounded = static_cast<int>(((product < 0 ? -product : product) + 8192) >> 14);
            return static_cast<int16_t>(std::clamp(product < 0 ? -rounded : rounded, -16383, 16383));
        };
        return {component(src.mv.row), component(src.mv.col)};
    }

    bool project_reference(int ref, int sign) {
        const Picture* p = reference(ref);
        if (!p || p->header.intra() || p->header.mi_cols != hdr_.mi_cols || p->header.mi_rows != hdr_.mi_rows)
            return false;
        const int distance = ref_distance(ref);
        if (std::abs(distance) > 31 || p->motion.size() != cur_->motion.size()) return true;

        const int w = hdr_.mi_cols / 2, h = hdr_.mi_rows / 2;
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                const MotionField& src = p->motion[y * w + x];
                if (src.distance <= 0 || src.distance > 31) continue;
                const Mv step = scale_motion(src, sign * distance);
                const int row = y + sign * (step.row / 64), col = x + sign * (step.col / 64);
                // A projection stays in the same 64-row band, but may cross
                // horizontally into either of the two neighbouring 64x64s.
                if (row < 0 || row >= h || col < 0 || col >= w ||
                    (row >> 3) != (y >> 3) || std::abs((col >> 3) - (x >> 3)) > 1) continue;
                cur_->motion[row * w + col] = src;
            }
        }
        return true;
    }

    void project_motion() {
        if (!hdr_.use_ref_frame_mvs) return;
        // All tiles sample this field read-only until finish_frame replaces it
        // with this picture's motion vectors for use by later pictures.
        cur_->motion.assign(size_t(hdr_.mi_cols / 2) * (hdr_.mi_rows / 2), MotionField{});
        const Picture* last = reference(1);
        if (last && last->header.ref_order_hint[7] != hdr_.ref_order_hint[4]) project_reference(1, -1);
        int remaining = 2;
        for (int ref = 5; ref <= 7 && remaining; ++ref)
            if (ref_distance(ref) > 0 && project_reference(ref, 1)) --remaining;
        if (remaining) project_reference(2, -1);
    }

    Mv lower_precision(Mv mv, bool intrabc = false) const {
        if (!intrabc && hdr_.allow_high_precision_mv) return mv;
        const bool integer = intrabc || hdr_.force_integer_mv;
        const auto lower = [integer](int v) {
            const int mag = integer ? ((std::abs(v) + 3) & ~7) : (std::abs(v) & ~1);
            return static_cast<int16_t>(v < 0 ? -mag : mag);
        };
        return {lower(mv.row), lower(mv.col)};
    }

    Mv global_mv(const Block& b, int ref) const {
        if (ref == INTRA_FRAME || !hdr_.gm_type[ref]) return {};
        const auto& g = hdr_.gm_params[ref];
        if (hdr_.gm_type[ref] == 1)
            return lower_precision({static_cast<int16_t>(g[0] >> 13), static_cast<int16_t>(g[1] >> 13)});

        // The displacement of the central luma sample represents a warped
        // block in the predictor stack. Round symmetrically at the selected precision.
        const int x = b.col * 4 + b.w4 * 2 - 1, y = b.row * 4 + b.h4 * 2 - 1;
        const auto component = [&](int i) {
            const int64_t v = int64_t(g[i]) + int64_t(g[2 + 2 * i]) * x + int64_t(g[3 + 2 * i]) * y -
                              int64_t(i ? y : x) * 65536;
            const int shift = hdr_.allow_high_precision_mv ? 13 : 14;
            const int mag = static_cast<int>(((v < 0 ? -v : v) + (1 << (shift - 1))) >> shift) *
                            (hdr_.allow_high_precision_mv ? 1 : 2);
            return static_cast<int16_t>(std::clamp(v < 0 ? -mag : mag, -16384, 16384));
        };
        return lower_precision({component(1), component(0)});
    }

    struct InterMvStack {
        static constexpr int kClose = 640;
        struct Entry {
            Mv mv[2];
            int weight = 0;
        } entries[8];
        Mv global[2];
        int count = 0, new_ctx = 0, ref_ctx = 0, zero_ctx = 0;

        void add(Mv a, Mv b, int weight) {
            for (int i = 0; i < count; ++i) {
                if (entries[i].mv[0] == a && entries[i].mv[1] == b) {
                    entries[i].weight += weight;
                    return;
                }
            }
            if (count < 8) entries[count++] = {{a, b}, weight};
        }

        void sort(int begin, int end) {
            for (int i = begin + 1; i < end; ++i) {
                for (int j = i; j > begin && entries[j - 1].weight < entries[j].weight; --j)
                    std::swap(entries[j - 1], entries[j]);
            }
        }

        int drl_context(int i) const {
            if (entries[i].weight < kClose) return 2;
            return entries[i + 1].weight < kClose;
        }
    };

    void temporal_candidates(const Block& b, InterMvStack& s) const {
        const auto sample = [&](int dr, int dc) {
            const int row = (b.row + dr) | 1, col = (b.col + dc) | 1;
            if (!is_inside(row, col)) return;
            if (!dr && !dc) s.zero_ctx = 1;
            const MotionField& src = cur_->motion[(row / 2) * (hdr_.mi_cols / 2) + col / 2];
            if (!src.distance) return;
            Mv mv[2];
            bool close = true;
            for (int i = 0; i <= (b.ref2 > 0); ++i) {
                const int ref = i ? b.ref2 : b.ref;
                mv[i] = lower_precision(scale_motion(src, seq_.relative_dist(hdr_.order_hint, hdr_.ref_order_hint[ref])));
                if (std::abs(mv[i].row - s.global[i].row) >= 16 || std::abs(mv[i].col - s.global[i].col) >= 16) close = false;
            }
            if (!dr && !dc) s.zero_ctx = !close;
            s.add(mv[0], mv[1], 2);
        };
        for (int y = 0; y < std::min(16, b.h4); y += b.h4 >= 16 ? 4 : 2)
            for (int x = 0; x < std::min(16, b.w4); x += b.w4 >= 16 ? 4 : 2) sample(y, x);
        if (b.w4 >= 2 && b.h4 >= 2 && b.w4 < 16 && b.h4 < 16) {
            const auto extra = [&](int dr, int dc) {
                const int r = (b.row & 15) + dr, c = (b.col & 15) + dc;
                if (r >= 0 && r < 16 && c >= 0 && c < 16) sample(dr, dc);
            };
            extra(b.h4, -2);
            extra(b.h4, b.w4);
            extra(b.h4 - 2, b.w4);
        }
    }

    // If exact matches were scarce, take the closest visible edges again.
    // For a pair, prefer matches of the same reference separately for each list.
    void extra_candidates(const Block& b, InterMvStack& s) {
        struct Partial {
            Mv same[2], other[2];
            int n = 0, m = 0;
            Mv get(int i, Mv fallback) const {
                if (i < n) return same[i];
                return i - n < m ? other[i - n] : fallback;
            }
        } pool[2];
        const bool pair = b.ref2 > 0;
        const int end = std::min({16, b.w4, b.h4, hdr_.mi_rows - b.row, hdr_.mi_cols - b.col});
        for (int side = 0; side < 2; ++side) {
            for (int pos = 0; pos < end && s.count < 2;) {
                const int row = b.row + (side ? pos : -1), col = b.col + (side ? -1 : pos);
                if (!is_inside(row, col)) break;
                const ModeInfo& m = mode_info(row, col);
                for (int src = 0; src < 2; ++src) {
                    const int from = src ? m.ref2 : m.ref;
                    if (from <= INTRA_FRAME) continue;
                    for (int i = 0; i <= pair; ++i) {
                        const int to = i ? b.ref2 : b.ref;
                        Mv mv = src ? m.mv2 : m.mv;
                        Partial& p = pool[i];
                        if (pair && from == to && p.n < 2) {
                            p.same[p.n++] = mv;
                            continue;
                        }
                        if ((ref_distance(from) > 0) != (ref_distance(to) > 0)) {
                            mv.row = -mv.row;
                            mv.col = -mv.col;
                        }
                        if (!pair) {
                            int j = 0;
                            while (j < s.count && !(s.entries[j].mv[0] == mv)) ++j;
                            if (j == s.count) s.entries[s.count++] = {{mv, {}}, 2};
                        } else if (p.m < 2) p.other[p.m++] = mv;
                    }
                }
                pos += side ? tab::block_h4[m.size] : tab::block_w4[m.size];
            }
        }
        if (pair) {
            for (int i = 0; s.count < 2; ++i) {
                const Mv a = pool[0].get(i, s.global[0]), c = pool[1].get(i, s.global[1]);
                if (i == 0 && s.count && s.entries[0].mv[0] == a && s.entries[0].mv[1] == c) continue;
                s.entries[s.count++] = {{a, c}, 2};
            }
        } else {
            // Single-reference padding is not counted for DRL signalling.
            for (int i = s.count; i < 2; ++i) s.entries[i].mv[0] = s.global[0];
        }
    }

    void build_mv_stack(const Block& b, InterMvStack& s, int ref) {
        const bool copy = ref == INTRA_FRAME, pair = !copy && b.ref2 > 0;
        s.global[0] = global_mv(b, ref);
        if (pair) s.global[1] = global_mv(b, b.ref2);
        bool matched[2] = {}, saw_new = false;
        const auto point = [&](int side, int row, int col, int weight) {
            if (!is_inside(row, col)) return;
            const ModeInfo& m = mode_info(row, col);
            if (!m.is_inter) return;
            Mv a = m.mv, c;
            if (pair) {
                if (m.ref != ref || m.ref2 != b.ref2) return;
                c = m.mv2;
                if (m.y_mode == GLOBAL_GLOBALMV) {
                    if (hdr_.gm_type[ref] > 1) a = s.global[0];
                    if (hdr_.gm_type[b.ref2] > 1) c = s.global[1];
                }
            } else {
                if (m.ref != ref && (copy || m.ref2 != ref)) return;
                if (m.ref != ref) a = m.mv2;
                if ((m.y_mode == GLOBALMV || m.y_mode == GLOBAL_GLOBALMV) && hdr_.gm_type[ref] > 1 &&
                    tab::block_w4[m.size] >= 2 && tab::block_h4[m.size] >= 2) a = s.global[0];
            }
            matched[side] = true;
            if (m.y_mode == NEWMV || m.y_mode == NEW_NEWMV || (m.y_mode >= NEAREST_NEWMV && m.y_mode <= NEW_NEARMV))
                saw_new = true;
            s.add(lower_precision(a, copy), lower_precision(c, copy), weight);
        };
        const auto scan = [&](int side, int delta) {
            const int len = side ? b.h4 : b.w4, along = side ? b.row : b.col, across = side ? b.col : b.row;
            const int end = std::min({len, (side ? hdr_.mi_rows : hdr_.mi_cols) - along, 16});
            const bool far = delta < -1;
            if (far) delta += across & 1;
            for (int i = 0; i < end;) {
                const int pos = along + i + (far ? 1 - (along & 1) : 0);
                const int row = side ? pos : across + delta, col = side ? across + delta : pos;
                if (!is_inside(row, col)) break;
                const int size = mode_info(row, col).size;
                int step = std::min<int>(len, side ? tab::block_h4[size] : tab::block_w4[size]);
                if (far) step = std::max(2, step);
                if (len >= 16) step = std::max(4, step);
                point(side, row, col, step * 2);
                i += step;
            }
        };

        scan(0, -1);
        scan(1, -1);
        if (std::max(b.w4, b.h4) <= 16) point(0, b.row - 1, b.col + b.w4, 4);
        const int close = matched[0] + matched[1], nearest = s.count;
        const bool new_close = saw_new;
        for (int i = 0; i < nearest; ++i) s.entries[i].weight += InterMvStack::kClose;

        if (!copy && hdr_.use_ref_frame_mvs) temporal_candidates(b, s);
        point(0, b.row - 1, b.col - 1, 4);
        scan(0, -3);
        scan(1, -3);
        if (b.h4 > 1) scan(0, -5);
        if (b.w4 > 1) scan(1, -5);
        const int total = matched[0] + matched[1];
        s.new_ctx = close ? 2 * close + 1 - new_close : std::min(total, 1);
        s.ref_ctx = close == 2 ? 5 : 2 * close + total;

        s.sort(0, nearest);
        s.sort(nearest, s.count);
        if (!copy && s.count < 2) extra_candidates(b, s);
        const auto clamp = [](int v, int pos, int size4, int end) {
            const int border = 128 + size4 * 32;
            return static_cast<int16_t>(std::clamp(v, -pos * 32 - border, (end - size4 - pos) * 32 + border));
        };
        for (int i = 0; i < s.count; ++i) {
            for (int j = 0; j <= pair; ++j) {
                Mv& mv = s.entries[i].mv[j];
                mv.row = clamp(mv.row, b.row, b.h4, hdr_.mi_rows);
                mv.col = clamp(mv.col, b.col, b.w4, hdr_.mi_cols);
            }
        }
    }

    int read_inter_mv_component(int c, bool intrabc = false) {
        const bool sign = sd_.boolean(cdf_.mv_sign[c]);
        const int cls = sd_.symbol<11>(cdf_.mv_class[c]);
        int d = 0;
        if (cls) {
            for (int i = 0; i < cls; ++i) d |= sd_.boolean(cdf_.mv_bit[c][i]) << i;
        } else d = sd_.boolean(cdf_.mv_class0_bit[c]);
        int fraction = 3, hp = 1;
        if (!intrabc && !hdr_.force_integer_mv)
            fraction = sd_.symbol<4>(cls ? cdf_.mv_fr[c] : cdf_.mv_class0_fr[c][d]);
        if (!intrabc && hdr_.allow_high_precision_mv)
            hp = sd_.boolean(cls ? cdf_.mv_hp[c] : cdf_.mv_class0_hp[c]);
        const int magnitude = (cls ? 8 << cls : 0) + d * 8 + fraction * 2 + hp + 1;
        return sign ? -magnitude : magnitude;
    }

    bool read_inter_mv(Block& b) {
        InterMvStack s;
        build_mv_stack(b, s, b.ref);
        if (b.skip_mode) b.y_mode = NEAREST_NEARESTMV;
        else if (hdr_.seg_active(b.segment, SEG_SKIP) || hdr_.seg_active(b.segment, SEG_GLOBALMV)) b.y_mode = GLOBALMV;
        else if (b.ref2 > 0) {
            static constexpr uint8_t map[3][5] = {{0, 1, 1, 1, 1}, {1, 2, 3, 4, 4}, {4, 4, 5, 6, 7}};
            const int ctx = map[s.ref_ctx >> 1][std::min(s.new_ctx, 4)];
            b.y_mode = NEAREST_NEARESTMV + sd_.symbol<8>(cdf_.compound_mode[ctx]);
        } else if (!sd_.boolean(cdf_.new_mv[s.new_ctx])) b.y_mode = NEWMV;
        else if (!sd_.boolean(cdf_.zero_mv[s.zero_ctx])) b.y_mode = GLOBALMV;
        else b.y_mode = sd_.boolean(cdf_.ref_mv[s.ref_ctx]) ? NEARMV : NEARESTMV;

        const bool near = b.y_mode == NEARMV || b.y_mode == NEAR_NEARMV ||
                          b.y_mode == NEAR_NEWMV || b.y_mode == NEW_NEARMV;
        int idx = near;
        if (near || b.y_mode == NEWMV || b.y_mode == NEW_NEWMV) {
            for (int n = 0; n < 2 && idx + 1 < s.count; ++n) {
                if (!sd_.boolean(cdf_.drl_mode[s.drl_context(idx)])) break;
                ++idx;
            }
        }

        for (int i = 0; i <= (b.ref2 > 0); ++i) {
            const bool global = b.y_mode == GLOBALMV || b.y_mode == GLOBAL_GLOBALMV;
            const bool delta = b.y_mode == NEWMV || b.y_mode == NEW_NEWMV ||
                               b.y_mode == (i ? NEAREST_NEWMV : NEW_NEARESTMV) ||
                               b.y_mode == (i ? NEAR_NEWMV : NEW_NEARMV);
            const Mv pred = global ? s.global[i] : s.entries[delta && s.count <= 1 ? 0 : idx].mv[i];
            const int joint = delta ? sd_.symbol<4>(cdf_.mv_joint) : 0;
            const int row = pred.row + (joint >= 2 ? read_inter_mv_component(0) : 0);
            const int col = pred.col + (joint & 1 ? read_inter_mv_component(1) : 0);
            if (std::abs(row) >= (1 << 14) || std::abs(col) >= (1 << 14)) return false;
            (i ? b.mv2 : b.mv) = {static_cast<int16_t>(row), static_cast<int16_t>(col)};
        }
        return true;
    }
