// AV1 prediction mode and reference syntax (sections 5.11, 7.10 and 8.3)
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

// Included inside av1_detail::Decoder.

    static int compound_context(const ModeInfo* up, const ModeInfo* left) {
        if (!up) std::swap(up, left);
        if (!up) return 1;
        if (!left) return up->ref2 > 0 ? 3 : up->ref >= 5;
        if (up->ref2 <= 0 && left->ref2 <= 0) return (up->ref >= 5) != (left->ref >= 5);
        if (up->ref2 > 0) std::swap(up, left);
        return up->ref2 > 0 ? 4 : 2 + (up->ref == 0 || up->ref >= 5);
    }

    static int ref_type_context(const ModeInfo* up, const ModeInfo* left) {
        const auto uni = [](const ModeInfo* m) { return (m->ref >= 5) == (m->ref2 >= 5); };
        if (!up || up->ref2 <= 0) std::swap(up, left);
        if (!up || !left) return up && up->ref2 > 0 ? 4 * uni(up) : 2;
        if (up->ref <= 0 || left->ref <= 0) return up->ref2 > 0 ? 1 + 2 * uni(up) : 2;
        const bool same = (up->ref >= 5) == (left->ref >= 5);
        if (up->ref2 <= 0) return 1 + 2 * same;
        if (left->ref2 <= 0) return uni(up) ? 3 + same : 1;
        if (uni(up) != uni(left)) return 2;
        return uni(up) ? 3 + same : 0;
    }

    void read_references(Block& b, const ModeInfo* up, const ModeInfo* left) {
        if (b.skip_mode) {
            b.ref = hdr_.skip_mode_frame[0];
            b.ref2 = hdr_.skip_mode_frame[1];
            return;
        }
        if (hdr_.seg_active(b.segment, SEG_REF_FRAME)) {
            b.ref = hdr_.seg_data[b.segment][SEG_REF_FRAME];
            return;
        }
        if (hdr_.seg_active(b.segment, SEG_SKIP) || hdr_.seg_active(b.segment, SEG_GLOBALMV)) {
            b.ref = 1;
            return;
        }
        // Reference names 1..4 are forward, 5..7 backward. Each split
        // uses a context derived from votes for the two subtrees.
        int count[8] = {};
        for (auto* m : {up, left}) {
            if (m && m->ref > 0) ++count[m->ref];
            if (m && m->ref2 > 0) ++count[m->ref2];
        }
        const auto ctx = [](int a, int b) { return 1 + (a > b) - (a < b); };
        const int near = count[1] + count[2], far = count[3] + count[4], backward = count[5] + count[6];
        const int direction = ctx(near + far, backward + count[7]);
        const bool pair = hdr_.reference_select && std::min(b.w4, b.h4) >= 2 &&
                          sd_.boolean(cdf_.comp_mode[compound_context(up, left)]);
        if (pair && !sd_.boolean(cdf_.comp_ref_type[ref_type_context(up, left)])) {
            if (sd_.boolean(cdf_.uni_comp_ref[direction][0])) {
                b.ref = 5;
                b.ref2 = 7;
            } else {
                b.ref = 1;
                b.ref2 = sd_.boolean(cdf_.uni_comp_ref[ctx(count[2], far)][1])
                       ? 3 + sd_.boolean(cdf_.uni_comp_ref[ctx(count[3], count[4])][2]) : 2;
            }
            return;
        }
        const bool back = !pair && sd_.boolean(cdf_.single_ref[direction][0]);
        if (!back) {
            const auto split = [&](int c, int i) { return sd_.boolean(pair ? cdf_.comp_ref[c][i] : cdf_.single_ref[c][i + 2]); };
            b.ref = split(ctx(near, far), 0) ? 3 + split(ctx(count[3], count[4]), 2)
                                             : 1 + split(ctx(count[1], count[2]), 1);
        }
        if (back || pair) {
            const auto split = [&](int c, int i) { return sd_.boolean(pair ? cdf_.comp_bwd_ref[c][i] : cdf_.single_ref[c][i ? 5 : 1]); };
            (pair ? b.ref2 : b.ref) = split(ctx(backward, count[7]), 0) ? 7 : 5 + split(ctx(count[5], count[6]), 1);
        }
    }

    void read_compound(Block& b, const ModeInfo* up, const ModeInfo* left) {
        if (b.skip_mode) return;
        if (b.ref2 < 0) {
            if (!seq_.interintra_compound || b.size < BLOCK_8X8 || b.size > BLOCK_32X32) return;
            const int group = tab::size_group[b.size] - 1;
            if (!sd_.boolean(cdf_.inter_intra[group])) return;
            b.ref2 = INTRA_FRAME;
            b.interintra_mode = sd_.symbol<4>(cdf_.inter_intra_mode[group]);
            b.wedge_interintra = sd_.boolean(cdf_.wedge_inter_intra[b.size]);
            if (b.wedge_interintra) b.wedge_index = sd_.symbol<16>(cdf_.wedge_index[b.size]);
            return;
        }
        int group = 0, index = std::abs(ref_distance(b.ref)) == std::abs(ref_distance(b.ref2)) ? 3 : 0;
        for (auto* m : {up, left}) {
            if (!m) continue;
            if (m->ref2 > 0) {
                group += m->compound_type >= 2;
                index += m->compound_type != 1;
            } else if (m->ref == 7) {
                group += 3;
                ++index;
            }
        }
        if (seq_.masked_compound && sd_.boolean(cdf_.comp_group_idx[std::min(5, group)])) {
            if (tab::wedge_bits[b.size] && !sd_.boolean(cdf_.compound_type[b.size])) {
                b.compound_type = 2;
                b.wedge_index = sd_.symbol<16>(cdf_.wedge_index[b.size]);
                b.wedge_sign = sd_.bit();
            } else {
                b.compound_type = 3;
                b.mask_type = sd_.bit();
            }
        } else if (seq_.jnt_comp && !sd_.boolean(cdf_.compound_idx[index])) {
            b.compound_type = 1;
        }
    }

    // Fit local motion to at most eight adjacent blocks with the same
    // single reference. Keep the first outlier only if all are outliers.
    void warp_samples(Block& b) {
        int scanned = 0;
        const int threshold = std::clamp(4 * std::max(b.w4, b.h4), 16, 112);
        const auto add = [&](int r, int c) {
            if (scanned == 8 || !is_inside(r, c)) return;
            const auto& m = mode_info(r, c);
            if (m.ref != b.ref || m.ref2 != -1) return;
            const int w = tab::block_w4[m.size], h = tab::block_h4[m.size];
            const bool valid = std::abs(m.mv.row - b.mv.row) + std::abs(m.mv.col - b.mv.col) <= threshold;
            if (++scanned > 1 && !valid) return;
            auto& v = b.samples[b.num_samples];
            v[0] = ((c & -w) * 4 + w * 2 - 1) * 8;
            v[1] = ((r & -h) * 4 + h * 2 - 1) * 8;
            v[2] = v[0] + m.mv.col;
            v[3] = v[1] + m.mv.row;
            b.num_samples += valid;
        };
        bool tl = true, tr = std::max(b.w4, b.h4) <= 16;
        if (b.avail_u) {
            for (int x = b.col; x < std::min(b.col + b.w4, col_end_);) {
                const int w = tab::block_w4[mode_info(b.row - 1, x).size];
                if (x == b.col && w >= b.w4) {
                    tl = !(x & (w - 1));
                    tr &= w - (x & (w - 1)) <= b.w4;
                }
                add(b.row - 1, x);
                x += w;
            }
        }
        if (b.avail_l) {
            for (int y = b.row; y < std::min(b.row + b.h4, row_end_);) {
                const int h = tab::block_h4[mode_info(y, b.col - 1).size];
                if (y == b.row && h >= b.h4 && (y & (h - 1))) tl = false;
                add(y, b.col - 1);
                y += h;
            }
        }
        if (tl) add(b.row - 1, b.col - 1);
        if (tr) add(b.row - 1, b.col + b.w4);
        if (!b.num_samples && scanned) b.num_samples = 1;
    }

    void read_motion_mode(Block& b) {
        if (!hdr_.is_motion_mode_switchable || b.ref2 >= 0 || std::min(b.w4, b.h4) < 2) return;
        if (!hdr_.force_integer_mv && b.y_mode == GLOBALMV && hdr_.gm_type[b.ref] > 1) return;
        bool overlap = false;
        if (b.avail_u)
            for (int x = b.col; x < std::min(col_end_, b.col + b.w4); x += 2)
                overlap |= mode_info(b.row - 1, x | 1).ref > 0;
        if (b.avail_l)
            for (int y = b.row; y < std::min(row_end_, b.row + b.h4); y += 2)
                overlap |= mode_info(y | 1, b.col - 1).ref > 0;
        if (!overlap) return;
        const Picture& pic = *reference(b.ref);
        if (hdr_.allow_warped_motion && !hdr_.force_integer_mv && pic.width == int(hdr_.width) && pic.height == int(hdr_.height))
            warp_samples(b);
        b.motion_mode = b.num_samples ? sd_.symbol<3>(cdf_.motion_mode[b.size]) : sd_.boolean(cdf_.use_obmc[b.size]);
    }

    bool read_inter_block(Block& b, const ModeInfo* up, const ModeInfo* left) {
        read_references(b, up, left);
        if (b.ref < 1 || b.ref > 7 || !read_inter_mv(b)) return false;
        read_compound(b, up, left);
        read_motion_mode(b);
        if (hdr_.interpolation_filter != 4) {
            b.filters[0] = b.filters[1] = hdr_.interpolation_filter;
            return true;
        }
        if (b.skip_mode || b.motion_mode == 2) return true;
        if (std::min(b.h4, b.w4) >= 2 && (b.y_mode == GLOBALMV || b.y_mode == GLOBAL_GLOBALMV) &&
            hdr_.gm_type[b.ref] != 1 && (b.ref2 <= 0 || hdr_.gm_type[b.ref2] != 1)) return true;
        for (int dir = 0; dir < (seq_.dual_filter ? 2 : 1); ++dir) {
            const auto filter = [&](const ModeInfo* m) {
                return m && (m->ref == b.ref || m->ref2 == b.ref) ? int(m->filters[dir]) : 3;
            };
            const int u = filter(up), l = filter(left);
            const int ctx = u == l || l == 3 ? u : u == 3 ? l : 3;
            b.filters[dir] = sd_.symbol<3>(cdf_.interp_filter[8 * dir + 4 * (b.ref2 > 0) + ctx]);
        }
        if (!seq_.dual_filter) b.filters[1] = b.filters[0];
        return true;
    }
