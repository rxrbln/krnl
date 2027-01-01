// AV1 inter prediction, sections 5.11.33 and 7.11.3 of the decoding specification.
// Included in av1_detail::Decoder.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

    // Both references keep fractional bits until blending. The scratch storage
    // is shared by all blocks and planes, including the overlap predictions.
    std::vector<int> inter_samples_;
    std::vector<int16_t> inter_rows_;
    std::vector<uint8_t> inter_mask_;

    struct SampleAxis {
        int start, step, filter;
    };

    // Project the centre of the first sample. The product has 18 fractional
    // bits and can exceed 32 bits even for a legal 8K reference.
    static SampleAxis sample_axis(int pos, int mv, int sub, int current, int ref, int filter, int length) {
        // Short sides use four taps except for bilinear filtering.
        if (length <= 4 && filter != 3) filter = filter == 1 ? 5 : 4;
        if (current == ref) return {pos * 1024 + ((2 * mv) >> sub) * 64 + 32, 1024, filter};
        const int scale = static_cast<int>(((int64_t(ref) << 14) + current / 2) / current);
        const int64_t centre = pos * 16 + ((2 * mv) >> sub) + 8;
        const int64_t projected = centre * scale - (8 << 14);
        const int first = static_cast<int>((projected + 128 - (projected < 0)) >> 8);
        return {first + 32, round2(scale, 4), filter};
    }

    // Sections 7.11.3.6-8. The reciprocal approximation and intermediate
    // rounding are part of the bitstream definition, including for negative
    // determinants. The caller supplies a non-zero divisor.
    static int64_t warp_round(int64_t v, int shift) {
        return shift ? (v + (int64_t(1) << (shift - 1)) - (v < 0)) >> shift : v;
    }

    struct WarpDivisor {
        int64_t factor;
        int shift;

        WarpDivisor(int64_t d, int fractional) {
            const uint64_t mag = static_cast<uint64_t>(d < 0 ? -d : d);
            const int n = 63 - __builtin_clzll(mag);
            const uint64_t rem = mag - (uint64_t(1) << n);
            const int index = static_cast<int>(n > 8 ? warp_round(rem, n - 8) : rem << (8 - n));
            factor = tab::div_lut[index] * (d < 0 ? -1 : 1);
            shift = n + 14 - fractional;
            if (shift < 0) {
                factor *= 1 << -shift;
                shift = 0;
            }
        }

        int64_t operator()(int64_t v) const { return warp_round(v * factor, shift); }
    };

    struct Warp {
        int32_t params[6];
        int alpha, beta, gamma, delta;

        bool shear() {
            if (!params[2]) return false;
            const WarpDivisor div(params[2], 0);
            const auto reduce = [](int64_t v) {
                return static_cast<int>(warp_round(std::clamp<int64_t>(v, -32768, 32767), 6)) * 64;
            };
            alpha = reduce(params[2] - 65536);
            beta = reduce(params[3]);
            gamma = reduce(div(int64_t(params[4]) * 65536));
            delta = reduce(params[5] - div(int64_t(params[3]) * params[4]) - 65536);
            return 4 * std::abs(alpha) + 7 * std::abs(beta) < 65536 && 4 * (std::abs(gamma) + std::abs(delta)) < 65536;
        }

        // Fit the two axes to neighbouring motion samples about the current
        // block centre. Solve the two equations with the same symmetric matrix.
        bool estimate(const Block& b) {
            const int x = b.col * 4 + b.w4 * 2 - 1, y = b.row * 4 + b.h4 * 2 - 1;
            int64_t xx = 0, xy = 0, yy = 0, xdx = 0, ydx = 0, xdy = 0, ydy = 0;
            const auto product = [](int a, int b) { return ((a * b) >> 2) + a + b; };
            for (int i = 0; i < b.num_samples; ++i) {
                const auto& pt = b.samples[i];
                const int sx = pt[0] - x * 8, sy = pt[1] - y * 8;
                const int dx = pt[2] - x * 8 - b.mv.col, dy = pt[3] - y * 8 - b.mv.row;
                if (std::abs(sx - dx) >= 256 || std::abs(sy - dy) >= 256) continue;
                xx += product(sx, sx) + 8;
                xy += product(sx, sy) + 4;
                yy += product(sy, sy) + 8;
                xdx += product(sx, dx) + 8;
                ydx += product(sy, dx) + 4;
                xdy += product(sx, dy) + 4;
                ydy += product(sy, dy) + 8;
            }
            const int64_t det = xx * yy - xy * xy;
            if (!det) return false;
            const WarpDivisor div(det, 16);
            const auto component = [&](int64_t v, int offset) {
                return static_cast<int32_t>(std::clamp<int64_t>(div(v), offset - 8191, offset + 8191));
            };
            params[2] = component(yy * xdx - xy * ydx, 65536);
            params[3] = component(xx * ydx - xy * xdx, 0);
            params[4] = component(yy * xdy - xy * ydy, 0);
            params[5] = component(xx * ydy - xy * xdy, 65536);
            constexpr int limit = 1 << 23;
            params[0] = std::clamp(b.mv.col * 8192 - x * (params[2] - 65536) - y * params[3], -limit, limit - 1);
            params[1] = std::clamp(b.mv.row * 8192 - x * params[4] - y * (params[5] - 65536), -limit, limit - 1);
            return shear();
        }

        // Section 7.11.3.5. Each 8x8 region has its own projected centre.
        void predict(const Picture& pic, int p, int x, int y, int w, int h, int shift_x, int shift_y,
                     int16_t* rows, int* out) const {
            const int sx = p ? pic.ss_x : 0, sy = p ? pic.ss_y : 0;
            const int last_x = pic.plane_width(p) - 1, last_y = pic.plane_height(p) - 1;
            for (int i = 0; i < h; i += 8) for (int j = 0; j < w; j += 8) {
                const int64_t cx = (x + j + 4) << sx, cy = (y + i + 4) << sy;
                const int64_t rx = (params[2] * cx + params[3] * cy + params[0]) >> sx;
                const int64_t ry = (params[4] * cx + params[5] * cy + params[1]) >> sy;
                const int left = static_cast<int>(rx >> 16), top = static_cast<int>(ry >> 16);
                for (int v = -7; v < 8; ++v) {
                    const Px* line = pic.planes[p].at(0, std::clamp(top + v, 0, last_y));
                    for (int u = -4; u < 4; ++u) {
                        const int phase = round2((rx & 65535) + alpha * u + beta * v, 10);
                        const auto& taps = tab::warped_filters[64 + phase];
                        int sum = 0;
                        for (int k = 0; k < 8; ++k) sum += line[std::clamp(left + u - 3 + k, 0, last_x)] * taps[k];
                        rows[8 * (v + 7) + u + 4] = static_cast<int16_t>(round2(sum, shift_x));
                    }
                }
                for (int v = 0; v < 8; ++v) for (int u = 0; u < 8; ++u) {
                    const int phase = round2((ry & 65535) + gamma * (u - 4) + delta * (v - 4), 10);
                    const auto& taps = tab::warped_filters[64 + phase];
                    int sum = 0;
                    for (int k = 0; k < 8; ++k) sum += rows[8 * (v + k) + u] * taps[k];
                    out[(i + v) * w + j + u] = round2(sum, shift_y);
                }
            }
        }
    };

    // Four adjacent outputs of either pass share the same filter. Keep the
    // signed horizontal intermediate until after vertical filtering. At the
    // largest bit depth the sums still fit in 32 bits.
    template<class Source>
    static inline I32x4 subpel4(const int16_t* taps, int shift, const Source& src) {
        I32x4 sum = splat32(1 << (shift - 1));
#if defined(__SSE2__)
        unroll<4>([&](auto i) {
            constexpr int k = 2 * i.v;
            const I16x4 a = load<I16x4>(src(k)), b = load<I16x4>(src(k + 1));
            const I16x8 pair = __builtin_shufflevector(a, b, 0, 4, 1, 5, 2, 6, 3, 7);
            sum += madd(pair, zip_lo(splat(taps[k]), splat(taps[k + 1])));
        });
#else
        const I16x8 filter = load<I16x8>(taps);
        unroll<8>([&](auto k) {
            sum += __builtin_convertvector(load<I16x4>(src(k.v)), I32x4) * filter[k.v];
        });
#endif
        return sum >> shift;
    }

    // Sections 7.11.3.2-4. Keep eight horizontal rows in a ring, so scaling
    // and the height of the superblock do not increase the working space.
    bool inter_sample(const ModeInfo& m, int ref, Mv mv, int p, int x, int y, int w, int h,
                      bool compound, int* out, const Block* block = nullptr) {
        if (ref < 1 || ref > 7) return false;
        const Picture* pic = reference(ref);
        const int fw = static_cast<int>(hdr_.width), fh = static_cast<int>(hdr_.height);
        if (!pic || pic->bit_depth != seq_.bit_depth || pic->ss_x != seq_.ss_x || pic->ss_y != seq_.ss_y ||
            pic->mono != seq_.mono || 2 * fw < pic->width || 2 * fh < pic->height ||
            fw > 16 * pic->width || fh > 16 * pic->height || unsigned(m.filters[0]) > 3 || unsigned(m.filters[1]) > 3)
            return false;

        const Plane& src = pic->planes[p];
        const int last_x = pic->plane_width(p) - 1, last_y = pic->plane_height(p) - 1;
        const SampleAxis col = sample_axis(x, mv.col, p ? seq_.ss_x : 0, fw, pic->width, m.filters[1], w);
        const SampleAxis row = sample_axis(y, mv.row, p ? seq_.ss_y : 0, fh, pic->height, m.filters[0], h);
        const int shift_x = seq_.bit_depth == 12 ? 5 : 3;
        const int shift_y = compound ? 7 : 14 - shift_x;
        // At most 2 KiB. Warp uses 15 rows of 8 samples in the same workspace.
        if (inter_rows_.empty()) inter_rows_.resize(8 * 128);
        int16_t* rows = inter_rows_.data();
        if (block && w >= 8 && h >= 8 && !hdr_.force_integer_mv) {
            Warp warp;
            bool valid = false;
            if (block->motion_mode == 2) valid = warp.estimate(*block);
            else if ((block->y_mode == GLOBALMV || block->y_mode == GLOBAL_GLOBALMV) &&
                     hdr_.gm_type[ref] > 1 && fw == pic->width && fh == pic->height) {
                std::copy_n(hdr_.gm_params[ref], 6, warp.params);
                valid = warp.shear();
            }
            if (valid) {
                warp.predict(*pic, p, x, y, w, h, shift_x, shift_y, rows, out);
                return true;
            }
        }
        const int left = col.start >> 10;
        const bool direct_x = col.step == 1024 && !((col.start >> 6) & 15) && left >= 0 && left + w <= last_x + 1;
        const bool direct_y = row.step == 1024 && !((row.start >> 6) & 15);
        if (direct_x && direct_y) {
            const int post = 14 - shift_x - shift_y;
            for (int i = 0; i < h; ++i, out += w) {
                const Px* line = src.at(left, std::clamp((row.start >> 10) + i, 0, last_y));
                for (int j = 0; j < w; ++j) out[j] = line[j] << post;
            }
            return true;
        }
        // With no vertical filtering only one horizontal row is needed.
        const int before = direct_y ? 0 : 3, after = direct_y ? 1 : 5;
        const bool interior = left >= 3 && left + w + 3 <= last_x;
        int next = (row.start >> 10) - before;
        for (int i = 0, ry = row.start; i < h; ++i, ry += row.step, out += w) {
            const int first = (ry >> 10) - 3;
            const int phase = (ry >> 6) & 15;
            for (; next < (ry >> 10) + after; ++next) {
                int16_t* line = rows + (next & 7) * w;
                const Px* pixels = src.at(0, std::clamp(next, 0, last_y));
                if (direct_x) {
                    for (int j = 0; j < w; ++j) line[j] = static_cast<int16_t>(pixels[left + j] << (7 - shift_x));
                    continue;
                }
                if (col.step == 1024 && w >= 4) {
                    const auto& taps = tab::subpel_filters[col.filter][(col.start >> 6) & 15];
                    // Extend the row once for all eight taps at a frame edge.
                    Px edge[128 + 7];
                    const Px* in = interior ? pixels + left - 3 : edge;
                    if (!interior)
                        for (int j = 0; j < w + 7; ++j) edge[j] = pixels[std::clamp(left - 3 + j, 0, last_x)];
                    if (seq_.bit_depth == 8 && w >= 8) {
                        // These filters are even. Halving the coefficients keeps
                        // even the sharpest filter in signed 16-bit lanes.
                        const I16x8 f = load<I16x8>(taps) >> 1;
                        for (int j = 0; j < w; j += 8) {
                            I16x8 sum = splat(2);
                            unroll<8>([&](auto k) { sum += load<I16x8>(in + j + k.v) * f[k.v]; });
                            store(line + j, sum >> 2);
                        }
                    } else {
                        for (int j = 0; j < w; j += 4) {
                            const I32x4 v = subpel4(taps, shift_x, [&](int k) { return in + j + k; });
                            store(line + j, __builtin_convertvector(v, I16x4));
                        }
                    }
                    continue;
                }
                for (int j = 0, rx = col.start; j < w; ++j, rx += col.step) {
                    const int x0 = (rx >> 10) - 3;
                    const auto& taps = tab::subpel_filters[col.filter][(rx >> 6) & 15];
                    int sum = 0;
                    if (x0 >= 0 && x0 + 7 <= last_x) {
                        for (int k = 0; k < 8; ++k) sum += pixels[x0 + k] * taps[k];
                    } else {
                        for (int k = 0; k < 8; ++k) sum += pixels[std::clamp(x0 + k, 0, last_x)] * taps[k];
                    }
                    line[j] = static_cast<int16_t>(round2(sum, shift_x));
                }
            }
            if (!phase) {
                const int16_t* line = rows + ((first + 3) & 7) * w;
                for (int j = 0; j < w; ++j) out[j] = round2(line[j], shift_y - 7);
            } else {
                const auto& taps = tab::subpel_filters[row.filter][phase];
                int j = 0;
                for (; j + 4 <= w; j += 4) {
                    store(out + j, subpel4(taps, shift_y, [&](int k) { return rows + ((first + k) & 7) * w + j; }));
                }
                for (; j < w; ++j) {
                    int sum = 0;
                    for (int k = 0; k < 8; ++k) sum += rows[((first + k) & 7) * w + j] * taps[k];
                    out[j] = round2(sum, shift_y);
                }
            }
        }
        return true;
    }

    // Weight of the first predictor in sixteenths (section 7.11.3.15).
    int distance_weight(const ModeInfo& m) {
        const int a = std::min(31, std::abs(ref_distance(m.ref)));
        const int b = std::min(31, std::abs(ref_distance(m.ref2)));
        const int near = std::min(a, b), far = std::max(a, b);
        const int weight = 3 * near > 2 * far ? 9 : 5 * near > 2 * far ? 11 : 7 * near > 2 * far ? 12 : 13;
        return a < b ? weight : 16 - weight;
    }

    // Section 7.11.3.11. Derive only the selected crop of the master mask.
    // The oblique directions are rotations or reflections of a single ramp.
    void wedge_mask(int index, bool sign, int w, int h) {
        const auto& code = tab::wedge_codebook[h > w ? 0 : h < w ? 1 : 2][index];
        const auto sample = [&](int x, int y) {
            x += 32 - ((code[1] * w) >> 3);
            y += 32 - ((code[2] * h) >> 3);
            if (code[0] == 0) return int(tab::wedge_master_vertical[y]);
            if (code[0] == 1) return int(tab::wedge_master_vertical[x]);
            if (code[0] == 2 || code[0] == 5) std::swap(x, y);
            const bool mirror = code[0] >= 4;
            if (mirror) x = 63 - x;
            const int pos = std::clamp(x - 16 + ((y + 1) >> 1), 0, 63);
            const int m = y & 1 ? tab::wedge_master_oblique_odd[pos] : tab::wedge_master_oblique_even[pos];
            return mirror ? 64 - m : m;
        };
        int edge = 0;
        for (int j = 0; j < w; ++j) edge += sample(j, 0);
        for (int i = 1; i < h; ++i) edge += sample(0, i);
        const int n = w + h - 1;
        const bool invert = ((edge + n / 2) / n < 32) != sign;
        for (int i = 0; i < h; ++i) for (int j = 0; j < w; ++j) {
            const int m = sample(j, i);
            inter_mask_[i * w + j] = static_cast<uint8_t>(invert ? 64 - m : m);
        }
    }

    int mask_weight(int x, int y, int w, int sx, int sy) const {
        const uint8_t* m = &inter_mask_[(y << sy) * w + (x << sx)];
        if (!sx) return m[0];
        if (!sy) return round2(m[0] + m[1], 1);
        return round2(m[0] + m[1] + m[w] + m[w + 1], 2);
    }

    // Sections 7.11.3.12-14. A wedge or a difference mask is derived once
    // for luma. Chroma averages its weights, never the clipped predictions.
    bool inter_region(const Block& b, const ModeInfo& m, int p, int x, int y, int w, int h) {
        const int sx = p ? seq_.ss_x : 0, sy = p ? seq_.ss_y : 0;
        const bool compound = m.ref2 > INTRA_FRAME, intra = m.ref2 == INTRA_FRAME;
        const int area = w * h;
        const size_t count = static_cast<size_t>(area) * (compound ? 2 : 1);
        if (inter_samples_.size() < count) inter_samples_.resize(count);
        // Single-reference integer motion needs neither an intermediate
        // prediction nor clipping when the whole block is inside the reference.
        if (!compound && !intra && m.ref > 0 && m.ref <= 7 && b.motion_mode != 2 &&
            b.y_mode != GLOBALMV && b.y_mode != GLOBAL_GLOBALMV &&
            !(m.mv.col & ((8 << sx) - 1)) && !(m.mv.row & ((8 << sy) - 1))) {
            const auto& pic = *reference(m.ref);
            const int left = x + (m.mv.col >> (3 + sx)), top = y + (m.mv.row >> (3 + sy));
            if (pic.width == int(hdr_.width) && pic.height == int(hdr_.height) &&
                left >= 0 && left + w <= pic.plane_width(p) && top >= 0 && top + h <= pic.plane_height(p)) {
                const Plane& src = pic.planes[p];
                Plane& dst = cur_->planes[p];
                vp9_detail::copy_block<false>(src.at(left, top), src.stride, dst.at(x, y), dst.stride, w, h);
                return true;
            }
        }
        int* a = inter_samples_.data();
        int* z = a + area;
        if (!inter_sample(m, m.ref, m.mv, p, x, y, w, h, compound, a, &b)) return false;
        if (compound && !inter_sample(m, m.ref2, m.mv2, p, x, y, w, h, true, z, &b)) return false;

        const int post = seq_.bit_depth == 12 ? 2 : 4;
        const int weight = compound && b.compound_type == 1 ? distance_weight(m) : 8;
        const bool wedge = (intra && b.wedge_interintra) || (compound && b.compound_type == 2);
        const bool masked = wedge || (compound && b.compound_type == 3);
        if (masked) {
            if ((w << sx) != b.w4 * 4 || (h << sy) != b.h4 * 4) return false;
            if (p && inter_mask_.size() != size_t(area) << (sx + sy)) return false;
            if (!p) {
                inter_mask_.resize(area);
                if (wedge) {
                    if (w > 32 || h > 32 || unsigned(b.wedge_index) >= 16) return false;
                    wedge_mask(b.wedge_index, !intra && b.wedge_sign, w, h);
                } else {
                    for (int i = 0; i < area; ++i) {
                        const int diff = round2(std::abs(a[i] - z[i]), seq_.bit_depth - 8 + post);
                        const int t = std::min(64, 38 + diff / 16);
                        inter_mask_[i] = static_cast<uint8_t>(b.mask_type ? 64 - t : t);
                    }
                }
            }
        }

        if (intra) {
            static constexpr int modes[] = {DC_PRED, V_PRED, H_PRED, SMOOTH_PRED};
            if (unsigned(b.interintra_mode) >= 4 || w < 4 || h < 4 || w > 32 || h > 32) return false;
            predict_intra(b, p, x, y, p ? b.avail_l_uv : b.avail_l, p ? b.avail_u_uv : b.avail_u,
                          false, false, modes[b.interintra_mode], floor_log2(w), floor_log2(h));
        }
        const int scale = 128 / std::max(w, h);
        Px* dst = cur_->planes[p].at(x, y);
        if (!intra && !masked && w >= 4) {
            for (int i = 0; i < h; ++i, dst += cur_->planes[p].stride) {
                for (int j = 0; j < w; j += 4) {
                    const int pos = i * w + j;
                    I32x4 v = load<I32x4>(a + pos);
                    if (compound) {
                        const I32x4 other = load<I32x4>(z + pos);
                        v = (v * weight + other * (16 - weight) + (8 << post)) >> (4 + post);
                    }
                    store4(dst + j, vclip(narrow(v, v), I16x8{}, splat(max_px_)));
                }
            }
            return true;
        }
        for (int i = 0; i < h; ++i, dst += cur_->planes[p].stride) {
            for (int j = 0; j < w; ++j) {
                const int pos = i * w + j;
                int v = a[pos];
                if (compound) {
                    const int t = masked ? mask_weight(j, i, 4 * b.w4, sx, sy) : 4 * weight;
                    v = round2(t * v + (64 - t) * z[pos], 6 + post);
                } else if (intra) {
                    const int axis = b.interintra_mode == 1 ? i : b.interintra_mode == 2 ? j : std::min(i, j);
                    const int t = wedge ? mask_weight(j, i, 4 * b.w4, sx, sy) :
                                  b.interintra_mode ? tab::ii_weights_1d[axis * scale] : 32;
                    v = round2(t * dst[j] + (64 - t) * clip_px(v, max_px_), 6);
                }
                dst[j] = static_cast<Px>(clip_px(v, max_px_));
            }
        }
        return true;
    }

    // Sections 7.11.3.9-10. The top edge is blended before the left edge.
    // A compound neighbour contributes only its first motion vector here.
    bool predict_overlap(const Block& b, int p, int w, int h, bool left) {
        static constexpr uint8_t weights[] = {
            45, 64,
            39, 50, 59, 64,
            36, 42, 48, 53, 57, 61, 64, 64,
            34, 37, 40, 43, 46, 49, 52, 54, 56, 58, 60, 61, 64, 64, 64, 64,
            33, 35, 36, 38, 40, 41, 43, 44, 45, 47, 48, 50, 51, 52, 53, 55,
            56, 57, 58, 59, 60, 60, 61, 62, 64, 64, 64, 64, 64, 64, 64, 64
        };
        const int sx = p ? seq_.ss_x : 0, sy = p ? seq_.ss_y : 0;
        const int length = left ? std::min(w / 2, 32 >> sx) : std::min(h / 2, 32 >> sy);
        if (length < 2) return false;
        const uint8_t* mask = weights + length - 2;
        const int end = left ? std::min(hdr_.mi_rows, b.row + b.h4) : std::min(hdr_.mi_cols, b.col + b.w4);
        int limit = std::min(4, floor_log2(left ? b.h4 : b.w4));
        for (int k = left ? b.row : b.col; k < end && limit; ) {
            const ModeInfo& m = left ? mode_info(k | 1, b.col - 1) : mode_info(b.row - 1, k | 1);
            const int step = std::clamp(int(left ? tab::block_h4[m.size] : tab::block_w4[m.size]), 2, 16);
            if (m.ref > INTRA_FRAME) {
                --limit;
                const int x = ((left ? b.col : k) * 4) >> sx, y = ((left ? k : b.row) * 4) >> sy;
                const int pw = left ? length : std::min(w, (step * 4) >> sx);
                const int ph = left ? std::min(h, (step * 4) >> sy) : length;
                if (x + pw > (b.col * 4 >> sx) + w || y + ph > (b.row * 4 >> sy) + h) return false;
                if (inter_samples_.size() < size_t(pw * ph)) return false;
                int* out = inter_samples_.data();
                if (!inter_sample(m, m.ref, m.mv, p, x, y, pw, ph, false, out)) return false;
                Px* dst = cur_->planes[p].at(x, y);
                for (int i = 0; i < ph; ++i, dst += cur_->planes[p].stride) {
                    for (int j = 0; j < pw; ++j) {
                        const int t = mask[left ? j : i];
                        dst[j] = static_cast<Px>(round2(t * dst[j] + (64 - t) * clip_px(*out++, max_px_), 6));
                    }
                }
            }
            k += step;
        }
        return true;
    }

    bool predict_inter(const Block& b) {
        for (int p = 0; p < (b.has_chroma ? 3 : 1); ++p) {
            const int sx = p ? seq_.ss_x : 0, sy = p ? seq_.ss_y : 0;
            const int size = tab::subsampled_size[b.size][sx][sy];
            if (size >= BLOCK_SIZES) return false;
            const int w = tab::block_w4[size] * 4, h = tab::block_h4[size] * 4;
            const int x = (b.col >> sx) * 4, y = (b.row >> sy) * 4;
            int row = (b.row >> sy) << sy, col = (b.col >> sx) << sx;
            int pw = (b.w4 * 4) >> sx, ph = (b.h4 * 4) >> sy;
            // Several tiny luma blocks may share a chroma block. If any one
            // uses intra prediction the chroma owner predicts the whole plane
            // region. Otherwise use each luma block's own MV and filters.
            if (pw < w || ph < h) {
                bool intra = false;
                for (int i = 0; i < (h << sy) / 4; ++i)
                    for (int j = 0; j < (w << sx) / 4; ++j)
                        if (mode_info(row + i, col + j).ref == INTRA_FRAME) intra = true;
                if (intra) row = b.row, col = b.col, pw = w, ph = h;
            }
            for (int i = 0; i < h; i += ph)
                for (int j = 0; j < w; j += pw)
                    if (!inter_region(b, mode_info(row + i / ph, col + j / pw), p, x + j, y + i, pw, ph)) return false;
            if (b.motion_mode == 1) {
                if (b.avail_u && size >= BLOCK_8X8 && !predict_overlap(b, p, w, h, false)) return false;
                if (b.avail_l && !predict_overlap(b, p, w, h, true)) return false;
            }
        }
        return true;
    }
