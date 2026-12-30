// Dependency-free, big-endian-safe TrueType (.ttf) outline parser, kerning & scanline rasterizer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace usr {

struct TtfGlyph {
    int   width = 0;
    int   height = 0;
    int   bearing_x = 0;
    int   bearing_y = 0;
    float advance = 0.0f;
    std::vector<uint8_t> alpha; // width * height coverage (0..255)
};

class TtfFont {
public:
    bool load_file(const std::string& path) {
        FILE* fp = std::fopen(path.c_str(), "rb");
        if (!fp) return false;
        std::fseek(fp, 0, SEEK_END);
        long sz = std::ftell(fp);
        std::fseek(fp, 0, SEEK_SET);
        if (sz <= 12 || sz > (32L << 20)) {
            std::fclose(fp);
            return false;
        }
        std::vector<uint8_t> buf(static_cast<size_t>(sz));
        size_t got = std::fread(buf.data(), 1, buf.size(), fp);
        std::fclose(fp);
        if (got != buf.size()) return false;
        return load_memory(std::move(buf));
    }

    bool load_memory(std::vector<uint8_t> data) {
        _data = std::move(data);
        _loaded = false;
        if (_data.size() < 12) return false;

        uint32_t sfnt = abi::rd_be32(_data.data());
        if (sfnt != 0x00010000u && sfnt != 0x74727565u) return false;

        _head = find_table("head");
        _hhea = find_table("hhea");
        _maxp = find_table("maxp");
        _hmtx = find_table("hmtx");
        _cmap = find_table("cmap");
        _loca = find_table("loca");
        _glyf = find_table("glyf");
        _kern = find_table("kern");
        if (!_head || !_hhea || !_maxp || !_hmtx || !_cmap || !_loca || !_glyf) return false;
        if (_head + 54 > _data.size() || _hhea + 36 > _data.size() || _maxp + 6 > _data.size()) return false;

        _units_per_em = abi::rd_be16(_data.data() + _head + 18);
        _index_to_loc_fmt = rd_be_s16(_data.data() + _head + 50);
        _ascent = rd_be_s16(_data.data() + _hhea + 4);
        _descent = rd_be_s16(_data.data() + _hhea + 6);
        _line_gap = rd_be_s16(_data.data() + _hhea + 8);
        _num_hmetrics = abi::rd_be16(_data.data() + _hhea + 34);
        _num_glyphs = abi::rd_be16(_data.data() + _maxp + 4);
        if (_units_per_em == 0 || _num_glyphs == 0 || _num_hmetrics == 0) return false;

        _cmap_sub_fmt4 = 0;
        _cmap_sub_fmt12 = 0;
        if (_cmap + 4 <= _data.size()) {
            uint16_t nsub = abi::rd_be16(_data.data() + _cmap + 2);
            for (uint16_t i = 0; i < nsub; ++i) {
                size_t r = _cmap + 4u + static_cast<size_t>(i) * 8u;
                if (r + 8u > _data.size()) break;
                uint16_t pid = abi::rd_be16(_data.data() + r);
                uint16_t eid = abi::rd_be16(_data.data() + r + 2);
                uint32_t sub = _cmap + abi::rd_be32(_data.data() + r + 4);
                if (sub + 4 > _data.size()) continue;
                uint16_t fmt = abi::rd_be16(_data.data() + sub);
                if (pid == 0 || (pid == 3 && (eid == 1 || eid == 10))) {
                    if (fmt == 12 && !_cmap_sub_fmt12) _cmap_sub_fmt12 = sub;
                    else if (fmt == 4 && !_cmap_sub_fmt4) _cmap_sub_fmt4 = sub;
                }
            }
        }
        if (!_cmap_sub_fmt4 && !_cmap_sub_fmt12) return false;
        _loaded = true;
        return true;
    }

    bool loaded() const { return _loaded; }

    float scale_for_pixel_height(float px) const {
        float span = static_cast<float>(_ascent - _descent);
        return (span > 0.0f) ? (px / span) : (px / static_cast<float>(_units_per_em));
    }

    void vmetrics(float scale, float& ascent, float& descent, float& line_gap) const {
        ascent = static_cast<float>(_ascent) * scale;
        descent = static_cast<float>(-_descent) * scale;
        line_gap = static_cast<float>(_line_gap) * scale;
    }

    // Format-0 horizontal kerning pair lookup (returns kerning adjustment in pixels).
    float kerning(uint32_t cp1, uint32_t cp2, float size_px) const {
        if (!_loaded || !_kern || _kern + 18 > _data.size()) return 0.0f;
        uint16_t ver = abi::rd_be16(_data.data() + _kern);
        if (ver != 0) return 0.0f;
        uint16_t ntables = abi::rd_be16(_data.data() + _kern + 2);
        if (ntables == 0) return 0.0f;
        uint16_t cov = abi::rd_be16(_data.data() + _kern + 8);
        if ((cov >> 8) != 0 || !(cov & 1u)) return 0.0f; // format 0 horizontal only
        uint16_t npairs = abi::rd_be16(_data.data() + _kern + 10);
        size_t base = _kern + 18u;
        if (base + static_cast<size_t>(npairs) * 6u > _data.size()) return 0.0f;

        uint32_t key = (glyph_index(cp1) << 16) | (glyph_index(cp2) & 0xFFFFu);
        uint32_t lo = 0, hi = npairs;
        while (lo < hi) {
            uint32_t mid = lo + (hi - lo) / 2;
            uint32_t cur = abi::rd_be32(_data.data() + base + static_cast<size_t>(mid) * 6u);
            if (cur < key) lo = mid + 1;
            else if (cur > key) hi = mid;
            else return static_cast<float>(rd_be_s16(_data.data() + base + static_cast<size_t>(mid) * 6u + 4u)) *
                        scale_for_pixel_height(size_px);
        }
        return 0.0f;
    }

    uint32_t glyph_index(uint32_t cp) const {
        if (!_loaded) return 0;

        if (_cmap_sub_fmt12 && _cmap_sub_fmt12 + 16 <= _data.size()) {
            uint32_t ngroups = abi::rd_be32(_data.data() + _cmap_sub_fmt12 + 12);
            uint32_t lo = 0, hi = ngroups;
            while (lo < hi) {
                uint32_t mid = lo + (hi - lo) / 2;
                size_t g = _cmap_sub_fmt12 + 16u + static_cast<size_t>(mid) * 12u;
                if (g + 12u > _data.size()) break;
                uint32_t start = abi::rd_be32(_data.data() + g);
                uint32_t end = abi::rd_be32(_data.data() + g + 4);
                if (cp < start) hi = mid;
                else if (cp > end) lo = mid + 1;
                else return abi::rd_be32(_data.data() + g + 8) + (cp - start);
            }
        }

        if (_cmap_sub_fmt4 && cp <= 0xFFFFu && _cmap_sub_fmt4 + 14 <= _data.size()) {
            uint16_t seg_cnt_x2 = abi::rd_be16(_data.data() + _cmap_sub_fmt4 + 6);
            uint16_t seg_cnt = seg_cnt_x2 / 2;
            size_t end_off = _cmap_sub_fmt4 + 14u;
            size_t start_off = end_off + seg_cnt_x2 + 2u;
            size_t delta_off = start_off + seg_cnt_x2;
            size_t range_off = delta_off + seg_cnt_x2;
            if (range_off + seg_cnt_x2 > _data.size()) return 0;

            for (uint16_t i = 0; i < seg_cnt; ++i) {
                uint16_t ec = abi::rd_be16(_data.data() + end_off + i * 2u);
                if (cp > ec) continue;
                uint16_t sc = abi::rd_be16(_data.data() + start_off + i * 2u);
                if (cp < sc) return 0;
                int16_t delta = rd_be_s16(_data.data() + delta_off + i * 2u);
                uint16_t ro = abi::rd_be16(_data.data() + range_off + i * 2u);
                if (ro == 0) return static_cast<uint16_t>(cp + delta);
                size_t gid_pos = range_off + i * 2u + ro + (cp - sc) * 2u;
                if (gid_pos + 2u > _data.size()) return 0;
                uint16_t g = abi::rd_be16(_data.data() + gid_pos);
                return g ? static_cast<uint16_t>(g + delta) : 0u;
            }
        }
        return 0;
    }

    // Fast horizontal advance lookup reading only cmap + hmtx (no outline/rasterization).
    float advance_for_gid(uint32_t gid, float size_px) const {
        if (!_loaded) return 0.0f;
        uint32_t hm_idx = (gid < _num_hmetrics) ? gid : (_num_hmetrics - 1u);
        if (_hmtx + hm_idx * 4u + 4u > _data.size()) return 0.0f;
        uint16_t adv_w = abi::rd_be16(_data.data() + _hmtx + hm_idx * 4u);
        return static_cast<float>(adv_w) * scale_for_pixel_height(size_px);
    }

    float advance(uint32_t cp, float size_px) const {
        if (!_loaded) return 0.0f;
        return advance_for_gid(glyph_index(cp), size_px);
    }

    bool rasterize(uint32_t codepoint, float size_px, TtfGlyph& out) const {
        if (!_loaded) return false;
        uint32_t gid = glyph_index(codepoint);
        float scale = scale_for_pixel_height(size_px);

        uint32_t hm_idx = (gid < _num_hmetrics) ? gid : (_num_hmetrics - 1u);
        if (_hmtx + hm_idx * 4u + 4u > _data.size()) return false;
        uint16_t adv_w = abi::rd_be16(_data.data() + _hmtx + hm_idx * 4u);
        out.advance = static_cast<float>(adv_w) * scale;
        out.width = 0; out.height = 0; out.bearing_x = 0; out.bearing_y = 0;
        out.alpha.clear();

        std::vector<std::vector<ContourPt>> contours;
        collect_contours(gid, scale, 0.0f, 0.0f, -scale, 0.0f, 0.0f, 0, contours);
        if (contours.empty()) return true;

        std::vector<std::vector<std::pair<float, float>>> polys;
        float min_x = 1e9f, min_y = 1e9f, max_x = -1e9f, max_y = -1e9f;

        for (const auto& c : contours) {
            if (c.size() < 2) continue;
            std::vector<std::pair<float, float>> poly;
            size_t n = c.size();
            float sx = 0, sy = 0;
            size_t first = 0;
            if (c[0].on_curve) {
                sx = c[0].x; sy = c[0].y;
                first = 1;
            } else if (c[n - 1].on_curve) {
                sx = c[n - 1].x; sy = c[n - 1].y;
                first = 0;
                --n;
            } else {
                sx = (c[0].x + c[n - 1].x) * 0.5f;
                sy = (c[0].y + c[n - 1].y) * 0.5f;
                first = 0;
            }
            poly.emplace_back(sx, sy);

            float cx = sx, cy = sy;
            bool has_ctrl = false;
            float qx = 0, qy = 0;
            for (size_t i = first; i < n; ++i) {
                const auto& pt = c[i];
                if (pt.on_curve) {
                    if (has_ctrl) {
                        flatten_quad(cx, cy, qx, qy, pt.x, pt.y, poly);
                        has_ctrl = false;
                    } else {
                        poly.emplace_back(pt.x, pt.y);
                    }
                    cx = pt.x; cy = pt.y;
                } else {
                    if (has_ctrl) {
                        float mx = (qx + pt.x) * 0.5f, my = (qy + pt.y) * 0.5f;
                        flatten_quad(cx, cy, qx, qy, mx, my, poly);
                        cx = mx; cy = my;
                    }
                    qx = pt.x; qy = pt.y;
                    has_ctrl = true;
                }
            }
            if (has_ctrl) flatten_quad(cx, cy, qx, qy, sx, sy, poly);
            else poly.emplace_back(sx, sy);

            for (const auto& pt : poly) {
                min_x = std::min(min_x, pt.first);
                min_y = std::min(min_y, pt.second);
                max_x = std::max(max_x, pt.first);
                max_y = std::max(max_y, pt.second);
            }
            polys.push_back(std::move(poly));
        }

        if (min_x >= max_x || min_y >= max_y) return true;

        int ix0 = static_cast<int>(std::floor(min_x)) - 1;
        int iy0 = static_cast<int>(std::floor(min_y)) - 1;
        int ix1 = static_cast<int>(std::ceil(max_x)) + 1;
        int iy1 = static_cast<int>(std::ceil(max_y)) + 1;
        int w = std::clamp(ix1 - ix0, 1, 512);
        int h = std::clamp(iy1 - iy0, 1, 512);

        out.width = w;
        out.height = h;
        out.bearing_x = ix0;
        out.bearing_y = -iy0;
        out.alpha.assign(static_cast<size_t>(w) * h, 0);

        std::vector<Edge> edges;
        for (const auto& poly : polys) {
            for (size_t i = 0; i + 1 < poly.size(); ++i) {
                float x0 = poly[i].first - ix0, y0 = poly[i].second - iy0;
                float x1 = poly[i + 1].first - ix0, y1 = poly[i + 1].second - iy0;
                if (std::fabs(y1 - y0) < 1e-5f) continue;
                if (y0 < y1) edges.push_back({x0, y0, x1, y1, 1});
                else edges.push_back({x1, y1, x0, y0, -1});
            }
        }

        constexpr int kSub = 4;
        std::vector<std::pair<float, int>> xs;
        std::vector<float> cov(static_cast<size_t>(w), 0.0f);

        for (int y = 0; y < h; ++y) {
            std::fill(cov.begin(), cov.end(), 0.0f);
            for (int s = 0; s < kSub; ++s) {
                float sy = static_cast<float>(y) + (static_cast<float>(s) + 0.5f) / kSub;
                xs.clear();
                for (const auto& e : edges) {
                    if (sy >= e.y0 && sy < e.y1) {
                        float t = (sy - e.y0) / (e.y1 - e.y0);
                        xs.emplace_back(e.x0 + t * (e.x1 - e.x0), e.dir);
                    }
                }
                if (xs.size() < 2) continue;
                std::sort(xs.begin(), xs.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

                int winding = 0;
                for (size_t i = 0; i + 1 < xs.size(); ++i) {
                    winding += xs[i].second;
                    if (winding != 0) {
                        float a = std::clamp(xs[i].first, 0.0f, static_cast<float>(w));
                        float b = std::clamp(xs[i + 1].first, 0.0f, static_cast<float>(w));
                        if (b <= a) continue;
                        int x0 = static_cast<int>(std::floor(a));
                        int x1 = static_cast<int>(std::floor(b));
                        if (x0 == x1) {
                            if (x0 >= 0 && x0 < w) cov[static_cast<size_t>(x0)] += (b - a);
                        } else {
                            if (x0 >= 0 && x0 < w) cov[static_cast<size_t>(x0)] += (static_cast<float>(x0 + 1) - a);
                            for (int x = std::max(0, x0 + 1); x < std::min(w, x1); ++x) cov[static_cast<size_t>(x)] += 1.0f;
                            if (x1 >= 0 && x1 < w) cov[static_cast<size_t>(x1)] += (b - static_cast<float>(x1));
                        }
                    }
                }
            }
            uint8_t* row = out.alpha.data() + static_cast<size_t>(y) * w;
            for (int x = 0; x < w; ++x) {
                float v = std::clamp(cov[static_cast<size_t>(x)] / static_cast<float>(kSub), 0.0f, 1.0f);
                row[x] = static_cast<uint8_t>(v * 255.0f + 0.5f);
            }
        }
        return true;
    }

private:
    struct ContourPt { float x, y; bool on_curve; };
    struct Edge { float x0, y0, x1, y1; int dir; };

    static int16_t rd_be_s16(const uint8_t* p) { return static_cast<int16_t>(abi::rd_be16(p)); }

    static void flatten_quad(float x0, float y0, float x1, float y1, float x2, float y2,
                             std::vector<std::pair<float, float>>& poly, int depth = 0) {
        float mx = (x0 + x2) * 0.5f, my = (y0 + y2) * 0.5f;
        float dx = x1 - mx, dy = y1 - my;
        if (depth >= 7 || dx * dx + dy * dy <= 0.12f) {
            poly.emplace_back(x2, y2);
            return;
        }
        float x01 = (x0 + x1) * 0.5f, y01 = (y0 + y1) * 0.5f;
        float x12 = (x1 + x2) * 0.5f, y12 = (y1 + y2) * 0.5f;
        float x012 = (x01 + x12) * 0.5f, y012 = (y01 + y12) * 0.5f;
        flatten_quad(x0, y0, x01, y01, x012, y012, poly, depth + 1);
        flatten_quad(x012, y012, x12, y12, x2, y2, poly, depth + 1);
    }

    uint32_t find_table(const char tag[4]) const {
        if (_data.size() < 12) return 0;
        uint16_t num_tables = abi::rd_be16(_data.data() + 4);
        for (uint16_t i = 0; i < num_tables; ++i) {
            size_t rec = 12u + static_cast<size_t>(i) * 16u;
            if (rec + 16u > _data.size()) break;
            if (std::memcmp(_data.data() + rec, tag, 4) == 0) {
                uint32_t off = abi::rd_be32(_data.data() + rec + 8);
                return (off < _data.size()) ? off : 0;
            }
        }
        return 0;
    }

    bool glyph_offset_len(uint32_t gid, uint32_t& off, uint32_t& len) const {
        if (gid >= _num_glyphs) return false;
        uint32_t g0 = 0, g1 = 0;
        if (_index_to_loc_fmt == 0) {
            size_t p = _loca + static_cast<size_t>(gid) * 2u;
            if (p + 4u > _data.size()) return false;
            g0 = static_cast<uint32_t>(abi::rd_be16(_data.data() + p)) * 2u;
            g1 = static_cast<uint32_t>(abi::rd_be16(_data.data() + p + 2u)) * 2u;
        } else {
            size_t p = _loca + static_cast<size_t>(gid) * 4u;
            if (p + 8u > _data.size()) return false;
            g0 = abi::rd_be32(_data.data() + p);
            g1 = abi::rd_be32(_data.data() + p + 4u);
        }
        if (g1 < g0 || static_cast<uint64_t>(_glyf) + g1 > _data.size()) return false;
        off = _glyf + g0;
        len = g1 - g0;
        return true;
    }

    void collect_contours(uint32_t gid, float m00, float m01, float m10, float m11,
                          float tx, float ty, int depth,
                          std::vector<std::vector<ContourPt>>& contours) const {
        if (depth > 8) return;
        uint32_t off = 0, len = 0;
        if (!glyph_offset_len(gid, off, len) || len < 10) return;

        const uint8_t* p = _data.data() + off;
        const uint8_t* end = p + len;
        int16_t num_contours = rd_be_s16(p);
        p += 10;

        if (num_contours > 0) {
            if (p + num_contours * 2 + 2 > end) return;
            std::vector<uint16_t> end_pts(static_cast<size_t>(num_contours));
            for (int i = 0; i < num_contours; ++i) {
                end_pts[static_cast<size_t>(i)] = abi::rd_be16(p);
                if (i > 0 && end_pts[static_cast<size_t>(i)] < end_pts[static_cast<size_t>(i - 1)]) return;
                p += 2;
            }
            if (end_pts.back() == 0xFFFFu) return;
            uint16_t npts = static_cast<uint16_t>(end_pts.back() + 1u);
            uint16_t ins_len = abi::rd_be16(p);
            p += 2 + ins_len;
            if (p > end) return;

            std::vector<uint8_t> flags;
            flags.reserve(npts);
            while (flags.size() < npts && p < end) {
                uint8_t f = *p++;
                flags.push_back(f);
                if ((f & 8u) && p < end) {
                    uint8_t rep = *p++;
                    for (uint8_t r = 0; r < rep && flags.size() < npts; ++r) flags.push_back(f);
                }
            }
            if (flags.size() < npts) return;

            std::vector<float> xs(npts), ys(npts);
            int32_t cur_x = 0;
            for (uint16_t i = 0; i < npts; ++i) {
                uint8_t f = flags[i];
                if (f & 2u) {
                    if (p >= end) return;
                    int32_t dx = *p++;
                    cur_x += (f & 16u) ? dx : -dx;
                } else if (!(f & 16u)) {
                    if (p + 2 > end) return;
                    cur_x += rd_be_s16(p);
                    p += 2;
                }
                xs[i] = static_cast<float>(cur_x);
            }
            int32_t cur_y = 0;
            for (uint16_t i = 0; i < npts; ++i) {
                uint8_t f = flags[i];
                if (f & 4u) {
                    if (p >= end) return;
                    int32_t dy = *p++;
                    cur_y += (f & 32u) ? dy : -dy;
                } else if (!(f & 32u)) {
                    if (p + 2 > end) return;
                    cur_y += rd_be_s16(p);
                    p += 2;
                }
                ys[i] = static_cast<float>(cur_y);
            }

            uint16_t start = 0;
            for (int c = 0; c < num_contours; ++c) {
                uint16_t last = end_pts[static_cast<size_t>(c)];
                if (last >= npts || last < start) break;
                std::vector<ContourPt> pts;
                pts.reserve(static_cast<size_t>(last - start + 1));
                for (uint16_t i = start; i <= last; ++i) {
                    float x = m00 * xs[i] + m01 * ys[i] + tx;
                    float y = m10 * xs[i] + m11 * ys[i] + ty;
                    pts.push_back({x, y, (flags[i] & 1u) != 0});
                }
                contours.push_back(std::move(pts));
                start = last + 1;
            }
        } else if (num_contours < 0) {
            for (;;) {
                if (p + 4 > end) break;
                uint16_t fl = abi::rd_be16(p);
                uint16_t sub_gid = abi::rd_be16(p + 2);
                p += 4;
                float dx = 0, dy = 0;
                if (fl & 1u) {
                    if (p + 4 > end) break;
                    dx = static_cast<float>(rd_be_s16(p));
                    dy = static_cast<float>(rd_be_s16(p + 2));
                    p += 4;
                } else {
                    if (p + 2 > end) break;
                    dx = static_cast<float>(static_cast<int8_t>(p[0]));
                    dy = static_cast<float>(static_cast<int8_t>(p[1]));
                    p += 2;
                }
                float a = 1, b = 0, c = 0, d = 1;
                if (fl & 8u) {
                    if (p + 2 > end) break;
                    a = d = static_cast<float>(rd_be_s16(p)) / 16384.0f;
                    p += 2;
                } else if (fl & 64u) {
                    if (p + 4 > end) break;
                    a = static_cast<float>(rd_be_s16(p)) / 16384.0f;
                    d = static_cast<float>(rd_be_s16(p + 2)) / 16384.0f;
                    p += 4;
                } else if (fl & 128u) {
                    if (p + 8 > end) break;
                    a = static_cast<float>(rd_be_s16(p)) / 16384.0f;
                    b = static_cast<float>(rd_be_s16(p + 2)) / 16384.0f;
                    c = static_cast<float>(rd_be_s16(p + 4)) / 16384.0f;
                    d = static_cast<float>(rd_be_s16(p + 6)) / 16384.0f;
                    p += 8;
                }
                float nm00 = m00 * a + m01 * c, nm01 = m00 * b + m01 * d;
                float nm10 = m10 * a + m11 * c, nm11 = m10 * b + m11 * d;
                float ntx = m00 * dx + m01 * dy + tx, nty = m10 * dx + m11 * dy + ty;
                collect_contours(sub_gid, nm00, nm01, nm10, nm11, ntx, nty, depth + 1, contours);
                if (!(fl & 32u)) break;
            }
        }
    }

    std::vector<uint8_t> _data;
    bool     _loaded = false;
    uint32_t _cmap = 0, _loca = 0, _glyf = 0, _head = 0, _hhea = 0, _hmtx = 0, _maxp = 0, _kern = 0;
    uint16_t _units_per_em = 1000;
    int16_t  _ascent = 800, _descent = -200, _line_gap = 0;
    uint16_t _num_glyphs = 0, _num_hmetrics = 0;
    int16_t  _index_to_loc_fmt = 0;
    uint32_t _cmap_sub_fmt4 = 0, _cmap_sub_fmt12 = 0;
};

} // namespace usr
