// Method-level model of the NV30 / NV40 3D engine for host tests: it runs the push buffer from memory (jumps to a ring
// that does not start at address 0 included), keeps the 3D object's state and executes clears and draws into video
// memory with the vertex program model (vp_sim.h) and the fragment program model (fp_sim.h)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Modelled: triangles, triangle strips and fans, quads, quad strips and polygons, clipping to the view volume, flat and
// smooth (perspective correct) varyings, the top-left fill rule (UNVERIFIED for this hardware), facing and culling,
// scissor, depth (Z16, Z24S8), two-sided stencil, alpha test, blending with separate alpha equations (NV40), colour
// masks, linear and swizzled targets of the RT_FORMAT colour codes, textures of the NV40 formats in linear and
// swizzled layouts with their swizzle word, wrap modes, nearest / linear filters and mipmaps, depth compares, the
// back-end semaphore. Anything else the program asks for (points, lines, polygon offset, unknown methods) is an error,
// so a test sees what the driver used that the model does not know.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "core/util/geom_rules.h"
#include "drivers/nv-common/nv40_3d.h"
#include "drivers/nv-common/test/fp_sim.h"
#include "drivers/nv-common/test/vp_sim.h"

namespace nv40model {

namespace n = fb::nv40;

struct Config {
    bool curie = true;
    bool gpu_be = false;          // memory read as big-endian words (RSX)
    bool vertex_fetch_be = false; // attributes and indices big-endian
    bool psize_params = false;    // the VP point size only with POINT_PARAMETERS_ENABLE (RSX)
    bool stipple_rsx = false;     // POLYGON_STIPPLE_PATTERN rows and bit order of the RSX, else the G70's (stipple_word)
    bool depth_alias_faults = false; // A8L8 / A16L16 textures on a depth buffer raise STATE_INVALID (RSX)
    bool identity_remap = false;  // 16-bit and float textures remap with identity inputs only (RSX)
    bool x16_unsigned = false;    // X16 ignores the SIGNED bits (RSX, rpcs3 Common/TextureUtils.cpp:1309)
    bool rt_change_kick = false;  // render targets change only in a new submission after drawing (desktop NV4x)
    bool depth_bounds = true;     // DEPTH_BOUNDS_TEST_* (the NV35 and NV40 classes, rnndb)
    bool round_down = false;      // unorm stores truncate, FP16 texels and registers round toward zero (UNVERIFIED which)
    uint32_t obj_3d = 0, dma_vram = 0, dma_gart = 0, dma_sem = 0;
    uint32_t dma_query = 0, query_base = 0, query_bytes = 0; // the query DMA object: video memory at query_base
    uint32_t push_base = 0; // push address of ring word 0, which jumps give
    uint32_t push_off = 0;  // ring word 0 in vram or gart
    bool push_in_gart = false;
};

class Model {
public:
    Config cfg;
    std::vector<uint8_t> vram, gart, sem; // the semaphore DMA object's memory
    std::string err;
    uint64_t draws = 0, clears = 0, tris = 0, quads_shaded = 0;

    explicit Model(const Config& c) : cfg(c) {
        vs_.cfg = c.curie ? vpsim::kNv40 : vpsim::kNv30;
        vp_code_.assign(size_t(vs_.cfg.insns) * 4, 0);
        vp_const_.assign(size_t(vs_.cfg.consts) * 4, 0.0f);
        for (auto& a : attr_value_) a[3] = 1.0f; // UNVERIFIED: the reset value
    }

    // Runs ring words get .. put (word indices of the ring) as the pusher does: a method's data may continue in a later
    // run; false on an error (err)
    bool run(uint32_t get, uint32_t put, uint32_t ring_words) {
        uint32_t at = get;
        drawn_ = false;
        for (uint32_t guard = 0; at != put; ++guard) {
            if (guard > (1u << 26)) return fail("push buffer does not end at PUT");
            if (at >= ring_words) return fail("GET beyond the ring");
            const uint32_t w = ring(at++);
            if (pend_left_) {
                --pend_left_;
                if (!method(pend_subc_, pend_mthd_, w)) return false;
                if (!pend_ni_) pend_mthd_ += 4;
                continue;
            }
            if ((w & 0xe0000003u) == 0x20000000u) { // old jump
                const uint32_t to = w & 0x1ffffffcu;
                if (to < cfg.push_base || (to - cfg.push_base) / 4 >= ring_words) return fail("jump outside of the ring");
                at = (to - cfg.push_base) / 4;
                continue;
            }
            if (w & 0xa0030003u) return fail("push header kind the model does not know: " + hex(w));
            pend_left_ = w >> 18 & 0x7ff, pend_subc_ = w >> 13 & 7, pend_mthd_ = w & 0x1ffc, pend_ni_ = w & n::kNi;
            if (at + pend_left_ > ring_words) return fail("method data beyond the ring end");
        }
        return true;
    }

    uint32_t state(uint32_t mthd) const { return st_[mthd / 4]; }
    bool smooth_line_state = false;
    uint32_t smooth_line_draws = 0;
    uint32_t rd32(const std::vector<uint8_t>& m, uint64_t off, bool be) const {
        if (off + 4 > m.size()) return 0;
        const uint8_t* p = &m[off];
        return be ? uint32_t(p[0]) << 24 | p[1] << 16 | p[2] << 8 | p[3] : uint32_t(p[3]) << 24 | p[2] << 16 | p[1] << 8 | p[0];
    }
    void wr32(std::vector<uint8_t>& m, uint64_t off, uint32_t v, bool be) {
        if (off + 4 > m.size()) return void(fail("write beyond memory"));
        uint8_t* p = &m[off];
        for (int k = 0; k < 4; ++k) p[k] = uint8_t(be ? v >> (24 - 8 * k) : v >> (8 * k));
    }

private:
    uint32_t st_[0x2000 / 4] = {};
    bool bound_ = false;
    vpsim::Machine vs_;
    bool drawn_ = false; // a draw or clear in this submission
    std::vector<uint32_t> vp_code_;
    std::vector<float> vp_const_;
    uint32_t vp_upload_ = 0, vp_const_id_ = 0, vp_const_word_ = 0;
    float attr_value_[16][4] = {};
    uint32_t pend_left_ = 0, pend_subc_ = 0, pend_mthd_ = 0;
    bool pend_ni_ = false;
    std::vector<uint32_t> fp_mem_;
    uint32_t fp_off_ = ~0u;
    uint64_t samples_ = 0; // passing samples since QUERY_RESET
    std::vector<uint32_t> zeta_offs_; // video memory offsets used as depth buffers
    uint32_t prim_ = 0;
    enum Kind { kTri, kPoint, kLine } kind_ = kTri; // of the primitive being rastered
    // line stipple (GL 4.6 compatibility 14.5.2.2): the counter of the primitive, the segment's major axis span
    uint32_t stip_ = 0, lcount_ = 0;
    int32_t lfirst_ = 0, lstep_ = 1;
    bool lymajor_ = false;
    float line_bx_ = 0, line_by_ = 0; // major direction of the line being drawn, for its tie rule
    float pt_x_ = 0, pt_y_ = 0, pt_size_ = 1;     // point centre and size, for the sprite coordinates
    bool face_front_ = true;                      // facing of the edges and points of an unfilled polygon
    float offset_ = 0;                            // polygon offset of the primitive being rastered
    bool in_prim_ = false;

    static float fl(uint32_t u) {
        float v;
        std::memcpy(&v, &u, 4);
        return v;
    }
    static std::string hex(uint32_t v) {
        char b[16];
        std::snprintf(b, sizeof(b), "%08x", v);
        return b;
    }
    bool fail(const std::string& e) {
        if (err.empty()) err = e;
        return false;
    }
    uint32_t ring(uint32_t i) const {
        const std::vector<uint8_t>& m = cfg.push_in_gart ? gart : vram;
        return rd32(m, uint64_t(cfg.push_off) + 4ull * i, cfg.gpu_be);
    }

    // Methods the model accepts as state without an action of their own
    static bool known_state(uint32_t m) {
        static const uint32_t kRanges[][2] = {
            {0x0180, 0x01bc}, {0x0200, 0x0224}, {0x022c, 0x0230}, {0x023c, 0x0240}, {0x0280, 0x0290}, {0x02b8, 0x02c8},
            {0x0300, 0x0348}, {0x0348, 0x0368}, {0x0368, 0x037c}, {0x0380, 0x038c}, {0x0394, 0x039c}, {0x03b0, 0x03b4}, {0x03b8, 0x03c0},
            {0x08c0, 0x08c8}, {0x08e4, 0x08e8}, {0x08fc, 0x0900}, {0x0a00, 0x0a08}, {0x0a20, 0x0a40}, {0x0a60, 0x0a80},
            {0x0b40, 0x0b44}, {0x142c, 0x1430}, {0x1450, 0x1458}, {0x1478, 0x1500}, {0x1680, 0x16c0}, {0x1710, 0x171c},
            {0x173c, 0x1780}, {0x17e0, 0x17ec}, {0x181c, 0x1824}, {0x1828, 0x1840}, {0x1840, 0x1880}, {0x1a00, 0x1c00},
            {0x1d60, 0x1d68}, {0x1d64, 0x1d68}, {0x1d6c, 0x1d70}, {0x1d78, 0x1d80}, {0x1d80, 0x1d84}, {0x1d88, 0x1d94},
            {0x1da4, 0x1da8}, {0x1dac, 0x1dbc}, {0x1e98, 0x1e9c}, {0x1e94, 0x1e98}, {0x1ea0, 0x1ea4}, {0x1ea4, 0x1eb0},
            {0x1ee0, 0x1eec}, {0x1ef8, 0x1efc}, {0x1f80, 0x1fc0}, {0x1fc4, 0x1fd8}, {0x1fd8, 0x1fdc}, {0x1ff0, 0x1ff8},
        };
        for (const auto& r : kRanges)
            if (m >= r[0] && m < r[1]) return true;
        return false;
    }

    bool method(uint32_t subc, uint32_t m, uint32_t v) {
        if (subc != n::kSc3d) return true; // the 2D objects belong to the NV04 model
        if (m == 0) {
            if (v != cfg.obj_3d) return fail("3D subchannel bound to " + hex(v));
            bound_ = true;
            return true;
        }
        if (!bound_) return fail("3D method before the object");
        // the G70 writes colour still pending at a target change into the new targets; 3D WAIT_FOR_IDLE and NOTIFY do
        // not order it, a submission does (g70-validation.md GPU hang, ps3 Mesa 84522ddf467; the RSX passes)
        if (cfg.rt_change_kick && drawn_ && st_[m / 4] != v &&
            (m == n::kRtFormat || m == n::kColor0Pitch || m == n::kColor0Offset || m == n::kZetaOffset || m == n::kColor1Offset ||
             m == n::kColor1Pitch || m == n::kRtEnable || m == n::kZetaPitch || (m >= n::kColor2Pitch && m <= n::kColor3Offset + 4)))
            return fail("render target " + hex(m) + " changed after drawing in the same submission");
        switch (m) {
        case n::kVpUploadFromId: vp_upload_ = v * 4; return true;
        case n::kVpUploadConstId: vp_const_id_ = v, vp_const_word_ = 0; return true;
        case n::kBeginEnd:
            if (v > n::kPrimPolygon) return fail("BEGIN_END primitive");
            if (v != n::kPrimStop && in_prim_) return fail("BEGIN_END inside a primitive");
            if (v == n::kPrimStop && !in_prim_) return fail("BEGIN_END STOP without a primitive");
            in_prim_ = v != n::kPrimStop;
            if (in_prim_) batch_.clear(), indexed_ = -1, prim_ = v;
            else return flush_prim();
            return true;
        case n::kVbVertexBatch:
        case n::kVbIndexBatch: {
            if (!in_prim_) return fail("vertex batch outside BEGIN_END");
            const int kind = m == n::kVbIndexBatch;
            if (indexed_ >= 0 && indexed_ != kind) return fail("vertex, index and inline batches in one primitive");
            indexed_ = kind;
            const uint32_t first = v & 0xffffff, k = (v >> 24) + 1;
            for (uint32_t i = 0; i < k; ++i) batch_.push_back(first + i);
            return true;
        }
        case n::kClearBuffers: st_[m / 4] = v, drawn_ = true; return clear(v);
        case n::kSemRelease: {
            st_[m / 4] = v;
            const uint32_t off = st_[n::kSemOffset / 4];
            if (st_[0x1a4 / 4] != cfg.dma_sem) return fail("semaphore release without the semaphore DMA object");
            if (off & 15) return fail("semaphore offset not 16-byte aligned");
            wr32(sem, off, v, cfg.gpu_be);
            return true;
        }
        case n::kVbElementU16: case n::kVbElementU32: // inline indices: two 16-bit ones per word, low first, or one
            if (!in_prim_) return fail("inline indices outside BEGIN_END");
            if (indexed_ >= 0 && indexed_ != 2) return fail("vertex, index and inline batches in one primitive");
            indexed_ = 2;
            if (m == n::kVbElementU32) batch_.push_back(v);
            else batch_.push_back(v & 0xffff), batch_.push_back(v >> 16);
            return true;
        // occlusion queries as Mesa nv30_query.c drives them: report 1 counts the samples passing while enabled, a GET
        // writes a 16-byte report (timestamp, count, status 0) into the query DMA object
        case n::kQueryReset:
            if (v != 1) return fail("QUERY_RESET of a report other than 1");
            samples_ = 0;
            return true;
        case n::kQueryEnable: st_[m / 4] = v; return true;
        case n::kQueryGet: {
            const uint32_t off = v & 0xffffff;
            if (v >> 24 != 1) return fail("QUERY_GET of a report other than 1");
            if (st_[n::kDmaQuery / 4] != cfg.dma_query || !cfg.dma_query) return fail("QUERY_GET without the query DMA object");
            if ((off & 15) || off + 16 > cfg.query_bytes) return fail("QUERY_GET offset");
            const uint32_t rep[4] = {0, 0, uint32_t(samples_), 0};
            for (uint32_t k = 0; k < 4; ++k) wr32(vram, uint64_t{cfg.query_base} + off + 4 * k, rep[k], cfg.gpu_be);
            return true;
        }
        default: break;
        }
        if (m >= n::kVpUploadInst && m < n::kVpUploadInst + 0x80) {
            if (vp_upload_ >= vp_code_.size()) return fail("vertex program upload beyond the instruction memory");
            vp_code_[vp_upload_++] = v;
            return true;
        }
        if (m >= 0x1c00 && m < 0x1d00) { // VTX_ATTR_4F: the value of a location without an array
            std::memcpy(&attr_value_[(m - 0x1c00) / 16][(m >> 2) & 3], &v, 4);
            return true;
        }
        if (m >= 0x1f00 && m < 0x1f80) {
            const uint32_t slot = vp_const_id_ + vp_const_word_ / 4;
            if (slot >= vs_.cfg.consts) return fail("vertex program constant beyond the memory");
            float f;
            std::memcpy(&f, &v, 4);
            vp_const_[slot * 4 + vp_const_word_ % 4] = f, ++vp_const_word_;
            return true;
        }
        if (!known_state(m) && !(m == n::kBlendColorFloat && cfg.curie)) return fail("method the model does not know: " + hex(m)); // NV30: NORMALIZE_ENABLE
        if (!cfg.curie && (m == n::kZetaPitch || (m >= 0x0280 && m < 0x0290) || m == n::kVpAttribEn || m == n::kVpResultEn ||
                           (m >= n::kTexSize1 && m < n::kTexSize1 + 0x40) || m == n::kDmaColor2 || m == n::kDmaColor3))
            return fail("NV40 method on the NV30 class: " + hex(m));
        if (!cfg.depth_bounds && m >= n::kDepthBoundsTestEnable && m <= n::kDepthBoundsZmax)
            return fail("DEPTH_BOUNDS_TEST on a class without it: " + hex(m));
        st_[m / 4] = v;
        return true;
    }

    // --- surfaces ---

    struct Target {
        bool on = false;
        uint32_t fmt = 0, off = 0, pitch = 0, bpp = 0;
        bool swz = false;
        uint32_t msx = 0, msy = 0; // samples as 2 (x) or 2 x 2 texels of the surface per pixel
    };
    // RT_FORMAT bits 12-15, the gcm surface antialias modes (RPCS3 gcm_enums.h): 0 one sample, 3 two (diagonal),
    // 4 four (square); 5 (rotated four) and the others refused, their sample positions unknown
    bool ms_mode(uint32_t& msx, uint32_t& msy) {
        const uint32_t m = st_[n::kRtFormat / 4] >> 12 & 15;
        msx = m ? 1 : 0, msy = m == 4 ? 1 : 0;
        return m == 0 || m == 3 || m == 4 || fail("RT_FORMAT antialias mode " + hex(m));
    }
    // MULTISAMPLE_CONTROL bit 4 (alpha to coverage) or 8 (alpha to one), with the enable on a multisampled target
    bool ms_alpha(uint32_t bit) const {
        const uint32_t msc = st_[n::kMultisampleControl / 4];
        return samples() > 1 && (msc & 1) && (msc & bit);
    }
    uint32_t samples() const {
        const uint32_t m = st_[n::kRtFormat / 4] >> 12 & 15;
        return m == 4 ? 4 : m == 3 ? 2 : 1;
    }
    // Sample s of a pixel, from its upper left corner: 2x (0.25, 0.25) and (0.75, 0.75) as the left and right texel
    // (UNVERIFIED which diagonal), 4x the square grid of the texels (g70-validation.md edge sweep)
    static void sample_pos(uint32_t n, uint32_t s, float& x, float& y) {
        if (n == 1) x = y = 0.5f;
        else if (n == 2) x = y = s ? 0.75f : 0.25f;
        else x = s & 1 ? 0.75f : 0.25f, y = s & 2 ? 0.75f : 0.25f;
    }
    uint32_t width() const { return st_[n::kRtHoriz / 4] >> 16; }
    uint32_t height() const { return st_[n::kRtVert / 4] >> 16; }
    static bool float_rt(uint32_t f) { return f == n::kRtA16B16G16R16F || f == n::kRtA32B32G32R32F || f == n::kRtR32F; }
    bool fp32_target() const {
        const uint32_t f = st_[n::kRtFormat / 4] & 0x1f;
        return (st_[n::kRtEnable / 4] & 15) && (f == n::kRtA32B32G32R32F || f == n::kRtR32F);
    }
    static uint32_t color_bpp(uint32_t f) {
        switch (f) {
        case n::kRtR5G6B5: case n::kRtG8B8: return 2;
        case n::kRtB8: return 1;
        case n::kRtA16B16G16R16F: return 8;
        case n::kRtA32B32G32R32F: return 16;
        case n::kRtX8R8G8B8: case n::kRtA8R8G8B8: case n::kRtR32F: case n::kRtX8B8G8R8: case n::kRtA8B8G8R8: return 4;
        default: return 0;
        }
    }
    bool target(uint32_t i, Target& t) {
        const uint32_t fmt = st_[n::kRtFormat / 4], en = st_[n::kRtEnable / 4];
        t = Target{};
        if (!(en >> i & 1)) return true;
        if (i && !(en & n::kRtEnableMrt)) {
            if (cfg.gpu_be) return fail("colour broadcast without the MRT bit (no libgcm mode)");
        }
        static const uint32_t kOff[4] = {n::kColor0Offset, n::kColor1Offset, n::kColor2Offset, n::kColor3Offset};
        t.on = true, t.fmt = fmt & 0x1f, t.off = st_[kOff[i] / 4], t.swz = (fmt >> 8 & 15) == 2;
        if ((fmt >> 8 & 15) != 1 && !t.swz) return fail("RT_FORMAT type");
        if (!ms_mode(t.msx, t.msy)) return false;
        if (t.msx && t.swz) return fail("swizzled multisampled target (Mesa nv30_miptree.c: linear)");
        if (t.msx && float_rt(t.fmt)) return fail("multisampled float target (UNVERIFIED, not offered)");
        if (!cfg.curie && i > 1) return fail("NV30 has two colour targets");
        t.pitch = i == 0 ? st_[n::kColor0Pitch / 4] & (cfg.curie ? ~0u : 0xffffu)
                         : st_[(i == 1 ? n::kColor1Pitch : i == 2 ? n::kColor2Pitch : n::kColor3Pitch) / 4];
        t.bpp = color_bpp(t.fmt);
        if (!t.bpp) return fail("RT_FORMAT colour code " + hex(t.fmt));
        if (t.swz && (t.fmt == n::kRtB8 || t.fmt == n::kRtG8B8 || t.fmt == n::kRtR32F) && cfg.gpu_be)
            return fail("swizzled B8 / G8B8 / X32 target (RSX: STATE_INVALID)");
        if (t.swz && t.fmt == n::kRtB8 && cfg.curie) return fail("swizzled B8 target (G70: renders nothing, g70-validation.md)");
        if (t.swz && float_rt(t.fmt)) return fail("swizzled float target (rsx-3d-features.md: kept linear)");
        if (float_rt(t.fmt) && !cfg.curie) return fail("float target on NV3x");
        if (t.off & 63) return fail("colour target offset not 64-byte aligned");
        if (t.swz && (1u << (fmt >> 16 & 0xff)) != width()) return fail("swizzled target log2 width");
        if (t.swz && (1u << (fmt >> 24)) != height()) return fail("swizzled target log2 height");
        // RSX and G70: DATA_ERROR RT_FORMAT (g70-validation.md, ps3 Mesa f787071cc6c: 1x2, 1x4, 1x16 fail, 1x1 and Nx1 not)
        if (t.swz && cfg.curie && !(fmt >> 16 & 0xff) && (fmt >> 24)) return fail("swizzled target 1 pixel wide and taller");
        if (!t.swz && (t.pitch < (width() << t.msx) * t.bpp || t.pitch & 63)) return fail("colour pitch");
        return true;
    }
    bool zeta(Target& t) {
        const uint32_t fmt = st_[n::kRtFormat / 4];
        t = Target{};
        if (!(st_[n::kDepthTestEnable / 4] || st_[n::kStencil / 4] || st_[n::kStencil / 4 + 8] || zclear_)) return true;
        t.on = true, t.fmt = fmt & 0xe0, t.off = st_[n::kZetaOffset / 4], t.swz = (fmt >> 8 & 15) == 2;
        if (std::find(zeta_offs_.begin(), zeta_offs_.end(), t.off) == zeta_offs_.end()) zeta_offs_.push_back(t.off);
        t.pitch = cfg.curie ? st_[n::kZetaPitch / 4] : st_[n::kColor0Pitch / 4] >> 16;
        t.bpp = t.fmt == n::kRtZ16 ? 2 : t.fmt == n::kRtZ24S8 ? 4 : 0;
        if (!t.bpp) return fail("RT_FORMAT zeta code");
        if (t.off & 63) return fail("zeta offset not 64-byte aligned");
        if (!ms_mode(t.msx, t.msy)) return false;
        if (t.msx && t.swz) return fail("swizzled multisampled zeta");
        if (!t.swz && (t.pitch < (width() << t.msx) * t.bpp || t.pitch & 63)) return fail("zeta pitch");
        Target c0;
        if (!target(0, c0)) return false;
        if (c0.on && c0.bpp != t.bpp && cfg.gpu_be && t.bpp == 2) return fail("Z16 with a colour target of another size");
        return true;
    }
    uint64_t texel_addr(const Target& t, uint32_t x, uint32_t y, uint32_t s = 0) const {
        if (t.swz) return t.off + uint64_t(n::swizzle_index(x, y, 0, width(), height(), 1)) * t.bpp;
        x = (x << t.msx) + (s & t.msx), y = (y << t.msy) + (s >> t.msx);
        return t.off + uint64_t(y) * t.pitch + uint64_t(x) * t.bpp;
    }

    // Pixel of a colour target as RGBA floats and back
    static float half_to_float(uint16_t h) {
        const uint32_t s = h >> 15, e = h >> 10 & 31, m = h & 1023;
        float f = e == 0 ? std::ldexp(float(m), -24) : e == 31 ? (m ? NAN : INFINITY) : std::ldexp(float(m | 1024), int(e) - 25);
        return s ? -f : f;
    }
    static uint16_t float_to_half(float f) {
        const float r = fpsim::half_round(f);
        if (std::isnan(r)) return 0x7e00;
        uint16_t s = std::signbit(r) ? 0x8000 : 0;
        const float a = std::fabs(r);
        if (std::isinf(a)) return s | 0x7c00;
        if (a < 6.103515625e-05f) return s | uint16_t(std::lround(a * 16777216.0f));
        int e;
        const float m = std::frexp(a, &e); // a = m 2^e
        return s | uint16_t((e + 14) << 10) | uint16_t(std::lround((m * 2.0f - 1.0f) * 1024.0f));
    }
    uint32_t unorm(float v, uint32_t bits) const {
        v = std::fmin(std::fmax(v, 0.0f), 1.0f);
        const float x = v * float((1u << bits) - 1);
        return uint32_t(cfg.round_down ? std::floor(x) : std::lround(x));
    }
    void read_px(const Target& t, uint32_t x, uint32_t y, float c[4], uint32_t s = 0) const {
        const uint64_t a = texel_addr(t, x, y, s);
        const bool be = cfg.gpu_be;
        auto u8 = [&](uint64_t o) { return o < vram.size() ? vram[o] : uint8_t(0); };
        auto u16 = [&](uint64_t o) { return be ? uint16_t(u8(o) << 8 | u8(o + 1)) : uint16_t(u8(o) | u8(o + 1) << 8); };
        const uint32_t w = t.bpp == 4 ? rd32(vram, a, be) : 0;
        switch (t.fmt) {
        case n::kRtR5G6B5: {
            const uint32_t p = u16(a);
            c[0] = float(p >> 11) / 31.0f, c[1] = float(p >> 5 & 63) / 63.0f, c[2] = float(p & 31) / 31.0f, c[3] = 1.0f;
            break;
        }
        case n::kRtX8R8G8B8: case n::kRtA8R8G8B8:
            c[0] = float(w >> 16 & 255) / 255.0f, c[1] = float(w >> 8 & 255) / 255.0f, c[2] = float(w & 255) / 255.0f;
            c[3] = t.fmt == n::kRtA8R8G8B8 ? float(w >> 24) / 255.0f : 1.0f;
            break;
        case n::kRtX8B8G8R8: case n::kRtA8B8G8R8:
            c[0] = float(w & 255) / 255.0f, c[1] = float(w >> 8 & 255) / 255.0f, c[2] = float(w >> 16 & 255) / 255.0f;
            c[3] = t.fmt == n::kRtA8B8G8R8 ? float(w >> 24) / 255.0f : 1.0f;
            break;
        case n::kRtB8: c[0] = c[1] = c[3] = 0, c[2] = float(u8(a)) / 255.0f; break;
        case n::kRtG8B8: { // RSX: green and blue as a big-endian 16-bit word, green first in memory
            c[0] = c[3] = 0, c[1] = float(u8(a)) / 255.0f, c[2] = float(u8(a + 1)) / 255.0f;
            break;
        }
        case n::kRtA16B16G16R16F:
            for (int k = 0; k < 4; ++k) c[k] = half_to_float(u16(a + 2 * k));
            break;
        case n::kRtA32B32G32R32F:
            for (int k = 0; k < 4; ++k) {
                const uint32_t b = rd32(vram, a + 4 * k, be);
                std::memcpy(&c[k], &b, 4);
            }
            break;
        case n::kRtR32F: std::memcpy(&c[0], &w, 4), c[1] = c[2] = 0, c[3] = 1; break;
        default: break;
        }
    }
    void write_px(const Target& t, uint32_t x, uint32_t y, const float c[4], uint32_t mask, uint32_t s = 0) {
        float old[4];
        read_px(t, x, y, old, s);
        float v[4];
        for (int k = 0; k < 4; ++k) v[k] = mask >> k & 1 ? c[k] : old[k];
        const uint64_t a = texel_addr(t, x, y, s);
        const bool be = cfg.gpu_be;
        auto w8 = [&](uint64_t o, uint32_t b) { if (o < vram.size()) vram[o] = uint8_t(b); };
        auto w16 = [&](uint64_t o, uint32_t b) {
            if (be) w8(o, b >> 8), w8(o + 1, b);
            else w8(o, b), w8(o + 1, b >> 8);
        };
        switch (t.fmt) {
        case n::kRtR5G6B5: w16(a, unorm(v[0], 5) << 11 | unorm(v[1], 6) << 5 | unorm(v[2], 5)); break;
        case n::kRtX8R8G8B8: case n::kRtA8R8G8B8:
            wr32(vram, a, unorm(v[3], 8) << 24 | unorm(v[0], 8) << 16 | unorm(v[1], 8) << 8 | unorm(v[2], 8), be);
            break;
        case n::kRtX8B8G8R8: case n::kRtA8B8G8R8:
            wr32(vram, a, unorm(v[3], 8) << 24 | unorm(v[2], 8) << 16 | unorm(v[1], 8) << 8 | unorm(v[0], 8), be);
            break;
        case n::kRtB8: w8(a, unorm(v[2], 8)); break;
        case n::kRtG8B8: w8(a, unorm(v[1], 8)), w8(a + 1, unorm(v[2], 8)); break;
        case n::kRtA16B16G16R16F:
            for (int k = 0; k < 4; ++k) w16(a + 2 * k, float_to_half(v[k]));
            break;
        case n::kRtA32B32G32R32F:
            for (int k = 0; k < 4; ++k) {
                uint32_t b;
                std::memcpy(&b, &v[k], 4);
                wr32(vram, a + 4 * k, b, be);
            }
            break;
        case n::kRtR32F: {
            uint32_t b;
            std::memcpy(&b, &v[0], 4);
            wr32(vram, a, b, be);
            break;
        }
        default: break;
        }
    }
    uint32_t read_zs(const Target& z, uint32_t x, uint32_t y, uint32_t s = 0) const {
        const uint64_t a = texel_addr(z, x, y, s);
        if (z.bpp == 4) return rd32(vram, a, cfg.gpu_be);
        if (a + 2 > vram.size()) return 0;
        return cfg.gpu_be ? uint32_t(vram[a]) << 8 | vram[a + 1] : uint32_t(vram[a]) | uint32_t(vram[a + 1]) << 8;
    }
    void write_zs(const Target& z, uint32_t x, uint32_t y, uint32_t v, uint32_t s = 0) {
        const uint64_t a = texel_addr(z, x, y, s);
        if (z.bpp == 4) return wr32(vram, a, v, cfg.gpu_be);
        if (a + 2 > vram.size()) return;
        vram[a] = uint8_t(cfg.gpu_be ? v >> 8 : v), vram[a + 1] = uint8_t(cfg.gpu_be ? v : v >> 8);
    }

    // Scissor and viewport clip rectangle
    void bounds(uint32_t& x0, uint32_t& y0, uint32_t& x1, uint32_t& y1) const {
        x0 = 0, y0 = 0, x1 = width(), y1 = height();
        const uint32_t ch = st_[n::kViewportClipHoriz / 4], cv = st_[n::kViewportClipVert / 4];
        x0 = std::max(x0, ch & 0xffff), x1 = std::min(x1, (ch >> 16) + 1);
        y0 = std::max(y0, cv & 0xffff), y1 = std::min(y1, (cv >> 16) + 1);
        const uint32_t sh = st_[n::kScissorHoriz / 4], sv = st_[n::kScissorVert / 4];
        if (sh != 0x10000000u || sv != 0x10000000u) {
            x0 = std::max(x0, sh & 0xffff), x1 = std::min(x1, (sh & 0xffff) + (sh >> 16));
            y0 = std::max(y0, sv & 0xffff), y1 = std::min(y1, (sv & 0xffff) + (sv >> 16));
        }
        if (x1 < x0) x1 = x0;
        if (y1 < y0) y1 = y0;
    }

    bool zclear_ = false;
    bool clear(uint32_t b) {
        ++clears;
        zclear_ = b & (n::kClearDepth | n::kClearStencil);
        uint32_t x0, y0, x1, y1;
        bounds(x0, y0, x1, y1);
        for (uint32_t i = 0; i < 4 && (b & n::kClearRgba); ++i) {
            Target t;
            if (!target(i, t)) return false;
            if (!t.on) continue;
            const uint32_t cv = st_[n::kClearColorValue / 4];
            // the clear value as the target's bits: ARGB8888 order, R5G6B5 in the low 16 bits (Mesa nv30_clear.c)
            float c[4];
            if (t.bpp == 2 && t.fmt == n::kRtR5G6B5)
                c[0] = float(cv >> 11 & 31) / 31.0f, c[1] = float(cv >> 5 & 63) / 63.0f, c[2] = float(cv & 31) / 31.0f, c[3] = 1;
            else if (float_rt(t.fmt))
                return fail("CLEAR_SURFACE of a float target (no float clear colour)");
            else
                c[0] = float(cv >> 16 & 255) / 255.0f, c[1] = float(cv >> 8 & 255) / 255.0f, c[2] = float(cv & 255) / 255.0f,
                c[3] = float(cv >> 24) / 255.0f;
            const uint32_t mask = b >> 4 & 15;
            for (uint32_t y = y0; y < y1; ++y)
                for (uint32_t x = x0; x < x1; ++x)
                    for (uint32_t sm = 0; sm < samples(); ++sm) write_px(t, x, y, c, mask, sm);
        }
        if (b & (n::kClearDepth | n::kClearStencil)) {
            Target z;
            if (!zeta(z)) return false;
            const uint32_t v = st_[n::kClearDepthValue / 4];
            uint32_t keep = 0;
            if (z.bpp == 4) keep = (b & n::kClearDepth ? 0 : 0xffffff00u) | (b & n::kClearStencil ? 0 : 0xffu);
            else if (!(b & n::kClearDepth)) keep = 0xffff;
            for (uint32_t y = y0; y < y1; ++y)
                for (uint32_t x = x0; x < x1; ++x)
                    for (uint32_t sm = 0; sm < samples(); ++sm) write_zs(z, x, y, (read_zs(z, x, y, sm) & keep) | (v & ~keep), sm);
        }
        zclear_ = false;
        return true;
    }

    // --- draws ---

    std::vector<uint32_t> batch_;
    int indexed_ = -1;

    struct Vtx {
        float clip[4];
        float out[23][4];
        bool psz = false; // the program wrote the point size (result 6)
    };
    struct Win {
        float x, y, z, w; // window position, 1 / clip w
        float v[23][4];   // varyings divided by clip w (perspective correct)
        float flat[23][4];
    };

    bool fetch(uint32_t index, Vtx& o) {
        std::memcpy(vs_.attr, attr_value_, sizeof(attr_value_));
        if (cfg.curie) vs_.rel_lo = int(st_[0x1d64 / 4] & 0xffff), vs_.rel_hi = int(st_[0x1d64 / 4] >> 16);
        const bool be = cfg.vertex_fetch_be;
        for (uint32_t i = 0; i < 16; ++i) {
            const uint32_t fmt = st_[n::kVtxFmt / 4 + i], buf = st_[n::kVtxBuf / 4 + i];
            const uint32_t type = fmt & 15, size = fmt >> 4 & 15, stride = fmt >> 8 & 0xff;
            if (!size) continue;
            for (int k = 0; k < 4; ++k) vs_.attr[i][k] = k == 3 ? 1.0f : 0.0f;
            const std::vector<uint8_t>& mem = buf & n::kVtxBufDma1 ? gart : vram;
            const uint64_t base = uint64_t(buf & 0x0fffffff) + uint64_t(index) * stride;
            auto u8 = [&](uint64_t o2) { return o2 < mem.size() ? mem[o2] : uint8_t(0); };
            auto u16 = [&](uint64_t o2) { return be ? uint16_t(u8(o2) << 8 | u8(o2 + 1)) : uint16_t(u8(o2) | u8(o2 + 1) << 8); };
            for (uint32_t k = 0; k < size && k < 4; ++k) {
                float f = 0;
                switch (type) {
                case n::kVtxF32: {
                    const uint32_t b = rd32(mem, base + 4 * k, be);
                    std::memcpy(&f, &b, 4);
                    break;
                }
                case n::kVtxF16: f = half_to_float(u16(base + 2 * k)); break;
                case n::kVtxU8Norm: f = float(u8(base + k)) / 255.0f; break;
                case n::kVtxU8: f = float(u8(base + k)); break;
                case n::kVtxU8x4Bgra: f = float(u8(base + (k < 3 ? 2 - k : 3))) / 255.0f; break;
                case n::kVtxS16Norm: f = std::fmax(float(int16_t(u16(base + 2 * k))) / 32767.0f, -1.0f); break;
                case n::kVtxS16: f = float(int16_t(u16(base + 2 * k))); break;
                default: return fail("VTXFMT type " + std::to_string(type));
                }
                vs_.attr[i][k] = f;
            }
        }
        const uint32_t start = st_[n::kVpStartFromId / 4];
        // the program from VP_START to the first instruction with the end bit (bit 0 of its last word)
        uint32_t end = start;
        while (end < vs_.cfg.insns && !(vp_code_[end * 4 + 3] & 1)) ++end;
        if (end >= vs_.cfg.insns) return fail("vertex program without an end bit");
        vs_.words.assign(vp_code_.begin() + start * 4, vp_code_.begin() + (end + 1) * 4);
        vs_.consts = vp_const_;
        std::memset(vs_.exports, 0, sizeof(vs_.exports));
        vs_.written = 0, std::memset(vs_.written_comp, 0, sizeof(vs_.written_comp));
        for (auto& t : vs_.temp)
            for (float& c : t) c = NAN;
        std::memset(vs_.cc, 0, sizeof(vs_.cc));
        std::memset(vs_.a0, 0, sizeof(vs_.a0));
        vs_.stack.clear(), vs_.steps = 0, vs_.err.clear();
        if (!vs_.run()) return fail("vertex program: " + vs_.err);
        std::memcpy(o.out, vs_.exports, sizeof(o.out));
        o.psz = vs_.written >> 6 & 1;
        std::memcpy(o.clip, vs_.exports[0], sizeof(o.clip));
        return true;
    }
    uint32_t index_of(uint32_t i) {
        if (indexed_ != 1) return i;
        const uint32_t off = st_[n::kIdxBufOffset / 4], fmt = st_[n::kIdxBufFormat / 4];
        const std::vector<uint8_t>& mem = fmt & n::kIdxDma1 ? gart : vram;
        if ((fmt & 0xf0) == n::kIdxU16) {
            const uint64_t a = uint64_t(off) + 2ull * i;
            if (a + 2 > mem.size()) return 0;
            return cfg.vertex_fetch_be ? uint32_t(mem[a]) << 8 | mem[a + 1] : uint32_t(mem[a]) | uint32_t(mem[a + 1]) << 8;
        }
        return rd32(mem, uint64_t(off) + 4ull * i, cfg.vertex_fetch_be);
    }

    // DEPTH_CONTROL (RSX ZMIN_MAX_CONTROL, rpcs3 rsx_decode.h:634): bit 0 clips to the near and far planes, bits 4-7
    // clamp the depth to DEPTH_RANGE instead (Mesa nv30_state.c:191 sends one of both; UNVERIFIED: 0, the clamp on NV4x)
    bool zclip() const { return st_[n::kDepthControl / 4] & 1; }
    bool zclamp() const { return st_[n::kDepthControl / 4] & 0xf0; }
    bool flush_prim() {
        if (batch_.empty()) return true;
        if (st_[n::kDepthControl / 4] != 1 && st_[n::kDepthControl / 4] != 0x10) return fail("DEPTH_CONTROL " + hex(st_[n::kDepthControl / 4]));
        ++draws, drawn_ = true;
        fp_off_ = ~0u;
        const uint32_t p = prim_;
        // smooth lines are not modelled: with smooth_line_state the draw is counted and left out (state-only tests)
        const bool lines = (p >= 2 && p <= 4) || (p >= 5 && (st_[n::kPolygonModeFront / 4] == n::kGlLine || st_[n::kPolygonModeBack / 4] == n::kGlLine));
        if (st_[n::kLineSmoothEnable / 4] && lines) {
            if (!smooth_line_state) return fail("smooth lines are not modelled");
            return ++smooth_line_draws, true;
        }
        for (const uint32_t m : {st_[n::kPolygonModeFront / 4], st_[n::kPolygonModeBack / 4]})
            if (m && (m < n::kGlPoint || m > n::kGlFill)) return fail("polygon mode");
        // primitive restart (NV4x): runs between restart indices are primitives of their own; the index compared as
        // fetched, inline ones included (UNVERIFIED)
        const bool restart = st_[n::kPrimitiveRestartEnable / 4] != 0;
        if (restart && !cfg.curie) return fail("primitive restart on NV3x");
        if (restart && indexed_ == 0) return fail("primitive restart with a vertex batch");
        // the width the hardware compares is not known: a restart index wider than the 16-bit indices (UNVERIFIED)
        if (restart && indexed_ == 1 && (st_[n::kIdxBufFormat / 4] & 0xf0) == n::kIdxU16 && st_[n::kPrimitiveRestartIndex / 4] > 0xffff)
            return fail("restart index wider than the indices");
        std::vector<uint32_t> ids(batch_.size());
        for (size_t i = 0; i < batch_.size(); ++i) ids[i] = index_of(batch_[i]);
        for (size_t s = 0; s <= ids.size();) {
            size_t e = s;
            while (e < ids.size() && !(restart && ids[e] == st_[n::kPrimitiveRestartIndex / 4])) ++e;
            if (e > s && !assemble(p, ids.data() + s, uint32_t(e - s))) return false;
            s = e + 1;
        }
        return true;
    }

    bool assemble(uint32_t p, const uint32_t* ids, uint32_t nv) {
        std::vector<Vtx> vs(nv);
        for (uint32_t i = 0; i < nv; ++i)
            if (!fetch(ids[i], vs[i])) return false;
        const bool first = st_[n::kFlatshadeFirst / 4];
        // edges: bit k for the boundary edge from vertex k to k + 1, drawn in polygon mode line
        auto tri = [&](uint32_t a, uint32_t b, uint32_t c, uint32_t provoke, uint32_t edges = 7) {
            return triangle(vs[a], vs[b], vs[c], vs[provoke], edges);
        };
        auto line = [&](uint32_t a, uint32_t b) { return segment(vs[a], vs[b], vs[first ? a : b]); };
        stip_ = 0;
        switch (p) {
        case n::kPrimPoints:
            for (uint32_t i = 0; i < nv; ++i)
                if (!point(vs[i])) return false;
            break;
        case n::kPrimLines:
            for (uint32_t i = 0; i + 1 < nv; i += 2)
                if (!(stip_ = 0, line(i, i + 1))) return false;
            break;
        case n::kPrimLineStrip: case n::kPrimLineLoop:
            for (uint32_t i = 0; i + 1 < nv; ++i)
                if (!line(i, i + 1)) return false;
            if (p == n::kPrimLineLoop && nv > 2 && !segment(vs[nv - 1], vs[0], vs[first ? nv - 1 : 0])) return false;
            break;
        case n::kPrimTriangles:
            for (uint32_t i = 0; i + 2 < nv; i += 3)
                if (!tri(i, i + 1, i + 2, first ? i : i + 2)) return false;
            break;
        case n::kPrimTriangleStrip:
            for (uint32_t i = 0; i + 2 < nv; ++i)
                if (!(i & 1 ? tri(i + 1, i, i + 2, first ? i : i + 2) : tri(i, i + 1, i + 2, first ? i : i + 2))) return false;
            break;
        case n::kPrimTriangleFan: case n::kPrimPolygon:
            for (uint32_t i = 1; i + 1 < nv; ++i)
                if (!(p == n::kPrimPolygon ? tri(0, i, i + 1, 0, (i == 1 ? 1u : 0u) | 2u | (i + 2 == nv ? 4u : 0u))
                                           : tri(0, i, i + 1, first ? i : i + 1))) return false;
            break;
        case n::kPrimQuads:
            for (uint32_t i = 0; i + 3 < nv; i += 4)
                if (!tri(i, i + 1, i + 3, first ? i : i + 3, 5) || !tri(i + 1, i + 2, i + 3, first ? i : i + 3, 3)) return false;
            break;
        case n::kPrimQuadStrip:
            for (uint32_t i = 0; i + 3 < nv; i += 2)
                if (!tri(i, i + 1, i + 2, first ? i : i + 3, 5) || !tri(i + 1, i + 3, i + 2, first ? i : i + 3, 3)) return false;
            break;
        default: break;
        }
        return true;
    }

    // Vertices, line ends and point corners snap to 1/256 pixel, to nearest, halves away from 0 (UNVERIFIED: the
    // software pipe's grid; the hardware's is the checklist's corner sweep)
    static float grid(float v) { return std::round(v * 256.0f) / 256.0f; }

    Win window(const Vtx& v, const Vtx& provoke) const {
        float sc[3], tr[3];
        for (int k = 0; k < 3; ++k) sc[k] = fl(st_[n::kViewportScale / 4 + k]), tr[k] = fl(st_[n::kViewportTranslate / 4 + k]);
        Win w;
        const float iw = 1.0f / v.clip[3];
        w.x = v.clip[0] * iw * sc[0] + tr[0], w.y = v.clip[1] * iw * sc[1] + tr[1], w.z = v.clip[2] * iw * sc[2] + tr[2], w.w = iw;
        for (int e = 0; e < 23; ++e)
            for (int k = 0; k < 4; ++k) w.v[e][k] = v.out[e][k] * iw, w.flat[e][k] = provoke.out[e][k];
        return w;
    }

    // User clip planes: the slots VP_CLIP_PLANES_ENABLE enables (mode 2 per nibble, the only one known, Mesa
    // nv30_state_validate.c), NV4x with their VP_RESULT_EN bits; slot j's distance NV4x in .yzw of results 5 and 6, NV3x
    // in .x of 17 + j (nouveau nv40_vertprog.h, nv30_vertprog.h)
    bool user_planes(uint32_t& en) {
        const uint32_t r = st_[n::kVpClipPlanesEnable / 4];
        en = 0;
        for (uint32_t j = 0; j < 8; ++j) {
            const uint32_t m = r >> (4 * j) & 15;
            if (m && (m != 2 || j >= 6)) return fail("VP_CLIP_PLANES_ENABLE " + std::to_string(r));
            if (!m) continue;
            if (cfg.curie && !(st_[n::kVpResultEn / 4] >> (6 + j) & 1)) return fail("clip plane " + std::to_string(j) + " without its VP_RESULT_EN bit");
            en |= 1u << j;
        }
        return true;
    }
    float user_dist(const Vtx& v, uint32_t j) const { return cfg.curie ? v.out[j < 3 ? 5 : 6][j % 3 + 1] : v.out[17 + j][0]; }

    // Aliased points: a square of the point size around the centre, dropped when the centre is clipped (GL); the size
    // from the vertex program with RESULT_EN bit 5, else POINT_SIZE (UNVERIFIED)
    bool point(const Vtx& v, const Vtx* provoke = nullptr) {
        const float w = v.clip[3];
        for (int k = 0; k < (zclip() ? 3 : 2); ++k)
            if (!(v.clip[k] >= -w && v.clip[k] <= w)) return true;
        uint32_t en;
        if (!user_planes(en)) return false;
        for (uint32_t j = 0; j < 6; ++j)
            if (en >> j & 1 && !(user_dist(v, j) >= 0)) return true;
        // NV3x: no VP_RESULT_EN, the program's size when it writes one (UNVERIFIED: Mesa NV30 sends no enable)
        const bool vp_size = cfg.curie ? (st_[n::kVpResultEn / 4] & n::kResultEnPointSize) && (!cfg.psize_params || st_[n::kPointParametersEnable / 4])
                                       : v.psz;
        const float size = vp_size ? v.out[6][0] : fl(st_[n::kPointSize / 4]);
        if (!(size > 0)) return true;
        Win c = window(v, provoke ? *provoke : v);
        const float h = size * 0.5f;
        Win q[4] = {c, c, c, c};
        q[0].x -= h, q[0].y -= h, q[1].x += h, q[1].y -= h, q[2].x += h, q[2].y += h, q[3].x -= h, q[3].y += h;
        for (Win& e : q) e.x = grid(e.x), e.y = grid(e.y); // the corners; the sprite coordinate's centre unsnapped
        kind_ = kPoint, pt_x_ = c.x, pt_y_ = c.y, pt_size_ = size;
        const bool ok = raster(q[0], q[1], q[2]) && raster(q[0], q[2], q[3]);
        kind_ = kTri;
        return ok;
    }

    // Aliased lines: the segment clipped, then the parallelogram of the width along the minor axis; ties in where the
    // edge's inward normal points along the major direction: the first pixel column in, the last out (GL diamond exit,
    // UNVERIFIED, the software pipe's rule)
    bool segment(const Vtx& a0, const Vtx& b0, const Vtx& provoke) {
        float t0 = 0, t1 = 1;
        uint32_t en;
        if (!user_planes(en)) return false;
        for (int plane = 0; plane < 12; ++plane) {
            if (plane >= 6 && !(en >> (plane - 6) & 1)) continue;
            if ((plane == 4 || plane == 5) && !zclip()) continue;
            const int ax = plane / 2;
            const float da = plane >= 6 ? user_dist(a0, plane - 6) : plane & 1 ? a0.clip[3] - a0.clip[ax] : a0.clip[3] + a0.clip[ax];
            const float db = plane >= 6 ? user_dist(b0, plane - 6) : plane & 1 ? b0.clip[3] - b0.clip[ax] : b0.clip[3] + b0.clip[ax];
            if (da < 0 && db < 0) return true;
            if (da < 0) t0 = std::fmax(t0, da / (da - db));
            else if (db < 0) t1 = std::fmin(t1, da / (da - db));
        }
        if (!(t0 < t1)) return true;
        auto lerp = [&](float t) {
            Vtx r;
            for (int k = 0; k < 4; ++k) r.clip[k] = a0.clip[k] + t * (b0.clip[k] - a0.clip[k]);
            for (int e = 0; e < 23; ++e)
                for (int k = 0; k < 4; ++k) r.out[e][k] = a0.out[e][k] + t * (b0.out[e][k] - a0.out[e][k]);
            return r;
        };
        Win a = window(t0 > 0 ? lerp(t0) : a0, provoke), b = window(t1 < 1 ? lerp(t1) : b0, provoke);
        a.x = grid(a.x), a.y = grid(a.y), b.x = grid(b.x), b.y = grid(b.y);
        const float dx = b.x - a.x, dy = b.y - a.y;
        if (dx == 0 && dy == 0) return true;
        const float h = float(st_[n::kLineWidth / 4] & 0xff) / 16.0f;
        const bool xmajor = std::fabs(dx) >= std::fabs(dy);
        const float ox = xmajor ? 0 : h, oy = xmajor ? h : 0;
        const gpu::geom_rules::LineSpan sp = xmajor ? gpu::geom_rules::line_span(a.x, b.x) : gpu::geom_rules::line_span(a.y, b.y);
        lfirst_ = sp.first, lstep_ = sp.step, lcount_ = stip_, lymajor_ = !xmajor, stip_ += sp.count;
        line_bx_ = xmajor ? (dx > 0 ? 1.0f : -1.0f) : 0.0f, line_by_ = xmajor ? 0.0f : (dy > 0 ? 1.0f : -1.0f);
        Win q[4] = {a, b, b, a};
        const float sgn[4] = {-1, -1, 1, 1};
        for (int k = 0; k < 4; ++k) q[k].x += sgn[k] * ox, q[k].y += sgn[k] * oy;
        // each corner has the values at its t = (p - pa).(pb - pa) / |pb - pa|^2 (GL 4.6 equation 14.5, UNVERIFIED as
        // the software pipe's); z, 1 / w and the varyings over w are linear in window space
        for (Win& c : q) {
            const float t = ((c.x - a.x) * dx + (c.y - a.y) * dy) / (dx * dx + dy * dy);
            c.z = a.z + t * (b.z - a.z), c.w = a.w + t * (b.w - a.w);
            for (int e = 0; e < 23; ++e)
                for (int k = 0; k < 4; ++k) c.v[e][k] = a.v[e][k] + t * (b.v[e][k] - a.v[e][k]);
        }
        kind_ = kLine;
        const bool ok = raster(q[0], q[1], q[2]) && raster(q[0], q[2], q[3]);
        kind_ = kTri;
        return ok;
    }

    // Sutherland-Hodgman against the guard band in x, y and -w <= z <= w (DEPTH_CONTROL bit 0)
    bool triangle(const Vtx& a, const Vtx& b, const Vtx& c, const Vtx& provoke, uint32_t edges) {
        // x and y against a guard band of +-65536 pixels, z against the view volume (UNVERIFIED: the software pipe's
        // band; edges of polygon mode line clip to the view volume in segment())
        float guard[4];
        for (int ax = 0; ax < 2; ++ax) {
            const float s = fl(st_[n::kViewportScale / 4 + ax]), t = fl(st_[n::kViewportTranslate / 4 + ax]);
            const float lo = (-65536.0f - t) / s, hi = (65536.0f - t) / s;
            guard[2 * ax] = std::fmin(lo, hi), guard[2 * ax + 1] = std::fmax(lo, hi);
        }
        std::vector<Vtx> poly{a, b, c}, next;
        std::vector<bool> edge{(edges & 1) != 0, (edges & 2) != 0, (edges & 4) != 0}, next_edge; // a new edge on a plane is none
        uint32_t user;
        if (!user_planes(user)) return false;
        for (int plane = 0; plane < 12; ++plane) {
            if (plane >= 6 && !(user >> (plane - 6) & 1)) continue;
            if ((plane == 4 || plane == 5) && !zclip()) continue;
            next.clear(), next_edge.clear();
            auto dist = [&](const Vtx& v) {
                if (plane >= 6) return user_dist(v, uint32_t(plane - 6));
                const int ax = plane / 2;
                if (ax < 2) return plane & 1 ? guard[plane] * v.clip[3] - v.clip[ax] : v.clip[ax] - guard[plane] * v.clip[3];
                return plane & 1 ? v.clip[3] - v.clip[ax] : v.clip[3] + v.clip[ax];
            };
            for (size_t i = 0; i < poly.size(); ++i) {
                const Vtx& p = poly[i];
                const Vtx& q = poly[(i + 1) % poly.size()];
                const float dp = dist(p), dq = dist(q);
                if (dp >= 0) next.push_back(p), next_edge.push_back(edge[i]);
                if ((dp >= 0) != (dq >= 0)) {
                    // from the inside vertex: both triangles of a shared edge get the same point
                    const Vtx& i0 = dp >= 0 ? p : q;
                    const Vtx& o0 = dp >= 0 ? q : p;
                    const float di = dp >= 0 ? dp : dq, dout = dp >= 0 ? dq : dp, t = di / (di - dout);
                    Vtx r;
                    for (int k = 0; k < 4; ++k) r.clip[k] = i0.clip[k] + (o0.clip[k] - i0.clip[k]) * t;
                    for (int e = 0; e < 23; ++e)
                        for (int k = 0; k < 4; ++k) r.out[e][k] = i0.out[e][k] + (o0.out[e][k] - i0.out[e][k]) * t;
                    next.push_back(r), next_edge.push_back(dp < 0 && edge[i]);
                }
            }
            poly.swap(next), edge.swap(next_edge);
            if (poly.size() < 3) return true;
        }
        std::vector<Win> w(poly.size());
        float sc[3], tr[3];
        for (int k = 0; k < 3; ++k) sc[k] = fl(st_[n::kViewportScale / 4 + k]), tr[k] = fl(st_[n::kViewportTranslate / 4 + k]);
        for (size_t i = 0; i < poly.size(); ++i) {
            const float iw = 1.0f / poly[i].clip[3];
            w[i].x = grid(poly[i].clip[0] * iw * sc[0] + tr[0]);
            w[i].y = grid(poly[i].clip[1] * iw * sc[1] + tr[1]);
            w[i].z = poly[i].clip[2] * iw * sc[2] + tr[2];
            w[i].w = iw;
            for (int e = 0; e < 23; ++e)
                for (int k = 0; k < 4; ++k) w[i].v[e][k] = poly[i].out[e][k] * iw, w[i].flat[e][k] = provoke.out[e][k];
        }
        // facing, culling, the polygon mode and offset of the face (GL 4.6 sections 14.6.1, 14.6.4, 14.6.5)
        float area = 0;
        size_t big = 1;
        float big_area = 0;
        for (size_t i = 0; i < w.size(); ++i) area += w[i].x * w[(i + 1) % w.size()].y - w[(i + 1) % w.size()].x * w[i].y;
        for (size_t i = 1; i + 1 < w.size(); ++i) {
            const float t = (w[i].x - w[0].x) * (w[i + 1].y - w[0].y) - (w[i].y - w[0].y) * (w[i + 1].x - w[0].x);
            if (std::fabs(t) > std::fabs(big_area)) big_area = t, big = i;
        }
        if (area == 0 || big_area == 0) return true;
        const bool front = (st_[n::kFrontFace / 4] == n::kGlCw) ? area > 0 : area < 0; // rows go down
        if (st_[n::kCullFaceEnable / 4]) {
            const uint32_t cf = st_[n::kCullFace / 4];
            if (cf == n::kGlFrontAndBack || (cf == n::kGlFront && front) || (cf == n::kGlBack && !front)) return true;
        }
        const uint32_t set = st_[(front ? n::kPolygonModeFront : n::kPolygonModeBack) / 4], mode = set ? set : n::kGlFill;
        const uint32_t en = mode == n::kGlFill ? n::kPolygonOffsetFillEnable : mode == n::kGlLine ? n::kPolygonOffsetLineEnable
                                                                                                  : n::kPolygonOffsetPointEnable;
        offset_ = st_[en / 4] ? depth_offset(w[0], w[big], w[big + 1], big_area) : 0.0f;
        bool ok = true;
        if (mode == n::kGlFill) {
            for (size_t i = 1; ok && i + 1 < w.size(); ++i) ok = raster(w[0], w[i], w[i + 1]);
        } else {
            face_front_ = front;
            if (mode == n::kGlLine) {
                for (size_t i = 0; ok && i < poly.size(); ++i)
                    if (edge[i]) ok = segment(poly[i], poly[(i + 1) % poly.size()], provoke);
            } else {
                const Vtx* v[3] = {&a, &b, &c};
                for (int i = 0; ok && i < 3; ++i)
                    if (edges >> i & 1) ok = point(*v[i], &provoke);
            }
            face_front_ = true;
        }
        offset_ = 0;
        return ok;
    }

    // factor x the largest depth slope in x or y plus units of the depth buffer's resolution; units in 2^-bits
    // (Mesa nv30_state.c sends twice the GL units, UNVERIFIED), no clamp
    float depth_offset(const Win& a, const Win& b, const Win& c, float area) {
        const float ax = b.x - a.x, ay = b.y - a.y, bx = c.x - a.x, by = c.y - a.y, z1 = b.z - a.z, z2 = c.z - a.z;
        const float m = std::fmax(std::fabs((z1 * by - z2 * ay) / area), std::fabs((z2 * ax - z1 * bx) / area));
        Target z;
        const bool z16 = zeta(z) && z.on && z.bpp == 2;
        return fl(st_[n::kPolygonOffsetFactor / 4]) * m + fl(st_[n::kPolygonOffsetUnits / 4]) * std::ldexp(1.0f, z16 ? -16 : -24);
    }

    // Input register of the fragment program from the result registers of the vertex program
    int result_of_input(uint32_t in, bool back) const {
        const bool c = cfg.curie;
        switch (in) {
        case 1: return c ? (back ? 3 : 1) : (back ? 1 : 3);
        case 2: return c ? (back ? 4 : 2) : (back ? 2 : 4);
        case 3: return 5;
        default: break;
        }
        if (in >= 4 && in < 14) {
            const uint32_t tc = in - 4;
            return c ? (tc < 8 ? int(7 + tc) : int(15 + tc - 8)) : int(8 + tc);
        }
        return -1;
    }

    bool raster(const Win& a, const Win& b, const Win& c) {
        ++tris;
        // in double: exact for coordinates on the 1/256 grid, as the reference's integer edge functions
        const double area = (double(b.x) - a.x) * (double(c.y) - a.y) - (double(b.y) - a.y) * (double(c.x) - a.x);
        if (area == 0.0) return true;
        // the surface's rows go down: a counter-clockwise triangle on screen has a negative area here
        const bool ccw = area < 0;
        const bool front = kind_ != kTri ? face_front_ : ((st_[n::kFrontFace / 4] == n::kGlCw) ? !ccw : ccw);
        if (kind_ == kTri && st_[n::kCullFaceEnable / 4]) {
            const uint32_t cf = st_[n::kCullFace / 4];
            if (cf == n::kGlFrontAndBack || (cf == n::kGlFront && front) || (cf == n::kGlBack && !front)) return true;
        }
        uint32_t x0, y0, x1, y1;
        bounds(x0, y0, x1, y1);
        const float minx = std::floor(std::min({a.x, b.x, c.x})), maxx = std::ceil(std::max({a.x, b.x, c.x}));
        const float miny = std::floor(std::min({a.y, b.y, c.y})), maxy = std::ceil(std::max({a.y, b.y, c.y}));
        const int bx0 = std::max(int(x0), int(minx) - 1) & ~1, by0 = std::max(int(y0), int(miny) - 1) & ~1;
        const int bx1 = std::min(int(x1), int(maxx) + 1), by1 = std::min(int(y1), int(maxy) + 1);
        // edge functions with the top-left rule
        auto edge = [](const Win& p, const Win& q, double x, double y) {
            return (double(q.x) - p.x) * (y - p.y) - (double(q.y) - p.y) * (x - p.x);
        };
        auto inside = [&](double e, const Win& p, const Win& q) {
            if (e != 0) return area > 0 ? e > 0 : e < 0;
            const double dx = double(q.x) - p.x, dy = double(q.y) - p.y;
            if (kind_ == kLine) { // the inward normal along the major direction
                const double d = (area > 0 ? 1.0 : -1.0) * (dx * line_by_ - dy * line_bx_);
                if (d != 0) return d > 0;
            }
            const bool top_left = area > 0 ? (dy < 0 || (dy == 0 && dx > 0)) : (dy > 0 || (dy == 0 && dx < 0));
            return top_left;
        };
        // multisampled: coverage and depth per sample position with MULTISAMPLE_CONTROL's enable, else the centre's for
        // all; its coverage mask nibble per pixel of a quad (g70-validation.md), sample s bit s (UNVERIFIED)
        const uint32_t ns = samples(), msc = st_[n::kMultisampleControl / 4];
        const bool per_sample = ns > 1 && (msc & 1);
        uint32_t smask = (1u << ns) - 1;
        if (ns > 1) {
            const uint32_t m = msc >> 16;
            if (m != (m & 15) * 0x1111u) return fail("MULTISAMPLE_CONTROL coverage differs between the pixels of a quad (order UNVERIFIED)");
            smask &= m;
        }
        for (int qy = by0; qy < by1; qy += 2)
            for (int qx = bx0; qx < bx1; qx += 2) {
                float bary[4][3], zs[4][4];
                uint8_t cover[4];
                bool any = false;
                for (int l = 0; l < 4; ++l) {
                    const double px = double(qx + (l & 1)) + 0.5, py = double(qy + (l >> 1)) + 0.5;
                    const double e0 = edge(b, c, px, py), e1 = edge(c, a, px, py), e2 = edge(a, b, px, py);
                    bary[l][0] = float(e0 / area), bary[l][1] = float(e1 / area), bary[l][2] = float(e2 / area);
                    const int x = qx + (l & 1), y = qy + (l >> 1);
                    cover[l] = 0;
                    if (x < int(x0) || x >= int(x1) || y < int(y0) || y >= int(y1)) continue;
                    for (uint32_t sm = 0; sm < ns; ++sm) {
                        float sx = 0.5f, sy = 0.5f;
                        if (per_sample) sample_pos(ns, sm, sx, sy);
                        const double fx = double(x) + sx, fy = double(y) + sy;
                        const double f0 = edge(b, c, fx, fy), f1 = edge(c, a, fx, fy), f2 = edge(a, b, fx, fy);
                        if (inside(f0, b, c) && inside(f1, c, a) && inside(f2, a, b)) cover[l] = uint8_t(cover[l] | 1u << sm);
                        // as the centre's z in shade()
                        zs[l][sm] = float(f0 / area) * a.z + float(f1 / area) * b.z + float(f2 / area) * c.z;
                    }
                    cover[l] = uint8_t(cover[l] & smask);
                    if (kind_ == kTri && st_[n::kPolygonStippleEnable / 4]) {
                        // UNVERIFIED: the driver's stipple_word read back (word w: rows y % 32 == w G70, 31 - w RSX)
                        const uint32_t yy = uint32_t(y) & 31, xx = uint32_t(x) & 31;
                        const uint32_t wd = st_[n::kPolygonStipplePattern / 4 + (cfg.stipple_rsx ? 31 - yy : yy)];
                        if (!(wd >> (cfg.stipple_rsx ? 8 * (3 - xx / 8) + xx % 8 : 8 * (xx / 8) + 7 - xx % 8) & 1)) cover[l] = 0;
                    }
                    if (kind_ == kLine && st_[n::kLineStippleEnable / 4]) {
                        const uint32_t pat = st_[n::kLineStipplePattern / 4], fac = pat & 0xffff;
                        const uint32_t i = lcount_ + uint32_t(((lymajor_ ? y : x) - lfirst_) * lstep_);
                        if (!fac || !(pat >> (16 + (i / fac & 15)) & 1)) cover[l] = 0;
                    }
                    any = any || cover[l];
                }
                if (any && !shade(a, b, c, bary, cover, zs, front, qx, qy)) return false;
            }
        return true;
    }

    // --- fragments ---

    bool shade(const Win& a, const Win& b, const Win& c, const float (*bary)[3], const uint8_t* cover, const float (*zs)[4], bool front,
               int qx, int qy) {
        ++quads_shaded;
        fpsim::Quad q;
        const bool flat = st_[n::kShadeModel / 4] == n::kGlFlat;
        const uint32_t conv = st_[n::kCoordConventions / 4];
        float z[4];
        for (int l = 0; l < 4; ++l) {
            const float* br = bary[l];
            const float iw = br[0] * a.w + br[1] * b.w + br[2] * c.w;
            z[l] = br[0] * a.z + br[1] * b.z + br[2] * c.z + offset_;
            const float px = float(qx + (l & 1)), py = float(qy + (l >> 1));
            const bool integer = conv & 0x10000;
            q.in[0][l][0] = px + (integer ? 0.0f : 0.5f);
            q.in[0][l][1] = conv & 0x1000 ? float(conv & 0xfff) - py - (integer ? 0.0f : 0.5f) : py + (integer ? 0.0f : 0.5f);
            q.in[0][l][2] = z[l], q.in[0][l][3] = iw;
            for (uint32_t in = 1; in < 14; ++in) {
                const int r = result_of_input(in, !front && st_[n::kVertexTwoSideEnable / 4]);
                if (r < 0) continue;
                for (int k = 0; k < 4; ++k) {
                    float v;
                    if (flat && (in == 1 || in == 2)) v = a.flat[r][k];
                    else v = (br[0] * a.v[r][k] + br[1] * b.v[r][k] + br[2] * c.v[r][k]) / iw;
                    q.in[in][l][k] = v;
                }
                if (in == 3) q.in[3][l][1] = q.in[3][l][2] = q.in[3][l][3] = NAN;
            }
            // sprites: (s, t, 0, 1) across the point from its upper left corner in the texcoords POINT_SPRITE names
            const uint32_t sprite = st_[n::kPointSprite / 4];
            if (kind_ == kPoint && (sprite & n::kPointSpriteEnable))
                for (uint32_t tc = 0; tc < 8; ++tc) {
                    if (!(sprite >> (8 + tc) & 1)) continue;
                    q.in[4 + tc][l][0] = (px + 0.5f - pt_x_) / pt_size_ + 0.5f, q.in[4 + tc][l][1] = (py + 0.5f - pt_y_) / pt_size_ + 0.5f;
                    q.in[4 + tc][l][2] = 0.0f, q.in[4 + tc][l][3] = 1.0f;
                }
            q.in[14][l][0] = front ? 1.0f : -1.0f;
            q.in[14][l][1] = q.in[14][l][2] = q.in[14][l][3] = NAN;
        }
        // the program from video memory
        const uint32_t fpa = st_[n::kFpActiveProgram / 4];
        if ((fpa & 3) != 1) return fail("FP_ACTIVE_PROGRAM not in video memory (DMA0)");
        const uint32_t off = fpa & ~3u;
        if (off & 63) return fail("fragment program not 64-byte aligned");
        if (fp_off_ != off) { // read once per primitive batch: the program cannot change within one
            fp_mem_.clear(), fp_off_ = off;
            for (uint64_t o = off; o + 4 <= vram.size() && fp_mem_.size() < 4096u * 4; o += 4) fp_mem_.push_back(rd32(vram, o, cfg.gpu_be));
        }
        const std::vector<uint32_t>& mem = fp_mem_;
        fpsim::Machine m;
        m.cfg.nv40 = cfg.curie, m.cfg.big_endian = cfg.gpu_be, m.cfg.round_down = cfg.round_down;
        // RSX and G70 (g70-validation.md, ps3 Mesa 7ae5fa905b4: ddy fragcoord 40404040); NV3x UNVERIFIED
        m.cfg.ddy_inverted = cfg.curie && (st_[n::kCoordConventions / 4] & 0x1000);
        const fpsim::TexFn tex = [&](uint32_t unit, uint8_t op, const float (*co)[4], const float (*a1)[4], const float (*a2)[4],
                                     float (*res)[4]) { sample(unit, op, co, a1, a2, res); };
        if (!m.run(mem, st_[n::kFpControl / 4], q, tex)) return fail("fragment program: " + m.err);
        if (fp32_target() && !(st_[n::kFpControl / 4] & 0x40)) return fail("FP32 target with FP16 exports (g70-validation.md: truncated)");
        if (!err.empty()) return false;
        const bool kil_flag = st_[n::kFpControl / 4] & 0x80;
        for (int l = 0; l < 4; ++l) {
            if (!cover[l]) continue;
            if (m.killed[l] && !kil_flag) return fail("KIL without the FP_CONTROL KIL bit");
            if (m.killed[l]) continue;
            uint32_t cov = cover[l];
            // alpha to coverage: sample s where colour 0's alpha >= (s + 0.5) / n (UNVERIFIED: the software reference's
            // thresholds, no dither; the hardware's pattern is unknown)
            if (ms_alpha(0x10))
                for (uint32_t sm = 0; sm < samples(); ++sm)
                    if (!(m.color[0][l][3] >= (float(sm) + 0.5f) / float(samples()))) cov &= ~(1u << sm);
            for (uint32_t sm = 0; sm < samples(); ++sm) {
                if (!(cov >> sm & 1)) continue;
                float depth = zs[l][sm] + offset_;
                if ((st_[n::kFpControl / 4] & 0xe) == 0xe) depth = m.depth[l];
                if (zclamp()) { // for the test and the buffer, as the reference (GL 4.6 section 17.3.6)
                    const float zn = fl(st_[n::kDepthRangeNear / 4]), zf = fl(st_[n::kDepthRangeFar / 4]);
                    depth = std::fmin(std::fmax(depth, std::fmin(zn, zf)), std::fmax(zn, zf));
                }
                if (!fragment(qx + (l & 1), qy + (l >> 1), sm, depth, front, m, l)) return false;
            }
        }
        return true;
    }

    static bool cmp(uint32_t func, float a, float b) {
        switch (func) {
        case 0x200: return false;
        case 0x201: return a < b;
        case 0x202: return a == b;
        case 0x203: return a <= b;
        case 0x204: return a > b;
        case 0x205: return a != b;
        case 0x206: return a >= b;
        case 0x207: return true;
        default: return false;
        }
    }
    static uint32_t stencil_op(uint32_t op, uint32_t s, uint32_t ref) {
        switch (op) {
        case 0x0000: return 0;
        case 0x1e00: return s;
        case 0x1e01: return ref;
        case 0x1e02: return s < 255 ? s + 1 : 255;
        case 0x1e03: return s ? s - 1 : 0;
        case 0x150a: return ~s & 255;
        case 0x8507: return (s + 1) & 255;
        case 0x8508: return (s - 1) & 255;
        default: return s;
        }
    }

    bool fragment(int x, int y, uint32_t sm, float depth, bool front, const fpsim::Machine& m, int l) {
        Target z;
        if (!zeta(z)) return false;
        uint32_t zs = z.on ? read_zs(z, uint32_t(x), uint32_t(y), sm) : 0;
        const bool z24 = z.bpp == 4;
        const float dmax = z24 ? 16777215.0f : 65535.0f;
        const uint32_t dbits = uint32_t(std::lround(std::fmin(std::fmax(depth, 0.0f), 1.0f) * dmax));
        // alpha test on colour 0
        if (st_[n::kAlphaFuncEnable / 4]) {
            // FP32 targets have none (G70: stall), FP16 ones compare with a half reference (mesa 7517d0efe46)
            if (fp32_target()) return fail("alpha test on an FP32 target");
            const uint32_t rf = st_[n::kRtFormat / 4] & 0x1f, rv = st_[n::kAlphaFuncRef / 4];
            const float ref = rf == n::kRtA16B16G16R16F ? half_to_float(uint16_t(rv)) : float(rv & 255) / 255.0f;
            if (!cmp(st_[n::kAlphaFuncFunc / 4], fpsim::half_round(m.color[0][l][3]), ref)) return true;
        }
        const uint32_t face = front || !st_[n::kStencil / 4 + 8] ? 0 : 8;
        const bool stencil = z24 && st_[n::kStencil / 4 + face];
        const uint32_t* sf = &st_[n::kStencil / 4 + face];
        const uint32_t s = zs & 255, ref = sf[3] & 255, fmask = sf[4] & 255, wmask = sf[1] & 255;
        auto put_stencil = [&](uint32_t op) {
            if (!stencil) return;
            const uint32_t ns = stencil_op(op, s, ref);
            zs = (zs & ~wmask) | (ns & wmask);
        };
        // the stored depth in [zmin, zmax], before the stencil test and without its updates (EXT_depth_bounds_test;
        // UNVERIFIED: the compare in float of the normalized value)
        if (z.on && st_[n::kDepthBoundsTestEnable / 4]) {
            float zmin, zmax;
            std::memcpy(&zmin, &st_[n::kDepthBoundsZmin / 4], 4), std::memcpy(&zmax, &st_[n::kDepthBoundsZmax / 4], 4);
            const float zb = float(z24 ? zs >> 8 : zs) / dmax;
            if (!(zb >= zmin && zb <= zmax)) return true;
        }
        if (stencil && !cmp(sf[2], float(ref & fmask), float(s & fmask))) {
            put_stencil(sf[5]);
            write_zs(z, uint32_t(x), uint32_t(y), zs, sm);
            return true;
        }
        if (z.on && st_[n::kDepthTestEnable / 4]) {
            const uint32_t old = z24 ? zs >> 8 : zs;
            if (!cmp(st_[n::kDepthFunc / 4], float(dbits), float(old))) {
                put_stencil(sf[6]);
                if (stencil) write_zs(z, uint32_t(x), uint32_t(y), zs, sm);
                return true;
            }
            if (st_[n::kDepthWriteEnable / 4]) zs = z24 ? (dbits << 8) | (zs & 255) : dbits;
        }
        put_stencil(sf[7]);
        if (z.on) write_zs(z, uint32_t(x), uint32_t(y), zs, sm);
        if (st_[n::kQueryEnable / 4]) ++samples_; // per sample (UNVERIFIED with multisampling)
        for (uint32_t i = 0; i < 4; ++i) {
            Target t;
            if (!target(i, t)) return false;
            if (!t.on) continue;
            const uint32_t en = st_[n::kRtEnable / 4];
            const uint32_t src = en & n::kRtEnableMrt ? i : 0;
            float c[4];
            for (int k = 0; k < 4; ++k) c[k] = m.color[src][l][k];
            if (ms_alpha(0x100)) c[3] = 1.0f; // alpha to one, before blending
            uint32_t mask;
            const uint32_t cm = st_[n::kColorMask / 4];
            // NV30 has no MRT masks or blend enables (0x036c / 0x0370 are fog there): colour 0's apply (UNVERIFIED)
            if (i == 0 || !cfg.curie) mask = (cm >> 16 & 1) | (cm >> 7 & 2) | (cm << 2 & 4) | (cm >> 21 & 8);
            else {
                const uint32_t mm = st_[n::kMrtColorMask / 4] >> (4 * i);
                mask = (mm >> 1 & 1) | (mm >> 1 & 2) | (mm >> 1 & 4) | (mm << 3 & 8);
            }
            const bool blend = i == 0 || !cfg.curie ? st_[n::kBlendFuncEnable / 4] & 1 : st_[n::kMrtBlendEnable / 4] >> i & 1;
            if (st_[n::kLogicOpEnable / 4] & 1) {
                if (blend) return fail("blending and a logic op (which one wins: UNVERIFIED)");
                if (!logic_px(t, uint32_t(x), uint32_t(y), c, mask, sm)) return false;
                continue;
            }
            if (blend && !blend_px(t, uint32_t(x), uint32_t(y), c, sm)) return false;
            write_px(t, uint32_t(x), uint32_t(y), c, mask, sm);
        }
        return true;
    }

    // COLOR_LOGIC_OP: bitwise on the packed source and destination (GL 2.1 section 4.1.10), then the colour mask; on
    // float targets UNVERIFIED (the driver leaves it off there)
    bool logic_px(const Target& t, uint32_t x, uint32_t y, const float c[4], uint32_t mask, uint32_t sm) {
        if (float_rt(t.fmt)) return fail("logic op on a float target");
        const uint32_t op = st_[n::kLogicOpOp / 4];
        if (op < 0x1500 || op > 0x150f) return fail("COLOR_LOGIC_OP_OP " + std::to_string(op));
        const uint64_t a = texel_addr(t, x, y, sm);
        const uint32_t nb = t.fmt == n::kRtB8 ? 1 : t.fmt == n::kRtR5G6B5 || t.fmt == n::kRtG8B8 ? 2 : 4;
        if (a + nb > vram.size()) return fail("logic op outside video memory");
        uint8_t old[4];
        for (uint32_t k = 0; k < nb; ++k) old[k] = vram[a + k];
        write_px(t, x, y, c, 0xf, sm);
        for (uint32_t k = 0; k < nb; ++k) {
            const uint8_t sv = vram[a + k], dv = old[k];
            uint8_t r = 0;
            switch (op & 15) {
            case 0: r = 0; break;
            case 1: r = sv & dv; break;
            case 2: r = sv & ~dv; break;
            case 3: r = sv; break;
            case 4: r = ~sv & dv; break;
            case 5: r = dv; break;
            case 6: r = sv ^ dv; break;
            case 7: r = sv | dv; break;
            case 8: r = ~(sv | dv); break;
            case 9: r = ~(sv ^ dv); break;
            case 10: r = ~dv; break;
            case 11: r = sv | ~dv; break;
            case 12: r = ~sv; break;
            case 13: r = ~sv | dv; break;
            case 14: r = ~(sv & dv); break;
            default: r = 0xff; break;
            }
            vram[a + k] = r;
        }
        if (mask == 0xf) return true;
        float v[4];
        read_px(t, x, y, v, sm);
        for (uint32_t k = 0; k < nb; ++k) vram[a + k] = old[k];
        write_px(t, x, y, v, mask, sm);
        return true;
    }

    float factor(uint32_t f, const float* s, const float* d, const float* k, int comp) const {
        const float sa = s[3], da = d[3];
        switch (f) {
        case 0x0000: return 0;
        case 0x0001: return 1;
        case 0x0300: return s[comp];
        case 0x0301: return 1 - s[comp];
        case 0x0302: return sa;
        case 0x0303: return 1 - sa;
        case 0x0304: return da;
        case 0x0305: return 1 - da;
        case 0x0306: return d[comp];
        case 0x0307: return 1 - d[comp];
        case 0x0308: return comp == 3 ? 1 : std::fmin(sa, 1 - da);
        case 0x8001: return k[comp];
        case 0x8002: return 1 - k[comp];
        case 0x8003: return k[3];
        case 0x8004: return 1 - k[3];
        default: return 0;
        }
    }
    bool blend_px(const Target& t, uint32_t x, uint32_t y, float* c, uint32_t sm) {
        float d[4];
        read_px(t, x, y, d, sm);
        float s[4];
        for (int k = 0; k < 4; ++k) {
            s[k] = c[k];
            if (!float_rt(t.fmt)) s[k] = std::fmin(std::fmax(s[k], 0.0f), 1.0f);
        }
        const uint32_t bc = st_[n::kBlendColor / 4], bf = st_[n::kBlendColorFloat / 4];
        float kc[4] = {float(bc >> 16 & 255) / 255.0f, float(bc >> 8 & 255) / 255.0f, float(bc & 255) / 255.0f,
                       float(bc >> 24) / 255.0f};
        if (float_rt(t.fmt)) { // float targets: R, G halves in BLEND_COLOR, B, A in 0x037c (nv30_state_validate.c)
            if (t.fmt != n::kRtA16B16G16R16F) return fail("blending into an FP32 target");
            kc[0] = half_to_float(uint16_t(bc)), kc[1] = half_to_float(uint16_t(bc >> 16));
            kc[2] = half_to_float(uint16_t(bf)), kc[3] = half_to_float(uint16_t(bf >> 16));
        }
        const uint32_t sfac = st_[n::kBlendFuncSrc / 4], dfac = st_[n::kBlendFuncDst / 4], eq = st_[n::kBlendEquation / 4];
        for (int k = 0; k < 4; ++k) {
            const uint32_t fs = k == 3 ? sfac >> 16 : sfac & 0xffff, fd = k == 3 ? dfac >> 16 : dfac & 0xffff;
            const uint32_t e = cfg.curie && k == 3 ? eq >> 16 : eq & 0xffff;
            const float a = s[k] * factor(fs, s, d, kc, k), b = d[k] * factor(fd, s, d, kc, k);
            switch (e) {
            case 0x8006: c[k] = a + b; break;
            case 0x8007: c[k] = std::fmin(s[k], d[k]); break;
            case 0x8008: c[k] = std::fmax(s[k], d[k]); break;
            case 0x800a: c[k] = a - b; break;
            case 0x800b: c[k] = b - a; break;
            default: c[k] = a + b; break;
            }
        }
        return true;
    }

    // --- textures ---

    static uint32_t tex_bpp(uint32_t code) {
        switch (code) {
        case n::kTexL8: return 1;
        case n::kTexA1R5G5B5: case n::kTexA4R4G4B4: case n::kTexR5G6B5: case n::kTexA8L8: case n::kTexZ16: case n::kTexA16: return 2;
        case n::kTexA8R8G8B8: case n::kTexZ24: case n::kTexA16L16: return 4;
        case n::kTexRgba16F: return 8;
        case n::kTexR32F: case n::kTexRg16F: return 4;
        case n::kTexRgba32F: return 16;
        case n::kTexDxt1: return 8; // per 4x4 block
        case n::kTexDxt3: case n::kTexDxt5: return 16;
        default: return 0;
        }
    }
    static bool dxt(uint32_t code) { return code == n::kTexDxt1 || code == n::kTexDxt3 || code == n::kTexDxt5; }
    // Texel components as the swizzle word numbers them (3 - field): component 0 is bits 0.. of the texel (blue of
    // A8R8G8B8), of float formats the first element in memory (nv30_format.c SWZ_SRC_*)
    // Fixed-point texels reach the program at FP16 precision (g70-validation.md: G70 and RSX, depth read through
    // A8R8G8B8 2 LSB off); float and depth formats as stored
    // gamma: TEX_WRAP GAMMA_DECREASE_FILTER, red / green / blue (1 / 2 / 4) decoded from sRGB per texel before
    // filtering (UNVERIFIED: as GL recommends and the software pipe does)
    // sign: TEX_FILTER SIGNED bits 28-31 of components 0-3 (blue, green, red, alpha), two's complement as GL's snorm:
    // max(c / 127, -1), -128 and -127 both -1 (UNVERIFIED hypothesis)
    bool fetch_texel(uint32_t code, const std::vector<uint8_t>& mem, uint64_t a, float c[4], uint32_t gamma = 0, uint32_t sub = 0,
                     uint32_t sign = 0) const {
        if (!(dxt(code) ? fetch_dxt(code, mem, a, sub, c) : fetch_texel_raw(code, mem, a, c))) return false;
        if (sign && code != n::kTexL8 && code != n::kTexA8L8 && code != n::kTexA8R8G8B8 && code != n::kTexA16)
            return false;
        if (code == n::kTexA16 && cfg.x16_unsigned) sign = 0;
        for (uint32_t k = 0; k < 4; ++k)
            if (sign >> k & 1) {
                const float mx = code == n::kTexA16 ? 65535.0f : 255.0f, half = code == n::kTexA16 ? 32768.0f : 128.0f;
                float v = std::round(c[k] * mx);
                if (v >= half) v -= 2 * half;
                c[k] = std::fmax(v / (half - 1), -1.0f);
            }
        for (uint32_t k = 0; k < 3; ++k) // channels in ARGB order: c[2] red, c[1] green, c[0] blue
            if (gamma >> k & 1) {
                float& v = c[2 - k];
                v = v <= 0.04045f ? v / 12.92f : float(std::pow((double(v) + 0.055) / 1.055, 2.4));
            }
        if (code != n::kTexRgba16F && code != n::kTexRgba32F && code != n::kTexR32F && code != n::kTexRg16F && code != n::kTexZ24 &&
            code != n::kTexZ16)
            for (int k = 0; k < 4; ++k) c[k] = fpsim::half_conv(c[k], cfg.round_down);
        return true;
    }
    // Texel sub (y * 4 + x) of the DXT block at a (S3TC: colours as 5:6:5 with thirds and halves between them, DXT3
    // alpha of 4 bits, DXT5 alpha of 8 interpolated in sevenths or fifths); its bytes in memory order, as rpcs3 copies
    // them on the RSX (UNVERIFIED: interpolation precision of the hardware)
    bool fetch_dxt(uint32_t code, const std::vector<uint8_t>& mem, uint64_t a, uint32_t sub, float c[4]) const {
        if (a + tex_bpp(code) > mem.size()) return false;
        const uint8_t* b = mem.data() + a;
        const uint8_t* cb = code == n::kTexDxt1 ? b : b + 8;
        const uint32_t c0 = cb[0] | cb[1] << 8, c1 = cb[2] | cb[3] << 8;
        const uint32_t sel = (uint32_t(cb[4]) | uint32_t(cb[5]) << 8 | uint32_t(cb[6]) << 16 | uint32_t(cb[7]) << 24) >> (2 * sub) & 3;
        float e[2][3]; // blue, green, red: components 0, 1, 2 as in A8R8G8B8
        for (int k = 0; k < 2; ++k) {
            const uint32_t v = k ? c1 : c0;
            e[k][0] = float(v & 31) / 31.0f, e[k][1] = float(v >> 5 & 63) / 63.0f, e[k][2] = float(v >> 11) / 31.0f;
        }
        c[3] = 1;
        if (sel < 2) {
            for (int k = 0; k < 3; ++k) c[k] = e[sel][k];
        } else if (code != n::kTexDxt1 || c0 > c1) {
            for (int k = 0; k < 3; ++k) c[k] = sel == 2 ? (2 * e[0][k] + e[1][k]) / 3 : (e[0][k] + 2 * e[1][k]) / 3;
        } else if (sel == 2) {
            for (int k = 0; k < 3; ++k) c[k] = (e[0][k] + e[1][k]) / 2;
        } else {
            c[0] = c[1] = c[2] = c[3] = 0;
        }
        if (code == n::kTexDxt3) c[3] = float(b[sub / 2] >> (4 * (sub & 1)) & 15) / 15.0f;
        if (code == n::kTexDxt5) {
            uint64_t bits = 0;
            for (int k = 0; k < 6; ++k) bits |= uint64_t(b[2 + k]) << (8 * k);
            const uint32_t a0 = b[0], a1 = b[1], as = uint32_t(bits >> (3 * sub)) & 7;
            if (as < 2) c[3] = float(as ? a1 : a0) / 255.0f;
            else if (a0 > a1) c[3] = float((8 - as) * a0 + (as - 1) * a1) / 7.0f / 255.0f;
            else c[3] = as == 6 ? 0.0f : as == 7 ? 1.0f : float((6 - as) * a0 + (as - 1) * a1) / 5.0f / 255.0f;
        }
        return true;
    }
    static constexpr int kArgb[4] = {2, 1, 0, 3};
    bool fetch_texel_raw(uint32_t code, const std::vector<uint8_t>& mem, uint64_t a, float c[4]) const {
        const bool be = cfg.gpu_be;
        auto u8 = [&](uint64_t o) { return o < mem.size() ? mem[o] : uint8_t(0); };
        auto u16 = [&](uint64_t o) { return be ? uint16_t(u8(o) << 8 | u8(o + 1)) : uint16_t(u8(o) | u8(o + 1) << 8); };
        switch (code) {
        case n::kTexL8: c[0] = c[1] = c[2] = c[3] = float(u8(a)) / 255.0f; return true;
        case n::kTexA8L8: {
            const uint32_t p = u16(a);
            c[0] = c[1] = c[2] = float(p & 255) / 255.0f, c[3] = float(p >> 8) / 255.0f;
            return true;
        }
        case n::kTexR5G6B5: {
            const uint32_t p = u16(a);
            c[3] = 1, c[2] = float(p >> 11) / 31.0f, c[1] = float(p >> 5 & 63) / 63.0f, c[0] = float(p & 31) / 31.0f;
            return true;
        }
        case n::kTexA1R5G5B5: {
            const uint32_t p = u16(a);
            c[3] = float(p >> 15), c[2] = float(p >> 10 & 31) / 31.0f, c[1] = float(p >> 5 & 31) / 31.0f, c[0] = float(p & 31) / 31.0f;
            return true;
        }
        case n::kTexA4R4G4B4: {
            const uint32_t p = u16(a);
            for (int k = 0; k < 4; ++k) c[k] = float(p >> (4 * k) & 15) / 15.0f;
            return true;
        }
        case n::kTexA8R8G8B8: {
            const uint32_t p = rd32(mem, a, be);
            for (int k = 0; k < 4; ++k) c[k] = float(p >> (8 * k) & 255) / 255.0f;
            return true;
        }
        // r, g, b, a in memory are components 2, 1, 0, 3 as in A8R8G8B8 (nv30_format.c:257,259 take r from 2)
        case n::kTexRgba16F:
            for (int k = 0; k < 4; ++k) c[kArgb[k]] = half_to_float(u16(a + 2 * k));
            return true;
        case n::kTexRg16F: // the first half in component 1, the second in 2 (ps3 Mesa 4cd93387a13; G70 UNVERIFIED)
            c[1] = half_to_float(u16(a)), c[2] = half_to_float(u16(a + 2)), c[0] = 0, c[3] = 1;
            return true;
        case n::kTexR32F: {
            const uint32_t b = rd32(mem, a, be);
            std::memcpy(&c[2], &b, 4), c[0] = c[1] = 0, c[3] = 1;
            return true;
        }
        case n::kTexRgba32F:
            for (int k = 0; k < 4; ++k) {
                const uint32_t b = rd32(mem, a + 4 * k, be);
                std::memcpy(&c[kArgb[k]], &b, 4);
            }
            return true;
        case n::kTexZ24: {
            const uint32_t p = rd32(mem, a, be);
            c[0] = c[1] = c[2] = c[3] = float(p >> 8) / 16777215.0f;
            return true;
        }
        case n::kTexZ16: c[0] = c[1] = c[2] = c[3] = float(u16(a)) / 65535.0f; return true;
        case n::kTexA16: // X16: the value in g and a (ps3 Mesa 39a822a2a93); b as nv30_fragtex.c places its border, r UNVERIFIED
            c[0] = c[1] = c[3] = float(u16(a)) / 65535.0f, c[2] = 0;
            return true;
        default: return false;
        }
    }
    static float wrap(uint32_t mode, float s, uint32_t size, int* i0, int* i1, float* frac, bool linear) {
        // returns texel indices for nearest (i0) or the linear pair, -1 for the border; modes per rnndb TEX_WRAP: 1 repeat,
        // 2 mirrored repeat, 3 clamp to edge, 4 clamp to border, 5 clamp (s to [0, 1], border beyond), 6 mirror clamp to edge
        const float sz = float(size);
        if (mode == 5) s = std::fmin(std::fmax(s, 0.0f), 1.0f);
        if (mode == 6) s = std::fabs(s);
        float u = s * sz;
        if (linear) u -= 0.5f;
        float fl = std::floor(u);
        *frac = u - fl;
        int a = int(fl), b = a + 1;
        if (!linear) a = int(std::floor(s * sz)), b = a;
        auto fix = [&](int v) {
            const int n2 = int(size);
            switch (mode) {
            case 1: return ((v % n2) + n2) % n2;
            case 2: {
                int p = ((v % (2 * n2)) + 2 * n2) % (2 * n2);
                return p < n2 ? p : 2 * n2 - 1 - p;
            }
            case 4: return v < 0 || v >= n2 ? -1 : v;
            case 5: return linear && (v < 0 || v >= n2) ? -1 : v < 0 ? 0 : v >= n2 ? n2 - 1 : v;
            default: return v < 0 ? 0 : v >= n2 ? n2 - 1 : v;
            }
        };
        *i0 = fix(a), *i1 = fix(b);
        return u;
    }

    void sample(uint32_t unit, uint8_t op, const float (*co)[4], const float (*a1)[4], const float (*a2)[4], float (*res)[4]) {
        const uint32_t* tw = &st_[(n::kTexOffset + 0x20 * unit) / 4];
        const uint32_t off = tw[0], fmt = tw[1], wr = tw[2], en = tw[3], swz = tw[4], filt = tw[5], npot = tw[6];
        const uint32_t size1 = cfg.curie ? st_[n::kTexSize1 / 4 + unit] : 0;
        if (!(en & (cfg.curie ? n::kTexEnable40 : n::kTexEnable30))) {
            for (int l = 0; l < 4; ++l) res[l][0] = res[l][1] = res[l][2] = 0, res[l][3] = 1; // UNVERIFIED
            return;
        }
        // NV3x: own codes with rectangle (linear) variants, log2 sizes, a mipmap bit, the rectangle pitch in TEX_SWIZZLE
        // and LOD clamps one bit lower (rnndb, nv30_texture.c, nv30_fragtex.c)
        uint32_t code = fmt >> 8 & 0x1f, levels = fmt >> 16 & 15, pitch = size1 & 0xffff;
        bool linear_layout = fmt & n::kTexLinear, rect = fmt & n::kTexRect;
        uint32_t min_q = en >> 19 & 0xfff, max_q = en >> 7 & 0xfff;
        const uint32_t w0 = npot >> 16, h0 = npot & 0xffff;
        uint32_t d0 = size1 >> 20;
        if (!cfg.curie) {
            static const uint8_t kCodes[][3] = {{0x06, n::kTexA8R8G8B8, 0}, {0x12, n::kTexA8R8G8B8, 1}, {0x05, n::kTexR5G6B5, 0},
                                                {0x11, n::kTexR5G6B5, 1},   {0x04, n::kTexA4R4G4B4, 0}, {0x1d, n::kTexA4R4G4B4, 1},
                                                {0x02, n::kTexA1R5G5B5, 0}, {0x10, n::kTexA1R5G5B5, 1}, {0x00, n::kTexL8, 0},
                                                {0x13, n::kTexL8, 1},       {0x1a, n::kTexA8L8, 0},     {0x20, n::kTexA8L8, 1},
                                                {0x2a, n::kTexZ24, 0},      {0x2b, n::kTexZ24, 1},      {0x2c, n::kTexZ16, 0},
                                                {0x2d, n::kTexZ16, 1},      {0x0c, n::kTexDxt1, 0},     {0x0e, n::kTexDxt3, 0},
                                                {0x0f, n::kTexDxt5, 0},     {0x32, n::kTexA16, 0},      {0x35, n::kTexA16, 1}};
            const uint32_t c30 = fmt >> 8 & 0xff;
            code = 0;
            for (const auto& k : kCodes)
                if (k[0] == c30) code = k[1], rect = linear_layout = k[2];
            if (!code) return void(fail("NV30 texture format " + hex(c30)));
            if (!(fmt & 0x10000)) return void(fail("NV30 texture format bit 16"));
            const uint32_t lw = fmt >> 20 & 15, lh = fmt >> 24 & 15, ld = fmt >> 28;
            if (!rect && ((1u << lw) != w0 || (1u << lh) != h0)) return void(fail("NV30 texture log2 size"));
            d0 = 1u << ld;
            levels = fmt & 0x80000 ? std::max({lw, lh, ld}) + 1 : 1;
            pitch = swz >> 16;
            min_q = en >> 18 & 0xfff, max_q = en >> 6 & 0xfff;
        }
        const uint32_t bpp = tex_bpp(code);
        if (!bpp) return void(fail("texture format " + hex(code)));
        // rsx-3d-features.md:22: nouveau's Y16_X16 / A8L8 aliases of Z16 raise STATE_INVALID, Z16 as X16 works
        if (cfg.depth_alias_faults && (code == n::kTexA8L8 || code == n::kTexA16L16) && (fmt & 3) == 1 &&
            std::find(zeta_offs_.begin(), zeta_offs_.end(), off) != zeta_offs_.end())
            return void(fail("RSX: A8L8 / A16L16 texture on a depth buffer (STATE_INVALID)"));
        // ps3 Mesa 39a822a2a93: other inputs than each channel's own (0xe4) raise STATE_INVALID, ZERO / ONE outputs are fine
        if (cfg.identity_remap && (code == n::kTexA16 || code == n::kTexA16L16 || code == n::kTexRgba16F || code == n::kTexRgba32F ||
                                   code == n::kTexR32F || code == n::kTexRg16F) &&
            (swz & 0xff) != 0xe4)
            return void(fail("RSX: 16-bit / float texture remap inputs " + hex(swz & 0xff) + " (STATE_INVALID)"));
        if ((fmt & 3) == 0 || (fmt & 3) == 3) return void(fail("texture DMA select"));
        const std::vector<uint8_t>& mem = (fmt & 3) == 2 ? gart : vram;
        const uint32_t dims = fmt >> 4 & 15;
        const bool cube = fmt & n::kTexCubic;
        if (linear_layout && !pitch) return void(fail("linear texture without a pitch"));
        if (dxt(code) && (fmt >> 4 & 15) == 3) return void(fail("DXT 3D texture (VTC layout, not modelled)"));
        if (!linear_layout && ((w0 & (w0 - 1)) || (h0 & (h0 - 1)))) return void(fail("swizzled texture of non power of two size"));
        // level offsets as nv30_miptree.c lays them out
        auto level_size = [&](uint32_t lv, uint32_t& w, uint32_t& h, uint32_t& dd) {
            w = std::max(1u, w0 >> lv), h = std::max(1u, h0 >> lv), dd = std::max(1u, (dims == 3 ? d0 : 1) >> lv);
        };
        uint64_t layer_size = 0;
        std::vector<uint64_t> lvoff(levels ? levels : 1);
        for (uint32_t lv = 0; lv < lvoff.size(); ++lv) {
            uint32_t w, h, dd;
            level_size(lv, w, h, dd);
            lvoff[lv] = layer_size;
            // DXT: rows of blocks, packed or of the pitch (nv30_miptree.c)
            if (dxt(code)) layer_size += uint64_t(linear_layout ? pitch : (w + 3) / 4 * bpp) * ((h + 3) / 4) * dd;
            else layer_size += uint64_t(linear_layout ? pitch : w * bpp) * h * dd;
        }
        if (cube && !linear_layout) layer_size = (layer_size + 127) & ~127ull;
        const uint32_t minf = filt >> 16 & 15, magf = filt >> 24 & 15, sign = filt >> 28;
        const uint32_t wrap_s = wr & 0xff, wrap_t = wr >> 8 & 15, wrap_r = wr >> 16 & 15, rcomp = wr >> 28, gamma = wr >> 20 & 15;
        for (const uint32_t m : {wrap_s, wrap_t, wrap_r})
            if (m < 1 || m > (cfg.curie ? 6u : 5u)) return void(fail("wrap mode"));
        // NV3x: the field as on NV4x (UNVERIFIED: nv30_format.c sets it for both, rnndb only lists NV40-NV44)
        if (gamma & 8) return void(fail("TEX_WRAP gamma of alpha"));
        if (gamma && (code == n::kTexRgba16F || code == n::kTexRgba32F || code == n::kTexR32F || code == n::kTexRg16F ||
                      code == n::kTexZ24 || code == n::kTexZ16))
            return void(fail("TEX_WRAP gamma of a float or depth format"));
        // 32-bit floats do not filter (nv30_texture.c "can't filter 32-bit float formats")
        if ((code == n::kTexRgba32F || code == n::kTexR32F) && (magf == 2 || minf == 2 || minf >= 4))
            return void(fail("filtered 32-bit float texture"));
        const bool depth_fmt = code == n::kTexZ24 || code == n::kTexZ16;
        static const uint32_t kFn[8] = {0x200, 0x204, 0x202, 0x206, 0x201, 0x205, 0x203, 0x207}; // RCOMP to GL functions
        for (int l = 0; l < 4; ++l) {
            float s = co[l][0], t = co[l][1], r = co[l][2], q = co[l][3];
            if (op == fpsim::isa::kTxp) s /= q, t /= q, r /= q;
            uint32_t layer = 0;
            float ref = r;
            if (cube) {
                const float ax = std::fabs(s), ay = std::fabs(t), az = std::fabs(r);
                float ma, sc, tc;
                if (ax >= ay && ax >= az) layer = s >= 0 ? 0 : 1, ma = ax, sc = s >= 0 ? -r : r, tc = -t;
                else if (ay >= az) layer = t >= 0 ? 2 : 3, ma = ay, sc = s, tc = t >= 0 ? r : -r;
                else layer = r >= 0 ? 4 : 5, ma = az, sc = r >= 0 ? s : -s, tc = -t;
                s = (sc / ma + 1) * 0.5f, t = (tc / ma + 1) * 0.5f;
            }
            if (rect) s /= float(w0), t /= float(h0);
            // level of detail from the quad's derivatives
            float lod = 0;
            if (op == fpsim::isa::kTxlNv40) lod = a1[l][0];
            else {
                auto coord = [&](int ln, int k) {
                    float v = co[ln][k];
                    if (op == fpsim::isa::kTxp) v /= co[ln][3];
                    return v;
                };
                float dsx = (coord(l | 1, 0) - coord(l & 2, 0)) * float(rect ? 1 : w0), dtx = (coord(l | 1, 1) - coord(l & 2, 1)) * float(rect ? 1 : h0);
                float dsy = (coord((l & 1) | 2, 0) - coord(l & 1, 0)) * float(rect ? 1 : w0), dty = (coord((l & 1) | 2, 1) - coord(l & 1, 1)) * float(rect ? 1 : h0);
                if (op == fpsim::isa::kTxd)
                    dsx = a1[l][0] * float(w0), dtx = a1[l][1] * float(h0), dsy = a2[l][0] * float(w0), dty = a2[l][1] * float(h0);
                const float rho = std::max(std::sqrt(dsx * dsx + dtx * dtx), std::sqrt(dsy * dsy + dty * dty));
                lod = rho > 0 ? std::log2(rho) : -1000.0f;
                if (op == fpsim::isa::kTxb) lod += a1[l][0];
            }
            const int bias = int(int16_t(uint16_t((filt & 0x1fff) << 3))) >> 3;
            lod += float(bias) / 256.0f;
            const float min_lod = float(min_q) / 256.0f, max_lod = float(max_q) / 256.0f;
            // magnification on the unclamped level of detail: Mesa clamps min and max to the base level for samplers
            // without mipmaps (nv30_fragtex.c), which minify all the same (UNVERIFIED)
            const bool mag = lod <= 0;
            lod = std::fmin(std::fmax(lod, min_lod), max_lod);
            const uint32_t f = mag ? (magf == 2 ? 2u : 1u) : minf;
            const bool lin = f == 2 || f == 4 || f == 6;
            const bool mip = f >= 3 && levels > 1;
            const bool mip_lin = f == 5 || f == 6;
            float out[4] = {};
            auto at_level = [&](uint32_t lv, float* o) {
                uint32_t w, h, dd;
                level_size(lv, w, h, dd);
                int si0, si1, ti0 = 0, ti1 = 0, ri0 = 0, ri1 = 0;
                float fs, ft = 0, fr = 0;
                wrap(wrap_s, s, w, &si0, &si1, &fs, lin);
                if (dims >= 2) wrap(wrap_t, t, h, &ti0, &ti1, &ft, lin);
                if (dims == 3) wrap(wrap_r, r, dd, &ri0, &ri1, &fr, lin);
                auto texel = [&](int x, int y, int zz, float* c) {
                    if (depth_fmt && rcomp && (x < 0 || y < 0 || zz < 0)) return void(fail("border of a depth texture compared (UNVERIFIED)"));
                    if (gamma && (x < 0 || y < 0 || zz < 0)) return void(fail("border of an sRGB texture (UNVERIFIED)"));
                    if (sign && (x < 0 || y < 0 || zz < 0)) return void(fail("border of a signed texture (UNVERIFIED)"));
                    if ((code == n::kTexR32F || code == n::kTexRg16F) && (x < 0 || y < 0 || zz < 0))
                        return void(fail("border of an R32F / RG16F texture (UNVERIFIED)"));
                    if (x < 0 || y < 0 || zz < 0) {
                        // the word's bytes as texel components through the remap; NV4x float codes with bytes 0 and 2
                        // exchanged (RSX piglit texwrap bordercolor, piglit-hw-results.md); NV3x UNVERIFIED
                        const uint32_t bc = tw[7];
                        const bool fx = cfg.curie && (code == n::kTexRgba16F || code == n::kTexRgba32F);
                        for (int k = 0; k < 4; ++k) c[k] = float(bc >> (8 * (fx && !(k & 1) ? k ^ 2 : k)) & 255) / 255.0f;
                        return;
                    }
                    const uint64_t base = off + layer * layer_size + lvoff[lv];
                    if (dxt(code)) {
                        const uint64_t row = linear_layout ? pitch : (w + 3) / 4 * bpp;
                        if (!fetch_texel(code, mem, base + uint64_t(y / 4) * row + uint64_t(x / 4) * bpp, c, gamma, uint32_t(y & 3) * 4 + uint32_t(x & 3), sign))
                            fail("texel fetch");
                        return;
                    }
                    const uint64_t idx = linear_layout ? uint64_t(zz) * pitch * h + uint64_t(y) * pitch + uint64_t(x) * bpp
                                                       : uint64_t(n::swizzle_index(uint32_t(x), uint32_t(y), uint32_t(zz), w, h, dd)) * bpp;
                    if (!fetch_texel(code, mem, base + idx, c, gamma, 0, sign)) fail("texel fetch");
                    // depth compare of r with each texel before filtering (UNVERIFIED: as GL allows and the software pipe does)
                    if (depth_fmt && rcomp) c[0] = c[1] = c[2] = c[3] = cmp(kFn[rcomp & 7], ref, c[0]) ? 1.0f : 0.0f;
                };
                if (!lin) return texel(si0, ti0, ri0, o);
                float acc[4] = {};
                for (int corner = 0; corner < (dims == 3 ? 8 : dims == 2 ? 4 : 2); ++corner) {
                    const float wgt = (corner & 1 ? fs : 1 - fs) * (dims >= 2 ? (corner & 2 ? ft : 1 - ft) : 1) *
                                      (dims == 3 ? (corner & 4 ? fr : 1 - fr) : 1);
                    float c[4];
                    texel(corner & 1 ? si1 : si0, corner & 2 ? ti1 : ti0, corner & 4 ? ri1 : ri0, c);
                    for (int k = 0; k < 4; ++k) acc[k] += wgt * c[k];
                }
                std::memcpy(o, acc, sizeof(acc));
            };
            if (!mip || mag) at_level(0, out);
            else {
                const float lv = std::fmin(std::fmax(lod, 0.0f), float(levels - 1));
                if (!mip_lin) at_level(uint32_t(std::lround(lv)), out); // UNVERIFIED: nearest level rounding
                else {
                    const uint32_t l0 = uint32_t(lv), l1 = std::min(l0 + 1, levels - 1);
                    float c0[4], c1[4];
                    at_level(l0, c0), at_level(l1, c1);
                    for (int k = 0; k < 4; ++k) out[k] = c0[k] + (lv - float(l0)) * (c1[k] - c0[k]);
                }
            }
            for (int c = 0; c < 4; ++c) {
                const uint32_t sh = n::kSwzShift[c], src = swz >> (8 + sh) & 3, comp = 3 - (swz >> sh & 3);
                if (depth_fmt && !rcomp && src == n::kSwzTexel) return void(fail("depth texture sampled without comparison (RSX: 0)"));
                res[l][c] = src == n::kSwzZero ? 0.0f : src == n::kSwzOne ? 1.0f : out[comp];
            }
        }
    }
};

} // namespace nv40model
