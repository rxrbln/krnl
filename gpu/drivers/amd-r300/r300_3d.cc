// amd-r300: PipeLevel::kFixed: triangles of the shared T&L layer, clears, textures, blits and tiled colour buffers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r300_internal.h"
#include "drivers/amd-r300/r300_pipe.h"
#include "common/mem.h"

namespace fb::r300 {

namespace {

R300Pipe g_pipe;
constexpr uint32_t kCpuSurface = 0; // HDP surface of the CPU's views

Layout layout_of(const R300Dev* d, const pipe::Texture& t) { return Layout(t, rv350_mode(d)); }

} // namespace

// --- Targets ---

pipe::Texture texture_of(const pipe::Surface& s) {
    pipe::Texture t;
    t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height, t.depth = s.depth, t.levels = s.levels;
    t.driver_layout = true;
    return t;
}

bool target_of(const R300Dev* d, const pipe::Surface& s, Target& t) {
    const uint32_t cpp = pipe::fmt_info(s.fmt).bytes;
    t = {};
    t.off = static_cast<uint32_t>(s.mem.vram);
    if (s.driver_zs || s.tiling) {
        if (s.tiling && s.tiling != kTilingMacroMicro) return false;
        t.pitch = s.driver_zs ? zs_row(s.pitch) : s.pitch, t.macro = true, t.micro = s.driver_zs || cpp <= 4u; // Layout::micro
    } else if (s.pitch) {
        // linear Z24S8 rows, which others read as PipeFmt::kZ24UnormS8Uint
        if (s.fmt == PipeFmt::kZ24UnormS8Uint) return false;
        t.pitch = s.pitch;
    } else {
        const pipe::Texture tex = texture_of(s);
        const Layout l = layout_of(d, tex);
        t.off += l.offset(s.level) + s.layer * l.face_size(s.level), t.pitch = l.pitch(s.level);
        t.macro = l.macro(s.level), t.micro = l.tiled_micro(s.level);
    }
    const bool depth = depth_fmt(s.fmt);
    if (s.samples > 1) t.pitch = ms_pitch(t.pitch, s.samples);
    return !(t.off & 31u) && !(t.pitch % cpp) && !(t.pitch / cpp % (depth ? 4u : 2u)) && s.width <= max_dim(d) && s.height <= max_dim(d) &&
           uint64_t{t.off} + ms_bytes(t.pitch, s.height, s.samples) <= d->base.vram_bytes;
}

// Colour targets 0 to n - 1 and the depth target; without a colour buffer the depth buffer is in the place of target 0
// with no channels written
bool target_regs(const R300Dev* d, const pipe::Surface* color, uint32_t n, const pipe::Surface& zs, Regs& r) {
    Target t;
    // a subsample buffer of 2 or 4 samples for each target, 32-bit colour only (r5xx 10.8.1)
    const uint32_t ns = n ? color[0].samples : zs.samples;
    for (uint32_t i = 0; i < n; ++i)
        if (color[i].samples != ns || (ns > 1 && pipe::fmt_info(color[i].fmt).bytes != 4u)) return pipe_decline(d->base, "draw: samples of the colour targets", color[i].samples);
    if ((zs.valid() && zs.samples != ns) || (ns > 1 && ns != 2u && ns != 4u)) return pipe_decline(d->base, "draw: samples of the depth target", zs.samples);
    r[kGbAaConfig] = ns > 1 ? kAaEnable | (ns == 4u ? kAaSamples4 : 0u) : 0u;
    if (zs.valid()) {
        if (!target_of(d, zs, t)) return pipe_decline(d->base, "draw: depth buffer", zs.width);
        r[kDepthOffset] = d->mc_fb_base + t.off;
        r[kDepthPitch] = t.pitch / pipe::fmt_info(zs.fmt).bytes | (t.macro ? kZbMacro : 0u) | (t.micro ? kZbMicro : 0u);
        r[kZbFormat] = zs.fmt == PipeFmt::kZ24UnormS8Uint ? kZbZ24S8 : kZbZ16;
    }
    uint32_t format = zs.fmt == PipeFmt::kZ16Unorm ? kCb565 : kCb8888, cpp = pipe::fmt_info(zs.fmt).bytes;
    for (uint32_t i = 0; i < (n ? n : 1u); ++i) {
        if (i < n) {
            const pipe::Surface& c = color[i];
            format = target_fmt(c.fmt, d->is_r500) ? cb_format(c.fmt) : 0u, cpp = pipe::fmt_info(c.fmt).bytes;
            if (!format) return pipe_decline(d->base, "draw: colour format", static_cast<uint32_t>(c.fmt));
            if (!target_of(d, c, t)) return pipe_decline(d->base, "draw: colour buffer", c.width);
        }
        r[kColorOffset + i] = d->mc_fb_base + t.off;
        r[kColorPitch + i] = t.pitch / cpp | (t.macro ? kColorTile : 0u) | (t.micro ? kColorMicroTile : 0u) | format << 21;
    }
    for (uint32_t i = 0; i < kTargets; ++i) r[kUsOutFmt0 + i] = i < n ? us_out_fmt(color[i].fmt) : i ? kUsOutUnused : kUsOutBgra8;
    return true;
}
bool target_regs(const R300Dev* d, const pipe::Surface& color, const pipe::Surface& zs, Regs& r) {
    return target_regs(d, &color, color.valid() ? 1u : 0u, zs, r);
}

void scissor_regs(const R300Dev* d, const pipe::Rect& c, Regs& r) {
    const uint32_t o = d->is_r500 ? 0u : kScOffsetR300;
    r[kScissor0] = (c.x + o) | (c.y + o) << 13;
    r[kScissor1] = (c.x + c.w - 1u + o) | (c.y + c.h - 1u + o) << 13;
}

namespace {

// --- Vertices, rasterizer and fragment program ---

// The vertex: position and 1/w, colour, the secondary colour with the fog factor if `spec`, then s, t, r, q per unit
uint32_t vertex_regs(const R300Dev* d, uint32_t ntex, bool spec, Regs& r) {
    uint32_t elems[2 + 1 + kUnits], locs[2 + 1 + kUnits], n = 0;
    elems[n] = kPscFloat4, locs[n++] = kGaPos;
    elems[n] = kPscD3dColor, locs[n++] = kGaColor0;
    if (spec) elems[n] = kPscD3dColor, locs[n++] = kGaColor0 + 1u;
    for (uint32_t k = 0; k < ntex; ++k) elems[n] = kPscFloat4, locs[n++] = kGaTex0 + k;
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t w = psc(elems[i], locs[i], i + 1u == n);
        r[kPsc0 + i / 2u] |= w << (i & 1u ? 16 : 0);
        r[kPscExt0 + i / 2u] |= kPscExtXyzw << (i & 1u ? 16 : 0);
    }
    r[kVtxStateCntl] = 0x5555u; // user colour 0 for all colours, UNVERIFIED: Mesa r300_state_derived.c:328-331
    r[kVsmVtxAssm] = 1u | 4u | ((1u << ntex) - 1u) << 10;
    r[kOutVtxFmt0] = kOutPos | kOutColor0 | (spec ? kOutColor0 << 1 : 0u);
    for (uint32_t k = 0; k < ntex; ++k) r[kOutVtxFmt1] |= 4u << 3 * k;
    const uint32_t dwords = 4u + 1u + (spec ? 1u : 0u) + 4u * ntex;
    r[kVtxSize] = dwords;
    // rasterizer: colours to t0 and t1, the coordinates of unit u to t2 + u
    const uint32_t ncol = spec ? 2u : 1u, count = ntex > ncol ? ntex : ncol;
    for (uint32_t i = 0; i < count; ++i) {
        uint32_t ip = 0;
        if (d->is_r500) {
            if (i < ntex) ip |= 4u * i | (4u * i + 1u) << 6 | (4u * i + 2u) << 12 | (4u * i + 3u) << 18;
            if (i < ncol) ip |= i << 24;
        } else {
            if (i < ntex) ip |= 4u * i | 0u << 13 | 1u << 16 | 2u << 19 | 3u << 22;
            if (i < ncol) ip |= i << 6;
        }
        r[kRsIp0 + i] = ip;
    }
    r[kRsCount] = rs_count(4u * ntex, ncol);
    r[kRsInstCount] = count - 1u;
    return dwords;
}

// RS_INST of the rasterizer slots: texture slot k to register `tex_reg[k]`, colour i to register i
void rs_inst(const R300Dev* d, uint32_t ntex, const uint32_t* tex_reg, bool spec, Regs& r) {
    const uint32_t ncol = spec ? 2u : 1u, count = ntex > ncol ? ntex : ncol;
    for (uint32_t i = 0; i < count; ++i) {
        uint32_t inst = 0;
        if (d->is_r500) {
            if (i < ntex) inst |= i | 1u << 4 | tex_reg[i] << 5;
            if (i < ncol) inst |= i << 12 | 1u << 16 | i << 18;
        } else {
            if (i < ntex) inst |= i | 1u << 3 | tex_reg[i] << 6;
            if (i < ncol) inst |= i << 11 | 1u << 14 | i << 17;
        }
        r[kRsInst0 + i] = inst;
    }
}

} // namespace

// Program registers and the packets of its code and constants
bool program_regs(R300Dev* d, const us::Program& p, Regs& r) {
    R300Pipe& g = *d->pipe;
    gpu::Vec<uint32_t>& u = g.upload;
    u.clear();
    bool ok = true;
    auto put = [&](uint32_t v) { ok &= u.push(v); };
    const uint32_t nconst = static_cast<uint32_t>(p.consts.size() / 4u);
    r[kUsPixsize] = p.temps ? p.temps - 1u : 0u;
    if (d->is_r500) {
        if (!us::encode_r500(p, g.words)) return pipe_decline(d->base, "draw: fragment program", static_cast<uint32_t>(p.alu.size()));
        const uint32_t n = static_cast<uint32_t>(g.words.size() / 6u);
        r[kUsConfig] = 0, r[kR500CodeAddr] = (n - 1u) << 16, r[kR500CodeRange] = (n - 1u) << 16, r[kR500CodeOffset] = 0, r[kR500FcCtrl] = 0;
        put(pm4_type0(kRegGaUsVectorIndex, 1u)), put(0u);
        put(pm4_type0(kRegGaUsVectorData, n * 6u) | 1u << 15);
        for (size_t i = 0; i < g.words.size(); ++i) put(g.words[i]);
        if (nconst) {
            put(pm4_type0(kRegGaUsVectorIndex, 1u)), put(kUsVectorConst);
            put(pm4_type0(kRegGaUsVectorData, nconst * 4u) | 1u << 15);
            for (size_t i = 0; i < p.consts.size(); ++i) put(fm::bits(p.consts[i]));
        }
        return ok || pipe_decline(d->base, "draw: out of memory");
    }
    us::R300Code& c = g.r300_code;
    if (!us::encode_r300(p, c)) return pipe_decline(d->base, "draw: fragment program", static_cast<uint32_t>(p.alu.size()));
    r[kUsConfig] = c.config, r[kUsCodeOffset] = c.offset;
    for (uint32_t i = 0; i < 4; ++i) r[kUsCodeAddr0 + i] = c.addr[i];
    auto burst = [&](uintptr_t reg, const uint32_t* v, uint32_t n) {
        if (!n) return;
        put(pm4_type0(static_cast<uint32_t>(reg), n));
        for (uint32_t i = 0; i < n; ++i) put(v[i]);
    };
    burst(kRegR300UsTexInst0, c.tex, c.ntex);
    burst(kRegR300UsRgbAddr0, c.rgb_addr, c.nalu), burst(kRegR300UsAlphaAddr0, c.alpha_addr, c.nalu);
    burst(kRegR300UsRgbInst0, c.rgb_inst, c.nalu), burst(kRegR300UsAlphaInst0, c.alpha_inst, c.nalu);
    if (nconst) {
        put(pm4_type0(kRegR300UsConst0, nconst * 4u));
        for (size_t i = 0; i < p.consts.size(); ++i) put(us::float24(p.consts[i]));
    }
    return ok || pipe_decline(d->base, "draw: out of memory");
}

// --- Fragments ---

namespace {
uint32_t stencil_op(abi::PipeStencilOp o) { return static_cast<uint32_t>(o) & 7u; }
uint32_t stencil_refmask(const pipe::Stencil& x) { return x.ref | uint32_t{x.mask} << 8 | uint32_t{x.writemask} << 16; }
} // namespace

void face_stencil(const pipe::State& st, Regs& r, bool back) {
    const pipe::Stencil& s = back ? st.ds.back : st.ds.front;
    r[kZbCntl] &= ~(kZbStencilFrontBack | kZbRefmaskFrontBack);
    r[kZsCntl] = (r[kZsCntl] & 7u) | compare_zs(s.func) << 3 | stencil_op(s.fail) << 6 | stencil_op(s.zpass) << 9 | stencil_op(s.zfail) << 12;
    r[kStencilRef] = stencil_refmask(s);
}

void fragment_regs(const R300Dev* d, const pipe::State& st, bool color, Regs& r, bool faces, bool back) {
    const pipe::Blend& b = st.blend[0];
    const PipeFmt cf = color ? st.color[0].fmt : PipeFmt::kNone;
    const bool fl = float_target(cf);
    const bool dst_alpha = cf == PipeFmt::kB8G8R8A8Unorm || cf == PipeFmt::kB5G5R5A1Unorm || cf == PipeFmt::kB4G4R4A4Unorm || fl;
    if (color && b.logic) {
        r[kRopCntl] = kRopEnable | logic_rop(b.logic_op) << 8;
    } else if (color && b.enable) {
        const bool sep = b.src_a != b.src_rgb || b.dst_a != b.dst_rgb || b.eq_a != b.eq_rgb;
        r[kBlendCntl] = kBlendEnable | kBlendReadEnable | (sep ? kBlendSepAlpha : 0u) | blend_word(b.src_rgb, b.dst_rgb, b.eq_rgb, dst_alpha, fl);
        r[kAblendCntl] = blend_word(b.src_a, b.dst_a, b.eq_a, dst_alpha, fl);
    }
    const uint32_t m = color ? b.color_mask : 0u;
    r[kChannelMask] = channel_mask(m, cf);
    const float* k = st.blend_color;
    r[kConstColor] = pack_constant(k);
    auto fix10 = [](float v) { return static_cast<uint32_t>(fm::iround(fm::clamp(v, 0.0f, 1.0f) * 1023.0f)); };
    r[kConstAr] = fix10(k[0]) | fix10(k[3]) << 16, r[kConstGb] = fix10(k[2]) | fix10(k[1]) << 16;
    if (fl) { // "0.10 fixed or FP16" (r5xx RB3D_CONSTANT_COLOR_AR, _GB), unclamped for a float target
        auto h = [](float v) { return uint32_t{::gpu::sw::f2h(v)}; };
        r[kConstAr] = h(k[0]) | h(k[3]) << 16, r[kConstGb] = h(k[2]) | h(k[1]) << 16;
    }
    // depth and stencil
    const bool z24 = st.zs.fmt == PipeFmt::kZ24UnormS8Uint;
    r[kZsCntl] = 7u | 7u << 3;
    if (st.zs.valid() && st.ds.depth_test)
        r[kZbCntl] = kZbZ | (st.ds.depth_write ? kZbZWrite : 0u), r[kZsCntl] = compare_zs(st.ds.depth_func) | 7u << 3;
    if (z24 && st.ds.stencil) {
        const pipe::Stencil &s = st.ds.front, &bk = st.ds.back;
        r[kZbCntl] |= kZbStencil;
        face_stencil(st, r, !faces && back);
        // back faces: STENCILFUNC_BF to STENCILZFAIL_BF (r3xx ZB_ZSTENCILCNTL, whose table lists names and bits apart:
        // 17:15 to 26:24, Mesa r300_reg.h:2568-2575); their own reference and masks on the R500 only
        const bool differ = s.func != bk.func || s.fail != bk.fail || s.zfail != bk.zfail || s.zpass != bk.zpass || stencil_refmask(s) != stencil_refmask(bk);
        if (faces && differ) {
            // FACE: a negative cross product in window space is front with the pipe's counter-clockwise (r5xx SU_CULL_MODE)
            r[kCullMode] |= st.rs.flags & abi::kPipeRsFrontCcw ? kCullFace : 0u;
            r[kZbCntl] |= kZbStencilFrontBack;
            r[kZsCntl] |= compare_zs(bk.func) << 15 | stencil_op(bk.fail) << 18 | stencil_op(bk.zpass) << 21 | stencil_op(bk.zfail) << 24;
            if (d->is_r500 && stencil_refmask(s) != stencil_refmask(bk)) r[kZbCntl] |= kZbRefmaskFrontBack, r[kStencilRefBf] = stencil_refmask(bk);
        }
    }
    if (st.ff && st.ff->alpha_func != abi::PipeCompare::kAlways)
        r[kFgAlphaFunc] = unorm8(st.ff->alpha_ref) | static_cast<uint32_t>(st.ff->alpha_func) << 8 | kAlphaTestEn | kAlphaTest8Bit;
    // multisampling: without kPipeRsMultisample every sample at the centre and no mask (GL 4.6 14.3.1, 14.9.3)
    const uint32_t n = target_samples(st);
    if (n > 1 && (st.rs.flags & abi::kPipeRsMultisample)) {
        ms_pos(n, r);
        const uint32_t m = st.ms.mask & ((1u << n) - 1u);
        r[kScScreenDoor] = m | m << 6 | m << 12 | m << 18; // the six samples of each pixel of a quad (Mesa r300_emit.c:960)
        if (st.ms.alpha_to_coverage) r[kFgAlphaFunc] |= kFgAlphaToMask;
    }
}

bool face_refs(const R300Dev* d, const pipe::State& st, const Regs& r, uint32_t* refs) {
    if (d->is_r500 || !(r[kZbCntl] & kZbStencilFrontBack)) return false;
    refs[0] = r[kStencilRef], refs[1] = stencil_refmask(st.ds.back);
    return refs[0] != refs[1];
}

// --- Emission ---

// GB_MSPOS0/1 of n samples, 1: all at the centre. X0 Y0 X1 Y1 X2 Y2 D0_Y D0_X and X3 Y3 X4 Y4 X5 Y5 D1 in 1/16 pixel;
// unused samples repeat used ones; least distances of the samples to the pixel edge (r5xx 10.4.6, Mesa r300_emit.c:582)
void ms_pos(uint32_t n, Regs& r) {
    uint32_t p[12], dx = 11u, dy = 11u;
    for (uint32_t i = 0; i < 6; ++i) {
        const float* xy = pipe::sample_positions(n)[i % n];
        p[2 * i] = static_cast<uint32_t>(xy[0] * 16.0f), p[2 * i + 1] = static_cast<uint32_t>(xy[1] * 16.0f);
        dx = p[2 * i] < dx ? p[2 * i] : dx, dy = p[2 * i + 1] < dy ? p[2 * i + 1] : dy;
    }
    const uint32_t d1 = dx < dy ? dx : dy;
    r[kMsPos0] = p[0] | p[1] << 4 | p[2] << 8 | p[3] << 12 | p[4] << 16 | p[5] << 20 | dy << 24 | (dx == 8u ? 7u : dx) << 28;
    r[kMsPos1] = p[6] | p[7] << 4 | p[8] << 8 | p[9] << 12 | p[10] << 16 | p[11] << 20 | d1 << 24;
}

// Sends what the card does not have yet: the targets with idle caches, the program if it changed
// The VAP without the vertex shader: vertices in window space with 1/w, no clipping or culling
void bypass_regs(const R300Dev* d, Regs& r) {
    const uint32_t fpus = d->chip->vert_fpus ? d->chip->vert_fpus : 2u;
    r[kVapCntl] = vap_cntl(10, 5, fpus, 5); // UNVERIFIED for TCL bypass: Mesa r300_context.c:334-337
    r[kVapStatus] = kVapPvsBypass, r[kVteCntl] = kVteXyFmt | kVteZFmt, r[kClipCntl] = kVapClipDisable, r[kCullMode] = 0u;
    for (uint32_t i = kGaPointS0; i < kVtxSize; ++i) r[i] = 0u;
    r[kGaColorCntl] = kGouraud, r[kGaColorPs3] = kGouraudPs3, r[kScEdgeRule] = kEdgeRules;
    ms_pos(1, r), r[kScScreenDoor] = 0xffffffu;
}

// --- Occlusion queries: per-pipe counts of ZB_ZPASS_DATA written to the reserved VRAM (r3xx ZB_ZPASS_ADDR) ---

namespace {

uint32_t zpass_slot_off(const R300Dev* d, uint32_t slot) { return d->ring_vram_off - kRingOffRel + kZpassOffRel + slot * 4u; }

// The counts of the closed intervals into their queries; a reset while waiting loses them
void zpass_collect(R300Dev* d) {
    R300Pipe& g = *d->pipe;
    if (!g.zpass_runs.empty()) {
        const uint32_t resets = d->cp_reset_count;
        r300_hw_wait_idle(&d->base);
        const auto* px = reinterpret_cast<const volatile uint32_t*>(reinterpret_cast<const volatile uint8_t*>(d->base.pixels) + zpass_slot_off(d, 0));
        for (const ZpassRun& r : g.zpass_runs) {
            if (!r.q) continue;
            r.q->lost |= resets != d->cp_reset_count;
            for (uint32_t p = 0; p < r.pipes; ++p) r.q->total += px[r.slot + p];
        }
        g.zpass_runs.clear();
    }
    g.zpass_next = 0;
}

// Each pipe writes its count of the open interval to a slot of its own (Mesa r300_emit.c:765-848); the second pipe of
// the R300 to RV380 is bit 3 of SU_REG_DEST (UNVERIFIED, Mesa r300_emit.c:798-803)
void zpass_close(R300Dev* d) {
    R300Pipe& g = *d->pipe;
    g.zpass_live = false;
    const bool rv530 = d->chip->family == R300Family::kRV530;
    const uint32_t n = rv530 ? d->z_pipes : d->gb_pipes;
    if (g.zpass_next + n > kZpassSlots) zpass_collect(d);
    if (!g.zpass_runs.push({g.query, g.zpass_next, n})) return (void)(g.query->lost = true);
    const uintptr_t dest = rv530 ? kRegRv530FgZbregDest : kRegSuRegDest;
    for (uint32_t p = 0; p < n; ++p) {
        r300_emit_reg(d, dest, 1u << (p == 1 && d->gen == R300Gen::kR300 ? 3u : p));
        r300_emit_reg(d, kRegZbZpassAddr, d->mc_fb_base + zpass_slot_off(d, g.zpass_next + p));
    }
    r300_emit_reg(d, dest, rv530 ? 3u : d->gen == R300Gen::kR300 ? 0xfu : (1u << d->gb_pipes) - 1u);
    g.zpass_next += n;
}

// The card counts the samples of the draws that follow for the open query, or stops
void zpass_count(R300Dev* d, bool on) {
    R300Pipe& g = *d->pipe;
    on = on && g.query;
    if (on && !g.zpass_live) r300_emit_reg(d, kRegZbZpassData, 0u), g.zpass_live = true;
    else if (!on && g.zpass_live) zpass_close(d);
}

ZpassQuery* zq(pipe::Query* q) { return reinterpret_cast<ZpassQuery*>(q); }

pipe::Query* query_create(FbDev* self, abi::PipeQueryType type, uint32_t stream) {
    if (type != abi::PipeQueryType::kSamplesPassed || stream) return nullptr;
    ZpassQuery* q = usr::make<ZpassQuery>();
    if (q) q->resets = reinterpret_cast<R300Dev*>(self)->cp_reset_count;
    return reinterpret_cast<pipe::Query*>(q);
}

bool query_begin(FbDev* self, pipe::Query* q) {
    R300Pipe& g = *reinterpret_cast<R300Dev*>(self)->pipe;
    if (g.query) return false;
    g.query = zq(q), g.zpass_live = false;
    return true;
}

bool query_end(FbDev* self, pipe::Query* q) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    R300Pipe& g = *d->pipe;
    if (g.query != zq(q)) return false;
    if (g.zpass_live) zpass_close(d);
    g.query = nullptr;
    zq(q)->lost |= zq(q)->resets != d->cp_reset_count;
    return true;
}

bool query_pending(const R300Pipe& g, const ZpassQuery* q) {
    for (const ZpassRun& r : g.zpass_runs)
        if (r.q == q) return true;
    return false;
}

void query_destroy(FbDev* self, pipe::Query* q) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    R300Pipe& g = *d->pipe;
    if (!q) return;
    if (g.query == zq(q)) query_end(self, q);
    for (ZpassRun& r : g.zpass_runs)
        if (r.q == zq(q)) r.q = nullptr; // its slots stay taken until the next collection
    usr::destroy(zq(q));
}

QueryState query_result(FbDev* self, pipe::Query* q, bool wait, uint64_t& value) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    R300Pipe& g = *d->pipe;
    if (query_pending(g, zq(q))) {
        if (!wait) {
            (void)r300_cp_flush(d);
            if (r32(d, kRegRbbmStatus) & kRbbmGuiActive) return QueryState::kPending;
        }
        zpass_collect(d);
    }
    if (zq(q)->lost) return QueryState::kLost;
    value = zq(q)->total;
    return QueryState::kReady;
}

} // namespace

void send_state(R300Dev* d, const Regs& to, bool count) {
    R300Pipe& g = *d->pipe;
    Regs& has = g.has;
    zpass_count(d, count);
    bool target = !g.valid;
    for (uint32_t i = 0; i < kTargetRegs && !target; ++i) target = has[i] != to[i];
    r300_sync_2d_to_3d(d);
    if (target) {
        r300_emit_reg(d, kRegRb3dDstCacheCtlstat, kDcFlushFree);
        r300_emit_reg(d, kRegZbZcacheCtlstat, kZcFlushFree);
        r300_emit_reg(d, kRegWaitUntil, kWaitUntil3dIdleClean);
    }
    bool tex = target;
    const bool us_format = d->chip->family == R300Family::kR520;
    // VAP_CNTL changes, also through the mode, after a flush of the PVS (r5xx 7.5.2)
    if (!g.valid || has[kVapCntl] != to[kVapCntl] || has[kVapStatus] != to[kVapStatus]) r300_emit_reg(d, kRegVapPvsStateFlush, 0u);
    for (uint32_t i = 0; i < kStateRegs; ++i) {
        const uint32_t a = reg_addr(i, d->is_r500, us_format);
        if (!a || (g.valid && !target && has[i] == to[i]) || (i == kZPeqConfig && !rv350_mode(d))) continue;
        if (i >= kUnit0 || i == kTxEnable) tex = true;
        r300_emit_reg(d, a, to[i]);
    }
    if (tex) r300_emit_reg(d, kRegTxInvalTags, 0u);
    has = to, g.valid = true;
    const bool same = g.loaded.size() == g.upload.size() &&
                      !__builtin_memcmp(g.loaded.data(), g.upload.data(), g.upload.size() * sizeof(uint32_t));
    if (same) return;
    r300_cp_reserve(d, static_cast<uint32_t>(g.upload.size()));
    for (size_t i = 0; i < g.upload.size(); ++i) r300_cp_push(d, g.upload[i]);
    if (!g.loaded.copy_from(g.upload)) g.loaded.clear();
}

namespace {

void base_regs(const R300Dev* d, const pipe::Rect& clip, Regs& r) { scissor_regs(d, clip, r), bypass_regs(d, r); }

// --- HyperZ (r5xx 9, 10.4.4) ---

uint32_t align_up(uint32_t v, uint32_t a) { return (v + a - 1u) / a * a; }

bool same_zs(const pipe::Surface& a, const pipe::Surface& b) {
    return a.valid() && a.mem.vram == b.mem.vram && a.pitch == b.pitch && a.level == b.level && a.layer == b.layer && a.width == b.width &&
           a.height == b.height && a.fmt == b.fmt && a.samples == b.samples;
}
bool zs_overlaps(const pipe::Surface& s, uint64_t at, uint64_t bytes) {
    return s.valid() && at < s.mem.vram + (s.mem.size ? s.mem.size : 1u) && s.mem.vram < at + bytes;
}

// Micro-tiled Z24S8 only: compressed 16-bit depth hangs with one or two samples (r5xx 10.4.4)
bool hyperz_target(const R300Dev* d, const pipe::Surface& zs, Target& t) {
    return d->pipe->hyperz && zs.valid() && zs.samples <= 1u && zs.fmt == PipeFmt::kZ24UnormS8Uint && target_of(d, zs, t) && t.micro;
}

// A dword of each pipe holds 16 tiles of 4x4 or 8x8 pixels, in blocks of the pipes (Mesa r300_texture_desc.c:329-401)
ZRam zmask_ram(const R300Dev* d, const pipe::Surface& zs, const Target& t) {
    constexpr uint8_t kX[4] = {4, 8, 12, 8}, kY[4] = {4, 4, 4, 8};
    const uint32_t p = (d->z_pipes < 4u ? d->z_pipes : 4u) - 1u, tile = rv350_mode(d) && t.macro ? 8u : 4u;
    const uint32_t bw = kX[p] * tile, bh = kY[p] * tile, pitch = align_up(align_up(t.pitch / 4u, 16u), bw);
    const uint32_t dwords = pitch / bw * (align_up(zs.height, bh) / bh);
    // the RV530 clears no more than 0x1400 dwords (Mesa r300_blit.c:156-162), UNVERIFIED on the other R500
    if (!dwords || dwords > d->chip->zmask_ram || (d->is_r500 && dwords > 0x1400u)) return {};
    return {dwords, pitch, tile == 8u};
}

// A dword holds the bytes of the four 4x4 blocks of an 8x8 tile, tiles interleaved over the pipes (r3xx ZB_HIZ_DWORD,
// Mesa r300_texture_desc.c:341-415)
ZRam hiz_ram(const R300Dev* d, const pipe::Surface& zs, const Target& t) {
    constexpr uint8_t kX[4] = {8, 32, 48, 32}, kY[4] = {8, 8, 8, 32};
    const uint32_t p = (d->z_pipes < 4u ? d->z_pipes : 4u) - 1u;
    const uint32_t pitch = align_up(align_up(t.pitch / 4u, 16u), kX[p]), dwords = pitch * align_up(zs.height, kY[p]) / (64u * (p + 1u));
    if (!dwords || dwords > d->chip->hiz_ram) return {};
    return {dwords, pitch, false};
}

} // namespace

// The RAMs' registers of a draw on zs: tiles of the zmask read and written compressed, cleared ones as the clear value
void hyperz_regs(const R300Dev* d, const pipe::Surface& zs, Regs& r) {
    const R300Pipe& g = *d->pipe;
    if (g.zmask_live && same_zs(g.zmask_zs, zs)) {
        r[kZbBwCntl] |= kBwFastFill | kBwRdComp | kBwWrComp, r[kZmaskPitch] = g.zmask.pitch, r[kZbClearValue] = g.zmask_clear;
        r[kZPeqConfig] = g.zmask.big ? 1u : 0u;
    }
    if (g.hiz_live && same_zs(g.hiz_zs, zs)) r[kHizPitch] = g.hiz.pitch;
}

// HiZ of a draw: off where it would prune fragments that change the stencil or test the other way; a depth write
// without it leaves the RAM out of date (r5xx 9.3, 9.6; Mesa r300_hyperz.c:41-128)
void hiz_draw(R300Dev* d, const pipe::State& st, Regs& r) {
    R300Pipe& g = *d->pipe;
    if (!g.hiz_live || !same_zs(g.hiz_zs, st.zs)) return;
    using C = abi::PipeCompare;
    const pipe::DepthStencil& ds = st.ds;
    const C f = ds.depth_func;
    const uint8_t dir = f == C::kLess || f == C::kLessEqual ? 1u : f == C::kGreater || f == C::kGreaterEqual ? 2u : 0u;
    auto keep = [](const pipe::Stencil& s) { return s.fail == abi::PipeStencilOp::kKeep && s.zfail == abi::PipeStencilOp::kKeep; };
    if (!ds.depth_test || !dir || (g.hiz_dir && g.hiz_dir != dir) || (ds.stencil && (!keep(ds.front) || !keep(ds.back)))) {
        if (ds.depth_test && ds.depth_write) g.hiz_live = false;
        return;
    }
    g.hiz_dir = dir;
    r[kZbBwCntl] |= kBwHizEnable | (dir == 2u ? kBwHizMin : 0u);
    r[kScHyperz] = kHzEnable | (dir == 2u ? kHzMax : 0u) | kHzAdjHalf;
}

namespace {

// A rectangle of the 3D engine: two triangles with the colour of the program
template <typename Corner> void send_rect(R300Dev* d, const pipe::Rect& to, float z, uint32_t vsize, Corner&& corner) {
    const float x[2] = {static_cast<float>(to.x), static_cast<float>(to.x + to.w)}, y[2] = {static_cast<float>(to.y), static_cast<float>(to.y + to.h)};
    send_tris(d, vsize, 6, [&](uint32_t i, auto& put) {
        const uint32_t c = i < 3u ? i : i - 2u; // 0 1 2, 1 2 3
        put(fm::bits(x[c & 1u])), put(fm::bits(y[c >> 1])), put(fm::bits(z)), put(fm::bits(1.0f)), put(0xffffffffu);
        corner(c, put);
    });
}

// One instruction: colour and alpha of a in the output
void copy_program(us::Program& p, const us::Arg& a) {
    p.clear();
    us::Alu i;
    i.rgb.a = a, i.rgb.b = us::inl(us::kOne), i.rgb.c = us::inl(us::kZero), i.rgb.out = true;
    i.alpha = i.rgb, i.alpha.a.swz = us::kAaa;
    p.ok &= p.alu.push(i);
}

// The zmask's tiles to memory: a pass that reads them compressed and writes them plain (r5xx 10.4.4, Mesa
// r300_blit.c:514-533 with Z writes and no Z test)
void zmask_resolve(R300Dev* d) {
    R300Pipe& g = *d->pipe;
    if (!g.zmask_live) return;
    const pipe::Surface zs = g.zmask_zs;
    const pipe::Rect all{0, 0, zs.width, zs.height};
    Regs r;
    base_regs(d, all, r);
    if (!target_regs(d, {}, zs, r)) return (void)(g.zmask_live = false);
    const uint32_t vsize = vertex_regs(d, 0, false, r);
    rs_inst(d, 0, nullptr, false, r);
    copy_program(g.prog, us::cnst(0));
    const float k[4] = {};
    (void)g.prog.add_const(k);
    if (!program_regs(d, g.prog, r)) return (void)(g.zmask_live = false);
    hyperz_regs(d, zs, r);
    r[kZbBwCntl] = kBwFastFill | kBwRdComp, r[kZsCntl] = 7u | 7u << 3, r[kZbCntl] = kZbZWrite;
    g.zmask_live = false;
    send_state(d, r);
    send_rect(d, all, 0.0f, vsize, [](uint32_t, auto&) {});
}

} // namespace

// Before work on zs: the zmask of another depth buffer goes to memory
void hyperz_begin(R300Dev* d, const pipe::Surface& zs) {
    const R300Pipe& g = *d->pipe;
    if (g.zmask_live && !same_zs(g.zmask_zs, zs)) zmask_resolve(d);
}

// The texture unit reads memory: the depth of a buffer with a zmask goes there first
void hyperz_texture(R300Dev* d, const pipe::Texture& t) {
    const R300Pipe& g = *d->pipe;
    if (g.zmask_live && depth_fmt(t.fmt) && zs_overlaps(g.zmask_zs, t.mem.vram, t.mem.size ? t.mem.size : 1u)) zmask_resolve(d);
}

namespace {

// The CPU's access to video memory: compressed depth there goes to memory first, a write ends HiZ there
void hyperz_cpu(R300Dev* d, uint64_t at, uint64_t bytes, bool write) {
    R300Pipe& g = *d->pipe;
    if (g.zmask_live && zs_overlaps(g.zmask_zs, at, bytes)) zmask_resolve(d);
    if (write && g.hiz_live && zs_overlaps(g.hiz_zs, at, bytes)) g.hiz_live = false;
}


// --- Draws ---

struct Draw {
    Regs regs;
    uint32_t units = 0, ntex = 0, vsize = 0;
    uint8_t slot[kUnits] = {}; // the units in vertex order
    float scale[kUnits][2] = {};
    bool spec = false;
};

bool prepare(R300Dev* d, const pipe::State& st, const tnl::Batch& b, Draw& dr, bool& failed) {
    const pipe::Surface &zs = st.zs, none{}, &color = st.ncolor ? st.color[0] : none;
    failed = true;
    if (!color.valid() && !zs.valid()) return pipe_decline(d->base, "draw: no target");
    const bool ms = target_samples(st) > 1 && (st.rs.flags & abi::kPipeRsMultisample);
    if (ms && st.ms.alpha_to_one) return pipe_decline(d->base, "draw: alpha to one");
    if (ms && st.ms.per_sample(target_samples(st))) return pipe_decline(d->base, "draw: sample shading");
    uint32_t w = max_dim(d), h = w;
    if (color.valid()) w = color.width, h = color.height;
    if (zs.valid()) w = w < zs.width ? w : zs.width, h = h < zs.height ? h : zs.height;
    pipe::Rect clip;
    if (!clip_rect(st, w, h, clip)) return failed = false;
    if (zs.valid()) hyperz_begin(d, zs);
    Regs& r = dr.regs;
    if (color.valid() && float_target(color.fmt)) return pipe_decline(d->base, "draw: fixed-function float target");
    base_regs(d, clip, r);
    if (!target_regs(d, color, zs, r)) return false;
    failed = false;

    uint32_t units = tnl::tex_units(st);
    if (units >> kUnits) note(&d->base, "another texture unit"), units &= (1u << kUnits) - 1u;
    uint32_t proj = 0, tex_reg[kUnits];
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (!(units >> u & 1u)) continue;
        const pipe::TexBinding& tb = st.tex[1][u];
        if (!texture_ok(tb, max_dim(d), d->pipe->npot_mips, d->is_r500) || float_fmt(tb.tex.fmt)) { // floats: programs only
            note(&d->base, "texture of this size or format"), units &= ~(1u << u);
            continue;
        }
        if (depth_fmt(tb.tex.fmt) && tb.samp.compare <= static_cast<uint32_t>(abi::PipeCompare::kAlways)) note(&d->base, "depth compare of fixed-function textures");
        hyperz_texture(d, tb.tex);
        const TexRegs t = texture_regs(tb, u, d->mc_fb_base, rv350_mode(d), r400_up(d), d->is_r500);
        r.unit(u, kTxFilter0) = t.filter0, r.unit(u, kTxFilter1) = t.filter1, r.unit(u, kTxFormat0) = t.format0;
        r.unit(u, kTxFormat1) = t.format1, r.unit(u, kTxFormat2) = t.format2, r.unit(u, kTxOffsetReg) = t.offset;
        r.unit(u, kTxBorder) = t.border, r.unit(u, kUsFormat) = t.us_format;
        const bool cube = tb.tex.target == PipeTexTarget::kCube, rect = tb.tex.target == PipeTexTarget::kRect;
        const pipe::Sampler& sm = tb.samp;
        if (cube && !sm.cube_faces && (sm.min == abi::PipeFilter::kLinear || sm.mag == abi::PipeFilter::kLinear)) note(&d->base, "filter across cube map edges");
        if (!cube) proj |= 1u << u;
        dr.scale[dr.ntex][0] = rect ? 1.0f / static_cast<float>(tb.tex.width) : 1.0f;
        dr.scale[dr.ntex][1] = rect ? 1.0f / static_cast<float>(tb.tex.height) : 1.0f;
        tex_reg[dr.ntex] = us::kCoord0 + u, dr.slot[dr.ntex++] = static_cast<uint8_t>(u);
    }
    dr.units = units;
    r[kTxEnable] = units;
    const pipe::Fixed& ff = *st.ff;
    const bool sum = pipe::color_sum(ff), fog = ff.fog != abi::PipeFog::kOff;
    dr.spec = sum || fog;
    dr.vsize = vertex_regs(d, dr.ntex, dr.spec, r);
    rs_inst(d, dr.ntex, tex_reg, dr.spec, r);
    us::fixed_program({&ff, units, proj, sum, fog, ff.fog_color, d->is_r500}, d->pipe->prog);
    if (!program_regs(d, d->pipe->prog, r)) return failed = true, false;
    fragment_regs(d, st, color.valid(), r, b.fill, b.back);
    if (zs.valid()) hyperz_regs(d, zs, r), hiz_draw(d, st, r);
    if (b.fill && (st.rs.flags & abi::kPipeRsPolyStipple)) note(&d->base, "polygon stipple");
    return true;
}

bool draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    Draw dr;
    bool failed;
    if (!prepare(d, st, b, dr, failed)) return !failed;
    auto vertex = [&](uint32_t i, auto& put) {
        const tnl::Vertex& v = b.vertex(i);
        put(fm::bits(v.x)), put(fm::bits(v.y)), put(fm::bits(v.z)), put(fm::bits(v.rhw)), put(v.argb);
        if (dr.spec) put(v.spec);
        for (uint32_t k = 0; k < dr.ntex; ++k) {
            const float* t = b.tex(i, dr.slot[k]);
            put(fm::bits(t[0] * dr.scale[k][0])), put(fm::bits(t[1] * dr.scale[k][1])), put(fm::bits(t[2])), put(fm::bits(t[3]));
        }
    };
    uint32_t refs[2];
    if (!face_refs(d, st, dr.regs, refs)) {
        send_state(d, dr.regs, st.count_samples);
        send_tris(d, dr.vsize, b.verts, vertex);
        return true;
    }
    face_runs(st, b.verts, [&](uint32_t i) { return Xy{b.vertex(i).x, b.vertex(i).y}; }, [&](uint32_t first, uint32_t n, bool back) {
        dr.regs[kStencilRef] = refs[back];
        send_state(d, dr.regs, st.count_samples);
        send_tris(d, dr.vsize, n, [&](uint32_t i, auto& put) { vertex(first + i, put); });
    });
    return true;
}

bool pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    R300Pipe& g = *d->pipe;
    const bool all = c.mask & abi::kPipeClearNoMasks;
    const pipe::Surface &zs = st.zs, none{}, &cs = st.ncolor ? st.color[0] : none;
    const bool color = (c.mask & abi::kPipeClearColor) && cs.valid() && target_fmt(cs.fmt, d->is_r500);
    bool z = (c.mask & abi::kPipeClearDepth) && zs.valid() && (all || st.ds.depth_write);
    uint32_t planes = zs.fmt == PipeFmt::kZ24UnormS8Uint && (c.mask & abi::kPipeClearStencil) ? (all ? 255u : st.ds.front.writemask) : 0u;
    if ((c.mask & abi::kPipeClearColor) && cs.valid() && !color) return pipe_decline(*self, "clear: colour format", static_cast<uint32_t>(cs.fmt));
    if (!color && !z && !planes) return true;
    uint32_t w = max_dim(d), h = w;
    if (color) w = cs.width, h = cs.height;
    if (z || planes) w = w < zs.width ? w : zs.width, h = h < zs.height ? h : zs.height;
    pipe::Rect to;
    if (!clip_rect(st, w, h, to)) return true;
    if (z || planes) hyperz_begin(d, zs);
    // depth and stencil of the whole buffer: tiles of the zmask cleared, HiZ RAM to the clear value's floor (r5xx 9.3)
    const int32_t zr = fm::iround(fm::clamp(c.depth, 0.0f, 1.0f) * 16777215.0f);
    const uint32_t z24 = zr < 0xffffff ? static_cast<uint32_t>(zr) : 0xffffffu;
    Target zt;
    ZRam zm, hz;
    if (z && planes == 255u && !to.x && !to.y && to.w == zs.width && to.h == zs.height && hyperz_target(d, zs, zt))
        zm = zmask_ram(d, zs, zt), hz = hiz_ram(d, zs, zt);
    auto idle_z = [d] { r300_emit_reg(d, kRegZbZcacheCtlstat, kZcFlushFree), r300_emit_reg(d, kRegWaitUntil, kWaitUntil3dIdleClean); };
    if (zm.dwords) {
        idle_z();
        r300_cp_reserve(d, 4u);
        r300_cp_push(d, pm4_type3(kPm4ClearZmask, 3u)), r300_cp_push(d, 0u), r300_cp_push(d, zm.dwords), r300_cp_push(d, 0u);
        g.zmask_zs = zs, g.zmask = zm, g.zmask_clear = z24 << 8 | c.stencil, g.zmask_live = true, g.valid = false;
        z = false, planes = 0u;
    }
    if (color || z || planes) {
        Draw dr;
        Regs& r = dr.regs;
        base_regs(d, to, r);
        if (!target_regs(d, color ? cs : none, z || planes ? zs : none, r)) return false;
        dr.vsize = vertex_regs(d, 0, false, r);
        rs_inst(d, 0, nullptr, false, r);
        us::Program& p = g.prog;
        copy_program(p, us::cnst(0));
        float k[4];
        for (uint32_t i = 0; i < 4; ++i) k[i] = color && float_target(cs.fmt) ? c.color[i] : fm::clamp(c.color[i], 0.0f, 1.0f);
        (void)p.add_const(k);
        if (!program_regs(d, p, r)) return false;
        const uint32_t m = color ? (all ? 15u : st.blend[0].color_mask) : 0u;
        r[kChannelMask] = channel_mask(m, cs.fmt);
        r[kZsCntl] = 7u | 7u << 3 | 2u << 9; // always pass, replace the stencil
        r[kZbCntl] = (z ? kZbZ | kZbZWrite : 0u) | (planes ? kZbStencil : 0u);
        r[kStencilRef] = c.stencil | 255u << 8 | planes << 16;
        if (z || planes) hyperz_regs(d, zs, r);
        if (z && same_zs(g.hiz_zs, zs)) g.hiz_live = false;
        send_state(d, r);
        send_rect(d, to, fm::clamp(c.depth, 0.0f, 1.0f), dr.vsize, [](uint32_t, auto&) {});
    }
    if (hz.dwords) {
        const uint32_t v = (z24 >> 16) * 0x01010101u;
        idle_z();
        for (uint32_t at = 0; at < hz.dwords; at += kClearHizMax) {
            const uint32_t n = hz.dwords - at < kClearHizMax ? hz.dwords - at : kClearHizMax;
            r300_cp_reserve(d, 4u);
            r300_cp_push(d, pm4_type3(kPm4ClearHiz, 3u)), r300_cp_push(d, at), r300_cp_push(d, n), r300_cp_push(d, v);
        }
        g.hiz_zs = zs, g.hiz = hz, g.hiz_live = true, g.hiz_dir = 0, g.valid = false;
    }
    d->cp_3d_dirty |= zm.dwords || hz.dwords;
    return true;
}

// Copies of one format and size by the texture unit; Z24S8 words as BGRA8, whose tiles they share (Mesa r300_blit.c
// r300_resource_copy_region)
bool pipe_blit(FbDev* self, const pipe::Surface& dzs, const pipe::Rect& drr, const pipe::Surface& szs, const pipe::Rect& sr,
               abi::PipeFilter, bool mirror_x, bool mirror_y) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    pipe::Surface ds = dzs, ss = szs;
    if (ds.fmt == PipeFmt::kZ24UnormS8Uint && ss.fmt == ds.fmt) {
        hyperz_cpu(d, ss.mem.vram, ss.mem.size ? ss.mem.size : uint64_t{ss.pitch} * ss.height, false);
        hyperz_cpu(d, ds.mem.vram, ds.mem.size ? ds.mem.size : uint64_t{ds.pitch} * ds.height, true);
        ds.fmt = ss.fmt = PipeFmt::kB8G8R8A8Unorm;
    }
    if (ds.fmt != ss.fmt || drr.w != sr.w || drr.h != sr.h || !cb_format(ds.fmt) || float_target(ds.fmt) || !sampled_fmt(ss.fmt, d->is_r500))
        return pipe_decline(*self, "blit: scaled or converting");
    // into a subsample buffer every sample of a pixel takes the texel (GL 4.6 18.3.2); colour only, the ZB's layout differs
    if (ss.samples > 1 || (ds.samples > 1 && dzs.fmt != ds.fmt)) return pipe_decline(*self, "blit: subsample buffer");
    Target src;
    const uint32_t cpp = pipe::fmt_info(ss.fmt).bytes;
    // stride addressing of macro tiles: an even number of them in a row (Mesa r300_texture_desc.c:137-143)
    if (!target_of(d, ss, src) || (src.macro && src.pitch % (2u * (src.micro ? 128u : 256u))))
        return pipe_decline(*self, "blit: source layout");
    if (ds.mem.vram == ss.mem.vram && ds.level == ss.level && ds.layer == ss.layer) return pipe_decline(*self, "blit: overlap");
    Draw dr;
    Regs& r = dr.regs;
    base_regs(d, {0, 0, ds.width, ds.height}, r);
    if (!target_regs(d, ds, {}, r)) return false;
    r.unit(0, kTxFilter0) = 2u | 2u << 3 | 2u << 6 | 1u << 9 | 1u << 11;
    r.unit(0, kTxFormat0) = ((ss.width - 1u) & 0x7ffu) | ((ss.height - 1u) & 0x7ffu) << 11 | kTxPitchEn;
    r.unit(0, kTxFormat1) = tx_format(ss.fmt, d->is_r500) | tx_selects(ss.fmt, r400_up(d), d->is_r500);
    r.unit(0, kTxFormat2) = (src.pitch / cpp - 1u) | ((ss.width - 1u) >> 11 & 1u) << 15 | ((ss.height - 1u) >> 11 & 1u) << 16;
    r.unit(0, kTxOffsetReg) = (d->mc_fb_base + src.off) | (src.macro ? kTxOffsetMacro : 0u) | (src.micro ? kTxOffsetMicro : 0u);
    r.unit(0, kUsFormat) = ((ss.width - 1u) & 0x7ffu) | ((ss.height - 1u) & 0x7ffu) << 11;
    r[kTxEnable] = 1;
    dr.vsize = vertex_regs(d, 1, false, r);
    const uint32_t reg = us::kCoord0;
    rs_inst(d, 1, &reg, false, r);
    us::Program& p = d->pipe->prog;
    copy_program(p, us::temp(reg));
    p.ok &= p.tex.push({us::kTexLd, 0, static_cast<uint8_t>(reg), static_cast<uint8_t>(reg)});
    p.temps = reg + 1u;
    if (!program_regs(d, p, r)) return false;
    r[kChannelMask] = 15u, r[kZsCntl] = 7u | 7u << 3;
    send_state(d, r);
    const float sw = static_cast<float>(ss.width), sh = static_cast<float>(ss.height);
    const float s0 = static_cast<float>(mirror_x ? sr.x + sr.w : sr.x) / sw, s1 = static_cast<float>(mirror_x ? sr.x : sr.x + sr.w) / sw;
    const float t0 = static_cast<float>(mirror_y ? sr.y + sr.h : sr.y) / sh, t1 = static_cast<float>(mirror_y ? sr.y : sr.y + sr.h) / sh;
    send_rect(d, drr, 0.0f, dr.vsize, [&](uint32_t c, auto& put) {
        put(fm::bits(c & 1u ? s1 : s0)), put(fm::bits(c >> 1 ? t1 : t0)), put(fm::bits(0.0f)), put(fm::bits(1.0f));
    });
    return true;
}

// Colour resolves of a subsample buffer (r5xx 10.8.2): the CB in resolve mode over the region, the samples at the pixel
// centre, no depth; red, green and blue averaged, alpha of sample 0. Depth and stencil have no path: the ZB's subsample
// buffer is no texture and the CB averages, where GL 4.6 18.3.2 wants depth within the range of the pixel's samples
bool pipe_blit_region(FbDev* self, const pipe::Surface& ds, const pipe::Surface& ss, const pipe::Blit& b) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (ss.samples <= 1u) return false; // single-sampled sources take pipe_blit
    if (b.mask != abi::kPipeBlitColor) return pipe_decline(*self, "resolve: depth or stencil of a subsample buffer (r5xx 10.8.2)");
    if (ds.samples > 1u || ds.fmt != ss.fmt || !cb_format(ds.fmt) || pipe::fmt_info(ds.fmt).bytes != 4u) return pipe_decline(*self, "resolve: formats or samples");
    for (uint32_t i = 0; i < 4; ++i)
        if (b.dst[i] != b.src[i]) return pipe_decline(*self, "resolve: moved, scaled or mirrored");
    auto lo = [](int64_t a, int64_t b) { return a < b ? a : b; };
    auto hi = [](int64_t a, int64_t b) { return a > b ? a : b; };
    const int64_t x0 = hi(hi(b.dst[0], b.clip.x), 0), y0 = hi(hi(b.dst[1], b.clip.y), 0);
    const int64_t x1 = lo(lo(b.dst[2], int64_t{b.clip.x} + b.clip.w), lo(ds.width, ss.width));
    const int64_t y1 = lo(lo(b.dst[3], int64_t{b.clip.y} + b.clip.h), lo(ds.height, ss.height));
    if (x0 >= x1 || y0 >= y1) return true;
    Target dt;
    if (!target_of(d, ds, dt) || dt.pitch / 4u % 2u) return pipe_decline(*self, "resolve: destination layout");
    const pipe::Rect to{static_cast<uint32_t>(x0), static_cast<uint32_t>(y0), static_cast<uint32_t>(x1 - x0), static_cast<uint32_t>(y1 - y0)};
    Draw dr;
    Regs& r = dr.regs;
    base_regs(d, to, r);
    if (!target_regs(d, ss, {}, r)) return false;
    // the tiling of the resolve buffer from RB3D_COLORPITCH0, which the subsample buffer does not follow (r5xx 10.8.1)
    r[kColorPitch] = (r[kColorPitch] & ~(kColorTile | kColorMicroTile)) | (dt.macro ? kColorTile : 0u) | (dt.micro ? kColorMicroTile : 0u);
    r[kAaResolveOffset] = d->mc_fb_base + dt.off, r[kAaResolvePitch] = dt.pitch / 4u, r[kAaResolveCtl] = kAaResolve;
    dr.vsize = vertex_regs(d, 0, false, r);
    rs_inst(d, 0, nullptr, false, r);
    us::Program& p = d->pipe->prog;
    copy_program(p, us::cnst(0));
    const float k[4] = {};
    (void)p.add_const(k);
    if (!program_regs(d, p, r)) return false;
    r[kChannelMask] = 15u, r[kZsCntl] = 7u | 7u << 3;
    send_state(d, r);
    send_rect(d, to, 0.0f, dr.vsize, [](uint32_t, auto&) {});
    return true;
}

// --- Textures and the CPU's views (HDP surfaces, Linux r100.c:3117-3163) ---

void hdp_map(R300Dev* d, uint32_t off, uint32_t bytes, uint32_t pitch, bool micro) {
    const uintptr_t s = kSurfStride * kCpuSurface;
    w32(d, kRegSurfaceLower0 + s, off);
    w32(d, kRegSurfaceUpper0 + s, off + bytes - 1u);
    w32(d, kRegSurfaceInfo0 + s, kSurfMacro | (micro ? kSurfMicro : 0u) | pitch / 8u);
}
void hdp_unmap(R300Dev* d) {
    r300_mb();
    (void)r32(d, kRegSurfaceInfo0 + kSurfStride * kCpuSurface); // the writes are through
    w32(d, kRegSurfaceInfo0 + kSurfStride * kCpuSurface, 0u);
}

// Bytes through the aperture in words, which it may swap
void vram_bytes(R300Dev* d, uint32_t at, uint8_t* data, uint32_t n, bool write) {
    while (n) {
        const uint32_t k = at & 3u, part = n < 4u - k ? n : 4u - k;
        volatile uint32_t& word = d->base.pixels[at >> 2];
        uint8_t b[4] = {};
        if (!write || part < 4u) abi::wr_le32(b, word);
        __builtin_memcpy(write ? b + k : data, write ? data : b + k, part);
        if (write) word = abi::rd_le32(b);
        at += part, data += part, n -= part;
    }
}

uint64_t pipe_tex_size(FbDev* self, const pipe::Texture& t) {
    const auto* d = reinterpret_cast<const R300Dev*>(self);
    const bool cube = t.target == PipeTexTarget::kCube, depth = depth_fmt(t.fmt);
    const bool flat = t.target == PipeTexTarget::k2D || t.target == PipeTexTarget::k1D || t.target == PipeTexTarget::kRect;
    // volumes of powers of two in all three (r5xx 4.7)
    const bool volume = t.target == PipeTexTarget::k3D && !depth && !pipe::fmt_info(t.fmt).compressed && t.depth <= max_dim(d) && pow2(t.depth) &&
                        pow2(t.width) && pow2(t.height);
    if (!(flat && t.depth == 1) && !(cube && t.depth == 6 && !depth) && !volume) return 0;
    if (t.width > max_dim(d) || t.height > max_dim(d) || !(sampled_fmt(t.fmt, d->is_r500) || (depth && t.levels == 1u))) return 0;
    if (t.samples > 1) {
        const bool ok = (t.samples == 2u || t.samples == 4u) && t.target == PipeTexTarget::k2D && t.levels == 1u &&
                        (depth || (cb_format(t.fmt) && pipe::fmt_info(t.fmt).bytes == 4u));
        pipe::Texture one = t;
        one.samples = 1;
        return ok ? ms_bytes(ms_pitch(layout_of(d, one).pitch(0), t.samples), t.height, t.samples) : 0u;
    }
    // NPOT levels padded to powers of two (TX_FORMAT0.TXWIDTH, TXHEIGHT)
    if ((!pow2(t.width) || !pow2(t.height)) && ((t.levels > 1 && !d->pipe->npot_mips) || cube || pipe::fmt_info(t.fmt).compressed)) return 0;
    return layout_of(d, t).size();
}

uint64_t pipe_zs_size(FbDev*, PipeFmt f, uint32_t, uint32_t h, uint32_t pitch) { return zs_bytes(f, h, pitch); }

// Region of a level through the CPU's linear view of its tiles
bool tex_rows(R300Dev* d, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data,
              bool write) {
    if (t.samples > 1) return pipe_decline(d->base, "texels of a subsample buffer");
    const Layout l = layout_of(d, t);
    const uint32_t block = l.block, cpp = l.cpp, pitch = l.pitch(level);
    const uint32_t row = (w + block - 1u) / block * cpp, rows = (h + block - 1u) / block;
    const uint32_t start = static_cast<uint32_t>(t.mem.vram) + (l.zs_pitch ? 0u : l.offset(level)), span = l.face_size(level) * l.layers(level);
    if (uint64_t{start} + span > d->base.vram_bytes || layer >= l.layers(level) || (y + h + block - 1u) / block > l.rows(level)) return false;
    const bool tiled = l.macro(level);
    if (tiled) hdp_map(d, start, span, pitch, l.tiled_micro(level));
    const uint32_t base = start + layer * l.face_size(level);
    x /= block, y /= block;
    const bool z24 = t.fmt == PipeFmt::kZ24UnormS8Uint; // the card's words (z24s8_to_card)
    for (uint32_t j = 0; j < rows; ++j, data += row) {
        const uint32_t at = base + (y + j) * pitch + x * cpp;
        if (!z24) {
            vram_bytes(d, at, data, row, write);
        } else if (write) {
            for (uint32_t i = 0; i < w; ++i) {
                uint32_t v;
                __builtin_memcpy(&v, data + i * 4u, 4u), v = z24s8_to_card(v);
                vram_bytes(d, at + i * 4u, reinterpret_cast<uint8_t*>(&v), 4u, true);
            }
        } else {
            vram_bytes(d, at, data, row, false);
            for (uint32_t i = 0; i < w; ++i) {
                uint32_t v;
                __builtin_memcpy(&v, data + i * 4u, 4u), v = z24s8_from_card(v), __builtin_memcpy(data + i * 4u, &v, 4u);
            }
        }
    }
    if (tiled) hdp_unmap(d);
    r300_mb();
    return true;
}

bool pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                    const void* data) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    hyperz_cpu(d, t.mem.vram, t.mem.size, true);
    r300_hw_wait_idle(self);
    d->pipe->valid = false; // the texture cache forgets it
    return tex_rows(d, t, level, layer, x, y, w, h, const_cast<uint8_t*>(static_cast<const uint8_t*>(data)), true);
}

bool pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                   void* data) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    hyperz_cpu(d, t.mem.vram, t.mem.size, false);
    r300_hw_wait_idle(self);
    return tex_rows(d, t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false);
}

// Colour buffers in macro tiles of micro tiles when the texture unit takes them so, too
bool color_layout(FbDev* self, ColorSurf& c) {
    const auto* d = reinterpret_cast<const R300Dev*>(self);
    if (!target_fmt(c.fmt, d->is_r500) || !c.width || !c.height || c.width > max_dim(d) || c.height > max_dim(d)) return false;
    pipe::Texture t;
    t.fmt = c.fmt, t.width = c.width, t.height = c.height, t.target = PipeTexTarget::kRect;
    const Layout l = layout_of(d, t);
    if (!l.macro(0) || (!l.micro && l.cpp <= 4u)) return false; // 64 and 128 bits: macro tiles of rows
    c.tiling = kTilingMacroMicro, c.pitch = l.pitch(0), c.align = 4096;
    c.bytes = align_to(uint64_t{l.size()}, 4096u);
    c.shows = false;
    return true;
}

bool color_show(FbDev*, const ColorSurf&, bool) { return false; }

bool color_cpu_begin(FbDev* self, const ColorSurf& s, const pipe::Rect& r, bool, CpuRows& out) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (s.tiling != kTilingMacroMicro || s.vram_off + s.bytes > d->base.vram_bytes) return false;
    r300_hw_wait_idle(self);
    hdp_map(d, static_cast<uint32_t>(s.vram_off), static_cast<uint32_t>(s.bytes), s.pitch, pipe::fmt_info(s.fmt).bytes <= 4u);
    out.at = const_cast<uint8_t*>(reinterpret_cast<volatile uint8_t*>(d->base.pixels)) + s.vram_off + uint64_t{r.y} * s.pitch +
             r.x * pipe::fmt_info(s.fmt).bytes;
    out.pitch = s.pitch;
    return true;
}

void color_cpu_end(FbDev* self, const ColorSurf&, const pipe::Rect&, bool written) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    hdp_unmap(d);
    if (written) d->pipe->valid = false;
}

// FbDev::cpu_tex_view: levels in rows, macro tiled ones and depth buffers through HDP surfaces 1 to 7 until
// cpu_views_end; the CPU may write depth there, which leaves zmask and HiZ behind
struct CpuViews {
    uint32_t lower[kSurfaces] = {}, upper[kSurfaces] = {}; // 0, 0: free
} g_cpu_views;
bool cpu_tex_view(FbDev* self, const pipe::Texture& t, uint32_t level, pipe::TexelView& v) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (!(t.driver_layout || t.driver_zs) || t.samples > 1 || level >= (t.levels ? t.levels : 1u) || (t.driver_zs && level)) return false;
    const Layout l = layout_of(d, t);
    const uint64_t start = t.mem.vram + (l.zs_pitch ? 0u : l.offset(level)), span = uint64_t{l.face_size(level)} * l.layers(level);
    if (start + span > self->vram_bytes) return false;
    if (depth_fmt(t.fmt)) {
        const bool resolve = d->pipe->zmask_live && zs_overlaps(d->pipe->zmask_zs, start, span);
        hyperz_cpu(d, start, span, true);
        if (resolve) r300_hw_wait_idle(self);
    }
    v.off = start, v.slice = l.face_size(level), v.pitch = l.pitch(level), v.fmt = t.fmt;
    v.width = Layout::dim(t.width, level), v.height = Layout::dim(t.height, level), v.texel = nullptr;
    v.codec = t.fmt == PipeFmt::kZ24UnormS8Uint ? &kZ24S8Codec : nullptr; // the card's words, stencil in the LSBs
    if (!l.macro(level)) return true;
    CpuViews& c = g_cpu_views;
    const uint32_t lo = static_cast<uint32_t>(start), hi = static_cast<uint32_t>(start + span - 1u);
    uint32_t free = 0;
    for (uint32_t i = kSurfaces; i-- > kCpuSurface + 1u;) {
        if (c.lower[i] == lo && c.upper[i] == hi) return true;
        if (c.upper[i] && c.lower[i] <= hi && lo <= c.upper[i]) return false; // the surfaces must not overlap
        if (!c.upper[i]) free = i;
    }
    if (!free) return false;
    const uintptr_t s = kSurfStride * free;
    w32(d, kRegSurfaceLower0 + s, lo), w32(d, kRegSurfaceUpper0 + s, hi);
    w32(d, kRegSurfaceInfo0 + s, kSurfMacro | (l.tiled_micro(level) ? kSurfMicro : 0u) | l.pitch(level) / 8u);
    c.lower[free] = lo, c.upper[free] = hi;
    return true;
}
void cpu_views_end(FbDev* self) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    r300_mb();
    for (uint32_t i = kCpuSurface + 1u; i < kSurfaces; ++i) {
        if (!g_cpu_views.upper[i]) continue;
        (void)r32(d, kRegSurfaceInfo0 + kSurfStride * i); // the writes are through
        w32(d, kRegSurfaceInfo0 + kSurfStride * i, 0u);
        g_cpu_views.lower[i] = g_cpu_views.upper[i] = 0;
    }
    d->pipe->valid = false; // the texture cache forgets what the CPU wrote to targets in place
}

void pipe_caps(FbDev* self, abi::PipeCaps& c) {
    const auto* d = reinterpret_cast<const R300Dev*>(self);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatTexCube | abi::kPipeFeatCubeFaces | abi::kPipeFeatTexCompressed | abi::kPipeFeatTex3d;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    if (self->pipe_draw) {
        // the fragment programs without flow control; depth compare in the program
        // sRGB textures through TX_FORMAT1.GAMMA; no sRGB targets: US_OUT_FMT has C4_10_GAMMA only, no linear blending
    c.features |= abi::kPipeFeatShadow | abi::kPipeFeatSrgb | (d->chip->vert_fpus ? abi::kPipeFeatVertexHw : 0u);
        if (d->is_r500) c.features |= abi::kPipeFeatTexRgtc; // ATI1N and ATI2N, unsigned and signed
        c.level = c.hw_level = static_cast<uint32_t>(abi::PipeLevel::kSm2);
        const us::Limits& l = d->is_r500 ? us::kR500Limits : us::kR300Limits;
        c.max_tex_size = c.max_cube_size = c.max_tex3d_size = max_dim(d), c.max_fs_units = kTexUnits, c.max_targets = kTargets;
        c.max_attribs = pipe::kMaxAttribs, c.max_varyings = kRsSlots, c.max_cbuf_vec4s = l.consts;
        c.max_fs_insts = l.alu, c.max_temps = l.temps, c.max_vs_insts = 4096;
        c.max_point_size = c.max_line_width = fm::bits(64.0f);
        c.samples_bits = 32;
        c.sample_counts = 1u | 2u | 4u; // NUM_AA_SUBSAMPLES 3 and 6 are no powers of two
        return;
    }
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed);
    c.max_tex_size = c.max_cube_size = c.max_tex3d_size = max_dim(d), c.max_fs_units = kUnits, c.max_targets = 1, c.max_attribs = pipe::kMaxAttribs;
    c.max_point_size = c.max_line_width = fm::bits(64.0f);
    c.samples_bits = 32;
    c.env_ops = 0xff;
    c.blend_src = 0x7fff, c.blend_dst = 0x3fff, c.blend_eqs = 0x1f;
    c.stencil_ops = 0xff;
    c.tex_wraps = 0x3f;
    c.fixed_flags = abi::kPipeFixedCrossbar | abi::kPipeFixedSepAlpha | abi::kPipeFixedLogicOp | abi::kPipeFixedColorMask | abi::kPipeFixedRect |
                    abi::kPipeFixedTwoStencil;
}

// A freed BO takes the RAMs' description of it along
void vram_free(FbDev* self, uint64_t at, uint64_t bytes) {
    R300Pipe& g = *reinterpret_cast<R300Dev*>(self)->pipe;
    if (zs_overlaps(g.zmask_zs, at, bytes)) g.zmask_live = false, g.zmask_zs = {};
    if (zs_overlaps(g.hiz_zs, at, bytes)) g.hiz_live = false, g.hiz_zs = {};
}

bool hw_set(FbDev* self, const char* key, size_t len, uint32_t value) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (len == 6 && !__builtin_memcmp(key, "fbufxy", 6)) return d->pipe->fbuf_xy = value != 0, true;
    if (len == 7 && !__builtin_memcmp(key, "npotmip", 7)) return d->pipe->npot_mips = value != 0, true;
    if (len != 6 || __builtin_memcmp(key, "hyperz", 6)) return false;
    zmask_resolve(d);
    d->pipe->hiz_live = false, d->pipe->hyperz = value != 0;
    return true;
}

uint32_t pipe_fmt_caps(FbDev* self, PipeFmt f) {
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u;
    if (sampled_fmt(f, reinterpret_cast<const R300Dev*>(self)->is_r500)) c |= abi::kFmtCapFilter | (pipe::fmt_texture_by_caps(f) ? abi::kFmtCapTexture : 0u);
    if (target_fmt(f, reinterpret_cast<const R300Dev*>(self)->is_r500))
        c |= abi::kFmtCapRender | (f != PipeFmt::kR32G32B32A32Float ? abi::kFmtCapBlend : 0u) | (pipe::fmt_info(f).bytes == 4u ? abi::kFmtCapMultisample : 0u);
    return depth_fmt(f) ? c | abi::kFmtCapRender | abi::kFmtCapMultisample : c;
}

} // namespace

// The 3D hooks, once the CP runs: the engine takes no 3D work from the registers (r5xx 10.1.14)
bool r300_init_pipe(R300Dev* d) {
    if (!d->cp_enabled) return false;
    g_pipe = R300Pipe{};
    d->pipe = &g_pipe;
    // state no draw changes (Mesa r300_context.c:317-375)
    r300_emit_reg(d, kRegVapPvsVtxTimeout, 0xffffu);
    const uint32_t one = fm::bits(1.0f);
    for (uint32_t i = 0; i < 4; ++i) r300_emit_reg(d, kRegVapGbVertClipAdj + i * 4u, one);
    r300_emit_reg(d, kRegVapPscSgnNormCntl, 0xaaaaaaaau);
    if (d->is_r500) r300_emit_reg(d, kRegVapTexToColorCntl, 0u);
    const uint32_t fpus = d->chip->vert_fpus ? d->chip->vert_fpus : 2u;
    r300_emit_reg(d, kRegVapCntl, vap_cntl(10, 5, fpus, 5)); // UNVERIFIED for TCL bypass: Mesa r300_context.c:334-337
    r300_emit_reg(d, kRegVapCntlStatus, kVapPvsBypass);
    r300_emit_reg(d, kRegVapVteCntl, kVteXyFmt | kVteZFmt);
    r300_emit_reg(d, kRegVapClipCntl, kVapClipDisable);
    r300_emit_reg(d, kRegGbSelect, 0u);
    r300_emit_reg(d, kRegFgFogBlend, 0u);
    r300_emit_reg(d, kRegFgDepthSrc, 0u);
    r300_emit_reg(d, kRegGaOffset, 0u);
    r300_emit_reg(d, kRegGaColorControl, kGouraud);
    r300_emit_reg(d, kRegSuTexWrap, 0u);
    r300_emit_reg(d, kRegSuDepthScale, 0x4b7fffffu); // 16777215.0f
    r300_emit_reg(d, kRegSuDepthOffset, 0u);
    r300_emit_reg(d, kRegSuCullMode, 0u);
    r300_emit_reg(d, kRegSuPolyOffsetEnable, 0u);
    r300_emit_reg(d, kRegScEdgeRule, kEdgeRules);
    r300_emit_reg(d, kRegScHyperzEn, 0u);
    r300_emit_reg(d, kRegScClipRule, 0xffffu);
    r300_emit_reg(d, kRegScScreenDoor, 0xffffffu);
    r300_emit_reg(d, kRegRb3dCctl, 0u);
    r300_emit_reg(d, kRegRb3dDitherCtl, kDitherRound);
    r300_emit_reg(d, kRegRb3dAaresolveCtl, 0u);
    r300_emit_reg(d, kRegZbBwCntl, 0u);
    r300_emit_reg(d, kRegZbZmaskOffset, 0u);
    r300_emit_reg(d, kRegZbHizOffset, 0u);
    r300_emit_reg(d, kRegZbZtop, 0u);
    r300_emit_reg(d, kRegUsWFmt, 0u);
    (void)r300_cp_flush(d);
    FbDev& b = d->base;
    b.pipe_caps = pipe_caps, b.pipe_fmt_caps = pipe_fmt_caps;
    b.pipe_tex_size = pipe_tex_size, b.pipe_tex_write = pipe_tex_write, b.pipe_tex_read = pipe_tex_read;
    b.pipe_zs_size = pipe_zs_size;
    b.pipe_clear = pipe_clear, b.pipe_blit = pipe_blit, b.pipe_blit_region = pipe_blit_region, b.draw_tris = draw_tris;
    b.hw_vram_free = vram_free, b.hw_set = hw_set;
    b.pipe_query_create = query_create, b.pipe_query_destroy = query_destroy, b.pipe_query_begin = query_begin;
    b.pipe_query_end = query_end, b.pipe_query_result = query_result;
    r300_init_programmable(d);
    b.color_layout = color_layout, b.color_show = color_show, b.color_cpu_begin = color_cpu_begin, b.color_cpu_end = color_cpu_end;
    b.cpu_tex_view = cpu_tex_view, b.cpu_views_end = cpu_views_end, b.sw_layouts = true; // derivatives of the R3xx/R4xx in software
    b.tnl_coord_min = -1024.0f, b.tnl_coord_max = 4096.0f; // UNVERIFIED: the SC range around its offset of 1440
    return true;
}

} // namespace fb::r300
