// amd-r300: what the fixed-function and the programmable draws share: the card's draw state, targets, HyperZ, the
// fragment program's registers and the emission of state and triangles
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/amd-r300/r300_internal.h"
#include "drivers/amd-r300/r300_state.h"
#include "core/util/fallback_geom.h"

namespace fb::r300 {

// Dwords of a pipe in the zmask or HiZ RAM a depth buffer takes, its pitch in pixels there
struct ZRam {
    uint32_t dwords = 0, pitch = 0;
    bool big = false; // zmask tiles of 8x8 pixels
};

// A kSamplesPassed query: the counts of its closed intervals, those the CPU has added up
struct ZpassQuery {
    uint64_t total = 0;
    uint32_t resets = 0; // R300Dev::cp_reset_count when it began
    bool lost = false;
};
// An interval's counts in the slots of the reserved VRAM, one per pipe
struct ZpassRun {
    ZpassQuery* q;
    uint32_t slot, pipes;
};

// What the card has of the draw state and the fragment program
struct R300Pipe {
    Regs has;
    bool valid = false;
    us::Program prog;
    us::R300Code r300_code;
    gpu::Vec<uint32_t> words, upload, loaded; // R500 instruction words; packets of the program, those the card has
    // HyperZ: one zmask RAM and one HiZ RAM, each for one depth buffer
    bool hyperz = true; // `set hyperz 0`: depth buffers without fast clears, compression and HiZ
    bool npot_mips = true; // `set npotmip 0`: NPOT textures with levels in software (UNVERIFIED: the padded layout)
    bool fbuf_xy = true; // `set fbufxy 0`: gl_FragCoord.xy of R500 points and lines on the CPU, not the RS (UNVERIFIED)
    pipe::Surface zmask_zs, hiz_zs;
    ZRam zmask, hiz;
    uint32_t zmask_clear = 0; // ZB_DEPTHCLEARVALUE of cleared tiles
    bool zmask_live = false, hiz_live = false;
    uint8_t hiz_dir = 0; // 0: not chosen yet, 1: HiZ holds maxima (LESS, LEQUAL), 2: minima (GREATER, GEQUAL)
    // programmable draws: the vertices of the CPU's vertex stage, and those sent in window space
    fallback::Output fallback;
    gpu::Vec<uint32_t> verts; // window space vertices of a draw
    // runs of verts: first vertex << 6 | ER_TRI << 2 | 0 facing from the SU, 1 front, 2 back (outlines, vertices)
    gpu::Vec<uint32_t> faces;
    // vertex shaders on the card: packets of the PVS code and constants, those the card has; indices of a draw
    gpu::Vec<uint32_t> pvs_code, pvs_code_loaded, pvs_const, pvs_const_loaded, indices, tris;
    gpu::Vec<uint32_t> linear; // VS outputs of noperspective inputs
    uint32_t poly_stipple[32] = {}; // the patterns in the reserved VRAM
    uint16_t line_stipple = 0;
    bool poly_stipple_valid = false, line_stipple_valid = false;
    uint32_t attr_used = 0; // vectors of the constant attributes taken in the reserved VRAM
    uint32_t shader_ids = 0;
    // occlusion queries: the open one, whether the card counts for it since ZB_ZPASS_DATA was reset, intervals not added up
    ZpassQuery* query = nullptr;
    bool zpass_live = false;
    gpu::Vec<ZpassRun> zpass_runs;
    uint32_t zpass_next = 0; // slot
};

struct Target {
    uint32_t off = 0, pitch = 0; // bytes into video memory, of a row
    bool macro = false, micro = false;
};

constexpr uint32_t kChunkDwords = 4096;

inline uint32_t max_dim(const R300Dev* d) { return d->is_r500 ? 4096u : 2048u; }
inline bool rv350_mode(const R300Dev* d) { return d->chip->family != R300Family::kR300; }
inline bool r400_up(const R300Dev* d) { return d->gen != R300Gen::kR300; }

bool target_of(const R300Dev* d, const pipe::Surface& s, Target& t);
bool target_regs(const R300Dev* d, const pipe::Surface* color, uint32_t n, const pipe::Surface& zs, Regs& r);
void ms_pos(uint32_t n, Regs& r);
void scissor_regs(const R300Dev* d, const pipe::Rect& c, Regs& r);
void bypass_regs(const R300Dev* d, Regs& r);
// Registers of the program p, its code and constants to R300Pipe::upload
bool program_regs(R300Dev* d, const us::Program& p, Regs& r);
// Blending, masks, depth, stencil, the facing and with st.ff the alpha test; faces: the primitives have a facing
// (polygons), else they take the stencil state of the front, or with back of the back
void fragment_regs(const R300Dev* d, const pipe::State& st, bool color, Regs& r, bool faces = true, bool back = false);
// The stencil state of one face for primitives the SU gives no facing of their own (outlines and vertices of polygons)
void face_stencil(const pipe::State& st, Regs& r, bool back);
// Two-sided stencil with a reference or masks of each face on the R300/R400, which have one ZB_STENCILREFMASK: refs of the
// front and back faces for runs of triangles of one facing in the order of the draw; false: the state of r for all
bool face_refs(const R300Dev* d, const pipe::State& st, const Regs& r, uint32_t* refs);
struct Xy {
    float x, y;
};
// The runs of one facing of n triangle vertices, xy(i) their window positions: run(first, count, back); the facing of
// the SU with FACE from kPipeRsFrontCcw, zero area front (UNVERIFIED: the SU's cross product of snapped positions)
template <typename Pos, typename Run> void face_runs(const pipe::State& st, uint32_t n, Pos&& xy, Run&& run) {
    const bool ccw = st.rs.flags & abi::kPipeRsFrontCcw;
    uint32_t at = 0;
    bool cur = false;
    for (uint32_t i = 0; i + 2u < n; i += 3) {
        const Xy a = xy(i), b = xy(i + 1u), c = xy(i + 2u);
        const float area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        const bool back = area != 0.0f && (area > 0.0f) == ccw;
        if (i && back != cur) run(at, i - at, cur), at = i;
        cur = back;
    }
    if (n) run(at, n - at, cur);
}
// count: the draw adds its samples to the open query (State::count_samples)
void send_state(R300Dev* d, const Regs& to, bool count = false);
void hyperz_begin(R300Dev* d, const pipe::Surface& zs);
void hyperz_texture(R300Dev* d, const pipe::Texture& t);
void hyperz_regs(const R300Dev* d, const pipe::Surface& zs, Regs& r);
void hiz_draw(R300Dev* d, const pipe::State& st, Regs& r);

// Triangles of n vertices from put(i, word), in packets of whole triangles
template <typename Put> void send_tris(R300Dev* d, uint32_t vsize, uint32_t n, Put&& put) {
    const uint32_t per = (kChunkDwords - 1u) / vsize / 3u * 3u;
    for (uint32_t at = 0; at < n; at += per) {
        const uint32_t k = n - at < per ? n - at : per;
        r300_cp_reserve(d, 2u + k * vsize);
        r300_cp_push(d, pm4_type3(kPm4DrawImmd2, 1u + k * vsize));
        r300_cp_push(d, kVfTriList | kVfWalkData | k << 16);
        auto word = [d](uint32_t v) { r300_cp_push(d, v); };
        for (uint32_t i = 0; i < k; ++i) put(at + i, word);
    }
    d->cp_3d_dirty = true;
}

// Programmable draws (r300_draw.cc)
void r300_init_programmable(R300Dev* d);

} // namespace fb::r300
