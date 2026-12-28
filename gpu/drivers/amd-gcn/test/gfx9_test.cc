// Exercise the GFX9 wave64 compiler with libGL's fixed-function programs.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-gcn/renoir_texture.h"
#include "drivers/amd-gcn/renoir_layout.h"
#include "gl/gl_glsl_int.h"

#include <cassert>
#include <cstdio>

namespace {
using namespace fb::gcn;
namespace S = gpu::shader;
namespace G = gpu::shader::glsl;

namespace L = fb::rdna::renoir_layout;
// The metadata arrays round each axis separately, then pad the allocation.
static_assert(L::htile_bytes(1920, 1080) == 160 * 1024);
static_assert(L::htile_bytes(512, 1024) == 32768 && L::htile_bytes(513, 1024) == 65536);
static_assert(L::htile_bytes(2048, 257) == 65536);
static_assert(L::htile_bytes(3840, 2160) == 576 * 1024);
static_assert(L::color(1920, 1080).bytes() == 7680 * 1152 + 65536);
static_assert(L::color(2048, 2048).dcc == 65536 && L::color(2049, 2048).dcc == 131072);
static_assert(L::color(3840, 2160).dcc == 192 * 1024);
static_assert(L::color(1366, 768).pitch == 1408 * 4);
static_assert(L::color(513, 257).pixels == 640 * 384 * 4);
static_assert(L::display(1600, 900, 6400) && L::color(1600, 900).pitch == 6656);
static_assert(!L::display(1366, 768, 5464) && !L::display(1280, 720, 256));
static_assert(!L::htile_bytes(0, 1) && !L::color(1, 0).bytes());
static_assert(!L::htile_bytes(8193, 1) && !L::color(1, ~0u).bytes());

unsigned vm_waits(const GcnShaderProg& code) {
    unsigned n = 0;
    for (uint32_t word : code.code) n += word == 0xbf8c0f70u; // s_waitcnt vmcnt(0)
    return n;
}

void check(const S::Module& ir, unsigned units, bool kill) {
    GcnShaderProg code;
    GcnPipeShader info;
    assert(gcn_compile_pipe_shader(GcnGen::kGfx9, ir, code, info));
    assert(code.count && code.code[code.count - 1] == 0xbf810000);
    assert(info.num_sgprs && !(info.num_sgprs & 15) && info.num_vgprs && !(info.num_vgprs & 3));
    assert(!info.scratch_lane_bytes);
    if (ir.stage == S::Stage::kVertex) {
        assert(info.attrib_mask && info.uses_instance_id);
    } else {
        assert(info.tex_mask == (1u << units) - 1 && info.uses_kill == kill);
        if (units == 2) assert(vm_waits(code) == 1);
    }
    for (uint32_t w : code.code)
        std::printf("0x%02x 0x%02x 0x%02x 0x%02x\n", w & 255, w >> 8 & 255, w >> 16 & 255, w >> 24);
}

// Vertex colour, modulated texture, alpha-tested sprites and base texture with a lightmap.
void fixed(unsigned units, bool kill = false) {
    glint::FfKey key;
    for (unsigned i = 0; i < units; ++i) {
        glint::FfUnitKey u{};
        u.target = glint::kTgt2D;
        u.mode = GL_MODULATE;
        u.base = GL_RGBA;
        assert(key.unit.push(u));
    }
    if (kill) key.state = (5ull << glint::kFfAlphaShift) | (8ull << glint::kFfAlphaBitsShift);
    gpu::Vec<char> vs, fs;
    glint::build_ff_sources(key, vs, fs);
    G::Shader v, f;
    G::Options options;
    options.max_version = 130;
    G::Program program;
    assert(G::compile(S::Stage::kVertex, vs.data(), vs.size(), options, v));
    assert(G::compile(S::Stage::kFragment, fs.data(), fs.size(), options, f));
    assert(G::link(v, f, nullptr, 0, program));
    check(program.vs, units, kill);
    check(program.fs, units, kill);
}
// The first sample supplies the second address. Both waits must remain.
void dependent() {
    constexpr char vs[] = "#version 130\nin vec4 pos; out vec2 uv; void main(){gl_Position=pos; uv=pos.xy;}";
    constexpr char fs[] = "#version 130\nin vec2 uv; uniform sampler2D t, u; out vec4 color;"
                          "void main(){color=texture(u, texture(t,uv).xy);}";
    G::Shader v, f;
    G::Options options;
    options.max_version = 130;
    G::Program program;
    assert(G::compile(S::Stage::kVertex, vs, sizeof(vs) - 1, options, v));
    assert(G::compile(S::Stage::kFragment, fs, sizeof(fs) - 1, options, f));
    assert(G::link(v, f, nullptr, 0, program));
    GcnShaderProg code;
    GcnPipeShader info;
    assert(gcn_compile_pipe_shader(GcnGen::kGfx9, program.fs, code, info));
    assert(vm_waits(code) == 2);
}

void texture() {
    using fb::rdna::renoir_texture;
    fb::FbDev b;
    fb::rdna::renoir_texture_attach(b);
    static uint32_t pixels[512 * 128 / 4 + 1];
    b.pixels = pixels;
    b.vram_bytes = sizeof(pixels) - 1;
    gpu::pipe::TexBinding tb;
    auto& t = tb.tex;
    t.fmt = gpu::pipe::PipeFmt::kR8G8B8A8Unorm;
    t.width = 95;
    t.height = 64;
    t.mem = {4, 512 * 64};
    t.row_align = b.pipe_tex_row_align;
    uint32_t d[12];
    constexpr uint64_t mc = 0xabcdef123400ull;
    assert(!b.pipe_tex_size(&b, t));
    assert(renoir_texture(tb, mc, d));
    assert(d[0] == 0xcdef1234 && d[1] == 0xa000ab && d[2] == (94 | 63 << 14 | 4 << 28));
    assert(d[3] == 0x90000fac && d[4] == 127 << 13 && !d[5]);
    assert(d[8] == 0x80000000 && d[10] == 0xc0100000);
    assert(!renoir_texture(tb, mc + 1, nullptr));
    t.width = 128;
    t.levels = 8;
    assert(!renoir_texture(tb, mc, nullptr));
    tb.samp.mip = abi::PipeMipFilter::kNone;
    assert(renoir_texture(tb, mc, nullptr));
    tb.samp.mip = abi::PipeMipFilter::kLinear;
    t.driver_layout = true;
    t.mem.size = b.pipe_tex_size(&b, t);
    assert(t.mem.size == 512 * 128);
    assert(renoir_texture(tb, mc, d));
    assert(d[3] == 0x90070fac && d[4] == 127 << 13 && d[5] == 7 << 28 && d[10] == 0xc8100000);
    t.height = 32;
    t.max_level = 4;
    assert(renoir_texture(tb, mc, d));
    assert(d[3] == 0x90040fac && d[4] == 64 << 13 && d[5] == 7 << 28);
    t.height = 64;
    --t.mem.size;
    assert(!renoir_texture(tb, mc, nullptr));
    ++t.mem.size;
    uint32_t src[] = {1, 2, 3, 4}, dst[4] = {};
    assert(!b.pipe_tex_write(&b, t, 1, 0, 3, 4, 2, 2, src));
    b.vram_bytes = sizeof(pixels);
    b.vram_heap_start = 4096;
    b.vram_low_end = 1024;
    assert(!b.pipe_tex_write(&b, t, 1, 0, 3, 4, 2, 2, src));
    b.vram_heap_start = 4;
    assert(b.pipe_tex_write(&b, t, 1, 0, 3, 4, 2, 2, src));
    assert(pixels[1 + (64 + 4) * 128 + 3] == 1 && pixels[1 + (64 + 5) * 128 + 4] == 4);
    assert(b.pipe_tex_read(&b, t, 1, 0, 3, 4, 2, 2, dst));
    assert(!__builtin_memcmp(src, dst, sizeof(src)));
    assert(!b.pipe_tex_read(&b, t, 7, 0, 0, 0, 2, 1, dst));
}
} // namespace

int main() {
    texture();
    dependent();
    fixed(0);
    fixed(1);
    fixed(1, true);
    fixed(2);
}
