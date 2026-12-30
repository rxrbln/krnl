// Host checks of graphics descriptors and wave32 shader variants.
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "drivers/amd-rdna/rdna_graphics_cg.h"
#include "drivers/amd-rdna/rdna_isa.h"

#include <cassert>
#include <cstdio>
#include <initializer_list>

namespace {
using namespace fb::rdna;

void descriptors(Isa target) {
    uint32_t v[4];
    constexpr uint64_t base = 0xa5'12345600ull;
    assert(vertex_descriptor(target, base, 9, v));
    assert(v[0] == 0x12345600 && v[1] == 0xa5 && v[2] == 288 && v[3] == raw_buffer_control(target));
    assert(!vertex_descriptor(target, base + 1, 1, v));
    assert(!vertex_descriptor(target, base, 0, v));
    assert(!vertex_descriptor(target, base, 1u << 27, v));
    assert(!vertex_descriptor(target, (1ull << 48) - 32, 2, v));

    gpu::pipe::TexBinding binding;
    auto& t = binding.tex;
    auto& s = binding.samp;
    t.fmt = abi::PipeFmt::kR8G8B8A8Unorm;
    t.width = 70;
    t.height = 5;
    t.pitch = 300;
    t.mem.size = 4 * 300 + 280;
    s.mag = s.min = abi::PipeFilter::kNearest;
    s.wrap[1] = abi::PipeWrap::kClampToEdge;
    uint32_t desc[12];
    constexpr uint64_t image = 0x17a5'12345600ull;
    assert(sample_pitch(64) == 256 && sample_pitch(70) == 512 && sample_pitch(16385) == 0);
    assert(sample_descriptor(target, image, binding, desc));
    // IMG_FORMAT_8_8_8_8_UNORM is 56 on GFX10.x and 42 on GFX11/GFX12, which have no RESOURCE_LEVEL.
    const bool gfx11 = is_gfx11_plus(target);
    assert(desc[0] == 0xa5123456 && desc[1] == (gfx11 ? 0x42a00017u : 0x43800017u));
    assert(desc[2] == (gfx11 ? 0x00010011u : 0x80010011u));
    assert(desc[3] == 0x90000fac && desc[4] == 0 && desc[5] == 0x400000);
    assert(desc[8] == 0x08000010 && desc[10] == 0);
    assert(!sample_descriptor(target, image + 128, binding, desc));
    assert(!sample_descriptor(target, (1ull << 48) - 256, binding, desc));
    --t.mem.size;
    assert(!sample_supported(target, binding));
    ++t.mem.size;
    t.fmt = abi::PipeFmt::kB8G8R8A8Unorm;
    s.min = abi::PipeFilter::kLinear;
    assert(!sample_supported(target, binding));
    s.mag = abi::PipeFilter::kLinear;
    t.swizzle[3] = abi::kPipeSwz1;
    assert(sample_descriptor(target, image, binding, desc));
    assert(desc[3] == 0x9000032e && desc[8] == 0x10 && desc[10] == 0x500000);
    s.wrap[0] = abi::PipeWrap::kClampToBorder;
    assert(!sample_supported(target, binding));
    s.wrap[0] = abi::PipeWrap::kRepeat;
    t.levels = 2;
    assert(!sample_supported(target, binding));
    s.mip = abi::PipeMipFilter::kNone;
    assert(sample_supported(target, binding));
    t.base_level = 1;
    assert(!sample_supported(target, binding));
    t.base_level = 0;
    s.mip = abi::PipeMipFilter::kLinear;
    t.max_level = 0;
    assert(sample_supported(target, binding));
    t.levels = 1;
}

void output(const gpu::Vec<uint32_t>& code) {
    for (uint32_t w : code)
        std::printf("%02x%02x%02x%02x", w & 255, w >> 8 & 255, w >> 16 & 255, w >> 24);
    std::puts("");
}
} // namespace

int main() {
    for (Isa target : {Isa::kGfx101, Isa::kGfx103, Isa::kGfx11, Isa::kGfx12}) {
        descriptors(target);
        GraphicsShaders shaders;
        assert(compile_graphics(target, false, shaders));
        output(shaders.vs);
        output(shaders.ps);
        assert(compile_graphics(target, true, shaders));
        output(shaders.ps);
        assert(compile_sample_graphics(target, shaders));
        output(shaders.ps);
        shaders = {};
        isa::Encoder encoder{target, shaders.ps};
        emit_sample_2d_lz(encoder, 4, 12, 16, 24);
        output(shaders.ps);
        emit_sample_2d_lz(encoder, 4, 12, 17, 24);
        assert(!encoder.ok);
    }
}
