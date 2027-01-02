// Intel Y-tiled NV12/P010 presentation through the compute pipeline
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "avc_layout.h"
#include "core/mem.h"
#include "video_output.h"

namespace fb::INTEL_NS {
bool video_shader(gpu::shader::Module& m, gpu::video::Format format) {
    using namespace gpu::shader;
    using gpu::video::nv12::Builder;
    return Builder{m}.build(format, [](Builder& builder, Src x, Src y, Src stride) {
        auto mask = [&](Src a, uint32_t bits) { return builder.op(Op::kAnd, a, builder.imm(bits)); };
        const Src tile_row = builder.op(Op::kIMul, mask(y, ~31u), stride);
        const Src column = builder.op(Op::kShl, mask(x, ~15u), builder.imm(5));
        const Src row = builder.op(Op::kShl, mask(y, 31), builder.imm(4));
        return builder.op(Op::kIAdd, builder.op(Op::kIAdd, tile_row, column), builder.op(Op::kIAdd, row, mask(x, 15)));
    });
}

bool video_present(Device& d, HwShader*& cs, bool& reading, uint64_t src, gpu::video::Output out,
                   const gpu::video::FrameInfo& layout, const gpu::video::FrameInfo& h) {
    namespace nv = gpu::video::nv12;
    nv::Params params{};
    if (!d.r3d || !d.r3d->ok || !d.rcs || !d.rcs->ok || (out.gpu & 3) ||
        !nv::setup(params, out.width, out.height, out.pitch, h.visible_width, h.visible_height,
                   intel::avc::pitch(layout), intel::avc::uv_offset(layout), h.matrix, h.full_range, h.native())) return false;
    const gpu::pipe::Mem dst{out.gpu, uint64_t{out.height - 1} * out.pitch + 4 * out.width};
    if (dst.size > UINT32_MAX || !pool_has(d, dst.vram, dst.size)) return false;
    if (!cs) {
        gpu::shader::Module m;
        if (!video_shader(m, h.native()) || !gpu::shader::validate(m) || !(cs = shader_create(d, m, {}))) return false;
    }
    if (!before_gpu_write(d, dst) || !scratch_grow(d, kScratchCs, cs->prog.scratch)) return false;
    auto* s = gpu::make<ComputeSetup>();
    if (!s) return false;
    s->cs = cs;
    s->local_size[0] = nv::threads;
    s->groups[0] = (out.width + nv::threads - 1) / nv::threads;
    s->groups[1] = out.height;
    s->groups[2] = 1;
    auto& stage = s->stage;
    for (unsigned i = 0; i < 3; ++i) stage.driver[0][i] = s->groups[i];
    stage.cb[0] = {reinterpret_cast<const uint8_t*>(&params), 0, sizeof(params)};
    stage.buf[0] = {nullptr, pool_gtt(d) + dst.vram, uint32_t(dst.size)};
    stage.buf[1] = {nullptr, src, intel::avc::image(layout)};
    for (unsigned i = 0; i < 2; ++i) stage.driver[eu::kCsSizes][i] = stage.buf[i].bytes / 4;
    Batch b;
    const auto resets = d.rcs->reset_log.count();
    const bool ok = emit_compute(d, b, *s) && render_submit(d, b);
    gpu::destroy(s);
    // Receive returns a ready-to-present BO and the next VCS submission may
    // immediately recycle this surface, so finish the RCS reads before return.
    // Submission may fail to record a batch that is already on the ring.
    reading = !render_idle(d);
    if (reading || !ok || d.rcs->reset_log.count() != resets) return false;
    shadows_gpu_wrote(d, dst);
    return true;
}
} // namespace fb::INTEL_NS
