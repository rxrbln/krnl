// Software pipeline backend binding for gpu-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gpu-srv/pipe_srv.h"
#include "core/util/sw_pipe.h"

namespace gpusrv {
namespace {

void* shader_create(const gpu::shader::Module& ir) { return gpu::sw::sw_shader_create(ir); }
void shader_destroy(void* sh) { gpu::sw::sw_shader_destroy(static_cast<gpu::pipe::Shader*>(sh)); }
bool draw(uint8_t* base, uint64_t size, const gpu::pipe::State& st, const gpu::pipe::Draw& d, uint64_t* samples,
          gpu::pipe::PrimCount* prims) {
    return gpu::sw::sw_pipe_draw(base, size, st, d, samples, prims, raster_progress);
}
bool clear(uint8_t* base, uint64_t size, const gpu::pipe::State& st, const gpu::pipe::Clear& c) {
    return gpu::sw::sw_pipe_clear(base, size, st, c);
}
bool blit(uint8_t* base, uint64_t size, const gpu::pipe::Surface& dst, const gpu::pipe::Rect& dr,
          const gpu::pipe::Surface& src, const gpu::pipe::Rect& sr, abi::PipeFilter filter) {
    return gpu::sw::sw_pipe_blit(base, size, dst, dr, src, sr, filter);
}

bool blit_region(uint8_t* base, uint64_t size, const gpu::pipe::Surface& dst, const gpu::pipe::Surface& src,
                 const gpu::pipe::Blit& b) {
    return gpu::sw::sw_pipe_blit_region(base, size, dst, src, b);
}

bool dispatch(uint8_t* base, uint64_t size, const gpu::pipe::State& st, const gpu::pipe::Dispatch& d) {
    return gpu::sw::sw_pipe_dispatch(base, size, st, d);
}

} // namespace

constinit const SwBackend g_sw_backend{gpu::sw::sw_pipe_caps, shader_create, shader_destroy, draw, clear, blit,
                                       blit_region, dispatch, gpu::sw::sw_pipe_fmt_caps};

} // namespace gpusrv
