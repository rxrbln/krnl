// JIT entry points for architectures without a librivr backend: every lookup reports no native code
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/jit.h"
#include "core/util/sw_2d_jit.h"
#include "core/util/sw_pipe_rast_jit.h"

namespace gpu::shader::jit {

Compiled* compile(const Module&, const uint32_t*, const uint16_t*, const uint32_t*, uint32_t, uint32_t) { return nullptr; }
void destroy(Compiled*) {}
uint32_t state_regs(const Module&) { return 0; }
void run(const Compiled*, RunCtx*) {}

} // namespace gpu::shader::jit

namespace gpu::sw2d::jit {

SpanFn lookup_or_compile(abi::CompOp, abi::Fmt2d, abi::Fmt2d, abi::Fmt2d, uint16_t) { return nullptr; }
FillRowFn lookup_fill(uint8_t) { return nullptr; }
CopyRowFn lookup_copy() { return nullptr; }
HLerpFn lookup_hlerp(bool, bool) { return nullptr; }
VBlendFn lookup_vblend(abi::CompOp, bool) { return nullptr; }

} // namespace gpu::sw2d::jit

namespace gpu::sw::detail::jit_rop {

RtFn lookup_rt(PipeFmt, const pipe::Blend&, bool) { return nullptr; }
RtGroupFn lookup_rt_group(PipeFmt, const pipe::Blend&, bool) { return nullptr; }
DsFn lookup_ds(PipeFmt, PipeCompare, bool) { return nullptr; }
InterpFn lookup_interp(uint32_t, uint32_t, bool) { return nullptr; }
Tex2dFn lookup_tex2d(PipeFmt, bool, abi::PipeWrap, abi::PipeWrap, bool) { return nullptr; }
VFetchFn lookup_vfetch(PipeFmt) { return nullptr; }

} // namespace gpu::sw::detail::jit_rop
