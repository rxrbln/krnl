// Kaby Lake AVC encoding over VCS
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen8.h"
#include "avc_pak.h"
#include "vcs.h"

namespace fb::gen8 {
int32_t encode_avc(void* opaque, const gpu::video::EncodeJob& job, uint32_t& written) {
    auto& d = *static_cast<Device*>(opaque);
    if (!d.vcs || !d.vcs->ok || d.hw_lost) return abi::kErrIo;
    const pak::Layout l(job);
    Mem mem;
    if (!sysmem_alloc(d, mem, l.bytes)) return abi::kErrNoMem;
    if (mem.gtt > UINT32_MAX - l.bytes) {
        sysmem_free(d, mem);
        return abi::kErrNoMem;
    }
    l.prepare(mem.cpu, job);
    pak::Batch batch{reinterpret_cast<uint32_t*>(mem.cpu + l.batch)};
    batch.build(l, job, mem.gtt);
    wmb();
    uint32_t fence = 0;
    if (!vcs_submit(d, mem.gtt + l.batch, fence)) {
        sysmem_free(d, mem);
        return abi::kErrIo;
    }
    // Keep mappings quarantined if hardware ownership is uncertain.
    if (!engine_wait(*d.vcs, fence) || vcs_poll(d, fence)) return abi::kErrIo;
    const int32_t rc = l.finish(mem.cpu, job, written);
    sysmem_free(d, mem);
    return rc;
}
} // namespace fb::gen8
