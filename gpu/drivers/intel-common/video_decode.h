// Intel AVC decode sessions, reordered surface ownership and NV12 output
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/mem.h"
#include "video/decode.h"
#include "video/encode.h"
#ifdef INTEL_XE
#include "drivers/intel-xe/avc_packets.h"
#else
#include "video_output.h"
#ifdef INTEL_GEN6
#include "drivers/intel-gen6/avc_packets.h"
#else
#include "drivers/intel-gen8/avc_packets.h"
#endif
#endif

namespace fb::INTEL_NS {
#ifndef INTEL_XE
int32_t encode_avc(void*, const gpu::video::EncodeJob&, uint32_t&);
#endif

namespace decode {
using namespace gpu::video;
constexpr unsigned depth = Session::capacity;
#ifdef INTEL_XE
using BufMem = VideoMem;
#else
using BufMem = Mem;
#endif
struct Stream {
    BufMem mem;
    uint32_t fence = 0;
    bool reading = false; // RCS may still be sampling a decode surface
    unsigned pending = depth;
    H264 state;

    // A backend may return immediately with a pending fence or wait in run().
    int32_t retire(Device& d);
    bool run(Device& d, uint32_t batch, unsigned slot);
    bool done(Device& d);

    // The decoder may reuse a reference surface before display order catches up.
    struct Frame {
        const uint8_t* tiled = nullptr;
        BufMem saved;
    } frames[depth];
    gpu::Vec<uint8_t> staging;
};
struct Video {
    Device* device;
#ifndef INTEL_XE
    HwShader* present = nullptr;
    Encoder encoder;
#endif
    Decoder decoder;
    Stream streams[Decoder::sessions];
};

inline void unpack(uint8_t* dst, const uint8_t* src, const H264& h) {
    // Y tiles are 128 x 32 bytes in eight 16-byte columns.
    for (unsigned plane = 0; plane < 2; ++plane) {
        const auto* start = src + (plane ? avc::uv_offset(h) : 0);
        for (unsigned y = 0; y < (h.visible_height >> plane); ++y) {
            const auto* row = start + (y & ~31u) * avc::pitch(h) + (y & 31) * 16;
            for (unsigned x = 0; x < h.visible_width; x += 16) {
                unsigned left = h.visible_width - x;
                __builtin_memcpy(dst + x, row + x * 32, left < 16 ? left : 16);
            }
            dst += h.visible_width;
        }
    }
}

inline int32_t submit(void* opaque, unsigned i, const AccessUnit& pic, const AccessUnit& prev,
                      const uint8_t* data, uint32_t) {
    auto& v = *static_cast<Video*>(opaque);
    auto& d = *v.device;
    auto& s = v.streams[i / depth];
    if (pic.codec != Codec::H264) return abi::kErrNotImpl;
#ifdef INTEL_XE
    if (!d.vcs || !d.vcs->ok || d.base.hw_lost) return abi::kErrIo;
#else
    if (!d.vcs || !d.vcs->ok || d.hw_lost) return abi::kErrIo;
#endif
    if (auto rc = s.retire(d)) return rc;
    const auto& h = pic.avc.state;
    const unsigned batch = avc::bytes(h);
    const bool fresh = !s.mem;
    if (fresh && !sysmem_alloc(d, s.mem, batch + 4096)) return abi::kErrNoMem;
    auto fail = [&](int32_t rc) {
        if (fresh) {
            if (s.done(d)) sysmem_free(d, s.mem);
            s = {};
        }
        return rc;
    };
    if (s.mem.size < batch + 4096 || s.mem.gtt > UINT32_MAX - batch ||
        !avc::build(reinterpret_cast<uint32_t*>(s.mem.cpu + batch), 1024, s.mem.gtt, pic.avc, prev.avc.state, data))
        return fail(abi::kErrNotImpl);
    const auto* surface = s.mem.cpu + avc::surface(h, h.slot);
    // Preserve only pictures whose DPB slot is being recycled before receive.
    for (auto& frame : s.frames) {
        if (frame.tiled != surface) continue;
        // Keep the same layout for the compute shader even on reordered frames.
        if (!frame.saved && !sysmem_alloc(d, frame.saved, avc::image(h))) return fail(abi::kErrNoMem);
        __builtin_memcpy(frame.saved.cpu, frame.tiled, avc::image(h));
        frame.tiled = nullptr;
    }
    auto* input = s.mem.cpu + avc::bitstream;
    __builtin_memcpy(input, data, pic.size);
    __builtin_memset(input + pic.size, 0, (-pic.size) & 63);
    wmb();
    if (!s.run(d, s.mem.gtt + batch, i % depth)) return fail(abi::kErrIo);
    s.frames[i % depth].tiled = surface;
    s.state = h;
    return 0;
}

inline int32_t complete(void* opaque, unsigned i, uint32_t, gpu::video::Output out, const FrameInfo& h) {
    auto& v = *static_cast<Video*>(opaque);
    auto& s = v.streams[i / depth];
    if (s.pending == i % depth) {
        if (auto rc = s.retire(*v.device)) return rc;
    }
    auto& frame = s.frames[i % depth];
    auto& d = *v.device;
    const auto* tiled = frame.tiled ? frame.tiled : frame.saved.cpu;
#ifndef INTEL_XE
    const uint64_t src = frame.tiled ? s.mem.gtt + (frame.tiled - s.mem.cpu) : frame.saved.gtt;
#endif
    frame.tiled = nullptr;
    if (!out.width && !out.cpu && out.gpu == UINT64_MAX) return 0;
    if (out.width)
#ifdef INTEL_XE
        return abi::kErrNotImpl;
#else
        return video_present(d, v.present, s.reading, src, out, s.state, h) ? 0 : abi::kErrIo;
#endif
    if (out.gpu == UINT64_MAX) {
        unpack(out.cpu, tiled, s.state);
        return 0;
    }
#ifdef INTEL_XE
    const auto bytes = h.packed_size();
    if (!d.scanout || out.gpu + bytes > d.scanout.size || !engine_idle(*d.vcs)) return abi::kErrIo;
    if (!s.staging.reserve(bytes)) return abi::kErrNoMem;
    unpack(s.staging.data(), tiled, s.state);
    auto* dst_mem = const_cast<uint8_t*>(reinterpret_cast<const volatile uint8_t*>(cpu_ptr(d, d.scanout.lmem + out.gpu)));
    __builtin_memcpy(dst_mem, s.staging.data(), bytes);
    wmb();
    return 0;
#else
    const auto bytes = h.packed_size();
    if (!pool_has(d, out.gpu, bytes) || !gpu_idle(d)) return abi::kErrIo;
    if (!s.staging.reserve(bytes)) return abi::kErrNoMem;
    unpack(s.staging.data(), tiled, s.state);
    cpu_write(pool_cpu(d, out.gpu), s.staging.data(), bytes);
    wmb();
    return 0;
#endif
}

inline void close_stream(void* opaque, unsigned i) {
    auto& v = *static_cast<Video*>(opaque);
    auto& d = *v.device;
    auto& s = v.streams[i];
    // Quarantine DMA storage if we cannot prove completion.
#ifdef INTEL_XE
    if (!s.reading || !d.rcs || engine_idle(*d.rcs)) {
#else
    if (!s.reading || render_idle(d)) {
#endif
        if (s.mem && s.done(d)) sysmem_free(d, s.mem);
        for (auto& frame : s.frames) if (frame.saved) sysmem_free(d, frame.saved);
    }
    s = {};
}

} // namespace decode

bool video_start(Device& d) {
    using namespace decode;
    if (!vcs_start(d)) return false;
    auto* v = gpu::make<Video>();
    if (!v) return false;
    v->device = &d;
    v->decoder.device = v;
    v->decoder.h264_slots = depth;
    v->decoder.submit = submit;
    v->decoder.complete = complete;
    v->decoder.close = close_stream;
#ifdef INTEL_XE
    d.base.video = &v->decoder;
#else
    d.video = &v->decoder;
    v->encoder = {&d, encode_avc, 2};
    d.encoder = &v->encoder;
#endif
    return true;
}
} // namespace fb::INTEL_NS
