// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "abi/ring.h"
#include "core/vec.h"
#include "video/h264.h"
#include "video/hevc.h"
#include "video/av1.h"
#include "video/jpeg.h"
#include "video/mpeg2.h"
#include "video/mpeg4.h"
#include "video/vc1.h"
#include "video/vp9.h"

namespace gpu::video {
// The GPU server serializes calls. A file owns both queued frames and the
// reference chain. Clients see only sequence numbers, never DMA addresses.
struct Output {
    uint8_t* cpu = nullptr;
    uint32_t pitch = 0, width = 0, height = 0; // nonzero width selects direct XRGB output
    uint64_t gpu = UINT64_MAX; // validated linear BO offset supplied by gpu-srv
    bool display = false; // hardware video plane, never interpreted as an XRGB write
};

enum class Codec { H264, Hevc, Av1, Jpeg, Mpeg2, Mpeg4, Vc1, Vp9 };

struct AccessUnit {
    Codec codec = Codec::H264;
    Picture avc;
    Hevc hevc;
    Av1 av1;
    FrameInfo jpeg;
    Mpeg2 mpeg2;
    Mpeg4 mpeg4;
    Vc1 vc1;
    Vp9 vp9;
    uint32_t offset = 0, size = 0;
    bool idr = false;

    const FrameInfo& info() const;

    bool valid(const AccessUnit& prev) const;

    bool read(Codec format, const AccessUnit& prev, const uint8_t* data, uint32_t bytes);
};

struct Session {
    const void* owner = nullptr;
    AccessUnit previous;
    struct Frame {
        FrameInfo state;
        uint32_t seq;
        bool idr;
    };
    static constexpr unsigned capacity = 8;
    Frame frames[capacity]{};
    // Keep the decode order separate from the physical output slots. The
    // picture with lowest POC may finish while an earlier slot stays live.
    unsigned order[capacity]{}, slots = capacity, count = 0;
    uint32_t sequence = 0;
    bool failed = false;
};

struct Result {
    FrameInfo frame;
    uint32_t sequence, depth, duration_us;
};

struct Decoder {
    static constexpr unsigned sessions = 2;
    // The backend supplies queue depths. Zero disables a codec.
    unsigned h264_slots = 0, hevc_slots = 0, av1_slots = 0, jpeg_slots = 0;
    unsigned mpeg2_slots = 0, mpeg4_slots = 0, vc1_slots = 0, vp9_slots = 0;
    bool hevc10 = false, vp9_10 = false, av1_10 = false, av1_mono = false;
    void* device = nullptr;
    int32_t (*submit)(void*, unsigned, const AccessUnit&, const AccessUnit&, const uint8_t*, uint32_t) = nullptr;
    int32_t (*complete)(void*, unsigned, uint32_t, Output, const FrameInfo&) = nullptr;
    // Return true while a released stream still has outstanding DMA.
    bool (*reap)(void*) = nullptr;
    void (*close)(void*, unsigned) = nullptr;
    bool can_display = false;
    Session streams[sessions];
    // Parsing is serialized. Share scratch storage across all owners.
    Vec<uint8_t> snapshot;
    AccessUnit candidate;

    Session* find(const void* client);
    void release(const void* client);

    int32_t decode(const void* client, const uint8_t* input, uint32_t bytes, Result& result,
                   Codec codec = Codec::H264, bool allow_p010 = false, bool allow_mono = false);

    int32_t receive(const void* client, uint32_t seq, Output output, uint32_t bytes,
                    bool drain, Result& result);
};
} // namespace gpu::video
