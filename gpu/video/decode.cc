// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "decode.h"

namespace gpu::video {
const FrameInfo& AccessUnit::info() const {
    if (codec == Codec::Hevc) return hevc;
    if (codec == Codec::Av1) return av1;
    if (codec == Codec::Jpeg) return jpeg;
    if (codec == Codec::Mpeg2) return mpeg2;
    if (codec == Codec::Mpeg4) return mpeg4;
    if (codec == Codec::Vc1) return vc1;
    if (codec == Codec::Vp9) return vp9;
    return avc.state;
}

bool AccessUnit::valid(const AccessUnit& prev) const {
    const auto& h = info();
    if (!h.valid_extent() || (codec != Codec::Jpeg && ((h.visible_width | h.visible_height) & 1))) return false;
    if (codec != Codec::H264) return true;
    const auto& a = avc.state;
    const auto& p = prev.avc.state;
    if (a.max_refs > max_h264_refs || a.slot > max_h264_refs || p.num_refs > max_h264_refs) return false;
    for (unsigned j = 0; !idr && j < p.num_refs; ++j)
        if (p.refs[j].slot > max_h264_refs || p.refs[j].slot == a.slot) return false;
    return true;
}

bool AccessUnit::read(Codec format, const AccessUnit& prev, const uint8_t* data, uint32_t bytes) {
    codec = format;
    switch (codec) {
    case Codec::Hevc:
        hevc = {};
        return parse_hevc(prev.hevc, data, bytes, hevc, offset, size, idr);
    case Codec::Av1:
        av1 = {};
        return parse_av1(prev.av1, data, bytes, av1, offset, size, idr);
    case Codec::Vp9:
        if (!parse_vp9(prev.vp9, data, bytes, vp9)) return false;
        offset = 0;
        size = bytes;
        idr = vp9.key_frame;
        return true;
    case Codec::Jpeg:
        jpeg = {};
        offset = 0;
        size = bytes;
        idr = true;
        return parse_jpeg(data, bytes, jpeg);
    case Codec::Mpeg2:
        mpeg2 = {};
        return parse_mpeg2(prev.mpeg2, data, bytes, mpeg2, offset, size, idr);
    case Codec::Mpeg4:
        mpeg4 = {};
        return parse_mpeg4(prev.mpeg4, data, bytes, mpeg4, offset, size, idr);
    case Codec::Vc1:
        vc1 = {};
        return parse_vc1(prev.vc1, data, bytes, vc1, offset, size, idr);
    case Codec::H264:
        avc = {};
        if (!parse(prev.avc.state, data, bytes, avc)) return false;
        offset = avc.offset;
        size = avc.size;
        idr = avc.idr;
        return true;
    }
    return false;
}

Session* Decoder::find(const void* client) {
    for (auto& s : streams) if (s.owner == client) return &s;
    return nullptr;
}

void Decoder::release(const void* client) {
    if (auto* s = find(client)) {
        close(device, s - streams);
        *s = {};
    }
}

int32_t Decoder::decode(const void* client, const uint8_t* input, uint32_t bytes, Result& result,
                        Codec codec, bool allow_p010, bool allow_mono) {
    unsigned slots = codec == Codec::Vp9 ? vp9_slots :
                     codec == Codec::Jpeg ? jpeg_slots : codec == Codec::Av1 ? av1_slots :
                     codec == Codec::Hevc ? hevc_slots : codec == Codec::Mpeg2 ? mpeg2_slots :
                     codec == Codec::Mpeg4 ? mpeg4_slots : codec == Codec::Vc1 ? vc1_slots : h264_slots;
    if (!slots || slots > Session::capacity) return abi::kErrNotImpl;
    auto* stream = find(client);
    if (!stream) stream = find(nullptr);
    if (!stream) return abi::kErrBusy;
    auto& s = *stream;
    if (s.owner && s.previous.codec != codec) return abi::kErrInval;
    if (s.failed) return abi::kErrIo;
    if (s.count == s.slots) return abi::kErrAgain;
    if (!input || !bytes || bytes > max_access_unit) return abi::kErrInval;
    if (!snapshot.reserve(bytes)) return abi::kErrNoMem;
    __builtin_memcpy(snapshot.data(), input, bytes);
    auto& pic = candidate;
    if (!pic.read(codec, s.previous, snapshot.data(), bytes) || !pic.size ||
        pic.offset > bytes || pic.size > bytes - pic.offset || !pic.valid(s.previous)) return abi::kErrInval;
    const auto& prev = s.previous.info();
    const auto& h = pic.info();
    const bool supports_p010 = codec == Codec::Hevc ? hevc10 : codec == Codec::Vp9 ? vp9_10 :
                               codec == Codec::Av1 && av1_10;
    if (h.ten_bit && (!allow_p010 || !supports_p010)) return abi::kErrNotImpl;
    if (codec == Codec::Av1 && h.format == Format::Y8 && (!av1_mono || !allow_mono))
        return abi::kErrNotImpl;
    if (prev.width && (prev.width != h.width || prev.height != h.height || prev.native() != h.native() ||
                       prev.visible_width != h.visible_width || prev.visible_height != h.visible_height))
        return abi::kErrNotImpl;
    slots = s.owner ? s.slots : h.queue_depth(slots);
    if (h.max_reorder >= slots) return abi::kErrNotImpl;
    unsigned occupied = 0;
    for (unsigned i = 0; i < s.count; ++i) occupied |= 1u << s.order[i];
    const unsigned index = __builtin_ctz(~occupied);
    uint32_t seq = s.sequence == UINT32_MAX ? 1 : s.sequence + 1;
    const unsigned slot = (stream - streams) * Session::capacity + index;
    int32_t rc = submit(device, slot, pic, s.previous, snapshot.data() + pic.offset, seq);
    if (rc) return rc;
    // A hidden VP9 picture refreshes references without producing output.
    // Re-showing an existing reference leaves the last decoded state intact.
    const bool shown = codec != Codec::Vp9 || pic.vp9.show_frame;
    if (shown) {
        s.frames[index] = {h, seq, pic.idr};
        s.order[s.count++] = index;
    }
    s.owner = client;
    s.sequence = seq;
    s.slots = slots;
    if (codec != Codec::Vp9 || !pic.vp9.show_existing) s.previous = pic;
    result = {h, shown ? seq : 0, slots, 0};
    return 0;
}

int32_t Decoder::receive(const void* client, uint32_t seq, Output output, uint32_t bytes,
                         bool drain, Result& result) {
    auto* stream = find(client);
    if (!stream) return abi::kErrPerm;
    auto& s = *stream;
    if (s.failed) return abi::kErrIo;
    if (!s.count || (seq && (drain || seq != s.frames[s.order[0]].seq))) return abi::kErrInval;
    unsigned at = 0;
    if (!seq) {
        // An IDR starts a new POC timeline and closes the previous one.
        unsigned end = 1;
        for (; end < s.count && !s.frames[s.order[end]].idr; ++end)
            if (s.frames[s.order[end]].state.poc < s.frames[s.order[at]].state.poc) at = end;
        if (!drain && end == s.count && s.count <= s.frames[s.order[0]].state.max_reorder)
            return abi::kErrAgain;
    }
    const unsigned slot = s.order[at];
    const auto& f = s.frames[slot];
    // Approximate nominal duration in microseconds, when timing is signaled.
    const auto& h = f.state;
    const uint64_t scale = s.previous.codec == Codec::H264 ? 2000000 : 1000000;
    const uint64_t us = h.time_scale ? scale * h.num_units_in_tick / h.time_scale : 0;
    if (!output.width) {
        if ((output.cpu || output.gpu != UINT64_MAX) && bytes < h.packed_size()) return abi::kErrInval;
        if (output.gpu != UINT64_MAX && (h.row_bytes() & 3)) return abi::kErrInval;
    }
    int32_t rc = complete(device, (stream - streams) * Session::capacity + slot, f.seq, output, f.state);
    if (!rc) {
        result = {h, f.seq, 0, us <= UINT32_MAX ? static_cast<uint32_t>(us) : 0};
        --s.count;
        for (unsigned i = at; i < s.count; ++i) s.order[i] = s.order[i + 1];
    } else if (rc != abi::kErrAgain) s.failed = true;
    return rc;
}
} // namespace gpu::video
