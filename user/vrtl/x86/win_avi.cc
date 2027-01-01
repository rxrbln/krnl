// vrtl: Win16 Video for Windows stream and decompression APIs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win_avi.h"
#include "win.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include <algorithm>

namespace vrtl {
namespace {
constexpr uint32_t kAudio = 0x73647561, kVideo = 0x73646976, kIv41 = 0x31345649;
constexpr uint32_t kAviError = 0x80044000, kParam = kAviError + 106, kNoData = kAviError + 115;
constexpr uint32_t kSmall = kAviError + 116, kBadHandle = kAviError + 108;
constexpr uint32_t kUnsupported = -1u, kBadFormat = -2u, kBadParam = -6u;

struct Args {
    Win& w;
    uint32_t ptr;
    uint16_t word() { ptr -= 2; return w.rd16(ptr); }
    uint32_t dword() { ptr -= 4; return w.rd32(ptr); }
    uint32_t far(uint32_t p) { return p >> 16 ? w.win16_far_to_va(p >> 16, p) : 0; }
    uint32_t address() { return far(dword()); }
};

void bitmap(Win& w, uint32_t p, uint32_t width, uint32_t height, uint16_t bits, uint32_t format, uint32_t size) {
    w.wr32(p, 40);
    w.wr32(p + 4, width);
    w.wr32(p + 8, height);
    w.wr16(p + 12, 1);
    w.wr16(p + 14, bits);
    w.wr32(p + 16, format);
    w.wr32(p + 20, size);
    for (int i = 24; i < 40; i += 4) w.wr32(p + i, 0);
}

} // namespace

uint32_t WinAvi::dispatch(Win& w, bool msvideo, uint16_t ordinal, uint32_t args) {
    if (msvideo) return codec(w, ordinal, args);
    Args a{w, args};
    if (ordinal == 100 || ordinal == 101) return 0; // AVIFileInit/Exit
    auto attach = [&](uint32_t result, std::shared_ptr<Avi> clip, uint32_t type, uint32_t index) -> uint32_t {
        if (!result || !w.gptr(result, 4)) return kParam;
        if (index || (type && type != kVideo && type != kAudio) || (type == kAudio && !clip->channels())) return kNoData;
        size_t i = 0;
        while (i < _streams.size() && _streams[i].clip) ++i;
        if (i >= 32) return kAviError + 103;
        if (i == _streams.size()) _streams.emplace_back();
        _streams[i] = {clip, type == kAudio};
        w.wr32(result, i + 1);
        return 0;
    };
    if (ordinal == 102 || ordinal == 103) { // AVIFileOpen, AVIStreamOpenFromFile
        const uint32_t result = a.address(), path = a.address();
        const uint32_t type = ordinal == 103 ? a.dword() : 0, index = ordinal == 103 ? a.dword() : 0;
        if (!path || !result) return kParam;
        auto clip = std::make_shared<Avi>();
        const std::string name = w.read_cstr(path);
        if (w._trace) fprintf(stderr, "win16: AVI open %s type=%x index=%u\n", name.c_str(), type, index);
        std::vector<uint8_t> bytes;
        if (!w.win_read_file(name, bytes, 128 * 1024 * 1024) || !clip->open(std::move(bytes))) return kAviError + 111;
        return attach(result, clip, type, index);
    }
    const uint32_t id = a.dword();
    if (!id || id > _streams.size() || !_streams[id - 1].clip) return kBadHandle;
    auto& stream = _streams[id - 1];
    auto& clip = *stream.clip;
    const bool audio = stream.audio;
    const uint32_t channels = clip.channels();
    const uint32_t length = audio ? clip.pcm().size() / channels : clip.frames();
    const uint32_t rate = audio ? channels * clip.rate() : clip._fps;
    const uint32_t scale = audio ? channels : clip._scale;
    switch (ordinal) {
    case 141: case 161: // AVIFileRelease, AVIStreamRelease
        stream.clip.reset();
        return 0;
    case 143: { // AVIFileGetStream
        const uint32_t result = a.address(), type = a.dword(), index = a.dword();
        return attach(result, stream.clip, type, index);
    }
    case 130: return 0; // AVIStreamStart
    case 131: return length;
    case 132: return uint64_t{a.dword()} * rate / (scale * 1000);
    case 133: return uint64_t{a.dword()} * scale * 1000 / rate;
    case 162: { // AVIStreamInfo16, including a Win16 RECT
        const uint32_t p = a.address(), bytes = std::min(a.dword(), 132u);
        auto* info = w.gptr(p, bytes);
        if (!p || !info || bytes < 60) return kSmall;
        memset(info, 0, bytes);
        w.wr32(p, audio ? kAudio : kVideo);
        w.wr32(p + 4, audio ? 0 : kIv41);
        w.wr32(p + 20, scale);
        w.wr32(p + 24, rate);
        w.wr32(p + 32, length);
        uint32_t max_size = 0;
        if (!audio) for (const auto& packet : clip._frames) max_size = std::max(max_size, packet.size);
        w.wr32(p + 40, audio ? rate : max_size);
        w.wr32(p + 44, ~0u);
        w.wr32(p + 48, audio ? channels : 0);
        if (!audio) {
            w.wr16(p + 56, clip.width());
            w.wr16(p + 58, clip.height());
        }
        return 0;
    }
    case 163: { // AVIStreamFindSample
        uint32_t frame = a.dword();
        const auto flags = a.dword();
        if (flags & 8) frame = 0;
        if ((flags & 4) && frame >= length && frame != ~0u) frame = length - 1;
        while (!audio && frame < length) {
            if (flags & 0x40) {
                if (!frame) break;
                if (flags & 4) frame = 0;
                else return ~0u;
                break;
            }
            if (flags & 0x10 ? clip.keyframe(frame) : clip._frames[frame].size != 0) break;
            if (flags & 4) --frame;
            else ++frame;
        }
        if (frame >= length) return ~0u;
        switch (flags & 0xf000) {
        case 0x1000: return 1;
        case 0x2000: return audio ? ~0u : clip._frames[frame].offset;
        case 0x3000: return audio ? channels : clip._frames[frame].size;
        default: return frame;
        }
    }
    case 164: { // AVIStreamReadFormat
        const auto frame = a.dword(), p = a.address(), bytes = a.address();
        const uint32_t size = audio ? 16 : 40;
        if (!bytes || !w.gptr(bytes, 4)) return kParam;
        const uint32_t cap = w.rd32(bytes);
        if (!p) {
            w.wr32(bytes, size);
            return 0;
        }
        // Win16 callers can request WAVEFORMAT (14 bytes) rather than
        // PCMWAVEFORMAT (16). Respect the caller's exact buffer length.
        const uint32_t copy = std::min(cap, size);
        if (!w.gptr(p, copy) || copy < (audio ? 14u : 40u)) return kSmall;
        w.wr32(bytes, copy);
        if (audio) {
            w.wr16(p, 1); w.wr16(p + 2, channels); w.wr32(p + 4, clip.rate());
            w.wr32(p + 8, rate); w.wr16(p + 12, channels);
            if (copy == 16) w.wr16(p + 14, 8);
        } else {
            bitmap(w, p, clip.width(), clip.height(), 24, kIv41, frame < length ? clip._frames[frame].size : 0);
        }
        return 0;
    }
    case 167: { // AVIStreamRead
        const auto start = a.dword(), requested = a.dword(), p = a.address(), cap = a.dword();
        const auto written = a.address(), count = a.address();
        if (written) w.wr32(written, 0);
        if (count) w.wr32(count, 0);
        if (start >= length || !requested) return 0;
        const auto samples = audio ? std::min(length - start, requested) : 1u;
        const uint32_t bytes = audio ? samples * channels : clip._frames[start].size;
        const auto* src = audio ? clip.pcm().data() + start * channels : clip._bytes.data() + clip._frames[start].offset;
        if (p && bytes) {
            auto* dest = w.gptr(p, bytes);
            if (!dest || cap < bytes) return kSmall;
            memcpy(dest, src, bytes);
        }
        if (written) w.wr32(written, bytes);
        if (count) w.wr32(count, samples);
        return 0;
    }
    default: return kAviError + 101;
    }
}

uint32_t WinAvi::codec(Win& w, uint16_t ordinal, uint32_t args) {
    Args a{w, args};
    if (ordinal == 213) { // ICLocate
        const uint32_t type = a.dword(), handler = a.dword(), input = a.address();
        if (w._trace) fprintf(stderr, "win16: ICLocate type=%x handler=%x input=%x codec=%x\n", type, handler, input, input ? w.rd32(input + 16) : 0);
        if (type && type != 0x63646976u && type != kVideo) return 0; // ICTYPE_VIDEO (vidc)
        if (handler != kIv41 && (!input || w.rd32(input + 16) != kIv41)) return 0;
        size_t i = 0;
        while (i < _codecs.size() && _codecs[i].used) ++i;
        if (i >= 16) return 0;
        if (i == _codecs.size()) _codecs.emplace_back();
        _codecs[i].used = true;
        return i + 1;
    }
    // ICMessage is cdecl with a variable length structure on the stack.
    const bool cdecl = ordinal == 207;
    const auto id = cdecl ? w.rd16(args) : a.word();
    if (!id || id > _codecs.size() || !_codecs[id - 1].used) return kBadParam;
    auto& c = _codecs[id - 1];
    if (ordinal == 204) { // ICClose
        c = {};
        return 0;
    }
    if (ordinal != 205 && !cdecl) return kUnsupported;
    const uint16_t raw = cdecl ? w.rd16(args + 2) : a.word();
    // Win16 MSVIDEO uses DRV_USER=0x4000. Compact the extended
    // begin/query/decode/end message sequence to the common operations.
    const bool ext = raw >= 0x403c && raw <= 0x403f;
    constexpr uint16_t basic[] = {0x400c, 0x400b, 0x400d, 0x400e};
    const uint16_t msg = ext ? basic[raw - 0x403c] : raw;
    const uint32_t param = cdecl ? args + 6 : a.address();
    const uint32_t bytes = cdecl ? w.rd16(args + 4) : a.dword();
    const bool decode = msg == 0x400d;
    if ((decode || ext) && msg != 0x400e && (!param || bytes < 20 || !w.gptr(param, 20))) return kBadParam;
    const auto src = (decode || ext) ? a.far(w.rd32(param + 4)) : param;
    const auto dest = (decode || ext) ? a.far(w.rd32(param + 12)) : a.far(bytes);
    if (w._trace >= 2u) fprintf(stderr, "win16: IC msg=%x src=%x dest=%x\n", raw, src, dest);
    if (msg == 0x400e) { // ICM_DECOMPRESS_END
        c.decoder.reset();
        return 0;
    }
    if (msg == 0x401e) { // ICM_DECOMPRESS_GET_PALETTE
        if (!dest || !w.gptr(dest, 40 + 4 * 256) || w.rd16(dest + 14) != 8) return kBadFormat;
        // Reserve the outer ten entries at each end for Windows system
        // colors. Use a 6x6x6 cube with a neutral ramp for the remainder.
        w.wr32(dest + 32, 256);
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t rgb = 0;
            if (i >= 10 && i < 226) {
                const uint32_t n = i - 10;
                rgb = ((n / 36) << 16 | ((n / 6) % 6) << 8 | (n % 6)) * 51;
            } else if (i >= 226 && i < 246) {
                rgb = ((i - 225) * 255 / 21) * 0x010101;
            } else if (i == 255) rgb = 0xffffff;
            w.wr32(dest + 40 + i * 4, rgb);
        }
        return 0;
    }
    if (msg == 0x401d) { // ICM_DECOMPRESS_SET_PALETTE
        if (!src || w.rd16(src + 14) != 8) return kBadFormat;
        const uint32_t count = w.rd32(src + 32);
        const uint32_t len = count && count <= 256 ? count * 4 : 1024;
        const auto* colors = w.gptr(src + 40, len);
        if (!colors) return kBadParam;
        // Quantize once to RGB555, then map to the guest's current palette.
        c.palette.resize(32768);
        for (int n = 0; n < 32768; ++n) {
            int best = 3 * 256 * 256;
            for (uint32_t j = len == 1024 ? 40 : 0; j < (len == 1024 ? 984u : len); j += 4) {
                const int b = (n & 31) * 255 / 31 - colors[j];
                const int g = ((n >> 5) & 31) * 255 / 31 - colors[j + 1];
                const int r = (n >> 10) * 255 / 31 - colors[j + 2];
                const int d = b*b + g*g + r*r;
                if (d < best) { best = d; c.palette[n] = j / 4; }
            }
        }
        return 0;
    }
    if (msg < 0x400a || msg > 0x400d) return kUnsupported;
    if (!src || !w.gptr(src, 40) || w.rd32(src + 16) != kIv41) return kBadFormat;
    const uint32_t width = w.rd32(src + 4), height = w.rd32(src + 8);
    if (!width || !height || width > 2048 || height > 2048) return kBadFormat;
    if (msg == 0x400a) { // ICM_DECOMPRESS_GET_FORMAT
        if (!dest) return 40;
        if (!w.gptr(dest, 40)) return kBadParam;
        bitmap(w, dest, width, height, 24, 0, ((width * 3 + 3) & ~3u) * height);
        return 0;
    }
    if (!dest && msg == 0x400b) return 0; // query input only
    if (!dest || !w.gptr(dest, 40)) return kBadParam;
    const auto bpp = w.rd16(dest + 14);
    uint32_t dw = w.rd32(dest + 4);
    bool top = (w.rd32(dest + 8) >> 31) != 0;
    uint32_t dh = top ? 0u - w.rd32(dest + 8) : w.rd32(dest + 8);
    if (!dw || !dh || dw > 4096 || dh > 4096 ||
        (bpp != 8 && bpp != 16 && bpp != 24 && bpp != 32) || w.rd32(dest + 16) != 0) return kBadFormat;
    if (msg == 0x400b) return 0; // ICM_DECOMPRESS_QUERY
    if (decode && !c.decoder && c.width == width && c.height == height && (w.rd32(param) & 0x08000000u)) return 0;
    if (!decode || !c.decoder || width != c.width || height != c.height) {
        c.width = width;
        c.height = height;
        c.decoder = std::make_unique<Indeo4>(width, height);
        c.pixels.assign(width * height, 0xff000000);
    }
    if (!decode) return 0; // ICM_DECOMPRESS_BEGIN

    const uint32_t flags = w.rd32(param), size = w.rd32(src + 20);
    const uint32_t input = a.far(w.rd32(param + 8)), output = a.far(w.rd32(param + 16));
    if (size && !(flags & 0x50000000u)) {
        const auto* packet = w.gptr(input, size);
        if (!input || !packet) return kBadParam;
        // Preroll only needs reference pictures. B and non-reference inter
        // pictures are display-only and cannot contribute to a later frame.
        if ((flags & 0xa0000000u) && size >= 3) {
            const auto type = (packet[2] >> 2) & 7;
            if (type == 3 || type == 4) return 0;
        }
        // Recover at the next intra picture if an interframe was corrupt.
        // While waiting, leave the previous DIB intact.
        if (!c.decoder->decode(packet, size, c.pixels.data())) {
            if (w._trace) fprintf(stderr, "win16: IV41 damaged frame size=%u flags=%x\n", size, flags);
            c.decoder.reset();
            return kBadFormat;
        }
    }
    if (flags & 0xa0000000u) return 0; // HURRYUP or PREROLL
    uint32_t pitch = (dw * (bpp / 8) + 3) & ~3u;
    // The requested scaling can change before the application recreates
    // its WinG DIB. The live surface controls both layout and storage.
    Win::GdiBitmap* surface = nullptr;
    for (const auto& handle : w._handles) {
        if (!handle.dib || handle.dib->bits_va != output) continue;
        auto& b = *handle.dib;
        if (b.bpp != bpp || !b.width || !b.height || b.width > 4096 || b.height > 4096 ||
            b.pitch < b.width * (bpp / 8) || b.pitch > 16384) return kBadFormat;
        // WinG presents this surface in a later blit. Preserve requested
        // dimensions so the presenter can scale to the destination.
        surface = &b;
        b.movie_width = dw;
        b.movie_height = dh;
        pitch = b.pitch;
        dw = std::min(dw, b.width);
        dh = std::min(dh, b.height);
        top = b.top_down;
        break;
    }
    abi::x86::VmSeg seg{};
    if (!w.win16_lookup_seg(w.rd16(param + 18), seg) ||
        uint64_t{w.rd16(param + 16)} + pitch * dh > uint64_t{seg.limit} + 1) {
        if (w._trace) fprintf(stderr, "win16: IV41 short DIB at %x, need %u, segment limit %u\n", output, pitch * dh, seg.limit);
        return kBadParam;
    }
    auto* out = w.gptr(output, pitch * dh);
    if (!output || !out) return kBadParam;
    MovieOverlay* overlay = nullptr;
    if (surface) {
        if (bpp == 8 && dw == surface->width && dh == surface->height &&
            std::any_of(c.pixels.begin(), c.pixels.end(), [](uint32_t pixel) { return !(pixel >> 24); })) {
            if (!surface->movie_overlay) surface->movie_overlay = std::make_unique<MovieOverlay>();
            overlay = surface->movie_overlay.get();
            overlay->pixels.resize(dw * dh);
        } else {
            surface->movie_overlay.reset();
        }
    }
    for (uint32_t y = 0; y < dh; ++y) {
        auto* row = out + (top ? y : dh - y - 1) * pitch;
        for (uint32_t x = 0; x < dw; ++x) {
            const auto color = c.pixels[(y * height / dh) * width + x * width / dw];
            if (overlay) overlay->pixels[y * dw + x].opaque = (color >> 24) != 0;
            if (bpp == 24 || bpp == 32) {
                memcpy(row + x * (bpp / 8), &color, bpp / 8);
            } else {
                const uint16_t rgb = ((color >> 9) & 0x7c00) | ((color >> 6) & 0x3e0) | ((color >> 3) & 31);
                if (bpp == 16) memcpy(row + x * 2, &rgb, 2);
                else if (!c.palette.empty()) row[x] = c.palette[rgb];
                else row[x] = ((color >> 16) & 0xe0) | ((color >> 11) & 0x1c) | ((color >> 6) & 3);
            }
        }
    }
    return 0;
}

} // namespace vrtl
