// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Play AVC/HEVC, AV1/VP9 IVF and concatenated JPEG clips, or save packed native frames for comparison.
#include "abi/jpeg.h"
#include "abi/vp9.h"
#include "common/video.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"

namespace {
abi::IoRing ring;

uint32_t le32(const uint8_t* p) {
    return p[0] | p[1] << 8 | p[2] << 16 | uint32_t(p[3]) << 24;
}

uint32_t next(const uint8_t* p, uint32_t pos, uint32_t n, uint8_t aud) {
    for (uint32_t i = pos + 1; i + 4 < n; ++i)
        if (!p[i] && !p[i+1] && !p[i+2] && p[i+3] == 1 && p[i+4] == aud) return i;
    return n;
}

bool save(FILE* out, const uint8_t* p, uint32_t size) {
    while (size) {
        const uint32_t chunk = size > 4096 ? 4096 : size;
        if (fwrite(p, 1, chunk, out) != chunk) return false;
        p += chunk;
        size -= chunk;
    }
    return true;
}
} // namespace

extern "C" int main(int argc, char** argv) {
    const bool dump = argc == 4 && !strcmp(argv[2], "--xrgb");
    if (argc != 2 && argc != 3 && !dump) {
        puts("usage: h264dec input.{h264,hevc,ivf,jpg,mjpg} [native.raw | --readback | --display | --xrgb output.bgrx]");
        return 1;
    }
    const bool play = argc == 3 && !strcmp(argv[2], "--display");
    const bool readback = argc == 3 && !play;
    const bool write_file = dump || (readback && strcmp(argv[2], "--readback"));
    usr::ring_init(ring);
    constexpr unsigned limit = 16u << 20;
    auto* data = static_cast<uint8_t*>(malloc(limit));
    FILE* in = fopen(argv[1], "rb");
    if (!data || !in) return puts("input unavailable"), 1;
    unsigned n = fread(data, 1, limit, in);
    if (!n || n == limit || ferror(in)) return puts("invalid clip or >=16 MiB"), 1;
    fclose(in);
    const bool jpeg = n >= 2 && abi::jpeg::word(data) == 0xffd8;
    const bool ivf = n >= 4 && !memcmp(data, "DKIF", 4);
    const bool vp9 = ivf && n >= 12 && !memcmp(data + 8, "VP90", 4);
    const bool hevc = n >= 6 && !memcmp(data, "\0\0\0\1\106", 5);
    using video::Codec;
    video::Decoder decoder(ring);
    if (int rc = decoder.open(jpeg ? Codec::Jpeg : vp9 ? Codec::Vp9 : ivf ? Codec::Av1 :
                              hevc ? Codec::Hevc : Codec::H264))
        return printf("decoder unavailable %d\n", rc), 1;
    auto& screen = decoder.device();
    uint64_t duration = 33333;
    if (ivf) {
        if (n <= 44 || le32(data + 4) != (32u << 16) || (!vp9 && memcmp(data + 8, "AV01", 4)))
            return puts("invalid IVF header"), 1;
        if (le32(data + 16) && le32(data + 20))
            duration = 1000000ull * le32(data + 20) / le32(data + 16);
    }
    FILE* out = write_file ? fopen(argv[argc - 1], "wb") : nullptr;
    if (write_file && !out) return puts("cannot open output"), 1;

    // Alternate two scanout buffers when page flipping is available. Without
    // hardware flips, zero selects the display subject to DRM master checks.
    uint32_t targets[2]{};
    bool flip = play && (screen.caps & abi::kDrmCapHwScanout);
    if (flip || dump) {
        targets[0] = decoder.display_surface();
        if (!targets[0]) {
            if (dump) return puts("display buffer unavailable"), 1;
            flip = false; // A scanout-capable device can lack spare VRAM.
        }
    }

    abi::Vp9Packet packet;
    video::Frame frame{};
    unsigned sent = 0, done = 0, pos = ivf ? 32 : 0;
    uint64_t start = usr::clock_us(ring), due = start;
    while (pos < n || decoder.pending()) {
        if (pos < n && decoder.can_submit()) {
            unsigned begin = pos, end;
            if (jpeg) {
                const uint32_t bytes = abi::jpeg_size(data + pos, n - pos);
                if (!bytes) return puts("invalid JPEG frame"), 1;
                end = pos + bytes;
            } else if (ivf) {
                if (n - pos < 12 || le32(data + pos) > n - pos - 12) return puts("short IVF frame"), 1;
                begin += 12;
                end = begin + le32(data + pos);
                if (vp9 && !packet.data() && !packet.split(data + begin, end - begin))
                    return puts("invalid VP9 packet"), 1;
            } else end = next(data, pos, n, hevc ? 0x46 : 9);
            int rc = vp9 ? decoder.submit(packet.data(), packet.size()) : decoder.submit(data + begin, end - begin);
            if (rc == abi::kErrAgain) {
                if (!decoder.pending()) {
                    usr::sleep_ms(ring, 1);
                    continue;
                }
            } else if (rc) {
                return printf("submit frame %u failed %d\n", sent, rc), 1;
            } else {
                ++sent;
                if (!vp9 || !packet.next()) pos = end;
                continue;
            }
        }
        if (pos == n) decoder.drain();
        const auto surface = targets[flip ? done % 2 : 0];
        int rc = play || dump ? decoder.receive_into(frame, surface) :
                 readback ? decoder.receive(frame) : decoder.discard(frame);
        if (rc == abi::kErrAgain) continue;
        if (rc) return printf("receive frame %u failed %d\n", done, rc), 1;
        if (play) {
            const uint64_t now = usr::clock_us(ring);
            if (now < due) usr::sleep_ms(ring, (due - now) / 1000);
            const auto period = frame.duration_us ? frame.duration_us : duration;
            due += period <= 1000000 ? period : 33333;
            if (flip && screen.page_flip(surface)) return puts("page flip failed"), 1;
        } else if (dump) {
            if (!decoder.read_xrgb(surface, screen.width, screen.height,
                                   [&](const uint8_t* p, unsigned bytes) { return save(out, p, bytes); }))
                return puts("XRGB read failed"), 1;
        } else if (out && !save(out, frame.pixels, frame.size)) return puts("write failed"), 1;
        ++done;
    }
    if (out && fclose(out)) return 1;
    const char* mode = play ? (flip ? "flip" : "scanout") : dump ? "XRGB" : !readback ? "discard" : decoder.shared_buffer() ? "GEM" : "SHM";
    const char* formats[] = {"NV12", "P010", "Y8", "YUYV", "YUV444", "YUV440"};
    const unsigned format = static_cast<unsigned>(frame.format);
    printf("%s %u frames %ux%u %s in %llu us\n", mode, done, frame.width, frame.height, format < 6 ? formats[format] : "unknown",
           static_cast<unsigned long long>(usr::clock_us(ring) - start));
    return 0;
}
