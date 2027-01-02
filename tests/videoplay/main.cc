// Silent, fixed-rate software and hardware video playback probe for krnl.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "avc_input.h"
#include "abi/vp9.h"
#include "common/video.h"
#include "SDL/SDL.h"
#include "media/demux.h"
#include "media/video.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static long long now_us() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
}

static int play(media::Demuxer& demux, unsigned id, media::VideoDecoder& decoder,
                SDL_Renderer* renderer, long fps) {
    media::Packet packet;
    media::VideoFrame frame;
    SDL_Texture* texture = nullptr;
    SDL_Rect dst{};
    int frames = 0, late = 0;
    unsigned hash = 0;
    long long decode_us = 0, draw_us = 0;
    const auto start = now_us();
    while (demux.read_packet(packet)) {
        if (packet.stream_index != id) continue;
        const auto t = now_us();
        if (!decoder.decode(packet, frame) || !frame.valid()) {
            printf("Decode failed at frame %d\n", frames);
            SDL_DestroyTexture(texture);
            return 1;
        }
        const auto decoded = now_us();
        decode_us += decoded - t;
        if (!texture || dst.w != int(frame.width) || dst.h != int(frame.height)) {
            SDL_DestroyTexture(texture);
            dst = {0, 0, int(frame.width), int(frame.height)};
            texture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ABGR8888,
                                        SDL_TEXTUREACCESS_STREAMING, dst.w, dst.h);
            printf("software decode %dx%d\n", dst.w, dst.h);
        }
        if (!texture || SDL_UpdateTexture(texture, nullptr, frame.rgba.data(), 4 * dst.w) ||
            SDL_RenderCopy(renderer, texture, nullptr, &dst)) {
            printf("Render failed at frame %d\n", frames);
            SDL_DestroyTexture(texture);
            return 1;
        }
        SDL_RenderPresent(renderer);
        ++frames;
        draw_us += now_us() - decoded;
        // A cheap fingerprint for cross-device smoke tests. The host suite
        // separately compares every pixel with independent decoder output.
        for (size_t i = 0; i < frame.rgba.size(); i += 4093) hash = hash * 31 + frame.rgba[i];
        if (fps) {
            const auto remaining = start + frames * 1000000LL / fps - now_us();
            if (remaining < 0) ++late;
            else if (remaining > 1000) usleep(static_cast<unsigned>(remaining));
        }
    }
    SDL_DestroyTexture(texture);
    printf("frames=%d elapsed_us=%lld decode_us=%lld draw_us=%lld late=%d hash=%x\n",
           frames, now_us() - start, decode_us, draw_us, late, hash);
    return frames ? 0 : 1;
}

static int hardware(media::Demuxer& demux, unsigned id, long fps, bool overlay) {
    const auto& stream = demux.streams()[id];
    videoplay::AvcInput input;
    const bool vp9 = stream.codec == media::CodecId::Vp9;
    const char* name = vp9 ? "VP9" : "H.264";
    abi::Vp9Packet vp9_packet;
    if (!vp9 && (stream.codec != media::CodecId::H264 || !input.open(stream.extradata))) {
        puts("Hardware mode requires VP9 or H.264 with one active SPS and PPS");
        return 1;
    }
    static abi::IoRing ring;
    usr::ring_init(ring);
    video::Decoder decoder(ring);
    if (int rc = decoder.open(vp9 ? video::Codec::Vp9 : video::Codec::H264)) {
        printf("Hardware %s decoder unavailable (%d)\n", name, rc);
        return 1;
    }
    auto& display = decoder.device();
    // Handle zero selects the inherited scanout, subject to DRM permissions.
    const uint32_t back = (display.caps & abi::kDrmCapHwScanout) ? decoder.display_surface() : 0;
    if (overlay && !back) {
        puts("No reserved scanout buffer for video display");
        return 1;
    }
    const bool flip = !overlay && back != 0;
    media::Packet packet;
    std::vector<uint8_t> access;
    video::Frame frame{};
    int sent = 0, done = 0, late = 0;
    long long submit_us = 0, present_us = 0;
    bool end = false, ready = false;
    const auto start = now_us();
    while (!end || decoder.pending()) {
        if (!end && decoder.can_submit()) {
            if (!ready) {
                if (!demux.read_packet(packet)) {
                    decoder.drain();
                    end = true;
                    continue;
                }
                if (packet.stream_index != id) continue;
                if (vp9 ? !vp9_packet.split(packet.data.data(), packet.data.size()) : !input.packet(packet.data, access)) {
                    printf("Invalid %s sample %d\n", name, sent);
                    return 1;
                }
                ready = true;
            }
            const auto t = now_us();
            const unsigned pending = decoder.pending();
            const int rc = vp9 ? decoder.submit(vp9_packet.data(), vp9_packet.size()) :
                                 decoder.submit(access.data(), access.size());
            submit_us += now_us() - t;
            if (!rc) {
                ready = vp9 && vp9_packet.next();
                if (decoder.pending() != pending) ++sent;
                continue;
            }
            if (rc != abi::kErrAgain || (!vp9 && !decoder.pending())) {
                printf("Hardware submit %d failed (%d)\n", sent, rc);
                return 1;
            }
            if (!decoder.pending()) {
                // A hidden VP9 frame can still be executing without queued output.
                usleep(1000);
                continue;
            }
        }
        const auto t = now_us();
        const auto target = (done & 1) ? 0u : back;
        const int rc = overlay ? decoder.display(frame, back) : decoder.receive_into(frame, target);
        if (rc == abi::kErrAgain) {
            usleep(1000);
            continue;
        }
        const int output = !rc && flip ? display.page_flip(target) : rc;
        if (output) {
            printf("Hardware output %d failed (%d)\n", done, output);
            return 1;
        }
        if (!done) printf("hardware %s %ux%u %s\n", name, frame.width, frame.height, overlay ? "overlay" : flip ? "flip" : "scanout");
        ++done;
        present_us += now_us() - t;
        if (fps) {
            const auto remaining = start + done * 1000000LL / fps - now_us();
            if (remaining < 0) ++late;
            else if (remaining > 1000) usleep(static_cast<unsigned>(remaining));
        }
    }
    printf("frames=%d elapsed_us=%lld submit_us=%lld present_us=%lld late=%d\n",
           done, now_us() - start, submit_us, present_us, late);
    return done && done == sent ? 0 : 1;
}

extern "C" int main(int argc, char** argv) {
    const bool overlay = argc > 1 && !strcmp(argv[1], "--overlay");
    const bool hw = overlay || (argc > 1 && !strcmp(argv[1], "--hardware"));
    if (hw) { --argc; ++argv; }
    char* end = nullptr;
    const long fps = argc == 3 ? strtol(argv[2], &end, 10) : 30;
    if (argc < 2 || argc > 3 || fps < 0 || fps > 240 || (end && (*end || end == argv[2]))) {
        puts("Usage: videoplay [--hardware|--overlay] FILE [fps, 0 for unpaced]");
        return 1;
    }
    FILE* file = fopen(argv[1], "rb");
    if (!file) {
        puts("Cannot open clip");
        return 1;
    }
    constexpr size_t limit = 16u << 20;
    std::vector<uint8_t> bytes(limit + 1);
    const size_t len = fread(bytes.data(), 1, bytes.size(), file);
    const bool io_error = ferror(file);
    fclose(file);
    if (io_error || len == 0 || len > limit) {
        puts("Expected a readable clip of at most 16 MiB");
        return 1;
    }
    auto demux = media::open_demuxer(bytes.data(), len);
    int id = demux ? demux->find_stream(media::MediaType::Video) : -1;
    if (id < 0) {
        puts("No video stream");
        return 1;
    }
    if (hw) return hardware(*demux, id, fps, overlay);
    auto decoder = media::create_video_decoder(demux->streams()[id]);
    if (!decoder) {
        puts("Decoder unavailable");
        return 1;
    }
    SDL_Renderer* renderer = SDL_CreateRenderer(nullptr, -1, 0);
    if (!renderer) {
        puts("Renderer unavailable");
        return 1;
    }
    int result = play(*demux, id, *decoder, renderer, fps);
    SDL_DestroyRenderer(renderer);
    return result;
}
