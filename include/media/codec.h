// System-wide media codec multiplexer ABI (audio, video, images, containers, HW decode & plugins)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "snd/audio_codec.h"

inline constexpr uint32_t kKrnlMediaAbiVersion = 1;

enum KrnlMediaFlags : uint32_t {
    kKrnlMediaAllowHwVideo = 1u << 0, // probe GPU/DRM HW video decode before SW fallback
};

enum KrnlMediaStepKind : uint32_t {
    kKrnlMediaStepEof   = 0,
    kKrnlMediaStepAudio = 1,
    kKrnlMediaStepVideo = 2,
};

struct KrnlVideoInfo {
    char     container[24];
    char     codec[24];
    uint32_t width;
    uint32_t height;
    uint32_t fps_num;
    uint32_t fps_den;
    uint32_t hw_accelerated; // 1 if backed by GPU/DRM HW decode, 0 for software
    int64_t  duration_us;
};

struct KrnlImageInfo {
    char     codec[24];
    uint32_t width;
    uint32_t height;
    uint32_t has_alpha;
};

struct KrnlMediaInfo {
    char          container[24];
    int64_t       duration_us;
    uint32_t      has_audio;
    uint32_t      has_video;
    KrnlAudioInfo audio;
    KrnlVideoInfo video;
};

// Borrowed decoded audio frame view valid until the next media_step() or media_close().
struct KrnlAudioFrameView {
    const float* samples; // interleaved float32 [-1, 1]
    uint32_t     frames;
    uint32_t     channels;
    uint32_t     sample_rate;
    int64_t      pts_us;
};

// Borrowed decoded video frame view valid until the next media_step() or media_close().
struct KrnlVideoFrameView {
    const uint8_t* rgba; // tightly packed RGBA8 (width * height * 4 bytes)
    uint32_t       width;
    uint32_t       height;
    uint32_t       stride;
    int64_t        pts_us;
};

// Owned decoded RGBA8 image returned by KrnlMediaOps::decode_image() (release via free_image()).
struct KrnlDecodedImage {
    uint8_t* rgba;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    char     codec[24];
};

// Drop-in video decoder plugin interface (codec packet -> RGBA8 frame).
struct KrnlVideoDecoderPlugin {
    uint32_t    abi_version;
    const char* name;   // e.g. "av1-dav1d", "hevc-hw"
    const char* codecs; // comma-separated codec names, e.g. "hevc,h264"
    bool   (*supports)(const char* codec_name);
    void*  (*open)(const char* codec_name, uint32_t width, uint32_t height,
                   const uint8_t* extradata, size_t extradata_size, uint32_t* out_hw);
    bool   (*decode)(void* handle, const uint8_t* pkt, size_t pkt_size, int64_t pts_us,
                     uint8_t** out_rgba, uint32_t* out_w, uint32_t* out_h, int64_t* out_pts_us);
    void   (*reset)(void* handle); // optional
    void   (*close)(void* handle);
};

// Drop-in image decoder plugin interface (encoded bytes -> RGBA8 image).
struct KrnlImageDecoderPlugin {
    uint32_t    abi_version;
    const char* name;    // e.g. "avif", "heif", "tiff"
    const char* formats; // comma-separated format names
    bool   (*probe)(const uint8_t* data, size_t size, KrnlImageInfo* out_info);
    bool   (*decode)(const uint8_t* data, size_t size, uint8_t** out_rgba,
                     uint32_t* out_w, uint32_t* out_h, void (**out_free)(void*));
};

// Unified plugin bundle exported by /lib/media/*.so via:
//   extern "C" const KrnlMediaPlugin* krnl_media_plugin(void);
struct KrnlMediaPlugin {
    uint32_t                      abi_version;
    const char*                   name;
    const KrnlAudioDecoderPlugin* audio; // optional
    const KrnlVideoDecoderPlugin* video; // optional
    const KrnlImageDecoderPlugin* image; // optional
};

// Central system-wide media multiplexer ABI exported by /lib/libmedia.so (and libmedia.a).
struct KrnlMediaOps {
    uint32_t abi_version;

    // 1. Streaming audio decode (WAV, AIFF, AU, FLAC, ADTS AAC, MP4/M4A, WebM, Ogg/Opus, MIDI, OPL3, plugins)
    void*  (*open_audio_mem)(const uint8_t* data, size_t size, const char* hint_ext,
                             const char* sf2_path, KrnlAudioInfo* out_info);
    void*  (*open_audio_file)(const char* path, const char* sf2_path, KrnlAudioInfo* out_info);
    size_t (*audio_read_f32)(void* stream, float* dst, size_t max_frames);
    size_t (*audio_read_s16le)(void* stream, int16_t* dst, size_t max_frames,
                               uint32_t out_rate, uint32_t out_ch);
    // Native bit-depth & explicit endianness PCM output (out_bits: 0=native, 8=U8, 16=S16, 24=S24_3, 32=S32/F32).
    size_t (*audio_read_pcm)(void* stream, void* dst, size_t max_frames,
                             uint32_t out_rate, uint32_t out_ch,
                             uint32_t out_bits, uint32_t pcm_flags);
    bool   (*audio_seek_us)(void* stream, int64_t pts_us);
    void   (*audio_close)(void* stream);

    // 2. Full A/V container + audio + video pipeline (auto GPU/DRM HW video decode + SW fallback)
    void*    (*open_media_mem)(const uint8_t* data, size_t size, uint32_t flags, KrnlMediaInfo* out_info);
    void*    (*open_media_file)(const char* path, uint32_t flags, KrnlMediaInfo* out_info);
    uint32_t (*media_step)(void* session, KrnlAudioFrameView* out_audio, KrnlVideoFrameView* out_video);
    bool     (*media_seek_us)(void* session, int64_t pts_us);
    void     (*media_close)(void* session);

    // 3. Auto-probing image decode (PNG, JPEG, JXL, GIF, WebP, BMP, PNM, QOI, plugins)
    bool (*probe_image)(const uint8_t* data, size_t size, KrnlImageInfo* out_info);
    bool (*decode_image)(const uint8_t* data, size_t size, KrnlDecodedImage* out_img);
    void (*free_image)(KrnlDecodedImage* img);

    // 4. Plugin registry, discovery & codec introspection
    bool   (*register_audio_plugin)(const KrnlAudioDecoderPlugin* plugin);
    bool   (*register_video_plugin)(const KrnlVideoDecoderPlugin* plugin);
    bool   (*register_image_plugin)(const KrnlImageDecoderPlugin* plugin);
    size_t (*scan_plugins)(const char* dir_path); // nullptr -> "/lib/media" and "/lib/audio"
    size_t (*list_codecs)(char* buf, size_t cap);
};

extern "C" const KrnlMediaOps* krnl_media_ops(void);

inline const KrnlMediaOps* krnl_load_media_ops() {
    static const KrnlMediaOps* cached = nullptr;
    static bool probed = false;
    if (!probed) {
        probed = true;
        if (void* h = dlopen("/lib/libmedia.so", RTLD_NOW)) {
            using Fn = const KrnlMediaOps* (*)();
            if (Fn fn = reinterpret_cast<Fn>(dlsym(h, "krnl_media_ops"))) {
                if (const KrnlMediaOps* ops = fn(); ops && ops->abi_version == kKrnlMediaAbiVersion) {
                    cached = ops;
                    return cached;
                }
            }
        }
        if (const KrnlMediaOps* ops = krnl_media_ops(); ops && ops->abi_version == kKrnlMediaAbiVersion) {
            cached = ops;
        }
    }
    return cached;
}
