// System-wide audio codec multiplexing ABI & loadable audio codec plugin interface
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#if __STDC_HOSTED__
#include <dlfcn.h>
#else
#include "libc/dlfcn.h"
#endif

inline constexpr uint32_t kKrnlAudioCodecAbiVersion = 1;

enum KrnlAudioFlags : uint32_t {
    kKrnlAudioLossless    = 1u << 0,
    kKrnlAudioSynthesized = 1u << 1,
};

struct KrnlAudioInfo {
    char     container[24];
    char     codec[24];
    uint32_t sample_rate;
    uint32_t channels;
    uint32_t bits_per_sample;
    uint32_t flags;
    int64_t  duration_us;
};

// Plugin ABI exported by drop-in audio codec shared libraries in /lib/audio/*.so
// via `extern "C" const KrnlAudioDecoderPlugin* krnl_audio_codec_plugin(void);`
// or registered at runtime via KrnlAudioCodecOps::register_plugin.
struct KrnlAudioDecoderPlugin {
    uint32_t abi_version;
    const char* name;    // e.g. "mp3", "vorbis"
    const char* formats; // comma-separated description, e.g. "mp3,mp2"
    bool   (*probe)(const uint8_t* data, size_t size, const char* hint_ext);
    void*  (*open)(const uint8_t* data, size_t size, const char* hint_ext, KrnlAudioInfo* out_info);
    size_t (*read_f32)(void* handle, float* dst, size_t max_frames);
    bool   (*seek_us)(void* handle, int64_t pts_us); // optional (may be nullptr)
    void   (*close)(void* handle);
};

// Central system-wide audio codec multiplexer ABI exported by libaudiocodec (.so / .a).
struct KrnlAudioCodecOps {
    uint32_t abi_version;
    void*  (*open_mem)(const uint8_t* data, size_t size, const char* hint_ext,
                       const char* sf2_path, KrnlAudioInfo* out_info);
    void*  (*open_file)(const char* path, const char* sf2_path, KrnlAudioInfo* out_info);
    size_t (*read_f32)(void* stream, float* dst, size_t max_frames);
    size_t (*read_s16le)(void* stream, int16_t* dst, size_t max_frames,
                         uint32_t out_rate, uint32_t out_ch);
    bool   (*seek_us)(void* stream, int64_t pts_us);
    void   (*close)(void* stream);
    bool   (*register_plugin)(const KrnlAudioDecoderPlugin* plugin);
    size_t (*scan_plugins)(const char* dir_path); // nullptr -> "/lib/audio"
    size_t (*list_codecs)(char* buf, size_t cap);
};

extern "C" const KrnlAudioCodecOps* krnl_audio_codec_ops(void);

inline const KrnlAudioCodecOps* krnl_load_audio_codec_ops() {
    static const KrnlAudioCodecOps* cached = nullptr;
    static bool probed = false;
    if (!probed) {
        probed = true;
        if (void* h = dlopen("/lib/libmedia.so", RTLD_NOW)) {
            using Fn = const KrnlAudioCodecOps* (*)();
            if (Fn fn = reinterpret_cast<Fn>(dlsym(h, "krnl_audio_codec_ops"))) {
                if (const KrnlAudioCodecOps* ops = fn(); ops && ops->abi_version == kKrnlAudioCodecAbiVersion) {
                    cached = ops;
                    return cached;
                }
            }
        }
        if (void* h = dlopen("/lib/libaudiocodec.so", RTLD_NOW)) {
            using Fn = const KrnlAudioCodecOps* (*)();
            if (Fn fn = reinterpret_cast<Fn>(dlsym(h, "krnl_audio_codec_ops"))) {
                if (const KrnlAudioCodecOps* ops = fn(); ops && ops->abi_version == kKrnlAudioCodecAbiVersion) {
                    cached = ops;
                    return cached;
                }
            }
        }
        if (const KrnlAudioCodecOps* ops = krnl_audio_codec_ops(); ops && ops->abi_version == kKrnlAudioCodecAbiVersion) {
            cached = ops;
        }
    }
    return cached;
}
