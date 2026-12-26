// Loadable software synthesis plugin ABI (OPL3 FM + General MIDI / SoundFont 2)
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

inline constexpr uint32_t kKrnlSynthAbiVersion = 1;

struct KrnlSynthOps {
    uint32_t abi_version;
    void* (*opl3_create)(uint32_t out_rate);
    void  (*opl3_destroy)(void* h);
    void  (*opl3_write)(void* h, uint8_t bank, uint8_t reg, uint8_t value);
    void  (*opl3_set_level)(void* h, uint8_t left, uint8_t right);
    void  (*opl3_render)(void* h, int16_t* stereo_out, size_t frames);
    void  (*opl3_mix)(void* h, int32_t* stereo_accum, size_t frames, uint32_t out_rate);
    bool  (*opl3_silent)(const void* h);

    void* (*sf2_load)(const char* path); // nullptr = auto-probe default soundfont paths
    void  (*sf2_free)(void* bank);

    void* (*midi_create)(uint32_t out_rate, const void* sf2_bank);
    void  (*midi_destroy)(void* h);
    void  (*midi_write)(void* h, uint8_t byte);
    void  (*midi_render)(void* h, int16_t* stereo_out, size_t frames);
    void  (*midi_mix)(void* h, int32_t* stereo_accum, size_t frames, uint32_t out_rate);
    bool  (*midi_silent)(const void* h);
};

extern "C" const KrnlSynthOps* krnl_synth_plugin(void);

inline const KrnlSynthOps* krnl_load_synth_plugin() {
    static const KrnlSynthOps* cached = nullptr;
    static bool probed = false;
    if (!probed) {
        probed = true;
        if (void* h = dlopen("/lib/libsndsynth.so", RTLD_NOW)) {
            using Fn = const KrnlSynthOps* (*)();
            if (Fn fn = reinterpret_cast<Fn>(dlsym(h, "krnl_synth_plugin"))) {
                if (const KrnlSynthOps* ops = fn(); ops && ops->abi_version == kKrnlSynthAbiVersion) {
                    cached = ops;
                    return cached;
                }
            }
        }
        if (const KrnlSynthOps* ops = krnl_synth_plugin(); ops && ops->abi_version == kKrnlSynthAbiVersion) {
            cached = ops;
        }
    }
    return cached;
}
