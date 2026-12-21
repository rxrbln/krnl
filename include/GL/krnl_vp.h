// Private CPU vertex stage for clients supplying arrays to the fixed-function GL path.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct KrnlVP KrnlVP;
typedef struct {
    float mvp[16]; // column major
    float local[16][4], env[16][4];
} KrnlVPParams;
typedef struct { float attrib[16][4]; } KrnlVPInput;
typedef struct { float position[4], color[4], texcoord[2][4], fog; } KrnlVPOutput;

// Private opt-in API. No GL state is read or changed. Unsupported bindings reject the program.
// Each instance has mutable execution state and must be used by one thread at a time.
KrnlVP* krnlVPCreate(const char* source, uint32_t bytes);
int krnlVPRun(KrnlVP* vp, const KrnlVPParams* params, const KrnlVPInput* in, KrnlVPOutput* out, uint32_t count);
void krnlVPDestroy(KrnlVP* vp);

#ifdef __cplusplus
}
#endif
