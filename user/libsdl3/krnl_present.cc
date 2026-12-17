// gpu-srv bridge for SDL3's software window surface.
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/drm2d.h"
#include "libc/stdlib.h"

namespace {
alignas(4096) abi::IoRing ring;
struct Placed {};
} // namespace

inline void* operator new(size_t, void* p, Placed) noexcept { return p; }

extern "C" {

void* KRNL_OpenDisplay(int* width, int* height) {
    usr::ring_init(ring);
    void* storage = malloc(sizeof(usr::Drm2d));
    if (!storage) return nullptr;
    auto* drm = new (storage, Placed{}) usr::Drm2d(ring);
    if (!drm->open() || !drm->width || !drm->height) {
        drm->~Drm2d();
        free(storage);
        return nullptr;
    }
    *width = static_cast<int>(drm->width);
    *height = static_cast<int>(drm->height);
    return drm;
}

void KRNL_CloseDisplay(void* display) {
    if (!display) return;
    static_cast<usr::Drm2d*>(display)->~Drm2d();
    free(display);
}

uint32_t KRNL_CreateBuffer(void* display, int w, int h) {
    return static_cast<usr::Drm2d*>(display)->create(abi::Fmt2d::kXrgb8888, w, h);
}

void KRNL_DestroyBuffer(void* display, uint32_t buffer) {
    static_cast<usr::Drm2d*>(display)->destroy(buffer);
}

bool KRNL_Clear(void* display, int x, int y, int w, int h) {
    auto& drm = *static_cast<usr::Drm2d*>(display);
    drm.begin(abi::GpuCmdOp::kFillRect);
    drm.put(abi::kDrmHandleScanout, x, y, w, h, 0u);
    drm.end();
    drm.begin(abi::GpuCmdOp::kPresent);
    drm.put(abi::kDrmHandleScanout, x, y, w, h, 0u);
    drm.end();
    return drm.submit() == 0;
}

bool KRNL_Present(void* display, uint32_t buffer, const void* pixels, int pitch,
                  int x, int y, int w, int h, bool vsync) {
    auto& drm = *static_cast<usr::Drm2d*>(display);
    if (!drm.write(buffer, abi::Fmt2d::kXrgb8888, 0, 0, w, h, pixels, pitch)) return false;
    drm.begin(abi::GpuCmdOp::kBlit2d);
    drm.put(abi::kDrmHandleScanout, buffer, x, y, 0u, 0u, w, h);
    drm.end();
    drm.begin(abi::GpuCmdOp::kPresent);
    drm.put(abi::kDrmHandleScanout, x, y, w, h, vsync ? abi::kPageFlipFlagVsync : 0u);
    drm.end();
    return drm.submit() == 0;
}

} // extern "C"
